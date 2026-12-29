# -*- coding: utf-8 -*-
"""v4.0 无窗口批量仿真入口。

不创建 Tk 窗口，也不启动 mujoco.viewer；只使用 MuJoCo Renderer 的离屏
FPV 渲染，并通过本机 UDP 接口与配套 V2 客户端闭环。每回合的真值仅用于
离线评测，不发送给控制器。
"""
from __future__ import annotations

import argparse
import csv
import hashlib
import json
import math
import os
import platform
import random
import sys
import time
from pathlib import Path
from fractions import Fraction

import mujoco
import numpy as np

from control_input import ACTIVE_PORT, PASSIVE_PORT, ControlInputReceiver
from mujoco_sim import (
    BASE_TARGET_BODY_NAME,
    BASE_TARGET_MAX_OFFSET_MM,
    BASE_TARGET_MIN_OFFSET_MM,
    DEFAULT_PITCH,
    DEFAULT_ROLL,
    DEFAULT_YAW,
    TARGET_MODE_FIXED,
    TARGET_MODE_RANDOM_FIXED,
    TARGET_MODE_RANDOM_MOVING,
    TARGET_MODE_TERMINAL_MOVING,
    DartInterfaces,
    TargetMotionPlan,
    dart_body_angular_velocity,
    dart_quat_to_angles,
    launch_velocity,
    set_dart_attitude,
)
from sensor_output import INTERFACE_PERIOD_S, SENSOR_PORT, SensorPublisher
from scenario_motion import ScenarioTargetMotion
from scene_loader import load_scene

TARGET_MODES = (
    TARGET_MODE_FIXED,
    TARGET_MODE_RANDOM_FIXED,
    TARGET_MODE_RANDOM_MOVING,
    TARGET_MODE_TERMINAL_MOVING,
)
TRUTH_COLUMNS = (
    "episode", "scenario_id", "episode_id", "frame_id", "time_s",
    "dart_x_m", "dart_y_m", "dart_z_m",
    "target_x_m", "target_y_m", "target_z_m", "target_offset_mm", "gap_mm",
    "active_fx_N", "active_fy_N", "active_fz_N",
    "active_mx_Nm", "active_my_Nm", "active_mz_Nm",
    "total_fx_N", "total_fy_N", "total_fz_N",
    "total_mx_Nm", "total_my_Nm", "total_mz_Nm",
)
SUMMARY_COLUMNS = (
    "episode", "scenario_id", "episode_id", "attempt_id", "controller_id",
    "trajectory_family_id", "split", "hit", "contact_time_s", "sim_time_s", "min_gap_mm",
    "min_gap_time_s", "sensor_frames", "image_frames",
    "max_sensor_interval_ms", "target_mode",
    "target_initial_offset_mm", "target_speed_mps", "target_initial_direction",
    "target_final_offset_mm", "launch_speed_mps", "launch_pitch_deg",
    "launch_yaw_deg", "launch_roll_deg", "episode_seed", "camera_error",
    "sensor_seed",
)

METADATA_SCHEMA = "rm01-identity-v1"
UNKNOWN_IDENTITY = "unknown"


def controller_identity_metadata(args):
    """仅用于记录的身份字段；不参与控制。未提供时写 unknown，不臆造版本。"""
    def supplied(name):
        raw = str(getattr(args, name, "") or "").strip()
        return raw or UNKNOWN_IDENTITY

    entry = supplied("controller_entry")
    return {
        "metadata_schema": METADATA_SCHEMA,
        "controller": entry,
        "controller_id": supplied("controller_id"),
        "controller_entry": entry,
        "controller_version": supplied("controller_version"),
        "controller_algorithm": supplied("controller_algorithm"),
    }


def target_recording_metadata(args, scenarios):
    """启动默认值与逐场景模式分开记录；旧键由调用方继续保留。"""
    return {
        "default_target_mode": str(args.target_mode),
        "scenario_target_modes": sorted({str(s["target"]["mode"]) for s in (scenarios or [])}),
        "target_mode_scope": "startup_default",
        "sensor_seed_scope": "startup_default",
        "target_seed_scope": "startup_default",
    }


def episode_recording_fields(scenario, args):
    """逐回合 target_mode / sensor_seed：有场景用场景值，无场景用启动默认值。"""
    if scenario is not None:
        return {
            "target_mode": str(scenario["target"]["mode"]),
            "sensor_seed": int(scenario["sensor_seed"]),
        }
    return {
        "target_mode": str(args.target_mode),
        "sensor_seed": int(args.sensor_seed),
    }


def gap_to_box(position, box_center, box_rotation, half_extents):
    """返回飞镖质心到靶框碰撞盒表面的几何间隙（mm）。"""
    local = box_rotation.T @ (position - box_center)
    return float(np.linalg.norm(np.maximum(np.abs(local) - half_extents, 0.0))) * 1000.0


def episode_steps(duration, timestep):
    """First integral step at or past the requested time, on the decimal input grid.

    Convert once per episode. Never compare a cumulative MuJoCo double with a
    requested end time. Adjacent representable input values remain distinct.
    """
    for key, value in (("duration", duration), ("timestep", timestep)):
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            raise ValueError(f"{key} must be a finite positive number")
        if not math.isfinite(value) or value <= 0:
            raise ValueError(f"{key} must be a finite positive number")
    return math.ceil(Fraction(str(duration)) / Fraction(str(timestep)))


class HeadlessBatchSimulator:
    def __init__(self, args):
        self.args = args
        self.scenarios = None
        scenario_path = getattr(self.args, "scenarios", None)
        if scenario_path:
            self.scenarios = []
            for line_number, line in enumerate(
                    Path(scenario_path).read_text(encoding="utf-8").splitlines(), 1):
                line = line.strip()
                if not line:
                    continue
                item = json.loads(line)
                required = ("scenario_id", "episode_id", "attempt_id", "speed_mps",
                            "pitch_deg", "yaw_deg", "roll_deg", "target", "sensor_seed",
                            "controller_prior", "max_time")
                missing = [key for key in required if key not in item]
                if missing:
                    raise RuntimeError(f"场景清单第 {line_number} 行缺少字段：{missing}")
                try:
                    raw_time = item["max_time"]
                    if isinstance(raw_time, bool):
                        raise ValueError("boolean")
                    duration = float(raw_time)
                    if not math.isfinite(duration) or duration <= 0:
                        raise ValueError("nonpositive or non-finite")
                except (TypeError, ValueError, OverflowError) as exc:
                    raise ValueError(f"场景清单第 {line_number} 行 max_time 必须为有限正数") from exc
                self.scenarios.append(item)
            if not self.scenarios:
                raise RuntimeError("场景清单为空")

        self.scene = Path(__file__).resolve().with_name("model.xml")
        if not self.scene.is_file():
            raise FileNotFoundError(f"找不到场景文件：{self.scene}")
        self.output_dir = Path(args.output_dir).resolve()
        self.output_dir.mkdir(parents=True, exist_ok=False)
        self.truth_dir = self.output_dir / "truth"
        self.truth_dir.mkdir()

        self.model = load_scene(self.scene)
        self.data = mujoco.MjData(self.model)
        joint_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, "dart_free")
        if joint_id < 0 or self.model.jnt_type[joint_id] != mujoco.mjtJoint.mjJNT_FREE:
            raise RuntimeError("场景中找不到自由关节 'dart_free'")
        self.qpos_adr = int(self.model.jnt_qposadr[joint_id])
        self.qvel_adr = int(self.model.jnt_dofadr[joint_id])
        self.body_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, "dart_preview")
        if self.body_id < 0:
            raise RuntimeError("模型中找不到飞镖刚体 dart_preview")
        self.target_geom_id = mujoco.mj_name2id(
            self.model, mujoco.mjtObj.mjOBJ_GEOM, "dart_target_collision_1"
        )
        self.dart_geom_id = mujoco.mj_name2id(
            self.model, mujoco.mjtObj.mjOBJ_GEOM, "dart_collision"
        )
        if self.target_geom_id < 0 or self.dart_geom_id < 0:
            raise RuntimeError("模型中缺少命中判定碰撞体")
        self.box_half_extents = np.array(self.model.geom_size[self.target_geom_id], dtype=float)

        target_body_id = mujoco.mj_name2id(
            self.model, mujoco.mjtObj.mjOBJ_BODY, BASE_TARGET_BODY_NAME
        )
        if target_body_id < 0:
            raise RuntimeError(f"模型中找不到活动镖靶 {BASE_TARGET_BODY_NAME}")
        self.target_mocap_id = int(self.model.body_mocapid[target_body_id])
        if self.target_mocap_id < 0:
            raise RuntimeError(f"{BASE_TARGET_BODY_NAME} 不是 mocap body")
        self.target_mocap_origin = self.data.mocap_pos[self.target_mocap_id].copy()

        quat = set_dart_attitude(
            self.model, yaw=args.yaw, pitch=args.pitch, roll=args.roll
        )
        self.model.qpos0[self.qpos_adr + 3:self.qpos_adr + 7] = quat
        mujoco.mj_resetData(self.model, self.data)
        mujoco.mj_forward(self.model, self.data)

        self.port_offset = int(getattr(self.args, "port_offset", 0) or 0)
        self.control_input = ControlInputReceiver(
            active_port=ACTIVE_PORT + self.port_offset,
            passive_port=PASSIVE_PORT + self.port_offset)
        try:
            self.sensor_output = SensorPublisher(sensor_port=SENSOR_PORT + self.port_offset)
        except Exception:
            self.control_input.close()
            raise
        try:
            self.interfaces = DartInterfaces(
                model=self.model,
                data=self.data,
                body_id=self.body_id,
                qpos_adr=self.qpos_adr,
                qvel_adr=self.qvel_adr,
                image_camera="dart_fpv",
                image_width=640,
                image_height=480,
                aero_enabled=args.aero,
                sensor_mode=args.sensor_mode,
                sensor_seed=args.sensor_seed,
            )
        except Exception:
            self.sensor_output.close()
            self.control_input.close()
            raise

        self.dt = float(self.model.opt.timestep)
        self.steps_per_frame = max(1, int(getattr(self.args, "steps_per_frame", 0) or round(1.0 / (30.0 * self.dt))))
        self.frame_id = 0
        self.target_motion = None
        self.target_offset_mm = 0.0
        self.closed = False
        self.current_scenario = None
        self.current_max_time = float(getattr(self.args, "duration", 2.1))
        self.current_speed = float(self.args.speed)
        self.current_pitch = float(self.args.pitch)
        self.current_yaw = float(self.args.yaw)
        self.current_roll = float(self.args.roll)
        self.current_prior = {
            "speed_mps": self.current_speed, "pitch_deg": self.current_pitch,
            "yaw_deg": self.current_yaw, "roll_deg": self.current_roll,
        }
        self.episode_frame_id = 0
    def _write_target_offset(self):
        position = self.target_mocap_origin.copy()
        position[1] += self.target_offset_mm / 1000.0
        self.data.mocap_pos[self.target_mocap_id] = position

    def _reset_episode(self, episode, scenario=None):
        self._cached_sample = None
        self._measurement_identity = self.sensor_output.begin_episode()
        self.current_scenario = scenario
        if scenario is not None:
            self.current_max_time = float(scenario["max_time"])
            self.current_speed = float(scenario["speed_mps"])
            self.current_pitch = float(scenario["pitch_deg"])
            self.current_yaw = float(scenario["yaw_deg"])
            self.current_roll = float(scenario["roll_deg"])
            prior = scenario["controller_prior"]
            self.current_prior = {
                "speed_mps": float(prior["speed_mps"]),
                "pitch_deg": float(prior["pitch_deg"]),
                "yaw_deg": float(prior["yaw_deg"]),
                "roll_deg": float(prior["roll_deg"]),
            }
            quat = set_dart_attitude(self.model, yaw=self.current_yaw,
                                     pitch=self.current_pitch, roll=self.current_roll)
            self.model.qpos0[self.qpos_adr + 3:self.qpos_adr + 7] = quat
            self.interfaces.set_sensor_seed(int(scenario["sensor_seed"]))
            self.interfaces.set_sensor_mode(str(scenario.get("sensor_mode", self.args.sensor_mode)))
        else:
            self.current_max_time = float(self.args.duration)
            self.current_speed = float(self.args.speed)
            self.current_pitch = float(self.args.pitch)
            self.current_yaw = float(self.args.yaw)
            self.current_roll = float(self.args.roll)
            self.current_prior = {
                "speed_mps": self.current_speed, "pitch_deg": self.current_pitch,
                "yaw_deg": self.current_yaw, "roll_deg": self.current_roll,
            }
        mujoco.mj_resetData(self.model, self.data)
        self.data.qvel[:] = 0.0
        self.data.qvel[self.qvel_adr:self.qvel_adr + 3] = launch_velocity(
            self.current_speed, self.current_pitch, self.current_yaw
        )
        self.interfaces.reset()
        self.target_offset_mm = 0.0
        self.target_motion = None
        if scenario is not None:
            target = scenario["target"]
            self.target_motion = ScenarioTargetMotion(
                target["mode"],
                initial_offset_mm=float(target["initial_offset_mm"]),
                speed_mps=float(target["speed_mps"]),
                direction=int(target["direction"]),
                start_time=float(target["start_time"]),
                stop_time=float(target["stop_time"]),
                change_seed=int(target["change_seed"]),
            )
            self.target_offset_mm = self.target_motion.offset_mm
            self._write_target_offset()
            mujoco.mj_forward(self.model, self.data)
            return int(target["change_seed"])
        episode_seed = self.args.seed * 1000003 + episode
        rng = random.Random(episode_seed)
        if self.args.target_mode == TARGET_MODE_RANDOM_FIXED:
            self.target_offset_mm = float(rng.randint(BASE_TARGET_MIN_OFFSET_MM, BASE_TARGET_MAX_OFFSET_MM))
        elif self.args.target_mode in (TARGET_MODE_RANDOM_MOVING, TARGET_MODE_TERMINAL_MOVING):
            self.target_motion = TargetMotionPlan(self.args.target_mode, rng)
            self.target_offset_mm = self.target_motion.offset_mm
        self._write_target_offset()
        mujoco.mj_forward(self.model, self.data)
        return episode_seed

    def _target_contact(self):
        for index in range(self.data.ncon):
            contact = self.data.contact[index]
            if {int(contact.geom1), int(contact.geom2)} == {self.dart_geom_id, self.target_geom_id}:
                return True
        return False

    def _dart_state(self):
        quat = self.data.qpos[self.qpos_adr + 3:self.qpos_adr + 7].copy()
        velocity = self.data.qvel[self.qvel_adr:self.qvel_adr + 3].copy()
        omega_local = self.data.qvel[self.qvel_adr + 3:self.qvel_adr + 6].copy()
        center = self.data.xipos[self.body_id].copy()
        yaw, pitch, roll = dart_quat_to_angles(quat)
        wx, wy, wz = dart_body_angular_velocity(omega_local)
        return {
            "time_s": float(self.data.time),
            "x_m": float(center[0]), "y_m": float(center[1]), "z_m": float(center[2]),
            "vx_mps": float(velocity[0]), "vy_mps": float(velocity[1]), "vz_mps": float(velocity[2]),
            "yaw_deg": yaw, "pitch_deg": pitch, "roll_deg": roll,
            "qw": float(quat[0]), "qx": float(quat[1]),
            "qy": float(quat[2]), "qz": float(quat[3]),
            "wx_deg_s": math.degrees(wx), "wy_deg_s": math.degrees(wy),
            "wz_deg_s": math.degrees(wz),
        }

    def _publish_sensor_frame(self, frame_id):
        # Cache a single physical observation. The captured RGB array is read-only.
        cached = getattr(self, "_cached_sample", None)
        if cached is not None and cached[0]["frame_id"] == frame_id:
            meta, frame, captured = cached
            if meta["time_s"] != float(self.data.time):
                raise RuntimeError("frame_id reused at a different simulation time")
            print(f"[sensor] retry_cached frame_id={frame_id}", flush=True)
            if not self.sensor_output.publish_sensor(meta, frame):
                print(f"[sensor] not_enqueued frame_id={frame_id}", flush=True)
            return captured
        mujoco.mj_kinematics(self.model, self.data)
        mujoco.mj_camlight(self.model, self.data)
        captured = (
            self.interfaces.capture_image()
            if self.sensor_output.image_subscribed else False
        )
        sample = self.interfaces.read_sensor()
        frame = sample.image_rgb if captured else None
        active, passive = self.control_input.poll_inputs()
        state = self._dart_state()
        meta = {
            **self._measurement_identity,
            "frame_id": frame_id,
            "episode_frame": int(getattr(self, "episode_frame_id", 0)),
            "time_s": float(self.data.time),
            "image_time_s": sample.image_time_s if captured else None,
            "coordinate_frame": "dart_flight_body",
            "acceleration_body_mps2": list(sample.acceleration_xyz_mps2),
            "angular_velocity_body_rad_s": list(sample.angular_velocity_xyz_rad_s),
            "acceleration_valid": sample.acceleration_valid,
            "scenario_id": str(self.current_scenario["scenario_id"]) if self.current_scenario else "",
            "episode_id": int(self.current_scenario["episode_id"]) if self.current_scenario else 0,
            "attempt_id": str(self.current_scenario["attempt_id"]) if self.current_scenario else "",
            "prior_speed_mps": float(self.current_prior["speed_mps"]),
            "prior_yaw_deg": float(self.current_prior["yaw_deg"]),
            "prior_pitch_deg": float(self.current_prior["pitch_deg"]),
            "prior_roll_deg": float(self.current_prior["roll_deg"]),
            "launch_speed_mps": float(self.args.speed),
            "launch_yaw_deg": float(self.args.yaw),
            "launch_pitch_deg": float(self.args.pitch),
            "launch_roll_deg": float(self.args.roll),
            "position_world_m": [state["x_m"], state["y_m"], state["z_m"]],
            "target_position_world_m": self.data.geom_xpos[self.target_geom_id].tolist(),
            "linear_velocity_world_mps": [state["vx_mps"], state["vy_mps"], state["vz_mps"]],
            "orientation_quaternion_wxyz": [state["qw"], state["qx"], state["qy"], state["qz"]],
            "orientation_yaw_pitch_roll_deg": [state["yaw_deg"], state["pitch_deg"], state["roll_deg"]],
            "angular_velocity_body_deg_s": [state["wx_deg_s"], state["wy_deg_s"], state["wz_deg_s"]],
            **state,
            "active_force_body": list(self.interfaces.last_active.as_tuple()),
            "passive_force_body": list(self.interfaces.last_passive.as_tuple()),
            "total_force_body": list(self.interfaces.last_total.as_tuple()),
            "next_active_force_body": list(active),
            "next_passive_force_body": list(passive),
            "camera_error": self.interfaces.camera_error,
        }
        self.control_input.expect_frame(meta)
        self._cached_sample = (meta, frame, captured)
        if not self.sensor_output.publish_sensor(meta, frame):
            print(f"[sensor] not_enqueued frame_id={frame_id}", flush=True)
        return captured

    def _wait_for_subscriber(self):
        deadline = time.monotonic() + 15.0
        last_report = 0.0
        while time.monotonic() < deadline:
            if self.sensor_output.image_subscribed:
                print("[Headless] 已检测到 dart/image 订阅者，开始闭环实验", flush=True)
                return
            now = time.monotonic()
            if now - last_report >= 1.0:
                print("[Headless] 等待 V2 客户端订阅 dart/image + dart/imu ...", flush=True)
                last_report = now
            time.sleep(0.05)
        raise TimeoutError("15 秒内未收到 V2 图像订阅。请检查端口偏移并启动支持逐帧握手的 V2 客户端。")

    def run(self):
        episode_total = len(self.scenarios) if self.scenarios is not None else self.args.episodes
        config = {
            "simulator": "project01/main.py --headless",
            **controller_identity_metadata(self.args),
            "headless": True,
            "gui_created": False,
            "mujoco_version": mujoco.__version__,
            "python_version": platform.python_version(),
            "mujoco_gl": os.environ.get("MUJOCO_GL", "default"),
            "model": str(self.scene),
            "model_sha256": hashlib.sha256(self.scene.read_bytes()).hexdigest(),
            "timestep_s": self.dt,
            "sensor_hz": 30.0,
            "episodes": episode_total,
            "episode_duration_s": self.args.duration,
            "episode_duration_scope": "startup_default" if self.scenarios else "per_episode",
            "duration_source": "scenario.max_time" if self.scenarios else "args.duration",
            "end_time_rule": "decimal_ceil_steps_v1",
            "steps_per_frame": self.steps_per_frame,
            "target_mode": self.args.target_mode,
            **target_recording_metadata(self.args, self.scenarios),
            "target_offset_bounds_mm": [BASE_TARGET_MIN_OFFSET_MM, BASE_TARGET_MAX_OFFSET_MM],
            "target_speed_bounds_mps": [0.4, 1.0],
            "target_direction_interval_s": 0.4,
            "launch_speed_mps": self.args.speed,
            "launch_pitch_deg": self.args.pitch,
            "launch_yaw_deg": self.args.yaw,
            "launch_roll_deg": self.args.roll,
            "aero_enabled": self.args.aero,
            "sensor_mode": self.args.sensor_mode,
            "scenario_sensor_modes": sorted({str(s.get("sensor_mode", self.args.sensor_mode))
                                             for s in (self.scenarios or [])}),
            "sensor_seed": self.args.sensor_seed,
            "target_seed": self.args.seed,
            "scenarios_file": str(getattr(self.args, "scenarios", "") or ""),
            "scenarios_sha256": (hashlib.sha256(Path(self.args.scenarios).read_bytes()).hexdigest()
                                 if getattr(self.args, "scenarios", None) else ""),
            "started_at": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
        }
        (self.output_dir / "config.json").write_text(
            json.dumps(config, ensure_ascii=False, indent=2), encoding="utf-8"
        )
        (self.output_dir / "ready.json").write_text(
            json.dumps({"pid": os.getpid(),
                        "sensor_port": SENSOR_PORT + self.port_offset,
                        "active_port": ACTIVE_PORT + self.port_offset,
                        "passive_port": PASSIVE_PORT + self.port_offset}, indent=2),
            encoding="utf-8",
        )
        print(
            f"[Headless] READY episodes={episode_total} speed={self.args.speed:.3f} "
            f"pitch={self.args.pitch:.3f} yaw={self.args.yaw:.3f} "
            f"target={self.args.target_mode} output={self.output_dir}",
            flush=True,
        )
        self._wait_for_subscriber()

        summary_path = self.output_dir / "summary.csv"
        all_rows = []
        experiment_start = time.perf_counter()
        with summary_path.open("w", encoding="utf-8-sig", newline="") as summary_handle:
            summary_writer = csv.DictWriter(summary_handle, fieldnames=list(SUMMARY_COLUMNS))
            summary_writer.writeheader()
            summary_handle.flush()
            for episode in range(1, episode_total + 1):
                scenario = (self.scenarios[episode - 1]
                            if self.scenarios is not None else None)
                row = self._run_episode(episode, scenario)
                all_rows.append(row)
                summary_writer.writerow(row)
                summary_handle.flush()
                print(
                    f"[Episode {episode:03d}/{episode_total}] "
                    f"hit={row['hit']} min_gap={row['min_gap_mm']:.3f}mm "
                    f"t={row['sim_time_s']:.3f}s target0={row['target_initial_offset_mm']:+.1f}mm "
                    f"v={row['target_speed_mps']:.3f}m/s"
                    + (f" scenario={row['scenario_id']}" if row.get("scenario_id") else ""),
                    flush=True,
                )

        elapsed = time.perf_counter() - experiment_start
        hits = sum(1 for row in all_rows if row["hit"])
        finite_gaps = [row["min_gap_mm"] for row in all_rows if math.isfinite(row["min_gap_mm"])]
        aggregate = {
            "episodes": len(all_rows),
            "hits": hits,
            "misses": len(all_rows) - hits,
            "hit_rate": hits / len(all_rows) if all_rows else 0.0,
            "min_gap_mean_mm": float(np.mean(finite_gaps)) if finite_gaps else None,
            "min_gap_median_mm": float(np.median(finite_gaps)) if finite_gaps else None,
            "min_gap_std_mm": float(np.std(finite_gaps)) if finite_gaps else None,
            "min_gap_best_mm": min(finite_gaps) if finite_gaps else None,
            "min_gap_worst_mm": max(finite_gaps) if finite_gaps else None,
            "wall_time_s": elapsed,
            "finished_at": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
            "camera_error": self.interfaces.camera_error,
        }
        (self.output_dir / "aggregate.json").write_text(
            json.dumps(aggregate, ensure_ascii=False, indent=2), encoding="utf-8"
        )
        print(
            f"[Headless] DONE episodes={len(all_rows)} hits={hits} "
            f"hit_rate={aggregate['hit_rate']:.1%} wall={elapsed:.1f}s",
            flush=True,
        )
        return 0

    def _run_episode(self, episode, scenario=None):
        # The receiver outlives this episode. Clear its active cache and reject
        # delayed commands from the preceding episode before any physics step.
        self.control_input.begin_episode(self.frame_id)
        episode_seed = self._reset_episode(episode, scenario)
        steps_left = episode_steps(self.current_max_time, self.dt)
        self.episode_frame_id = 0
        truth_path = self.truth_dir / f"episode_{episode:03d}.csv"
        min_gap = float("inf")
        min_gap_time = None
        hit = False
        contact_time = None
        sensor_frames = 0
        image_frames = 0
        max_interval_ms = 0.0
        previous_publish_wall = None
        episode_start = time.perf_counter()
        next_publish_wall = episode_start

        with truth_path.open("w", encoding="utf-8", newline="") as truth_handle:
            writer = csv.DictWriter(truth_handle, fieldnames=list(TRUTH_COLUMNS))
            writer.writeheader()
            while steps_left and not hit:
                frame_id = self.frame_id
                self.frame_id += 1
                steps = min(self.steps_per_frame, steps_left)
                for _ in range(steps):
                    old_time = float(self.data.time)
                    if self.target_motion is not None:
                        self.target_offset_mm = self.target_motion.advance_to(old_time + self.dt)
                        self._write_target_offset()
                    active, passive = self.control_input.poll_inputs()
                    self.interfaces.set_active_input(*active)
                    self.interfaces.set_passive_input(*passive)
                    velocity_before = self.data.qvel[self.qvel_adr:self.qvel_adr + 3].copy()
                    self.interfaces.before_step()
                    mujoco.mj_step(self.model, self.data)
                    steps_left -= 1
                    self.interfaces.after_step(velocity_before, float(self.data.time - old_time))
                    if not hit and self._target_contact():
                        hit = True
                        contact_time = float(self.data.time)
                    position = self.data.xipos[self.body_id]
                    center = self.data.geom_xpos[self.target_geom_id]
                    rotation = self.data.geom_xmat[self.target_geom_id].reshape(3, 3)
                    gap = gap_to_box(position, center, rotation, self.box_half_extents)
                    if gap < min_gap:
                        min_gap = gap
                        min_gap_time = float(self.data.time)
                    if hit:
                        break

                captured = self._publish_sensor_frame(frame_id)
                # 传感器 30Hz；控制输出 10Hz。每 3 帧等待一次对应控制包。
                # 只知道等待结果。超时后重发同一份观测，实际原因由两端记录核对。
                if self.episode_frame_id % 3 == 0:
                    acknowledged = False
                    for attempt in range(3):
                        if attempt:
                            captured = self._publish_sensor_frame(frame_id)
                        if self.control_input.wait_for_active_frame(frame_id, timeout=1.0):
                            acknowledged = True
                            break
                        print(f"[handshake] ack_wait_timeout frame_id={frame_id} attempt={attempt + 1}", flush=True)
                    if not acknowledged:
                        self.control_input.zero_active()
                        print(f"[handshake] fallback_zero frame_id={frame_id} reason=ack_wait_timeout", flush=True)
                sensor_frames += 1
                image_frames += int(captured)
                publish_wall = time.perf_counter()
                if previous_publish_wall is not None:
                    max_interval_ms = max(max_interval_ms, (publish_wall - previous_publish_wall) * 1000.0)
                previous_publish_wall = publish_wall

                position = self.data.xipos[self.body_id]
                center = self.data.geom_xpos[self.target_geom_id]
                rotation = self.data.geom_xmat[self.target_geom_id].reshape(3, 3)
                gap = gap_to_box(position, center, rotation, self.box_half_extents)
                row = {
                    "episode": episode,
                    "scenario_id": str(scenario["scenario_id"]) if scenario else "",
                    "episode_id": int(scenario["episode_id"]) if scenario else episode,
                    "frame_id": frame_id,
                    "time_s": float(self.data.time),
                    "dart_x_m": float(position[0]), "dart_y_m": float(position[1]),
                    "dart_z_m": float(position[2]),
                    "target_x_m": float(center[0]), "target_y_m": float(center[1]),
                    "target_z_m": float(center[2]),
                    "target_offset_mm": self.target_offset_mm,
                    "gap_mm": gap,
                }
                row.update({f"active_{key}": value for key, value in zip(
                    ("fx_N", "fy_N", "fz_N", "mx_Nm", "my_Nm", "mz_Nm"),
                    self.interfaces.last_active.as_tuple(),
                )})
                row.update({f"total_{key}": value for key, value in zip(
                    ("fx_N", "fy_N", "fz_N", "mx_Nm", "my_Nm", "mz_Nm"),
                    self.interfaces.last_total.as_tuple(),
                )})
                writer.writerow(row)
                truth_handle.flush()

                self.episode_frame_id += 1
                next_publish_wall += INTERFACE_PERIOD_S
                delay = next_publish_wall - time.perf_counter()
                if delay > 0:
                    time.sleep(delay)
                else:
                    next_publish_wall = time.perf_counter()

        if scenario is not None:
            target = scenario["target"]
            target_speed = float(target["speed_mps"])
            target_initial_offset = float(target["initial_offset_mm"])
            target_direction = int(target["direction"])
        elif self.target_motion is not None:
            target_speed = self.target_motion.speed_mps
            # TargetMotionPlan 的初始偏移/方向在推进后已变化；从本回合随机数重新读取。
            initial_rng = random.Random(episode_seed)
            target_initial_offset = initial_rng.uniform(BASE_TARGET_MIN_OFFSET_MM, BASE_TARGET_MAX_OFFSET_MM)
            initial_rng.uniform(0.4, 1.0)  # 与 TargetMotionPlan 抽取速度的顺序保持一致
            target_direction = initial_rng.choice((-1, 1))
        else:
            target_speed = 0.0
            target_direction = 0
            target_initial_offset = self.target_offset_mm
        recording = episode_recording_fields(scenario, self.args)
        return {
            "episode": episode,
            "scenario_id": str(scenario["scenario_id"]) if scenario else "",
            "episode_id": int(scenario["episode_id"]) if scenario else episode,
            "attempt_id": str(scenario["attempt_id"]) if scenario else "",
            "controller_id": str(getattr(self.args, "controller_id", "") or ""),
            "trajectory_family_id": str(scenario.get("trajectory_family_id", "")) if scenario else "",
            "split": str(scenario.get("split", "")) if scenario else "",
            "hit": hit,
            "contact_time_s": contact_time,
            "sim_time_s": float(self.data.time),
            "min_gap_mm": min_gap,
            "min_gap_time_s": min_gap_time,
            "sensor_frames": sensor_frames,
            "image_frames": image_frames,
            "max_sensor_interval_ms": max_interval_ms,
            "target_mode": recording["target_mode"],
            "target_initial_offset_mm": target_initial_offset,
            "target_speed_mps": target_speed,
            "target_initial_direction": target_direction,
            "target_final_offset_mm": self.target_offset_mm,
            "launch_speed_mps": self.current_speed,
            "launch_pitch_deg": self.current_pitch,
            "launch_yaw_deg": self.current_yaw,
            "launch_roll_deg": self.current_roll,
            "episode_seed": episode_seed,
            "camera_error": self.interfaces.camera_error or "",
            "sensor_seed": recording["sensor_seed"],
        }

    def close(self):
        if self.closed:
            return
        self.closed = True
        try:
            self.interfaces.close()
        finally:
            try:
                self.sensor_output.close()
            finally:
                self.control_input.close()


def build_parser():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--episodes", type=int, default=100)
    parser.add_argument("--output-dir", required=True)
    parser.add_argument("--duration", type=float, default=2.1, help="单回合仿真时长（秒）")
    parser.add_argument("--speed", type=float, default=18.0, help="发射速度（m/s）")
    parser.add_argument("--pitch", type=float, default=27.0, help="发射俯仰角（°）")
    parser.add_argument("--yaw", type=float, default=-15.25, help="发射偏航角（°）")
    parser.add_argument("--roll", type=float, default=DEFAULT_ROLL, help="发射滚转角（°）")
    parser.add_argument("--target-mode", choices=TARGET_MODES, default=TARGET_MODE_RANDOM_MOVING)
    parser.add_argument("--seed", type=int, default=20261215, help="靶标轨迹随机种子")
    parser.add_argument("--sensor-seed", type=int, default=20261213, help="IMU 噪声随机种子")
    parser.add_argument("--sensor-mode", choices=("realistic", "ideal"), default="realistic")
    parser.add_argument("--steps-per-frame", type=int, default=0,
                        help="每个传感帧推进的物理步数；0 表示 30Hz 仿真时钟（167步）")
    parser.add_argument("--scenarios", default=None,
                        help="场景清单 JSONL；逐行提供一个回合，显式携带 scenario_id/episode_id 等")
    parser.add_argument("--attempt-id", default="")
    parser.add_argument("--controller-id", default="")
    parser.add_argument("--controller-entry", default="",
                        help="实际控制器入口（相对项目根 POSIX 路径）；仅用于记录")
    parser.add_argument("--controller-version", default="",
                        help="控制器程序包版本（如 4.1），仅用于记录")
    parser.add_argument("--controller-algorithm", default="",
                        help="控制器算法名（如 pure_pursuit），仅用于记录")
    parser.add_argument("--port-offset", type=int, default=0,
                        help="UDP 端口偏移（默认 0）；并行分片用 10 的倍数")
    parser.add_argument("--no-aero", dest="aero", action="store_false",
                        help="关闭飞镖被动气动力")
    parser.set_defaults(aero=True)
    return parser


def main(argv=None):
    args = build_parser().parse_args(argv)
    if args.episodes < 1:
        raise SystemExit("--episodes 必须大于等于 1")
    if not 5.0 <= args.speed <= 30.0:
        raise SystemExit("--speed 必须在 5～30 m/s 范围内")
    if not 0.1 <= args.duration <= 10.0:
        raise SystemExit("--duration 必须在 0.1～10 秒范围内")
    if not all(math.isfinite(value) for value in (args.speed, args.pitch, args.yaw, args.roll)):
        raise SystemExit("发射参数必须是有限数值")
    simulator = HeadlessBatchSimulator(args)
    try:
        return simulator.run()
    finally:
        simulator.close()


if __name__ == "__main__":
    sys.exit(main())
