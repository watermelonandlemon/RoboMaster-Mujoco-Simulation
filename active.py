# -*- coding: utf-8 -*-
"""v4.9 视觉惯性控制端。搭配 v4.0 仿真端，只订阅 dart/image 和 dart/imu。"""
import argparse
import csv
from contextlib import ExitStack
import importlib.util
import json
import math
import sys
import time
from pathlib import Path

import numpy as np

from sensor_v2 import MeasurementClock as _MeasurementClock
from simulator_link import SensorSubscriber, ForcePublisher, TOPIC_IMAGE, TOPIC_IMU
from vision_imu import VisualInertialEstimator, qrot
from guidance import ALGORITHMS, DEFAULTS, TICK_AUDIT_VERSION, VisualGuidanceController
from neuro_policies import DEFAULT_MODEL, MODEL_FILES, MODEL_DIR, MODEL_ONLY
from feature_schema import FEATURE_NAMES, SCHEMA_VERSION
from sim_time import checked_seconds, elapsed_s, signed_delta_s
from event_log import recording
from collector_end import CollectorEnd

VERSION = "4.9"
DEFAULT_ALGORITHM = "neuro"
IMAGE_MAX_AGE_S = 0.30
# The stale-IMU threshold is evaluated against image/IMU simulation timestamps.
IMU_MAX_AGE_SIM_S = 0.30
# Control-state transitions use the simulation clock; wall time is diagnostic only.
LOSS_HOLD_SIM_S = 0.0
LOSS_RESET_SIM_S = 0.20
ZERO = (0.0,) * 6
TELEMETRY_COLUMNS = (
    "frame_id",
    "time_s",
    "imu_time_s",
    "pixel_u",
    "pixel_v",
    "range_est_m",
    "speed_est_mps",
    "closing_est_mps",
    "t_go_est_s",
    "los_rate_rad_s",
    "accel_command_mps2",
    "torque_command_nm",
    "fx_N",
    "fy_N",
    "fz_N",
    "visible",
    "status",
)
DIAG_COLUMNS = (
    "range_est_m",
    "speed_est_mps",
    "closing_est_mps",
    "t_go_est_s",
    "los_rate_rad_s",
    "accel_command_mps2",
    "torque_command_nm",
)
DETECTION_BACKEND = "opencv" if importlib.util.find_spec("cv2") is not None else "numpy"

V2_ID_COLUMNS = (
    "scenario_id",
    "episode_id",
    "controller_id",
    "attempt_id",
    "control_tick",
    "frame_id",
    "episode_frame",
    "sim_time_s",
    "sensor_time_s",
    "controller_wall_s",
    "visible",
    "status",
    "tracking",
    "prev_valid",
    "prev_world_ax",
    "prev_world_ay",
    "prev_world_az",
)
V2_NETWORK_COLUMNS = (
    "raw_ax_norm",
    "raw_ay_norm",
    "raw_az_norm",
    "raw_tx_norm",
    "raw_ty_norm",
    "raw_tz_norm",
    "network_called",
    "policy_blend",
    "action_source",
)
V2_LABEL_COLUMNS = (
    "label_ax_norm",
    "label_ay_norm",
    "label_az_norm",
    "label_tx_norm",
    "label_ty_norm",
    "label_tz_norm",
    "label_valid",
    "label_source",
)
V2_SENT_COLUMNS = (
    "sent_ax_norm",
    "sent_ay_norm",
    "sent_az_norm",
    "sent_tx_norm",
    "sent_ty_norm",
    "sent_tz_norm",
    "sent_fx_N",
    "sent_fy_N",
    "sent_fz_N",
    "sent_mx_Nm",
    "sent_my_Nm",
    "sent_mz_Nm",
)
V2_FEATURE_COLUMNS = (
    V2_ID_COLUMNS + FEATURE_NAMES + V2_NETWORK_COLUMNS + V2_LABEL_COLUMNS + V2_SENT_COLUMNS
)

V2_LAW_COLUMNS = (
    "scenario_id",
    "episode_id",
    "controller_id",
    "attempt_id",
    "control_tick",
    "frame_id",
    "episode_frame",
    "sim_time_s",
) + tuple(
    f"law_{name}_{axis}"
    for name in ("pp", "lead", "pn", "apn", "zem", "mpc", "smg")
    for axis in "xyz"
)

V2_TELEMETRY_COLUMNS = (
    (
        "scenario_id",
        "episode_id",
        "controller_id",
        "attempt_id",
        "control_tick",
        "frame_id",
        "episode_frame",
        "time_s",
        "imu_time_s",
        "action_source",
        "visible",
        "status",
    )
    + DIAG_COLUMNS
    + ("fx_N", "fy_N", "fz_N", "mx_Nm", "my_Nm", "mz_Nm")
)

LAW_NAMES = ("pp", "lead", "pn", "apn", "zem", "mpc", "smg")


def _blank(value):
    return "" if value is None else value


def _fmt(value):
    if value is None:
        return ""
    if isinstance(value, bool):
        return "1" if value else "0"
    if isinstance(value, (int, np.integer)):
        return str(int(value))
    if isinstance(value, (float, np.floating)):
        if not math.isfinite(float(value)):
            return ""
        return f"{float(value):.9g}"
    return str(value)


def _elapsed_sim_time_s(current_s, previous_s):
    return elapsed_s(current_s, previous_s)


def _target_loss_reset_due(current_sim_time_s, last_track_sim_time_s):
    return _elapsed_sim_time_s(current_sim_time_s, last_track_sim_time_s) > LOSS_RESET_SIM_S


TICK_AUDIT_SCHEMA = {
    "file": "tick_audit_v1.jsonl",
    "schema_version": TICK_AUDIT_VERSION,
    "row_granularity": "exactly one row per control tick; duplicate image resends do not add rows",
    "snapshots": {
        "entry": "control state copied after control-tick filtering and before any last_track update of this tick",
        "precommit": "control state after the control branch and before the original last_sent_world/prev_valid commit",
        "after": "control state after the commit and before the runtime_events row",
        "snapshot_fields": "prev_valid (bool), prev_world (3 world-frame accel m/s^2), last_track_sim_time_s (sim s or null)",
    },
    "fields": {
        "schema": "rm01-tick-audit-v1",
        "scenario_id/episode_id/controller_id/attempt_id": "recording identity",
        "control_tick/frame_id/episode_frame": "per-episode control tick, shard-global frame id, per-episode image frame",
        "image_time_s": "simulation time of the image used for this control tick",
        "status": "control status computed this tick",
        "tracking": "true only when target tracked and control computed",
        "algorithm": "active.py --algo value",
        "episode_start_reason": "reason of a reset that happened between ticks (episode start or pre-tick reset), or null",
        "reset_reason": "reason of a reset actually executed in this tick, or null",
        "reset_executed": "true when this tick actually executed a reset action",
        "compute_called": "true when controller.compute was called this tick",
        "age_before_s": "max(0, image_time_s - entry.last_track_sim_time_s), or null without prior track",
        "previous_valid_to_compute/previous_world_accel_to_compute": "actual previous values passed to compute; null when compute was not called",
        "forward_entered": "true when guidance._neuro_forward was entered",
        "predict_called": "true right before the real neuro_policies.predict call",
        "output_valid": "true when predict returned six finite values this tick",
        "expert_full": "full expert branch flag; see action_source for the actual branch",
        "blend": "expert blend weight actually used, or null when not applicable",
        "law_skipped": "true when the guidance law was skipped (short range, low speed, warmup) while tracking",
        "action_source": "authoritative action source: law_executed/law_skipped/pure_network/hybrid_network_expert/expert_only/network_removed_expert/expert_moving_latched/expert_fallback_no_policy/expert_fallback_no_observation/hold_last/zero_command/zero_control",
        "torque_source": "network | look_at | zero",
        "torque_fresh": "for torque_source=network: true when produced this tick, false when a previous tick's stored network torque was reused; null otherwise",
        "shadow_generated": "true when the v4.8 shadow action was generated this tick",
        "policy_kind": "loaded policy kind or null",
        "runtime_state_source/runtime_state_reset": "recurrent policy state carried or reset before this predict",
        "low_speed_pp_fallback": "true when the non-neuro low-speed pure-pursuit fallback branch ran",
        "sent_wrench": "six floats actually sent this tick",
    },
}


def new_tick_diagnostics():
    """每拍独立的诊断对象：布尔默认假，未产生数据为空。只用于记录。"""
    return {
        "schema": TICK_AUDIT_VERSION,
        "scenario_id": "",
        "episode_id": "",
        "controller_id": "",
        "attempt_id": "",
        "control_tick": None,
        "frame_id": None,
        "episode_frame": None,
        "image_time_s": None,
        "status": "",
        "tracking": False,
        "algorithm": "",
        "episode_start_reason": None,
        "reset_reason": None,
        "reset_executed": False,
        "compute_called": False,
        "entry": None,
        "precommit": None,
        "after": None,
        "age_before_s": None,
        "previous_valid_to_compute": None,
        "previous_world_accel_to_compute": None,
        "forward_entered": False,
        "predict_called": False,
        "output_valid": False,
        "expert_full": False,
        "blend": None,
        "law_skipped": False,
        "action_source": "",
        "torque_source": "zero",
        "torque_fresh": None,
        "shadow_generated": False,
        "policy_kind": None,
        "runtime_state_source": None,
        "runtime_state_reset": None,
        "low_speed_pp_fallback": False,
        "sent_wrench": None,
    }


def control_state_snapshot(prev_valid, world_accel, last_track_sim_time_s):
    """复制控制状态（数值化并 copy），供 tick_audit_v1 的 entry/precommit/after 快照。"""
    accel = np.asarray(world_accel, dtype=float)
    if accel.shape != (3,):
        raise ValueError("world accel must be a 3-vector")
    return {
        "prev_valid": bool(prev_valid),
        "prev_world": [float(accel[0]), float(accel[1]), float(accel[2])],
        "last_track_sim_time_s": (
            None if last_track_sim_time_s is None else float(last_track_sim_time_s)
        ),
    }


def tick_audit_age_before(image_time_s, entry_last_track_sim_time_s):
    age = _elapsed_sim_time_s(image_time_s, entry_last_track_sim_time_s)
    return None if entry_last_track_sim_time_s is None else age


def _parse_set(items):
    overrides = {}
    for item in items:
        if "=" not in item:
            raise SystemExit(f"--set 必须为 KEY=VALUE：{item}")
        key, value = item.split("=", 1)
        try:
            overrides[key] = json.loads(value)
        except json.JSONDecodeError:
            overrides[key] = value
    return overrides


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--version", choices=["v" + VERSION], default="v" + VERSION)
    parser.add_argument("--algo", choices=[DEFAULT_ALGORITHM], default=DEFAULT_ALGORITHM)
    parser.add_argument("--list-versions", action="store_true", help="显示本控制端版本")
    parser.add_argument("--list-models", action="store_true", help="列出随包模型及文件名")
    parser.add_argument(
        "--model", choices=tuple(MODEL_FILES), help=f"选择模型，默认 {DEFAULT_MODEL}"
    )
    parser.add_argument(
        "--mode",
        choices=("hybrid", "model"),
        default="hybrid",
        help="hybrid 为默认混合策略，model 为单模型对照",
    )
    parser.add_argument("--launch-speed", type=float, default=DEFAULTS["launch_speed_mps"])
    parser.add_argument("--launch-yaw", type=float, default=DEFAULTS["launch_yaw_deg"])
    parser.add_argument("--launch-pitch", type=float, default=DEFAULTS["launch_pitch_deg"])
    parser.add_argument("--launch-roll", type=float, default=DEFAULTS["launch_roll_deg"])
    parser.add_argument(
        "--launch-position",
        nargs=3,
        type=float,
        metavar=("X_M", "Y_M", "Z_M"),
        default=DEFAULTS["launch_position_world_m"],
        help="发射点世界坐标；只作为 IMU 航位初值",
    )
    parser.add_argument("--no-csv", action="store_true")
    parser.add_argument(
        "--min-area",
        type=int,
        default=DEFAULTS["min_area_px"],
        help="目标最小像素面积；默认 3。设 1 可允许 26 m 处只有 1 px 的绿灯",
    )
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument(
        "--handshake", action="store_true", help="逐帧握手模式：不发送无帧号的周期零指令"
    )
    parser.add_argument(
        "--set",
        action="append",
        default=[],
        metavar="KEY=VALUE",
        help="覆盖 guidance.DEFAULTS 中的参数，可重复使用；值按 JSON 解析",
    )
    parser.add_argument(
        "--record-features",
        metavar="PATH",
        default=None,
        help="旧版 f00..f23 特征 + 执行/专家动作 CSV（历史兼容）",
    )
    parser.add_argument("--record-tag", default="", help="旧版记录附加标签")
    parser.add_argument(
        "--record-laws", metavar="PATH", default=None, help="旧版七律 CSV（历史兼容）"
    )
    parser.add_argument(
        "--record-v2",
        metavar="DIR",
        default=None,
        help="v2 记录目录：features_v2.csv / laws_v2.csv / telemetry_v2.csv",
    )
    parser.add_argument(
        "--shutdown-file",
        metavar="PATH",
        default=None,
        help="采集器正常关停标记；等待并处理到指定的最终图像帧后退出",
    )
    parser.add_argument("--controller-id", default=None)
    parser.add_argument("--attempt-id", default="1")
    parser.add_argument(
        "--zero-control", action="store_true", help="不计算控制，仅按控制拍发送零指令（无控制对照）"
    )
    parser.add_argument(
        "--port-offset",
        type=int,
        default=0,
        help="UDP 端口偏移（默认 0）；并行分片时使用 10 的倍数",
    )
    args = parser.parse_args(argv)
    if args.list_versions:
        print(f"v{VERSION}  {DEFAULT_ALGORITHM}  {ALGORITHMS[DEFAULT_ALGORITHM]}")
        parser.exit()
    if args.list_models:
        for name, filename in MODEL_FILES.items():
            flag = " (默认)" if name == DEFAULT_MODEL else ""
            print(f"{name:10}  models/{filename}{flag}")
        parser.exit()

    supplied = _parse_set(args.set)
    unknown = set(supplied).difference(DEFAULTS)
    if unknown:
        parser.error(f"未知配置项 {sorted(unknown)}")
    # 保留旧版文件名选择方式，同一次运行只允许一个明确的模型。
    if "neuro_policy_file" in supplied:
        filename = supplied["neuro_policy_file"]
        selected = next((n for n, f in MODEL_FILES.items() if f == filename), None)
        if selected is None:
            parser.error("请选择 --list-models 中的文件名，或通过 --model 指定简称")
        if args.model is not None and args.model != selected:
            parser.error("--model 与 neuro_policy_file 指定了不同的文件")
        args.model = selected
    args.model = args.model or DEFAULT_MODEL
    filename = MODEL_FILES[args.model]
    if not args.zero_control and not (MODEL_DIR / filename).is_file():
        parser.error(f"缺少模型文件 models/{filename}，请完整解压控制端")
    if args.mode == "model":
        if args.zero_control:
            parser.error("--mode model 与 --zero-control 冲突")
        for key, value in MODEL_ONLY.items():
            if key in supplied and supplied[key] != value:
                parser.error(f"--mode model 与 --set {key} 冲突")
        supplied.update(MODEL_ONLY)
    args.overrides = {**supplied, "neuro_policy_file": filename}
    return args


def main():
    args = parse_args()
    run_dir = None
    if not args.no_csv:
        run_dir = Path(__file__).resolve().parent / "logs" / time.strftime("%Y%m%d_%H%M%S")
        try:
            run_dir.mkdir(parents=True, exist_ok=False)
        except FileExistsError:
            print(f"[Log] 日志目录已存在: {run_dir}", flush=True)
            print("[Log] 同一秒内可能已启动过；请稍后重试，或用 --no-csv 关闭日志。", flush=True)
            sys.exit(2)
    if args.record_v2:
        Path(args.record_v2).mkdir(parents=True, exist_ok=False)
    with recording(run_dir, args, VERSION, DETECTION_BACKEND) as journal, ExitStack() as files:
        return _run(args, run_dir, journal, files)


def _run(args, run_dir, journal, files):
    port_offset = int(args.port_offset)
    sensor_port = 18980 + port_offset
    active_port = 18981 + port_offset
    passive_port = 18982 + port_offset

    overrides = {}
    overrides.update(
        {
            "launch_speed_mps": args.launch_speed,
            "launch_yaw_deg": args.launch_yaw,
            "launch_pitch_deg": args.launch_pitch,
            "launch_roll_deg": args.launch_roll,
            "min_area_px": args.min_area,
            "launch_position_world_m": tuple(args.launch_position),
            "look_at_enable": (args.algo == "pure_pursuit"),
        }
    )
    overrides.update(args.overrides)
    if args.record_v2 or args.record_laws:
        overrides["record_laws"] = True
    cfg = dict(DEFAULTS)
    cfg.update(overrides)

    laws_handle = None
    if args.record_laws:
        laws_handle = files.enter_context(open(args.record_laws, "w", encoding="utf-8", newline=""))
        laws_handle.write(
            ",".join([f"l{i}_{axis}" for i in range(7) for axis in "xyz"] + ["time_s", "tag"])
            + "\n"
        )
        laws_handle.flush()

    estimator = VisualInertialEstimator(cfg)
    controller = None
    if not args.zero_control:
        controller = VisualGuidanceController(args.algo, overrides)
    if journal is not None:
        trace = journal.bind_policy(args.algo, controller.cfg if controller is not None else None)
        if controller is not None and args.algo == "neuro":
            controller._policy_reader = trace.load
    controller_id = args.controller_id or args.algo

    record_handle = None
    if args.record_features:
        record_handle = files.enter_context(
            open(args.record_features, "w", encoding="utf-8", newline="")
        )
        header = [f"f{i:02d}" for i in range(24)] + [
            "ax",
            "ay",
            "az",
            "tx",
            "ty",
            "tz",
            "ex",
            "ey",
            "ez",
            "etx",
            "ety",
            "etz",
            "time_s",
            "tag",
        ]
        record_handle.write(",".join(header) + "\n")
        record_handle.flush()
    record_force_scale = max(1e-6, float(cfg["mass_kg_reference"]) * float(cfg["max_accel_mps2"]))
    record_torque_scale = max(1e-9, float(cfg.get("max_torque_nm", 0.004)))

    v2 = None
    runtime_events_handle = None
    tick_audit_handle = None
    if args.record_v2:
        v2_dir = Path(args.record_v2)
        v2 = {}
        for name, columns in (
            ("features_v2.csv", V2_FEATURE_COLUMNS),
            ("laws_v2.csv", V2_LAW_COLUMNS),
            ("telemetry_v2.csv", V2_TELEMETRY_COLUMNS),
        ):
            handle = files.enter_context((v2_dir / name).open("x", encoding="utf-8", newline=""))
            writer = csv.writer(handle)
            writer.writerow(columns)
            handle.flush()
            v2[name] = (handle, writer)
        runtime_events_handle = files.enter_context(
            (v2_dir / "runtime_events.jsonl").open("x", encoding="utf-8")
        )
        tick_audit_handle = files.enter_context(
            (v2_dir / "tick_audit_v1.jsonl").open("x", encoding="utf-8")
        )
        (v2_dir / "schema.json").write_text(
            json.dumps(
                {
                    "schema_version": SCHEMA_VERSION,
                    "features": list(FEATURE_NAMES),
                    "identity": [
                        "scenario_id",
                        "episode_id",
                        "controller_id",
                        "attempt_id",
                        "control_tick",
                        "frame_id",
                        "episode_frame",
                    ],
                    "controller_id": controller_id,
                    "algorithm": args.algo,
                    "version": VERSION,
                    "runtime_events": "runtime_events.jsonl; per-control timing/reset diagnostics",
                    "tick_audit": TICK_AUDIT_SCHEMA,
                    "event_log": journal.link,
                    "effective_controller_config": (
                        controller.cfg if controller is not None else None
                    ),
                },
                ensure_ascii=False,
                indent=2,
            ),
            encoding="utf-8",
        )

    latest_imu = None
    latest_imu_wall = None
    last_image_frame = None
    last_image_wall = None
    last_zero = 0.0
    writer = None
    logfile = None
    last_wrench = None
    last_track_wall = None
    last_track_sim_time = None
    last_sent_frame_id = None
    last_sent_wrench = None
    last_sent_world = np.zeros(3)
    prev_valid = False
    episode_image_count = 0
    control_tick_counter = 0
    current_scenario = ""
    current_episode = ""
    current_attempt = args.attempt_id
    frame_episode_map = {}
    measurement_clock = _MeasurementClock()
    last_status = ""
    pending_reset_reason = None
    shutdown_path = Path(args.shutdown_file) if args.shutdown_file else None
    shutdown = CollectorEnd(shutdown_path) if shutdown_path is not None else None
    shutdown_wait_started = None
    shutdown_notice_logged = False

    def reset_episode_state(reason):
        nonlocal pending_reset_reason
        nonlocal estimator, latest_imu, latest_imu_wall, last_image_frame, last_wrench
        nonlocal last_track_wall, last_track_sim_time
        nonlocal last_sent_frame_id, last_sent_wrench, last_sent_world
        nonlocal prev_valid, episode_image_count, control_tick_counter, frame_episode_map
        estimator = VisualInertialEstimator(cfg)
        if controller is not None:
            controller.reset()
        latest_imu = None
        latest_imu_wall = None
        last_image_frame = None
        last_wrench = None
        last_track_wall = None
        last_track_sim_time = None
        last_sent_frame_id = None
        last_sent_wrench = None
        last_sent_world = np.zeros(3)
        prev_valid = False
        episode_image_count = 0
        control_tick_counter = 0
        frame_episode_map = {}
        pending_reset_reason = str(reason)
        print(f"[Episode] reset ({reason})", flush=True)

    if run_dir is not None:
        (run_dir / "config.json").write_text(
            json.dumps(
                {
                    "version": VERSION,
                    "algorithm": args.algo,
                    "algorithm_name": ALGORITHMS[args.algo],
                    "controller_id": controller_id,
                    "attempt_id": args.attempt_id,
                    "input_topics": [TOPIC_IMAGE, TOPIC_IMU],
                    "forbidden_topics": ["dart/state", "dart/vision_gt"],
                    "detection_backend": DETECTION_BACKEND,
                    "control_hz": 10,
                    "sensor_hz": 30,
                    "event_log": journal.link,
                    "initial_condition_prior": cfg,
                    "effective_controller_config": (
                        controller.cfg if controller is not None else None
                    ),
                    "schema_version": SCHEMA_VERSION,
                    "note": "Initial launch position/speed/attitude are priors; online state uses dart/image pixels + dart/imu only.",
                },
                ensure_ascii=False,
                indent=2,
            ),
            encoding="utf-8",
        )
        logfile = files.enter_context(
            (run_dir / "telemetry.csv").open("w", encoding="utf-8-sig", newline="")
        )
        writer = csv.DictWriter(logfile, fieldnames=list(TELEMETRY_COLUMNS), extrasaction="raise")
        writer.writeheader()
        logfile.flush()

    mode_name = "zero_control" if args.zero_control else f"{args.mode} / {args.model}"
    print(f"[{VERSION}] {mode_name} | inputs: dart/image + dart/imu only", flush=True)
    print(
        f"[Init prior] position={tuple(round(x, 3) for x in args.launch_position)} "
        f"speed={args.launch_speed:.2f} m/s yaw={args.launch_yaw:.2f}° pitch={args.launch_pitch:.2f}°",
        flush=True,
    )
    if run_dir:
        print(f"[CSV] {run_dir}", flush=True)
    if v2 is not None:
        print(f"[V2] {args.record_v2}", flush=True)

    def write_v2_row(
        event,
        image_time,
        episode_frame,
        now,
        wrench,
        status,
        tracking,
        prev_world,
        policy_diag,
        tick_number,
        tick_imu,
    ):
        if v2 is None:
            return
        controller_id_local = controller_id
        ids = [
            current_scenario,
            current_episode,
            controller_id_local,
            current_attempt,
            tick_number,
            event.get("frame_id"),
            episode_frame,
            _fmt(float(image_time)),
            _fmt(tick_imu),
            _fmt(now),
            "1" if tracking else "0",
            status,
            "1" if tracking else "0",
            "1" if prev_valid else "0",
            _fmt(float(prev_world[0])),
            _fmt(float(prev_world[1])),
            _fmt(float(prev_world[2])),
        ]
        feature_values = None
        if controller is not None and tracking and controller.last_features is not None:
            feature_values = [float(v) for v in controller.last_features]
        features = (
            [_fmt(v) for v in feature_values]
            if feature_values is not None
            else [""] * len(FEATURE_NAMES)
        )
        raw = getattr(controller, "last_network_raw", None) if controller is not None else None
        # 旧版 network_called 表示存在缓存。本拍真实调用见 tick_audit_v1 的 predict_called。
        network = [_fmt(float(v)) for v in raw] if raw is not None else [""] * 6
        if controller is not None:
            source = (
                (getattr(controller, "last_action_source", "") or args.algo)
                if tracking
                else ("hold_last" if wrench != ZERO else "zero_command")
            )
        else:
            source = "zero_control"
        network += [
            "1" if raw is not None else "0",
            (
                _fmt(float(getattr(controller, "last_policy_blend", 0.0)))
                if controller is not None
                else "0"
            ),
            source,
        ]
        label = [""] * 6
        label_valid = "0"
        label_source = ""
        if controller is not None and tracking:
            shadow = getattr(controller, "last_shadow_action", None)
            if shadow is not None:
                label = [_fmt(float(v)) for v in shadow] + ["0", "0", "0"]
                label_valid = "1"
                label_source = "v48_shadow_readonly"
            elif args.algo == "ensemble":
                label = [
                    _fmt(float(wrench[0]) / record_force_scale),
                    _fmt(float(wrench[1]) / record_force_scale),
                    _fmt(float(wrench[2]) / record_force_scale),
                    _fmt(float(wrench[3]) / record_torque_scale),
                    _fmt(float(wrench[4]) / record_torque_scale),
                    _fmt(float(wrench[5]) / record_torque_scale),
                ]
                label_valid = "1"
                label_source = "ensemble_executed"
        label += [label_valid, label_source]
        sent_norm = [
            float(wrench[k]) / (record_force_scale if k < 3 else record_torque_scale)
            for k in range(6)
        ]
        sent = [_fmt(v) for v in sent_norm] + [_fmt(float(x)) for x in wrench]
        row = ids + features + network + label + sent
        handle, csv_writer = v2["features_v2.csv"]
        csv_writer.writerow(row)
        handle.flush()
        # laws
        law_values = None
        if (
            controller is not None
            and tracking
            and getattr(controller, "last_laws", None) is not None
        ):
            law_values = controller.last_laws.reshape(-1)
        law_row = ids[:8] + (
            [_fmt(float(v)) for v in law_values] if law_values is not None else [""] * 21
        )
        handle, csv_writer = v2["laws_v2.csv"]
        csv_writer.writerow(law_row)
        handle.flush()
        # telemetry v2
        diag = policy_diag or {}
        telemetry = [
            current_scenario,
            current_episode,
            controller_id_local,
            current_attempt,
            tick_number,
            event.get("frame_id"),
            episode_frame,
            _fmt(float(image_time)),
            _fmt(tick_imu),
            source,
            "1" if tracking else "0",
            status,
        ]
        telemetry += [_fmt(diag.get(k)) for k in DIAG_COLUMNS]
        telemetry += [_fmt(float(x)) for x in wrench]
        handle, csv_writer = v2["telemetry_v2.csv"]
        csv_writer.writerow(telemetry)
        handle.flush()
        return label_source

    try:
        with (
            SensorSubscriber(host=args.host, port=sensor_port) as sub,
            ForcePublisher(host=args.host, channel="active", port=active_port) as pub,
            ForcePublisher(host=args.host, channel="passive", port=passive_port) as passive_zero,
        ):
            pub.send(ZERO)
            passive_zero.send(ZERO)
            try:
                while True:
                    if shutdown is not None:
                        final_frame_id = shutdown.poll(time.monotonic)
                        if final_frame_id is not None:
                            print(
                                f"[Shutdown] orderly stop after final frame {final_frame_id}",
                                flush=True,
                            )
                            break
                    try:
                        event = sub.recv(timeout=0.03)
                    except ConnectionResetError:
                        if shutdown_path is None:
                            raise ConnectionResetError(
                                f"传感 UDP 端口 {sensor_port} 无响应，请先启动 v4.0 仿真端并核对端口偏移。"
                            )
                        if shutdown_wait_started is None:
                            shutdown_wait_started = time.monotonic()
                        if not shutdown_notice_logged:
                            print(
                                "[Shutdown] UDP peer closed; waiting for collector completion marker",
                                flush=True,
                            )
                            shutdown_notice_logged = True
                        if time.monotonic() - shutdown_wait_started > 10.0:
                            raise RuntimeError("timed out waiting for collector shutdown marker")
                        time.sleep(0.02)
                        continue
                    now = time.monotonic()
                    if event is None:
                        if args.handshake:
                            continue
                        if last_image_wall is None or now - last_image_wall > IMAGE_MAX_AGE_S:
                            if now - last_zero > 0.10:
                                pub.send(ZERO)
                                passive_zero.send(ZERO)
                                last_zero = now
                        continue
                    if event.get("topic") == TOPIC_IMU:
                        try:
                            imu_t = checked_seconds(event["time_s"])
                            imu_data = event.get("data", {})
                            if (
                                not math.isfinite(imu_t)
                                or imu_t < 0
                                or not isinstance(imu_data, dict)
                            ):
                                raise ValueError("invalid IMU time or record")
                            action = measurement_clock.inspect(event)
                            if action not in ("new_episode", "next"):
                                print(
                                    f"[imu] {action} frame_id={event.get('frame_id')}", flush=True
                                )
                                continue
                            for field in ("acceleration_body_mps2", "angular_velocity_body_rad_s"):
                                vec = imu_data[field]
                                if (
                                    not isinstance(vec, (list, tuple))
                                    or len(vec) != 3
                                    or not all(math.isfinite(float(x)) for x in vec)
                                ):
                                    raise ValueError("invalid IMU vector")
                            incoming_scenario = str(imu_data.get("scenario_id", "") or "")
                            incoming_episode = (
                                str(imu_data.get("episode_id", "")) if incoming_scenario else ""
                            )
                            incoming_attempt = str(
                                imu_data.get("attempt_id", "") or args.attempt_id
                            )
                            changed = incoming_scenario and (
                                incoming_scenario != current_scenario
                                or incoming_episode != current_episode
                            )
                            if action == "next" and (incoming_scenario, incoming_episode) != (
                                current_scenario,
                                current_episode,
                            ):
                                raise ValueError("conflicting scenario in same sensor episode")
                            priors = {}

                            for cfg_key, data_key in (
                                ("launch_speed_mps", "prior_speed_mps"),
                                ("launch_yaw_deg", "prior_yaw_deg"),
                                ("launch_pitch_deg", "prior_pitch_deg"),
                                ("launch_roll_deg", "prior_roll_deg"),
                            ):
                                if data_key in imu_data:
                                    value = float(imu_data[data_key])
                                    if not math.isfinite(value):
                                        raise ValueError("nonfinite IMU prior")
                                    if abs(float(cfg.get(cfg_key, value)) - value) > 1e-9:
                                        priors[cfg_key] = value
                            cfg.update(priors)
                            if controller is not None:
                                controller.cfg.update(priors)
                            if action == "new_episode" or changed:
                                current_scenario, current_episode = (
                                    incoming_scenario,
                                    incoming_episode,
                                )
                                current_attempt = incoming_attempt
                                reset_episode_state(
                                    f"scenario {current_scenario}"
                                    if incoming_scenario
                                    else f"sensor episode {imu_data['episode_seq']}"
                                )
                            if incoming_scenario:
                                current_attempt = incoming_attempt
                            estimator.update_imu(event)
                            measurement_clock.commit(event)
                            latest_imu = checked_seconds(event["time_s"])
                            latest_imu_wall = now
                            if "episode_frame" in imu_data and event.get("frame_id") is not None:
                                frame_episode_map[int(event["frame_id"])] = int(
                                    imu_data["episode_frame"]
                                )
                                if len(frame_episode_map) > 32:
                                    for key in sorted(frame_episode_map)[:-24]:
                                        frame_episode_map.pop(key, None)
                        except (ValueError, TypeError, KeyError, OverflowError) as exc:
                            if journal:
                                journal.issue("imu_invalid", exc, event.get("frame_id"))
                            print(f"[IMU invalid] {exc}", flush=True)
                        continue
                    if event.get("topic") != TOPIC_IMAGE:
                        continue
                    # Validate before duplicate handling or updating any frame state.
                    try:
                        image_time = checked_seconds(event.get("time_s"))
                    except ValueError as exc:
                        if journal:
                            journal.issue("image_invalid", exc, event.get("frame_id"))
                        if args.handshake:
                            # A missing reply would leave the synchronous peer waiting.
                            raise ValueError(
                                f"invalid image time for frame {event.get('frame_id')}: {exc}"
                            ) from exc
                        print(f"[Image invalid] {exc}", flush=True)
                        continue
                    if not measurement_clock.paired(event):
                        print(
                            f"[image] unmatched_image frame_id={event.get('frame_id')}", flush=True
                        )
                        continue
                    pub.bind_observation(event)
                    if event.get("frame_id") == last_image_frame:
                        print(
                            f"[image] duplicate_image frame_id={event.get('frame_id')}", flush=True
                        )
                        if (
                            args.handshake
                            and last_sent_frame_id == event.get("frame_id")
                            and last_sent_wrench is not None
                        ):
                            pub.send(last_sent_wrench, frame_id=event["frame_id"])
                        continue
                    last_image_frame = event.get("frame_id")
                    last_image_wall = now
                    imu_age_s = (
                        math.inf if latest_imu is None else signed_delta_s(image_time, latest_imu)
                    )
                    tick_imu = latest_imu
                    trace = {"backend_used": "not_run", "backend_reason": None} if journal else None
                    episode_frame = event["episode_frame"]
                    if args.zero_control:
                        obs = None
                        status = "zero_control"
                    elif imu_age_s > IMU_MAX_AGE_SIM_S:
                        obs = None
                        status = "imu_stale"
                    elif abs(imu_age_s) > 0.05:
                        obs = None
                        status = "imu_image_unsynchronised"
                    else:
                        h = int(event["height"])
                        w = int(event["width"])
                        image = np.frombuffer(event["image_rgb"], dtype=np.uint8).reshape(h, w, 3)
                        obs = estimator.observe_image(image, image_time, trace=trace)
                        status = "tracking" if obs is not None else "target_not_detected"
                    if journal:
                        journal.image(trace)
                    control_tick_now = episode_frame % 3 == 0
                    if not control_tick_now:
                        episode_image_count += 1
                        if shutdown is not None:
                            shutdown.consumed(event["frame_id"], current_scenario)
                        continue
                    entry_snapshot = control_state_snapshot(
                        prev_valid, last_sent_world, last_track_sim_time
                    )
                    episode_start_reason = pending_reset_reason
                    last_track_wall = now if obs is not None else last_track_wall
                    last_track_sim_time = image_time if obs is not None else last_track_sim_time
                    wrench = ZERO
                    diag = None
                    tracking = status == "tracking" and not args.zero_control
                    reset_now = False
                    reset_reason = pending_reset_reason
                    pending_reset_reason = None
                    prev_valid_before = bool(prev_valid)
                    last_track_sim_time_before = last_track_sim_time
                    tick_diag = new_tick_diagnostics()
                    tick_diag.update(
                        {
                            "scenario_id": current_scenario,
                            "episode_id": current_episode,
                            "controller_id": controller_id,
                            "attempt_id": current_attempt,
                            "control_tick": control_tick_counter,
                            "frame_id": event.get("frame_id"),
                            "episode_frame": episode_frame,
                            "image_time_s": float(image_time),
                            "status": status,
                            "tracking": bool(tracking),
                            "algorithm": args.algo,
                            "episode_start_reason": episode_start_reason,
                            "entry": entry_snapshot,
                            "age_before_s": tick_audit_age_before(
                                image_time, entry_snapshot["last_track_sim_time_s"]
                            ),
                        }
                    )
                    loss_age_sim_s = _elapsed_sim_time_s(image_time, last_track_sim_time_before)
                    loss_age_wall_s = (
                        (now - last_track_wall) if last_track_wall is not None else math.inf
                    )
                    if status == "imu_stale":
                        pub.send(ZERO, frame_id=event["frame_id"])
                        reset_episode_state("imu_stale")
                        reset_now = True
                        reset_reason = "imu_stale_sim_time"
                        tick_diag["reset_executed"] = True
                        tick_diag["reset_reason"] = "imu_stale_sim_time"
                        tick_diag["action_source"] = "zero_command"
                        wrench = ZERO
                    elif status == "imu_image_unsynchronised":
                        pub.send(ZERO, frame_id=event["frame_id"])
                        if controller is not None:
                            controller.reset()
                        estimator.reset_visual_track()
                        prev_valid = False
                        last_sent_world = np.zeros(3)
                        reset_reason = "imu_image_unsynchronised"
                        tick_diag["reset_executed"] = True
                        tick_diag["reset_reason"] = "imu_image_unsynchronised"
                        tick_diag["action_source"] = "zero_command"
                        wrench = ZERO
                    elif args.zero_control:
                        pub.send(ZERO, frame_id=event["frame_id"])
                        tick_diag["action_source"] = "zero_control"
                        wrench = ZERO
                    elif obs is None:
                        if last_wrench is not None and loss_age_sim_s <= LOSS_HOLD_SIM_S:
                            wrench = last_wrench
                            pub.send(wrench, frame_id=event["frame_id"])
                            tick_diag["action_source"] = "hold_last"
                        else:
                            pub.send(ZERO, frame_id=event["frame_id"])
                            tick_diag["action_source"] = "zero_command"
                            if _target_loss_reset_due(image_time, last_track_sim_time_before):
                                if controller is not None:
                                    controller.reset()
                                prev_valid = False
                                reset_now = True
                                reset_reason = "target_loss_reset_sim_time"
                                tick_diag["reset_executed"] = True
                                tick_diag["reset_reason"] = "target_loss_reset_sim_time"
                        estimator.reset_visual_track()
                        last_sent_wrench = wrench
                        last_sent_frame_id = event["frame_id"]
                    else:
                        tick_diag["previous_valid_to_compute"] = bool(prev_valid)
                        tick_diag["previous_world_accel_to_compute"] = [
                            float(last_sent_world[0]),
                            float(last_sent_world[1]),
                            float(last_sent_world[2]),
                        ]
                        wrench, diag = controller.compute(
                            obs,
                            estimator,
                            image_time,
                            previous_world_accel=last_sent_world,
                            previous_valid=prev_valid,
                            control_tick=control_tick_counter,
                            frame_id=event["frame_id"],
                            episode_frame=episode_frame,
                            diagnostics=tick_diag,
                        )
                        pub.send(wrench, frame_id=event["frame_id"])
                        status = "tracking"
                        last_wrench = wrench
                        last_track_wall = now
                        last_track_sim_time = image_time
                        if writer:
                            row = {key: diag.get(key) for key in DIAG_COLUMNS}
                            row.update(
                                frame_id=event["frame_id"],
                                time_s=event["time_s"],
                                imu_time_s=latest_imu,
                                pixel_u=obs["pixel"][0],
                                pixel_v=obs["pixel"][1],
                                visible=True,
                                status=status,
                                fx_N=wrench[0],
                                fy_N=wrench[1],
                                fz_N=wrench[2],
                            )
                            writer.writerow(row)
                            logfile.flush()
                        if record_handle is not None and controller.last_features is not None:
                            feats = controller.last_features
                            executed = [
                                float(wrench[k])
                                / (record_force_scale if k < 3 else record_torque_scale)
                                for k in range(6)
                            ]
                            shadow = getattr(controller, "last_shadow_action", None)
                            if shadow is None:
                                expert = list(executed)
                            else:
                                expert = [
                                    float(shadow[0]),
                                    float(shadow[1]),
                                    float(shadow[2]),
                                    0.0,
                                    0.0,
                                    0.0,
                                ]
                            values = (
                                [float(v) for v in feats] + executed + expert + [float(image_time)]
                            )
                            record_handle.write(
                                ",".join(f"{v:.6f}" for v in values) + f",{args.record_tag}\n"
                            )
                            record_handle.flush()
                        if (
                            laws_handle is not None
                            and getattr(controller, "last_laws", None) is not None
                        ):
                            scale_law = max(1e-6, float(cfg["max_accel_mps2"]))
                            values = [
                                float(v) / scale_law for v in controller.last_laws.reshape(-1)
                            ]
                            laws_handle.write(
                                ",".join(f"{v:.6f}" for v in values)
                                + f",{float(image_time)},{args.record_tag}\n"
                            )
                            laws_handle.flush()
                    if writer and (obs is None or not tracking):
                        writer.writerow(
                            {
                                "frame_id": event.get("frame_id"),
                                "time_s": event.get("time_s"),
                                "imu_time_s": tick_imu,
                                "visible": False,
                                "status": status,
                            }
                        )
                        logfile.flush()
                    # 记录 v2（包含无跟踪/零指令拍）
                    recorded_label = write_v2_row(
                        event,
                        image_time,
                        episode_frame,
                        now,
                        wrench,
                        status,
                        tracking,
                        last_sent_world,
                        diag,
                        tick_diag["control_tick"],
                        tick_imu,
                    )
                    # 提交最终发送动作，作为下一控制拍的"上一拍"
                    tick_diag["precommit"] = control_state_snapshot(
                        prev_valid, last_sent_world, last_track_sim_time
                    )
                    if reset_now:
                        last_sent_world = np.zeros(3)
                        prev_valid = False
                    elif controller is not None and tracking:
                        last_sent_world = np.asarray(
                            controller.last_sent_world_accel, dtype=float
                        ).copy()
                        prev_valid = True
                    else:
                        last_sent_world = qrot(
                            estimator.q,
                            np.asarray(wrench[:3], dtype=float)
                            / max(float(cfg["mass_kg_reference"]), 1e-9),
                        )
                        prev_valid = status in ("target_not_detected", "zero_control")
                    tick_diag["after"] = control_state_snapshot(
                        prev_valid, last_sent_world, last_track_sim_time
                    )
                    tick_diag["sent_wrench"] = [float(value) for value in wrench]
                    if tick_audit_handle is not None:
                        tick_audit_handle.write(
                            json.dumps(tick_diag, ensure_ascii=False, allow_nan=False) + "\n"
                        )
                        tick_audit_handle.flush()
                    if runtime_events_handle is not None:
                        runtime_event = {
                            "scenario_id": current_scenario,
                            "episode_id": current_episode,
                            "attempt_id": current_attempt,
                            "control_tick": tick_diag["control_tick"],
                            "frame_id": event.get("frame_id"),
                            "episode_frame": episode_frame,
                            "image_time_s": image_time,
                            "latest_imu_time_s": tick_imu,
                            "latest_imu_wall_age_s": (
                                (now - latest_imu_wall) if latest_imu_wall is not None else None
                            ),
                            "wall_monotonic_s": now,
                            "last_track_sim_time_s_before": last_track_sim_time_before,
                            "loss_age_sim_s": (
                                loss_age_sim_s if math.isfinite(loss_age_sim_s) else None
                            ),
                            "loss_age_wall_s": (
                                loss_age_wall_s if math.isfinite(loss_age_wall_s) else None
                            ),
                            "status": status,
                            "reset_reason": reset_reason,
                            "prev_valid_before": prev_valid_before,
                            "prev_valid_after": bool(prev_valid),
                            "sent_wrench": [float(value) for value in wrench],
                        }
                        runtime_events_handle.write(
                            json.dumps(runtime_event, ensure_ascii=False, allow_nan=False) + "\n"
                        )
                        runtime_events_handle.flush()
                    if journal:
                        journal.tick(
                            tick_diag,
                            tick_imu,
                            trace,
                            getattr(controller, "last_network_raw", None) is not None,
                            recorded_label,
                        )
                    pending_reset_reason = None
                    last_sent_frame_id = event["frame_id"]
                    if wrench is not ZERO:
                        last_sent_wrench = wrench
                    elif status in ("target_not_detected", "zero_control"):
                        last_sent_wrench = ZERO
                    if event["frame_id"] % 30 == 0:
                        if obs is None:
                            print(f"[t={event['time_s']:.3f}] {status}; command=0", flush=True)
                        else:
                            print(
                                f"[t={event['time_s']:.3f}] {status} pixel={obs['pixel']} "
                                f"R~{obs['range_m']:.2f}m F={tuple(round(x, 3) for x in wrench[:3])}",
                                flush=True,
                            )
                    episode_image_count += 1
                    control_tick_counter += 1
                    if shutdown is not None:
                        shutdown.consumed(event["frame_id"], current_scenario)
            except KeyboardInterrupt:
                if journal:
                    journal.interrupt()
            finally:
                try:
                    pub.send(ZERO)
                    passive_zero.send(ZERO)
                except OSError:
                    pass
    finally:
        files.close()


if __name__ == "__main__":
    main()
