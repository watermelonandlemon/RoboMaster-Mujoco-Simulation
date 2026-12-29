# -*- coding: utf-8 -*-

import argparse

from mujoco_sim import run_simulation


def main():
    parser = argparse.ArgumentParser(description="RoboMaster 飞镖 MuJoCo 仿真端（v4.0）")
    parser.add_argument("--no-aero", action="store_true",
                        help="关闭内置的飞镖被动气动力（默认开启）")
    parser.add_argument("--ideal-sensors", action="store_true",
                        help="关闭 IMU 零偏、噪声和量化，仅用于对照实验")
    parser.add_argument("--headless", action="store_true",
                        help="使用离屏渲染运行批量实验，需配套 V2 客户端")
    parser.add_argument("--episodes", type=int, default=100,
                        help="--headless 模式下的闭环发射次数，默认 100")
    parser.add_argument("--output-dir",
                        help="--headless 模式下的结果目录；目录必须不存在")
    parser.add_argument("--duration", type=float, default=2.1,
                        help="--headless 模式下每次发射的仿真时长（秒）")
    parser.add_argument("--speed", type=float, default=18.0,
                        help="--headless 模式下的发射速度（m/s）")
    parser.add_argument("--pitch", type=float, default=27.0,
                        help="--headless 模式下的发射俯仰角（°）")
    parser.add_argument("--yaw", type=float, default=-15.25,
                        help="--headless 模式下的发射偏航角（°）")
    parser.add_argument("--roll", type=float, default=0.0,
                        help="--headless 模式下的发射滚转角（°）")
    parser.add_argument("--target-mode",
                        choices=("fixed", "random_fixed", "random_moving", "terminal_moving"),
                        default="random_moving", help="--headless 模式下的靶标运动模式")
    parser.add_argument("--seed", type=int, default=20261215,
                        help="--headless 模式下的靶标轨迹随机种子")
    parser.add_argument("--sensor-seed", type=int, default=20261213,
                        help="--headless 模式下的 IMU 噪声随机种子")
    parser.add_argument("--steps-per-frame", type=int, default=0,
                        help="--headless 每个传感帧推进的物理步数；0 为 30Hz 仿真时钟")
    parser.add_argument("--scenarios", default=None, help="--headless 场景清单 JSONL")
    parser.add_argument("--attempt-id", default="", help="--headless 尝试标识")
    parser.add_argument("--controller-id", default="", help="--headless 控制器标识")
    parser.add_argument("--controller-entry", default="",
                        help="--headless 实际控制器入口路径（仅记录，不参与控制）")
    parser.add_argument("--controller-version", default="",
                        help="--headless 控制器程序包版本（仅记录，不参与控制）")
    parser.add_argument("--controller-algorithm", default="",
                        help="--headless 控制器算法（仅记录，不参与控制）")
    parser.add_argument("--port-offset", type=int, default=0, help="--headless UDP 端口偏移")
    args = parser.parse_args()
    if args.headless:
        if not args.output_dir:
            parser.error("--headless 必须同时提供 --output-dir")
        from headless import main as headless_main
        headless_args = [
            "--episodes", str(args.episodes),
            "--output-dir", args.output_dir,
            "--duration", str(args.duration),
            "--speed", str(args.speed),
            "--pitch", str(args.pitch),
            "--yaw", str(args.yaw),
            "--roll", str(args.roll),
            "--target-mode", args.target_mode,
            "--seed", str(args.seed),
            "--sensor-seed", str(args.sensor_seed),
            "--steps-per-frame", str(args.steps_per_frame),
            "--sensor-mode", "ideal" if args.ideal_sensors else "realistic",
            "--attempt-id", str(args.attempt_id),
            "--controller-id", str(args.controller_id),
            "--controller-entry", str(args.controller_entry),
            "--controller-version", str(args.controller_version),
            "--controller-algorithm", str(args.controller_algorithm),
            "--port-offset", str(args.port_offset),
        ]
        if args.scenarios:
            headless_args.extend(["--scenarios", str(args.scenarios)])
        if args.no_aero:
            headless_args.append("--no-aero")
        raise SystemExit(headless_main(headless_args))
    run_simulation(aero=not args.no_aero,
                   sensor_mode="ideal" if args.ideal_sensors else "realistic")


if __name__ == "__main__":
    main()
