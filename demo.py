"""配合单独安装的 v4.0 仿真端，运行一次无窗口随机移动靶演示。"""

import argparse
import csv
import json
import math
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import time
from contextlib import ExitStack

from guidance import ENSEMBLE_PROFILE_NAMES, ENSEMBLE_PROFILES

ROOT = Path(__file__).resolve().parent
PORT_OFFSET = 1060
DEFAULT_TARGET_SEED = 20261215


def load_result(directory):
    with (directory / "summary.csv").open(encoding="utf-8-sig", newline="") as handle:
        summary, = csv.DictReader(handle)
    if summary["target_mode"] != "random_moving" or summary["hit"] not in {"True", "False"}:
        raise ValueError("仿真结果缺少有效的移动靶命中判定")
    with (directory / "truth" / "episode_001.csv").open(encoding="utf-8-sig", newline="") as handle:
        frames = list(csv.DictReader(handle))
    if not frames or len(frames) != int(summary["image_frames"]):
        raise ValueError("仿真帧记录不完整")
    final = int(frames[-1]["frame_id"])
    if summary["hit"] == "False":
        return final, "未命中 MISS"
    contact = float(summary["contact_time_s"])
    if not math.isfinite(contact) or not 0 < contact <= float(summary["sim_time_s"]):
        raise ValueError("命中记录中的接触时间无效")
    return final, f"命中 HIT    首次接触 {contact:.4f} s"


def verify_controller(directory, profile="lazy"):
    """检查本回合实际运行的控制端版本、算法和预设。"""
    schema = json.loads((directory / "schema.json").read_text(encoding="utf-8"))
    if not isinstance(schema, dict) or schema.get("version") != "4.8" or schema.get("algorithm") != "ensemble":
        raise ValueError("演示需要 v4.8 综合制导控制端")
    cfg = schema.get("effective_controller_config")
    if not isinstance(cfg, dict) or cfg.get("ensemble_profile") != profile:
        raise ValueError(f"预设名称与请求的 {profile} 不一致")
    for key, expected in ENSEMBLE_PROFILES[profile].items():
        if cfg.get(key) != expected:
            raise ValueError(f"{profile} 预设参数不一致，检查 {key}")


def read_activity(directory, last_frame):
    """根据逐拍记录统计实际执行综合制导的次数。"""
    audit = directory / "tick_audit_v1.jsonl"
    ticks = [json.loads(line) for line in audit.read_text(encoding="utf-8").splitlines()]
    expected = range(0, last_frame + 1, 3)
    if [row["frame_id"] for row in ticks] != list(expected):
        raise ValueError("控制拍记录缺失或顺序错误")
    executed = 0
    for row in ticks:
        if row["algorithm"] != "ensemble" or row["low_speed_pp_fallback"] is not False:
            raise ValueError("控制端版本或回退字段异常")
        if row["action_source"] == "law_executed":
            executed += 1
    return len(ticks), executed


def stop(process):
    if process.poll() is None:
        process.kill()
    process.wait()


def run(sim, python, out, seed=DEFAULT_TARGET_SEED, profile="lazy"):
    marker = out / "shutdown.json"
    with ExitStack() as stack:
        def start(label, interpreter, entry, *args):
            log = stack.enter_context((out / f"{label}.log").open("xb"))
            process = subprocess.Popen(
                [interpreter, "-X", "utf8", "-u", entry, *args, "--port-offset", str(PORT_OFFSET)],
                cwd=out, stdout=log, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL,
            )
            stack.callback(stop, process)
            return process

        # v4.0 natural_hit_table.json 中的一组仿真初值，五种预设共用同一场景。
        server = start(
            "sim", python, sim / "main.py", "--headless", "--episodes", "1",
            "--speed", "21.0", "--pitch", "19.537621",
            "--target-mode", "random_moving", "--seed", str(seed), "--output-dir", "sim",
            "--controller-entry", "active.py", "--controller-version", "v4.8",
            "--controller-algorithm", "ensemble",
        )
        deadline = time.monotonic() + 60
        while not (out / "sim" / "ready.json").is_file():
            if server.poll() is not None or time.monotonic() >= deadline:
                raise RuntimeError("仿真端未就绪，请检查 sim.log")
            time.sleep(0.05)

        client = start(
            "client", sys.executable, ROOT / "active.py", "--profile", profile, "--handshake", "--record-v2",
            "client", "--no-csv", "--shutdown-file", marker,
        )
        print(f"v4.0 + v4.8 ({profile})   正在运行一个随机移动靶回合……", flush=True)
        deadline = time.monotonic() + 120
        while server.poll() is None:
            if client.poll() is not None:
                raise RuntimeError("控制端提前退出，请检查 client.log")
            if time.monotonic() >= deadline:
                raise TimeoutError("回合超时，请检查 sim.log 和 client.log")
            time.sleep(0.05)
        if server.returncode:
            raise RuntimeError("仿真端异常退出，请检查 sim.log")

        # 只在仿真结束后读取结果。通知控制端处理完最后一帧再关闭日志。
        final, result = load_result(out / "sim")
        temp = out / "shutdown.tmp"
        temp.write_text(json.dumps({"simulator_return_code": 0, "final_frame_id": final}), encoding="utf-8")
        temp.replace(marker)
        if client.wait(timeout=20):
            raise RuntimeError("控制端异常退出，请检查 client.log")
        if "fallback_zero" in (out / "sim.log").read_text(encoding="utf-8"):
            raise RuntimeError("本回合发生握手超时回退，请检查 sim.log")
        total, executed = read_activity(out / "client", final)
        verify_controller(out / "client", profile)
        print(f"共 {total} 个控制拍，执行综合制导 {executed} 拍")
        return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("sim", type=Path, help="已安装依赖的 v4.0 仿真端根目录")
    parser.add_argument("--sim-python", type=Path, help="仿真端 Python，默认使用 v4.0 目录下的 .venv")
    parser.add_argument("--seed", type=int, default=DEFAULT_TARGET_SEED,
                        help="移动靶轨迹随机种子，默认 %(default)s 对应首页动图")
    parser.add_argument("--profile", choices=ENSEMBLE_PROFILE_NAMES, default="lazy",
                        help="综合制导预设，默认 %(default)s")
    args = parser.parse_args()
    sim = args.sim.resolve()
    if not all((sim / name).is_file() for name in ("main.py", "headless.py", "model.xml")):
        parser.error("请指定含 main.py、headless.py 和 model.xml 的 v4.0 目录")
    default = sim / ".venv" / ("Scripts/python.exe" if os.name == "nt" else "bin/python")
    python = (args.sim_python or default).absolute()
    if not python.is_file():
        parser.error("未找到仿真端 Python，请先按 README 安装依赖，或指定 --sim-python")
    runs = ROOT / "runs"
    runs.mkdir(exist_ok=True)
    out = Path(tempfile.mkdtemp(prefix="demo_", dir=runs))
    print(f"演示记录    {out}", flush=True)
    print(f"移动靶种子  {args.seed}", flush=True)
    try:
        print(run(sim, python, out, args.seed, args.profile))
    except (OSError, ValueError, KeyError, RuntimeError, subprocess.TimeoutExpired) as error:
        parser.exit(1, f"演示未完成    {error}\n")


if __name__ == "__main__":
    main()
