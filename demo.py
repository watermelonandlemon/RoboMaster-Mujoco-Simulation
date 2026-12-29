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

ROOT = Path(__file__).resolve().parent
PORT_OFFSET = 1060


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


def read_gain(directory):
    """从本回合的生效配置读取增广增益。"""
    schema = json.loads((directory / "schema.json").read_text(encoding="utf-8"))
    if schema["version"] != "4.4" or schema["algorithm"] != "apn":
        raise ValueError("演示需要 v4.4 APN 控制端")
    config = schema.get("effective_controller_config")
    gain = config.get("apn_target_accel_gain") if isinstance(config, dict) else None
    if type(gain) not in (float, int) or not math.isfinite(gain):
        raise ValueError("缺少有效的 APN 增广增益")
    return float(gain)


def read_activity(directory, last_frame):
    """按控制拍统计实际分支。诊断列也会在回退时写入，不能用于计数。"""
    audit = directory / "tick_audit_v1.jsonl"
    ticks = [json.loads(line) for line in audit.read_text(encoding="utf-8").splitlines()]
    expected = range(0, last_frame + 1, 3)
    if [row["frame_id"] for row in ticks] != list(expected):
        raise ValueError("控制拍记录缺失或顺序错误")
    executed = fallback = 0
    for row in ticks:
        if row["algorithm"] != "apn" or type(row["low_speed_pp_fallback"]) is not bool:
            raise ValueError("控制端版本或回退字段异常")
        if row["action_source"] == "law_executed":
            executed += 1
            fallback += int(row["low_speed_pp_fallback"])
        elif row["low_speed_pp_fallback"]:
            raise ValueError("回退标记与执行分支不符")
    return len(ticks), executed, fallback


def stop(process):
    if process.poll() is None:
        process.kill()
    process.wait()


def run(sim, python, out):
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

        # v4.0 natural_hit_table.json 中的一组仿真初值，保留控制端的默认回退逻辑。
        server = start(
            "sim", python, sim / "main.py", "--headless", "--episodes", "1",
            "--speed", "21.0", "--pitch", "19.537621",
            "--target-mode", "random_moving", "--output-dir", "sim",
            "--controller-entry", "active.py", "--controller-version", "v4.4",
            "--controller-algorithm", "apn",
        )
        deadline = time.monotonic() + 60
        while not (out / "sim" / "ready.json").is_file():
            if server.poll() is not None or time.monotonic() >= deadline:
                raise RuntimeError("仿真端未就绪，请检查 sim.log")
            time.sleep(0.05)

        client = start(
            "client", sys.executable, ROOT / "active.py", "--handshake", "--record-v2",
            "client", "--no-csv", "--shutdown-file", marker,
        )
        print("v4.0 + v4.4   正在运行一个随机移动靶回合……", flush=True)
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
        total, executed, fallback = read_activity(out / "client", final)
        gain = read_gain(out / "client")
        note = "（本回合增广项为零）" if gain == 0.0 else ""
        print(f"APN 增广增益 {gain}{note}")
        print(f"共 {total} 个控制拍，执行控制律 {executed} 拍，其中低速回退 {fallback} 拍")
        return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("sim", type=Path, help="已安装依赖的 v4.0 仿真端根目录")
    parser.add_argument("--sim-python", type=Path, help="仿真端 Python，默认使用 v4.0 目录下的 .venv")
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
    try:
        print(run(sim, python, out))
    except (OSError, ValueError, KeyError, RuntimeError, subprocess.TimeoutExpired) as error:
        parser.exit(1, f"演示未完成    {error}\n")


if __name__ == "__main__":
    main()
