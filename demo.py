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
from collections import Counter
from hashlib import sha256

from guidance import DEFAULTS
from neuro_policies import DEFAULT_MODEL, MODEL_DIR, MODEL_FILES, MODEL_ONLY
from policy_identity import verify_identity

ROOT = Path(__file__).resolve().parent
PORT_OFFSET = 1060
DEFAULT_TARGET_SEED = 20261215


def load_result(directory):
    with (directory / "summary.csv").open(encoding="utf-8-sig", newline="") as handle:
        (summary,) = csv.DictReader(handle)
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


def read_activity(directory, last_frame, model, mode):
    """从本回合逐拍日志验证入口、实际加载的文件以及推理次数。"""

    def metadata(name):
        return json.loads((directory / name).read_text(encoding="utf-8"))

    def records(name):
        path = directory / name
        return [json.loads(line) for line in path.read_text(encoding="utf-8").splitlines()]

    schema = metadata("schema.json")
    if schema.get("version") != "4.9" or schema.get("algorithm") != "neuro":
        raise ValueError("演示需要 v4.9 neuro 控制端")
    cfg = schema.get("effective_controller_config")
    filename = MODEL_FILES[model]
    if not isinstance(cfg, dict) or cfg.get("neuro_policy_file") != filename:
        raise ValueError("模型文件名与本次选择不一致")
    requested = MODEL_ONLY if mode == "model" else DEFAULTS
    if any(cfg.get(key) != requested[key] for key in MODEL_ONLY):
        raise ValueError("控制模式与生效参数不一致")
    ticks = records("tick_audit_v1.jsonl")
    if [t["frame_id"] for t in ticks] != list(range(0, last_frame + 1, 3)):
        raise ValueError("控制拍记录缺失或顺序错误")
    events = records("events_v3.jsonl")
    finish = metadata("finish_v3.json")
    if finish["status"] != "complete" or finish["issues"] or len(events) != len(ticks):
        raise ValueError("回合日志不完整或存在异常")
    for row, event in zip(ticks, events):
        if row["algorithm"] != "neuro":
            raise ValueError("逐拍记录算法与入口不一致")
        for field in ("predict_called", "output_valid"):
            if type(row[field]) is not bool or row[field] is not event[field]:
                raise ValueError(f"逐拍日志与事件记录不符，检查 {field}")
        if row["frame_id"] != event["frame_id"]:
            raise ValueError("事件帧号与控制拍不一致")
    receipt = verify_identity(metadata("run_v3.json"), finish, schema, events, ticks)
    status = receipt["status"]
    if status == "loaded":
        actual = receipt["load"]
        expected = MODEL_DIR / filename
        if (
            Path(actual["path"]).resolve() != expected.resolve()
            or actual["sha256"] != sha256(expected.read_bytes()).hexdigest()
        ):
            raise ValueError("实际加载的模型文件与包内文件不符")
    elif status != "not_loaded":
        raise ValueError(f"模型读取异常，状态为 {status}")
    branches = Counter(t["action_source"] for t in ticks)
    return receipt, branches


def stop(process):
    if process.poll() is None:
        process.kill()
    process.wait()


def run(sim, python, out, seed=DEFAULT_TARGET_SEED, model=DEFAULT_MODEL, mode="hybrid"):
    marker = out / "shutdown.json"
    with ExitStack() as stack:

        def start(label, interpreter, entry, *args):
            log = stack.enter_context((out / f"{label}.log").open("xb"))
            process = subprocess.Popen(
                [interpreter, "-X", "utf8", "-u", entry, *args, "--port-offset", str(PORT_OFFSET)],
                cwd=out,
                stdout=log,
                stderr=subprocess.STDOUT,
                stdin=subprocess.DEVNULL,
            )
            stack.callback(stop, process)
            return process

        # v4.0 natural_hit_table.json 中的一组仿真初值，两种模式使用同一场景。
        server = start(
            "sim",
            python,
            sim / "main.py",
            "--headless",
            "--episodes",
            "1",
            "--speed",
            "21.0",
            "--pitch",
            "19.537621",
            "--target-mode",
            "random_moving",
            "--seed",
            str(seed),
            "--output-dir",
            "sim",
            "--controller-entry",
            "active.py",
            "--controller-version",
            "v4.9",
            "--controller-algorithm",
            "neuro",
        )
        deadline = time.monotonic() + 60
        while not (out / "sim" / "ready.json").is_file():
            if server.poll() is not None or time.monotonic() >= deadline:
                raise RuntimeError("仿真端未就绪，请检查 sim.log")
            time.sleep(0.05)

        client = start(
            "client",
            sys.executable,
            ROOT / "active.py",
            "--mode",
            mode,
            "--model",
            model,
            "--handshake",
            "--record-v2",
            "client",
            "--no-csv",
            "--shutdown-file",
            marker,
        )
        print(f"v4.0 + v4.9 ({mode} / {model})   正在运行一个随机移动靶回合……", flush=True)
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
        temp.write_text(
            json.dumps({"simulator_return_code": 0, "final_frame_id": final}), encoding="utf-8"
        )
        temp.replace(marker)
        if client.wait(timeout=20):
            raise RuntimeError("控制端异常退出，请检查 client.log")
        if "fallback_zero" in (out / "sim.log").read_text(encoding="utf-8"):
            raise RuntimeError("本回合发生握手超时回退，请检查 sim.log")
        receipt, branches = read_activity(out / "client", final, model, mode)
        print(
            f"控制拍 {receipt['completed_ticks']}    模型状态 {receipt['status']}    "
            f"实际调用 {receipt['predict_calls']}    有效输出 {receipt['valid_outputs']}"
        )
        print("实际分支    " + "  ".join(f"{k} × {v}" for k, v in branches.items()))
        if not receipt["predict_calls"]:
            print("本回合没有调用模型，不能将结果归因于模型。")
        return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("sim", type=Path, help="已安装依赖的 v4.0 仿真端根目录")
    parser.add_argument(
        "--sim-python", type=Path, help="仿真端 Python，默认使用 v4.0 目录下的 .venv"
    )
    parser.add_argument(
        "--seed",
        type=int,
        default=DEFAULT_TARGET_SEED,
        help="移动靶轨迹随机种子，默认 %(default)s 对应首页动图",
    )
    parser.add_argument(
        "--mode",
        choices=("hybrid", "model"),
        default="hybrid",
        help="默认混合策略 hybrid 或单模型对照 model",
    )
    parser.add_argument(
        "--model",
        choices=tuple(MODEL_FILES),
        default=DEFAULT_MODEL,
        help="模型简称，默认 %(default)s",
    )
    args = parser.parse_args()
    if not (MODEL_DIR / MODEL_FILES[args.model]).is_file():
        parser.error("模型文件缺失，请完整解压 v4.9 控制端")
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
        print(run(sim, python, out, args.seed, args.model, args.mode))
    except (OSError, ValueError, KeyError, RuntimeError, subprocess.TimeoutExpired) as error:
        parser.exit(1, f"演示未完成    {error}\n")


if __name__ == "__main__":
    main()
