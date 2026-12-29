"""演示结果只取自仿真端。单元测试使用本地生成的临时 CSV。"""
import subprocess
import sys
from pathlib import Path

import pytest

import demo


def write_result(directory, hit="True", contact="1.25", frames=2):
    (directory / "truth").mkdir()
    (directory / "summary.csv").write_text(
        "target_mode,hit,contact_time_s,sim_time_s,image_frames\n"
        f"random_moving,{hit},{contact},1.25,{frames}\n",
        encoding="utf-8-sig",
    )
    (directory / "truth" / "episode_001.csv").write_text(
        "frame_id\n0\n1\n", encoding="utf-8-sig"
    )


def test_hit_uses_reported_time(tmp_path):
    write_result(tmp_path)
    assert demo.load_result(tmp_path) == (1, "命中 HIT    首次接触 1.2500 s")


def test_miss(tmp_path):
    write_result(tmp_path, hit="False", contact="")
    assert demo.load_result(tmp_path) == (1, "未命中 MISS")


@pytest.mark.parametrize("values", [
    {"hit": ""}, {"frames": 3}, {"contact": "NaN"}, {"contact": "1.5"},
])
def test_bad_result_is_rejected(tmp_path, values):
    write_result(tmp_path, **values)
    with pytest.raises(ValueError):
        demo.load_result(tmp_path)


def test_missing_simulator(tmp_path):
    result = subprocess.run(
        [sys.executable, "-X", "utf8", str(Path(demo.__file__)), str(tmp_path)],
        capture_output=True, encoding="utf-8", timeout=15,
    )
    assert result.returncode == 2
    assert "model.xml" in result.stderr
