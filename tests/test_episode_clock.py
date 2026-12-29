"""Offline clock tests. No model is loaded and no UDP port is opened."""
from pathlib import Path
import math
import sys
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import headless as sim


@pytest.mark.parametrize("seconds,expected", [
    (0.1, 500), (0.2968, 1484), (0.501, 2505), (0.51, 2550),
    (0.91, 4550), (10., 50000), (0.510001, 2551),
    (math.nextafter(0.51, math.inf), 2551),
    (math.nextafter(0.51, 0.), 2550),
])
def test_end_on_first_whole_step_at_or_after_requested_time(seconds, expected):
    assert sim.episode_steps(seconds, 0.0002) == expected


def test_non_default_timestep():
    assert sim.episode_steps(0.3, 0.1) == 3
    assert sim.episode_steps(0.30001, 0.1) == 4
    assert sim.episode_steps(0.001, 0.01) == 1


@pytest.mark.parametrize("bad", [0, -0.1, math.inf, math.nan, True, None])
def test_invalid_clock_values(bad):
    with pytest.raises(ValueError):
        sim.episode_steps(bad, 0.0002)
    with pytest.raises(ValueError):
        sim.episode_steps(1., bad)


def test_full_decimal_grid():
    for n in range(500, 50001):
        assert sim.episode_steps(n / 5000, 0.0002) == n


def test_invalid_second_scenario_rejected_before_creating_output(tmp_path):
    import json
    base = dict(scenario_id="test", episode_id=1, attempt_id="run", speed_mps=0,
                pitch_deg=0, yaw_deg=0, roll_deg=0, target={}, sensor_seed=1,
                controller_prior={}, max_time=0.51)
    path = tmp_path / "input.jsonl"
    path.write_text(json.dumps(base) + "\n" + json.dumps(dict(base, episode_id=2, max_time=-1)), encoding="utf-8")
    out = tmp_path / "out"
    args = sim.build_parser().parse_args(["--output-dir", str(out), "--scenarios", str(path)])
    with pytest.raises(ValueError, match="max_time"):
        sim.HeadlessBatchSimulator(args)
    assert not out.exists()
