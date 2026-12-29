"""Regression cases for simulation-clock arithmetic and the two timestamp inputs."""
from decimal import localcontext
import json
import math
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import active  # noqa: E402
sys.path.insert(0, str(Path(__file__).resolve().parent))
import test_entry_telemetry as feed  # noqa: E402


@pytest.mark.parametrize("start,end,expected_s,due", [
    (2, 2.199999999, 0.199999999, False),
    (2, 2.2, 0.2, False),
    (2, 2.200000001, 0.200000001, True),
    (4, 4.2, 0.2, False),
    (4, 4.200001, 0.200001, True),
    (0.03339999999999991, 0.233400000000003, 0.2, False),
    (4.1, 4.0, 0.0, False),
    (0, 0, 0.0, False),
])
def test_age_and_boundary_use_the_same_clock(start, end, expected_s, due):
    assert active._target_loss_reset_due(end, start) is due
    assert active._elapsed_sim_time_s(end, start) == expected_s
    assert active.tick_audit_age_before(end, start) == expected_s


BAD = [float("nan"), float("inf"), -float("inf"), -0.1, True, "2.2", {}, 10**400]


@pytest.mark.parametrize("now", BAD + [None])
@pytest.mark.parametrize("prior", [None, 1.0])
def test_bad_current_time_never_bypasses_validation(now, prior):
    for query in (active._elapsed_sim_time_s, active._target_loss_reset_due,
                  active.tick_audit_age_before):
        with pytest.raises(ValueError):
            query(now, prior)


@pytest.mark.parametrize("prior", BAD)
def test_bad_previous_time_is_not_a_missing_value(prior):
    for query in (active._elapsed_sim_time_s, active._target_loss_reset_due,
                  active.tick_audit_age_before):
        with pytest.raises(ValueError):
            query(2.0, prior)


def test_valid_missing_history_retains_distinct_log_semantics():
    assert active._elapsed_sim_time_s(0.0, None) == math.inf
    assert active._target_loss_reset_due(0.0, None)
    assert active.tick_audit_age_before(0.0, None) is None


def _events(script, *options):
    # Substitute only the transport. All times go through the actual main loop.
    with feed._tempdir() as root:
        dest = root / "v2"
        result = feed._run(root, script, argv=["active.py", "--no-csv", "--record-v2", str(dest), *options])
        assert result["system_exit"] is None
        rows = (dest / "runtime_events.jsonl").read_text(encoding="utf-8").splitlines()
        return result["exception"], [json.loads(line) for line in rows]


@pytest.mark.parametrize("imu,image,status", [
    (0.5, 0.55, "target_not_detected"),
    (0.55, 0.5, "target_not_detected"),
    (0.5, 0.550000001, "imu_image_unsynchronised"),
    (0.550000001, 0.5, "imu_image_unsynchronised"),
    (1.0, 1.3, "imu_image_unsynchronised"),
    (1.0, 1.300000001, "imu_stale"),
    (1.3, 1.0, "imu_image_unsynchronised"),
])
def test_signed_age_and_absolute_sensor_skew_have_distinct_boundaries(imu, image, status):
    # The legacy age calculation is preserved. V2 filters unequal instants
    # before this fallback. Keep identity fields equal so only time can differ.
    lag = active.signed_delta_s(image, imu)
    expected = ("imu_stale" if lag > active.IMU_MAX_AGE_SIM_S else
                "imu_image_unsynchronised" if abs(lag) > 0.05 else "target_not_detected")
    assert expected == status
    wrong = feed._image_event(image, False)
    wrong.update(frame_id=1, episode_frame=0)
    sample = feed._imu_event(imu)
    sample["frame_id"] = 1
    sample["data"]["episode_frame"] = 0
    correct = dict(wrong, time_s=imu)
    failure, rows = _events([sample, wrong, correct])
    assert failure is None
    assert [(r["image_time_s"], r["status"]) for r in rows] == [(imu, "target_not_detected")]


@pytest.mark.parametrize("bad", BAD + [None])
def test_invalid_image_does_not_consume_frame_id(bad):
    failure, rows = _events([feed._imu_event(0.3), feed._image_event(bad, False),
                             feed._image_event(0.3, False)], "--zero-control")
    assert failure is None
    assert [(r["frame_id"], r["image_time_s"], r["control_tick"]) for r in rows] == [(1, 0.3, 0)]


def test_missing_image_time_does_not_consume_frame_id():
    broken = feed._image_event(0.0, False)
    del broken["time_s"]
    failure, rows = _events([feed._imu_event(0.3), broken, feed._image_event(0.3, False)], "--zero-control")
    assert failure is None
    assert [r["image_time_s"] for r in rows] == [0.3]


@pytest.mark.parametrize("bad", BAD + [None])
def test_invalid_imu_does_not_change_last_sample_or_episode(bad):
    broken = feed._imu_event(bad)
    broken["data"]["scenario_id"] = "bad-imu"
    failure, rows = _events([feed._imu_event(0.4), broken,
                             feed._image_event(0.4, False)], "--zero-control")
    assert failure is None
    assert len(rows) == 1
    assert rows[0]["scenario_id"] != "bad-imu"
    assert rows[0]["latest_imu_time_s"] == 0.4


def test_invalid_synchronous_image_fails_explicitly_without_a_tick():
    failure, rows = _events([feed._image_event(float("nan"), False)],
                            "--handshake", "--zero-control")
    assert failure is not None and failure.startswith("ValueError:")
    assert rows == []


@pytest.mark.parametrize("next_imu,rollback", [
    (1.099999991, False), (1.099999990, False), (1.099999989, True),
])
def test_imu_rollback_tolerance_is_strict(next_imu, rollback):
    # Even a one-nanosecond regression cannot create an episode in V2.
    # Keep the historical 10 ns boundary as an arithmetic check only.
    assert (active.signed_delta_s(1.1, next_imu) > 1e-8) is rollback
    back = feed._imu_event(next_imu)
    back["frame_id"] = 2
    back["data"]["episode_frame"] = 1
    failure, rows = _events([feed._imu_event(1.1), back,
                             feed._image_event(1.1, False)], "--zero-control")
    assert failure is None
    assert len(rows) == 1 and rows[0]["latest_imu_time_s"] == 1.1
    assert rows[0]["reset_reason"] == "sensor episode 1"


def test_synchronous_bad_duplicate_is_rejected_before_resend():
    failure, rows = _events([feed._imu_event(0.2), feed._image_event(0.2, False), feed._image_event(float("inf"), False)],
                            "--zero-control", "--handshake")
    assert failure is not None and failure.startswith("ValueError:")
    assert [r["image_time_s"] for r in rows] == [0.2]


def test_boundary_is_independent_of_process_decimal_precision():
    with localcontext() as settings:
        settings.prec = 6
        assert active._target_loss_reset_due(2.200000001, 2.0)
        assert not active._target_loss_reset_due(2.2, 2.0)
        assert active._elapsed_sim_time_s(2.199999999, 2.0) == 0.199999999


@pytest.mark.parametrize("now, prior, expected", [
    (0.0000000005, 0.0, 0.0),
    (0.0000000015, 0.0, 0.000000002),
    (2.2000000005, 2.0, 0.2),
    (2.2000000015, 2.0, 0.200000002),
    (2.2000000006, 2.0000000004, 0.200000001),
    (86400.2, 86400.0, 0.2),
])
def test_endpoint_nanoseconds_round_half_to_even(now, prior, expected):
    assert active._elapsed_sim_time_s(now, prior) == expected
