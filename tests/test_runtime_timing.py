# -*- coding: utf-8 -*-
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import active  # noqa: E402


def test_target_loss_reset_uses_simulation_time_threshold():
    assert active._elapsed_sim_time_s(10.10, 10.0) == pytest.approx(0.10)
    assert not active._target_loss_reset_due(10.20, 10.0)
    assert active._target_loss_reset_due(10.2001, 10.0)


def test_target_loss_without_prior_track_resets_immediately():
    assert active._elapsed_sim_time_s(0.1, None) == float("inf")
    assert active._target_loss_reset_due(0.1, None)


def test_simulation_time_rollback_does_not_create_a_negative_loss_age():
    assert active._elapsed_sim_time_s(4.0, 4.1) == 0.0


def test_nonfinite_simulation_timestamp_is_rejected():
    with pytest.raises(ValueError):
        active._elapsed_sim_time_s(float("nan"), 1.0)
