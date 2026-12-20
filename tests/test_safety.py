"""The bench limits must refuse everything outside the agreed range."""

import pytest

from bench import safety


def test_allowed_values_pass():
    safety.check_speed_acc(300, 1)
    safety.check_speed_acc(1, 100)
    safety.check_target(1000, 1000 + 32768)
    safety.check_target(1000, 1000 - 32768)
    safety.check_stop_acc(0)
    safety.check_run_time(3.0)
    assert safety.inside_window(0, -32768)


@pytest.mark.parametrize("speed, acc", [(301, 10), (0, 10), (-5, 10), (100, 0), (100, 101)])
def test_speed_and_acc_limits(speed, acc):
    with pytest.raises(safety.LimitError):
        safety.check_speed_acc(speed, acc)


@pytest.mark.parametrize("target", [1000 + 32769, 1000 - 32769])
def test_position_window(target):
    with pytest.raises(safety.LimitError):
        safety.check_target(1000, target)
    assert not safety.inside_window(1000, target)


@pytest.mark.parametrize("seconds", [0, -1, 3.01])
def test_run_time_limit(seconds):
    with pytest.raises(safety.LimitError):
        safety.check_run_time(seconds)


@pytest.mark.parametrize("acc", [-1, 101])
def test_stop_acc_limit(acc):
    with pytest.raises(safety.LimitError):
        safety.check_stop_acc(acc)


def test_wider_limits_are_per_call_and_leave_the_default_alone():
    wide = safety.Limits(max_speed=3000, window_counts=10_000_000, max_speed_run_s=60)
    safety.check_speed_acc(3000, 100, wide)
    safety.check_target(0, 9_000_000, wide)
    safety.check_run_time(60, wide)
    assert safety.inside_window(0, -9_000_000, wide)
    with pytest.raises(safety.LimitError):
        safety.check_speed_acc(3001, 100, wide)
    with pytest.raises(safety.LimitError):
        safety.check_speed_acc(3000, 101, wide)  # acc was not widened
    with pytest.raises(safety.LimitError):
        safety.check_speed_acc(301, 10)  # the default is unchanged


def test_absolute_range_for_a_rig_with_end_stops():
    """lowest/highest bound the position itself, whatever the start was."""
    rig = safety.Limits(lowest=200, highest=12000)
    safety.check_target(5000, 200, rig)
    safety.check_target(5000, 12000, rig)
    for target in (199, 12001, -1):
        with pytest.raises(safety.LimitError):
            safety.check_target(5000, target, rig)
    assert safety.inside_window(5000, 6000, rig)
    assert not safety.inside_window(5000, 12001, rig)
    assert not safety.inside_window(5000, 199, rig)
