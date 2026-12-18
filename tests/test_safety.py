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
