"""Isaac Play / Pause / Stop 따라가기 도구 테스트 (ROS 없음)."""

import threading
import time

import pytest

from integration_v4.sim_state import (
    Aborted,
    EV_NONE,
    EV_PAUSE,
    EV_RESTART,
    EV_RESUME,
    EV_STOP,
    SimGate,
    transition_event,
)


@pytest.mark.parametrize('prev, new, ev', [
    ('playing', 'paused', EV_PAUSE),
    ('paused', 'playing', EV_RESUME),
    ('playing', 'stopped', EV_STOP),
    ('paused', 'stopped', EV_STOP),
    ('stopped', 'playing', EV_RESTART),
    ('stopped', 'paused', EV_NONE),
    ('playing', 'playing', EV_NONE),
])
def test_transition_event(prev, new, ev) -> None:
    assert transition_event(prev, new) == ev


class FakeClock:
    def __init__(self) -> None:
        self.t = 100.0

    def __call__(self) -> float:
        return self.t


def test_active_time_stops_while_paused_or_stopped() -> None:
    clock = FakeClock()
    gate = SimGate(clock)
    clock.t += 2.0
    assert gate.active_time() == pytest.approx(2.0)
    gate.set_state('paused')
    clock.t += 10.0
    assert gate.active_time() == pytest.approx(2.0)      # Pause 동안 안 흐름
    gate.set_state('playing')
    clock.t += 1.0
    assert gate.active_time() == pytest.approx(3.0)
    gate.set_state('stopped')
    clock.t += 5.0
    assert gate.active_time() == pytest.approx(3.0)


def test_unknown_state_is_ignored() -> None:
    gate = SimGate()
    assert gate.set_state('rewinding') == EV_NONE
    assert gate.state == 'playing'


def test_stop_bumps_epoch_and_aborts_checkpoint() -> None:
    gate = SimGate()
    epoch = gate.epoch
    gate.checkpoint(epoch)                       # Play 중: 바로 통과
    assert gate.set_state('stopped') == EV_STOP
    with pytest.raises(Aborted):
        gate.checkpoint(epoch)
    assert gate.set_state('playing') == EV_RESTART
    with pytest.raises(Aborted):                 # Stop 이전 작업은 Play 뒤에도 계속 취소
        gate.checkpoint(epoch)
    gate.checkpoint(gate.epoch)                  # 새 작업은 통과


def test_checkpoint_blocks_while_paused_until_play() -> None:
    gate = SimGate()
    epoch = gate.epoch
    gate.set_state('paused')
    passed = threading.Event()

    def worker() -> None:
        gate.checkpoint(epoch)
        passed.set()

    threading.Thread(target=worker, daemon=True).start()
    assert not passed.wait(0.3)                  # Pause 중에는 대기
    gate.set_state('playing')
    assert passed.wait(1.0)


def test_checkpoint_paused_then_stopped_aborts() -> None:
    gate = SimGate()
    epoch = gate.epoch
    gate.set_state('paused')
    result = []

    def worker() -> None:
        try:
            gate.checkpoint(epoch)
            result.append('passed')
        except Aborted:
            result.append('aborted')

    t = threading.Thread(target=worker, daemon=True)
    t.start()
    time.sleep(0.1)
    gate.set_state('stopped')
    t.join(1.0)
    assert result == ['aborted']


def test_sleep_does_not_count_pause() -> None:
    gate = SimGate()
    epoch = gate.epoch
    done = threading.Event()

    def worker() -> None:
        gate.sleep(0.3, epoch)
        done.set()

    start = time.monotonic()
    threading.Thread(target=worker, daemon=True).start()
    time.sleep(0.1)
    gate.set_state('paused')
    time.sleep(0.5)
    assert not done.is_set()
    gate.set_state('playing')
    assert done.wait(1.0)
    assert time.monotonic() - start >= 0.75      # 재생 0.3 s + Pause 0.5 s


def test_sleep_on_follows_the_given_clock_not_wall_time():
    """대기는 넘겨준 시계로 잰다: 시계가 느리게 가면 그만큼 더 여러 번 기다린다."""
    from integration_v4.sim_state import sleep_on

    ticks = {'n': 0}

    def slow_clock() -> float:
        ticks['n'] += 1
        return ticks['n'] * 0.01          # 읽을 때마다 0.01 s 씩만 흐르는 시계

    sleep_on(slow_clock, 0.1, poll_s=0.0)
    assert ticks['n'] >= 11               # 시작 1 번 + 0.1 s 가 흐를 때까지


def test_sleep_on_stops_when_not_alive():
    from integration_v4.sim_state import sleep_on

    sleep_on(lambda: 0.0, 5.0, alive=lambda: False)   # 멈춘 시계라도 바로 돌아온다


def test_wait_clock_started_returns_once_clock_is_nonzero():
    from integration_v4.sim_state import wait_clock_started

    values = iter([0.0, 0.0, 12.5])
    seen = []

    def clock() -> float:
        seen.append(next(values))
        return seen[-1]

    wait_clock_started(clock, poll_s=0.0)
    assert seen == [0.0, 0.0, 12.5]
