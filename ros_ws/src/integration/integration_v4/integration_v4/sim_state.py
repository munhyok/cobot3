"""Isaac Sim 타임라인 상태(Play / Pause / Stop)를 ROS 노드가 따라가게 하는 도구 (ROS 의존 없음).

isaac_ws/isaacpjt/M0609/basic/L5_main_loop_*.py 의 메인 루프 패턴을 ROS 노드에 옮긴 것이다.
  - Stop 을 감지해 둔다 -> 다음 Play 때 처음부터 다시 시작
  - Play 중일 때만 명령을 보낸다 (Pause / Stop 중에는 그 자리에서 대기, 시간 제한도 멈춤)

상태는 tools/run_cut_sim.py 가 /sim/state (std_msgs/String, latched) 로 낸다.
한 번도 받지 못했으면 'playing' 으로 본다 (run_cut_sim 없이 띄워도 예전처럼 동작).
"""

import threading
import time
from typing import Callable, Optional

SIM_PLAYING = 'playing'
SIM_PAUSED = 'paused'
SIM_STOPPED = 'stopped'
SIM_STATES = (SIM_PLAYING, SIM_PAUSED, SIM_STOPPED)

EV_NONE, EV_PAUSE, EV_RESUME, EV_STOP, EV_RESTART = (
    'none', 'pause', 'resume', 'stop', 'restart',
)


def transition_event(prev: str, new: str) -> str:
    """이전 상태 -> 새 상태의 의미.

    pause: playing -> paused, resume: paused -> playing,
    stop: (playing | paused) -> stopped, restart: stopped -> playing (처음부터 다시).
    stopped -> paused 는 Isaac 에서 생기지 않지만 생기면 아무 일도 하지 않는다.
    """
    if prev == new:
        return EV_NONE
    if new == SIM_STOPPED:
        return EV_STOP
    if new == SIM_PAUSED:
        return EV_PAUSE if prev == SIM_PLAYING else EV_NONE
    if prev == SIM_PAUSED:
        return EV_RESUME
    return EV_RESTART          # stopped -> playing


class Aborted(Exception):
    """Stop 으로 진행 중인 작업을 그만둘 때."""


class SimGate:
    """시뮬레이션 상태와 '재생 중에만 흐르는 시계'.

    - active_time(): Play 중에만 늘어나는 시간(s). Pause / Stop 동안은 멈춘다.
      시간 제한을 이 시계로 재면 일시정지 동안 시간 초과가 나지 않는다.
    - epoch: Stop 할 때마다 1 씩 는다. 작업 시작 때 epoch 을 잡아 두고 checkpoint 에서 비교하면
      Stop 이후의 낡은 작업을 멈출 수 있다.
    """

    def __init__(self, clock: Callable[[], float] = time.monotonic) -> None:
        self._clock = clock
        self._lock = threading.Lock()
        self._changed = threading.Condition(self._lock)
        self._state = SIM_PLAYING
        self._epoch = 0
        self._active_base = 0.0
        self._play_since: Optional[float] = clock()

    @property
    def state(self) -> str:
        with self._lock:
            return self._state

    @property
    def epoch(self) -> int:
        with self._lock:
            return self._epoch

    def active_time(self) -> float:
        with self._lock:
            return self._active_locked()

    def _active_locked(self) -> float:
        if self._play_since is None:
            return self._active_base
        return self._active_base + (self._clock() - self._play_since)

    def set_state(self, new: str) -> str:
        """새 상태를 반영하고 전이 이벤트를 돌려준다. 모르는 상태는 무시(EV_NONE)."""
        if new not in SIM_STATES:
            return EV_NONE
        with self._lock:
            ev = transition_event(self._state, new)
            if new == SIM_PLAYING and self._play_since is None:
                self._play_since = self._clock()
            elif new != SIM_PLAYING and self._play_since is not None:
                self._active_base = self._active_locked()
                self._play_since = None
            if ev == EV_STOP:
                self._epoch += 1
            self._state = new
            self._changed.notify_all()
            return ev

    def checkpoint(self, epoch: int, poll_s: float = 0.05) -> None:
        """Pause 중이면 Play 될 때까지 기다리고, epoch 이 바뀌었으면(Stop) Aborted."""
        with self._lock:
            while True:
                if self._epoch != epoch or self._state == SIM_STOPPED:
                    raise Aborted()
                if self._state == SIM_PLAYING:
                    return
                self._changed.wait(timeout=poll_s)

    def sleep(self, seconds: float, epoch: int, poll_s: float = 0.02) -> None:
        """재생 시간으로 seconds 만큼 기다린다 (Pause 동안은 세지 않음, Stop 이면 Aborted)."""
        self.checkpoint(epoch)
        end = self.active_time() + max(0.0, seconds)
        while True:
            self.checkpoint(epoch)
            left = end - self.active_time()
            if left <= 0.0:
                return
            time.sleep(min(poll_s, left))


def node_clock(node) -> Callable[[], float]:
    """노드 시계[s] 를 돌려주는 함수. use_sim_time 이면 시뮬레이션 시간, 아니면 실제 시계."""
    clock = node.get_clock()
    return lambda: clock.now().nanoseconds * 1e-9


def sleep_on(clock: Callable[[], float], seconds: float,
             alive: Callable[[], bool] = lambda: True, poll_s: float = 0.005) -> None:
    """clock 기준으로 seconds 만큼 기다린다 (시뮬레이션이 느리면 실제로는 그만큼 더 오래)."""
    end = clock() + max(0.0, float(seconds))
    while alive():
        left = end - clock()
        if left <= 0.0:
            return
        time.sleep(min(poll_s, left))


def wait_clock_started(clock: Callable[[], float], alive: Callable[[], bool] = lambda: True,
                       poll_s: float = 0.02) -> None:
    """시계가 0 보다 커질 때까지 기다린다.

    use_sim_time 노드는 첫 /clock 을 받기 전까지 시각이 0 이다. 그때 잡은 시간 제한은
    /clock 이 오는 순간 한꺼번에 지나가 버리므로, 작업을 시작하기 전에 불러 둔다.
    """
    while alive() and clock() <= 0.0:
        time.sleep(poll_s)
