"""place_sequence 단독 테스트 (가짜 서비스·가짜 실행기).  python3 test/test_place_sequence.py"""

import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

import numpy as np  # noqa: E402

from _common import ARM, CRATE_POSE, DEPTH, INNER_X, INNER_Y, Z_LOW, harvest_q, run_all  # noqa: E402
from strawberry_place.core.collision_world import CollisionWorld, crate_boxes  # noqa: E402
from strawberry_place.core.error_codes import ARM_IK_FAILED, MOTION_FAILED, PATH_BLOCKED, PLACEMENT_UNCERTAIN, TF_INVALID  # noqa: E402
from strawberry_place.core.place_sequence import Measurement, PlaceSequence, Reservation  # noqa: E402

Q0 = harvest_q()
YAW = math.pi / 2
NEAR = (0.0, 0.09, 0.012)  # 닿는 구역 (구역 중심 x, y, 구역 최고 높이)
WALL = (0.0, INNER_Y / 2 - 0.030, 0.0)  # 벽에 너무 가까워 벌린 손가락이 닿는 자리 (계획 실패)
APPROACH = ("RETREAT", "TO_SHOOT", "SHOOT_SETTLE")
PLACE = ("TRANSFER", "SETTLE", "DESCEND_FAST", "DESCEND_SLOW", "RELEASE", "ASCEND", "OPEN_FULL")


class FakeServices:
    def __init__(self, points=(NEAR,), poses=None, measure=(True,)):
        self.points, self.next = list(points), 0
        self.poses = list(poses) if poses is not None else None  # crate_pose 호출마다 하나씩
        self.measure_results = list(measure)  # 호출마다 하나씩 (마지막 값 반복). 예외를 넣으면 던진다
        self.released, self.committed, self.measured, self.blind_flags = [], [], [], []

    def crate_pose(self):
        if self.poses is None:
            return CRATE_POSE
        return self.poses.pop(0) if len(self.poses) > 1 else self.poses[0]

    def measure(self, task_id):
        self.measured.append(task_id)
        r = self.measure_results.pop(0) if len(self.measure_results) > 1 else self.measure_results[0]
        if isinstance(r, Exception):
            raise r
        return Measurement(True) if r else Measurement(False, "CAMERA_INVALID", "프레임 없음")

    def reserve(self, task_id, allow_blind):
        self.blind_flags.append(allow_blind)
        if self.next >= len(self.points):
            return Reservation(False, error_code="CRATE_FULL", message="모든 구역이 가득 참")
        i = self.next
        self.next += 1
        x, y, h = self.points[i]
        return Reservation(True, f"tok{i}", i, (x, y, h), h + 0.042, YAW, blind=allow_blind)

    def release(self, token, unreachable):
        self.released.append((token, unreachable))

    def commit(self, token, result):
        self.committed.append((token, result))


class FakeExecutor:
    def __init__(self, fail_at=None):
        self.q = Q0.copy()
        self.fail_at, self.count = fail_at, 0  # fail_at번째 동작(0부터, 기다림 제외)에서 실패
        self.calls, self.stopped, self.finger = [], 0, 1.165  # 줄기를 쥔 각도

    def current_joints(self):
        return self.q

    def _step(self, kind):
        self.calls.append(kind)
        self.count += 1
        return not (self.fail_at is not None and self.count - 1 == self.fail_at)

    def move_joints(self, q_path, duration):
        ok = self._step("joint")
        if ok:
            self.q = np.asarray(q_path[-1]).copy()
        return ok

    def move_linear(self, q_path, duration, tcp_speed):
        ok = self._step("linear")
        if ok:
            self.q = np.asarray(q_path[-1]).copy()
        return ok

    def gripper(self, mode, finger_joint):
        ok = self._step(mode)
        if ok:
            self.finger = finger_joint if mode == "release" else 0.0
        return ok

    def wait(self, seconds):
        self.calls.append("wait")

    def stop(self):
        self.stopped += 1


def _seq(services, executor, **kw):
    world = lambda t: CollisionWorld(ARM, crate_boxes(t, INNER_X, INNER_Y, DEPTH))  # noqa: E731
    return PlaceSequence(ARM, services, executor, world_factory=world, **kw)


def test_normal_run():
    sv, ex = FakeServices(), FakeExecutor()
    out = _seq(sv, ex).run("t1")
    assert out.success and out.opened and not out.holding_berry and out.placement_result == "PLACED" and not out.blind
    assert out.steps == (*APPROACH, "MEASURE", "RESERVE:0", *PLACE, "COMMIT:PLACED"), out.steps
    assert ex.calls == ["linear", "joint", "wait",                      # 후퇴, 촬영 자세, 기다림
                        "joint", "wait", "linear", "linear",            # 이송, 기다림, 2단 하강
                        "release", "wait", "linear", "open", "wait"]    # 조금 벌림, 상승, 완전 개방
    assert sv.measured == ["t1"] and sv.blind_flags == [False]
    assert sv.committed == [("tok0", "PLACED")] and sv.released == [] and ex.stopped == 0
    assert ex.finger == 0.0  # 마지막에는 완전 개방


def test_release_opens_only_to_release_angle_inside_crate():
    sv, ex = FakeServices(), FakeExecutor(fail_at=6)  # ASCEND 실패 → RELEASE까지만 실행된 상태
    _seq(sv, ex).run("t1")
    assert ex.finger == 0.99 and "open" not in ex.calls


def test_measure_happens_at_shoot_pose_before_reserve():
    sv, ex = FakeServices(), FakeExecutor()
    order = []
    orig_measure, orig_reserve = sv.measure, sv.reserve
    sv.measure = lambda t: (order.append(("measure", len(ex.calls))), orig_measure(t))[1]
    sv.reserve = lambda t, b: (order.append(("reserve", len(ex.calls))), orig_reserve(t, b))[1]
    _seq(sv, ex).run("t1")
    assert order == [("measure", 3), ("reserve", 3)]  # 후퇴·촬영 자세·기다림 뒤, 이송 전


def test_measure_failure_retries_then_places_blind():
    sv, ex = FakeServices(measure=(False, True)), FakeExecutor()
    out = _seq(sv, ex).run("t1")  # 한 번 실패 후 다시 재서 성공
    assert out.success and not out.blind and sv.blind_flags == [False] and len(sv.measured) == 2
    assert out.steps[3:5] == ("MEASURE_FAIL:CAMERA_INVALID", "MEASURE")
    for bad in (False, RuntimeError("카메라 없음")):  # 계속 실패 → 측정 없이 순서대로 놓기
        sv, ex = FakeServices(measure=(bad,)), FakeExecutor()
        out = _seq(sv, ex).run("t1")
        assert out.success and out.blind and sv.blind_flags == [True] and len(sv.measured) == 2
        assert sv.committed == [("tok0", "PLACED")]


def test_unplannable_zone_is_released_and_replanned():
    sv, ex = FakeServices([WALL, NEAR]), FakeExecutor()
    out = _seq(sv, ex).run("t1")
    assert out.success and out.zone_id == 1 and out.replans == 1
    assert sv.released == [("tok0", True)] and sv.committed == [("tok1", "PLACED")]
    assert out.steps[4:7] == ("RESERVE:0", f"PLAN_FAIL:{PATH_BLOCKED}", "RESERVE:1")


def test_gives_up_after_max_replans_holding_berry():
    sv, ex = FakeServices([WALL, WALL, WALL, NEAR]), FakeExecutor()
    out = _seq(sv, ex, max_replans=2).run("t1")
    assert not out.success and out.error_code == PATH_BLOCKED and out.holding_berry and not out.opened
    assert len(sv.released) == 3 and all(u for _, u in sv.released) and sv.committed == []
    assert ex.calls == ["linear", "joint", "wait"]  # 촬영 자세까지만 움직였다
    # 닿는 구역이 더 없어 예약이 실패한 경우는 ARM_IK_FAILED
    sv = FakeServices([WALL])
    out = _seq(sv, FakeExecutor()).run("t2")
    assert out.error_code == ARM_IK_FAILED and sv.released == [("tok0", True)]


def test_reserve_failure_passes_code_through():
    sv, ex = FakeServices([]), FakeExecutor()
    out = _seq(sv, ex).run("t1")
    assert not out.success and out.error_code == "CRATE_FULL" and out.holding_berry
    assert ex.calls == ["linear", "joint", "wait"]


def test_no_crate_pose_means_no_motion():
    sv, ex = FakeServices(poses=[None]), FakeExecutor()
    out = _seq(sv, ex).run("t1")
    assert out.error_code == TF_INVALID and ex.calls == [] and sv.next == 0 and sv.measured == []


def test_crate_pose_changes_while_hovering():
    moved = CRATE_POSE.copy()
    moved[1, 3] += 0.03
    for second in (None, moved):
        sv, ex = FakeServices(poses=[CRATE_POSE, second]), FakeExecutor()
        out = _seq(sv, ex).run("t1")
        assert out.error_code == TF_INVALID and out.holding_berry and not out.opened
        assert ex.calls == ["linear", "joint", "wait", "joint", "wait"] and ex.stopped == 1 and ex.finger == 1.165
        assert sv.released == [("tok0", False)] and sv.committed == []
    # 허용 오차 안의 변화는 계속 진행
    small = CRATE_POSE.copy()
    small[1, 3] += 0.004
    assert _seq(FakeServices(poses=[CRATE_POSE, small]), FakeExecutor()).run("t1").success


def test_motion_failure_before_release_keeps_berry():
    for fail_at in (0, 1):  # RETREAT, TO_SHOOT: 예약 전
        sv, ex = FakeServices(), FakeExecutor(fail_at=fail_at)
        out = _seq(sv, ex).run("t1")
        assert out.error_code == MOTION_FAILED and out.holding_berry and sv.next == 0 and ex.stopped == 1
    for fail_at in (2, 3, 4, 5):  # TRANSFER, DESCEND_FAST, DESCEND_SLOW, RELEASE: 예약 후
        sv, ex = FakeServices(), FakeExecutor(fail_at=fail_at)
        out = _seq(sv, ex).run("t1")
        assert out.error_code == MOTION_FAILED and out.holding_berry and not out.opened, fail_at
        assert sv.released == [("tok0", False)] and sv.committed == [] and ex.stopped == 1


def test_failure_after_release_commits_uncertain_and_never_replaces():
    sv, ex = FakeServices([NEAR, NEAR]), FakeExecutor(fail_at=6)  # ASCEND 실패
    seq = _seq(sv, ex)
    out = seq.run("t1")
    assert not out.success and out.error_code == PLACEMENT_UNCERTAIN and out.opened and not out.holding_berry
    assert sv.committed == [("tok0", PLACEMENT_UNCERTAIN)] and sv.released == []
    n = len(ex.calls)
    again = seq.run("t1")  # 같은 작업을 다시 불러도 다시 놓지 않는다
    assert again is out and len(ex.calls) == n and sv.next == 1


def test_second_task_runs_normally():
    sv, ex = FakeServices([NEAR, (-0.09, 0.0, 0.0)]), FakeExecutor()
    seq = _seq(sv, ex)
    assert seq.run("t1").success
    ex.q = Q0.copy()
    out = seq.run("t2")
    assert out.success and out.zone_id == 1 and sv.committed[-1] == ("tok1", "PLACED")
    assert sv.measured == ["t1", "t2"]  # 딸기마다 한 번씩 잰다 (t2의 측정이 t1 딸기 확인도 겸한다)
    assert abs(Z_LOW - 0.042) < 1e-12


if __name__ == "__main__":
    sys.exit(run_all(globals()))
