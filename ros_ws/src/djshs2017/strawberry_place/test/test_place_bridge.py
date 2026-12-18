"""place_bridge 단독 테스트 (ROS 없이).  python3 test/test_place_bridge.py"""

import sys
import threading
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

import numpy as np  # noqa: E402

from _common import ARM, CRATE_POSE, DEPTH, INNER_X, INNER_Y, harvest_q, run_all  # noqa: E402
from strawberry_place.core.collision_world import CollisionWorld, crate_boxes  # noqa: E402
from strawberry_place.core.error_codes import MOTION_FAILED, PLACEMENT_UNCERTAIN, TF_INVALID  # noqa: E402
from strawberry_place.core.place_sequence import Measurement, PlaceOutcome, PlaceSequence, Reservation  # noqa: E402
from strawberry_place.place_bridge import (  # noqa: E402
    STAGES,
    LastPlaced,
    PoseHolder,
    RequestIds,
    StageTracker,
    TimedExecutor,
    commit_state,
    progress_of,
    result_fields,
    stage_of,
)

FULL = ("RETREAT", "TO_SHOOT", "SHOOT_SETTLE", "MEASURE", "RESERVE:4", "TRANSFER", "SETTLE", "DESCEND_FAST",
        "DESCEND_SLOW", "RELEASE", "ASCEND", "OPEN_FULL", "COMMIT:PLACED")


def test_stage_names_and_progress():
    assert stage_of("RESERVE:3") == "RESERVE" and stage_of("PLAN_FAIL:ARM_IK_FAILED") == "RESERVE"
    assert stage_of("MEASURE_FAIL:CAMERA_INVALID") == "MEASURE" and stage_of("FAIL:DESCEND_SLOW") == "DESCEND"
    assert stage_of("SHOOT_SETTLE") == "TO_SHOOT" and stage_of("COMMIT:PLACED") == "COMMIT" and stage_of("???") == ""
    assert {stage_of(s) for s in FULL} == set(STAGES)  # 실제 단계가 모두 피드백 단계로 바뀐다
    p = [progress_of(s) for s in STAGES]
    assert p == sorted(p) and p[-1] == 1.0 and progress_of("") == 0.0


def test_stage_tracker_reports_changes_only_and_never_goes_back():
    seen = []
    t = StageTracker(lambda stage, prog: seen.append((stage, round(prog, 3))))
    for s in ("RETREAT", "TO_SHOOT", "SHOOT_SETTLE", "MEASURE", "MEASURE", "RESERVE", "TRANSFER", "RESERVE", "TRANSFER"):
        t.enter(s)
    assert [s for s, _ in seen] == ["RETREAT", "TO_SHOOT", "MEASURE", "RESERVE", "TRANSFER", "RESERVE", "TRANSFER"]
    prog = [p for _, p in seen]
    assert prog == sorted(prog)  # 다시 예약해도 진행률은 줄지 않는다


def test_commit_state():
    assert commit_state("PLACED") == "OCCUPIED" and commit_state(PLACEMENT_UNCERTAIN) == "OCCUPIED"
    try:
        commit_state("FAILED")
    except ValueError:
        return
    raise AssertionError("확정할 수 없는 결과를 받아들임")


def test_result_fields_placed():
    out = PlaceOutcome(True, "t1", zone_id=4, opened=True, holding_berry=False, placement_result="PLACED", steps=FULL)
    f = result_fields(out, drop_height=0.042, duration=7.5)
    assert f["success"] and f["status"] == "PLACED" and f["slot_index"] == 4 and f["slot_state"] == "OCCUPIED"
    assert f["drop_height_valid"] and abs(f["drop_height_m"] - 0.042) < 1e-9 and f["arm_clear"]
    assert not f["inside_known"] and not f["holding_berry"] and f["duration_sec"] == 7.5 and not f["blind"]


def test_result_fields_failures():
    # 상자 자세 없음: 팔이 움직이지 않음
    f = result_fields(PlaceOutcome(False, "t", TF_INVALID, "상자 자세 없음"))
    assert f["status"] == "FAILED" and f["slot_index"] == -1 and f["slot_state"] == "" and f["arm_clear"]
    assert f["holding_berry"] and not f["drop_height_valid"]
    # 내려가다 멈춤: 예약은 풀렸고 팔은 상자 안
    steps = FULL[:7] + ("FAIL:DESCEND_FAST",)
    f = result_fields(PlaceOutcome(False, "t", MOTION_FAILED, zone_id=4, steps=steps), drop_height=0.05)
    assert f["status"] == "FAILED" and f["slot_state"] == "RELEASED" and not f["arm_clear"] and f["holding_berry"]
    assert not f["drop_height_valid"]
    # 취소
    f = result_fields(PlaceOutcome(False, "t", MOTION_FAILED, zone_id=4, steps=FULL[:5] + ("FAIL:TRANSFER",)),
                      canceled=True)
    assert f["status"] == "CANCELED" and f["arm_clear"]
    # 벌린 뒤 실패: 딸기는 손에 없다
    steps = FULL[:10] + ("FAIL:ASCEND", "COMMIT:PLACEMENT_UNCERTAIN")
    out = PlaceOutcome(False, "t", PLACEMENT_UNCERTAIN, zone_id=4, opened=True, holding_berry=False, steps=steps)
    f = result_fields(out, drop_height=0.05, canceled=True)
    assert f["status"] == PLACEMENT_UNCERTAIN and f["slot_state"] == "OCCUPIED" and not f["arm_clear"]
    assert not f["holding_berry"] and f["drop_height_valid"]


def test_pose_holder_freshness():
    h = PoseHolder(max_age=0.5)
    assert h.get(0.0) is None
    h.update(10.0, CRATE_POSE)
    assert np.allclose(h.get(10.4), CRATE_POSE) and h.get(10.6) is None
    assert h.get(9.0) is None  # 시계가 뒤로 간 경우 (시뮬레이션 재시작)
    got = h.get(10.1)
    got[0, 3] += 1.0
    assert np.allclose(h.get(10.1), CRATE_POSE)  # 돌려준 값을 바꿔도 보관한 값은 그대로


def test_last_placed_per_robot_and_crate():
    lp = LastPlaced()
    assert lp.peek("robot_a", "c1") == -1
    lp.set("robot_a", "c1", 7)
    lp.set("robot_b", "c9", 2)
    assert lp.peek("robot_a", "c1") == 7 and lp.peek("robot_b", "c9") == 2 and lp.peek("robot_a", "c2") == -1
    lp.set("robot_a", "c2", 3)  # 상자를 바꿈 → 앞 상자 기록은 버린다
    assert lp.peek("robot_a", "c1") == -1 and lp.peek("robot_a", "c2") == 3 and lp.peek("robot_b", "c9") == 2
    lp.clear("robot_a", "c2")
    assert lp.peek("robot_a", "c2") == -1


def test_request_ids_are_unique_within_task():
    r = RequestIds("task-1")
    ids = [r.next("measure"), r.next("reserve"), r.next("reserve"), r.next("commit")]
    assert len(set(ids)) == 4 and all(i.startswith("task-1/") for i in ids)


class _Services:
    def __init__(self):
        self.released, self.committed = [], []

    def crate_pose(self):
        return CRATE_POSE

    def measure(self, task_id):
        return Measurement(True)

    def reserve(self, task_id, allow_blind):
        return Reservation(True, "tok", 7, (0.0, 0.09, 0.012), 0.054, np.pi / 2)

    def release(self, token, unreachable):
        self.released.append((token, unreachable))

    def commit(self, token, result):
        self.committed.append((token, result))


def _world(t):
    return CollisionWorld(ARM, crate_boxes(t, INNER_X, INNER_Y, DEPTH))


def test_timed_executor_runs_whole_sequence_and_reports_steps():
    slept, ends, steps = [], [], []
    ex = TimedExecutor(harvest_q(), time_scale=1.0, on_segment=ends.append, sleep=slept.append)
    sv = _Services()
    out = PlaceSequence(ARM, sv, ex, world_factory=_world, on_step=steps.append).run("t1")
    assert out.success and out.opened and sv.committed == [("tok", "PLACED")], out
    assert sum(slept) > 3.0 and len(ends) == 6  # 후퇴·촬영·이송·하강 2번·상승
    assert np.allclose(ex.current_joints(), ends[-1]) and ex.finger == 0.0
    assert [s for s in steps if s in ("MEASURE", "RESERVE", "COMMIT")] == ["MEASURE", "RESERVE", "COMMIT"]
    assert steps.index("MEASURE") < steps.index("RESERVE") < steps.index("TRANSFER") < steps.index("COMMIT")
    fast = TimedExecutor(harvest_q(), time_scale=0.0, sleep=slept.append)
    n = len(slept)
    assert PlaceSequence(ARM, _Services(), fast, world_factory=_world).run("t2").success and len(slept) == n


def test_timed_executor_cancel_before_release_keeps_berry():
    sv = _Services()
    ex = TimedExecutor(harvest_q(), time_scale=0.0)
    once = [True]

    def cancel_once(step):  # 첫 시도에서만 내려가기 직전에 취소
        if step == "DESCEND_FAST" and once.pop() if once else False:
            ex.cancel()

    seq = PlaceSequence(ARM, sv, ex, world_factory=_world, on_step=cancel_once)
    out = seq.run("t1")
    assert not out.success and not out.opened and out.holding_berry and out.error_code == MOTION_FAILED
    assert sv.released == [("tok", False)] and sv.committed == [] and ex.stopped == 1
    ex.reset()
    assert not ex.canceled and seq.run("t1").success  # 딸기를 쥔 채였으므로 같은 작업을 다시 할 수 있다


def test_timed_executor_cancel_after_release_is_uncertain():
    sv = _Services()
    ex = TimedExecutor(harvest_q(), time_scale=0.0)
    seq = PlaceSequence(ARM, sv, ex, world_factory=_world, on_step=lambda s: ex.cancel() if s == "ASCEND" else None)
    out = seq.run("t1")
    assert not out.success and out.opened and not out.holding_berry and out.error_code == PLACEMENT_UNCERTAIN
    assert sv.committed == [("tok", PLACEMENT_UNCERTAIN)] and sv.released == []
    ex.reset()
    assert seq.run("t1") is out  # 같은 작업을 다시 보내도 두 번 놓지 않는다


def test_timed_executor_cancel_interrupts_long_wait():
    ex = TimedExecutor(harvest_q(), time_scale=1.0)
    threading.Timer(0.1, ex.cancel).start()
    assert ex.move_joints([harvest_q() + 0.1], 30.0) is False  # 30초짜리 구간이 곧 끝난다
    assert np.allclose(ex.current_joints(), harvest_q())


if __name__ == "__main__":
    sys.exit(run_all(globals()))
