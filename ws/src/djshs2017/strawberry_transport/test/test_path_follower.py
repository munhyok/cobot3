"""path_follower 단독 테스트 (차동 구동 모델).  python3 test/test_path_follower.py"""

import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

from _common import DiffDriveModel, run_all  # noqa: E402
from strawberry_transport.core.path_follower import DriveLeg, FollowConfig, TurnInPlace  # noqa: E402
from strawberry_transport.core.road_graph import wrap  # noqa: E402

DT = 1 / 60


def drive(leg, pose, tau=0.05, max_s=120.0):
    m, t, worst, vmax, hist = DiffDriveModel(pose, tau), 0.0, 0.0, 0.0, []
    while not leg.done and t < max_s:
        v, w = leg.step(m.pose, m.v, DT)
        m.step(v, w, DT)
        t += DT
        worst, vmax = max(worst, abs(leg.errors(m.pose)[1])), max(vmax, abs(m.v))
        hist.append((leg.length - leg.errors(m.pose)[0], m.v))
    return m, t, worst, vmax, hist


def test_drive_forward_converges_to_line():
    for tau in (0.05, 0.2):
        leg = DriveLeg((1.0, 2.0), (1.0, 5.0), v_max=0.5)  # +y 방향 3 m
        m, t, worst, vmax, _ = drive(leg, (1.0 - 0.05, 2.0, math.pi / 2 + math.radians(4)), tau)
        rem, lat, herr = leg.errors(m.pose)
        assert leg.done and abs(rem) < 0.01 and abs(lat) < 0.002 and abs(herr) < math.radians(0.3), (tau, rem, lat, herr)
        assert worst < 0.055 and 0.45 < vmax <= 0.5 + 1e-6 and t < 15.0, (worst, vmax, t)


def test_drive_reverse_converges_to_line():
    leg = DriveLeg((0.0, 0.0), (-2.0, 0.0), reverse=True, v_max=0.3)  # -x 로 가는데 차체는 +x 를 본다
    m, t, worst, vmax, hist = drive(leg, (0.0, 0.04, math.radians(-3)))
    rem, lat, herr = leg.errors(m.pose)
    assert leg.done and abs(rem) < 0.01 and abs(lat) < 0.002 and abs(herr) < math.radians(0.3), (rem, lat, herr)
    assert abs(wrap(m.pose[2])) < math.radians(0.3) and all(v <= 1e-9 for _, v in hist) and worst < 0.045


def test_speed_zones_are_respected():
    leg = DriveLeg((0.0, 0.0), (6.0, 0.0), speed_zones=[(2.0, 0.5), (4.0, 0.3), (6.0, 0.5)])
    _, _, _, _, hist = drive(leg, (0.0, 0.0, 0.0))
    for along, v in hist:
        limit = 0.3 if 2.0 <= along <= 4.0 else 0.5
        assert v <= limit + 0.01, (along, v)
    assert max(v for a, v in hist if a < 1.2) > 0.49 and max(v for a, v in hist if a > 4.5) > 0.49
    assert all(b[1] - a[1] <= 0.5 * DT + 1e-9 for a, b in zip(hist, hist[1:]))  # 가속 한계 0.5 m/s²


def test_done_only_after_robot_really_stops():
    leg = DriveLeg((0.0, 0.0), (1.0, 0.0))
    v, w = leg.step((0.999, 0.0, 0.0), 0.2, DT)  # 목표에 왔지만 아직 0.2 m/s 로 움직인다
    assert (v, w) == (0.0, 0.0) and not leg.done
    for _ in range(30):
        leg.step((0.999, 0.0, 0.0), 0.0, DT)
    assert leg.done


def test_hold_stops_then_resumes():
    leg = DriveLeg((0.0, 0.0), (3.0, 0.0))
    m = DiffDriveModel((0.0, 0.0, 0.0))
    for _ in range(120):
        m.step(*leg.step(m.pose, m.v, DT), DT)
    assert m.v > 0.4
    for _ in range(60):
        m.step(*leg.hold(m.v), DT)
    x_stop = m.pose[0]
    assert abs(m.v) < 1e-3 and not leg.done
    v, _ = leg.step(m.pose, m.v, DT)
    assert 0 < v <= 0.5 * DT + 1e-9  # 다시 0 에서부터 가속한다
    while not leg.done:
        m.step(*leg.step(m.pose, m.v, DT), DT)
    assert m.pose[0] > x_stop and abs(leg.errors(m.pose)[0]) < 0.01


def test_turn_in_place():
    for start, target in ((0.0, math.pi / 2), (math.pi / 2, math.pi), (math.radians(170), math.radians(-100)), (0.3, 0.0)):
        for tau in (0.05, 0.2):
            m, turn, t = DiffDriveModel((1.0, 2.0, start), tau), TurnInPlace(target), 0.0
            direction = math.copysign(1.0, wrap(target - start))
            while not turn.done and t < 30.0:
                v, w = turn.step(m.pose, m.w, DT)
                assert v == 0.0 and abs(w) <= 0.6 + 1e-9 and w * direction >= -0.06  # 가까운 쪽으로 돈다
                m.step(v, w, DT)
                t += DT
            assert turn.done and abs(turn.error(m.pose)) <= math.radians(0.5) + 1e-9, (start, target, tau, turn.error(m.pose))
            assert abs(m.pose[0] - 1.0) < 1e-9 and abs(m.pose[1] - 2.0) < 1e-9 and t < 12.0


def test_rejects_bad_input():
    for call in (lambda: DriveLeg((0, 0), (0, 0)), lambda: FollowConfig(k_v=0.0), lambda: FollowConfig(v_creep=0.0),
                 lambda: FollowConfig(accel=-1.0)):
        try:
            call()
        except ValueError:
            continue
        raise AssertionError("잘못된 입력을 받아들임")


if __name__ == "__main__":
    sys.exit(run_all(globals()))
