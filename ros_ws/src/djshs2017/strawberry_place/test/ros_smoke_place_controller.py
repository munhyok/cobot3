#!/usr/bin/env python3
"""place_controller ROS 단독 시험 (Isaac 없이). pytest가 모으지 않도록 이름이 test_로 시작하지 않는다.

한 프로세스에 가짜 카메라 + 측정 노드 + 구역 장부 노드 + 가짜 상자 위치 + 적재 노드(가짜 팔 실행기)를 띄우고
/harvest/place_berry 액션으로 딸기를 차례로 놓는다. 딸기가 상자에 들어간 것은 가짜 카메라 장면에 딸기를 넣어 흉내 낸다.

필요: ROS 2 Jazzy, strawberry_crate_msgs · strawberry_crate 빌드 후 source
    source /opt/ros/jazzy/setup.bash && source <ws>/install/setup.bash
    python3 test/ros_smoke_place_controller.py
"""

from __future__ import annotations

import sys
import threading
import time
from pathlib import Path

PKG_ROOT = Path(__file__).resolve().parents[1]
CRATE_PKG = PKG_ROOT.parent / "strawberry_crate"
for p in (PKG_ROOT, PKG_ROOT / "test", CRATE_PKG, CRATE_PKG / "scripts"):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

import rclpy  # noqa: E402
from action_msgs.msg import GoalStatus  # noqa: E402
from geometry_msgs.msg import PoseStamped  # noqa: E402
from rclpy.action import ActionClient  # noqa: E402
from rclpy.executors import MultiThreadedExecutor  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.parameter import Parameter  # noqa: E402
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy  # noqa: E402

from _common import crate_pose_long  # noqa: E402
from fake_crate_camera import FakeCrateCamera  # noqa: E402
from strawberry_crate.core.euler import fill_pose_msg  # noqa: E402
from strawberry_crate.nodes.crate_height_mapper import CrateHeightMapper  # noqa: E402
from strawberry_crate.nodes.zone_manager import ZoneManager  # noqa: E402
from strawberry_crate_msgs.action import PlaceBerry  # noqa: E402
from strawberry_crate_msgs.msg import CrateStatus, PlaceResult  # noqa: E402
from strawberry_crate_msgs.srv import MeasureCrate  # noqa: E402
from strawberry_place.nodes.place_controller import PlaceController  # noqa: E402

R, CRATE = "robot_a", "crate-001"


class Client(Node):
    def __init__(self) -> None:
        super().__init__("smoke_place_client")
        self.act = ActionClient(self, PlaceBerry, "/harvest/place_berry")
        self.measure = self.create_client(MeasureCrate, f"/{R}/measure_crate")
        self.pose_pub = self.create_publisher(PoseStamped, f"/{R}/crate_pose_in_arm", 10)
        self.pose = crate_pose_long()  # None이면 발행하지 않는다
        self.create_timer(0.1, self._tick)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.status: list[CrateStatus] = []
        self.results: list[PlaceResult] = []
        self.create_subscription(CrateStatus, f"/{R}/crate_status", self.status.append, latched)
        self.create_subscription(PlaceResult, "/harvest/place_result", self.results.append, 10)

    def _tick(self) -> None:
        if self.pose is None:
            return
        m = PoseStamped()
        m.header.stamp, m.header.frame_id = self.get_clock().now().to_msg(), "m0609_base"
        fill_pose_msg(m.pose, self.pose)
        self.pose_pub.publish(m)

    @staticmethod
    def wait(future, what: str, timeout: float = 60.0):
        t0 = time.monotonic()
        while not future.done():
            if time.monotonic() - t0 > timeout:
                raise TimeoutError(what)
            time.sleep(0.01)
        return future.result()

    def send(self, task_id: str, on_feedback=None, **kw):
        """Goal을 보낸다 → (goal handle, 피드백 단계 목록). 거절이면 handle.accepted = False."""
        goal = PlaceBerry.Goal(session_id="s1", task_id=task_id, berry_id="berry-" + task_id,
                               robot_id=kw.pop("robot_id", R), crate_id=kw.pop("crate_id", CRATE),
                               release_gripper=kw.pop("release_gripper", True))
        stages: list[str] = []

        def fb(msg) -> None:
            stages.append(msg.feedback.current_stage)
            if on_feedback is not None:
                on_feedback(msg.feedback)

        handle = self.wait(self.act.send_goal_async(goal, feedback_callback=fb), f"{task_id} 수락")
        return handle, stages

    def place(self, task_id: str, **kw):
        """보내고 끝까지 기다린다 → (액션 상태, PlaceResult, 피드백 단계 목록)."""
        handle, stages = self.send(task_id, **kw)
        if not handle.accepted:
            return None, None, stages
        res = self.wait(handle.get_result_async(), f"{task_id} 결과")
        return res.status, res.result.result, stages


def main() -> int:
    rclpy.init()
    cam = FakeCrateCamera(namespace=R, parameter_overrides=[Parameter("add_noise", value=False)])
    mapper = CrateHeightMapper(namespace=R, parameter_overrides=[
        Parameter("camera_ns", value="crate_cam"), Parameter("camera_frame", value=f"{R}/fake_camera_optical_frame")])
    zm = ZoneManager(parameter_overrides=[Parameter("robots", value=[R])])
    pc = PlaceController(parameter_overrides=[Parameter("robots", value=[R]), Parameter("time_scale", value=0.05)])
    client = Client()
    nodes = (cam, mapper, zm, pc, client)
    ex = MultiThreadedExecutor(num_threads=10)
    for n in nodes:
        ex.add_node(n)
    threading.Thread(target=ex.spin, daemon=True).start()
    results = []
    book = zm.books[R]

    def check(name, ok, detail=""):
        results.append(bool(ok))
        print(f"{'PASS' if ok else 'FAIL'} {name} {detail}", flush=True)

    def loaded() -> int:
        return book.status().loaded_count

    try:
        assert client.act.wait_for_server(timeout_sec=10.0) and client.measure.wait_for_service(timeout_sec=10.0)
        t0 = time.monotonic()
        while mapper.session is None and time.monotonic() - t0 < 10.0:
            time.sleep(0.05)
        r = client.wait(client.measure.call_async(MeasureCrate.Request(
            reason=MeasureCrate.Request.BASELINE, request_id="t0", crate_id=CRATE, target_zone_index=-1)), "BASELINE")
        check("준비: 빈 상자 BASELINE", r.success, f"{r.error_code} {r.message}")

        # ---- 딸기 3개를 차례로
        placed: list[int] = []
        for i in (1, 2, 3):
            status, res, stages = client.place(f"t{i}")
            ok = status == GoalStatus.STATUS_SUCCEEDED and res.success and res.status == "PLACED"
            if i == 1:
                order = [s for s in ("TO_SHOOT", "MEASURE", "RESERVE", "TRANSFER", "DESCEND", "RELEASE", "ASCEND", "COMMIT")
                         if s in stages]
                check("딸기 1: 놓기 성공, 단계 알림이 순서대로", ok and stages == sorted(stages, key=stages.index)
                      and len(order) == 8 and [s for s in dict.fromkeys(stages) if s != "RETREAT"] == order
                      and res.slot_state == "OCCUPIED" and not res.inside_known and not res.holding_berry
                      and res.arm_clear and res.drop_height_valid and not res.blind
                      and res.crate_snapshot_valid and res.crate_after.loaded_count == 1,
                      f"{res.status} {res.error_code} 구역 {res.slot_index}, 높이 {1000 * res.drop_height_m:.0f} mm, "
                      f"{res.duration_sec:.1f} s, 단계 {list(dict.fromkeys(stages))}")
            else:
                check(f"딸기 {i}: 놓기 성공, 다른 구역", ok and res.slot_index not in placed,
                      f"{res.status} {res.error_code} 구역 {res.slot_index} (앞에 놓은 구역 {placed})")
            placed.append(res.slot_index)
            if i < 3:  # 딸기 3은 상자에 들어가지 않은 것으로 한다 (장면에 넣지 않음)
                cam.set_zones(placed)
                time.sleep(0.3)
        check("딸기 3개 뒤 적재 수 3", loaded() == 3, f"loaded {loaded()}")
        check("/harvest/place_result 3개 발행", len(client.results) == 3 and [m.task_id for m in client.results] == ["t1", "t2", "t3"])

        # ---- 딸기 3은 실제로 안 들어옴 → 딸기 4를 놓으려고 잴 때 드러난다
        status, res, _ = client.place("t4")
        check("딸기 4: 재는 중에 딸기 3이 없는 것을 확인 → 적재 수 3 − 1 + 1 = 3",
              status == GoalStatus.STATUS_SUCCEEDED and res.success and loaded() == 3
              and res.crate_after.loaded_count == 3, f"구역 {res.slot_index}, loaded {loaded()}")
        placed = placed[:2] + [res.slot_index]
        cam.set_zones(placed)
        time.sleep(0.3)

        # ---- 같은 task_id 다시
        n_results = len(client.results)
        status, again, _ = client.place("t1")
        check("같은 task_id 다시 → 앞 결과 그대로, 두 번 놓지 않음",
              status == GoalStatus.STATUS_SUCCEEDED and again.slot_index == client.results[0].slot_index
              and again.header.stamp == client.results[0].header.stamp and loaded() == 3
              and len(client.results) == n_results, f"구역 {again.slot_index}, loaded {loaded()}")

        # ---- 잘못된 Goal
        bad = [client.send("t-bad1", robot_id="robot_c")[0].accepted,
               client.send("t-bad2", release_gripper=False)[0].accepted,
               client.send("", )[0].accepted]
        check("모르는 로봇 · release_gripper=false · 빈 task_id → 거절", bad == [False, False, False], str(bad))

        # ---- 진행 중 두 번째 Goal, 그리고 취소
        pc.executor_arm.time_scale = 1.0  # 실제 속도 (취소할 틈을 만든다)
        h5, stages5 = client.send("t5")
        time.sleep(0.3)
        h6, _ = client.send("t6")
        check("진행 중 두 번째 Goal → 거절", h5.accepted and not h6.accepted)
        t0 = time.monotonic()
        while "TO_SHOOT" not in stages5 and "MEASURE" not in stages5 and time.monotonic() - t0 < 20.0:
            time.sleep(0.02)
        client.wait(h5.cancel_goal_async(), "t5 취소")
        r5 = client.wait(h5.get_result_async(), "t5 결과", 30.0)
        res5 = r5.result.result
        check("놓기 전에 취소 → CANCELED, 딸기를 쥔 채, 적재 수 그대로",
              r5.status == GoalStatus.STATUS_CANCELED and res5.status == "CANCELED" and res5.holding_berry
              and not res5.success and loaded() == 3 and book.status().reserved_count == 0,
              f"{res5.status} {res5.error_code}, 단계 {list(dict.fromkeys(stages5))}, 예약 {book.status().reserved_count}")
        pc.executor_arm.time_scale = 0.05
        status, res, _ = client.place("t5")
        check("취소한 작업을 다시 → 놓기 성공", status == GoalStatus.STATUS_SUCCEEDED and res.success and loaded() == 4,
              f"{res.status} {res.error_code} 구역 {res.slot_index}, loaded {loaded()}")
        placed.append(res.slot_index)
        cam.set_zones(placed)

        # ---- 상자 위치가 끊김
        client.pose = None
        time.sleep(0.8)
        status, res, stages = client.place("t7")
        check("상자 위치 없음 → TF_INVALID, 팔은 움직이지 않음",
              status == GoalStatus.STATUS_ABORTED and res.error_code == "TF_INVALID" and res.status == "FAILED"
              and res.holding_berry and res.slot_index == -1 and (pc.executor_arm.current_joints() == pc._start_q).all()
              and loaded() == 4, f"{res.status} {res.error_code}")
    except Exception as e:  # noqa: BLE001
        import traceback
        traceback.print_exc()
        check("예외 없이 끝남", False, repr(e))
    finally:
        ex.shutdown()
        for n in nodes:
            n.destroy_node()
        rclpy.shutdown()
    failed = results.count(False)
    print(f"\n{len(results) - failed}/{len(results)} 통과")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
