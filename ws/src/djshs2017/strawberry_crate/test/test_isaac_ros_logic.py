"""isaac/crate_ros_bridge.py 순수 함수 단독 테스트 (Isaac·ROS 없이, numpy만).

    python3 test/test_isaac_ros_logic.py      # pytest 없이 실행
    python3 -m pytest test/test_isaac_ros_logic.py -q
"""

from __future__ import annotations

import math
import sys
from pathlib import Path

PKG_ROOT = Path(__file__).resolve().parents[1]
for p in (PKG_ROOT, PKG_ROOT / "isaac"):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

import numpy as np  # noqa: E402

import crate_ros_bridge as B  # noqa: E402
import crate_scene_layout as L  # noqa: E402


def _pose(x=0.0, y=0.0, yaw_deg=0.0) -> np.ndarray:
    c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    t = np.eye(4)
    t[:3, :3] = [[c, -s, 0], [s, c, 0], [0, 0, 1]]
    t[:3, 3] = [x, y, 0.0]
    return t


def test_camera_info_matches_lens():
    _, intr = L.intrinsics_from_cam_cfg(L.read_yaml(L.CONFIG_DIR / "crate_cam.yaml"))
    f = B.camera_info_fields(intr)
    assert (f["width"], f["height"]) == (848, 480)
    k = f["k"]
    assert abs(k[0] - 612.3337640816779) < 1e-6 and k[0] == k[4]  # 수평 69.4°, 정사각 픽셀
    assert (k[2], k[5]) == (423.5, 239.5)  # (W−1)/2, (H−1)/2 — Isaac helper의 424, 240이 아님
    assert f["p"][0] == k[0] and f["p"][2] == k[2] and f["p"][5] == k[4] and f["p"][6] == k[5]
    assert f["p"][3] == 0.0 and f["d"] == [0.0] * 5 and f["distortion_model"] == "plumb_bob"


def test_quaternion_xyzw():
    for yaw in (0.0, 30.0, 90.0, 179.0, -120.0):
        (x, y, z), q = B.pose_fields(_pose(1.0, -2.0, yaw))
        assert (x, y, z) == (1.0, -2.0, 0.0)
        assert np.allclose(q, [0.0, 0.0, math.sin(math.radians(yaw) / 2) * np.sign(math.cos(math.radians(yaw) / 2)),
                               abs(math.cos(math.radians(yaw) / 2))], atol=1e-9)
        assert q[3] >= 0
    # 임의 회전: 쿼터니언 → 행렬 왕복
    rng = np.random.default_rng(0)
    for _ in range(20):
        a = rng.normal(size=3)
        a /= np.linalg.norm(a)
        th = rng.uniform(-math.pi, math.pi)
        k = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
        r = np.eye(3) + math.sin(th) * k + (1 - math.cos(th)) * k @ k
        x, y, z, w = B.matrix_to_quat_xyzw(r)
        r2 = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                       [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                       [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
        assert np.allclose(r, r2, atol=1e-9)


def test_stamp_fields():
    assert B.stamp_fields(0.0) == (0, 0)
    assert B.stamp_fields(12.5) == (12, 500_000_000)
    assert B.stamp_fields(1 / 15 * 3) == (0, 200_000_000)


def test_still_detector():
    dt = 1 / 15
    d = B.StillDetector()
    out = [d.update(i * dt, _pose()) for i in range(12)]
    assert not any(out[:7])  # 0.5 s 기록이 쌓이기 전에는 정지 아님 (7 × 1/15 = 0.47 s)
    assert out[8] and out[-1]
    # 4 mm 이동은 정지, 6 mm는 움직임
    d = B.StillDetector()
    for i in range(10):
        d.update(i * dt, _pose())
    assert d.update(10 * dt, _pose(0.004))
    assert not d.update(11 * dt, _pose(0.006))
    # 0.5 s 지나면 다시 정지
    t = 11 * dt
    res = [d.update(t + (i + 1) * dt, _pose(0.006)) for i in range(10)]
    assert not res[5] and res[-1]
    # 회전 0.2°는 정지, 0.4°는 움직임
    d = B.StillDetector()
    for i in range(10):
        d.update(i * dt, _pose())
    assert d.update(10 * dt, _pose(yaw_deg=0.2))
    assert not d.update(11 * dt, _pose(yaw_deg=0.4))


def test_moved_edge():
    e = B.MovedEdge()
    seq = [False, False, True, True, False, False, True, False]
    fired = [e.update(s) for s in seq]
    assert fired == [False, False, False, False, True, False, False, True]
    e = B.MovedEdge()
    assert e.update(False) is False  # 처음 값은 기준만


def test_topic_names_match_nodes():
    """측정 노드·노이즈 주입 노드가 구독하는 이름과 같아야 한다 (nodes/*.py)."""
    src = {p.name: p.read_text(encoding="utf-8") for p in (PKG_ROOT / "strawberry_crate" / "nodes").glob("*.py")}
    mapper, injector = src["crate_height_mapper.py"], src["depth_noise_injector.py"]
    assert f'"{B.CAMERA_TOPICS["rgb"]}"' in mapper
    assert f'"{B.CAMERA_TOPICS["semantic_segmentation"]}"' in mapper
    assert f'"{B.CAMERA_INFO_TOPIC}"' in mapper
    assert f'"{B.CAMERA_TOPICS["depth"]}"' in injector
    for k in ("mir_stopped", "crate_locked"):
        assert k in mapper
    pose_src = src["crate_pose_provider.py"]
    assert B.GT_TOPIC == "/sim/ground_truth/{name}/pose"
    assert 'f"/sim/ground_truth/{r}/pose"' in pose_src and 'f"/sim/ground_truth/{arm_robot}/pose"' in pose_src


if __name__ == "__main__":
    tests = [(n, f) for n, f in sorted(globals().items()) if n.startswith("test_") and callable(f)]
    failed = 0
    for name, fn in tests:
        try:
            fn()
            print(f"PASS {name}")
        except Exception as e:  # noqa: BLE001
            failed += 1
            print(f"FAIL {name}: {type(e).__name__}: {e}")
    print(f"{len(tests) - failed}/{len(tests)} 통과")
    sys.exit(1 if failed else 0)
