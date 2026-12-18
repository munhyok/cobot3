"""frame_io 단독 테스트 (rclpy 없음): 영상 변환, 시각 짝 맞추기, 프레임 버퍼.

    python3 test/test_frame_io.py
    python3 -m pytest test/test_frame_io.py -q
"""

from __future__ import annotations

import sys
import threading
import time
from pathlib import Path

PKG_ROOT = Path(__file__).resolve().parents[1]
if str(PKG_ROOT) not in sys.path:
    sys.path.insert(0, str(PKG_ROOT))

import numpy as np  # noqa: E402

from strawberry_crate.core.crate_measurement import Frame  # noqa: E402
from strawberry_crate.frame_io import (  # noqa: E402
    FrameBuffer,
    PoseStillness,
    StampPairer,
    color_to_rgb,
    depth_to_m,
    encode_depth,
    image_to_array,
)


def test_depth_16uc1_mm_with_row_padding():
    d = np.array([[0, 500, 650], [700, 0, 1]], dtype="<u2")
    padded = np.zeros((2, 4), dtype="<u2")  # step = 8 B (2 B 패딩)
    padded[:, :3] = d
    m = depth_to_m("16UC1", 2, 3, 8, padded.tobytes())
    assert np.isnan(m[0, 0]) and np.isnan(m[1, 1])
    assert np.allclose(m[0, 1:], [0.5, 0.65]) and np.isclose(m[1, 2], 0.001)


def test_depth_32fc1_and_bigendian():
    d = np.array([[0.5, np.nan], [np.inf, -1.0]], dtype=">f4")
    m = depth_to_m("32FC1", 2, 2, 8, d.tobytes(), is_bigendian=True)
    assert np.isclose(m[0, 0], 0.5) and np.isnan(m[0, 1]) and np.isnan(m[1, 0]) and np.isnan(m[1, 1])


def test_encode_depth_round_trip():
    d = np.array([[0.5, np.nan, 0.6543], [0.0, -1.0, 70.0]])
    step, data = encode_depth(d, "16UC1")
    back = depth_to_m("16UC1", 2, 3, step, data)
    assert step == 6 and np.allclose(back[0, [0, 2]], [0.5, 0.654]) and np.isnan(back[[0, 1, 1], [1, 0, 1]]).all()
    assert np.isclose(back[1, 2], 65.535)  # 16비트 상한에서 잘림
    step, data = encode_depth(d, "32FC1")
    back = depth_to_m("32FC1", 2, 3, step, data)
    assert step == 12 and np.isclose(back[0, 2], 0.6543, atol=1e-6) and np.isnan(back[1, 0])
    try:
        encode_depth(d, "rgb8")
    except ValueError:
        return
    raise AssertionError("깊이가 아닌 encoding을 받아들임")


def test_color_conversions():
    rgb = np.zeros((2, 3, 3), np.uint8)
    rgb[..., 0] = 200
    rgb[..., 2] = 10
    assert np.array_equal(color_to_rgb("rgb8", 2, 3, 9, rgb.tobytes()), rgb)
    assert np.array_equal(color_to_rgb("bgr8", 2, 3, 9, rgb[..., ::-1].copy().tobytes()), rgb)
    rgba = np.concatenate([rgb[..., ::-1], np.full((2, 3, 1), 255, np.uint8)], axis=-1)
    assert np.array_equal(color_to_rgb("bgra8", 2, 3, 12, rgba.tobytes()), rgb)
    lab = np.array([[1, 2], [3, 4]], dtype="<i4")
    assert np.array_equal(image_to_array("32SC1", 2, 2, 8, lab.tobytes()), lab)


def test_bad_images_rejected():
    for call in (lambda: depth_to_m("rgb8", 1, 1, 3, b"\0\0\0"),
                 lambda: image_to_array("yuv422", 1, 1, 2, b"\0\0"),
                 lambda: image_to_array("16UC1", 2, 2, 4, b"\0" * 6)):
        try:
            call()
        except ValueError:
            continue
        raise AssertionError("잘못된 영상을 받아들임")


def test_stamp_pairer():
    p = StampPairer(slop=0.02, need_rgb=True)
    d, c = np.zeros((2, 2)), np.zeros((2, 2, 3), np.uint8)
    assert p.add("depth", 1.000, d) == []  # 컬러 아직 없음
    out = p.add("rgb", 1.015, c)
    assert len(out) == 1 and out[0].stamp == 1.000 and out[0].rgb is c
    assert p.add("rgb", 2.0, c) == []  # 짝 지을 깊이 없음
    assert p.add("depth", 1.5, d) == []  # slop 밖
    out = p.add("depth", 2.01, d)
    assert len(out) == 1 and out[0].stamp == 2.01
    g = StampPairer(need_rgb=False, need_semantic=True)
    assert g.add("depth", 3.0, d) == []
    out = g.add("semantic", 3.0, np.ones((2, 2), int))
    assert len(out) == 1 and out[0].semantic is not None and out[0].rgb is None


def test_frame_buffer_order_reset_and_timeout():
    b = FrameBuffer(keep=5)
    for i in range(3):
        b.push(Frame(float(i), np.zeros((1, 1))))
    assert [b.next_frame(0.01).stamp for _ in range(2)] == [0.0, 1.0]
    b.reset()
    t0 = time.monotonic()
    assert b.next_frame(0.05) is None and time.monotonic() - t0 >= 0.05
    threading.Timer(0.05, lambda: b.push(Frame(9.0, np.zeros((1, 1))))).start()
    f = b.next_frame(1.0)
    assert f is not None and f.stamp == 9.0


def _pose(x: float = 0.0, yaw_deg: float = 0.0) -> np.ndarray:
    a = np.radians(yaw_deg)
    t = np.eye(4)
    t[:2, :2] = [[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]]
    t[0, 3] = x
    return t


def test_pose_stillness_needs_hold_time():
    s = PoseStillness(tol_m=0.002, tol_deg=0.5, hold_sec=0.3)
    assert not s.update(0.0, _pose())  # 처음 본 자세
    assert not s.update(0.2, _pose(0.001))  # 오차 안이지만 아직 0.3 s가 안 됨
    assert s.update(0.3, _pose(0.001))
    assert s.update(1.0, _pose(-0.001, 0.3))


def test_pose_stillness_restarts_on_motion_or_missing_pose():
    s = PoseStillness(tol_m=0.002, tol_deg=0.5, hold_sec=0.3)
    s.update(0.0, _pose())
    assert s.update(0.5, _pose())
    assert not s.update(0.6, _pose(0.003))  # 3 mm 이동 → 다시 센다
    assert not s.update(0.8, _pose(0.003))
    assert s.update(0.9, _pose(0.003))
    assert not s.update(1.0, _pose(0.003, 0.6))  # 0.6° 회전
    assert s.update(1.3, _pose(0.003, 0.6))
    assert not s.update(1.4, None)  # 자세를 못 읽음
    assert not s.update(1.5, _pose(0.003, 0.6))
    assert s.update(1.8, _pose(0.003, 0.6))


def test_pose_stillness_slow_drift_is_motion():
    """조금씩 계속 움직이면 기준 자세에서 벗어나는 순간 다시 센다 (직전 값이 아니라 기준 자세와 비교)."""
    s = PoseStillness(tol_m=0.002, tol_deg=0.5, hold_sec=0.3)
    still = [s.update(0.1 * i, _pose(0.001 * i)) for i in range(10)]
    assert not any(still)


def _run_all() -> int:
    tests = [(n, f) for n, f in sorted(globals().items()) if n.startswith("test_") and callable(f)]
    failed = 0
    for name, fn in tests:
        try:
            fn()
            print(f"PASS {name}")
        except Exception as e:  # noqa: BLE001
            failed += 1
            print(f"FAIL {name}: {e!r}")
    print(f"\n{len(tests) - failed}/{len(tests)} 통과")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(_run_all())
