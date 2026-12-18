"""ROS 영상 메시지 내용 → numpy, 컬러·깊이 짝 맞추기, 프레임 버퍼 (rclpy 없이 테스트 가능).

    image_to_array : sensor_msgs/Image 필드(encoding, height, width, step, is_bigendian, data) → numpy
    depth_to_m     : 깊이 영상 → m (16UC1 = mm × depth_scale, 32FC1 = m). 0·NaN·inf → NaN (v3 1.2 규칙)
    color_to_rgb   : rgb8 / bgr8 / rgba8 / bgra8 → (H, W, 3) uint8 RGB
    encode_depth   : m 깊이 → 16UC1(mm, 무효 = 0) 또는 32FC1(m, 무효 = NaN) 바이트 (노이즈 주입 후 다시 발행)
    StampPairer    : 깊이마다 시각이 가장 가까운 컬러(·의미 분할)를 slop 안에서 찾아 Frame을 만든다
    FrameBuffer    : 짝이 맞은 Frame을 쌓아 두고, 측정 쪽이 "다음 새 프레임"을 기다려 가져간다
    PoseStillness  : 카메라 자세(4×4)를 차례로 받아, 일정 시간 동안 움직이지 않았는지 판정한다 (팔 정지)
"""

from __future__ import annotations

import threading
import time
from collections import deque
from typing import Any

import numpy as np

from .core.crate_measurement import Frame

_DTYPES = {
    "mono8": "u1", "8UC1": "u1", "mono16": "u2", "16UC1": "u2", "16SC1": "i2",
    "32SC1": "i4", "32UC1": "u4", "32FC1": "f4", "64FC1": "f8",
    "rgb8": "u1", "bgr8": "u1", "rgba8": "u1", "bgra8": "u1", "8UC3": "u1", "8UC4": "u1",
}
_CHANNELS = {"rgb8": 3, "bgr8": 3, "8UC3": 3, "rgba8": 4, "bgra8": 4, "8UC4": 4}


def image_to_array(encoding: str, height: int, width: int, step: int, data: Any,
                   is_bigendian: bool = False) -> np.ndarray:
    """(H, W) 또는 (H, W, C). 줄 끝 패딩(step)을 잘라낸다. 결과는 복사본."""
    if encoding not in _DTYPES:
        raise ValueError(f"지원하지 않는 영상 encoding: {encoding}")
    dt = np.dtype(_DTYPES[encoding]).newbyteorder(">" if is_bigendian else "<")
    ch = _CHANNELS.get(encoding, 1)
    raw = np.frombuffer(bytes(data) if not isinstance(data, (bytes, bytearray, memoryview)) else data, dtype=np.uint8)
    if raw.size < step * height or step < width * ch * dt.itemsize:
        raise ValueError(f"영상 크기 불일치: data {raw.size} B, step {step}, {width}×{height}×{ch}×{dt.itemsize}")
    rows = raw[: step * height].reshape(height, step)[:, : width * ch * dt.itemsize]
    arr = np.ascontiguousarray(rows).view(dt).reshape(height, width, ch) if ch > 1 else \
        np.ascontiguousarray(rows).view(dt).reshape(height, width)
    return arr.astype(dt.newbyteorder("="), copy=True)


def depth_to_m(encoding: str, height: int, width: int, step: int, data: Any,
               depth_scale: float = 0.001, is_bigendian: bool = False) -> np.ndarray:
    a = image_to_array(encoding, height, width, step, data, is_bigendian)
    if encoding in ("16UC1", "mono16"):
        d = a.astype(np.float64) * depth_scale
    elif encoding in ("32FC1", "64FC1"):
        d = a.astype(np.float64)
    else:
        raise ValueError(f"깊이 encoding은 16UC1 또는 32FC1: {encoding}")
    d[~np.isfinite(d) | (d <= 0)] = np.nan
    return d


def encode_depth(depth_m: np.ndarray, encoding: str, depth_scale: float = 0.001) -> tuple[int, bytes]:
    """(step, data). 리틀 엔디언. 16UC1은 반올림·0~65535로 자르고 무효(NaN·0 이하)는 0."""
    d = np.asarray(depth_m, dtype=np.float64)
    if d.ndim != 2:
        raise ValueError(f"깊이 영상은 2차원이어야 함: {d.shape}")
    bad = ~np.isfinite(d) | (d <= 0)
    if encoding in ("16UC1", "mono16"):
        raw = np.where(bad, 0.0, np.round(d / depth_scale)).clip(0, 65535).astype("<u2")
    elif encoding == "32FC1":
        raw = np.where(bad, np.nan, d).astype("<f4")
    else:
        raise ValueError(f"깊이 encoding은 16UC1 또는 32FC1: {encoding}")
    return d.shape[1] * raw.itemsize, raw.tobytes()


def color_to_rgb(encoding: str, height: int, width: int, step: int, data: Any) -> np.ndarray:
    a = image_to_array(encoding, height, width, step, data)
    if a.ndim != 3:
        raise ValueError(f"컬러 encoding이 아님: {encoding}")
    if encoding in ("bgr8", "bgra8"):
        a = a[..., 2::-1]
    return np.ascontiguousarray(a[..., :3])


class StampPairer:
    """깊이 기준으로 컬러·의미 분할을 시각으로 짝짓는다. 필요한 것이 모두 slop 안에 있으면 Frame 하나."""

    def __init__(self, slop: float = 0.02, need_rgb: bool = True, need_semantic: bool = False,
                 keep: int = 10) -> None:
        self.slop = slop
        self.need = {"rgb": need_rgb, "semantic": need_semantic}
        self._q: dict[str, deque] = {k: deque(maxlen=keep) for k in ("depth", "rgb", "semantic")}
        self._lock = threading.Lock()

    def add(self, kind: str, stamp: float, data: np.ndarray) -> list[Frame]:
        if kind not in self._q:
            raise ValueError(f"kind는 depth/rgb/semantic: {kind}")
        with self._lock:
            self._q[kind].append((stamp, data))
            return self._match()

    def _nearest(self, kind: str, stamp: float) -> np.ndarray | None:
        best, best_dt = None, self.slop
        for s, d in self._q[kind]:
            dt = abs(s - stamp)
            if dt <= best_dt:
                best, best_dt = d, dt
        return best

    def _match(self) -> list[Frame]:
        out: list[Frame] = []
        pending = deque()
        for stamp, depth in self._q["depth"]:
            parts = {k: self._nearest(k, stamp) for k in ("rgb", "semantic")}
            if all(parts[k] is not None for k, need in self.need.items() if need):
                out.append(Frame(stamp, depth, parts["rgb"], parts["semantic"]))
            else:
                pending.append((stamp, depth))
        self._q["depth"] = deque(pending, maxlen=self._q["depth"].maxlen)
        return out


class FrameBuffer:
    """측정 쪽은 next_frame으로 '마지막으로 가져간 것보다 새로운' 프레임을 순서대로 받는다."""

    def __init__(self, keep: int = 30) -> None:
        self._cv = threading.Condition()
        self._frames: deque = deque(maxlen=keep)
        self._seq = 0
        self._taken = 0

    def push(self, frame: Frame) -> None:
        with self._cv:
            self._seq += 1
            self._frames.append((self._seq, frame))
            self._cv.notify_all()

    def reset(self) -> None:
        """지금까지 들어온 프레임은 건너뛴다 (측정 요청 시작 시)."""
        with self._cv:
            self._taken = self._seq

    def next_frame(self, timeout: float) -> Frame | None:
        deadline = time.monotonic() + timeout
        with self._cv:
            while True:
                for seq, f in self._frames:
                    if seq > self._taken:
                        self._taken = seq
                        return f
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    return None
                self._cv.wait(remaining)


class PoseStillness:
    """자세가 hold_sec 동안 허용 오차 안에 머물렀는지 본다. 손목 카메라 자세로 '팔이 촬영 자세에 멈춤'을 판정한다.

    update(t, pose): pose = 4×4 (없으면 None). 기준 자세에서 tol_m / tol_deg 넘게 벗어나거나 자세가 없으면 다시 센다.
    돌려주는 값 = 지금 멈춰 있는가 (기준 자세가 잡힌 뒤 hold_sec 이상 지남).
    """

    def __init__(self, tol_m: float = 0.002, tol_deg: float = 0.5, hold_sec: float = 0.3) -> None:
        self.tol_m, self.tol_deg, self.hold_sec = float(tol_m), float(tol_deg), float(hold_sec)
        self._ref: np.ndarray | None = None
        self._since = 0.0

    def reset(self) -> None:
        self._ref = None

    def update(self, t: float, pose: np.ndarray | None) -> bool:
        if pose is None:
            self._ref = None
            return False
        pose = np.asarray(pose, dtype=np.float64)
        if self._ref is not None:
            dpos = float(np.linalg.norm(pose[:3, 3] - self._ref[:3, 3]))
            c = (np.trace(pose[:3, :3].T @ self._ref[:3, :3]) - 1.0) / 2.0
            dang = float(np.degrees(np.arccos(np.clip(c, -1.0, 1.0))))
            if dpos > self.tol_m or dang > self.tol_deg or t < self._since:
                self._ref = None
        if self._ref is None:
            self._ref, self._since = pose.copy(), float(t)
        return t - self._since >= self.hold_sec
