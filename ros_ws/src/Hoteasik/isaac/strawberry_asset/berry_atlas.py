"""상자용 딸기 텍스처 아틀라스 — 완숙 딸기 여러 종의 색·노멀 텍스처를 작게 줄여 한 장에 모은다.

이미지 배열은 파일 그대로 (행 0 = 이미지 위쪽 = v 1). 칸마다 가장자리 gutter px 는 안쪽 가장자리 색을
늘려 채워 밉맵·필터링 때 이웃 칸 색이 번지지 않게 한다.
"""

from __future__ import annotations

import numpy as np
from PIL import Image


def slot_of(k: int, cols: int) -> tuple:
    return k % cols, k // cols  # (열, 행)


def _resize(img: np.ndarray, n: int) -> np.ndarray:
    return np.asarray(Image.fromarray(img).resize((n, n), Image.LANCZOS))


def downsample_normal(img: np.ndarray, n: int) -> np.ndarray:
    """노멀맵 축소: 벡터로 풀어 평균(선형 보간) 후 다시 단위 길이로."""
    v = img.astype(np.float32) / 255 * 2 - 1
    ch = [np.asarray(Image.fromarray(v[..., i]).resize((n, n), Image.BILINEAR)) for i in range(3)]
    v = np.stack(ch, axis=-1)
    v /= np.maximum(np.linalg.norm(v, axis=-1, keepdims=True), 1e-6)
    return np.clip(np.round((v * 0.5 + 0.5) * 255), 0, 255).astype(np.uint8)


def build_atlas(images: list, tile: int = 256, gutter: int = 2, cols: int = 4, normal: bool = False) -> np.ndarray:
    rows = -(-len(images) // cols)
    side = max(cols, rows) * tile
    atlas = np.zeros((side, side, 3), np.uint8)
    if normal:
        atlas[..., 2] = 255
        atlas[..., :2] = 128
    inner = tile - 2 * gutter
    for k, img in enumerate(images):
        small = downsample_normal(img, inner) if normal else _resize(img, inner)
        block = np.pad(small, ((gutter, gutter), (gutter, gutter), (0, 0)), mode="edge")
        c, r = slot_of(k, cols)
        atlas[r * tile:(r + 1) * tile, c * tile:(c + 1) * tile] = block
    return atlas


def remap_st(st: np.ndarray, k: int, tile: int = 256, gutter: int = 2, cols: int = 4, size: int = 1024) -> np.ndarray:
    """딸기 k 의 원래 st(0..1) → 아틀라스 칸 안쪽 st."""
    c, r = slot_of(k, cols)
    inner = tile - 2 * gutter
    st = np.asarray(st, float)
    x = c * tile + gutter + st[:, 0] * inner
    y = r * tile + gutter + (1 - st[:, 1]) * inner  # 위에서부터 px
    return np.stack([x / size, 1 - y / size], axis=1).astype(np.float32)
