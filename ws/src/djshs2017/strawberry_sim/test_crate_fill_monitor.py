"""슬롯 없는 상자 적재(높이맵) 검증. `python3 test_crate_fill_monitor.py` (numpy 만 필요)."""

import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from crate_fill_monitor import (  # noqa: E402
    FillConfig,
    choose_place,
    depth_to_points,
    fill_status,
    from_berries,
    from_points,
    inspection_height,
    verify_place,
)

CFG = FillConfig()
ARM_XY = np.array([0.0, 0.60])  # 상자 좌표계에서 본 암 베이스. 가로 적재 → 암은 상자 짧은 변(Y) 쪽
# (로봇 B 기준 +Y = 진행 방향 = 수확 로봇 쪽. 로봇 A 는 -Y 쪽이며 대칭)


def _surface_points(hm, cfg, rng, noise=0.002, per_cell=4):
    """높이맵 표면을 깊이 카메라처럼 샘플링 (칸마다 몇 점 + 노이즈)."""
    X, Y = cfg.cell_centers()
    pts = []
    for _ in range(per_cell):
        jx = rng.uniform(-0.5, 0.5, X.shape) * cfg.cell
        jy = rng.uniform(-0.5, 0.5, X.shape) * cfg.cell
        pts.append(np.stack([X + jx, Y + jy, hm + rng.normal(0, noise, X.shape)], -1).reshape(-1, 3))
    return np.concatenate(pts)


def simulate_fill(seed=0, radius=(0.013, 0.018)):
    """빈 상자부터 '놓을 곳 없음'까지 반복: 높이맵 → 위치 선택 → 그 위치 받침 높이에 딸기 안착."""
    rng = np.random.default_rng(seed)
    centers, radii = [], []
    while True:
        hm = from_berries(np.array(centers) if centers else np.zeros((0, 3)), radii, CFG)
        r = rng.uniform(*radius)
        cand = choose_place(hm, CFG, ARM_XY, berry_r=r)
        st = fill_status(hm, CFG, len(centers))
        if cand is None and not st["full"]:  # 이번 딸기(큰 것)는 안 들어감 → 교환으로 처리
            st = dict(st, full=True, reasons=["no_place_for_this_berry"])
        if st["full"]:
            return np.array(centers), np.array(radii), hm, st
        x, y, s = cand["place_point"]
        centers.append([x, y, s + r])
        radii.append(r)


def test_empty_crate_first_place_is_floor_far_from_arm():
    hm = np.zeros(CFG.shape)
    c = choose_place(hm, CFG, ARM_XY)
    assert c["support_z"] == 0.0 and c["layer"] == 1
    assert c["place_point"][1] < 0, "암에서 먼 쪽(-Y)부터 채워야 함"
    assert not fill_status(hm, CFG)["full"]


def test_fill_until_full_respects_height_and_walls():
    for seed in range(5):
        C, R, hm, st = simulate_fill(seed)
        tops = C[:, 2] + R
        assert tops.max() <= CFG.h_max + 0.004, f"허용 높이 초과 {tops.max():.3f}"
        assert np.all(np.abs(C[:, 0]) + R <= CFG.inner[0] / 2 + 1e-9)
        assert np.all(np.abs(C[:, 1]) + R <= CFG.inner[1] / 2 + 1e-9)
        layer1 = np.sum(C[:, 2] - R < 0.003)
        assert layer1 >= 45, f"바닥 1층이 너무 적음 ({layer1})"
        assert len(C) - layer1 >= 25, f"2층이 너무 적음 ({len(C) - layer1}) → 가득 참을 너무 일찍 판정"
        assert st["full"]
        print(f"  seed{seed}: {len(C)}개 적재 (1층 {layer1}, 2층 {len(C) - layer1}), 최고 {tops.max()*1e3:.0f} mm, "
              f"중앙값 {st['p50_m']*1e3:.0f} mm, 사유 {st['reasons']}")


def test_max_height_alone_would_be_wrong():
    # 바닥이 거의 비었는데 딸기 하나가 높이 얹힘 → max 기준이면 '가득 참', 우리 기준은 계속 적재
    hm = from_berries(np.array([[0.0, 0.0, 0.016], [0.0, 0.0, 0.048]]), [0.016, 0.016], CFG)
    assert hm.max() >= CFG.h_max - 0.002
    st = fill_status(hm, CFG, 2)
    assert not st["full"] and choose_place(hm, CFG, ARM_XY)["layer"] == 1


def test_depth_noise_and_spikes_are_ignored():
    rng = np.random.default_rng(1)
    C, R, hm_gt, _ = simulate_fill(2)
    hm_half = from_berries(C[: len(C) // 2], R[: len(R) // 2], CFG)  # 절반 찬 상자
    pts = _surface_points(hm_half, CFG, rng)
    spikes = np.c_[rng.uniform(-0.15, 0.15, (8, 2)), np.full(8, 0.09)]  # 반사로 튄 점
    hm = from_points(np.vstack([pts, spikes]), CFG)
    err = np.abs(hm - hm_half).mean()
    print(f"  깊이 노이즈 σ 2 mm + 튀는 점 8개: 높이맵 평균 오차 {err*1e3:.1f} mm")
    assert err < 0.004  # 칸 최댓값을 쓰므로 노이즈만큼(+2 mm 안팎) 높게 나오는 건 정상 (보수적)
    assert hm.max() < 0.07, f"튀는 점이 남음 (최고 {hm.max()*1e3:.0f} mm)"
    assert not fill_status(hm, CFG)["full"], "튀는 점 때문에 가득 참으로 오판"
    # 가림(측정 안 된 칸)이 있어도 동작: 무작위 30 % 점을 버림
    hm2 = from_points(pts[rng.random(len(pts)) > 0.3], CFG)
    assert choose_place(hm2, CFG, ARM_XY) is not None


def test_verify_place():
    before = from_berries(np.array([[-0.1, 0.0, 0.016]]), [0.016], CFG)
    after_ok = from_berries(np.array([[-0.1, 0.0, 0.016], [0.05, 0.05, 0.016]]), [0.016, 0.016], CFG)
    assert verify_place(before, after_ok, (0.05, 0.05), CFG) == "in_place"
    assert verify_place(before, after_ok, (0.12, -0.07), CFG) == "rolled"
    assert verify_place(before, before, (0.05, 0.05), CFG) == "missing"


def test_depth_to_points_and_inspection_height():
    # 상자 바닥 위 0.6 m 에서 바로 아래를 보는 카메라, 평평한 바닥(z=0) 깊이 이미지
    H, W, f = 48, 64, 60.0
    depth = np.full((H, W), 0.6)
    T = np.eye(4)
    T[:3, :3] = np.diag([1.0, -1.0, -1.0])  # 카메라 +Z(광축)가 상자 -Z 를 향함
    T[2, 3] = 0.6
    pts = depth_to_points(depth, f, f, W / 2, H / 2, T, min_depth=0.52)
    assert np.allclose(pts[:, 2], 0.0, atol=1e-9)
    assert len(depth_to_points(depth * 0.5, f, f, W / 2, H / 2, T, min_depth=0.52)) == 0, "최소 거리보다 가까우면 버려야 함"
    ih = inspection_height(CFG)
    print(f"  D455 확인 자세: 상자 바닥 위 {ih['camera_height_m']:.2f} m ({ih['limited_by']}), 벽 옆 가림 {ih['wall_shadow_m']*1e3:.0f} mm")
    assert ih["camera_height_m"] >= 0.6


if __name__ == "__main__":
    fails = 0
    for name, fn in list(globals().items()):
        if name.startswith("test_"):
            try:
                fn()
                print(f"PASS {name}")
            except AssertionError as e:
                fails += 1
                print(f"FAIL {name}: {e}")
    sys.exit(1 if fails else 0)
