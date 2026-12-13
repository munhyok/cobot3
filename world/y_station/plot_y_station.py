"""Y자 교환대(피벗 벨트)의 교환 1회를 위에서 본 그림으로 그린다 (numpy 모델. Isaac Sim 화면이 아니다).

실행: python3 plot_y_station.py            # docs_img/y_station_topview.png, docs_img/y_station_exchange.gif
      python3 plot_y_station.py --no-gif
"""

import argparse
import os
import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from matplotlib.animation import FuncAnimation, PillowWriter  # noqa: E402
from matplotlib.patches import Circle, Polygon  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

from y_station_layout import YStationLayout  # noqa: E402
from y_station_sim import BeltFieldSim, ExchangeController, Step, TransferCoordinator, initial_crates  # noqa: E402

DT = 0.02  # s
SNAP_STEPS = [Step.OUT_TO_PIVOT, Step.PIVOT_TO_A, Step.OUT_TO_A, Step.IN_TO_PIVOT, Step.PIVOT_TO_STEM, Step.IN_TO_ROBOT]
SNAP_DELAY_S = 0.9  # 단계가 시작되고 이만큼 지난 모습을 그린다
BELT_COLOR, SLAT_COLOR, PLATE_COLOR, WALL_COLOR = "#0d4529", "#06200f", "#9aa0a6", "#6b7075"
FULL_COLOR, EMPTY_COLOR, ROBOT_COLOR = "#c0272d", "#1f4fb8", "#e8c21a"


def _rect(center, yaw_deg, length, width):
    a = np.deg2rad(yaw_deg)
    R = np.array([[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]])
    local = np.array([[length / 2, width / 2], [length / 2, -width / 2], [-length / 2, -width / 2], [-length / 2, width / 2]])
    return np.asarray(center) + local @ R.T


def _to_station(L, pts, yaw_deg):
    """피벗 로컬 좌표 → 교환대 좌표."""
    a = np.deg2rad(yaw_deg)
    R = np.array([[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]])
    return L.P + np.asarray(pts) @ R.T


def record(L):
    """교환 1회를 돌려 프레임(시간, 단계, phase, 피벗 각도, 상자 자세)을 모은다."""
    crates, queue = initial_crates(L)
    sim = BeltFieldSim(L, crates)
    ctrl = ExchangeController(L, on_robot="full_0", b_queue=queue)
    coord = TransferCoordinator(ctrl, "plot")
    coord.start("full_0")
    frames, t = [], 0.0
    while not coord.done and t < 120:
        cmd = ctrl.step(sim.poses(), DT, sim.pivot_yaw_deg)
        coord.update()
        sim.step(cmd.belts, DT, cmd.pivot_yaw_deg, locked_id=cmd.lock_id)
        frames.append({"t": t, "step": cmd.step, "phase": ctrl.phase.value, "pivot": sim.pivot_yaw_deg,
                       "crates": {k: v.copy() for k, v in sim.crates.items()}, "full": set(ctrl.full_ids)})
        t += DT
    assert coord.ok, coord.error
    return frames


def draw(ax, L, fr):
    c = L.cfg
    ax.clear()
    ax.add_patch(Polygon(_rect((-c.robot_len / 2, 0), 0, c.robot_len, c.robot_wid), fc=ROBOT_COLOR, ec="none", zorder=0))
    ax.add_patch(Circle(L.P, L.table_r, fc="#e9ecef", ec="#adb5bd", lw=0.8, zorder=0))  # 턴테이블 회전 원
    for name, b in L.belts.items():
        yaw = fr["pivot"] if name == "pivot" else b.yaw_deg
        ax.add_patch(Polygon(_rect(b.center, yaw, b.length, b.width), fc=BELT_COLOR, ec="none", zorder=1))
        n = int(b.length / 0.1)
        for i in range(n):  # 가로줄
            x = -n * 0.05 + (i + 0.5) * 0.1
            ax.add_patch(Polygon(_rect(np.asarray(b.center) + x * np.array([np.cos(np.deg2rad(yaw)), np.sin(np.deg2rad(yaw))]),
                                       yaw, 0.014, b.width - 0.02), fc=SLAT_COLOR, ec="none", zorder=2))
    for pl in L.fixed_plates.values():
        ax.add_patch(Polygon(np.array(pl["a"] + pl["b"][::-1]), fc=PLATE_COLOR, ec="none", zorder=1))
    for pl in L.pivot_plates.values():
        ax.add_patch(Polygon(_to_station(L, pl["a"] + pl["b"][::-1], fr["pivot"]), fc=PLATE_COLOR, ec="none", zorder=1))
    for w in L.walls + [L.stopper]:
        col = "#c0272d" if w["name"] == "stopper" else WALL_COLOR
        ax.plot(*np.array([w["p0"], w["p1"]]).T, color=col, lw=1.6, solid_capstyle="round", zorder=3)
    for w in L.pivot_walls:
        ax.plot(*_to_station(L, [w["p0"], w["p1"]], fr["pivot"]).T, color="#343a40", lw=1.8, solid_capstyle="round", zorder=3)
    for cid, p in fr["crates"].items():
        col = FULL_COLOR if cid in fr["full"] else EMPTY_COLOR
        ax.add_patch(Polygon(L.crate_corners(p, np.rad2deg(p[2])), fc=col, ec="white", lw=0.8, zorder=4))
    fp = L.footprint()
    ax.set_xlim(-c.robot_len - 0.1, fp["depth_m"] + 0.1)
    ax.set_ylim(-fp["width_m"] / 2 - 0.1, fp["width_m"] / 2 + 0.1)
    ax.set_aspect("equal")
    ax.axis("off")
    ax.set_title(f"t = {fr['t']:4.1f} s   {fr['phase']} / {fr['step'].value}   pivot {fr['pivot']:+.0f} deg", fontsize=9)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--no-gif", action="store_true")
    args = ap.parse_args()
    L = YStationLayout()
    frames = record(L)
    out_dir = os.path.join(HERE, "docs_img")
    os.makedirs(out_dir, exist_ok=True)

    snaps = []
    for step in SNAP_STEPS:
        idx = next(i for i, f in enumerate(frames) if f["step"] is step)
        snaps.append(frames[min(idx + int(SNAP_DELAY_S / DT), len(frames) - 1)])
    fig, axes = plt.subplots(2, 3, figsize=(12.5, 7.6))
    for ax, fr in zip(axes.ravel(), snaps):
        draw(ax, L, fr)
    fig.tight_layout()
    png = os.path.join(out_dir, "y_station_topview.png")
    fig.savefig(png, dpi=110)
    plt.close(fig)
    print(f"[plot] {png}")

    if not args.no_gif:
        fig, ax = plt.subplots(figsize=(6.4, 4.6))
        sel = frames[::10]  # 0.2 초마다
        anim = FuncAnimation(fig, lambda i: draw(ax, L, sel[i]), frames=len(sel), interval=100)
        gif = os.path.join(out_dir, "y_station_exchange.gif")
        anim.save(gif, writer=PillowWriter(fps=10), dpi=70)
        plt.close(fig)
        print(f"[plot] {gif}")


if __name__ == "__main__":
    main()
