"""열매별 수확 결과 판정과 지표 계산, 파일 저장 (순수 로직).

열매 레코드 dict (probe · ROS 노드 · CSV 공통, 키 순서 = CSV 열 순서):
    id, prim, berry_file, ripe(bool|None), ripeness(float|None), state, damage(display 0~1),
    damage_grip, damage_impact, cut_time(float|None)
state: 'uncut' | 'cut_held' | 'cut_dropped' | 'cut'
"""
from __future__ import annotations

import csv
import json
from typing import Optional

RECORD_KEYS = ('id', 'prim', 'berry_file', 'ripe', 'ripeness', 'state', 'damage',
               'damage_grip', 'damage_impact', 'cut_time')
CUT_STATES = ('cut', 'cut_held', 'cut_dropped')


def classify_outcome(cut: bool, cut_z: Optional[float], z_now: float, gripper_dist_m: Optional[float],
                     gripper_contact: bool, cfg) -> str:
    """우선순위: uncut → cut_dropped → cut_held → cut."""
    if not cut:
        return 'uncut'
    if cut_z is not None and cut_z - z_now >= cfg.drop_z_m:
        return 'cut_dropped'
    if gripper_contact or (gripper_dist_m is not None and gripper_dist_m <= cfg.held_radius_m):
        return 'cut_held'
    return 'cut'


def damage_grade(display: float, cfg) -> str:
    b0, b1 = cfg.grade_bounds
    if display < b0:
        return 'none'
    if display < b1:
        return 'light'
    return 'severe'


def summarize(fruits: list, cfg) -> dict:
    ripe = [f for f in fruits if f['ripe'] is True]
    unripe = [f for f in fruits if f['ripe'] is False]
    cut = [f for f in fruits if f['state'] in CUT_STATES]
    ripe_cut = sum(1 for f in ripe if f['state'] in CUT_STATES)
    dmg = [float(f['damage']) for f in cut]
    grades = {'none': 0, 'light': 0, 'severe': 0}
    for d in dmg:
        grades[damage_grade(d, cfg)] += 1
    return {
        'n_fruits': len(fruits),
        'ripe_total': len(ripe),
        'ripe_cut': ripe_cut,
        'ripe_harvest_rate': (ripe_cut / len(ripe)) if ripe else None,
        'unripe_cut': sum(1 for f in unripe if f['state'] in CUT_STATES),
        'dropped': sum(1 for f in fruits if f['state'] == 'cut_dropped'),
        'unknown_ripeness': sum(1 for f in fruits if f['ripe'] is None),
        'cut_damage_mean': (sum(dmg) / len(dmg)) if dmg else None,
        'cut_damage_max': max(dmg) if dmg else None,
        'grade_counts': grades,
        'neighbor_damaged': sum(1 for f in fruits if f['state'] == 'uncut' and float(f['damage']) > 0.0),
    }


def summary_line(s: dict) -> str:
    """콘솔 한 줄 요약."""
    rate = '-' if s['ripe_harvest_rate'] is None else f"{100 * s['ripe_harvest_rate']:.1f}%"
    mean = '-' if s['cut_damage_mean'] is None else f"{s['cut_damage_mean']:.2f}"
    mx = '-' if s['cut_damage_max'] is None else f"{s['cut_damage_max']:.2f}"
    return (f"익은 딸기 수확 {s['ripe_cut']}/{s['ripe_total']} ({rate}) | 오절단 {s['unripe_cut']} | "
            f"낙하 {s['dropped']} | 멍 평균 {mean} 최대 {mx} | 이웃 손상 {s['neighbor_damaged']}")


def write_fruit_csv(path: str, fruits: list) -> None:
    with open(path, 'w', newline='', encoding='utf-8') as f:
        w = csv.DictWriter(f, fieldnames=list(RECORD_KEYS), extrasaction='ignore')
        w.writeheader()
        for r in fruits:
            w.writerow(r)


def write_summary_json(path: str, summary: dict, meta: dict) -> None:
    with open(path, 'w', encoding='utf-8') as f:
        json.dump({'meta': meta, 'summary': summary}, f, ensure_ascii=False, indent=2)
