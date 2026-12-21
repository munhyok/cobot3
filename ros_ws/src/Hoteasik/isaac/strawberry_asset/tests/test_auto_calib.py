"""color_calib/auto_calib.py — D→E→F 자동 실행의 판단 규칙 (Isaac 없이)."""
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "color_calib"))
import auto_calib as ac  # noqa: E402

REPORT = """# 렌더 딸기 색 vs imanlab

| 클래스 | 특징 | 중앙값 실사 → 렌더 | W/IQR | 판단 |
|---|---|---|---|---|
| ripe | red | 0.946 → 0.966 | 0.35 | 다르다 |
| ripe | hue | 5.53 → 0.323 | 1.20 | 다르다 |
| ripe | sat | 216 → 231 | 0.73 | 다르다 |
| ripe | val | 132 → 147 | 0.28 | 다르다 |
| unripe | red | 0.411 → 0.002 | 0.25 | 다르다 |
| unripe | hue | 24.8 → 39.9 | 0.19 | 가깝다 |
| unripe | sat | 165 → 183 | 0.21 | 가깝다 |
| unripe | val | 117 → nan | nan | 다르다 |

## 위치별 색
| 클래스 | 특징 | 중앙값 실사 → 렌더 | W/IQR | 판단 |
|---|---|---|---|---|
| ripe | red | 1 → 1 | 9.0 | 다르다 |
"""


def test_report_rows_first_table_only(tmp_path):
    p = tmp_path / "report.md"; p.write_text(REPORT)
    rows = ac.report_rows(p)
    assert len(rows) == 8 and rows[0] == ("ripe", "red", 0.35, False) and rows[5][3] is True
    assert np.isnan(rows[7][2])


def test_score_penalizes_nan():
    rows = [("ripe", "red", 0.5, False), ("ripe", "hue", float("nan"), False)]
    assert ac.score(rows) == 0.5 + ac.NAN_PENALTY


def test_decide_rules():
    # 점수가 줄면 계속, 안 줄면 멈춤, 모두 가깝다면 멈춤, 최대 회차면 멈춤
    assert ac.decide([5.3, 3.4], all_close=False, max_rounds=4) == "continue"
    assert ac.decide([5.3, 3.4, 3.6], all_close=False, max_rounds=4) == "stop"
    assert ac.decide([5.3, 3.4], all_close=True, max_rounds=4) == "stop"
    assert ac.decide([5.3, 3.4, 3.0, 2.0, 1.0], all_close=False, max_rounds=4) == "stop"  # 0회차 + 4회
    assert ac.best_round([5.3, 3.4, 3.6]) == 1


def test_anomalies():
    assert ac.anomalies("측정 225개\n경고: 측정 0개 후보 4개: [...]") == ["경고: 측정 0개 후보 4개: [...]"]
    assert ac.anomalies("deep_red: ...\n경고: deep_red 가 [0, 1] 밖이라 잘렸다 — ...") != []
    assert ac.anomalies("Traceback (most recent call last):\n  File x") != []
    assert ac.anomalies("완료 | x (1728장)") == []


def test_pick_samples_spread(tmp_path):
    d = tmp_path / "images"; d.mkdir()
    for i in range(20):
        (d / f"r0_v{i:02d}.png").write_bytes(b"x")
    out = ac.pick_samples(tmp_path, n=4)
    assert [p.name for p in out] == ["r0_v00.png", "r0_v05.png", "r0_v10.png", "r0_v15.png"]


POS = """| 클래스 | 특징 | 중앙값 실사 → 렌더 | W/IQR | 판단 |
|---|---|---|---|---|
| ripe | red | 0.9 → 0.9 | 0.10 | 가깝다 |

unripe 착색 비율 (붉은 비율 > 0.5): 실사 0.41 · 렌더 0.24

위치별 색 (꼭지→끝 10구간, |렌더 중앙값 − 실측 중앙값| / 실측 IQR 의 최댓값)

| 클래스 | 특징 | 가장 다른 구간 | 값 | 판단 |
|---|---|---|---|---|
| ripe | red | 9 | 2.19 | 다르다 |
| ripe | hue | 0 | 0.20 | 가깝다 |
"""


def test_position_rows_and_total_score(tmp_path):
    # 멈춤 점수 = 전체 색 W/IQR 합 + 위치별 색 값 합 (위치별 색이 이번 보정 대상이라)
    p = tmp_path / "report.md"; p.write_text(POS)
    assert ac.position_rows(p) == [("ripe", "red", 2.19, False), ("ripe", "hue", 0.20, True)]
    assert abs(ac.total_score(p) - (0.10 + 2.19 + 0.20)) < 1e-9
    q = tmp_path / "old.md"; q.write_text(REPORT.split("## 위치별 색")[0])
    assert ac.position_rows(q) == []
