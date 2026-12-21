"""evaluate.py 결과 뷰어 (PyQt5).

evaluate.py가 만든 파일만 읽어서 보여 준다. 모델을 돌리지 않는다.
  - metrics/eval/<이름>/robot_metrics.json : 표준·로봇·키포인트 지표
  - metrics/eval/<이름>/*.png, *.jpg        : Ultralytics val 그래프, 정답/예측 배치 이미지
  - metrics/results.csv                     : 실험 간 비교 (평가 1회 = 1줄)

해석 기준과 목표값은 docs/딸기_ML_학습기법_근거_2026-12-11.md 3장을 따른다.

실행 (torch가 필요 없으므로 시스템 python의 PyQt5로 실행):
  /usr/bin/python3 evaluation/viewer.py
  /usr/bin/python3 evaluation/viewer.py --metrics-dir metrics
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import os
import sys
from pathlib import Path

from PyQt5.QtCore import QPointF, QRectF, Qt, QUrl
from PyQt5.QtGui import QBrush, QColor, QDesktopServices, QFont, QPainter, QPen, QPixmap
from PyQt5.QtWidgets import (QApplication, QComboBox, QHBoxLayout, QHeaderView, QLabel, QListWidget, QMainWindow,
                             QPushButton, QSplitter, QTableWidget, QTableWidgetItem, QTabWidget, QTextBrowser,
                             QVBoxLayout, QWidget)

ROOT = Path(__file__).resolve().parents[1]
DOC = ROOT / "docs" / "딸기_ML_학습기법_근거_2026-12-11.md"
DATA_ROOT = Path(os.environ.get("STRAWBERRY_ML_DATA", Path.home() / "strawberry_ml")).expanduser()  # strawberry_common과 같음
CONFS = ["0.3", "0.4", "0.5", "0.6", "0.7"]  # evaluate.py CONFS
CP3 = "0.5"  # evaluate.py CP3 (로봇 기준 conf)
BINS = {"all": "전체", "lt10": "< 10 px", "10to70": "10~70 px (실제 카메라 범위)", "gt70": "> 70 px"}
ROWS = ["정답 ripe", "정답 unripe", "정답 배경"]
COLS = ["예측 ripe", "예측 unripe", "예측 배경"]

GOOD, BAD, NONE = QColor("#d8f0d8"), QColor("#f6d5d5"), QColor("#eeeeee")

# 모델 선택 기준 [결정 2026-12-11] (근거 문서 3.6). val로만 판정한다.
SEL_BIN = "10to70"   # 판정 구간: 실제 카메라 범위만
SEL_FHR = 0.03       # 오수확률 ≤ 3 % (1순위)
SEL_MISS = 0.10      # 누락률 ≤ 10 %


def select_conf(rb: dict):
    """모델별 최적 conf: 0.3~0.7 중 10~70px 오수확률 ≤ 3 %인 conf 가운데 누락률이 가장 낮은 것.

    반환 (conf 또는 None, 그 conf의 지표 dict 또는 None, 합격 여부).
    """
    ok = []
    for c in CONFS:
        r = rb.get(c, {}).get(SEL_BIN)
        if r and not math.isnan(r["false_harvest_rate"]) and r["false_harvest_rate"] <= SEL_FHR:
            ok.append((r["miss_rate"], r["false_harvest_rate"], c, r))
    if not ok:
        return None, None, False
    _, _, c, r = min(ok, key=lambda x: (x[0], x[1]))
    return c, r, r["miss_rate"] <= SEL_MISS

# 요약 표: (이름, 값 꺼내는 함수, 목표(비교, 기준) 또는 None, 표시 형식, 해석, 근거)
# 목표값은 근거 문서에서 모두 [제안] 표기. 문서에 목표가 없는 지표는 None.
def _std(k):
    return lambda d: d["standard"].get(k)


def _robot(b, k, conf=CP3):
    return lambda d: d["robot_by_conf"].get(conf, {}).get(b, {}).get(k)


def _kpt(k):
    return lambda d: d["robot_by_conf"].get("keypoints_conf0.5", {}).get(k)


SUMMARY = [
    ("박스 mAP@0.5", _std("mAP50"), (">=", 0.85), "{:.4f}",
     "IoU ≥ 0.5로 맞춘 박스의 AP를 클래스 평균. 딸기를 대략 맞게 찾는가.", "근거 문서 3.2, [S12] COCO"),
    ("박스 mAP@0.5:0.95", _std("mAP50_95"), (">=", 0.60), "{:.4f}",
     "IoU 0.5~0.95 평균. 박스가 얼마나 딱 맞는가. 정답 라벨 품질에 좌우됨(3.5 3번).", "근거 문서 3.2·3.5, [S12]"),
    ("ripe AP@0.5", lambda d: d["standard"].get("ap50_per_class", {}).get("ripe"), (">=", 0.90), "{:.4f}",
     "수확 대상(ripe) 클래스만의 AP.", "근거 문서 3.2"),
    ("unripe AP@0.5", lambda d: d["standard"].get("ap50_per_class", {}).get("unripe"), None, "{:.4f}",
     "unripe 재현율이 오르면 오수확률이 내려감(3.5 4번).", "근거 문서 3.5"),
    ("오수확률 (conf 0.5, 전체)", _robot("all", "false_harvest_rate"), ("<=", 0.03), "{:.2%}",
     "예측 ripe 중 실제 unripe 비율 = d/(a+d+g). 덜 익은 딸기를 따는 오류.", "근거 문서 3.3"),
    ("오수확률 (conf 0.5, 10~70 px)", _robot("10to70", "false_harvest_rate"), ("<=", 0.03), "{:.2%}",
     "실제 카메라 범위 크기만. 공개 데이터 박스가 실제보다 커서 전체 평균이 이 구간을 가림.", "근거 문서 1.5·3.3"),
    ("배경→ripe (conf 0.5, 전체)", _robot("all", "bg_as_ripe_rate"), None, "{:.2%}",
     "예측 ripe 중 딸기가 아닌 것 = g/(a+d+g). 높으면 배경·하드 네거티브 추가(3.5 6번).", "근거 문서 3.5, evaluate.py"),
    ("누락률 (conf 0.5, 전체)", _robot("all", "miss_rate"), None, "{:.2%}",
     "정답 ripe 중 ripe로 못 찾은 비율 = (b+c)/(a+b+c). 문서에 목표값 없음.", "근거 문서 3.3"),
    ("누락률 (conf 0.5, 10~70 px)", _robot("10to70", "miss_rate"), None, "{:.2%}",
     "실제 카메라 범위 크기의 누락률. 문서에 목표값 없음.", "근거 문서 3.3"),
    ("박스 중심 오차 중앙값 (px)", _robot("all", "center_err_px_median"), None, "{:.2f}",
     "매칭된 쌍의 박스 중심 거리(원본 해상도). 문서에 목표값 없음.", "evaluate.py 설명"),
    ("Pose mAP@0.5", _std("pose_mAP50"), None, "{:.4f}",
     "IoU 대신 OKS로 계산한 AP. 키포인트 정답 있는 imanlab만(s2_kpt).", "근거 문서 3.2, [S9][S12]"),
    ("Pose mAP@0.5:0.95", _std("pose_mAP50_95"), None, "{:.4f}",
     "OKS 0.5~0.95 평균.", "근거 문서 3.2, [S9][S12]"),
    ("꼭지 PCK@0.1", _kpt("pck01_calyx"), (">=", 0.90), "{:.2%}",
     "꼭지 오차가 열매 길이의 10 % 이내인 비율.", "근거 문서 3.4, [S13]"),
    ("끝점 PCK@0.1", _kpt("pck01_tip"), None, "{:.2%}", "끝점 오차가 열매 길이의 10 % 이내인 비율.", "근거 문서 3.4, [S13]"),
    ("꼭지 NME", _kpt("nme_calyx"), ("<=", 0.08), "{:.4f}", "꼭지 오차 / 열매 길이의 평균.", "근거 문서 3.4, [S14]"),
    ("끝점 NME", _kpt("nme_tip"), None, "{:.4f}", "끝점 오차 / 열매 길이의 평균.", "근거 문서 3.4, [S14]"),
    ("축 각도 오차 중앙값 (°)", _kpt("axis_err_deg"), ("<=", 5.0), "{:.2f}",
     "끝점→꼭지 축 방향의 오차. 파지 방향 정확도.", "근거 문서 3.4"),
    ("2D 파지점 오차 (키포인트)", _kpt("grasp2d_nerr"), None, "{:.4f}",
     "g = c + 0.3(c − t)의 오차 / 열매 길이, 중앙값. 아래 박스 중심 방식보다 작아야 키포인트가 의미 있음.", "근거 문서 3.4"),
    ("2D 파지점 오차 (박스 중심)", _kpt("grasp2d_boxcenter_nerr"), None, "{:.4f}",
     "같은 정답 g에 박스 중심을 파지점으로 쓸 때의 오차. 비교 기준.", "근거 문서 3.4"),
]

# results.csv 비교 열: (열 이름, 표시 이름, 클수록 좋음?)
COMPARE = [
    ("mAP50", "mAP@.5", True), ("mAP50_95", "mAP@.5:.95", True), ("ripe_AP50", "ripe AP", True),
    ("false_harvest_rate", "오수확률", False), ("miss_rate", "누락률", False), ("center_err_px", "중심오차px", False),
    ("false_harvest_rate_10to70", "오수확률 10~70", False), ("miss_rate_10to70", "누락률 10~70", False),
    ("false_harvest_rate_imanlab", "오수확률 imanlab", False), ("false_harvest_rate_luke", "오수확률 luke", False),
    ("pose_mAP50", "Pose mAP@.5", True), ("pose_mAP50_95", "Pose mAP@.5:.95", True),
    ("pck01_calyx", "꼭지 PCK", True), ("nme_calyx", "꼭지 NME", False), ("axis_err_deg", "축각도°", False),
    ("grasp2d_nerr", "파지점 오차", False),
]

GUIDE = f"""
<h2>지표 해석 방법</h2>
<p>모든 정의·목표값은 <b>{DOC.relative_to(ROOT)}</b> 3장(검증·평가)과 <code>evaluation/evaluate.py</code>,
<code>evaluation/kpt_metrics.py</code> 코드에서 가져왔다. 목표값은 문서에서 모두 <b>[제안]</b> 표기다(아직 확정 아님).</p>

<h3>0. 어떤 split으로 볼까</h3>
<p>하이퍼파라미터·재학습 판단은 <b>val</b>로만 하고, <b>test</b>는 마지막 판정에만 쓴다 (문서 3.1, evaluate.py <code>--split</code> 도움말).
학습 중 <code>best.pt</code>는 fitness = 박스 mAP@0.5:0.95 + Pose mAP@0.5:0.95가 가장 높은 epoch이다 (문서 3.1, Ultralytics 8.4.233 소스).</p>

<h3>1. 표준 지표 (문서 3.2)</h3>
<ul>
<li><b>IoU</b> = 겹친 넓이 / 합친 넓이. <b>AP</b> = COCO 101점 보간 정밀도 평균 [S12].</li>
<li><b>mAP@0.5</b>: 대략 맞게 찾는가. 목표 ≥ 0.85.</li>
<li><b>mAP@0.5:0.95</b>: 박스가 얼마나 정확히 맞는가. 목표 ≥ 0.60, 그리고 E2 ≥ E0. 정답 라벨 품질에 좌우된다 (3.5 3번).</li>
<li><b>ripe AP@0.5</b>: 목표 ≥ 0.90.</li>
<li><b>Pose mAP</b>: IoU 대신 OKS(키포인트판 IoU)로 계산한 AP [S9][S12]. <b>imanlab만</b>(<code>s2_kpt.yaml</code>)으로 잰다.
Luke 딸기는 키포인트 정답이 없어 넣으면 점수가 부당하게 낮아진다.</li>
</ul>

<h3>2. 로봇 기준 지표 (문서 3.3, conf = 0.5)</h3>
<p>conf 높은 예측부터 IoU ≥ 0.5인 정답과 1:1로 짝짓는다. 혼동 행렬은 행 = 정답 [ripe, unripe, 배경], 열 = 예측.</p>
<table border="1" cellpadding="4" cellspacing="0">
<tr><td></td><td>예측 ripe</td><td>예측 unripe</td><td>예측 배경</td></tr>
<tr><td>정답 ripe</td><td>a</td><td>b</td><td>c</td></tr>
<tr><td>정답 unripe</td><td><b>d</b></td><td>e</td><td>f</td></tr>
<tr><td>정답 배경</td><td><b>g</b></td><td>h</td><td>—</td></tr>
</table>
<ul>
<li><b>오수확률</b> = d / (a + d + g): 로봇이 "익었다"고 판단한 것 중 실제 덜 익은 딸기. 목표 ≤ 3 %.</li>
<li><b>배경→ripe</b> = g / (a + d + g): "익었다"고 판단한 것 중 딸기가 아닌 것 (evaluate.py).</li>
<li><b>누락률</b> = (b + c) / (a + b + c): 익은 딸기를 ripe로 못 찾은 비율. 문서에 목표값 없음.</li>
<li><b>크기 구간</b>: &lt; 10, <b>10~70 px (실제 카메라 범위, D455 0.15~1.0 m)</b>, &gt; 70 px.
공개 데이터의 박스가 실제보다 커서(문서 1.5) 전체 평균은 실제 운영 크기의 성능을 가린다. <b>10~70 px 구간을 우선</b> 본다.
구간의 정답 박스 수가 적으면 비율이 크게 흔들리므로 개수도 함께 본다.</li>
<li><b>conf 임계값 그래프</b>: conf를 올리면 확신 높은 예측만 남아 오수확률·배경→ripe는 보통 내려가고 누락률은 올라간다(같은 매칭 규칙에서 예측 수가 줄기 때문).
로봇 기준은 0.5 (흐름도 CP3).</li>
</ul>

<h3>3. 키포인트·파지점 (문서 3.4)</h3>
<p>열매 길이 L = ‖꼭지 c − 끝점 t‖ 로 정규화한다.</p>
<ul>
<li><b>PCK@0.1</b> [S13]: 오차/L ≤ 0.1 인 비율. 꼭지 목표 ≥ 90 %.</li>
<li><b>NME</b> [S14]: 오차/L 평균. 꼭지 목표 ≤ 0.08.</li>
<li><b>축 각도 오차</b>: 정답 축(c−t)과 예측 축의 각도, 중앙값. 목표 ≤ 5°.</li>
<li><b>2D 파지점</b> g = c + 0.3 (c − t). 0.3은 열매 3~4 cm에서 1 cm에 해당. 같은 정답 g에 대해
<b>박스 중심 방식 오차</b>도 기록하며, 키포인트 방식이 이보다 작아야 키포인트를 쓰는 의미가 있다.</li>
</ul>

<h3>4. 모델 선택 기준 [결정 2026-12-11] (문서 3.6)</h3>
<ol>
<li>val 결과로만 판정한다. 판정 구간은 <b>10~70 px만</b>.</li>
<li>모델마다 conf 0.3~0.7 중 <b>오수확률 ≤ 3 %</b>를 만족하는 conf 가운데 <b>누락률이 가장 낮은 conf</b>를 그 모델의 conf로 쓴다.</li>
<li>그 conf에서 <b>오수확률 ≤ 3 %(1순위, 안전)</b>와 <b>누락률 ≤ 10 %</b>를 모두 만족하면 합격.</li>
<li>합격 모델이 여럿이면 <b>오수확률이 낮은 쪽</b>.</li>
<li>합격 모델이 없으면 추가 학습: 먼저 클래스 균형을 맞추고 오래 학습 —
<code>train.py --balance</code> (unripe 이미지 2배 오버샘플링, 복제분만 기하 증강 강하게, Focal Loss γ 1.5·α 0.25 [S18], patience 50).</li>
</ol>

<h3>5. 결과를 보고 무엇을 할까 (문서 3.5, 효과 큰 순서)</h3>
<table border="1" cellpadding="4" cellspacing="0">
<tr><th>순서</th><th>이럴 때</th><th>개선</th></tr>
<tr><td>1</td><td>항상</td><td>중복·누수 점검 — 점수가 부풀면 이후 판단이 모두 틀림 [S1]</td></tr>
<tr><td>2</td><td>데이터셋별 오수확률 차이 (로봇 지표 탭의 데이터셋 표)</td><td>데이터셋을 하나씩 빼고 학습해 라벨 기준 차이 확인</td></tr>
<tr><td>3</td><td>IoU 낮은 정답 (mAP@0.5:0.95 낮음)</td><td>헐거운 라벨 수정</td></tr>
<tr><td>4</td><td>ripe:unripe ≥ 3:1</td><td>적은 클래스 이미지 더 자주 뽑기 → unripe 재현율↑, 오수확률↓</td></tr>
<tr><td>5</td><td>2클래스 데이터 부족</td><td>StrawDI 숙도 의사 라벨 + conf 0.3~0.7만 사람 검수</td></tr>
<tr><td>6</td><td>헛탐지 많음 (배경→ripe 높음)</td><td>배경·하드 네거티브 5~10 %</td></tr>
<tr><td>7</td><td>실물 준비</td><td>D455 실촬영 100~200장, 테스트 전용</td></tr>
</table>

<h3>참고 자료 (문서 '참고 자료' 절)</h3>
<ul>
<li>[S1] Kapoor &amp; Narayanan (2023). Leakage and the reproducibility crisis in ML-based science. <i>Patterns</i> 4(9).</li>
<li>[S9] Maji et al. (2022). YOLO-Pose. CVPRW 2022. arXiv:2204.06806</li>
<li>[S12] Lin et al. (2014). Microsoft COCO. ECCV 2014. cocodataset.org/#detection-eval, #keypoints-eval</li>
<li>[S13] Yang &amp; Ramanan (2013). Articulated Human Detection with Flexible Mixtures of Parts. IEEE TPAMI 35(12). (PCK)</li>
<li>[S18] Lin et al. (2017). Focal Loss for Dense Object Detection. ICCV 2017. arXiv:1708.02002</li>
<li>[S14] Sagonas et al. (2016). 300 Faces In-The-Wild Challenge. Image and Vision Computing 47. (NME)</li>
</ul>
<p>⚠ 문서에 따르면 논문 서지 정보 일부는 기억에 의존했으므로 발표 전에 각 링크에서 다시 확인해야 한다.</p>
"""


def fmt(v, f):
    if v is None or (isinstance(v, float) and math.isnan(v)):
        return "—"
    return f.format(v)


def judge(v, target):
    """목표 대비 판정: (글자, 배경색)."""
    if target is None:
        return "목표 없음", NONE
    if v is None or (isinstance(v, float) and math.isnan(v)):
        return "값 없음", NONE
    op, t = target
    ok = v >= t if op == ">=" else v <= t
    return ("통과" if ok else "미달") + f" ({op} {t:g})", GOOD if ok else BAD


def item(text, bg=None, bold=False, align=Qt.AlignCenter):
    it = QTableWidgetItem(str(text))
    it.setFlags(it.flags() & ~Qt.ItemIsEditable)
    it.setTextAlignment(int(align | Qt.AlignVCenter))
    if bg is not None:
        it.setBackground(QBrush(bg))
    if bold:
        f = it.font()
        f.setBold(True)
        it.setFont(f)
    return it


class ImageView(QLabel):
    """창 크기에 맞춰 비율을 유지하며 축소해 보여 주는 이미지."""

    def __init__(self):
        super().__init__()
        self.setAlignment(Qt.AlignCenter)
        self.setMinimumSize(200, 150)
        self._pm = None

    def set_path(self, path: Path | None):
        self._pm = QPixmap(str(path)) if path and path.exists() else None
        if self._pm is None or self._pm.isNull():
            self._pm = None
            self.setText("이미지 없음")
        self._rescale()

    def resizeEvent(self, e):
        super().resizeEvent(e)
        self._rescale()

    def _rescale(self):
        if self._pm is not None:
            self.setPixmap(self._pm.scaled(self.size(), Qt.KeepAspectRatio, Qt.SmoothTransformation))


class ConfChart(QWidget):
    """conf 임계값별 오수확률·배경→ripe·누락률 선 그래프."""

    SERIES = [("false_harvest_rate", "오수확률", QColor("#d62728")),
              ("bg_as_ripe_rate", "배경→ripe", QColor("#ff7f0e")),
              ("miss_rate", "누락률", QColor("#1f77b4"))]

    def __init__(self):
        super().__init__()
        self.setMinimumHeight(260)
        self.data = {}  # key -> [값 per CONFS]

    def set_data(self, by_conf: dict, b: str):
        self.data = {k: [by_conf.get(c, {}).get(b, {}).get(k, float("nan")) for c in CONFS] for k, _, _ in self.SERIES}
        self.update()

    def paintEvent(self, e):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        p.fillRect(self.rect(), Qt.white)
        L, R, T, B = 60, 150, 20, 48
        w, h = self.width() - L - R, self.height() - T - B
        if w <= 0 or h <= 0 or not self.data:
            return
        vals = [v for s in self.data.values() for v in s if not math.isnan(v)]
        ymax = max(0.05, max(vals) * 1.15) if vals else 1.0
        X = lambda i: L + w * i / (len(CONFS) - 1)
        Y = lambda v: T + h * (1 - v / ymax)
        p.setPen(QPen(QColor("#cccccc")))
        for k in range(6):  # 가로 눈금
            v = ymax * k / 5
            p.drawLine(QPointF(L, Y(v)), QPointF(L + w, Y(v)))
            p.setPen(Qt.black)
            p.drawText(QRectF(0, Y(v) - 8, L - 6, 16), Qt.AlignRight | Qt.AlignVCenter, f"{v * 100:.1f}%")
            p.setPen(QPen(QColor("#cccccc")))
        p.setPen(Qt.black)
        for i, c in enumerate(CONFS):
            p.drawText(QRectF(X(i) - 20, T + h + 4, 40, 16), Qt.AlignCenter, c)
        p.drawText(QRectF(L, T + h + 24, w, 18), Qt.AlignCenter, "conf 임계값 (로봇 기준 0.5)")
        pen = QPen(QColor("#d62728"), 1, Qt.DashLine)  # 오수확률 목표 3 %
        p.setPen(pen)
        if 0.03 <= ymax:
            p.drawLine(QPointF(L, Y(0.03)), QPointF(L + w, Y(0.03)))
            p.drawText(QPointF(L + w + 4, Y(0.03) + 4), "오수확률 목표 3%")
        p.setPen(QPen(QColor("#888888"), 1, Qt.DotLine))
        p.drawLine(QPointF(X(CONFS.index(CP3)), T), QPointF(X(CONFS.index(CP3)), T + h))
        for n, (k, name, col) in enumerate(self.SERIES):
            p.setPen(QPen(col, 2))
            pts = [(X(i), Y(v)) for i, v in enumerate(self.data[k]) if not math.isnan(v)]
            for (x1, y1), (x2, y2) in zip(pts, pts[1:]):
                p.drawLine(QPointF(x1, y1), QPointF(x2, y2))
            p.setBrush(col)
            for x, y in pts:
                p.drawEllipse(QPointF(x, y), 3, 3)
            ly = T + 10 + n * 20  # 범례
            p.drawLine(QPointF(L + w + 10, ly), QPointF(L + w + 30, ly))
            p.setPen(Qt.black)
            p.drawText(QPointF(L + w + 36, ly + 4), name)


class Viewer(QMainWindow):
    def __init__(self, metrics_dir: Path):
        super().__init__()
        self.metrics_dir = metrics_dir
        self.cur = None  # 현재 robot_metrics.json 내용
        self.cur_dir = None
        self.setWindowTitle("딸기 모델 평가 결과")
        self.resize(1400, 900)

        self.runs = QListWidget()
        self.runs.currentTextChanged.connect(self.load_run)
        btn = QPushButton("새로고침")
        btn.clicked.connect(self.refresh)
        left = QWidget()
        lv = QVBoxLayout(left)
        lv.addWidget(QLabel("평가 결과 (metrics/eval)"))
        lv.addWidget(self.runs)
        lv.addWidget(btn)

        self.tabs = QTabWidget()
        self.tabs.addTab(self._summary_tab(), "요약")
        self.tabs.addTab(self._robot_tab(), "로봇 지표")
        self.tabs.addTab(self._plots_tab(), "그래프")
        self.tabs.addTab(self._preds_tab(), "예측 이미지")
        self.tabs.addTab(self._compare_tab(), "실험 비교")
        self.tabs.addTab(self._guide_tab(), "해석 방법")

        sp = QSplitter()
        sp.addWidget(left)
        sp.addWidget(self.tabs)
        sp.setSizes([260, 1140])
        self.setCentralWidget(sp)
        self.refresh()

    # ---------- 탭 구성 ----------
    def _summary_tab(self):
        w = QWidget()
        v = QVBoxLayout(w)
        self.info = QLabel()
        self.info.setTextInteractionFlags(Qt.TextSelectableByMouse)
        v.addWidget(self.info)
        self.sel_lbl = QLabel()
        self.sel_lbl.setWordWrap(True)
        v.addWidget(self.sel_lbl)
        self.sel_tbl = QTableWidget(3, len(CONFS))
        self.sel_tbl.setHorizontalHeaderLabels([f"conf {c}" for c in CONFS])
        self.sel_tbl.setVerticalHeaderLabels([f"오수확률 (≤ {SEL_FHR:.0%})", f"누락률 (≤ {SEL_MISS:.0%})", "판정"])
        self.sel_tbl.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self.sel_tbl.setFixedHeight(120)
        v.addWidget(self.sel_tbl)
        self.sum_tbl = QTableWidget(0, 5)
        self.sum_tbl.setHorizontalHeaderLabels(["지표", "값", "판정 (목표 [제안])", "해석", "근거"])
        hh = self.sum_tbl.horizontalHeader()
        for i, m in enumerate([QHeaderView.ResizeToContents] * 3 + [QHeaderView.Stretch, QHeaderView.ResizeToContents]):
            hh.setSectionResizeMode(i, m)
        self.sum_tbl.setWordWrap(True)
        hh.sectionResized.connect(lambda *_: self.sum_tbl.resizeRowsToContents())  # 열 너비가 정해진 뒤 행 높이 맞춤
        self.sum_tbl.verticalHeader().setVisible(False)
        v.addWidget(self.sum_tbl)
        return w

    def _robot_tab(self):
        w = QWidget()
        v = QVBoxLayout(w)
        top = QHBoxLayout()
        self.conf_cb, self.bin_cb = QComboBox(), QComboBox()
        self.conf_cb.addItems(CONFS)
        self.conf_cb.setCurrentText(CP3)
        for k, name in BINS.items():
            self.bin_cb.addItem(name, k)
        self.conf_cb.currentTextChanged.connect(self.show_robot)
        self.bin_cb.currentIndexChanged.connect(self.show_robot)
        top.addWidget(QLabel("conf"))
        top.addWidget(self.conf_cb)
        top.addWidget(QLabel("박스 크기 구간"))
        top.addWidget(self.bin_cb)
        top.addStretch()
        v.addLayout(top)

        mid = QHBoxLayout()
        left = QVBoxLayout()
        left.addWidget(QLabel("혼동 행렬 (개수 / 행 비율). 빨간 굵은 칸 d = unripe를 ripe로 = 오수확률 원인"))
        self.cm_tbl = QTableWidget(3, 3)
        self.cm_tbl.setHorizontalHeaderLabels(COLS)
        self.cm_tbl.setVerticalHeaderLabels(ROWS)
        self.cm_tbl.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self.cm_tbl.verticalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self.cm_tbl.setMinimumHeight(180)
        left.addWidget(self.cm_tbl)
        self.rates = QLabel()
        left.addWidget(self.rates)
        mid.addLayout(left, 1)
        right = QVBoxLayout()
        right.addWidget(QLabel("conf 임계값별 변화 (선택한 크기 구간)"))
        self.chart = ConfChart()
        right.addWidget(self.chart, 1)
        mid.addLayout(right, 1)
        v.addLayout(mid)

        v.addWidget(QLabel("데이터셋별 (conf 0.5, 전체 크기) — 차이가 크면 라벨 기준 차이 의심 (근거 문서 3.5 2번)"))
        self.ds_tbl = QTableWidget(0, 4)
        self.ds_tbl.setHorizontalHeaderLabels(["데이터셋", "오수확률", "배경→ripe", "누락률"])
        self.ds_tbl.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self.ds_tbl.verticalHeader().setVisible(False)
        self.ds_tbl.setMaximumHeight(130)
        v.addWidget(self.ds_tbl)
        return w

    def _plots_tab(self):
        w = QWidget()
        v = QVBoxLayout(w)
        top = QHBoxLayout()
        self.plot_cb = QComboBox()
        self.plot_cb.currentIndexChanged.connect(lambda _: self.plot_img.set_path(self.plot_cb.currentData()))
        top.addWidget(QLabel("그래프 (Ultralytics val)"))
        top.addWidget(self.plot_cb, 1)
        v.addLayout(top)
        self.plot_img = ImageView()
        v.addWidget(self.plot_img, 1)
        return w

    def _preds_tab(self):
        w = QWidget()
        v = QVBoxLayout(w)
        top = QHBoxLayout()
        self.batch_cb = QComboBox()
        self.batch_cb.currentIndexChanged.connect(self.show_batch)
        top.addWidget(QLabel("배치"))
        top.addWidget(self.batch_cb)
        top.addWidget(QLabel("왼쪽 = 정답, 오른쪽 = 예측. Ultralytics val이 저장한 처음 3개 배치만 있음."))
        top.addStretch()
        v.addLayout(top)
        h = QHBoxLayout()
        self.lab_img, self.pred_img = ImageView(), ImageView()
        h.addWidget(self.lab_img)
        h.addWidget(self.pred_img)
        v.addLayout(h, 1)
        return w

    def _compare_tab(self):
        w = QWidget()
        v = QVBoxLayout(w)
        v.addWidget(QLabel("<b>모델 선택</b> (근거 문서 3.6) — metrics/eval의 모든 평가를 기준으로 판정. "
                           "val만 순위를 매기며, 합격 모델끼리는 오수확률 낮은 순."))
        self.rank_tbl = QTableWidget()
        self.rank_tbl.verticalHeader().setVisible(False)
        self.rank_tbl.setMaximumHeight(220)
        v.addWidget(self.rank_tbl)
        v.addWidget(QLabel("metrics/results.csv — 같은 data·split끼리 비교. 열마다 가장 좋은 값을 초록색으로 표시 "
                           "(같은 data·split 안에서). 하이퍼파라미터 판단은 val로만 (근거 문서 3.1)."))
        self.cmp_tbl = QTableWidget()
        self.cmp_tbl.verticalHeader().setVisible(False)
        v.addWidget(self.cmp_tbl)
        return w

    def _guide_tab(self):
        w = QWidget()
        v = QVBoxLayout(w)
        tb = QTextBrowser()
        tb.setHtml(GUIDE)
        v.addWidget(tb)
        btn = QPushButton(f"근거 문서 열기 ({DOC.name})")
        btn.clicked.connect(lambda: QDesktopServices.openUrl(QUrl.fromLocalFile(str(DOC))))
        btn.setEnabled(DOC.exists())
        v.addWidget(btn)
        return w

    # ---------- 데이터 ----------
    def refresh(self):
        cur = self.runs.currentItem().text() if self.runs.currentItem() else None
        self.runs.clear()
        ev = self.metrics_dir / "eval"
        names = sorted(p.parent.name for p in ev.glob("*/robot_metrics.json")) if ev.exists() else []
        self.runs.addItems(names)
        if names:
            self.runs.setCurrentRow(names.index(cur) if cur in names else 0)
        self.load_compare()
        self.load_ranking(names)

    def load_ranking(self, names):
        rows = []
        for n in names:
            d = json.loads((self.metrics_dir / "eval" / n / "robot_metrics.json").read_text())
            c, r, ok = select_conf(d["robot_by_conf"])
            rows.append((n, d["split"], c, r, ok))
        val_ok = sorted((x for x in rows if x[1] == "val" and x[4]), key=lambda x: x[3]["false_harvest_rate"])
        rank = {x[0]: i + 1 for i, x in enumerate(val_ok)}
        rows.sort(key=lambda x: (rank.get(x[0], 999), x[0]))
        t = self.rank_tbl
        t.clear()
        hdr = ["순위", "평가", "split", "최적 conf", "오수확률 10~70", "누락률 10~70", "판정"]
        t.setColumnCount(len(hdr))
        t.setHorizontalHeaderLabels(hdr)
        t.setRowCount(len(rows))
        for i, (n, sp, c, r, ok) in enumerate(rows):
            bg = GOOD if ok else BAD
            verdict = ("합격" if ok else ("미달: 오수확률 만족 conf 없음" if c is None else "미달: 누락률")) + \
                ("" if sp == "val" else " (val 아님, 순위 제외)")
            vals = [rank.get(n, "—"), n, sp, c or "—",
                    fmt(r["false_harvest_rate"], "{:.2%}") if r else "—", fmt(r["miss_rate"], "{:.2%}") if r else "—",
                    verdict]
            for j, v in enumerate(vals):
                t.setItem(i, j, item(v, bg if j == 6 else None, bold=rank.get(n) == 1))
        t.resizeColumnsToContents()
        t.horizontalHeader().setStretchLastSection(True)

    def load_run(self, name: str):
        if not name:
            return
        self.cur_dir = self.metrics_dir / "eval" / name
        self.cur = json.loads((self.cur_dir / "robot_metrics.json").read_text())
        d = self.cur
        n = d["robot_by_conf"].get("gt_boxes_per_size_bin", {})
        nk = d["robot_by_conf"].get("keypoints_conf0.5", {}).get("n_kpt", "—")
        self.info.setText(f"<b>{name}</b><br>가중치: {d['weights']}<br>데이터: {d['data']} &nbsp; split: <b>{d['split']}</b>"
                          f"<br>정답 박스 수 (크기 구간): {n} &nbsp; 키포인트 평가 딸기 수: {nk}"
                          + ("<br><span style='color:#b00'>※ test split — 마지막 판정에만 쓰는 결과 (근거 문서 3.1)</span>"
                             if d["split"] == "test" else ""))
        self.show_selection()
        self.show_summary()
        self.show_robot()
        self.load_images()

    def show_selection(self):
        rb = self.cur["robot_by_conf"]
        c, r, ok = select_conf(rb)
        n = rb.get("gt_boxes_per_size_bin", {}).get(SEL_BIN, "—")
        head = (f"<b>모델 선택 기준 판정</b> (근거 문서 3.6 [결정]) — 10~70 px 구간(정답 박스 {n}개), "
                f"conf 0.3~0.7 중 오수확률 ≤ {SEL_FHR:.0%}인 conf에서 누락률이 가장 낮은 값을 이 모델의 conf로 씀<br>")
        if c is None:
            verdict = (f"<span style='color:#b00'><b>미달</b>: 오수확률 ≤ {SEL_FHR:.0%}를 만족하는 conf 없음 → "
                       f"추가 학습 대상 (<code>train.py --balance</code>: 클래스 균형 + patience 50)</span>")
        elif not ok:
            verdict = (f"<span style='color:#b00'><b>미달</b>: 최적 conf {c}에서 오수확률 {r['false_harvest_rate']:.2%}, "
                       f"누락률 {r['miss_rate']:.2%} &gt; {SEL_MISS:.0%} → 추가 학습 대상 (<code>train.py --balance</code>)</span>")
        else:
            verdict = (f"<span style='color:#070'><b>합격</b>: 최적 conf {c}, 오수확률 {r['false_harvest_rate']:.2%}, "
                       f"누락률 {r['miss_rate']:.2%}. 합격 모델이 여럿이면 오수확률 낮은 쪽 (실험 비교 탭)</span>")
        if self.cur["split"] != "val":
            verdict += f"<br><span style='color:#b00'>※ split = {self.cur['split']}: 모델 선택은 val 결과로만 (근거 문서 3.1)</span>"
        self.sel_lbl.setText(head + verdict)
        for j, cf in enumerate(CONFS):
            m = rb.get(cf, {}).get(SEL_BIN, {})
            f, mi = m.get("false_harvest_rate", float("nan")), m.get("miss_rate", float("nan"))
            fok, mok = (not math.isnan(f)) and f <= SEL_FHR, (not math.isnan(mi)) and mi <= SEL_MISS
            self.sel_tbl.setItem(0, j, item(fmt(f, "{:.2%}"), GOOD if fok else BAD))
            self.sel_tbl.setItem(1, j, item(fmt(mi, "{:.2%}"), GOOD if mok else BAD))
            tag = ("선택 · " if cf == c else "") + ("통과" if fok and mok else "미달")
            self.sel_tbl.setItem(2, j, item(tag, GOOD if fok and mok else BAD, bold=cf == c))

    def show_summary(self):
        t = self.sum_tbl
        t.setRowCount(len(SUMMARY))
        for r, (name, get, target, f, desc, src) in enumerate(SUMMARY):
            try:
                v = get(self.cur)
            except (KeyError, TypeError):
                v = None
            j, bg = judge(v, target)
            t.setItem(r, 0, item(name, bold=True, align=Qt.AlignLeft))
            t.setItem(r, 1, item(fmt(v, f), bg))
            t.setItem(r, 2, item(j, bg))
            t.setItem(r, 3, item(desc, align=Qt.AlignLeft))
            t.setItem(r, 4, item(src, align=Qt.AlignLeft))
        t.resizeRowsToContents()

    def show_robot(self):
        if not self.cur:
            return
        rb = self.cur["robot_by_conf"]
        b = self.bin_cb.currentData()
        r = rb.get(self.conf_cb.currentText(), {}).get(b)
        self.chart.set_data(rb, b)
        if not r:
            return
        cm = r["matrix_rows_gt_cols_pred"]
        for i in range(3):
            tot = sum(cm[i])
            for j in range(3):
                if i == 2 and j == 2:  # 배경→배경은 정의되지 않음
                    self.cm_tbl.setItem(i, j, item("—", NONE))
                    continue
                frac = cm[i][j] / tot if tot else 0
                base = QColor("#2ca02c") if i == j else QColor("#d62728")
                bg = QColor(base)
                bg.setAlphaF(0.1 + 0.6 * frac)
                it = item(f"{cm[i][j]}\n({frac:.1%})", bg, bold=(i, j) in ((1, 0), (2, 0)))
                if (i, j) == (1, 0):
                    it.setForeground(QBrush(QColor("#a00000")))
                self.cm_tbl.setItem(i, j, it)
        ft, bt, mt = r["false_harvest_rate"], r["bg_as_ripe_rate"], r["miss_rate"]
        ok = "통과" if not math.isnan(ft) and ft <= 0.03 else "미달"
        self.rates.setText(f"<b>오수확률</b> {fmt(ft, '{:.2%}')} (목표 ≤ 3 % [제안]: {ok}) &nbsp; "
                           f"<b>배경→ripe</b> {fmt(bt, '{:.2%}')} &nbsp; <b>누락률</b> {fmt(mt, '{:.2%}')}<br>"
                           f"매칭 쌍 {r['matched']}개, 박스 중심 오차 중앙값 {fmt(r['center_err_px_median'], '{:.2f}')} px")
        ds = rb.get("by_dataset_conf0.5", {})
        self.ds_tbl.setRowCount(len(ds))
        for i, (name, m) in enumerate(ds.items()):
            self.ds_tbl.setItem(i, 0, item(name))
            for j, k in enumerate(["false_harvest_rate", "bg_as_ripe_rate", "miss_rate"], 1):
                self.ds_tbl.setItem(i, j, item(fmt(m.get(k), "{:.2%}")))

    def load_images(self):
        self.plot_cb.clear()
        dirs = [self.cur_dir, self.cur_dir.with_name(self.cur_dir.name + "_kpt")]
        for d in dirs:
            for p in sorted(d.glob("*.png")) if d.exists() else []:
                self.plot_cb.addItem(f"{d.name}/{p.name}", p)
        self.batch_cb.clear()
        for p in sorted(self.cur_dir.glob("val_batch*_labels.jpg")):
            self.batch_cb.addItem(p.name.replace("_labels.jpg", ""), p)
        if self.plot_cb.count() == 0:
            self.plot_img.set_path(None)
        if self.batch_cb.count() == 0:
            self.lab_img.set_path(None)
            self.pred_img.set_path(None)

    def show_batch(self, _):
        p = self.batch_cb.currentData()
        if p:
            self.lab_img.set_path(p)
            self.pred_img.set_path(p.with_name(p.name.replace("_labels", "_pred")))

    def load_compare(self):
        f = self.metrics_dir / "results.csv"
        rows = list(csv.DictReader(open(f, newline=""))) if f.exists() else []
        cols = [c for c in COMPARE if rows and c[0] in rows[0]]
        t = self.cmp_tbl
        t.clear()
        t.setColumnCount(3 + len(cols))
        t.setHorizontalHeaderLabels(["run", "data", "split"] + [c[1] + (" ↑" if c[2] else " ↓") for c in cols])
        t.setRowCount(len(rows))

        def num(x):
            try:
                v = float(x)
                return None if math.isnan(v) else v
            except (TypeError, ValueError):
                return None

        best = {}  # (data, split, col) -> 최고값
        for r in rows:
            for k, _, hi in cols:
                v, key = num(r.get(k)), (r["data"], r["split"], k)
                if v is not None and (key not in best or (v > best[key] if hi else v < best[key])):
                    best[key] = v
        for i, r in enumerate(rows):
            for j, k in enumerate(["run", "data", "split"]):
                t.setItem(i, j, item(r.get(k, "")))
            for j, (k, _, _) in enumerate(cols, 3):
                v = num(r.get(k))
                many = sum(1 for x in rows if (x["data"], x["split"]) == (r["data"], r["split"])) > 1
                bg = GOOD if many and v is not None and v == best.get((r["data"], r["split"], k)) else None
                t.setItem(i, j, item("—" if v is None else f"{v:g}", bg))
        t.resizeColumnsToContents()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--metrics-dir", default=str(DATA_ROOT / "metrics"), help="evaluate.py 결과 폴더 (기본 metrics/)")
    a = ap.parse_args()
    app = QApplication(sys.argv)
    app.setFont(QFont(app.font().family(), 10))
    w = Viewer(Path(a.metrics_dir))
    w.show()
    sys.exit(app.exec_())


if __name__ == "__main__":
    main()
