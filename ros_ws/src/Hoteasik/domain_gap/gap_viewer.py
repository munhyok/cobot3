"""도메인 차이 결과 뷰어 (PyQt5). compare.py 가 만든 파일만 읽는다 — 모델을 돌리지 않는다.

  <결과 폴더>/summary.json      : 지표·Δ·CI·p·판정
  <결과 폴더>/per_image.csv     : 이미지별 3×3 혼동 행렬 (a..i, 행 정답 [ripe, unripe, 배경], 열 예측)
  <결과 폴더>/predictions.json  : 이미지별 정답·예측 박스 (없으면 박스 없이 지표만)
  <결과 폴더>/conf_hist.png     : 실사·시뮬 conf 분포

탭: 요약(판정·표·CI 그림) / conf 분포 / 이미지(정답 실선·예측 점선, 누락·오탐 이미지 골라 보기) / 모종별(시뮬 모종마다 누락률)

실행 (torch 가 필요 없으므로 시스템 python 의 PyQt5):
  /usr/bin/python3 gap_viewer.py                              # 기본: $STRAWBERRY_ML_DATA/metrics/domain_gap
  /usr/bin/python3 gap_viewer.py --root ~/strawberry_ml/metrics/domain_gap
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import os
import sys
from pathlib import Path

from PyQt5.QtCore import QPointF, QRectF, Qt
from PyQt5.QtGui import QColor, QFont, QPainter, QPen, QPixmap
from PyQt5.QtWidgets import (QApplication, QComboBox, QDoubleSpinBox, QHBoxLayout, QHeaderView, QLabel, QListWidget,
                             QMainWindow, QPushButton, QSplitter, QTableWidget, QTableWidgetItem, QTabWidget,
                             QVBoxLayout, QWidget)

DATA_ROOT = Path(os.environ.get("STRAWBERRY_ML_DATA", Path.home() / "strawberry_ml")).expanduser()
DEFAULT_ROOT = DATA_ROOT / "metrics" / "domain_gap"
METRICS = ("miss_rate", "false_harvest_rate")
METRIC_KO = {"miss_rate": "누락률", "false_harvest_rate": "오수확률"}
VERDICT_KO = {"different": "인식이 다르다", "practically_same": "실용상 같다", "inconclusive": "판단 보류 (샘플 부족)"}
VERDICT_COLOR = {"different": "#c62828", "practically_same": "#2e7d32", "inconclusive": "#ef6c00"}
MARGIN = 0.10
ISSUES = [("all", "전체"), ("miss", "누락 있음 (ripe 놓침)"), ("false_harvest", "오수확 있음 (unripe→ripe)"),
          ("bg_ripe", "배경→ripe 오탐 있음")]
CLASS_NAME = {0: "ripe", 1: "unripe"}
CLASS_COLOR = {0: QColor(230, 40, 40), 1: QColor(40, 200, 60)}
CP3 = 0.5   # evaluate.py 와 같은 판정 conf


# ============================================================
# 파일 읽기·계산 (Qt 없음, 테스트 대상)
# ============================================================
def list_runs(root: Path) -> list[Path]:
    """summary.json 이 있는 결과 폴더, 최신(이름 역순) 먼저."""
    root = Path(root)
    if not root.is_dir():
        return []
    return sorted((p for p in root.iterdir() if (p / "summary.json").exists()), key=lambda p: p.name, reverse=True)


def load_run(run: Path) -> dict:
    run = Path(run)
    summary = json.loads((run / "summary.json").read_text())
    rows = []
    with open(run / "per_image.csv") as f:
        for r in csv.DictReader(f):
            rows.append({"domain": r["domain"], "stem": r["stem"], "cluster": r["cluster"],
                         "cm": [int(r[k]) for k in "abcdefghi"]})
    p = run / "predictions.json"
    preds = json.loads(p.read_text()) if p.exists() else {}
    return {"summary": summary, "rows": rows, "preds": preds, "dir": run}


def image_issues(cm: list[int]) -> set[str]:
    """3×3 (a..i) → 문제 종류. miss: ripe 정답을 놓치거나 unripe 로 봄, false_harvest: unripe 를 ripe 로,
    bg_ripe: 딸기 아닌 곳을 ripe 로."""
    a, b, c, d, e, f, g, h, i = cm
    out = set()
    if b + c > 0:
        out.add("miss")
    if d > 0:
        out.add("false_harvest")
    if g > 0:
        out.add("bg_ripe")
    return out


def filter_stems(rows: list[dict], domain: str, issue: str) -> list[str]:
    return [r["stem"] for r in rows if r["domain"] == domain and (issue == "all" or issue in image_issues(r["cm"]))]


def _rates(cm: list[int]) -> tuple[float, float]:
    a, b, c, d, e, f, g, h, i = cm
    miss = (b + c) / (a + b + c) if a + b + c else float("nan")
    fh = d / (a + d + g) if a + d + g else float("nan")
    return miss, fh


def cluster_rates(rows: list[dict], domain: str) -> list[tuple[str, int, float, float]]:
    """묶음별 (이름, 이미지 수, 누락률, 오수확률), 누락률 높은 순 (nan 은 뒤)."""
    acc: dict[str, list] = {}
    for r in rows:
        if r["domain"] != domain:
            continue
        s = acc.setdefault(r["cluster"], [0, [0] * 9])
        s[0] += 1
        s[1] = [x + y for x, y in zip(s[1], r["cm"])]
    out = [(c, n, *_rates(cm)) for c, (n, cm) in acc.items()]
    return sorted(out, key=lambda t: (math.isnan(t[2]), -t[2] if not math.isnan(t[2]) else 0, t[0]))


def fmt(v, nd: int = 4) -> str:
    return "nan" if v is None or (isinstance(v, float) and math.isnan(v)) else f"{v:.{nd}f}"


# ============================================================
# 위젯
# ============================================================
def item(text, bold: bool = False, bg: str | None = None) -> QTableWidgetItem:
    it = QTableWidgetItem(str(text))
    it.setTextAlignment(Qt.AlignCenter)
    it.setFlags(it.flags() & ~Qt.ItemIsEditable)
    if bold:
        f = it.font()
        f.setBold(True)
        it.setFont(f)
    if bg:
        it.setBackground(QColor(bg))
    return it


class ImageView(QLabel):
    """창 크기에 맞춰 비율을 유지하며 보여 주는 이미지."""

    def __init__(self):
        super().__init__()
        self.setAlignment(Qt.AlignCenter)
        self.setMinimumSize(200, 150)
        self._pm = None

    def set_path(self, path: Path | None):
        self._pm = QPixmap(str(path)) if path and Path(path).exists() else None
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


class BoxView(QWidget):
    """이미지 + 정답(실선) + 예측(점선, conf 표시). 색: ripe 빨강, unripe 초록."""

    def __init__(self):
        super().__init__()
        self.setMinimumSize(320, 320)
        self._pm, self._rec, self._conf = None, None, CP3

    def set_record(self, rec: dict | None, conf: float):
        self._rec, self._conf = rec, conf
        self._pm = None
        if rec and Path(rec["image"]).exists():
            pm = QPixmap(rec["image"])
            self._pm = None if pm.isNull() else pm
        self.update()

    def set_conf(self, conf: float):
        self._conf = conf
        self.update()

    def paintEvent(self, e):
        p = QPainter(self)
        p.fillRect(self.rect(), QColor(40, 40, 40))
        if not self._rec:
            p.setPen(Qt.white)
            p.drawText(self.rect(), Qt.AlignCenter, "이미지를 고르세요")
            return
        W, H = self._rec["W"], self._rec["H"]
        s = min(self.width() / W, self.height() / H)
        ox, oy = (self.width() - W * s) / 2, (self.height() - H * s) / 2
        target = QRectF(ox, oy, W * s, H * s)
        if self._pm is not None:
            p.drawPixmap(target, self._pm, QRectF(self._pm.rect()))
        else:
            p.fillRect(target, QColor(90, 90, 90))
            p.setPen(Qt.white)
            p.drawText(target, Qt.AlignCenter, f"이미지 파일 없음\n{self._rec['image']}")
        rect = lambda b: QRectF(ox + b[0] * s, oy + b[1] * s, (b[2] - b[0]) * s, (b[3] - b[1]) * s)  # noqa: E731
        for c, *b in self._rec["gt"]:
            p.setPen(QPen(CLASS_COLOR[int(c)], 2, Qt.SolidLine))
            p.drawRect(rect(b))
        font = QFont()
        font.setPointSize(8)
        p.setFont(font)
        for c, conf, *b in self._rec["pred"]:
            if conf < self._conf:
                continue
            p.setPen(QPen(CLASS_COLOR[int(c)].lighter(140), 2, Qt.DashLine))
            r = rect(b)
            p.drawRect(r)
            p.drawText(QPointF(r.left(), r.bottom() + 11), f"{CLASS_NAME[int(c)]} {conf:.2f}")


class CIChart(QWidget):
    """지표별 Δ(점)와 95% CI(선), 0 선과 판정 여유 +0.10 선."""

    def __init__(self):
        super().__init__()
        self.setMinimumHeight(170)
        self._ci = None

    def set_ci(self, ci: dict | None):
        self._ci = ci
        self.update()

    def paintEvent(self, e):
        p = QPainter(self)
        p.fillRect(self.rect(), Qt.white)
        if not self._ci:
            return
        vals = [v for m in METRICS for v in (self._ci[m]["lo"], self._ci[m]["hi"], self._ci[m]["delta"])
                if v is not None]
        lo, hi = min(vals + [-0.1]) - 0.05, max(vals + [MARGIN + 0.05]) + 0.05
        left, right = 110, self.width() - 240   # 오른쪽은 숫자 글자 자리
        x = lambda v: left + (v - lo) / (hi - lo) * (right - left)  # noqa: E731
        top, bottom = 20, self.height() - 30
        p.setPen(QPen(QColor(120, 120, 120), 1))
        p.drawLine(QPointF(x(0), top), QPointF(x(0), bottom))
        p.drawText(QPointF(x(0) - 4, bottom + 16), "0")
        p.setPen(QPen(QColor(200, 0, 0), 1, Qt.DashLine))
        p.drawLine(QPointF(x(MARGIN), top), QPointF(x(MARGIN), bottom))
        p.drawText(QPointF(x(MARGIN) - 14, bottom + 16), f"+{MARGIN:.2f}")
        step = (bottom - top) / (len(METRICS) + 1)
        for k, m in enumerate(METRICS):
            y = top + step * (k + 1)
            c = self._ci[m]
            p.setPen(Qt.black)
            p.drawText(QPointF(8, y + 4), f"Δ {METRIC_KO[m]}")
            if c["lo"] is None or c["hi"] is None:
                continue
            p.setPen(QPen(QColor(30, 90, 200), 3))
            p.drawLine(QPointF(x(c["lo"]), y), QPointF(x(c["hi"]), y))
            p.setBrush(QColor(30, 90, 200))
            p.drawEllipse(QPointF(x(c["delta"]), y), 5, 5)
            p.setPen(Qt.black)
            p.drawText(QPointF(x(c["hi"]) + 6, y + 4), f"{c['delta']:+.3f} [{c['lo']:+.3f}, {c['hi']:+.3f}]")


class Viewer(QMainWindow):
    def __init__(self, root: Path):
        super().__init__()
        self.root = Path(root)
        self.run = None
        self.setWindowTitle("도메인 차이 결과 (실사 vs Isaac Sim)")
        self.resize(1300, 850)

        top = QHBoxLayout()
        top.addWidget(QLabel("결과"))
        self.run_box = QComboBox()
        self.run_box.currentIndexChanged.connect(self.load_selected)
        top.addWidget(self.run_box, 1)
        btn = QPushButton("새로고침")
        btn.clicked.connect(self.refresh)
        top.addWidget(btn)
        self.verdict = QLabel()
        self.verdict.setStyleSheet("font-size: 16px; font-weight: bold; padding: 4px 10px;")
        top.addWidget(self.verdict, 2)

        self.tabs = QTabWidget()
        self.tabs.addTab(self._summary_tab(), "요약")
        self.hist = ImageView()
        self.tabs.addTab(self.hist, "conf 분포")
        self.tabs.addTab(self._image_tab(), "이미지")
        self.tabs.addTab(self._cluster_tab(), "모종별 (시뮬)")

        w = QWidget()
        lay = QVBoxLayout(w)
        lay.addLayout(top)
        lay.addWidget(self.tabs)
        self.setCentralWidget(w)
        self.refresh()

    # ---------- 탭 만들기
    def _summary_tab(self):
        w = QWidget()
        lay = QVBoxLayout(w)
        self.metric_table = QTableWidget(0, 6)
        self.metric_table.setHorizontalHeaderLabels(["지표", "실사", "시뮬", "Δ (시뮬−실사)", "95% CI", "순열 p (보조)"])
        self.metric_table.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self.metric_table.verticalHeader().setVisible(False)
        self.metric_table.setMaximumHeight(140)
        lay.addWidget(self.metric_table)
        self.ci_chart = CIChart()
        lay.addWidget(self.ci_chart)
        lay.addWidget(QLabel("10~70 px 딸기만 (D455로 0.15~1.0 m 거리, 점추정)"))
        self.focus_table = QTableWidget(0, 3)
        self.focus_table.setHorizontalHeaderLabels(["지표", "실사", "시뮬"])
        self.focus_table.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self.focus_table.verticalHeader().setVisible(False)
        self.focus_table.setMaximumHeight(110)
        lay.addWidget(self.focus_table)
        self.info = QLabel()
        self.info.setWordWrap(True)
        lay.addWidget(self.info)
        lay.addStretch(1)
        return w

    def _image_tab(self):
        left = QWidget()
        ll = QVBoxLayout(left)
        self.domain_box = QComboBox()
        self.domain_box.addItems(["sim", "real"])
        self.domain_box.currentIndexChanged.connect(self.fill_stems)
        self.issue_box = QComboBox()
        for _, label in ISSUES:
            self.issue_box.addItem(label)
        self.issue_box.currentIndexChanged.connect(self.fill_stems)
        self.conf_spin = QDoubleSpinBox()
        self.conf_spin.setRange(0.25, 1.0)
        self.conf_spin.setSingleStep(0.05)
        self.conf_spin.setValue(CP3)
        self.conf_spin.valueChanged.connect(lambda v: self.box_view.set_conf(v))
        for label, wdg in (("도메인", self.domain_box), ("보기", self.issue_box), ("예측 conf ≥", self.conf_spin)):
            row = QHBoxLayout()
            row.addWidget(QLabel(label))
            row.addWidget(wdg, 1)
            ll.addLayout(row)
        self.count_label = QLabel()
        ll.addWidget(self.count_label)
        self.stem_list = QListWidget()
        self.stem_list.currentTextChanged.connect(self.show_stem)
        ll.addWidget(self.stem_list, 1)

        right = QWidget()
        rl = QVBoxLayout(right)
        self.box_view = BoxView()
        rl.addWidget(self.box_view, 1)
        self.stem_info = QLabel()
        self.stem_info.setWordWrap(True)
        rl.addWidget(self.stem_info)
        rl.addWidget(QLabel("실선 = 정답, 점선 = 예측 (빨강 ripe, 초록 unripe). 표는 conf 0.5 기준 (evaluate.py 와 같음)."))

        sp = QSplitter()
        sp.addWidget(left)
        sp.addWidget(right)
        sp.setSizes([320, 980])
        return sp

    def _cluster_tab(self):
        w = QWidget()
        lay = QVBoxLayout(w)
        lay.addWidget(QLabel("시뮬 모종 변형별 (누락률 높은 순). 줄을 두 번 누르면 그 모종의 이미지로 갑니다."))
        self.cluster_table = QTableWidget(0, 4)
        self.cluster_table.setHorizontalHeaderLabels(["모종", "이미지", "누락률", "오수확률"])
        self.cluster_table.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self.cluster_table.verticalHeader().setVisible(False)
        self.cluster_table.cellDoubleClicked.connect(self.goto_cluster)
        lay.addWidget(self.cluster_table)
        return w

    # ---------- 채우기
    def refresh(self):
        self.run_box.blockSignals(True)
        self.run_box.clear()
        for p in list_runs(self.root):
            self.run_box.addItem(p.name, str(p))
        self.run_box.blockSignals(False)
        if self.run_box.count():
            self.load_selected()
        else:
            self.verdict.setText(f"결과 없음: {self.root}")

    def load_selected(self):
        path = self.run_box.currentData()
        if not path:
            return
        self.run = load_run(Path(path))
        s = self.run["summary"]
        v = s["verdict"]
        self.verdict.setText(f"판정: {VERDICT_KO.get(v, v)}")
        self.verdict.setStyleSheet(f"font-size: 16px; font-weight: bold; padding: 4px 10px; color: white; "
                                   f"background: {VERDICT_COLOR.get(v, '#555')};")
        self.show_summary(s)
        self.hist.set_path(self.run["dir"] / "conf_hist.png")
        self.fill_clusters()
        self.fill_stems()

    def show_summary(self, s: dict):
        t = self.metric_table
        t.setRowCount(0)
        for m in METRICS:
            c = s["ci"][m]
            bad = c["lo"] is not None and c["lo"] > MARGIN
            r = t.rowCount()
            t.insertRow(r)
            for k, val in enumerate([METRIC_KO[m], fmt(s["real"][m]), fmt(s["sim"][m]), fmt(c["delta"]),
                                     f"[{fmt(c['lo'])}, {fmt(c['hi'])}]", fmt(s["p"][m], 3)]):
                t.setItem(r, k, item(val, bold=(k == 0), bg="#ffcdd2" if bad and k in (3, 4) else None))
        r = t.rowCount()
        t.insertRow(r)
        drop = s.get("ap50_drop")
        ap_bad = drop is not None and drop > MARGIN
        for k, val in enumerate(["ripe AP50", fmt(s["real"]["ripe_ap50"]), fmt(s["sim"]["ripe_ap50"]),
                                 fmt(-drop if drop is not None else None), "-", "-"]):
            t.setItem(r, k, item(val, bold=(k == 0), bg="#ffcdd2" if ap_bad and k == 3 else None))
        self.ci_chart.set_ci(s["ci"])
        ft = self.focus_table
        ft.setRowCount(0)
        for m in METRICS:
            r = ft.rowCount()
            ft.insertRow(r)
            for k, val in enumerate([METRIC_KO[m], fmt(s["focus_bin"]["real"][m]), fmt(s["focus_bin"]["sim"][m])]):
                ft.setItem(r, k, item(val, bold=(k == 0)))
        self.info.setText(
            f"실사 이미지 {s['real']['n_images']}장 · 시뮬 이미지 {s['sim']['n_images']}장 / 모종 {s['sim']['n_clusters']}개. "
            f"판정 규칙 (여유 {MARGIN:.2f}): 어느 지표든 Δ CI 하한 > {MARGIN:.2f} 이거나 ripe AP50 이 {MARGIN:.2f} 넘게 "
            f"떨어지면 '다르다', 모든 CI 상한 < {MARGIN:.2f} 이고 AP50 하락 ≤ {MARGIN:.2f} 이면 '실용상 같다', "
            "그 밖은 '판단 보류'. 빨간 칸 = 판정 기준을 넘은 값. 순열 p 는 '차이가 우연인가'만 답하는 보조 값.")

    def fill_clusters(self):
        t = self.cluster_table
        t.setRowCount(0)
        for c, n, miss, fh in cluster_rates(self.run["rows"], "sim"):
            r = t.rowCount()
            t.insertRow(r)
            for k, val in enumerate([c, n, fmt(miss), fmt(fh)]):
                t.setItem(r, k, item(val))

    def fill_stems(self):
        if not self.run:
            return
        domain = self.domain_box.currentText()
        issue = ISSUES[self.issue_box.currentIndex()][0]
        stems = filter_stems(self.run["rows"], domain, issue)
        total = len(filter_stems(self.run["rows"], domain, "all"))
        self.stem_list.blockSignals(True)
        self.stem_list.clear()
        self.stem_list.addItems(stems)
        self.stem_list.blockSignals(False)
        self.count_label.setText(f"{len(stems)} / {total} 장")
        self.box_view.set_record(None, self.conf_spin.value())
        self.stem_info.setText("" if self.run["preds"] else
                               "predictions.json 이 없는 결과입니다 (compare.py 를 다시 돌리면 박스가 보입니다).")

    def show_stem(self, stem: str):
        if not stem or not self.run:
            return
        row = next(r for r in self.run["rows"] if r["stem"] == stem)
        rec = self.run["preds"].get(stem)
        self.box_view.set_record(rec, self.conf_spin.value())
        a, b, c, d, e, f, g, h, i = row["cm"]
        issues = image_issues(row["cm"])
        names = {k: v for k, v in ISSUES}
        self.stem_info.setText(
            f"<b>{stem}</b> (묶음 {row['cluster']}) — "
            f"정답 ripe {a + b + c}개 중 맞춤 {a}, unripe로 봄 {b}, 놓침 {c} · "
            f"정답 unripe {d + e + f}개 중 ripe로 봄 {d}, 맞춤 {e}, 놓침 {f} · "
            f"배경을 ripe {g}, unripe {h}로 봄"
            + (f" — <span style='color:#c62828'>{', '.join(names[k] for k in sorted(issues))}</span>" if issues else "")
            + ("" if rec else " (박스 정보 없음)"))

    def goto_cluster(self, row: int, _col: int):
        cluster = self.cluster_table.item(row, 0).text()
        self.domain_box.setCurrentText("sim")
        self.issue_box.setCurrentIndex(0)
        self.fill_stems()
        for k in range(self.stem_list.count()):
            if self.stem_list.item(k).text().startswith(cluster + "_v"):
                self.stem_list.setCurrentRow(k)
                break
        self.tabs.setCurrentIndex(2)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--root", default=str(DEFAULT_ROOT), help="compare.py 결과 폴더들이 있는 곳")
    a = ap.parse_args()
    app = QApplication(sys.argv)
    v = Viewer(Path(a.root).expanduser())
    v.show()
    sys.exit(app.exec_())


if __name__ == "__main__":
    main()
