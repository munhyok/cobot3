// 통계 페이지의 세션 비교: 고른 세션만으로 수확 결과와 수확률 그래프를 그리고, 평가 지표를 표로 나란히 놓는다.

import { duration, sessionTime } from "./session_menu.js";
import { METRICS, rateOf } from "./zone_map.js";

const MAX_PICKED = 5; // 이보다 많으면 표의 칸과 막대가 좁아진다
// 지표 아래에 놓는 줄
const COUNTS = [
  { label: "상자에 적재", show: (sum) => `${sum.placed}개` },
  { label: "전체 진행 시간", time: true }, // 세션 목록의 진행 시간과 같은 값
  { label: "진행한 구역", show: (sum) => `${sum.zones}개` },
];

function html(tag, className, ...children) {
  const el = document.createElement(tag);
  el.className = className;
  el.append(...children);
  return el;
}

const nameOf = (id) => {
  const at = sessionTime(id);
  return at ? `${at.date} ${at.time}` : id;
};

export class SessionCompare {
  // charts: 고른 세션만 그릴 그래프들,  totals(s): 그 세션의 단계별 합계,  lineLegend(sessions): 꺾은선의 범례
  constructor(root, { charts, totals, lineLegend }) {
    this.root = root;
    this.el = (name) => root.querySelector(`[data-compare="${name}"]`);
    Object.assign(this, { charts, totals, lineLegend });
    this.sessions = []; // 오래된 것부터
    this.picked = new Set();
    this.sums = new Map(); // 세션 -> { key, sum, failed }. sum 이 null 이면 계산하지 않는 세션
    this.loading = new Set();
    this.shown = false;
  }

  setShown(shown) {
    this.shown = shown;
    this.root.hidden = !shown;
    if (shown) this.render();
  }

  setSessions(sessions) {
    this.sessions = sessions;
    for (const id of this.picked) if (!sessions.some((s) => s.id === id)) this.picked.delete(id); // 삭제된 세션
    if (this.shown) this.render();
  }

  chosen() {
    return this.sessions.filter((s) => this.picked.has(s.id));
  }

  render() {
    const list = this.chosen();
    this.renderList();
    this.charts.forEach((c) => c.set(list, -1));
    this.el("lines-legend").replaceChildren(...this.lineLegend(list));
    this.renderTable(list);
    for (const s of list) this.load(s);
  }

  // 최근 세션이 위
  renderList() {
    const rows = [...this.sessions].reverse().map((s) => ({ id: s.id, on: this.picked.has(s.id), text: `${s.attempts}개 시도` }));
    const full = this.picked.size >= MAX_PICKED;
    const state = JSON.stringify([rows, full]);
    if (state === this.listState) return; // 그대로면 다시 만들지 않아서, 누르던 자리를 잃지 않는다
    this.listState = state;
    this.el("count").textContent = `${this.picked.size}개 선택 (최대 ${MAX_PICKED}개)`;
    this.el("list").replaceChildren(
      ...rows.map(({ id, on, text }) => {
        const box = html("input", "");
        box.type = "checkbox";
        box.checked = on;
        box.disabled = full && !on;
        box.addEventListener("change", () => {
          this.picked[box.checked ? "add" : "delete"](id);
          this.render();
        });
        return html("label", box.disabled ? "off" : "", box, html("span", "", nameOf(id), html("small", "", text)));
      }),
    );
    if (!rows.length) this.el("list").append(html("p", "compare-empty", "수확 기록이 있는 세션이 없습니다"));
  }

  // 시도나 성공 수가 바뀐 세션만 다시 읽는다. 읽지 못했으면 다음 갱신 때 다시 읽는다
  async load(s) {
    const key = `${s.attempts}/${s.success}`;
    if (this.sums.get(s.id)?.key === key || this.loading.has(s.id)) return;
    this.loading.add(s.id);
    try {
      this.sums.set(s.id, { key, sum: await this.totals(s) });
    } catch (_) {
      this.sums.set(s.id, { failed: true });
    }
    this.loading.delete(s.id);
    if (this.shown) this.renderTable(this.chosen());
  }

  renderTable(list) {
    if (!list.length) {
      return this.el("table").replaceChildren(html("p", "compare-empty", `왼쪽에서 비교할 세션을 골라 주세요 (최대 ${MAX_PICKED}개)`));
    }
    const sums = list.map((s) => this.sums.get(s.id));
    const cell = (tag, i, ...children) => {
      const el = html(tag, "", ...children);
      el.dataset.col = i;
      return el;
    };
    const text = (entry, value) => (!entry ? "읽는 중" : entry.failed ? "읽지 못함" : entry.sum ? value(entry.sum) : "-");
    // 값이 없는 칸에 커서를 올리면 까닭이 나온다
    const valueCell = (e, i, shown) => {
      const el = cell("td", i, shown);
      if (e && !e.failed && !e.sum) el.title = "통로 번호를 바꾸기 전 세션이라 계산하지 않습니다";
      return el;
    };
    const head = html("tr", "", html("th", "", "항목"), ...list.map((s, i) => cell("th", i, nameOf(s.id))));
    const counts = COUNTS.map(({ label, show, time }) => {
      if (time) return html("tr", "", html("td", "", label), ...list.map((s, i) => cell("td", i, s.start === null ? "-" : duration(s.end - s.start))));
      return html("tr", "", html("td", "", label), ...sums.map((e, i) => valueCell(e, i, text(e, show))));
    });
    // 첫 줄(전체 수확 완료율)만 굵게 보인다
    const rates = METRICS.map((metric, m) => {
      const row = html("tr", m ? "" : "main", html("td", "", metric.label), ...sums.map((e, i) => valueCell(e, i, text(e, (sum) => rateOf(sum, metric)))));
      row.title = metric.help;
      return row;
    });
    this.el("table").replaceChildren(html("table", "compare-table", html("thead", "", head), html("tbody", "", ...rates, ...counts)));
    this.hover(this.active ?? -1);
  }

  // 그래프에서 커서를 올린 세션을 두 그래프와 표에서 함께 표시한다
  hover(i) {
    this.active = i;
    this.charts.forEach((c) => c.highlight(i));
    for (const el of this.el("table").querySelectorAll("[data-col]")) el.classList.toggle("active", Number(el.dataset.col) === i);
  }
}
