// 통계 페이지: 세션을 x축에 두고 수확 결과, 수확률, 실패 원인을 비교한다.
// 세 그래프는 같은 세션 순서를 쓰고, 한 곳에 마우스를 올리면 세 그래프에서 같은 세션이 함께 표시된다.

import { FAIL_REASONS } from "./berry_page.js";
import { countGroups } from "./harvest_results.js";
import { SessionDetail } from "./session_detail.js";
import { sessionTime } from "./session_menu.js";
import { ZoneMap } from "./zone_map.js";

const POLL_MS = 15000;
const RETRY_MS = 3000;
const MIN_BAND = 46; // 세션 하나의 최소 폭 [px]. 이보다 좁아지면 옆으로 스크롤한다
const TOP = 22;
const BOTTOM = 38;
const AXIS_W = 44;
const NS = "http://www.w3.org/2000/svg";
const REASONS = [...Object.entries(FAIL_REASONS).map(([key, { short }]) => ({ key, label: short })), { key: "OTHER", label: "기타", optional: true }];

const rateText = (s) => `${((s.success / s.attempts) * 100).toFixed(1)}%`;

function svg(tag, attrs, text) {
  const el = document.createElementNS(NS, tag);
  for (const [k, v] of Object.entries(attrs)) el.setAttribute(k, v);
  if (text !== undefined) el.textContent = text;
  return el;
}

function html(tag, className, ...children) {
  const el = document.createElement(tag);
  el.className = className;
  el.append(...children);
  return el;
}

// 개수 눈금: 정수로 최대 5칸
function countTicks(max) {
  let step = 1;
  for (let p = 1; max / step > 5; p *= 10) step = [2 * p, 5 * p, 10 * p].find((s) => max / s <= 5) ?? 10 * p;
  const ticks = [0];
  while (ticks.at(-1) < max) ticks.push(ticks.at(-1) + step);
  return ticks;
}

// 바닥은 각지고 위쪽만 둥근 막대
function bar(x, width, yTop, yBottom, className, round = true) {
  const r = round ? Math.min(4, width / 2, yBottom - yTop) : 0;
  const d = `M${x} ${yBottom}V${yTop + r}Q${x} ${yTop} ${x + r} ${yTop}H${x + width - r}Q${x + width} ${yTop} ${x + width} ${yTop + r}V${yBottom}Z`;
  return svg("path", { d, class: className });
}

// 그래프 하나. 왼쪽 눈금은 고정하고 나머지만 옆으로 스크롤한다
class SessionChart {
  // spec: { ticks(sessions), unit, draw(g, sessions, { x, y, band }) }
  constructor(root, spec, { onHover, onSelect }) {
    this.spec = spec;
    this.axis = svg("svg", { class: "stat-axis", width: AXIS_W });
    this.plot = svg("svg", { class: "stat-plot" });
    this.scroll = html("div", "stat-scroll", this.plot);
    root.append(this.axis, this.scroll);
    this.sessions = [];
    this.active = -1;
    this.selected = -1;
    this.atEnd = true; // 최근 세션이 보이는 오른쪽 끝에 있는지
    this.scroll.addEventListener("scroll", () => {
      this.checkEnd();
      onHover(-1);
    });
    const indexAt = (ev) => {
      const i = Math.floor((ev.clientX - this.plot.getBoundingClientRect().left) / this.band);
      return this.sessions[i] ? i : -1;
    };
    this.plot.addEventListener("pointermove", (ev) => onHover(indexAt(ev), this));
    this.plot.addEventListener("click", (ev) => onSelect(indexAt(ev)));
    this.plot.addEventListener("pointerleave", () => onHover(-1));
    new ResizeObserver(() => this.draw()).observe(root);
  }

  set(sessions, selected) {
    this.sessions = sessions;
    this.selected = selected;
    this.draw();
  }

  checkEnd() {
    this.atEnd = this.scroll.scrollLeft + this.scroll.clientWidth >= this.scroll.scrollWidth - 2;
  }

  // 고른 세션이 스크롤 밖에 있으면 보이게 옮긴다
  revealSelected() {
    const { scroll, band, selected } = this;
    if (selected < 0) return;
    scroll.scrollLeft = Math.min(selected * band, Math.max(scroll.scrollLeft, (selected + 1) * band - scroll.clientWidth));
    this.checkEnd();
  }

  draw() {
    const { sessions, scroll, plot, axis } = this;
    const height = scroll.clientHeight;
    if (!height) return; // 다른 페이지를 보고 있다
    const keepEnd = this.atEnd;
    const n = sessions.length;
    this.band = n ? Math.max(MIN_BAND, scroll.clientWidth / n) : scroll.clientWidth;
    const width = n ? Math.max(scroll.clientWidth, this.band * n) : scroll.clientWidth;
    plot.setAttribute("width", width);
    for (const el of [plot, axis]) el.setAttribute("height", height);
    plot.replaceChildren();
    axis.replaceChildren();
    if (!n) return;

    const ticks = this.spec.ticks(sessions);
    const max = ticks.at(-1);
    const y = (v) => height - BOTTOM - (v / max) * (height - BOTTOM - TOP);
    const x = (i) => (i + 0.5) * this.band;
    this.cursor = svg("rect", { class: "stat-cursor", y: 0, width: this.band, height });
    plot.append(this.cursor);
    if (this.selected >= 0) plot.append(svg("rect", { class: "stat-selected", x: this.selected * this.band + 1, y: 1, width: this.band - 2, height: height - 2, rx: 6 }));
    for (const t of ticks) {
      plot.append(svg("line", { class: t ? "stat-grid" : "stat-base", x1: 0, x2: width, y1: y(t), y2: y(t) }));
      axis.append(svg("text", { x: AXIS_W - 8, y: y(t) + 4, "text-anchor": "end" }, `${t}${this.spec.unit}`));
    }
    let lastDate = null;
    sessions.forEach((s, i) => {
      const at = sessionTime(s.id);
      plot.append(svg("text", { class: "stat-time", x: x(i), y: height - 21, "text-anchor": "middle" }, at ? at.time : s.id.slice(0, 6)));
      if (at && at.date !== lastDate) plot.append(svg("text", { class: "stat-date", x: x(i), y: height - 6, "text-anchor": "middle" }, at.date));
      lastDate = at?.date ?? null;
    });
    this.spec.draw(plot, sessions, { x, y, band: this.band });
    this.highlight(this.active);
    if (keepEnd) scroll.scrollLeft = scroll.scrollWidth;
  }

  highlight(i) {
    this.active = i;
    if (!this.cursor) return;
    this.cursor.style.display = i < 0 ? "none" : "";
    this.cursor.setAttribute("x", i * this.band);
  }

  // 화면에서 그 세션 칸의 가운데 위치
  bandAt(i) {
    const r = this.plot.getBoundingClientRect();
    return { x: r.left + (i + 0.5) * this.band, y: r.top };
  }
}

const harvestSpec = {
  unit: "",
  ticks: (sessions) => countTicks(Math.max(...sessions.map((s) => s.attempts))),
  draw(g, sessions, { x, y, band }) {
    const w = Math.min(34, band * 0.6);
    sessions.forEach((s, i) => {
      const left = x(i) - w / 2;
      const split = y(s.success);
      if (s.success) g.append(bar(left, w, split, y(0), "stat-ok", !s.failed));
      // 성공과 실패 사이를 2px 띄운다
      if (s.failed) g.append(bar(left, w, y(s.attempts), s.success ? Math.max(split - 2, y(s.attempts) + 1) : split, "stat-fail"));
      g.append(svg("text", { class: "stat-value", x: x(i), y: y(s.attempts) - 6, "text-anchor": "middle" }, s.attempts));
    });
  },
};

const rateSpec = {
  unit: "%",
  ticks: () => [0, 25, 50, 75, 100],
  draw(g, sessions, { x, y }) {
    const points = sessions.map((s, i) => [x(i), y((s.success / s.attempts) * 100)]);
    g.append(svg("polyline", { class: "stat-line", points: points.map((p) => p.join(",")).join(" ") }));
    for (const [cx, cy] of points) g.append(svg("circle", { class: "stat-dot", cx, cy, r: 5 }));
    // 선이 위에서 내려오면 글자를 점 아래에 둔다
    const [cx, cy] = points.at(-1);
    const below = points.length > 1 && points.at(-2)[1] < cy && cy + 26 < y(0);
    g.append(svg("text", { class: "stat-value", x: cx, y: below ? cy + 21 : cy - 11, "text-anchor": "middle" }, rateText(sessions.at(-1))));
  },
};

const usedReasons = (sessions) => REASONS.filter((r) => !r.optional || sessions.some((s) => s.reasons?.[r.key]));

const reasonSpec = {
  unit: "",
  ticks: (sessions) => countTicks(Math.max(1, ...sessions.flatMap((s) => Object.values(s.reasons ?? {})))),
  draw(g, sessions, { x, y, band }) {
    const used = usedReasons(sessions);
    const w = Math.min(16, (band * 0.76) / used.length - 2);
    const total = used.length * (w + 2) - 2;
    sessions.forEach((s, i) => {
      used.forEach(({ key }, k) => {
        const count = s.reasons?.[key];
        if (count) g.append(bar(x(i) - total / 2 + k * (w + 2), w, y(count), y(0), `stat-${key}`));
      });
    });
  },
};

export class SessionStats {
  constructor(root, { mongoOk, picture }) {
    this.mongoOk = mongoOk;
    this.el = (name) => root.querySelector(`[data-stats="${name}"]`);
    this.sessions = [];
    this.breakdowns = new Map(); // 세션 -> { key, reasons }. 시도나 성공 수가 바뀐 세션만 다시 읽는다
    this.grades = new Map(); // 세션 -> { key, data }. 눌러 본 세션의 숙도별 개수
    this.selectedId = null;
    this.root = root;
    this.detail = new SessionDetail(this.el("detail"), () => this.select(-1));
    const on = { onHover: (i, chart) => this.hover(i, chart), onSelect: (i) => this.select(i) };
    this.charts = [
      new SessionChart(this.el("harvest"), harvestSpec, on),
      new SessionChart(this.el("rate"), rateSpec, on),
      new SessionChart(this.el("reasons"), reasonSpec, on),
    ];
    this.tip = this.el("tip");
    this.zoneMap = new ZoneMap(this.el("zones"), { read: (path) => this.read(path), picture });
    this.modes = root.querySelectorAll("[data-stats-mode]");
    this.modes.forEach((b) => b.addEventListener("click", () => this.setMode(b.dataset.statsMode)));
  }

  // graphs | zones. 그래프에서 고른 세션이 있으면 맵도 그 세션으로 연다
  setMode(mode) {
    this.modes.forEach((b) => b.classList.toggle("active", b.dataset.statsMode === mode));
    this.hover(-1);
    this.el("graphs").hidden = mode !== "graphs";
    if (mode === "zones") this.zoneMap.setSessions(this.sessions, this.selectedId ?? undefined);
    this.zoneMap.setShown(mode === "zones");
  }

  // 이 페이지를 보고 있을 때만 DB 를 읽는다
  setShown(shown) {
    clearTimeout(this.timer);
    this.request = null; // 읽는 중이던 것은 버린다
    this.hover(-1);
    if (!shown) return;
    this.render();
    if (!this.sessions.length) this.note("불러오는 중입니다");
    this.poll();
  }

  note(text) {
    this.el("note").textContent = text;
  }

  async read(path) {
    const res = await fetch(`/api/v1/${path}`, { signal: AbortSignal.timeout(15000) });
    if (!res.ok) throw new Error(`HTTP ${res.status}`);
    return (await res.json()).data;
  }

  async poll() {
    clearTimeout(this.timer);
    const request = (this.request = {});
    const stopped = () => this.request !== request;
    let delay = RETRY_MS;
    if (!this.mongoOk()) this.note(this.sessions.length ? "DB 연결이 끊겨 마지막으로 읽은 값입니다" : "DB에 연결되어 있지 않습니다");
    else {
      try {
        const data = await this.read("ui/sessions");
        if (stopped()) return;
        const tried = data.filter((s) => s.attempts > 0).reverse(); // 오래된 세션이 왼쪽
        this.sessions = tried.map(({ session_id: id, attempts, success }) => ({
          id, attempts, success, failed: attempts - success, reasons: this.breakdowns.get(id)?.reasons,
        }));
        const empty = data.length - tried.length;
        const note = !tried.length ? "끝난 수확 기록이 있는 세션이 없습니다" : empty ? `수확 기록이 없는 세션 ${empty}개는 뺐습니다` : "";
        this.note(note);
        this.render();
        this.readGrades();
        const missing = await this.readReasons(stopped);
        if (stopped()) return;
        this.render();
        if (missing) this.note([note, `세션 ${missing}개는 실패 원인을 읽지 못했습니다`].filter(Boolean).join(" · "));
        delay = POLL_MS;
      } catch (_) {
        if (stopped()) return;
        this.note(this.sessions.length ? "새 값을 읽지 못해 마지막으로 읽은 값입니다" : "세션 기록을 읽지 못했습니다. 다시 시도합니다");
      }
    }
    this.timer = setTimeout(() => this.poll(), delay);
  }

  // 최근 세션부터 하나씩 읽는다. 읽지 못한 세션 수를 돌려준다
  async readReasons(stopped) {
    let missing = 0;
    for (const s of [...this.sessions].reverse()) {
      const key = `${s.attempts}/${s.success}`;
      if (this.breakdowns.get(s.id)?.key !== key) {
        try {
          const found = s.failed ? (await this.read(`analytics/sessions/${encodeURIComponent(s.id)}/breakdown`)).by_fail_reason : {};
          if (stopped()) return 0;
          const reasons = Object.fromEntries(Object.keys(FAIL_REASONS).map((k) => [k, found[k] ?? 0]));
          // 서버의 UNKNOWN 에는 아직 수확 중인 딸기도 들어 있어서, 실패 수에서 빼서 구한다
          reasons.OTHER = Math.max(0, s.failed - Object.values(reasons).reduce((a, b) => a + b, 0));
          this.breakdowns.set(s.id, { key, reasons });
        } catch (_) {
          if (stopped()) return 0;
          missing += 1;
        }
      }
      s.reasons = this.breakdowns.get(s.id)?.reasons;
    }
    return missing;
  }

  // 같은 세션을 다시 누르면 닫는다
  select(i) {
    const id = this.sessions[i]?.id ?? null;
    this.selectedId = id === this.selectedId ? null : id;
    this.hover(-1);
    this.render();
    this.charts.forEach((c) => c.revealSelected());
    this.readGrades();
  }

  renderDetail() {
    const s = this.sessions.find((v) => v.id === this.selectedId);
    this.root.classList.toggle("with-detail", Boolean(s));
    this.el("detail").hidden = !s;
    if (!s) return;
    const { data, failed } = this.grades.get(s.id) ?? {};
    const reasons = s.reasons && usedReasons([s]).map(({ key, label }) => ({ key, label, count: s.reasons[key] }));
    this.detail.render(s, data ?? (failed ? "숙도 기록을 읽지 못했습니다" : "불러오는 중입니다"), reasons ?? "아직 읽지 못했습니다");
  }

  // 고른 세션의 숙도별 개수. 시도나 성공 수가 바뀌었을 때만 다시 읽는다
  async readGrades() {
    const s = this.sessions.find((v) => v.id === this.selectedId);
    const key = s && `${s.attempts}/${s.success}`;
    if (!s || this.grades.get(s.id)?.key === key) return;
    try {
      this.grades.set(s.id, { key, data: countGroups(await this.read(`ui/harvest-counts?session_id=${encodeURIComponent(s.id)}`)) });
    } catch (_) {
      this.grades.set(s.id, { data: this.grades.get(s.id)?.data, failed: true }); // 다음 갱신 때 다시 읽는다
    }
    this.renderDetail();
  }

  render() {
    const { sessions } = this;
    const sum = (f) => sessions.reduce((a, s) => a + f(s), 0);
    const attempts = sum((s) => s.attempts);
    const success = sum((s) => s.success);
    const failed = attempts - success;
    const legend = (key, label, count) => html("span", "", html("i", `stat-key stat-${key}`), `${label} `, html("b", "", String(count)));
    this.el("harvest-legend").replaceChildren(legend("ok", "성공", success), legend("fail", "실패", failed), html("span", "", "시도 ", html("b", "", String(attempts))));
    this.el("rate-legend").replaceChildren(html("span", "", "전체 평균 ", html("b", "", attempts ? rateText({ attempts, success }) : "-")));
    this.el("reasons-legend").replaceChildren(
      ...usedReasons(sessions).map(({ key, label }) => legend(key, label, sum((s) => s.reasons?.[key] ?? 0))),
    );
    this.renderDetail();
    this.zoneMap.setSessions(sessions);
    this.charts.forEach((c) => c.set(sessions, sessions.findIndex((s) => s.id === this.selectedId)));
    if (this.hovered) this.hover(sessions.findIndex((s) => s.id === this.hovered), this.hoverChart);
  }

  hover(i, chart) {
    const s = this.sessions[i];
    this.hovered = s?.id ?? null;
    this.hoverChart = chart;
    this.charts.forEach((c) => c.highlight(s ? i : -1));
    this.tip.hidden = !s;
    if (!s) return;
    const at = sessionTime(s.id);
    const row = (key, label, value) => html("div", "", key ? html("i", `stat-key stat-${key}`) : "", html("span", "", label), html("b", "", String(value)));
    this.tip.replaceChildren(
      html("strong", "", at ? `${at.date} ${at.time} 세션` : s.id),
      row("", "수확 시도", s.attempts),
      row("ok", "성공", s.success),
      row("fail", "실패", s.failed),
      row("rate", "수확률", rateText(s)),
      ...(s.failed ? [html("hr", "")] : []),
      ...(s.failed && !s.reasons ? [row("", "실패 원인", "읽는 중")] : []),
      ...(s.failed && s.reasons ? usedReasons([s]).map(({ key, label }) => row(key, label, s.reasons[key])) : []),
    );
    const { x, y } = chart.bandAt(i);
    const { offsetWidth: w, offsetHeight: h } = this.tip;
    const right = x + chart.band / 2 + 8;
    this.tip.style.left = `${right + w > innerWidth - 8 ? x - chart.band / 2 - 8 - w : right}px`;
    this.tip.style.top = `${Math.max(8, Math.min(y + 10, innerHeight - h - 8))}px`;
  }
}
