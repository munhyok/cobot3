// 통계 페이지: 세션을 x축에 두고 수확 결과, 수확률과 실패 원인, 숙도 비율을 비교한다. 구역별 맵과 세션 비교도 여기서 연다.
// 세 그래프는 같은 세션 순서를 쓰고, 한 곳에 마우스를 올리면 세 그래프에서 같은 세션이 함께 표시된다.

import { FAIL_REASONS } from "./berry_page.js";
import { countGroups } from "./harvest_results.js";
import { SessionCompare } from "./session_compare.js";
import { GRADES, SessionDetail } from "./session_detail.js";
import { sessionTime } from "./session_menu.js";
import { ZoneMap } from "./zone_map.js";

const POLL_MS = 15000;
const RETRY_MS = 3000;
const REDRAW_MS = 300; // 세션을 하나씩 읽는 동안 다시 그리는 간격
const MIN_BAND = 46; // 세션 하나의 최소 폭 [px]. 이보다 좁아지면 옆으로 스크롤한다
const TOP = 22;
const BOTTOM = 38;
const AXIS_W = 44;
const NS = "http://www.w3.org/2000/svg";
const REASONS = [...Object.entries(FAIL_REASONS).map(([key, { short }]) => ({ key, label: short })), { key: "OTHER", label: "기타", optional: true }];

// 꺾은선. 모두 수확 시도 수에 대한 비율이라 한 세션의 값을 더하면 100% 이다
const LINES = [{ key: "rate", label: "수확률", shape: "circle" }, ...REASONS.map((r, i) => ({ ...r, shape: ["square", "triangle", "diamond", "circle"][i] }))];
const lineCount = (s, key) => (key === "rate" ? s.success : s.reasons?.[key]); // 아직 읽지 못했으면 undefined
const usedLines = (sessions) => LINES.filter((l) => !l.optional || sessions.some((s) => s.reasons?.[l.key]));

const percent = (n, total) => (total > 0 ? `${((n / total) * 100).toFixed(1)}%` : "-");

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

function marker(shape, x, y, className) {
  const paths = {
    circle: `M${x - 5} ${y}a5 5 0 1 0 10 0a5 5 0 1 0 -10 0Z`,
    square: `M${x - 4.5} ${y - 4.5}h9v9h-9Z`,
    triangle: `M${x} ${y - 6}l6 11h-12Z`,
    diamond: `M${x} ${y - 6}l6 6l-6 6l-6 -6Z`,
  };
  return svg("path", { d: paths[shape], class: `stat-dot ${className}` });
}

// hidden: 체크박스로 꺼 둔 선의 key 모음. 수확률을 끄면 눈금을 실패 원인 크기에 맞춘다
const linesSpec = (hidden) => {
  const shown = (sessions) => usedLines(sessions).filter((l) => !hidden.has(l.key));
  const share = (s, key) => (lineCount(s, key) / s.attempts) * 100;
  return {
    unit: "%",
    ticks(sessions) {
      const lines = shown(sessions);
      if (!lines.length || lines[0].key === "rate") return [0, 25, 50, 75, 100];
      return countTicks(Math.max(5, ...sessions.filter((s) => s.reasons).flatMap((s) => lines.map((l) => share(s, l.key)))));
    },
    draw(g, sessions, { x, y }) {
      for (const { key, shape } of shown(sessions).reverse()) {
        const points = sessions.map((s, i) => (lineCount(s, key) === undefined ? null : [x(i), y(share(s, key))]));
        // 읽지 못한 세션에서는 선을 끊는다
        const d = points.map((p, i) => (p ? `${points[i - 1] ? "L" : "M"}${p[0]} ${p[1]}` : "")).join("");
        g.append(svg("path", { class: `stat-line stat-${key}`, d }));
        for (const p of points) if (p) g.append(marker(shape, ...p, `stat-${key}`));
        if (key !== "rate") continue;
        // 선이 위에서 내려오면 글자를 점 아래에 둔다
        const [cx, cy] = points.at(-1);
        const below = points.length > 1 && points.at(-2)[1] < cy && cy + 26 < y(0);
        const last = sessions.at(-1);
        g.append(svg("text", { class: "stat-value", x: cx, y: below ? cy + 21 : cy - 11, "text-anchor": "middle" }, percent(last.success, last.attempts)));
      }
    },
  };
};

// 성공한 딸기의 숙도 비율. 숙도가 기록되지 않은 딸기만큼 100% 보다 낮다
const gradeSpec = {
  unit: "%",
  ticks: () => [0, 25, 50, 75, 100],
  draw(g, sessions, { x, y, band }) {
    const w = Math.min(38, band * 0.72);
    sessions.forEach((s, i) => {
      if (!s.grades) return;
      const parts = GRADES.filter(({ key }) => s.grades[key]);
      let base = 0;
      parts.forEach(({ key }, k) => {
        const value = (s.grades[key] / s.grades.success) * 100;
        const top = y(base + value);
        const bottom = y(base) - (k ? 2 : 0); // 색 사이를 2px 띄운다
        g.append(bar(x(i) - w / 2, w, Math.min(top, bottom - 1), bottom, `stat-${key}`, k === parts.length - 1));
        if (bottom - top >= 16) g.append(svg("text", { class: `stat-in ${key}`, x: x(i), y: (top + bottom) / 2 + 4, "text-anchor": "middle" }, `${Math.round(value)}%`));
        base += value;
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
    this.grades = new Map(); // 세션 -> { key, data }. 성공한 딸기의 숙도별 개수. 읽지 못했으면 failed
    this.selectedId = null;
    this.root = root;
    this.detail = new SessionDetail(this.el("detail"), () => this.select(-1));
    const on = { onHover: (i, chart) => this.hover(i, chart), onSelect: (i) => this.select(i) };
    this.hiddenLines = new Set();
    this.charts = [
      new SessionChart(this.el("harvest"), harvestSpec, on),
      new SessionChart(this.el("lines"), linesSpec(this.hiddenLines), on),
      new SessionChart(this.el("grades"), gradeSpec, on),
    ];
    this.lineChecks = LINES.map((line) => this.lineCheck(line));
    this.el("lines-legend").append(...this.lineChecks.map((c) => c.root));
    this.tip = this.el("tip");
    this.zoneMap = new ZoneMap(this.el("zones"), { read: (path) => this.read(path), picture });
    const part = (name) => root.querySelector(`[data-compare="${name}"]`);
    const onCompare = { onHover: (i) => this.compare.hover(i), onSelect: () => {} };
    this.compare = new SessionCompare(this.el("compare"), {
      charts: [new SessionChart(part("harvest"), harvestSpec, onCompare), new SessionChart(part("lines"), linesSpec(new Set()), onCompare)],
      totals: (s) => this.zoneMap.totals(s),
      lineLegend: (sessions) => usedLines(sessions).map(({ key, label }) => html("span", "", html("i", `stat-key stat-${key}`), label)),
    });
    this.modes = root.querySelectorAll("[data-stats-mode]");
    this.modes.forEach((b) => b.addEventListener("click", () => this.setMode(b.dataset.statsMode)));
  }

  // 선을 켜고 끄는 체크박스
  lineCheck({ key, label, shape }) {
    const box = html("input", "");
    box.type = "checkbox";
    box.checked = true;
    box.addEventListener("change", () => {
      this.hiddenLines[box.checked ? "delete" : "add"](key);
      this.charts[1].draw();
    });
    const icon = svg("svg", { viewBox: "0 0 14 14", "aria-hidden": "true" });
    icon.append(marker(shape, 7, 7, `stat-${key}`));
    return { key, root: html("label", `stat-check stat-check-${key}`, box, icon, label) };
  }

  // graphs | zones | compare. 그래프에서 고른 세션이 있으면 맵도 그 세션으로 연다
  setMode(mode) {
    this.modes.forEach((b) => b.classList.toggle("active", b.dataset.statsMode === mode));
    this.hover(-1);
    this.el("graphs").hidden = mode !== "graphs";
    if (mode === "zones") this.zoneMap.setSessions(this.sessions, this.selectedId ?? undefined);
    this.zoneMap.setShown(mode === "zones");
    this.compare.setShown(mode === "compare");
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
    const res = await fetch(`/api/v1/${path}`, { cache: "no-store", signal: AbortSignal.timeout(15000) });
    if (!res.ok) throw new Error(`HTTP ${res.status}`);
    return (await res.json()).data;
  }

  async poll() {
    clearTimeout(this.timer);
    const request = (this.request = {});
    const stopped = () => this.request !== request;
    let delay = RETRY_MS;
    if (!this.mongoOk()) this.note(this.sessions.length ? "서버와 연결이 끊겨 마지막으로 읽은 값입니다" : "서버와 연결이 끊겼습니다");
    else {
      try {
        const data = await this.read("ui/sessions");
        if (stopped()) return;
        const tried = data.filter((s) => s.attempts > 0).reverse(); // 오래된 세션이 왼쪽
        this.sessions = tried.map(({ session_id: id, attempts, success, start_ms: start, end_ms: end }) => ({
          id, attempts, success, start, end, failed: attempts - success,
        }));
        const empty = data.length - tried.length;
        const note = !tried.length ? "끝난 수확 기록이 있는 세션이 없습니다" : empty ? `수확 기록이 없는 세션 ${empty}개는 뺐습니다` : "";
        this.note(note);
        this.render();
        this.zoneMap.setSessions(this.sessions);
        const missing = await this.readDetails(stopped);
        if (stopped()) return;
        this.render();
        if (missing) this.note([note, `세션 ${missing}개는 실패 원인이나 숙도를 읽지 못했습니다`].filter(Boolean).join(" · "));
        delay = POLL_MS;
      } catch (_) {
        if (stopped()) return;
        this.note(this.sessions.length ? "새 값을 읽지 못해 마지막으로 읽은 값입니다" : "세션 기록을 읽지 못했습니다. 다시 시도합니다");
      }
    }
    this.timer = setTimeout(() => this.poll(), delay);
  }

  // 최근 세션부터 하나씩 읽고, 읽는 대로 그린다. 읽지 못한 세션 수를 돌려준다
  async readDetails(stopped) {
    let missing = 0;
    let drawn = Date.now();
    for (const s of [...this.sessions].reverse()) {
      const done = await Promise.all([this.readReasons(s), this.readGrades(s)]);
      if (stopped()) return 0;
      if (done.includes(false)) missing += 1;
      if (Date.now() - drawn < REDRAW_MS) continue;
      this.render();
      drawn = Date.now();
    }
    return missing;
  }

  // 아래 둘은 시도나 성공 수가 바뀐 세션만 다시 읽고, 읽지 못하면 false 를 돌려준다
  async readReasons(s) {
    const key = `${s.attempts}/${s.success}`;
    if (this.breakdowns.get(s.id)?.key === key) return true;
    try {
      const found = s.failed ? (await this.read(`analytics/sessions/${encodeURIComponent(s.id)}/breakdown`)).by_fail_reason : {};
      const reasons = Object.fromEntries(Object.keys(FAIL_REASONS).map((k) => [k, found[k] ?? 0]));
      // 서버의 UNKNOWN 에는 아직 수확 중인 딸기도 들어 있어서, 실패 수에서 빼서 구한다
      reasons.OTHER = Math.max(0, s.failed - Object.values(reasons).reduce((a, b) => a + b, 0));
      this.breakdowns.set(s.id, { key, reasons });
      return true;
    } catch (_) {
      return false;
    }
  }

  async readGrades(s) {
    const key = `${s.attempts}/${s.success}`;
    if (this.grades.get(s.id)?.key === key) return true;
    try {
      this.grades.set(s.id, { key, data: countGroups(await this.read(`ui/harvest-counts?session_id=${encodeURIComponent(s.id)}`)) });
      return true;
    } catch (_) {
      this.grades.set(s.id, { data: this.grades.get(s.id)?.data, failed: true });
      return false;
    }
  }

  // 같은 세션을 다시 누르면 닫는다
  async select(i) {
    const id = this.sessions[i]?.id ?? null;
    this.selectedId = id === this.selectedId ? null : id;
    this.hover(-1);
    this.render();
    this.charts.forEach((c) => c.revealSelected());
    if (!this.selectedId) return;
    await this.readGrades(this.sessions[i]); // 아직 차례가 오지 않은 세션이면 먼저 읽는다
    this.render();
  }

  renderDetail() {
    const s = this.sessions.find((v) => v.id === this.selectedId);
    this.root.classList.toggle("with-detail", Boolean(s));
    this.el("detail").hidden = !s;
    if (!s) return;
    const { data, failed } = this.grades.get(s.id) ?? {};
    const reasons = s.reasons && usedLines([s]).slice(1).map(({ key, label }) => ({ key, label, count: s.reasons[key] }));
    this.detail.render(s, data ?? (failed ? "숙도 기록을 읽지 못했습니다" : "불러오는 중입니다"), reasons ?? "아직 읽지 못했습니다");
  }

  render() {
    const { sessions } = this;
    for (const s of sessions) {
      s.reasons = this.breakdowns.get(s.id)?.reasons;
      s.grades = this.grades.get(s.id)?.data;
    }
    const sum = (f) => sessions.reduce((a, s) => a + f(s), 0);
    const attempts = sum((s) => s.attempts);
    const success = sum((s) => s.success);
    const failed = attempts - success;
    const legend = (key, label, count) => html("span", "", html("i", `stat-key stat-${key}`), `${label} `, html("b", "", String(count)));
    this.el("harvest-legend").replaceChildren(legend("ok", "성공", success), legend("fail", "실패", failed), html("span", "", "시도 ", html("b", "", String(attempts))));
    const used = usedLines(sessions);
    for (const { key, root } of this.lineChecks) root.hidden = !used.some((l) => l.key === key);
    this.el("rate-legend").replaceChildren(html("span", "", "평균 수확률 ", html("b", "", percent(success, attempts))));
    const graded = sum((s) => s.grades?.success ?? 0);
    this.el("grades-legend").replaceChildren(...GRADES.map(({ key, label }) => legend(key, label, percent(sum((s) => s.grades?.[key] ?? 0), graded))));
    this.renderDetail();
    this.compare.setSessions(sessions);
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
    const share = (n, total) => `${n}개 · ${percent(n, total)}`;
    const rows = [
      () => [row("", "수확 시도", s.attempts), row("ok", "성공", share(s.success, s.attempts)), row("fail", "실패", share(s.failed, s.attempts))],
      () => usedLines([s]).filter((l) => !this.hiddenLines.has(l.key)).map(({ key, label }) => {
        const n = lineCount(s, key);
        return row(key, label, n === undefined ? "읽는 중" : share(n, s.attempts));
      }),
      () => (!s.success ? [row("", "수확 성공", "0개")] : !s.grades ? [row("", "숙도", "읽는 중")] : GRADES.map(({ key, label }) => row(key, label, share(s.grades[key], s.grades.success)))),
    ][this.charts.indexOf(chart)]();
    this.tip.replaceChildren(html("strong", "", at ? `${at.date} ${at.time} 세션` : s.id), ...rows);
    const { x, y } = chart.bandAt(i);
    const { offsetWidth: w, offsetHeight: h } = this.tip;
    const right = x + chart.band / 2 + 8;
    this.tip.style.left = `${right + w > innerWidth - 8 ? x - chart.band / 2 - 8 - w : right}px`;
    this.tip.style.top = `${Math.max(8, Math.min(y + 10, innerHeight - h - 8))}px`;
  }
}
