// 통계 페이지의 구역별 맵: 위에서 본 온실에 수확한 자리의 점과, 고른 지표 하나의 색과 비율을 보여준다.
// 커서를 올리면 간단한 정보가 뜨고, 누르면 그 구역이 확대되면서 옆에 단계별 개수와 실패 원인이 나온다.
// 지금 돌고 있는 세션을 볼 때는 로봇과 수확 중인 구역을 실시간으로 표시한다.

import { FAIL_REASONS, zoneName } from "./berry_page.js";
import { BEDS, HARVEST_ZONES, ODOM_ORIGIN, RIPE_BERRIES } from "./farm_layout.js";
import { toSpot } from "./harvest_spots.js";
import { RobotPositions } from "./robot_positions.js";
import { sessionTime } from "./session_menu.js";
import { countSteps, hasOldAisles, stoppedZones, stopZone } from "./zone_steps.js";

const NS = "http://www.w3.org/2000/svg";
const VIEW = { x: [-0.95, 5.65], y: [-3.5, 3.5] }; // 항상 보이는 범위 [m]. 남는 폭에는 온실의 나머지가 보인다
const PICTURE = { x: [-7, 11.7], y: [-4, 4] };
const FULL = [VIEW.x[0], -VIEW.y[1], VIEW.x[1] - VIEW.x[0], VIEW.y[1] - VIEW.y[0]];
const ZOOM_H = 2.3; // 확대했을 때 보이는 높이 [m]. 양쪽 베드의 딸기까지 들어온다
const ZOOM_MS = 380;
const BOX_H = 0.5; // 통로 가운데에 그리는 색 칸의 높이 [m]. 양쪽 베드의 딸기를 가리지 않는다
const NAV_REFRESH_MS = 60000; // 지금 돌고 있는 세션의 이동 기록을 다시 읽는 간격
const TICK_MS = 2000; // 이 맵을 보고 있을 때만 로봇 위치를 읽는 간격
const QUIET_MS = 300000; // 이만큼 새로 따지 않고 서 있으면 그 구역은 끝난 것으로 본다. 상자 교환(최대 4분)보다 길다

const STEPS = [
  { key: "ripe", label: "실제 익은 딸기" },
  { key: "tried", label: "인식해서 시도", rate: "인식률", lost: "놓침" },
  { key: "cut", label: "절단 성공", rate: "절단 성공률", lost: "실패" },
  { key: "placed", label: "상자에 적재", rate: "적재 성공률", lost: "실패" },
];
export const METRICS = [
  { label: "전체 수확 완료율", top: "placed", bottom: "ripe", help: "상자에 적재 ÷ 실제 익은 딸기" },
  { label: "스캔 인식률", top: "tried", bottom: "ripe", help: "인식해서 시도 ÷ 실제 익은 딸기" },
  { label: "수확 절단 성공률", top: "cut", bottom: "tried", help: "절단 성공 ÷ 인식해서 시도" },
  { label: "적재 성공률", top: "placed", bottom: "cut", help: "상자에 적재 ÷ 절단 성공" },
];
const LEVELS = [
  { from: 85, label: "85% 이상", key: "l4" },
  { from: 70, label: "70~84%", key: "l3" },
  { from: 50, label: "50~69%", key: "l2" },
  { from: 0, label: "50% 미만", key: "l1" },
];
const REASONS = [...Object.entries(FAIL_REASONS).map(([key, { short }]) => ({ key, label: short })), { key: "OTHER", label: "기타" }];
const reasonOf = (spot) => (spot.status !== "FAIL" ? null : spot.fail_reason in FAIL_REASONS ? spot.fail_reason : "OTHER");

const percent = (n, total, digits = 1) => (total > 0 ? `${((n / total) * 100).toFixed(digits)}%` : "-");
export const rateOf = (z, { top, bottom }, digits) => percent(z[top], z[bottom], digits);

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

export class ZoneMap {
  // picture: 위에서 본 온실 그림의 주소를 주는 함수 (map3d.topPicture),  read: 서버에서 읽는 함수
  constructor(root, { read, picture }) {
    this.root = root;
    this.read = read;
    this.picture = picture;
    this.positions = new RobotPositions(() => {}, () => {}); // 앱은 로봇 위치를 처음 한 번만 읽어서 따로 둔다
    this.el = (name) => root.querySelector(`[data-zones="${name}"]`);
    this.listed = []; // 수확 기록이 있는 세션들. 오래된 것부터
    this.sessions = []; // 위에 지금 돌고 있는 세션을 더한 것
    this.follow = true; // 가장 최근 세션을 보고 있어서, 새 세션이 시작되면 따라간다
    this.id = null;
    this.cache = new Map(); // 세션 -> { key, spots, byZone }
    this.stops = new Map(); // 세션 -> { at, running, zones }
    this.live = null; // 돌고 있는 세션 { session, zone, pose }. zone 은 지금 수확 중인 구역
    this.metric = null; // 맵에 보여줄 지표. 없으면 딸기 점만 보인다
    this.zones = new Map(); // 진행한 구역 -> 단계별 개수
    this.selected = null; // 확대한 구역
    this.buildMap();
    this.buildMetrics();
    this.el("prev").addEventListener("click", () => this.move(-1));
    this.el("next").addEventListener("click", () => this.move(1));
    this.el("back").addEventListener("click", () => this.select(null));
    document.addEventListener("keydown", (ev) => {
      if (ev.key === "Escape" && this.selected && this.root.offsetParent) this.select(null);
    });
  }

  // 1 m = 1 칸인 그림. 북쪽이 위라서 y 의 부호를 바꾼다
  buildMap() {
    this.view = FULL;
    this.map = svg("svg", { viewBox: FULL.join(" "), class: "zone-svg" });
    const [px, py] = [PICTURE.x, PICTURE.y];
    this.image = svg("image", { x: px[0], y: -py[1], width: px[1] - px[0], height: py[1] - py[0], class: "zone-picture" });
    this.dots = svg("g", { class: "zone-dots" });
    this.cells = new Map();
    this.map.append(this.image);
    for (const { id, x: zx, y: zy } of HARVEST_ZONES) {
      const x = (zx[0] + zx[1]) / 2;
      const y = -(zy[0] + zy[1]) / 2;
      const width = zx[1] - zx[0] - 0.02;
      const box = svg("rect", { x: zx[0] + 0.01, y: y - BOX_H / 2, width, height: BOX_H, rx: 0.04, class: "zone-box" });
      const rate = svg("text", { x, y: y + 0.05, class: "zone-rate" });
      const count = svg("text", { x, y: y + 0.17, class: "zone-count" });
      const root = svg("g", { class: "zone-cell" });
      root.append(svg("rect", { x: zx[0] + 0.01, y: -zy[1], width, height: zy[1] - zy[0], rx: 0.04, class: "zone-area" }), box, rate, count);
      root.addEventListener("pointerenter", () => this.focus(id));
      root.addEventListener("pointerleave", () => this.focus(null));
      root.addEventListener("click", () => this.select(id === this.selected ? null : id));
      root.addEventListener("keydown", (ev) => {
        if (ev.key !== "Enter" && ev.key !== " ") return;
        ev.preventDefault();
        this.select(id === this.selected ? null : id);
      });
      this.cells.set(id, { root, box, rate, count });
      this.map.append(root);
    }
    this.map.append(this.dots);
    this.marker = svg("g", { class: "zone-robot" });
    this.marker.append(svg("circle", { r: 0.11 }), svg("path", { d: "M0.072 0L-0.042 0.055L-0.017 0L-0.042 -0.055Z" }));
    this.map.append(this.marker);
    for (const b of BEDS) this.map.append(svg("text", { x: b.x[1] + 0.12, y: -b.y + 0.06, class: "zone-bed" }, b.label));
    this.el("map").prepend(this.map);
  }

  buildMetrics() {
    const option = (metric, label, help) => {
      const radio = html("input", "");
      radio.type = "radio";
      radio.name = "zone-metric";
      radio.checked = metric === this.metric;
      radio.addEventListener("change", () => {
        this.metric = metric;
        this.render();
      });
      const root = html("label", "", radio, label);
      root.title = help;
      return root;
    };
    this.el("metrics").replaceChildren(option(null, "수확 위치만", "수확을 시도한 자리의 점만 보여줍니다"), ...METRICS.map((m) => option(m, m.label, m.help)));
  }

  setShown(shown) {
    this.shown = shown;
    this.root.hidden = !shown;
    this.focus(null);
    clearInterval(this.timer);
    if (!shown) return;
    if (!this.image.hasAttribute("href")) {
      this.picture(PICTURE).then((url) => this.image.setAttribute("href", url)).catch(() => {}); // 그림이 없어도 구역과 점은 보인다
    }
    this.syncSessions();
    this.load();
    this.tick();
    this.timer = setInterval(() => this.tick(), TICK_MS);
  }

  // sessions: 오래된 것부터,  id: 보려는 세션. 없으면 보던 세션을 그대로 둔다
  setSessions(sessions, id) {
    this.listed = sessions;
    if (id) {
      this.id = id;
      this.follow = id === sessions.at(-1)?.id;
    }
    this.syncSessions();
    if (this.shown) this.load();
  }

  // 막 시작해서 아직 수확 기록이 없는 세션도 볼 수 있게 한다
  syncSessions() {
    const live = this.live?.session;
    this.sessions = live && !this.listed.some((s) => s.id === live) ? [...this.listed, { id: live, attempts: 0, success: 0 }] : this.listed;
    if (this.follow || !this.sessions.some((s) => s.id === this.id)) this.id = this.sessions.at(-1)?.id ?? null;
  }

  move(step) {
    const i = this.sessions.findIndex((s) => s.id === this.id) + step;
    if (!this.sessions[i]) return;
    this.id = this.sessions[i].id;
    this.follow = i === this.sessions.length - 1;
    this.focus(null);
    this.load();
  }

  readLive(now = performance.now()) {
    const { sessionId: session, picking } = this.positions;
    const pose = this.positions.fresh("harvester");
    let zone = pose?.state === "HARVESTING" ? stopZone(pose.x, pose.y, pose.vel) : null;
    const skipped = now - (this.tickAt ?? -Infinity) > 5 * TICK_MS; // 다른 페이지를 보다 왔다
    if (picking || skipped || zone !== this.stopAt) this.quietAt = now;
    this.tickAt = now;
    this.stopAt = zone;
    if (now - this.quietAt > QUIET_MS) zone = null;
    this.live = session && pose ? { session, zone, pose, picking } : null;
  }

  // 로봇을 옮기고, 딸기를 하나 끝냈거나 구역이 바뀌었으면 그 세션을 다시 읽는다
  async tick() {
    if (!this.root.offsetParent || this.ticking) return;
    this.ticking = true;
    try {
      this.positions.apply(await this.read("ui/robots"));
    } catch (_) {
      // 다음 차례에 다시 읽는다. 오래 못 읽으면 실시간 표시가 사라진다
    }
    this.ticking = false;
    if (!this.shown) return;
    const before = this.live;
    this.readLive();
    const { live } = this;
    if (before?.session !== live?.session) this.syncSessions();
    const moved = before?.session !== live?.session || before?.zone !== live?.zone;
    const picked = Boolean(before?.picking && !live?.picking);
    if (moved && this.stops.has(this.id)) this.stops.get(this.id).at = 0;
    if ((moved || picked) && (live ?? before)?.session === this.id) this.load(picked);
    else if (moved) this.render();
    else this.renderLive();
  }

  // fresh: 세션 목록이 아직 옛 값이어도 다시 읽는다
  async load(fresh = false) {
    this.render();
    const s = this.sessions.find((v) => v.id === this.id);
    if (!s || this.loading === s.id) return;
    this.loading = s.id;
    this.failed = null;
    try {
      await this.readCounts(s, fresh);
      this.render();
      await this.readStops(s).catch(() => {
        if (s.id === this.id) this.failed = "stops"; // 다음 갱신 때 다시 읽는다
      });
    } catch (_) {
      if (s.id === this.id) this.failed = "counts";
    }
    if (this.loading === s.id) this.loading = null;
    this.render();
  }

  // 시도나 성공 수가 바뀐 세션만 다시 읽는다
  async readCounts({ id, attempts, success }, fresh) {
    const key = `${attempts}/${success}`;
    if (!fresh && this.cache.get(id)?.key === key) return;
    const name = encodeURIComponent(id);
    const [spots, detail] = await Promise.all([this.read(`ui/harvest-map?session_id=${name}`), this.read(`analytics/sessions/${name}/breakdown`)]);
    this.cache.set(id, { key: `${spots.length}/${spots.filter((s) => s.status === "SUCCESS").length}`, spots, byZone: detail.by_zone });
  }

  // 이동 기록은 커서, 끝난 세션은 한 번만, 돌고 있는 세션은 1분에 한 번만 읽는다
  async readStops({ id }) {
    const running = this.live?.session === id;
    const old = this.stops.get(id);
    if (old && (running ? Date.now() - old.at < NAV_REFRESH_MS : !old.running)) return;
    const { robots } = await this.read(`ui/replay?session_id=${encodeURIComponent(id)}`);
    this.stops.set(id, { at: Date.now(), running, zones: stoppedZones(robots.harvester) });
  }

  // 세션 비교에서 쓰는 그 세션의 합계 { zones, ripe, tried, cut, placed }. 통로 번호를 바꾸기 전 세션이면 null.
  // 맵과 달리 수확 중인 구역도 넣어서 센다
  async totals(s) {
    await this.readCounts(s);
    await this.readStops(s).catch(() => {}); // 이동 기록을 못 읽으면 하나도 인식하지 못한 구역이 빠진다
    const { spots, byZone } = this.cache.get(s.id);
    if (hasOldAisles(spots)) return null;
    const zones = countSteps(spots, byZone, this.stops.get(s.id)?.zones ?? new Set());
    const sum = { zones: zones.size, ripe: 0, tried: 0, cut: 0, placed: 0 };
    for (const z of zones.values()) for (const { key } of STEPS) sum[key] += z[key];
    return sum;
  }

  render() {
    const i = this.sessions.findIndex((s) => s.id === this.id);
    const at = sessionTime(this.id);
    this.el("session").textContent = at ? `${at.date} ${at.time} 세션` : (this.id ?? "세션 없음");
    this.el("prev").disabled = i <= 0;
    this.el("next").disabled = i < 0 || i === this.sessions.length - 1;

    const data = this.cache.get(this.id);
    this.old = Boolean(data) && hasOldAisles(data.spots);
    const live = this.live?.session === this.id ? this.live : null;
    this.workingZone = this.old ? null : (live?.zone ?? null);
    const visited = new Set([...(this.stops.get(this.id)?.zones ?? []), this.workingZone]);
    this.zones = data && !this.old ? countSteps(data.spots, data.byZone, visited) : new Map();
    this.partial = this.zones.get(this.workingZone); // 수확 중인 구역은 끝날 때까지 합계에 넣지 않는다
    this.zones.delete(this.workingZone);
    if (data && !this.stepsOf(this.selected)) this.selected = null; // 읽는 중에는 확대한 채로 둔다
    this.sum = { ripe: 0, tried: 0, cut: 0, placed: 0 };
    for (const z of this.zones.values()) for (const { key } of STEPS) this.sum[key] += z[key];

    this.renderDots(data);
    this.renderCells();
    this.renderLive();
    this.renderSide(data);
    this.renderNote(data);
    this.zoom();
    this.focus(this.focused);
  }

  // 구역의 단계별 개수. 수확 중인 구역은 지금까지의 개수
  stepsOf(id) {
    return this.zones.get(id) ?? (id && id === this.workingZone ? this.partial : undefined);
  }

  // 로봇 자리와 "실시간" 표시. 지금 돌고 있는 세션을 볼 때만 나온다
  renderLive() {
    const live = this.live?.session === this.id ? this.live : null;
    this.marker.style.display = live ? "" : "none";
    this.el("live").hidden = !live;
    if (!live) return;
    const { x, y, yaw, vel } = live.pose;
    this.marker.setAttribute("transform", `translate(${x + ODOM_ORIGIN.x} ${-(y + ODOM_ORIGIN.y)}) rotate(${(-yaw * 180) / Math.PI})`);
    this.marker.classList.toggle("busy", Boolean(live.zone));
    const text = live.zone ? `${zoneName(live.zone)} 수확 중` : Math.abs(vel) > 0.05 ? "이동 중" : "정지";
    if (this.el("live").textContent !== `실시간 · ${text}`) this.el("live").textContent = `실시간 · ${text}`;
  }

  renderDots(data) {
    const state = `${this.id} ${data?.key}`;
    if (state === this.dotState) return;
    this.dotState = state;
    const placed = (data?.spots ?? []).filter((s) => s.odom_x !== null);
    // 실패가 위에 보이게 나중에 그린다
    this.dotList = placed
      .map((s) => ({ ...toSpot(s), zone: s.zone_id, reason: reasonOf(s) }))
      .sort((a, b) => a.failed - b.failed)
      .map((s) => {
        const dot = svg("circle", { cx: s.x, cy: -s.y, class: s.failed ? `fail ${s.reason}` : "ok" });
        dot.addEventListener("pointerenter", () => this.showTip(dot, html("span", "", s.text)));
        dot.addEventListener("pointerleave", () => this.focus(null));
        return { dot, zone: s.zone };
      });
    this.dots.replaceChildren(...this.dotList.map((d) => d.dot));
  }

  renderCells() {
    const { metric } = this;
    this.map.classList.toggle("zoomed", Boolean(this.selected));
    for (const [id, { root, box, rate, count }] of this.cells) {
      const z = this.zones.get(id);
      const working = id === this.workingZone;
      const value = metric && z?.[metric.bottom] ? Math.round((z[metric.top] / z[metric.bottom]) * 100) : null;
      const level = working ? "working" : !z ? "none" : !metric ? "plain" : value === null ? "empty" : LEVELS.find((l) => value >= l.from).key;
      root.setAttribute("class", `zone-cell ${level}${id === this.selected ? " selected" : ""}`);
      rate.setAttribute("y", Number(box.getAttribute("y")) + BOX_H / 2 + (working ? -0.15 : 0.05)); // 로봇에 가리지 않게
      rate.textContent = working ? "수확 중" : metric && z ? rateOf(z, metric, 0) : "";
      count.textContent = metric && z ? `${z[metric.top]}/${z[metric.bottom]}` : "";
      if (this.stepsOf(id)) {
        root.setAttribute("role", "button");
        root.setAttribute("tabindex", "0");
        root.setAttribute("aria-pressed", String(id === this.selected));
        root.setAttribute("aria-label", [zoneName(id), metric?.label, rate.textContent].filter(Boolean).join(" "));
      } else for (const name of ["role", "tabindex", "aria-pressed", "aria-label"]) root.removeAttribute(name);
    }
    // 확대하면 그 구역의 딸기만 보인다
    for (const { dot, zone } of this.dotList) dot.classList.toggle("off", Boolean(this.selected) && zone !== this.selected);
    const key = (color, label, round) => html("span", "", html("i", `zone-key ${color}${round ? " dot" : ""}`), label);
    this.el("legend").replaceChildren(
      key("ok", "성공", true),
      ...(this.selected ? REASONS.slice(0, 3).map((r) => key(r.key, r.label, true)) : [key("fail", "실패", true)]),
      ...(metric ? [...LEVELS].reverse().map((l) => key(l.key, l.label)) : []),
    );
  }

  renderSide(data) {
    const state = JSON.stringify([this.id, this.selected, [...this.zones], this.workingZone, this.partial, data?.key]);
    if (state === this.sideState) return;
    this.sideState = state;
    const z = this.stepsOf(this.selected) ?? this.sum;
    const unfinished = Boolean(this.selected) && this.selected === this.workingZone;
    const cells = (tag, ...texts) => html("tr", "", ...texts.map((text) => html(tag, "", text)));
    const steps = STEPS.map(({ key, label, rate, lost }, i) => {
      if (!i) return cells("td", label, "", `${z[key]}개`);
      const before = z[STEPS[i - 1].key];
      const gap = before - z[key];
      const row = cells("td", label, percent(z[key], before), `${z[key]}개`);
      row.title = `${rate} = ${label} ÷ ${STEPS[i - 1].label}${gap < 0 ? ` (앞 단계보다 ${-gap}개 더 많음)` : ` (${unfinished && i === 1 ? "아직" : lost} ${gap}개)`}`;
      return row;
    });
    const table = html("table", "zone-table", html("thead", "", cells("th", "단계", "비율", "개수")), html("tbody", "", ...steps));
    this.rows = new Map();
    const title = this.selected ? `${zoneName(this.selected)}${unfinished ? " (수확 중)" : ""}` : `진행한 구역 ${this.zones.size}개 합계`;
    const total = html("div", "zone-total", html("span", "", METRICS[0].label), html("strong", "", rateOf(z, METRICS[0])));
    this.el("side").replaceChildren(html("h2", "", title), total, table, html("p", "zone-base", "비율은 바로 앞 단계의 개수가 기준입니다"), ...(this.selected ? this.reasonRows(data) : this.lowRows()));
  }

  reasonRows(data) {
    const failed = (data?.spots ?? []).filter((s) => s.zone_id === this.selected).map(reasonOf).filter(Boolean);
    const rows = REASONS.map(({ key, label }) => ({ key, label, n: failed.filter((r) => r === key).length })).filter((r) => r.n || r.key !== "OTHER");
    return [html("h3", "", "실패 원인"), ...rows.map(({ key, label, n }) => html("div", "zone-reason", html("i", `zone-key dot ${key}`), html("span", "", label), html("b", "", `${n}개`)))];
  }

  // 완료율이 낮은 구역부터. 같으면 익은 딸기가 많은 구역이 먼저다
  lowRows() {
    if (!this.zones.size) return [];
    const value = (z) => z.placed / z.ripe;
    const list = html("div", "zone-rows");
    for (const [id, z] of [...this.zones].sort(([, a], [, b]) => value(a) - value(b) || b.ripe - a.ripe)) {
      const row = html("button", "zone-row", html("span", "", zoneName(id)), html("b", "", rateOf(z, METRICS[0])), html("span", "", `${z.placed}/${z.ripe}`));
      row.addEventListener("pointerenter", () => this.focus(id));
      row.addEventListener("pointerleave", () => this.focus(null));
      row.addEventListener("click", () => this.select(id));
      this.rows.set(id, row);
      list.append(row);
    }
    return [html("h3", "", "완료율이 낮은 구역"), list];
  }

  renderNote(data) {
    const unknown = (data?.spots ?? []).filter((s) => !(s.zone_id in RIPE_BERRIES)).length;
    const missing = (data?.spots ?? []).filter((s) => s.odom_x === null).length;
    const notes = [
      !this.id && "수확 기록이 있는 세션이 없습니다",
      this.old && "통로 번호를 바꾸기 전에 기록된 세션이라 비율을 계산하지 않습니다",
      this.failed === "counts" && (data ? "새 값을 읽지 못해 마지막으로 읽은 값입니다" : "구역 기록을 읽지 못했습니다. 다시 시도합니다"),
      this.failed === "stops" && "로봇 이동 기록을 읽지 못해, 하나도 인식하지 못한 구역이 빠졌을 수 있습니다",
      !data && this.id && !this.failed && "불러오는 중입니다",
      !this.old && unknown && `구역표에 없는 구역의 기록 ${unknown}개는 뺐습니다`,
      missing && `${missing}개는 위치 기록이 없어 점이 없습니다`,
    ].filter(Boolean);
    this.el("note").textContent = notes.length ? notes.join(" · ") : this.selected ? "점에 커서를 올리면 그 딸기의 결과가 나옵니다" : "구역을 누르면 확대되고 자세한 정보가 옆에 나옵니다";
  }

  // 구역을 확대한다. null 이면 전체 맵으로 돌아간다
  select(id) {
    const next = this.stepsOf(id) ? id : null;
    if (next === this.selected) return;
    this.selected = next;
    this.focused = null;
    this.render();
  }

  zoom() {
    const zone = HARVEST_ZONES.find((z) => z.id === this.selected);
    this.el("back").hidden = !zone;
    if (this.zoomed === this.selected) return;
    this.zoomed = this.selected;
    const width = (ZOOM_H * FULL[2]) / FULL[3];
    const to = zone ? [(zone.x[0] + zone.x[1] - width) / 2, -(zone.y[0] + zone.y[1] + ZOOM_H) / 2, width, ZOOM_H] : FULL;
    const from = this.view;
    const start = performance.now();
    const time = matchMedia("(prefers-reduced-motion: reduce)").matches ? 1 : ZOOM_MS;
    cancelAnimationFrame(this.frame);
    const step = (now) => {
      const k = Math.min(1, Math.max(0, (now - start) / time));
      const ease = 1 - (1 - k) ** 3;
      this.view = from.map((v, i) => v + (to[i] - v) * ease);
      this.map.setAttribute("viewBox", this.view.join(" "));
      if (k < 1) this.frame = requestAnimationFrame(step);
    };
    this.frame = requestAnimationFrame(step);
  }

  // 커서를 올린 구역의 간단한 정보. 확대했을 때는 옆에 자세한 정보가 있어서 띄우지 않는다
  focus(id) {
    this.focused = id;
    for (const [key, { root }] of this.cells) root.classList.toggle("active", key === id && !this.selected);
    for (const [key, row] of this.rows ?? []) row.classList.toggle("active", key === id);
    this.el("tip").hidden = true;
    if (!id || this.selected) return;
    const z = this.zones.get(id);
    const metric = this.metric ?? METRICS[0];
    const message = id === this.workingZone ? "지금 수확 중인 구역" : this.old ? "계산하지 않는 세션" : this.cache.has(this.id) ? "진행하지 않은 구역" : "불러오는 중";
    this.showTip(
      this.cells.get(id).box,
      html("span", "", zoneName(id)),
      ...(z ? [html("strong", "", `${metric.label} ${rateOf(z, metric)}`), html("span", "", `익은 딸기 ${z.ripe} · 적재 ${z.placed}`)] : [html("strong", "none", message)]),
    );
  }

  // 대상의 오른쪽에 띄우고, 자리가 없으면 왼쪽에 띄운다
  showTip(target, ...children) {
    const tip = this.el("tip");
    tip.hidden = false;
    tip.replaceChildren(...children);
    const box = target.getBoundingClientRect();
    const map = this.el("map").getBoundingClientRect();
    const right = box.right - map.left + 8;
    tip.style.left = `${right + tip.offsetWidth > map.width - 4 ? box.left - map.left - 8 - tip.offsetWidth : right}px`;
    tip.style.top = `${box.top + box.height / 2 - map.top}px`;
  }
}
