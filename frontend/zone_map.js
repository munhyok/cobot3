// 통계 페이지의 구역별 맵: 고른 세션이 끝났을 때의 성공(빨강)과 실패(회색) 자리를 위에서 본 온실에 찍는다.
// 구역에 커서를 올리면 그 구역의 통로 위에 성공률이 뜨고, 옆 표에는 성공률이 낮은 구역부터 나온다.

import { zoneName } from "./berry_page.js";
import { BEDS, HARVEST_ZONES } from "./farm_layout.js";
import { toSpot } from "./harvest_spots.js";
import { sessionTime } from "./session_menu.js";

const NS = "http://www.w3.org/2000/svg";
const VIEW = { x: [-0.95, 5.65], y: [-3.5, 3.5] }; // 항상 보이는 범위 [m]. 남는 폭에는 온실의 나머지가 보인다
const PICTURE = { x: [-7, 11.7], y: [-4, 4] };
const percent = (z) => `${((z.success / z.tried) * 100).toFixed(1)}%`;

function svg(tag, attrs) {
  const el = document.createElementNS(NS, tag);
  for (const [k, v] of Object.entries(attrs)) el.setAttribute(k, v);
  return el;
}

function html(tag, className, ...children) {
  const el = document.createElement(tag);
  el.className = className;
  el.append(...children);
  return el;
}

// 구역마다 시도와 성공을 세어 성공률이 낮은 순으로 돌려준다. 같으면 시도가 많은 구역이 먼저다
function countZones(spots) {
  const zones = new Map();
  for (const { zone_id: id, status } of spots) {
    const zone = zones.get(id) ?? { id, tried: 0, success: 0 };
    zone.tried += 1;
    if (status === "SUCCESS") zone.success += 1;
    zones.set(id, zone);
  }
  return [...zones.values()].sort((a, b) => a.success / a.tried - b.success / b.tried || b.tried - a.tried);
}

export class ZoneMap {
  // picture: 위에서 본 온실 그림의 주소를 주는 함수 (map3d.topPicture),  read: 서버에서 읽는 함수
  constructor(root, { read, picture }) {
    this.root = root;
    this.read = read;
    this.picture = picture;
    this.el = (name) => root.querySelector(`[data-zones="${name}"]`);
    this.sessions = [];
    this.id = null;
    this.cache = new Map(); // 세션 -> { key, spots }
    this.buildMap();
    this.el("prev").addEventListener("click", () => this.move(-1));
    this.el("next").addEventListener("click", () => this.move(1));
    this.el("dots").addEventListener("click", (ev) => {
      const off = this.dots.classList.toggle("off");
      ev.currentTarget.setAttribute("aria-pressed", String(!off));
    });
  }

  // 1 m = 1 칸인 그림. 북쪽이 위라서 y 의 부호를 바꾼다
  buildMap() {
    const { x, y } = VIEW;
    const map = svg("svg", { viewBox: `${x[0]} ${-y[1]} ${x[1] - x[0]} ${y[1] - y[0]}`, class: "zone-svg" });
    const [px, py] = [PICTURE.x, PICTURE.y];
    this.image = svg("image", { x: px[0], y: -py[1], width: px[1] - px[0], height: py[1] - py[0], class: "zone-picture" });
    this.dots = svg("g", { class: "zone-dots" });
    this.cells = new Map();
    map.append(this.image);
    for (const { id, x: zx, y: zy } of HARVEST_ZONES) {
      const cell = svg("rect", { x: zx[0] + 0.01, y: -zy[1], width: zx[1] - zx[0] - 0.02, height: zy[1] - zy[0], rx: 0.04, class: "zone-cell" });
      cell.addEventListener("pointerenter", () => this.focus(id));
      cell.addEventListener("pointerleave", () => this.focus(null));
      this.cells.set(id, cell);
      map.append(cell);
    }
    map.append(this.dots);
    for (const b of BEDS) {
      const label = svg("text", { x: b.x[1] + 0.12, y: -b.y + 0.06, class: "zone-bed" });
      label.textContent = b.label;
      map.append(label);
    }
    this.el("map").prepend(map);
  }

  setShown(shown) {
    this.shown = shown;
    this.root.hidden = !shown;
    this.focus(null);
    if (!shown) return;
    if (!this.image.hasAttribute("href")) {
      this.picture(PICTURE).then((url) => this.image.setAttribute("href", url)).catch(() => {}); // 그림이 없어도 구역과 점은 보인다
    }
    this.load();
  }

  // sessions: 오래된 것부터. 보던 세션이 없으면 가장 최근 세션
  setSessions(sessions, id = this.id) {
    this.sessions = sessions;
    this.id = sessions.some((s) => s.id === id) ? id : (sessions.at(-1)?.id ?? null);
    if (this.shown) this.load();
  }

  move(step) {
    const next = this.sessions[this.sessions.findIndex((s) => s.id === this.id) + step];
    if (!next) return;
    this.id = next.id;
    this.focus(null);
    this.load();
  }

  // 시도나 성공 수가 바뀐 세션만 다시 읽는다
  async load() {
    const s = this.sessions.find((v) => v.id === this.id);
    this.render();
    const key = s && `${s.attempts}/${s.success}`;
    if (!s || this.loading === `${s.id} ${key}` || this.cache.get(s.id)?.key === key) return;
    this.loading = `${s.id} ${key}`;
    this.failed = false;
    try {
      this.cache.set(s.id, { key, spots: await this.read(`ui/harvest-map?session_id=${encodeURIComponent(s.id)}`) });
    } catch (_) {
      if (s.id === this.id) this.failed = true; // 다음 갱신 때 다시 읽는다
    }
    if (this.loading === `${s.id} ${key}`) this.loading = null;
    this.render();
  }

  render() {
    const i = this.sessions.findIndex((s) => s.id === this.id);
    const at = sessionTime(this.id);
    this.el("session").textContent = at ? `${at.date} ${at.time} 세션` : (this.id ?? "세션 없음");
    this.el("prev").disabled = i <= 0;
    this.el("next").disabled = i < 0 || i === this.sessions.length - 1;

    const spots = this.cache.get(this.id)?.spots;
    const state = JSON.stringify([this.id, this.cache.get(this.id)?.key, !spots && this.failed]);
    if (state === this.state) return;
    this.state = state;
    this.zones = countZones(spots ?? []);
    const placed = (spots ?? []).filter((s) => s.odom_x !== null).map(toSpot);
    // 실패가 위에 보이게 나중에 그린다
    this.dots.replaceChildren(
      ...placed.sort((a, b) => a.failed - b.failed).map((s) => svg("circle", { cx: s.x, cy: -s.y, r: 0.055, class: s.failed ? "fail" : "ok" })),
    );
    for (const [id, cell] of this.cells) cell.classList.toggle("tried", this.zones.some((z) => z.id === id));

    this.rows = new Map(
      this.zones.map((z) => {
        const row = html("div", "zone-row", html("span", "", zoneName(z.id)), html("b", "", percent(z)), html("span", "", `${z.success}/${z.tried}`));
        row.addEventListener("pointerenter", () => this.focus(z.id));
        row.addEventListener("pointerleave", () => this.focus(null));
        return [z.id, row];
      }),
    );
    const message = !this.id ? "수확 기록이 있는 세션이 없습니다" : spots ? "끝난 수확 기록이 없습니다" : this.failed ? "구역 기록을 읽지 못했습니다. 다시 시도합니다" : "불러오는 중입니다";
    this.el("rows").replaceChildren(...(this.zones.length ? this.rows.values() : [html("p", "detail-message", message)]));
    const tried = this.zones.reduce((a, z) => a + z.tried, 0);
    const success = this.zones.reduce((a, z) => a + z.success, 0);
    const missing = (spots?.length ?? 0) - placed.length;
    this.el("total").textContent = tried ? `세션 전체 ${percent({ tried, success })}  (성공 ${success} / 시도 ${tried})` : "";
    this.el("note").textContent = missing ? `${missing}개는 위치 기록이 없어 점이 없습니다` : "";
    this.focus(this.focused);
  }

  // 구역의 통로 한가운데에 정보를 띄운다. 딸기는 양쪽 베드에 있어서 점을 가리지 않는다
  focus(id) {
    this.focused = id;
    for (const [key, cell] of this.cells) cell.classList.toggle("active", key === id);
    for (const [key, row] of this.rows ?? []) row.classList.toggle("active", key === id);
    const tip = this.el("tip");
    const cell = this.cells.get(id);
    tip.hidden = !cell;
    if (!cell) return;
    const zone = this.zones.find((z) => z.id === id);
    const unused = !zone && !HARVEST_ZONES.find((z) => z.id === id).patrolled;
    const bar = html("div", "zone-bar");
    if (zone) {
      const ok = html("i", "");
      ok.style.width = `${(zone.success / zone.tried) * 100}%`;
      bar.append(ok);
    }
    tip.replaceChildren(
      html("span", "", unused ? zoneName(id).replace(/^통로 \d+/, "가운데 통로") : zoneName(id)),
      ...(zone
        ? [html("strong", "", `성공률 ${percent(zone)}`), bar, html("span", "", `성공 ${zone.success} · 실패 ${zone.tried - zone.success}`)]
        : [html("strong", "none", unused ? "로봇이 수확하지 않는 구역" : "수확 기록 없음")]),
    );
    const box = cell.getBoundingClientRect();
    const map = this.el("map").getBoundingClientRect();
    const half = tip.offsetWidth / 2 + 4;
    tip.style.left = `${Math.max(half, Math.min(map.width - half, box.left + box.width / 2 - map.left))}px`;
    tip.style.top = `${box.top + box.height / 2 - map.top}px`;
  }
}
