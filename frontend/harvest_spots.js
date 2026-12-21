// 수확 위치: 위에서 본 맵에 딸기를 따려고 한 자리마다 성공은 빨강, 실패는 회색 점을 찍고, 실패가 많은 구역을 알려준다.

import { FAIL_REASONS, zoneName } from "./berry_page.js";
import { ODOM_ORIGIN } from "./farm_layout.js";
import { gradeOf } from "./harvest_results.js";

const POLL_MS = 5000;
const ALL_POLL_MS = 30000;
const RETRY_MS = 1000;
const WORST_ZONES = 3;

// 구역마다 시도와 실패를 세어 실패가 많은 순으로 돌려준다. 실패 수가 같으면 실패율이 높은 구역이 먼저다
export function worstZones(spots) {
  const zones = new Map();
  for (const { zone_id: id, status } of spots) {
    const zone = zones.get(id) ?? { id, tried: 0, failed: 0 };
    zone.tried++;
    if (status === "FAIL") zone.failed++;
    zones.set(id, zone);
  }
  return [...zones.values()]
    .filter((z) => z.failed)
    .sort((a, b) => b.failed - a.failed || b.failed / b.tried - a.failed / a.tried)
    .slice(0, WORST_ZONES);
}

export class HarvestSpots {
  // onChange(spots): 맵에 찍을 점이 바뀌었을 때
  constructor(root, { mongoOk, onChange }) {
    this.el = (name) => root.querySelector(`[data-spots="${name}"]`);
    this.root = root;
    Object.assign(this, { mongoOk, onChange });
    this.session = null;
    this.all = false; // 전체 세션을 합쳐 보는 중인지
    this.shown = false;
    this.buttons = root.querySelectorAll("[data-scope]");
    this.buttons.forEach((b) =>
      b.addEventListener("click", () => {
        this.all = b.dataset.scope === "all";
        this.restart();
      }),
    );
    this.show([], "");
  }

  // 수확 위치를 보고 있을 때만 DB 를 읽는다
  setShown(shown) {
    if (shown === this.shown) return;
    this.shown = shown;
    this.root.hidden = !shown;
    this.restart();
  }

  // 화면에서 보고 있는 세션. past: 예전 세션이면 값이 더 바뀌지 않으므로 한 번만 읽는다
  setSession(id, past = false) {
    if (id === this.session && past === this.past) return;
    this.session = id;
    this.past = past;
    this.el("session").textContent = past ? "예전 세션" : "현재 세션";
    if (!this.all) this.restart();
  }

  // 이전 점을 지우고 새로 읽는다
  restart() {
    clearTimeout(this.timer);
    this.request = null; // 읽는 중이던 것은 버린다
    this.buttons.forEach((b) => b.classList.toggle("active", (b.dataset.scope === "all") === this.all));
    if (!this.shown) return;
    this.show([], "불러오는 중입니다");
    this.poll();
  }

  async poll() {
    clearTimeout(this.timer);
    const request = (this.request = {});
    const { all, session } = this;
    let delay = RETRY_MS;
    if (!this.mongoOk()) this.show([], "서버와 연결이 끊겼습니다");
    else if (!all && !session) this.show([], "현재 세션을 찾고 있습니다");
    else {
      delay = all ? ALL_POLL_MS : POLL_MS;
      let note = "수확 위치를 읽지 못했습니다. 다시 시도합니다";
      let spots = null;
      try {
        const query = all ? "" : `?session_id=${encodeURIComponent(session)}`;
        const res = await fetch(`/api/v1/ui/harvest-map${query}`, { cache: "no-store", signal: AbortSignal.timeout(15000) });
        if (res.status === 404) note = "수확 위치를 읽으려면 서버를 다시 켜야 합니다 (hmi_server.py)";
        if (res.ok) spots = (await res.json()).data;
      } catch (_) {
        // 다음 차례에 다시 읽는다
      }
      if (this.request !== request) return; // 그사이 다른 세션이나 화면으로 바뀌었다
      if (spots) this.show(spots, spots.length ? "" : "끝난 수확 기록이 없습니다");
      else this.show([], note);
      if (spots && this.past && !all) return;
    }
    this.timer = setTimeout(() => this.poll(), delay);
  }

  show(spots, note) {
    const failed = spots.filter((s) => s.status === "FAIL").length;
    const unknown = spots.filter((s) => s.odom_x === null).length;
    this.el("ok").textContent = spots.length - failed;
    this.el("fail").textContent = failed;
    const notes = [this.past && !this.all && "재생 시각과 상관없이 세션 전체 결과입니다.", unknown && `${unknown}개는 위치 기록이 없어 맵에 없습니다.`];
    this.el("note").textContent = note || notes.filter(Boolean).join(" ");
    const worst = worstZones(spots);
    this.el("worst").hidden = !worst.length;
    this.el("zones").replaceChildren(
      ...worst.map((z) => {
        const row = document.createElement("li");
        const name = Object.assign(document.createElement("span"), { textContent: zoneName(z.id) });
        const count = Object.assign(document.createElement("b"), { textContent: `${z.tried}개 중 ${z.failed}개 실패` });
        row.append(name, count);
        return row;
      }),
    );
    this.onChange(spots.filter((s) => s.odom_x !== null).map(toSpot));
  }
}

// 맵에 찍을 점 하나. text: 마우스를 올렸을 때 보여줄 설명
export function toSpot({ zone_id: zone, status, fail_reason: reason, ripeness, odom_x: x, odom_y: y }) {
  const failed = status === "FAIL";
  const grade = gradeOf(ripeness);
  const result = failed ? `실패 (${FAIL_REASONS[reason]?.short ?? "원인 기록 없음"})` : "성공";
  return {
    x: x + ODOM_ORIGIN.x,
    y: y + ODOM_ORIGIN.y,
    failed,
    text: [zoneName(zone), grade && `숙도 ${grade}`, result].filter(Boolean).join(" · "),
  };
}
