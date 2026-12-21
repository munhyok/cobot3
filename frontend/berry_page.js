// 딸기 정보 페이지: 고른 딸기의 확대 사진, 일련번호, 숙도, 그리퍼 시도 횟수, 스캔 사진

import { gradeOf } from "./harvest_results.js";
import { drawScan, loadScan } from "./scan_photo.js";

const POLL_MS = 5000;
const NOTES = {
  loading: "불러오는 중입니다",
  empty: "이 세션에서 수확을 시도한 딸기가 아직 없습니다",
  unsupported: "딸기 정보를 읽으려면 서버를 frontend/hmi_server.py 로 켜야 합니다",
  error: "딸기 기록을 읽지 못했습니다. 다시 시도합니다",
};
const LIST_LIMIT = 200;
// harvest_logs.fail_reason. 로봇이 남기는 원인은 이 세 가지이고, 여기에 없는 값은 "기타"로 모은다
export const FAIL_REASONS = {
  CUT_FAILED: { short: "절단 실패", detail: "줄기를 자르지 못했습니다" },
  DROPPED_IN_TRANSIT: { short: "이송 중 낙하", detail: "자른 뒤 상자로 옮기다가 떨어뜨렸습니다" },
  PLACE_FAILED: { short: "적재 실패", detail: "상자까지 옮겼지만 넣지 못했습니다" },
};
const OTHER_REASON = { short: "기타", detail: "원인이 기록되지 않았습니다" };
const reasonKey = (berry) => (berry.status !== "FAIL" ? null : berry.fail_reason in FAIL_REASONS ? berry.fail_reason : "OTHER");

export function zoneName(zone) {
  const [, aisle, z] = zone?.match(/^aisle(\d+)_z(\d+)$/) ?? [];
  return aisle ? `통로 ${aisle} · 구역 ${z}` : (zone ?? "구역 미확인");
}

// 일련번호: {세션 끝 10자}_{구역}_{구역 안 순번}_{스캔 시각 초}_{나노초}_{탐지 번호}
function shortName({ berry_id: id, zone_id: zone }) {
  const order = id.match(/_(\d+)_\d+_\d+_\d+$/)?.[1];
  return order ? `${zoneName(zone)} · ${order}번째` : id;
}

// short: 목록에 쓰는 짧은 말
function resultOf(berry) {
  if (berry.status === "SUCCESS") return { kind: "ok", text: "수확 성공", short: "수확 성공", detail: "" };
  if (berry.status !== "FAIL") return { kind: "picking", text: "수확 중", short: "수확 중", detail: "" };
  const { short, detail } = FAIL_REASONS[berry.fail_reason] ?? OTHER_REASON;
  return { kind: "fail", text: `수확 실패 · ${short}`, short, detail: berry.fail_reason && detail === OTHER_REASON.detail ? berry.fail_reason : detail };
}

const ripenessText = (berry) => gradeOf(berry.ripeness) ?? "미확인";

export class BerryPage {
  constructor(root) {
    const el = (name) => root.querySelector(`[data-berry="${name}"]`);
    this.el = Object.fromEntries(
      ["photo", "scan", "scan-button", "photo-note", "name", "id", "ripeness", "ripeness-key", "attempts", "attempts-note", "result", "result-note", "fail-total", "fail-reasons", "list", "note", "latest"].map((n) => [n, el(n)]),
    );
    this.berries = [];
    this.selectedId = null; // null 이면 가장 최근 딸기를 따라간다
    this.enlarged = false; // 스캔 사진 전체를 크게 보는 중인지
    this.reason = null; // 이 원인으로 실패한 딸기만 목록에 보여준다. null 이면 전부
    this.el.latest.addEventListener("click", () => {
      this.reason = null;
      this.select(null);
    });
    this.el["scan-button"].addEventListener("click", () => {
      this.enlarged = !this.enlarged;
      this.drawPhotos();
    });
    this.note("loading");
  }

  // 이 페이지를 보고 있을 때만 DB 를 읽는다
  setShown(shown) {
    clearTimeout(this.timer);
    this.shown = shown;
    if (shown && this.replaying) this.render();
    else if (shown) this.poll();
  }

  // 세션이 바뀌면 고른 딸기와 목록을 비우고 새 세션의 기록을 읽는다
  setSession(id) {
    this.replaying = false;
    this.session = id;
    this.berries = [];
    this.selectedId = null;
    this.reason = null;
    this.clearDetails();
    this.render();
    this.note("loading");
    if (this.shown) this.poll();
  }

  // 예전 세션을 재생하는 동안 그 시각까지의 딸기를 받아 보여준다 (DB 는 읽지 않는다)
  showReplay(id, berries) {
    if (!this.replaying || this.session !== id) {
      this.setSession(null);
      this.replaying = true;
      this.session = id;
      this.berries = null;
    }
    const same = this.berries?.length === berries.length && this.berries.every((b, i) => b.berry_id === berries[i].berry_id && b.status === berries[i].status);
    if (same) return;
    this.berries = berries;
    if (!berries.some((b) => b.berry_id === this.selectedId)) this.selectedId = null;
    if (!berries.some((b) => reasonKey(b) === this.reason)) this.reason = null;
    if (!berries.length) this.clearDetails();
    this.note(berries.length ? null : "empty");
    if (this.shown) this.render();
  }

  clearDetails() {
    for (const name of ["name", "id", "ripeness", "attempts", "result"]) this.el[name].textContent = "-";
    for (const name of ["attempts-note", "result-note"]) this.el[name].textContent = "";
    for (const name of ["ripeness-key", "result"]) this.el[name].className = "";
    this.photoKey = null;
    this.scan = null;
    this.drawPhotos();
  }

  async poll() {
    clearTimeout(this.timer);
    if (this.replaying) return;
    const session = this.session;
    if (!session) this.note(this.unsupported ? "unsupported" : "loading");
    else {
      try {
        const query = new URLSearchParams({ session_id: session, limit: LIST_LIMIT });
        const res = await fetch(`/api/v1/ui/berries?${query}`, { cache: "no-store", signal: AbortSignal.timeout(4000) });
        if (!res.ok) throw new Error(`HTTP ${res.status}`);
        const berries = (await res.json()).data;
        if (session !== this.session || this.replaying) return; // 그사이 세션이 바뀌어 setSession() 이 새로 읽고 있다
        this.berries = berries;
        this.note(berries.length ? null : "empty");
        this.render();
      } catch (_) {
        if (session !== this.session || this.replaying) return;
        this.note("error");
      }
    }
    clearTimeout(this.timer);
    if (this.shown) this.timer = setTimeout(() => this.poll(), session ? POLL_MS : 1000);
  }

  note(key) {
    this.el.note.hidden = !key;
    this.el.note.textContent = NOTES[key] ?? "";
  }

  select(id) {
    this.selectedId = id;
    this.render();
  }

  render() {
    const berry = this.berries.find((b) => b.berry_id === this.selectedId) ?? this.berries[0];
    this.el.latest.classList.toggle("active", this.selectedId === null);
    this.renderReasons();
    this.renderList(berry);
    if (!berry) return;

    this.el.name.textContent = shortName(berry);
    this.el.id.textContent = berry.berry_id;
    const grade = gradeOf(berry.ripeness);
    this.el.ripeness.textContent = ripenessText(berry);
    this.el["ripeness-key"].className = `donut-key ${grade ? `r${grade}` : "unknown"}`;

    // 재시도 횟수가 DB 에 전달되지 않으면 모두 0 으로 남는다. 0 이 아닌 값이 하나라도 있어야 0 을 믿는다
    const retries = berry.cut_retry_count ?? 0;
    const recorded = this.berries.some((b) => b.cut_retry_count > 0);
    this.el.attempts.textContent = recorded ? `${retries + 1}회` : "1회 이상";
    this.el["attempts-note"].textContent = recorded ? `다시 자른 횟수 ${retries}회` : "재시도 횟수가 DB에 기록되지 않고 있습니다";

    const result = resultOf(berry);
    this.el.result.textContent = result.text;
    this.el.result.className = `berry-result ${result.kind}`;
    this.el["result-note"].textContent = result.detail;
    this.showPhoto(berry);
  }

  // 원인별 실패 수. 누르면 목록에 그 원인의 딸기만 남고, 다시 누르면 전부 보인다
  renderReasons() {
    const state = JSON.stringify([this.berries, this.reason]);
    if (state === this.reasonState) return;
    this.reasonState = state;
    const failed = this.berries.map(reasonKey).filter(Boolean);
    const finished = this.berries.filter((b) => b.status).length;
    this.el["fail-total"].textContent = `세션 ${finished}개 중 ${failed.length}개`;
    const entries = Object.entries(FAIL_REASONS);
    if (failed.includes("OTHER")) entries.push(["OTHER", OTHER_REASON]);
    this.el["fail-reasons"].replaceChildren(
      ...entries.map(([key, { short, detail }]) => {
        const count = failed.filter((k) => k === key).length;
        const btn = Object.assign(document.createElement("button"), { className: "fail-reason", title: detail, disabled: count === 0 });
        btn.classList.toggle("active", this.reason === key);
        btn.setAttribute("aria-pressed", String(this.reason === key));
        btn.append(Object.assign(document.createElement("span"), { textContent: short }), Object.assign(document.createElement("strong"), { textContent: count }));
        btn.addEventListener("click", () => this.filter(this.reason === key ? null : key));
        return btn;
      }),
    );
  }

  filter(key) {
    this.reason = key;
    if (key) this.selectedId = this.berries.find((b) => reasonKey(b) === key).berry_id;
    this.render();
    this.el.list.scrollTop = 0;
  }

  renderList(current) {
    const state = JSON.stringify([this.berries, current?.berry_id, this.reason]);
    if (state === this.listState) return;
    this.listState = state;
    this.el.list.replaceChildren(
      ...this.berries.filter((b) => !this.reason || reasonKey(b) === this.reason).map((b) => {
        const grade = gradeOf(b.ripeness);
        const { kind, short } = resultOf(b);
        const row = document.createElement("button");
        row.className = `berry-row${b === current ? " active" : ""}`;
        const time = new Date(b.started_at).toTimeString().slice(0, 5);
        const cells = [["time", time], ["name", shortName(b)], ["grade", grade ? `숙도 ${grade}` : "미확인"], [`berry-result ${kind}`, short]];
        row.append(...cells.map(([cls, value]) => Object.assign(document.createElement("span"), { className: cls, textContent: value })));
        row.querySelector(".grade").prepend(Object.assign(document.createElement("i"), { className: `donut-key ${grade ? `r${grade}` : "unknown"}` }));
        row.addEventListener("click", () => this.select(b.berry_id));
        return row;
      }),
    );
  }

  async showPhoto({ berry_id: id, scan_image_id: imageId }) {
    const key = `${id}/${imageId}`;
    if (key === this.photoKey) return;
    this.photoKey = key;
    this.scan = null;
    this.enlarged = false;
    this.drawPhotos(imageId ? "사진을 불러오는 중입니다" : "스캔 사진이 아직 없습니다");
    if (!imageId) return;
    try {
      const scan = await loadScan(`/api/v1/images/${encodeURIComponent(imageId)}`);
      if (this.photoKey !== key) return; // 그사이 다른 딸기를 골랐다
      this.scan = scan;
      this.drawPhotos();
    } catch (err) {
      if (this.photoKey !== key) return;
      console.warn("스캔 사진을 읽지 못했습니다:", err.message);
      this.photoKey = null; // 다음 갱신 때 다시 읽는다
      this.drawPhotos("스캔 사진을 읽지 못했습니다");
    }
  }

  // 큰 화면은 딸기 확대, 구석은 스캔 사진 전체. 구석을 누르면 서로 바꾼다
  drawPhotos(note = "") {
    const { photo, scan } = this.el;
    this.el["photo-note"].textContent = note;
    photo.hidden = !this.scan;
    this.el["scan-button"].hidden = !this.scan?.crop;
    if (!this.scan) return;
    const { full, crop } = this.scan;
    drawScan(photo, full, this.enlarged ? null : crop);
    if (crop) drawScan(scan, full, this.enlarged ? crop : null);
    this.el["scan-button"].querySelector("span").textContent = this.enlarged ? "딸기 확대" : "스캔 사진";
  }
}
