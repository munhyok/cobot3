// 제목 옆의 세션 버튼과 목록, 예전 세션을 볼 때 나오는 재생 막대

import { ReplayPlayer, SessionRecord } from "./replay.js";

const two = (n) => String(n).padStart(2, "0");
const el = (tag, className, text = "") => Object.assign(document.createElement(tag), { className, textContent: text });

// 세션 이름(v3_YYYYMMDD_HHMMSS_xxxxxx)에서 시작한 날짜와 시각
export function sessionTime(id) {
  const [, month, day, h, m] = id?.match(/\d{4}(\d{2})(\d{2})_(\d{2})(\d{2})\d{2}/) ?? [];
  return h ? { date: `${Number(month)}/${Number(day)}`, time: `${h}:${m}` } : null;
}

export function duration(ms) {
  const min = Math.round(ms / 60000);
  if (min < 1) return "1분 미만";
  return min < 60 ? `${min}분` : `${Math.floor(min / 60)}시간 ${min % 60}분`;
}

function elapsed(ms) {
  const sec = Math.floor(ms / 1000);
  return `${Math.floor(sec / 3600)}:${two(Math.floor(sec / 60) % 60)}:${two(sec % 60)}`;
}

export class SessionMenu {
  // onFrame(view, id): 재생 중인 세션의 한 장면,  onLive(): 현재 세션으로 돌아왔을 때
  constructor({ onFrame, onLive }) {
    this.onFrame = onFrame;
    this.onLive = onLive;
    this.currentId = null; // 지금 돌고 있는(가장 늦게 시작한) 세션
    this.live = false; // Isaac Sim / ROS2가 실제로 연결돼 동작 중인지
    this.replayId = null;
    this.suspended = false; // 카메라와 통계 페이지를 보는 동안에는 재생을 멈춘다
    const get = (id) => document.getElementById(id);
    this.button = get("session-button");
    this.list = get("session-list");
    this.bar = get("replay-bar");
    this.range = get("replay-range");
    this.button.addEventListener("click", () => (this.list.hidden ? this.open() : this.close()));
    document.addEventListener("pointerdown", (ev) => {
      if (!this.list.contains(ev.target) && !this.button.contains(ev.target)) this.close();
    });
    document.addEventListener("keydown", (ev) => {
      if (ev.key === "Escape") this.close();
    });
    get("replay-live").addEventListener("click", () => this.goLive());
    get("replay-play").addEventListener("click", () => this.player.toggle());
    this.range.addEventListener("input", () => this.player.seek(this.player.record.start + Number(this.range.value)));
    this.speeds = document.querySelectorAll("[data-speed]");
    this.speeds.forEach((b) => b.addEventListener("click", () => this.player.setSpeed(Number(b.dataset.speed))));
    this.showButton();
  }

  get replaying() {
    return this.replayId !== null;
  }

  // 영상은 저장되지 않고, 통계는 모든 세션을 함께 보여주므로 두 페이지에서는 재생하지 않는다. 돌아오면 멈춘 자리부터 이어서 재생한다
  setSuspended(suspended) {
    if (suspended === this.suspended) return;
    this.suspended = suspended;
    this.loading = null;
    this.close();
    this.list.replaceChildren();
    this.button.hidden = suspended;
    if (!this.replaying) return;
    this.bar.hidden = suspended;
    if (suspended) {
      this.resume = this.player.playing;
      this.player.pause();
      this.onLive();
    } else if (this.resume) this.player.play();
    else this.player.frame();
  }

  setLive(live) {
    const next = Boolean(live);
    if (this.live === next) return;
    this.live = next;
    this.showButton();
    if (!this.list.hidden) this.open();
  }

  setCurrent(id) {
    this.currentId = id;
    this.showButton();
    if (!this.list.hidden) this.open();
  }

  showButton() {
    this.button.classList.toggle("replaying", this.replaying);
    if (this.replaying) {
      const at = sessionTime(this.replayId);
      this.button.querySelector("small").textContent = "예전 세션";
      this.button.querySelector("strong").textContent = at ? `${at.date} ${at.time}` : "-";
    } else if (this.live) {
      this.button.querySelector("small").textContent = "실시간 관제";
      this.button.querySelector("strong").textContent = "LIVE";
    } else {
      const at = sessionTime(this.currentId);
      this.button.querySelector("small").textContent = "최근 세션";
      this.button.querySelector("strong").textContent = at ? `${at.date} ${at.time}` : "-";
    }
  }

  close() {
    this.list.hidden = true;
    this.button.setAttribute("aria-expanded", "false");
  }

  async open() {
    this.list.hidden = false;
    this.button.setAttribute("aria-expanded", "true");
    if (!this.list.childElementCount) this.message("불러오는 중입니다");
    try {
      const res = await fetch("/api/v1/ui/sessions", { cache: "no-store", signal: AbortSignal.timeout(8000) });
      if (res.status === 404) return this.message("서버를 다시 켜야 세션 목록을 볼 수 있습니다 (hmi_server.py)");
      if (!res.ok) throw new Error(`HTTP ${res.status}`);
      const { data } = await res.json();
      const rows = [];
      if (this.live) rows.push(this.liveRow());
      rows.push(...data.map((s) => this.row(s)));
      if (rows.length) this.list.replaceChildren(...rows);
      else this.message("저장된 세션이 없습니다");
    } catch (_) {
      this.message("세션 목록을 읽지 못했습니다");
    }
  }

  message(text) {
    this.list.replaceChildren(el("p", "session-message", text));
  }

  liveRow() {
    const row = el("button", "session-row");
    row.classList.toggle("active", !this.replaying);
    row.append(
      el("strong", "", "실시간 관제 (LIVE)"),
      el("span", "", "Isaac Sim 연결됨"),
      el("span", "", "현재 실행 중"),
      el("em", "now", "라이브"),
    );
    row.addEventListener("click", () => this.goLive());
    return row;
  }

  row({ session_id: id, start_ms: start, end_ms: end, attempts, success }) {
    const at = sessionTime(id);
    const row = el("button", "session-row");
    row.title = id;
    row.classList.toggle("active", this.replaying ? id === this.replayId : (!this.live && id === this.currentId));
    row.disabled = start === null;
    row.append(
      el("strong", "", at ? `${at.date} ${at.time}` : id),
      el("span", "", start === null ? "로봇 기록 없음" : duration(end - start)),
      el("span", "", `수확 ${success} / 시도 ${attempts}`),
      el("em", "", start === null ? "" : "재생"),
    );
    row.addEventListener("click", () => this.load(id));
    return row;
  }

  async load(id) {
    this.loading = id;
    this.message("세션 기록을 불러오는 중입니다");
    try {
      const res = await fetch(`/api/v1/ui/replay?session_id=${encodeURIComponent(id)}`, { cache: "no-store", signal: AbortSignal.timeout(20000) });
      if (!res.ok) throw new Error(`HTTP ${res.status}`);
      const record = new SessionRecord((await res.json()).data);
      if (this.loading !== id) return; // 그사이 다른 세션을 골랐다
      this.player?.pause();
      this.replayId = id;
      this.player = new ReplayPlayer(record, (view, player) => this.show(view, player));
      this.range.max = record.end - record.start;
      this.drawMarks(record);
      this.bar.hidden = false;
      this.showButton();
      this.list.replaceChildren();
      this.close();
      this.player.play();
    } catch (err) {
      console.warn("세션을 재생하지 못했습니다:", err);
      if (this.loading === id) this.message("이 세션의 기록을 읽지 못했습니다");
    }
  }

  goLive() {
    this.loading = null;
    this.close();
    if (!this.replaying) return;
    this.player.pause();
    this.player = null;
    this.replayId = null;
    this.bar.hidden = true;
    this.showButton();
    if (!this.suspended) this.onLive();
  }

  // 딸기마다 결과가 나온 시각을 막대 위에 표시한다
  drawMarks({ start, end, berries }) {
    document.getElementById("replay-marks").replaceChildren(
      ...berries.filter((b) => b.status && b.endMs <= end).map((b) => {
        const mark = el("i", b.status === "SUCCESS" ? "ok" : "fail");
        mark.style.left = `${((b.endMs - start) / (end - start)) * 100}%`;
        return mark;
      }),
    );
  }

  show(view, { t, playing, speed, record }) {
    this.range.value = t - record.start;
    document.getElementById("replay-play").textContent = playing ? "❚❚ 멈춤" : "▶ 재생";
    document.getElementById("replay-clock").textContent = new Date(t).toTimeString().slice(0, 8);
    document.getElementById("replay-elapsed").textContent = `${elapsed(t - record.start)} / ${elapsed(record.end - record.start)}`;
    this.speeds.forEach((b) => b.classList.toggle("active", Number(b.dataset.speed) === speed));
    this.onFrame(view, this.replayId);
  }
}
