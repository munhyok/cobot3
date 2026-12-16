// 카메라 3대를 전환하며 보는 CCTV 화면. 수확 / 온실 전경은 백엔드의 기존 MJPEG 주소를 그대로 쓰고,
// 상자 교환은 3D 맵을 스테이션 위에서 그린 가상 카메라다 (시뮬레이션에 그 자리를 찍는 카메라가 없다).
//
// <img src="...mjpeg"> 로는 영상이 끊긴 것을 알 수 없어서, fetch 로 직접 읽어 장면마다 받은 시각을 잰다.

const STALE_MS = 3000;
const RETRY_MS = 2000;
const FPS_WINDOW_MS = 3000;

const CHANNELS = [
  { id: "harvest", url: "/api/v1/hmi/camera.mjpeg" },
  { id: "overview", url: "/api/v1/hmi/overview.mjpeg" },
];
const EXCHANGE_STREAM = { id: "exchange", url: "/api/v1/hmi/ystation_top.mjpeg" };

// multipart 응답을 조각조각 받아 완성된 JPEG 마다 onFrame 을 부른다 (백엔드가 Content-Length 를 붙여 준다)
export class MjpegParser {
  constructor(onFrame) {
    this.onFrame = onFrame;
    this.buf = new Uint8Array(0);
  }

  push(chunk) {
    const merged = new Uint8Array(this.buf.length + chunk.length);
    merged.set(this.buf);
    merged.set(chunk, this.buf.length);
    this.buf = merged;
    for (;;) {
      const end = this.headerEnd();
      if (end < 0) return;
      const header = new TextDecoder("latin1").decode(this.buf.subarray(0, end));
      const length = Number(/content-length:\s*(\d+)/i.exec(header)?.[1]);
      if (!length) throw new Error("MJPEG 조각에 Content-Length 가 없습니다");
      if (this.buf.length < end + length) return;
      this.onFrame(this.buf.slice(end, end + length));
      this.buf = this.buf.slice(end + length);
    }
  }

  headerEnd() {
    const b = this.buf;
    for (let i = 0; i + 3 < b.length; i++) {
      if (b[i] === 13 && b[i + 1] === 10 && b[i + 2] === 13 && b[i + 3] === 10) return i + 4;
    }
    return -1;
  }
}

class Channel {
  constructor({ id, url }) {
    this.url = url;
    this.el = document.getElementById(`cctv-${id}`);
    this.img = this.el.querySelector("img");
    this.message = this.el.querySelector(".cctv-message");
    this.available = false;
    this.times = [];
    this.lastSeen = null;
  }

  // available: 백엔드가 이 카메라 영상을 한 번이라도 받았는지. 없으면 연결을 만들지 않는다
  setAvailable(available) {
    this.available = available;
    if (available && this.shown && !document.hidden) this.open();
    else this.close();
  }

  async open() {
    if (this.abort) return;
    const abort = (this.abort = new AbortController());
    this.times = [];
    try {
      const res = await fetch(this.url, { signal: abort.signal });
      if (!res.ok) throw new Error(`HTTP ${res.status}`);
      const parser = new MjpegParser((jpeg) => this.show(jpeg));
      const reader = res.body.getReader();
      for (;;) {
        const { done, value } = await reader.read();
        if (done) break;
        parser.push(value);
      }
    } catch (err) {
      if (!abort.signal.aborted) console.warn(`CCTV 연결 끊김 (${this.url}):`, err.message);
    }
    if (abort.signal.aborted) return;
    setTimeout(() => {
      if (this.abort !== abort) return;
      this.abort = null;
      this.setAvailable(this.available);
    }, RETRY_MS);
  }

  close() {
    this.abort?.abort();
    this.abort = null;
  }

  show(jpeg) {
    const now = performance.now();
    this.times.push(now);
    while (now - this.times[0] > FPS_WINDOW_MS) this.times.shift();
    if (this.times.length > 1) this.lastSeen = new Date();
    const url = URL.createObjectURL(new Blob([jpeg], { type: "image/jpeg" }));
    this.img.onload = this.img.onerror = () => URL.revokeObjectURL(url);
    this.img.src = url;
    this.img.hidden = false;
  }

  // 연결 직후의 첫 장면은 백엔드에 남아 있던 옛 장면일 수 있어, 두 장 이상 이어져야 LIVE 로 본다
  status() {
    const n = this.times.length;
    const live = Boolean(this.abort) && n > 1 && performance.now() - this.times[n - 1] < STALE_MS;
    const fps = live ? ((n - 1) * 1000) / Math.max(1, this.times[n - 1] - this.times[0]) : 0;
    return { live, fps };
  }

  refresh() {
    const { live, fps } = this.status();
    this.el.classList.toggle("no-signal", !live);
    this.message.textContent = this.lastSeen
      ? `NO SIGNAL · 마지막 영상 ${this.lastSeen.toTimeString().slice(0, 8)}`
      : "NO SIGNAL";
    return { live, fps };
  }
}

// 영상이 아니라 로봇 위치로 그리는 화면. state: { live, text }
class VirtualChannel {
  constructor(id) {
    this.el = document.getElementById(`cctv-${id}`);
    this.message = this.el.querySelector(".cctv-message");
    this.state = { live: false, text: "위치 없음" };
  }

  setAvailable() {}

  refresh() {
    const { live, text } = this.state;
    this.el.classList.toggle("no-signal", !live);
    this.message.textContent = text;
    return { live, text };
  }
}

// 실물 Y-스테이션 탑뷰 스트림이 들어오면 실제 영상을 보여주고, 없으면 3D 가상 카메라로 폴백한다.
class ExchangeHybridChannel {
  constructor() {
    this.stream = new Channel(EXCHANGE_STREAM);
    this.virtual = new VirtualChannel("exchange");
    this.view3d = document.getElementById("exchange-3d");
    this.el = this.stream.el;
    this.available = false;
    this.shown = false;
    this.state = { live: false, text: "위치 없음" };
  }

  setAvailable(available) {
    this.available = Boolean(available);
    this.stream.shown = this.shown;
    this.stream.setAvailable(this.available);
    if (!this.available && this.stream.img) this.stream.img.hidden = true;
    if (this.view3d) this.view3d.hidden = this.available;
  }

  refresh() {
    if (this.available) {
      const res = this.stream.refresh();
      if (this.view3d) this.view3d.hidden = res.live;
      return res;
    }
    if (this.stream.img) this.stream.img.hidden = true;
    if (this.view3d) this.view3d.hidden = false;
    this.virtual.state = this.state;
    return this.virtual.refresh();
  }
}

export class Cctv {
  // onOverviewView(view): 전경 카메라의 시점(iso | top | follow)을 바꾸는 함수
  constructor(onOverviewView) {
    this.channels = Object.fromEntries(CHANNELS.map((c) => [c.id, new Channel(c)]));
    this.channels.exchange = new ExchangeHybridChannel();
    this.tabs = document.querySelectorAll("[data-cctv]");
    this.tabs.forEach((b) => b.addEventListener("click", () => this.select(b.dataset.cctv)));
    for (const [id, ch] of Object.entries(this.channels)) {
      ch.el.addEventListener("click", () => this.select(id));
    }
    window.addEventListener("keydown", (ev) => {
      if (ev.ctrlKey || ev.altKey || ev.metaKey || ev.repeat) return;
      const id = Object.keys(this.channels)[["Digit1", "Digit2", "Digit3"].indexOf(ev.code)];
      if (id) this.select(id);
    });
    const views = document.querySelectorAll("[data-overview]");
    views.forEach((b) =>
      b.addEventListener("click", () => {
        views.forEach((v) => v.classList.toggle("active", v === b));
        onOverviewView(b.dataset.overview);
      }),
    );
    const screen = document.getElementById("cctv-screen");
    document.getElementById("cctv-fullscreen").addEventListener("click", () => {
      if (document.fullscreenElement) document.exitFullscreen();
      else screen.requestFullscreen();
    });
    // 보이지 않는 탭은 영상을 받지 않는다 (브라우저의 서버당 연결 수 한도를 아낀다)
    document.addEventListener("visibilitychange", () => {
      for (const ch of Object.values(this.channels)) ch.setAvailable(ch.available);
    });
    this.select("harvest");
    setInterval(() => this.refresh(), 500);
  }

  select(id) {
    this.main = id;
    this.tabs.forEach((b) => b.classList.toggle("active", b.dataset.cctv === id));
    for (const [cid, ch] of Object.entries(this.channels)) ch.el.classList.toggle("main", cid === id);
    document.getElementById("cctv-views").hidden = id !== "overview";
    this.refresh();
  }

  // CCTV 가 있는 페이지를 보고 있는지. 다른 페이지에 있는 동안에는 영상을 받지 않는다
  setShown(shown) {
    for (const ch of Object.values(this.channels)) {
      ch.shown = shown;
      ch.setAvailable(ch.available);
    }
  }

  setAvailable({ harvest, overview, exchange = false }) {
    for (const [id, available] of Object.entries({ harvest, overview, exchange })) {
      const ch = this.channels[id];
      if (ch && ch.available !== available) ch.setAvailable(available);
    }
  }

  // 교환 카메라가 쓰는 로봇 위치의 상태
  setExchangeState(state) {
    this.channels.exchange.state = state;
  }

  refresh() {
    for (const [id, ch] of Object.entries(this.channels)) {
      const { live, fps, text: label } = ch.refresh();
      document.querySelector(`[data-cctv="${id}"] .cctv-dot`).classList.toggle("live", live);
      if (id !== this.main) continue;
      const text = document.getElementById("cctv-status");
      text.textContent = label ?? (live ? `LIVE ${fps.toFixed(0)} FPS` : "NO SIGNAL");
      text.className = `monitor-pill ${live ? "" : "err"}`;
    }
  }
}
