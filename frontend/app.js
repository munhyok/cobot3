// 딸기농장 관제 HMI (3D 온실 맵 + 실버 산업용 HMI 콘솔)

import { BerryPage } from "./berry_page.js";
import { Cctv } from "./cctv.js";
import { Donut } from "./donut.js";
import { ODOM_ORIGIN, S_PATH } from "./farm_layout.js";
import { HarvestSpots } from "./harvest_spots.js";
import { HarvestResults } from "./harvest_results.js";
import { HarvesterActivity } from "./harvester_activity.js";
import { LoaderFleet } from "./loader_fleet.js";
import { FarmMap3D, ROBOTS } from "./map3d.js";
import { RobotPositions } from "./robot_positions.js";
import { SessionMenu, sessionTime } from "./session_menu.js";
import { SessionPage } from "./session_page.js";
import { SessionStats } from "./session_stats.js";

const ESTOP_GRACE_MS = 1500;
const SESSION_START_MS = 2 * 60 * 1000; // 새 세션이 시작되고 첫 위치가 올 때까지 기다려 주는 시간

const state = {
  rosConnected: false,
  everLive: false, // 화면을 연 뒤 실제 로봇 위치를 한 번이라도 받았는지
  mongoOk: null, // 서버가 알려 주는 DB 상태. 서버의 첫 응답을 받기 전에는 null
  x: S_PATH[0][0],
  y: S_PATH[0][1],
  yawDeg: 0.0,
  vel: 0,
  outriggerDown: true,
  joints: [78.0, -25.0, 95.0, 0.0, 50.0, 90.0],
  exceptionCode: 0,
  estop: false,
  estopAt: 0,
  sessionAt: -Infinity, // 화면을 보는 중에 새 세션이 시작된 시각
};

function updateClock() {
  const el = document.getElementById("clock-time");
  el.textContent = new Date().toTimeString().slice(0, 8);
}
setInterval(updateClock, 1000);
updateClock();

const fleet = new LoaderFleet();
let activity = new HarvesterActivity();
const results = new HarvestResults();
const positions = new RobotPositions(applyLoggedPosition, startSession);
const donut = new Donut(document.getElementById("harvest-result"));
const berryPage = new BerryPage(document.getElementById("page-berry"));
const cctv = new Cctv((view) => sendCommand("set_view", { view }));
const sessions = new SessionMenu({ onFrame: showReplayFrame, onLive: endReplay });
let replay = null; // 예전 세션을 재생하는 동안 보여줄 장면 (replay.js 의 at() 값). 평소에는 null
let beforeReplay = null;
let map3d = null;
try {
  map3d = new FarmMap3D(document.getElementById("map-3d"));
} catch (err) {
  console.error("3D 맵을 만들지 못했습니다:", err);
  document.getElementById("map-3d-error").hidden = false;
}
const spots = new HarvestSpots(document.getElementById("spots-panel"), {
  mongoOk: () => state.mongoOk,
  onChange: (list) => map3d?.setSpots(list),
});
const stats = new SessionStats(document.getElementById("page-stats"), {
  mongoOk: () => state.mongoOk,
  picture: (range) => map3d?.topPicture(range) ?? Promise.reject(new Error("3D 맵 없음")),
});
const sessionPage = new SessionPage(document.getElementById("page-sessions"), { onDeleted: forgetSession });
map3d?.addExchangeView(document.getElementById("exchange-3d"));
map3d?.ready.catch((err) => {
  console.error("3D 모양을 불러오지 못했습니다:", err);
  const el = document.getElementById("map-3d-error");
  el.textContent = "3D 모양 파일을 불러오지 못했습니다. 로봇 위치는 색 판으로 표시됩니다.";
  el.hidden = false;
});

// replay(예전 세션 재생) | live(ROS 실시간) | db(1초마다 기록되는 실제 위치) | stale(위치가 오지 않음, 마지막 위치)
function harvesterSource() {
  if (replay) return "replay";
  if (state.rosConnected) return "live";
  if (positions.fresh("harvester")) return "db";
  return "stale";
}

// E-STOP 은 정지 속도를 한 번 보낼 뿐이라, v3 의 자율 주행이 속도를 다시 보내면 로봇이 계속 움직일 수 있다
function estopIgnored() {
  return state.estop && ["live", "db"].includes(harvesterSource()) && state.vel > 0.02 && performance.now() - state.estopAt > ESTOP_GRACE_MS;
}

function nearestPathIdx() {
  const dist = S_PATH.map(([px, py]) => Math.hypot(px - state.x, py - state.y));
  return dist.indexOf(Math.min(...dist));
}

const sessionStarting = () => performance.now() - state.sessionAt < SESSION_START_MS;

// 로봇 위치가 오지 않는 까닭. 서버가 꺼졌거나 서버가 DB(MongoDB)에 닿지 못하면 서버 연결 끊김으로 본다
function offState() {
  if (state.mongoOk === null) return { text: "서버 연결 중", led: "led-off", alert: false };
  if (!state.mongoOk) return { text: "서버 연결 끊김", led: "led-red", alert: true };
  if (sessionStarting()) return { text: "새 세션 준비 중", led: "led-amber", alert: false };
  if (state.everLive) return { text: "연결 끊김", led: "led-red", alert: true };
  return { text: "로봇 미연결", led: "led-off", alert: false };
}

function harvesterStatus(source) {
  if (source === "replay") return replay.activity;
  if (source === "stale") return { text: offState().text, kind: offState().alert ? "alert" : "waiting" };
  if (estopIgnored()) return { text: "정지 안 됨!", kind: "alert" };
  if (state.estop) return { text: "긴급 정지", kind: "alert" };
  return activity.current;
}

const RESULT_NOTES = {
  loading: "불러오는 중입니다",
  db_off: "서버와 연결이 끊겼습니다",
  unsupported: "수확 기록을 읽으려면 서버를 frontend/hmi_server.py 로 켜야 합니다",
  error: "수확 기록을 읽지 못했습니다. 다시 시도합니다",
};

function resultNote({ attempts, picking }) {
  if (picking > 0) return `지금 ${picking}개 수확 중 (결과가 나오면 더해집니다)`;
  return attempts === 0 ? "이 세션의 수확 기록이 아직 없습니다" : "";
}

function refreshResults() {
  if (replay) donut.render(replay.results, resultNote(replay.results));
  else if (results.status === "ok") donut.render(results.data, resultNote(results.data));
  else donut.render(null, RESULT_NOTES[results.status]);
}

const SOURCE_TEXT = { replay: "재생", live: "LIVE", db: "DB", est: "추정", report: "보고", stale: "끊김", none: "-" };

// 적재 로봇 위치가 지금 들어오고 있는지를 교환 카메라의 신호 상태로 보여준다
function exchangeState({ front, back }) {
  const sources = [front.source, back.source];
  if (!map3d) return { live: false, text: "3D 화면을 열 수 없습니다" };
  if (sources.some((s) => ["live", "db"].includes(s))) return { live: true, text: "실제 위치 · 3D" };
  if (sources.some((s) => ["est", "report"].includes(s))) return { live: true, text: "마지막 보고 위치 · 3D" };
  return { live: false, text: "로봇 위치를 받지 못하고 있습니다" };
}

function refreshMap() {
  const source = harvesterSource();
  const status = harvesterStatus(source);
  const harvester = {
    pose: { x: state.x, y: state.y, yaw: (state.yawDeg * Math.PI) / 180 },
    source,
    status,
    label: status.text,
    joints: state.joints,
  };
  const robots = {
    harvester,
    front: replay ? fleet.replayView(replay.front) : fleet.view("front", harvester, state.mongoOk, positions.fresh("loader_front")),
    back: replay ? fleet.replayView(replay.back) : fleet.view("back", harvester, state.mongoOk, positions.fresh("loader_back")),
  };
  // 적재 로봇이 싣고 있는 상자의 딸기 수. 예전 세션을 재생할 때는 그때의 개수 기록이 없어 띄우지 않는다
  for (const id of ["front", "back"]) robots[id].loaded = replay ? null : fleet.loaded(id);
  map3d?.update(robots);
  cctv.setExchangeState(exchangeState(robots));
  for (const [id, r] of Object.entries(robots)) {
    const row = document.getElementById(`fleet-${id}`);
    row.querySelector(".fleet-state").textContent = r.label;
    const tag = row.querySelector(".fleet-source");
    const shown = id === "harvester" && r.source === "stale" && !offState().alert ? "none" : r.source; // 연결된 적이 없으면 끊김이 아니다
    tag.textContent = SOURCE_TEXT[shown];
    tag.className = `fleet-source ${shown}`;
  }
}

function refreshUI() {
  // LCD 텔레메트리
  document.getElementById("val-x").textContent = `${state.x.toFixed(2)}m`;
  document.getElementById("val-y").textContent = `${state.y.toFixed(2)}m`;
  document.getElementById("val-yaw").textContent = `${Math.round(state.yawDeg)}°`;
  document.getElementById("val-vel").textContent = `${state.vel.toFixed(2)}m/s`;

  const jointsKnown = ["live", "replay"].includes(harvesterSource()); // 관절 값은 ROS 실시간과 세션 재생에만 있다
  state.joints.forEach((v, idx) => {
    if (!jointsKnown) {
      document.getElementById(`j${idx + 1}`).textContent = "-";
      return;
    }
    const sign = v > 0 ? "+" : "";
    document.getElementById(`j${idx + 1}`).textContent = `${sign}${v.toFixed(1)}°`;
  });

  // KPI
  const count = (replay?.results ?? results.data)?.success ?? null;
  document.getElementById("kpi-harvest").textContent = count === null ? "-" : `${count}개`;
  document.getElementById("kpi-progress").textContent = `${Math.round((nearestPathIdx() / (S_PATH.length - 1)) * 100)}%`;

  // 상단 돔 LED
  const ledReady = document.getElementById("led-ready");
  const txtReady = document.getElementById("txt-ready");
  if (state.estop || state.exceptionCode !== 0) {
    ledReady.className = "dome-led led-red";
    txtReady.textContent = estopIgnored() ? "정지 안 됨" : state.estop ? "E-STOP" : `ERR ${state.exceptionCode}`;
  } else {
    const source = harvesterSource();
    const off = offState();
    ledReady.className = `dome-led ${{ replay: "led-amber", live: "led-green", db: "led-green", stale: off.led }[source]}`;
    txtReady.textContent = { replay: "세션 재생", live: "ROS2 READY", db: "DB 수신", stale: off.text }[source];
  }

  const ledOut = document.getElementById("led-outrigger");
  ledOut.className = `dome-led ${state.outriggerDown ? "led-amber" : "led-off"}`;

  // 우측 모니터 배지 & LCD 상태
  const pill = document.getElementById("exc-pill");
  const excTag = document.getElementById("exc-status");
  if (state.estop) {
    pill.className = "monitor-pill err";
    pill.textContent = "E-STOP";
    excTag.className = "exc-tag alert";
    excTag.textContent = estopIgnored()
      ? "정지 안 됨: 로봇이 계속 움직입니다. Isaac Sim에서 정지하세요"
      : "EMERGENCY STOP ACTIVE — PRESS RESUME";
  } else if (state.exceptionCode !== 0) {
    pill.className = "monitor-pill err";
    pill.textContent = `ERR ${state.exceptionCode}`;
    excTag.className = "exc-tag alert";
    excTag.textContent = `[${state.exceptionCode}] OBSTACLE / SENSOR TIMEOUT`;
  } else {
    pill.className = `monitor-pill ${state.rosConnected ? "" : "off"}`;
    pill.textContent = state.rosConnected ? "NORMAL" : harvesterSource() === "db" ? "DB 위치만 수신" : offState().text;
    excTag.className = "exc-tag";
    excTag.textContent = "TELEMETRY & JOINT ANGLES";
  }

  refreshMap();
  refreshResults();
}

async function sendCommand(action, payload = {}) {
  try {
    await fetch("/api/v1/hmi/command", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ action, ...payload }),
    });
  } catch (_) {
    // 서버가 꺼져 있어도 화면은 계속 동작한다
  }
}

function showPage(page) {
  document.querySelectorAll(".page-tab").forEach((b) => b.classList.toggle("active", b.dataset.page === page));
  for (const id of ["overview", "berry", "camera", "stats", "sessions"]) document.getElementById(`page-${id}`).hidden = id !== page;
  berryPage.setShown(page === "berry");
  cctv.setShown(page === "camera");
  stats.setShown(page === "stats");
  sessionPage.setShown(page === "sessions");
  sessions.setSuspended(!["overview", "berry"].includes(page)); // 재생은 1, 2번 페이지에서만 한다
}

function bindControls() {
  document.querySelectorAll(".page-tab").forEach((b) => b.addEventListener("click", () => showPage(b.dataset.page)));

  const viewBtns = document.querySelectorAll(".view-btn[data-view]");
  viewBtns.forEach((btn) => {
    btn.addEventListener("click", () => {
      viewBtns.forEach((b) => b.classList.toggle("active", b === btn));
      map3d?.setView(btn.dataset.view); // 같은 버튼을 다시 누르면 시점이 초기화된다
    });
  });

  // 3D 맵 <-> 수확 위치. 3D 맵으로 돌아오면 보던 시점으로 되돌린다
  const modeBtns = document.querySelectorAll("[data-map-mode]");
  modeBtns.forEach((btn) => {
    btn.addEventListener("click", () => {
      const showSpots = btn.dataset.mapMode === "spots";
      modeBtns.forEach((b) => b.classList.toggle("active", b === btn));
      document.getElementById("view-tabs").classList.toggle("off", showSpots);
      map3d?.setView(showSpots ? "spots" : document.querySelector(".view-btn[data-view].active").dataset.view);
      spots.setShown(showSpots);
    });
  });

  // 정지와 재개는 실제 로봇에 보내는 명령이라, 예전 세션을 보고 있었으면 먼저 현재 세션으로 돌아온다
  document.getElementById("btn-estop").addEventListener("click", () => {
    sendCommand("estop");
    sessions.goLive();
    state.estop = true;
    state.estopAt = performance.now();
    state.vel = 0.0;
    state.outriggerDown = true;
    refreshUI();
  });

  document.getElementById("btn-resume").addEventListener("click", () => {
    sessions.goLive();
    state.estop = false;
    state.exceptionCode = 0;
    state.outriggerDown = false;
    sendCommand("resume_patrol");
    refreshUI();
  });
}

function markLive() {
  state.everLive = true;
}

// 새 시뮬레이션 세션이 시작되면 이전 세션의 값을 모두 지우고 처음부터 보여준다
function startSession(id, previous) {
  sessions.setCurrent(id);
  fleet.reset();
  results.restart();
  if (!replay) {
    showSessionLabel(id);
    berryPage.setSession(id);
    spots.setSession(id);
  }
  if (!previous) return;

  activity = new HarvesterActivity();
  state.sessionAt = performance.now();
  state.estop = false;
  if (!state.rosConnected) Object.assign(replay ? beforeReplay : state, { ...ODOM_ORIGIN, yawDeg: 0, vel: 0, exceptionCode: 0 });
  refreshUI();
}

// DB 에서 지운 세션을 보고 있었으면 화면에서도 치운다. 최근 세션이었으면 positions 가 그다음 세션을 찾는다
function forgetSession(id) {
  if (sessions.replayId === id) sessions.goLive();
  if (positions.sessionId !== id) return;
  positions.sessionId = null;
  startSession(null, null);
}

function showSessionLabel(id) {
  const at = sessionTime(id);
  const label = document.getElementById("session-label");
  label.textContent = at ? `${at.date} ${at.time}에 시작한 세션` : "세션 없음";
  label.title = id ?? "";
}

// 예전 세션의 한 장면을 화면에 놓는다
function showReplayFrame(view, id) {
  if (!replay) {
    const { x, y, yawDeg, vel, outriggerDown, exceptionCode } = state;
    beforeReplay = { x, y, yawDeg, vel, outriggerDown, exceptionCode };
    state.exceptionCode = 0;
  }
  replay = view;
  if (view.harvester) {
    const { x, y, yaw, vel } = view.harvester;
    Object.assign(state, { x, y, yawDeg: (yaw * 180) / Math.PI, vel: Math.abs(vel), outriggerDown: Math.abs(vel) < 0.01 });
  }
  if (Array.isArray(view.joints) && view.joints.length === 6) {
    state.joints = view.joints;
  }
  showSessionLabel(id);
  berryPage.showReplay(id, view.berries);
  spots.setSession(id, true);
  refreshUI();
}

function endReplay() {
  replay = null;
  Object.assign(state, beforeReplay);
  activity = new HarvesterActivity();
  showSessionLabel(positions.sessionId);
  berryPage.setSession(positions.sessionId);
  spots.setSession(positions.sessionId);
  refreshUI();
  applyLoggedPosition();
}

// ROS 값이 오지 않을 때만 DB 위치를 쓴다
function applyLoggedPosition() {
  berryPage.unsupported = positions.unsupported;
  const r = positions.fresh("harvester");
  if (replay || state.rosConnected || !r) return;
  markLive();
  state.x = r.x + ODOM_ORIGIN.x;
  state.y = r.y + ODOM_ORIGIN.y;
  state.yawDeg = (r.yaw * 180) / Math.PI;
  state.vel = Math.abs(r.vel);
  state.outriggerDown = state.vel < 0.01;
  activity.update(performance.now(), { x: state.x, y: state.y, vel: state.vel, joints: null, picking: positions.picking });
  refreshUI();
}

function connectWebSocket() {
  const proto = location.protocol === "https:" ? "wss" : "ws";
  const ws = new WebSocket(`${proto}://${location.host}/api/v1/hmi/ws/telemetry`);
  ws.onmessage = (ev) => {
    const d = JSON.parse(ev.data);
    const before = [state.rosConnected, state.mongoOk];
    state.rosConnected = Boolean(d.ros_connected);
    state.mongoOk = Boolean(d.mongo_ok);
    sessions.setLive(state.rosConnected);
    if (d.loaders) fleet.applyLiveLoaders(d.loaders);
    cctv.setAvailable({
      harvest: Boolean(d.has_camera),
      overview: Boolean(d.has_overview),
      exchange: Boolean(d.has_ystation_top),
    });
    if (before[0] !== state.rosConnected || before[1] !== state.mongoOk) refreshUI();
    if (d.ros_connected && !replay) {
      markLive();
      state.x = d.x + ODOM_ORIGIN.x;
      state.y = d.y + ODOM_ORIGIN.y;
      state.yawDeg = d.yaw_deg ?? state.yawDeg;
      state.vel = d.vel ?? state.vel;
      state.outriggerDown = state.vel < 0.01;
      state.exceptionCode = d.exception_code ?? 0;
      if (Array.isArray(d.joints) && d.joints.length === 6) {
        state.joints = d.joints;
      }
      activity.update(performance.now(), state);
      refreshUI();
    }
  };
  ws.onclose = () => {
    state.rosConnected = false;
    state.mongoOk = false;
    sessions.setLive(false);
    fleet.applyLiveLoaders({});
    cctv.setAvailable({ harvest: false, overview: false, exchange: false });
    refreshUI();
    setTimeout(connectWebSocket, 2000);
  };
}

// 적재 로봇의 실제 위치와 끊김 표시는 수확 로봇 텔레메트리와 따로 갱신한다
setInterval(refreshMap, 250);
setInterval(refreshUI, 1000); // 로봇 값이 오지 않는 동안에도 위쪽 상태와 수확 개수를 맞춘다
results.onChange = refreshUI;

for (const [id, { color }] of Object.entries(ROBOTS)) {
  document.querySelector(`#fleet-${id} .fleet-dot`).style.background = `#${color.toString(16).padStart(6, "0")}`;
}
bindControls();
refreshUI();
connectWebSocket();
// 로봇 위치/상태는 웹소켓(ws/telemetry)으로 실시간 수신하므로 /api/v1/robots 폴링은 제거하고,
// positions는 최초 세션 ID 1회 조회용으로만 사용한다.
results.startPolling(() => state.mongoOk, positions);
positions.startPolling(() => state.mongoOk && !positions.sessionId);
fleet.startCratePolling(() => state.mongoOk, () => positions.sessionId);
