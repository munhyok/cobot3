// 딸기농장 관제 HMI (3D 온실 맵 + 실버 산업용 HMI 콘솔)

import { Cctv } from "./cctv.js";
import { Donut } from "./donut.js";
import { ODOM_ORIGIN, S_PATH } from "./farm_layout.js";
import { HarvestResults, summarize } from "./harvest_results.js";
import { HarvestStats } from "./harvest_stats.js";
import { ACTIVITY, HarvesterActivity } from "./harvester_activity.js";
import { LoaderFleet, pathLengthAt } from "./loader_fleet.js";
import { FarmMap3D, ROBOTS } from "./map3d.js";

const DEMO_TICK_MS = 260;
const ESTOP_GRACE_MS = 1500;
const JOG_ENABLED = false;

const state = {
  rosConnected: false,
  demoMode: true,
  everLive: false, // 실제 로봇과 한 번이라도 연결됐는지. 끊겨도 데모로 바꾸지 않으려고 둔다
  mongoOk: false,
  demoIdx: 0,
  x: S_PATH[0][0],
  y: S_PATH[0][1],
  yawDeg: 0.0,
  vel: 0.25,
  outriggerDown: true,
  scanSide: "left", // left(+78) | home(0) | right(-78)
  joints: [78.0, -25.0, 95.0, 0.0, 50.0, 90.0],
  exceptionCode: 0,
  estop: false,
  estopAt: 0,
  demoHarvestCount: 142,
};

function updateClock() {
  const el = document.getElementById("clock-time");
  el.textContent = new Date().toTimeString().slice(0, 8);
}
setInterval(updateClock, 1000);
updateClock();

const fleet = new LoaderFleet();
const stats = new HarvestStats();
const activity = new HarvesterActivity();
const results = new HarvestResults();
const donut = new Donut(document.getElementById("harvest-result"));
const cctv = new Cctv((view) => sendCommand("set_view", { view }));
let map3d = null;
try {
  map3d = new FarmMap3D(document.getElementById("map-3d"));
} catch (err) {
  console.error("3D 맵을 만들지 못했습니다:", err);
  document.getElementById("map-3d-error").hidden = false;
}
map3d?.ready.catch((err) => {
  console.error("3D 모양을 불러오지 못했습니다:", err);
  const el = document.getElementById("map-3d-error");
  el.textContent = "3D 모양 파일을 불러오지 못했습니다. 로봇 위치는 색 판으로 표시됩니다.";
  el.hidden = false;
});

// live(실제) | stale(연결됐다가 끊김, 마지막 위치) | demo(가짜 주행)
function harvesterSource() {
  if (state.rosConnected) return "live";
  return state.everLive ? "stale" : "demo";
}

// E-STOP 은 정지 속도를 한 번 보낼 뿐이라, v3 의 자율 주행이 속도를 다시 보내면 로봇이 계속 움직일 수 있다
function estopIgnored() {
  return state.estop && state.rosConnected && state.vel > 0.02 && performance.now() - state.estopAt > ESTOP_GRACE_MS;
}

function nearestPathIdx() {
  const dist = S_PATH.map(([px, py]) => Math.hypot(px - state.x, py - state.y));
  return dist.indexOf(Math.min(...dist));
}

function harvesterStatus(source) {
  if (source === "stale") return { text: "연결 끊김", kind: "alert" };
  if (estopIgnored()) return { text: "정지 안 됨!", kind: "alert" };
  if (state.estop) return { text: "긴급 정지", kind: "alert" };
  if (source === "demo") return state.demoMode && state.vel > 0.01 ? ACTIVITY.moving : ACTIVITY.stopped;
  return activity.current;
}

const RESULT_NOTES = {
  loading: "불러오는 중입니다",
  db_off: "DB에 연결되어 있지 않습니다",
  unsupported: "이 백엔드에는 수확 시도 수를 읽는 API가 없습니다. 팀 서버와 같은 최신 백엔드가 필요합니다",
  error: "수확 기록을 읽지 못했습니다. 다시 시도합니다",
};

function demoResults() {
  const grades = Array.from({ length: state.demoHarvestCount }, (_, i) => [90, 80, 80, 90, 70][i % 5]);
  return summarize(grades.length + 28, grades.length, grades);
}

function resultNote({ attempts, picking }) {
  if (picking > 0) return `지금 ${picking}개 수확 중 (결과가 나오면 더해집니다)`;
  return attempts === 0 ? "오늘 수확 기록이 아직 없습니다" : "";
}

function refreshResults() {
  const demo = harvesterSource() === "demo";
  document.getElementById("result-demo").hidden = !demo;
  if (demo) donut.render(demoResults(), "");
  else if (results.status === "ok") donut.render(results.data, resultNote(results.data));
  else donut.render(null, RESULT_NOTES[results.status]);
}

const SOURCE_TEXT = { live: "LIVE", est: "추정", report: "보고", demo: "DEMO", stale: "끊김", none: "-" };

function refreshMap() {
  const source = harvesterSource();
  const status = harvesterStatus(source);
  const harvester = {
    pose: { x: state.x, y: state.y, yaw: (state.yawDeg * Math.PI) / 180 },
    source,
    status,
    label: status.text,
  };
  const robots = {
    harvester,
    front: fleet.view("front", harvester, state.mongoOk),
    back: fleet.view("back", harvester, state.mongoOk),
  };
  map3d?.update(robots);
  for (const [id, r] of Object.entries(robots)) {
    const row = document.getElementById(`fleet-${id}`);
    row.querySelector(".fleet-state").textContent = r.label;
    const tag = row.querySelector(".fleet-source");
    tag.textContent = SOURCE_TEXT[r.source];
    tag.className = `fleet-source ${r.source}`;
  }
  document.getElementById("demo-banner").hidden = source !== "demo";
}

function refreshUI() {
  // LCD 텔레메트리
  document.getElementById("val-x").textContent = `${state.x.toFixed(2)}m`;
  document.getElementById("val-y").textContent = `${state.y.toFixed(2)}m`;
  document.getElementById("val-yaw").textContent = `${Math.round(state.yawDeg)}°`;
  document.getElementById("val-vel").textContent = `${state.vel.toFixed(2)}m/s`;

  state.joints.forEach((v, idx) => {
    const sign = v > 0 ? "+" : "";
    document.getElementById(`j${idx + 1}`).textContent = `${sign}${v.toFixed(1)}°`;
  });

  // KPI
  const count = harvesterSource() === "demo" ? state.demoHarvestCount : stats.count;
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
    ledReady.className = `dome-led ${{ live: "led-green", demo: "led-off", stale: "led-red" }[source]}`;
    txtReady.textContent = { live: "ROS2 READY", demo: "DEMO", stale: "연결 끊김" }[source];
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
    pill.textContent = state.rosConnected ? "NORMAL" : "로봇 미연결";
    excTag.className = "exc-tag";
    excTag.textContent = "TELEMETRY & JOINT ANGLES";
  }

  // 물리 버튼 눌림 상태 동기화
  document.getElementById("btn-out-down").classList.toggle("active-metal", state.outriggerDown);
  document.getElementById("btn-out-up").classList.toggle("active-metal", !state.outriggerDown);

  document.getElementById("btn-arm-left").classList.toggle("active-metal", state.scanSide === "left");
  document.getElementById("btn-arm-home").classList.toggle("active-metal", state.scanSide === "home");
  document.getElementById("btn-arm-right").classList.toggle("active-metal", state.scanSide === "right");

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
    // 오프라인/데모 상태에서도 UI 동작 유지
  }
}

function setDemoMode(on) {
  state.demoMode = on;
  const btn = document.getElementById("btn-demo-toggle");
  btn.textContent = on ? "DEMO ON" : "DEMO OFF";
  btn.classList.toggle("active", on);
}

function showPage(page) {
  document.querySelectorAll(".page-tab").forEach((b) => b.classList.toggle("active", b.dataset.page === page));
  for (const id of ["overview", "console"]) document.getElementById(`page-${id}`).hidden = id !== page;
  cctv.setShown(page === "console");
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

  const demoBtn = document.getElementById("btn-demo-toggle");
  demoBtn.addEventListener("click", () => {
    setDemoMode(!state.demoMode);
    if (state.demoMode) state.everLive = false; // 사용자가 직접 켰을 때만 끊긴 뒤에도 데모로 바꾼다
    refreshUI();
  });

  document.getElementById("btn-estop").addEventListener("click", () => {
    state.estop = true;
    state.estopAt = performance.now();
    state.vel = 0.0;
    state.outriggerDown = true;
    sendCommand("estop");
    refreshUI();
  });

  document.getElementById("btn-resume").addEventListener("click", () => {
    state.estop = false;
    state.exceptionCode = 0;
    state.outriggerDown = false;
    if (harvesterSource() === "demo") {
      state.demoIdx = nearestPathIdx();
      setDemoMode(true);
    }
    sendCommand("resume_patrol");
    refreshUI();
  });

  document.getElementById("btn-out-up").addEventListener("click", () => {
    state.outriggerDown = false;
    sendCommand("outrigger_up");
    refreshUI();
  });

  document.getElementById("btn-out-down").addEventListener("click", () => {
    state.outriggerDown = true;
    state.vel = 0.0;
    sendCommand("outrigger_down");
    refreshUI();
  });

  document.getElementById("btn-arm-left").addEventListener("click", () => {
    state.scanSide = "left";
    state.joints = [78.0, -25.0, 95.0, 0.0, 50.0, 90.0];
    sendCommand("arm_left");
    refreshUI();
  });

  document.getElementById("btn-arm-home").addEventListener("click", () => {
    state.scanSide = "home";
    state.joints = [0.0, 0.0, 90.0, 0.0, 90.0, 0.0];
    sendCommand("arm_home");
    refreshUI();
  });

  document.getElementById("btn-arm-right").addEventListener("click", () => {
    state.scanSide = "right";
    state.joints = [-78.0, -25.0, 95.0, 0.0, 50.0, 90.0];
    sendCommand("arm_right");
    refreshUI();
  });

  document.getElementById("btn-grip-open").addEventListener("click", () => {
    sendCommand("gripper_open");
  });

  document.getElementById("btn-grip-cut").addEventListener("click", () => {
    state.demoHarvestCount += 1;
    sendCommand("gripper_cut");
    refreshUI();
  });
}

// 수동 주행(조그). JOG_ENABLED 가 꺼져 있으면 버튼도 키보드(W/A/S/D, 방향키, Space)도 동작하지 않는다
function bindJog() {
  document.getElementById("jog-group").hidden = false;
  let jogTimer = null;
  const startJog = (btn) => {
    const vx = parseFloat(btn.dataset.vx) * 0.25;
    const wz = parseFloat(btn.dataset.wz) * 0.8;
    setDemoMode(false);

    const step = () => {
      if (vx === 0 && wz === 0) {
        state.vel = 0.0;
      } else {
        state.estop = false;
        state.outriggerDown = false;
        state.vel = Math.abs(vx);
        if (harvesterSource() === "demo") {
          const rad = (state.yawDeg * Math.PI) / 180;
          state.x = Math.max(-1.9, Math.min(6.2, state.x + vx * 0.35 * Math.cos(rad)));
          state.y = Math.max(-3.3, Math.min(3.3, state.y + vx * 0.35 * Math.sin(rad)));
          state.yawDeg = ((state.yawDeg + wz * 6.0 + 540) % 360) - 180;
        }
      }
      sendCommand("cmd_vel", { linear_x: vx, angular_z: wz });
      refreshUI();
    };
    step();
    if (vx !== 0 || wz !== 0) {
      clearInterval(jogTimer);
      jogTimer = setInterval(step, 120);
    }
  };
  const stopJog = (btn) => {
    if (jogTimer) {
      clearInterval(jogTimer);
      jogTimer = null;
      if (parseFloat(btn.dataset.vx) !== 0 || parseFloat(btn.dataset.wz) !== 0) {
        state.vel = 0.0;
        sendCommand("cmd_vel", { linear_x: 0.0, angular_z: 0.0 });
        refreshUI();
      }
    }
  };

  document.querySelectorAll(".jog-btn").forEach((btn) => {
    btn.addEventListener("pointerdown", () => startJog(btn));
    btn.addEventListener("pointerup", () => stopJog(btn));
    btn.addEventListener("pointerleave", () => stopJog(btn));
    btn.addEventListener("pointercancel", () => stopJog(btn));
  });

  const keyToBtnId = {
    KeyW: "jog-fwd",
    ArrowUp: "jog-fwd",
    KeyS: "jog-back",
    ArrowDown: "jog-back",
    KeyA: "jog-left",
    ArrowLeft: "jog-left",
    KeyD: "jog-right",
    ArrowRight: "jog-right",
    Space: "jog-stop",
  };
  let activeKeyCode = null;

  window.addEventListener("keydown", (ev) => {
    if (ev.target && ["INPUT", "TEXTAREA", "SELECT"].includes(ev.target.tagName)) return;
    const btnId = keyToBtnId[ev.code];
    if (!btnId) return;
    ev.preventDefault();
    if (ev.repeat || activeKeyCode === ev.code) return;
    const btn = document.getElementById(btnId);
    if (!btn) return;
    activeKeyCode = ev.code;
    btn.classList.add("active-metal");
    startJog(btn);
  });

  window.addEventListener("keyup", (ev) => {
    const btnId = keyToBtnId[ev.code];
    if (!btnId) return;
    const btn = document.getElementById(btnId);
    if (btn) btn.classList.remove("active-metal");
    if (activeKeyCode === ev.code) {
      activeKeyCode = null;
      if (btn) stopJog(btn);
    }
  });
}

function connectWebSocket() {
  const proto = location.protocol === "https:" ? "wss" : "ws";
  const ws = new WebSocket(`${proto}://${location.host}/api/v1/hmi/ws/telemetry`);
  ws.onmessage = (ev) => {
    const d = JSON.parse(ev.data);
    const wasConnected = state.rosConnected;
    state.rosConnected = Boolean(d.ros_connected);
    state.mongoOk = Boolean(d.mongo_ok);
    cctv.setAvailable({ harvest: Boolean(d.has_camera), overview: Boolean(d.has_overview) });
    if (wasConnected && !state.rosConnected) refreshUI();
    if (d.ros_connected) {
      if (!state.everLive) {
        state.everLive = true;
        setDemoMode(false);
      }
      state.x = d.x + ODOM_ORIGIN.x;
      state.y = d.y + ODOM_ORIGIN.y;
      state.yawDeg = d.yaw_deg ?? state.yawDeg;
      state.vel = d.vel ?? state.vel;
      state.outriggerDown = state.vel < 0.01;
      state.exceptionCode = d.exception_code ?? 0;
      if (Array.isArray(d.joints) && d.joints.length === 6) {
        state.joints = d.joints;
        state.scanSide = d.joints[0] > 25 ? "left" : d.joints[0] < -25 ? "right" : "home";
      }
      activity.update(performance.now(), state);
      refreshUI();
    }
  };
  ws.onclose = () => {
    state.rosConnected = false;
    state.mongoOk = false;
    cctv.setAvailable({ harvest: false, overview: false });
    refreshUI();
    setTimeout(connectWebSocket, 2000);
  };
}

// 데모 주행 루프 (DEMO ON 상태일 때 S자 궤적 주행)
setInterval(() => {
  if (harvesterSource() !== "demo" || !state.demoMode || state.estop || state.exceptionCode !== 0) return;
  const nxt = (state.demoIdx + 1) % S_PATH.length;
  const [x1, y1] = S_PATH[state.demoIdx];
  const [x2, y2] = S_PATH[nxt];
  state.x = x2;
  state.y = y2;
  state.yawDeg = (Math.atan2(y2 - y1, x2 - x1) * 180) / Math.PI;
  state.vel = x2 >= 0.0 && x2 <= 5.0 ? 0.25 : 0.50;
  state.outriggerDown = false;
  state.demoIdx = nxt;
  fleet.tickDemo(pathLengthAt(nxt), DEMO_TICK_MS / 1000);
  refreshUI();
}, DEMO_TICK_MS);

// 적재 로봇의 실제 위치와 끊김 표시는 수확 로봇 텔레메트리와 따로 갱신한다
setInterval(refreshMap, 250);
results.onChange = refreshResults;

for (const [id, { color }] of Object.entries(ROBOTS)) {
  document.querySelector(`#fleet-${id} .fleet-dot`).style.background = `#${color.toString(16).padStart(6, "0")}`;
}
bindControls();
if (JOG_ENABLED) bindJog();
refreshUI();
connectWebSocket();
fleet.startPolling(() => state.mongoOk);
stats.startPolling(() => state.mongoOk);
results.startPolling(() => state.mongoOk);
