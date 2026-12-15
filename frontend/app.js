// 딸기농장 관제 HMI (1번 온실 주행 맵 & 좌상단 헤더 + 2번 실버 산업용 HMI 콘솔)

// 1번 이미지와 동일한 상->하 베드 1 ~ 4 시각 배치 + 실제 월드 좌표(y=+2.88..-2.88) 매핑
const BEDS = [
  { label: "베드 1", row: "Row_03", x1: -0.15, x2: 5.15, y1: 2.57, y2: 3.19 },
  { label: "베드 2", row: "Row_02", x1: -0.15, x2: 5.15, y1: 0.66, y2: 1.26 },
  { label: "베드 3", row: "Row_01", x1: -0.15, x2: 5.15, y1: -1.27, y2: -0.65 },
  { label: "베드 4", row: "Row_00", x1: -0.15, x2: 5.15, y1: -3.20, y2: -2.56 },
];

// 3개 통로 노란색 작업 Zone
const ZONES = [
  { x1: 0.0, x2: 5.0, y1: 1.42, y2: 2.42 },
  { x1: 0.0, x2: 5.0, y1: -0.50, y2: 0.50 },
  { x1: 0.0, x2: 5.0, y1: -2.42, y2: -1.42 },
];

// 웨이포인트 (원형 점)
const WAYPOINTS = [
  [-1.30, 1.92], [0.60, 1.92], [2.50, 1.92], [4.40, 1.92],
  [4.40, 0.00], [2.50, 0.00], [0.60, 0.00],
  [0.60, -1.92], [2.50, -1.92], [4.40, -1.92], [5.45, -1.92],
];

// 1번 스타일의 매끄러운 U턴 반원 곡선 S자 주행 경로
function buildSmoothSPath() {
  const arc = (cx, cy, r, a0, a1, steps = 24) => {
    const pts = [];
    for (let i = 0; i <= steps; i++) {
      const rad = ((a0 + ((a1 - a0) * i) / steps) * Math.PI) / 180;
      pts.push([cx + r * Math.cos(rad), cy + r * Math.sin(rad)]);
    }
    return pts;
  };
  const line = (x1, y1, x2, y2, steps = 22) => {
    const pts = [];
    for (let i = 0; i <= steps; i++) {
      pts.push([x1 + ((x2 - x1) * i) / steps, y1 + ((y2 - y1) * i) / steps]);
    }
    return pts;
  };

  return [
    ...line(-1.30, 1.92, 5.25, 1.92, 28),
    ...arc(5.25, 0.96, 0.96, 90, -90, 26),
    ...line(5.25, 0.00, -0.35, 0.00, 26),
    ...arc(-0.35, -0.96, 0.96, 90, 270, 26),
    ...line(-0.35, -1.92, 5.45, -1.92, 28),
  ];
}

const S_PATH = buildSmoothSPath();

const state = {
  rosConnected: false,
  demoMode: true,
  demoIdx: 68, // 초기 위치를 중앙 통로 부근(1번 시안과 동일)에 배치
  x: 2.45,
  y: 0.00,
  yawDeg: 180.0,
  vel: 0.25,
  outriggerDown: true,
  scanSide: "left", // left(+78) | home(0) | right(-78)
  joints: [78.0, -25.0, 95.0, 0.0, 50.0, 90.0],
  exceptionCode: 0,
  estop: false,
  harvestCount: 142,
  unripeCount: 28,
  liveMjpegActive: false,
  liveOverviewActive: false,
  viewMode: "iso", // iso | top | follow | 2d
};

function updateClock() {
  const el = document.getElementById("clock-time");
  el.textContent = new Date().toTimeString().slice(0, 8);
}
setInterval(updateClock, 1000);
updateClock();

// 월드 좌표 -> 캔버스 픽셀 변환
function worldToCanvas(wx, wy, W, H) {
  const xMin = -2.1, xMax = 6.6;
  const yMin = -3.65, yMax = 3.65;
  const px = ((wx - xMin) / (xMax - xMin)) * W;
  const py = H - ((wy - yMin) / (yMax - yMin)) * H;
  return [px, py];
}

// 1번 이미지 스타일의 딸기 잎 + 열매 클러스터 아이콘 그리기
function drawStrawberryPlant(ctx, cx, cy, isRipe) {
  // 세 장의 초록 잎
  ctx.fillStyle = "#4d9e66";
  [[-4, -2], [4, -2], [0, 3]].forEach(([dx, dy]) => {
    ctx.beginPath();
    ctx.arc(cx + dx, cy + dy, 3.6, 0, Math.PI * 2);
    ctx.fill();
  });
  // 줄기/잎맥 포인트
  ctx.fillStyle = "#2f7346";
  ctx.beginPath();
  ctx.arc(cx, cy, 1.5, 0, Math.PI * 2);
  ctx.fill();

  // 딸기 열매 (완숙 빨강 / 미숙 연두)
  ctx.fillStyle = isRipe ? "#e03e3e" : "#95c95c";
  ctx.beginPath();
  ctx.arc(cx + 3.5, cy + 3.2, 2.7, 0, Math.PI * 2);
  ctx.fill();
}

function drawRoundedRect(ctx, x, y, w, h, r) {
  ctx.beginPath();
  ctx.moveTo(x + r, y);
  ctx.lineTo(x + w - r, y);
  ctx.quadraticCurveTo(x + w, y, x + w, y + r);
  ctx.lineTo(x + w, y + h - r);
  ctx.quadraticCurveTo(x + w, y + h, x + w - r, y + h);
  ctx.lineTo(x + r, y + h);
  ctx.quadraticCurveTo(x, y + h, x, y + h - r);
  ctx.lineTo(x, y + r);
  ctx.quadraticCurveTo(x, y, x + r, y);
  ctx.closePath();
}

function drawGreenhouseMap() {
  const canvas = document.getElementById("greenhouse-map");
  const ctx = canvas.getContext("2d");
  const W = canvas.width, H = canvas.height;
  ctx.clearRect(0, 0, W, H);

  // 1. 1번 스타일 밝은 모눈 배경
  ctx.fillStyle = "#fafbf9";
  ctx.fillRect(0, 0, W, H);

  ctx.strokeStyle = "#eff2ed";
  ctx.lineWidth = 1;
  const gridStep = 36;
  for (let gx = 0; gx <= W; gx += gridStep) {
    ctx.beginPath(); ctx.moveTo(gx, 0); ctx.lineTo(gx, H); ctx.stroke();
  }
  for (let gy = 0; gy <= H; gy += gridStep) {
    ctx.beginPath(); ctx.moveTo(0, gy); ctx.lineTo(W, gy); ctx.stroke();
  }

  // 2. 노란색 작업 Zone 하이라이트 (1번 스타일 부드러운 앰버 밴드)
  ZONES.forEach((z) => {
    const [x1, yTop] = worldToCanvas(z.x1, z.y2, W, H);
    const [x2, yBot] = worldToCanvas(z.x2, z.y1, W, H);
    ctx.fillStyle = "rgba(250, 204, 21, 0.25)";
    drawRoundedRect(ctx, x1, yTop, x2 - x1, yBot - yTop, 6);
    ctx.fill();
  });

  // 3. 4개 고설 베드 (1번 스타일: 좌측 '베드 1~4' 라벨 + 연녹색 라운드 박스 + 내부 딸기 모종 일러스트)
  BEDS.forEach((b, bIdx) => {
    const [x1, yTop] = worldToCanvas(b.x1, b.y2, W, H);
    const [x2, yBot] = worldToCanvas(b.x2, b.y1, W, H);
    const bw = x2 - x1;
    const bh = yBot - yTop;

    // 좌측 베드 이름
    ctx.fillStyle = "#374151";
    ctx.font = "700 13px 'Pretendard', 'Noto Sans KR', sans-serif";
    ctx.textAlign = "right";
    ctx.fillText(b.label, x1 - 14, yTop + bh / 2 + 4);

    // 베드 외곽선 & 배경
    ctx.fillStyle = "#edf5ef";
    ctx.strokeStyle = "#8cb899";
    ctx.lineWidth = 1.6;
    drawRoundedRect(ctx, x1, yTop, bw, bh, 6);
    ctx.fill();
    ctx.stroke();

    // 베드 내부 2열 딸기 식물 아이콘
    const cols = 22;
    for (let c = 0; c < cols; c++) {
      const px = x1 + 16 + (c * (bw - 32)) / (cols - 1);
      // 바깥쪽 면(베드1 윗줄, 베드4 아랫줄)은 미수확/잎 위주, 통로 마주보는 면은 딸기 표시
      const ripeTop = ((c + bIdx) % 3 !== 0) && bIdx !== 0;
      const ripeBot = ((c + bIdx + 1) % 3 !== 0) && bIdx !== 3;
      drawStrawberryPlant(ctx, px, yTop + bh * 0.31, ripeTop);
      drawStrawberryPlant(ctx, px, yTop + bh * 0.70, ripeBot);
    }
  });

  // 4. 부드러운 검은색 S자 주행 경로선
  ctx.strokeStyle = "#263238";
  ctx.lineWidth = 2.6;
  ctx.lineCap = "round";
  ctx.lineJoin = "round";
  ctx.beginPath();
  S_PATH.forEach(([wx, wy], i) => {
    const [px, py] = worldToCanvas(wx, wy, W, H);
    if (i === 0) ctx.moveTo(px, py);
    else ctx.lineTo(px, py);
  });
  ctx.stroke();

  // 5. 원형 웨이포인트 점
  WAYPOINTS.forEach(([wx, wy]) => {
    const [px, py] = worldToCanvas(wx, wy, W, H);
    ctx.fillStyle = "#263238";
    ctx.beginPath();
    ctx.arc(px, py, 4.8, 0, Math.PI * 2);
    ctx.fill();
  });

  // 6. 1번 스타일 MiR250 상단 뷰 로봇 아이콘 + 스캔 레이더 콘 + 'MIR250' 라벨
  const [rx, ry] = worldToCanvas(state.x, state.y, W, H);
  ctx.save();
  ctx.translate(rx, ry);

  // 스캔 레이더 부채꼴 (진행 방향 + 팔 방향)
  if (state.scanSide !== "home") {
    const baseRad = (-state.yawDeg * Math.PI) / 180;
    const offsetRad = state.scanSide === "left" ? -Math.PI * 0.43 : Math.PI * 0.43;
    const coneAngle = baseRad + offsetRad;
    const grad = ctx.createRadialGradient(0, 0, 6, 0, 0, 48);
    grad.addColorStop(0, "rgba(56, 189, 248, 0.38)");
    grad.addColorStop(1, "rgba(56, 189, 248, 0.03)");
    ctx.fillStyle = grad;
    ctx.beginPath();
    ctx.moveTo(0, 0);
    ctx.arc(0, 0, 48, coneAngle - 0.45, coneAngle + 0.45);
    ctx.closePath();
    ctx.fill();
  }

  // 로봇 회전 적용
  ctx.save();
  ctx.rotate((-state.yawDeg * Math.PI) / 180);

  // 네 바퀴
  ctx.fillStyle = "#1f2937";
  [[-12, -13], [6, -13], [-12, 10], [6, 10]].forEach(([wx, wy]) => {
    ctx.fillRect(wx, wy, 7, 3);
  });

  // MiR250 차체 (흰색 라운드 바디 + 테두리)
  ctx.fillStyle = state.estop ? "#fee2e2" : "#ffffff";
  ctx.strokeStyle = state.estop ? "#dc2626" : "#475569";
  ctx.lineWidth = 2;
  drawRoundedRect(ctx, -17, -11, 34, 22, 6);
  ctx.fill();
  ctx.stroke();

  // 상단 M0609 베이스 & 전방 센서 바
  ctx.fillStyle = "#94a3b8";
  drawRoundedRect(ctx, -8, -6, 16, 12, 3);
  ctx.fill();
  ctx.fillStyle = state.estop ? "#dc2626" : "#0ea5e9";
  ctx.fillRect(12, -6, 3, 12);
  ctx.restore();

  // 로봇 하단 'MIR250' 캡슐 라벨
  ctx.fillStyle = "rgba(255, 255, 255, 0.94)";
  ctx.strokeStyle = "#cbd5e1";
  ctx.lineWidth = 1;
  drawRoundedRect(ctx, -25, 15, 50, 16, 4);
  ctx.fill();
  ctx.stroke();
  ctx.fillStyle = "#1e293b";
  ctx.font = "800 9.5px 'JetBrains Mono', monospace";
  ctx.textAlign = "center";
  ctx.fillText("MIR250", 0, 26.5);

  ctx.restore();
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
  document.getElementById("kpi-harvest").textContent = `${state.harvestCount}개`;
  if (!state.rosConnected) {
    const pct = Math.min(100, Math.round((state.demoIdx / (S_PATH.length - 1)) * 100));
    document.getElementById("kpi-progress").textContent = `${pct}%`;
  }

  // 상단 돔 LED
  const ledReady = document.getElementById("led-ready");
  const txtReady = document.getElementById("txt-ready");
  if (state.estop || state.exceptionCode !== 0) {
    ledReady.className = "dome-led led-red";
    txtReady.textContent = state.estop ? "E-STOP" : `ERR ${state.exceptionCode}`;
  } else {
    ledReady.className = "dome-led led-green";
    txtReady.textContent = state.rosConnected ? "ROS2 READY" : "READY";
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
    excTag.textContent = "EMERGENCY STOP ACTIVE — PRESS RESUME";
  } else if (state.exceptionCode !== 0) {
    pill.className = "monitor-pill err";
    pill.textContent = `ERR ${state.exceptionCode}`;
    excTag.className = "exc-tag alert";
    excTag.textContent = `[${state.exceptionCode}] OBSTACLE / SENSOR TIMEOUT`;
  } else {
    pill.className = "monitor-pill";
    pill.textContent = "NORMAL";
    excTag.className = "exc-tag";
    excTag.textContent = "TELEMETRY & JOINT ANGLES";
  }

  // 물리 버튼 눌림 상태 동기화
  document.getElementById("btn-out-down").classList.toggle("active-metal", state.outriggerDown);
  document.getElementById("btn-out-up").classList.toggle("active-metal", !state.outriggerDown);

  document.getElementById("btn-arm-left").classList.toggle("active-metal", state.scanSide === "left");
  document.getElementById("btn-arm-home").classList.toggle("active-metal", state.scanSide === "home");
  document.getElementById("btn-arm-right").classList.toggle("active-metal", state.scanSide === "right");

  drawGreenhouseMap();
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

function bindControls() {
  document.querySelectorAll(".view-btn").forEach((btn) => {
    btn.addEventListener("click", () => {
      document.querySelectorAll(".view-btn").forEach((b) => b.classList.remove("active"));
      btn.classList.add("active");
      const v = btn.dataset.view;
      state.viewMode = v;
      const wrap3d = document.getElementById("isaac-3d-wrap");
      const map2d = document.getElementById("greenhouse-map");
      if (v === "2d") {
        wrap3d.style.display = "none";
        map2d.style.display = "block";
      } else {
        wrap3d.style.display = "flex";
        map2d.style.display = "none";
        sendCommand("set_view", { view: v });
      }
      refreshUI();
    });
  });

  const demoBtn = document.getElementById("btn-demo-toggle");
  demoBtn.addEventListener("click", () => {
    state.demoMode = !state.demoMode;
    demoBtn.textContent = state.demoMode ? "DEMO ON" : "DEMO OFF";
    demoBtn.classList.toggle("active", state.demoMode);
  });

  document.getElementById("btn-estop").addEventListener("click", () => {
    state.estop = true;
    state.vel = 0.0;
    state.outriggerDown = true;
    sendCommand("estop");
    refreshUI();
  });

  document.getElementById("btn-resume").addEventListener("click", () => {
    state.estop = false;
    state.exceptionCode = 0;
    state.outriggerDown = false;
    if (!state.rosConnected) {
      let bestIdx = 0;
      let bestDist = Infinity;
      S_PATH.forEach(([px, py], i) => {
        const d = Math.hypot(px - state.x, py - state.y);
        if (d < bestDist) {
          bestDist = d;
          bestIdx = i;
        }
      });
      state.demoIdx = bestIdx;
      state.demoMode = true;
      demoBtn.textContent = "DEMO ON";
      demoBtn.classList.add("active");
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
    state.harvestCount += 1;
    sendCommand("gripper_cut");
    refreshUI();
  });

  let jogTimer = null;
  const startJog = (btn) => {
    const vx = parseFloat(btn.dataset.vx) * 0.25;
    const wz = parseFloat(btn.dataset.wz) * 0.8;
    state.demoMode = false;
    demoBtn.textContent = "DEMO OFF";
    demoBtn.classList.remove("active");

    const step = () => {
      if (vx === 0 && wz === 0) {
        state.vel = 0.0;
      } else {
        state.estop = false;
        state.outriggerDown = false;
        state.vel = Math.abs(vx);
        if (!state.rosConnected) {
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

  // 키보드 조그 조작 (W/A/S/D, 방향키, Space)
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
    state.rosConnected = Boolean(d.ros_connected);
    if (d.ros_connected) {
      state.x = d.x ?? state.x;
      state.y = d.y ?? state.y;
      state.yawDeg = d.yaw_deg ?? state.yawDeg;
      state.vel = d.vel ?? state.vel;
      state.outriggerDown = state.vel < 0.01;
      state.exceptionCode = d.exception_code ?? 0;
      if (Array.isArray(d.joints) && d.joints.length === 6) {
        state.joints = d.joints;
        state.scanSide = d.joints[0] > 25 ? "left" : d.joints[0] < -25 ? "right" : "home";
      }
      if (d.has_camera && !state.liveMjpegActive) {
        document.getElementById("camera-stream").src = "/api/v1/hmi/camera.mjpeg";
        document.getElementById("cam-mode").textContent = "ROS2 LIVE";
        state.liveMjpegActive = true;
      }
      if (d.has_overview && !state.liveOverviewActive) {
        const ovImg = document.getElementById("isaac-3d-stream");
        ovImg.src = "/api/v1/hmi/overview.mjpeg";
        ovImg.style.display = "block";
        document.getElementById("isaac-3d-placeholder").style.display = "none";
        state.liveOverviewActive = true;
      }
      refreshUI();
    }
  };
  ws.onclose = () => setTimeout(connectWebSocket, 2000);
}

// 데모 주행 루프 (DEMO ON 상태일 때 S자 궤적 주행)
setInterval(() => {
  if (state.rosConnected || !state.demoMode || state.estop || state.exceptionCode !== 0) return;
  const nxt = (state.demoIdx + 1) % S_PATH.length;
  const [x1, y1] = S_PATH[state.demoIdx];
  const [x2, y2] = S_PATH[nxt];
  state.x = x2;
  state.y = y2;
  state.yawDeg = (Math.atan2(y2 - y1, x2 - x1) * 180) / Math.PI;
  state.vel = x2 >= 0.0 && x2 <= 5.0 ? 0.25 : 0.50;
  state.outriggerDown = false;
  state.demoIdx = nxt;
  refreshUI();
}, 260);

bindControls();
refreshUI();
if (location.protocol.startsWith("http")) connectWebSocket();
