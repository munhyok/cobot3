// 적재 로봇 2대의 위치. integration_v3 의 db_logger 가 백엔드에 남긴 값을 GET /api/v1/robots 로 읽기만 한다.
//
// v3 는 상태가 바뀔 때만 위치를 보낸다: robot_id, state, formation_position("FRONT" | "REAR" | null), pose {x, y, yaw[rad]} (map 좌표),
//   state_version(보낸 시각, epoch ms). 앞·뒤 자리는 상자를 교환할 때마다 바뀔 수 있어 로봇은 robot_id 로 구분한다.
// 그래서 위치는 1초마다 기록되는 nav_logs(robot_positions.js)를 먼저 쓴다. 그 값이 없으면 편대를 유지하는 동안에는
// 수확 로봇 위치에서 계산하고(추정), 그 밖에는 마지막으로 보고한 위치를 보여준다.

import { FORMATION_DIST, STATION, S_PATH } from "./farm_layout.js";

const POLL_MS = 500;
const RETRY_MS = 5000;
const LIVE_MS = 3000; // 보고 간격이 이보다 짧으면 실시간 위치로 본다
const OLD_RECORD_MS = 60 * 60 * 1000; // 화면을 연 뒤 바뀐 적이 없고 이보다 오래됐으면 지난 실행의 기록으로 본다

const IDS = { loader_front: "front", loader_back: "back" };
const SLOTS = {
  FRONT: { label: "앞", sign: 1 },
  REAR: { label: "뒤", sign: -1 },
};
const STATE_LABELS = {
  READY: "대기", FOLLOW: "대형 유지", LOADING: "적재 중", FULL: "만재", GO_STATION: "스테이션 이동",
  WAIT_STATION: "스테이션 대기", DOCK: "도킹 중", TRANSFER: "교환 중", UNDOCK: "도킹 해제",
  RETURN: "복귀 중", ERROR: "오류",
};
// nav_logs 의 nav_state_code -> 위 상태. LOADER_FORMATION 은 대기·적재 중·만재를 구분하지 않아 보고된 상태를 쓴다
const NAV_STATES = {
  LOADER_FORMATION: "FOLLOW", LOADER_TO_STATION: "GO_STATION", LOADER_WAIT_STATION: "WAIT_STATION",
  LOADER_DOCKING: "DOCK", LOADER_EXCHANGING: "TRANSFER", LOADER_RETURNING: "RETURN",
};
const IN_FORMATION = ["READY", "FOLLOW", "LOADING", "FULL"];
const FULL_STATES = ["FULL", "GO_STATION", "WAIT_STATION", "DOCK", "TRANSFER"]; // 가득 찬 상자를 싣고 있는 상태

// 로봇 위에 띄울 상태. 편대를 따라가는 동안에는 띄우지 않는다.
const STATUS_KINDS = { DOCK: "exchange", TRANSFER: "exchange", FULL: "waiting", WAIT_STATION: "waiting", ERROR: "alert" };
const statusOf = (state) =>
  state === "FOLLOW" || state === "READY" ? null : { text: STATE_LABELS[state] ?? state, kind: STATUS_KINDS[state] ?? "moving" };

const describe = (slot, state) => [SLOTS[slot]?.label, STATE_LABELS[state] ?? state].filter(Boolean).join(" · ");

export function formatAge(ms) {
  const sec = Math.floor(ms / 1000);
  if (sec < 60) return `${sec}초 전`;
  if (sec < 3600) return `${Math.floor(sec / 60)}분 전`;
  if (sec < 86400) return `${Math.floor(sec / 3600)}시간 전`;
  return `${Math.floor(sec / 86400)}일 전`;
}

// run_full_cycle_sim.py 의 편대 위치와 같은 계산
function formationPose(harvester, slot) {
  const d = SLOTS[slot].sign * FORMATION_DIST;
  return { x: harvester.x + d * Math.cos(harvester.yaw), y: harvester.y + d * Math.sin(harvester.yaw), yaw: harvester.yaw };
}

// ---- 데모: 경로를 길이 s [m] 로 따라간다 (양 끝 밖은 직선으로 늘림) ----
const PATH_S = S_PATH.reduce((acc, p, i) => {
  acc.push(i === 0 ? 0 : acc[i - 1] + Math.hypot(p[0] - S_PATH[i - 1][0], p[1] - S_PATH[i - 1][1]));
  return acc;
}, []);

export const pathLengthAt = (idx) => PATH_S[idx];

function pathPose(s) {
  let i = PATH_S.findIndex((v) => v > s);
  if (i === -1) i = PATH_S.length - 1;
  i = Math.max(1, i);
  while (i > 1 && PATH_S[i] === PATH_S[i - 1]) i -= 1; // 이어 붙인 점은 길이가 0
  const [ax, ay] = S_PATH[i - 1];
  const [bx, by] = S_PATH[i];
  const t = (s - PATH_S[i - 1]) / (PATH_S[i] - PATH_S[i - 1]);
  return { x: ax + (bx - ax) * t, y: ay + (by - ay) * t, yaw: Math.atan2(by - ay, bx - ax) };
}

// v3 loader_route_planner.py 가 만드는 뒤쪽 로봇의 왕복 경로
const { dock: DOCK, wait: WAIT } = STATION;
const TO_STATION = [[-2.2, 1.92], [-2.2, WAIT.y], [WAIT.x, WAIT.y], [WAIT.x, 2.95], [DOCK.x, 2.45], [DOCK.x, DOCK.y]];
const TO_FORMATION = [[DOCK.x, 2.25], [WAIT.x, 2.95], [-1.3, 2.95], S_PATH[0]];
const TRIP_START_S = 2.2;
const TRIP_SPEED = 1.8;
const EXCHANGE_SEC = 2.5;

class DemoBackLoader {
  constructor() {
    this.prevS = Infinity;
    this.reset();
  }

  reset() {
    this.mode = "FOLLOW";
    this.full = true;
  }

  tick(harvesterS, dt) {
    if (harvesterS < this.prevS) this.reset();
    const slot = harvesterS - FORMATION_DIST;
    if (this.mode === "FOLLOW" && this.full && this.prevS < TRIP_START_S && harvesterS >= TRIP_START_S) {
      this.mode = "GO_STATION";
      this.route = [...TO_STATION];
    }
    this.prevS = harvesterS;

    if (this.mode === "FOLLOW") {
      this.pose = pathPose(slot);
    } else if (this.mode === "TRANSFER") {
      this.wait -= dt;
      if (this.wait <= 0) {
        this.full = false;
        this.mode = "RETURN";
        this.route = [...TO_FORMATION];
      }
    } else if (this.route.length > 0) {
      this.drive(TRIP_SPEED * dt);
      if (this.route.length === 0) {
        if (this.mode === "GO_STATION") {
          this.mode = "TRANSFER";
          this.wait = EXCHANGE_SEC;
        } else {
          this.s = 0;
        }
      }
    } else {
      this.s += TRIP_SPEED * dt;
      if (this.s >= slot) this.mode = "FOLLOW";
      this.pose = pathPose(Math.min(this.s, slot));
    }
  }

  drive(dist) {
    while (dist > 0 && this.route.length > 0) {
      const [tx, ty] = this.route[0];
      const dx = tx - this.pose.x;
      const dy = ty - this.pose.y;
      const d = Math.hypot(dx, dy);
      const undocking = this.mode === "RETURN" && this.route.length === TO_FORMATION.length; // 도킹 자리에서는 후진으로 나온다
      const yaw = undocking || d < 1e-6 ? this.pose.yaw : Math.atan2(dy, dx);
      const step = Math.min(d, dist);
      const k = d < 1e-6 ? 0 : step / d;
      this.pose = { x: this.pose.x + dx * k, y: this.pose.y + dy * k, yaw };
      dist -= step;
      if (step >= d) this.route.shift();
    }
  }
}

// ---- 보고 값 + 데모를 합쳐 화면에 줄 값을 만든다 ----
export class LoaderFleet {
  constructor() {
    this.records = {};
    this.liveLoaders = {};
    this.clockOffset = 0; // 서버 시각 - 브라우저 시각 [ms]
    this.demoFrontS = 0;
    this.demoBack = new DemoBackLoader();
    this.tickDemo(0, 0);
  }

  // mongoOk: 텔레메트리의 mongo_ok 를 돌려주는 함수. DB 가 꺼져 있으면 조회하지 않는다.
  // session: 현재 세션 이름을 돌려주는 함수
  startPolling(mongoOk, session) {
    const poll = async () => {
      let delay = POLL_MS;
      if (mongoOk()) {
        try {
          const res = await fetch("/api/v1/robots", { signal: AbortSignal.timeout(2000) });
          if (!res.ok) throw new Error(`HTTP ${res.status}`);
          const serverNow = Date.parse(res.headers.get("date"));
          if (Number.isFinite(serverNow)) this.clockOffset = serverNow - Date.now();
          this.applyRobots((await res.json()).data ?? [], session());
        } catch (_) {
          delay = RETRY_MS;
        }
      }
      setTimeout(poll, delay);
    };
    poll();
  }

  reset() {
    this.records = {};
  }

  applyLiveLoaders(loaders) {
    const now = performance.now();
    for (const id of ["front", "back"]) {
      const item = loaders?.[id];
      if (!item || ![item.x, item.y, item.yaw].every(Number.isFinite)) {
        delete this.liveLoaders[id];
        continue;
      }
      this.liveLoaders[id] = {
        pose: { x: item.x, y: item.y, yaw: item.yaw },
        state: item.state ?? "FOLLOW",
        slot: SLOTS[item.slot] ? item.slot : null,
        rxAt: now,
      };
    }
  }

  applyRobots(docs, session = null) {
    for (const doc of docs) {
      if (session && doc.session_id !== session) continue; // 지난 세션이 남긴 보고
      const id = IDS[doc.robot_id];
      const { x, y, yaw } = doc.pose ?? {};
      if (!id || ![x, y, yaw].every(Number.isFinite)) continue;
      const prev = this.records[id];
      if (prev?.version === doc.state_version) continue;
      this.records[id] = {
        version: doc.state_version,
        interval: prev ? doc.state_version - prev.version : Infinity,
        pose: { x, y, yaw },
        state: doc.state,
        slot: SLOTS[doc.formation_position] ? doc.formation_position : null,
      };
    }
  }

  tickDemo(harvesterS, dt) {
    this.demoFrontS = harvesterS + FORMATION_DIST;
    this.demoBack.tick(harvesterS, dt);
  }

  // harvester: { pose, source }
  // logged: 지금도 갱신되는 nav_logs 위치 | null
  // source: live(실시간) | db(1초마다 기록되는 위치) | est(편대 추정) | report(마지막 보고 위치) | demo | stale(끊김) | none(보고 없음)
  view(id, harvester, dbOk, logged = null) {
    if (harvester.source === "demo") return this.demoView(id);
    const live = this.liveLoaders[id];
    if (live && performance.now() - live.rxAt < 5000) {
      const slot = live.slot ?? this.records[id]?.slot ?? null;
      return {
        pose: live.pose,
        source: "live",
        label: describe(slot, live.state),
        status: statusOf(live.state),
        full: FULL_STATES.includes(live.state),
      };
    }
    const rec = this.records[id];
    if (logged && dbOk && harvester.source !== "stale") return this.loggedView(rec, logged);
    if (!rec) return { source: "none", pose: null, label: dbOk ? "보고 없음" : "DB 꺼짐", full: false };

    const age = Math.max(0, Date.now() + this.clockOffset - rec.version);
    const reported = { pose: rec.pose, full: FULL_STATES.includes(rec.state) };
    const seenChange = rec.interval !== Infinity;
    if (harvester.source === "stale") return { ...reported, source: "stale", label: "연결 끊김" };
    if (!dbOk) return { ...reported, source: "stale", label: "DB 끊김" };
    if (!seenChange && age > OLD_RECORD_MS) return { ...reported, source: "stale", label: `이전 기록 · ${formatAge(age)}` };

    const label = describe(rec.slot, rec.state);
    const status = statusOf(rec.state);
    if (rec.interval < LIVE_MS && age < LIVE_MS) return { ...reported, source: "live", label, status };
    if (rec.state === "FOLLOW" && rec.slot) {
      return { ...reported, source: "est", pose: formationPose(harvester.pose, rec.slot), label };
    }
    return { ...reported, source: "report", label: `${label} · ${formatAge(age)}`, status };
  }

  // 예전 세션을 재생할 때. logged: 그 시각의 위치 | null
  replayView(logged) {
    if (!logged) return { source: "none", pose: null, label: "기록 없음", full: false };
    return { ...this.loggedView(null, logged), source: "replay" };
  }

  loggedView(rec, { x, y, yaw, state: code }) {
    let state = NAV_STATES[code] ?? rec?.state ?? code;
    if (state === "FOLLOW" && IN_FORMATION.includes(rec?.state)) state = rec.state;
    return {
      source: "db",
      pose: { x, y, yaw },
      label: describe(rec?.slot, state),
      full: FULL_STATES.includes(state),
      status: statusOf(state),
    };
  }

  demoView(id) {
    if (id === "front") return { source: "demo", pose: pathPose(this.demoFrontS), label: describe("FRONT", "FOLLOW"), full: false };
    const { pose, mode } = this.demoBack;
    const slot = mode === "FOLLOW" || mode === "RETURN" ? "REAR" : null; // v3 도 교환하러 간 동안에는 자리가 없다
    return { source: "demo", pose, label: describe(slot, mode), full: FULL_STATES.includes(mode), status: statusOf(mode) };
  }
}
