// 예전 세션을 다시 재생한다. DB 에 남은 로봇 위치(1초 간격)와 수확 기록으로 어떤 시각의 모습이든 다시 만든다.

import { ODOM_ORIGIN } from "./farm_layout.js";
import { gradeOf, summarize } from "./harvest_results.js";
import { HarvesterActivity } from "./harvester_activity.js";

const TICK_MS = 100;
const GAP_MS = 5000; // 기록이 이보다 오래 비면 그 사이를 잇지 않고 마지막 위치에 둔다

const toPose = ([, x, y, yaw, vel, state]) => ({ x, y, yaw, vel, state });

// 시각 t 바로 앞 기록의 번호. 아직 기록이 없으면 -1
function indexAt(rows, t) {
  let lo = 0;
  let hi = rows.length;
  while (lo < hi) {
    const mid = (lo + hi) >> 1;
    if (rows[mid][0] <= t) lo = mid + 1;
    else hi = mid;
  }
  return lo - 1;
}

function poseAt(rows, t) {
  const i = indexAt(rows, t);
  if (i < 0) return null;
  const a = rows[i];
  const b = rows[i + 1];
  const pose = toPose(a);
  if (!b || b[0] - a[0] > GAP_MS) return pose;
  const k = (t - a[0]) / (b[0] - a[0]);
  const turn = Math.atan2(Math.sin(b[3] - a[3]), Math.cos(b[3] - a[3]));
  return { ...pose, x: a[1] + (b[1] - a[1]) * k, y: a[2] + (b[2] - a[2]) * k, yaw: a[3] + turn * k };
}

function armAt(rows, t) {
  if (!rows?.length) return null;
  const i = indexAt(rows, t);
  if (i < 0) return null;
  const a = rows[i];
  const b = rows[i + 1];
  const RAD2DEG = 180 / Math.PI;
  if (!b || b[0] - a[0] > GAP_MS) {
    return { joints: a[1].map((v) => Math.round(v * RAD2DEG)), gripperRad: a[2] ?? null };
  }
  const k = (t - a[0]) / (b[0] - a[0]);
  return {
    joints: a[1].map((v, idx) => Math.round((v + (b[1][idx] - v) * k) * RAD2DEG)),
    gripperRad: a[2] != null && b[2] != null ? a[2] + (b[2] - a[2]) * k : (a[2] ?? null),
  };
}

export class SessionRecord {
  // data: GET /api/v1/ui/replay 의 값
  constructor({ robots, arms = [], berries }) {
    this.robots = robots;
    this.arms = arms;
    const rows = Object.values(robots).filter((r) => r.length);
    this.start = Math.min(...rows.map((r) => r[0][0]));
    this.end = Math.max(...rows.map((r) => r.at(-1)[0]));
    // 수확 기록에는 시작 시각과 걸린 시간이 있다. 결과 없이 끊긴 기록은 다음 딸기를 시작할 때까지 수확 중이었던 것으로 본다
    const ordered = berries.map((b) => ({ ...b, startMs: Date.parse(b.started_at) })).reverse();
    this.berries = ordered.map((b, i) => ({
      ...b,
      endMs: b.status ? b.startMs + (b.cycle_time_sec ?? 0) * 1000 : (ordered[i + 1]?.startMs ?? Infinity),
    }));
    this.resetActivity();
  }

  resetActivity() {
    this.activity = new HarvesterActivity();
    this.fed = 0;
  }

  // 수확 중·이동 중 판정은 앞선 움직임에 달려 있어, 그 시각까지의 기록을 차례로 넣는다
  activityAt(t) {
    const rows = this.robots.harvester;
    const until = indexAt(rows, t) + 1;
    if (until < this.fed) this.resetActivity();
    for (; this.fed < until; this.fed++) {
      const [at, x, y, , vel] = rows[this.fed];
      this.activity.update(at, { x: x + ODOM_ORIGIN.x, y: y + ODOM_ORIGIN.y, vel, joints: null, picking: this.pickingAt(at) });
    }
    return this.activity.current;
  }

  pickingAt(t) {
    return this.berries.some((b) => b.startMs <= t && t < b.endMs);
  }

  at(t) {
    const harvester = poseAt(this.robots.harvester, t);
    const arm = armAt(this.arms, t);
    // 아직 끝나지 않은 딸기는 그때 그랬던 것처럼 결과를 비운다
    const berries = this.berries
      .filter((b) => b.startMs <= t)
      .map((b) => (b.endMs <= t ? b : { ...b, status: null, fail_reason: null, cut_retry_count: null }))
      .reverse();
    const finished = berries.filter((b) => b.status);
    const grades = finished.filter((b) => b.status === "SUCCESS").map((b) => gradeOf(b.ripeness));
    return {
      harvester: harvester && { ...harvester, x: harvester.x + ODOM_ORIGIN.x, y: harvester.y + ODOM_ORIGIN.y },
      joints: arm?.joints ?? null,
      activity: this.activityAt(t),
      front: poseAt(this.robots.loader_front, t),
      back: poseAt(this.robots.loader_back, t),
      berries,
      results: summarize(finished.length, grades.length, grades, this.pickingAt(t) ? 1 : 0),
    };
  }
}

export class ReplayPlayer {
  // onFrame: 재생 시각, 재생 여부, 속도 중 무엇이든 바뀔 때마다 부른다
  constructor(record, onFrame) {
    this.record = record;
    this.onFrame = onFrame;
    this.t = record.start;
    this.speed = 30;
    this.playing = false;
  }

  frame() {
    this.onFrame(this.record.at(this.t), this);
  }

  play() {
    if (this.t >= this.record.end) this.t = this.record.start;
    this.pause();
    this.playing = true;
    let last = performance.now();
    this.timer = setInterval(() => {
      const now = performance.now();
      this.t = Math.min(this.record.end, this.t + (now - last) * this.speed);
      last = now;
      if (this.t >= this.record.end) this.pause();
      this.frame();
    }, TICK_MS);
    this.frame();
  }

  pause() {
    clearInterval(this.timer);
    this.playing = false;
  }

  toggle() {
    if (this.playing) {
      this.pause();
      this.frame();
    } else this.play();
  }

  seek(t) {
    this.t = Math.min(this.record.end, Math.max(this.record.start, t));
    this.frame();
  }

  setSpeed(speed) {
    this.speed = speed;
    this.frame();
  }
}
