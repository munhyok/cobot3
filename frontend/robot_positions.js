// 현재 시뮬레이션 세션과, DB 에 1초마다 기록되는 로봇 위치. 시뮬레이터가 다른 PC 에 있어 ROS 값이 이 PC 로 오지 않을 때 쓴다.

const POLL_MS = 1000;
const UNSUPPORTED_MS = 30000;
// 기록은 보통 1초 간격이지만 시뮬레이션이 잠깐 멈추면 17초까지 비기도 했다
const FRESH_MS = 20000;

export class RobotPositions {
  // onSession(id, previous): 세션이 정해지거나 새 세션으로 바뀌었을 때 부른다
  constructor(onUpdate, onSession) {
    this.onUpdate = onUpdate;
    this.onSession = onSession;
    this.sessionId = null;
    this.unsupported = false; // hmi_server.py 로 켜지 않은 서버
    this.robots = {}; // robot_id -> 마지막 기록 + seenAt(새 값이 들어온 시각)
    this.picking = false;
  }

  startPolling(mongoOk) {
    const poll = async () => {
      let delay = POLL_MS;
      if (mongoOk()) {
        try {
          const res = await fetch("/api/v1/ui/robots", { cache: "no-store", signal: AbortSignal.timeout(3000) });
          this.unsupported = res.status === 404;
          if (this.unsupported) delay = UNSUPPORTED_MS;
          if (!res.ok) throw new Error(`HTTP ${res.status}`);
          this.apply((await res.json()).data);
        } catch (_) {
          // 다음 차례에 다시 읽는다. 오래 못 읽으면 fresh() 가 null 이 된다
        }
      }
      this.onUpdate();
      setTimeout(poll, delay);
    };
    poll();
  }

  // PC 마다 시계가 조금 다를 수 있어, 처음 한 번만 기록 시각을 믿고 그 뒤로는 값이 바뀌었는지로 판단한다
  apply({ session_id: sessionId, picking, robots }, now = performance.now()) {
    if (sessionId !== this.sessionId) {
      const previous = this.sessionId;
      this.sessionId = sessionId;
      this.robots = {};
      this.onSession(sessionId, previous);
    }
    this.picking = picking;
    for (const r of robots) {
      const prev = this.robots[r.robot_id];
      if (prev?.stamp_ms === r.stamp_ms) continue;
      this.robots[r.robot_id] = { ...r, seenAt: prev ? now : now - Math.max(0, r.age_ms) };
    }
  }

  // 지금도 갱신되고 있는 위치만 돌려준다
  fresh(robotId, now = performance.now()) {
    const r = this.robots[robotId];
    return r && now - r.seenAt < FRESH_MS ? r : null;
  }
}
