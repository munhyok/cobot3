// 오늘 수확을 시도한 딸기의 결과: 실패 수와, 성공한 딸기의 숙도(70 / 80 / 90)별 수. 백엔드를 GET 으로 읽기만 한다.
//
//   시도·성공 수  /analytics/sessions/compare 의 세션별 counts
//   수확 중       /analytics/sessions/{id}/summary 의 작업 시간 건수(끝난 시도)와 시도 수의 차이. 아직 실패가 아니므로 전체에서 뺀다
//   숙도          /analytics/sessions/{id}/crates 의 상자 칸마다 적힌 ripeness
//
// 상자 칸에서 숙도를 찾지 못한 딸기는 "숙도 미확인"으로 남긴다.

import { isTodaySession } from "./harvest_stats.js";

const API = "/api/v1";
const POLL_MS = 5000;
const RETRY_MS = 1000;
const UNSUPPORTED_MS = 30000;
const SESSION_LIMIT = 50;
const GRADES = [70, 80, 90];

class HttpError extends Error {
  constructor(status) {
    super(`HTTP ${status}`);
    this.status = status;
  }
}

async function get(path) {
  const res = await fetch(API + path, { signal: AbortSignal.timeout(4000) });
  if (!res.ok) throw new HttpError(res.status);
  return (await res.json()).data;
}

const enc = encodeURIComponent;

// 탐지기의 대표 점수: c70 = 0.75, c80 = 0.85, c90 = 0.95
export function gradeOf(ripeness) {
  if (!Number.isFinite(ripeness)) return null;
  const grade = Math.min(90, Math.floor(ripeness * 10 + 1e-6) * 10);
  return GRADES.includes(grade) ? grade : null;
}

// attempts: 끝난 시도 수,  grades: 성공한 딸기들의 숙도 등급 목록 (모르면 null),  picking: 지금 수확 중인 수
export function summarize(attempts, success, grades, picking = 0) {
  const count = (g) => grades.filter((v) => v === g).length;
  const [r70, r80, r90] = GRADES.map(count);
  return { attempts, success, picking, failed: Math.max(0, attempts - success), r70, r80, r90, unknown: Math.max(0, success - r70 - r80 - r90) };
}

export class HarvestResults {
  constructor(onChange) {
    this.onChange = onChange;
    this.set("loading");
  }

  // status: loading | ok | db_off | unsupported(백엔드에 요약 API 없음) | error
  set(status, data = null) {
    this.status = status;
    this.data = data;
    this.onChange?.();
  }

  startPolling(mongoOk) {
    const poll = async () => {
      let delay = POLL_MS;
      if (!mongoOk()) {
        this.set("db_off");
        delay = RETRY_MS;
      } else {
        try {
          this.set("ok", await this.read());
        } catch (err) {
          const missing = err.status === 404;
          this.set(missing ? "unsupported" : "error");
          if (missing) delay = UNSUPPORTED_MS;
        }
      }
      setTimeout(poll, delay);
    };
    poll();
  }

  async read() {
    const rows = (await get(`/analytics/sessions/compare?limit=${SESSION_LIMIT}`)) ?? [];
    let attempts = 0;
    let success = 0;
    let picking = 0;
    const grades = [];
    for (const { session_id: id, status, counts } of rows.filter((r) => isTodaySession(r.session_id))) {
      attempts += counts.total_attempts;
      success += counts.harvest_success;
      if (status === "RUNNING" && counts.total_attempts > counts.harvest_success) picking += await this.sessionPicking(id);
      if (counts.harvest_success > 0) grades.push(...(await this.sessionGrades(id)));
    }
    return summarize(attempts - picking, success, grades, picking);
  }

  // 로봇은 한 번에 한 개만 딴다. 중간에 꺼진 세션의 기록이 남아 있어도 최대 1개다
  async sessionPicking(sessionId) {
    const { counts, details } = await get(`/analytics/sessions/${enc(sessionId)}/summary`);
    const finished = details.find((d) => d.metric_name === "avg_cycle_time_sec")?.denominator ?? counts.total_attempts;
    return Math.min(1, Math.max(0, counts.total_attempts - finished));
  }

  // 숙도를 못 읽어도 시도·실패 수는 보여줄 수 있게 오류를 삼키고 "미확인"으로 남긴다
  async sessionGrades(sessionId) {
    try {
      const crates = (await get(`/analytics/sessions/${enc(sessionId)}/crates`)) ?? [];
      return crates.flatMap((c) => c.slots ?? []).filter((s) => s.berry_id && s.slot_state === "OCCUPIED").map((s) => gradeOf(s.ripeness));
    } catch (err) {
      console.warn("숙도를 읽지 못했습니다:", err.message);
      return [];
    }
  }
}
