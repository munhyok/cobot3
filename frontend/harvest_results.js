// 오늘 수확을 시도한 딸기의 결과: 실패 수와, 성공한 딸기의 숙도(70 / 80 / 90)별 수.
// hmi_server.py 가 harvest_logs 를 세어 준 값을 읽는다. 결과가 아직 없는(따는 중인) 딸기는 전체에서 뺀다.

import { todayStamp } from "./harvest_stats.js";

const POLL_MS = 5000;
const RETRY_MS = 1000;
const UNSUPPORTED_MS = 30000;
const GRADES = [70, 80, 90];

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

// groups: [{ status: SUCCESS | FAIL, ripeness, count }]
export function countGroups({ groups, picking }) {
  let attempts = 0;
  const grades = [];
  for (const { status, ripeness, count } of groups) {
    attempts += count;
    if (status === "SUCCESS") grades.push(...Array(count).fill(gradeOf(ripeness)));
  }
  return summarize(attempts, grades.length, grades, picking ? 1 : 0);
}

export class HarvestResults {
  constructor(onChange) {
    this.onChange = onChange;
    this.set("loading");
  }

  // status: loading | ok | db_off | unsupported(hmi_server.py 로 켜지 않음) | error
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
          const res = await fetch(`/api/v1/ui/harvest-counts?day=${todayStamp()}`, { signal: AbortSignal.timeout(4000) });
          if (res.ok) this.set("ok", countGroups((await res.json()).data));
          else this.set(res.status === 404 ? "unsupported" : "error");
          if (res.status === 404) delay = UNSUPPORTED_MS;
        } catch (_) {
          this.set("error");
        }
      }
      setTimeout(poll, delay);
    };
    poll();
  }
}
