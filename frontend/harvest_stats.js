// 오늘 상자에 담은 딸기 수. v3 의 수확 기록을 GET /api/v1/analytics/damage-rate 로 읽기만 한다.

const POLL_MS = 5000;

// v3 세션 이름은 v3_YYYYMMDD_HHMMSS_xxxxxx 이다
export function isTodaySession(id, today = new Date()) {
  const ymd = [today.getFullYear(), today.getMonth() + 1, today.getDate()].map((n) => String(n).padStart(2, "0")).join("");
  return Boolean(id?.startsWith(`v3_${ymd}_`));
}

export function countToday(rows, today = new Date()) {
  return rows.filter((r) => isTodaySession(r.session_id, today)).reduce((sum, r) => sum + r.loaded, 0);
}

export class HarvestStats {
  constructor() {
    this.count = null; // 아직 모르면 null
  }

  startPolling(mongoOk) {
    const poll = async () => {
      try {
        if (!mongoOk()) throw new Error("DB 꺼짐");
        const res = await fetch("/api/v1/analytics/damage-rate", { signal: AbortSignal.timeout(4000) });
        if (!res.ok) throw new Error(`HTTP ${res.status}`);
        this.count = countToday((await res.json()).data ?? []);
      } catch (_) {
        this.count = null;
      }
      setTimeout(poll, this.count === null ? 1000 : POLL_MS);
    };
    poll();
  }
}
