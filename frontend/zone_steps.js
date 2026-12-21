// 구역별 평가: 스캔 -> 절단 -> 적재에서 딸기를 얼마나 잃었는지 센다.
// 실제 익은 딸기 수는 맵에서 센 값(farm_layout.js)이고, 로봇이 진행한 구역만 계산한다.

import { HARVEST_ZONES, ODOM_ORIGIN, RIPE_BERRIES } from "./farm_layout.js";
import { toSpot } from "./harvest_spots.js";

// 로봇이 구역 가운데에 이만큼 서 있었으면 그 구역을 진행한 것으로 본다
const STOP_MS = 10000;
const STOP_DIST = { x: 0.12, y: 0.3 }; // [m]
const STOP_VEL = 0.05; // [m/s]
const GAP_MS = 5000; // 기록이 이보다 오래 비면 이어진 것으로 보지 않는다

// 로봇이 서 있는 구역. 구역 사이를 지나는 중이면 null
export function stopZone(x, y, vel) {
  if (Math.abs(vel) > STOP_VEL) return null;
  const mid = ([a, b]) => (a + b) / 2;
  const near = (z) => Math.abs(x + ODOM_ORIGIN.x - mid(z.x)) <= STOP_DIST.x && Math.abs(y + ODOM_ORIGIN.y - mid(z.y)) <= STOP_DIST.y;
  return HARVEST_ZONES.find(near)?.id ?? null;
}

// 이동 기록 [시각, x, y, yaw, 속도, 상태] 에서 로봇이 멈춰 일한 구역들.
// HARVESTING 은 첫 구역에 도착한 뒤 계속 남는 상태라, 멈춘 자리와 시간을 함께 본다
export function stoppedZones(rows) {
  const zones = new Set();
  let current = null;
  let since = 0;
  let last = 0;
  for (const [t, x, y, , vel, state] of rows) {
    const id = state === "HARVESTING" ? stopZone(x, y, vel) : null;
    if (id !== current || t - last > GAP_MS) [current, since] = [id, t];
    last = t;
    if (id && t - since >= STOP_MS) zones.add(id);
  }
  return zones;
}

// 통로 번호가 바뀌기 전의 세션인지: 한 통로의 딸기 절반 이상이 그 통로 밖에서 기록됐다
export function hasOldAisles(spots) {
  const aisles = new Map();
  for (const spot of spots) {
    const zone = HARVEST_ZONES.find((z) => z.id === spot.zone_id);
    if (!zone || spot.odom_x === null) continue;
    const aisle = spot.zone_id.split("_")[0];
    const count = aisles.get(aisle) ?? { all: 0, outside: 0 };
    const { y } = toSpot(spot);
    count.all += 1;
    if (y < zone.y[0] - 0.2 || y > zone.y[1] + 0.2) count.outside += 1;
    aisles.set(aisle, count);
  }
  return [...aisles.values()].some((c) => c.outside * 2 >= c.all);
}

// 구역 -> { ripe, tried, cut, placed }. 진행하지 않은 구역은 없다.  stopped: 로봇이 멈춰 일한 구역들
export function countSteps(spots, byZone, stopped) {
  const tried = new Map();
  for (const { zone_id: id } of spots) tried.set(id, (tried.get(id) ?? 0) + 1);
  const zones = new Map();
  for (const { id } of HARVEST_ZONES) {
    if (!tried.has(id) && !stopped.has(id)) continue;
    const found = byZone.find((z) => z.zone_id === id);
    const n = tried.get(id) ?? 0;
    const cut = Math.min(n, found?.cut_success ?? 0); // 두 값을 읽는 사이에 하나 더 땄을 수 있다
    zones.set(id, { ripe: RIPE_BERRIES[id], tried: n, cut, placed: Math.min(cut, found?.harvest_success ?? 0) });
  }
  return zones;
}
