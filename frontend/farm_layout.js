// 3D 맵 배치 [m]. 좌표는 map 기준(x 동쪽, y 북쪽, z 위), 치수는 integration_v3 의 world/integration/final_test_v3.usd 에서 읽은 값이다.

// /odom 은 수확 로봇의 출발점이 (0, 0)이다. map 좌표로 바꿀 때 더하는 값으로, 월드의 map->odom TF 와 같아야 한다.
export const ODOM_ORIGIN = { x: -1.5, y: 1.92 };

export const HOUSE = { x: [-6.15, 7.5], y: [-3.8, 3.8], height: 3.0 };

export const BEDS = [
  { label: "베드 1", y: 2.88 },
  { label: "베드 2", y: 0.97 },
  { label: "베드 3", y: -0.96 },
  { label: "베드 4", y: -2.88 },
].map((b) => ({ ...b, x: [0.0, 5.0], top: 1.0 }));

export const ZONES = [
  { x: [0.0, 5.0], y: [1.42, 2.42] },
  { x: [0.0, 5.0], y: [-0.5, 0.5] },
  { x: [0.0, 5.0], y: [-2.42, -1.42] },
];

// 수확 로봇이 멈추는 구역. integration_v3 의 config/zones_mir250_4bed.yaml 과 같아야 한다 (통로마다 11칸, 번호는 서쪽부터).
// y 범위는 양쪽 베드의 딸기가 들어오도록 베드 가운데까지로 잡았다.
// 통로 1 = 베드 1과 2 사이, 통로 2 = 베드 2와 3 사이, 통로 3 = 베드 3과 4 사이
const ZONES_PER_AISLE = 11;
const BERRY_X = [0.2, 4.8];
export const HARVEST_ZONES = [1.92, 0, -1.92].flatMap((y, a) =>
  Array.from({ length: ZONES_PER_AISLE }, (_, i) => {
    const length = (BERRY_X[1] - BERRY_X[0]) / ZONES_PER_AISLE;
    const x = BERRY_X[0] + i * length;
    return { id: `aisle${a + 1}_z${i + 1}`, x: [x, x + length], y: [y - 0.95, y + 0.95] };
  }),
);

// 구역마다 맵에 있는 익은 딸기 수 (숙도 70 이상, 그 통로 쪽에 달린 것). final_test_v3.usd 와 world/plant/v3_plant_01/mapping.json 에서 셌다.
// 맵, 구역, 숙도 기준(min_ripeness 0.7) 가운데 하나라도 바뀌면 다시 세어야 한다.
const RIPE_BY_AISLE = [
  [15, 15, 17, 13, 16, 14, 11, 19, 13, 15, 17],
  [10, 12, 16, 10, 13, 9, 11, 10, 9, 12, 9],
  [5, 18, 10, 8, 18, 7, 17, 9, 14, 19, 7],
];
export const RIPE_BERRIES = Object.fromEntries(RIPE_BY_AISLE.flatMap((row, a) => row.map((n, i) => [`aisle${a + 1}_z${i + 1}`, n])));

export const STATION = {
  label: "Y 스테이션",
  center: [-4.5, 0.29],
  dock: { x: -4.5, y: 1.7 }, // 도킹했을 때 MiR250 중심 (방향 -90°)
  wait: { x: -2.85, y: 0.65, length: 1.3, width: 0.98 }, // 노란 대기 구역. 길이 방향은 북쪽 (v3 가 실행할 때 바닥에 그린다)
};

export const MIR = { length: 0.8, width: 0.58 };
export const FORMATION_DIST = 0.98; // 수확 로봇과 적재 로봇의 중심 거리

// 수확 로봇이 도는 S자 주행 경로
function buildSmoothSPath() {
  const line = (x1, y1, x2, y2, n) =>
    Array.from({ length: n + 1 }, (_, i) => [x1 + ((x2 - x1) * i) / n, y1 + ((y2 - y1) * i) / n]);
  const arc = (cx, cy, r, a0, a1, n) =>
    Array.from({ length: n + 1 }, (_, i) => {
      const rad = ((a0 + ((a1 - a0) * i) / n) * Math.PI) / 180;
      return [cx + r * Math.cos(rad), cy + r * Math.sin(rad)];
    });
  return [
    ...line(-1.3, 1.92, 5.25, 1.92, 28),
    ...arc(5.25, 0.96, 0.96, 90, -90, 26),
    ...line(5.25, 0.0, -0.35, 0.0, 26),
    ...arc(-0.35, -0.96, 0.96, 90, 270, 26),
    ...line(-0.35, -1.92, 5.45, -1.92, 28),
  ];
}

export const S_PATH = buildSmoothSPath();
