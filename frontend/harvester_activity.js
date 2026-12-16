// 수확 로봇이 지금 무엇을 하는지 실시간 텔레메트리로 판정한다.
//
// DB 의 nav_state_code 는 첫 구역에 도착한 뒤로는 다음 구역으로 가는 동안에도 계속 HARVESTING 이라 쓰지 않는다.
// 위치와 속도로 이동을, 관절(ROS) 또는 진행 중인 수확 기록(DB)으로 수확을 구분한다.

import { ZONES } from "./farm_layout.js";

const MOVE_VEL = 0.02; // v3 db_logger 가 MOVING 으로 보는 속도 [m/s]
const MOVE_DIST = 0.05; // 정지한 자리에서 이만큼 벗어나야 이동으로 본다 (수확 중 차체가 밀리는 정도는 무시)
const STOP_MS = 1000;
const ARM_MOVE_DEG = 2; // 관절값은 1° 단위로 반올림되어 온다
const ARM_IDLE_MS = 20 * 1000;
const FULL_STOP_MS = 10 * 60 * 1000; // 상자 교환을 기다리는 시간(길면 8분)보다 길게

export const ACTIVITY = {
  moving: { text: "이동 중", kind: "moving" },
  harvesting: { text: "수확 중", kind: "harvesting" },
  waiting: { text: "대기", kind: "waiting" },
  stopped: { text: "정지", kind: "stopped" },
};

const inZone = (x, y) => ZONES.some((z) => x >= z.x[0] && x <= z.x[1] && y >= z.y[0] && y <= z.y[1]);

export class HarvesterActivity {
  constructor() {
    this.current = ACTIVITY.stopped;
    this.anchor = null; // 마지막으로 멈춘 자리
    this.moving = false;
    this.joints = null;
    this.armMovedAt = -Infinity;
  }

  // now [ms], x·y 는 map 좌표 [m], joints [deg] (DB 위치를 쓸 때는 null), picking: 결과가 아직 없는 수확 기록이 있는지
  update(now, { x, y, vel, joints, picking = false }) {
    this.anchor ??= { x, y };
    this.stillSince ??= now;
    if (picking) this.armMovedAt = now;
    if (!joints) this.joints = null;
    else if (!this.joints || joints.some((v, i) => Math.abs(v - this.joints[i]) >= ARM_MOVE_DEG)) {
      if (this.joints) this.armMovedAt = now;
      this.joints = [...joints];
    }

    if (Math.abs(vel) > MOVE_VEL) {
      this.slowSince = null;
      if (Math.hypot(x - this.anchor.x, y - this.anchor.y) > MOVE_DIST) this.moving = true;
    } else {
      this.slowSince ??= now;
      if (this.moving && now - this.slowSince >= STOP_MS) {
        this.moving = false;
        this.stillSince = now;
      }
      if (!this.moving) this.anchor = { x, y };
    }

    if (this.moving) this.current = ACTIVITY.moving;
    else if (!inZone(x, y)) this.current = ACTIVITY.stopped;
    else if (now - this.armMovedAt < ARM_IDLE_MS) this.current = ACTIVITY.harvesting;
    else if (now - Math.max(this.armMovedAt, this.stillSince) < FULL_STOP_MS) this.current = ACTIVITY.waiting;
    else this.current = ACTIVITY.stopped;
    return this.current;
  }
}
