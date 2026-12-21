// 브라우저가 직접 그리는 3D 온실 맵. 물리 없이 받은 위치로 부드럽게 옮겨 그리기만 한다.

import * as THREE from "three";
import { OrbitControls } from "./vendor/three/OrbitControls.js";
import { BEDS, HOUSE, MIR, STATION, S_PATH, ZONES } from "./farm_layout.js";

const DEG = Math.PI / 180;
const SMOOTH_SEC = 0.18;
const SNAP_DIST = 1.5; // 이보다 멀리 뛰면 미끄러지지 않고 바로 옮긴다
const STALE_COLOR = 0x8a94a3;

const HOVER_PX = 45; // 커서가 로봇에서 이만큼 안에 있으면 올린 것으로 본다

export const ROBOTS = {
  harvester: { name: "수확 로봇", color: 0x0ea5e9 },
  front: { name: "적재 로봇 1", color: 0xf59e0b },
  back: { name: "적재 로봇 2", color: 0xa855f7 },
};

const mat = (color, opts = {}) => new THREE.MeshStandardMaterial({ color, roughness: 0.8, ...opts });

function floorRect(parent, [x1, x2], [y1, y2], z, material) {
  const mesh = new THREE.Mesh(new THREE.PlaneGeometry(x2 - x1, y2 - y1), material);
  mesh.position.set((x1 + x2) / 2, (y1 + y2) / 2, z);
  mesh.receiveShadow = true;
  parent.add(mesh);
  return mesh;
}

// ---- v3 월드에서 뽑은 모양 (tools/export_farm_shapes.py) ----
async function loadShapes() {
  const res = await fetch(new URL("./assets/farm_shapes.bin", import.meta.url), { cache: "no-cache" });
  if (!res.ok) throw new Error(`farm_shapes.bin HTTP ${res.status}`);
  const buf = await res.arrayBuffer();
  const headLen = new DataView(buf).getUint32(0, true);
  const head = JSON.parse(new TextDecoder().decode(new Uint8Array(buf, 4, headLen)));
  const color = new THREE.Color();
  const shapes = {};
  for (const [name, { vertices, indices, offset }] of Object.entries(head)) {
    const at = 4 + headLen + offset;
    const colorBytes = vertices * 3;
    const srgb = new Uint8Array(buf, at + vertices * 12, colorBytes);
    const linear = new Float32Array(colorBytes);
    for (let i = 0; i < colorBytes; i += 3) {
      color.setRGB(srgb[i] / 255, srgb[i + 1] / 255, srgb[i + 2] / 255, THREE.SRGBColorSpace).toArray(linear, i);
    }
    const geo = new THREE.BufferGeometry();
    geo.setAttribute("position", new THREE.BufferAttribute(new Float32Array(buf, at, vertices * 3), 3));
    geo.setAttribute("color", new THREE.BufferAttribute(linear, 3));
    geo.setIndex(new THREE.BufferAttribute(new Uint32Array(buf, at + vertices * 12 + Math.ceil(colorBytes / 4) * 4, indices), 1));
    shapes[name] = geo;
  }
  return shapes;
}

const shapeMaterial = mat(0xffffff, { vertexColors: true, flatShading: true, side: THREE.DoubleSide });

function shapeMesh(parent, geometry) {
  const mesh = new THREE.Mesh(geometry, shapeMaterial);
  mesh.castShadow = mesh.receiveShadow = true;
  parent.add(mesh);
  return mesh;
}

// 베드는 1 m 구간 하나를 반복해서 놓는다. 똑같아 보이지 않게 하나 걸러 반 바퀴 돌린다.
function addBeds(scene, geometry) {
  const spots = BEDS.flatMap((b, r) =>
    Array.from({ length: b.x[1] - b.x[0] }, (_, i) => ({ x: b.x[0] + i, y: b.y, turned: (r + i) % 2 === 1 })),
  );
  const mesh = new THREE.InstancedMesh(geometry, shapeMaterial, spots.length);
  const m = new THREE.Matrix4();
  spots.forEach(({ x, y, turned }, i) => {
    m.makeRotationZ(turned ? Math.PI : 0).setPosition(turned ? x + 1 : x, y, 0);
    mesh.setMatrixAt(i, m);
  });
  mesh.castShadow = mesh.receiveShadow = true;
  scene.add(mesh);
}

// ---- 온실 (움직이지 않는 것) ----
function buildHouse(scene) {
  const ground = floorRect(scene, [-30, 30], [-30, 30], -0.03, mat(0x232b35));
  ground.receiveShadow = false;
  floorRect(scene, HOUSE.x, HOUSE.y, 0, mat(0xcfd6d2));

  const [x1, x2] = HOUSE.x;
  const [y1, y2] = HOUSE.y;
  const h = HOUSE.height;
  const glass = new THREE.MeshBasicMaterial({
    color: 0x9fd0e8, transparent: true, opacity: 0.07, side: THREE.DoubleSide, depthWrite: false,
  });
  const wall = (w, px, py, rotZ) => {
    const m = new THREE.Mesh(new THREE.PlaneGeometry(w, h), glass);
    m.rotation.set(Math.PI / 2, rotZ, 0);
    m.position.set(px, py, h / 2);
    scene.add(m);
  };
  for (const y of [y1, y2]) wall(x2 - x1, (x1 + x2) / 2, y, 0);
  for (const x of [x1, x2]) wall(y2 - y1, x, 0, Math.PI / 2);
}

function buildFloorMarks(scene) {
  const zones = ZONES.map((z) =>
    floorRect(scene, z.x, z.y, 0.004, new THREE.MeshBasicMaterial({ color: 0xfacc15, transparent: true, opacity: 0.22, depthWrite: false })),
  );
  // 선 굵기를 거리와 무관하게 유지하려고 얇은 띠로 만든다
  const half = 0.025;
  const pos = [];
  const idx = [];
  S_PATH.forEach(([x, y], i) => {
    const [ax, ay] = S_PATH[Math.max(0, i - 1)];
    const [bx, by] = S_PATH[Math.min(S_PATH.length - 1, i + 1)];
    const d = Math.hypot(bx - ax, by - ay);
    const nx = (-(by - ay) / d) * half;
    const ny = ((bx - ax) / d) * half;
    pos.push(x + nx, y + ny, 0.008, x - nx, y - ny, 0.008);
    if (i > 0) idx.push(2 * i - 2, 2 * i - 1, 2 * i, 2 * i, 2 * i - 1, 2 * i + 1);
  });
  const geo = new THREE.BufferGeometry();
  geo.setAttribute("position", new THREE.Float32BufferAttribute(pos, 3));
  geo.setIndex(idx);
  scene.add(new THREE.Mesh(geo, new THREE.MeshBasicMaterial({ color: 0x1e293b, side: THREE.DoubleSide })));
  return zones;
}

// v3 가 실행할 때 바닥에 그리는 노란 대기 구역
function buildWaitBay(scene) {
  const { wait } = STATION;
  [[0, 0xfacc15], [0.07, 0x242424], [0.12, 0xfddb24]].forEach(([inset, color], i) => {
    const hx = wait.width / 2 - inset;
    const hy = wait.length / 2 - inset;
    floorRect(scene, [wait.x - hx, wait.x + hx], [wait.y - hy, wait.y + hy], 0.004 + 0.004 * i, mat(color));
  });
}

// ---- 로봇 (팔과 벨트는 움직이지 않고 위치만 옮긴다) ----
const M0609_BASE_Z = 0.52; // MiR250 상판 위 m0609_base 높이 [m]
// m0609_kinematics.py 와 동일한 URDF 기구학 체인: [x, y, z, roll, pitch, yaw]
const M0609_JOINTS = [
  [0.0, 0.0, 0.1345, 0.0, 0.0, 0.0],
  [0.0, 0.0062, 0.0, 0.0, -1.571, -1.571],
  [0.411, 0.0, 0.0, 0.0, 0.0, 1.571],
  [0.0, -0.368, 0.0, 1.571, 0.0, 0.0],
  [0.0, 0.0, 0.0, -1.571, 0.0, 0.0],
  [0.0, -0.121, 0.0, 1.571, 0.0, 0.0],
];
const M0609_TCP_Z = 0.244;

function linkCylinder(p1, p2, radius, material) {
  const dir = new THREE.Vector3().subVectors(p2, p1);
  const len = dir.length();
  if (len < 1e-4) return null;
  const mesh = new THREE.Mesh(new THREE.CylinderGeometry(radius, radius, len, 10), material);
  mesh.position.copy(p1).add(p2).multiplyScalar(0.5);
  mesh.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), dir.normalize());
  return mesh;
}

class ArmOverlay3D {
  constructor(parent) {
    this.group = new THREE.Group();
    this.group.position.set(0, 0, M0609_BASE_Z);
    parent.add(this.group);

    this.linkMat = new THREE.MeshBasicMaterial({ color: 0x38bdf8, transparent: true, opacity: 0.88 });
    this.jointMat = new THREE.MeshBasicMaterial({ color: 0x0284c7 });
    this.tcpMat = new THREE.MeshBasicMaterial({ color: 0xf97316 });

    const sphereGeo = new THREE.SphereGeometry(0.028, 10, 10);
    const tcpGeo = new THREE.SphereGeometry(0.038, 12, 12);

    this.frames = [];
    this.skeletonMeshes = [];
    let cur = this.group;
    for (const [x, y, z, r, p, yw] of M0609_JOINTS) {
      const mount = new THREE.Group();
      mount.position.set(x, y, z);
      mount.rotation.set(r, p, yw, "ZYX");
      cur.add(mount);

      const spin = new THREE.Group();
      mount.add(spin);
      const jMesh = new THREE.Mesh(sphereGeo, this.jointMat);
      spin.add(jMesh);
      this.skeletonMeshes.push(jMesh);
      this.frames.push({ mount, spin });
      cur = spin;
    }

    // 링크 막대: 각 자식 관절의 로컬 오프셋까지 연결
    for (let i = 0; i < M0609_JOINTS.length - 1; i++) {
      const [nx, ny, nz] = M0609_JOINTS[i + 1];
      const cyl = linkCylinder(new THREE.Vector3(0, 0, 0), new THREE.Vector3(nx, ny, nz), 0.018, this.linkMat);
      if (cyl) {
        this.frames[i].spin.add(cyl);
        this.skeletonMeshes.push(cyl);
      }
    }
    const tcpCyl = linkCylinder(new THREE.Vector3(0, 0, 0), new THREE.Vector3(0, 0, M0609_TCP_Z), 0.014, this.linkMat);
    if (tcpCyl) {
      cur.add(tcpCyl);
      this.skeletonMeshes.push(tcpCyl);
    }

    const tcpBall = new THREE.Mesh(tcpGeo, this.tcpMat);
    tcpBall.position.set(0, 0, M0609_TCP_Z);
    cur.add(tcpBall);
    this.skeletonMeshes.push(tcpBall);

    this.targetDeg = [78, -25, 95, 0, 50, 90];
    this.curDeg = [...this.targetDeg];
  }

  attachLinkShapes(shapes) {
    let attached = 0;
    for (let k = 1; k <= 6; k++) {
      const geo = shapes[`arm_link_${k}`];
      if (!geo) continue;
      shapeMesh(this.frames[k - 1].spin, geo);
      attached++;
    }
    if (attached === 6) {
      for (const m of this.skeletonMeshes) m.visible = false;
    }
  }

  setJoints(jointsDeg) {
    if (!Array.isArray(jointsDeg) || jointsDeg.length !== 6) return;
    for (let i = 0; i < 6; i++) {
      if (Number.isFinite(jointsDeg[i])) this.targetDeg[i] = jointsDeg[i];
    }
  }

  step(k) {
    for (let i = 0; i < 6; i++) {
      this.curDeg[i] += (this.targetDeg[i] - this.curDeg[i]) * k;
      this.frames[i].spin.rotation.z = this.curDeg[i] * DEG;
    }
  }
}

class Robot {
  constructor(scene, id) {
    this.id = id;
    this.color = ROBOTS[id].color;
    this.root = new THREE.Group();
    this.root.visible = false;
    // 세 대가 같은 회색이라 바닥의 색 판으로 구분한다
    this.accent = new THREE.MeshBasicMaterial({ color: this.color });
    floorRect(this.root, [-MIR.length / 2 - 0.07, MIR.length / 2 + 0.07], [-MIR.width / 2 - 0.07, MIR.width / 2 + 0.07], 0.014, this.accent);
    if (id === "harvester") {
      this.arm = new ArmOverlay3D(this.root);
    }
    scene.add(this.root);
  }

  setShapes(shapes) {
    if (this.id === "harvester") {
      if (shapes.harvester_base && shapes.arm_link_1 && shapes.arm_link_6) {
        shapeMesh(this.root, shapes.harvester_base);
        this.arm?.attachLinkShapes(shapes);
      } else {
        shapeMesh(this.root, shapes.harvester);
      }
      return;
    }
    shapeMesh(this.root, shapes.loader);
    shapeMesh(this.root, shapes.crate);
    this.berries = shapeMesh(this.root, shapes.crate_berries);
    this.berries.visible = Boolean(this.full);
  }

  set({ pose, source, full, joints }) {
    this.target = pose;
    this.root.visible = Boolean(pose);
    this.accent.color.setHex(source === "stale" ? STALE_COLOR : this.color);
    this.full = full;
    if (this.berries) this.berries.visible = Boolean(full);
    if (this.arm && joints) this.arm.setJoints(joints);
  }

  step(k) {
    if (!this.target) return;
    const p = this.root.position;
    const { x, y, yaw } = this.target;
    const jump = !this.placed || Math.hypot(x - p.x, y - p.y) > SNAP_DIST;
    const a = jump ? 1 : k;
    const dyaw = Math.atan2(Math.sin(yaw - this.root.rotation.z), Math.cos(yaw - this.root.rotation.z));
    p.x += (x - p.x) * a;
    p.y += (y - p.y) * a;
    this.root.rotation.z += dyaw * a;
    if (this.arm) this.arm.step(k);
    this.placed = true;
  }
}

// ---- 수확 위치 ----
function spotTexture(color) {
  const canvas = Object.assign(document.createElement("canvas"), { width: 64, height: 64 });
  const g = canvas.getContext("2d");
  g.arc(32, 32, 26, 0, 2 * Math.PI);
  g.fillStyle = color;
  g.fill();
  g.lineWidth = 7; // 겹친 점을 구분하는 흰 테두리
  g.strokeStyle = "#fff";
  g.stroke();
  return Object.assign(new THREE.CanvasTexture(canvas), { colorSpace: THREE.SRGBColorSpace });
}

// 맵을 흐리게 덮고 그 위에 점을 그린다. 딸기 모형의 빨강과 헷갈리지 않고 베드에 가려지지도 않는다.
class SpotLayer {
  constructor(scene) {
    this.group = new THREE.Group();
    this.group.visible = false;
    const veil = new THREE.Mesh(
      new THREE.PlaneGeometry(200, 200),
      new THREE.MeshBasicMaterial({ color: 0xffffff, transparent: true, opacity: 0.6, depthTest: false, depthWrite: false }),
    );
    veil.renderOrder = 10;
    this.group.add(veil);
    this.points = Object.entries(SPOT_COLORS).map(([kind, color], i) => {
      const points = new THREE.Points(
        new THREE.BufferGeometry(),
        new THREE.PointsMaterial({ map: spotTexture(color), size: SPOT_PX, sizeAttenuation: false, transparent: true, depthTest: false, depthWrite: false }),
      );
      points.renderOrder = 11 + i; // 실패가 위에 보인다
      points.frustumCulled = false;
      points.userData.failed = kind === "fail";
      this.group.add(points);
      return points;
    });
    this.group.traverse((o) => o.layers.set(SPOT_LAYER));
    scene.add(this.group);
    this.set([]);
  }

  set(spots) {
    this.spots = spots;
    for (const points of this.points) {
      const at = spots.filter((s) => s.failed === points.userData.failed).flatMap((s) => [s.x, s.y, SPOT_Z]);
      points.geometry.dispose();
      points.geometry = new THREE.BufferGeometry();
      points.geometry.setAttribute("position", new THREE.Float32BufferAttribute(at, 3));
      points.visible = at.length > 0;
    }
  }

  // 화면 좌표 (px, py) 에서 가장 가까운 점
  nearest(px, py, camera, { clientWidth: w, clientHeight: h }) {
    let best = null;
    let bestDist = SPOT_PX * 0.75;
    for (const spot of this.spots) {
      const p = new THREE.Vector3(spot.x, spot.y, SPOT_Z).project(camera);
      const dist = Math.hypot(((p.x + 1) / 2) * w - px, ((1 - p.y) / 2) * h - py);
      if (dist < bestDist) [best, bestDist] = [spot, dist];
    }
    return best;
  }
}

// ---- 맵 ----
const VIEWS = {
  iso: { pos: [-6.4, -8.6, 7.6], target: [0.2, -0.5, 0] },
  top: { pos: [0.68, -0.01, 13.5], target: [0.68, 0, 0] },
  spots: { pos: [1.7, -0.01, 9.9], target: [1.7, 0, 0] }, // 베드 4줄이 꽉 차게
};
// 상자 교환 구역(Y 스테이션, 대기 구역)을 위에서 내려다보는 고정 카메라
const EXCHANGE_VIEW = { pos: [-3.6, 0.5, 7.0], target: [-3.6, 0.5, 0], fov: 42 };
const HOUSE_LAYER = 1; // 온실 뼈대. 위에서 볼 때 앞을 가려서 교환 카메라에는 그리지 않는다
const SPOT_LAYER = 2; // 수확 위치. 교환 카메라에는 그리지 않는다
const SPOT_Z = 0.86; // 딸기 줄기 높이 [m]
const SPOT_PX = 13;
const SPOT_COLORS = { ok: "#dc2626", fail: "#4b5563" };
const FOLLOW_OFFSET = new THREE.Vector3(-2.6, -2.8, 2.6);

export class FarmMap3D {
  constructor(container) {
    this.container = container;
    this.renderer = new THREE.WebGLRenderer({ antialias: true });
    this.renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
    this.renderer.shadowMap.enabled = true;
    container.prepend(this.renderer.domElement);

    this.scene = new THREE.Scene();
    this.scene.background = new THREE.Color(0x1a212b);
    this.scene.add(new THREE.HemisphereLight(0xffffff, 0x6b7a70, 1.9));
    const sun = new THREE.DirectionalLight(0xffffff, 2.0);
    sun.position.set(-5, -6, 12);
    sun.castShadow = true;
    sun.shadow.mapSize.set(2048, 2048);
    Object.assign(sun.shadow.camera, { left: -10, right: 10, top: 10, bottom: -10, near: 1, far: 30 });
    this.scene.add(sun);

    buildHouse(this.scene);
    buildWaitBay(this.scene);
    this.zones = buildFloorMarks(this.scene);
    this.robots = Object.fromEntries(Object.keys(ROBOTS).map((id) => [id, new Robot(this.scene, id)]));

    this.camera = new THREE.PerspectiveCamera(42, 1, 0.1, 80);
    this.camera.up.set(0, 0, 1); // OrbitControls 를 만들기 전에 정해야 한다
    this.camera.layers.enable(HOUSE_LAYER);
    this.camera.layers.enable(SPOT_LAYER);
    this.controls = new OrbitControls(this.camera, this.renderer.domElement);
    this.controls.maxPolarAngle = 86 * DEG; // 바닥 아래로 내려가지 않게
    this.controls.minDistance = 1.5;
    this.controls.maxDistance = 24;

    this.labels = [];
    this.exchange = null;
    this.spotLayer = new SpotLayer(this.scene);
    this.hovered = null;
    this.pointer = null; // 맵 위의 커서 자리 [px]. 맵 밖이면 null
    this.spotLabel = this.addLabel("", "map-label spot", () => this.hovered && new THREE.Vector3(this.hovered.x, this.hovered.y, SPOT_Z), "-170%");
    this.renderer.domElement.addEventListener("pointermove", (ev) => {
      this.hovered = this.spotLayer.group.visible ? this.spotLayer.nearest(ev.offsetX, ev.offsetY, this.camera, container) : null;
      if (this.hovered) this.spotLabel.textContent = this.hovered.text;
      this.pointer = { x: ev.offsetX, y: ev.offsetY, clientX: ev.clientX, clientY: ev.clientY };
      this.showLoads();
    });
    this.renderer.domElement.addEventListener("pointerleave", () => {
      this.hovered = null;
      this.pointer = null;
      this.showLoads();
    });
    for (const b of BEDS) this.addLabel(b.label, "map-label", () => new THREE.Vector3(b.x[1] + 0.35, b.y, b.top));
    this.addLabel(STATION.label, "map-label", () => new THREE.Vector3(...STATION.center, 0.95));
    this.robotLabels = {};
    for (const [id, info] of Object.entries(ROBOTS)) {
      const robot = this.robots[id];
      // 나란히 설 때 겹치지 않게 수확 로봇은 위에, 적재 로봇은 아래에 붙인다
      const above = id === "harvester";
      const position = () => (robot.root.visible ? robot.root.position.clone().setZ(above ? 1.25 : 0) : null);
      this.robotLabels[id] = [this.addRobotLabel(info, position, above ? "-100%" : "8px")];
    }

    this.ready = loadShapes().then((shapes) => {
      const house = shapeMesh(this.scene, shapes.house);
      house.material = new THREE.MeshBasicMaterial({ color: 0xb8c7d6, transparent: true, opacity: 0.35, depthWrite: false }); // 안쪽이 가려지지 않게
      house.castShadow = false;
      house.layers.set(HOUSE_LAYER);
      shapeMesh(this.scene, shapes.station);
      addBeds(this.scene, shapes.row);
      for (const r of Object.values(this.robots)) r.setShapes(shapes);
    });

    this.setView("iso");
    new ResizeObserver(() => this.resize()).observe(container);
    this.resize();
    this.last = performance.now();
    this.renderer.setAnimationLoop((t) => this.frame(t));
  }

  addLabel(text, className, position, shiftY = "-50%", view = this) {
    const el = document.createElement("div");
    el.className = className;
    el.textContent = text;
    view.container.append(el);
    view.labels.push({ el, position, shiftY });
    return el;
  }

  // 싣고 있는 딸기 수는 커서를 그 로봇이나 그 이름표에 올렸을 때만 보인다
  showLoads() {
    const { clientWidth: w, clientHeight: h } = this.container;
    const at = this.pointer;
    for (const [id, labels] of Object.entries(this.robotLabels)) {
      const root = this.robots[id].root;
      const p = at && root.visible ? root.position.clone().setZ(0.3).project(this.camera) : null;
      const onRobot = p && p.z < 1 && Math.hypot(((p.x + 1) / 2) * w - at.x, ((1 - p.y) / 2) * h - at.y) < HOVER_PX;
      const box = at && root.visible ? labels[0].el.getBoundingClientRect() : null; // labels[0]: 이 맵의 이름표
      const onLabel = box && at.clientX >= box.left && at.clientX <= box.right && at.clientY >= box.top && at.clientY <= box.bottom;
      for (const { load } of labels) load.hidden = !(onRobot || onLabel) || !load.textContent;
    }
  }

  addRobotLabel(info, position, shiftY, view = this) {
    const el = this.addLabel("", "map-label robot", position, shiftY, view);
    const name = document.createElement("span");
    const status = document.createElement("b");
    const load = document.createElement("span");
    load.className = "robot-load";
    load.hidden = true;
    el.append(status, name, load);
    el.style.borderColor = `#${info.color.toString(16).padStart(6, "0")}`;
    return { el, name, status, load };
  }

  // 같은 온실을 교환 구역 위에서 한 번 더 그린다
  addExchangeView(container) {
    const renderer = new THREE.WebGLRenderer({ antialias: true });
    renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
    renderer.shadowMap.enabled = true;
    container.prepend(renderer.domElement);
    const camera = new THREE.PerspectiveCamera(EXCHANGE_VIEW.fov, 1, 0.1, 80);
    camera.up.set(0, 1, 0);
    camera.position.set(...EXCHANGE_VIEW.pos);
    camera.lookAt(...EXCHANGE_VIEW.target);
    const view = (this.exchange = { container, renderer, camera, labels: [] });
    for (const id of ["front", "back"]) {
      const { root } = this.robots[id];
      // 상자를 옮기는 모습이 가려지지 않게 로봇의 북쪽에 붙인다
      const position = () => (root.visible ? root.position.clone().add(new THREE.Vector3(0, 0.5, 0)) : null);
      this.robotLabels[id].push(this.addRobotLabel(ROBOTS[id], position, "-100%", view));
    }
    new ResizeObserver(() => this.resize(view)).observe(container);
    this.resize(view);
  }

  // 로봇과 점을 뺀 온실을 바로 위에서 그린 그림의 주소. x, y: 그릴 범위 [m]
  async topPicture({ x, y }) {
    await this.ready;
    const camera = new THREE.OrthographicCamera((x[0] - x[1]) / 2, (x[1] - x[0]) / 2, (y[1] - y[0]) / 2, (y[0] - y[1]) / 2, 0.1, 40);
    camera.up.set(0, 1, 0);
    camera.position.set((x[0] + x[1]) / 2, (y[0] + y[1]) / 2, 20);
    camera.lookAt(camera.position.x, camera.position.y, 0);
    const moving = [...Object.values(this.robots).map((r) => r.root), ...this.zones];
    const shown = moving.map((o) => o.visible);
    const size = this.renderer.getSize(new THREE.Vector2());
    const ratio = this.renderer.getPixelRatio();
    for (const o of moving) o.visible = false;
    this.renderer.setPixelRatio(1);
    this.renderer.setSize((x[1] - x[0]) * 110, (y[1] - y[0]) * 110, false);
    this.renderer.render(this.scene, camera);
    const url = this.renderer.domElement.toDataURL("image/jpeg", 0.9); // 그린 직후에만 읽을 수 있다
    this.renderer.setPixelRatio(ratio);
    this.renderer.setSize(size.x, size.y, false);
    moving.forEach((o, i) => (o.visible = shown[i]));
    return url;
  }

  resize({ container, renderer, camera } = this) {
    const { clientWidth: w, clientHeight: h } = container;
    if (!w || !h) return;
    renderer.setSize(w, h);
    camera.aspect = w / h;
    camera.updateProjectionMatrix();
  }

  // spots: [{ x, y, failed, text }] (map 좌표)
  setSpots(spots) {
    this.hovered = null;
    this.spotLayer.set(spots);
  }

  setView(view) {
    this.follow = view === "follow";
    this.spotLayer.group.visible = view === "spots";
    this.container.classList.toggle("showing-spots", view === "spots");
    this.hovered = null;
    if (this.follow) {
      const p = this.robots.harvester.root.position;
      this.controls.target.set(p.x, p.y, 0.6);
      this.camera.position.copy(this.controls.target).add(FOLLOW_OFFSET);
    } else {
      this.camera.position.set(...VIEWS[view].pos);
      this.controls.target.set(...VIEWS[view].target);
    }
    this.controls.update();
  }

  // robots: { harvester, front, back }, 값은 { pose: {x, y, yaw[rad]} | null, source, full?, status?: {text, kind}, loaded?: {count} }
  update(robots) {
    for (const [id, r] of Object.entries(robots)) {
      this.robots[id].set(r);
      for (const { name, status, load } of this.robotLabels[id]) {
        name.textContent = ROBOTS[id].name + (r.source === "report" ? " (보고)" : "");
        status.textContent = r.status?.text ?? "";
        status.className = `robot-status ${r.status?.kind ?? ""}`;
        status.hidden = !r.status;
        load.textContent = r.loaded ? `딸기 ${r.loaded.count}개` : "";
      }
    }
    this.showLoads();
    const h = robots.harvester.pose;
    this.zones.forEach((mesh, i) => {
      const { x, y } = ZONES[i];
      const inside = h && h.x >= x[0] && h.x <= x[1] && h.y >= y[0] && h.y <= y[1];
      mesh.material.opacity = inside ? 0.55 : 0.22;
    });
  }

  frame(now) {
    const dt = Math.min(0.1, (now - this.last) / 1000);
    this.last = now;
    const k = 1 - Math.exp(-dt / SMOOTH_SEC);
    const hp = this.robots.harvester.root.position;
    const before = hp.clone();
    for (const r of Object.values(this.robots)) r.step(k);
    // 보고 있지 않은 화면은 그리지 않는다
    if (this.exchange?.container.clientWidth) this.draw(this.exchange);
    if (!this.container.clientWidth) return;
    if (this.follow) {
      const moved = hp.clone().sub(before);
      this.controls.target.add(moved);
      this.camera.position.add(moved);
    }
    const t = this.controls.target;
    const clamped = t.clone().clamp(new THREE.Vector3(-7, -5, 0), new THREE.Vector3(8, 5, 2));
    this.camera.position.add(clamped.clone().sub(t));
    t.copy(clamped);
    this.controls.update();
    this.draw(this);
  }

  draw({ container, renderer, camera, labels }) {
    renderer.render(this.scene, camera);
    const { clientWidth: w, clientHeight: h } = container;
    for (const { el, position, shiftY } of labels) {
      const p = position()?.project(camera);
      const visible = p && p.z < 1 && Math.abs(p.x) < 1.05 && Math.abs(p.y) < 1.05;
      el.style.display = visible ? "" : "none";
      if (visible) el.style.transform = `translate(-50%, ${shiftY}) translate(${((p.x + 1) / 2) * w}px, ${((1 - p.y) / 2) * h}px)`;
    }
  }
}
