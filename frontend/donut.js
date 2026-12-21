// 수확 결과 원그래프. 조각이나 아래 줄에 마우스를 올리면 가운데에 그 값을 크게 보여준다.

const SLICES = [
  { key: "r90", label: "숙도 90" },
  { key: "r80", label: "숙도 80" },
  { key: "r70", label: "숙도 70" },
  { key: "unknown" }, // 숙도 기록이 없는 성공. 따로 적지 않고 성공 개수에만 넣는다
  { key: "failed", label: "수확 실패" },
];
// 성공과 실패를 각각 틀로 묶고, 성공 틀 안에 숙도별로 나눈 값을 둔다. 비율은 모두 시도 전체 기준이다
const SUCCESS = { key: "success", label: "수확 성공", parts: ["r90", "r80", "r70", "unknown"] };
const [R90, R80, R70, , FAILED] = SLICES;
const GROUPS = [[SUCCESS, R90, R80, R70], [FAILED]]; // 틀마다 첫 줄이 합계
const ROWS = GROUPS.flat();
const SIZE = 200;
const OUTER = 96;
const INNER = 62;
const NS = "http://www.w3.org/2000/svg";

function arcPath(a0, a1) {
  const p = (r, a) => `${(r * Math.sin(a)).toFixed(3)} ${(-r * Math.cos(a)).toFixed(3)}`;
  if (a1 - a0 > 2 * Math.PI - 1e-6) {
    const ring = (r, sweep) => `M0 ${-r} A${r} ${r} 0 1 ${sweep} 0 ${r} A${r} ${r} 0 1 ${sweep} 0 ${-r} Z`;
    return `${ring(OUTER, 1)} ${ring(INNER, 0)}`;
  }
  const large = a1 - a0 > Math.PI ? 1 : 0;
  return `M${p(OUTER, a0)} A${OUTER} ${OUTER} 0 ${large} 1 ${p(OUTER, a1)} L${p(INNER, a1)} A${INNER} ${INNER} 0 ${large} 0 ${p(INNER, a0)} Z`;
}

const percent = (n, total) => (total > 0 ? `${((n / total) * 100).toFixed(1)}%` : "-");

export class Donut {
  constructor(root) {
    this.svg = root.querySelector("svg");
    this.svg.setAttribute("viewBox", `${-SIZE / 2} ${-SIZE / 2} ${SIZE} ${SIZE}`);
    this.label = root.querySelector(".donut-label");
    this.value = root.querySelector(".donut-value");
    this.sub = root.querySelector(".donut-sub");
    this.note = root.querySelector(".donut-note");
    this.rows = {};
    for (const group of GROUPS) {
      const box = document.createElement("div");
      box.className = `result-group ${group[0].key}`;
      group.forEach(({ key, label }, i) => {
        const row = document.createElement("div");
        row.className = i === 0 ? "result-row main" : "result-row";
        row.innerHTML = `<span><i class="donut-key ${key}"></i>${label}</span><span></span><span></span>`;
        this.bindHover(row, key);
        box.append(row);
        this.rows[key] = row;
      });
      root.querySelector(".result-table").append(box);
    }
  }

  bindHover(el, key) {
    el.addEventListener("pointerenter", () => this.focus(key));
    el.addEventListener("pointerleave", () => this.focus(null));
  }

  // data: { attempts, success, failed, r70, r80, r90, unknown } | null,  note: 안내 문구
  render(data, note) {
    const state = JSON.stringify([data, note]);
    if (state === this.state) return;
    this.state = state;
    this.data = data;
    this.note.textContent = note;
    this.note.hidden = !note;

    const total = data?.attempts ?? 0;
    this.svg.replaceChildren();
    if (total === 0) this.addArc("empty", 0, 2 * Math.PI);
    for (const { key } of ROWS) {
      const n = data?.[key] ?? 0;
      const [, count, share] = this.rows[key].children;
      count.textContent = data ? `${n}개` : "-";
      share.textContent = data ? percent(n, total) : "-";
    }
    let angle = 0;
    for (const { key } of SLICES) {
      const n = data?.[key] ?? 0;
      if (n === 0) continue;
      const next = angle + (n / total) * 2 * Math.PI;
      this.bindHover(this.addArc(key, angle, next), key === "unknown" ? "success" : key);
      angle = next;
    }
    this.focus(null);
  }

  addArc(key, a0, a1) {
    const path = document.createElementNS(NS, "path");
    path.setAttribute("d", arcPath(a0, a1));
    path.setAttribute("class", `donut-arc ${key}`);
    this.svg.append(path);
    return path;
  }

  focus(key) {
    const slice = ROWS.find((s) => s.key === key);
    const parts = slice?.parts ?? [key];
    const d = this.data;
    this.label.textContent = slice && d ? slice.label : "수확 시도";
    this.value.textContent = d ? (slice ? d[key] : d.attempts) : "-";
    this.sub.textContent = d ? (slice ? percent(d[key], d.attempts) : `성공 ${d.success} · 실패 ${d.failed}`) : "";
    for (const path of this.svg.children) path.classList.toggle("dim", Boolean(slice) && !parts.some((p) => path.classList.contains(p)));
    for (const [k, row] of Object.entries(this.rows)) row.classList.toggle("active", k === key);
  }
}
