// 수확 결과 원그래프. 조각이나 표의 줄에 마우스를 올리면 가운데에 그 값을 크게 보여준다.

const SLICES = [
  { key: "r90", label: "숙도 90" },
  { key: "r80", label: "숙도 80" },
  { key: "r70", label: "숙도 70" },
  { key: "unknown", label: "숙도 미확인", optional: true },
  { key: "failed", label: "수확 실패" },
];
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
    const body = root.querySelector("tbody");
    for (const { key, label } of SLICES) {
      const tr = document.createElement("tr");
      tr.innerHTML = `<th scope="row"><i class="donut-key ${key}"></i>${label}</th><td></td><td></td>`;
      this.bindHover(tr, key);
      body.append(tr);
      this.rows[key] = tr;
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
    let angle = 0;
    for (const { key, optional } of SLICES) {
      const n = data?.[key] ?? 0;
      const [, count, share] = this.rows[key].children;
      count.textContent = data ? n : "-";
      share.textContent = data ? percent(n, total) : "-";
      this.rows[key].hidden = Boolean(optional) && n === 0;
      if (n === 0) continue;
      const next = angle + (n / total) * 2 * Math.PI;
      this.bindHover(this.addArc(key, angle, next), key);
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
    const slice = SLICES.find((s) => s.key === key);
    const d = this.data;
    this.label.textContent = slice && d ? slice.label : "수확 시도";
    this.value.textContent = d ? (slice ? d[key] : d.attempts) : "-";
    this.sub.textContent = d ? (slice ? percent(d[key], d.attempts) : `성공 ${d.success} · 실패 ${d.failed}`) : "";
    for (const path of this.svg.children) path.classList.toggle("dim", Boolean(slice) && !path.classList.contains(key));
    for (const [k, tr] of Object.entries(this.rows)) tr.classList.toggle("active", k === key);
  }
}
