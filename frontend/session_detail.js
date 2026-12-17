// 통계 페이지에서 고른 세션 하나의 정보: 성공률과 실패율, 수확한 딸기의 숙도 비율, 실패 원인 비율

import { sessionTime } from "./session_menu.js";

export const GRADES = [
  { key: "r90", label: "숙도 90" },
  { key: "r80", label: "숙도 80" },
  { key: "r70", label: "숙도 70" },
];
const percent = (n, total) => (total > 0 ? `${((n / total) * 100).toFixed(1)}%` : "-");

function el(tag, className, ...children) {
  const node = document.createElement(tag);
  node.className = className;
  node.append(...children);
  return node;
}

const rateBox = (kind, label, n, total) => el("div", `rate-box ${kind}`, el("span", "", label), el("strong", "", percent(n, total)), el("span", "", `${n}개`));

function shareRow(keyClass, label, n, total) {
  const fill = el("i", keyClass);
  fill.style.width = `${total > 0 ? (n / total) * 100 : 0}%`;
  return el("div", "share-row", el("span", "", label), el("div", "share-bar", fill), el("span", "", `${n}개`), el("b", "", percent(n, total)));
}

function section(title, basis, body) {
  return el("section", "detail-section", el("h3", "", title, el("small", "", basis)), ...(typeof body === "string" ? [el("p", "detail-message", body)] : body));
}

export class SessionDetail {
  constructor(root, onClose) {
    this.root = root;
    this.onClose = onClose;
  }

  // grades: { r90, r80, r70 },  reasons: [{ key, label, count }].  아직 모르면 글로 된 안내를 받는다
  render({ id, attempts, success, failed }, grades, reasons) {
    const at = sessionTime(id);
    const close = el("button", "detail-close", "✕");
    close.setAttribute("aria-label", "세션 정보 닫기");
    close.addEventListener("click", this.onClose);
    const head = el("div", "detail-head", el("div", "", el("h2", "", at ? `${at.date} ${at.time} 세션` : id), el("p", "", `수확 시도 ${attempts}개`)), close);
    head.title = id;
    const gradeRows = typeof grades === "string" ? grades : GRADES.map(({ key, label }) => shareRow(`donut-key ${key}`, label, grades[key], success));
    const reasonRows = typeof reasons === "string" ? reasons : reasons.map(({ key, label, count }) => shareRow(`stat-${key}`, label, count, failed));
    this.root.replaceChildren(
      head,
      el("div", "rate-boxes", rateBox("ok", "성공률", success, attempts), rateBox("fail", "실패율", failed, attempts)),
      section("숙도 비율", `성공 ${success}개 기준`, success ? gradeRows : "수확에 성공한 딸기가 없습니다"),
      section("실패 원인 비율", `실패 ${failed}개 기준`, failed ? reasonRows : "실패한 딸기가 없습니다"),
    );
  }
}
