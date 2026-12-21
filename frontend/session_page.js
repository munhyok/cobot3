// 다섯 번째 페이지: DB 에 남아 있는 세션 목록과 메모, 삭제 버튼.
// 메모는 백엔드가 지원하면(목록에 memo 가 있으면) DB 에, 아니면 이 브라우저에 저장한다.
// 삭제는 백엔드의 DELETE /api/v1/ui/sessions/{session_id} 에 맡긴다. 여러 곳에 나뉜 그 세션의 기록을 백엔드가 모두 지운다.

import { duration, sessionTime } from "./session_menu.js";

const READ_MS = 15000;
const DELETE_MS = 120000; // 사진까지 지우느라 오래 걸릴 수 있다
const MEMO_KEY = "session-memos"; // 브라우저에 저장한 메모 { 세션: 메모 }
const MEMO_LENGTH = 200;
const RUNNING_MS = 60000; // 로봇 기록이 이 안에 들어왔으면 돌고 있는 세션으로 본다. 기록은 17초까지 비기도 했다

const el = (tag, className, text = "") => Object.assign(document.createElement(tag), { className, textContent: text });
const nameOf = (id) => {
  const at = sessionTime(id);
  return at ? `${at.date} ${at.time} 세션` : id;
};

async function read(path) {
  const res = await fetch(`/api/v1/ui/${path}`, { cache: "no-store", signal: AbortSignal.timeout(READ_MS) });
  if (!res.ok) throw new Error(`HTTP ${res.status}`);
  return (await res.json()).data;
}

const localMemos = () => JSON.parse(localStorage.getItem(MEMO_KEY) ?? "{}");

function saveLocalMemo(id, memo) {
  const memos = localMemos();
  if (memo) memos[id] = memo;
  else delete memos[id];
  localStorage.setItem(MEMO_KEY, JSON.stringify(memos));
}

async function saveMemo({ session_id: id, memo: inDb }, memo) {
  if (inDb === undefined) return saveLocalMemo(id, memo);
  const res = await fetch(`/api/v1/ui/sessions/${encodeURIComponent(id)}`, {
    method: "PATCH",
    headers: { "Content-Type": "application/json" },
    body: JSON.stringify({ memo }),
    signal: AbortSignal.timeout(READ_MS),
  });
  if (!res.ok) throw new Error(`HTTP ${res.status}`);
  saveLocalMemo(id, ""); // DB 에 옮겨졌으니 예전에 이 브라우저에 적어 둔 것은 지운다
}

// 지우면 안 되는 세션. 가장 최근 세션만 돌고 있을 수 있다
async function readRunning() {
  const { session_id: id, robots } = await read("robots");
  return { id, running: !robots.length || robots.some((r) => r.age_ms < RUNNING_MS) };
}

export class SessionPage {
  // onDeleted(id): 세션을 DB 에서 지운 뒤
  constructor(root, { onDeleted }) {
    this.onDeleted = onDeleted;
    this.el = (name) => root.querySelector(`[data-sessions="${name}"]`);
    this.dialog = this.el("dialog");
    this.el("refresh").addEventListener("click", () => this.load());
    this.el("cancel").addEventListener("click", () => this.dialog.close());
    this.el("confirm").addEventListener("click", () => this.remove());
    this.dialog.addEventListener("cancel", (ev) => {
      if (this.busy) ev.preventDefault(); // 지우는 중에는 Esc 로 닫지 않는다
    });
  }

  setShown(shown) {
    this.shown = shown;
    if (!shown) return;
    this.note("");
    this.load();
  }

  note(text, kind = "") {
    this.el("note").textContent = text;
    this.el("note").className = `stat-note ${kind}`;
  }

  // 목록을 새로 읽는다. 읽었으면 세션들을 돌려준다
  async load() {
    const request = (this.request = {});
    if (!this.el("rows").childElementCount) this.message("불러오는 중입니다");
    try {
      await this.saving; // 방금 적은 메모를 저장한 뒤에 읽는다
      const [list, current] = await Promise.all([read("sessions"), readRunning()]);
      if (this.request !== request) return null;
      this.el("count").textContent = `${list.length}개`;
      if (list.length) this.el("rows").replaceChildren(...list.map((s) => this.row(s, current)));
      else this.message("저장된 세션이 없습니다");
      return list;
    } catch (_) {
      if (this.request !== request) return null;
      this.el("count").textContent = "";
      this.message("세션 목록을 읽지 못했습니다. DB 연결을 확인한 뒤 새로고침을 눌러 주세요");
      return null;
    }
  }

  message(text) {
    const cell = el("td", "session-empty", text);
    cell.colSpan = 7;
    const row = el("tr", "");
    row.append(cell);
    this.el("rows").replaceChildren(row);
  }

  row(session, current) {
    const { session_id: id, start_ms: start, end_ms: end, attempts, success } = session;
    const at = sessionTime(id);
    const locked = id === current.id && current.running;
    const button = el("button", "session-delete", locked ? "진행 중" : "삭제");
    button.disabled = locked;
    if (locked) button.title = "지금 돌고 있는 세션은 지울 수 없습니다";
    else button.setAttribute("aria-label", `${nameOf(id)} 삭제`);
    button.addEventListener("click", () => this.ask(session));
    const action = el("td", "");
    action.append(button);
    const row = el("tr", "");
    row.append(
      el("td", "start", at ? `${at.date} ${at.time}` : "-"),
      el("td", "name", id),
      this.memoCell(session),
      el("td", "", start === null ? "로봇 기록 없음" : duration(end - start)),
      el("td", "number", `${attempts}개`),
      el("td", "number", `${success}개`),
      action,
    );
    return row;
  }

  // 바로 적을 수 있는 메모 칸. Enter 를 누르거나 다른 곳을 누르면 저장하고, Esc 는 되돌린다
  memoCell(session) {
    const id = session.session_id;
    let saved = session.memo ?? localMemos()[id] ?? "";
    const input = el("input", "session-memo");
    Object.assign(input, { type: "text", value: saved, title: saved, maxLength: MEMO_LENGTH, placeholder: "메모 입력" });
    input.setAttribute("aria-label", `${nameOf(id)} 메모`);
    input.addEventListener("keydown", (ev) => {
      if (ev.isComposing) return; // 한글을 조합하는 중
      if (ev.key === "Escape") input.value = saved;
      if (ev.key === "Enter" || ev.key === "Escape") input.blur();
    });
    input.addEventListener("blur", () => {
      const memo = input.value.trim();
      input.value = memo;
      if (memo === saved) return;
      this.saving = saveMemo(session, memo).then(
        () => {
          saved = memo;
          input.title = memo;
          this.note(`${nameOf(id)}의 메모를 저장했습니다${session.memo === undefined ? " (이 브라우저에만)" : ""}`, "done");
        },
        () => this.note(`${nameOf(id)}의 메모를 저장하지 못했습니다`, "failed"), // 적은 글은 칸에 남겨 둔다
      );
    });
    const cell = el("td", "memo");
    cell.append(input);
    return cell;
  }

  ask({ session_id: id, attempts, success }) {
    this.target = id;
    this.el("target").textContent = nameOf(id);
    this.el("target-detail").textContent = `${id} · 수확 ${success} / 시도 ${attempts}`;
    this.setBusy(false);
    this.dialog.showModal();
    this.el("cancel").focus();
  }

  setBusy(busy) {
    this.busy = busy;
    this.el("confirm").disabled = busy;
    this.el("cancel").disabled = busy;
    this.el("confirm").textContent = busy ? "삭제하는 중입니다" : "DB에서 삭제";
  }

  async remove() {
    if (this.busy) return;
    const id = this.target;
    this.setBusy(true);
    const problem = await this.requestDelete(id);
    const list = await this.load();
    this.setBusy(false);
    this.dialog.close();
    const left = list?.some((s) => s.session_id === id);
    if (list && !left) {
      this.note(`${nameOf(id)}을 DB에서 삭제했습니다`, "done");
      saveLocalMemo(id, "");
      this.onDeleted(id);
    } else this.note(problem ?? (left ? "삭제 요청은 끝났지만 세션이 아직 남아 있습니다" : "삭제 요청은 끝났지만 목록을 읽지 못해 결과를 확인하지 못했습니다"), "failed");
  }

  // 문제가 있으면 그 설명을, 없으면 null 을 돌려준다
  async requestDelete(id) {
    try {
      const current = await readRunning(); // 목록을 연 뒤에 다시 돌기 시작했을 수 있다
      if (id === current.id && current.running) return "지금 돌고 있는 세션이라 삭제하지 않았습니다";
    } catch (_) {
      return "진행 중인 세션인지 확인하지 못해 삭제하지 않았습니다";
    }
    try {
      const res = await fetch(`/api/v1/ui/sessions/${encodeURIComponent(id)}`, { method: "DELETE", signal: AbortSignal.timeout(DELETE_MS) });
      if (res.ok) return null;
      if (res.status === 404 || res.status === 405) return "백엔드에 세션 삭제 기능이 아직 없어 삭제하지 못했습니다";
      if (res.status === 409) return "지금 돌고 있는 세션이라 삭제하지 않았습니다";
      return `삭제하지 못했습니다 (HTTP ${res.status})`;
    } catch (_) {
      return "삭제 결과를 받지 못했습니다. 잠시 뒤 새로고침해서 확인해 주세요";
    }
  }
}
