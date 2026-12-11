export const $ = (selector, root = document) => root.querySelector(selector);
export const $$ = (selector, root = document) => [...root.querySelectorAll(selector)];

export function esc(value) {
  return String(value ?? "").replace(/[&<>'"]/g, (char) => ({
    "&": "&amp;", "<": "&lt;", ">": "&gt;", "'": "&#39;", '"': "&quot;",
  })[char]);
}

export function icon(name) {
  return `<svg aria-hidden="true"><use href="#i-${esc(name)}"/></svg>`;
}

export function num(value, digits = 1, fallback = "—") {
  const parsed = finiteNumber(value);
  return Number.isFinite(parsed) ? parsed.toFixed(digits) : fallback;
}

// JSON null means "not measured" in the robot protocol. Number(null) is 0,
// which would otherwise turn an unknown battery/obstacle reading into a real
// zero and display a false alarm.
export function finiteNumber(value) {
  if (value === null || value === undefined || value === "") return Number.NaN;
  const parsed = Number(value);
  return Number.isFinite(parsed) ? parsed : Number.NaN;
}

export function formatTime(value, withDate = false) {
  if (!value) return "—";
  const date = new Date(value);
  if (Number.isNaN(date.valueOf())) return "—";
  return new Intl.DateTimeFormat("zh-CN", withDate
    ? { month: "2-digit", day: "2-digit", hour: "2-digit", minute: "2-digit", second: "2-digit" }
    : { hour: "2-digit", minute: "2-digit", second: "2-digit" }).format(date);
}

export function statusLabel(value) {
  return ({
    IDLE: "待命", EXPLORATION: "探索中", NAVIGATION: "导航中", INSPECTION: "巡检中", FINISH: "已完成",
    EMERGENCY_STOP: "急停锁存", OFFLINE: "离线", RUNNING: "执行中", PENDING_ACK: "等待回执",
    COMPLETED: "已完成", FAILED: "失败", STOPPED: "已停止", INTERRUPTED: "已中断",
    REJECTED: "已拒绝", CANCELLED: "已取消", ONLINE: "在线", FALLBACK: "本地降级",
  })[value] || value || "未知";
}

export function toast(message, type = "info") {
  const node = document.createElement("div");
  node.className = `toast${type === "error" ? " error" : ""}`;
  node.textContent = message;
  $("#toast-region").appendChild(node);
  setTimeout(() => node.remove(), 4200);
}

export function appendChat(role, text, meta = "") {
  const log = $("#chat-log");
  const node = document.createElement("div");
  node.className = `chat-message ${role}`;
  node.innerHTML = `<small>${role === "user" ? "YOU" : `EDGE AGENT${meta ? ` · ${esc(meta)}` : ""}`}</small><br><p>${esc(text)}</p>`;
  log.appendChild(node);
  while (log.children.length > 20) log.removeChild(log.firstElementChild);
  log.scrollTop = log.scrollHeight;
}

export function linePoints(values, maxValue, width = 760, height = 160) {
  return values.map((value, index) => {
    const x = index / Math.max(1, values.length - 1) * width;
    const normalized = Math.max(0, Math.min(maxValue, Number(value) || 0));
    const y = height - normalized / maxValue * 130;
    return `${x.toFixed(1)},${y.toFixed(1)}`;
  }).join(" ");
}
