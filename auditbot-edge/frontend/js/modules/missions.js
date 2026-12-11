import { activeMission, activeRobot, currentRobotMission, state } from "../state.js";
import { $, esc, finiteNumber, formatTime, statusLabel } from "../ui.js";

const TERMINAL = new Set(["COMPLETED", "FAILED", "REJECTED", "CANCELLED", "STOPPED", "INTERRUPTED"]);

export function gateMarkup(checks = []) {
  return checks.length ? checks.map((item) => `
    <div class="gate-check ${item.passed ? "" : "fail"}">
      <i>${item.passed ? "✓" : "!"}</i>
      <div><b>${esc(item.label)}</b><small>${esc(item.detail)}</small></div>
    </div>
  `).join("") : '<div class="empty-state">尚未产生安全检查记录</div>';
}

function selectedRobotTask() {
  const robot = activeRobot();
  const selected = activeMission();
  if (selected && selected.robot_id === robot?.id) return selected;
  return currentRobotMission();
}

function resultDetail(task) {
  if (!task) return "";
  if (typeof task.result === "string") return task.result;
  return task.result?.detail || task.detail || "";
}

function reportMarkup(report) {
  if (!report || typeof report !== "object") return "";
  const objects = Array.isArray(report.objects) ? report.objects : [];
  const objectMarkup = objects.length
    ? `<div class="report-objects">${objects.map((item) => {
      const confidence = finiteNumber(item.confidence);
      const confirmed = typeof item.confirmed === "boolean" ? item.confirmed : Number.isFinite(confidence) && confidence >= .6;
      const confidenceText = Number.isFinite(confidence) ? ` ${Math.round(Math.max(0, Math.min(1, confidence)) * 100)}%` : "";
      return `<span>${confirmed ? "已确认" : "待复核"} · ${esc(item.name || item.label || item.class || "目标")}${confidenceText}</span>`;
    }).join("")}</div>`
    : "";
  return `<div class="mission-report"><small>边缘巡检报告</small><p>${esc(report.summary || "巡检报告已返回")}</p>${objectMarkup}</div>`;
}

export function renderMissions() {
  const robot = activeRobot();
  const tasks = state.tasks.filter((task) => task.robot_id === robot?.id);
  const task = selectedRobotTask();
  $("#mission-count").textContent = `${tasks.length} 项`;

  if (!task) {
    $("#mission-execution").innerHTML = '<div class="empty-state">尚无任务。请在 Agent 控制区输入指令。</div>';
    $("#current-plan").innerHTML = "";
    $("#recent-missions").innerHTML = "";
    $("#gate-checks").innerHTML = state.lastRejectedGate?.checks?.length
      ? gateMarkup(state.lastRejectedGate.checks)
      : '<div class="empty-state">尚未执行需要 Gate 的任务</div>';
    return;
  }

  const progress = Math.max(0, Math.min(100, Number(task.progress) || 0));
  const terminal = TERMINAL.has(task.status);
  const detail = resultDetail(task);
  $("#mission-execution").innerHTML = `
    <div class="mission-execution">
      <div class="mission-title-row"><h3>${esc(task.title)}</h3><span class="status-chip ${esc(task.status)}">${esc(statusLabel(task.status))}</span></div>
      <p>${esc(task.request_text || task.detail || "任务已创建")}</p>
      <div class="mission-meta"><span>进度 <b>${Math.round(progress)}%</b></span><span>来源 <b>${esc(task.source || "operator")}</b></span><span>更新 <b>${esc(formatTime(task.updated_at))}</b></span></div>
      <div class="progress-track"><i style="width:${progress}%"></i></div>
    </div>
  `;

  const steps = task.plan || [];
  const planMarkup = steps.length
    ? steps.map((step) => `<div class="plan-step ${["FAILED","REJECTED","CANCELLED","STOPPED","INTERRUPTED"].includes(step.status) ? "failed" : ""}"><b>${esc(step.step)}</b><span>${esc(step.label || step.skill)}</span><small>${esc(statusLabel(step.status))}</small></div>`).join("")
    : '<div class="plan-empty">该任务没有结构化计划</div>';
  const failedTerminal = terminal && task.status !== "COMPLETED";
  const finalMarkup = terminal || detail ? `
    <div class="mission-final ${failedTerminal ? "fail" : ""}">
      <strong>${task.status === "COMPLETED" ? "执行完成" : failedTerminal ? statusLabel(task.status) : "执行进度"}</strong> · ${esc(detail || "执行器已返回终态")}
    </div>
  ` : "";
  // The executor persists a report on the task result. Falling back to the
  // robot's latest report here can attach an older inspection to a newer task.
  const report = task.result?.report;
  $("#current-plan").innerHTML = planMarkup + finalMarkup + reportMarkup(report);

  $("#gate-checks").innerHTML = gateMarkup((state.lastRejectedGate || task.gate)?.checks || []);
  $("#recent-missions").innerHTML = tasks.slice(0, 6).map((item) => `
    <button type="button" class="${item.id === task.id ? "active" : ""}" data-mission-id="${esc(item.id)}" title="${esc(item.title)}">
      ${esc(statusLabel(item.status))} · ${esc(item.title)}
    </button>
  `).join("");
}
