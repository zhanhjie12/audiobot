import { activeRobot, state, telemetryStale } from "../state.js";
import { $, esc, finiteNumber, formatTime, num, statusLabel } from "../ui.js";

function goodStatus(value) {
  return ["GOOD", "READY", "OK", "ONLINE", "ARMED", "ACTIVE"].includes(String(value || "").toUpperCase());
}

function liveChecks(robot) {
  if (!robot) return [];
  const s = robot.state || {};
  const layers = s.layers || {};
  const battery = finiteNumber(s.battery);
  const obstacle = finiteNumber(s.nearest_obstacle);
  return [
    { id: "connection", label: "设备连接", passed: Boolean(s.connected) && !telemetryStale(robot), value: telemetryStale(robot) ? "遥测过期" : "在线" },
    { id: "localization", label: "定位", passed: goodStatus(s.health?.localization), value: statusLabel(s.health?.localization) },
    { id: "navigation", label: "导航", passed: goodStatus(s.health?.navigation), value: statusLabel(s.health?.navigation) },
    { id: "sensors", label: "传感器", passed: goodStatus(s.health?.sensors), value: statusLabel(s.health?.sensors) },
    { id: "safety", label: "安全门", passed: !s.safety?.estop_latched && goodStatus(s.safety?.gate_state), value: s.safety?.estop_latched ? "急停锁存" : statusLabel(s.safety?.gate_state) },
    { id: "stem", label: "ESP32-S3", passed: goodStatus(layers.stem?.status), value: statusLabel(layers.stem?.status) },
    { id: "battery", label: "电池", passed: Number.isFinite(battery) && battery >= 15, value: Number.isFinite(battery) ? `${num(battery, 0)}%` : "未知" },
    { id: "obstacle", label: "障碍距离", passed: !Number.isFinite(obstacle) || obstacle >= .35, value: Number.isFinite(obstacle) ? `${num(obstacle, 2)} m` : "未知" },
  ];
}

function currentDiagnosis(robot) {
  const stored = state.lastDiagnosis;
  const checks = liveChecks(robot);
  const failed = checks.filter((item) => !item.passed);
  const critical = failed.some((item) => ["connection", "safety", "localization"].includes(item.id));
  const live = {
    robot_id: robot?.id,
    level: critical ? "critical" : failed.length ? "warning" : "ok",
    summary: !robot ? "未发现可检测的小车" : critical ? "关键状态异常，禁止运动任务" : failed.length ? "存在需要关注的状态" : "状态正常，可以提交任务",
    checks,
    checked_at: robot?.state?.last_seen || null,
    source: "live-telemetry",
  };
  if (stored?.robot_id !== robot?.id) return live;
  // Never keep showing an older "safe" diagnosis after live telemetry has
  // entered a critical state (disconnect, lost localization, or locked Gate).
  if (live.level === "critical" && stored.level !== "critical") return live;
  return stored;
}

function renderAgentSelect() {
  const select = $("#agent-select");
  select.innerHTML = state.agents.length
    ? state.agents.map((agent) => `<option value="${esc(agent.id)}" ${agent.enabled ? "" : "disabled"}>${esc(agent.name)}${agent.enabled ? "" : "（已停用）"}</option>`).join("")
    : '<option value="">暂无可用 Agent</option>';
  select.value = state.activeAgentId || "";
}

function renderDiagnosis(robot) {
  const diagnosis = currentDiagnosis(robot);
  const levelClass = diagnosis.level === "critical" ? "danger" : diagnosis.level === "warning" ? "warn" : "";
  const label = diagnosis.level === "critical" ? "禁止执行" : diagnosis.level === "warning" ? "需要关注" : "可以执行";
  const checkedAt = diagnosis.checked_at ? formatTime(diagnosis.checked_at) : "未检测";
  $("#agent-inspection-summary").className = `inspection-summary ${levelClass}`;
  $("#agent-inspection-summary").innerHTML = `
    <div class="summary-line"><i class="verdict-dot"></i><b>Agent 结论：${esc(label)}</b><small>${esc(checkedAt)}</small></div>
    <small>${esc(diagnosis.summary || "等待检测")}</small>
  `;
  $("#agent-health-grid").innerHTML = (diagnosis.checks || []).slice(0, 6).map((item) => `
    <div class="health-chip ${item.passed ? "" : diagnosis.level === "critical" ? "fail" : "warn"}">
      <span>${esc(item.label || item.id)}</span><b>${esc(item.value || item.detail || (item.passed ? "正常" : "异常"))}</b>
    </div>
  `).join("") || '<div class="empty-state">暂无检测数据</div>';
}

function renderResult() {
  const result = state.lastAgentResult;
  if (!result) {
    $("#agent-result").className = "agent-result";
    $("#agent-result").innerHTML = '<div class="result-head"><b>Agent 返回</b><span>等待指令</span></div><p>指令解析结果会显示在这里，执行终态会同步到下方任务面板。</p>';
    return;
  }
  const task = result.missionId ? state.tasks.find((item) => item.id === result.missionId) : null;
  const taskDetail = task && (task.result?.detail || task.detail);
  const taskFailed = task && ["FAILED", "REJECTED", "CANCELLED", "STOPPED", "INTERRUPTED"].includes(task.status);
  const taskRunning = task && ["RUNNING", "PENDING_ACK"].includes(task.status);
  const tone = result.status === "error" || taskFailed ? "error" : result.status === "pending" || taskRunning ? "pending" : "success";
  const heading = tone === "pending" ? "任务正在执行" : tone === "error" ? "任务拒绝或失败" : "Agent 已返回";
  $("#agent-result").className = `agent-result ${tone}`;
  $("#agent-result").innerHTML = `
    <div class="result-head"><b>${heading}</b><span>${esc(result.model || result.source || "")} · ${esc(formatTime(result.at))}</span></div>
    <p>${esc(result.text || "等待响应")}</p>
    ${result.missionId ? `<p>关联任务：<b>${esc(result.missionId)}</b>${task ? ` · ${esc(statusLabel(task.status))} ${Math.round(Number(task.progress) || 0)}%` : ""}</p>` : ""}
    ${taskDetail ? `<p>执行器返回：${esc(taskDetail)}</p>` : ""}
  `;
}

export function renderAgents() {
  const robot = activeRobot();
  renderAgentSelect();
  renderDiagnosis(robot);
  renderResult();
  $("#active-model").textContent = state.llm?.configured ? (state.llm.model || "CLOUD LLM") : "LOCAL RULES";
  $("#agent-inspect-btn").disabled = !robot || state.diagnosisPending;
  $("#agent-inspect-btn").querySelector("span").textContent = state.diagnosisPending ? "Agent 检测中…" : "运行 Agent 检测";
  $("#agent-select").disabled = state.commandPending || state.diagnosisPending || !state.agents.some((item) => item.enabled);
}
