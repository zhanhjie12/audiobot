import { activeRobot, hasControl, state } from "../state.js";
import { $, esc, formatTime, num, statusLabel } from "../ui.js";

function renderLayers(robot) {
  const layers = robot?.state?.layers || {};
  const ordered = [
    ["01", layers.stem || {}, "ESP32-S3 脑干", "电机闭环、编码器、IMU 与看门狗"],
    ["02", layers.edge || {}, "树莓派 5 边缘端", "Agent、Safety Gate、ROS2 与 Nav2"],
    ["03", {
      ...(layers.cloud || {}),
      status: state.llm?.configured ? "ONLINE" : "FALLBACK",
      detail: state.llm?.configured ? state.llm.model : "离线规则引擎接管",
    }, "云端大模型", "自然语言理解与任务规划"],
  ];
  $("#layer-grid").innerHTML = ordered.map(([number, layer, name, detail]) => `
    <div class="layer-card"><div class="layer-number">${number}</div><div><h4>${esc(layer.name || name)}</h4><p>${esc(layer.detail || detail)}</p></div><span class="state-text ${esc(layer.status)}">${esc(statusLabel(layer.status))}</span></div>
  `).join("");
}

function renderActivity() {
  $("#activity-feed").innerHTML = state.events.length ? state.events.slice(0, 8).map((event) => `
    <div class="activity-item ${esc(event.severity || event.level || event.status || "")}">
      <i></i><div><b>${esc(event.event_type || event.kind || event.title || "SYSTEM")}</b><span>${esc(event.message || event.detail || "")}</span></div>
      <time>${esc(formatTime(event.created_at || event.updated_at))}</time>
    </div>
  `).join("") : '<div class="empty-state">暂无系统事件</div>';
  const ledger = state.ledger || {};
  $("#ledger-state").textContent = ledger.valid === false ? `审计链异常 #${ledger.broken_at}` : `审计有效 · ${Number(ledger.entries) || 0} 条`;
}

function renderSafetyPolicy(robot) {
  const safety = robot?.state?.safety || {};
  const form = $("#safety-policy-form");
  if (!form.dataset.dirty && !form.contains(document.activeElement)) {
    $("#speed-limit").value = Number(safety.speed_limit) || .25;
    $("#speed-limit-output").textContent = `${num(safety.speed_limit, 2, "0.25")} m/s`;
    $("#fence-enabled").checked = safety.fence_enabled !== false;
  }
  form.querySelector('button[type="submit"]').disabled = !robot;
  form.querySelector("[data-estop-reset]").disabled = !robot || !safety.estop_latched || !hasControl();
}

function renderLLM() {
  const configured = Boolean(state.llm?.configured);
  const chip = $("#llm-status");
  chip.textContent = configured ? "云模型在线" : "本地降级";
  chip.classList.toggle("online", configured);
  const form = $("#llm-config-form");
  if (!form.dataset.dirty && !form.contains(document.activeElement)) {
    if (state.llm?.base_url) form.elements.base_url.value = state.llm.base_url;
    if (state.llm?.model) form.elements.model.value = state.llm.model;
  }
}

export function renderSystem() {
  const robot = activeRobot();
  renderLayers(robot);
  renderActivity();
  renderSafetyPolicy(robot);
  renderLLM();
  const protocol = location.protocol === "https:" ? "wss:" : "ws:";
  $("#gateway-url").textContent = `${protocol}//${location.host}/ws/robot/{robot_id}`;
}
