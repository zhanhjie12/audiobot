import { api, openPlatformSocket } from "./api.js";
import {
  activeAgent, activeLease, activeRobot, applySnapshot, hasControl, state,
  telemetryAgeSeconds, telemetryStale,
} from "./state.js";
import { $, $$, appendChat, esc, toast } from "./ui.js";
import { renderCockpit } from "./modules/cockpit.js";
import { renderAgents } from "./modules/agents.js";
import { renderMissions } from "./modules/missions.js";
import { renderSystem } from "./modules/system.js";

function updateRobotSelect() {
  const select = $("#active-robot-select");
  const previous = select.value;
  select.innerHTML = state.robots.length
    ? state.robots.map((robot) => `<option value="${esc(robot.id)}">${esc(robot.name)}</option>`).join("")
    : '<option value="">暂无机器人</option>';
  select.value = state.activeRobotId || previous || "";
}

function renderGlobal() {
  const robot = activeRobot();
  updateRobotSelect();

  const platform = $("#platform-link");
  platform.classList.toggle("online", state.platformOnline);
  platform.querySelector("span").textContent = state.platformOnline ? "平台实时连接" : "平台重连中";

  const age = telemetryAgeSeconds(robot);
  const stale = telemetryStale(robot);
  $("#telemetry-age").textContent = robot && Number.isFinite(age) ? `遥测 ${age < 1 ? "刚刚" : `${Math.floor(age)}s 前`}` : "遥测 —";
  $("#telemetry-age").classList.toggle("stale", stale);
  $("#offline-banner").classList.toggle("hidden", !robot || !stale);
  $("#robot-mode").textContent = robot ? (robot.simulated ? "数字孪生" : "真实小车") : "—";
  $("#robot-mode").className = `mode-badge ${robot?.simulated ? "twin" : "real"}`;

  const lease = activeLease();
  const leaseButton = $("#control-lease");
  const mine = hasControl();
  leaseButton.className = `control-lease ${mine ? "mine" : lease ? "readonly" : ""}`;
  leaseButton.querySelector("span").textContent = mine ? "本页面控制" : lease ? `${lease.holder_name} 控制中` : "申请控制权";
  leaseButton.disabled = !robot;

  const safety = robot?.state?.safety || {};
  const latched = Boolean(safety.estop_latched);
  const safetyBox = $("#safety-state");
  safetyBox.classList.toggle("locked", latched || stale);
  safetyBox.querySelector("strong").textContent = !robot
    ? "等待设备"
    : latched
      ? "急停已锁存"
      : stale
        ? "遥测已过期"
        : `${safety.gate_state || "ARMED"} · ${Number(safety.speed_limit || .25).toFixed(2)} m/s`;

  const commandLocked = !robot || !activeAgent() || !mine || state.commandPending;
  $$("[data-prompt]").forEach((button) => { button.disabled = commandLocked; });
  $("#mission-input").disabled = commandLocked;
  $("#mission-input-form").querySelector('button[type="submit"]').disabled = commandLocked;
  $("#voice-input").disabled = commandLocked;

  // Emergency stop is independent from the ordinary Agent request pipeline and control lease.
  $$("[data-estop]").forEach((button) => { button.disabled = !robot || state.estopPending || latched; });
}

function renderAll() {
  renderGlobal();
  renderCockpit();
  renderAgents();
  renderMissions();
  renderSystem();
}

async function refresh({ selectNewestMission = false } = {}) {
  const data = await api.overview();
  applySnapshot(data);
  if (selectNewestMission) {
    state.activeMissionId = state.tasks.find((task) => task.robot_id === state.activeRobotId)?.id || null;
  }
  renderAll();
}

async function runAction(action, { selectNewestMission = false } = {}) {
  if (state.commandPending) throw new Error("已有 Agent 请求正在处理");
  state.commandPending = true;
  renderAll();
  try {
    const result = await action();
    await refresh({ selectNewestMission });
    return result;
  } catch (error) {
    if (error.payload?.detail?.gate) state.lastRejectedGate = error.payload.detail.gate;
    if (error.payload?.detail?.lease && state.activeRobotId) {
      state.leases[state.activeRobotId] = error.payload.detail.lease;
    }
    renderAll();
    throw error;
  } finally {
    state.commandPending = false;
    renderAll();
  }
}

function missionIdFromResult(result) {
  return result?.mission_id
    || result?.actions?.find((item) => item.task_id)?.task_id
    || null;
}

async function sendInstruction(message) {
  const text = String(message || "").trim();
  const robot = activeRobot();
  const agent = activeAgent();
  if (!text || !robot) return;
  if (state.commandPending) return toast("上一条指令仍在处理中", "error");
  if (!agent) return toast("请先启用并选择一个 Agent", "error");
  if (!hasControl()) return toast("当前页面没有小车控制权，请先申请控制", "error");

  state.lastRejectedGate = null;
  appendChat("user", text);
  $("#mission-input").value = "";
  const emergencySequence = state.emergencySequence;
  state.lastAgentResult = { status: "pending", text: "正在解析指令并执行安全检查…", at: new Date().toISOString(), source: agent.name };
  renderAll();
  try {
    const result = await runAction(
      () => api.chat({ message: text, robot_id: robot.id, agent_id: agent.id, client_id: state.clientId }),
      { selectNewestMission: true },
    );
    const missionId = missionIdFromResult(result);
    if (missionId) state.activeMissionId = missionId;
    if (state.emergencySequence !== emergencySequence) {
      state.lastAgentResult = {
        status: "error",
        text: "该指令在处理期间被紧急停车中断。",
        at: new Date().toISOString(),
        source: "EMERGENCY STOP",
        missionId,
      };
      appendChat("agent", "该指令已被紧急停车中断。", "SAFETY");
      renderAll();
      return;
    }
    state.lastAgentResult = {
      status: "success",
      text: result.reply || "Agent 已处理该指令。",
      at: new Date().toISOString(),
      source: result.source,
      model: result.model,
      missionId,
    };
    appendChat("agent", result.reply || "指令已处理。", result.model);
    if (result.notice) toast(result.notice, "error");
    renderAll();
  } catch (error) {
    state.lastAgentResult = {
      status: "error",
      text: error.message,
      at: new Date().toISOString(),
      source: error.status === 409 ? "SAFETY GATE" : "AGENT",
    };
    appendChat("agent", `任务未执行：${error.message}`, error.status === 409 ? "GATE" : "ERROR");
    toast(error.message, "error");
    renderAll();
  } finally {
    if (!$("#mission-input").disabled) $("#mission-input").focus();
  }
}

async function diagnoseRobot() {
  const robot = activeRobot();
  const agent = activeAgent();
  if (!robot || state.diagnosisPending) return;
  state.diagnosisPending = true;
  state.lastAgentResult = { status: "pending", text: "正在读取连接、定位、传感器和安全门状态…", at: new Date().toISOString(), source: agent?.name || "Agent" };
  appendChat("user", "运行小车状态检测");
  renderAll();
  try {
    const diagnosis = await api.diagnose(robot.id, agent?.id || "ops-agent");
    state.lastDiagnosis = diagnosis;
    const recommendations = diagnosis.recommendations?.length ? ` 建议：${diagnosis.recommendations.join("；")}` : "";
    const text = `${diagnosis.summary}${recommendations}`;
    state.lastAgentResult = { status: diagnosis.level === "critical" ? "error" : "success", text, at: diagnosis.checked_at, source: diagnosis.agent_name || "EDGE AGENT" };
    appendChat("agent", text, diagnosis.agent_name || "DIAGNOSIS");
    toast(diagnosis.level === "critical" ? "检测发现关键异常" : "Agent 检测完成", diagnosis.level === "critical" ? "error" : "info");
  } catch (error) {
    state.lastAgentResult = { status: "error", text: error.message, at: new Date().toISOString(), source: "DIAGNOSIS" };
    appendChat("agent", `检测失败：${error.message}`, "DIAGNOSIS");
    toast(error.message, "error");
  } finally {
    state.diagnosisPending = false;
    renderAll();
  }
}

async function emergencyStop(robotId = state.activeRobotId) {
  if (!robotId || state.estopPending) return;
  state.emergencySequence += 1;
  state.estopPending = true;
  renderGlobal();
  try {
    const result = await api.estop(robotId);
    await refresh({ selectNewestMission: true });
    state.lastAgentResult = {
      status: result.ok ? "success" : "error",
      text: result.ok ? "急停已经锁存，底盘速度归零。" : "平台已锁存急停，但真实 Gateway 尚未确认。",
      at: new Date().toISOString(),
      source: "EMERGENCY STOP",
    };
    toast(state.lastAgentResult.text, result.ok ? "info" : "error");
  } catch (error) {
    toast(error.message, "error");
  } finally {
    state.estopPending = false;
    renderAll();
  }
}

async function resetEstop() {
  if (!state.activeRobotId || state.commandPending) return;
  try {
    const result = await runAction(() => api.resetEstop(state.activeRobotId, {
      client_id: state.clientId,
      holder_name: "Web Operator",
      ttl_s: 30,
    }));
    toast(result.ok ? "急停已人工复位" : "复位请求未获得 Gateway 确认", result.ok ? "info" : "error");
  } catch (error) {
    toast(error.message, "error");
  }
}

async function acquireControl(silent = false) {
  if (!state.activeRobotId) return false;
  try {
    const result = await api.acquireLease(state.activeRobotId, {
      client_id: state.clientId,
      holder_name: `Web Operator · ${state.clientId.slice(-4)}`,
      ttl_s: 30,
    });
    state.leases[state.activeRobotId] = result.lease;
    renderGlobal();
    if (!silent) toast("已取得小车控制权");
    return true;
  } catch (error) {
    const lease = error.payload?.detail?.lease;
    if (lease) state.leases[state.activeRobotId] = lease;
    renderGlobal();
    if (!silent) toast(error.message, "error");
    return false;
  }
}

document.addEventListener("click", async (event) => {
  const prompt = event.target.closest("[data-prompt]");
  if (prompt) sendInstruction(prompt.dataset.prompt);

  const stop = event.target.closest("[data-estop]");
  if (stop) emergencyStop(stop.dataset.robotId || state.activeRobotId);

  if (event.target.closest("[data-estop-reset]")) resetEstop();

  const mission = event.target.closest("[data-mission-id]");
  if (mission) {
    state.activeMissionId = mission.dataset.missionId;
    renderMissions();
  }

  const close = event.target.closest("[data-close-dialog]");
  if (close) $("#" + close.dataset.closeDialog)?.close();

  if (event.target.closest("#control-lease")) acquireControl(false);
});

$("#active-robot-select").addEventListener("change", (event) => {
  state.activeRobotId = event.target.value || null;
  state.activeMissionId = state.tasks.find((task) => task.robot_id === state.activeRobotId)?.id || null;
  state.lastDiagnosis = null;
  renderAll();
  acquireControl(true);
});

$("#agent-select").addEventListener("change", (event) => {
  state.activeAgentId = event.target.value || null;
  renderAll();
});

$("#agent-inspect-btn").addEventListener("click", diagnoseRobot);

let activeRecognition = null;

function startVoiceInput() {
  const Recognition = window.SpeechRecognition || window.webkitSpeechRecognition;
  if (!Recognition) {
    toast("当前浏览器不支持语音识别，请使用 Chrome/Edge 或直接输入文字", "error");
    return;
  }
  if (activeRecognition) {
    activeRecognition.stop();
    return;
  }

  const recognition = new Recognition();
  const button = $("#voice-input");
  recognition.lang = "zh-CN";
  recognition.continuous = false;
  recognition.interimResults = true;
  recognition.maxAlternatives = 1;
  recognition.onstart = () => {
    activeRecognition = recognition;
    button.classList.add("listening");
    button.setAttribute("aria-pressed", "true");
    button.title = "正在听取，点击停止";
    toast("正在听取中文指令…");
  };
  recognition.onresult = (event) => {
    let transcript = "";
    // Rebuild from every segment. resultIndex only marks the changed segment;
    // using it as the start would discard earlier final words on a later event.
    for (let index = 0; index < event.results.length; index += 1) {
      transcript += event.results[index][0]?.transcript || "";
    }
    if (transcript.trim()) $("#mission-input").value = transcript.trim();
  };
  recognition.onerror = (event) => {
    if (event.error !== "aborted") toast(`语音识别失败：${event.error}`, "error");
  };
  recognition.onend = () => {
    if (activeRecognition === recognition) activeRecognition = null;
    button.classList.remove("listening");
    button.setAttribute("aria-pressed", "false");
    button.title = "语音转写后请确认并发送";
    if ($("#mission-input").value.trim()) {
      $("#mission-input").focus();
      toast("语音已转写，请确认后发送");
    }
  };
  try {
    recognition.start();
  } catch (error) {
    activeRecognition = null;
    button.classList.remove("listening");
    button.setAttribute("aria-pressed", "false");
    toast(`无法启动语音识别：${error.message || "浏览器拒绝了请求"}`, "error");
  }
}

$("#voice-input").addEventListener("click", startVoiceInput);

$("#mission-input-form").addEventListener("submit", (event) => {
  event.preventDefault();
  sendInstruction($("#mission-input").value);
});

$("#add-robot-btn").addEventListener("click", () => $("#robot-dialog").showModal());
$("#add-agent-btn").addEventListener("click", () => $("#agent-dialog").showModal());

$("#robot-form").addEventListener("submit", async (event) => {
  event.preventDefault();
  try {
    const robot = await api.createRobot(Object.fromEntries(new FormData(event.target)));
    state.activeRobotId = robot.id;
    state.lastDiagnosis = null;
    $("#robot-dialog").close();
    await refresh();
    await acquireControl(true);
    toast("数字孪生已创建");
  } catch (error) {
    toast(error.message, "error");
  }
});

$("#agent-form").addEventListener("submit", async (event) => {
  event.preventDefault();
  const data = new FormData(event.target);
  const payload = {
    name: data.get("name"),
    description: data.get("description"),
    prompt: data.get("prompt"),
    provider: "local-fallback",
    model: "规则引擎",
    safety_mode: "strict",
    tools: data.getAll("tools"),
    enabled: true,
  };
  try {
    const agent = await api.createAgent(payload);
    state.activeAgentId = agent.id;
    $("#agent-dialog").close();
    await refresh();
    toast("Agent 已创建");
  } catch (error) {
    toast(error.message, "error");
  }
});

$("#safety-policy-form").addEventListener("submit", async (event) => {
  event.preventDefault();
  if (!state.activeRobotId || state.commandPending) return;
  try {
    await runAction(() => api.safetyPolicy(state.activeRobotId, {
      client_id: state.clientId,
      speed_limit: Number($("#speed-limit").value),
      fence_enabled: $("#fence-enabled").checked,
    }));
    delete event.target.dataset.dirty;
    toast("边缘安全策略已保存");
  } catch (error) {
    toast(error.message, "error");
  }
});

$("#speed-limit").addEventListener("input", (event) => {
  $("#safety-policy-form").dataset.dirty = "true";
  $("#speed-limit-output").textContent = `${Number(event.target.value).toFixed(2)} m/s`;
});
$("#fence-enabled").addEventListener("change", () => { $("#safety-policy-form").dataset.dirty = "true"; });

$("#llm-config-form").addEventListener("submit", async (event) => {
  event.preventDefault();
  const button = event.submitter;
  button.disabled = true;
  try {
    state.llm = await api.configureLLM(Object.fromEntries(new FormData(event.target)));
    event.target.elements.api_key.value = "";
    delete event.target.dataset.dirty;
    renderAll();
    toast("模型配置已载入后端进程");
  } catch (error) {
    toast(error.message, "error");
  } finally {
    button.disabled = false;
  }
});
$("#llm-config-form").addEventListener("input", (event) => { event.currentTarget.dataset.dirty = "true"; });

$("#verify-ledger").addEventListener("click", async () => {
  try {
    state.ledger = await api.verifyLedger();
    renderSystem();
    toast(state.ledger.valid ? "证据链校验通过" : `证据链在 #${state.ledger.broken_at} 断裂`, state.ledger.valid ? "info" : "error");
  } catch (error) {
    toast(error.message, "error");
  }
});

$("#copy-gateway").addEventListener("click", async () => {
  try {
    await navigator.clipboard.writeText($("#gateway-url").textContent);
    toast("Gateway 地址已复制");
  } catch (_) {
    toast("浏览器未授予剪贴板权限", "error");
  }
});

async function bootstrap() {
  try {
    await refresh();
    await acquireControl(true);
  } catch (error) {
    toast(`平台初始化失败：${error.message}`, "error");
  }
  openPlatformSocket({
    onSnapshot: (payload) => { applySnapshot(payload); renderAll(); },
    onStatus: (online) => { state.platformOnline = online; renderGlobal(); },
  });
  // 即使 Gateway 断线后不再有 WebSocket 快照，也要让“遥测新鲜度”继续计时。
  // 因此每秒同时刷新顶栏和驾驶舱；这只是轻量 DOM/SVG 更新，不会发起 API 请求。
  setInterval(() => {
    renderGlobal();
    renderCockpit();
  }, 1000);
  setInterval(() => { if (hasControl()) acquireControl(true); }, 10000);
}

window.addEventListener("pagehide", () => {
  if (!state.activeRobotId || !hasControl()) return;
  const body = new Blob([JSON.stringify({ client_id: state.clientId, holder_name: "Web Operator", ttl_s: 30 })], { type: "application/json" });
  navigator.sendBeacon(`/api/robots/${encodeURIComponent(state.activeRobotId)}/control-lease/release`, body);
});

bootstrap();
