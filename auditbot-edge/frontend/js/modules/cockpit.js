import {
  activeRobot, state, telemetryAgeSeconds, telemetryStale,
} from "../state.js";
import {
  $, esc, finiteNumber, formatTime, linePoints, num, statusLabel,
} from "../ui.js";
import { buildObstacleScene, mapPoint } from "./obstacles.js";

/**
 * 根据树莓派到平台的应用层 WebSocket RTT 给出可读的连接质量。
 * 阈值偏向低速巡检车：小于 80 ms 操作反馈通常流畅，80–200 ms 需要关注，
 * 超过 200 ms 时不适合依赖高频人工遥控。无有效样本时必须显示“待测”，
 * 不能把 null/NaN 错当成 0 ms。
 */
function latencyQuality(latencyMs) {
  if (!Number.isFinite(latencyMs)) return { tone: "muted", label: "待测" };
  if (latencyMs < 0) return { tone: "warning", label: "数据异常" };
  if (latencyMs > 200) return { tone: "danger", label: "过高" };
  if (latencyMs > 80) return { tone: "warning", label: "偏高" };
  return { tone: "healthy", label: "良好" };
}

/**
 * 遥测数据的新鲜度与后端安全门保持同一语义：3 秒以上为过期。
 * 1–3 秒先以橙色提示网络或 Gateway 可能正在抖动。
 */
function freshnessQuality(ageSeconds) {
  if (!Number.isFinite(ageSeconds)) return { tone: "muted", label: "无时间戳" };
  if (ageSeconds > 3) return { tone: "danger", label: "已过期" };
  if (ageSeconds > 1) return { tone: "warning", label: "更新变慢" };
  return { tone: "healthy", label: "实时" };
}

/** 把可选的百分比限制到进度条可接受的 0–100 范围。 */
function clampedPercent(value) {
  return Number.isFinite(value) ? Math.max(0, Math.min(100, value)) : null;
}

/**
 * 生成单张遥测卡。所有动态文本都先经过 esc，保证来自设备的 mission、
 * state 等字段无法向页面注入 HTML。meter 只接受本模块计算出的有限数字。
 */
function metricCard(item) {
  const meter = Number.isFinite(item.meter)
    ? `<div class="metric-meter" aria-hidden="true"><i style="width:${item.meter.toFixed(1)}%"></i></div>`
    : "";
  return `
    <article class="metric-card ${item.tone || "muted"}" data-metric="${esc(item.key)}">
      <div class="metric-card-head">
        <span class="metric-label">${esc(item.label)}</span>
        <span class="metric-grade"><i></i>${esc(item.grade || "待测")}</span>
      </div>
      <div class="metric-card-body">
        <strong>${esc(item.value)}<small>${esc(item.unit || "")}</small></strong>
        <span class="metric-icon" aria-hidden="true">${esc(item.glyph)}</span>
      </div>
      ${meter}
      <p>${esc(item.note)}</p>
    </article>
  `;
}

/**
 * 将原始机器人状态整理为八个运维最常看的指标。这里单独处理每个 null、
 * undefined 和非数字值，页面会显示“— / 待测”，不会产生 NaN 或误报警。
 */
function renderMetrics(robot) {
  const s = robot.state || {};
  const battery = finiteNumber(s.battery);
  const obstacle = finiteNumber(s.nearest_obstacle);
  const linearVelocity = finiteNumber(s.velocity?.linear);
  const angularVelocity = finiteNumber(s.velocity?.angular);
  const latencyMs = finiteNumber(s.latency_ms);
  const ageSeconds = telemetryAgeSeconds(robot);
  const stale = telemetryStale(robot);
  const heartbeatAgeMs = finiteNumber(s.safety?.heartbeat_age_ms);
  // 连接状态看 heartbeat，遥测新鲜度看 last_telemetry_at；二者分开才能呈现
  // “Gateway 在线但传感器遥测停止”的半故障，而不是把它误报为完全离线。
  const connected = Boolean(s.connected)
    && (!Number.isFinite(heartbeatAgeMs) || heartbeatAgeMs <= 3000);
  const speedLimit = finiteNumber(s.safety?.speed_limit);
  const latency = latencyQuality(latencyMs);
  const freshness = freshnessQuality(ageSeconds);
  const systemState = String(s.system_state || "").toUpperCase();
  const stateDanger = Boolean(s.safety?.estop_latched) || ["EMERGENCY_STOP", "OFFLINE", "FAILED"].includes(systemState);
  const stateUnknown = !systemState;
  const batteryValid = Number.isFinite(battery) && battery >= 0 && battery <= 100;
  const batteryTone = !Number.isFinite(battery) ? "muted" : !batteryValid ? "warning" : battery < 20 ? "danger" : battery < 35 ? "warning" : "healthy";
  const obstacleTone = !Number.isFinite(obstacle) ? "muted" : obstacle < .5 ? "danger" : obstacle < 1 ? "warning" : "healthy";
  const linearMoving = Number.isFinite(linearVelocity) && Math.abs(linearVelocity) > .005;
  const angularMoving = Number.isFinite(angularVelocity) && Math.abs(angularVelocity) > .005;
  const overSpeed = Number.isFinite(linearVelocity) && Number.isFinite(speedLimit) && Math.abs(linearVelocity) > speedLimit;
  const lastUpdate = formatTime(Object.prototype.hasOwnProperty.call(s, "last_telemetry_at")
    ? s.last_telemetry_at
    : s.last_seen);

  const metrics = [
    {
      key: "state",
      label: "运行状态",
      value: statusLabel(s.system_state),
      note: s.mission || "等待任务",
      glyph: "SYS",
      grade: stateDanger ? "异常" : stateUnknown ? "未知" : "正常",
      tone: stateDanger ? "danger" : stateUnknown ? "muted" : "healthy",
    },
    {
      key: "connection",
      label: "设备连接",
      value: connected ? "在线" : "离线",
      note: connected
        ? `${robot.simulated ? "数字孪生" : "真实 Gateway"} · ${stale ? "链路在线，遥测已过期" : "链路与遥测正常"}`
        : Boolean(s.connected) ? "心跳已经超时，请检查网络" : "等待树莓派 Gateway 连接",
      glyph: "LINK",
      grade: connected ? "已连接" : "需检查",
      tone: connected ? "healthy" : "danger",
    },
    {
      key: "linear-speed",
      label: "线速度",
      value: num(linearVelocity, 2),
      unit: "m/s",
      note: !Number.isFinite(linearVelocity)
        ? "等待底盘里程计数据"
        : overSpeed ? `超过 ${num(speedLimit, 2)} m/s 安全限值` : linearMoving ? (linearVelocity > 0 ? "车辆正在前进" : "车辆正在后退") : "车辆当前静止",
      glyph: "LIN",
      grade: overSpeed ? "超限" : Number.isFinite(linearVelocity) ? (linearMoving ? "运动中" : "静止") : "待测",
      tone: overSpeed ? "danger" : Number.isFinite(linearVelocity) ? (linearMoving ? "info" : "healthy") : "muted",
    },
    {
      key: "angular-speed",
      label: "角速度",
      value: num(angularVelocity, 2),
      unit: "rad/s",
      note: !Number.isFinite(angularVelocity) ? "等待底盘角速度数据" : angularMoving ? (angularVelocity > 0 ? "逆时针转向" : "顺时针转向") : "航向保持稳定",
      glyph: "ANG",
      grade: Number.isFinite(angularVelocity) ? (angularMoving ? "转向中" : "稳定") : "待测",
      tone: Number.isFinite(angularVelocity) ? (angularMoving ? "info" : "healthy") : "muted",
    },
    {
      key: "battery",
      label: "电池电量",
      value: num(battery, 1),
      unit: "%",
      note: !Number.isFinite(battery) ? "等待电池管理数据" : !batteryValid ? "电量数据超出 0–100%，请检查采集链路" : battery < 20 ? "电量过低，建议立即返航" : battery < 35 ? "电量偏低，建议规划充电" : "当前续航状态正常",
      glyph: "BAT",
      grade: !Number.isFinite(battery) ? "待测" : !batteryValid ? "数据异常" : battery < 20 ? "过低" : battery < 35 ? "偏低" : "正常",
      tone: batteryTone,
      meter: batteryValid ? clampedPercent(battery) : null,
    },
    {
      key: "latency",
      label: "通信延迟",
      value: num(latencyMs, 0),
      unit: "ms",
      note: "树莓派 ↔ 平台 WebSocket 往返时间（RTT）",
      glyph: "RTT",
      grade: latency.label,
      tone: latency.tone,
    },
    {
      key: "freshness",
      label: "遥测新鲜度",
      value: Number.isFinite(ageSeconds) ? (ageSeconds < .5 ? "刚刚" : num(ageSeconds, 1)) : "—",
      unit: Number.isFinite(ageSeconds) && ageSeconds >= .5 ? "s" : "",
      note: lastUpdate === "—" ? "尚未收到有效遥测时间戳" : `${lastUpdate} 更新`,
      glyph: "AGE",
      grade: freshness.label,
      tone: freshness.tone,
    },
    {
      key: "obstacle",
      label: "最近障碍物",
      value: num(obstacle, 2),
      unit: "m",
      note: !Number.isFinite(obstacle) ? "等待激光雷达或测距数据" : obstacle < .5 ? "距离过近，运动可能被安全门拒绝" : obstacle < 1 ? "前方空间有限，请减速" : "前方通行空间充足",
      glyph: "OBS",
      grade: !Number.isFinite(obstacle) ? "待测" : obstacle < .5 ? "危险" : obstacle < 1 ? "注意" : "安全",
      tone: obstacleTone,
    },
  ];
  $("#metric-grid").innerHTML = metrics.map(metricCard).join("");

  // 标题区只提供一句总览，详细原因仍保留在对应卡片中，方便快速扫视。
  const summary = $("#telemetry-summary");
  summary.className = `telemetry-summary ${connected ? "online" : "offline"}`;
  summary.innerHTML = `<i></i><span>${connected ? "实时遥测正常" : "遥测连接异常"}</span>`;
}

function renderLandmarks(robot) {
  const platformLandmarks = state.landmarks && typeof state.landmarks === "object" ? state.landmarks : {};
  const robotLandmarks = robot?.state?.landmarks && typeof robot.state.landmarks === "object" ? robot.state.landmarks : {};
  const landmarks = { ...platformLandmarks, ...robotLandmarks };
  $("#landmark-layer").innerHTML = Object.entries(landmarks).map(([name, value]) => {
    const point = mapPoint(value);
    if (!point.valid || point.outside) return "";
    return `<g class="landmark" transform="translate(${point.x.toFixed(1)} ${point.y.toFixed(1)})"><circle r="10"/><text x="16" y="4">${esc(name)}</text></g>`;
  }).join("");
}

function renderObstacles(robot) {
  const scene = buildObstacleScene(robot?.state, {
    offline: !state.platformOnline || !robot?.state?.connected,
    stale: telemetryStale(robot),
  });
  $("#obstacle-layer").innerHTML = scene.svg;
  $("#obstacle-distance-layer").innerHTML = scene.distanceSvg;
  $("#obstacle-layer").classList.toggle("snapshot-stale", scene.expired);
  $("#obstacle-distance-layer").classList.toggle("snapshot-stale", scene.expired);
  $("#obstacle-source").textContent = scene.sourceLabel;
  $("#obstacle-source").classList.toggle("stale", scene.expired);
  $("#obstacle-count").textContent = scene.countLabel;
  $("#obstacle-caption").textContent = scene.caption;
  $("#obstacle-list").innerHTML = scene.list;
}

function renderMap(robot) {
  const s = robot.state || {};
  const pose = s.pose || {};
  const point = mapPoint(pose);
  const yawValue = finiteNumber(pose.yaw);
  // 世界坐标逆时针为正，但 SVG y 向下，必须反向旋转才能与障碍相对位置一致。
  const yaw = Number.isFinite(yawValue) ? -yawValue * 180 / Math.PI : 0;
  const marker = $("#robot-marker");
  marker.setAttribute("transform", `translate(${point.x} ${point.y}) rotate(${yaw})`);
  marker.classList.toggle("out-of-bounds", point.outside);
  marker.classList.toggle("invalid-pose", !point.valid);
  marker.classList.toggle("hidden", !point.valid || point.outside);

  $("#path-line").setAttribute("points", (robot.path || []).slice(-300).map((item) => {
    const p = mapPoint(item);
    return p.valid ? `${p.x.toFixed(1)},${p.y.toFixed(1)}` : "";
  }).filter(Boolean).join(" "));

  $("#map-readout").textContent = point.valid
    ? `X ${num(pose.x, 2)} · Y ${num(pose.y, 2)} · YAW ${num(pose.yaw, 2)}${point.outside ? " · 超出示意范围" : ""}`
    : "位姿数据无效";
  $("#map-mission-readout").textContent = s.mission || "等待任务";
  $("#map-system-status").textContent = `${statusLabel(s.system_state)} · ${robot.simulated ? "数字孪生" : "真实小车"}`;
  $("#map-id").textContent = s.map_id || "map";

  const goal = s.goal;
  const goalPoint = mapPoint(goal || {});
  if (goal && goalPoint.valid) {
    $("#goal-marker").setAttribute("transform", `translate(${goalPoint.x} ${goalPoint.y})`);
    $("#goal-marker").classList.remove("hidden");
  } else {
    $("#goal-marker").classList.add("hidden");
  }
  $(".map-fence").style.display = s.safety?.fence_enabled === false ? "none" : "block";
  renderLandmarks(robot);
  renderObstacles(robot);
}

function renderSignals(robot) {
  const history = state.histories.get(robot.id) || { speed: [], obstacle: [] };
  $("#speed-line").setAttribute("points", linePoints(history.speed, .5));
  $("#obstacle-line").setAttribute("points", linePoints(history.obstacle, 3));
}

export function renderCockpit() {
  const robot = activeRobot();
  if (!robot) {
    $("#metric-grid").innerHTML = '<div class="empty-state">暂无机器人，请创建数字孪生或连接真实 Gateway。</div>';
    $("#map-system-status").textContent = "等待设备";
    $("#map-mission-readout").textContent = "等待任务";
    $("#map-id").textContent = "—";
    $("#path-line").setAttribute("points", "");
    $("#speed-line").setAttribute("points", "");
    $("#obstacle-line").setAttribute("points", "");
    $("#goal-marker").classList.add("hidden");
    $("#robot-marker").classList.add("hidden");
    $("#landmark-layer").innerHTML = "";
    renderObstacles(null);
    $("#map-readout").textContent = "等待位姿遥测";
    const summary = $("#telemetry-summary");
    summary.className = "telemetry-summary offline";
    summary.innerHTML = "<i></i><span>等待设备接入</span>";
    return;
  }
  $("#robot-marker").classList.remove("hidden");
  renderMetrics(robot);
  renderMap(robot);
  renderSignals(robot);
}
