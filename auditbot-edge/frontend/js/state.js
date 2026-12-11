import { finiteNumber } from "./ui.js";

const storedClientId = sessionStorage.getItem("auditbot-client-id");
const clientId = storedClientId || (globalThis.crypto?.randomUUID?.() || `web-${Date.now()}-${Math.random().toString(16).slice(2)}`);
sessionStorage.setItem("auditbot-client-id", clientId);

export const state = {
  robots: [],
  agents: [],
  tasks: [],
  events: [],
  evidence: [],
  ledger: { valid: true, entries: 0, head: "" },
  llm: {},
  landmarks: {},
  leases: {},
  clientId,
  activeRobotId: null,
  activeAgentId: "ops-agent",
  activeMissionId: null,
  auditFilter: "all",
  platformOnline: false,
  lastSnapshotAt: 0,
  commandPending: false,
  estopPending: false,
  emergencySequence: 0,
  diagnosisPending: false,
  lastDiagnosis: null,
  lastAgentResult: null,
  lastRejectedGate: null,
  histories: new Map(),
};

export function applySnapshot(payload) {
  for (const key of ["robots", "agents", "tasks", "events", "evidence"]) {
    if (Array.isArray(payload[key])) state[key] = payload[key];
  }
  for (const key of ["ledger", "llm", "landmarks", "leases"]) {
    if (payload[key] && typeof payload[key] === "object") state[key] = payload[key];
  }
  if (!state.robots.some((item) => item.id === state.activeRobotId)) {
    state.activeRobotId = state.robots[0]?.id || null;
  }
  if (!state.agents.some((item) => item.id === state.activeAgentId && item.enabled)) {
    state.activeAgentId = state.agents.find((item) => item.enabled)?.id || state.agents[0]?.id || null;
  }
  if (!state.tasks.some((item) => item.id === state.activeMissionId && item.robot_id === state.activeRobotId)) {
    state.activeMissionId = state.tasks.find((item) => item.robot_id === state.activeRobotId)?.id || null;
  }
  state.lastSnapshotAt = Date.now();
  recordTelemetry();
}

export function activeRobot() {
  return state.robots.find((item) => item.id === state.activeRobotId) || null;
}

export function activeAgent() {
  return state.agents.find((item) => item.id === state.activeAgentId) || null;
}

export function activeMission() {
  return state.tasks.find((item) => item.id === state.activeMissionId) || null;
}

export function currentRobotMission() {
  const active = activeMission();
  if (active?.robot_id === state.activeRobotId) return active;
  return state.tasks.find((item) => item.robot_id === state.activeRobotId && ["RUNNING", "PENDING_ACK"].includes(item.status))
    || state.tasks.find((item) => item.robot_id === state.activeRobotId)
    || null;
}

export function telemetryAgeSeconds(robot = activeRobot()) {
  const robotState = robot?.state;
  // 新协议把完整遥测时间与 heartbeat 时间分开。仅对旧快照回退到 last_seen；
  // 字段存在但为 null 表示 Gateway 已握手、尚未收到第一帧遥测。
  const rawTimestamp = robotState && Object.prototype.hasOwnProperty.call(robotState, "last_telemetry_at")
    ? robotState.last_telemetry_at
    : robotState?.last_seen;
  const timestamp = rawTimestamp ? Date.parse(rawTimestamp) : NaN;
  return Number.isFinite(timestamp) ? Math.max(0, (Date.now() - timestamp) / 1000) : Infinity;
}

export function telemetryStale(robot = activeRobot()) {
  if (!robot) return true;
  return !robot.state?.connected || telemetryAgeSeconds(robot) > 3;
}

export function activeLease() {
  return state.activeRobotId ? state.leases?.[state.activeRobotId] || null : null;
}

export function hasControl() {
  const lease = activeLease();
  const expiry = lease?.expires_at ? Date.parse(lease.expires_at) : NaN;
  return Boolean(lease && lease.holder_id === state.clientId && Number.isFinite(expiry) && expiry > Date.now());
}

export function motionLocked(robot = activeRobot()) {
  return !robot || !hasControl() || telemetryStale(robot) || Boolean(robot.state?.safety?.estop_latched) || state.commandPending;
}

function recordTelemetry() {
  const robot = activeRobot();
  if (!robot) return;
  const history = state.histories.get(robot.id) || { speed: Array(30).fill(0), obstacle: Array(30).fill(0) };
  const speedValue = finiteNumber(robot.state?.velocity?.linear);
  const obstacle = finiteNumber(robot.state?.nearest_obstacle);
  const speed = Number.isFinite(speedValue) ? Math.abs(speedValue) : 0;
  history.speed.push(Number.isFinite(speed) ? speed : 0);
  // Keep the chart at zero when no obstacle sample exists, without treating
  // that placeholder as a measured 0 m anywhere else in the UI.
  history.obstacle.push(Number.isFinite(obstacle) ? obstacle : 0);
  history.speed = history.speed.slice(-30);
  history.obstacle = history.obstacle.slice(-30);
  state.histories.set(robot.id, history);
}
