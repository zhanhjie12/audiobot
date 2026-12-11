function errorMessage(data, status) {
  const detail = data?.detail;
  if (typeof detail === "string") return detail;
  if (detail?.message) return detail.message;
  return `请求失败 (${status})`;
}

export async function request(path, options = {}) {
  const response = await fetch(path, {
    ...options,
    headers: { "Content-Type": "application/json", ...(options.headers || {}) },
  });
  const data = await response.json().catch(() => ({}));
  if (!response.ok) {
    const error = new Error(errorMessage(data, response.status));
    error.status = response.status;
    error.payload = data;
    throw error;
  }
  return data;
}

export function openPlatformSocket({ onSnapshot, onStatus }) {
  let socket;
  let retryTimer;
  let heartbeat;
  let closed = false;

  const connect = () => {
    const protocol = location.protocol === "https:" ? "wss:" : "ws:";
    socket = new WebSocket(`${protocol}//${location.host}/ws/platform`);
    socket.addEventListener("open", () => {
      onStatus(true);
      heartbeat = setInterval(() => {
        if (socket.readyState === WebSocket.OPEN) socket.send("ping");
      }, 15000);
    });
    socket.addEventListener("message", (event) => {
      try {
        const payload = JSON.parse(event.data);
        if (payload.type === "snapshot") onSnapshot(payload);
      } catch (_) {
        // Ignore malformed platform frames and keep the last verified snapshot.
      }
    });
    socket.addEventListener("close", () => {
      clearInterval(heartbeat);
      onStatus(false);
      if (!closed) retryTimer = setTimeout(connect, 1800);
    });
    socket.addEventListener("error", () => socket.close());
  };
  connect();
  return () => {
    closed = true;
    clearTimeout(retryTimer);
    clearInterval(heartbeat);
    socket?.close();
  };
}

export const api = {
  overview: () => request("/api/overview"),
  diagnose: (robotId, agentId) => request(`/api/robots/${encodeURIComponent(robotId)}/diagnosis?agent_id=${encodeURIComponent(agentId || "ops-agent")}`),
  command: (robotId, body) => request(`/api/robots/${encodeURIComponent(robotId)}/commands`, { method: "POST", body: JSON.stringify(body) }),
  estop: (robotId) => request(`/api/robots/${encodeURIComponent(robotId)}/estop`, { method: "POST", body: "{}" }),
  resetEstop: (robotId, body) => request(`/api/robots/${encodeURIComponent(robotId)}/estop/reset`, { method: "POST", body: JSON.stringify(body) }),
  safetyPolicy: (robotId, body) => request(`/api/robots/${encodeURIComponent(robotId)}/safety`, { method: "PATCH", body: JSON.stringify(body) }),
  chat: (body) => request("/api/chat", { method: "POST", body: JSON.stringify(body) }),
  createRobot: (body) => request("/api/robots/connect", { method: "POST", body: JSON.stringify(body) }),
  createAgent: (body) => request("/api/agents", { method: "POST", body: JSON.stringify(body) }),
  updateAgent: (id, body) => request(`/api/agents/${encodeURIComponent(id)}`, { method: "PATCH", body: JSON.stringify(body) }),
  configureLLM: (body) => request("/api/llm/config", { method: "POST", body: JSON.stringify(body) }),
  verifyLedger: () => request("/api/evidence/verify", { method: "POST", body: "{}" }),
  acquireLease: (robotId, body) => request(`/api/robots/${encodeURIComponent(robotId)}/control-lease`, { method: "POST", body: JSON.stringify(body) }),
  releaseLease: (robotId, body) => request(`/api/robots/${encodeURIComponent(robotId)}/control-lease/release`, { method: "POST", body: JSON.stringify(body) }),
};
