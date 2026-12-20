"""FastAPI 入口：组装 HTTP API、浏览器推送通道与车端 Gateway 通道。

本模块只负责协议适配和错误映射；任务编排、确定性安全校验与持久化分别由
``AgentEngine``、``RobotManager``/``SafetyGate`` 和 ``Store`` 承担。保持这些边界，
可以避免把模型输出或 Web 请求直接变成底盘动作。
"""

from __future__ import annotations

import asyncio
import os
from contextlib import asynccontextmanager
from pathlib import Path
from typing import Any

from fastapi import FastAPI, HTTPException, WebSocket, WebSocketDisconnect
from fastapi.middleware.cors import CORSMiddleware
from fastapi.responses import FileResponse
from fastapi.staticfiles import StaticFiles
from pydantic import BaseModel, Field

from .agent_engine import AgentEngine
from .control_lease import ControlLeaseManager, LeaseConflict
from .robot_manager import LANDMARKS, RobotManager
from .safety_gate import SafetyViolation
from .store import Store, utc_now


ROOT = Path(__file__).resolve().parents[1]
FRONTEND = ROOT / "frontend"
DB_PATH = Path(os.getenv("ROBOT_AGENT_DB", str(ROOT / "data" / "platform.db")))

store = Store(DB_PATH)
robot_manager = RobotManager(store)
ledger = robot_manager.ledger
agent_engine = AgentEngine(store, robot_manager)
lease_manager = ControlLeaseManager()
platform_clients: set[WebSocket] = set()


async def broadcast_loop() -> None:
    """每秒向所有控制台推送一份可独立渲染的平台快照。

    单个浏览器断连不应中断广播任务，因此发送失败的连接会在一轮结束后统一移除。
    浏览器端无需依赖增量消息顺序，重连后也能用下一份快照恢复界面。
    """
    while True:
        await asyncio.sleep(1.0)
        if not platform_clients:
            continue
        payload = {
            "type": "snapshot",
            "robots": robot_manager.list_robots(),
            "tasks": store.list_tasks(20),
            "events": store.list_events(30),
            "agents": store.list_agents(),
            "evidence": ledger.list(30),
            "ledger": ledger.summary(),
            "llm": agent_engine.status(),
            "leases": lease_manager.list(),
        }
        disconnected: list[WebSocket] = []
        for client in list(platform_clients):
            try:
                await client.send_json(payload)
            except Exception:
                disconnected.append(client)
        for client in disconnected:
            platform_clients.discard(client)


@asynccontextmanager
async def lifespan(_: FastAPI):
    """随应用生命周期启动仿真时钟和控制台广播，并在退出时回收后台任务。"""
    sim_task = asyncio.create_task(robot_manager.run_simulation())
    push_task = asyncio.create_task(broadcast_loop())
    yield
    sim_task.cancel()
    push_task.cancel()
    await asyncio.gather(sim_task, push_task, return_exceptions=True)


app = FastAPI(
    title="NEXUS Robot Agent Platform",
    description="本地机器人 Agent 管理、状态监控与任务调度平台",
    version="0.3.0",
    lifespan=lifespan,
)
app.add_middleware(
    CORSMiddleware,
    allow_origins=["http://localhost:8000", "http://127.0.0.1:8000"],
    allow_methods=["*"],
    allow_headers=["*"],
)
app.mount("/static", StaticFiles(directory=FRONTEND), name="static")


# 以下 Pydantic 模型是 HTTP 边界的第一层校验。领域层仍会复核权限、能力和安全状态，
# 因为来自 LLM、Web 页面或直接 API 调用的参数都不能被当作可信运动指令。
class RobotConnectRequest(BaseModel):
    robot_id: str = Field(min_length=3, max_length=64, pattern=r"^[a-zA-Z0-9_-]+$")
    name: str = Field(min_length=1, max_length=80)


class CommandRequest(BaseModel):
    tool: str
    arguments: dict[str, Any] = Field(default_factory=dict)
    agent_id: str = "ops-agent"
    client_id: str = Field(min_length=8, max_length=128)


class AgentCreateRequest(BaseModel):
    name: str = Field(min_length=1, max_length=80)
    description: str = ""
    provider: str = "local-fallback"
    model: str = "规则引擎"
    enabled: bool = True
    safety_mode: str = "strict"
    tools: list[str] = Field(default_factory=list)
    prompt: str = ""


class AgentUpdateRequest(BaseModel):
    name: str | None = None
    description: str | None = None
    provider: str | None = None
    model: str | None = None
    enabled: bool | None = None
    safety_mode: str | None = None
    tools: list[str] | None = None
    prompt: str | None = None


class ChatRequest(BaseModel):
    message: str = Field(min_length=1, max_length=2000)
    robot_id: str
    agent_id: str = "ops-agent"
    client_id: str = Field(min_length=8, max_length=128)


class LLMConfigRequest(BaseModel):
    provider: str = "OpenAI compatible"
    base_url: str
    model: str
    api_key: str = ""


class SafetyPolicyRequest(BaseModel):
    client_id: str = Field(min_length=8, max_length=128)
    speed_limit: float | None = Field(default=None, ge=0.05, le=0.5)
    fence_enabled: bool | None = None


class ControlLeaseRequest(BaseModel):
    client_id: str = Field(min_length=8, max_length=128)
    holder_name: str = Field(default="Web Operator", min_length=1, max_length=80)
    ttl_s: int = Field(default=30, ge=10, le=120)


@app.get("/")
async def index():
    return FileResponse(FRONTEND / "index.html")


@app.get("/api/health")
async def health() -> dict[str, Any]:
    return {
        "status": "ok",
        "service": "nexus-robot-agent-platform",
        "robots": len(robot_manager.robots),
        "llm": agent_engine.status(),
        "ledger": ledger.summary(),
        "leases": lease_manager.list(),
    }


@app.get("/api/overview")
async def overview() -> dict[str, Any]:
    return {
        "robots": robot_manager.list_robots(),
        "agents": store.list_agents(),
        "tasks": store.list_tasks(),
        "events": store.list_events(),
        "landmarks": LANDMARKS,
        "llm": agent_engine.status(),
        "evidence": ledger.list(80),
        "ledger": ledger.summary(),
        "leases": lease_manager.list(),
    }


@app.get("/api/robots")
async def robots() -> list[dict[str, Any]]:
    return robot_manager.list_robots()


@app.get("/api/robots/{robot_id}")
async def robot(robot_id: str) -> dict[str, Any]:
    result = robot_manager.get_robot(robot_id)
    if not result:
        raise HTTPException(404, "机器人不存在")
    return result


@app.get("/api/robots/{robot_id}/diagnosis")
async def robot_diagnosis(robot_id: str, agent_id: str = "ops-agent") -> dict[str, Any]:
    """执行只读的确定性诊断；该接口不申请控制权，也不会下发运动命令。"""
    try:
        return agent_engine.diagnose(robot_id, agent_id)
    except ValueError as exc:
        raise HTTPException(400, str(exc)) from exc


@app.post("/api/robots/connect")
async def connect_robot(payload: RobotConnectRequest) -> dict[str, Any]:
    return robot_manager.create_simulated_robot(payload.robot_id, payload.name)


@app.post("/api/robots/{robot_id}/commands")
async def robot_command(robot_id: str, payload: CommandRequest) -> dict[str, Any]:
    """接收结构化工具调用，并把并发控制与工具授权放在执行前完成。"""
    try:
        # 急停必须在任何页面都可触发，状态查询也不占用控制权；其余命令要求有效租约。
        if payload.tool not in {"stop_robot", "get_robot_state"}:
            lease_manager.require(robot_id, payload.client_id)
        agent = store.get_agent(payload.agent_id)
        if payload.tool not in {"stop_robot", "get_robot_state"} and (
            not agent or not agent["enabled"] or payload.tool not in agent["tools"]
        ):
            raise ValueError(f"Agent 未授权使用工具：{payload.tool}")
        return await robot_manager.execute_tool(
            robot_id,
            payload.tool,
            payload.arguments,
            payload.agent_id,
            context={"source": "operator", "request_text": payload.tool},
        )
    except SafetyViolation as exc:
        raise HTTPException(409, {"message": str(exc), "gate": exc.gate}) from exc
    except LeaseConflict as exc:
        raise HTTPException(423, {"message": str(exc), "lease": exc.lease}) from exc
    except ValueError as exc:
        raise HTTPException(400, str(exc)) from exc


@app.post("/api/robots/{robot_id}/estop")
async def emergency_stop(robot_id: str) -> dict[str, Any]:
    """无条件进入平台急停路径；真实底盘离线时仍保留本地锁存状态。"""
    try:
        return await robot_manager.execute_tool(
            robot_id, "stop_robot", {}, "ops-agent", context={"source": "operator-estop"}
        )
    except ValueError as exc:
        raise HTTPException(400, str(exc)) from exc


@app.post("/api/robots/{robot_id}/estop/reset")
async def reset_emergency_stop(robot_id: str, payload: ControlLeaseRequest) -> dict[str, Any]:
    try:
        lease_manager.require(robot_id, payload.client_id)
        return await robot_manager.execute_tool(
            robot_id, "reset_estop", {}, "ops-agent", context={"source": "operator-reset"}
        )
    except LeaseConflict as exc:
        raise HTTPException(423, {"message": str(exc), "lease": exc.lease}) from exc
    except ValueError as exc:
        raise HTTPException(400, str(exc)) from exc


@app.patch("/api/robots/{robot_id}/safety")
async def update_safety_policy(robot_id: str, payload: SafetyPolicyRequest) -> dict[str, Any]:
    try:
        lease_manager.require(robot_id, payload.client_id)
        values = payload.model_dump(exclude={"client_id"}, exclude_none=True)
        return robot_manager.update_safety_policy(robot_id, values)
    except LeaseConflict as exc:
        raise HTTPException(423, {"message": str(exc), "lease": exc.lease}) from exc
    except ValueError as exc:
        raise HTTPException(400, str(exc)) from exc


@app.get("/api/robots/{robot_id}/control-lease")
async def control_lease(robot_id: str) -> dict[str, Any]:
    if not robot_manager.get_robot(robot_id):
        raise HTTPException(404, "机器人不存在")
    return {"lease": lease_manager.get(robot_id)}


@app.post("/api/robots/{robot_id}/control-lease")
async def acquire_control_lease(robot_id: str, payload: ControlLeaseRequest) -> dict[str, Any]:
    if not robot_manager.get_robot(robot_id):
        raise HTTPException(404, "机器人不存在")
    try:
        lease = lease_manager.acquire(robot_id, payload.client_id, payload.holder_name, payload.ttl_s)
        return {"lease": lease}
    except LeaseConflict as exc:
        raise HTTPException(423, {"message": str(exc), "lease": exc.lease}) from exc


@app.post("/api/robots/{robot_id}/control-lease/release")
async def release_control_lease(robot_id: str, payload: ControlLeaseRequest) -> dict[str, Any]:
    return {"released": lease_manager.release(robot_id, payload.client_id)}


@app.get("/api/agents")
async def agents() -> list[dict[str, Any]]:
    return store.list_agents()


@app.post("/api/agents")
async def create_agent(payload: AgentCreateRequest) -> dict[str, Any]:
    return store.create_agent(payload.model_dump())


@app.patch("/api/agents/{agent_id}")
async def update_agent(agent_id: str, payload: AgentUpdateRequest) -> dict[str, Any]:
    values = payload.model_dump(exclude_none=True)
    result = store.update_agent(agent_id, values)
    if not result:
        raise HTTPException(404, "Agent 不存在")
    return result


@app.get("/api/tasks")
async def tasks() -> list[dict[str, Any]]:
    return store.list_tasks()


@app.get("/api/tasks/{task_id}")
async def task(task_id: str) -> dict[str, Any]:
    result = store.get_task(task_id)
    if not result:
        raise HTTPException(404, "任务不存在")
    return result


@app.get("/api/events")
async def events() -> list[dict[str, Any]]:
    return store.list_events()


@app.get("/api/evidence")
async def evidence(robot_id: str | None = None, limit: int = 80) -> list[dict[str, Any]]:
    return ledger.list(max(1, min(limit, 300)), robot_id)


@app.post("/api/evidence/verify")
async def verify_evidence() -> dict[str, Any]:
    return ledger.verify()


@app.post("/api/chat")
async def chat(payload: ChatRequest) -> dict[str, Any]:
    """把自然语言交给 Agent 规划；最终动作仍通过 RobotManager 的安全门。"""
    try:
        lease_manager.require(payload.robot_id, payload.client_id)
        return await agent_engine.chat(payload.message, payload.robot_id, payload.agent_id)
    except SafetyViolation as exc:
        raise HTTPException(409, {"message": str(exc), "gate": exc.gate}) from exc
    except LeaseConflict as exc:
        raise HTTPException(423, {"message": str(exc), "lease": exc.lease}) from exc
    except ValueError as exc:
        raise HTTPException(400, str(exc)) from exc


@app.get("/api/llm/status")
async def llm_status() -> dict[str, Any]:
    return agent_engine.status()


@app.post("/api/llm/config")
async def configure_llm(payload: LLMConfigRequest) -> dict[str, Any]:
    try:
        return agent_engine.configure(payload.model_dump())
    except ValueError as exc:
        raise HTTPException(400, str(exc)) from exc


def same_origin(websocket: WebSocket) -> bool:
    # Browsers send Origin. Native gateways normally omit it.
    origin = websocket.headers.get("origin")
    scheme = "https" if websocket.url.scheme == "wss" else "http"
    return origin is None or origin == f"{scheme}://{websocket.headers.get('host')}"


@app.websocket("/ws/platform")
async def platform_socket(websocket: WebSocket) -> None:
    """浏览器只读实时通道：连接后先发全量快照，随后由广播循环持续刷新。"""
    if not same_origin(websocket):
        await websocket.close(code=4403)
        return
    await websocket.accept()
    platform_clients.add(websocket)
    try:
        await websocket.send_json(
            {
                "type": "snapshot",
                "robots": robot_manager.list_robots(),
                "tasks": store.list_tasks(20),
                "events": store.list_events(30),
                "agents": store.list_agents(),
                "evidence": ledger.list(30),
                "ledger": ledger.summary(),
                "llm": agent_engine.status(),
                "leases": lease_manager.list(),
            }
        )
        while True:
            await websocket.receive_text()
    except WebSocketDisconnect:
        platform_clients.discard(websocket)


@app.websocket("/ws/robot/{robot_id}")
async def robot_gateway_socket(websocket: WebSocket, robot_id: str) -> None:
    """树莓派 Gateway 的双向控制通道。

    会话必须先发送 ``hello`` 完成能力注册。之后车端上传遥测、心跳和执行回执，
    平台通过同一连接发送带 ``command_id`` 的命令。每个上行消息的 ``seq`` 都会原样
    放入 ``message_ack``，供 Gateway 测量应用层往返延迟。
    """
    if not same_origin(websocket):
        await websocket.close(code=4403)
        return
    expected_token = os.getenv("ROBOT_GATEWAY_TOKEN", "")
    # 部署时可通过环境变量启用共享令牌；鉴权失败前不接受 WebSocket 会话。
    if expected_token and websocket.query_params.get("token") != expected_token:
        await websocket.close(code=4401, reason="invalid device token")
        return
    await websocket.accept()
    try:
        # hello 设置超时可避免空连接长期占用设备会话；协议消息由管理器统一归一化。
        hello = await asyncio.wait_for(websocket.receive_json(), timeout=5.0)
        if hello.get("type") != "hello":
            await websocket.close(code=4400, reason="hello required")
            return
        await robot_manager.attach_gateway(robot_id, websocket)
        robot_manager.ingest_gateway_message(robot_id, hello)
        await websocket.send_json(
            {
                "type": "hello_ack",
                "protocol_version": "2.1",
                "robot_id": robot_id,
                "server_time": utc_now(),
            }
        )
        while True:
            message = await websocket.receive_json()
            robot_manager.ingest_gateway_message(robot_id, message)
            await websocket.send_json(
                {
                    "type": "message_ack",
                    "received": message.get("type"),
                    "seq": message.get("seq"),
                }
            )
    except WebSocketDisconnect:
        robot_manager.detach_gateway(robot_id, websocket)
    except TimeoutError:
        await websocket.close(code=4408, reason="hello timeout")
    finally:
        robot_manager.detach_gateway(robot_id, websocket)
