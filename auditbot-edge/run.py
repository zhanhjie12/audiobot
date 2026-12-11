import os

from backend.llm_app import app


if __name__ == "__main__":
    import uvicorn

    # 本地 LLM 页面与 REST API 共用此端口；默认仅本机访问。
    # 保留已有端口环境变量，便于沿用本地启动脚本。
    uvicorn.run(
        app,
        host=os.getenv("ROBOT_AGENT_HOST", "127.0.0.1"),
        port=int(os.getenv("ROBOT_AGENT_PORT", "8000")),
        reload=False,
        ws_max_size=4096,
    )
