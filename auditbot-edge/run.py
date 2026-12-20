"""Select one ASGI application without initializing the other one's state."""
import argparse
import os


def main(argv=None):
    import uvicorn

    parser = argparse.ArgumentParser(description="AuditBot Edge")
    parser.add_argument("--mode", choices=("studio", "platform"), default="studio")
    parser.add_argument("--port", type=int, default=os.getenv("ROBOT_AGENT_PORT", "8000"))
    parser.add_argument("--require-gateway-token", action="store_true",
                        help="Fail closed if the platform's device token is missing or short")
    args = parser.parse_args(argv)
    platform = args.mode == "platform"
    if args.require_gateway_token:
        if not platform:
            parser.error("--require-gateway-token requires --mode platform")
        if len(os.getenv("ROBOT_GATEWAY_TOKEN", "").strip()) < 32:
            parser.error("Set ROBOT_GATEWAY_TOKEN to at least 32 random characters")

    # 平台控制台没有用户登录，仅通过本机或 SSH 隧道访问。
    # 网关协议把令牌放在查询串，避免将握手 URL 写入访问日志。
    uvicorn.run(
        "backend.app:app" if platform else "backend.llm_app:app",
        host="127.0.0.1" if platform else os.getenv("ROBOT_AGENT_HOST", "127.0.0.1"),
        port=args.port,
        ws_max_size=1048576 if platform else 4096,
        access_log=not platform,
        log_level="warning" if platform else "info",
    )


if __name__ == "__main__":
    main()
