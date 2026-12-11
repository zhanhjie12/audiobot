from __future__ import annotations

import argparse
import asyncio
import logging

from .adapters import MockRobotAdapter
from .client import GatewayClient
from .config import load_config
from .runtime import EdgeRuntime


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="AuditBot Raspberry Pi Robot Gateway v2.1")
    parser.add_argument("--config", help="YAML 配置文件", default=None)
    parser.add_argument("--mode", choices=("mock", "ros2"), default=None)
    parser.add_argument("--server", dest="server_url", default=None, help="平台地址，例如 ws://192.168.1.10:8000")
    parser.add_argument("--robot-id", default=None)
    parser.add_argument("--name", default=None)
    parser.add_argument("--token", default=None)
    parser.add_argument("--verbose", action="store_true")
    return parser.parse_args()


async def async_main() -> None:
    args = parse_args()
    logging.basicConfig(
        level=logging.DEBUG if args.verbose else logging.INFO,
        format="%(asctime)s %(levelname)s %(name)s: %(message)s",
    )
    config = load_config(
        args.config,
        mode=args.mode,
        server_url=args.server_url,
        robot_id=args.robot_id,
        name=args.name,
        token=args.token,
    )
    if config.mode == "ros2":
        from .ros2_adapter import Ros2RobotAdapter

        adapter = Ros2RobotAdapter(config)
    else:
        adapter = MockRobotAdapter(config)
    runtime = EdgeRuntime(config, adapter)
    client = GatewayClient(config, runtime)
    try:
        await client.run_forever()
    finally:
        await client.close()


if __name__ == "__main__":
    try:
        asyncio.run(async_main())
    except KeyboardInterrupt:
        pass
