"""Render user service files for this checkout; never enable or start services."""
import argparse
from pathlib import Path
import subprocess

ROOT = Path(__file__).resolve().parents[1]


def systemd_escape(value):
    if any(c in value for c in ('\n', '\r', '\0')):
        raise ValueError("invalid systemd value")
    return value.replace("\\", "\\\\").replace('"', '\\"').replace("%", "%%")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--agent-port", required=True, help="ESP32 serial device path")
    parser.add_argument("--dry-run", action="store_true")
    args = parser.parse_args()
    destination = Path.home() / ".config/systemd/user"
    for template in sorted((ROOT / "deploy/systemd").glob("*.in")):
        content = template.read_text().replace("@ROOT@", systemd_escape(str(ROOT)))
        content = content.replace("@AGENT_PORT@", systemd_escape(args.agent_port))
        target = destination / template.name.removesuffix(".in")
        if args.dry_run:
            print(f"# {target}\n{content}")
        else:
            destination.mkdir(parents=True, exist_ok=True)
            target.write_text(content)
            print(target)
    if not args.dry_run:
        subprocess.run(["systemctl", "--user", "daemon-reload"], check=True)
        print("服务已安装；尚未启动或启用开机启动。")


if __name__ == "__main__":
    main()
