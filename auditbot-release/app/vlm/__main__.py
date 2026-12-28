import argparse

from .server import create_app

if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="AuditBot 单图视觉理解看板")
    parser.add_argument("--port", type=int, default=5088)
    args = parser.parse_args()
    create_app().run(host="127.0.0.1", port=args.port, debug=False, use_reloader=False)
