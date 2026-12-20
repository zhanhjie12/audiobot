"""Check a source-only release tree without importing ROS or using the network."""
import ast
import json
from pathlib import Path
import re
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
FORBIDDEN_DIRS = {".venv", "__pycache__", ".pytest_cache", "build", "install", "log",
                  "runtime", "managed_components", "secrets", "backups", "verification"}
FORBIDDEN_SUFFIXES = {".pyc", ".pyo", ".o", ".obj", ".a", ".so", ".bin", ".elf", ".log", ".pid",
                      ".pt", ".safetensors", ".key", ".pem"}
SECRETS = re.compile(rb"-----BEGIN (?:RSA |EC |OPENSSH )?PRIVATE KEY-----|sk-[A-Za-z0-9_-]{24,}")


def main():
    errors = []
    files = [p for p in ROOT.rglob("*") if p.is_file() and ".git" not in p.relative_to(ROOT).parts]
    for path in files:
        relative = path.relative_to(ROOT)
        if path.is_symlink():
            errors.append(f"symlink: {relative}")
        if FORBIDDEN_DIRS.intersection(relative.parts) or path.suffix in FORBIDDEN_SUFFIXES:
            errors.append(f"generated/local file: {relative}")
        if path.name in ("sdkconfig", "sdkconfig.old", "dependencies.lock"):
            errors.append(f"generated config: {relative}")
        if path.name == ".env" or (path.name.startswith(".env.") and path.name != ".env.example"):
            errors.append(f"local environment: {relative}")
        if SECRETS.search(path.read_bytes()):
            errors.append(f"possible credential: {relative}")
        if path.suffix == ".py":
            try:
                ast.parse(path.read_text(encoding="utf-8"), filename=str(relative))
            except SyntaxError as error:
                errors.append(f"Python syntax: {relative}: {error.msg}")
        if path.suffix == ".sh":
            result = subprocess.run(["bash", "-n", str(path)], capture_output=True, text=True)
            if result.returncode:
                errors.append(f"shell syntax: {relative}: {result.stderr.strip()}")
    manifest = ROOT / "RELEASE_MANIFEST.json"
    if manifest.exists():
        import hashlib
        saved = json.loads(manifest.read_text())
        actual = {p.relative_to(ROOT).as_posix(): hashlib.sha256(p.read_bytes()).hexdigest()
                  for p in files if p != manifest}
        if saved.get("sha256") != actual:
            errors.append("release manifest does not match the current source tree")
    if errors:
        print("\n".join(errors), file=sys.stderr)
        return 1
    print(f"Release check passed: {len(files)} files, no generated files or credential patterns; Python/shell syntax valid.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
