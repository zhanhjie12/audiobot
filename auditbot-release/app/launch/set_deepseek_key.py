"""Write/rotate a DeepSeek key with a hidden terminal prompt."""
import getpass
import os
from pathlib import Path
import tempfile

KEY_PATH = Path(__file__).resolve().parents[2] / "secrets/deepseek.key"


def save_key(key: str):
    key = key.strip()
    if not key or len(key) > 4096 or any(c.isspace() for c in key):
        raise ValueError("密钥须为一行非空文本")
    directory = KEY_PATH.parent
    directory.mkdir(mode=0o700, parents=True, exist_ok=True)
    if directory.is_symlink():
        raise ValueError("拒绝使用符号链接密钥目录")
    directory.chmod(0o700)
    fd, temporary = tempfile.mkstemp(prefix=".deepseek-", dir=directory)
    try:
        with os.fdopen(fd, "w", encoding="utf-8") as stream:
            stream.write(key + "\n")
        os.replace(temporary, KEY_PATH)
    finally:
        if os.path.exists(temporary):
            os.unlink(temporary)


if __name__ == "__main__":
    save_key(getpass.getpass("DeepSeek API key（输入隐藏）: "))
    print(f"已保存至 {KEY_PATH}，权限600。请重启正在运行的看板以读取新密钥。")
