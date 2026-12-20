# 设备联调平台 · 从本地模拟到云主机

平台入口为 [backend.app](../backend/app.py)。浏览器接收设备快照，网关主动注册并上报遥测、心跳和任务回执。控制权租约和在线连接保存在进程内，因此只启动一个服务进程。下文使用模拟网关，不向底盘下发指令。

## 本机验证

在 `auditbot-edge` 下使用 Python 3.12 虚拟环境。下面两个终端使用同一环境。

```bash
python -m pip install -r requirements.txt
python run.py --mode platform
```

```bash
curl -fsS http://127.0.0.1:8000/api/health
python -m edge_gateway --mode mock --server ws://127.0.0.1:8000 --robot-id demo-001
```

打开 [控制台](http://127.0.0.1:8000/)。检查健康响应中 `status` 为 `ok`，网关输出 `Gateway session established`，设备列表出现 `demo-001`。停止网关，观察设备连接状态变化。若工作台已占用 8000，给平台加 `--port 8001`，同步修改浏览器与网关地址。

## 私有云主机部署

目标环境为安装了 systemd、Git、Python 3.12 和 venv 的 Ubuntu 24.04。只允许受信任用户通过 SSH 登录及端口转发。设备令牌只保护网关接口，控制台与 REST 接口没有独立用户认证。保持 8000 仅监听回环地址，云安全组无需开放此端口。共享主机上的其他本地用户也可能访问控制台。

### 1. 安装服务

以下命令用于首次安装。已有安装先备份数据库和配置，保留现有令牌。应用目录由管理员管理，服务账户仅写入 `/var/lib/auditbot-platform`。

```bash
sudo useradd --system --user-group --no-create-home --shell /usr/sbin/nologin auditbot
sudo git clone --depth 1 https://github.com/zhanhjie12/audiobot.git /opt/auditbot
cd /opt/auditbot/auditbot-edge
sudo python3 -m venv .venv
sudo .venv/bin/python -m pip install -r requirements.txt
sudo install -d -m 0700 /etc/auditbot
sudo python3 - <<'PY'
from pathlib import Path
import os, secrets
os.umask(0o077)
template = Path("deploy/platform.env.example").read_text()
with Path("/etc/auditbot/platform.env").open("x") as stream:
    stream.write(template.replace("ROBOT_GATEWAY_TOKEN=", "ROBOT_GATEWAY_TOKEN=" + secrets.token_urlsafe(32)))
PY
sudo install -m 0644 deploy/auditbot-platform.service /etc/systemd/system/
sudo systemctl daemon-reload
sudo systemctl enable --now auditbot-platform
sudo systemctl is-active auditbot-platform
curl -fsS http://127.0.0.1:8000/api/health
```

[服务模板](../deploy/auditbot-platform.service)要求网关令牌至少 32 个字符。通过受信任的密钥管理渠道把相同的 `ROBOT_GATEWAY_TOKEN` 注入网关进程。令牌随 WebSocket 查询串传输，避免记录完整 URL，勿将令牌放入命令行或提交到 Git。

### 2. 建立隧道并验收

将 `user@cloud-host` 换成已授权的 SSH 登录地址。在浏览器和网关所在主机分别运行下列命令，两者在同一台机器时只需一个隧道。

```bash
ssh -NT -o ExitOnForwardFailure=yes -L 127.0.0.1:18000:127.0.0.1:8000 user@cloud-host
```

在网关主机另开终端，激活本地 `auditbot-edge` 环境并确认令牌已注入。

```bash
curl -fsS http://127.0.0.1:18000/api/health
python -m edge_gateway --mode mock --server ws://127.0.0.1:18000 --robot-id demo-cloud
```

用浏览器访问 [隧道控制台](http://127.0.0.1:18000/)，核对设备 `demo-cloud` 及遥测时间。健康检查通过只代表 HTTP 正常。还需确认浏览器 `/ws/platform` 收到 `snapshot`，网关收到 `hello_ack` 和携带原始序号的 `message_ack`。协议见[网关说明](GATEWAY_PROTOCOL.md)。

| 现象 | 检查方法 |
| --- | --- |
| 服务重启循环 | `sudo journalctl -u auditbot-platform -n 50 --no-pager`，检查配置路径、令牌长度、端口、数据库目录权限 |
| 网关握手被拒绝 | 确认两端的令牌一致，检查服务是否以 `--mode platform` 启动 |
| 需要停服 | 先停止模拟网关，再执行 `sudo systemctl disable --now auditbot-platform`，保留数据库与配置 |

以上是部署步骤和验收标准。云主机、树莓派与实车的联合验收需在目标环境单独完成。
