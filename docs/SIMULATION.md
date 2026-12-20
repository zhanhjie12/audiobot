# 课程仿真 · Embodied-SimLite + ROS 2 Humble

此路径用于浏览器中的激光建图与导航。独立的[数字孪生看板](../README.md#运行数字孪生)无需此子模块。课程工作区默认使用 Humble，实车发布版使用 Jazzy，请分开环境。

## 获取仿真器

从仓库根目录运行。GitHub 下载的源码 ZIP 不含子模块，请使用 Git 克隆。

```bash
git submodule sync -- embodied-sim-lite
git submodule update --init --recursive -- embodied-sim-lite
git submodule status -- embodied-sim-lite
bash run_web_system.sh --check-sim
```

[课程上游](https://gitee.com/yfeng620/embodied-sim-lite)未提供原指针 `3de1719b`。本仓库恢复到历史版本 `bfb136b3309e0ba9880babfe794d2a3e6ab891f3`，它同时包含 Web 服务和 ROS 桥接所需的 V1.0 脚本。请按仓库指针检出，上游最新分支的文件名不同。检查模式仅读取和编译两个脚本，验证本机地址替换规则，不启动 ROS 或联网。

## 启动工作区

适用于已安装 ROS 2 Humble、colcon 并初始化 rosdep 的 Ubuntu 22.04。仿真服务与设备平台默认均使用 8000 端口，如需同时运行，请把设备平台改到 8001。

```bash
source /opt/ros/humble/setup.bash
rosdep install --from-paths ros2_slam_ws/src --ignore-src -r -y
python3 -m venv --system-site-packages .venv-sim
source .venv-sim/bin/activate
python -m pip install fastapi uvicorn websockets websocket-client
bash run_web_system.sh --no-rviz --no-browser
```

首次启动自动构建 `custom_slam`。打开 [仿真页面](http://127.0.0.1:8000/)，保持页面运行。启动器使用[准备脚本](../tools/prepare_sim.py)将运行副本放在 `logs/web_system_*/sim/`，使服务和桥接端都指向回环地址，原始子模块保持不变。使用 Ctrl+C 停止本次启动的进程。

## 验收与排查

1. 检查 `web.log` 和 `bridge.log`。浏览器和桥接端应连接到 `/ws/simulation`，网页可随仿真状态更新。
2. 在另一终端加载同一 ROS 环境和 `ros2_slam_ws/install/setup.bash`，执行 `ros2 topic hz /scan`、`ros2 topic hz /odom` 确认实时数据。
3. 查看 `system.log`，用 `ros2 topic echo /map --once` 检查建图结果。导航需另行验证目标点和轨迹。
4. 若无法连接 Gitee，请先恢复对上游的访问并重试初始化。若缺少 `rclpy`，请检查 ROS 环境和虚拟环境所用的系统 Python 是否匹配。
