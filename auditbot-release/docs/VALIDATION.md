# 发布验证

## RT-DETRv2-S 集成

2026-12-09 在 Windows CPU 环境加载 SHA-256 已核对的官方权重，对空白相机尺寸帧完成推理，
在 scikit-image 咖啡示例照片中检出 `cup`。本次验证覆盖模型加载、坐标映射、类别兼容和配置路径。
树莓派推理延迟、ROS 2 实车消息流和停车采证需要在目标环境验收。

## 原发布验证

验证日期：2026-12-08。只执行软件、模拟和隔离 ROS 测试；未启动实车服务、发布实车运动指令或烧录固件。

| 检查 | 结果 |
| --- | --- |
| 原项目应用测试基线 | 285 项通过 |
| 发布副本原有应用回归 | 285 项通过 |
| 配置资源路径、独立工作目录和绝对路径覆盖 | 新增 2 项通过 |
| 里程计到 TF，含独立 ROS Domain 89 投递 | 3 项通过 |
| 底盘控制器主机测试 | 通过，启用 AddressSanitizer / UndefinedBehaviorSanitizer |
| 电池低压阈值、消抖和恢复主机测试 | 通过，同上 |
| 蜂鸣器边界、时序与电池报警优先级主机测试 | 通过，同上 |
| 前端屏幕常亮、心跳与相机 JavaScript 测试 | 2 组通过 |
| 临时目录中含空格的新仓库路径 | 孪生网页、静态资源、health、环境脚本和启动器帮助通过 |
| systemd 模板 dry-run | 当前仓库路径与指定串口正确渲染，未写入实际用户服务 |
| Git 忽略规则 | 源码全部可提交；密钥、模型、环境、运行数据和构建产物被忽略 |
| 地图和测量记录 | 与原文件逐字节一致；arena/safety/gate/stem 参数保持一致 |
| 发布检查 | Python 和 Shell 语法、源码清洁度、敏感凭据特征及文件哈希清单检查通过 |

应用回归和路径测试在原机器已有 Python 环境中运行，没有将该虚拟环境复制到发布包。部分测试使用 ROS Domain 92，TF 投递测试使用 Domain 89，均与原实车 Domain 0 隔离。

## 重复检查

在已安装依赖并加载 ROS 环境的终端执行：

```bash
export PYTHONDONTWRITEBYTECODE=1
python3 tools/check_release.py
cd app
ROS_DOMAIN_ID=92 python -m pytest -q -p no:cacheprovider tests
node tests/test_screen_awake.js
node tests/test_live_link.js
cd ..
python -m pytest -q -p no:cacheprovider ros2_ws/src/robot_bringup/tests
```

固件主机测试示例（在仓库根目录）：

```bash
cc -std=c11 -Wall -Wextra -Werror -fsanitize=address,undefined -g \
  -I firmware/esp32s3/main firmware/esp32s3/main/drive_controller.c \
  firmware/esp32s3/tests/test_drive_controller.c -lm -o /tmp/auditbot-drive-test
/tmp/auditbot-drive-test
```

电池、蜂鸣器测试同样编译 `test_battery_alarm.c`、`test_buzzer_pattern.c`，无需链接控制器实现文件。

本次未执行从零联网安装依赖、ROS 工作空间完整重编译或 ESP-IDF 固件完整重编译。首次部署仍需按安装说明下载模型、构建 Agent/驱动及固件，并做实车验证。服务模板安装与迁移仅验证 dry-run；未替换原实车服务。

`tools/check_release.py` 面向干净源码目录：安装依赖、运行程序后生成的本机文件会使清洁度检查失败，应在单独的源码副本或打包前排除这些内容。修改源码后，需更新 `RELEASE_MANIFEST.json` 中对应文件的 SHA-256。
