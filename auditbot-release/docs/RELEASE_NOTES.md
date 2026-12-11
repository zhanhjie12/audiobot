# 发布目录整理记录

整理日期：2026-12-08。

## 迁移映射

| 原目录 | 发布目录 |
| --- | --- |
| `auditbot/auditbot_code` | `app/` |
| `microros_espidf` | `firmware/esp32s3/` |
| `lidar_ws/src` | `ros2_ws/src/` |
| 当前地图 `survey_20261015_110009` | `maps/survey_20261015_110009/` |
| micro-ROS 组件的受版本控制源码 | `third_party/micro_ros_espidf_component/` |
| 用户目录外的 Agent 启动脚本与服务 | `deploy/` 模板和脚本 |
| 有用的实车诊断脚本 | `tools/capture_drive_attempt.py` |

## 排除内容

未复制 `.venv`、密钥、模型权重、ROS/ESP-IDF build/install/log、Python 缓存、组件生成的 ROS 源码树与静态库、运行证据链、计划缓存、调试录制、旧 PID、历史验证材料、备份固件、旧地图、PPT 与视频。JSON 串口适配 `stem/`、旧课程 drive_base 消息包、micro_ros_setup 工具仓库及上游示例不进入当前主线发布包。

保留地图/测量原始数据和模型来源 JSON，因为它们是部署输入或可追溯信息。`points.json` 中历史来源路径是原始记录的一部分，不改写其哈希或测量内容。

## 迁移适配

- 启动脚本从自身位置确定仓库根目录，使用仓库根目录 `.venv` 和 `ros2_ws/install`。
- 实车配置的地图、测量记录和权重路径改为相对路径；加载时按 `app/` 解析。
- systemd 服务通过当前仓库路径与指定串口生成，不携带旧机器地址。
- 固件使用仓库内组件的相对路径；不携带旧的本机路径 lock 文件。
- `sdkconfig.defaults` 从最后保存的实际固件配置导出，保留 ESP32-S3、UART、flash 等参数。
- 固定 Agent/消息包提交，保留第三方许可证和模型来源；应用依赖按本机已安装版本记录。
- 当前场地坐标、围栏、限速、停车逻辑、话题和传感器外参保持原值。

现有实车目录保留用于运行和回退；本次清理针对新发布目录，没有替换正在使用的服务、烧录控制板或删除旧项目。
