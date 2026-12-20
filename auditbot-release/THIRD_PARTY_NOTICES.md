# 第三方来源与授权

| 内容 | 来源 / 版本 | 随附授权信息 |
| --- | --- | --- |
| micro-ROS ESP-IDF component | `micro-ROS/micro_ros_espidf_component`，提交 `5cd71f525eedc1e59a48e3a12184ba75b60b05b7` | `third_party/micro_ros_espidf_component/LICENSE`、`NOTICE`、`3rd-party-licenses.txt` |
| STL 雷达驱动 | 现有实车源码快照，package.xml 版本 3.0.0，含 STL19P 启动适配 | `ros2_ws/src/ldlidar_stl_ros2/LICENSE`（MIT） |
| Socket.IO 浏览器客户端 | 随现有看板提供的 `app/dashboard/socket.io.min.js` | 文件内原始版本与许可证头保留 |
| micro-ROS Agent / micro_ros_msgs | 固定提交见 `dependencies/agent.repos`，源码安装时获取 | 遵循各上游仓库许可证 |
| YOLO / Vosk 模型 | 下载地址与哈希见 `models/` | 发布包不含模型权重，遵循各自上游授权 |
| RT-DETRv2-S 模型 | `PekingU/rtdetr_v2_r18vd`，固定来源见 `models/README.md` | Apache-2.0，发布包仅记录来源 |

本次整理保留已有声明，不替项目原创部分选择新的整体开源许可证。第三方代码与上游原始声明不因目录整理而改变。
