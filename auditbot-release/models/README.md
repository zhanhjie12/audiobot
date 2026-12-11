# 模型资源

发布包只保留下载来源和 SHA-256，不包含权重。文件名保持不变，以匹配实车配置和语音默认参数。

| 文件 | 来源 | SHA-256 |
| --- | --- | --- |
| `yolo11n.pt` | https://github.com/ultralytics/assets/releases/download/v8.3.0/yolo11n.pt | `0ebbc80d4a7680d14987a577cd21342b65ecfd94632bd9a8da63ae6417644ee1` |
| `vosk-model-small-cn-0.22.zip` | https://alphacephei.com/vosk/models/vosk-model-small-cn-0.22.zip | `3af8b0e7e0f835ae9d414ce5df580237a3cfb08d586c9fbbb0f7ff29ad5b14ba` |

在本目录下载后，使用 `sha256sum` 与表中校验值比较。解压 Vosk 为 `models/vosk-model-small-cn-0.22/`。YOLO 使用 COCO 类别 41（cup）。模型获取及再分发遵循各自上游授权；本仓库不重新授予模型权重许可。来源记录沿用原实车项目，整理时未重新联网下载。
