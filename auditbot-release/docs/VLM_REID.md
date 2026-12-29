# 第八阶段 · 同类物体的跨视角重识别

在 A 点记录一只瓶子，换个角度再找它。系统先检查目标类别、两帧观测和空间位置，再比较两个观察点各自看到的外观。看板显示 DINOv2、CLIP 的相似度，便于复查为什么两个观察点会共用一个编号。相似度不是识别概率。

## 复现实车视频对照

进入 `auditbot-release/app`，按[实时推理手册](VLM_REALTIME.md)准备 FFmpeg、FFprobe、llama.cpp、Qwen3-VL-2B-Instruct-Q8_0 和配套视觉投影文件。关闭占用显卡的旧推理服务。替换下面的模型目录和两段原片路径。

```bash
python -m pip install -r ../requirements-reid.txt
python -m vlm.deep --dir "D:/AuditBot-VLM/reid" --install
python -m vlm.reid_eval --bundle "D:/AuditBot-VLM" --reid-dir "D:/AuditBot-VLM/reid" --backend vulkan --board "D:/videos/演示视频_看板侧.mp4" --vehicle "D:/videos/演示视频_实车侧.mp4"
```

安装命令只下载缺少的 [DINOv2-Small](https://huggingface.co/Xenova/dinov2-small) 和 [CLIP ViT-B/32](https://huggingface.co/Xenova/clip-vit-base-patch32) 量化 ONNX 图像模型。版本和 SHA-256 固定在 `app/vlm/deep.py`。已有文件校验通过就跳过，不匹配时停止。去掉 `--install` 可以离线校验并试跑两个编码器。没有 Vulkan 时可用 `--backend cpu` 运行 VLM。两个特征编码器始终在 CPU 上运行。

命令退出码为 0 表示任务回放、两组外观对照和跨视角证据检查均通过。打开新生成的 `runtime/reid/<运行时间>/` 目录。

- `index.html` 展示[主动探索任务](VLM_EXPLORE.md)。核对重启后 C 点是否找回 A 点编号，B 点另一只瓶子是否保持独立编号，再核对从空记忆开始的探索。
- `reid.html` 和 `additional/reid.html` 分别展示主组、补充组。切换彩色和灰度，核对每对样本的标签、原方案与融合方案判断。每组只展示自己的 15 对。
- `reid.json` 记录逐对结果及提取耗时，`features.json` 保存实验描述子。原图、特征和运行记录请保存在本地。

## 本次回放结果

从看板原片裁出相机画面。主组白瓶起始秒为 22、30、116，黄瓶为 50、58、106。补充组白瓶为 24、32、118，黄瓶为 46、60、74。每个起点与下一秒构成双帧观测。每组六次观测两两配对，包含 6 对同一物体、9 对不同物体。标签只用于评分，外观对照不输入坐标或实例编号。灰度实验沿用彩色帧的定位框，对去色像素重新提取特征。

| 两组合计 | 原方案判对 | 融合方案判对 | 误合并 | 漏认 |
| --- | ---: | ---: | ---: | ---: |
| 彩色 | 30/30 | 30/30 | 0 → 0 | 0 → 0 |
| 灰度 | 12/30 | 30/30 | 18 → 0 | 0 → 0 |

两组样本均参与调参，只有白瓶和黄瓶两个实物。灰度化用于削弱颜色线索。该结果只描述本次录像，无法推算同款包装或新场景的准确率。融合方案同时改变了深度特征和明暗、颜色权重。任务回放使用真实视频与本地模型，独立检测框、位姿、测距及运动由回放程序模拟。

## 从图像到实例编号

1. 保留目标框长宽比，补边到 224 × 224。提取 DINOv2 的 384 维特征和 CLIP 的 512 维图像向量，按版本量化保存。
2. 两个点位各有两帧，逐模型计算四个余弦相似度。综合均值和各帧最佳匹配中的最低分，避免单张相似图像主导判断。
3. 外观冲突、特征不完整或任一模型相似度过低时拒绝关联。通过后按 60% DINOv2、40% CLIP 计算深度特征距离，再融合原外观代价、色彩强度和相对场景亮度。实际任务仍需满足几何、时序、授权和歧义检查。

## 在实车上按需启用

默认不开启。在运行 `LocalObserver` 的主机和 Python 环境内安装依赖和权重。仅把 Qwen 推理服务转发到另一台电脑不会转移特征提取工作。从 `auditbot-release/app` 执行以下命令。

```bash
export AUDITBOT_REID_DIR="$HOME/AuditBot-VLM/reid"
python3 -m pip install -r ../requirements-reid.txt
python3 -m vlm.deep --dir "$AUDITBOT_REID_DIR" --install
```

在同一终端按[实时推理手册](VLM_REALTIME.md)完成只读检查，先试 `视觉定位：原地找「瓶子」，拍照复核`。检查帧时限和设备负载。启用后场景记忆按特征版本隔离，需要重新采集目标编号。关闭时执行 `unset AUDITBOT_REID_DIR` 并重启进程。

跨点测试还需要[第六阶段](VLM_EXPLORE.md)列出的相机标定、同步测距和已授权观察点。默认展位只配置 A 点。请先在新场景用两只同款瓶子测试遮挡、远近变化和错认，再评估部署效果。
