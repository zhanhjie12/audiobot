# 定时运动测试

脚本位于 `tools/timed_motion.py`，适用于当前 `/motor_status` 固件，无需重新烧录。
Agent 必须正在运行。脚本先接收新鲜的控制板状态、发现速度和急停订阅者，
随后从第一条速度指令开始计时。默认 10 Hz，以单调时钟安排发送和停止。

## 前进 6 秒

确认运动空间和急停按钮可用，退出其他 teleop 或 `/cmd_vel` 发布进程。
脚本不会自动解除急停；若控制板仍有急停锁存，确认可以运动后手动解除。

```bash
source ${AUDITBOT_ROOT}/ros2_ws/install/setup.bash

# 仅在确认可以运动后解除急停
ros2 topic pub --once /emergency_stop std_msgs/msg/Bool '{data: false}'

python3 ${AUDITBOT_ROOT}/firmware/esp32s3/tools/timed_motion.py \
  --vx 0.10 --duration 6
```

该命令在连接准备完成后发布目标速度 0.10 m/s，持续约 6 秒。
进程总时长包括连接准备和停车确认，通常大于 6 秒。
`elapsed_s` 是主机从第一条速度指令到第一条零速指令的间隔；
`timing_error_ms` 是它与请求时长的差值。ROS 2/Python/Linux 并非硬实时系统，
通信和车轮起停延迟仍存在，不能将发布时间直接视为车轮实际运动时间或精确距离。
以卷尺、量角器和实测起停计时进行校准。

## 其他用法

```bash
# 原地逆时针旋转：0.2 rad/s，持续 5 秒
python3 ${AUDITBOT_ROOT}/firmware/esp32s3/tools/timed_motion.py --wz 0.2 --duration 5

# 后退：0.05 m/s，持续 3 秒
python3 ${AUDITBOT_ROOT}/firmware/esp32s3/tools/timed_motion.py --vx -0.05 --duration 3

# 保存实验记录；已存在的文件不会被覆盖
python3 ${AUDITBOT_ROOT}/firmware/esp32s3/tools/timed_motion.py \
  --vx 0.10 --duration 6 --log /tmp/motion_run1.json

# 多次实验追加到同一个 JSON 数组文件
python3 ${AUDITBOT_ROOT}/firmware/esp32s3/tools/timed_motion.py \
  --vx 0.10 --duration 6 --log /tmp/course_runs.json --append-log

python3 ${AUDITBOT_ROOT}/firmware/esp32s3/tools/angle_motion.py \
  --angle-deg 90 --wz 0.15 --log /tmp/course_runs.json --append-log
```

`--append-log` 会保留已有记录；已有的单条 JSON 记录会自动转换为数组，后续每次
测试追加一条。未指定该选项时，脚本仍拒绝覆盖已有文件。

支持 `--vx`（向前 m/s）、`--vy`（向左 m/s）、`--wz`（逆时针 rad/s）、
`--duration`（秒）、`--rate`（10–20 Hz）、`--connect-timeout`（默认 10 秒）。
速度限幅和几何参数从仓库中的固件头文件读取；超出限幅会拒绝执行，避免固件
缩放后实际目标与请求不同。若修改了这些头文件，先将对应固件烧录后再执行。

## IMU 角度闭环旋转

固定时间旋转会受到电池、电机负载和地面摩擦影响。当前固件的 `/imu` 提供 z 轴
角速度而不提供姿态四元数；使用 `tools/angle_motion.py` 可先静止校准零偏，再
积分相对旋转角，达到目标后发送零速：

```bash
ros2 topic pub --once /emergency_stop std_msgs/msg/Bool '{data: false}'
python3 ${AUDITBOT_ROOT}/firmware/esp32s3/tools/angle_motion.py \
  --angle-deg 90 --wz 0.30 --tolerance-deg 2 \
  --timeout 15 --log /tmp/turn_imu_90.json
```

`--angle-deg` 为正时逆时针，负时顺时针；`--wz` 是速度大小。脚本要求 IMU
和控制板状态持续更新，默认容差为 ±2°，超时、状态断流或调度间隔超过 250 ms
会发零速并锁存软件急停。它只使用相对角度，不依赖磁北方向；短时旋转适合用来
校验实际转角，仍应观察车体是否真的停止并记录日志。

## 停车与异常

- 正常结束：主动发送零速，并等待新的状态报告确认没有活动指令。
- Ctrl+C/SIGTERM 或运动期间异常：发送零速及软件急停；下次执行前需手动解除。
- 启动前发现急停、故障、其他速度发布者或活动指令：拒绝开始，不发送速度。
- 运动期间状态超过 1.5 秒未更新、速度订阅断开、出现其他发布者，或主机
  发布间隔超过 250 ms：终止运行并尝试急停。
- 确认失败会返回非零退出码。通信完全中断或进程被 SIGKILL 杀死时，主机无法
  保证停止包送达；当前 MCU 仍有 300 ms 指令超时停车机制。

“停车确认”指 MCU 新状态中的 `active=false`（异常时同时要求 `estop=true`），
不能替代对物理车轮完全停止的观察。日志中的 `initial_battery_v` 来自板载 ADC。

## 模拟验证

```bash
source ${AUDITBOT_ROOT}/ros2_ws/install/setup.bash
python3 ${AUDITBOT_ROOT}/firmware/esp32s3/tests/test_timed_motion.py
```

测试使用独立 ROS Domain 87 的模拟控制板，验证连接等待不计入运动时长、到时发零速、
Ctrl+C 急停、急停禁止启动、断流停止、调度延迟停止、拒绝冲突发布者及非法参数。
不会向默认 ROS Domain 的实车发送命令；此测试不能替代实车起停及传输延迟测量。
