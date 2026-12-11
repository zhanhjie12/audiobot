# ESP32-S3 micro-ROS 底盘固件

现有接口：订阅 `/cmd_vel`（`geometry_msgs/msg/Twist`）和
`/emergency_stop`（`std_msgs/msg/Bool`），以目标 50 Hz 发布 `/odom` 和 `/imu`，
以目标 2 Hz 发布 `/motor_status`（`std_msgs/msg/String`，JSON 格式）。
电机控制在独立的 100 Hz FreeRTOS 任务中执行，优先级高于 micro-ROS 任务。

## 电机板配置

已根据用户提供的引脚表配置亚博 microROS ESP32-S3 控制板，
`CONFIG_MOTOR_CONTROL_ENABLED=y`，驱动方式为 `MOTOR_DRIVER_DUAL_PWM`，频率 25 kHz。
厂家的[电机教程](https://www.yahboom.net/public/upload/upload-html/1708481463/Drive%20motor.html)
也使用双 PWM 输入，并给出相同的轮序。

| 接口 | 轮子位置 | PWM A / B | 编码器 A / B |
| --- | --- | --- | --- |
| M1 | 左前 | GPIO4 / GPIO5 | GPIO6 / GPIO7 |
| M2 | 左后 | GPIO15 / GPIO16 | GPIO47 / GPIO48 |
| M3 | 右前 | GPIO9 / GPIO10 | GPIO11 / GPIO12 |
| M4 | 右后 | GPIO13 / GPIO14 | GPIO1 / GPIO2 |

GPIO42（KEY1）已用作锁存急停，上拉输入、低电平有效，与厂家的
[按键教程](https://www.yahboom.net/public/upload/upload-html/1711444032/Button%20function.html)一致。
按下立即锁存，松开仍保持停车，通过 `/emergency_stop: false` 解除后才能接收新速度指令。
未配置额外的共用 `STBY/EN`，因为引脚表没有提供此信号。

代码保留两种输出方式，换板时须按驱动器选择：

- `MOTOR_DRIVER_PWM_IN1_IN2`：每个电机一个 PWM 和两个方向引脚。
- `MOTOR_DRIVER_DUAL_PWM`：每个电机两个 PWM 输入，`pwm_gpio` 保持 `-1`。

在 `main/motor_board.h` 修改四路电机引脚、方向符号及可选的共用
`STBY/EN` 和急停按钮 GPIO、电平。当前驱动适配只支持一个可选共用使能引脚；
其他引脚协议的驱动器需要添加对应适配。启动时会检查引脚是否合法、是否重复，
以及是否占用了编码器、IMU、UART、USB、flash/PSRAM 引脚。检查失败不会配置电机输出。

厂家推荐轮序是 M1=左前、M2=左后、M3=右前、M4=右后，
请确认实际装配一致。编码器原始计数的方向修正在 `main/mecanum_geometry.h`，
已根据悬空测试设为 `{-1, -1, +1, +1}`，由里程计和控制器共同使用。
正轮速指令下，实测 M1/M2 原始计数减小、M3/M4 增大，修正后反馈均为正。
电机输出极性单独由 `motor_board.h` 中每轮的 `direction_sign` 设置。
当前按左、右电机镜像装配假设设为 `{-1, -1, +1, +1}`：左轮正向时 B 输入 PWM，
右轮正向时 A 输入 PWM。编码器反馈已与电机指令同向；
实际轮子是否对应车体前进，仍需架空车轮目视确认。
轮子向车体前方滚动时，修正后的编码器计数应增加；正的轮速目标也应使轮子向前滚动。

运行 `idf.py menuconfig`，可在 `micro-ROS example-app settings`
中关闭或启用 `Enable motor outputs`。当前已启用；构建后需自行烧录。
上电初始化时 PWM 为零，随后待机执行制动；只有新速度指令
能启动电机。编码器初始化失败会禁止启动电机控制。

## 控制和停车行为

- 麦轮逆运动学使用与里程计共享的轮径、轮距参数。
  当前按实测轴距 144 mm、轮距 145 mm 设置半轴距 0.072 m、半轮距 0.0725 m。
  用户实测轮胎外径 60 mm；提供的 310 电机参数表标注编码器 13 线、减速比 1:20，
  配合四倍频计数，输出轴每转应为 13 × 20 × 4 = 1040 计数，与现配置一致。
  每转计数仍可通过实际车轮转动复核。这次尺寸修正主要影响旋转，
  纯前进的速度比例仍需核对轮径和编码器计数，并完成负载下整定。
- 平移速度模长限制为 0.20 m/s，转速为 ±1.0 rad/s；轮速峰值限制为 10 rad/s，
  超限时按比例缩放四轮目标。
- 四轮 PID 使用编码器实际采样间隔，有前馈及积分抗饱和；PWM 占空比限制为 70%。
  悬空实测原 40% 上限不能启动电机，现增加 50% 静摩擦前馈，再叠加速度前馈和 PID。
  此补偿只作用于非零轮速目标，零指令、急停及超时仍直接停车。
  `0.05 m/s` 已验证四轮启动；增益见 `main/drive_controller.h`，负载下尚未完成整定。
- 全零速度指令清空目标和积分，在下一个控制周期制动停车。
- 超过 300 ms 没有接收新的有效速度指令，清空目标和积分，停止驱动。
  当前板型以双输入高电平制动停车。这条保护不依赖 ROS executor，
  因此 Agent 停止或串口断开时仍可执行。
- `/emergency_stop: true` 锁存急停并制动停车，后续速度指令被忽略。
  `false` 解除软件锁存并清空旧指令；必须收到新的 `/cmd_vel` 才能运动。
- 配置的实体按钮每个控制周期读取，按下时锁存急停；松开后仍保持停止。
  按钮保持按下时，远程 `false` 不能解除锁存。
- 控制采样间隔异常（≤0 或 >50 ms）、非有限反馈、PWM/GPIO 操作错误及 ROS 严重错误
  会锁存故障并停止输出，故障需重启恢复。
- 非有限速度或非零 `linear.z` / `angular.x` / `angular.y` 会触发软件急停。
- 每轮目标过零或换向时清空该轮积分；电机输出换向先输出一个控制周期的零，
  再驱动相反方向。

当前板型设置 `MOTOR_STOP_BRAKE=1`：停车将双输入设置为高占空比，
与厂家示例的 `bdc_motor_brake` 一致。初始化失败时保持输入低电平。
换用其他驱动器时需核对制动真值表，或将此选项关闭以使用双低电平停车。
此软件没有实现切断电机供电的硬件急停。
MCU 整体卡死、复位及断电时的电机安全状态需要由驱动器使能电路和硬件急停保证。

`/cmd_vel` 使用 best-effort、depth=1；急停使用 reliable、depth=1。
`Twist` 没有源端时间戳，因此超时计算从 MCU 接收时刻开始，不能识别所有源端延迟。

## 联调命令

本机安装的是 ROS 2 Jazzy。每个 ROS 终端先加载工作空间环境，
`setup.bash` 会同时加载 `/opt/ros/jazzy`：

```bash
source ${AUDITBOT_ROOT}/ros2_ws/install/setup.bash
```

先退出 `idf.py monitor`（Ctrl+]），再启动 Agent；两者不能同时占用同一串口。
固件上电后会等待 Agent，允许先上电再启动 Agent。运行中重启 Agent 或发生严重
ROS 错误后仍需按控制板 RESET 键重新连接；尚未实现完整的自动断线重连。

固件 UART 波特率为 921600，Agent 需要匹配。串口设备按实际连接修改：

```bash
ros2 run micro_ros_agent micro_ros_agent serial --dev /dev/ttyUSB0 -b 921600
```

### Agent 服务

发布目录提供可迁移的用户级 `microros-agent.service` 模板，使用 921600 波特率。
按[部署说明](../../docs/DEPLOYMENT.md)填写实际串口并生成服务；安装器不会启动服务或启用开机启动。
需要开机启动时由部署者自行配置用户服务与 linger。查看、停止或重启：

```bash
systemctl --user status microros-agent.service
systemctl --user stop microros-agent.service
systemctl --user restart microros-agent.service
journalctl --user -u microros-agent.service -f
```

不要手动启动第二个 Agent，以免抢占同一串口。Agent 重启后，当前固件可能仍需按一次控制板 RESET
重新建立 micro-ROS 会话。发布整理未改动原实车上的服务。

电机输出已启用。首次烧录前先架空车轮，用低速指令确认四轮与编码器方向：

```bash
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist \
  '{linear: {x: 0.05, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}'
```

停止此发布进程后，固件应在最后一次有效接收指令后约 300 ms 加一个控制周期内
执行制动停车。保持速度发布时，可在另一终端触发急停，或直接按板上的 KEY1：

```bash
ros2 topic pub --once /emergency_stop std_msgs/msg/Bool '{data: true}'
```

验证持续发送速度指令也不能解除急停。先停止速度发布进程，再解除：

```bash
ros2 topic pub --once /emergency_stop std_msgs/msg/Bool '{data: false}'
```

解除后车轮应保持停止，重新启动速度发布进程才允许运动。
继续检查横移、转动、零指令停车、Agent 停止及实体按钮（如已接入）。
软件急停的网络传输延迟需在实车上测量；实体按钮的正常运行采样间隔目标为 10 ms。

## 定时运动测试

定时运动测试请使用 [定时控制脚本说明](docs/timed_motion.md)：

```bash
python3 ${AUDITBOT_ROOT}/firmware/esp32s3/tools/timed_motion.py --vx 0.10 --duration 6
```

脚本等待 Agent/控制板连接后才开始计时，默认每秒发布 10 次；正常结束发送零速。
它不会自动解除急停。Ctrl+C 或运动期间异常会发零速并锁存急停。
无需重刷固件；退出其他速度发布进程后执行，实际运动距离仍需独立测量。

原地角度闭环测试使用 IMU z 轴角速度积分，达到目标角度后自动停车：

```bash
python3 ${AUDITBOT_ROOT}/firmware/esp32s3/tools/angle_motion.py \
  --angle-deg 90 --wz 0.30 --log /tmp/turn_imu_90.json
```

该脚本同样不会自动解除急停；默认角度容差为 ±2°，超时或通信异常会锁存急停。
多次实验要写入同一个文件时，增加 `--append-log`；文件会保存为 JSON 数组：

```bash
python3 ${AUDITBOT_ROOT}/firmware/esp32s3/tools/timed_motion.py \
  --vx 0.10 --duration 10 --log /tmp/course_runs.json --append-log
```

## 电机不转时的检查

先确认 7.4 V 电池连接到 T 型接口，并打开板上的电源总开关。
USB 串口连接和 ROS 节点可见不能证明电机供电正常。
架空车轮后，在持续发送速度的同时查看：

```bash
source ${AUDITBOT_ROOT}/ros2_ws/install/setup.bash
ros2 topic echo /motor_status --field data
```

状态中的轮序为 M1/M2/M3/M4，轮速单位为 rad/s：

| 字段 | 含义与排查方法 |
| --- | --- |
| `ready` | 电机驱动是否完成初始化；`false` 时不会接受速度指令 |
| `rx` / `accepted` | 收到与接受的有效格式速度指令数；持续发布时两者应增加 |
| `estop` / `key1` | 急停锁存 / KEY1 按钮输入；按钮松开后还需发送 `false` 解除锁存 |
| `fault` | `none` 正常，`timing` 控制周期异常，`feedback` 反馈异常，`driver` PWM/GPIO 错误，`ros` 外部 ROS 故障；锁存故障需复位 |
| `active` / `age_ms` | 是否有尚未超时的运动指令 / 距最近指令的时间；发送间隔须小于 300 ms |
| `target` / `measured` | 四轮目标轮速 / 编码器实测轮速 |
| `encoder_counts` | 四轮未经方向修正的累计编码器计数；手动转动车轮时应变化 |
| `duty` | 四轮控制器请求的有符号占空比（换向保护可能暂时让硬件输出为零） |
| `pwm_ab` | M1 A/B、M2 A/B、M3 A/B、M4 A/B 最后成功设置的 PWM 值，范围 0–1023；停车制动时两路都为 1023 |
| `ros_errors` | ROS 非致命错误累计数；持续增加时先排查通信 |
| `battery_v` | GPIO3 ADC 校准后按厂家 4.03:1 分压比例计算的电池电压，单位 V；不可用时为 `null` |
| `battery_raw` / `battery_adc_mv` / `battery_error` | 电池 ADC 原始读数 / 引脚校准毫伏值 / ESP 错误码；不可用的读数为 `-1` |
| `battery_alarm_ready` / `battery_low` / `buzzer_on` | 独立电池监测任务及蜂鸣器 GPIO 正常 / 低压事件已锁存 / 蜂鸣器输出正在置高 |
| `buzzer_api` / `beep_busy` / `beep_requests` | 短鸣接口版本1 / 短鸣进行中 / 已开始执行的短鸣请求计数 |

语音唤醒可向 `/buzzer/beep` 发布 `std_msgs/msg/UInt8` 的1–3，产生对应次数的100ms短鸣、100ms间隔。忙时不累积请求；低压锁存或ADC异常时取消语音短鸣，保留电池报警优先权。ROS回调只提交请求，仍由原电池任务独占GPIO46；不改变电机状态。`app-colcon.meta` 需要3个发布者、3个订阅，修改后须重建micro-ROS静态库并核对生成的 `rmw_microxrcedds_c/config.h`，避免旧缓存仍只有2个订阅。车端使用和只预览语音的测试入口见[部署说明](../../docs/DEPLOYMENT.md)。

低电压提醒在 ESP32 的独立任务中运行，不依赖 ROS 或树莓派。每 100 ms 采样一次，
连续 10 次有效读数 ≤6.0 V 后，GPIO46 蜂鸣器仅短鸣 200 ms 一次。持续低压时不重复；
连续 10 次读数 ≥6.3 V 才清除低压状态、重新允许下次提醒。无效采样打断确认计数，
不会触发或清除低压状态。开机已经低压也会提醒；复位会清除事件锁存。
这项功能只作提醒，不会切断供电或自动关闭树莓派。

阈值、恢复电压及采样参数见 `main/battery_alarm.h`。可在主机验证判定逻辑：

```bash
cc -std=c11 -Wall -Wextra -Werror -I main tests/test_battery_alarm.c -lm -o /tmp/test_battery_alarm
/tmp/test_battery_alarm
```


`pwm_ab` 是软件成功设置的值，不是电压测量。
电池检测比例来自厂家的[电压检测教程](https://www.yahboom.net/public/upload/upload-html/1711444085/Battery%20voltage%20detection.html)，
该读数也不能代替电机驱动电源端的实测。
若 `rx` 不增加，检查发布话题和 Agent；若指令已接受、目标和占空比非零，但
`measured` 一直为零，则检查电机供电、接线、实际 PWM 波形以及启动死区。
当前 `linear.x: 1.0` 也会被限制为 0.20 m/s，不能用不断增大 ROS 速度绕过限制。
运行时不向 UART0 打印普通日志，以免干扰同一串口上的 micro-ROS 数据。

## 构建和逻辑测试

```bash
source ${IDF_PATH}/export.sh
idf.py build
```

控制核心可在主机上测试，无需连接电机：

```bash
cc -std=c11 -Wall -Wextra -Werror -fsanitize=address,undefined -g \
  -I main main/drive_controller.c tests/test_drive_controller.c -lm \
  -o /tmp/microros_test_drive_controller
/tmp/microros_test_drive_controller
```

测试覆盖运动学方向、限幅、零指令、超时边界、急停锁存与解除、按钮优先级、
非法输入、积分饱和、换向积分清除、含启动死区的闭环模型及永久故障。
悬空实测记录见 [电机排查记录](docs/motor_diagnosis.md)。
主机测试和固件编译不能替代实车接线、PID 整定及制动距离验证。
