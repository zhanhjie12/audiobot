"""Human-readable evidence for existing safety decisions; never relaxes limits."""
import math


def issue(code, summary, detail, recovery, **values):
    return {"code": code, "summary": summary, "detail": detail, "recovery": recovery, "values": values}


def localization_issue(msg, now, limits):
    recovery = "保持急停；核对地图、现场固定参照、雷达匹配和初始位姿，待定位重新收敛后再申请解除。"
    if msg.header.frame_id != "map":
        return issue("amcl_frame", "AMCL坐标系错误", f"收到坐标系 {msg.header.frame_id!r}，要求 map", recovery)
    age = now-msg.header.stamp.sec-msg.header.stamp.nanosec/1e9
    if not -.1 <= age <= 2:
        return issue("amcl_stamp", "AMCL消息时间异常", f"收到时源数据年龄 {age:.3f}秒，允许 -0.100～2.000秒", recovery, source_age_s=age, max_age_s=2)
    cov = msg.pose.covariance
    p, q = msg.pose.pose.position, msg.pose.pose.orientation
    if len(cov) != 36 or not all(math.isfinite(v) for v in (p.x, p.y, q.x, q.y, q.z, q.w, *cov)) or math.hypot(q.x,q.y,q.z,q.w)<1e-6:
        return issue("amcl_invalid", "AMCL位姿数据无效", "位置、四元数或协方差存在无效数值", recovery)
    failures, values = [], {}
    for axis, index, limit, unit in (("X",0,limits.get("max_pose_variance",.04),"m²"),
            ("Y",7,limits.get("max_pose_variance",.04),"m²"),
            ("航向",35,limits.get("max_yaw_variance",.12),"rad²")):
        value = cov[index]
        values[axis] = {"variance":value,"limit":limit,"unit":unit}
        if value < 0 or value > limit:
            text=f"{axis}方向方差 {value:.5f} {unit}，允许 0～{limit:.5f} {unit}"
            if value>=0:
                text+=f"（估计标准差约{math.sqrt(value)*100:.1f}厘米）" if unit=="m²" else f"（估计标准差约{math.degrees(math.sqrt(value)):.1f}°）"
            failures.append(text)
    if failures:
        return issue("amcl_covariance", "AMCL定位不确定性过大", "；".join(failures)+"。方差表示估计的不确定性，不是实测位置偏差。", recovery, axes=values)
    return None


def tf_issue(map_age, pose_age, limit=.5):
    recovery="保持急停；检查 AMCL、底盘TF、雷达/里程计时间同步，恢复新鲜且有效的坐标变换后再解除。"
    if not -1.5<=map_age<=2:
        return issue("map_tf_stale", "地图定位TF时间异常", f"map→odom 数据年龄 {map_age:.3f}秒，允许 -1.500～2.000秒", recovery, source_age_s=map_age)
    if not -.1<=pose_age<=limit:
        return issue("base_tf_stale", "车体定位TF时间异常", f"map→base_link 数据年龄 {pose_age:.3f}秒，允许 -0.100～{limit:.3f}秒", recovery, source_age_s=pose_age,max_age_s=limit)
    return None


def stream_issue(name, received, stamp, now, wall, limit):
    label={"pose":"融合位姿","odom":"里程计","scan":"激光雷达","motor":"底盘状态","safety":"安全门状态","brain":"大脑心跳","operator":"控制页面心跳","command":"运动指令"}.get(name,name)
    recovery={"operator":"保持控制页面在线；重新获取控制权，确认停车后再解除急停。",
        "scan":"检查雷达连接、扫描数据及时间同步，恢复后再解除。",
        "odom":"检查底盘连接、里程计时间同步及TF，恢复后再解除。"}.get(name,"保持急停；检查对应节点、连接和时间同步，恢复有效反馈后再解除。")
    if received is None:
        return issue(name+"_missing",label+"未收到",f"尚未收到有效{label}，新鲜度上限 {limit:.3f}秒",recovery,max_age_s=limit)
    receive_age=now-received
    source_age=wall-stamp if stamp is not None else None
    if not 0<=receive_age<=limit or source_age is not None and not -.1<=source_age<=limit:
        detail=f"接收间隔 {receive_age:.3f}秒，上限 {limit:.3f}秒"
        if source_age is not None:
            detail+=f"；源时间年龄 {source_age:.3f}秒，允许 -0.100～{limit:.3f}秒"
        return issue(name+"_stale",label+"过期或时间异常",detail,recovery,receive_age_s=receive_age,source_age_s=source_age,max_age_s=limit)
    return None


def reason_issue(reason, cfg=None, **values):
    cfg=cfg or {}
    names={
        "startup_estop":("启动保护停车","系统启动默认锁存停车，尚未请求解除。","确认定位和底盘就绪，获取控制权后显式解除。"),
        "operator_estop":("操作员请求停止","收到看板按钮或停止指令。","确认现场安全，显式解除后重新提交任务。"),
        "operator_stale":("控制页面失联停车","操作页面已断开或心跳超过允许间隔。","保持控制页面在线，重新获取控制权后再显式解除急停。"),
        "brain_stale":("大脑心跳中断","大脑节点没有在规定时间内提供心跳。","检查后端服务与节点运行，恢复后再申请解除。"),
        "command_stale":("运动指令过期","非零运动指令超过允许输入期限。","检查导航控制器与速度链路，恢复后重新提交任务。"),
        "physical_estop":("实体急停触发","底盘 KEY1 实体急停处于触发状态。","先释放实体按键，确认现场安全后在看板解除。"),
        "motor_estop":("底盘急停锁存","底盘仍报告急停；这可能是上位故障停车后的反馈，请同时查看首次原因。","先排除首次故障，再申请解除并等待底盘确认。"),
        "motor_not_ready":("底盘故障或未就绪","底盘未就绪或故障标志异常。","检查底盘供电、驱动器和固件故障，恢复后再解除。"),
        "fence":("车身或预测轨迹越界","当前完整车身或预测运动轨迹触及实测电子围栏。","保持停车，核对真实位置与地图；恢复到安全位置后重新定位。"),
        "cmd_vel_has_other_publishers":("速度控制出口冲突","检测到 /cmd_vel 发布者数量或身份不符合唯一出口要求。","退出重复的遥控/导航程序，只保留安全门控制出口。"),
        "invalid_command":("非法速度指令","速度指令包含无效数值、不支持的运动轴或横移。","检查速度指令来源，修正后再解除。"),
        "navigation_not_terminated":("旧导航尚未结束","仍存在未确认接受、取消或结束的导航目标。","等待目标取消和停稳确认，不重复启动新任务。"),
        "task_failure":("任务执行失败停车","任务反馈、导航结果或停止确认不满足执行要求。","查看任务失败的具体数值与阶段，排除原因后重新提交。"),
        "mounting_unconfirmed":("传感器安装未确认","实测安装参数尚未确认。","测量并核对安装参数后再运行。"),
        "arena_unconfirmed":("场地尚未确认","场地地图和点位测量尚未确认。","按最终场地测量地图、边界及点位。"),
        "localization_unavailable":("定位尚未建立","没有可用的 map 位姿。","按车辆真实位置初始化并检查雷达与地图匹配。"),
    }
    summary,detail,recovery=names.get(reason,("安全条件不满足",f"原因代码：{reason}","保持停车，检查对应反馈；条件恢复后再显式解除。"))
    if reason=="fence":
        seconds=cfg.get("safety",{}).get("prediction_s",.5)
        detail=f"当前车身或未来 {seconds:g}秒预测轨迹触及电子围栏；"+f"触发时位姿={values.get('pose','未知')}，速度={values.get('command','未知')}"
    if reason=="motor_not_ready":
        detail+=f" ready={values.get('ready','未知')}，fault={values.get('fault','未知')}"
    return issue(reason,summary,detail,recovery,**values)


def describe(diagnostic):
    return (diagnostic["summary"]+"："+diagnostic["detail"]) if diagnostic else ""
