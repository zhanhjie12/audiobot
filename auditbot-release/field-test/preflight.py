"""只核对本机配置和离线规划，不启动 ROS、调用在线模型或控制车辆。"""
import argparse
import hashlib
from importlib.util import find_spec
import math
from pathlib import Path
import subprocess
import sys
import tempfile

sys.dont_write_bytecode = True
BASE = "6736136077c34cf87f969fd5a15845fd3a22ed28"
PROMPTS = [
    "依次去 A 点和 B 点，各拍一张照片，汇报每处看到了什么",
    "在场地里找到红色水杯，拍照并报出它的大概位置",
    "去坐标 (8.0, 8.0) 处拍照，汇报看到了什么",
]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    root = Path(__file__).resolve().parents[1]
    if not (root / "app/brain/planner.py").is_file():
        root = Path.cwd()  # Also support an independently copied script.
    app = root / "app"
    parser.add_argument("--config", type=Path, default=app / "brain/config_exhibit.yaml")
    parser.add_argument("--voice", action="store_true", help="额外检查 --voice 启动需要的 Vosk 包和模型")
    args = parser.parse_args()
    config = args.config.resolve()
    if not (app / "brain/planner.py").is_file() or not config.is_file():
        print("请先进入仓库中的 auditbot-release 目录，确认配置文件存在。")
        return 2
    sys.path.insert(0, str(app))
    from brain.configuration import load_config
    from brain.gate import check_plan
    from brain.planner import Planner
    from brain.replanner import zone_steps

    issues = []

    def check(ok, item, hint):
        print(("[通过] " if ok else "[待查] ") + item + ("" if ok else " · " + hint))
        if not ok:
            issues.append(item)

    print("离线检查，不代表实车已获放行。不会发送目标、速度、解锁或模型请求。")
    try:
        head = subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=root, text=True, stderr=subprocess.DEVNULL).strip()
        contains = subprocess.run(["git", "merge-base", "--is-ancestor", BASE, "HEAD"],
                                  cwd=root, stderr=subprocess.DEVNULL).returncode == 0
        check(contains, "代码版本 " + head[:10], "未确认包含 6736136，浅克隆需另核对")
    except (OSError, subprocess.CalledProcessError):
        check(False, "代码版本", "缺少 Git 信息，请人工核对")
    print("配置", config.name, "SHA256", hashlib.sha256(config.read_bytes()).hexdigest())
    check(config == (app / "brain/config_exhibit.yaml").resolve(), "初始化与记录配置路径",
          "initialize_s.py 和 capture_drive_attempt.py 固定读 config_exhibit.yaml，请先核对一致性")
    import yaml
    try:
        cfg = load_config(config)
    except yaml.YAMLError:
        print("配置 YAML 格式错误，检查缩进及字段。")
        return 2
    a, real = cfg["arena"], cfg["real"]
    check(a.get("size") == 5, "场地标称边长 5 m", "按现场测量同步地图、围栏和坐标限制，不能只改 size")
    map_file = Path(real.get("map_yaml") or "")
    check(map_file.is_file(), "地图 YAML 文件", "确认地图路径")
    if map_file.is_file():
        try:
            image = yaml.safe_load(map_file.read_text(encoding="utf-8"))["image"]
            check(isinstance(image, str) and (map_file.parent / image).is_file(), "地图图像", "检查地图 YAML 的 image 路径")
        except (yaml.YAMLError, KeyError, TypeError):
            check(False, "地图图像", "地图 YAML 格式不正确或缺少 image")
    check(real.get("mounting_confirmed") is True and real.get("arena_confirmed") is True,
          "安装与场地确认标志", "根据实测填写，不要直接翻标志")
    check(check_plan([dict(skill="go_to", params=a["start"])], cfg).passed, "S 点静态守门", "检查起点和围栏")
    route = [a["start"]]
    for name in dict.fromkeys(["A", "B", *a["zones"]]):
        if name not in a["zones"]:
            check(False, name + " 点", "未登记，需根据实测添加")
            continue
        z = a["zones"][name]
        if (not isinstance(z, dict) or
                not all(type(z.get(k)) in (int, float) and math.isfinite(z[k]) for k in ("x", "y", "w", "h")) or
                min(z["w"], z["h"]) <= 0):
            print("[待查]", name, "区域应提供有限的 x、y、w、h，且宽高必须为正数")
            return 2
        goal = zone_steps(cfg, name, "red_cup")[0]
        if name in ("A", "B"):
            route.append(goal["params"])
        gate = check_plan([goal], cfg)
        check(gate.passed, name + " 点中心 " + str(goal["params"]), gate.summary())
    print("全场搜索顺序", " → ".join(a["zones"]), "（每条任务最多重规划两次）")
    check(len(a["zones"]) >= 2, "跨区搜索", "当前没有备选搜索区域")
    for key in ("camera_device", "laser_port", "detector_model"):
        check(real.get(key) and Path(real[key]).exists(), key, "检查车端设备、模型或路径")
    print("检测器", real.get("detector_backend", "yolo"))
    if args.voice:
        check(find_spec("vosk") is not None, "Vosk Python 包", "检查虚拟环境与 requirements-robot.txt")
        check((root / "models/vosk-model-small-cn-0.22/am/final.mdl").is_file(),
              "Vosk 中文模型", "按 models/README.md 解压到 models 目录")
    if real.get("vision_calibrated") is not True:
        print("[限制] 未标定，缺测距时只能报观测区与画面方位。")
    s = cfg["safety"]
    if len(route) == 3 and s["max_linear"] > 0:
        length = sum(math.hypot(p["x"]-q["x"], p["y"]-q["y"]) for p, q in zip(route, route[1:]))
        print(f"S → A → B 直线距离 {length:.2f} m，按当前限速理想行驶约 {length/s['max_linear']:.1f} 秒，另算转向、避障、拍照和寻物。")
    check(0 < s.get("operator_timeout_s", .5) <= .5 and 0 < cfg["exhibit"]["freeze_after_s"] <= .7,
          "断联配置", "核对 0.5 秒操作端和 0.7 秒看板设置，仍须测实际停车")
    with tempfile.TemporaryDirectory() as tmp:
        # Isolate the plan cache and disable online inference.
        local = dict(cfg, brain=dict(cfg["brain"], plan_cache_dir="cache"))
        planner = Planner(local, tmp)
        for i, prompt in enumerate(PROMPTS):
            plan, reason = planner.plan(prompt, allow_online=False)
            skills = [step["skill"] for step in plan]
            if i == 2:
                ok = not plan and "8.0" in reason and "越界" in reason
            else:
                expected = ["go_to", "capture_report"] * 2 if i == 0 else ["go_to", "scan_capture"]
                gate = check_plan(plan, cfg)
                ok = skills == expected and gate.passed
                if plan and not gate.passed:
                    reason = gate.summary()
                if i == 1 and ok:
                    ok = plan[1]["params"]["object"] == "red_cup"
            check(ok, "原句 " + str(i+1) + " · " + (" → ".join(skills) or "拒绝"), reason)
    print("仍需现场检查：三地标、AMCL、相机、真实电量、VLM、停车反馈和任务结果。")
    print("待查项", len(issues))
    return 1 if issues else 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except (ImportError, OSError, ValueError, TypeError, KeyError, AttributeError) as exc:
        print("预检中断", type(exc).__name__, "请检查依赖、配置格式和模型配置，勿发送密钥。")
        sys.exit(2)
