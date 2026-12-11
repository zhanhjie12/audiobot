"""Explicit arena commands: navigation never implies a visual search."""
import re

from brain.basic_commands import NUMBER, number_value, parse_basic_instruction


PREFIX = r"(?:(?:请|帮我|小车|让小车|先)\s*)*"
MOVE = r"(?:(?:导航|移动|行驶)?(?:到|去)|前往)"
SEARCH = r"(?:(?:原地|巡视后|巡视并|巡视|旋转|扫描)\s*)*(?:找(?:到)?|寻找|搜索|搜寻)\s*(?:杯子|cup)"
PHOTO = r"(?:[，,\s]*(?:并|然后)?(?:停车|停下|停止)?(?:拍照|拍照片|保存照片|拍照存证))?"


def parse_arena_instruction(text, cfg):
    """Plan only stated destinations/actions; unknown or partial commands do not move."""
    points = []

    def point(match):
        points.append({"x": number_value(match[1]), "y": number_value(match[2])})
        return f"@point{len(points)-1}@"

    # Protect decimal points and coordinate commas before splitting action clauses.
    unit = r"\s*(?:米|m)?\s*"
    text = re.sub(rf"[xX]\s*[=:：]?\s*({NUMBER}){unit}[，,\s]*[yY]\s*[=:：]?\s*({NUMBER}){unit}", point, text)
    text = re.sub(rf"[（(]\s*({NUMBER})\s*[,，]\s*({NUMBER})\s*[）)]{unit}", point, text)
    text = re.sub(rf"坐标\s*({NUMBER})\s*[,，]\s*({NUMBER}){unit}", point, text)
    clauses = re.split(r"[，,；;。\n]+|然后|接着|最后|再|并且", text)
    plan = []
    searching = False
    for clause in clauses:
        clause = re.sub(r"^" + PREFIX, "", clause.strip()).strip()
        if not clause:
            continue
        if searching and re.fullmatch(r"(?:发现即停[，,]?)?(?:停车|停下|停止)?(?:拍照|拍照片|保存照片|拍照存证)", clause):
            continue  # scan_capture already stops and saves a newly confirmed frame.
        search = re.search(SEARCH + PHOTO + r"[！!\s]*$", clause, re.I)
        destination = clause[:search.start()].strip() if search else clause
        destination = re.sub(r"(?:并|后)$", "", destination).strip()
        steps = []
        if destination:
            basic = parse_basic_instruction(destination)
            zone = re.fullmatch(MOVE + r"\s*([A-Z])\s*区(?:中心)?", destination, re.I)
            coords = re.fullmatch(MOVE + r"\s*(?:坐标(?:点)?\s*)?@point(\d+)@", destination)
            home = re.fullmatch(r"(?:返回|回到|回|回去|导航到|去)(?:起点|原点|[Ss](?:点)?)", destination)
            center = re.fullmatch(MOVE + r"\s*(?:场地)?(?:中心|中央)(?:点)?", destination)
            if zone:
                name = zone[1].upper()
                area = cfg["arena"]["zones"].get(name)
                if area is None:
                    return [], f"{name}区尚未配置实测点位；请使用地图坐标"
                steps = [{"skill": "go_to", "params": {"x": area["x"]+area["w"]/2, "y": area["y"]+area["h"]/2}}]
            elif coords:
                index = int(coords[1])
                if index >= len(points):
                    return [], "坐标格式不完整；未生成运动计划"
                steps = [{"skill": "go_to", "params": points[index]}]
            elif home:
                steps = [{"skill": "go_home", "params": {}}]
            elif center:
                fence = cfg["arena"]["fence"]
                steps = [{"skill": "go_to", "params": {"x": sum(p[0] for p in fence)/len(fence), "y": sum(p[1] for p in fence)/len(fence)}}]
            elif basic is not None:
                steps, reason = basic
                if not steps:
                    return [], reason
            else:
                return [], "请明确目的地或动作，例如：去A区、导航到(0.8,0.8)、返回起点、顺时针转100度、找杯子；不会自动巡视"
        if search:
            if not cfg.get("real", {}).get("detector_model"):
                return [], "杯子检测模型未配置；不执行搜索或之前的导航"
            steps.append({"skill": "scan_capture", "params": {"object": "cup"}})
        if not steps:
            return [], "未识别到完整指令；未生成运动计划"
        plan.extend(steps)
        searching = bool(search)
    return plan, "按明确指令导航或移动；仅在请求找杯子时搜索；执行前复核围栏与反馈"
