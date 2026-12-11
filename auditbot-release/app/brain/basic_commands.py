"""Exact basic commands bypass probabilistic planning and old cached plans."""
import re

STOP = re.compile(r"(?:(?:请|马上|立即|立刻|现在|最后|小车|让小车|先)\s*)*(?:停止|停车|停下|停|stop|急停|紧急停止)[。！!\s]*", re.I)
CN_DIGITS = "零〇一二两三四五六七八九"
CN_INTEGER = r"(?:[一二两三四五六七八九]百(?:零[一二三四五六七八九]|[一二三四五六七八九]十[一二三四五六七八九]?)?|[一二两三四五六七八九]?十[一二三四五六七八九]?|[零〇一二两三四五六七八九])"
NUMBER = rf"(?:[+-]?(?:\d+(?:\.\d*)?|\.\d+)|{CN_INTEGER}(?:点[{CN_DIGITS}]+)?)"
FORWARD = re.compile(rf"(?:前进|向前(?:运动|移动|行驶|走)?|往前(?:运动|移动|行驶|走)?)\s*({NUMBER})\s*(厘米|cm|毫米|mm|米|m)", re.I)
TURN = re.compile(rf"(?:向)?(逆时针(?:旋转|转动|转)?|顺时针(?:旋转|转动|转)?|左转|右转|左旋转|右旋转|转动|旋转)\s*({NUMBER})\s*(度|°|deg)", re.I)


def is_stop_instruction(text):
    return isinstance(text, str) and STOP.fullmatch(text.strip()) is not None


def number_value(text):
    if not any(c in text for c in CN_DIGITS + "十百点"):
        return float(text)
    digits = dict(zip("零〇一二两三四五六七八九", (0,0,1,2,2,3,4,5,6,7,8,9)))
    integer, _, fraction = text.partition("点")
    value, pending = 0, 0
    for char in integer:
        if char in "十百":
            value += (pending or 1) * {"十":10,"百":100}[char]
            pending = 0
        else:
            pending = digits[char]
    return value + pending + (float("0." + "".join(str(digits[c]) for c in fraction)) if fraction else 0)


def parse_basic_instruction(text):
    text = text.strip()
    if is_stop_instruction(text):
        return [{"skill":"stop", "params":{}}], "请求立即停车并锁存；需重新解除后才能运动"
    # A search mission has conditional stopping and photography, not a fixed relative turn.
    if (re.search(r"(?:到|去|巡查)\s*[A-Z]\s*区", text, re.I) and
        re.search(r"找|寻找|检测|扫描", text) and re.search(r"杯子|cup", text, re.I) and
        re.search(r"拍照|照片", text)):
        return None
    if not re.search(r"前进|向前|往前|左转|右转|左旋转|右旋转|顺时针|逆时针|转动|旋转|后退|向后", text):
        return None
    steps = []
    for part in re.split(r"[，,；;。\n]+|然后|接着|最后|再", text):
        part = re.sub(r"^(?:请|小车|让小车|先)+", "", part.strip()).strip()
        if not part:
            continue
        forward, turn = FORWARD.fullmatch(part), TURN.fullmatch(part)
        if forward:
            distance = number_value(forward[1]) * {"厘米":.01,"cm":.01,"毫米":.001,"mm":.001,"米":1,"m":1}[forward[2].lower()]
            steps.append({"skill":"move_forward", "params":{"distance":distance}})
        elif turn:
            angle = number_value(turn[2])
            if turn[1].startswith(("左", "右", "顺时针", "逆时针")) and angle <= 0:
                return [], "带方向的转动指令请填写正的角度数值"
            steps.append({"skill":"turn", "params":{"angle_deg":-angle if turn[1].startswith(("右", "顺时针")) else angle}})
        elif is_stop_instruction(part):
            steps.append({"skill":"stop", "params":{}})
        else:
            return [], "基础动作需写清距离和单位或转角，例如前进10厘米、左转30度；当前不支持后退或无限运动"
    return steps, "确定性基础动作解析；距离5–50厘米，转角5–180度；执行时复核反馈与围栏"
