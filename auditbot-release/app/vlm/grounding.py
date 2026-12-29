"""Qwen3-VL phrase grounding. Boxes use [left, top, right, bottom] in [0, 1000]."""
import io
import os
import time

from PIL import Image

from brain.instances import iou, validate_query
from .core import ModelError, request_json


PRESENCE = {"type": "object", "additionalProperties": False, "required": ["visible"],
            "properties": {"visible": {"type": "boolean"}}}
BOXES = {"type": "array", "items": {"type": "object", "required": ["bbox_2d", "label"],
         "additionalProperties": False, "properties": {
             "bbox_2d": {"type": "array", "items": {"type": "integer"}, "minItems": 4, "maxItems": 4},
             "label": {"type": "string"}}}}


def presence(value):
    if not isinstance(value, dict) or set(value) != {"visible"} or type(value["visible"]) is not bool:
        raise ModelError("目标存在性判断格式错误")
    return value["visible"]


def checked_boxes(value, phrase):
    if not isinstance(value, list) or not 1 <= len(value) <= 16:
        raise ModelError("存在性判断与定位数量不符，拒绝本帧")
    boxes = []
    for item in value:
        if (not isinstance(item, dict) or set(item) != {"bbox_2d", "label"}
                or not isinstance(item["label"], str) or item["label"].strip().casefold() != phrase.casefold()):
            raise ModelError("定位结果标签与请求不一致")
        box = item["bbox_2d"]
        if (not isinstance(box, list) or len(box) != 4 or
                not all(type(v) is int and 0 <= v <= 1000 for v in box)
                or box[0] >= box[2] or box[1] >= box[3]):
            raise ModelError("定位框格式或范围错误")
        if any(iou(box, other) > .7 for other in boxes):
            raise ModelError("定位框高度重合，无法区分实例")
        boxes.append(box)
    return sorted(boxes)


def describe(image, box, phrase):
    x1, y1, x2, y2 = box
    pixels = [round(v * image.size[i % 2] / 1000) for i, v in enumerate(box)]
    if pixels[2] - pixels[0] < 4 or pixels[3] - pixels[1] < 4:
        raise ModelError("定位框过小，无法复核")
    crop = image.crop(pixels)
    w, h = crop.size
    inner = crop.crop((w//5, h//8, w-w//5, h-h//8))
    signature = list(inner.resize((3, 3), Image.Resampling.BOX).tobytes())
    # Keep vertical label/cap structure while pooling across horizontal viewpoint shifts.
    stripes = list(inner.resize((1, 12), Image.Resampling.BOX).tobytes())
    rgb = inner.resize((1, 1), Image.Resampling.BOX).getpixel((0, 0))
    center = (x1 + x2)/2
    return {"name": phrase, "box": box, "appearance": signature, "stripes": stripes,
            "color": "#%02x%02x%02x" % rgb,
            "position": "left" if center < 1000/3 else "right" if center > 2000/3 else "center"}


def locate(cfg, jpeg, query, *, encoder=None):
    phrase = validate_query(query)
    if os.getenv("VLM_FORMAT", "json_schema") != "json_schema":
        raise ValueError("目标定位需要 VLM_FORMAT=json_schema")
    start = time.monotonic()
    check = f'图中能清晰看到{phrase}吗？必须类别和属性全部符合要求。仅当有充分证据时返回{{"visible":true}}，否则返回{{"visible":false}}。'
    record = request_json(cfg, jpeg, check, schema=PRESENCE, system=None, validator=presence, name="presence")
    visible = record.pop("result")
    objects = []
    if visible:
        prompt = f"请定位图中所有的{phrase}。输出JSON列表，每一项包括bbox_2d和label，未找到目标返回空列表。"
        boxes = request_json(cfg, jpeg, prompt, schema=BOXES, system=None,
                             validator=lambda v: checked_boxes(v, phrase), name="ground")["result"]
        with Image.open(io.BytesIO(jpeg)) as image:
            objects = [describe(image, b, phrase) for b in boxes]
        if encoder is not None:
            since = time.monotonic()
            encoder.annotate(jpeg, objects)
            record["reid_ms"] = round((time.monotonic()-since)*1000)
    record.update(question=phrase, mode="grounding", calls=1 + int(visible),
                  latency_ms=round((time.monotonic()-start)*1000), box_format="xyxy_1000",
                  result={"answer": f"定位到 {len(objects)} 个「{phrase}」候选" if visible else f"本帧未见「{phrase}」",
                          "objects": objects, "uncertain": ["单帧定位仅为候选，颜色为框内采样值"] if visible else []})
    return record
