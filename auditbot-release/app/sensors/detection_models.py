"""Local inference backends for the ROS camera detector."""

from importlib.util import find_spec
from math import isfinite
from pathlib import Path


DEPENDENCIES = {
    "yolo": ("ultralytics", "torch"),
    "rtdetrv2": ("transformers", "torch", "torchvision"),
}
RTDETR_FILES = ("config.json", "preprocessor_config.json", "model.safetensors")


def validate_model_path(backend, path):
    if backend not in DEPENDENCIES:
        raise ValueError(f"未知的 detector_backend：{backend}（支持 yolo、rtdetrv2）")
    path = Path(path)
    if backend == "yolo":
        if not path.is_file():
            raise ValueError(f"detector_model 本地权重不存在：{path}")
    else:
        missing = [name for name in RTDETR_FILES if not (path / name).is_file()]
        if missing:
            raise ValueError(f"RT-DETRv2 模型目录 {path} 缺少：{', '.join(missing)}")
    return path


def missing_dependencies(backend):
    return [name for name in DEPENDENCIES[backend] if find_spec(name) is None]


def decode_rtdetr_predictions(result, id_to_label, width, height):
    # COCO ids differ from Ultralytics' contiguous indices. Publish names so the
    # navigation brain can resolve "cup" with the existing class_names mapping.
    predictions = zip(result["boxes"].tolist(), result["labels"].tolist(), result["scores"].tolist())
    for (x1, y1, x2, y2), label, score in predictions:
        name = id_to_label.get(label)
        if not name or name == "N/A" or not all(map(isfinite, (x1, y1, x2, y2, score))):
            continue
        x1, y1 = max(0., x1), max(0., y1)
        x2, y2 = min(float(width), x2), min(float(height), y2)
        if x2 > x1 and y2 > y1:
            yield (x1, y1, x2, y2), name, score


def create_predictor(backend, model_path, confidence):
    path = validate_model_path(backend, model_path)
    missing = missing_dependencies(backend)
    if missing:
        raise RuntimeError(f"检测器 {backend} 缺少依赖：{', '.join(missing)}")
    import torch

    torch.set_num_threads(2)  # Leave CPU capacity for localization, safety and camera.
    if backend == "yolo":
        from ultralytics import YOLO

        model = YOLO(str(path))

        def predict(frame):
            result = model.predict(frame, conf=confidence, device="cpu", imgsz=320, max_det=10, verbose=False)[0]
            return [(tuple(map(float, box.xyxy[0])), str(int(box.cls[0])), float(box.conf[0]))
                    for box in result.boxes]

        return predict

    from transformers import RTDetrImageProcessor, RTDetrV2ForObjectDetection

    processor = RTDetrImageProcessor.from_pretrained(str(path), local_files_only=True)
    model = RTDetrV2ForObjectDetection.from_pretrained(
        str(path), local_files_only=True, use_safetensors=True
    ).to("cpu").eval()

    def predict(frame):
        # OpenCV supplies BGR. Preserve the camera's native pixel coordinates
        # when mapping the detector's normalized boxes back to the ROS image.
        inputs = processor(images=frame[:, :, ::-1].copy(), return_tensors="pt")
        height, width = frame.shape[:2]
        sizes = torch.tensor([(height, width)])
        with torch.inference_mode():
            output = model(**inputs)
            result = processor.post_process_object_detection(
                output, target_sizes=sizes, threshold=confidence
            )[0]
        return list(decode_rtdetr_predictions(result, model.config.id2label, width, height))

    return predict
