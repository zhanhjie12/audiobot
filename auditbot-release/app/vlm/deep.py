"""Opt-in local ONNX encoders. Download is explicit and separate from runtime."""
import argparse
from functools import lru_cache
import hashlib
import io
from pathlib import Path
import shutil
import tempfile
from urllib.request import urlopen

import numpy as np
from PIL import Image, ImageOps

from brain.deep_match import VERSION, pack

# Fixed revisions, no remote Python or pickle weights. Image towers only.
MODELS = {
    "dinov2-small": ("c2bb04a51fab207c420665f1946016107bffc701", "model_quantized.onnx",
                      "3afdc8bc63b50558d6e5770f5b799bb82455c2311183a2de43803f343a29d917"),
    "clip-vit-base-patch32": ("6b7c523703ae26e39be4b03774966f8571c7f523", "vision_model_quantized.onnx",
                              "583fd1110a514667812fee7d684952aaf82a99b959760c8d7dca7e0ab9839299"),
}


def checked(path, expected):
    if not path.is_file():
        return False
    h = hashlib.sha256()
    with path.open("rb") as f:
        for block in iter(lambda: f.read(1024*1024), b""):
            h.update(block)
    return h.hexdigest() == expected


def install(folder):
    folder.mkdir(parents=True, exist_ok=True)
    for name, (revision, filename, digest) in MODELS.items():
        dest = folder/(name+".onnx")
        if checked(dest, digest):
            print(name, "校验通过，跳过")
            continue
        if dest.exists():
            raise ValueError(f"已有文件与锁定版本不一致，请移开后重试 {dest}")
        url = f"https://huggingface.co/Xenova/{name}/resolve/{revision}/onnx/{filename}"
        print(name, "下载中", flush=True)
        with tempfile.TemporaryDirectory(dir=folder) as tmp:
            partial = Path(tmp)/"model.part"
            with urlopen(url, timeout=150) as response, partial.open("wb") as target:
                shutil.copyfileobj(response, target)
            if not checked(partial, digest):
                raise ValueError(f"{name} 权重校验失败")
            partial.replace(dest)


def tensor(image, dino):
    # Use the entire detection rather than a square centre crop that cuts off bottle caps.
    crop = ImageOps.contain(image.convert("RGB"), (224, 224), Image.Resampling.BICUBIC)
    rgb = Image.new("RGB", (224,224), (128,128,128))
    rgb.paste(crop, ((224-crop.width)//2, (224-crop.height)//2))
    mean = (.485, .456, .406) if dino else (.48145466, .4578275, .40821073)
    std = (.229, .224, .225) if dino else (.26862954, .26130258, .27577711)
    x = (np.asarray(rgb, dtype=np.float32)/255. - np.asarray(mean, np.float32))/np.asarray(std, np.float32)
    return np.ascontiguousarray(x.transpose(2,0,1)[None])


class Encoder:
    def __init__(self, folder):
        import onnxruntime as ort
        opt = ort.SessionOptions()
        opt.intra_op_num_threads = 3
        opt.inter_op_num_threads = 1
        opt.log_severity_level = 3
        self.sessions = []
        for name, (_, _, digest) in MODELS.items():
            path = Path(folder)/(name+".onnx")
            if not checked(path, digest):
                raise ValueError(f"视觉权重缺失或校验失败 {path}")
            self.sessions.append(ort.InferenceSession(str(path.resolve()), opt,
                                                     providers=["CPUExecutionProvider"]))

    def embed(self, image):
        dino, clip = self.sessions
        tokens = dino.run(["last_hidden_state"], {"pixel_values": tensor(image, True)})[0]
        vision = clip.run(["image_embeds"], {"pixel_values": tensor(image, False)})[0]
        return {"version": VERSION, "dino": pack(tokens[0,0], 384), "clip": pack(vision[0], 512)}

    def annotate_image(self, image, objects):
        # A scene-relative tone cue helps when paint or packaging has little chroma.
        reference = float(np.percentile(np.asarray(image.convert("L")), 90))
        for obj in objects:
            box = [round(x*image.size[i%2]/1000) for i,x in enumerate(obj["box"])]
            feature = self.embed(image.crop(box))
            if reference >= 40:
                bands = np.asarray(obj["stripes"]).reshape(12, 3)
                feature["relative_luma"] = round(float((bands @ [.299, .587, .114]).mean()/reference),4)
            obj["deep"] = feature

    def annotate(self, jpeg, objects):
        if not objects:
            return
        with Image.open(io.BytesIO(jpeg)) as image:
            self.annotate_image(image, objects)


@lru_cache(maxsize=1)
def load_encoder(folder):
    encoder = Encoder(folder)
    encoder.embed(Image.new("RGB", (224,224), "gray"))
    return encoder


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--dir", type=Path, required=True)
    p.add_argument("--install", action="store_true", help="显式下载缺少的模型")
    args = p.parse_args()
    if args.install:
        install(args.dir)
    load_encoder(str(args.dir.resolve()))
    print("双编码器推理通过", VERSION)


if __name__ == "__main__":
    main()
