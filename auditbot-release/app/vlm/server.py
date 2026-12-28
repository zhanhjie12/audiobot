"""Loopback-only inspection console. Uploaded files are processed in memory."""
from datetime import datetime
import hashlib
import json
import os
from pathlib import Path
import threading
from urllib.parse import urlsplit

from flask import Flask, jsonify, render_template, request, send_file

from .core import DEFAULT_QUESTION, MAX_BYTES, ModelError, check_result, infer, local, prepare, settings, valid_text
from .extract import SAMPLES


def data_dir():
    return Path(os.environ.get("VLM_DATA_DIR", "runtime/vlm")).resolve()


def replay(path, image):
    if not path.is_file():
        return None
    try:
        record = json.loads(path.read_text(encoding="utf-8"))
        if (not isinstance(record, dict) or record.get("version") != 1
                or not valid_text(record.get("question"), 400)
                or not valid_text(record.get("model"), 256)
                or type(record.get("latency_ms")) is not int or record["latency_ms"] < 0
                or datetime.fromisoformat(record["created_at"]).tzinfo is None):
            return None
        if record["image_sha256"] != hashlib.sha256(prepare(image.read_bytes())).hexdigest():
            return None
        check_result(record["result"])
        return record
    except (ValueError, KeyError, TypeError, OSError, ModelError):
        return None


def create_app(folder=None, cfg=None):
    app = Flask(__name__)
    app.config.update(MAX_CONTENT_LENGTH=MAX_BYTES + 64 * 1024,
                      TRUSTED_HOSTS=["127.0.0.1", "localhost"])
    cfg = cfg or settings()
    directory = folder or data_dir()
    busy = threading.Lock()
    files = {key: directory / (key + ".jpg") for key, *_ in SAMPLES}
    remote = not local(cfg.base_url)

    @app.after_request
    def protect(response):
        response.headers["Cache-Control"] = "no-store"
        response.headers["X-Content-Type-Options"] = "nosniff"
        response.headers["Content-Security-Policy"] = (
            "default-src 'self'; img-src 'self' blob:; frame-ancestors 'none'; base-uri 'none'")
        return response

    @app.get("/")
    def index():
        return render_template("index.html")

    @app.get("/api/session")
    def session():
        samples = []
        for key, title, source, seconds, _ in SAMPLES:
            if files[key].is_file():
                samples.append({"id": key, "title": title, "source": source, "seconds": seconds,
                                "url": "/api/images/" + key,
                                "record": replay(directory / (key + ".json"), files[key])})
        return jsonify(model=cfg.model, host=urlsplit(cfg.base_url).hostname, remote=remote,
                       question=DEFAULT_QUESTION, samples=samples)

    @app.get("/api/images/<key>")
    def image(key):
        if key not in files or not files[key].is_file():
            return jsonify(error="样本不存在"), 404
        return send_file(files[key], mimetype="image/jpeg")

    @app.errorhandler(413)
    def oversized(_):
        return jsonify(error="请使用 8 MB 以内的图片"), 413

    @app.post("/api/analyze")
    def analyze():
        # A browser cannot submit a cross-site multipart form with this custom header.
        if request.headers.get("X-AuditBot") != "image" or request.headers.get("Sec-Fetch-Site") == "cross-site":
            return jsonify(error="仅接受本站请求"), 403
        if remote and request.form.get("consent") != "yes":
            return jsonify(error="发送至外部模型前需要确认"), 403
        if not busy.acquire(blocking=False):
            return jsonify(error="已有分析正在运行，请稍后重试"), 429
        try:
            key = request.form.get("sample")
            upload = request.files.get("image")
            if key and upload is None and key in files and files[key].is_file():
                raw = files[key].read_bytes()
            elif not key and upload is not None:
                raw = upload.stream.read(MAX_BYTES + 1)
            else:
                return jsonify(error="请选择一张可用的图片"), 400
            question = request.form.get("question", "").strip()
            if request.form.get("mode") == "grounding":
                from .grounding import locate
                return jsonify(locate(cfg, prepare(raw), question))
            return jsonify(infer(cfg, prepare(raw), question))
        except ValueError as exc:
            return jsonify(error=str(exc)), 400
        except ModelError as exc:
            return jsonify(error=str(exc)), 502
        finally:
            busy.release()

    return app
