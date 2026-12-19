"""Phantom AI image detection (YOLOv8n on ONNX Runtime, CPU, offline).

Detects 80 common object classes in a photo, draws boxes, and writes an alert
JSON file.  It is a pre-trained model (COCO classes); it is not trained on
WAM-1 data.  Use it as the first block of the coastal/mangrove alert idea:
objects such as boats, people and vehicles are reported as alert packets.

Usage:
    python detect.py --image samples/coast_test.jpg --out runs
    python detect.py --image x.jpg --conf 0.35 --watch boat,person,car
"""
from __future__ import annotations

import argparse
import json
import time
from pathlib import Path
from typing import Any

import numpy as np
from PIL import Image, ImageDraw

INPUT_SIZE = 640
MODEL_PATH = Path(__file__).resolve().parent / "models" / "yolov8n.onnx"

COCO_CLASSES = [
    "person", "bicycle", "car", "motorcycle", "airplane", "bus", "train", "truck",
    "boat", "traffic light", "fire hydrant", "stop sign", "parking meter", "bench",
    "bird", "cat", "dog", "horse", "sheep", "cow", "elephant", "bear", "zebra",
    "giraffe", "backpack", "umbrella", "handbag", "tie", "suitcase", "frisbee",
    "skis", "snowboard", "sports ball", "kite", "baseball bat", "baseball glove",
    "skateboard", "surfboard", "tennis racket", "bottle", "wine glass", "cup",
    "fork", "knife", "spoon", "bowl", "banana", "apple", "sandwich", "orange",
    "broccoli", "carrot", "hot dog", "pizza", "donut", "cake", "chair", "couch",
    "potted plant", "bed", "dining table", "toilet", "tv", "laptop", "mouse",
    "remote", "keyboard", "cell phone", "microwave", "oven", "toaster", "sink",
    "refrigerator", "book", "clock", "vase", "scissors", "teddy bear", "hair drier",
    "toothbrush",
]
DEFAULT_WATCH = ["boat", "person", "car", "truck", "bus", "airplane", "bird"]


def letterbox(image: Image.Image, size: int = INPUT_SIZE) -> tuple[np.ndarray, float, int, int]:
    """Resize keeping aspect ratio and pad with grey. Returns NCHW float tensor."""
    w, h = image.size
    scale = min(size / w, size / h)
    nw, nh = int(round(w * scale)), int(round(h * scale))
    resized = image.convert("RGB").resize((nw, nh), Image.BILINEAR)
    canvas = Image.new("RGB", (size, size), (114, 114, 114))
    pad_x = (size - nw) // 2
    pad_y = (size - nh) // 2
    canvas.paste(resized, (pad_x, pad_y))
    arr = np.asarray(canvas, dtype=np.float32) / 255.0
    tensor = np.transpose(arr, (2, 0, 1))[None, ...]
    return np.ascontiguousarray(tensor), scale, pad_x, pad_y


def box_iou(a: list[float], b: list[float]) -> float:
    """Intersection over union of two [x1, y1, x2, y2] boxes."""
    ix1, iy1 = max(a[0], b[0]), max(a[1], b[1])
    ix2, iy2 = min(a[2], b[2]), min(a[3], b[3])
    inter = max(0.0, ix2 - ix1) * max(0.0, iy2 - iy1)
    area_a = max(0.0, a[2] - a[0]) * max(0.0, a[3] - a[1])
    area_b = max(0.0, b[2] - b[0]) * max(0.0, b[3] - b[1])
    union = area_a + area_b - inter
    return inter / union if union > 0 else 0.0


def nms(detections: list[dict[str, Any]], iou_thres: float = 0.45) -> list[dict[str, Any]]:
    """Class-aware non-maximum suppression. Keeps the best box for each object."""
    keep: list[dict[str, Any]] = []
    by_class: dict[int, list[dict[str, Any]]] = {}
    for d in detections:
        by_class.setdefault(d["class_id"], []).append(d)
    for items in by_class.values():
        items.sort(key=lambda d: d["confidence"], reverse=True)
        selected: list[dict[str, Any]] = []
        for cand in items:
            if all(box_iou(cand["box"], s["box"]) < iou_thres for s in selected):
                selected.append(cand)
        keep.extend(selected)
    keep.sort(key=lambda d: d["confidence"], reverse=True)
    return keep


def decode(output: np.ndarray, scale: float, pad_x: int, pad_y: int,
           orig_w: int, orig_h: int, conf_thres: float) -> list[dict[str, Any]]:
    """Turn raw YOLOv8 output (1, 84, 8400) into scaled detections."""
    pred = np.asarray(output)
    if pred.ndim == 3:
        pred = pred[0]
    if pred.shape[0] != 84 and pred.shape[1] == 84:
        pred = pred.T
    boxes = pred[:4, :].T          # cx, cy, w, h in letterbox pixels
    scores = pred[4:, :].T         # 80 class scores (already sigmoid)
    class_ids = scores.argmax(axis=1)
    confs = scores[np.arange(scores.shape[0]), class_ids]
    mask = confs >= conf_thres
    out: list[dict[str, Any]] = []
    for (cx, cy, bw, bh), cls, conf in zip(boxes[mask], class_ids[mask], confs[mask]):
        x1 = (cx - bw / 2 - pad_x) / scale
        y1 = (cy - bh / 2 - pad_y) / scale
        x2 = (cx + bw / 2 - pad_x) / scale
        y2 = (cy + bh / 2 - pad_y) / scale
        x1, x2 = max(0.0, min(float(orig_w), x1)), max(0.0, min(float(orig_w), x2))
        y1, y2 = max(0.0, min(float(orig_h), y1)), max(0.0, min(float(orig_h), y2))
        if x2 <= x1 or y2 <= y1:
            continue
        out.append({
            "class_id": int(cls),
            "label": COCO_CLASSES[int(cls)],
            "confidence": round(float(conf), 4),
            "box": [round(float(x1), 1), round(float(y1), 1),
                    round(float(x2), 1), round(float(y2), 1)],
        })
    return nms(out, 0.45)


class Detector:
    def __init__(self, model_path: Path | str = MODEL_PATH, conf: float = 0.25,
                 watch: list[str] | None = None):
        import onnxruntime as ort

        self.session = ort.InferenceSession(str(model_path), providers=["CPUExecutionProvider"])
        self.input_name = self.session.get_inputs()[0].name
        self.conf = conf
        self.watch = set(watch or DEFAULT_WATCH)

    def detect(self, image_path: Path | str) -> dict[str, Any]:
        image = Image.open(image_path).convert("RGB")
        tensor, scale, pad_x, pad_y = letterbox(image)
        t0 = time.perf_counter()
        output = self.session.run(None, {self.input_name: tensor})[0]
        infer_ms = (time.perf_counter() - t0) * 1000.0
        detections = decode(output, scale, pad_x, pad_y, image.width, image.height, self.conf)
        alerts = [
            {
                "type": "object_detected",
                "class": d["label"],
                "confidence": d["confidence"],
                "box": d["box"],
            }
            for d in detections if d["label"] in self.watch
        ]
        counts: dict[str, int] = {}
        for d in detections:
            counts[d["label"]] = counts.get(d["label"], 0) + 1
        return {
            "image": str(image_path),
            "width": image.width,
            "height": image.height,
            "model": "YOLOv8n ONNX (COCO, 80 classes), CPU onnxruntime",
            "inference_ms": round(infer_ms, 1),
            "counts": counts,
            "detections": detections,
            "alerts": alerts,
        }


def annotate(image_path: Path | str, result: dict[str, Any], out_path: Path | str) -> None:
    image = Image.open(image_path).convert("RGB")
    draw = ImageDraw.Draw(image)
    palette = [(0, 229, 255), (255, 183, 3), (239, 71, 111), (6, 214, 160),
               (131, 56, 236), (255, 107, 53)]
    for i, d in enumerate(result["detections"]):
        color = palette[i % len(palette)]
        x1, y1, x2, y2 = d["box"]
        draw.rectangle([x1, y1, x2, y2], outline=color, width=3)
        label = f"{d['label']} {d['confidence'] * 100:.0f}%"
        tw = draw.textlength(label)
        ty = max(0, y1 - 16)
        draw.rectangle([x1, ty, x1 + tw + 8, ty + 16], fill=color)
        draw.text((x1 + 4, ty + 2), label, fill=(10, 14, 24))
    Path(out_path).parent.mkdir(parents=True, exist_ok=True)
    image.save(out_path, quality=92)


def main() -> None:
    ap = argparse.ArgumentParser(description="Phantom AI image detector")
    ap.add_argument("--image", required=True, help="input photo")
    ap.add_argument("--out", default="runs", help="output folder")
    ap.add_argument("--conf", type=float, default=0.25)
    ap.add_argument("--watch", default=",".join(DEFAULT_WATCH))
    ap.add_argument("--model", default=str(MODEL_PATH))
    args = ap.parse_args()

    image_path = Path(args.image)
    out_dir = Path(args.out)
    out_dir.mkdir(parents=True, exist_ok=True)
    det = Detector(args.model, args.conf, [w.strip() for w in args.watch.split(",") if w.strip()])
    result = det.detect(image_path)
    result["annotated_image"] = str(out_dir / (image_path.stem + "_annotated.jpg"))
    annotate(image_path, result, result["annotated_image"])
    (out_dir / "alerts.json").write_text(json.dumps(result, indent=2), encoding="utf-8")

    print(f"image: {image_path} ({result['width']}x{result['height']})")
    print(f"model: {result['model']}")
    print(f"inference: {result['inference_ms']} ms")
    print(f"detections: {len(result['detections'])} -> {result['counts']}")
    for d in result["detections"]:
        print(f"  {d['label']:<12} {d['confidence'] * 100:5.1f}%  box={d['box']}")
    print(f"alerts: {len(result['alerts'])}")
    print(f"annotated: {result['annotated_image']}")
    print(f"json: {out_dir / 'alerts.json'}")


if __name__ == "__main__":
    main()
