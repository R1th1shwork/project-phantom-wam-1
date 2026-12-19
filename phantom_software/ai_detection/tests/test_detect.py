"""Tests for the AI detector post-processing (run: python -m unittest discover)."""
import sys
import unittest
from pathlib import Path

import numpy as np
from PIL import Image

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
import detect  # noqa: E402


class TestDetectorMath(unittest.TestCase):
    def test_letterbox_shape_and_scale(self):
        img = Image.new("RGB", (1280, 720), (10, 20, 30))
        tensor, scale, pad_x, pad_y = detect.letterbox(img)
        self.assertEqual(tensor.shape, (1, 3, 640, 640))
        self.assertAlmostEqual(scale, 0.5, places=3)
        self.assertEqual((pad_x, pad_y), (0, 140))

    def test_iou(self):
        self.assertAlmostEqual(detect.box_iou([0, 0, 10, 10], [0, 0, 10, 10]), 1.0)
        self.assertAlmostEqual(detect.box_iou([0, 0, 10, 10], [20, 20, 30, 30]), 0.0)
        self.assertAlmostEqual(detect.box_iou([0, 0, 10, 10], [5, 0, 15, 10]), 1 / 3, places=3)

    def test_nms_keeps_best_per_class(self):
        dets = [
            {"class_id": 0, "label": "person", "confidence": 0.9, "box": [0, 0, 10, 10]},
            {"class_id": 0, "label": "person", "confidence": 0.6, "box": [1, 1, 11, 11]},
            {"class_id": 8, "label": "boat", "confidence": 0.8, "box": [0, 0, 10, 10]},
        ]
        keep = detect.nms(dets, 0.45)
        self.assertEqual(len(keep), 2)
        self.assertEqual(keep[0]["confidence"], 0.9)

    def test_decode_raw_output(self):
        raw = np.zeros((1, 84, 3), dtype=np.float32)
        # output layout here is (84, 3): 4 box rows + 80 class rows, 3 anchors
        raw[0, 0, 0], raw[0, 1, 0], raw[0, 2, 0], raw[0, 3, 0] = 320, 320, 100, 100
        raw[0, 4 + 8, 0] = 0.87  # class 8 = boat
        raw[0, 4 + 0, 1] = 0.10  # below threshold
        raw[0, 0, 2], raw[0, 1, 2], raw[0, 2, 2], raw[0, 3, 2] = 320, 320, 80, 80
        raw[0, 4 + 0, 2] = 0.77  # class 0 = person
        out = detect.decode(raw, scale=1.0, pad_x=0, pad_y=0, orig_w=640, orig_h=640, conf_thres=0.25)
        labels = {d["label"] for d in out}
        self.assertEqual(labels, {"boat", "person"})
        boat = next(d for d in out if d["label"] == "boat")
        self.assertEqual(boat["box"], [270.0, 270.0, 370.0, 370.0])


if __name__ == "__main__":
    unittest.main()
