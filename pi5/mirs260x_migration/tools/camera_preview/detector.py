"""Person-only view of OpenCV Zoo NanoDet; image bounds stay in camera pixels."""
import hashlib
from pathlib import Path
import cv2
import numpy as np
from nanodet import NanoDet

ROOT = Path(__file__).resolve().parent
MODEL_SHA = '4b82da9944b88577175ee23a459dce2e26e6e4be573def65b1055dc2d9720186'


def letterbox(frame):
    height, width = frame.shape[:2]
    scale = min(416/width, 416/height)
    neww, newh = max(1, int(width*scale)), max(1, int(height*scale))
    left, top = (416-neww)//2, (416-newh)//2
    image = np.zeros((416, 416, 3), dtype=np.uint8)
    resized = cv2.resize(cv2.cvtColor(frame, cv2.COLOR_BGR2RGB), (neww, newh), interpolation=cv2.INTER_AREA)
    image[top:top+newh, left:left+neww] = resized
    return image, (left, top, neww/width, newh/height)


def restore(box, transform, shape):
    left, top, sx, sy = transform
    height, width = shape[:2]
    x1, y1, x2, y2 = box
    return [int(np.clip((x1-left)/sx, 0, width)), int(np.clip((y1-top)/sy, 0, height)),
            int(np.clip((x2-left)/sx, 0, width)), int(np.clip((y2-top)/sy, 0, height))]


class PersonDetector:
    def __init__(self, confidence=.45):
        path = ROOT/'assets/nanodet.onnx'
        if hashlib.sha256(path.read_bytes()).hexdigest() != MODEL_SHA:
            raise ValueError('Unexpected detector model; rerun fetch_assets.py')
        cv2.setNumThreads(2)
        self.model = NanoDet(str(path), prob_threshold=confidence, iou_threshold=.5)

    def detect(self, frame):
        image, transform = letterbox(frame)
        predictions = self.model.infer(image)
        people = []
        for prediction in predictions:
            if int(prediction[5]) != 0 or not np.all(np.isfinite(prediction)):
                continue
            box = restore(prediction[:4], transform, frame.shape)
            x1, y1, x2, y2 = box
            if x2 <= x1 or y2 <= y1:
                continue
            people.append({'bbox_xyxy': box, 'confidence': round(float(prediction[4]), 3),
                           'centre_x': (x1+x2)/(2*frame.shape[1]),
                           'centre_y': (y1+y2)/(2*frame.shape[0])})
        return sorted(people, key=lambda p:p['bbox_xyxy'][0])
