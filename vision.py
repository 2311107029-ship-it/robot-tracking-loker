"""
vision.py - Deteksi loker dengan YOLOv11 (Ultralytics).

Mendukung model PyTorch (models/best.pt) maupun hasil ekspor NCNN
(models/best_ncnn_model/). Modul ini sengaja meng-import ultralytics hanya saat
Vision() dibuat, supaya modul lain bisa diuji tanpa library berat itu.
"""

from __future__ import annotations

import logging
import re
from dataclasses import dataclass
from typing import List, Optional

import numpy as np

import config

log = logging.getLogger("vision")


def normalize_label(text) -> str:
    """'Loker_1', 'LOKER  1', 'loker-1' -> 'loker 1'."""
    return " ".join(re.sub(r"[_\-]+", " ", str(text)).lower().split())


@dataclass(frozen=True)
class Detection:
    label: str
    class_id: int
    confidence: float
    x1: float
    y1: float
    x2: float
    y2: float

    @property
    def center_x(self) -> float:
        return (self.x1 + self.x2) / 2.0

    @property
    def center_y(self) -> float:
        return (self.y1 + self.y2) / 2.0

    @property
    def width(self) -> float:
        return self.x2 - self.x1

    @property
    def height(self) -> float:
        return self.y2 - self.y1


class Vision:
    def __init__(self, model_path=None):
        model_path = self._choose_model_path(model_path)
        log.info("Memuat model YOLO: %s", model_path)

        from ultralytics import YOLO  # import berat, sengaja di sini

        self._model = YOLO(str(model_path), task="detect")

        # Pemanasan: inferensi pertama biasanya jauh lebih lambat dari berikutnya.
        blank = np.zeros((config.CAMERA_HEIGHT, config.CAMERA_WIDTH, 3), dtype=np.uint8)
        self._predict(blank)

        names = self._model.names
        if isinstance(names, (list, tuple)):
            names = dict(enumerate(names))
        self.names = {int(k): str(v) for k, v in names.items()}
        self._name_to_id = {normalize_label(v): k for k, v in self.names.items()}
        log.info("Class pada model: %s", self.names)

    # --------------------------------------------------------------- model
    @staticmethod
    def _choose_model_path(model_path):
        if model_path is not None:
            return model_path
        if config.PREFER_NCNN and config.NCNN_MODEL_DIR.is_dir():
            return config.NCNN_MODEL_DIR
        if config.PREFER_NCNN:
            log.warning("Folder NCNN %s tidak ditemukan, memakai best.pt (lebih lambat). "
                        "Lihat README untuk cara ekspor NCNN.", config.NCNN_MODEL_DIR)
        if not config.MODEL_PATH.is_file():
            raise FileNotFoundError(f"Model tidak ditemukan: {config.MODEL_PATH}")
        return config.MODEL_PATH

    def _predict(self, frame):
        return self._model.predict(
            frame,
            imgsz=config.YOLO_IMGSZ,
            conf=config.YOLO_CONF,
            iou=config.YOLO_IOU,
            max_det=config.YOLO_MAX_DET,
            device=config.YOLO_DEVICE,
            verbose=False,
        )

    # --------------------------------------------------------------- label
    def resolve_class_id(self, label) -> int:
        key = normalize_label(label)
        if key not in self._name_to_id:
            raise ValueError(
                f"Label '{label}' tidak ada di model. Class yang tersedia: "
                f"{list(self.names.values())}. Sesuaikan LABEL_LOKER_* di config.py."
            )
        return self._name_to_id[key]

    # ------------------------------------------------------------- deteksi
    def detect(self, frame) -> List[Detection]:
        results = self._predict(frame)
        if not results:
            return []
        boxes = results[0].boxes
        if boxes is None or len(boxes) == 0:
            return []

        xyxy = boxes.xyxy.cpu().numpy()
        conf = boxes.conf.cpu().numpy()
        cls = boxes.cls.cpu().numpy().astype(int)
        return [
            Detection(
                label=self.names.get(int(c), str(c)),
                class_id=int(c),
                confidence=float(p),
                x1=float(b[0]), y1=float(b[1]), x2=float(b[2]), y2=float(b[3]),
            )
            for b, p, c in zip(xyxy, conf, cls)
        ]

    def find_target(self, frame, target_label) -> Optional[Detection]:
        """Deteksi dengan confidence tertinggi untuk class target (None jika tidak ada)."""
        class_id = self.resolve_class_id(target_label)
        candidates = [d for d in self.detect(frame) if d.class_id == class_id]
        if not candidates:
            return None
        return max(candidates, key=lambda d: d.confidence)
