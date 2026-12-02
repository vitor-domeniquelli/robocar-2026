"""Percepção: carregar modelos YOLO e detectar objetos em um quadro.

O mesmo código serve para o .pt (PC ou CPU da Pi) e para a pasta exportada
para o Hailo (com o .hef e o metadata.yaml), porque o ultralytics carrega os dois.
"""
from pathlib import Path

import cv2
from ultralytics import YOLO


def load_detector(path):
    """Carrega um .pt ou a pasta exportada para o Hailo."""
    return YOLO(str(path), task="detect")


def detector_type(path):
    """'pt' para o arquivo .pt, 'hef' para a pasta do Hailo."""
    return "pt" if Path(path).suffix == ".pt" else "hef"


def detect(detector, frame, conf=0.7, imgsz=640):
    """Detecta objetos em um quadro BGR (como vem do OpenCV).

    Devolve (detecções, tempo de inferência em ms).
    Cada detecção é (classe, confiança, x1, y1, x2, y2), da mais confiante para a menos.
    """
    r = detector.predict(frame, conf=conf, imgsz=imgsz, verbose=False)[0]
    dets = []
    for (x1, y1, x2, y2), c, p in zip(r.boxes.xyxy.tolist(), r.boxes.cls.tolist(), r.boxes.conf.tolist()):
        dets.append((detector.names[int(c)], p, int(x1), int(y1), int(x2), int(y2)))
    dets.sort(key=lambda d: -d[1])
    return dets, r.speed["inference"]


def draw(frame, dets):
    """Desenha as caixas com classe e confiança no quadro (altera o quadro recebido)."""
    for name, p, x1, y1, x2, y2 in dets:
        cv2.rectangle(frame, (x1, y1), (x2, y2), (0, 255, 0), 2)
        cv2.putText(frame, f"{name} {p:.2f}", (x1, max(y1 - 8, 15)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
    return frame