"""Roda um detector num vídeo, quadro a quadro, com o mesmo código da competição (robot/vision.py).

Rodar sempre da raiz do repositório:
    python -m tests.check_signs_video --model models/signs/signs.pt --video data/videos/testes_marco/video01.mp4 --show
    python -m tests.check_signs_video --model models/signs/signs_yolo11n_hailo8l --video data/videos/testes_marco/video01.mp4 --save --log

--model aceita um .pt ou a pasta exportada para o Hailo (com o .hef e o metadata.yaml).
--save salva o vídeo anotado em outputs/<pt|hef>/<origem>/<video>_<modelo>_<data>_<hora>.avi,
       onde <origem> é o nome da pasta do vídeo (ex.: testes_marco).
--log imprime uma linha por quadro, com o tempo de inferência e todas as detecções.
"""
import argparse
import statistics
import time
from collections import Counter
from datetime import datetime
from pathlib import Path

import cv2

from robot.vision import detect, detector_type, draw, load_detector

parser = argparse.ArgumentParser()
parser.add_argument("--model", required=True, help=".pt ou pasta exportada para o Hailo")
parser.add_argument("--video", required=True)
parser.add_argument("--conf", type=float, default=0.7)
parser.add_argument("--imgsz", type=int, default=640)
parser.add_argument("--show", action="store_true", help="mostra o vídeo anotado (q para sair)")
parser.add_argument("--save", action="store_true", help="salva o vídeo anotado em outputs/")
parser.add_argument("--log", action="store_true", help="imprime uma linha por quadro")
args = parser.parse_args()

detector = load_detector(args.model)

cap = cv2.VideoCapture(args.video)
if not cap.isOpened():
    raise SystemExit(f"não consegui abrir o vídeo: {args.video}")

writer = None
if args.save:
    video = Path(args.video)
    stamp = datetime.now().strftime("%Y-%m-%d_%H-%M-%S")
    out_dir = Path("outputs") / detector_type(args.model) / video.parent.name
    out_dir.mkdir(parents=True, exist_ok=True)
    out_path = out_dir / f"{video.stem}_{Path(args.model).stem}_{stamp}.avi"
    fps = cap.get(cv2.CAP_PROP_FPS) or 30
    size = (int(cap.get(cv2.CAP_PROP_FRAME_WIDTH)), int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT)))
    writer = cv2.VideoWriter(str(out_path), cv2.VideoWriter_fourcc(*"MJPG"), fps, size)

counts = Counter()   # most confident class per frame
infer_ms = []        # inference time per frame, in ms
start = time.time()

while True:
    ok, frame = cap.read()
    if not ok:
        break

    dets, ms = detect(detector, frame, conf=args.conf, imgsz=args.imgsz)
    infer_ms.append(ms)
    counts[dets[0][0] if dets else "(nenhuma)"] += 1

    if args.log:
        text = ", ".join(f"{name} {p:.2f}" for name, p, *_ in dets) or "(nenhuma)"
        print(f"quadro {len(infer_ms):5d} | {ms:6.1f} ms | {text}", flush=True)

    if args.show or writer:
        annotated = draw(frame, dets)
        if writer:
            writer.write(annotated)
        if args.show:
            cv2.imshow("teste", annotated)
            if cv2.waitKey(1) & 0xFF == ord("q"):
                break

elapsed = time.time() - start
cap.release()
if writer:
    writer.release()
cv2.destroyAllWindows()

n = len(infer_ms)
print(f"\nmodelo : {args.model}")
print(f"vídeo  : {args.video}")
print(f"quadros: {n} em {elapsed:.1f} s -> {n / elapsed:.1f} fps (tudo incluído)")
# The first frame includes the model warm-up, so it is left out of the statistics
if n > 1:
    print(f"inferência: média {statistics.mean(infer_ms[1:]):.1f} ms, mediana {statistics.median(infer_ms[1:]):.1f} ms")
print("\nclasse mais confiante por quadro:")
for name, c in counts.most_common():
    print(f"  {name:26s} {c}")
if writer:
    print(f"\nvídeo salvo em: {out_path}")