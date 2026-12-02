"""Roda um detector em todas as imagens de uma pasta, com o mesmo código da competição (robot/vision.py).

Rodar sempre da raiz do repositório:
    # .pt, mostrando na tela
    python -m tests.check_signs_images --model models/signs/signs.pt --images data/images/[nome da pasta] --show
    
    # .hef (pasta do Hailo), salvando as imagens anotadas e o log por imagem
    python -m tests.check_signs_images --model models/signs/signs_yolo11n_hailo8l --images data/images/[nome da pasta] --save --log

--model aceita um .pt ou a pasta exportada para o Hailo (com o .hef e o metadata.yaml).
--show mostra cada imagem anotada: qualquer tecla passa para a próxima, q sai.
--save salva as imagens anotadas em outputs/<pt|hef>/<origem>/<modelo>_<data>_<hora>/,
       onde <origem> é o nome da pasta das imagens.
--log imprime uma linha por imagem, com o tempo de inferência e todas as detecções.
"""
import argparse
import statistics
from collections import Counter
from datetime import datetime
from pathlib import Path

import cv2

from robot.vision import detect, detector_type, draw, load_detector

EXTENSIONS = {".jpg", ".jpeg", ".png", ".bmp"}

parser = argparse.ArgumentParser()
parser.add_argument("--model", required=True, help=".pt ou pasta exportada para o Hailo")
parser.add_argument("--images", required=True, help="pasta com as imagens")
parser.add_argument("--conf", type=float, default=0.7)
parser.add_argument("--imgsz", type=int, default=640)
parser.add_argument("--show", action="store_true", help="mostra cada imagem anotada (tecla: próxima, q: sair)")
parser.add_argument("--save", action="store_true", help="salva as imagens anotadas em outputs/")
parser.add_argument("--log", action="store_true", help="imprime uma linha por imagem")
args = parser.parse_args()

folder = Path(args.images)
paths = sorted(p for p in folder.iterdir() if p.suffix.lower() in EXTENSIONS)
if not paths:
    raise SystemExit(f"nenhuma imagem encontrada em: {folder}")

detector = load_detector(args.model)

out_dir = None
if args.save:
    stamp = datetime.now().strftime("%Y-%m-%d_%H-%M-%S")
    out_dir = Path("outputs") / detector_type(args.model) / folder.name / f"{Path(args.model).stem}_{stamp}"
    out_dir.mkdir(parents=True, exist_ok=True)

counts = Counter()   # most confident class per image
infer_ms = []        # inference time per image, in ms

for path in paths:
    frame = cv2.imread(str(path))
    if frame is None:
        print(f"não consegui abrir: {path.name}")
        continue

    dets, ms = detect(detector, frame, conf=args.conf, imgsz=args.imgsz)
    infer_ms.append(ms)
    counts[dets[0][0] if dets else "(nenhuma)"] += 1

    if args.log:
        text = ", ".join(f"{name} {p:.2f}" for name, p, *_ in dets) or "(nenhuma)"
        print(f"{path.name:30s} | {ms:6.1f} ms | {text}", flush=True)

    if args.show or out_dir:
        annotated = draw(frame, dets)
        if out_dir:
            cv2.imwrite(str(out_dir / path.name), annotated)
        if args.show:
            cv2.imshow("teste", annotated)
            if cv2.waitKey(0) & 0xFF == ord("q"):
                break

cv2.destroyAllWindows()

n = len(infer_ms)
print(f"\nmodelo : {args.model}")
print(f"imagens: {n} de {folder}")
# The first image includes the model warm-up, so it is left out of the statistics
if n > 1:
    print(f"inferência: média {statistics.mean(infer_ms[1:]):.1f} ms, mediana {statistics.median(infer_ms[1:]):.1f} ms")
print("\nclasse mais confiante por imagem:")
for name, c in counts.most_common():
    print(f"  {name:26s} {c}")
if out_dir:
    print(f"\nimagens salvas em: {out_dir}")