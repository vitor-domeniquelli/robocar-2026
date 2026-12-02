"""Pré-rotula imagens e vídeos com um modelo, no formato YOLO usado pelo labelImg.

Rodar sempre da raiz do repositório:
    # pasta de imagens
    python -m data.prelabel --model models/signs/signs.pt --source data/images/[nome da pasta]

    # pasta de vídeos (com subpastas, ex.: uma por sessão)
    python -m data.prelabel --model models/signs/signs.pt --source data/videos/[nome da pasta]

    # um vídeo só, salvando 1 quadro a cada 10
    python -m data.prelabel --model models/signs/signs.pt --source data/videos/[nome da pasta]/[nome do video] --every 10
    
    # uma imagem só
    python -m data.prelabel --model models/signs/signs.pt --source data/images/[nome da pasta]/[nome da imagem]

--source aceita uma imagem, um vídeo ou uma pasta (com imagens, vídeos ou os dois). Numa pasta,
         as subpastas (ex.: uma por sessão) são percorridas e a mesma estrutura é mantida na saída.
--conf   limiar de confiança (padrão 0.5); baixe (ex.: 0.3) se estiver perdendo placas pequenas.
--every  nos vídeos, salva 1 quadro a cada N (padrão 15, meio segundo a 30 fps).

Saída em data/prelabels/<nome da origem>/<subpasta>/:
    <subpasta>_<arquivo>[_<quadro>].jpg   a imagem
    <subpasta>_<arquivo>[_<quadro>].txt   as caixas em formato YOLO (vazio = nenhuma detecção)
    classes.txt                           as classes, na ordem do modelo
"""
import argparse
from pathlib import Path

import cv2

from robot.vision import detect, load_detector

IMAGE_EXT = {".jpg", ".jpeg", ".png", ".bmp"}
VIDEO_EXT = {".mp4", ".avi", ".mov", ".mkv"}

parser = argparse.ArgumentParser()
parser.add_argument("--model", required=True, help=".pt ou pasta exportada para o Hailo")
parser.add_argument("--source", required=True, help="imagem, vídeo ou pasta")
parser.add_argument("--conf", type=float, default=0.5)
parser.add_argument("--imgsz", type=int, default=640)
parser.add_argument("--every", type=int, default=15, help="nos vídeos, 1 quadro a cada N")
args = parser.parse_args()

source = Path(args.source)
if source.is_file():
    root, files = source.parent, [source]
else:
    root = source
    files = sorted(p for p in source.rglob("*") if p.suffix.lower() in IMAGE_EXT | VIDEO_EXT)
if not files:
    raise SystemExit(f"nenhuma imagem ou vídeo encontrado em: {source}")

detector = load_detector(args.model)
class_id = {name: i for i, name in detector.names.items()}
classes_txt = "\n".join(detector.names[i] for i in sorted(detector.names)) + "\n"
out_root = Path("data") / "prelabels" / root.name


def save(frame, out_dir, name):
    """Salva o quadro e o .txt com as detecções em formato YOLO. Devolve o número de caixas."""
    dets, _ = detect(detector, frame, conf=args.conf, imgsz=args.imgsz)
    h, w = frame.shape[:2]
    lines = [
        f"{class_id[n]} {(x1 + x2) / 2 / w:.6f} {(y1 + y2) / 2 / h:.6f} {(x2 - x1) / w:.6f} {(y2 - y1) / h:.6f}"
        for n, p, x1, y1, x2, y2 in dets
    ]
    cv2.imwrite(str(out_dir / f"{name}.jpg"), frame)
    (out_dir / f"{name}.txt").write_text("\n".join(lines) + ("\n" if lines else ""))
    return len(lines)


total_imgs = total_boxes = total_empty = 0
for path in files:
    out_dir = out_root / path.parent.relative_to(root)
    out_dir.mkdir(parents=True, exist_ok=True)
    (out_dir / "classes.txt").write_text(classes_txt)
    prefix = f"{path.parent.name}_{path.stem}"

    imgs = boxes = empty = 0
    if path.suffix.lower() in IMAGE_EXT:
        frame = cv2.imread(str(path))
        if frame is None:
            print(f"não consegui abrir: {path}")
            continue
        n = save(frame, out_dir, prefix)
        imgs, boxes, empty = 1, n, int(n == 0)
    else:
        cap = cv2.VideoCapture(str(path))
        i = 0
        while True:
            ok, frame = cap.read()
            if not ok:
                break
            if i % args.every == 0:
                n = save(frame, out_dir, f"{prefix}_{i:06d}")
                imgs, boxes, empty = imgs + 1, boxes + n, empty + int(n == 0)
            i += 1
        cap.release()

    print(f"{str(path.relative_to(root)):40s} {imgs:5d} imagens | {boxes:5d} caixas | {empty:5d} sem detecção", flush=True)
    total_imgs, total_boxes, total_empty = total_imgs + imgs, total_boxes + boxes, total_empty + empty

print(f"\ntotal: {total_imgs} imagens, {total_boxes} caixas, {total_empty} sem detecção")
print(f"salvo em: {out_root}")