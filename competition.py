"""Programa da competição: câmera -> visão -> decisão -> atuação, com botões INICIAR e PARAR na tela touch.

Rodar sempre da raiz do repositório:
    # na Pi, valendo
    python3 competition.py
    # gravando o vídeo da câmera e um log por quadro em data/videos/corridas/
    python3 competition.py --gravar
    # tudo menos os motores, começando sem esperar o semáforo e mostrando o vídeo anotado
    python3 competition.py --sem-motor --sem-largada --mostrar
    # no PC, num vídeo gravado, com os modelos .pt
    python competition.py --sem-motor --mostrar --video data/videos/[nome da pasta]/[nome do video] --placas models/signs/signs.pt --semaforo models/traffic_light/tl.pt

Uma corrida por execução: depois do PARAR, para tentar de novo, feche e abra o programa.
Sem tela (ex.: por SSH): Enter inicia e Ctrl+C para.
Com o giroscópio da RealSense, o robô precisa estar PARADO ao abrir o programa (mede o desvio do sensor).
"""
import argparse
import csv
import math
import threading
import time
import traceback
from datetime import datetime
from pathlib import Path

import cv2
import yaml

from robot import actuation, decision, vision

parser = argparse.ArgumentParser()
parser.add_argument("--gravar", action="store_true", help="grava vídeo bruto e log em data/videos/corridas/")
parser.add_argument("--sem-motor", action="store_true", help="não comanda servo nem motor")
parser.add_argument("--sem-largada", action="store_true", help="começa seguindo, sem esperar o semáforo")
parser.add_argument("--mostrar", action="store_true", help="mostra o vídeo anotado")
parser.add_argument("--video", help="usa um arquivo de vídeo no lugar da câmera (giro estimado pelo esterço)")
parser.add_argument("--placas", help="modelo de placas (substitui o do config.yaml)")
parser.add_argument("--semaforo", help="modelo do semáforo (substitui o do config.yaml)")
args = parser.parse_args()

with open("config.yaml", encoding="utf-8") as f:
    cfg = yaml.safe_load(f)
m = cfg["modelos"]

print("carregando modelos...")
det_placas = vision.load_detector(args.placas or m["placas"])
det_semaforo = vision.load_detector(args.semaforo or m["semaforo"])
print("abrindo câmera e giroscópio (robô parado)...")
cam = vision.abrir_camera(cfg, args.video)
gir = vision.abrir_giroscopio(cfg, "modelo" if args.video else None)
atuador = None if args.sem_motor else actuation.iniciar(cfg)

status = {"texto": "PRONTO - aperte INICIAR", "usado": False, "parar": False}


def corrida():
    e = decision.novo_estado("SEGUINDO" if args.sem_largada else "LARGADA")
    writer = log = arquivo_log = None
    try:
        if args.gravar:
            pasta = Path("data") / "videos" / "corridas"
            pasta.mkdir(parents=True, exist_ok=True)
            nome = datetime.now().strftime("%Y-%m-%d_%H-%M-%S")
            arquivo_log = open(pasta / f"{nome}.csv", "w", newline="", encoding="utf-8")
            log = csv.writer(arquivo_log)
            log.writerow(["t", "estado", "direcao", "placa", "semaforo", "esterco_graus", "modo", "giro_graus"])

        t_ant = t_fps = time.monotonic()
        quadros, fps = 0, 0.0
        while not status["parar"]:
            frame = vision.ler_quadro(cam)
            if frame is None:
                status["texto"] = "sem quadro da câmera (ou o vídeo acabou)"
                break
            t = time.monotonic()
            dt, t_ant = t - t_ant, t

            if gir["fonte"] == "modelo":
                # Modelo de bicicleta com o comando anterior (giro > 0 para a direita)
                giro = -e["v"] / cfg["carro"]["entre_eixos"] * math.tan(e["esterco"]) * dt
            else:
                giro = vision.ler_giro(gir)

            # Cada modelo só roda quando a decisão usa: semáforo na largada, placas seguindo a faixa
            semaforo = vision.detect(det_semaforo, frame, m["conf"], m["imgsz"])[0] if e["nome"] == "LARGADA" else []
            placas = vision.detect(det_placas, frame, m["conf"], m["imgsz"])[0] if e["nome"] == "SEGUINDO" else []
            esterco, modo = decision.passo(e, frame, placas, semaforo, giro, t, dt, cfg)
            if atuador is not None:
                actuation.comandar(atuador, esterco, modo, cfg)

            if args.gravar:
                if writer is None:
                    altura, largura = frame.shape[:2]
                    writer = cv2.VideoWriter(str(pasta / f"{nome}.avi"), cv2.VideoWriter_fourcc(*"MJPG"),
                                             cfg["camera"]["fps"], (largura, altura))
                writer.write(frame)
                log.writerow([f"{t:.3f}", e["nome"], e["direcao"], placas[0][0] if placas else "",
                              semaforo[0][0] if semaforo else "", f"{math.degrees(esterco):.1f}", modo,
                              f"{math.degrees(giro):.2f}"])

            quadros += 1
            if t - t_fps >= 1.0:
                fps, quadros, t_fps = quadros / (t - t_fps), 0, t
            texto = (f"{e['nome']}{' (' + e['direcao'] + ')' if e['nome'] in ('APROXIMANDO', 'MANOBRA', 'GIRANDO') else ''}"
                     f" | placa: {e['pendente'] or '-'} | esterço {math.degrees(esterco):+.0f} graus"
                     f" | {modo} | {fps:.0f} fps")
            status["texto"] = texto

            if args.mostrar:
                tela = vision.draw(frame.copy(), placas + semaforo)
                vision.desenhar_faixa(tela, vision.detectar_borda_direita(frame, cfg), cfg)
                cv2.putText(tela, texto, (10, tela.shape[0] - 15), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 2)
                cv2.imshow("RoboCar", tela)
                if cv2.waitKey(1) & 0xFF == ord("q"):
                    break
    except Exception:
        traceback.print_exc()
        status["texto"] = "ERRO: veja o terminal. Motores parados."
    finally:
        if atuador is not None:
            actuation.parar(atuador, cfg)
        if writer is not None:
            writer.release()
        if arquivo_log is not None:
            arquivo_log.close()
        if args.mostrar:
            cv2.destroyAllWindows()
        if not status["texto"].startswith("ERRO"):
            status["texto"] = "PARADO - feche e abra o programa para correr de novo"


def parar():
    status["parar"] = True
    if atuador is not None:
        actuation.emergencia(atuador)


def iniciar():
    if status["usado"]:
        return
    status["usado"] = True
    threading.Thread(target=corrida, daemon=True).start()


def interface():
    import tkinter as tk
    root = tk.Tk()
    root.title("RoboCar")
    rotulo = tk.Label(root, text=status["texto"], font=("Sans", 16), wraplength=760, height=3)
    rotulo.pack(fill="x", padx=10, pady=5)
    tk.Button(root, text="INICIAR", font=("Sans", 32, "bold"), bg="#2e7d32", fg="white",
              activebackground="#43a047", command=iniciar).pack(fill="both", expand=True, padx=10, pady=5)
    tk.Button(root, text="PARAR", font=("Sans", 32, "bold"), bg="#c62828", fg="white",
              activebackground="#ef5350", command=parar).pack(fill="both", expand=True, padx=10, pady=5)

    def atualizar():
        rotulo.configure(text=status["texto"])
        root.after(200, atualizar)

    def fechar():
        parar()
        root.after(800, root.destroy)

    root.protocol("WM_DELETE_WINDOW", fechar)
    atualizar()
    root.mainloop()


try:
    try:
        interface()
    except Exception as exc:          # sem tela (ex.: SSH) ou sem tkinter: modo terminal
        if not isinstance(exc, ImportError) and "tcl" not in type(exc).__name__.lower():
            raise
        print("sem tela: modo terminal")
        input("Enter para INICIAR (Ctrl+C para parar)... ")
        status["usado"] = True
        corrida()
except KeyboardInterrupt:
    print("\nCtrl+C: parando")
finally:
    parar()
    time.sleep(0.5)
    if atuador is not None:
        actuation.parar(atuador, cfg)
    vision.fechar_giroscopio(gir)
    vision.fechar_camera(cam)
    print(status["texto"])