"""Percepção: modelos YOLO (placas e semáforo) e faixa da pista.

YOLO: o mesmo código serve para o .pt (PC ou CPU da Pi) e para a pasta exportada
para o Hailo (com o .hef e o metadata.yaml), porque o ultralytics carrega os dois.

Faixa: funções vindas do simulador (seguidor.py e maquina_estados.py), com as constantes
trocadas pelos parâmetros do config.yaml (cfg = o config inteiro, já carregado).
Distâncias em cm; ângulos em graus no config e em radianos aqui dentro.
psi > 0: a faixa (ou a linha) aponta para a direita do carro. d > 0: à direita da câmera.

Sensores: câmera (RealSense pelo pyrealsense2; sem ele, webcam pelo OpenCV; ou um arquivo de vídeo)
e giroscópio (IMU da RealSense, ou estimado pelo esterço).
"""
import math
import threading
import time
from pathlib import Path

import cv2
import numpy as np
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


# Cor de cada classe no desenho (BGR)
COLORS = {
    "R-25a_esquerda": (255, 0, 0),            # azul
    "R-25b_direita": (0, 165, 255),           # laranja
    "R-26_frente": (0, 255, 0),               # verde
    "R-3_sentido-proibido": (255, 0, 255),    # magenta
    "R-4a_proibido-esquerda": (255, 255, 0),  # ciano
    "R-4b_proibido-direita": (0, 255, 255),   # amarelo
    "semaforo_vermelho": (0, 0, 255),         # vermelho
    "semaforo_amarelo": (0, 200, 255),        # amarelo
    "semaforo_verde": (0, 255, 0),            # verde
}
DEFAULT_COLOR = (255, 255, 255)               # branco, para classes fora da lista
BOX_THICKNESS = 4


def draw(frame, dets):
    """Desenha as caixas com classe e confiança no quadro, uma cor por classe (altera o quadro recebido)."""
    for name, p, x1, y1, x2, y2 in dets:
        color = COLORS.get(name, DEFAULT_COLOR)
        cv2.rectangle(frame, (x1, y1), (x2, y2), color, BOX_THICKNESS)
        cv2.putText(frame, f"{name} {p:.2f}", (x1, max(y1 - 10, 20)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, color, 2)
    return frame


# ------------------------------------------------------------------------------------------
# Faixa da pista
# ------------------------------------------------------------------------------------------

def horizonte(cfg):
    """Linha da imagem (px) onde fica o horizonte, pela inclinação da câmera."""
    c = cfg["camera"]
    return c["cy"] - c["fy"] * math.tan(math.radians(c["inclinacao"]))


def distancia_chao(v, cfg):
    """Distância no chão, à frente da câmera, do ponto que aparece na linha v da imagem."""
    c = cfg["camera"]
    beta = math.radians(c["inclinacao"]) + math.atan((v - c["cy"]) / c["fy"])
    return c["altura_chao"] / math.tan(beta)


def ponto_no_chao(u, v, cfg):
    """Pixel (u, v) projetado no chão: (frente, direita) em cm a partir da câmera, ou None."""
    c = cfg["camera"]
    xn, yn = (u - c["cx"]) / c["fx"], (v - c["cy"]) / c["fy"]
    co, s = math.cos(math.radians(c["inclinacao"])), math.sin(math.radians(c["inclinacao"]))
    desce = yn * co + s
    if desce <= 1e-6:
        return None
    t = c["altura_chao"] / desce
    return t * (co - yn * s), t * xn


def pixel_do_chao(X, Y, cfg):
    """Inverso de ponto_no_chao: ponto do chão (frente, direita) em cm -> pixel (u, v), ou None."""
    c = cfg["camera"]
    co, s = math.cos(math.radians(c["inclinacao"])), math.sin(math.radians(c["inclinacao"]))
    zc = co * X + s * c["altura_chao"]
    if zc <= 1e-6:
        return None
    return c["cx"] + c["fx"] * Y / zc, c["cy"] + c["fy"] * (-s * X + co * c["altura_chao"]) / zc


def segmentos_brancos(img, cfg):
    """Segmentos de reta das marcações brancas abaixo do horizonte (Canny + Hough)."""
    s = cfg["seguidor"]
    cinza = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    _, branco = cv2.threshold(cinza, s["limiar_branco"], 255, cv2.THRESH_BINARY)
    branco[:max(0, int(horizonte(cfg)) + s["margem_horizonte"])] = 0
    bordas = cv2.Canny(branco, 50, 150)
    segmentos = cv2.HoughLinesP(bordas, 1, np.pi / 180, threshold=30, minLineLength=30, maxLineGap=10)
    return [] if segmentos is None else segmentos.reshape(-1, 4).tolist()


def detectar_borda_direita(img, cfg):
    """Borda direita da faixa pelo ponto de fuga. Retorna (psi, d, segmentos usados) ou None."""
    s, c = cfg["seguidor"], cfg["camera"]
    hor = horizonte(cfg)
    cos_incl = math.cos(math.radians(c["inclinacao"]))
    candidatos = []
    for u1, v1, u2, v2 in segmentos_brancos(img, cfg):
        if v1 == v2:
            continue
        k = (u2 - u1) / (v2 - v1)            # du/dv: > 0 quando a reta desce para a direita
        if k <= 0:
            continue
        u_fuga = u1 + k * (hor - v1)
        psi = math.atan((u_fuga - c["cx"]) * cos_incl / c["fx"])
        d = c["altura_chao"] * (k * c["fy"] / c["fx"]) / cos_incl
        if abs(psi) < math.radians(s["psi_max"]) and d < s["d_max"]:
            candidatos.append((psi, d, math.hypot(u2 - u1, v2 - v1), (u1, v1, u2, v2)))
    if not candidatos:
        return None

    # A borda interna da linha da direita é a reta mais próxima; média ponderada pelo comprimento
    d_min = min(cand[1] for cand in candidatos)
    grupo = [cand for cand in candidatos if cand[1] < d_min + s["faixa_agrupamento"]]
    pesos = np.array([cand[2] for cand in grupo])
    psi = float(np.average([cand[0] for cand in grupo], weights=pesos))
    d = float(np.average([cand[1] for cand in grupo], weights=pesos))
    return psi, d, [cand[3] for cand in grupo]


def linha_a_frente(img, cfg):
    """Primeira linha branca subindo pelo centro da imagem (caminho reto do carro), em cm, ou None.
    É a rua que acaba à frente (T ou fim de rua)."""
    c, cc = cfg["camera"], cfg["curva"]
    cinza = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    m = cc["meia_faixa_busca"]
    faixa = cinza[:, int(c["cx"]) - m:int(c["cx"]) + m + 1] > cfg["seguidor"]["limiar_branco"]
    topo = int(horizonte(cfg)) + cfg["seguidor"]["margem_horizonte"]
    for v in range(img.shape[0] - 1, topo - 1, -1):
        if faixa[v].mean() > 0.5:
            return distancia_chao(v, cfg)
    return None


def fim_da_borda(img, psi, d, z_frente, cfg):
    """Recua pelo prolongamento da borda direita a partir da linha à frente e devolve a distância
    do último trecho branco antes dela: onde a borda acaba (ou começa a curvar)."""
    branco = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY) > cfg["seguidor"]["limiar_branco"]
    altura, largura = branco.shape
    meia_linha = cfg["curva"]["largura_linha"] / 2
    X = z_frente - 5
    while X > 30:
        p = pixel_do_chao(X, d + meia_linha + X * math.tan(psi), cfg)
        if p is not None:
            u, v = int(round(p[0])), int(round(p[1]))
            if 0 <= v < altura and 0 <= u < largura and branco[v, max(0, u - 3):u + 4].any():
                return X
        X -= 2
    return 0.0


def referencia_manobra(img, psi_esperado, d_anterior, cfg):
    """Procura a linha transversal durante a curva: segmentos com direção no chão perto da prevista,
    ficando com o de distância mais próxima da prevista. Retorna (psi, d, segmento) ou None."""
    cc = cfg["curva"]
    tol = math.radians(cc["angulo_tolerancia_ref"])
    tx, ty = math.cos(psi_esperado), math.sin(psi_esperado)
    melhor = None
    for u1, v1, u2, v2 in segmentos_brancos(img, cfg):
        a, b = ponto_no_chao(u1, v1, cfg), ponto_no_chao(u2, v2, cfg)
        if a is None or b is None:
            continue
        dx, dy = b[0] - a[0], b[1] - a[1]
        n = math.hypot(dx, dy)
        if n < 1.0:
            continue
        ux, uy = dx / n, dy / n
        if ux * tx + uy * ty < 0:           # orienta no sentido em que o carro vai andar
            ux, uy = -ux, -uy
        if ux * tx + uy * ty < math.cos(tol):
            continue
        d = ux * a[1] - uy * a[0]
        if abs(d - d_anterior) > cc["salto_max_ref"]:
            continue
        if melhor is None or abs(d - d_anterior) < abs(melhor[1] - d_anterior):
            melhor = (math.atan2(uy, ux), d, (u1, v1, u2, v2))
    return melhor


def desenhar_faixa(img, deteccao, cfg):
    """Desenha a borda direita detectada e o ponto de fuga (altera a imagem recebida)."""
    if deteccao is None:
        cv2.putText(img, "borda perdida", (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)
        return img
    c = cfg["camera"]
    psi, d, segmentos = deteccao
    for u1, v1, u2, v2 in segmentos:
        cv2.line(img, (u1, v1), (u2, v2), (0, 200, 0), 2)
    u_fuga = c["cx"] + c["fx"] * math.tan(psi) / math.cos(math.radians(c["inclinacao"]))
    cv2.circle(img, (int(u_fuga), int(horizonte(cfg))), 6, (0, 0, 255), -1)
    cv2.putText(img, f"psi = {math.degrees(psi):.1f} graus   d = {d:.1f} cm", (10, 25),
                cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 2)
    return img


# ------------------------------------------------------------------------------------------
# Sensores: câmera e giroscópio
# ------------------------------------------------------------------------------------------

def abrir_camera(cfg, video=None):
    """Abre um arquivo de vídeo (se video for dado), a RealSense ou, sem pyrealsense2, a webcam 0."""
    c = cfg["camera"]
    if video is not None:
        cap = cv2.VideoCapture(str(video))
        if not cap.isOpened():
            raise RuntimeError(f"não consegui abrir o vídeo: {video}")
        return {"tipo": "arquivo", "cap": cap}
    try:
        import pyrealsense2 as rs
    except ImportError:
        rs = None
    if rs is not None:
        pipe = rs.pipeline()
        conf = rs.config()
        conf.enable_stream(rs.stream.color, c["largura"], c["altura"], rs.format.bgr8, c["fps"])
        pipe.start(conf)
        return {"tipo": "realsense", "pipe": pipe}
    cap = cv2.VideoCapture(0)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, c["largura"])
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, c["altura"])
    cap.set(cv2.CAP_PROP_FPS, c["fps"])
    if not cap.isOpened():
        raise RuntimeError("nenhuma câmera encontrada")
    return {"tipo": "webcam", "cap": cap}


def ler_quadro(cam):
    """Próximo quadro BGR, ou None se acabou (vídeo) ou falhou."""
    if cam["tipo"] == "realsense":
        cor = cam["pipe"].wait_for_frames().get_color_frame()
        return np.asanyarray(cor.get_data()).copy() if cor else None
    ok, frame = cam["cap"].read()
    return frame if ok else None


def fechar_camera(cam):
    if cam["tipo"] == "realsense":
        cam["pipe"].stop()
    else:
        cam["cap"].release()


def abrir_giroscopio(cfg, fonte=None):
    """Fonte "realsense": integra o giro da IMU da D435i numa leitura separada da câmera.
    Mede o viés (desvio com o robô parado) durante 1 s na abertura: o robô precisa estar parado.
    Fonte "modelo": nada a abrir; o giro é estimado pelo esterço e pela velocidade (ver competition.py)."""
    fonte = fonte or cfg["giroscopio"]["fonte"]
    if fonte == "modelo":
        return {"fonte": "modelo"}
    if fonte != "realsense":
        raise ValueError(f"fonte de giroscópio não suportada: {fonte} (use realsense ou modelo)")

    import pyrealsense2 as rs
    sinal = -1.0 if cfg["giroscopio"]["inverter"] else 1.0
    g = {"fonte": fonte, "trava": threading.Lock(), "angulo": 0.0, "lido": 0.0,
         "vies": 0.0, "t_ant": None, "calibrando": True, "amostras": []}

    def ao_chegar(frame):
        # Eixo y da IMU aponta para baixo: girar em torno dele é virar à direita/esquerda
        m = frame.as_motion_frame().get_motion_data()
        t = frame.get_timestamp() / 1000.0
        with g["trava"]:
            if g["calibrando"]:
                g["amostras"].append(m.y)
            elif g["t_ant"] is not None:
                g["angulo"] += sinal * (m.y - g["vies"]) * (t - g["t_ant"])
            g["t_ant"] = t

    pipe = rs.pipeline()
    conf = rs.config()
    conf.enable_stream(rs.stream.gyro)
    pipe.start(conf, ao_chegar)
    time.sleep(1.0)
    with g["trava"]:
        if g["amostras"]:
            g["vies"] = sum(g["amostras"]) / len(g["amostras"])
        g["calibrando"] = False
    g["pipe"] = pipe
    return g


def ler_giro(g):
    """Quanto o carro girou desde a leitura anterior, em rad (> 0 para a direita)."""
    with g["trava"]:
        angulo = g["angulo"]
    giro, g["lido"] = angulo - g["lido"], angulo
    return giro


def fechar_giroscopio(g):
    if g["fonte"] == "realsense":
        g["pipe"].stop()