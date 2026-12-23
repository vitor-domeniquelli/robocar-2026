#!/usr/bin/env python3
"""Teste supervisionado de seguimento da borda branca direita com a D435i.

O modo normal pode comandar PCA9685 CH0/CH4 somente depois de abrir a camera,
confirmar a borda e segurar ARMAR por 2 s. O modo ``--simular`` nunca abre
atuadores. ``--autoteste`` valida a logica sem GUI, camera ou hardware.
"""
from __future__ import annotations

if __name__ == "__main__":
    import sys as _sys_sim
    if any(a in ("-simulacao", "--simulacao", "--simular") for a in _sys_sim.argv[1:]):
        from _simulacao_local import preparar_execucao
        preparar_execucao(__file__)


import argparse
from dataclasses import dataclass
from datetime import datetime
import json
import math
import os
from pathlib import Path
import queue
import signal
import sys
import threading
import time
import tkinter as tk
from tkinter import messagebox, ttk

import numpy as np

from _display_ui import configurar_janela_touch, excluir_widget_do_gesto_saida
from _calibracao_compartilhada import carregar_calibracao
from _perfil_movimento import carregar_perfil, observar_perfil, aplicar_controller, pulso_visual
from _seguimento_linha import (
    ConfigDeteccao,
    ControladorPID,
    ControladorPurePursuit,
    ControladorStanley,
    GeometriaCamera,
    ModeloLinha,
    ajustar_linha_no_solo,
    ajustar_na_imagem,
    angulo_para_pulso,
    detectar_linha,
    erros_seguimento,
    projetar_solo,
)

ALTURA_CAMERA_M = 0.225
INCLINACAO_CAMERA_DEG = 45.0
CAMERA_LINHA_SERIAL_PADRAO = "918512072307"
# Alvo fisico: centro do carrinho ao centro da faixa branca. A geometria
# completa da camera ainda nao foi calibrada. No ensaio de 01/12/2026,
# 20,0 cm na trena corresponderam a 16,3 cm no modelo atual.
ALVO_FISICO_LATERAL_M = 0.20
REFERENCIA_MODELO_LATERAL_M = 0.163
PREVIEW_M = 0.25
ROI_TOPO = 0.0
ROI_BASE = 1.0
ROI_ESQUERDA = 0.38
ROI_DIREITA = 1.0
MINIMO_LARGURA_LINHA_PX = 30
IMAGEM_REFERENCIA_Y_FRACAO = 0.50
CONTROLE_IMAGEM_KP_US_PX = 2.0
CONTROLE_IMAGEM_ZONA_MORTA_PX = 8.0
CONTROLE_IMAGEM_MAX_DELTA_US = 220
CONTROLE_IMAGEM_MAX_PASSO_QUADRO_US = 25
LARGURA = 640
ALTURA = 480
FPS = 30
INTERVALO_GUI_MS = 50
IDADE_MAXIMA_QUADRO_S = 0.50
TEMPO_SEGURAR_ARMAR_S = 2.0
TEMPO_NEUTRO_ARMAMENTO_S = 2.0
TEMPO_NEUTRO_CONFIRMADO_S = 0.5
CONFIANCA_MINIMA_MOVIMENTO = 0.35
RECUPERACAO_MAXIMA_S = 0.80
RECUPERACAO_QUADROS_VALIDOS = 3
RECUPERACAO_GANHO_DIRECAO = 1.30
RECUPERACAO_DELTA_MIN_US = 70
RECUPERACAO_DELTA_MAX_US = 300
LOG_EVENTOS = Path(__file__).resolve().with_name("SEGUIMENTO_LINHA_EVENTOS.jsonl")

INSTRUCOES = """SEGUIMENTO LATERAL — LINHA BRANCA A DIREITA

Este programa testa no carrinho real o seguimento da borda branca direita.
Ele abre a imagem RGB da D435i, detecta uma unica linha branca, converte-a
para o plano do solo somente para telemetria. A direcao usa provisoriamente
o erro em pixels, mantendo a faixa no centro horizontal da ROI.

Montagem atual: segunda D435i dedicada ao piso, serial 918512072307, apontada
45 graus para baixo. Altura provisoria: 22,5 cm. A deteccao usa somente a area
marcada a direita da imagem (ROI X38%-100%, Y0%-100%).
Um candidato branco precisa ter pelo menos 30 pixels contiguos de largura.
Alvo fisico: aproximadamente 20 cm do
centro do carrinho ao centro da faixa. Referencia interna provisoria: 16,3 cm,
obtida diretamente com trena. Preview: 0,25 m.
Altura, angulo real e extrinsecos ainda precisam de calibracao com trena/alvos.

SEGURANCA
- Inicia com PCA9685 fechado e canais em FULL OFF.
- INICIAR CAMERA nao move o carrinho.
- Para mover: linha confiavel, segure ARMAR por 2 s, solte e aguarde mais 2 s
  em neutro. A tracao usa somente o menor degrau de frente ja adotado.
- Se a linha sair pela direita/esquerda, a recuperacao usa por no maximo 0,8 s
  o ultimo lado/rumo valido, sempre no menor degrau de tracao. Tres quadros
  validos consecutivos retomam o seguimento. Sem recuperar, para em FULL OFF.
- Quadro atrasado, erro de processamento ou PARAR sempre causam FULL OFF.
- CH0 inicia em1500us e muda no maximo25us por quadro; zona morta de8px.
- Mantenha desligamento fisico ao alcance. Este e um ensaio experimental:
  geometria, relacao angulo->pulso e desempenho ainda nao foram validados.

INICIAR CAMERA abre a D435i. PARAR MOVIMENTO nao fecha a camera. FECHAR encerra.
Em --simular, a linha e sintetica e camera/PCA/motores nunca sao acessados.
"""


def registrar_evento(evento: str, **dados) -> None:
    """Grava telemetria duravel sem tornar uma falha de log causa de movimento."""
    registro = {
        "schema": 1,
        "timestamp": datetime.now().astimezone().isoformat(timespec="milliseconds"),
        "evento": evento,
        "dados": dados,
    }
    try:
        with LOG_EVENTOS.open("a", encoding="utf-8", newline="\n") as arquivo:
            arquivo.write(json.dumps(registro, ensure_ascii=False, sort_keys=True) + "\n")
            arquivo.flush()
            os.fsync(arquivo.fileno())
    except OSError:
        pass


def comando_movimento_seguro(resultado: ResultadoQuadro | None, idade_s: float,
                             distancia_parada_m: float | None = None) -> tuple[bool, int, str]:
    """Decide se a percepcao permite tracao; funcao pura para regressao."""
    if resultado is None:
        return False, 1500, "sem quadro processado"
    if not math.isfinite(idade_s) or idade_s < 0 or idade_s > IDADE_MAXIMA_QUADRO_S:
        return False, 1500, "quadro atrasado"
    if not resultado.detectou or resultado.pulso_us is None:
        return False, 1500, "borda nao detectada"
    if resultado.confianca < CONFIANCA_MINIMA_MOVIMENTO:
        return False, 1500, "confianca insuficiente"
    if not 1054 <= resultado.pulso_us <= 1932:
        return False, 1500, "pulso de direcao fora do limite"
    if distancia_parada_m is not None:
        if (type(distancia_parada_m) not in (int,float) or not math.isfinite(distancia_parada_m)
                or distancia_parada_m < 0):
            return False, 1500, "distancia de parada invalida"
        alcance = resultado.alcance_estimado_m
        if distancia_parada_m > 0 and (alcance is None or not math.isfinite(alcance)
                                       or alcance < distancia_parada_m):
            return False, 1500, "alcance estimado da linha insuficiente para a parada calibrada"
    return True, int(resultado.pulso_us), "borda valida"


def pulso_recuperacao(ultimo_pulso_us: int, ultimo_ey_m: float) -> tuple[int, str]:
    """Amplifica de modo limitado o ultimo rumo valido para buscar a linha.

    Pulso menor que1500 vira para a direita. Se o ultimo comando estava quase
    neutro, o sinal de ey decide o lado: linha a direita -> buscar a direita.
    """
    if not 1054 <= int(ultimo_pulso_us) <= 1932:
        raise ValueError("ultimo pulso de direcao invalido")
    if not math.isfinite(float(ultimo_ey_m)):
        raise ValueError("ultimo ey invalido")
    delta = int(ultimo_pulso_us) - 1500
    if abs(delta) < RECUPERACAO_DELTA_MIN_US:
        if abs(float(ultimo_ey_m)) < 1e-6:
            raise ValueError("lado da linha desconhecido")
        delta = -RECUPERACAO_DELTA_MIN_US if ultimo_ey_m > 0 else RECUPERACAO_DELTA_MIN_US
    else:
        delta = int(round(delta * RECUPERACAO_GANHO_DIRECAO))
    delta = max(-RECUPERACAO_DELTA_MAX_US, min(RECUPERACAO_DELTA_MAX_US, delta))
    lado = "DIREITA" if delta < 0 else "ESQUERDA"
    return 1500 + delta, lado


def carregar_sdk():
    """Carrega o SDK privado do projeto sem alterar o Python do sistema."""
    local = Path(__file__).resolve().parents[1] / "dependencias" / "realsense-2.59.1-py313" / "python"
    if local.is_dir() and str(local) not in sys.path:
        sys.path.insert(0, str(local))
    import pyrealsense2  # type: ignore
    return pyrealsense2


def selecionar_camera_linha(rs, serial: str):
    """Seleciona explicitamente a D435i inferior; nunca usa a primeira da lista."""
    dispositivos = list(rs.context().query_devices())
    encontrados = []
    for dispositivo in dispositivos:
        def info(campo, padrao=""):
            try:
                return dispositivo.get_info(campo) if dispositivo.supports(campo) else padrao
            except Exception:
                return padrao
        dados = {
            "serial": info(rs.camera_info.serial_number),
            "nome": info(rs.camera_info.name),
            "porta": info(rs.camera_info.physical_port),
            "usb": info(rs.camera_info.usb_type_descriptor),
        }
        encontrados.append(dados)
        if dados["serial"] == serial:
            return dispositivo, dados
    resumo = ", ".join(
        f"{item['serial'] or 'sem-serial'}@{item['porta'] or '?'} USB{item['usb'] or '?'}"
        for item in encontrados
    ) or "nenhuma RealSense"
    raise RuntimeError(f"Camera de linha serial {serial} nao encontrada; presentes: {resumo}")


@dataclass(frozen=True)
class ResultadoQuadro:
    imagem_rgb: np.ndarray
    imagem_bordas_rgb: np.ndarray
    detectou: bool
    confianca: float
    pontos: int
    ey_m: float | None
    ephi_rad: float | None
    curvatura: float | None
    linha_x_px: float | None
    alvo_x_px: float | None
    erro_imagem_px: float | None
    angulo_rad: float | None
    pulso_us: int | None
    motivo: str
    alcance_estimado_m: float | None = None


def distancia_lateral_linha_m(resultado: ResultadoQuadro | None) -> float | None:
    """Distancia assinada centro do carrinho -> linha; direita e positiva.

    `ey_m` e o erro da trajetoria virtual, ja descontada a referencia interna.
    O retorno continua no sistema geometrico bruto ainda nao calibrado.
    """
    if resultado is None or not resultado.detectou or resultado.ey_m is None:
        return None
    distancia = REFERENCIA_MODELO_LATERAL_M + float(resultado.ey_m)
    return distancia if math.isfinite(distancia) else None


def texto_distancia_linha(resultado: ResultadoQuadro | None) -> str:
    distancia = distancia_lateral_linha_m(resultado)
    if distancia is None:
        return "LEITURA DO MODELO: --"
    lado = "DIREITA" if distancia >= 0 else "ESQUERDA"
    return f"LEITURA DO MODELO: {abs(distancia)*100:.1f} cm ({lado})"


def marcar_bordas_verdes(imagem_rgb: np.ndarray, mascara: np.ndarray, espessura: int = 2) -> np.ndarray:
    """Contorna em verde a regiao segmentada, sem OpenCV nem acesso a hardware."""
    if imagem_rgb.ndim != 3 or imagem_rgb.shape[2] != 3:
        raise ValueError("Imagem deve ser RGB")
    if mascara.shape != imagem_rgb.shape[:2]:
        raise ValueError("Mascara e imagem devem ter as mesmas dimensoes")
    if espessura < 1:
        raise ValueError("Espessura deve ser positiva")

    m = np.asarray(mascara, dtype=bool)
    interior = np.zeros_like(m)
    interior[1:-1, 1:-1] = (
        m[1:-1, 1:-1]
        & m[:-2, 1:-1] & m[2:, 1:-1]
        & m[1:-1, :-2] & m[1:-1, 2:]
    )
    borda = m & ~interior
    grossa = borda.copy()
    for deslocamento in range(1, espessura):
        grossa[deslocamento:, :] |= borda[:-deslocamento, :]
        grossa[:-deslocamento, :] |= borda[deslocamento:, :]
        grossa[:, deslocamento:] |= borda[:, :-deslocamento]
        grossa[:, :-deslocamento] |= borda[:, deslocamento:]
    saida = imagem_rgb.copy()
    saida[grossa] = (0, 255, 0)
    return saida


def criar_controlador(nome: str):
    if nome == "PID":
        return ControladorPID()
    if nome == "Stanley":
        return ControladorStanley()
    if nome == "Pure Pursuit":
        return ControladorPurePursuit(lookahead_m=PREVIEW_M)
    raise ValueError(f"Controlador desconhecido: {nome}")


def comando_direcao_imagem(
    linha_x_px: float,
    alvo_x_px: float,
    pulso_anterior_us: int = 1500,
) -> tuple[int, float, float]:
    """Mantem a faixa no centro da ROI sem projecao metrificada.

    Faixa a direita do alvo gera pulso menor que1500 (vira a direita). O slew
    limita a primeira correcao e cada quadro seguinte para evitar um salto ao
    esterco maximo.
    """
    if not all(math.isfinite(v) for v in (linha_x_px, alvo_x_px, pulso_anterior_us)):
        raise ValueError("controle de imagem recebeu valor nao finito")
    erro_px = float(linha_x_px - alvo_x_px)
    erro_ativo = 0.0
    if abs(erro_px) > CONTROLE_IMAGEM_ZONA_MORTA_PX:
        erro_ativo = math.copysign(abs(erro_px) - CONTROLE_IMAGEM_ZONA_MORTA_PX, erro_px)
    delta_alvo = max(
        -CONTROLE_IMAGEM_MAX_DELTA_US,
        min(CONTROLE_IMAGEM_MAX_DELTA_US, -CONTROLE_IMAGEM_KP_US_PX * erro_ativo),
    )
    alvo_us = 1500.0 + delta_alvo
    anterior = max(1054.0, min(1932.0, float(pulso_anterior_us)))
    pulso = max(
        anterior - CONTROLE_IMAGEM_MAX_PASSO_QUADRO_US,
        min(anterior + CONTROLE_IMAGEM_MAX_PASSO_QUADRO_US, alvo_us),
    )
    pulso_int = int(round(max(1054.0, min(1932.0, pulso))))
    if pulso_int >= 1500:
        angulo = math.radians(25.0) * (pulso_int - 1500) / (1932 - 1500)
    else:
        angulo = -math.radians(25.0) * (1500 - pulso_int) / (1500 - 1054)
    return pulso_int, erro_px, angulo


def processar_quadro(
    imagem_rgb: np.ndarray,
    intrinsecos: dict[str, float],
    controlador_nome: str = "Pure Pursuit",
    velocidade_m_s: float = 0.15,
    pulso_anterior_us: int = 1500,
    preview_m: float = PREVIEW_M,
    altura_m: float = ALTURA_CAMERA_M,
    inclinacao_deg: float = INCLINACAO_CAMERA_DEG,
    roi: tuple[float, float, float, float] = (ROI_TOPO, ROI_BASE, ROI_ESQUERDA, ROI_DIREITA),
) -> ResultadoQuadro:
    """Processa um RGB sem acessar camera, Tk ou atuadores.

    altura_m, inclinacao_deg e roi existem para reaproveitar esta deteccao
    com uma camera montada de outro jeito. Os padroes reproduzem a camera
    do piso, entao nenhum chamador existente muda de comportamento.
    """
    if imagem_rgb.shape != (ALTURA, LARGURA, 3) or imagem_rgb.dtype != np.uint8:
        raise ValueError("Quadro deve ser RGB uint8 640x480")
    geo = GeometriaCamera(
        altura_m=altura_m,
        inclinacao_deg=inclinacao_deg,
        fx=float(intrinsecos["fx"]), fy=float(intrinsecos["fy"]),
        cx=float(intrinsecos["cx"]), cy=float(intrinsecos["cy"]),
    )
    cfg = ConfigDeteccao(
        roi_topo=roi[0], roi_base=roi[1],
        roi_esquerda=roi[2], roi_direita=roi[3],
        minimo_pixels_linha=MINIMO_LARGURA_LINHA_PX,
        preferir_centro_roi=True,
    )
    # Branco e invariavel a troca RGB/BGR; converter_sv usa apenas max/min.
    deteccao = detectar_linha(imagem_rgb, cfg)
    saida = imagem_rgb.copy()
    imagem_bordas = marcar_bordas_verdes(imagem_rgb, deteccao.mascara)
    topo, base = deteccao.roi
    esquerda, direita = deteccao.roi_horizontal
    saida[topo:topo + 2, :, :] = (255, 180, 0)
    saida[base - 1:base + 1, :, :] = (255, 180, 0)
    saida[:, esquerda:esquerda + 3, :] = (160, 30, 255)
    saida[:, direita - 2:direita + 1, :] = (160, 30, 255)
    if not deteccao.valida:
        return ResultadoQuadro(saida, imagem_bordas, False, deteccao.confianca, int(deteccao.linhas.size),
                               None, None, None, None, None, None, None, None, deteccao.motivo)

    modelo_img = ajustar_na_imagem(deteccao, cfg)
    x, y, valido = projetar_solo(deteccao.colunas, deteccao.linhas, geo)
    modelo = ajustar_linha_no_solo(x, y, valido)
    if modelo_img is None or modelo is None:
        return ResultadoQuadro(saida, imagem_bordas, False, deteccao.confianca, int(deteccao.linhas.size),
                               None, None, None, None, None, None, None, None, "ajuste geometrico invalido")

    linhas = deteccao.linhas.astype(int)
    colunas = np.clip(np.rint(deteccao.colunas).astype(int), 0, LARGURA - 1)
    for deslocamento in range(-2, 3):
        cols = np.clip(colunas + deslocamento, 0, LARGURA - 1)
        saida[linhas, cols] = (255, 30, 30)

    erros = erros_seguimento(modelo, REFERENCIA_MODELO_LATERAL_M, preview_m)
    linha_referencia = int(round(IMAGEM_REFERENCIA_Y_FRACAO * (ALTURA - 1)))
    linha_x = float(np.polyval(modelo_img.coeficientes, linha_referencia))
    alvo_x = (esquerda + direita) / 2.0
    pulso, erro_imagem_px, angulo = comando_direcao_imagem(
        linha_x, alvo_x, pulso_anterior_us,
    )
    x_ref = int(round(max(0.0, min(LARGURA - 1.0, linha_x))))
    x_alvo = int(round(alvo_x))
    saida[max(0, linha_referencia - 2):linha_referencia + 3,
          max(0, x_alvo - 12):min(LARGURA, x_alvo + 13)] = (0, 255, 255)
    saida[max(0, linha_referencia - 7):linha_referencia + 8,
          max(0, x_alvo - 1):min(LARGURA, x_alvo + 2)] = (0, 255, 255)
    saida[max(0, linha_referencia - 5):linha_referencia + 6,
          max(0, x_ref - 2):min(LARGURA, x_ref + 3)] = (255, 255, 0)
    return ResultadoQuadro(
        saida, imagem_bordas, True, deteccao.confianca, int(deteccao.linhas.size),
        erros.ey_m, erros.ephi_rad, erros.curvatura,
        linha_x, alvo_x, erro_imagem_px,
        angulo, pulso, deteccao.motivo, alcance_estimado_m=modelo.x_max,
    )


class CameraRGB(threading.Thread):
    """Dona exclusiva da camera; publica apenas o quadro mais recente."""
    def __init__(self, simular: bool = False, camera_serial: str = CAMERA_LINHA_SERIAL_PADRAO):
        super().__init__(daemon=True)
        self.simular = simular
        self.camera_serial = camera_serial
        self.parar_evento = threading.Event()
        self.quadros: queue.Queue[tuple[np.ndarray, dict[str, float], float]] = queue.Queue(maxsize=1)
        self.mensagens: queue.Queue[tuple[str, str]] = queue.Queue()
        self.pipeline = None

    def publicar(self, item) -> None:
        try:
            self.quadros.get_nowait()
        except queue.Empty:
            pass
        self.quadros.put_nowait(item)

    @staticmethod
    def _malha_solo(intr: dict[str, float]) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        u = np.arange(LARGURA, dtype=float)[None, :].repeat(ALTURA, axis=0)
        v = np.arange(ALTURA, dtype=float)[:, None].repeat(LARGURA, axis=1)
        geo = GeometriaCamera(ALTURA_CAMERA_M, INCLINACAO_CAMERA_DEG,
                              intr["fx"], intr["fy"], intr["cx"], intr["cy"])
        return projetar_solo(u, v, geo)

    def _simular(self) -> None:
        intr = {"fx": 600.0, "fy": 600.0, "cx": 320.0, "cy": 240.0}
        x, y, valido = self._malha_solo(intr)
        inicio = time.monotonic()
        while not self.parar_evento.is_set():
            agora = time.monotonic()
            lateral = 0.10 + 0.025 * math.sin((agora - inicio) * 0.7)
            linha = valido & (x >= 0.09) & (x <= 0.42) & (np.abs(y - lateral) <= 0.025)
            imagem = np.full((ALTURA, LARGURA, 3), 45, dtype=np.uint8)
            imagem[linha] = 245
            self.publicar((imagem, intr, agora))
            self.parar_evento.wait(1.0 / 20.0)

    def _real(self) -> None:
        rs = carregar_sdk()
        _dispositivo, identidade = selecionar_camera_linha(rs, self.camera_serial)
        pipeline = rs.pipeline()
        config = rs.config()
        config.enable_device(self.camera_serial)
        config.enable_stream(rs.stream.color, LARGURA, ALTURA, rs.format.rgb8, FPS)
        perfil = pipeline.start(config)
        self.pipeline = pipeline
        self.mensagens.put((
            "estado",
            f"Camera piso {identidade['serial']} • porta {identidade['porta']} • USB {identidade['usb']}",
        ))
        video = perfil.get_stream(rs.stream.color).as_video_stream_profile()
        i = video.get_intrinsics()
        intr = {"fx": float(i.fx), "fy": float(i.fy), "cx": float(i.ppx), "cy": float(i.ppy)}
        while not self.parar_evento.is_set():
            frames = pipeline.poll_for_frames()
            quadro = frames.get_color_frame() if frames else None
            if quadro:
                imagem = np.asanyarray(quadro.get_data()).copy()
                self.publicar((imagem, intr, time.monotonic()))
            else:
                self.parar_evento.wait(0.01)

    def run(self) -> None:
        try:
            self.mensagens.put(("estado", "SIMULACAO ativa" if self.simular else "Abrindo D435i..."))
            (self._simular if self.simular else self._real)()
        except Exception as exc:
            self.mensagens.put(("erro", f"{type(exc).__name__}: {exc}"))
        finally:
            if self.pipeline is not None:
                try:
                    self.pipeline.stop()
                except Exception as exc:
                    self.mensagens.put(("erro", f"Falha ao liberar camera: {exc}"))
            self.pipeline = None
            self.mensagens.put(("fechado", "Camera liberada"))

    def solicitar_parada(self) -> None:
        self.parar_evento.set()


class Aplicacao:
    def __init__(self, root: tk.Tk, simular: bool, permitir_atuacao: bool = True,
                 camera_serial: str = CAMERA_LINHA_SERIAL_PADRAO, calibracao_dir=None):
        self.root = root
        self.simular = simular
        self.permitir_atuacao = bool(permitir_atuacao and not simular)
        self.calibracao_movimento = carregar_calibracao(calibracao_dir)
        self.perfil_dir=calibracao_dir
        self.perfil_movimento=carregar_perfil(calibracao_dir)
        self.distancia_parada_m = self.calibracao_movimento.distancia_parada_m()
        self.preview_m, self.velocidade_estimada_m_s = self.calibracao_movimento.seguimento(PREVIEW_M,.15)
        self.camera_serial = camera_serial
        self.worker: CameraRGB | None = None
        self.fechando = False
        self.foto = None
        self.foto_calibracao = None
        self.ultimo_seq = 0
        self.ultimo_resultado: ResultadoQuadro | None = None
        self.ultimo_quadro_s: float | None = None
        self.movimento_armado = False
        self.armando = False
        self.recuperando = False
        self.inicio_recuperacao_s: float | None = None
        self.quadros_validos_recuperacao = 0
        self.ultimo_pulso_valido_us: int | None = None
        self.ultimo_ey_valido_m: float | None = None
        self.ultimo_erro_imagem_px: float | None = None
        self.ultimo_log_controle_s = 0.0
        self.inicio_pressao_armar: float | None = None
        self.job_armamento = None
        self.lock_fd: int | None = None
        self.i2c = None
        self.pca = None
        self.controller = None
        root.title("Seguimento lateral — linha direita")
        configurar_janela_touch(root)
        root.protocol("WM_DELETE_WINDOW", self.fechar)

        topo = tk.Frame(root, bg="#20252b", padx=8, pady=5)
        topo.pack(fill="x")
        tk.Label(topo, text="Seguimento da linha", bg="#20252b", fg="white",
                 font=("Sans", -20, "bold")).pack(side="left")
        self.atuacao_var = tk.StringVar(
            value="DESARMADO — FULL OFF" if self.permitir_atuacao else "DIAGNOSTICO — PWM BLOQUEADO"
        )
        tk.Label(topo, textvariable=self.atuacao_var, bg="#8b1a1a", fg="white",
                 font=("Sans", -14, "bold"), padx=8).pack(side="right")

        estilo = ttk.Style(root)
        estilo.configure("Seguimento.TNotebook.Tab", font=("Sans", -13, "bold"), padding=(18, 5))
        self.abas = ttk.Notebook(root, style="Seguimento.TNotebook")
        self.abas.pack(fill="both", expand=True, padx=5, pady=(3, 0))

        corpo = tk.Frame(self.abas, bg="#11161c", padx=6, pady=5)
        self.abas.add(corpo, text="OPERAÇÃO")
        corpo.grid_columnconfigure(0, weight=3)
        corpo.grid_columnconfigure(1, weight=2)
        corpo.grid_rowconfigure(0, weight=1)
        self.canvas = tk.Canvas(corpo, bg="black", highlightthickness=1,
                                highlightbackground="#506070", width=510, height=310)
        self.canvas.grid(row=0, column=0, sticky="nsew", padx=(0, 6))

        lateral = tk.Frame(corpo, bg="#1b222a", padx=8, pady=7)
        lateral.grid(row=0, column=1, sticky="nsew")
        self.controlador = tk.StringVar(value="Imagem (centro da ROI)")
        tk.Label(lateral, text="Controle de direcao", bg="#1b222a", fg="white",
                 font=("Sans", -13, "bold")).pack(anchor="w")
        caixa = ttk.Combobox(lateral, textvariable=self.controlador, state="readonly",
                             values=("Imagem (centro da ROI)",), font=("Sans", -13))
        caixa.pack(fill="x", pady=(2, 7))
        self.estado = tk.StringVar(value="PARADO — camera fechada")
        self.metricas = tk.StringVar(
            value="Linha: —\nDistancia lateral: —\ney: —\nephi: —\nCurvatura: —\nDirecao: —"
        )
        tk.Label(lateral, textvariable=self.estado, bg="#1b222a", fg="#ffd75e",
                 justify="left", anchor="w", wraplength=300, font=("Sans", -13, "bold")).pack(fill="x")
        tk.Label(lateral, textvariable=self.metricas, bg="#1b222a", fg="white",
                 justify="left", anchor="nw", font=("Sans", -13)).pack(fill="both", expand=True, pady=7)
        tk.Label(lateral, text=(
                     f"{ALTURA_CAMERA_M*100:.1f} cm | {INCLINACAO_CAMERA_DEG:.0f}° | "
                     f"ROI X {ROI_ESQUERDA*100:.0f}–{ROI_DIREITA*100:.0f}% | "
                     f"Y {ROI_TOPO*100:.0f}–{ROI_BASE*100:.0f}% | "
                     f"LARGURA MIN {MINIMO_LARGURA_LINHA_PX}px | "
                     "SELECAO: MAIS PROXIMA DO CENTRO\n"
                     f"Alvo fisico ~{ALVO_FISICO_LATERAL_M*100:.0f} cm | "
                     f"ref. modelo {REFERENCIA_MODELO_LATERAL_M*100:.1f} cm | preview {self.preview_m:.2f} m"
                 ),
                 bg="#1b222a", fg="#aeb8c2", justify="left", font=("Sans", -11)).pack(anchor="w")

        calibracao = tk.Frame(self.abas, bg="#11161c", padx=6, pady=5)
        self.abas.add(calibracao, text="MIRAR LINHA")
        calibracao.grid_columnconfigure(0, weight=1)
        calibracao.grid_rowconfigure(0, weight=1)
        self.canvas_calibracao = tk.Canvas(
            calibracao, bg="black", highlightthickness=1,
            highlightbackground="#39d353", width=700, height=285,
        )
        self.canvas_calibracao.grid(row=0, column=0, sticky="nsew")
        self.calibracao_var = tk.StringVar(
            value="Abra a câmera e mire na linha. Verde = bordas reconhecidas. Esta aba não movimenta o carrinho."
        )
        tk.Label(
            calibracao, textvariable=self.calibracao_var, bg="#132019", fg="#79ff9b",
            justify="left", anchor="w", wraplength=810, font=("Sans", -13, "bold"),
            padx=8, pady=4,
        ).grid(row=1, column=0, sticky="ew", pady=(4, 0))
        self.abas.bind("<<NotebookTabChanged>>", self._trocar_aba)

        rodape = tk.Frame(root, bg="#20252b", padx=7, pady=5)
        rodape.pack(fill="x")
        self.iniciar_btn = tk.Button(rodape, text="CAMERA", command=self.iniciar,
                                     bg="#168a50", fg="white", font=("Sans", -14, "bold"))
        self.iniciar_btn.pack(side="left", fill="x", expand=True, padx=(0, 5))
        self.armar_btn = tk.Button(rodape, text="SEGURE 2 s\nPARA ARMAR", state="disabled",
                                   bg="#1666a8", fg="white", font=("Sans", -13, "bold"))
        self.armar_btn.pack(side="left", fill="x", expand=True, padx=5)
        self.armar_btn.bind("<ButtonPress-1>", self._pressionar_armar)
        self.armar_btn.bind("<ButtonRelease-1>", self._soltar_armar)
        self.parar_btn = tk.Button(rodape, text="PARAR\nMOVIMENTO", command=self.parar_movimento,
                                   state="disabled", bg="#c07a16", fg="white",
                                   font=("Sans", -13, "bold"))
        self.parar_btn.pack(side="left", fill="x", expand=True, padx=5)
        fechar = tk.Button(rodape, text="FECHAR", command=self.fechar,
                           bg="#a52323", fg="white", font=("Sans", -14, "bold"))
        fechar.pack(side="left", fill="x", expand=True, padx=(5, 0))
        for botao in (self.iniciar_btn, self.armar_btn, self.parar_btn, fechar):
            excluir_widget_do_gesto_saida(botao)
        registrar_evento("aplicacao_aberta", simular=simular, permitir_atuacao=self.permitir_atuacao)
        self.job = root.after(INTERVALO_GUI_MS, self.atualizar)
        observar_perfil(root,lambda:self.movimento_armado or self.armando or self.fechando,
                        self._sincronizar_perfil,self.perfil_dir)

    def _sincronizar_perfil(self,perfil):
        self.perfil_movimento=perfil
        self.calibracao_movimento=carregar_calibracao(self.perfil_dir)
        self.distancia_parada_m=self.calibracao_movimento.distancia_parada_m()
        self.preview_m,self.velocidade_estimada_m_s=self.calibracao_movimento.seguimento(PREVIEW_M,.15)
        aplicar_controller(self.controller,perfil)

    def _aba_operacao_ativa(self) -> bool:
        return bool(self.abas.index(self.abas.select()) == 0)

    def _trocar_aba(self, _evento=None) -> None:
        if not self._aba_operacao_ativa():
            if self.movimento_armado or self.armando or self.controller is not None:
                self.parar_movimento("aba MIRAR LINHA aberta")
            self.armar_btn.configure(state="disabled")
            self.calibracao_var.set(
                "MIRE NA LINHA — verde marca as bordas segmentadas. Sem verde = linha não reconhecida. PWM bloqueado nesta aba."
            )
        elif self.worker and self.worker.is_alive() and self.permitir_atuacao:
            self.armar_btn.configure(state="normal")

    def iniciar(self) -> None:
        if self.worker and self.worker.is_alive():
            return
        self.worker = CameraRGB(self.simular, self.camera_serial)
        self.worker.start()
        self.iniciar_btn.configure(state="disabled")
        self.armar_btn.configure(
            state="normal" if self.permitir_atuacao and self._aba_operacao_ativa() else "disabled"
        )
        self.estado.set("SIMULACAO — sem USB/PWM" if self.simular else "Abrindo camera — sem PWM")
        registrar_evento("camera_solicitada", simular=self.simular)

    def parar_camera(self) -> None:
        self.parar_movimento("camera parada")
        if self.worker:
            self.worker.solicitar_parada()
        self.armar_btn.configure(state="disabled")
        self.estado.set("Liberando camera...")

    def _pressionar_armar(self, _evento=None) -> None:
        if not self.permitir_atuacao or not self._aba_operacao_ativa() or self.armando or self.movimento_armado:
            return
        self._sincronizar_perfil(carregar_perfil(self.perfil_dir))
        self.inicio_pressao_armar = time.monotonic()
        self.armar_btn.configure(text="SEGURE... 2,0 s")
        self._atualizar_contagem_armar()

    def _atualizar_contagem_armar(self) -> None:
        if self.inicio_pressao_armar is None:
            return
        decorrido = time.monotonic() - self.inicio_pressao_armar
        restante = max(0.0, TEMPO_SEGURAR_ARMAR_S - decorrido)
        self.armar_btn.configure(text=f"SEGURE... {restante:.1f} s")
        self.job_armamento = self.root.after(100, self._atualizar_contagem_armar)

    def _soltar_armar(self, _evento=None) -> None:
        inicio = self.inicio_pressao_armar
        self.inicio_pressao_armar = None
        if self.job_armamento is not None:
            try:
                self.root.after_cancel(self.job_armamento)
            except tk.TclError:
                pass
            self.job_armamento = None
        self.armar_btn.configure(text="SEGURE 2 s\nPARA ARMAR")
        if inicio is None or time.monotonic() - inicio < TEMPO_SEGURAR_ARMAR_S:
            self.estado.set("Armamento cancelado: segure por 2 segundos completos")
            return
        self._iniciar_armamento()

    def _iniciar_armamento(self) -> None:
        if not self.permitir_atuacao or not self._aba_operacao_ativa():
            self.estado.set("ATUACAO BLOQUEADA — use a aba OPERAÇÃO")
            return
        agora = time.monotonic()
        idade = math.inf if self.ultimo_quadro_s is None else agora - self.ultimo_quadro_s
        permitido, _pulso, motivo = comando_movimento_seguro(self.ultimo_resultado, idade, self.distancia_parada_m)
        if not permitido:
            self.estado.set(f"ARMAMENTO BLOQUEADO — {motivo}")
            registrar_evento("armamento_bloqueado", motivo=motivo)
            return
        try:
            from Controle_BT_teste import (
                PCA_ADDRESS, PWM_FREQUENCY_HZ, VehicleController,
                acquire_control_lock, conflicting_control_processes,
            )
            conflitos = conflicting_control_processes()
            if conflitos:
                raise RuntimeError("outro teste de controle esta ativo: " + "; ".join(conflitos))
            self.lock_fd = acquire_control_lock()
            import board
            from adafruit_pca9685 import PCA9685
            self.i2c = board.I2C()
            self.pca = PCA9685(self.i2c, address=PCA_ADDRESS)
            self.pca.frequency = PWM_FREQUENCY_HZ
            self.controller = VehicleController(self.pca, watchdog_seconds=1)
            self.controller.initialize_off()
            self.controller.begin_arming()
            self.armando = True
            self.armar_btn.configure(state="disabled")
            self.parar_btn.configure(state="normal")
            self.atuacao_var.set("ARMAMENTO — NEUTRO 2 s")
            self.estado.set("Linha valida; estabilizando ESC em neutro por 2 s")
            registrar_evento("armamento_neutro_iniciado", duracao_s=TEMPO_NEUTRO_ARMAMENTO_S)
            self.root.after(int(TEMPO_NEUTRO_ARMAMENTO_S * 1000), self._concluir_armamento)
        except Exception as exc:
            self.estado.set(f"FALHA AO ARMAR — {exc}")
            registrar_evento("falha_armamento", erro=f"{type(exc).__name__}: {exc}")
            self._liberar_atuadores()

    def _concluir_armamento(self) -> None:
        if not self.armando or self.controller is None:
            return
        agora = time.monotonic()
        idade = math.inf if self.ultimo_quadro_s is None else agora - self.ultimo_quadro_s
        permitido, _pulso, motivo = comando_movimento_seguro(self.ultimo_resultado, idade, self.distancia_parada_m)
        if not permitido:
            self.estado.set(f"ARMAMENTO CANCELADO — {motivo}")
            registrar_evento("armamento_cancelado", motivo=motivo)
            self.armando = False
            self._liberar_atuadores()
            return
        try:
            self.controller.complete_arming()
            mensagem = self.controller.apply_command(
                "PARADO", agora, invert_traction=False, invert_steering=False,
            )
            self.recuperando = False
            self.inicio_recuperacao_s = None
            self.quadros_validos_recuperacao = 0
            self.atuacao_var.set("ARMADO — NEUTRO CONFIRMADO")
            self.estado.set("S/PARADO confirmado; aguardando 0,5 s antes de F")
            registrar_evento(
                "neutro_confirmado_antes_frente",
                duracao_s=TEMPO_NEUTRO_CONFIRMADO_S,
                mensagem=mensagem,
                tracao_us=self.controller.traction_us,
            )
            self.root.after(
                int(TEMPO_NEUTRO_CONFIRMADO_S * 1000), self._liberar_movimento,
            )
        except Exception as exc:
            self.estado.set(f"FALHA AO LIBERAR — {exc}")
            registrar_evento("falha_liberacao", erro=f"{type(exc).__name__}: {exc}")
            self._liberar_atuadores()

    def _liberar_movimento(self) -> None:
        if not self.armando or self.controller is None:
            return
        agora = time.monotonic()
        idade = math.inf if self.ultimo_quadro_s is None else agora - self.ultimo_quadro_s
        permitido, _pulso, motivo = comando_movimento_seguro(self.ultimo_resultado, idade, self.distancia_parada_m)
        if not permitido:
            self.estado.set(f"LIBERACAO CANCELADA — {motivo}")
            registrar_evento("liberacao_cancelada", motivo=motivo)
            self.armando = False
            self._liberar_atuadores()
            return
        self.armando = False
        self.movimento_armado = True
        self.atuacao_var.set("ARMADO — VELOCIDADE MINIMA")
        self.estado.set("MOVIMENTO LIBERADO — seguindo borda direita")
        registrar_evento(
            "movimento_armado", sequencia="ARMAR->S/PARADO->F",
            neutro_confirmado_s=TEMPO_NEUTRO_CONFIRMADO_S,
            calibracao=self.calibracao_movimento.registro(),
            distancia_parada_m=self.distancia_parada_m,
            velocidade_estimada_m_s=self.velocidade_estimada_m_s,
        )

    def _aplicar_frente_validada(self, agora: float) -> None:
        """Usa a mesma API/semantica F validada fisicamente no Controle BT."""
        if self.controller is None:
            raise RuntimeError("controlador indisponivel")
        mensagem = self.controller.apply_command(
            "FRENTE", agora, invert_traction=False, invert_steering=False,
        )
        from Controle_BT_teste import TRACTION_FORWARD_US
        if self.controller.traction_us != TRACTION_FORWARD_US:
            raise RuntimeError(
                f"F nao aplicado: {mensagem}; CH4={self.controller.traction_us}"
            )

    def _aplicar_movimento(self, resultado: ResultadoQuadro, instante: float) -> None:
        if not self.movimento_armado or self.controller is None:
            return
        permitido, pulso, motivo = comando_movimento_seguro(resultado, time.monotonic() - instante,
                                                          self.distancia_parada_m)
        if not permitido:
            if motivo in {"borda nao detectada", "confianca insuficiente"}:
                self._recuperar_linha(motivo)
            else:
                self.parar_movimento(motivo)
            return
        try:
            self.controller._write_steering(pulso_visual(pulso,self.perfil_movimento.valores))
            agora = time.monotonic()
            self._aplicar_frente_validada(agora)
            self.ultimo_pulso_valido_us = int(pulso)
            self.ultimo_ey_valido_m = float(resultado.ey_m)
            self.ultimo_erro_imagem_px = float(resultado.erro_imagem_px)
            if agora - self.ultimo_log_controle_s >= 0.50:
                registrar_evento(
                    "controle_aplicado",
                    pulso_us=int(pulso), ey_m=round(float(resultado.ey_m), 5),
                    ephi_deg=round(math.degrees(float(resultado.ephi_rad)), 2),
                    curvatura=round(float(resultado.curvatura), 4),
                    confianca=round(float(resultado.confianca), 3),
                    recuperando=self.recuperando,
                    tracao_us=self.controller.traction_us,
                    linha_x_px=round(float(resultado.linha_x_px), 1),
                    alvo_x_px=round(float(resultado.alvo_x_px), 1),
                    erro_imagem_px=round(float(resultado.erro_imagem_px), 1),
                )
                self.ultimo_log_controle_s = agora
            if self.recuperando:
                decorrido = agora - (self.inicio_recuperacao_s or agora)
                if decorrido > RECUPERACAO_MAXIMA_S:
                    registrar_evento("recuperacao_timeout", duracao_s=round(decorrido, 3),
                                     durante_reaquisicao=True)
                    self.parar_movimento("linha nao estabilizada em 0,8 s")
                    return
                self.quadros_validos_recuperacao += 1
                if self.quadros_validos_recuperacao >= RECUPERACAO_QUADROS_VALIDOS:
                    registrar_evento("linha_reencontrada", duracao_s=round(decorrido, 3))
                    self.recuperando = False
                    self.inicio_recuperacao_s = None
                    self.quadros_validos_recuperacao = 0
                    self.atuacao_var.set("ARMADO — VELOCIDADE MINIMA")
                    self.estado.set("LINHA REENCONTRADA — seguindo a ~20 cm")
        except Exception as exc:
            self.estado.set(f"FALHA DE ATUACAO — {exc}")
            registrar_evento("falha_atuacao", erro=f"{type(exc).__name__}: {exc}")
            self.parar_movimento("falha de atuacao")

    def _recuperar_linha(self, motivo: str) -> None:
        """Busca curta e bilateral; nunca renova indefinidamente o prazo."""
        if not self.movimento_armado or self.controller is None:
            return
        agora = time.monotonic()
        if not self.recuperando:
            if self.ultimo_pulso_valido_us is None or self.ultimo_erro_imagem_px is None:
                self.parar_movimento("linha perdida sem rumo anterior")
                return
            self.recuperando = True
            self.inicio_recuperacao_s = agora
            self.quadros_validos_recuperacao = 0
            registrar_evento(
                "recuperacao_iniciada", motivo=motivo,
                ultimo_pulso_us=self.ultimo_pulso_valido_us,
                ultimo_erro_imagem_px=round(self.ultimo_erro_imagem_px, 1),
                limite_s=RECUPERACAO_MAXIMA_S,
            )
        decorrido = agora - (self.inicio_recuperacao_s or agora)
        if decorrido > RECUPERACAO_MAXIMA_S:
            registrar_evento("recuperacao_timeout", duracao_s=round(decorrido, 3))
            self.parar_movimento("linha nao reencontrada em 0,8 s")
            return
        # Uma nova perda interrompe a sequencia de quadros validos exigida
        # para declarar que a linha foi reencontrada de forma estavel.
        self.quadros_validos_recuperacao = 0
        try:
            pulso, lado = pulso_recuperacao(
                self.ultimo_pulso_valido_us, self.ultimo_erro_imagem_px,
            )
            self.controller._write_steering(pulso_visual(pulso,self.perfil_movimento.valores))
            self._aplicar_frente_validada(agora)
            self.atuacao_var.set(f"RECUPERANDO — {lado}")
            self.estado.set(f"LINHA FORA DA IMAGEM — buscando {lado.lower()} ({decorrido:.1f}/0.8 s)")
        except Exception as exc:
            registrar_evento("falha_recuperacao", erro=f"{type(exc).__name__}: {exc}")
            self.parar_movimento("falha na recuperacao")

    def parar_movimento(self, motivo="parada solicitada") -> None:
        estava_ativo = self.movimento_armado or self.armando or self.controller is not None
        self.movimento_armado = False
        self.armando = False
        self.recuperando = False
        self.inicio_recuperacao_s = None
        self.quadros_validos_recuperacao = 0
        self.ultimo_pulso_valido_us = None
        self.ultimo_ey_valido_m = None
        self.ultimo_erro_imagem_px = None
        self.ultimo_log_controle_s = 0.0
        self._liberar_atuadores()
        self.atuacao_var.set("DESARMADO — FULL OFF")
        self.parar_btn.configure(state="disabled")
        if self.worker and self.worker.is_alive() and self.permitir_atuacao and self._aba_operacao_ativa():
            self.armar_btn.configure(state="normal")
        if estava_ativo:
            self.estado.set(f"PARADO — {motivo}; arme novamente para mover")
            registrar_evento("movimento_parado", motivo=motivo)

    def _liberar_atuadores(self) -> None:
        if self.controller is not None:
            try:
                self.controller.stop_traction_pwm()
            except Exception as exc:
                registrar_evento("erro_neutro_full_off", erro=str(exc))
        if self.pca is not None:
            try:
                from Controle_BT_teste import disable_control_channels
                disable_control_channels(self.pca)
            except Exception as exc:
                registrar_evento("erro_full_off", erro=str(exc))
            try:
                self.pca.deinit()
            except Exception:
                pass
        if self.i2c is not None and hasattr(self.i2c, "deinit"):
            try:
                self.i2c.deinit()
            except Exception:
                pass
        if self.lock_fd is not None:
            try:
                os.close(self.lock_fd)
            except OSError:
                pass
        self.controller = self.pca = self.i2c = None
        self.lock_fd = None

    def _mostrar_em_canvas(self, canvas: tk.Canvas, imagem: np.ndarray, atributo: str,
                           legenda: str, distancia_texto: str = "") -> None:
        from PIL import Image, ImageTk
        largura = max(1, canvas.winfo_width())
        altura = max(1, canvas.winfo_height())
        fator = min(largura / LARGURA, altura / ALTURA)
        nw, nh = max(1, int(LARGURA * fator)), max(1, int(ALTURA * fator))
        x, y = (largura - nw) // 2, (altura - nh) // 2
        foto = ImageTk.PhotoImage(Image.fromarray(imagem).resize((nw, nh)))
        setattr(self, atributo, foto)
        canvas.delete("all")
        canvas.create_image(x, y, image=foto, anchor="nw")
        canvas.create_text(
            x + 6, y + 6, text=legenda, fill="#ff4040" if self.simular else "white",
            anchor="nw", font=("Sans", -13, "bold"),
        )

        if distancia_texto:
            texto_id = canvas.create_text(
                x + 6, y + 31, text=distancia_texto, fill="#ffe45c",
                anchor="nw", font=("Sans", -15, "bold"),
            )
            caixa = canvas.bbox(texto_id)
            if caixa:
                fundo = canvas.create_rectangle(
                    caixa[0] - 4, caixa[1] - 2, caixa[2] + 4, caixa[3] + 2,
                    fill="#101820", outline="#ffe45c", width=1,
                )
                canvas.tag_lower(fundo, texto_id)

    def _mostrar(self, imagem: np.ndarray, resultado: ResultadoQuadro | None = None) -> None:
        legenda = "SIMULADO" if self.simular else "RGB D435i"
        self._mostrar_em_canvas(
            self.canvas, imagem, "foto", legenda, texto_distancia_linha(resultado),
        )

    def _mostrar_calibracao(self, resultado: ResultadoQuadro) -> None:
        legenda = "CONTORNO VERDE — SIMULADO" if self.simular else "CONTORNO VERDE — D435i"
        self._mostrar_em_canvas(
            self.canvas_calibracao, resultado.imagem_bordas_rgb,
            "foto_calibracao", legenda, texto_distancia_linha(resultado),
        )
        if resultado.detectou:
            self.calibracao_var.set(
                f"LINHA RECONHECIDA — confiança {resultado.confianca*100:.0f}% | "
                f"{resultado.pontos} amostras. Verde mostra as duas bordas segmentadas. PWM bloqueado nesta aba."
            )
        else:
            self.calibracao_var.set(
                f"LINHA NÃO VALIDADA — {resultado.motivo}. Ajuste mira/iluminação; verde mostra apenas o branco segmentado."
            )

    def atualizar(self) -> None:
        if self.fechando:
            return
        worker = self.worker
        if worker:
            while not worker.mensagens.empty():
                tipo, texto = worker.mensagens.get_nowait()
                self.estado.set(texto)
                if tipo == "erro":
                    self.metricas.set("Falha de camera/processamento.\nNenhum PWM foi enviado.")
                if tipo == "fechado":
                    self.parar_movimento("camera liberada")
                    self.worker = None
                    self.iniciar_btn.configure(state="normal")
                    self.armar_btn.configure(state="disabled")
                    self.parar_btn.configure(state="disabled")
            if worker:
                item = None
                while True:
                    try:
                        item = worker.quadros.get_nowait()
                    except queue.Empty:
                        break
                if item is not None:
                    imagem, intr, instante = item
                    if time.monotonic() - instante <= IDADE_MAXIMA_QUADRO_S:
                        try:
                            pulso_anterior = (
                                self.ultimo_pulso_valido_us
                                if self.movimento_armado and self.ultimo_pulso_valido_us is not None
                                else 1500
                            )
                            r = processar_quadro(
                                imagem, intr, self.controlador.get(),
                                pulso_anterior_us=pulso_anterior,
                                preview_m=self.preview_m,
                            )
                            self.ultimo_resultado = r
                            self.ultimo_quadro_s = instante
                            self._mostrar(r.imagem_rgb, r)
                            self._mostrar_calibracao(r)
                            if r.detectou:
                                if not self.movimento_armado and not self.armando:
                                    self.estado.set("LINHA DETECTADA — segure ARMAR para testar")
                                self.metricas.set(
                                    f"Linha: {r.confianca*100:.0f}% ({r.pontos} linhas)\n"
                                    f"Leitura modelo: {abs(distancia_lateral_linha_m(r))*100:.1f} cm "
                                    f"({'direita' if distancia_lateral_linha_m(r) >= 0 else 'esquerda'})\n"
                                    f"ey: {r.ey_m*100:+.1f} cm\n"
                                    f"ephi: {math.degrees(r.ephi_rad):+.1f}°\n"
                                    f"Curvatura: {r.curvatura:+.3f} 1/m\n"
                                    f"Imagem: linha {r.linha_x_px:.1f}px | alvo {r.alvo_x_px:.1f}px\n"
                                    f"Erro imagem: {r.erro_imagem_px:+.1f}px | CH0 {r.pulso_us} us\n"
                                    f"Atuacao: {'ATIVA' if self.movimento_armado else 'DESARMADA'}\n"
                                    f"Auto {self.calibracao_movimento.situacao(('parada','velocidade'))}: "
                                    f"parada {self.distancia_parada_m if self.distancia_parada_m is not None else 0:.2f} m (estimada)"
                                )
                                self._aplicar_movimento(r, instante)
                            else:
                                self.metricas.set(
                                    f"Linha: 0% ({r.pontos} linhas)\n{r.motivo}\n"
                                    f"Atuacao: {'RECUPERANDO' if self.recuperando else 'DESARMADA'}"
                                )
                                if self.movimento_armado:
                                    self._recuperar_linha("borda nao detectada")
                                elif self.armando:
                                    self.parar_movimento("borda perdida durante armamento")
                                else:
                                    self.estado.set("LINHA PERDIDA — desarmado; sem PWM")
                        except Exception as exc:
                            self.estado.set("ERRO DE PROCESSAMENTO — sem PWM")
                            self.metricas.set(f"{type(exc).__name__}: {exc}")
                            if self.movimento_armado or self.armando:
                                registrar_evento("erro_processamento", erro=f"{type(exc).__name__}: {exc}")
                                self.parar_movimento("erro de processamento")
            if (self.movimento_armado or self.armando) and self.ultimo_quadro_s is not None:
                if time.monotonic() - self.ultimo_quadro_s > IDADE_MAXIMA_QUADRO_S:
                    self.parar_movimento("watchdog de camera: quadro atrasado")
        self.job = self.root.after(INTERVALO_GUI_MS, self.atualizar)

    def fechar(self) -> None:
        if self.fechando:
            return
        self.fechando = True
        try:
            self.root.after_cancel(self.job)
        except Exception:
            pass
        self.parar_movimento("fechamento do programa")
        registrar_evento("aplicacao_fechada")
        if self.worker:
            self.worker.solicitar_parada()
            self._esperar_worker()
        else:
            self.root.destroy()

    def _esperar_worker(self) -> None:
        if self.worker and self.worker.is_alive():
            self.root.after(50, self._esperar_worker)
            return
        self.root.destroy()


def autoteste() -> int:
    intr = {"fx": 600.0, "fy": 600.0, "cx": 320.0, "cy": 240.0}
    x, y, valido = CameraRGB._malha_solo(intr)
    linha = valido & (x >= 0.09) & (x <= 0.42) & (np.abs(y - 0.10) <= 0.025)
    imagem = np.full((ALTURA, LARGURA, 3), 45, dtype=np.uint8)
    imagem[linha] = 245
    resultado = processar_quadro(imagem, intr)
    if not resultado.detectou or resultado.ey_m is None or not math.isfinite(resultado.ey_m):
        print(f"AUTOTESTE_FALHOU detectou={resultado.detectou} ey={resultado.ey_m}")
        return 1
    modelo_alvo = ModeloLinha(
        REFERENCIA_MODELO_LATERAL_M, 0.0, 0.0, 0.15, 0.50, 0.0, 100,
    )
    erro_alvo = erros_seguimento(modelo_alvo, REFERENCIA_MODELO_LATERAL_M, PREVIEW_M)
    if abs(erro_alvo.ey_m) > 1e-12:
        print(f"AUTOTESTE_FALHOU referencia_modelo ey={erro_alvo.ey_m}")
        return 1
    verdes = np.all(resultado.imagem_bordas_rgb == (0, 255, 0), axis=2)
    if not np.any(verdes) or int(np.count_nonzero(verdes)) >= int(np.count_nonzero(linha)):
        print("AUTOTESTE_FALHOU contorno verde ausente ou preenchendo toda a linha")
        return 1
    permitido, pulso, motivo = comando_movimento_seguro(resultado, 0.05)
    if not permitido or pulso != resultado.pulso_us or motivo != "borda valida":
        print(f"AUTOTESTE_FALHOU gate_valido={permitido} pulso={pulso} motivo={motivo}")
        return 1
    if comando_movimento_seguro(resultado, IDADE_MAXIMA_QUADRO_S + 0.01)[0]:
        print("AUTOTESTE_FALHOU watchdog aceitou quadro atrasado")
        return 1
    sem_linha = ResultadoQuadro(
        imagem, imagem.copy(), False, 0.0, 0,
        None, None, None, None, None, None, None, None, "sem linha",
    )
    if comando_movimento_seguro(sem_linha, 0.01)[0]:
        print("AUTOTESTE_FALHOU gate aceitou ausencia de linha")
        return 1
    if pulso_recuperacao(1490, +0.03) != (1430, "DIREITA"):
        print("AUTOTESTE_FALHOU busca direita")
        return 1
    if pulso_recuperacao(1510, -0.03) != (1570, "ESQUERDA"):
        print("AUTOTESTE_FALHOU busca esquerda")
        return 1
    print(
        f"AUTOTESTE_OK ey={resultado.ey_m:+.4f}m pulso={resultado.pulso_us}us "
        "gate_valido=sim watchdog/perda=full_off (hardware nao aberto)"
    )
    return 0


def mostrar_instrucoes(somente_diagnostico: bool = False) -> bool:
    aviso = tk.Tk()
    aviso.withdraw()
    texto = INSTRUCOES
    if somente_diagnostico:
        texto += (
            "\n\nMODO DIAGNOSTICO DESTE ATALHO\n"
            "O botao ARMAR fica desabilitado. PCA9685, direcao e tracao nao sao abertos.\n"
            "Use este modo para conferir ROI, alvo e erro em pixels com o carrinho parado."
        )
    resposta = messagebox.askokcancel("Seguimento da linha — instrucoes", texto, parent=aviso)
    aviso.destroy()
    return bool(resposta)


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--simular", action="store_true", help="linha sintetica; nao acessa USB")
    parser.add_argument("--autoteste", action="store_true", help="valida pipeline sem GUI/hardware")
    parser.add_argument("--somente-diagnostico", action="store_true",
                        help="camera/percepcao somente; bloqueia PCA9685 e motores")
    parser.add_argument("--camera-serial", default=CAMERA_LINHA_SERIAL_PADRAO,
                        help="serial SDK da D435i dedicada ao piso")
    args = parser.parse_args(argv)
    if args.autoteste:
        return autoteste()
    try:
        from PIL import Image, ImageTk  # noqa: F401
    except ImportError as exc:
        print(f"Pillow ausente: {exc}; camera e hardware nao acessados")
        return 1
    if not mostrar_instrucoes(args.somente_diagnostico):
        return 0
    root = tk.Tk()
    app = Aplicacao(root, args.simular, permitir_atuacao=not args.somente_diagnostico,
                    camera_serial=args.camera_serial)
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: root.after(0, app.fechar))
    root.mainloop()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
