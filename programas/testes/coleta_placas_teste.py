#!/usr/bin/env python3
"""Coleta RGB da D435i para montar dataset de placas no Roboflow.

Usa o mesmo perfil da inferencia embarcada: RGB8 640x480 a 30 FPS. Nao executa
Hailo e nao desenha caixas. A aba Controle BT permite atuacao opcional.
"""

from __future__ import annotations

if __name__ == "__main__":
    import sys as _sys_sim
    if any(a in ("-simulacao", "--simulacao", "--simular") for a in _sys_sim.argv[1:]):
        from _simulacao_local import preparar_execucao
        preparar_execucao(__file__)


import argparse
import csv
from datetime import datetime
import hashlib
import json
import math
import os
from pathlib import Path
import queue
import shutil
import sys
import tempfile
import threading
import time
import tkinter as tk
from tkinter import messagebox, ttk

import numpy as np
from PIL import Image, ImageTk

from _display_ui import (
    configurar_janela_touch,
    criar_area_rolavel,
    excluir_widget_do_gesto_saida,
)


LARGURA, ALTURA, FPS = 640, 480, 30
INTERVALOS_S = (0.25, 0.5, 1.0, 2.0)
INTERVALO_PADRAO_S = 0.5
RAIZ_COLETAS = Path(__file__).resolve().parents[1] / "biblioteca" / "coleta_placas_roboflow"
BG = "#111820"

INSTRUCOES = """COLETA DE PLACAS PARA ROBOFLOW — REALSENSE D435i

FINALIDADE
Filmar e extrair imagens das placas usando a propria camera e o mesmo perfil
RGB empregado pelo carrinho: 640x480, 30 FPS, formato RGB8. Isso reduz a
diferenca entre as imagens de treinamento e a imagem vista na inferencia.

O programa NAO executa Hailo, NAO desenha bounding boxes e NAO cria rotulos.
As classes e caixas devem ser anotadas no Roboflow. O redimensionamento do
modelo para 640x640 ocorre depois, no preparo/treino; a captura original fica
em 640x480 para preservar a imagem realmente fornecida pela D435i.

CONEXAO
• D435i em uma porta USB 3 da Raspberry Pi 5.
• Touch Display 2 configurado.
• A camera nao acessa atuadores. ABRIR CONTROLE BT abre UART/PCA9685/Hall.
• Controle BT inicia desarmado; usa os mesmos comandos, limites e watchdog
  do teste Controle BT. Somente o operador deve armar e enviar movimentos.
• A gravacao continua ao trocar de aba. Inicie a gravacao antes de abrir BT.
• PARAR BT fica sempre visivel e desarma/libera o controle sem parar o video.
• Finalizar, pausar ou capturar JPEG manual fecha BT antes da operacao.

USO
1. ABRIR CAMERA confirma o perfil real e mostra a imagem ao vivo.
2. Ajuste a cadencia dos JPEGs. 0,5 s e o padrao e reduz quadros repetidos.
3. COMECAR GRAVACAO cria uma pasta e grava video_original.mp4 sem overlays.
4. PAUSAR/CONTINUAR controla video e extracao de imagens juntos.
5. CAPTURAR JPEG salva imediatamente um quadro adicional.
6. PARAR E GERAR DATASET fecha o MP4, separa os JPEGs e grava manifesto/hashes.

VARIE deliberadamente distancia, angulo, posicao, iluminacao e fundo. Grave
tambem trechos sem placa para negativos. Evite milhares de imagens quase
identicas; revise e selecione antes do upload ao Roboflow.

SAIDA
`programas/biblioteca/coleta_placas_roboflow/coleta_.../` contem:
• video_original.mp4 (H.264/yuv420p, sem caixas);
• dataset/train/images/*.jpg e dataset/valid/images/*.jpg;
• quadros.csv; configuracao_camera.json; manifesto_coleta.json.

A divisao 80/20 usa blocos temporais contiguos, e nao sorteio quadro a quadro,
para reduzir vazamento de imagens quase identicas entre treino e validacao.
Mesmo assim, a validacao final deve incluir outra gravacao/cenario independente.

O manifesto registra somente o observado. Ele nao inventa versao do Roboflow,
classes, anotacoes ou metricas. Fechar o programa finaliza uma coleta ativa.
Segurar fora dos controles por 2 segundos retorna ao painel.
"""


def carregar_realsense():
    local = Path(__file__).resolve().parents[1] / "dependencias" / "realsense-2.59.1-py313" / "python"
    if local.is_dir() and str(local) not in sys.path:
        sys.path.insert(0, str(local))
    import pyrealsense2  # type: ignore
    return pyrealsense2


def sha256_arquivo(caminho: Path) -> str:
    digest = hashlib.sha256()
    with caminho.open("rb") as stream:
        for bloco in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(bloco)
    return digest.hexdigest()


def nova_pasta(raiz: Path = RAIZ_COLETAS) -> Path:
    raiz.mkdir(parents=True, exist_ok=True)
    base = raiz / f"coleta_placas_{datetime.now().astimezone():%Y%m%d_%H%M%S}"
    candidato, indice = base, 1
    while candidato.exists():
        candidato = Path(f"{base}_{indice:02d}")
        indice += 1
    return candidato


def informacoes_camera(rs, profile) -> dict:
    device = profile.get_device()
    resultado = {
        "capturado_em": datetime.now().astimezone().isoformat(timespec="seconds"),
        "perfil_solicitado": {"stream": "color", "format": "rgb8", "width": LARGURA,
                              "height": ALTURA, "fps": FPS},
        "dispositivo": {},
        "perfil_ativo": {},
        "opcoes_sensor_cor": {},
        "observacao": ("Nenhuma opcao foi forçada: sao os valores/defaults ativos usados "
                       "tambem pelo consumidor Placas + Hailo."),
    }
    for nome, info in (
        ("nome", rs.camera_info.name), ("serial", rs.camera_info.serial_number),
        ("firmware", rs.camera_info.firmware_version),
        ("usb", rs.camera_info.usb_type_descriptor),
        ("product_line", rs.camera_info.product_line),
    ):
        try:
            if device.supports(info):
                resultado["dispositivo"][nome] = device.get_info(info)
        except Exception:
            pass
    try:
        video = profile.get_stream(rs.stream.color).as_video_stream_profile()
        intr = video.get_intrinsics()
        resultado["perfil_ativo"] = {
            "stream": "color", "format": str(video.format()), "width": video.width(),
            "height": video.height(), "fps": video.fps(),
            "intrinsics": {"fx": intr.fx, "fy": intr.fy, "ppx": intr.ppx, "ppy": intr.ppy,
                           "model": str(intr.model), "coeffs": list(intr.coeffs)},
        }
    except Exception as exc:
        resultado["perfil_ativo_erro"] = f"{type(exc).__name__}: {exc}"
    opcoes = {
        "auto_exposure": rs.option.enable_auto_exposure,
        "exposure": rs.option.exposure,
        "gain": rs.option.gain,
        "auto_white_balance": rs.option.enable_auto_white_balance,
        "white_balance": rs.option.white_balance,
        "brightness": rs.option.brightness,
        "contrast": rs.option.contrast,
        "gamma": rs.option.gamma,
        "hue": rs.option.hue,
        "saturation": rs.option.saturation,
        "sharpness": rs.option.sharpness,
    }
    try:
        sensor = device.first_color_sensor()
        for nome, opcao in opcoes.items():
            if sensor.supports(opcao):
                faixa = sensor.get_option_range(opcao)
                resultado["opcoes_sensor_cor"][nome] = {
                    "valor": sensor.get_option(opcao), "min": faixa.min, "max": faixa.max,
                    "passo": faixa.step, "padrao": faixa.default,
                }
    except Exception as exc:
        resultado["opcoes_sensor_cor_erro"] = f"{type(exc).__name__}: {exc}"
    return resultado


class EscritorMp4:
    def __init__(self, destino: Path, fps: int = FPS):
        try:
            import av  # type: ignore
        except ImportError as exc:
            raise RuntimeError("PyAV ausente; instale python3-av") from exc
        self.av = av
        self.destino = Path(destino)
        self.destino.parent.mkdir(parents=True, exist_ok=True)
        self.recipiente = av.open(str(self.destino), "w", format="mp4", options={"movflags": "+faststart"})
        try:
            self.stream = self.recipiente.add_stream("libx264", rate=int(fps))
        except Exception as exc:
            self.recipiente.close()
            self.destino.unlink(missing_ok=True)
            raise RuntimeError("Encoder H.264/libx264 indisponivel") from exc
        self.stream.width, self.stream.height = LARGURA, ALTURA
        self.stream.pix_fmt = "yuv420p"
        self.stream.options = {"preset": "veryfast", "crf": "18", "profile": "main"}
        self.fechado = False

    def adicionar(self, rgb: np.ndarray) -> None:
        if self.fechado:
            return
        if rgb.shape != (ALTURA, LARGURA, 3) or rgb.dtype != np.uint8:
            raise ValueError("Quadro deve ser RGB uint8 640x480")
        frame = self.av.VideoFrame.from_ndarray(np.ascontiguousarray(rgb), format="rgb24")
        for pacote in self.stream.encode(frame):
            self.recipiente.mux(pacote)

    def fechar(self) -> None:
        if self.fechado:
            return
        self.fechado = True
        for pacote in self.stream.encode():
            self.recipiente.mux(pacote)
        self.recipiente.close()


class SessaoColeta:
    def __init__(self, pasta: Path, camera: dict, intervalo_s: float,
                 escritor_factory=EscritorMp4):
        self.pasta = Path(pasta)
        self.imagens = self.pasta / "imagens"
        self.imagens.mkdir(parents=True, exist_ok=False)
        self.camera = camera
        self.intervalo_s = float(intervalo_s)
        self.video = self.pasta / "video_original.mp4"
        self.escritor = escritor_factory(self.video)
        self.inicio_iso = datetime.now().astimezone().isoformat(timespec="milliseconds")
        self.inicio_mono = time.monotonic()
        self.ultimo_jpeg_mono: float | None = None
        self.quadros_video = 0
        self.jpeg_automaticos = 0
        self.jpeg_manuais = 0
        self.pausado = False
        self.finalizado = False
        self.linhas: list[dict] = []
        self.lock = threading.RLock()

    def _separar_dataset(self) -> dict:
        """Move JPEGs em ordem temporal para blocos 80/20 de treino/validacao."""
        total = len(self.linhas)
        limite_treino = total
        if total >= 2:
            limite_treino = min(total-1, max(1, int(math.ceil(total*0.80))))
        contagens = {"train": 0, "valid": 0}
        for indice, linha in enumerate(self.linhas):
            split = "train" if indice < limite_treino else "valid"
            origem = self.pasta / linha["arquivo"]
            destino = self.pasta / "dataset" / split / "images" / origem.name
            destino.parent.mkdir(parents=True, exist_ok=True)
            origem.replace(destino)
            linha["split"] = split
            linha["arquivo"] = str(destino.relative_to(self.pasta)).replace("\\", "/")
            contagens[split] += 1
        try:
            self.imagens.rmdir()
        except OSError:
            pass
        return contagens

    def _salvar_jpeg(self, rgb: np.ndarray, mono: float, sensor_ms: float | None, manual: bool) -> Path:
        indice = self.jpeg_automaticos + self.jpeg_manuais + 1
        tipo = "manual" if manual else "auto"
        nome = f"imagem_{indice:06d}_{tipo}_t{mono-self.inicio_mono:010.3f}s.jpg"
        destino = self.imagens / nome
        Image.fromarray(rgb, "RGB").save(destino, "JPEG", quality=95, subsampling=0)
        if manual:
            self.jpeg_manuais += 1
        else:
            self.jpeg_automaticos += 1
            self.ultimo_jpeg_mono = mono
        self.linhas.append({
            "arquivo": f"imagens/{nome}", "tipo": tipo,
            "tempo_sessao_s": round(mono-self.inicio_mono, 6),
            "timestamp_sensor_ms": "" if sensor_ms is None else round(sensor_ms, 6),
            "timestamp_local": datetime.now().astimezone().isoformat(timespec="milliseconds"),
            "quadro_video": self.quadros_video,
        })
        return destino

    def adicionar(self, rgb: np.ndarray, mono: float, sensor_ms: float | None) -> None:
        with self.lock:
            if self.finalizado or self.pausado:
                return
            self.escritor.adicionar(rgb)
            self.quadros_video += 1
            if self.ultimo_jpeg_mono is None or mono-self.ultimo_jpeg_mono >= self.intervalo_s:
                self._salvar_jpeg(rgb, mono, sensor_ms, manual=False)

    def capturar_manual(self, rgb: np.ndarray, sensor_ms: float | None = None) -> Path:
        with self.lock:
            if self.finalizado:
                raise RuntimeError("Sessao ja finalizada")
            return self._salvar_jpeg(rgb, time.monotonic(), sensor_ms, manual=True)

    def alternar_pausa(self) -> bool:
        with self.lock:
            self.pausado = not self.pausado
            return self.pausado

    def finalizar(self) -> Path:
        with self.lock:
            if self.finalizado:
                return self.pasta
            self.finalizado = True
            self.escritor.fechar()
            fim = datetime.now().astimezone().isoformat(timespec="milliseconds")
            splits = self._separar_dataset()
            (self.pasta / "configuracao_camera.json").write_text(
                json.dumps(self.camera, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
            with (self.pasta / "quadros.csv").open("w", newline="", encoding="utf-8") as arquivo:
                campos = ("arquivo", "split", "tipo", "tempo_sessao_s", "timestamp_sensor_ms",
                          "timestamp_local", "quadro_video")
                writer = csv.DictWriter(arquivo, fieldnames=campos)
                writer.writeheader(); writer.writerows(self.linhas)
            arquivos = [self.video, self.pasta/"configuracao_camera.json", self.pasta/"quadros.csv"]
            arquivos.extend(sorted((self.pasta/"dataset").glob("* /images/*.jpg".replace(" ", ""))))
            manifesto = {
                "schema": 1, "finalidade": "coleta_de_placas_para_anotacao_e_treino_no_roboflow",
                "inicio": self.inicio_iso, "fim": fim,
                "perfil_dataset": {"width": LARGURA, "height": ALTURA, "fps_camera": FPS,
                                    "format": "RGB8", "jpeg_quality": 95,
                                    "intervalo_jpeg_s": self.intervalo_s},
                "conteudo": {"quadros_video": self.quadros_video,
                              "jpeg_automaticos": self.jpeg_automaticos,
                              "jpeg_manuais": self.jpeg_manuais,
                              "divisao": {"estrategia": "blocos_temporais_contiguos_80_20",
                                          "train": splits["train"], "valid": splits["valid"]},
                              "bounding_boxes": False, "rotulos": False,
                              "roboflow_version": "PENDENTE"},
                "arquivos": {str(item.relative_to(self.pasta)): {
                    "bytes": item.stat().st_size, "sha256": sha256_arquivo(item)
                } for item in arquivos if item.is_file()},
                "nota": "Revisar, deduplicar e anotar os JPEGs no Roboflow antes do treino.",
            }
            (self.pasta / "manifesto_coleta.json").write_text(
                json.dumps(manifesto, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
            return self.pasta


class CameraWorker(threading.Thread):
    def __init__(self, simular: bool, sessao_fn):
        super().__init__(daemon=True)
        self.simular = simular
        self.sessao_fn = sessao_fn
        self.parar_evento = threading.Event()
        self.quadros: queue.Queue[tuple[np.ndarray, float, float | None]] = queue.Queue(maxsize=1)
        self.eventos: queue.Queue[tuple[str, object]] = queue.Queue()
        self.pipeline = None

    def publicar(self, item) -> None:
        try: self.quadros.get_nowait()
        except queue.Empty: pass
        try: self.quadros.put_nowait(item)
        except queue.Full: pass

    def _quadro(self, rgb: np.ndarray, sensor_ms: float | None = None) -> None:
        mono = time.monotonic()
        sessao = self.sessao_fn()
        if sessao is not None:
            sessao.adicionar(rgb, mono, sensor_ms)
        self.publicar((rgb, mono, sensor_ms))

    def _simular(self) -> None:
        self.eventos.put(("perfil", {
            "capturado_em": datetime.now().astimezone().isoformat(timespec="seconds"),
            "perfil_solicitado": {"stream":"color","format":"rgb8","width":640,"height":480,"fps":30},
            "perfil_ativo": {"stream":"color","format":"rgb8","width":640,"height":480,"fps":30},
            "dispositivo": {"nome":"D435i SIMULADA"}, "simulacao": True,
        }))
        inicio = time.monotonic()
        while not self.parar_evento.wait(1/FPS):
            t = time.monotonic()-inicio
            imagem = np.zeros((ALTURA, LARGURA, 3), dtype=np.uint8)
            imagem[:] = (28, 37, 45)
            x = int(250+100*math.sin(t))
            imagem[100:360, x:x+140] = (230, 230, 225)
            imagem[185:275, x+25:x+115] = (190, 25, 25)
            self._quadro(imagem)

    def _real(self) -> None:
        rs = carregar_realsense()
        pipeline, config = rs.pipeline(), rs.config()
        config.enable_stream(rs.stream.color, LARGURA, ALTURA, rs.format.rgb8, FPS)
        profile = pipeline.start(config)
        self.pipeline = pipeline
        self.eventos.put(("perfil", informacoes_camera(rs, profile)))
        while not self.parar_evento.is_set():
            frames = pipeline.poll_for_frames()
            frame = frames.get_color_frame() if frames else None
            if frame is None:
                self.parar_evento.wait(0.004); continue
            rgb = np.asanyarray(frame.get_data()).copy()
            self._quadro(rgb, float(frame.get_timestamp()))

    def run(self) -> None:
        try:
            self.eventos.put(("estado", "SIMULACAO ATIVA" if self.simular else "ABRINDO D435i..."))
            self._simular() if self.simular else self._real()
        except Exception as exc:
            self.eventos.put(("erro", f"{type(exc).__name__}: {exc}"))
        finally:
            if self.pipeline is not None:
                try: self.pipeline.stop()
                except Exception as exc: self.eventos.put(("erro", f"Falha ao liberar D435i: {exc}"))
            self.pipeline = None
            self.eventos.put(("fechado", "CAMERA LIBERADA"))

    def parar(self) -> None:
        self.parar_evento.set()


class Aplicacao:
    def __init__(self, root: tk.Tk, simular: bool):
        self.root, self.simular = root, simular
        self.worker: CameraWorker | None = None
        self.sessao: SessaoColeta | None = None
        self.camera_info: dict | None = None
        self.ultimo_rgb: np.ndarray | None = None
        self.ultimo_sensor_ms: float | None = None
        self.foto = None
        self.intervalo_indice = INTERVALOS_S.index(INTERVALO_PADRAO_S)
        self.fechando = False
        configurar_janela_touch(root)
        root.title("Coleta de placas — Roboflow")
        root.configure(bg=BG)
        self.fechar_bt = None
        barra = tk.Frame(root, bg=BG)
        barra.pack(fill="x")
        self._botao(barra, "PARAR BT / DESARMAR", self.parar_bt, "#b52828").pack(side="right")
        tk.Label(barra, textvariable=self._estado_bt_var(root), bg=BG, fg="white").pack(side="left")
        self.abas = ttk.Notebook(root)
        self.abas.pack(fill="both", expand=True)
        coleta = tk.Frame(self.abas, bg=BG)
        self.bt_host = tk.Frame(self.abas, bg=BG)
        self.abas.add(coleta, text="Coleta / câmera")
        self.abas.add(self.bt_host, text="Controle BT")
        self.bt_inicio = tk.Frame(self.bt_host, bg=BG)
        self.bt_inicio.pack(fill="x")
        self.bt_abrir = self._botao(self.bt_inicio, "ABRIR CONTROLE BT", self.abrir_bt, "#1877a8")
        self.bt_abrir.pack(pady=12)
        tk.Label(self.bt_inicio, text="Inicie a gravação na outra aba. Depois abra o controle e arme pelo BT.\n"
                 "A gravação continua enquanto você envia comandos pelo celular.", bg=BG, fg="white").pack()
        root = coleta
        root.grid_rowconfigure(1, weight=1); root.grid_columnconfigure(0, weight=1)

        cab = tk.Frame(root, bg=BG); cab.grid(row=0, column=0, sticky="ew", padx=10, pady=(6,2))
        tk.Label(cab, text="COLETA DE PLACAS • ROBOFLOW", font=("Sans",-26,"bold"),
                 bg=BG, fg="#e9f5ff").pack(side="left")
        self.estado = tk.StringVar(value="CAMERA FECHADA")
        tk.Label(cab, textvariable=self.estado, font=("Sans",-17,"bold"), bg=BG,
                 fg="#54d6ff").pack(side="right")

        corpo = tk.Frame(root, bg=BG); corpo.grid(row=1,column=0,sticky="nsew",padx=10)
        corpo.grid_rowconfigure(0,weight=1); corpo.grid_columnconfigure(0,weight=1)
        self.preview = tk.Label(corpo, bg="black", fg="white", text="ABRA A CAMERA",
                                font=("Sans",-28,"bold"))
        self.preview.grid(row=0,column=0,sticky="nsew",padx=(0,8))
        lateral = tk.Frame(corpo,bg="#1b2731",width=220); lateral.grid(row=0,column=1,sticky="ns")
        lateral.grid_propagate(False)
        tk.Label(lateral,text="RGB8",font=("Sans",-20,"bold"),bg="#1b2731",fg="#74e1ff").pack(pady=(14,0))
        tk.Label(lateral,text="640 × 480\n30 FPS",font=("Sans",-28,"bold"),bg="#1b2731",fg="white").pack()
        tk.Label(lateral,text="JPEG A CADA",font=("Sans",-16,"bold"),bg="#1b2731",fg="#b9c8d4").pack(pady=(14,2))
        ajuste=tk.Frame(lateral,bg="#1b2731"); ajuste.pack(fill="x",padx=8)
        self.menos=self._botao(ajuste,"−",lambda:self.ajustar_intervalo(-1),"#3d5568")
        self.menos.pack(side="left",fill="x",expand=True,ipady=5)
        self.intervalo_texto=tk.StringVar(); self._atualizar_intervalo()
        tk.Label(ajuste,textvariable=self.intervalo_texto,font=("Sans",-20,"bold"),bg="#1b2731",fg="#ffd166",width=6).pack(side="left")
        self.mais=self._botao(ajuste,"+",lambda:self.ajustar_intervalo(1),"#3d5568")
        self.mais.pack(side="left",fill="x",expand=True,ipady=5)
        self.contagem=tk.StringVar(value="0 imagens\n0 quadros")
        tk.Label(lateral,textvariable=self.contagem,font=("Sans",-18,"bold"),justify="center",
                 bg="#1b2731",fg="#80e69e").pack(pady=14)

        botoes=tk.Frame(root,bg=BG); botoes.grid(row=2,column=0,sticky="ew",padx=8,pady=(5,8))
        botoes.grid_columnconfigure(tuple(range(5)),weight=1,uniform="acoes")
        self.abrir=self._botao(botoes,"ABRIR\nCAMERA",self.abrir_camera,"#1877a8")
        self.gravar=self._botao(botoes,"COMEÇAR\nGRAVAÇÃO",self.iniciar_coleta,"#168c47","disabled")
        self.pausar=self._botao(botoes,"PAUSAR",self.alternar_pausa,"#9a6419","disabled")
        self.capturar=self._botao(botoes,"CAPTURAR\nJPEG",self.capturar_jpeg,"#6b4aa0","disabled")
        self.finalizar=self._botao(botoes,"PARAR E GERAR\nDATASET",self.finalizar_coleta,"#b52828","disabled")
        for col, botao in enumerate((self.abrir,self.gravar,self.pausar,self.capturar,self.finalizar)):
            botao.grid(row=0,column=col,sticky="nsew",padx=3,ipady=7)
        self.root.protocol("WM_DELETE_WINDOW",self.fechar)
        self.root.bind("<Escape>",lambda _e:self.fechar())
        root.after(30,self._poll)

    def _estado_bt_var(self, root):
        self.estado_bt = tk.StringVar(root, value="BT FECHADO • gravação independente")
        return self.estado_bt

    def abrir_bt(self):
        if self.fechar_bt is not None:
            return
        if self.simular:
            messagebox.showinfo("Simulação", "Controle real bloqueado no modo simulado.")
            return
        from Controle_BT_teste import run_gui, DEFAULT_PORT, DEFAULT_BAUD, DEFAULT_IDLE_FRAME_MS
        self.fechar_bt = run_gui(DEFAULT_PORT, DEFAULT_BAUD, DEFAULT_IDLE_FRAME_MS, host=self.bt_host)
        if not callable(self.fechar_bt):
            self.fechar_bt = None
            return
        self.bt_abrir.config(state="disabled")
        self.bt_inicio.pack_forget()
        self.estado_bt.set("BT ABERTO • armamento e watchdog na aba Controle BT")

    def parar_bt(self):
        fechar, self.fechar_bt = self.fechar_bt, None
        if fechar is not None:
            fechar()
        self.bt_abrir.config(state="normal")
        self.bt_inicio.pack(fill="x")
        self.estado_bt.set("BT FECHADO / DESARMADO")

    def _botao(self,pai,texto,comando,cor,estado="normal"):
        botao=tk.Button(pai,text=texto,command=comando,font=("Sans",-18,"bold"),bg=cor,fg="white",state=estado)
        excluir_widget_do_gesto_saida(botao); return botao

    def _atualizar_intervalo(self): self.intervalo_texto.set(f"{INTERVALOS_S[self.intervalo_indice]:g} s")

    def ajustar_intervalo(self,direcao):
        if self.sessao is not None: return
        self.intervalo_indice=max(0,min(len(INTERVALOS_S)-1,self.intervalo_indice+direcao)); self._atualizar_intervalo()

    def sessao_atual(self): return self.sessao

    def abrir_camera(self):
        if self.worker and self.worker.is_alive(): return
        self.camera_info=None
        self.worker=CameraWorker(self.simular,self.sessao_atual); self.worker.start()
        self.abrir.config(state="disabled"); self.estado.set("ABRINDO CAMERA...")

    def iniciar_coleta(self):
        if not self.camera_info or not(self.worker and self.worker.is_alive()) or self.sessao is not None: return
        self.parar_bt()
        try:
            self.sessao=SessaoColeta(nova_pasta(),self.camera_info,INTERVALOS_S[self.intervalo_indice])
        except Exception as exc:
            messagebox.showerror("Falha ao iniciar coleta",str(exc)); return
        self.estado.set("GRAVANDO VIDEO + JPEGs")
        self.gravar.config(state="disabled"); self.pausar.config(state="normal",text="PAUSAR")
        self.capturar.config(state="normal"); self.finalizar.config(state="normal")
        self.menos.config(state="disabled"); self.mais.config(state="disabled")

    def alternar_pausa(self):
        if self.sessao is None:return
        self.parar_bt()
        pausado=self.sessao.alternar_pausa()
        self.pausar.config(text="CONTINUAR" if pausado else "PAUSAR")
        self.estado.set("COLETA PAUSADA" if pausado else "GRAVANDO VIDEO + JPEGs")

    def capturar_jpeg(self):
        if self.sessao is None or self.ultimo_rgb is None:return
        self.parar_bt()
        try:
            destino=self.sessao.capturar_manual(self.ultimo_rgb.copy(),self.ultimo_sensor_ms)
            self.estado.set(f"JPEG SALVO: {destino.name}")
        except Exception as exc: messagebox.showerror("Falha ao salvar JPEG",str(exc))

    def finalizar_coleta(self): self._finalizar(silencioso=False)

    def _finalizar(self,silencioso=True):
        self.parar_bt()
        sessao,self.sessao=self.sessao,None
        if sessao is None:return None
        try: pasta=sessao.finalizar()
        except Exception as exc:
            if not silencioso: messagebox.showerror("Falha ao finalizar",str(exc))
            self.estado.set(f"FALHA AO FINALIZAR: {exc}"); return None
        self.estado.set(f"SALVO: {pasta.name}")
        self.gravar.config(state="normal" if self.camera_info else "disabled")
        self.pausar.config(state="disabled",text="PAUSAR"); self.capturar.config(state="disabled")
        self.finalizar.config(state="disabled"); self.menos.config(state="normal"); self.mais.config(state="normal")
        if not silencioso: messagebox.showinfo("Coleta finalizada",f"Pasta criada:\n{pasta}")
        return pasta

    def _mostrar(self,rgb):
        altura=max(100,self.preview.winfo_height()); largura=max(100,self.preview.winfo_width())
        imagem=Image.fromarray(rgb,"RGB"); imagem.thumbnail((largura,altura),Image.Resampling.LANCZOS)
        self.foto=ImageTk.PhotoImage(imagem); self.preview.config(image=self.foto,text="")

    def _poll(self):
        if self.fechando:return
        worker=self.worker
        if worker:
            while True:
                try: tipo,valor=worker.eventos.get_nowait()
                except queue.Empty: break
                if tipo=="perfil":
                    self.camera_info=valor; self.estado.set("CAMERA PRONTA • RGB8 640×480@30")
                    self.gravar.config(state="normal")
                elif tipo=="estado": self.estado.set(str(valor))
                elif tipo=="erro":
                    self.parar_bt()
                    messagebox.showerror("Camera",str(valor)); self.estado.set(f"FALHA: {valor}")
                elif tipo=="fechado":
                    self._finalizar(silencioso=True); self.worker=None; self.camera_info=None
                    self.abrir.config(state="normal"); self.gravar.config(state="disabled")
                    self.estado.set(str(valor))
            ultimo=None
            while True:
                try: ultimo=worker.quadros.get_nowait()
                except queue.Empty: break
            if ultimo:
                self.ultimo_rgb,self._mono,self.ultimo_sensor_ms=ultimo
                if self.abas.index(self.abas.select()) == 0:
                    self._mostrar(self.ultimo_rgb)
        if self.sessao:
            self.contagem.set(f"{self.sessao.jpeg_automaticos+self.sessao.jpeg_manuais} imagens\n{self.sessao.quadros_video} quadros")
        self.root.after(30,self._poll)

    def fechar(self):
        if self.fechando:return
        self.fechando=True; self._finalizar(silencioso=True)
        if self.worker:
            self.worker.parar(); self.worker.join(timeout=3)
        self.root.destroy()


def mostrar_instrucoes() -> bool:
    if sys.platform.startswith("linux") and not(os.getenv("DISPLAY") or os.getenv("WAYLAND_DISPLAY")):
        print(INSTRUCOES+"\nSEM SESSAO GRAFICA: camera nao aberta."); return False
    try: win=tk.Tk()
    except tk.TclError as exc:
        print(INSTRUCOES+f"\nJanela indisponivel: {exc}"); return False
    configurar_janela_touch(win); win.title("Coleta de placas — instrucoes")
    resultado=[False]
    def terminar(aceitar=False): resultado[0]=aceitar; win.destroy()
    rodape=tk.Frame(win); rodape.pack(side="bottom",fill="x",padx=10,pady=8)
    cancelar=tk.Button(rodape,text="CANCELAR",font=("Sans",-22,"bold"),command=terminar)
    cancelar.pack(side="left",ipady=7); excluir_widget_do_gesto_saida(cancelar)
    iniciar=tk.Button(rodape,text="ENTENDI — ABRIR COLETOR",font=("Sans",-22,"bold"),
                      command=lambda:terminar(True))
    iniciar.pack(side="right",ipady=7); excluir_widget_do_gesto_saida(iniciar)
    area=criar_area_rolavel(win)
    tk.Label(area,text=INSTRUCOES,font=("Sans",-18),justify="left",wraplength=780).pack(padx=12,pady=10)
    win.protocol("WM_DELETE_WINDOW",terminar); win.mainloop(); return resultado[0]


def autoteste() -> int:
    assert INTERVALO_PADRAO_S in INTERVALOS_S
    assert (LARGURA,ALTURA,FPS)==(640,480,30)
    quadro=np.zeros((ALTURA,LARGURA,3),dtype=np.uint8)
    class EscritorSimulado:
        def __init__(self,destino): self.destino=Path(destino); self.quadros=0
        def adicionar(self,_rgb): self.quadros+=1
        def fechar(self): self.destino.write_bytes(b"MP4_SIMULADO_TESTE")
    with tempfile.TemporaryDirectory(prefix="coleta_placas_") as tmp:
        pasta=Path(tmp)/"coleta"
        sessao=SessaoColeta(
            pasta,{"perfil_ativo":{"width":640,"height":480,"fps":30}},0.25,
            escritor_factory=EscritorSimulado)
        inicio=time.monotonic()
        for i in range(5): sessao.adicionar(quadro,inicio+i/30,None)
        sessao.capturar_manual(quadro)
        sessao.finalizar()
        manifesto=json.loads((pasta/"manifesto_coleta.json").read_text(encoding="utf-8"))
        assert manifesto["conteudo"]["bounding_boxes"] is False
        assert manifesto["conteudo"]["jpeg_manuais"]==1
        assert (pasta/"video_original.mp4").stat().st_size>0
        assert len(list((pasta/"dataset"/"train"/"images").glob("*.jpg")))==1
        assert len(list((pasta/"dataset"/"valid"/"images").glob("*.jpg")))==1
    print("AUTOTESTE_OK RGB8=640x480@30 video=H264 JPEG=SEM_OVERLAY atuadores=NAO_ACESSADOS")
    return 0


def testar_camera() -> int:
    """Abre exatamente o perfil de producao, le um quadro e libera a D435i."""
    rs=carregar_realsense(); pipeline=rs.pipeline(); config=rs.config()
    config.enable_stream(rs.stream.color,LARGURA,ALTURA,rs.format.rgb8,FPS)
    try:
        profile=pipeline.start(config)
        frames=pipeline.wait_for_frames(5000); frame=frames.get_color_frame()
        if not frame: raise RuntimeError("D435i nao entregou quadro RGB")
        imagem=np.asanyarray(frame.get_data())
        if imagem.shape!=(ALTURA,LARGURA,3) or imagem.dtype!=np.uint8:
            raise RuntimeError(f"Quadro inesperado: shape={imagem.shape} dtype={imagem.dtype}")
        info=informacoes_camera(rs,profile)
        print(json.dumps({"resultado":"CAMERA_OK","shape":list(imagem.shape),
                          "timestamp_sensor_ms":frame.get_timestamp(),"camera":info},
                         ensure_ascii=False,sort_keys=True))
        return 0
    finally:
        try:pipeline.stop()
        except Exception:pass


def main(argv=None) -> int:
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--simular",action="store_true",help="GUI sem abrir USB")
    parser.add_argument("--self-test",action="store_true",help="testa pacote temporario sem camera")
    parser.add_argument("--testar-camera",action="store_true",help="le um quadro RGB real sem abrir GUI")
    parser.add_argument("--sem-instrucoes",action="store_true",help=argparse.SUPPRESS)
    args=parser.parse_args(argv)
    if args.self_test:return autoteste()
    if args.testar_camera:return testar_camera()
    if not args.sem_instrucoes and not mostrar_instrucoes():return 0
    root=tk.Tk(); Aplicacao(root,args.simular); root.mainloop(); return 0


if __name__=="__main__": raise SystemExit(main())
