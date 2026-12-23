#!/usr/bin/env python3
"""Deteccao visual de placas/semaforos com D435i e YOLO (.hef) no Hailo."""

from __future__ import annotations

if __name__ == "__main__":
    import sys as _sys_sim
    if any(a in ("-simulacao", "--simulacao", "--simular") for a in _sys_sim.argv[1:]):
        from _simulacao_local import preparar_execucao
        preparar_execucao(__file__)


import argparse
from datetime import datetime
import hashlib
import json
import math
from pathlib import Path
import queue
import shutil
import sys
import tempfile
import threading
import time
import tkinter as tk
from tkinter import filedialog, messagebox, ttk

import numpy as np
from PIL import Image, ImageTk

from _display_ui import configurar_janela_touch, excluir_widget_do_gesto_saida
from _hailo_detector import (
    CLASSES, Deteccao, DetectorHailo, ModeloHailo, desenhar_deteccoes,
    detectar_arquitetura_hardware, descobrir_modelos_compativeis,
    interpretar_nms, preparar_letterbox, validar_modelo_para_hardware, nomes_modelo,
)


LARGURA, ALTURA, FPS = 640, 480, 30
CONFIANCA_PADRAO = 0.25
INTERVALO_GUI_MS = 40
EXTENSOES_VIDEO = (".mp4", ".mkv", ".avi", ".mov", ".webm", ".m4v")
BIBLIOTECA_VIDEOS = Path(__file__).resolve().parents[1] / "biblioteca" / "robocar_race"
RAIZ_MODELOS = Path(__file__).resolve().parents[1] / "modelos"
FPS_GRAVACAO = 25

INSTRUCOES = """DETECCAO DE PLACAS — D435i + HAILO

Este teste oferece duas abas: CAMERA AO VIVO, usando o RGB da Intel RealSense
D435i, e VIDEO GRAVADO, para escolher MP4/MKV/AVI/MOV/WebM. As duas executam
o mesmo YOLO (.hef) no Hailo e mostram caixas, classes e confiancas no display.

Conexoes esperadas:
• D435i em USB 3 da Raspberry Pi 5.
• Acelerador Hailo no PCIe/M.2 ou AI HAT+ reconhecido pelo HailoRT.
• Touch Display 2 ja configurado. Nenhum motor/PCA9685 e acessado.

Antes de oferecer modelos, o programa identifica fisicamente o AI HAT e confere
target_architecture.txt, metadata.yaml e a arquitetura gravada dentro do HEF.
Somente HEFs exatamente compativeis aparecem. A verificacao e repetida ao
pressionar INICIAR; troca de placa ou arquivo divergente e bloqueada. O programa
NAO troca silenciosamente para CPU.

Na aba VIDEO, escolha um item da BIBLIOTECA ROBOCAR RACE e depois INICIAR.
OUTRO ARQUIVO permite abrir video externo, inclusive de pendrive, sem copia-lo.
PARAR libera o arquivo/Hailo. GRAVAR cria um MP4 com a imagem ja anotada por
caixas/classes/confianca. PAUSAR interrompe somente a escrita do MP4; a deteccao
continua. CONTINUAR retoma o mesmo arquivo. FINALIZAR fecha o MP4 e o adiciona
imediatamente a biblioteca para assistir depois. Se a fonte for encerrada com
gravacao ativa, o arquivo e finalizado automaticamente.

Cada gravacao nova gera uma pasta propria com video_original.mp4 sem caixas,
video_anotado.mp4, manifesto com hashes e os artefatos de treino realmente
disponiveis. Os dois videos usam MP4/H.264/yuv420p, compativel com WhatsApp.
Artefatos ausentes (best.pt, metricas ou versao Roboflow) ficam marcados como
PENDENTES; o programa nunca inventa esses dados.

Confianca +/- filtra apenas as caixas mostradas (o NMS do HEF ja usa limiar
interno 25%). Segurar a tela por 2 segundos encerra e retorna ao painel, exceto
sobre os botoes.
"""


def listar_videos_biblioteca() -> list[Path]:
    """Retorna somente videos suportados, em ordem estavel para a interface."""
    if not BIBLIOTECA_VIDEOS.is_dir():
        return []
    return sorted(
        (item for item in BIBLIOTECA_VIDEOS.iterdir()
         if item.is_file() and item.suffix.lower() in EXTENSOES_VIDEO
         and not item.name.startswith("gravacao_placas_hailo_")),
        key=lambda item: item.name.casefold(),
    )


def listar_gravacoes() -> list[Path]:
    if not BIBLIOTECA_VIDEOS.is_dir():
        return []
    pacotes = [
        item for item in (BIBLIOTECA_VIDEOS / "gravacoes").glob("gravacao_placas_hailo_*/video_anotado.mp4")
        if item.is_file()
    ] if (BIBLIOTECA_VIDEOS / "gravacoes").is_dir() else []
    nomes_empacotados = {item.parent.name for item in pacotes}
    legadas = [
        item for item in BIBLIOTECA_VIDEOS.glob("gravacao_placas_hailo_*.mp4")
        if item.is_file() and item.stem not in nomes_empacotados
    ]
    return sorted(
        legadas + pacotes,
        key=lambda item: item.stat().st_mtime,
        reverse=True,
    )


def rotulo_gravacao(caminho: Path) -> str:
    if caminho.name == "video_anotado.mp4":
        return caminho.parent.name
    return caminho.name


def carregar_realsense():
    local = Path(__file__).resolve().parents[1] / "dependencias" / "realsense-2.59.1-py313" / "python"
    if local.is_dir() and str(local) not in sys.path:
        sys.path.insert(0, str(local))
    import pyrealsense2  # type: ignore
    return pyrealsense2


class EscritorMp4Whatsapp:
    """Escreve MP4 H.264/yuv420p, perfil amplamente aceito pelo WhatsApp."""

    def __init__(self, destino: Path, fps: int = FPS_GRAVACAO):
        self.destino = Path(destino)
        self.fps = int(fps)
        self.recipiente = None
        self.stream = None
        self.pausado = False
        self.quadros = 0
        self.finalizado = False

    def adicionar(self, imagem_rgb: np.ndarray) -> bool:
        if self.finalizado or self.pausado:
            return False
        try:
            import av  # type: ignore
        except ImportError as exc:
            raise RuntimeError("PyAV ausente; instale o pacote python3-av") from exc
        altura, largura = imagem_rgb.shape[:2]
        if self.recipiente is None:
            self.destino.parent.mkdir(parents=True, exist_ok=True)
            self.recipiente = av.open(
                str(self.destino), mode="w", format="mp4", options={"movflags": "+faststart"},
            )
            try:
                self.stream = self.recipiente.add_stream("libx264", rate=self.fps)
            except Exception as exc:
                self.recipiente.close()
                self.recipiente = None
                raise RuntimeError(
                    "Encoder H.264/libx264 indisponivel; a gravacao nao foi criada para "
                    "evitar um video incompativel com WhatsApp"
                ) from exc
            self.stream.width = int(largura)
            self.stream.height = int(altura)
            self.stream.pix_fmt = "yuv420p"
            self.stream.options = {"preset": "veryfast", "crf": "20", "profile": "main"}
        if largura != self.stream.width or altura != self.stream.height:
            imagem_rgb = np.asarray(
                Image.fromarray(imagem_rgb).resize(
                    (self.stream.width, self.stream.height), Image.Resampling.BILINEAR,
                )
            )
        quadro = av.VideoFrame.from_ndarray(np.ascontiguousarray(imagem_rgb), format="rgb24")
        for pacote in self.stream.encode(quadro):
            self.recipiente.mux(pacote)
        self.quadros += 1
        return True

    def alternar_pausa(self) -> bool:
        if self.finalizado:
            return self.pausado
        self.pausado = not self.pausado
        return self.pausado

    def finalizar(self) -> Path | None:
        if self.finalizado:
            return self.destino if self.quadros else None
        self.finalizado = True
        if self.recipiente is not None:
            for pacote in self.stream.encode():
                self.recipiente.mux(pacote)
            self.recipiente.close()
            self.recipiente = None
            self.stream = None
        if self.quadros == 0:
            try:
                self.destino.unlink(missing_ok=True)
            except OSError:
                pass
            return None
        return self.destino


def sha256_arquivo(caminho: Path) -> str:
    digest = hashlib.sha256()
    with caminho.open("rb") as stream:
        for bloco in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(bloco)
    return digest.hexdigest()


class PacoteGravacao:
    """Grava video bruto/anotado e preserva a proveniencia disponivel do modelo."""

    NOMES_ARTEFATOS = (
        "best.pt", "results.csv", "results.png", "args.yaml", "data.yaml",
        "confusion_matrix.png", "confusion_matrix_normalized.png",
        "PR_curve.png", "P_curve.png", "R_curve.png", "F1_curve.png",
        "roboflow_version.txt", "dataset_version.txt",
    )

    def __init__(self, pasta: Path, modelo: ModeloHailo, fonte: str,
                 caminho_fonte: Path | None, confianca: float, fps: int = FPS_GRAVACAO):
        self.pasta = Path(pasta)
        self.pasta.mkdir(parents=True, exist_ok=False)
        self.video_original = self.pasta / "video_original.mp4"
        self.video_anotado = self.pasta / "video_anotado.mp4"
        self.original = EscritorMp4Whatsapp(self.video_original, fps)
        self.anotado = EscritorMp4Whatsapp(self.video_anotado, fps)
        self.pausado = False
        self.finalizado = False
        self.quadros = 0
        self.modelo = modelo
        self.inicio = datetime.now().astimezone().isoformat()
        self.fonte = fonte
        self.caminho_fonte = str(caminho_fonte) if caminho_fonte else None
        self.confianca = float(confianca)

    def adicionar(self, original_rgb: np.ndarray, anotado_rgb: np.ndarray) -> bool:
        if self.finalizado or self.pausado:
            return False
        self.original.adicionar(original_rgb)
        self.anotado.adicionar(anotado_rgb)
        self.quadros += 1
        return True

    def alternar_pausa(self) -> bool:
        if self.finalizado:
            return self.pausado
        self.pausado = not self.pausado
        self.original.pausado = self.pausado
        self.anotado.pausado = self.pausado
        return self.pausado

    def _copiar_artefatos(self) -> tuple[list[str], list[str]]:
        destino = self.pasta / "artefatos_treino"
        destino.mkdir(exist_ok=True)
        origens = [self.modelo.caminho.parent, self.modelo.caminho.parent / "treino"]
        copiados: list[str] = []
        for nome in self.NOMES_ARTEFATOS:
            origem = next((raiz / nome for raiz in origens if (raiz / nome).is_file()), None)
            if origem is not None:
                shutil.copy2(origem, destino / nome)
                copiados.append(nome)
        obrigatorios = {
            "best.pt", "results.csv", "confusion_matrix.png", "roboflow_version.txt",
        }
        ausentes = sorted(obrigatorios.difference(copiados))
        if ausentes:
            (destino / "PENDENCIAS.txt").write_text(
                "ARTEFATOS NAO LOCALIZADOS — nao foram inventados\n\n"
                + "\n".join(f"- {nome}" for nome in ausentes)
                + "\n\nO HEF registra o SHA-256 esperado do best.pt no relatorio de conversao, "
                  "mas isso nao substitui o arquivo nem as metricas do treino.\n",
                encoding="utf-8",
            )
        return copiados, ausentes

    def finalizar(self) -> Path | None:
        if self.finalizado:
            return self.video_anotado if self.quadros else None
        self.finalizado = True
        self.original.finalizar()
        self.anotado.finalizar()
        if not self.quadros:
            shutil.rmtree(self.pasta, ignore_errors=True)
            return None
        copiados, ausentes = self._copiar_artefatos()
        arquivos = {}
        for arquivo in sorted(item for item in self.pasta.rglob("*") if item.is_file()):
            relativo = arquivo.relative_to(self.pasta).as_posix()
            arquivos[relativo] = {"bytes": arquivo.stat().st_size, "sha256": sha256_arquivo(arquivo)}
        manifesto = {
            "schema": 1,
            "inicio": self.inicio,
            "fim": datetime.now().astimezone().isoformat(),
            "fonte": self.fonte,
            "caminho_fonte": self.caminho_fonte,
            "quadros_gravados": self.quadros,
            "fps_nominal": self.original.fps,
            "formato_whatsapp": "MP4/H.264 AVC/yuv420p/sem audio",
            "confianca_exibicao": self.confianca,
            "modelo": {
                "nome": self.modelo.nome,
                "arquitetura": self.modelo.arquitetura,
                "hef": self.modelo.caminho.name,
                "hef_sha256": sha256_arquivo(self.modelo.caminho),
            },
            "artefatos_treino_copiados": copiados,
            "artefatos_treino_ausentes": ausentes,
            "arquivos": arquivos,
        }
        (self.pasta / "manifesto_gravacao.json").write_text(
            json.dumps(manifesto, ensure_ascii=False, indent=2) + "\n", encoding="utf-8",
        )
        return self.video_anotado


class Worker(threading.Thread):
    def __init__(self, simular: bool, confianca_fn, modelo: ModeloHailo | None,
                 arquitetura_hardware: str | None, fonte: str = "camera",
                 caminho_video: Path | None = None):
        super().__init__(daemon=True)
        self.simular = simular
        self.confianca_fn = confianca_fn
        self.modelo = modelo
        self.arquitetura_hardware = arquitetura_hardware
        self.fonte = fonte
        self.caminho_video = Path(caminho_video) if caminho_video else None
        self.parar_evento = threading.Event()
        self.quadros: queue.Queue[
            tuple[np.ndarray, np.ndarray, list[Deteccao], float, float, float | None, float | None]
        ] = queue.Queue(maxsize=1)
        self.mensagens: queue.Queue[tuple[str, str]] = queue.Queue()
        self.pipeline_camera = None
        self.video_concluido = False

    def publicar(self, item) -> None:
        try:
            self.quadros.get_nowait()
        except queue.Empty:
            pass
        self.quadros.put_nowait(item)

    def _simular(self) -> None:
        inicio = time.monotonic()
        while not self.parar_evento.is_set():
            t = time.monotonic() - inicio
            imagem = np.zeros((ALTURA, LARGURA, 3), dtype=np.uint8)
            imagem[:] = (35, 45, 55)
            cx = int(320 + 170 * math.sin(t * 0.55))
            det = Deteccao(2, 0.91, cx - 70, 105, cx + 70, 285)
            pronta = desenhar_deteccoes(imagem, [det])
            self.publicar((imagem, pronta, [det], 0.012, time.monotonic(), None, None))
            self.parar_evento.wait(1 / 20)

    def _real(self) -> None:
        if self.modelo is None or self.arquitetura_hardware is None:
            raise RuntimeError("Nenhum HEF compativel foi selecionado")
        validar_modelo_para_hardware(self.modelo, self.arquitetura_hardware)
        nomes = nomes_modelo(self.modelo.caminho)
        rs = carregar_realsense()
        pipeline = rs.pipeline()
        config = rs.config()
        config.enable_stream(rs.stream.color, LARGURA, ALTURA, rs.format.rgb8, FPS)
        pipeline.start(config)
        self.pipeline_camera = pipeline
        with DetectorHailo(self.modelo.caminho) as detector:
            self.mensagens.put(("identificacao", detector.identificacao))
            self.mensagens.put(("estado", "CAMERA + HAILO ATIVOS"))
            while not self.parar_evento.is_set():
                frames = pipeline.poll_for_frames()
                frame = frames.get_color_frame() if frames else None
                if frame is None:
                    self.parar_evento.wait(0.005)
                    continue
                imagem = np.asanyarray(frame.get_data()).copy()
                entrada, transformacao = preparar_letterbox(imagem)
                saidas, tempo_inferencia = detector.inferir(entrada)
                deteccoes = interpretar_nms(saidas, transformacao, self.confianca_fn(), nomes)
                pronta = desenhar_deteccoes(imagem, deteccoes)
                self.publicar((imagem, pronta, deteccoes, tempo_inferencia, time.monotonic(), None, None))

    def _video(self) -> None:
        if self.modelo is None or self.arquitetura_hardware is None:
            raise RuntimeError("Nenhum HEF compativel foi selecionado")
        validar_modelo_para_hardware(self.modelo, self.arquitetura_hardware)
        nomes = nomes_modelo(self.modelo.caminho)
        if self.caminho_video is None or not self.caminho_video.is_file():
            raise FileNotFoundError(f"Video ausente: {self.caminho_video}")
        if self.caminho_video.suffix.lower() not in EXTENSOES_VIDEO:
            raise ValueError(f"Extensao de video nao aceita: {self.caminho_video.suffix}")
        try:
            import av  # type: ignore
        except ImportError as exc:
            raise RuntimeError("PyAV ausente; instale o pacote python3-av") from exc

        with av.open(str(self.caminho_video), mode="r") as recipiente:
            if not recipiente.streams.video:
                raise RuntimeError("Arquivo sem trilha de video")
            stream = recipiente.streams.video[0]
            duracao = None
            if stream.duration is not None and stream.time_base is not None:
                duracao = float(stream.duration * stream.time_base)
            elif recipiente.duration is not None:
                duracao = float(recipiente.duration / av.time_base)
            inicio_relogio = time.monotonic()
            primeiro_tempo: float | None = None
            with DetectorHailo(self.modelo.caminho) as detector:
                self.mensagens.put(("identificacao", detector.identificacao))
                self.mensagens.put(("estado", "VIDEO + HAILO ATIVOS"))
                for frame in recipiente.decode(stream):
                    if self.parar_evento.is_set():
                        break
                    tempo_video = float(frame.time) if frame.time is not None else None
                    if tempo_video is not None:
                        if primeiro_tempo is None:
                            primeiro_tempo = tempo_video
                        alvo = tempo_video - primeiro_tempo
                        atraso = alvo - (time.monotonic() - inicio_relogio)
                        if atraso > 0 and self.parar_evento.wait(min(atraso, 1.0)):
                            break
                    imagem = frame.to_ndarray(format="rgb24")
                    entrada, transformacao = preparar_letterbox(imagem)
                    saidas, tempo_inferencia = detector.inferir(entrada)
                    deteccoes = interpretar_nms(saidas, transformacao, self.confianca_fn(), nomes)
                    pronta = desenhar_deteccoes(imagem, deteccoes)
                    self.publicar((imagem, pronta, deteccoes, tempo_inferencia, time.monotonic(),
                                   tempo_video, duracao))
            if not self.parar_evento.is_set():
                self.video_concluido = True

    def _reproduzir_gravacao(self) -> None:
        if self.caminho_video is None or not self.caminho_video.is_file():
            raise FileNotFoundError(f"Gravacao ausente: {self.caminho_video}")
        try:
            import av  # type: ignore
        except ImportError as exc:
            raise RuntimeError("PyAV ausente; instale o pacote python3-av") from exc
        with av.open(str(self.caminho_video), mode="r") as recipiente:
            if not recipiente.streams.video:
                raise RuntimeError("Gravacao sem trilha de video")
            stream = recipiente.streams.video[0]
            duracao = None
            if stream.duration is not None and stream.time_base is not None:
                duracao = float(stream.duration * stream.time_base)
            elif recipiente.duration is not None:
                duracao = float(recipiente.duration / av.time_base)
            inicio_relogio = time.monotonic()
            primeiro_tempo: float | None = None
            self.mensagens.put(("identificacao", "GRAVAÇÃO ANOTADA — sem nova inferência"))
            self.mensagens.put(("estado", "REPRODUZINDO GRAVAÇÃO"))
            for frame in recipiente.decode(stream):
                if self.parar_evento.is_set():
                    break
                tempo_video = float(frame.time) if frame.time is not None else None
                if tempo_video is not None:
                    if primeiro_tempo is None:
                        primeiro_tempo = tempo_video
                    alvo = tempo_video - primeiro_tempo
                    atraso = alvo - (time.monotonic() - inicio_relogio)
                    if atraso > 0 and self.parar_evento.wait(min(atraso, 1.0)):
                        break
                imagem = frame.to_ndarray(format="rgb24")
                self.publicar((imagem, imagem, [], 0.0, time.monotonic(), tempo_video, duracao))
        if not self.parar_evento.is_set():
            self.video_concluido = True

    def run(self) -> None:
        try:
            if self.fonte == "gravacao":
                self.mensagens.put(("estado", "Abrindo gravação anotada..."))
                self._reproduzir_gravacao()
            elif self.simular:
                self.mensagens.put(("estado", "SIMULACAO — sem USB/Hailo"))
                self._simular()
            elif self.fonte == "video":
                self.mensagens.put(("estado", "Abrindo video e Hailo..."))
                self._video()
            else:
                self.mensagens.put(("estado", "Abrindo D435i e Hailo..."))
                self._real()
        except Exception as exc:
            self.mensagens.put(("erro", f"{type(exc).__name__}: {exc}"))
        finally:
            if self.pipeline_camera is not None:
                try:
                    self.pipeline_camera.stop()
                except Exception as exc:
                    self.mensagens.put(("erro", f"Falha ao liberar D435i: {exc}"))
            self.pipeline_camera = None
            self.mensagens.put((
                "fechado",
                "FIM DO VIDEO" if self.video_concluido else "Fonte e Hailo liberados",
            ))

    def solicitar_parada(self) -> None:
        self.parar_evento.set()


class Aplicacao:
    def __init__(self, root: tk.Tk, simular: bool, video_inicial: Path | None = None):
        self.root, self.simular = root, simular
        self.worker: Worker | None = None
        self.gravador: PacoteGravacao | None = None
        self.fonte_ativa: str | None = None
        self.fechando = False
        self.foto = None
        self.confianca = CONFIANCA_PADRAO
        self.arquitetura_hardware: str | None = None
        self.identificacao_hardware = ""
        self.modelos_compativeis: list[ModeloHailo] = []
        self.modelos_por_rotulo: dict[str, ModeloHailo] = {}
        self.erros_modelos: list[str] = []
        if simular:
            simulado = ModeloHailo(RAIZ_MODELOS / "simulado" / "best.hef", "hailo8", "MODELO SIMULADO")
            self.arquitetura_hardware = "hailo8"
            self.identificacao_hardware = "SIMULACAO — nenhum AI HAT consultado"
            self.modelos_compativeis = [simulado]
        else:
            try:
                self.arquitetura_hardware, self.identificacao_hardware = detectar_arquitetura_hardware()
                self.modelos_compativeis, self.erros_modelos = descobrir_modelos_compativeis(
                    RAIZ_MODELOS, self.arquitetura_hardware,
                )
            except Exception as exc:
                self.erros_modelos = [f"{type(exc).__name__}: {exc}"]
        self.modelos_por_rotulo = {item.rotulo: item for item in self.modelos_compativeis}
        self.videos_biblioteca = listar_videos_biblioteca()
        self.videos_por_nome = {item.name: item for item in self.videos_biblioteca}
        self.caminho_video: Path | None = Path(video_inicial) if video_inicial else (
            self.videos_biblioteca[0] if self.videos_biblioteca else None
        )
        self.gravacoes = listar_gravacoes()
        self.gravacoes_por_nome = {rotulo_gravacao(item): item for item in self.gravacoes}
        self.caminho_gravacao: Path | None = self.gravacoes[0] if self.gravacoes else None
        root.title("Placas — YOLO (.hef) no Hailo")
        configurar_janela_touch(root)
        root.protocol("WM_DELETE_WINDOW", self.fechar)
        root.grid_columnconfigure(0, weight=1)
        root.grid_rowconfigure(3, weight=1)

        topo = tk.Frame(root, bg="#18212a", padx=8, pady=4)
        topo.grid(row=0, column=0, sticky="ew")
        tk.Label(topo, text="PLACAS + HAILO", bg="#18212a", fg="white",
                 font=("Sans", -20, "bold")).pack(side="left")
        self.estado = tk.StringVar(value="PARADO")
        tk.Label(topo, textvariable=self.estado, bg="#18212a", fg="#65d6ff",
                 font=("Sans", -13, "bold")).pack(side="right")

        seletor_modelo = tk.Frame(root, bg="#33414d", padx=7, pady=3)
        seletor_modelo.grid(row=1, column=0, sticky="ew")
        tk.Label(seletor_modelo, text="HEF COMPATÍVEL", bg="#33414d", fg="#ffd35a",
                 font=("Sans", -11, "bold")).pack(side="left", padx=(0, 7))
        primeiro_modelo = self.modelos_compativeis[0].rotulo if self.modelos_compativeis else ""
        self.modelo_var = tk.StringVar(value=primeiro_modelo)
        self.modelo_combo = ttk.Combobox(
            seletor_modelo, textvariable=self.modelo_var,
            values=list(self.modelos_por_rotulo), state="readonly" if self.modelos_compativeis else "disabled",
            font=("Sans", -30), width=1,
        )
        lista_modelos = root.tk.call("ttk::combobox::PopdownWindow", self.modelo_combo)
        root.tk.call(f"{lista_modelos}.f.l", "configure", "-font", ("Sans", -30))
        self.modelo_combo.pack(side="left", fill="x", expand=True, ipady=2)
        self.modelo_combo.bind("<<ComboboxSelected>>", self.selecionar_modelo)
        excluir_widget_do_gesto_saida(self.modelo_combo)
        arquitetura_texto = self.arquitetura_hardware.upper() if self.arquitetura_hardware else "NÃO IDENTIFICADO"
        tk.Label(seletor_modelo, text=f"AI HAT: {arquitetura_texto}", bg="#33414d", fg="white",
                 font=("Sans", -10, "bold")).pack(side="left", padx=(8, 0))

        self.abas = ttk.Notebook(root, height=46)
        self.abas.grid(row=2, column=0, sticky="ew", padx=5, pady=(2, 1))
        aba_camera = tk.Frame(self.abas, bg="#26323d", padx=8, pady=5)
        aba_video = tk.Frame(self.abas, bg="#26323d", padx=8, pady=4)
        aba_gravacoes = tk.Frame(self.abas, bg="#26323d", padx=8, pady=4)
        self.abas.add(aba_camera, text="CÂMERA AO VIVO")
        self.abas.add(aba_video, text="VÍDEO GRAVADO")
        self.abas.add(aba_gravacoes, text="GRAVAÇÕES")
        self.abas.bind("<<NotebookTabChanged>>", self._aba_alterada)
        tk.Label(aba_camera, text="Intel RealSense D435i · RGB 640×480",
                 bg="#26323d", fg="white", font=("Sans", -13, "bold")).pack(anchor="w")
        tk.Label(aba_video, text="BIBLIOTECA ROBOCAR RACE", bg="#26323d", fg="white",
                 font=("Sans", -11, "bold")).pack(side="left", padx=(0, 7))
        self.video_var = tk.StringVar(value=self.caminho_video.name if self.caminho_video else "")
        self.video_combo = ttk.Combobox(
            aba_video, textvariable=self.video_var,
            values=[item.name for item in self.videos_biblioteca], state="readonly",
            font=("Sans", -11), width=34,
        )
        self.video_combo.pack(side="left", fill="x", expand=True, padx=(0, 7), ipady=4)
        self.video_combo.bind("<<ComboboxSelected>>", self.selecionar_da_biblioteca)
        excluir_widget_do_gesto_saida(self.video_combo)
        self.selecionar_btn = tk.Button(
            aba_video, text="OUTRO ARQUIVO", command=self.selecionar_video,
            bg="#355b78", fg="white", font=("Sans", -11, "bold"), padx=8, pady=4,
        )
        self.selecionar_btn.pack(side="left")
        excluir_widget_do_gesto_saida(self.selecionar_btn)
        if self.caminho_video:
            self.abas.select(aba_video)
        tk.Label(aba_gravacoes, text="VÍDEOS ANOTADOS", bg="#26323d", fg="white",
                 font=("Sans", -11, "bold")).pack(side="left", padx=(0, 7))
        self.gravacao_var = tk.StringVar(
            value=rotulo_gravacao(self.caminho_gravacao) if self.caminho_gravacao else "NENHUMA GRAVAÇÃO"
        )
        self.gravacao_combo = ttk.Combobox(
            aba_gravacoes, textvariable=self.gravacao_var,
            values=[rotulo_gravacao(item) for item in self.gravacoes],
            state="readonly" if self.gravacoes else "disabled",
            font=("Sans", -11),
        )
        self.gravacao_combo.pack(side="left", fill="x", expand=True, ipady=4)
        self.gravacao_combo.bind("<<ComboboxSelected>>", self.selecionar_gravacao)
        excluir_widget_do_gesto_saida(self.gravacao_combo)

        corpo = tk.Frame(root, bg="black")
        corpo.grid(row=3, column=0, sticky="nsew")
        self.canvas = tk.Canvas(corpo, bg="black", highlightthickness=0, width=1, height=1)
        self.canvas.pack(fill="both", expand=True)

        info = tk.Frame(root, bg="#222d37", padx=8, pady=2)
        info.grid(row=4, column=0, sticky="ew")
        self.metricas = tk.StringVar(value="Deteccoes: —   |   Inferencia: —   |   FPS: —")
        if self.modelos_compativeis:
            hardware_inicial = f"AI HAT: {arquitetura_texto} | HEF: {self.modelos_compativeis[0].nome}"
        else:
            hardware_inicial = f"AI HAT: {arquitetura_texto} | NENHUM HEF COMPATÍVEL"
        self.hardware = tk.StringVar(value=hardware_inicial)
        linha_metricas = tk.Frame(info, bg="#222d37")
        linha_metricas.pack(fill="x")
        tk.Label(linha_metricas, textvariable=self.metricas, bg="#222d37", fg="white",
                 font=("Sans", -12, "bold"), anchor="w").pack(side="left", fill="x", expand=True)
        self.menos_btn = self._botao_compacto(
            linha_metricas, "−", lambda: self.ajustar_confianca(-0.05), "#355b78",
        )
        self.conf_label = tk.Label(linha_metricas, text="25%", bg="#222d37", fg="#ffd35a",
                                   width=4, font=("Sans", -12, "bold"))
        self.conf_label.pack(side="left", fill="y", padx=2)
        self.mais_btn = self._botao_compacto(
            linha_metricas, "+", lambda: self.ajustar_confianca(0.05), "#355b78",
        )
        tk.Label(info, textvariable=self.hardware, bg="#222d37", fg="#b9c5cf",
                 font=("Sans", -10), anchor="w").pack(fill="x")

        rodape = tk.Frame(root, bg="#18212a", padx=6, pady=3)
        rodape.grid(row=5, column=0, sticky="ew")
        linha_execucao = tk.Frame(rodape, bg="#18212a")
        linha_execucao.pack(fill="x")
        self.iniciar_btn = self._botao(linha_execucao, "INICIAR DETECÇÃO", self.iniciar, "#168a50")
        self.parar_btn = self._botao(linha_execucao, "PARAR DETECÇÃO", self.parar, "#b56a18", "disabled")
        self.fechar_btn = self._botao(linha_execucao, "FECHAR", self.fechar, "#a52323")
        linha_gravacao = tk.Frame(rodape, bg="#18212a")
        linha_gravacao.pack(fill="x", pady=(3, 0))
        self.gravar_btn = self._botao(
            linha_gravacao, "● INICIAR GRAVAÇÃO", self.iniciar_gravacao, "#b12626", "disabled",
        )
        self.pausar_gravacao_btn = self._botao(
            linha_gravacao, "Ⅱ PAUSAR", self.alternar_pausa_gravacao, "#5b6370", "disabled",
        )
        self.finalizar_gravacao_btn = self._botao(
            linha_gravacao, "■ FINALIZAR", self.finalizar_gravacao, "#355b78", "disabled",
        )
        if not self.modelos_compativeis:
            self.iniciar_btn.configure(state="disabled")
            self.estado.set("SEM HEF COMPATÍVEL")
            detalhe = self.erros_modelos[0] if self.erros_modelos else "Nenhum pacote válido encontrado"
            self.metricas.set(f"Falha segura: {detalhe[:110]}")
        self.job = root.after(INTERVALO_GUI_MS, self.atualizar)

    def modelo_selecionado(self) -> ModeloHailo | None:
        return self.modelos_por_rotulo.get(self.modelo_var.get())

    def selecionar_modelo(self, _evento=None) -> None:
        modelo = self.modelo_selecionado()
        if modelo is None:
            return
        self.hardware.set(f"AI HAT: {self.arquitetura_hardware.upper()} | HEF: {modelo.nome}")
        self.estado.set("MODELO COMPATÍVEL — pressione INICIAR")

    def selecionar_video(self) -> None:
        if self.worker and self.worker.is_alive():
            return
        escolhido = filedialog.askopenfilename(
            title="Selecionar video para reconhecimento",
            initialdir=str(BIBLIOTECA_VIDEOS if BIBLIOTECA_VIDEOS.is_dir() else Path.home()),
            filetypes=(
                ("Videos", "*.mp4 *.mkv *.avi *.mov *.webm *.m4v"),
                ("Todos os arquivos", "*"),
            ),
        )
        if not escolhido:
            return
        caminho = Path(escolhido)
        if caminho.suffix.lower() not in EXTENSOES_VIDEO:
            messagebox.showerror("Video nao aceito", f"Extensao nao suportada: {caminho.suffix}")
            return
        self.caminho_video = caminho
        self.video_var.set(caminho.name)
        self.estado.set("VIDEO SELECIONADO — pressione INICIAR")

    def selecionar_da_biblioteca(self, _evento=None) -> None:
        caminho = self.videos_por_nome.get(self.video_var.get())
        if caminho is None:
            return
        self.caminho_video = caminho
        self.estado.set("VIDEO DA BIBLIOTECA — pressione INICIAR")

    def selecionar_gravacao(self, _evento=None) -> None:
        caminho = self.gravacoes_por_nome.get(self.gravacao_var.get())
        if caminho is None:
            return
        self.caminho_gravacao = caminho
        self.estado.set("GRAVAÇÃO SELECIONADA — pressione REPRODUZIR")

    def _aba_alterada(self, _evento=None) -> None:
        if not hasattr(self, "iniciar_btn"):
            return
        indice = self.abas.index(self.abas.select())
        self.iniciar_btn.configure(text="REPRODUZIR" if indice == 2 else "INICIAR DETECÇÃO")

    def _botao(self, pai, texto, comando, cor, estado="normal"):
        botao = tk.Button(pai, text=texto, command=comando, bg=cor, fg="white",
                          state=estado, font=("Sans", -12, "bold"), padx=7, pady=5)
        botao.pack(side="left", fill="x", expand=True, padx=2)
        excluir_widget_do_gesto_saida(botao)
        return botao

    def _botao_compacto(self, pai, texto, comando, cor):
        botao = tk.Button(pai, text=texto, command=comando, bg=cor, fg="white",
                          font=("Sans", -14, "bold"), width=3, padx=4, pady=1)
        botao.pack(side="left", fill="y", padx=1)
        excluir_widget_do_gesto_saida(botao)
        return botao

    def ajustar_confianca(self, delta: float) -> None:
        self.confianca = max(0.25, min(0.95, round(self.confianca + delta, 2)))
        self.conf_label.configure(text=f"{self.confianca * 100:.0f}%")

    def iniciar(self) -> None:
        if self.worker and self.worker.is_alive():
            return
        indice_aba = self.abas.index(self.abas.select())
        fonte = "camera" if indice_aba == 0 else ("video" if indice_aba == 1 else "gravacao")
        if fonte == "video" and not self.simular:
            if self.caminho_video is None or not self.caminho_video.is_file():
                messagebox.showwarning("Selecione um video", "Use SELECIONAR VIDEO antes de iniciar.")
                return
        caminho_fonte = self.caminho_gravacao if fonte == "gravacao" else self.caminho_video
        if fonte == "gravacao" and (caminho_fonte is None or not caminho_fonte.is_file()):
            messagebox.showwarning("Sem gravação", "Finalize uma gravação antes de reproduzir.")
            return
        modelo = self.modelo_selecionado()
        if fonte != "gravacao" and modelo is None:
            messagebox.showerror("HEF incompatível", "Nenhum HEF compatível está disponível para este AI HAT.")
            return
        self.fonte_ativa = fonte
        self.worker = Worker(
            self.simular, lambda: self.confianca, modelo, self.arquitetura_hardware,
            fonte, caminho_fonte,
        )
        self.worker.start()
        self.iniciar_btn.configure(state="disabled")
        self.parar_btn.configure(state="normal")
        self.selecionar_btn.configure(state="disabled")
        self.video_combo.configure(state="disabled")
        self.modelo_combo.configure(state="disabled")
        self.abas.tab(0, state="disabled")
        self.abas.tab(1, state="disabled")
        self.abas.tab(2, state="disabled")
        self.gravacao_combo.configure(state="disabled")
        self.gravar_btn.configure(state="normal" if fonte != "gravacao" else "disabled")
        self.estado.set("INICIANDO")

    def parar(self) -> None:
        self._finalizar_gravacao(silencioso=True)
        if self.worker:
            self.worker.solicitar_parada()
        self.parar_btn.configure(state="disabled")
        self.estado.set("LIBERANDO...")

    def _nova_pasta_gravacao(self) -> Path:
        carimbo = datetime.now().strftime("%Y%m%d_%H%M%S")
        raiz = BIBLIOTECA_VIDEOS / "gravacoes"
        candidato = raiz / f"gravacao_placas_hailo_{carimbo}"
        sequencia = 1
        while candidato.exists():
            candidato = raiz / f"gravacao_placas_hailo_{carimbo}_{sequencia:02d}"
            sequencia += 1
        return candidato

    def iniciar_gravacao(self) -> None:
        if not (self.worker and self.worker.is_alive()) or self.gravador is not None:
            return
        modelo = self.modelo_selecionado()
        if modelo is None:
            messagebox.showerror("Modelo ausente", "Nao foi possivel registrar a proveniencia do modelo.")
            return
        caminho_fonte = self.caminho_video if self.fonte_ativa == "video" else None
        try:
            self.gravador = PacoteGravacao(
                self._nova_pasta_gravacao(), modelo, self.fonte_ativa or "desconhecida",
                caminho_fonte, self.confianca,
            )
        except Exception as exc:
            messagebox.showerror("Falha ao preparar gravação", str(exc))
            return
        self.gravar_btn.configure(state="disabled", text="● GRAVANDO")
        self.pausar_gravacao_btn.configure(state="normal", text="Ⅱ PAUSAR")
        self.finalizar_gravacao_btn.configure(state="normal")
        self.estado.set("GRAVAÇÃO INICIADA")

    def alternar_pausa_gravacao(self) -> None:
        if self.gravador is None:
            return
        pausado = self.gravador.alternar_pausa()
        self.pausar_gravacao_btn.configure(text="▶ CONTINUAR" if pausado else "Ⅱ PAUSAR")
        self.gravar_btn.configure(text="GRAVAÇÃO PAUSADA" if pausado else "● GRAVANDO")
        self.estado.set("GRAVAÇÃO PAUSADA" if pausado else "GRAVAÇÃO RETOMADA")

    def _atualizar_lista_videos(self) -> None:
        self.videos_biblioteca = listar_videos_biblioteca()
        self.videos_por_nome = {item.name: item for item in self.videos_biblioteca}
        self.video_combo.configure(values=[item.name for item in self.videos_biblioteca])
        self.gravacoes = listar_gravacoes()
        self.gravacoes_por_nome = {rotulo_gravacao(item): item for item in self.gravacoes}
        self.gravacao_combo.configure(
            values=[rotulo_gravacao(item) for item in self.gravacoes],
            state="readonly" if self.gravacoes and not (self.worker and self.worker.is_alive()) else "disabled",
        )

    def _finalizar_gravacao(self, silencioso: bool = False) -> Path | None:
        gravador, self.gravador = self.gravador, None
        if gravador is None:
            return None
        try:
            salvo = gravador.finalizar()
        except Exception as exc:
            salvo = None
            if not silencioso:
                messagebox.showerror("Falha ao finalizar gravação", str(exc))
        self.gravar_btn.configure(
            state="normal" if self.worker and self.worker.is_alive() else "disabled",
            text="● INICIAR GRAVAÇÃO",
        )
        self.pausar_gravacao_btn.configure(state="disabled", text="Ⅱ PAUSAR")
        self.finalizar_gravacao_btn.configure(state="disabled")
        if salvo is not None:
            self._atualizar_lista_videos()
            self.caminho_gravacao = salvo
            self.gravacao_var.set(rotulo_gravacao(salvo))
            self.estado.set(f"PACOTE SALVO: {salvo.parent.name}")
        elif not silencioso:
            self.estado.set("GRAVAÇÃO SEM QUADROS — nenhum arquivo criado")
        return salvo

    def finalizar_gravacao(self) -> None:
        self._finalizar_gravacao(silencioso=False)

    def _mostrar(self, imagem: np.ndarray) -> None:
        largura, altura = max(1, self.canvas.winfo_width()), max(1, self.canvas.winfo_height())
        altura_imagem, largura_imagem = imagem.shape[:2]
        fator = min(largura / largura_imagem, altura / altura_imagem)
        nw, nh = max(1, int(largura_imagem * fator)), max(1, int(altura_imagem * fator))
        self.foto = ImageTk.PhotoImage(Image.fromarray(imagem).resize((nw, nh), Image.Resampling.BILINEAR))
        self.canvas.delete("all")
        self.canvas.create_image((largura - nw) // 2, (altura - nh) // 2, image=self.foto, anchor="nw")

    def atualizar(self) -> None:
        if self.fechando:
            return
        worker = self.worker
        if worker:
            while not worker.mensagens.empty():
                tipo, texto = worker.mensagens.get_nowait()
                if tipo == "identificacao":
                    if self.fonte_ativa == "gravacao":
                        self.hardware.set(texto)
                    else:
                        modelo = self.modelo_selecionado()
                        nome = modelo.nome if modelo else "—"
                        self.hardware.set(f"AI HAT: {self.arquitetura_hardware.upper()} | HEF: {nome}")
                else:
                    self.estado.set(texto)
                if tipo == "erro":
                    self.metricas.set("Falha segura: nenhum atuador foi acessado.")
                if tipo == "fechado":
                    self._finalizar_gravacao(silencioso=True)
                    self.worker = None
                    self.iniciar_btn.configure(state="normal" if self.modelos_compativeis else "disabled")
                    self.parar_btn.configure(state="disabled")
                    self.selecionar_btn.configure(state="normal")
                    self.video_combo.configure(state="readonly")
                    self.modelo_combo.configure(state="readonly" if self.modelos_compativeis else "disabled")
                    self.abas.tab(0, state="normal")
                    self.abas.tab(1, state="normal")
                    self.abas.tab(2, state="normal")
                    self.gravacao_combo.configure(state="readonly" if self.gravacoes else "disabled")
                    self.gravar_btn.configure(state="disabled", text="● INICIAR GRAVAÇÃO")
                    self.fonte_ativa = None
            item = None
            while worker and True:
                try:
                    item = worker.quadros.get_nowait()
                except queue.Empty:
                    break
            if item is not None:
                original, imagem, deteccoes, inferencia_s, instante, tempo_video, duracao_video = item
                if self.gravador is not None:
                    try:
                        self.gravador.adicionar(original, imagem)
                    except Exception as exc:
                        self._finalizar_gravacao(silencioso=True)
                        self.metricas.set(f"Falha ao gravar: {type(exc).__name__}: {exc}")
                self._mostrar(imagem)
                if self.fonte_ativa == "gravacao":
                    self.metricas.set("REPRODUÇÃO: vídeo já anotado — Hailo não executado novamente")
                else:
                    fps = 1.0 / inferencia_s if inferencia_s > 0 else 0.0
                    nomes = ", ".join(det.rotulo for det in deteccoes[:2]) or "nenhuma"
                    self.metricas.set(
                        f"Deteccoes: {len(deteccoes)} ({nomes})   |   "
                        f"Inferencia: {inferencia_s * 1000:.1f} ms   |   FPS infer.: {fps:.1f}"
                    )
                if tempo_video is not None:
                    fim = f"/{duracao_video:.1f}s" if duracao_video else ""
                    self.estado.set(f"VIDEO {tempo_video:.1f}s{fim}")
                else:
                    self.estado.set("SIMULACAO" if self.simular else "DETECTANDO")
        self.job = self.root.after(INTERVALO_GUI_MS, self.atualizar)

    def fechar(self) -> None:
        if self.fechando:
            return
        self.fechando = True
        try:
            self.root.after_cancel(self.job)
        except Exception:
            pass
        if self.worker:
            self._finalizar_gravacao(silencioso=True)
            self.worker.solicitar_parada()
            self._esperar()
        else:
            self.root.destroy()

    def _esperar(self) -> None:
        if self.worker and self.worker.is_alive():
            self.root.after(50, self._esperar)
        else:
            self.root.destroy()


def autoteste() -> int:
    imagem = np.full((480, 640, 3), 40, dtype=np.uint8)
    entrada, tr = preparar_letterbox(imagem)
    bruto = [[np.empty((0, 5), dtype=np.float32) for _ in CLASSES]]
    bruto[0][2] = np.array([[0.25, 0.25, 0.75, 0.75, 0.90]], dtype=np.float32)
    deteccoes = interpretar_nms({"nms": bruto}, tr, 0.25)
    desenhada = desenhar_deteccoes(imagem, deteccoes)
    assert entrada.shape == (640, 640, 3)
    assert len(deteccoes) == 1 and deteccoes[0].rotulo == "R-26_frente"
    assert desenhada.shape == imagem.shape and np.any(desenhada != imagem)
    videos = listar_videos_biblioteca()
    assert all(item.suffix.lower() in EXTENSOES_VIDEO for item in videos)
    assert len({item.name for item in videos}) == len(videos)
    assert all(not item.name.startswith("gravacao_placas_hailo_") for item in videos)
    try:
        import av  # noqa: F401  # type: ignore
    except ImportError:
        gravacao = "NAO_TESTADA_PYAV_AUSENTE"
    else:
        with tempfile.TemporaryDirectory(prefix="placas_hailo_gravacao_") as pasta:
            pacote_modelo = Path(pasta) / "modelo"
            pacote_modelo.mkdir()
            hef = pacote_modelo / "best.hef"
            hef.write_bytes(b"HEF-SIMULADO")
            modelo = ModeloHailo(hef, "hailo8", "MODELO SIMULADO")
            destino = Path(pasta) / "sessao"
            gravador = PacoteGravacao(destino, modelo, "simulacao", None, 0.25, fps=10)
            for _ in range(3):
                assert gravador.adicionar(imagem, desenhada)
            assert gravador.alternar_pausa()
            assert not gravador.adicionar(imagem, desenhada)
            assert not gravador.alternar_pausa()
            assert gravador.adicionar(imagem, desenhada)
            assert gravador.finalizar() == destino / "video_anotado.mp4"
            for nome in ("video_original.mp4", "video_anotado.mp4"):
                video = destino / nome
                assert video.is_file() and video.stat().st_size > 0
                with av.open(str(video), mode="r") as recipiente:
                    stream = recipiente.streams.video[0]
                    assert stream.codec_context.name == "h264"
                    assert stream.codec_context.format.name == "yuv420p"
                    assert sum(1 for _ in recipiente.decode(video=0)) == 4
            manifesto = json.loads((destino / "manifesto_gravacao.json").read_text(encoding="utf-8"))
            assert manifesto["quadros_gravados"] == 4
            assert "best.pt" in manifesto["artefatos_treino_ausentes"]
            gravacao = "PACOTE_H264_2X4_QUADROS_OK"
    print(f"AUTOTESTE_OK letterbox=640x640 nms=1 classe=R-26_frente "
          f"biblioteca={len(videos)} gravacao={gravacao} atuadores=NAO_ACESSADOS")
    return 0


def mostrar_instrucoes() -> bool:
    raiz = tk.Tk(); raiz.withdraw()
    resposta = messagebox.askokcancel("Placas + Hailo — instrucoes", INSTRUCOES, parent=raiz)
    raiz.destroy()
    return bool(resposta)


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--simular", action="store_true", help="nao abre USB nem Hailo")
    parser.add_argument("--autoteste", action="store_true", help="testa funcoes puras sem GUI/hardware")
    parser.add_argument("--video", type=Path, help="preseleciona um video e abre sua aba")
    args = parser.parse_args(argv)
    if args.autoteste:
        return autoteste()
    if not mostrar_instrucoes():
        return 0
    root = tk.Tk()
    Aplicacao(root, args.simular, args.video)
    root.mainloop()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
