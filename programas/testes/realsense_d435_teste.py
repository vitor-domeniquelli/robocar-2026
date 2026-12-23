#!/usr/bin/env python3
"""Diagnostico RealSense D435i sem atuadores. Nome de arquivo historico mantido.

python3 realsense_d435_teste.py          # instrucoes antes de consultar USB
python3 realsense_d435_teste.py --simular
Capturas/gravacoes ficam em capturas_realsense/, ao lado deste programa.
"""
from __future__ import annotations

if __name__ == "__main__":
    import sys as _sys_sim
    if any(a in ("-simulacao", "--simulacao", "--simular") for a in _sys_sim.argv[1:]):
        from _simulacao_local import preparar_execucao
        preparar_execucao(__file__)


import argparse
from collections import deque
import csv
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
import uuid
import tkinter as tk
from tkinter import ttk

from _display_ui import (configurar_janela_touch, criar_area_rolavel,
                         excluir_widget_do_gesto_saida)

OUT = Path(__file__).resolve().parent / "capturas_realsense"
MODES = ("RGB + profundidade", "Profundidade + IR1 + IR2", "Profundidade",
         "RGB", "IR1", "IR2", "IMU")
VIEWS = ("RGB", "Profundidade", "IR1", "IR2", "Sobreposto", "Nuvem 3D")
# Opcoes operacionais reversiveis. Demais opcoes aparecem no inventario,
# mas nao ficam gravaveis: unidades, sincronismo e calibracao nao sao brinquedos.
WRITABLE = {"enable_auto_exposure", "exposure", "gain", "enable_auto_white_balance",
            "white_balance", "brightness", "contrast", "gamma", "hue",
            "saturation", "sharpness", "backlight_compensation",
            "power_line_frequency", "emitter_enabled", "laser_power"}
INSTRUCTIONS = """REALSENSE D435i — CAMERA RGB / PROFUNDIDADE / INFRAVERMELHO

Ligue a camera por cabo de dados USB 3 diretamente a uma porta USB 3 da Pi.
Nao usa GPIO, PCA9685, BNO nem motores. Feche outros programas da camera.
A busca ocorre automaticamente apos aceitar estas instrucoes.
Buscar novamente atualiza os dispositivos; escolha modo/perfil e toque INICIAR.
Comece em 640x480/30 quando disponivel. Perfis sao enumerados, nao presumidos.
Combinacoes podem ser recusadas por USB/firmware: escolha outro perfil.

AO VIVO: RGB, profundidade colorida, IR1/IR2, sobreposicao alinhada e nuvem3D.
Toque na imagem para medir Z (eixo optico) pela mediana da vizinhanca valida;
distancia 3D usa intrinsecos do pixel selecionado. Nao e precisao certificada.
Sem alinhamento, pixel RGB nao corresponde ao mesmo pixel da profundidade.
Retornos zero sao invalidos, nao objetos a zero metros. A escala em metros
da colorizacao e apenas visual, nao aumenta alcance nem precisao.

AJUSTES: selecione uma opcao suportada, ajuste e APLICAR. Desligue exposicao
automatica antes de testar exposicao manual. Opcoes do projetor IR/laser
mudam iluminacao ativa: nao olhe para o emissor nem use optica ampliadora.
Valores anteriores alterados por este teste sao restaurados ao parar;
desconexao pode impedir restauracao e sera informada. Nao salva preset no flash.

ARQUIVOS: gravar .bag deve ser marcado ANTES de INICIAR. PARAR finaliza.
CAPTURAR salva PNG, profundidade bruta .npy e metadados JSON. PLY salva
nuvem de pontos. REPLAY abre .bag selecionado, sem acessar camera fisica.
Exportacoes podem conter imagens pessoais. Gravacoes ocupam bastante espaco.

DIAGNOSTICO: nome/USB/firmware, sensores, perfis, opcoes, intrinsecos,
extrinsecos e metadados suportados no inventario JSON. FPS e lacunas por
stream sao observacoes de entrega, nao medicao independente de latencia.
Funcoes ausentes sao indicadas como indisponiveis, nao simuladas no modo real.
IMU: marque IMU antes de INICIAR, junto do video ou no modo somente IMU.
A aba IMU mostra aceleracaoXYZ em m/s2 (inclui gravidade) e gyroXYZ emrad/s,
norma e taxa em graus/s, frequencias observadas, lacunas e idade das amostras.
Eixos sao os da camera; nao fornece orientacao absoluta nem usa o BNO.
GravacaoBAG com IMU habilitada tambem gera imu.csv; capturaJSON salva ultimos
valores. Frequencias sao escolhidas entre perfis anunciados (preferencia
accel63Hz/gyro200Hz); nao sao inventadas para unidades sem IMU.
Firmware, reset de fabrica, auto-recalibracao e escrita de calibracao nao
sao executados. Recursos de movimento so aparecem se o dispositivo os anunciar.

O painel mantem o gesto global de sair e voltar a selecao. PARAR libera camera.
--simular nao acessa USB; resultados simulados sao identificados em vermelho.
"""


def new_session(base=OUT):
    path = Path(base) / (datetime.now().strftime("%Y%m%d_%H%M%S_%f")+"_"+uuid.uuid4().hex[:8])
    path.mkdir(parents=True, exist_ok=False)
    return path


def pixel_from_canvas(x, y, box, shape):
    """Remove letterboxing; cliques nas margens nao viram pixels da camera."""
    left, top, width, height = box
    h, w = shape[:2]
    if width <= 0 or height <= 0 or not (left <= x < left+width and top <= y < top+height):
        return None
    return min(w-1, int((x-left)*w/width)), min(h-1, int((y-top)*h/height))


def measure_depth(depth, x, y, scale, intrinsics, radius=3):
    import numpy as np
    if not (0 <= y < depth.shape[0] and 0 <= x < depth.shape[1]):
        return None
    region = depth[max(0, y-radius):y+radius+1, max(0, x-radius):x+radius+1]
    good = region[region > 0]
    if good.size == 0:
        return None
    z = float(np.median(good))*scale
    # Deprojecao exata do SDK e feita pelo worker. Sem SDK so simulator usa pinhole.
    return {"z_m": z, "valid": int(good.size), "total": int(region.size),
            "pixel": [int(x), int(y)]}


def quantize(value, low, high, step):
    if not all(math.isfinite(float(v)) for v in (value, low, high, step)):
        raise ValueError("Valor nao finito")
    step = step if step > 0 else .001
    return min(high, max(low, low+round((value-low)/step)*step))


def members(enum):
    return getattr(enum, "__members__", {}).items()


def enum_symbol(value):
    """SDK pode usar rotulo humano em str(option); .name guarda nome estavel."""
    name = getattr(value, "name", None)
    return str(name if isinstance(name, str) else value).split(".")[-1].lower().replace(" ", "_")


def load_sdk():
    """SDK privado do projeto para o Python nativo; nao muda Python do sistema."""
    location = Path(__file__).resolve().parents[1]/"dependencias"/"realsense-2.59.1-py313"/"python"
    if location.is_dir() and str(location) not in sys.path:
        sys.path.insert(0, str(location))
    import pyrealsense2
    return pyrealsense2


class MotionTracker:
    """Callback copia so numeros; fila limitada e contadores protegidos por lock."""
    def __init__(self):
        self.lock = threading.Lock(); self.reset()

    def reset(self):
        with self.lock:
            self.latest = {}; self.rows = deque(maxlen=4096); self.dropped = 0

    def push(self, kind, xyz, timestamp_ms, number, domain, arrival=None):
        if kind not in ("accel", "gyro") or len(xyz) != 3:
            return
        if not all(math.isfinite(float(v)) for v in (*xyz, timestamp_ms)):
            return
        arrival = time.monotonic() if arrival is None else arrival
        with self.lock:
            previous = self.latest.get(kind)
            if previous and number == previous["number"]: return
            count = previous["count"]+1 if previous else 1
            gaps = previous["gaps"] if previous else 0
            resets = previous["resets"] if previous else 0
            if previous:
                if number > previous["number"]: gaps += max(0, number-previous["number"]-1)
                else: resets += 1
            sample = dict(kind=kind, xyz=list(map(float, xyz)), timestamp_ms=float(timestamp_ms),
                          number=int(number), domain=str(domain), arrival=arrival, count=count,
                          gaps=gaps, resets=resets, first=previous["first"] if previous else arrival)
            self.latest[kind] = sample
            if len(self.rows) == self.rows.maxlen: self.dropped += 1
            self.rows.append(dict(sample))

    def snapshot(self):
        with self.lock: return {k: dict(v) for k, v in self.latest.items()}

    def drain(self):
        with self.lock:
            rows = list(self.rows); self.rows.clear()
        return rows


class CameraWorker(threading.Thread):
    """Controla SDK; callback apenas recebe frames/copia IMU, nunca chama Tk."""
    def __init__(self, simulated=False, output=OUT):
        super().__init__(daemon=True)
        self.simulated, self.output = simulated, Path(output)
        self.commands, self.messages, self.images = queue.Queue(), queue.Queue(), queue.Queue(maxsize=1)
        self.quit = threading.Event()
        self.pipe = self.rs = self.device = self.profile = None
        self.inventory = {}; self.profiles = []; self.sensors = []; self.options = []
        self.original = {}; self.latest = None; self.frames = None
        self.history = deque(maxlen=12)
        self.flags = {"align": True, "spatial": False, "temporal": False, "holes": False}
        self.view = "RGB"; self.range_m = 3.; self.recording = False; self.replay = False
        self.stats = {}; self.seq = 0; self.active = False; self.selection = None
        self.motion = MotionTracker(); self.motion_profiles = []
        self.video_frames = queue.Queue(maxsize=2); self.video_queue_drops = 0
        self.accept_frames = False; self.has_video = True; self.motion_log = None
        self.playback_started = False

    def send(self, action, **data):
        self.commands.put((action, data))

    def note(self, kind, data):
        self.messages.put((kind, data))

    def run(self):
        try:
            while not self.quit.is_set():
                try:
                    action, data = self.commands.get(timeout=.02 if self.active else .1)
                    self.handle(action, data)
                except queue.Empty:
                    pass
                except Exception as exc:
                    self.note("error", f"{type(exc).__name__}: {exc}")
                if self.active:
                    try:
                        self.acquire()
                    except Exception as exc:
                        self.stop_camera()
                        self.note("error", f"Captura interrompida: {exc}")
        finally:
            self.stop_camera()
            self.note("closed", "Camera liberada")

    def handle(self, action, data):
        if action == "scan":
            if self.active: raise RuntimeError("Pare antes de buscar")
            self.scan(data.get("serial"))
        elif action == "start": self.start_camera(**data)
        elif action == "stop": self.stop_camera()
        elif action == "settings":
            changed = any(self.flags[k] != data[k] for k in self.flags if k in data)
            self.flags.update({k: data[k] for k in self.flags if k in data})
            self.view = data.get("view", self.view); self.range_m = data.get("range_m", self.range_m)
            if changed and self.rs: self.make_filters()
        elif action == "option": self.set_option(**data)
        elif action == "read_option":
            if self.replay or self.simulated: raise RuntimeError("Leitura real indisponivel em replay/simulacao")
            idx = data["index"]
            if idx < 0 or idx >= len(self.options): raise ValueError("Selecione uma opcao")
            entry = self.options[idx]
            value = self.sensors[entry["sensor"]].get_option(entry["sdk"])
            entry["value"] = value; self.note("option", (idx, value))
        elif action == "save": self.save(**data)
        elif action == "measure": self.measure(**data)
        elif action == "quit": self.quit.set()

    def scan(self, serial=None):
        # Nao trocar o dono dos ajustes sem restaurar a unidade anterior.
        if self.original: self.stop_camera()
        if self.simulated:
            self.inventory = {"name": "D435i SIMULADA", "serial": "SIMULACAO", "usb": "SEM USB",
                              "sensors": [], "motion_streams": ["accel63", "gyro200"],
                              "motion_profiles": [{"kind": "accel", "fps": 63}, {"kind": "gyro", "fps": 200}],
                              "note": "Dados sinteticos"}
            self.profiles = [{"key": f"{k}:640x480@30", "kind": k, "index": i,
                              "width": 640, "height": 480, "fps": 30,
                              "format": "z16" if k == "depth" else "rgb8" if k == "color" else "y8"}
                             for k, i in (("depth", 0), ("color", 0), ("infrared", 1), ("infrared", 2))]
            self.note("devices", [("SIMULACAO", "D435i SIMULADA")])
            self.note("inventory", (self.inventory, self.profiles, [])); return
        if self.rs is None:
            try: rs = load_sdk()
            except ImportError as exc:
                raise RuntimeError("Falta pyrealsense2 (SDK RealSense). Nenhuma camera aberta.") from exc
            self.rs = rs; self.context = rs.context()
        rs = self.rs
        devices = list(self.context.query_devices())
        if not devices: raise RuntimeError("Nenhuma RealSense: confira cabo USB de dados, energia e permissoes")
        identities = [(d.get_info(rs.camera_info.serial_number), d.get_info(rs.camera_info.name)) for d in devices]
        self.note("devices", identities)
        selected = next((d for d in devices if d.get_info(rs.camera_info.serial_number) == serial), None)
        self.device = selected or devices[0]
        self.selection = self.device.get_info(rs.camera_info.serial_number)
        info = {n: self.device.get_info(v) for n, v in members(rs.camera_info) if self.device.supports(v)}
        self.sensors = list(self.device.query_sensors()); self.profiles = []; self.options = []; self.motion_profiles = []
        sensor_info = []; motion = []
        for si, sensor in enumerate(self.sensors):
            row = {"name": sensor.get_info(rs.camera_info.name), "options": [], "profiles": []}
            for p in sensor.get_stream_profiles():
                description = str(p); row["profiles"].append(description)
                if not p.is_video_stream_profile():
                    motion.append(description)
                    kind = enum_symbol(p.stream_type())
                    if kind in ("accel", "gyro") and p.format() == rs.format.motion_xyz32f:
                        self.motion_profiles.append(dict(kind=kind, fps=p.fps(), index=p.stream_index(), sdk=p))
                    continue
                v = p.as_video_stream_profile(); kind = enum_symbol(v.stream_type())
                fmt = enum_symbol(v.format())
                if kind not in ("depth", "color", "infrared") or fmt not in ("z16", "rgb8", "bgr8", "y8", "y16"):
                    continue
                key = f"{kind}{v.stream_index()}:{v.width()}x{v.height()}@{v.fps()} {fmt}"
                try:
                    intr = v.get_intrinsics()
                    intr_data = dict(width=intr.width, height=intr.height, fx=intr.fx, fy=intr.fy,
                                     ppx=intr.ppx, ppy=intr.ppy, model=str(intr.model), coeffs=list(intr.coeffs))
                except RuntimeError as exc:
                    # Alguns perfis anunciados (ex.: variantes IR) nao tem
                    # intrinsecos consultaveis; nao abortar inventario inteiro.
                    intr_data = {"unavailable": str(exc)}
                self.profiles.append(dict(key=key, kind=kind, index=v.stream_index(), width=v.width(),
                                          height=v.height(), fps=v.fps(), format=fmt, sdk=v,
                                          intrinsics=intr_data))
            for opt in sensor.get_supported_options():
                name = enum_symbol(opt)
                try:
                    r = sensor.get_option_range(opt)
                    entry = dict(sensor=si, sensor_name=row["name"], name=name, value=sensor.get_option(opt),
                                 low=r.min, high=r.max, step=r.step, default=r.default,
                                 writable=not sensor.is_option_read_only(opt) and name in WRITABLE,
                                 description=sensor.get_option_description(opt), sdk=opt)
                    row["options"].append({k: v for k, v in entry.items() if k != "sdk"}); self.options.append(entry)
                except RuntimeError as exc: row["options"].append({"name": name, "error": str(exc)})
            sensor_info.append(row)
        self.inventory = dict(device=info, sensors=sensor_info, motion_streams=motion,
                              motion_profiles=[{k: v for k, v in p.items() if k != "sdk"} for p in self.motion_profiles],
                              sdk=getattr(rs, "__version__", "versao nao exposta"), serial=self.selection)
        self.note("inventory", (self.inventory, self.profiles, self.options))

    def choose(self, mode, primary, color):
        if mode == "IMU": return []
        p = next(p for p in self.profiles if p["key"] == primary)
        chosen = [p]
        if mode == MODES[0]:
            chosen.append(next(p for p in self.profiles if p["key"] == color and p["kind"] == "color"))
        if mode == MODES[1]:
            for i in (1, 2):
                chosen.append(next(p for p in self.profiles if p["kind"] == "infrared" and p["index"] == i
                                   and (p["width"], p["height"], p["fps"]) ==
                                   (chosen[0]["width"], chosen[0]["height"], chosen[0]["fps"]) and p["format"] == "y8"))
        return chosen

    def make_filters(self):
        self.align = self.rs.align(self.rs.stream.color)
        self.filters = [self.rs.spatial_filter(), self.rs.temporal_filter(), self.rs.hole_filling_filter()]

    def start_camera(self, mode, primary, color, record=False, playback="", imu=True):
        if self.active: raise RuntimeError("Ja esta capturando")
        if playback and self.original: self.stop_camera()
        if self.simulated:
            self.simulated_mode = mode
            self.simulated_imu = imu or mode == "IMU"; self.motion.reset()
            self.active = True; self.stats = {}; self.started = time.monotonic()
            self.note("state", "SIMULACAO em execucao; sem USB/gravacao bag"); return
        if self.rs is None:
            if playback:
                rs = load_sdk()
                self.rs = rs; self.context = rs.context()
            else: raise RuntimeError("Use BUSCAR primeiro")
        rs = self.rs; config = rs.config()
        if playback:
            path = Path(playback).resolve()
            if not path.is_file() or path.suffix != ".bag": raise ValueError("Arquivo .bag invalido")
            config.enable_device_from_file(str(path), repeat_playback=False)
        else:
            config.enable_device(self.selection)
            for p in self.choose(mode, primary, color):
                config.enable_stream(p["sdk"].stream_type(), p["index"], p["width"], p["height"],
                                     p["sdk"].format(), p["fps"])
            if imu or mode == "IMU":
                for kind, preferred in (("accel", 63), ("gyro", 200)):
                    choices = [p for p in self.motion_profiles if p["kind"] == kind]
                    if not choices:
                        raise RuntimeError(f"{kind} nao anunciado: desmarque IMU para usar video")
                    p = min(choices, key=lambda p: abs(p["fps"]-preferred))
                    config.enable_stream(p["sdk"].stream_type(), p["index"], p["sdk"].format(), p["fps"])
            if record:
                self.record_dir = new_session(self.output)
                config.enable_record_to_file(str(self.record_dir / "sessao.bag"))
        pipe = rs.pipeline(self.context)
        try:
            self.motion.reset(); self.video_queue_drops = 0
            self.playback_started = False
            self.accept_frames = True
            profile = pipe.start(config, self.on_frame)
            self.pipe, self.profile = pipe, profile
            self.replay = bool(playback); self.recording = record and not self.replay
            self.stream_device = profile.get_device()
            self.scale = self.stream_device.first_depth_sensor().get_depth_scale() if any(
                p.stream_type() == rs.stream.depth for p in profile.get_streams()) else .001
            self.make_filters(); self.stats = {}; self.latest = self.frames = None; self.history.clear()
            self.last_frame = self.started = time.monotonic(); self.active = True
            profiles = list(profile.get_streams())
            self.has_video = any(p.is_video_stream_profile() for p in profiles)
            self.session_info = {"streams": [str(p) for p in profiles], "depth_scale_m": self.scale,
                                 "playback": playback, "extrinsics": []}
            self.session_info["stream_device"] = {
                n: self.stream_device.get_info(v) for n, v in members(rs.camera_info)
                if self.stream_device.supports(v)}
            for a in profiles:
                for b in profiles:
                    try:
                        e = a.get_extrinsics_to(b)
                        self.session_info["extrinsics"].append(dict(source=str(a), target=str(b),
                                                                     rotation=list(e.rotation), translation_m=list(e.translation)))
                    except RuntimeError: pass
            if self.recording:
                self.write_json(self.record_dir / "inventario.json", self.session_info)
                self.motion_log = (self.record_dir/"imu.csv").open("w", newline="", encoding="utf-8")
                csv.writer(self.motion_log).writerow(("stream", "frame", "sensor_timestamp_ms", "domain",
                                                    "arrival_monotonic_s", "x", "y", "z", "units"))
            self.note("state", "REPLAY (sem USB)" if self.replay else "Capturando" + (" + BAG" if record else ""))
        except Exception:
            self.accept_frames = False
            try: pipe.stop()
            except RuntimeError: pass
            self.pipe = None; self.active = False
            raise

    def stop_camera(self):
        errors = []
        self.accept_frames = False
        # Restaurar opcoes enquanto sensor ainda esta aberto; sempre tentar stop.
        ordered = sorted(self.original.items(), key=lambda item: "enable_auto" in enum_symbol(item[0][1]))
        for (si, opt), value in ordered:
            try: self.sensors[si].set_option(opt, value)
            except Exception as exc: errors.append(f"Restauracao {opt}: {exc}")
        self.original.clear()
        if self.pipe:
            try: self.pipe.stop()
            except Exception as exc: errors.append(f"Liberacao: {exc}")
        self.pipe = None; self.active = self.recording = self.replay = False
        # O indice do BAG e escrito quando o recorder perde a ultima referencia.
        # Guardar pipeline_profile/get_device apos stop mantinha o arquivo aberto.
        self.profile = None; self.stream_device = None
        self.depth_frame = None; self.intr = None
        try:
            self.flush_motion()
        except Exception as exc: errors.append(f"Log IMU: {exc}")
        finally:
            if self.motion_log:
                try: self.motion_log.close()
                except Exception as exc: errors.append(f"Fechamento CSV: {exc}")
            self.motion_log = None
        while not self.video_frames.empty():
            try: self.video_frames.get_nowait()
            except queue.Empty: break
        self.motion.reset()
        self.latest = self.frames = None
        self.history.clear()
        while not self.images.empty():
            try: self.images.get_nowait()
            except queue.Empty: break
        self.note("state", "Parado; camera liberada" + (" — falha de restauracao" if errors else ""))
        if errors: self.note("error", " | ".join(errors))

    def set_option(self, index, value):
        if self.replay or self.simulated: raise RuntimeError("Ajustes reais indisponiveis em replay/simulacao")
        entry = self.options[index]; sensor = self.sensors[entry["sensor"]]; opt = entry["sdk"]
        if not entry["writable"]: raise ValueError("Opcao somente leitura neste teste")
        key = (entry["sensor"], opt)
        # Exposicao/white balance manuais podem mudar a flag automatica. Guardar
        # tambem flags dependentes antes da escrita e restaura-las POR ULTIMO.
        for other in self.options:
            if other["sensor"] == entry["sensor"] and "enable_auto" in other.get("name", ""):
                other_key = (other["sensor"], other["sdk"])
                if other_key not in self.original:
                    self.original[other_key] = sensor.get_option(other["sdk"])
        if key not in self.original: self.original[key] = sensor.get_option(opt)
        value = quantize(value, entry["low"], entry["high"], entry["step"])
        sensor.set_option(opt, value); actual = sensor.get_option(opt); entry["value"] = actual
        self.note("option", (index, actual))

    def acquire(self):
        import numpy as np
        now = time.monotonic()
        if self.simulated:
            time.sleep(.05); h, w = 480, 640
            yy, xx = np.indices((h, w)); depth = (600+xx*3+yy).astype(np.uint16)
            depth[(xx+int(now*30)) % 100 < 4] = 0
            rgb = np.stack((xx % 256, yy % 256, (xx+yy) % 256), axis=-1).astype(np.uint8)
            images = {"RGB": rgb, "IR1": xx.astype(np.uint8), "IR2": yy.astype(np.uint8)}
            allowed = {MODES[0]: {"RGB"}, MODES[1]: {"IR1", "IR2"}, "Profundidade": set(),
                       "RGB": {"RGB"}, "IR1": {"IR1"}, "IR2": {"IR2"}, "IMU": set()}[self.simulated_mode]
            images = {k: v for k, v in images.items() if k in allowed}
            intr = dict(fx=600., fy=600., ppx=320., ppy=240., model="simulado", coeffs=[0]*5)
            self.intr = None; self.scale = .001; raw = depth.copy(); meta = {"SIMULADO": True}
            if self.simulated_mode in ("RGB", "IR1", "IR2", "IMU"): depth = raw = None; intr = None
            if self.simulated_imu:
                self.motion.push("accel", (0, -9.81, 0), now*1000, self.seq+1, "SIMULADO")
                self.motion.push("gyro", (0, .02*math.sin(now), 0), now*1000, self.seq+1, "SIMULADO")
            self.flush_motion()
        else:
            self.flush_motion()
            playback_finished = self.replay_finished()
            try: frames = self.video_frames.get_nowait()
            except queue.Empty: frames = None
            if not frames:
                if playback_finished:
                    self.stop_camera(); return
                motion = self.motion.snapshot()
                if not self.has_video:
                    latest = max((p["arrival"] for p in motion.values()), default=self.started)
                    if now-latest > 5: raise RuntimeError("Sem amostras IMU ha5s")
                    self.publish(dict(images={}, depth=None, raw=None, intrinsics=None, scale=self.scale,
                                      aligned=False, flags=dict(self.flags), metadata={}, time=now,
                                      stats={}, motion=motion))
                    return
                if now-self.last_frame > 5: raise RuntimeError("Sem quadros ha5s; USB desconectado/ocupado?")
                return
            self.last_frame = now; images = {}; meta = {}
            # Contar cada stream, antes do alinhamento, sem confundir FPS de GUI com camera.
            for f in frames:
                p = f.get_profile(); key = f"{p.stream_type()}:{p.stream_index()}"
                number = f.get_frame_number(); previous = self.stats.get(key)
                if previous and number == previous[0]: continue
                count, lost, start = (previous[1], previous[2], previous[3]) if previous else (0, 0, now)
                if previous and number > previous[0]: lost += max(0, number-previous[0]-1)
                self.stats[key] = (number, count+1, lost, start)
                md = {n: f.get_frame_metadata(v) for n, v in members(self.rs.frame_metadata_value)
                      if f.supports_frame_metadata(v)}
                meta[key] = dict(number=number, timestamp_ms=f.get_timestamp(),
                                 domain=str(f.get_frame_timestamp_domain()), metadata=md)
            raw_frame = frames.get_depth_frame()
            raw = np.asanyarray(raw_frame.get_data()).copy() if raw_frame else None
            if self.flags["align"] and raw_frame and frames.get_color_frame(): frames = self.align.process(frames)
            df = frames.get_depth_frame()
            if df:
                for name, filt in zip(("spatial", "temporal", "holes"), self.filters):
                    if self.flags[name]: df = filt.process(df).as_depth_frame()
                depth = np.asanyarray(df.get_data()).copy(); self.depth_frame = df
                self.intr = df.get_profile().as_video_stream_profile().get_intrinsics()
                intr = dict(fx=self.intr.fx, fy=self.intr.fy, ppx=self.intr.ppx, ppy=self.intr.ppy,
                            model=str(self.intr.model), coeffs=list(self.intr.coeffs))
            else: depth = None; intr = None; self.intr = None
            for name, f in (("RGB", frames.get_color_frame()), ("IR1", frames.get_infrared_frame(1)),
                            ("IR2", frames.get_infrared_frame(2))):
                if not f: continue
                image = np.asanyarray(f.get_data()).copy()
                if enum_symbol(f.get_profile().format()) == "bgr8": image = image[:, :, ::-1].copy()
                if image.dtype == np.uint16: image = (image/256).astype(np.uint8)
                images[name] = image
            self.frames = frames
        aligned = self.flags["align"] and "RGB" in images and depth is not None
        if depth is not None:
            z = depth.astype(float)*self.scale; t = np.clip(z/max(.25, self.range_m), 0, 1)
            heat = np.stack((255*(1-t), 255*(1-np.abs(2*t-1)), 255*t), axis=-1).astype(np.uint8)
            heat[depth == 0] = 0; images["Profundidade"] = heat
            if aligned and images["RGB"].shape[:2] == depth.shape:
                images["Sobreposto"] = ((images["RGB"].astype(float)+heat)/2).astype(np.uint8)
            if self.view == "Nuvem 3D": images["Nuvem 3D"] = cloud_preview(depth, self.scale, intr)
        packet = dict(images=images, depth=depth, raw=raw, intrinsics=intr, scale=self.scale,
                      aligned=aligned, flags=dict(self.flags), metadata=meta, time=now, seq=self.seq,
                      motion=self.motion.snapshot(),
                      stats={k: dict(fps=v[1]/max(.1, now-v[3]), gaps=v[2], frames=v[1]) for k, v in self.stats.items()})
        self.publish(packet)

    def replay_finished(self):
        if not self.replay: return False
        status = self.stream_device.as_playback().current_status()
        if status == self.rs.playback_status.playing:
            self.playback_started = True
        # Logo apos start, o SDK pode anunciar stopped antes de playing.
        # Nao confundir essa fase inicial com EOF do arquivo.
        return self.playback_started and status == self.rs.playback_status.stopped

    def publish(self, packet):
        self.seq += 1; packet["seq"] = self.seq; packet["video_queue_drops"] = self.video_queue_drops
        packet["imu_log_queue_drops"] = self.motion.dropped
        self.latest = packet
        # Guarda quadros recentes para medir o quadro clicado, nao outro mais novo.
        self.history.append((packet, getattr(self, "intr", None)))
        try: self.images.get_nowait()
        except queue.Empty: pass
        self.images.put_nowait(packet)

    def on_frame(self, frame):
        """Callback SDK: sem Tk, disco, filtros ou configuracao de sensores."""
        if not self.accept_frames: return
        try:
            if frame.is_motion_frame():
                mf = frame.as_motion_frame(); v = mf.get_motion_data()
                kind = enum_symbol(mf.get_profile().stream_type())
                self.motion.push(kind, (v.x, v.y, v.z), mf.get_timestamp(), mf.get_frame_number(),
                                 mf.get_frame_timestamp_domain())
            elif frame.is_frameset():
                frames = frame.as_frameset(); frames.keep()
                try: self.video_frames.put_nowait(frames)
                except queue.Full:
                    try: self.video_frames.get_nowait()
                    except queue.Empty: pass
                    self.video_queue_drops += 1
                    try: self.video_frames.put_nowait(frames)
                    except queue.Full: self.video_queue_drops += 1
        except Exception as exc:
            # Capturar uma falha evita excecoes escaparem da thread do SDK.
            if self.accept_frames:
                self.accept_frames = False; self.note("error", f"Callback: {exc}")

    def flush_motion(self):
        rows = self.motion.drain()
        if self.motion_log:
            writer = csv.writer(self.motion_log)
            for p in rows:
                writer.writerow((p["kind"], p["number"], p["timestamp_ms"], p["domain"], p["arrival"],
                                 *p["xyz"], "m/s2" if p["kind"] == "accel" else "rad/s"))
            self.motion_log.flush()

    def measure(self, seq, x, y):
        found = next(((p, i) for p, i in self.history if p["seq"] == seq), None)
        p, intr = found if found else (None, None)
        if not p or time.monotonic()-p["time"] > .75 or p["depth"] is None:
            self.note("measurement", "Sem profundidade recente"); return
        result = measure_depth(p["depth"], x, y, p["scale"], p["intrinsics"])
        if result is None: self.note("measurement", "Sem retorno valido nesta regiao"); return
        z = result["z_m"]
        if self.simulated:
            i = p["intrinsics"]; xyz = [(x-i["ppx"])*z/i["fx"], (y-i["ppy"])*z/i["fy"], z]
        else: xyz = self.rs.rs2_deproject_pixel_to_point(intr, [x, y], z)
        result.update(xyz_m=xyz, range_m=math.sqrt(sum(v*v for v in xyz)))
        label = " filtrada" if any(p["flags"][k] for k in ("spatial", "temporal", "holes")) else ""
        self.note("measurement", f"Z={z:.3f}m{label} | 3D={result['range_m']:.3f}m | validos {result['valid']}/{result['total']}")

    def write_json(self, path, extra):
        clean = [{k: v for k, v in p.items() if k != "sdk"} for p in self.profiles]
        path.write_text(json.dumps(dict(inventory=self.inventory, profiles=clean, data=extra),
                                   ensure_ascii=False, indent=2), encoding="utf-8")

    def save(self, kind):
        import numpy as np
        if kind == "inventory":
            dest = new_session(self.output); self.write_json(dest/"inventario.json", self.inventory)
        else:
            p = self.latest
            if not p or time.monotonic()-p["time"] > .75: raise RuntimeError("Sem quadro recente")
            dest = new_session(self.output)
            if kind == "ply":
                if self.simulated or not self.frames or p["depth"] is None:
                    raise RuntimeError("PLY requer camera/replay real com profundidade")
                pc = self.rs.pointcloud(); color = self.frames.get_color_frame()
                if color: pc.map_to(color)
                points = pc.calculate(self.depth_frame)
                if color: points.export_to_ply(str(dest/"nuvem.ply"), color)
                else:
                    # Binding export_to_ply exige textura; sem RGB, escrever XYZ
                    # diretamente dos vertices deprojetados pelo SDK, em metros.
                    vertices = np.asanyarray(points.get_vertices()).view(np.float32).reshape(-1, 3)
                    vertices = vertices[np.isfinite(vertices).all(axis=1) & (vertices[:, 2] > 0)]
                    header = (f"ply\nformat ascii 1.0\nelement vertex {len(vertices)}\n"
                              "property float x\nproperty float y\nproperty float z\nend_header")
                    np.savetxt(dest/"nuvem.ply", vertices, header=header, comments="", fmt="%.6f")
            else:
                from PIL import Image
                for name, arr in p["images"].items(): Image.fromarray(arr).save(dest/(name.replace(" ", "_")+".png"))
                if p["raw"] is not None: np.save(dest/"profundidade_bruta.npy", p["raw"])
                if p["depth"] is not None: np.save(dest/"profundidade_processada.npy", p["depth"])
            metadata = {k: v for k, v in p.items() if k not in ("images", "raw", "depth")}
            metadata["session"] = getattr(self, "session_info", {"simulated": self.simulated})
            metadata["saved_at"] = datetime.now().astimezone().isoformat()
            self.write_json(dest/"metadados.json", metadata)
        self.note("saved", f"Salvo: {dest.name}")


def cloud_preview(depth, scale, intr):
    """Vista 3D ortografica aproximada; PLY usa deprojecao exata do SDK."""
    import numpy as np
    canvas = np.zeros((300, 500, 3), dtype=np.uint8)
    yy, xx = np.indices(depth.shape); z = depth[::6, ::6]*scale
    x = (xx[::6, ::6]-intr["ppx"])*z/intr["fx"]
    y = (yy[::6, ::6]-intr["ppy"])*z/intr["fy"]
    valid = (z > 0) & (z < 6)
    u = (250+(x+.35*z)*60).astype(int); v = (240+(y-.45*z)*60).astype(int)
    valid &= (u >= 0) & (u < 500) & (v >= 0) & (v < 300)
    canvas[v[valid], u[valid]] = [0, 255, 160]
    return canvas


def show_instructions():
    print(INSTRUCTIONS)
    if os.name != "nt" and not (os.getenv("DISPLAY") or os.getenv("WAYLAND_DISPLAY")):
        print("SEM SESSAO GRAFICA: camera nao acessada."); return False
    try: root = tk.Tk()
    except tk.TclError as exc:
        print(f"Janela indisponivel; camera nao acessada: {exc}"); return False
    configurar_janela_touch(root); root.title("RealSense — instrucoes")
    accepted = [False]
    def finish(ok=False):
        accepted[0] = ok; root.destroy()
    bar = tk.Frame(root); bar.pack(side="bottom", fill="x", pady=(4,12))
    tk.Button(bar, text="CANCELAR", font=("Sans", -21), pady=7, command=finish).pack(side="left", padx=8)
    tk.Button(bar, text="ENTENDI — ABRIR TESTE", font=("Sans", -21), pady=7, command=lambda: finish(True)).pack(side="right", padx=8)
    area = criar_area_rolavel(root)
    tk.Label(area, text=INSTRUCTIONS, font=("Sans", -18), justify="left", wraplength=780).pack(padx=12, pady=10)
    root.protocol("WM_DELETE_WINDOW", finish); root.mainloop()
    return accepted[0]


class Application:
    def __init__(self, root, worker):
        self.root, self.worker = root, worker; self.closed = False
        self.packet = None; self.box = (0, 0, 0, 0); self.profiles = []; self.options = []
        configurar_janela_touch(root); root.title("RealSense D435i — teste")
        root.grid_columnconfigure(0, weight=1)
        root.grid_rowconfigure(1, weight=1, minsize=0)
        root.grid_rowconfigure(2, weight=0, minsize=64)
        self.status = tk.StringVar(value="SIMULACAO — SEM USB" if worker.simulated else "Buscando camera; captura ainda parada")
        header = tk.Frame(root); header.grid(row=0, column=0, sticky="ew")
        if worker.simulated:
            tk.Label(header, text="SIMULADO", fg="red", font=("Sans", -17, "bold")).pack(side="left", padx=4)
        tk.Label(header, textvariable=self.status, font=("Sans", -17), anchor="w",
                 height=2, wraplength=710 if worker.simulated else 820).pack(side="left", fill="x", expand=True, padx=6)
        self.footer = footer = tk.Frame(root)
        footer.grid(row=2, column=0, sticky="ew", padx=6, pady=(4,12))
        footer.grid_rowconfigure(0, minsize=48)
        self.footer_buttons = {}
        for col, (name, action) in enumerate((("PARAR", lambda: worker.send("stop")), ("FECHAR", self.close))):
            footer.grid_columnconfigure(col, weight=1, uniform="commands")
            button = self.button(footer, name, action)
            button.grid(row=0, column=col, sticky="nsew", padx=4)
            self.footer_buttons[name] = button
        style = ttk.Style(root); style.configure("D435.TNotebook.Tab", font=("Sans", -18), padding=(8, 5))
        self.book = ttk.Notebook(root, style="D435.TNotebook"); self.book.grid(row=1, column=0, sticky="nsew")
        self.pages = []
        for name in ("Camera", "Ao vivo", "Ajustes", "Diagnostico", "Arquivos", "IMU"):
            page = tk.Frame(self.book); self.book.add(page, text=name); self.pages.append(page)
        self.build_camera(); self.build_live(); self.build_options(); self.build_diagnostics(); self.build_files(); self.build_imu()
        root.protocol("WM_DELETE_WINDOW", self.close); root.bind("<Escape>", lambda e: self.close())
        for sig in (signal.SIGINT, signal.SIGTERM): signal.signal(sig, lambda *_: root.after(0, self.close))
        self.job = root.after(60, self.poll)

    @staticmethod
    def button(parent, text, command):
        return tk.Button(parent, text=text, command=command, font=("Sans", -20), pady=6)

    @staticmethod
    def combo(parent, variable, values=(), width=25):
        widget = ttk.Combobox(parent, textvariable=variable, values=values, state="readonly", width=width, font=("Sans", -18))
        widget.option_add("*TCombobox*Listbox.font", ("Sans", -18)); return widget

    def build_camera(self):
        page = self.pages[0]; self.device = tk.StringVar(); self.mode = tk.StringVar(value=MODES[0])
        self.primary = tk.StringVar(); self.color = tk.StringVar(); self.record = tk.BooleanVar()
        self.imu_enabled = tk.BooleanVar(value=True)
        line = tk.Frame(page); line.pack(fill="x", padx=8, pady=5)
        self.button(line, "Buscar novamente", lambda: self.worker.send("scan", serial=self.device.get().split(" | ")[0])).pack(side="left")
        self.devices = self.combo(line, self.device, width=25); self.devices.pack(side="left", padx=6, fill="x", expand=True)
        self.devices.bind("<<ComboboxSelected>>", lambda e: self.worker.send("scan", serial=self.device.get().split(" | ")[0]))
        for label, var, attr, values in (("Modo", self.mode, "modes", MODES), ("Perfil", self.primary, "primary_box", ()),
                                         ("RGB", self.color, "color_box", ())):
            row = tk.Frame(page); row.pack(fill="x", padx=8, pady=4)
            tk.Label(row, text=label, font=("Sans", -20), width=6, anchor="w").pack(side="left")
            widget = self.combo(row, var, values); widget.pack(side="left", fill="x", expand=True); setattr(self, attr, widget)
        self.modes.bind("<<ComboboxSelected>>", lambda e: self.refresh_profiles())
        row = tk.Frame(page); row.pack(fill="x", padx=8, pady=8)
        tk.Checkbutton(row, text="Gravar BAG ao iniciar", variable=self.record, font=("Sans", -19)).pack(side="left")
        tk.Checkbutton(row, text="IMU", variable=self.imu_enabled, font=("Sans", -19)).pack(side="left", padx=12)
        self.start_button = self.button(row, "INICIAR", self.start); self.start_button.pack(side="right")
        tk.Label(page, text="Pare antes de trocar camera/perfis. USB2 pode limitar combinacoes.\nA aba Ao vivo muda apenas a visualizacao; nao ativa streams ausentes.",
                 font=("Sans", -18), justify="left", wraplength=800).pack(anchor="w", padx=8)

    def refresh_profiles(self):
        if self.mode.get() == "IMU":
            self.primary_box["values"] = ["Perfis IMU automaticos"]
            self.primary.set("Perfis IMU automaticos"); self.imu_enabled.set(True)
            return
        mode = self.mode.get(); kind = "color" if mode == "RGB" else "infrared" if mode in ("IR1", "IR2") else "depth"
        candidates = [p for p in self.profiles if p["kind"] == kind and
                      (kind != "infrared" or p["index"] == int(mode[-1]))]
        candidates.sort(key=lambda p: (abs(p["width"]-640)+abs(p["height"]-480), abs(p["fps"]-30), p["key"]))
        keys = list(dict.fromkeys(p["key"] for p in candidates)); self.primary_box["values"] = keys
        self.primary.set(keys[0] if keys else "Indisponivel")
        colors = [p for p in self.profiles if p["kind"] == "color"]
        colors.sort(key=lambda p: (abs(p["width"]-640)+abs(p["height"]-480), abs(p["fps"]-30)))
        keys = list(dict.fromkeys(p["key"] for p in colors)); self.color_box["values"] = keys
        self.color.set(keys[0] if keys else "Indisponivel")

    def start(self, playback=""):
        self.worker.send("start", mode=self.mode.get(), primary=self.primary.get(), color=self.color.get(),
                         record=self.record.get(), playback=playback, imu=self.imu_enabled.get())

    def build_live(self):
        page = self.pages[1]; row = tk.Frame(page); row.pack(fill="x")
        self.view = tk.StringVar(value="RGB"); box = self.combo(row, self.view, VIEWS, 15); box.pack(side="left", padx=4)
        box.bind("<<ComboboxSelected>>", lambda e: self.settings())
        self.flags = {}
        for name, label in (("align", "Alinhar"), ("spatial", "Espacial"), ("temporal", "Temporal"), ("holes", "Preencher")):
            self.flags[name] = tk.BooleanVar(value=name == "align")
            tk.Checkbutton(row, text=label, variable=self.flags[name], command=self.settings, font=("Sans", -16)).pack(side="left")
        self.range_m = 3.; self.range_label = tk.StringVar(value="Cor: 3.0m")
        self.measurement = tk.StringVar(value="Toque para medir; Z nao e distancia euclidiana")
        bar = tk.Frame(page); bar.pack(side="bottom", fill="x")
        minus = self.button(bar, "−", lambda: self.change_range(-.5)); minus.configure(width=3); minus.pack(side="left")
        tk.Label(bar, textvariable=self.range_label, font=("Sans", -17)).pack(side="left")
        plus = self.button(bar, "+", lambda: self.change_range(.5)); plus.configure(width=3); plus.pack(side="left")
        tk.Label(bar, textvariable=self.measurement, font=("Sans", -17), wraplength=575, height=2).pack(side="left", fill="x", expand=True)
        self.canvas = tk.Canvas(page, bg="black", highlightthickness=0, height=220)
        self.canvas.pack(fill="both", expand=True); self.canvas.bind("<Button-1>", self.measure)

    def settings(self):
        self.worker.send("settings", view=self.view.get(), range_m=self.range_m,
                         **{k: v.get() for k, v in self.flags.items()})

    def change_range(self, delta):
        self.range_m = min(20., max(.5, self.range_m+delta)); self.range_label.set(f"Cor: {self.range_m:.1f}m"); self.settings()

    def build_options(self):
        page = self.pages[2]; self.opt_name = tk.StringVar(); self.opt_value = tk.DoubleVar()
        self.opt_box = self.combo(page, self.opt_name); self.opt_box.pack(fill="x", padx=8, pady=8)
        self.opt_box.bind("<<ComboboxSelected>>", lambda e: self.select_option())
        self.opt_text = tk.StringVar(value="BUSCAR enumera opcoes; somente ajustes reversiveis podem ser escritos.")
        tk.Label(page, textvariable=self.opt_text, font=("Sans", -19), wraplength=800, justify="left", height=3, anchor="w").pack(padx=8, fill="x")
        self.slider = tk.Scale(page, variable=self.opt_value, orient="horizontal", from_=0, to=1,
                               font=("Sans", -18), width=26, sliderlength=38, state="disabled")
        self.slider.pack(fill="x", padx=16, pady=8); excluir_widget_do_gesto_saida(self.slider)
        buttons = tk.Frame(page); buttons.pack(pady=5)
        self.button(buttons, "LER VALOR", lambda: self.worker.send("read_option", index=self.opt_box.current())).pack(side="left", padx=8)
        self.apply = self.button(buttons, "APLICAR VALOR", self.apply_option); self.apply.pack(side="left", padx=8)
        self.apply.configure(state="disabled")
        tk.Label(page, text="Opcoes alteradas sao restauradas ao PARAR/FECHAR.\nSem alteracao de firmware/calibracao interna. Replay nao aceita ajustes.",
                 font=("Sans", -18), wraplength=800).pack(padx=8)

    def select_option(self):
        idx = self.opt_box.current()
        if idx < 0: return
        p = self.options[idx]; writable = p["writable"]
        self.opt_text.set(f"{p['description']}\nAtual={p['value']:g}; faixa {p['low']:g}..{p['high']:g}; passo {p['step']:g}"+
                          ("" if writable else " — somente leitura neste teste"))
        self.slider.configure(from_=p["low"], to=p["high"], resolution=p["step"] or .001,
                              state="normal" if writable else "disabled")
        self.opt_value.set(p["value"]); self.apply.configure(state="normal" if writable else "disabled")

    def apply_option(self):
        self.worker.send("option", index=self.opt_box.current(), value=self.opt_value.get())

    def build_diagnostics(self):
        page = self.pages[3]; self.diag = tk.StringVar(value="Sem inventario. Clique BUSCAR na aba Camera.")
        self.button(page, "SALVAR INVENTARIO JSON", lambda: self.worker.send("save", kind="inventory")).pack(side="bottom", pady=4)
        tk.Label(page, textvariable=self.diag, justify="left", anchor="nw", font=("Sans", -18), wraplength=810).pack(fill="both", expand=True, padx=8, pady=4)

    def build_files(self):
        page = self.pages[4]; row = tk.Frame(page); row.pack(fill="x", padx=8, pady=10)
        self.button(row, "CAPTURAR PNG + NPY", lambda: self.worker.send("save", kind="snapshot")).pack(side="left")
        self.button(row, "EXPORTAR PLY", lambda: self.worker.send("save", kind="ply")).pack(side="right")
        self.bag = tk.StringVar(); self.bag_box = self.combo(page, self.bag); self.bag_box.pack(fill="x", padx=8, pady=8)
        row = tk.Frame(page); row.pack(fill="x", padx=8)
        self.button(row, "ATUALIZAR LISTA", self.refresh_bags).pack(side="left")
        self.button(row, "REPLAY BAG", self.playback).pack(side="right")
        tk.Label(page, text="Arquivos em capturas_realsense/ ao lado do programa.\nGravar BAG: marque na aba Camera ANTES de iniciar.\nPARAR finaliza gravacao; replay termina no fim do arquivo.\nNPY guarda unidades brutas: multiplique por depth_scale_m no JSON.\nPLY em metros; nuvem sem RGB pode ser exportada sem textura.",
                 font=("Sans", -18), wraplength=800, justify="left").pack(padx=8, pady=8)
        self.refresh_bags()

    def build_imu(self):
        page = self.pages[5]
        self.accel_text = tk.StringVar(value="Sem amostras")
        self.gyro_text = tk.StringVar(value="Sem amostras")
        self.imu_details = tk.StringVar(value="Marque IMU na aba Camera antes de INICIAR")
        for title, variable in (("ACELERACAO XYZ (m/s2; inclui gravidade)", self.accel_text),
                                ("GIROSCOPIO XYZ (rad/s)", self.gyro_text)):
            tk.Label(page, text=title, font=("Sans", -20, "bold")).pack(anchor="w", padx=10, pady=(8, 0))
            tk.Label(page, textvariable=variable, font=("Sans", -27), anchor="w").pack(fill="x", padx=10)
        tk.Label(page, textvariable=self.imu_details, font=("Sans", -18), justify="left", wraplength=805).pack(fill="x", padx=10, pady=10)
        tk.Label(page, text="Eixos da camera. Dados brutos, sem bussola ou orientacao absoluta.\nNao altera nem substitui o BNO055. BAG+IMU tambem grava imu.csv.",
                 font=("Sans", -18), justify="left", wraplength=805).pack(anchor="w", padx=10)

    def render_motion(self):
        motion = self.packet.get("motion", {}) if self.packet else {}
        now = time.monotonic(); lines = []
        for kind, label, target in (("accel", "ACC", self.accel_text), ("gyro", "GYR", self.gyro_text)):
            p = motion.get(kind)
            if not p or now-p["arrival"] > .75:
                target.set("Sem amostra recente"); lines.append(f"{label}: indisponivel/parado"); continue
            xyz = p["xyz"]; target.set("    ".join(f"{axis}={value:+.3f}" for axis, value in zip("XYZ", xyz)))
            norm = math.sqrt(sum(v*v for v in xyz))
            if kind == "gyro": norm = math.degrees(norm)
            rate = p["count"]/max(.1, now-p["first"])
            lines.append(f"{label}: norma={norm:.3f}{'m/s2' if kind == 'accel' else 'graus/s'} | {rate:.1f}Hz | "
                         f"lacunas={p['gaps']} | idade={(now-p['arrival'])*1000:.0f}ms")
        self.imu_details.set("\n".join(lines))

    def refresh_bags(self):
        self.bags = sorted(self.worker.output.glob("*/*.bag"), reverse=True)
        self.bag_box["values"] = [str(p.relative_to(self.worker.output)) for p in self.bags]
        self.bag.set(str(self.bags[0].relative_to(self.worker.output)) if self.bags else "Nenhuma gravacao")

    def playback(self):
        idx = self.bag_box.current()
        if idx < 0: self.status.set("Nenhum BAG selecionado"); return
        self.start(str(self.bags[idx]))

    def measure(self, event):
        p = self.packet; view = self.view.get()
        if not p or time.monotonic()-p["time"] > .75 or p["depth"] is None:
            self.measurement.set("Sem profundidade recente"); return
        if view not in ("Profundidade", "Sobreposto", "RGB") or (view == "RGB" and not p["aligned"]):
            self.measurement.set("Use Profundidade ou RGB alinhado"); return
        if view not in p["images"]: return
        if getattr(self, "drawn", None) != (p["seq"], view): return
        pixel = pixel_from_canvas(event.x, event.y, self.box, p["images"][view].shape)
        if pixel: self.worker.send("measure", seq=p["seq"], x=pixel[0], y=pixel[1])

    def render(self):
        from PIL import Image, ImageTk
        self.canvas.delete("all"); self.box = (0, 0, 0, 0)
        p = self.packet; view = self.view.get()
        if not p or time.monotonic()-p["time"] > .75:
            self.measurement.set("Sem profundidade recente")
            self.canvas.create_text(10, 20, text="SEM QUADRO RECENTE", fill="red", anchor="nw", font=("Sans", -23)); return
        if view not in p["images"]:
            self.canvas.create_text(10, 20, text="Stream indisponivel neste modo", fill="white", anchor="nw", font=("Sans", -23)); return
        im = Image.fromarray(p["images"][view]); w, h = im.size
        factor = min(max(1, self.canvas.winfo_width())/w, max(1, self.canvas.winfo_height())/h)
        nw, nh = max(1, int(w*factor)), max(1, int(h*factor))
        x, y = (self.canvas.winfo_width()-nw)//2, (self.canvas.winfo_height()-nh)//2
        self.photo = ImageTk.PhotoImage(im.resize((nw, nh))); self.canvas.create_image(x, y, image=self.photo, anchor="nw")
        self.box = (x, y, nw, nh); self.drawn = (p["seq"], view)
        self.canvas.create_text(x+5, y+5, text=view+(" — 3D aproximada" if view == "Nuvem 3D" else ""),
                                fill="white", anchor="nw", font=("Sans", -17))

    def poll(self):
        if self.closed: return
        for _ in range(20):
            try: kind, data = self.worker.messages.get_nowait()
            except queue.Empty: break
            if kind == "devices":
                values = [f"{serial} | {name}" for serial, name in data]; self.devices["values"] = values
                if self.device.get() not in values: self.device.set(values[0] if values else "Nenhuma camera")
            elif kind == "inventory":
                inv, self.profiles, self.options = data; self.inventory = inv; self.refresh_profiles()
                self.imu_enabled.set(bool(inv.get("motion_profiles")))
                self.opt_box["values"] = [f"{p['sensor_name']} / {p['name']}" for p in self.options]
                if self.options: self.opt_box.current(0); self.select_option()
                device = inv.get("device", inv)
                info = "\n".join(f"{k}: {v}" for k, v in device.items() if k in
                                 ("name", "serial_number", "firmware_version", "usb_type_descriptor", "usb"))
                motion = "ANUNCIADOS (ver JSON)" if inv.get("motion_streams") else "Nao anunciados"
                self.diag_base = f"{info}\nPerfis video: {len(self.profiles)} | Opcoes: {len(self.options)}\nStreams nao-video: {motion}\nInventario completo: botao abaixo.\n"
                self.diag.set(self.diag_base); self.status.set("Inventario pronto; selecione perfil e INICIAR")
            elif kind == "option":
                idx, value = data; self.options[idx]["value"] = value; self.select_option()
            elif kind == "measurement": self.measurement.set(data)
            else:
                self.status.set(str(data)[:180]); print(f"{kind}: {data}", flush=True)
                if kind == "state" and (str(data).startswith(("Capturando", "REPLAY", "SIMULACAO"))):
                    self.book.select(5 if self.mode.get() == "IMU" else 1); self.start_button.configure(state="disabled")
                if kind == "state" and str(data).startswith("Parado"):
                    self.packet = None; self.measurement.set("Sem profundidade recente")
                    self.start_button.configure(state="normal"); self.refresh_bags()
        try: self.packet = self.worker.images.get_nowait()
        except queue.Empty: pass
        if self.packet and self.packet["stats"]:
            lines = [f"{k}: {v['fps']:.1f}fps | lacunas {v['gaps']} | quadros {v['frames']}" for k, v in self.packet["stats"].items()]
            self.diag.set(getattr(self, "diag_base", "")+"\n".join(lines))
        if self.book.index(self.book.select()) == 1: self.render()
        self.render_motion()
        self.job = self.root.after(80, self.poll)

    def close(self):
        if self.closed: return
        self.closed = True; self.root.after_cancel(self.job)
        self.status.set("Liberando camera / finalizando gravacao...")
        self.worker.quit.set()
        self.wait_closed()

    def wait_closed(self):
        if self.worker.is_alive(): self.root.after(80, self.wait_closed); return
        # Exibir no terminal qualquer falha de restauracao/liberacao durante saida.
        while not self.worker.messages.empty():
            kind, data = self.worker.messages.get_nowait(); print(f"{kind}: {data}", flush=True)
        self.root.destroy()


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--simular", action="store_true", help="Imagens sinteticas; nao abre SDK/USB")
    args = parser.parse_args(argv)
    if not show_instructions(): return 0
    try:
        import numpy
        from PIL import Image, ImageTk
    except ImportError as exc:
        text = f"Biblioteca ausente: {exc}. Necessarios numpy e Pillow.\nNenhuma camera acessada."
        print(text)
        from tkinter import messagebox
        warning = tk.Tk(); warning.withdraw(); messagebox.showerror("Dependencia ausente", text, parent=warning)
        warning.destroy(); return 1
    root = tk.Tk(); worker = CameraWorker(args.simular); app = Application(root, worker)
    worker.start()
    # Enumerar no worker apos o aceite; nao inicia streams nem bloqueia a GUI.
    worker.send("scan")
    root.mainloop(); worker.quit.set(); worker.join(timeout=3)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
