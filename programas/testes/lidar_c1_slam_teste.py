#!/usr/bin/env python3
"""SLAM 2D experimental para o SLAMTEC RPLIDAR C1.

Status epistemico:
  IMPLEMENTADO: alinhamento robusto com submapa local, trajetória e ocupação.
  FUSAO EXPERIMENTAL: Hall e BNO055 auxiliam a previsao/verificacao do ICP.
  PENDENTE: validar precisão e deriva com o carrinho em movimento.
  LIMITAÇÃO: sem fechamento de loop; Hall nao mede sentido e a montagem precisa de validacao.
"""

from __future__ import annotations

if __name__ == "__main__":
    import sys as _sys_sim
    if any(a in ("-simulacao", "--simulacao", "--simular") for a in _sys_sim.argv[1:]):
        from _simulacao_local import preparar_execucao
        preparar_execucao(__file__)


import argparse
import csv
import gzip
import json
import math
import queue
import signal
import threading
import time
from collections import Counter, defaultdict
from datetime import datetime
from pathlib import Path
import tkinter as tk
from tkinter import messagebox, ttk

import numpy as np

from _display_ui import configurar_janela_touch, criar_area_rolavel, criar_area_operacional
from lidar_c1_mapa_teste import RPLidarSerial, detect_port, Measurement
from _lidar_slam import (SlamState as ImprovedSlamState,
                         icp_current_to_previous as improved_icp)
from _slam_sensors import SensorHub


DEFAULT_FUSION_OPTIONS = dict(mm_per_pulse=17.756828042029266, bno_sign=-1,
                              forward_deg=0.0, lidar_x_mm=0.0, lidar_y_mm=0.0,
                              bno_min_cal=2)


CELL_MM = 50
MIN_RANGE_MM = 100.0
MAX_RANGE_MM = 8_000.0
VOXEL_MM = 60.0
MAX_ICP_POINTS = 180
MAX_CORRESPONDENCE_MM = 450.0
MAX_STEP_MM = 300.0
MAX_STEP_DEG = 18.0
MIN_INLIERS = 30


def scan_to_points(scan) -> np.ndarray:
    """Converte medições polares em pontos x-esquerda/y-frente, com redução."""
    raw = []
    for point in scan:
        if MIN_RANGE_MM <= point.distance_mm <= MAX_RANGE_MM:
            angle = math.radians(point.angle_deg)
            raw.append((point.distance_mm * math.sin(angle),
                        point.distance_mm * math.cos(angle)))
    if not raw:
        return np.empty((0, 2), dtype=np.float64)
    points = np.asarray(raw, dtype=np.float64)
    cells = np.floor(points / VOXEL_MM).astype(np.int32)
    _, selected = np.unique(cells, axis=0, return_index=True)
    points = points[np.sort(selected)]
    if len(points) > MAX_ICP_POINTS:
        points = points[np.linspace(0, len(points) - 1, MAX_ICP_POINTS, dtype=int)]
    return points


def rigid_transform(source: np.ndarray, target: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Retorna R,t que minimizam target ~= source @ R.T + t."""
    source_center = source.mean(axis=0)
    target_center = target.mean(axis=0)
    covariance = (source - source_center).T @ (target - target_center)
    u, _s, vt = np.linalg.svd(covariance)
    rotation = vt.T @ u.T
    if np.linalg.det(rotation) < 0:
        vt[-1, :] *= -1
        rotation = vt.T @ u.T
    translation = target_center - source_center @ rotation.T
    return rotation, translation


def icp_current_to_previous(current: np.ndarray, previous: np.ndarray):
    """Estima a transformação previous<-current por ICP ponto-a-ponto."""
    if len(current) < MIN_INLIERS or len(previous) < MIN_INLIERS:
        return None
    transformed = current.copy()
    total_r = np.eye(2)
    total_t = np.zeros(2)
    inliers = 0
    rmse = float("inf")
    for _ in range(10):
        delta = transformed[:, None, :] - previous[None, :, :]
        distance2 = np.einsum("ijk,ijk->ij", delta, delta)
        nearest = np.argmin(distance2, axis=1)
        distances = np.sqrt(distance2[np.arange(len(transformed)), nearest])
        mask = distances < MAX_CORRESPONDENCE_MM
        inliers = int(mask.sum())
        if inliers < MIN_INLIERS:
            return None
        rotation, translation = rigid_transform(transformed[mask], previous[nearest[mask]])
        transformed = transformed @ rotation.T + translation
        total_t = total_t @ rotation.T + translation
        total_r = rotation @ total_r
        rmse = float(np.sqrt(np.mean(distances[mask] ** 2)))
        if np.linalg.norm(translation) < 0.4 and abs(math.atan2(rotation[1, 0], rotation[0, 0])) < 0.0005:
            break
    angle_deg = math.degrees(math.atan2(total_r[1, 0], total_r[0, 0]))
    if np.linalg.norm(total_t) > MAX_STEP_MM or abs(angle_deg) > MAX_STEP_DEG or rmse > 240:
        return None
    if np.linalg.norm(total_t) < 2.0 and abs(angle_deg) < 0.05:
        total_t[:] = 0
        total_r = np.eye(2)
    return total_r, total_t, rmse, inliers


def pose_matrix(rotation: np.ndarray, translation: np.ndarray) -> np.ndarray:
    matrix = np.eye(3)
    matrix[:2, :2] = rotation
    matrix[:2, 2] = translation
    return matrix


def transform_points(points: np.ndarray, pose: np.ndarray) -> np.ndarray:
    return points @ pose[:2, :2].T + pose[:2, 2]


def bresenham(x0: int, y0: int, x1: int, y1: int):
    dx, sx = abs(x1 - x0), 1 if x0 < x1 else -1
    dy, sy = -abs(y1 - y0), 1 if y0 < y1 else -1
    error = dx + dy
    while True:
        yield x0, y0
        if x0 == x1 and y0 == y1:
            break
        twice = 2 * error
        if twice >= dy:
            error += dy
            x0 += sx
        if twice <= dx:
            error += dx
            y0 += sy


class LegacySlamState:
    """Baseline anterior preservado apenas para comparações offline."""
    def __init__(self):
        self.reset()

    def reset(self):
        self.pose = np.eye(3)
        self.previous = None
        self.current_global = np.empty((0, 2))
        self.occupancy = defaultdict(int)
        self.trajectory = [(0.0, 0.0)]
        self.accepted = 0
        self.rejected = 0
        self.rmse = 0.0
        self.inliers = 0

    def update(self, scan) -> bool:
        current = scan_to_points(scan)
        if len(current) < MIN_INLIERS:
            self.rejected += 1
            return False
        if self.previous is not None:
            estimate = icp_current_to_previous(current, self.previous)
            if estimate is None:
                self.rejected += 1
                return False
            rotation, translation, self.rmse, self.inliers = estimate
            self.pose = self.pose @ pose_matrix(rotation, translation)
        self.previous = current
        self.current_global = transform_points(current, self.pose)
        self.accepted += 1
        robot = self.pose[:2, 2]
        self.trajectory.append((float(robot[0]), float(robot[1])))
        rx, ry = np.rint(robot / CELL_MM).astype(int)
        for endpoint in self.current_global[::3]:
            ex, ey = np.rint(endpoint / CELL_MM).astype(int)
            ray = list(bresenham(rx, ry, ex, ey))
            for cell in ray[:-1]:
                self.occupancy[cell] = max(-8, self.occupancy[cell] - 1)
            self.occupancy[(ex, ey)] = min(20, self.occupancy[(ex, ey)] + 4)
        return True

    @property
    def xyt(self):
        return (float(self.pose[0, 2]), float(self.pose[1, 2]),
                math.degrees(math.atan2(self.pose[1, 0], self.pose[0, 0])))


class SlamApp:
    def __init__(self, root: tk.Tk, port: str, fusion_options=None, sensor_options=None,
                 fusion_enabled=True):
        self.root, self.port = root, port
        configurar_janela_touch(root)
        root.title("SLAM 2D experimental — RPLIDAR C1")
        root.configure(bg="#10161c")
        root.protocol("WM_DELETE_WINDOW", self.close)
        self.state = ImprovedSlamState()
        self.fusion_options = dict(DEFAULT_FUSION_OPTIONS)
        self.fusion_options.update(fusion_options or {})
        self.state.configure_fusion(**self.fusion_options)
        self.sensor_options = dict(sensor_options or {})
        self.sensor_hub = None
        self.last_sensors = None
        self.fusion_active = False
        self.state_lock = threading.Lock()
        self.device = None
        self.worker = None
        self.processor = None
        self.stop_event = threading.Event()
        self.scan_queue = queue.Queue(maxsize=4)
        self.messages = queue.Queue()
        self.dropped = 0
        self.processing_ms = 0.0
        self.dirty = False
        self.record_path = None
        self.running = False
        self.stopping = False
        self.closing = False
        self.status = tk.StringVar(value="PRONTO — carrinho parado; pressione INICIAR SLAM")
        self.metrics = tk.StringVar(value=f"Porta: {port} • sem controle de motores")
        self.sensor_text = tk.StringVar(value="Sensores abrem somente ao INICIAR SLAM")
        self.fusion_enabled = tk.BooleanVar(value=fusion_enabled)
        self.setting_vars = {name: tk.StringVar(value=f"{value:.10g}")
                             for name, value in self.fusion_options.items()}
        self.view_radius = tk.IntVar(value=4000)
        self.follow = tk.BooleanVar(value=False)
        self.view_center = (0.0, 0.0)
        self.auto_fitted = False
        self._build()
        self.root.after(150, self._poll)

    def _build(self):
        self.content = criar_area_operacional(self.root)
        self.content.configure(bg="#10161c")
        # Quatro regioes independentes: texto, metricas, abas e rodape.
        # Somente o corpo cede altura; nenhuma pagina pode ocupar os botoes.
        self.content.grid_columnconfigure(0, weight=1)
        self.content.grid_rowconfigure(2, weight=1, minsize=0)
        self.content.grid_rowconfigure(3, minsize=80)
        top = tk.Frame(self.content, bg="#10161c")
        top.grid(row=0, column=0, sticky="ew", padx=12, pady=(6, 2))
        tk.Label(top, text="SLAM 2D — LiDAR + Hall + BNO", font=("Sans", 19, "bold"),
                 bg="#10161c", fg="white").pack(anchor="w")
        tk.Label(top, textvariable=self.status, font=("Sans", 13, "bold"),
                 bg="#10161c", fg="#ffd54f", wraplength=790, height=2, anchor="w").pack(fill="x")
        tk.Label(self.content, textvariable=self.metrics, font=("Sans", 12),
                 bg="#10161c", fg="#d5e5ea", wraplength=790, height=2, anchor="w").grid(
                     row=1, column=0, sticky="ew", padx=12)
        self.footer = tk.Frame(self.content, bg="#10161c", height=66)
        self.footer.grid(row=3, column=0, sticky="ew", padx=12, pady=(6, 8))
        self.footer.grid_propagate(False)
        self.footer.grid_rowconfigure(0, weight=1)
        self.control_buttons = []
        for column, (text, command, color) in enumerate((
            ("INICIAR SLAM", self.start, "#17863b"), ("PARAR", self.stop, "#a33333"),
            ("NOVO MAPA", self.clear, "#a16b13"), ("SALVAR", self.save, "#296c99"))):
            self.footer.grid_columnconfigure(column, weight=1, uniform="slam-controls")
            button = tk.Button(self.footer, text=text, command=command, font=("Sans", 14, "bold"),
                               bg=color, fg="white", relief="flat", padx=6, pady=8)
            button.grid(row=0, column=column, sticky="nsew", padx=4)
            self.control_buttons.append(button)
        self.tab_area = tk.Frame(self.content, bg="#10161c", width=1, height=1)
        self.tab_area.grid(row=2, column=0, sticky="nsew", padx=12, pady=4)
        self.tab_area.grid_propagate(False)
        self.tab_area.grid_rowconfigure(0, weight=1)
        self.tab_area.grid_columnconfigure(0, weight=1)
        self.notebook = ttk.Notebook(self.tab_area)
        self.notebook.grid(row=0, column=0, sticky="nsew")
        map_page = tk.Frame(self.notebook, bg="#10161c")
        sensor_page = ttk.Frame(self.notebook, padding=8)
        config_page = ttk.Frame(self.notebook, padding=10)
        self.notebook.add(map_page, text="Mapa")
        self.notebook.add(sensor_page, text="Sensores")
        self.notebook.add(config_page, text="Montagem")
        options = tk.Frame(map_page, bg="#10161c")
        options.pack(fill="x", padx=16, pady=(0, 8))
        tk.Label(options, text="Raio (mm):", bg="#10161c", fg="white").pack(side="left")
        zoom = ttk.Combobox(options, textvariable=self.view_radius,
                             values=(500, 1000, 2000, 4000, 6000, 8000, 12000),
                             width=6, state="readonly", font=("Sans", 14))
        zoom.pack(side="left", padx=6)
        zoom.bind("<<ComboboxSelected>>", lambda _: self._redraw())
        ttk.Button(options, text="ENQUADRAR MAPA", command=self.fit_view).pack(side="left", padx=8)
        ttk.Checkbutton(options, text="Acompanhar carrinho", variable=self.follow,
                        command=self._redraw).pack(side="left", padx=8)
        options.pack_configure(side="bottom")
        self.canvas = tk.Canvas(map_page, bg="#020506", highlightthickness=0,
                                width=1, height=1)
        self.canvas.pack(fill="both", expand=True, padx=12, pady=4)
        self.canvas.bind("<Configure>", lambda _: self._redraw())
        ttk.Label(sensor_page, textvariable=self.sensor_text, font=("Sans", 12),
                  wraplength=760, justify="left").pack(anchor="nw", fill="x")
        ttk.Label(sensor_page, text=(
            "Hall: GPIO17, 6 pulsos/volta da reducao; calibracao de bancada.\n"
            "Sentido inferido pelo LiDAR; precisao sob carga ainda nao validada.\n"
            "BNO: afaste dos imas/motor. Feche outros testes dos sensores."
        ), font=("Sans", 11), wraplength=760, justify="left").pack(side="bottom", anchor="w", pady=4)
        ttk.Checkbutton(config_page, text="Usar Hall + BNO (alterar somente com mapa vazio)",
                        variable=self.fusion_enabled).grid(row=0, column=0, columnspan=4, sticky="w", pady=4)
        fields = (("mm_per_pulse", "mm/pulso"), ("bno_sign", "Sinal BNO (-1/+1)"),
                  ("forward_deg", "Frente vs LiDAR (graus)"), ("bno_min_cal", "Calibracao minima (1..3)"),
                  ("lidar_x_mm", "LiDAR X na base (mm)"), ("lidar_y_mm", "LiDAR Y na base (mm)"))
        for index, (name, label) in enumerate(fields):
            row, col = index // 2 + 1, (index % 2) * 2
            ttk.Label(config_page, text=label, font=("Sans", 12)).grid(row=row, column=col, sticky="w", padx=6, pady=3)
            ttk.Entry(config_page, textvariable=self.setting_vars[name], width=13,
                      font=("Sans", 14)).grid(row=row, column=col+1, sticky="ew", padx=6, pady=3)
        ttk.Button(config_page, text="APLICAR AJUSTES", command=self.apply_settings).grid(
            row=4, column=0, columnspan=2, sticky="w", padx=6, pady=6)
        ttk.Label(config_page, text=(
            "Padrao: frente em +Y do LiDAR; X=direita, Y=frente.\n"
            "Offsets 0 sao aproximacao, nao medicao. Meça a montagem."
        ), font=("Sans", 11), wraplength=760).grid(row=5, column=0, columnspan=4, sticky="w", padx=6)

    def apply_settings(self):
        if self.running or self.stopping or self.state.accepted:
            self.status.set("Pare e use NOVO MAPA antes de mudar a montagem/fusao")
            return False
        try:
            options = {name: float(variable.get().replace(",", "."))
                       for name, variable in self.setting_vars.items()}
            if options["bno_min_cal"] not in (1, 2, 3):
                raise ValueError("calibracao deve ser 1, 2 ou 3")
            options["bno_min_cal"] = int(options["bno_min_cal"])
            self.state.configure_fusion(**options)
        except (ValueError, TypeError) as exc:
            self.status.set(f"Ajuste invalido: {exc}")
            return False
        self.fusion_options = options
        self.status.set("Montagem aplicada — precisao fisica ainda nao validada")
        return True

    def _redraw(self):
        with self.state_lock:
            self._draw()

    def _fit_view_locked(self):
        cells = [cell for cell, value in self.state.occupancy.items() if value >= 8]
        if not cells:
            return
        points = (np.asarray(cells, dtype=float) + .5) * CELL_MM
        low, high = points.min(axis=0), points.max(axis=0)
        center = (low + high) / 2
        self.view_center = tuple(center)
        radius = float(np.max(np.abs(points - center))) * 1.25
        self.view_radius.set(max(500, min(12000, math.ceil(radius/100) * 100)))

    def fit_view(self):
        with self.state_lock:
            self.follow.set(False)
            self._fit_view_locked()
            self._draw()

    def start(self):
        if self.running:
            return
        if self.sensor_hub is not None and self.sensor_hub.alive:
            self.status.set("Aguarde o sensor da sessao anterior terminar de encerrar")
            return
        if any(t is not None and t.is_alive() for t in (self.worker, self.processor)):
            self.status.set("Aguarde a leitura anterior encerrar")
            return
        if not self.state.accepted and not self.apply_settings():
            return
        if self.state.accepted and self.fusion_active != self.fusion_enabled.get():
            self.status.set("Use NOVO MAPA antes de trocar o modo de fusao")
            return
        try:
            self.device = RPLidarSerial(self.port)
        except Exception as exc:
            messagebox.showerror("Falha ao abrir LiDAR", str(exc), parent=self.root)
            return
        self._drain_queue()
        self.stop_event = threading.Event()
        self.fusion_active = self.fusion_enabled.get()
        self.last_sensors = None
        self.sensor_hub = None
        if self.fusion_active:
            try:
                self.sensor_hub = SensorHub(mm_per_pulse=self.fusion_options["mm_per_pulse"],
                                            **self.sensor_options)
                self.sensor_hub.start()
            except Exception as exc:
                if self.sensor_hub is not None:
                    self.sensor_hub.close()
                self.sensor_hub = None
                self.messages.put(f"Sensores indisponiveis; LiDAR-only: {exc}")
        self.running = True
        self.stopping = False
        self.status.set("SLAM ATIVO — mova devagar, na menor velocidade")
        self.worker = threading.Thread(target=self._reader, daemon=True)
        self.processor = threading.Thread(target=self._process, daemon=True)
        self.processor.start()
        self.worker.start()

    def _drain_queue(self):
        while True:
            try:
                self.scan_queue.get_nowait()
            except queue.Empty:
                return

    def _reader(self):
        device = self.device
        try:
            folder = Path(__file__).resolve().parent / "mapas_lidar_slam" / "sessoes"
            folder.mkdir(parents=True, exist_ok=True)
            self.record_path = folder / f"scans_{datetime.now():%Y%m%d_%H%M%S_%f}.jsonl.gz"
            recording = gzip.open(self.record_path, "wt", encoding="utf-8", compresslevel=1)
            recording.write(json.dumps({"format": "c1-scans-v2", "unix_start": time.time(),
                                        "fusion_enabled": self.fusion_active,
                                        "fusion_config": self.fusion_options,
                                        "sensor_options": self.sensor_options,
                                        "frame": "x-direita/y-frente; yaw SE2 anti-horario; origem primeiro scan"}) + "\n")
            for scan in device.iter_scans(self.stop_event):
                timestamp = time.monotonic()
                sensors = self.sensor_hub.snapshot(timestamp) if self.sensor_hub else None
                recording.write(json.dumps({"t": timestamp, "scan": [
                    [p.angle_deg, p.distance_mm, p.quality] for p in scan
                ], "sensors": sensors}, separators=(",", ":")) + "\n")
                while True:
                    try:
                        self.scan_queue.put_nowait((timestamp, scan, sensors))
                        break
                    except queue.Full:
                        try:
                            self.scan_queue.get_nowait()
                            self.dropped += 1
                        except queue.Empty: pass
        except Exception as exc:
            if not self.stop_event.is_set():
                self.messages.put(f"ERRO: {exc}")
        finally:
            try:
                if "recording" in locals():
                    recording.close()
            except Exception as exc:
                self.messages.put(f"Falha ao finalizar a gravação: {exc}")
            finally:
                self.stop_event.set()
                try:
                    device.close()
                except Exception as exc:
                    self.messages.put(f"Falha ao fechar LiDAR: {exc}")
                finally:
                    if self.sensor_hub is not None:
                        try:
                            self.sensor_hub.close()
                            if self.sensor_hub.alive:
                                self.messages.put(self.sensor_hub.status)
                        except Exception as exc:
                            self.messages.put(f"Falha ao liberar auxiliares: {exc}")

    def _process(self):
        while not self.stop_event.is_set():
            try:
                timestamp, scan, sensors = self.scan_queue.get(timeout=0.1)
            except queue.Empty:
                continue
            started = time.monotonic()
            try:
                with self.state_lock:
                    self.last_sensors = sensors
                    self.state.update(scan, timestamp=timestamp, sensors=sensors)
                    self.processing_ms = (time.monotonic() - started) * 1000
                    self.dirty = True
            except Exception as exc:
                self.messages.put(f"ERRO NO SLAM: {exc}")
                self.stop_event.set()

    def stop(self):
        self.stop_event.set()
        self.running = False
        self.stopping = True
        self.status.set("PARANDO — aguarde a gravação e o LiDAR encerrarem")

    def clear(self):
        if self.running or any(t is not None and t.is_alive() for t in (self.worker, self.processor)):
            messagebox.showwarning("Novo mapa", "Pare o SLAM antes de zerar.", parent=self.root)
            return
        self._drain_queue()
        with self.state_lock:
            self.state.reset()
            self.state.configure_fusion(**self.fusion_options)
            self.last_sensors = None
        self.dropped = 0
        self.auto_fitted = False
        self.view_center = (0.0, 0.0)
        self._redraw()
        self.status.set("MAPA ZERADO — posição (0, 0, 0°)")

    def _poll(self):
        if self.closing:
            return
        if self.running and self.stop_event.is_set():
            self.running = False
            self.status.set("PARADO — sessão salva; NOVO MAPA se reposicionou o carrinho")
        if self.stopping and not any(t is not None and t.is_alive() for t in (self.worker, self.processor)):
            self.stopping = False
            self.status.set("PARADO — sessão salva; NOVO MAPA se reposicionou o carrinho")
        while not self.messages.empty():
            self.status.set(str(self.messages.get_nowait())[:145])
        if self.dirty:
            with self.state_lock:
                self.dirty = False
                self._refresh()
        self.root.after(150, self._poll)

    def _refresh(self):
        if not self.auto_fitted and self.state.accepted >= 5:
            self._fit_view_locked()
            self.auto_fitted = True
        x, y, heading = self.state.xyt
        brief_fusion = self.state.fusion_status.split(" | ")[0]
        self.metrics.set(f"LiDAR estimado X={x/1000:+.2f}m Y={y/1000:+.2f}m θ={heading:+.1f}° | "
                         f"ICP {self.state.rmse:.0f}mm | OK {self.state.accepted}/R {self.state.rejected}\n"
                         f"{brief_fusion} | fila {self.scan_queue.qsize()} / descartes {self.dropped}")
        sample = self.last_sensors or {}
        heading_text = "---" if sample.get("heading_deg") is None else f"{sample['heading_deg']:.1f}°"
        self.sensor_text.set(
            f"Hall: {sample.get('pulses', '---')} pulsos | perdas: {sample.get('lost_events', '---')}\n"
            f"BNO heading: {heading_text} | SYS/GYR/ACC/MAG: {sample.get('calibration', '---')}\n"
            f"Assistencia: {brief_fusion}\n"
            f"Sentido inferido: {self.state.sensor_metrics.get('inferred_direction', 'desconhecido')}\n"
            f"Aviso: {'; '.join(self.state.sensor_metrics.get('warnings', []))[:105]}\n"
            f"{sample.get('status', 'Aguardando amostra dos sensores')[:140]}"
        )
        if self.running:
            self.status.set(self.state.message[:145])
        self._draw()

    def _draw(self):
        c = self.canvas
        c.delete("all")
        w, h = max(1, c.winfo_width()), max(1, c.winfo_height())
        cx, cy = w / 2, h / 2
        scale = min(w, h) * .46 / self.view_radius.get()
        x, y, theta = self.state.xyt
        ox, oy = (x, y) if self.follow.get() else self.view_center
        # Renderização raster: um único objeto Tk em vez de milhares por frame.
        minx = math.floor((ox - cx / scale) / CELL_MM)
        maxy = math.floor((oy + cy / scale) / CELL_MM)
        columns = math.ceil(w / scale / CELL_MM) + 2
        rows = math.ceil(h / scale / CELL_MM) + 2
        grid = np.full((rows, columns, 3), (5, 10, 13), dtype=np.uint8)
        for (gx, gy), value in self.state.occupancy.items():
            col, row = gx - minx, maxy - gy
            if 0 <= col < columns and 0 <= row < rows:
                if value >= 8:
                    grid[row, col] = (70, 240, 120)
                elif value <= -2:
                    grid[row, col] = (33, 41, 46)
        cols = np.floor((ox + (np.arange(w) - cx) / scale) / CELL_MM).astype(int) - minx
        rows_idx = maxy - np.floor((oy - (np.arange(h) - cy) / scale) / CELL_MM).astype(int)
        pixels = grid[rows_idx.clip(0, rows-1)[:, None], cols.clip(0, columns-1)[None, :]]
        self.map_image = tk.PhotoImage(data=f"P6\n{w} {h}\n255\n".encode("ascii") + pixels.tobytes(), format="PPM")
        c.create_image(0, 0, image=self.map_image, anchor="nw")
        if len(self.state.trajectory) > 1:
            coords = []
            for tx, ty in self.state.trajectory[-5000:]:
                coords.extend((cx + (tx-ox) * scale, cy - (ty-oy) * scale))
            c.create_line(*coords, fill="#28d9e8", width=3)
        px, py = cx + (x-ox) * scale, cy - (y-oy) * scale
        c.create_oval(px-7, py-7, px+7, py+7, fill="#fff04c", outline="white")
        angle = math.radians(theta)
        c.create_line(px, py, px - 28*math.sin(angle), py - 28*math.cos(angle),
                      fill="#fff04c", width=4, arrow="last")
        ruler_mm = 1000 if 1000*scale < w*.3 else 250
        c.create_line(18, h-22, 18+ruler_mm*scale, h-22, fill="white", width=3)
        c.create_text(18, h-40, text=f"{ruler_mm/1000:g} m • verde: ocupado • cinza: livre", anchor="w", fill="white")

    def save(self):
        with self.state_lock:
            cells = dict(self.state.occupancy)
            path = list(self.state.trajectory)
            fusion_report = dict(self.state.sensor_metrics)
            fusion_config = dict(self.fusion_options)
        occupied = {cell: value for cell, value in cells.items() if value >= 8}
        if not occupied:
            messagebox.showwarning("Salvar", "Ainda não existe mapa para salvar.", parent=self.root)
            return
        output = Path(__file__).resolve().parent / "mapas_lidar_slam"
        output.mkdir(exist_ok=True)
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        pgm, yaml = output / f"slam_{stamp}.pgm", output / f"slam_{stamp}.yaml"
        trajectory = output / f"trajetoria_{stamp}.csv"
        xs, ys = [p[0] for p in cells], [p[1] for p in cells]
        margin = 10
        minx, maxx, miny, maxy = min(xs)-margin, max(xs)+margin, min(ys)-margin, max(ys)+margin
        width, height = maxx-minx+1, maxy-miny+1
        if width * height > 25_000_000:
            messagebox.showerror("Salvar", "Mapa excedeu o limite de exportação (25 milhões de células).", parent=self.root)
            return
        pixels = bytearray([205]) * (width * height)
        for (gx, gy), value in cells.items():
            if minx <= gx <= maxx and miny <= gy <= maxy:
                pixels[(maxy-gy)*width + gx-minx] = 0 if value >= 8 else 254 if value <= -2 else 205
        with pgm.open("wb") as handle:
            handle.write(f"P5\n{width} {height}\n255\n".encode("ascii")); handle.write(pixels)
        yaml.write_text(f"image: {pgm.name}\nresolution: {CELL_MM/1000:.3f}\n"
                        f"origin: [{minx*CELL_MM/1000:.3f}, {miny*CELL_MM/1000:.3f}, 0.0]\n"
                        "negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n", encoding="utf-8")
        with trajectory.open("w", newline="", encoding="utf-8") as handle:
            writer = csv.writer(handle); writer.writerow(("x_m", "y_m"))
            writer.writerows((x/1000, y/1000) for x, y in path)
        metadata = output / f"slam_{stamp}_sensores.json"
        metadata.write_text(json.dumps({"fusion_config": fusion_config, "last_sensor_metrics": fusion_report,
                                       "raw_session": str(self.record_path),
                                       "limitations": "Sem loop closure; calibracao de bancada/montagem nao validadas; Hall sem sinal"},
                                      ensure_ascii=False, indent=2), encoding="utf-8")
        messagebox.showinfo("Mapa salvo", f"Salvo em {output}\n{pgm.name}\n{yaml.name}\n{trajectory.name}", parent=self.root)

    def close(self):
        self.closing = True
        self.stop()
        for thread in (self.worker, self.processor):
            if thread is not None:
                thread.join(timeout=1.2)
        if self.sensor_hub is not None:
            self.sensor_hub.close()
        self.root.destroy()


def instructions() -> bool:
    accepted = {"value": False}
    text = (
        "TESTE EXPERIMENTAL DE SLAM 2D\n\n"
        "• Este programa NÃO controla motores nem direção.\n"
        "• Feche outros testes que usam GPIO17/BNO antes de iniciar.\n"
        "• Hall no GPIO17 (sinal ate 3,3 V); BNO em SDA/GPIO2 e SCL/GPIO3.\n"
        "• Aba SENSORES: confira pulsos, calibracao e modo de assistencia.\n"
        "• Aba MONTAGEM: confira escala Hall, sentido BNO, alinhamento e offsets.\n"
        "• Coloque o carrinho na posição inicial e toque em INICIAR SLAM.\n"
        "• Mova o carrinho muito devagar; se usar tração, use somente a menor velocidade.\n"
        "• Mantenha pessoas e objetos móveis fora da área durante o mapa.\n"
        "• Verde: obstáculos confirmados. Cinza: espaço livre. Ciano: trajetória.\n"
        "• Varreduras e amostras Hall/BNO sao gravadas em mapas_lidar_slam/sessoes.\n"
        "• Se mover com leitura parada ou perder localização, use NOVO MAPA.\n\n"
        "FUSAO EXPERIMENTAL: Hall e BNO auxiliam o alinhamento do LiDAR, nao substituem a verificacao "
        "das paredes. Hall unico nao mede frente/re: o LiDAR precisa resolver o sentido. "
        "BNO exige calibracao (padrao >=2/3 por componente; procure 3/3). Se faltarem dados, "
        "o programa informa assistencia reduzida/LiDAR-only.\n\n"
        "MONTAGEM: padrao frente do carrinho em +Y do LiDAR; heading BNO horario vira yaw negativo. "
        "Offsets zero sao aproximacao: meça onde o LiDAR esta em relacao a referencia do Hall. "
        "Afaste o BNO dos imas, motor e cabos de potencia.\n\n"
        "LIMITACOES: sem fechamento de loop ou compensacao intravolta. A calibracao Hall de bancada, "
        "montagem, precisao e deriva em movimento estao PENDENTES de validacao fisica. "
        "Nao usar este mapa como garantia de navegacao segura."
    )
    try:
        window = tk.Tk()
        configurar_janela_touch(window)
        window.title("SLAM 2D — instruções")
    except tk.TclError as exc:
        print(text)
        print(f"Janela indisponivel nesta sessao ({exc}); teste cancelado antes do hardware.")
        return False
    buttons = ttk.Frame(window, padding=(12, 8)); buttons.pack(side="bottom", fill="x")
    frame = ttk.Frame(criar_area_rolavel(window), padding=18); frame.pack(fill="both", expand=True)
    ttk.Label(frame, text="RPLIDAR C1 — SLAM 2D", font=("Sans", 23, "bold")).pack(pady=(0, 12))
    ttk.Label(frame, text=text, font=("Sans", 15), wraplength=780, justify="left").pack(fill="both", expand=True)
    ttk.Button(buttons, text="Cancelar", command=window.destroy).pack(side="right", ipady=10)
    def proceed(): accepted["value"] = True; window.destroy()
    ttk.Button(buttons, text="Entendi — abrir teste", command=proceed).pack(side="right", padx=8, ipady=10)
    window.mainloop(); return accepted["value"]


def self_test():
    rng = np.random.default_rng(42)
    current = rng.uniform((-1500, -900), (1800, 2100), size=(160, 2))
    angle = math.radians(3.0)
    rotation = np.array(((math.cos(angle), -math.sin(angle)),
                         (math.sin(angle), math.cos(angle))))
    translation = np.array((80.0, -45.0))
    previous = current @ rotation.T + translation
    result = improved_icp(current, previous)
    assert result is not None
    found_r, found_t, rmse, inliers = result
    found_angle = math.degrees(math.atan2(found_r[1, 0], found_r[0, 0]))
    assert abs(found_angle - 3.0) < 0.2 and np.linalg.norm(found_t - translation) < 3.0
    assert rmse < 5.0 and inliers >= MIN_INLIERS
    state = ImprovedSlamState(); assert state.update([]) is False
    print(f"SELF-TEST OK: ICP d=({found_t[0]:.1f}, {found_t[1]:.1f}) mm, {found_angle:.2f} deg, RMSE={rmse:.2f}")


def replay_session(path: str, limit: int = 0, lidar_only: bool = False):
    """Reprocessa a captura sem abrir porta serial nem motores."""
    state = ImprovedSlamState()
    legacy = LegacySlamState()
    started = time.monotonic()
    fusion_enabled = not lidar_only
    rejections = Counter()
    modes = Counter()
    last_sample = None
    with gzip.open(path, "rt", encoding="utf-8") as handle:
        count = 0
        for line in handle:
            record = json.loads(line)
            if "scan" not in record:
                if record.get("fusion_config") and not lidar_only:
                    state.configure_fusion(**record["fusion_config"])
                fusion_enabled = not lidar_only and record.get("fusion_enabled", True)
                continue
            scan = [Measurement(int(q), float(a), float(d), False)
                    for a, d, q in record["scan"]]
            state.update(scan, timestamp=record["t"],
                         sensors=record.get("sensors") if fusion_enabled else None)
            if not state.sensor_metrics.get("accepted"):
                rejections[state.message] += 1
            modes[state.sensor_metrics["mode"]] += 1
            last_sample = record.get("sensors")
            legacy.update(scan)
            count += 1
            if limit and count >= limit:
                break
    print(f"REPLAY scans={count} tempo={time.monotonic()-started:.2f}s "
          f"aceitas={state.accepted} rejeitadas={state.rejected} "
          f"pose_mm_deg={state.xyt} baseline_pose={legacy.xyt} assistencia={state.fusion_status}")
    print("REPLAY_DIAGNOSTICO=" + json.dumps({"rejeicoes": dict(rejections), "modos": dict(modes),
                                              "ultima_amostra": last_sample}, ensure_ascii=False))
    return state


def capture_session(port: str, count: int, fusion_options=None, sensor_options=None, fusion_enabled=True):
    """Captura voltas reais e envia STOP no finally, sem comandar o carrinho."""
    output = Path(__file__).resolve().parent / "mapas_lidar_slam" / "sessoes"
    output.mkdir(parents=True, exist_ok=True)
    path = output / f"validacao_{datetime.now():%Y%m%d_%H%M%S_%f}.jsonl.gz"
    device = RPLidarSerial(port)
    event = threading.Event()
    hub = None
    config = dict(DEFAULT_FUSION_OPTIONS)
    config.update(fusion_options or {})
    try:
        if fusion_enabled:
            hub = SensorHub(mm_per_pulse=config["mm_per_pulse"], **(sensor_options or {}))
            hub.start()
        with gzip.open(path, "wt", encoding="utf-8") as handle:
            handle.write(json.dumps({"format": "c1-scans-v2", "fusion_enabled": fusion_enabled,
                                     "fusion_config": config, "sensor_options": sensor_options or {}}) + "\n")
            for index, scan in enumerate(device.iter_scans(event), start=1):
                timestamp = time.monotonic()
                handle.write(json.dumps({"t": timestamp, "scan": [
                    [p.angle_deg, p.distance_mm, p.quality] for p in scan
                ], "sensors": hub.snapshot(timestamp) if hub else None}, separators=(",", ":")) + "\n")
                if index >= count:
                    break
    finally:
        event.set()
        try:
            device.close()
        finally:
            if hub is not None:
                hub.close()
    print(f"CAPTURA={path}")
    replay_session(str(path))


def main() -> int:
    parser = argparse.ArgumentParser(description="SLAM 2D experimental LiDAR + Hall + BNO055, sem atuar motores")
    parser.add_argument("--port", default=None)
    parser.add_argument("--self-test", action="store_true")
    parser.add_argument("--replay", help="reprocessa arquivo .jsonl.gz sem hardware")
    parser.add_argument("--limit", type=int, default=0, help="limita scans no replay; 0=todas")
    parser.add_argument("--lidar-only", action="store_true", help="desativa Hall/BNO para comparacao")
    parser.add_argument("--mm-per-pulse", type=float, default=DEFAULT_FUSION_OPTIONS["mm_per_pulse"])
    parser.add_argument("--bno-sign", type=int, choices=(-1, 1), default=-1)
    parser.add_argument("--forward-deg", type=float, default=0.0)
    parser.add_argument("--lidar-x-mm", type=float, default=0.0)
    parser.add_argument("--lidar-y-mm", type=float, default=0.0)
    parser.add_argument("--bno-min-cal", type=int, choices=(1, 2, 3), default=2)
    parser.add_argument("--gpio", type=int, default=17)
    parser.add_argument("--chip", default=None)
    parser.add_argument("--offset", type=int, default=None)
    parser.add_argument("--debounce-ms", type=float, default=0.0)
    parser.add_argument("--i2c-device", default="/dev/i2c-1")
    parser.add_argument("--bno-address", type=lambda text: int(text, 0), choices=(0x28, 0x29), default=None)
    parser.add_argument("--scan-test", type=int, metavar="VOLTAS",
                        help="captura N voltas reais, para o LiDAR e reprocessa sem GUI")
    args = parser.parse_args()
    if not 0 <= args.gpio <= 53 or (args.chip is None) != (args.offset is None):
        parser.error("GPIO deve ser 0..53; --chip e --offset precisam ser usados juntos")
    if args.offset is not None and args.offset < 0:
        parser.error("offset deve ser >=0")
    if not math.isfinite(args.debounce_ms) or args.debounce_ms < 0 or args.limit < 0:
        parser.error("debounce e limit devem ser >=0 e finitos")
    config = {"mm_per_pulse": args.mm_per_pulse, "bno_sign": args.bno_sign,
              "forward_deg": args.forward_deg, "lidar_x_mm": args.lidar_x_mm,
              "lidar_y_mm": args.lidar_y_mm, "bno_min_cal": args.bno_min_cal}
    try:
        ImprovedSlamState().configure_fusion(**config)
    except (ValueError, TypeError) as exc:
        parser.error(str(exc))
    sensor_options = {"gpio": args.gpio, "chip": args.chip, "offset": args.offset,
                      "debounce_ms": args.debounce_ms, "i2c_device": args.i2c_device,
                      "bno_address": args.bno_address}
    if args.self_test:
        self_test(); return 0
    if args.replay:
        replay_session(args.replay, args.limit, args.lidar_only); return 0
    port = args.port or detect_port()
    if args.scan_test:
        if not 1 <= args.scan_test <= 2000:
            parser.error("--scan-test deve estar entre 1 e 2000")
        capture_session(port, args.scan_test, config, sensor_options, not args.lidar_only); return 0
    if not instructions(): return 0
    root = tk.Tk(); app = SlamApp(root, port, config, sensor_options, not args.lidar_only)
    signal.signal(signal.SIGTERM, lambda *_: root.after(0, app.close))
    root.mainloop(); return 0


if __name__ == "__main__":
    raise SystemExit(main())
