#!/usr/bin/env python3
"""Teste de alerta visual de obstaculos proximos para o SLAMTEC RPLIDAR C1.

Status epistemico:
  CONFIRMADO: C1 usa UART 460800 bps e oferece protocolo de amostragem padrao.
  IMPLEMENTADO: somente a última volta recente; sem acumular pontos.
  A nuvem é relativa à posição atual do sensor, sem estimativa de pose/SLAM.
  ALERTA EXPERIMENTAL: corredor frontal provisório; não controla motores.
  PENDENTE: orientação, centralização, altura, envelope e ensaio físico.
"""

from __future__ import annotations

if __name__ == "__main__":
    import sys as _sys_sim
    if any(a in ("-simulacao", "--simulacao", "--simular") for a in _sys_sim.argv[1:]):
        from _simulacao_local import preparar_execucao
        preparar_execucao(__file__)


import argparse
import glob
import math
import queue
import signal
import threading
import time
from dataclasses import dataclass
import tkinter as tk
from tkinter import messagebox, ttk

from _display_ui import configurar_janela_touch, criar_area_rolavel, criar_area_operacional


BAUDRATE = 460_800
MIN_DISTANCE_MM = 50.0
MAX_DISTANCE_MM = 12_000.0
DEFAULT_VIEW_RADIUS_MM = 500  # Zoom local; nenhum ajuste automatico por scan.
STALE_SCAN_S = 0.75
DETECTION_FORWARD_MM = 500.0
DETECTION_RIGHT_MM = 500.0


def in_detection_zone(x, y):
    """Quadrante frente/direita; tolerancia apenas numerica nas bordas."""
    return (-1e-6 <= x <= DETECTION_RIGHT_MM + 1e-6
            and -1e-6 <= y <= DETECTION_FORWARD_MM + 1e-6)


def obstacle_distance(scan, front_deg=0.0):
    """Distancia radial na area frente/direita; None NAO significa via livre."""
    distances = []
    for point in scan:
        if (point.quality <= 0 or not math.isfinite(point.distance_mm)
                or not math.isfinite(point.angle_deg)
                or not MIN_DISTANCE_MM <= point.distance_mm <= MAX_DISTANCE_MM):
            continue
        angle = math.radians(point.angle_deg - front_deg)
        x, y = point.distance_mm * math.sin(angle), point.distance_mm * math.cos(angle)
        if in_detection_zone(x, y):
            distances.append(point.distance_mm)
    return min(distances, default=None)
COMMAND_PREFIX = 0xA5
CMD_STOP = 0x25
CMD_SCAN = 0x20
CMD_GET_INFO = 0x50
CMD_GET_HEALTH = 0x52
DESCRIPTOR_SYNC = b"\xA5\x5A"


@dataclass(frozen=True)
class Measurement:
    quality: int
    angle_deg: float
    distance_mm: float
    new_scan: bool


def detect_port() -> str:
    preferred = sorted(glob.glob("/dev/serial/by-id/*CP210*"))
    candidates = preferred + sorted(glob.glob("/dev/ttyUSB*"))
    if not candidates:
        raise RuntimeError(
            "RPLIDAR nao encontrado. Esperado CP210x em /dev/serial/by-id ou /dev/ttyUSB*."
        )
    return candidates[0]


def parse_node(data: bytes) -> Measurement | None:
    """Decodifica uma amostra tradicional de 5 bytes do protocolo RPLIDAR."""
    if len(data) != 5:
        return None
    start = data[0] & 0x01
    inverse_start = (data[0] >> 1) & 0x01
    check_bit = data[1] & 0x01
    if start == inverse_start or check_bit != 1:
        return None
    quality = data[0] >> 2
    angle_q6 = (data[1] >> 1) | (data[2] << 7)
    distance_q2 = data[3] | (data[4] << 8)
    return Measurement(
        quality=quality,
        angle_deg=angle_q6 / 64.0,
        distance_mm=distance_q2 / 4.0,
        new_scan=bool(start),
    )


def make_test_node(angle_deg: float, distance_mm: float, *, start: bool, quality: int = 20) -> bytes:
    angle_q6 = round(angle_deg * 64)
    distance_q2 = round(distance_mm * 4)
    first = (quality << 2) | int(start) | (int(not start) << 1)
    second = ((angle_q6 & 0x7F) << 1) | 1
    return bytes((first, second, (angle_q6 >> 7) & 0xFF,
                  distance_q2 & 0xFF, (distance_q2 >> 8) & 0xFF))


class RPLidarSerial:
    def __init__(self, port: str):
        try:
            import serial
        except ImportError as exc:
            raise RuntimeError("pyserial ausente: instale python3-serial") from exc
        self.port = port
        self.serial = serial.Serial(port, BAUDRATE, timeout=0.2, write_timeout=1.0)
        self.scanning = False

    def _command(self, command: int) -> None:
        self.serial.write(bytes((COMMAND_PREFIX, command)))
        self.serial.flush()

    def stop(self) -> None:
        try:
            self._command(CMD_STOP)
            time.sleep(0.020)
        finally:
            self.scanning = False

    def _read_exact(self, size: int, timeout_s: float = 2.0) -> bytes:
        deadline = time.monotonic() + timeout_s
        data = bytearray()
        while len(data) < size and time.monotonic() < deadline:
            part = self.serial.read(size - len(data))
            if part:
                data.extend(part)
        if len(data) != size:
            raise RuntimeError(f"resposta serial incompleta: {len(data)}/{size} bytes")
        return bytes(data)

    def _descriptor(self) -> tuple[int, int, int]:
        window = bytearray()
        deadline = time.monotonic() + 2.0
        while time.monotonic() < deadline:
            byte = self.serial.read(1)
            if not byte:
                continue
            window.extend(byte)
            if len(window) > 2:
                del window[0]
            if bytes(window) == DESCRIPTOR_SYNC:
                rest = self._read_exact(5)
                size_mode = int.from_bytes(rest[:4], "little")
                return size_mode & 0x3FFFFFFF, size_mode >> 30, rest[4]
        raise RuntimeError("cabecalho de resposta A5 5A nao recebido")

    def request(self, command: int, expected_type: int) -> bytes:
        self.stop()
        self.serial.reset_input_buffer()
        self._command(command)
        size, _mode, data_type = self._descriptor()
        if data_type != expected_type:
            raise RuntimeError(
                f"tipo de resposta inesperado: 0x{data_type:02X}; esperado 0x{expected_type:02X}"
            )
        return self._read_exact(size)

    def get_info(self) -> dict[str, object]:
        payload = self.request(CMD_GET_INFO, 0x04)
        if len(payload) != 20:
            raise RuntimeError(f"GET_INFO retornou {len(payload)} bytes; esperado 20")
        return {
            "model": payload[0],
            "firmware": f"{payload[2]}.{payload[1]}",
            "hardware": payload[3],
            "serial": payload[4:20].hex().upper(),
        }

    def get_health(self) -> tuple[int, int]:
        payload = self.request(CMD_GET_HEALTH, 0x06)
        if len(payload) != 3:
            raise RuntimeError(f"GET_HEALTH retornou {len(payload)} bytes; esperado 3")
        return payload[0], int.from_bytes(payload[1:3], "little")

    def start_scan(self) -> None:
        self.stop()
        self.serial.reset_input_buffer()
        self._command(CMD_SCAN)
        size, mode, data_type = self._descriptor()
        if (size, mode, data_type) != (5, 1, 0x81):
            raise RuntimeError(
                "descritor SCAN inesperado: "
                f"tamanho={size}, modo={mode}, tipo=0x{data_type:02X}"
            )
        self.scanning = True

    def iter_scans(self, stop_event: threading.Event):
        self.start_scan()
        buffer = bytearray()
        scan: list[Measurement] = []
        synchronized = False
        last_scan_time = time.monotonic()
        while not stop_event.is_set():
            if time.monotonic() - last_scan_time > 4.0:
                raise RuntimeError("LiDAR sem varredura válida há mais de 4 segundos")
            # Não espere 4096 bytes (~duas voltas) antes de entregar medições.
            available = self.serial.in_waiting
            data = self.serial.read(min(4096, max(5, available)))
            if not data:
                continue
            buffer.extend(data)
            while len(buffer) >= 5:
                measurement = parse_node(bytes(buffer[:5]))
                if measurement is None:
                    del buffer[0]
                    continue
                del buffer[:5]
                if measurement.new_scan:
                    # A porta pode começar no meio de uma volta. Não entregar
                    # esse fragmento como primeiro submapa: esperar duas bordas.
                    if synchronized and scan:
                        last_scan_time = time.monotonic()
                        yield scan
                    scan = []
                    synchronized = True
                if not synchronized:
                    continue
                if (
                    measurement.quality > 0
                    and MIN_DISTANCE_MM <= measurement.distance_mm <= MAX_DISTANCE_MM
                ):
                    scan.append(measurement)

    def close(self) -> None:
        try:
            self.stop()
        except Exception:
            pass
        self.serial.close()


class LidarMapApp:
    """Exibe somente a última volta recente; sem grade ou histórico acumulado."""

    def __init__(self, root: tk.Tk, port: str, front_deg=0.0):
        self.root, self.port = root, port
        self.front_deg = front_deg
        self.detection_window = None
        configurar_janela_touch(root)
        root.title("LiDAR — obstáculos próximos")
        root.configure(bg="#111820")
        root.protocol("WM_DELETE_WINDOW", self.close)
        self.device = None
        self.worker = None
        self.stop_event = threading.Event()
        self.scan_queue = queue.Queue(maxsize=1)
        self.messages = queue.Queue()
        self.latest_scan = []
        self.running = False
        self.closing = False
        self.scan_count = 0
        self.last_scan_time = 0.0
        self.fps = 0.0
        self.status_var = tk.StringVar(value="PRONTO — pressione INICIAR")
        self.metrics_var = tk.StringVar(value="Somente a volta atual • sem acumulação")
        self.radius_var = tk.IntVar(value=DEFAULT_VIEW_RADIUS_MM)
        self._build_ui()
        self.root.after(30, self._poll)

    def _build_ui(self):
        self.content = criar_area_operacional(self.root)
        self.content.configure(bg="#111820")
        self.content.grid_columnconfigure(0, weight=1)
        self.content.grid_rowconfigure(2, weight=1, minsize=0)
        self.content.grid_rowconfigure(3, minsize=80)
        header = tk.Frame(self.content, bg="#111820")
        header.grid(row=0, column=0, sticky="ew", padx=12, pady=(6, 2))
        tk.Label(header, text="LiDAR — FRENTE E LATERAL DIREITA",
                 font=("Sans", 20, "bold"), bg="#111820", fg="white").pack(anchor="w")
        tk.Label(header, textvariable=self.status_var, font=("Sans", 13, "bold"),
                 bg="#111820", fg="#66ddff", wraplength=790, height=2, anchor="w").pack(fill="x")
        tk.Label(self.content, textvariable=self.metrics_var, font=("Sans", 12, "bold"),
                 bg="#111820", fg="white", wraplength=790, height=2, anchor="w").grid(
                     row=1, column=0, sticky="ew", padx=12)
        # O canvas so usa a linha expansivel. O rodape tem area propria,
        # independente do tamanho do mapa e das mensagens de estado.
        self.footer = tk.Frame(self.content, bg="#111820", height=66)
        self.footer.grid(row=3, column=0, sticky="ew", padx=12, pady=(6, 8))
        self.footer.grid_propagate(False)
        self.footer.grid_rowconfigure(0, weight=1)
        for column in (0, 1):
            self.footer.grid_columnconfigure(column, weight=1, uniform="lidar-controls")
        self.start_button = tk.Button(self.footer, text="INICIAR", font=("Sans", 17, "bold"),
                                      bg="#148f45", fg="white", padx=20, pady=12, command=self.start)
        self.start_button.grid(row=0, column=0, sticky="nsew", padx=4)
        self.stop_button = tk.Button(self.footer, text="PARAR", font=("Sans", 17, "bold"), bg="#ba2d2d",
                                     fg="white", padx=20, pady=12, command=self.stop)
        self.stop_button.grid(row=0, column=1, sticky="nsew", padx=4)
        range_area = tk.Frame(self.footer, bg="#111820")
        range_area.grid(row=0, column=2, sticky="ns", padx=8)
        range_area.grid_rowconfigure(0, weight=1)
        self.radius_label = tk.StringVar(value="Raio\n0,5 m")
        self.radius_minus = tk.Button(range_area, text="−", font=("Sans", 22, "bold"),
                                      width=2, command=lambda: self._change_radius(-1))
        self.radius_minus.grid(row=0, column=0, sticky="ns", padx=3)
        tk.Label(range_area, textvariable=self.radius_label, width=6,
                 font=("Sans", 15, "bold"), bg="#111820", fg="white").grid(row=0, column=1)
        self.radius_plus = tk.Button(range_area, text="+", font=("Sans", 22, "bold"),
                                     width=2, command=lambda: self._change_radius(1))
        self.radius_plus.grid(row=0, column=2, sticky="ns", padx=3)
        self.map_area = tk.Frame(self.content, bg="#020405", width=1, height=1)
        self.map_area.grid(row=2, column=0, sticky="nsew", padx=12, pady=4)
        self.map_area.grid_propagate(False)
        self.map_area.grid_rowconfigure(0, weight=1)
        self.map_area.grid_columnconfigure(0, weight=1)
        self.canvas = tk.Canvas(self.map_area, bg="#020405", highlightthickness=0,
                                width=1, height=1)
        self.canvas.grid(row=0, column=0, sticky="nsew")
        self.canvas.bind("<Configure>", lambda _e: self._draw())
        self.obstacle_var = tk.StringVar(value="SEM DADOS — não indica caminho livre")
        self.obstacle_label = tk.Label(self.canvas, textvariable=self.obstacle_var,
                                      font=("Sans", 15, "bold"), bg="#25333d", fg="white")
        self.obstacle_label.place(relx=.5, y=4, anchor="n")
        self.config_canvas = self.canvas
        self.config_obstacle_label = self.obstacle_label
        self.radius_minus.configure(state="normal")

    def _open_detection_window(self):
        """Outra janela, mesmo processo: gesto do painel continua monitorando o PID."""
        if self.detection_window is not None:
            return
        window = tk.Toplevel(self.root)
        self.detection_window = window
        window.title("LiDAR — detecções")
        configurar_janela_touch(window)
        window.protocol("WM_DELETE_WINDOW", self.stop)
        window.configure(bg="#020405")
        self.canvas = tk.Canvas(window, bg="#020405", highlightthickness=0)
        self.canvas.pack(fill="both", expand=True)
        self.canvas.bind("<Configure>", lambda _e: self._draw())
        self.obstacle_label = tk.Label(self.canvas, textvariable=self.obstacle_var,
                                      font=("Sans", -16, "bold"), bg="#25333d", fg="white")
        self.obstacle_label.place(x=8, y=6, anchor="nw")
        self.live_stop_button = tk.Button(window, text="PARAR", font=("Sans", -22, "bold"),
                                         bg="#ba2d2d", fg="white", command=self.stop,
                                         padx=18, pady=10)
        self.live_stop_button.place(relx=1, rely=0, x=-10, y=10, anchor="ne")
        # Controle irmao do canvas e acima dele: nunca recortado pelo mapa.
        self.live_stop_button.lift()
        self.root.withdraw()
        window.lift()
        self._draw()

    def _close_detection_window(self):
        if self.detection_window is None:
            return
        window = self.detection_window
        self.detection_window = None
        self.canvas = self.config_canvas
        self.obstacle_label = self.config_obstacle_label
        window.destroy()
        if not self.closing:
            self.root.deiconify()
            self.root.lift()

    def _change_radius(self, increment):
        """Escala fixa em passos de 0,25 m; nenhum ajuste automatico por scan."""
        radius = max(250, min(12000, self.radius_var.get() + increment * 250))
        self.radius_var.set(radius)
        self.radius_label.set(f"Raio\n{radius / 1000:g} m".replace(".", ","))
        self.radius_minus.configure(state="disabled" if radius == 250 else "normal")
        self.radius_plus.configure(state="disabled" if radius == 12000 else "normal")
        self._draw()

    def _discard_queue(self):
        while True:
            try:
                self.scan_queue.get_nowait()
            except queue.Empty:
                return

    def _clear_current(self):
        self.latest_scan = []
        self.last_scan_time = 0.0
        self.metrics_var.set("Sem varredura atual • pontos antigos removidos")
        self.obstacle_var.set("SEM DADOS — não indica caminho livre")
        self.obstacle_label.configure(bg="#25333d")
        self._draw()

    def start(self):
        if self.running or (self.worker is not None and self.worker.is_alive()):
            return
        self._discard_queue()
        while not self.messages.empty():
            self.messages.get_nowait()
        self._clear_current()
        self.fps = 0.0
        self.stop_event = threading.Event()
        self.running = True
        self.status_var.set("CONECTANDO...")
        self.start_button.config(state="disabled")
        self._open_detection_window()
        self.worker = threading.Thread(target=self._reader, daemon=True)
        self.worker.start()

    def _reader(self):
        device = None
        try:
            device = RPLidarSerial(self.port)
            self.device = device
            info = device.get_info()
            health, error = device.get_health()
            if health == 2:
                raise RuntimeError(f"LiDAR reportou erro interno 0x{error:04X}")
            if self.stop_event.is_set():
                return
            self.messages.put(("status", f"AO VIVO • modelo {info['model']} • FW {info['firmware']}"))
            for scan in device.iter_scans(self.stop_event):
                if self.stop_event.is_set():
                    break
                item = (time.monotonic(), scan)
                try:
                    self.scan_queue.put_nowait(item)
                except queue.Full:
                    try:
                        self.scan_queue.get_nowait()
                    except queue.Empty:
                        pass
                    self.scan_queue.put_nowait(item)
        except Exception as exc:
            if not self.stop_event.is_set():
                self.messages.put(("error", str(exc)))
        finally:
            try:
                if device is not None:
                    device.close()
            except Exception as exc:
                self.messages.put(("error", str(exc)))
            finally:
                self.device = None
                self.stop_event.set()
                self.messages.put(("finished", ""))

    def stop(self):
        self.stop_event.set()
        self.running = False
        self._discard_queue()
        self._clear_current()
        self.status_var.set("PARADO — sem dados ao vivo")
        self._close_detection_window()

    def clear(self):
        self._discard_queue()
        self._clear_current()

    def _xy(self, measurement):
        angle = math.radians(measurement.angle_deg - self.front_deg)
        return measurement.distance_mm * math.sin(angle), measurement.distance_mm * math.cos(angle)

    def _accept_scan(self, scan, timestamp=None):
        now = time.monotonic()
        timestamp = now if timestamp is None else timestamp
        if now - timestamp > STALE_SCAN_S or timestamp < self.last_scan_time:
            return False
        if self.last_scan_time and timestamp > self.last_scan_time:
            instant = 1.0 / (timestamp - self.last_scan_time)
            self.fps = instant if not self.fps else self.fps * .8 + instant * .2
        # Substitui toda a nuvem: nada da volta anterior permanece na tela.
        self.latest_scan = [p for p in scan if p.quality > 0
                            and math.isfinite(p.distance_mm) and math.isfinite(p.angle_deg)
                            and MIN_DISTANCE_MM <= p.distance_mm <= MAX_DISTANCE_MM]
        self.last_scan_time = timestamp
        self.scan_count += 1
        distance = obstacle_distance(self.latest_scan, self.front_deg)
        if distance is None:
            self.obstacle_var.set("SEM RETORNO NA ÁREA — não garante via livre")
            self.obstacle_label.configure(bg="#6b5018")
        else:
            self.obstacle_var.set(f"ALERTA NA ÁREA: {distance/1000:.2f} m — frente/direita 0,5 m")
            self.obstacle_label.configure(bg="#a92424")
        self.metrics_var.set(
            f"{len(self.latest_scan)} pontos na volta atual • {self.fps:.1f} Hz • "
            f"raio {self.radius_var.get()/1000:g} m"
        )
        return True

    def _poll(self):
        if self.closing:
            return
        while not self.messages.empty():
            kind, message = self.messages.get_nowait()
            if kind == "status" and self.running:
                self.status_var.set(message)
            elif kind == "error":
                self.status_var.set(f"ERRO: {message}")
            elif kind == "finished":
                self.running = False
                self._discard_queue()
                self._clear_current()
                self.start_button.config(state="normal")
                self._close_detection_window()
                if not self.status_var.get().startswith("ERRO:"):
                    self.status_var.set("PARADO — sem dados ao vivo")
        newest = None
        while True:
            try:
                newest = self.scan_queue.get_nowait()
            except queue.Empty:
                break
        if newest is not None and self.running and not self.stop_event.is_set():
            timestamp, scan = newest
            if self._accept_scan(scan, timestamp):
                self.status_var.set("AO VIVO — somente a última volta")
                self._draw()
        if self.latest_scan and time.monotonic() - self.last_scan_time > STALE_SCAN_S:
            self._clear_current()
            if self.running:
                self.status_var.set("SEM DADOS RECENTES — aguardando varredura")
        self.root.after(30, self._poll)

    def _draw(self):
        canvas = self.canvas
        canvas.delete("all")
        width, height = max(1, canvas.winfo_width()), max(1, canvas.winfo_height())
        # Rotacao visual anti-horaria: frente -> esquerda; direita -> cima.
        cx, cy = (width/2 + max(32, width-32))/2, max(52, height-52)
        radius_mm = self.radius_var.get()
        scale = max(1, min(width-48, cy-38)) / radius_mm
        step = 50 if radius_mm <= 500 else (100 if radius_mm <= 1000 else 1000)
        for distance in range(step, radius_mm+1, step):
            r = distance * scale
            canvas.create_oval(cx-r, cy-r, cx+r, cy+r, outline="#1c353e")
            canvas.create_text(cx-r+4, cy-14, text=f"{distance/1000:g} m",
                               fill="#728e99", anchor="e", font=("Sans", 10))
        canvas.create_line(0, cy, width, cy, fill="#1c353e")
        canvas.create_line(cx, 0, cx, height, fill="#1c353e")
        canvas.create_rectangle(cx-DETECTION_FORWARD_MM*scale, cy-DETECTION_RIGHT_MM*scale,
                                cx, cy, outline="#ff9944", width=2, tags="detection_zone")
        # Simbolo maior, vazado e desenhado ANTES dos retornos: nao os encobre.
        canvas.create_oval(cx-10, cy-10, cx+10, cy+10, outline="#ffe44d", width=2,
                           tags="sensor")
        canvas.create_line(cx-13, cy, cx-28, cy, fill="#ffe44d", width=2,
                           arrow="last", tags="sensor")
        for point in self.latest_scan:
            x, y = self._xy(point)
            px, py = cx - y*scale, cy - x*scale
            if 0 <= px < width and 0 <= py < height:
                alert = in_detection_zone(x, y)
                canvas.create_rectangle(px, py, px+4, py+4,
                                        fill="#ff4545" if alert else "#48f5ac",
                                        outline="", tags="detection")
        canvas.create_text(8, height-10, anchor="sw", fill="#9bb8c4", font=("Sans", -15),
                           text=f"Escala: {radius_mm/1000:g} m no eixo curto | Frente ← | Direita ↑")
        if not self.latest_scan:
            canvas.create_text(width/2, height/2, text="SEM VARREDURA ATUAL", fill="#93a9b4",
                               font=("Sans", 15, "bold"))

    def close(self):
        self.closing = True
        self.stop_event.set()
        if self.worker is not None:
            self.worker.join(timeout=.7)
        self._close_detection_window()
        self.root.destroy()


def instructions() -> bool:
    window = tk.Tk()
    configurar_janela_touch(window)
    window.title("RPLIDAR C1 — instrucoes")
    accepted = {"value": False}
    text = (
        "OBSTÁCULOS PRÓXIMOS — RPLIDAR C1\n\n"
        "• Auxílio de percepção para a MASTER; não segue faixa nem reconhece placas.\n"
        "• Área laranja: 0,5 m à frente E 0,5 m à direita, desde o SENSOR.\n"
        "• Vermelho: retornos dentro dessa área; verde: demais retornos.\n"
        "• Área fixa de detecção; botões ± mudam somente a escala do desenho.\n"
        "• Confirmar frente: objeto à frente deve aparecer à esquerda do sensor.\n"
        "• Ajuste de montagem: --frente-graus (padrão 0). Não usar antes de conferir.\n"
        "• Sem retorno NÃO significa caminho livre; alvos fora do plano podem faltar.\n"
        "• É SOMENTE ALERTA VISUAL: não freia e não é sistema de segurança.\n\n"
        "• Estimativa lateral nominal: 20–25 cm até a calçada direita, não limite garantido.\n"
        "• Escala inicial 0,5 m, fixa; ± ajustam em passos de 0,25 m.\n"
        "• Exibição 90° anti-horário; origem inferior entre o meio e o canto direito.\n"
        "• Frente aponta à esquerda da tela; lateral direita aponta para cima.\n"
        "• INICIAR abre outra janela fullscreen, só com PARAR para voltar aos ajustes.\n"
        "• Gesto global: espere 1 s imóvel + contagem de 2 s para fechar e voltar ao painel.\n"
        "• O programa NAO controla motores, direcao ou PCA9685.\n"
        "• Pressione INICIAR LEITURA para ligar a varredura do LiDAR.\n"
        "• Verde: retornos da última volta. Amarelo: posição do sensor.\n"
        "• Cada nova volta substitui os pontos anteriores, sem acumular.\n"
        "• Se a leitura parar por 0,75 s, os pontos antigos desaparecem.\n"
        "• Use Raio (m) para ampliar ou reduzir a área visualizada.\n"
        "• PARAR encerra a leitura e limpa os pontos da tela.\n\n"
        "A imagem mostra o entorno em relação ao LiDAR naquele momento. "
        "Este teste não estima a trajetória nem cria mapa acumulado."
    )
    buttons = ttk.Frame(window, padding=(12, 8))
    buttons.pack(side="bottom", fill="x")
    frame = ttk.Frame(criar_area_rolavel(window), padding=18)
    frame.pack(fill="both", expand=True)
    ttk.Label(frame, text="RPLIDAR C1", font=("Sans", 24, "bold")).pack(pady=(0, 12))
    ttk.Label(frame, text=text, font=("Sans", 15), wraplength=780,
              justify="left").pack(fill="both", expand=True)
    ttk.Button(buttons, text="Cancelar", command=window.destroy).pack(side="right", ipady=10)
    def proceed():
        accepted["value"] = True
        window.destroy()
    ttk.Button(buttons, text="Entendi — abrir teste", command=proceed).pack(side="right", padx=8, ipady=10)
    window.mainloop()
    return accepted["value"]


def self_test() -> None:
    point = lambda angle, distance: Measurement(20, angle, distance, True)
    assert obstacle_distance([point(0, 500)]) == 500
    assert obstacle_distance([point(90, 500)]) == 500
    assert obstacle_distance([point(0, 501), point(90, 501), point(180, 400)]) is None
    assert obstacle_distance([point(90, 300)], 90) == 300
    assert obstacle_distance([point(359, 100), point(270, 100)]) is None
    assert obstacle_distance([point(45, 700)]) == 700  # Diagonal dentro do quadrado.
    assert obstacle_distance([point(45, 800)]) is None
    assert obstacle_distance([point(0, float('nan'))]) is None
    assert obstacle_distance([]) is None
    for angle, distance, start in ((0.0, 1000.0, True), (90.0, 2500.0, False),
                                   (359.0, 12000.0, False)):
        decoded = parse_node(make_test_node(angle, distance, start=start))
        assert decoded is not None
        assert abs(decoded.angle_deg-angle) <= 1/64
        assert abs(decoded.distance_mm-distance) <= 0.25
        assert decoded.new_scan == start
    assert parse_node(b"\x00" * 5) is None
    print("SELF-TEST OK: protocolo tradicional de 5 bytes")


def probe(port: str) -> None:
    lidar = RPLidarSerial(port)
    try:
        info = lidar.get_info()
        health, error = lidar.get_health()
        print(f"PORTA={port}")
        print(f"INFO={info}")
        print(f"HEALTH={health} ERROR=0x{error:04X}")
    finally:
        lidar.close()


def scan_test(port: str, scan_limit: int = 3) -> None:
    """Le poucas voltas no terminal e sempre envia STOP ao terminar."""
    lidar = RPLidarSerial(port)
    stop_event = threading.Event()
    try:
        for index, scan in enumerate(lidar.iter_scans(stop_event), start=1):
            distances = [point.distance_mm for point in scan]
            print(
                f"VOLTA={index} PONTOS={len(scan)} "
                f"MIN_MM={min(distances):.1f} MAX_MM={max(distances):.1f}"
            )
            if index >= scan_limit:
                break
    finally:
        stop_event.set()
        lidar.close()


def main() -> int:
    parser = argparse.ArgumentParser(description="Alerta visual de obstáculos frontais com RPLIDAR C1")
    parser.add_argument("--port", default=None, help="porta serial; padrao: autodeteccao CP210x")
    parser.add_argument("--frente-graus", type=float, default=0.0,
                        help="angulo do LiDAR que aponta para frente do carro; confirmar fisicamente")
    parser.add_argument("--self-test", action="store_true", help="valida parser sem abrir hardware")
    parser.add_argument("--probe", action="store_true", help="le identificacao/saude sem iniciar scan")
    parser.add_argument("--scan-test", action="store_true",
                        help="le tres voltas no terminal e para automaticamente")
    args = parser.parse_args()
    if not math.isfinite(args.frente_graus):
        parser.error("--frente-graus deve ser finito")
    if args.self_test:
        self_test()
        return 0
    port = args.port or detect_port()
    if args.probe:
        probe(port)
        return 0
    if args.scan_test:
        scan_test(port)
        return 0
    if not instructions():
        return 0
    root = tk.Tk()
    app = LidarMapApp(root, port, front_deg=args.frente_graus % 360)
    signal.signal(signal.SIGTERM, lambda *_: root.after(0, app.close))
    root.mainloop()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
