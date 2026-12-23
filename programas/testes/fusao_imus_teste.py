#!/usr/bin/env python3
"""Fusao IMUs: ensaio de yaw relativo BNO055 + D435i, sem atuadores.

python3 fusao_imus_teste.py [--simular] [--serial SERIAL]
Somente INICIAR LEITURAS abre sensores, apos aceite das instrucoes.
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
import threading
import time
import tkinter as tk
from tkinter import ttk
import uuid

from _display_ui import configurar_janela_touch, criar_area_rolavel
from _fusao_imus import Fusion, norm
from bno055_teste import BNO055, CONFIG_MODE, OPR_MODE_REGISTER, UNIT_SEL_REGISTER
from realsense_d435_teste import load_sdk

INSTRUCTIONS = """FUSAO IMUs — TESTE EXPERIMENTAL DE GIRO PLANO

BNO055: I2C existente, centralizado no carrinho. RealSense D435i: USB3,
na dianteira acima do LiDAR. Fixe ambos rigidamente ao MESMO chassi.
Desligue a tracao. Este programa NAO comanda motor, servo, buzzer ou LiDAR.
Feche os testes BNO, RealSense e Percurso antes de INICIAR LEITURAS.

1. INICIAR LEITURAS: abre BNO em IMUPLUS e IMU da D435i (sem video).
2. Deixe o carrinho na posicao normal sobre piso PLANO. Aguarde GYR=3,
ACC=3 no BNO. Use o teste BNO para calibrar se necessario. SYS/MAG sao
informativos, nao bloqueiam este teste sem magnetometro.
3. CALIBRAR 5s: nao toque nem mova o carrinho durante a contagem.
   Remove bias do gyro da camera e estima seu eixo vertical pelo accel.
   Isso NAO e calibracao completa de escala/temperatura das duas IMUs.
4. Gire MANUALMENTE 20 a 90 graus no sentido HORARIO, visto de cima.
   BNO e camera devem mostrar valores POSITIVOS e proximos. Toque
   CONFIRMAR GIRO na aba Montagem. O programa entao zera as referencias.
   Se BNO estiver negativo, marque Inverter BNO e repita calibracao/giro.
5. Compare BNO / D435i / fundido. ZERAR inicia novo giro relativo.
   Para testar 90 graus, use uma referencia angular EXTERNA conhecida.

Filtro complementar experimental: camera prediz giros rapidos e heading
relativo IMUPLUS do BNO corrige lentamente (tau inicial1s, ajustavel).
Ambos podem derivar! Menor ruido nao significa melhor precisao. A barra
de 90 graus e indicacao, nao certificado nem comando automatico de curva.
Pareamento usa chegada ao PC/Pi, nao sincronismo fisico entre sensores.
Lacunas, discordancia forte, inclinacao >12 graus ou sensor ausente
invalidam a referencia e exigem nova calibracao; nao ha fusao silenciosa
com somente um sensor. O teste NAO estima posicao/distancia/velocidade.

Nao somamos aceleracoes: a camera dianteira tem braco de alavanca e pode
vibrar sobre o LiDAR. Essa montagem precisa de validacao fisica. Somente
giro plano e fundido; nao e fusao3D de yaw/pitch/roll nem bussola absoluta.

Registros automaticos em registros_fusao_imus/ junto deste programa:
camera_imu.csv, bno.csv, fusao.csv, eventos.jsonl, metadados.json.
PARAR/FECHAR finalizam registros e tentam restaurar modo/unidades do BNO.
Sessao limitada a30min. Sem atualizar firmware ou gravar offsets em flash.
--simular usa SOMENTE dados sinteticos; nao demonstra precisao fisica.
"""


def show_instructions():
    if os.name != "nt" and not (os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY")):
        print(INSTRUCTIONS + "\nSEM SESSAO GRAFICA: sensores nao acessados.")
        return False
    root = tk.Tk(); configurar_janela_touch(root); root.title("Fusao IMUs — instrucoes")
    accepted = [False]
    def finish(ok=False):
        accepted[0] = ok; root.destroy()
    foot = tk.Frame(root); foot.pack(side="bottom", fill="x", pady=(0,8))
    for text, command in (("Entendi — continuar", lambda: finish(True)), ("Cancelar", finish)):
        tk.Button(foot, text=text, command=command, font=("Sans", -22), pady=8).pack(side="left", padx=8, pady=6)
    area = criar_area_rolavel(root)
    tk.Label(area, text=INSTRUCTIONS, justify="left", wraplength=770, font=("Sans", -18)).pack(padx=14, pady=10)
    root.protocol("WM_DELETE_WINDOW", finish); root.mainloop()
    return accepted[0]


class RealSource:
    """Dono do pipeline e do fd BNO. Callback apenas copia numeros para fila."""
    def __init__(self, serial=None):
        self.bno = self.pipe = None
        self.saved = None
        self.rows = queue.Queue(maxsize=4096)
        self.error = None
        self.serial = serial
        self.latest_accel = self.latest_gyro = None
        self.health_at = 0

    def open(self):
        try:
            self.bno = BNO055.open_detected("/dev/i2c-1", None)
            self.saved = (self.bno.read_operation_mode(), self.bno.read_registers(UNIT_SEL_REGISTER, 1)[0])
            self.bno.initialize_imuplus()
            self.rs = rs = load_sdk()
            self.context = rs.context()
            devices = list(self.context.query_devices())
            if self.serial:
                devices = [d for d in devices if d.get_info(rs.camera_info.serial_number) == self.serial]
            if len(devices) != 1:
                raise RuntimeError("Conecte somente uma D435i ou use --serial; dispositivos: " + str(len(devices)))
            device = devices[0]
            profiles = [p for s in device.query_sensors() for p in s.get_stream_profiles()
                        if p.format() == rs.format.motion_xyz32f]
            cfg = rs.config(); cfg.enable_device(device.get_info(rs.camera_info.serial_number))
            chosen = {}
            for name, kind, desired in (("gyro", rs.stream.gyro, 200), ("accel", rs.stream.accel, 63)):
                options = [p for p in profiles if p.stream_type() == kind]
                if not options:
                    raise RuntimeError("Camera sem stream " + name)
                profile = min(options, key=lambda p: abs(p.fps()-desired))
                cfg.enable_stream(kind, profile.stream_index(), rs.format.motion_xyz32f, profile.fps())
                chosen[name] = profile.fps()
            self.info = dict(device=device.get_info(rs.camera_info.name), serial=device.get_info(rs.camera_info.serial_number),
                             firmware=device.get_info(rs.camera_info.firmware_version), profiles=chosen,
                             bno_address=hex(self.bno.address), bno_saved_mode=self.saved[0],
                             bno_saved_units=self.saved[1], bno_mode="IMUPLUS")
            self.pipe = rs.pipeline(self.context)
            active = self.pipe.start(cfg, self.callback)
            ext = active.get_stream(rs.stream.accel).get_extrinsics_to(active.get_stream(rs.stream.gyro))
            self.rotation = list(ext.rotation)  # SDK: matriz column-major.
            if len(self.rotation) != 9 or not all(math.isfinite(v) for v in self.rotation):
                raise RuntimeError("Extrinsecos accel/gyro invalidos")
            self.info["accel_to_gyro_rotation_column_major"] = self.rotation
            self.started = time.monotonic()
        except Exception:
            self.close(); raise

    def callback(self, frame):
        try:
            if not frame.is_motion_frame(): return
            kind = frame.get_profile().stream_type()
            name = "gyro" if kind == self.rs.stream.gyro else "accel" if kind == self.rs.stream.accel else None
            if name is None: return
            vec = frame.as_motion_frame().get_motion_data()
            self.rows.put_nowait(dict(kind=name, host=time.monotonic(), device=frame.get_timestamp()/1000,
                                     domain=str(frame.get_frame_timestamp_domain()), seq=frame.get_frame_number(),
                                     xyz=(vec.x, vec.y, vec.z)))
        except queue.Full:
            self.error = "Fila IMU cheia: amostras perdidas"
        except Exception as exc:
            self.error = "Callback IMU: " + str(exc)

    def read(self):
        if self.error: raise RuntimeError(self.error)
        start = time.monotonic()
        heading = self.bno.ler_orientacao()
        end = time.monotonic()
        if end-start > .10: raise RuntimeError("Leitura BNO demorou mais de100ms")
        if end-self.health_at > .2:
            cal = self.bno.ler_calibracao()
            self.cal = (cal.system, cal.gyro, cal.accel, cal.mag)
            status, error = self.bno.read_system_health()
            if status != 5 or error or self.bno.read_operation_mode() != 8:
                raise RuntimeError(f"Saude BNO invalida: status={status},erro={error}")
            self.health_at = end
        rows = []
        while not self.rows.empty():
            row = self.rows.get_nowait(); rows.append(row)
            if row["kind"] == "gyro": self.latest_gyro = row
            else:
                row["gyro_frame_xyz"] = tuple(sum(self.rotation[i+3*j]*row["xyz"][j] for j in range(3)) for i in range(3))
                self.latest_accel = row
        return rows, dict(host=(start+end)/2, heading=heading.heading, pitch=heading.pitch, roll=heading.roll, cal=self.cal)

    def close(self):
        errors = []
        if self.pipe is not None:
            try: self.pipe.stop()
            except Exception as exc: errors.append("Liberar camera: " + str(exc))
            self.pipe = None
        if self.bno is not None:
            try:
                if self.saved is not None:
                    mode, units = self.saved
                    self.bno.write_register(OPR_MODE_REGISTER, CONFIG_MODE); time.sleep(.025)
                    self.bno.write_register(UNIT_SEL_REGISTER, units)
                    self.bno.write_register(OPR_MODE_REGISTER, mode); time.sleep(.030)
            except Exception as exc: errors.append("Restaurar BNO: " + str(exc))
            finally: self.bno.close(); self.bno = None
        if errors: raise RuntimeError("; ".join(errors))


class SimSource:
    def open(self):
        self.started = self.last = time.monotonic()
        self.angle = self.turn_until = 0
        self.rate = 0; self.seq = 0
        self.latest_gyro = self.latest_accel = None
        self.info = dict(simulated=True, device="SIMULADO — nenhum hardware")

    def read(self):
        now = time.monotonic(); self.seq += 1
        rate = self.rate if now < self.turn_until else 0
        self.angle += rate*(now-self.last); self.last = now
        # Camera com Y para baixo; bias conhecido sintetico de +0,25deg/s.
        g = dict(kind="gyro", host=now, device=now-self.started, domain="SIM", seq=self.seq,
                 xyz=(0., math.radians(rate+.25), 0.))
        a = dict(kind="accel", host=now, device=now-self.started, domain="SIM", seq=self.seq, xyz=(0., -9.80665, 0.))
        self.latest_gyro, self.latest_accel = g, a
        return [g, a], dict(host=now, heading=self.angle % 360, pitch=0., roll=0., cal=(0,3,3,0))

    def turn(self, sign):
        self.rate = sign*50; self.turn_until = time.monotonic()+.6

    def close(self): pass


class Recorder:
    def __init__(self, base, simulated, info):
        self.path = Path(base)/(datetime.now().strftime("%Y%m%d_%H%M%S_")+uuid.uuid4().hex[:8])
        self.path.mkdir(parents=True, exist_ok=False)
        self.files = []
        self.writers = {}
        try:
            for name, fields in (("camera_imu", ("host_s","device_s","domain","seq","kind","x","y","z")),
                                 ("bno", ("host_s","heading_deg","pitch_deg","roll_deg","SYS","GYR","ACC","MAG")),
                                 ("fusao", ("host_s","bno_deg","camera_deg","fused_deg","valid","skew_ms","status"))):
                file = (self.path/(name+".csv")).open("w", newline="", encoding="utf-8")
                self.files.append(file); self.writers[name] = csv.writer(file); self.writers[name].writerow(fields)
            self.events = (self.path/"eventos.jsonl").open("w", encoding="utf-8"); self.files.append(self.events)
            (self.path/"metadados.json").write_text(json.dumps(dict(timestamp=datetime.now().astimezone().isoformat(),
                simulated=simulated, info=info, camera_units={"gyro":"rad/s","accel":"m/s2"},
                software_pairing=True, fusion_settings=info.get("fusion_settings",{}), bno_mount="centro", camera_mount="dianteira acima do LiDAR",
                limits="giro plano relativo; sem ganho de precisao validado; sem translacao"), indent=2), encoding="utf-8")
        except Exception:
            self.close(); raise

    def event(self, name, data):
        self.events.write(json.dumps(dict(timestamp=datetime.now().astimezone().isoformat(), host_s=time.monotonic(),
                                         event=name, data=data), ensure_ascii=False)+"\n")
        for file in self.files: file.flush()

    def close(self):
        for file in self.files: file.close()


class Worker(threading.Thread):
    def __init__(self, simulated=False, serial=None, output=None):
        super().__init__(daemon=True, name="fusao-imus")
        self.simulated, self.serial = simulated, serial
        self.output = Path(output or Path(__file__).parent/"registros_fusao_imus")
        self.commands = queue.Queue(); self.updates = queue.Queue(maxsize=1)
        self.quit = threading.Event(); self.source = self.record = None
        self.fusion = Fusion(); self.note = "Leituras paradas"; self.last_bno = {}
        self.last_flush = 0

    def send(self, action, value=None): self.commands.put((action, value))

    def stop_reading(self):
        errors = []
        if self.source:
            try: self.source.close()
            except Exception as exc: errors.append(str(exc))
            self.source = None
        if self.record:
            try: self.record.event("stop", self.fusion.snapshot()); self.record.close()
            except Exception as exc: errors.append(str(exc))
            self.record = None
        self.fusion.invalidate("Leituras paradas")
        if errors: raise RuntimeError("; ".join(errors))

    def handle(self, action, value):
        if action == "start":
            if self.source: return
            self.fusion = Fusion(tau=self.fusion.tau,bno_sign=self.fusion.sign); self.last_bno = {}
            self.source = SimSource() if self.simulated else RealSource(self.serial)
            self.source.open()
            self.source.info["fusion_settings"] = dict(tau_s=self.fusion.tau,bno_sign=self.fusion.sign)
            self.record = Recorder(self.output, self.simulated, self.source.info)
            self.note = "Calibre com o carrinho parado"; self.record.event("start", self.source.info)
        elif action == "stop": self.stop_reading(); self.note = "Leituras paradas"
        elif action == "calibrate":
            if not self.source: raise ValueError("Inicie as leituras primeiro")
            if self.last_bno.get("cal", (0,0,0,0))[1:3] != (3,3):
                raise ValueError("Aguarde GYR=3 e ACC=3; calibre no teste BNO se necessario")
            self.fusion.begin_calibration(time.monotonic())
        elif action == "confirm": self.fusion.confirm()
        elif action == "zero": self.fusion.zero()
        elif action == "sign":
            self.fusion.sign = value; self.fusion.invalidate("Sinal BNO alterado")
        elif action == "tau":
            self.fusion.tau = max(.2, min(5., round(self.fusion.tau+value, 1)))
        elif action == "save":
            if not self.record: raise ValueError("Inicie leituras para gerar registro")
            self.record.event("save", self.fusion.snapshot()); self.note = "Registros salvos (automaticos durante leitura)"
        elif action == "turn" and self.simulated and self.source: self.source.turn(value)
        if self.note.startswith("AVISO:"): self.note = ""
        if self.record: self.record.event(action, dict(value=value, snapshot=self.fusion.snapshot()))

    def acquire(self):
        rows, bno = self.source.read(); self.last_bno = bno
        for row in rows:
            self.record.writers["camera_imu"].writerow((row["host"],row["device"],row["domain"],row["seq"],row["kind"],*row["xyz"]))
            if row["kind"] == "gyro":
                self.fusion.gyro(row["host"], row["device"], tuple(math.degrees(x) for x in row["xyz"]),row["domain"],row["seq"])
        self.record.writers["bno"].writerow((bno["host"],bno["heading"],bno["pitch"],bno["roll"],*bno["cal"]))
        now = time.monotonic()
        g, a = self.source.latest_gyro, self.source.latest_accel
        if now-self.source.started > 1800: raise RuntimeError("Limite de30min: registros finalizados")
        if g and a:
            if now-g["host"] > .15 or now-a["host"] > .15:
                self.fusion.invalidate("IMU camera atrasada")
            elif bno["cal"][1:3] != (3,3):
                self.fusion.invalidate("BNO: GYR/ACC nao estao em3")
            else:
                before = self.fusion.calibrating
                self.fusion.calibrate_sample(bno["host"], tuple(math.degrees(x) for x in g["xyz"]), a.get("gyro_frame_xyz",a["xyz"]), bno["heading"], (bno["pitch"], bno["roll"]))
                if before and not self.fusion.calibrating:
                    self.record.event("calibrated", self.fusion.snapshot())
                self.fusion.bno(bno["host"], bno["heading"], (bno["pitch"], bno["roll"]))
        elif now-self.source.started > 2:
            raise RuntimeError("Camera nao entregou gyro/accel")
        self.fusion.check_fresh(now)
        snap = self.fusion.snapshot()
        self.record.writers["fusao"].writerow((bno["host"],snap["bno_deg"],snap["camera_deg"],snap["fused_deg"],snap["valid"],snap["skew_ms"],snap["status"]))
        if now-self.last_flush > 1:
            for file in self.record.files: file.flush()
            self.last_flush = now

    def publish(self):
        data = self.fusion.snapshot()
        data.update(active=self.source is not None, note=self.note, bno=self.last_bno,
                    path=str(self.record.path) if self.record else "", simulated=self.simulated)
        if self.source:
            data["info"] = self.source.info
            data["gyro"] = self.source.latest_gyro
            data["accel"] = self.source.latest_accel
        try: self.updates.get_nowait()
        except queue.Empty: pass
        self.updates.put_nowait(data)

    def run(self):
        try:
            while not self.quit.is_set():
                try:
                    while not self.commands.empty():
                        action, value = self.commands.get_nowait()
                        try: self.handle(action, value)
                        except ValueError as exc: self.note = "AVISO: " + str(exc)
                    if self.source:
                        try: self.acquire()
                        except ValueError as exc:
                            self.fusion.invalidate(str(exc)); self.note = str(exc)
                    self.publish()
                except Exception as exc:
                    self.note = "ERRO: " + str(exc)
                    try: self.stop_reading()
                    except Exception as close_error: self.note += "; " + str(close_error)
                    self.publish()
                self.quit.wait(.02)
        finally:
            try: self.stop_reading()
            except Exception as exc: self.note = "ERRO ao fechar: " + str(exc); print(self.note, flush=True)


class Application:
    def __init__(self, root, worker):
        self.root, self.worker = root, worker
        self.closed = False; self.data = {}; self.history = deque(maxlen=240)
        configurar_janela_touch(root); root.title("Fusao IMUs — experimental")
        root.grid_columnconfigure(0, weight=1)
        root.grid_rowconfigure(1, weight=1, minsize=0)
        root.grid_rowconfigure(2, weight=0, minsize=64)
        self.status = tk.StringVar(value="SIMULADO" if worker.simulated else "Sensores parados — sem motores")
        # Mensagens longas nunca podem tomar o espaco dos comandos.
        tk.Label(root, textvariable=self.status, font=("Sans", -19, "bold"), fg="#a02222",
                 wraplength=825, height=2, anchor="w").grid(row=0, column=0, sticky="ew", pady=2)
        self.footer = foot = tk.Frame(root)
        foot.grid(row=2, column=0, sticky="ew", padx=4, pady=(4,12))
        foot.grid_rowconfigure(0, minsize=48)
        self.footer_buttons = {}
        for col, (name, action) in enumerate((("INICIAR LEITURAS","start"),("CALIBRAR 5s","calibrate"),("ZERAR","zero"),("PARAR","stop"))):
            foot.grid_columnconfigure(col, weight=1, uniform="commands")
            button = self.button(foot, name, lambda a=action: worker.send(a))
            button.grid(row=0, column=col, sticky="nsew", padx=3)
            self.footer_buttons[name] = button
        style = ttk.Style(root); style.configure("Fusion.TNotebook.Tab",font=("Sans",-20),padding=(12,5))
        self.book = ttk.Notebook(root, style="Fusion.TNotebook"); self.book.grid(row=1, column=0, sticky="nsew")
        self.pages = []
        for name in ("Giro", "Montagem", "Diagnostico"):
            page = tk.Frame(self.book); self.book.add(page,text=name); self.pages.append(page)
        self.build_giro(); self.build_mount(); self.build_diag()
        root.protocol("WM_DELETE_WINDOW",self.close); root.bind("<Escape>",lambda e:self.close())
        for sig in (signal.SIGINT, signal.SIGTERM): signal.signal(sig, lambda *_:root.after(0,self.close))
        self.job = root.after(80,self.poll)

    @staticmethod
    def button(parent, text, command):
        return tk.Button(parent,text=text,command=command,font=("Sans",-19,"bold"),pady=7)

    def build_giro(self):
        p = self.pages[0]; line = tk.Frame(p); line.pack(fill="x",padx=8)
        self.angles = []
        for name, color in (("BNO055","#245c99"),("D435i","#b65308"),("FUNDIDO","#167040")):
            col = tk.Frame(line); col.pack(side="left",fill="x",expand=True)
            tk.Label(col,text=name,fg=color,font=("Sans",-23,"bold")).pack()
            value = tk.StringVar(value="—")
            tk.Label(col,textvariable=value,fg=color,font=("Sans",-40,"bold")).pack()
            self.angles.append(value)
        self.turn_text = tk.StringVar(value="Calibre; depois confirme um giro horario")
        tk.Label(p,textvariable=self.turn_text,font=("Sans",-20,"bold"),wraplength=825).pack()
        self.canvas = tk.Canvas(p,bg="#f8f8f8",height=130,highlightthickness=0); self.canvas.pack(fill="both",expand=True,padx=8,pady=4)
        tk.Label(p,text="Comparacao relativa — precisao ainda NAO validada",font=("Sans",-17),fg="#a02222").pack()

    def build_mount(self):
        p=self.pages[1]
        tk.Label(p,text="BNO: centro do chassi  |  D435i: dianteira / acima do LiDAR\nGiro PLANO: nao somamos aceleracoes em posicoes diferentes.",
                 font=("Sans",-20),justify="left",wraplength=825).pack(padx=8,pady=5)
        self.axis_text=tk.StringVar(value="Eixo vertical da camera: aguarda repouso de5s")
        tk.Label(p,textvariable=self.axis_text,font=("Sans",-19),wraplength=825,height=1).pack(padx=8,pady=4)
        self.inverted=tk.BooleanVar()
        tk.Checkbutton(p,text="Inverter sentido do heading BNO (exige recalibrar)",variable=self.inverted,font=("Sans",-19),
                       command=lambda:self.worker.send("sign",-1 if self.inverted.get() else 1)).pack(anchor="w",padx=8)
        self.button(p,"CONFIRMAR GIRO HORARIO (20–90 graus)",lambda:self.worker.send("confirm")).pack(fill="x",padx=10,pady=5)
        line=tk.Frame(p); line.pack(fill="x",padx=8)
        self.button(line,"tau −",lambda:self.worker.send("tau",-.2)).pack(side="left")
        self.tau=tk.StringVar(value="tau 1.0s: correcao lenta do BNO")
        tk.Label(line,textvariable=self.tau,font=("Sans",-18)).pack(side="left",expand=True)
        self.button(line,"tau +",lambda:self.worker.send("tau",.2)).pack(side="right")
        if self.worker.simulated:
            line=tk.Frame(p); line.pack(fill="x",padx=8)
            for text,sign in (("SIMULAR +30°",1),("SIMULAR −30°",-1)):
                self.button(line,text,lambda s=sign:self.worker.send("turn",s)).pack(side="left",expand=True,fill="x")

    def build_diag(self):
        p=self.pages[2]
        self.diag=tk.StringVar(value="Aguardando sensores")
        # Reservar os botoes da aba antes do texto de diagnostico expansivel.
        line=tk.Frame(p);line.pack(side="bottom",fill="x",padx=8,pady=4)
        self.button(line,"SALVAR REGISTRO",lambda:self.worker.send("save")).pack(side="left")
        self.button(line,"FECHAR",self.close).pack(side="right")
        tk.Label(p,textvariable=self.diag,font=("Sans",-18),justify="left",anchor="nw",wraplength=815).pack(fill="both",expand=True,padx=10,pady=6)

    def draw(self):
        c=self.canvas; c.delete("all"); w,h=c.winfo_width(),c.winfo_height()
        if w<10 or h<10:return
        values=[abs(v) for row in self.history for v in row]; extent=max(100,max(values,default=0)*1.1)
        mid=h/2
        for a in (-90,0,90):
            y=mid-a/extent*(h/2-12);c.create_line(35,y,w-4,y,fill="#cccccc");c.create_text(18,y,text=str(a),font=("Sans",-12))
        for i,color in enumerate(("#245c99","#b65308","#167040")):
            pts=[]
            for j,row in enumerate(self.history):pts.extend((38+j/max(1,239)*(w-42),mid-row[i]/extent*(h/2-12)))
            if len(pts)>=4:c.create_line(*pts,fill=color,width=2)

    def poll(self):
        try:
            data=self.worker.updates.get_nowait();self.data=data
            prefix="SIMULADO | " if data["simulated"] else ""
            status = prefix+(data["note"] if data["note"].startswith("AVISO:") else data["status"] if data["active"] else data["note"])
            self.status.set(" ".join(status.split())[:160])
            for var,key in zip(self.angles,("bno_deg","camera_deg","fused_deg")):
                var.set(f"{data[key]:+.1f}°" if data["calibrated"] and (key!="fused_deg" or data["valid"]) else "—")
            if data["valid"]:
                v=data["fused_deg"];self.turn_text.set("GIRO ~90° (tolerancia ±3°)" if abs(abs(v)-90)<=3 else "+ horario / − anti-horario | ZERAR: nova referencia")
            else:self.turn_text.set("FUSAO NAO VALIDADA — " + ("confirme giro manual" if data["calibrated"] else "calibre parado"))
            if data["active"]:self.history.append((data["bno_deg"],data["camera_deg"],data["fused_deg"]))
            bno=data.get("bno",{});cal=bno.get("cal",("—",)*4)
            g=data.get("gyro") or {};a=data.get("accel") or {}
            skew=data["skew_ms"]
            self.diag.set(f"SYS={cal[0]}  GYR={cal[1]}  ACC={cal[2]}  MAG={cal[3]} | IMUPLUS\n"
                f"Pareamento APROX.: {skew:.1f} ms | lacunas: {data['gaps']}\n" if skew is not None else
                f"SYS={cal[0]} GYR={cal[1]} ACC={cal[2]} MAG={cal[3]} | pareamento pendente\n")
            text=self.diag.get()+f"Gyro camera (rad/s): {tuple(round(v,4) for v in g.get('xyz',()))}\nAccel camera (m/s²): {tuple(round(v,3) for v in a.get('xyz',()))}\n"
            text+=f"Aviso: {data['note']}\nRegistros: {Path(data['path']).name if data['path'] else 'sem sessao'}\n"
            text+="Sem sincronismo HW, sem translacao, sem motores. Ganho nao medido."
            self.diag.set(text)
            axis=data["axis"];self.axis_text.set("Eixo horario camera: "+str(tuple(round(v,3) for v in axis)) if axis else "Eixo camera: CALIBRAR5s em piso plano")
            self.tau.set(f"tau {data['tau_s']:.1f}s: maior = mais gyro camera")
            self.draw()
        except queue.Empty:pass
        if not self.closed:self.job=self.root.after(80,self.poll)

    def close(self):
        if self.closed:return
        self.closed=True;self.root.after_cancel(self.job);self.worker.quit.set()
        self.status.set("Fechando sensores e registros...");self.wait_closed()

    def wait_closed(self):
        if self.worker.is_alive():self.root.after(80,self.wait_closed)
        else:self.root.destroy()


def main(argv=None):
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--simular",action="store_true");parser.add_argument("--serial")
    args=parser.parse_args(argv)
    if not show_instructions():return 0
    root=tk.Tk();worker=Worker(args.simular,args.serial);Application(root,worker);worker.start()
    root.mainloop();worker.quit.set();worker.join(3)
    return 0


if __name__=="__main__":raise SystemExit(main())
