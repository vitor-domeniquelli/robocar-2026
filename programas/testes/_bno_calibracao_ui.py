"""Guia visual: somente instrui movimentos manuais; nao escreve no sensor.

Fonte do procedimento: Adafruit BNO055 / device-calibration, acesso20/10/2026.
Desenhos do chassi sao esquematicos, nao confirmam alinhamento dos eixos BNO.
"""
import tkinter as tk
from tkinter import font as tkfont
import math
import time
from _display_ui import configurar_janela_touch

TEMPO_ESTAVEL_SEGUNDOS = 5.0  # Proposta de espera por pose, nao prova de calibracao.


class StablePose:
    """Heuristica Euler: nao detecta translacao nem valida alinhamento dos eixos."""
    def __init__(self):
        self.reset()

    def reset(self):
        self.anchor = None
        self.since = self.last = None
        self.ready = False

    def observe(self, orientation, now):
        if orientation is None:
            self.reset(); return 0.0
        values = (orientation.heading, orientation.pitch, orientation.roll)
        if not all(math.isfinite(v) for v in values):
            self.reset(); return 0.0
        moved = self.anchor is None or any(abs((a-b+180)%360-180)>2.0 for a,b in zip(values,self.anchor))
        if moved or self.last is None or now-self.last>1.0:
            self.anchor=values; self.since=now; self.ready=False
        self.last=now
        elapsed=now-self.since
        self.ready=elapsed>=TEMPO_ESTAVEL_SEGUNDOS
        return elapsed

# titulo, instrucao, desenho, campo cuja leitura precisa ser3 (ou None).
STEPS = [
    ("Antes de mover o carrinho", "Desligue a alimentacao do ESC/tracao. Mantenha Pi e BNO ligados por fonte independente. Nao force cabos nem apoie o peso na eletronica.", "safe", None),
    ("GYR — deixe completamente parado", "Apoie o carrinho firme, sem vibracao. Nao toque durante alguns segundos. Aguarde GYR=3; nao existe tempo garantido.", "still", "gyro"),
    ("ACC 1/6 — rodas para baixo", "Olhando o carrinho por cima, deixe-o na posicao normal, com as rodas para baixo, e mantenha imovel por alguns segundos.", "normal", None),
    ("ACC 2/6 — rodas para cima", "Olhando por cima, vire o carrinho 180 graus por uma lateral ate as rodas ficarem para cima. Apoie sem esmagar tela, sensores ou cabos.", "roof", None),
    ("ACC 3/6 — lado esquerdo para baixo", "Olhando o carrinho por cima, tombe-o 90 graus para a ESQUERDA, seguindo a seta. Mantenha firme sem apoiar peso em pecas frageis.", "left", None),
    ("ACC 4/6 — lado direito para baixo", "Olhando o carrinho por cima, tombe-o 90 graus para a DIREITA, seguindo a seta. Mantenha firme e cuide dos cabos.", "right", None),
    ("ACC 5/6 — frente para baixo", "Olhando por cima, tombe o carrinho 90 graus PARA A FRENTE, seguindo a seta para o topo da tela. Use apoio seguro.", "nose", None),
    ("ACC 6/6 — traseira para baixo", "Olhando por cima, tombe o carrinho 90 graus PARA TRAS, seguindo a seta para a base da tela. Use apoio seguro.", "tail", None),
    ("ACC — confira o resultado", "Volte a posicao normal. Aguarde ACC=3. Se nao atingir3, use VOLTAR e repita as posicoes. Clicar em AVANCAR nao calibra o BNO.", "normal", "accel"),
    ("MAG — mova em varias orientacoes", "Segure o conjunto com firmeza: faca movimentos suaves em 8 e varie a inclinacao/rotacao. So girar no plano do chao pode nao bastar. Aguarde MAG=3.", "eight", "mag"),
    ("SYS — verificacao final", "Volte a montagem normal, deixe estabilizar e confira os quatro valores. Se algum cair, volte a etapa correspondente. ZERAR eixos nao calibra; offsets nao sao salvos neste teste.", "still", "all"),
]


# Referencia unica para o operador: ele olha o carrinho por cima e a frente do
# carrinho aponta para o topo da tela. A seta indica para onde tombar o chassi.
ACC_TOP_VIEW = {
    "normal": (None, "RODAS PARA BAIXO — MANTENHA ASSIM"),
    "roof": ("flip", "VIRE 180 GRAUS — RODAS PARA CIMA"),
    "left": ("left", "TOMBE 90 GRAUS PARA A ESQUERDA"),
    "right": ("right", "TOMBE 90 GRAUS PARA A DIREITA"),
    "nose": ("up", "TOMBE 90 GRAUS PARA A FRENTE"),
    "tail": ("down", "TOMBE 90 GRAUS PARA TRAS"),
}


def step_ready(index, calibration, safety=False, mode="ndof"):
    if index == 0:
        return bool(safety)
    field = STEPS[index][3]
    if field is None:
        return True  # Confirmacao manual da pose, nao medicao/calibracao.
    if calibration is None:
        return False
    if field == "all":
        fields = ("gyro", "accel") if mode == "imuplus" else ("system", "gyro", "accel", "mag")
        return all(getattr(calibration, f, None) == 3 for f in fields)
    return getattr(calibration, field, None) == 3


def instruction_text(index, ready, sound_enabled, mode="ndof"):
    """Orientacao sem prometer bipe para poses manuais ou som desligado."""
    base=STEPS[index][1]
    if index == 10 and mode == "imuplus":
        base="Volte a montagem normal e confira GYR/ACC. IMUPLUS nao usa magnetometro. Zerar define referencia, nao calibra."
    field=STEPS[index][3]
    if field is None:return base
    goal="todos os valores em 3" if field=="all" else {"gyro":"GYR=3","accel":"ACC=3","mag":"MAG=3"}[field]
    if field == "all" and mode == "imuplus": goal="GYR=3 e ACC=3"
    if ready:
        return base+f"\nPRONTO: {goal}. Pode avancar; nao precisa esperar outro bipe."
    if sound_enabled:
        return base+f"\nAguarde o buzzer apitar e confira {goal} para avancar. Se ja apitou nesta sessao, acompanhe os valores."
    return base+f"\nSom desligado/indisponivel: aguarde {goal} para avancar. Ative o buzzer na aba Calibracao para ouvir."


class CalibrationGuide:
    """Uma janela de passos, sem loop/thread/leitura de hardware adicional."""
    def __init__(self, root, simulated=False, sound=None, mode="ndof"):
        self.root = root
        self.sound = sound
        self.mode = mode
        self.simulated = simulated
        self.window = None
        self.calibration = None
        self.index = 0
        self.pose = StablePose()
        self.pose_index = None
        self.pose_elapsed = 0.0
        self.pose_announced = False

    def open(self, kind="all"):
        if self.window is not None and self.window.winfo_exists():
            self.window.lift()
            return
        self.target = {"all": 1, "gyro": 1, "accel": 2, "mag": 9}[kind]
        self.index = 0
        self.window = win = tk.Toplevel(self.root)
        self.pose.reset(); self.pose_index=None; self.pose_announced=False
        win.title("BNO055 — calibracao guiada")
        win.transient(self.root)
        configurar_janela_touch(win)
        win.configure(bg="#101820")
        win.grid_columnconfigure(0, weight=1)
        win.grid_rowconfigure(2, weight=1, minsize=0)
        win.grid_rowconfigure(6, weight=0, minsize=64)
        self.title = tk.Label(win, bg="#ffd166", fg="#101820", font=("Sans", -23, "bold"))
        self.title.grid(row=0, column=0, sticky="ew", pady=(6, 2))
        self.status = tk.Label(win, bg="#101820", fg="#68f294", font=("Sans", -22, "bold"), height=1)
        self.status.grid(row=1, column=0, sticky="ew")
        self.canvas = tk.Canvas(win, bg="#1d2a34", highlightthickness=0, height=145)
        self.canvas.grid(row=2, column=0, sticky="nsew", padx=12, pady=4)
        self.canvas.bind("<Configure>", lambda e: self.draw())
        self.text = tk.Label(win, bg="#101820", fg="#ff7777", font=("Sans", -19, "bold"), justify="left", wraplength=810, height=4, anchor="w")
        self.text_font = tkfont.Font(root=win,font=self.text.cget("font"))
        self.text.grid(row=3, column=0, sticky="ew", padx=15, pady=4)
        self.safety = tk.BooleanVar(value=False)
        self.check = tk.Checkbutton(win, text="Confirmei: tracao sem alimentacao / apoio seguro", variable=self.safety,
                                    command=self.refresh, font=("Sans", -19))
        self.check.grid(row=4, column=0, pady=3)
        self.note = tk.Label(win, bg="#101820", fg="#ffcc66", font=("Sans", -15), wraplength=810, height=2, anchor="w")
        self.note.grid(row=5, column=0, sticky="ew", padx=12)
        nav = tk.Frame(win, bg="#101820")
        nav.grid(row=6, column=0, sticky="ew", padx=12, pady=(4,12))
        nav.grid_rowconfigure(0, minsize=48)
        for col in range(3): nav.grid_columnconfigure(col, weight=1, uniform="nav")
        self.back = tk.Button(nav, text="VOLTAR", command=self.previous, font=("Sans", -22, "bold"))
        self.back.grid(row=0, column=0, sticky="nsew", padx=4, ipady=5)
        tk.Button(nav, text="FECHAR GUIA", command=self.close, font=("Sans", -20, "bold")).grid(row=0, column=1, sticky="nsew", padx=4, ipady=5)
        self.next = tk.Button(nav, text="AVANCAR", command=self.advance, font=("Sans", -22, "bold"), bg="#159447", fg="white")
        self.next.grid(row=0, column=2, sticky="nsew", padx=4, ipady=5)
        win.protocol("WM_DELETE_WINDOW", self.close)
        win.bind("<Escape>", lambda e: self.close())
        win.bind("<Configure>", lambda e: self.text.configure(wraplength=max(350, win.winfo_width()-40)) if e.widget is win else None)
        self.refresh()

    def update(self, calibration, orientation=None):
        self.calibration = calibration
        if self.window is not None and self.window.winfo_exists() and 2 <= self.index <= 7:
            if self.pose_index != self.index:
                self.pose.reset(); self.pose_index=self.index; self.pose_announced=False
            self.pose_elapsed=self.pose.observe(orientation,time.monotonic())
            if self.pose.ready and not self.pose_announced and self.sound is not None and self.sound.enabled and not self.sound.error:
                self.sound.play("ready"); self.pose_announced=True
        if self.window is not None and self.window.winfo_exists(): self.refresh()

    def refresh(self):
        title, _, _, _ = STEPS[self.index]
        component = ("PREPARACAO — SEGURANCA" if self.index == 0 else
                     "GYR — GIROSCOPIO" if self.index == 1 else
                     "ACC — ACELEROMETRO" if self.index <= 8 else
                     "MAG — MAGNETOMETRO" if self.index == 9 else
                     "SYS — VERIFICACAO DO SISTEMA")
        if self.index == 10 and self.mode == "imuplus":
            component="IMUPLUS — PRONTIDAO GYR/ACC"
            title="Verificacao final sem bussola"
        self.title.config(text=component + "\n" + title)
        prefix = "SIMULACAO — " if self.simulated else ""
        status = self.calibration.compact() if self.calibration else "Aguardando leitura do sensor"
        if self.mode == "imuplus" and self.calibration:
            status=f"IMU: GYR {self.calibration.gyro}/3 ACC {self.calibration.accel}/3"
        self.status.config(text=prefix+status)
        if self.index == 0: self.check.grid()
        else: self.check.grid_remove()
        ready = step_ready(self.index, self.calibration, self.safety.get(), self.mode)
        sound_enabled=bool(self.sound is not None and self.sound.enabled and not self.sound.error)
        instruction = instruction_text(self.index,ready,sound_enabled,self.mode)
        wrap = max(350, self.window.winfo_width()-40) if self.window.winfo_width()>1 else 810
        lines = 0
        for paragraph in instruction.split("\n"):
            line = ""; lines += 1
            for word in paragraph.split():
                candidate = (line+" "+word).strip()
                if line and self.text_font.measure(candidate)>wrap:
                    lines += 1; line = word
                else: line = candidate
        self.text.config(text=instruction,wraplength=wrap,height=min(5,max(1,lines)))
        self.next.config(state="normal" if ready else "disabled", text="CONCLUIR" if self.index == 10 else "AVANCAR")
        self.back.config(state="normal" if self.index else "disabled")
        note = "Leitura real determina calibracao; etapas de posicao sao confirmacoes manuais."
        if 2 <= self.index <= 8:
            note = "Se BNO estiver inclinado no chassi, alinhe tambem os eixos do MODULO em +/-X, +/-Y, +/-Z."
        if 2 <= self.index <= 7:
            if self.pose_index != self.index:
                self.pose.reset(); self.pose_index=self.index; self.pose_announced=False; self.pose_elapsed=0.0
            pose_note = ("POSICAO ESTAVEL: pode avancar. " if self.pose.ready else
                         f"Mantenha a pose estavel: {min(self.pose_elapsed,TEMPO_ESTAVEL_SEGUNDOS):.1f}/{TEMPO_ESTAVEL_SEGUNDOS:g}s. ")
            note=pose_note+("Bipe ao completar (som ativado)." if sound_enabled else "Ative o buzzer para ouvir.")+"\nEstabilidade estimada pelos angulos; nao confirma pose correta nem ACC=3."
        if self.index == 10 and ready:
            note = ("GYR/ACC em3 AGORA. Valide deriva e giro manual; nao garante precisao." if self.mode == "imuplus" else
                    "Sensor informa3/3/3/3 AGORA. Nao e garantia de precisao nem gravacao permanente.")
        self.note.config(text=note, fg="#ff7777" if 2 <= self.index <= 7 else "#ffcc66",
                         font=("Sans", -15, "bold") if 2 <= self.index <= 7 else ("Sans", -15))
        self.draw()

    def advance(self):
        if not step_ready(self.index, self.calibration, self.safety.get(), self.mode): return
        if self.index == 10: self.close(); return
        self.index = self.target if self.index == 0 else self.index+1
        if self.index == 9 and self.mode == "imuplus": self.index = 10
        if self.sound is not None: self.sound.play("step")
        self.refresh()

    def previous(self):
        self.index = max(0, self.index-1)
        if self.index == 9 and self.mode == "imuplus": self.index = 8
        if self.sound is not None: self.sound.play("step")
        self.refresh()

    def close(self):
        if self.window is not None:
            # Cancela somente timers registrados por esta janela (fullscreen).
            commands = set(self.window._tclCommands or ())
            for job in self.window.tk.splitlist(self.window.tk.call("after", "info")):
                script = self.window.tk.call("after", "info", job)[0]
                if self.window.tk.splitlist(script)[0] in commands:
                    self.window.after_cancel(job)
            self.window.destroy()
            self.window = None

    def draw(self):
        """Diagramas vetoriais nativos: carrinho, apoio, poses e trajetoria8."""
        c = self.canvas
        c.delete("all")
        w, h = max(300, c.winfo_width()), max(110, c.winfo_height())
        x, y = w*.45, h*.48
        scale = min(1., h/160)
        pose = STEPS[self.index][2]
        import math

        if pose in ACC_TOP_VIEW:
            direction, label = ACC_TOP_VIEW[pose]
            cx, cy = w*.50, h*.52
            body_w = min(54., w*.09)
            body_h = min(66., h*.48)
            # Planta constante: frente do carrinho sempre para o topo da tela.
            c.create_text(w/2, 13, text="VISAO DE CIMA — FRENTE NO TOPO",
                          fill="white", font=("Sans", -14, "bold"),
                          tags=("acc_top_view",))
            c.create_polygon(cx-body_w/2, cy-body_h/2+8,
                             cx-body_w*.34, cy-body_h/2,
                             cx+body_w*.34, cy-body_h/2,
                             cx+body_w/2, cy-body_h/2+8,
                             cx+body_w/2, cy+body_h/2,
                             cx-body_w/2, cy+body_h/2,
                             fill="#62d9ff", outline="white", width=2,
                             tags=("acc_car",))
            for wx in (cx-body_w/2-7, cx+body_w/2+7):
                for wy in (cy-body_h*.25, cy+body_h*.25):
                    c.create_rectangle(wx-6, wy-10, wx+6, wy+10,
                                       fill="#111", outline="white",
                                       tags=("acc_car",))
            c.create_line(cx, cy-body_h/2+17, cx, cy-body_h/2-7,
                          fill="#ffd166", width=5, arrow="last",
                          arrowshape=(12, 14, 6), tags=("acc_front",))
            c.create_text(cx, cy+3, text="CARRINHO", fill="#101820",
                          font=("Sans", -11, "bold"), tags=("acc_car",))

            arrow_color = "#ffcf4a"
            if direction in ("left", "right"):
                start_x = cx-body_w/2-10 if direction == "left" else cx+body_w/2+10
                end_x = start_x-95 if direction == "left" else start_x+95
                c.create_line(start_x, cy, end_x, cy, fill=arrow_color, width=9,
                              arrow="last", arrowshape=(20, 24, 10),
                              tags=("acc_tilt_arrow", direction))
            elif direction in ("up", "down"):
                arrow_x = cx+body_w/2+72
                start_y = cy+28 if direction == "up" else cy-28
                end_y = start_y-68 if direction == "up" else start_y+68
                c.create_line(arrow_x, start_y, arrow_x, end_y,
                              fill=arrow_color, width=9, arrow="last",
                              arrowshape=(20, 24, 10),
                              tags=("acc_tilt_arrow", direction))
            elif direction == "flip":
                x0, y0, x1, y1 = cx+body_w/2+25, cy-39, cx+body_w/2+105, cy+41
                c.create_arc(x0, y0, x1, y1, start=55, extent=255,
                             style="arc", outline=arrow_color, width=7,
                             tags=("acc_tilt_arrow", "flip"))
                c.create_polygon(x1-9, y0+12, x1+10, y0+17, x1-2, y0+32,
                                 fill=arrow_color, outline=arrow_color,
                                 tags=("acc_tilt_arrow", "flip"))
            c.create_text(w/2, h-13, text=label, fill="#ffd166",
                          font=("Sans", -16, "bold"),
                          tags=("acc_direction_label",))
            return

        angle = {"roof": 180, "nose": 90, "tail": -90}.get(pose, 0)
        def point(a,b):
            r=math.radians(angle)
            return (x+scale*(a*math.cos(r)-b*math.sin(r)), y+scale*(a*math.sin(r)+b*math.cos(r)))
        def polygon(coords, **kw):
            flat=[v for p in coords for v in point(*p)]
            c.create_polygon(*flat, **kw)
        if pose == "eight":
            points=[]
            for i in range(101):
                t=i*2*math.pi/100
                points.extend((w*.5+w*.28*math.sin(t), h*.5+h*.32*math.sin(2*t)))
            c.create_line(*points, fill="#62d9ff", width=4, smooth=True, arrow="last")
            x=w*.22; y=h*.48; scale*=.65
        polygon([(-65,-16),(40,-16),(65,0),(65,18),(-65,18)],fill="#62d9ff",outline="white",width=2)
        polygon([(-24,-16),(-12,-36),(23,-36),(40,-16)],fill="#34536b",outline="white")
        for a in (-40,40):
            q=point(a,18); rr=12*scale
            c.create_oval(q[0]-rr,q[1]-rr,q[0]+rr,q[1]+rr,fill="#111",outline="white",width=2)
        tip=point(72,0)
        c.create_text(tip[0]+20,tip[1],text="AV",fill="#ffd166",font=("Sans",-14,"bold"))
        label={"safe":"TRACAO DESLIGADA — MOVIMENTOS MANUAIS",
               "still":"MANTENHA IMOVEL",
               "eight":"MOVIMENTO EM8 + INCLINACOES"}[pose]
        c.create_text(w/2,h-15,text=label,fill="#ffd166",font=("Sans",-18,"bold"))
