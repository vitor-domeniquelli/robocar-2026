#!/usr/bin/env python3
"""Teste independente do buzzer passivo: ligar/desligar e frequencia ao vivo.

Nao usa BNO, Hall, PCA, servo ou motor. GPIO20 abre so ao clicar LIGAR.
"""

if __name__ == "__main__":
    import sys as _sys_sim
    if any(a in ("-simulacao", "--simulacao", "--simular") for a in _sys_sim.argv[1:]):
        from _simulacao_local import preparar_execucao
        preparar_execucao(__file__)

import argparse
import os
import signal
import sys
import tkinter as tk
from _display_ui import configurar_janela_touch, criar_area_rolavel
from _buzzer_calibracao import RP1Buzzer, GPIO

MIN_HZ, MAX_HZ, DEFAULT_HZ, STEP_HZ = 100, 5000, 1000, 100
BG = "#101820"


def clamp_hz(value):
    return max(MIN_HZ,min(MAX_HZ,round(float(value))))


class ContinuousDriver(RP1Buzzer):
    def set_frequency(self, hz):
        # lgpio substitui PWM infinito no proximo ciclo. Nao parar antes do
        # primeiro inicio: sem registroPWM, tx_pwm(0,0) pode darBAD_PWM_MICROS.
        self._check(self.api.tx_pwm(self.handle,GPIO,hz,50,0,0))
        self._started=True

    def stop(self):
        if not getattr(self,"_started",False):
            self._check(self.api.gpio_write(self.handle,GPIO,self.idle))
            return
        super().stop()
        self._started=False


class SimulatedDriver:
    def set_frequency(self,hz): pass
    def close(self): pass


class BuzzerController:
    def __init__(self,factory,frequency=DEFAULT_HZ):
        self.factory=factory
        self.driver=None
        self.frequency=clamp_hz(frequency)

    @property
    def on(self): return self.driver is not None

    def set_frequency(self,value):
        self.frequency=clamp_hz(value)
        if self.on:
            try: self.driver.set_frequency(self.frequency)
            except Exception:
                self.off()
                raise

    def start(self):
        if self.on: return
        self.driver=self.factory()
        try: self.driver.set_frequency(self.frequency)
        except Exception:
            self.off()
            raise

    def off(self):
        driver,self.driver=self.driver,None
        if driver is not None: driver.close()


class FrequencyControl(tk.Canvas):
    """Trilho/cursor/botoes sempre desenhados, sem depender do tema TkScale."""
    def __init__(self,parent,command,value=DEFAULT_HZ):
        super().__init__(parent,height=76,bg=BG,highlightthickness=0)
        self.command=command
        self.value=clamp_hz(value)
        self.dragging=False
        self.bind("<Configure>",lambda e:self.draw())
        self.bind("<Expose>",lambda e:self.draw())
        self.bind("<ButtonPress-1>",self.press)
        self.bind("<B1-Motion>",self.drag)
        self.bind("<ButtonRelease-1>",lambda e:setattr(self,"dragging",False))

    def get(self):return self.value

    def set(self,value):
        self.value=clamp_hz(value)
        self.draw()

    def bounds(self):
        return 150,max(210,self.winfo_width()-150)

    def at_x(self,x):
        left,right=self.bounds()
        self.command(clamp_hz(MIN_HZ+(x-left)/(right-left)*(MAX_HZ-MIN_HZ)))

    def press(self,event):
        if event.x < 125:self.command(self.value-STEP_HZ)
        elif event.x > self.winfo_width()-125:self.command(self.value+STEP_HZ)
        else:
            self.dragging=True
            self.at_x(event.x)

    def drag(self,event):
        if self.dragging:self.at_x(event.x)

    def draw(self):
        self.delete("all")
        w=max(300,self.winfo_width())
        left,right=self.bounds()
        for x,label in ((2,"−100Hz"),(w-123,"+100Hz")):
            self.create_rectangle(x,8,x+120,68,fill="#34536b",outline="#62d9ff",width=2,tags="button")
            self.create_text(x+60,38,text=label,fill="white",font=("Sans",-23,"bold"))
        self.create_rectangle(left,20,right,56,fill="#c9d6df",outline="white",width=2,tags="track")
        position=left+(right-left)*(self.value-MIN_HZ)/(MAX_HZ-MIN_HZ)
        self.create_rectangle(left,20,position,56,fill="#2d7dd2",outline="",tags="fill")
        self.create_rectangle(position-20,8,position+20,68,fill="#ffd166",outline="white",width=3,tags="thumb")
        self.create_line(position,24,position,52,fill="#101820",width=3)


INSTRUCTIONS = """BUZZER PASSIVO — TESTE INDEPENDENTE

CONEXOES (ALTERAR FIOS SOMENTE COM TUDO DESLIGADO)
Modulo RoboCore completo: VCC ->3V3/pino fisico1; SINAL/I/O ->GPIO20/pino38;
GND ->GND/pino39. Conferir serigrafia. Nao usar5V ou V+5,8V do PCA nessa ligacao.
GPIO20 e numeracaoBCM e corresponde ao pino fisico38.

COMANDOS
O programa inicia DESLIGADO e nao abreGPIO ate clicar LIGAR.
LIGAR: som continuo na frequencia selecionada.
DESLIGAR: para e liberaGPIO20.
Barra:100 a5000Hz, ajuste1Hz. Botoes -100Hz/+100Hz mudam em100Hz.
A frequencia pode ser alterada DURANTE o som, sem desligar primeiro.
50% de duty fixo. Frequencia muda o tom, nao e controle de volume.

SEGURANCA E LIMITACOES
Feche/desative o buzzer do testeBNO antes: ambos usamGPIO20 e nao devem
disputar o pino. Falha/ocupacao sera mostrada na tela. Nao force liberacao.
Este programa nao controla motor/servo/PCA/BNO/Hall. Mantenha tracao desligada.
Evite som prolongado perto do ouvido. A faixa e de teste, nao faixa acustica
garantida pelo fornecedor. Volume/polaridade/resposta fisicos ainda precisam
ser verificados. Padrao repouso alto; --buzzer-ativo-alto permite outra revisao.
Fechar/ESC/SIGTERM pede desligamento; gestos do painel retornam a selecao.
Desligar por software nao substitui desconectar alimentacao se houver falha.
--simular nao abreGPIO nem produz som.
"""


def show_instructions():
    if sys.platform.startswith("linux") and not(os.getenv("DISPLAY") or os.getenv("WAYLAND_DISPLAY")):
        print(INSTRUCTIONS+"\nSEM SESSAO GRAFICA: nenhumGPIO sera aberto.")
        return False
    try: win=tk.Tk()
    except tk.TclError as exc:
        print(INSTRUCTIONS+f"\nJanela indisponivel:{exc}; nenhumGPIO sera aberto.")
        return False
    win.title("Buzzer — instrucoes")
    configurar_janela_touch(win)
    result=[False]
    def finish(accepted=False):
        result[0]=accepted
        for job in win.tk.splitlist(win.tk.call("after","info")): win.tk.call("after","cancel",job)
        win.destroy()
    controls=tk.Frame(win)
    controls.pack(side="bottom",fill="x",padx=10,pady=10)
    tk.Button(controls,text="CANCELAR",font=("Sans",-23),command=finish).pack(side="left",ipady=6)
    tk.Button(controls,text="ENTENDI — INICIAR DESLIGADO",font=("Sans",-22),
              command=lambda:finish(True)).pack(side="right",ipady=6)
    area=criar_area_rolavel(win)
    tk.Label(area,text=INSTRUCTIONS,font=("Sans",-19),justify="left",wraplength=780).pack(padx=12,pady=12)
    win.protocol("WM_DELETE_WINDOW",finish)
    win.mainloop()
    return result[0]


class Application:
    def __init__(self,root,controller,simulated=False):
        self.root=root
        self.controller=controller
        self.closed=False
        configurar_janela_touch(root)
        root.title("Buzzer — frequencia")
        root.configure(bg=BG)
        root.grid_columnconfigure(0,weight=1)
        root.grid_rowconfigure(3,weight=1,minsize=0)
        # Somente a leitura grande cede espaco; liga/desliga ficam reservados.
        root.grid_rowconfigure(6,minsize=88)
        root.grid_rowconfigure(7,minsize=26)
        tk.Label(root,text="BUZZER PASSIVO",font=("Sans",-29,"bold"),fg="white",bg=BG).grid(row=0,column=0,pady=(10,2))
        tk.Label(root,text=("SIMULACAO — semGPIO" if simulated else "GPIO20 • pino38 • modulo alimentado em3,3V"),
                 font=("Sans",-18),fg="#c9d6df",bg=BG).grid(row=1,column=0)
        self.state=tk.StringVar(value="DESLIGADO — pronto")
        tk.Label(root,textvariable=self.state,font=("Sans",-22,"bold"),fg="#62d9ff",bg=BG,
                 wraplength=800,height=2).grid(row=2,column=0,sticky="ew",padx=15)
        self.frequency=tk.StringVar(value=f"{controller.frequency} Hz")
        tk.Label(root,textvariable=self.frequency,font=("Sans",-66,"bold"),fg="#ffd166",bg=BG).grid(row=3,column=0)
        adjust=tk.Frame(root,bg=BG)
        adjust.grid(row=4,column=0,sticky="ew",padx=15,pady=5)
        adjust.grid_columnconfigure(0,weight=1)
        self.slider=FrequencyControl(adjust,command=self.change,value=controller.frequency)
        self.slider.set(controller.frequency)
        self.slider.grid(row=0,column=0,sticky="ew")
        tk.Label(root,text="100Hz                         ajuste ao vivo                         5000Hz",
                 font=("Sans",-17),bg=BG,fg="white").grid(row=5,column=0)
        buttons=tk.Frame(root,bg=BG)
        self.buttons=buttons
        buttons.grid(row=6,column=0,sticky="ew",padx=16,pady=10)
        buttons.grid_columnconfigure((0,1),weight=1,uniform="power")
        self.start_button=tk.Button(buttons,text="LIGAR",font=("Sans",-29,"bold"),bg="#159447",fg="white",command=self.start)
        self.start_button.grid(row=0,column=0,sticky="ew",padx=5,ipady=12)
        self.stop_button=tk.Button(buttons,text="DESLIGAR",font=("Sans",-29,"bold"),bg="#c62828",fg="white",command=self.stop)
        self.stop_button.grid(row=0,column=1,sticky="ew",padx=5,ipady=12)
        tk.Label(root,text="Duty50% • somente buzzer • ESC para fechar",font=("Sans",-16),bg=BG,fg="#c9d6df").grid(row=7,column=0,pady=(0,7))
        root.protocol("WM_DELETE_WINDOW",self.close)
        root.bind("<Escape>",lambda e:self.close())

    def failed(self,exc):
        self.state.set(f"FALHA — {exc}. Confira ligacao/ocupacaoGPIO20.")
        self.start_button.config(state="normal")

    def change(self,value):
        if self.closed:return
        try:
            target=clamp_hz(value)
            if target != self.controller.frequency: self.controller.set_frequency(target)
            self.frequency.set(f"{self.controller.frequency} Hz")
            if round(self.slider.get()) != self.controller.frequency: self.slider.set(self.controller.frequency)
        except Exception as exc:self.failed(exc)

    def start(self):
        try:
            self.controller.start()
            self.state.set("LIGADO — ajuste a frequencia sem desligar")
            self.start_button.config(state="disabled")
        except Exception as exc:self.failed(exc)

    def stop(self):
        try:
            self.controller.off()
            self.state.set("DESLIGADO — GPIO20 liberado")
            self.start_button.config(state="normal")
        except Exception as exc:self.failed(exc)

    def close(self):
        if self.closed:return
        self.closed=True
        try:self.controller.off()
        except Exception as exc:print(f"Falha ao desligar buzzer:{exc}",file=sys.stderr)
        self.root.destroy()


def main(argv=None):
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--simular",action="store_true",help="GUI semGPIO/som real")
    parser.add_argument("--buzzer-ativo-alto",action="store_true",help="repouso baixo, se revisao do modulo exigir")
    args=parser.parse_args(argv)
    if not show_instructions():return 0
    factory=SimulatedDriver if args.simular else lambda:ContinuousDriver(active_high=args.buzzer_ativo_alto)
    controller=BuzzerController(factory)
    root=tk.Tk()
    app=Application(root,controller,args.simular)
    for sig in (signal.SIGTERM,signal.SIGINT):signal.signal(sig,lambda *_:app.close())
    try:root.mainloop()
    finally:controller.off()
    return 0


if __name__=="__main__":raise SystemExit(main())
