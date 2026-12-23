#!/usr/bin/env python3
"""Seguidor IR supervisionado: GPIO19/26. Nao usa camera ou teste passivo aberto."""
import argparse
import json
import os
from pathlib import Path
import threading
import time

from sensores_ir_teste import State, PINS, sensor_visual
from _entrada_ir_filtrada import FilteredReader as Reader
from _seguidor_ir import Policy, EVACUATION


class FreshState(State):
    def __init__(self):
        super().__init__()
        self.sampled = 0.0

    def read(self, values):
        with self.lock:
            self.values = list(values)
            self.sampled = time.monotonic()

    def input(self):
        with self.lock:
            return self.values[:], self.sampled, self.running, self.status


class Actuators:
    def __init__(self, profile):
        self.controller = self.pca = self.i2c = self.lock_fd = None
        self.profile = profile

    def open(self):
        from Controle_BT_teste import (PCA_ADDRESS, PWM_FREQUENCY_HZ, VehicleController,
                                       acquire_control_lock, conflicting_control_processes)
        conflicts = conflicting_control_processes()
        if conflicts:
            raise RuntimeError('Feche outros testes de movimento: '+'; '.join(conflicts))
        self.lock_fd = acquire_control_lock()
        import board
        from adafruit_pca9685 import PCA9685
        from _perfil_movimento import aplicar_controller
        self.i2c = board.I2C()
        self.pca = PCA9685(self.i2c, address=PCA_ADDRESS)
        self.pca.frequency = PWM_FREQUENCY_HZ
        self.controller = VehicleController(self.pca, watchdog_seconds=1)
        aplicar_controller(self.controller, self.profile)
        self.controller.initialize_off()
        self.controller.begin_arming()

    def forward(self, delta, now):
        from Controle_BT_teste import TRACTION_FORWARD_US
        from _perfil_movimento import pulso_visual
        c = self.controller
        if c.arming:
            c.complete_arming()
            c.apply_command('PARADO', now, invert_traction=False, invert_steering=False)
        c._write_steering(pulso_visual(1500+delta, self.profile.valores))
        c.apply_command('FRENTE', now, invert_traction=False, invert_steering=False)
        if c.traction_us != TRACTION_FORWARD_US:
            raise RuntimeError('Controlador recusou frente')
        return dict(direcao_pulso_us=c.steering_us, tracao_pulso_us=c.traction_us)

    def close(self):
        errors = []
        if self.controller:
            try: self.controller.stop_traction_pwm()
            except Exception as exc: errors.append(str(exc))
        if self.pca:
            try:
                from Controle_BT_teste import disable_control_channels
                disable_control_channels(self.pca)
            except Exception as exc: errors.append(str(exc))
            try: self.pca.deinit()
            except Exception as exc: errors.append(str(exc))
        if self.i2c:
            try: self.i2c.deinit()
            except Exception as exc: errors.append(str(exc))
        if self.lock_fd is not None:
            os.close(self.lock_fd)
        self.controller = self.pca = self.i2c = self.lock_fd = None
        if errors:
            raise RuntimeError('Falha na parada: '+'; '.join(errors))


class SimActuators:
    def __init__(self, profile): self.profile = profile
    def open(self): pass
    def forward(self, delta, now):
        from _perfil_movimento import pulso_visual
        return dict(direcao_pulso_us=pulso_visual(1500+delta,self.profile.valores),sintetico=True)
    def close(self): pass


class Session:
    def __init__(self, inputs, simulated=False, factory=None):
        self.inputs = inputs
        self.simulated = simulated
        self.factory = factory or (SimActuators if simulated else Actuators)
        self.thread = None
        self.stop_event = threading.Event()
        self.heartbeat = time.monotonic()
        self.status = 'DESARMADO — sem PWM'
        self.delta = 0.0
        self.event_log = None
        self.pulse_us = None
        self.action = 'SEM COMANDO'

    @property
    def alive(self): return self.thread is not None and self.thread.is_alive()

    def start(self, inner_gpio, confirmed):
        if self.alive:
            return
        if not confirmed or inner_gpio not in PINS:
            raise ValueError('Confirme montagem e selecione o sensor interno.')
        values, sampled, alive, _ = self.inputs.input()
        Policy(inner_gpio, time.monotonic()).step(time.monotonic(),values,sampled,alive,self.heartbeat)
        if values != [1, 1]:
            raise ValueError('Posicione a faixa entre os sensores (11).')
        self.pulse_us = None
        self.action = 'SEM COMANDO'
        self.stop_event.clear()
        self.thread = threading.Thread(target=self.run, args=(inner_gpio,), daemon=True)
        self.thread.start()

    def log(self, event, **data):
        if self.simulated:
            return
        if self.event_log is None:
            raise RuntimeError('Log nao inicializado')
        self.event_log.send(dict(t=time.time(), evento=event, **data))

    def run(self, inner_gpio):
        driver = None
        diagnostic = {}
        try:
            from _perfil_movimento import carregar_perfil
            profile = carregar_perfil()
            if not self.simulated:
                from _log_assincrono_ir import EventLog
                self.event_log = EventLog(Path(__file__).with_name('SEGUIDOR_IR_EVENTOS.jsonl'))
            self.log('armamento', interno=inner_gpio, perfil=profile.valores, sintetico=self.simulated)
            driver = self.factory(profile)
            if self.stop_event.is_set():
                return
            driver.open()
            policy = Policy(inner_gpio, time.monotonic())
            last_log = 0.0
            last_phase = None
            last_values = None
            while True:
                if self.event_log is not None:self.event_log.check()
                values, sampled, alive, _ = self.inputs.input()
                heartbeat = self.heartbeat
                now = time.monotonic()
                cycle_s = now-policy.last
                diagnostic = dict(ciclo_s=cycle_s, idade_ir_s=now-sampled,
                                  idade_gui_s=now-heartbeat, inputs=values)
                phase, delta = policy.step(now,values,sampled,alive,heartbeat,self.stop_event.is_set())
                self.delta = delta
                feedback = {}
                if phase == 'NEUTRO':
                    self.status = f'NEUTRO: afaste-se — {max(0, EVACUATION-(now-policy.begin)):.1f}s'
                else:
                    feedback = driver.forward(delta, now) or {}
                    self.pulse_us = feedback.get('direcao_pulso_us')
                    self.action = 'ESQUERDA' if policy.last_side>0 else 'DIREITA' if policy.last_side<0 else 'CENTRO'
                    self.status = f'ALVO {self.action} — tempo restante '+f'{10-(now-policy.started):.1f}s'
                interval = .1 if delta else .5
                if phase != last_phase or tuple(values) != last_values or now-last_log >= interval:
                    self.log('controle', fase=phase, inputs=values, delta_us=delta,
                             ciclo_s=cycle_s, idade_ir_s=now-sampled, idade_gui_s=now-heartbeat,
                             alvo=self.action if phase=='FRENTE' else 'NEUTRO', **feedback)
                    last_log = now
                    last_phase = phase
                    last_values = tuple(values)
                self.stop_event.wait(.02)
        except Exception as exc:
            self.status = 'PARADO — '+str(exc)
        finally:
            if driver:
                try: driver.close()
                except Exception as exc: self.status = str(exc)
            self.delta = 0
            try: self.log('fim', motivo=self.status, diagnostico=diagnostic,
                          ultimo_pulso_direcao_us=self.pulse_us,ultima_acao=self.action)
            except Exception as exc: self.status += ' | log: '+str(exc)
            if self.event_log is not None:
                try:self.event_log.close()
                except Exception as exc:self.status += ' | '+str(exc)
                self.event_log = None

    def stop(self): self.stop_event.set()

    def close(self):
        self.stop()
        if self.thread:
            self.thread.join(2)
            if self.alive: raise RuntimeError('Aguarde: controlador ainda encerrando.')


def main():
    import tkinter as tk
    from tkinter import ttk, messagebox
    from _display_ui import configurar_janela_touch, excluir_widget_do_gesto_saida
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--simular','--simulacao','-simulacao',action='store_true')
    args = parser.parse_args()
    root = tk.Tk();root.title('Seguidor linha IR')
    configurar_janela_touch(root)
    state = FreshState();reader = Reader(state,args.simular)
    if args.simular: reader.sim_values = [1, 1]
    session = Session(state,args.simular)
    tk.Label(root,text='SEGUIDOR LINHA IR'+(' — SIMULACAO' if args.simular else ''),font=('Arial',20,'bold')).pack(pady=4)
    tk.Label(root,text='Filtro 20 ms | 0=detecta | GPIO19 externo / GPIO26 interno',font=('Arial',13)).pack()
    tk.Label(root,text='11 pode ser faixa entre sensores OU faixa perdida. Sem camera/LiDAR/BNO.\nEnsaio supervisionado: maximo 10 s. 00, erro ou leitura atrasada: parada.',
             font=('Arial',12),fg='#9c0000').pack(pady=4)
    options = tk.Frame(root);options.pack(pady=4)
    tk.Label(options,text='Sensor mais PERTO do carrinho:',font=('Arial',13)).pack(side='left')
    mapping = tk.StringVar(value='GPIO26 interno / GPIO19 externo')
    selector = ttk.Combobox(options,textvariable=mapping,state='readonly',width=34,
                           values=('GPIO19 interno / GPIO26 externo','GPIO26 interno / GPIO19 externo'),font=('Arial',12))
    selector.pack(side='left',padx=7)
    confirmed = tk.BooleanVar()
    confirmation = tk.Checkbutton(root,text='Conferi sensor interno, saidas 0..3,3 V, faixa entre sensores e area livre.',
                                 variable=confirmed,font=('Arial',12))
    confirmation.pack()
    drawing = tk.Canvas(root,height=115,bg='#e9edf0',highlightthickness=0);drawing.pack(fill='x',padx=20,pady=4)
    drawing.create_rectangle(50,20,110,105,fill='#677887')
    drawing.create_text(80,10,text='Frente ↑')
    for x in (38,110):
        for y in (30,80):drawing.create_rectangle(x,y,x+12,y+20,fill='#222222')
    drawing.create_rectangle(310,0,335,115,fill='white',outline='')
    drawing.create_line(110,65,375,65,width=7,fill='#526170')
    lamps=[drawing.create_oval(x-13,52,x+13,78,fill='#929292') for x in (275,375)]
    names=[drawing.create_text(x,95,text='interno' if i==0 else 'externo') for i,x in enumerate((275,375))]
    drawing.create_text(600,45,text='Verde = detectando (0)\nFaixa desenhada e ilustrativa.',font=('Arial',12))
    telem=tk.Label(root,text='',font=('Arial',14,'bold'));telem.pack()
    status=tk.Label(root,text='',font=('Arial',12),wraplength=820);status.pack(pady=4)
    bar=tk.Frame(root);bar.pack(pady=6)
    arm=tk.Button(bar,text='SEGURE 2 s E SOLTE',font=('Arial',15),bg='#f6bf49');arm.pack(side='left',padx=7,ipady=8)
    stop=tk.Button(bar,text='PARAR',font=('Arial',17,'bold'),bg='#c83131',fg='white',command=session.stop)
    stop.pack(side='left',padx=7,ipady=8)
    hold=[None]
    def inner():return 19 if mapping.get().startswith('GPIO19') else 26 if mapping.get().startswith('GPIO26') else None
    def down(event=None):
        if not session.alive:hold[0]=time.monotonic()
    def cancel(event=None):hold[0]=None
    def release(event=None):
        began=hold[0];hold[0]=None
        if began is None:return
        if time.monotonic()-began<2:
            session.status='Cancelado: segure 2 segundos completos e solte.';return
        try:session.start(inner(),confirmed.get())
        except Exception as exc:session.status=str(exc)
    arm.bind('<ButtonPress-1>',down);arm.bind('<ButtonRelease-1>',release);arm.bind('<Leave>',cancel)
    excluir_widget_do_gesto_saida(arm)
    def close():
        try:session.close();reader.close()
        except Exception as exc:messagebox.showerror('Encerramento',str(exc),parent=root);return
        root.destroy()
    tk.Button(bar,text='FECHAR',font=('Arial',15),command=close).pack(side='left',padx=7,ipady=8)
    if args.simular:
        simbar=tk.Frame(root);simbar.pack()
        for i,pin in enumerate(PINS):
            tk.Button(simbar,text=f'Alternar GPIO{pin}',command=lambda i=i:reader.sim_values.__setitem__(i,1-reader.sim_values[i])).pack(side='left',padx=8)
    root.protocol('WM_DELETE_WINDOW',close)
    root.bind('<Escape>',lambda e:session.stop())
    def tick():
        session.heartbeat=time.monotonic()
        values,stamp,alive,message=state.input()
        valid=alive and time.monotonic()-stamp<=.3
        order=(0,1) if inner()==19 else (1,0) if inner()==26 else (None,None)
        for i,j in enumerate(order):
            value=values[j] if j is not None and valid else None
            drawing.itemconfigure(lamps[i],fill=sensor_visual(value)[0])
            drawing.itemconfigure(names[i],text=f'GPIO{PINS[j]}' if j is not None else ('interno ?' if i==0 else 'externo ?'))
        pulse='—' if session.pulse_us is None else str(session.pulse_us)
        telem.config(text=f'GPIO19: {values[0] if valid else "—"}    GPIO26: {values[1] if valid else "—"}    Correcao: {session.delta:+.0f} us    Ultimo CH0: {pulse} us')
        status.config(text=session.status+' | '+message)
        selector.config(state='disabled' if session.alive else 'readonly')
        confirmation.config(state='disabled' if session.alive else 'normal')
        arm.config(state='disabled' if session.alive else 'normal')
        root.after(50,tick)
    reader.start();tick()
    try:root.mainloop()
    finally:session.close();reader.close()


if __name__=='__main__':main()
