"""Adaptadores sinteticos em memoria. Nunca importam drivers de hardware."""
import math
from pathlib import Path
import time
from types import SimpleNamespace as NS


class PcaSimulado:
    def __init__(self):
        self.channels = [NS(duty_cycle=0) for _ in range(16)]
        self.frequency = 50
    def deinit(self):
        for canal in self.channels: canal.duty_cycle = 0


class VeiculoSimulado:
    def __init__(self, controller):
        self.controller = controller
        self.heading = 0.0
        self.pulsos = 0.0
        self.anterior = time.monotonic()
        self.velocidade = 0.0
        self.mm_per_pulse = 17.756828042029266
    def atualizar(self):
        agora = time.monotonic()
        dt = min(.2, max(0, agora-self.anterior)); self.anterior = agora
        tracao = self.controller.traction_us
        ativo = tracao is not None and abs(tracao-1500) > 55
        alvo = .35 if ativo else 0.0
        self.velocidade = alvo if ativo else max(0, self.velocidade-dt*2)
        self.pulsos += self.velocidade*1000/(self.mm_per_pulse or 17.756828042029266)*dt
        direcao = self.controller.steering_us or 1500
        if ativo and abs(direcao-1500) > 150:
            self.heading = (self.heading + (35 if direcao < 1500 else -35)*dt) % 360
    def snapshot(self):
        self.atualizar()
        return dict(pulses=int(self.pulsos), lost_events=0,
                    distance_mm=None if self.mm_per_pulse is None else self.pulsos*self.mm_per_pulse,
                    speed_mm_s=None if self.mm_per_pulse is None else self.velocidade*1000)
    def set_mm_per_pulse(self,value):
        if value is not None and (type(value) not in (int,float) or not math.isfinite(value) or value<=0):
            raise ValueError('Escala Hall simulada invalida')
        self.atualizar();self.mm_per_pulse=value
    def reset(self): self.pulsos = 0.0
    def close(self): pass


class BnoSimulado:
    def __init__(self, veiculo): self.veiculo = veiculo
    def read_operation_mode(self): return 8
    def read_system_health(self): return 5, 0
    def ler_orientacao(self):
        self.veiculo.atualizar()
        return NS(heading=self.veiculo.heading, pitch=0.0, roll=0.0)
    def ler_calibracao(self): return NS(system=3, gyro=3, accel=3, mag=3)
    def close(self): pass


class LidarSimulado:
    def __init__(self, port='SIMULADO'): self.port = port
    def iter_scans(self, stop_event):
        while not stop_event.is_set():
            # Sala estatica sintetica com paredes a2m; sem pose/medicao real.
            yield [NS(angle_deg=float(a), distance_mm=2000/max(abs(math.sin(math.radians(a))),
                         abs(math.cos(math.radians(a))), .01), quality=20, new_scan=a==0)
                   for a in range(360)]
            stop_event.wait(.1)
    def get_info(self): return dict(model='SIMULADO', firmware='local', hardware=0, serial='FICTICIO')
    def get_health(self): return 0, 0
    def close(self): pass
    def stop(self): pass


class SupervisorSimulado:
    def __init__(self): self.area = self.movimento = None
    def estado(self, agora=None):
        from _autocalibracao_seguranca import EstadoSeguranca
        return EstadoSeguranca(True, True, 2.0, 2.0, 'SIMULADO: area livre', True, 'SIMULADA')
    def iniciar_verificacao_area(self, agora=None):
        from _autocalibracao_seguranca import AvaliadorArea
        self.area = AvaliadorArea(inicio=time.monotonic())
    def cancelar_verificacao_area(self): self.area = None
    def iniciar_verificacao_movimento(self, geometria, modo, distancia_m, agora=None):
        from _autocalibracao_espaco import AvaliadorMovimento
        self.movimento = AvaliadorMovimento(geometria, modo, distancia_m, time.monotonic())
    def cancelar_verificacao_movimento(self): self.movimento = None
    def _observar(self, avaliador, movimento=False, agora=None):
        if avaliador is None: return None
        agora = time.monotonic() if agora is None else agora
        scan = [NS(angle_deg=float(a), distance_mm=4000, quality=20) for a in range(360)]
        if movimento: avaliador.observar_scan(scan, agora)
        else: avaliador.observar_scan(scan)
        return avaliador.estado(agora)
    def estado_area(self, agora=None): return self._observar(self.area, agora=agora)
    def estado_movimento(self, agora=None): return self._observar(self.movimento, True, agora)
    def diagnostico(self, agora=None):
        agora = time.monotonic() if agora is None else agora
        return dict(limite_m=.3, idade_s=0.0, limite_idade_s=1.5,
                    area=self.area.diagnostico(agora) if self.area else None,
                    movimento=self.movimento.diagnostico(agora) if self.movimento else None)
    def fechar(self): pass


class SensoresSlamSimulados:
    def __init__(self, **kwargs): self.alive = False; self.status = 'SIMULACAO LOCAL'
    def start(self): self.alive = True
    def close(self): self.alive = False
    def snapshot(self, timestamp=None):
        # Sem odometria ficticia de movimento: sala/sensor parados.
        return None


def movimento(root, dados, nome):
    from Controle_BT_teste import VehicleController
    pca = PcaSimulado(); controller = VehicleController(pca, watchdog_seconds=1)
    controller.initialize_off()
    veiculo = VeiculoSimulado(controller)
    app = dados['Aplicacao'](root, inicializar_hardware=False)
    app.pca, app.controller = pca, controller
    app.counter = veiculo
    app.edge_source = NS(error=None, close=lambda: None)
    app.bno = BnoSimulado(veiculo)
    def amostra(): return app._ler_bno(), time.monotonic()
    app.bno_sampler = NS(snapshot_sample=amostra, snapshot=lambda: amostra()[0],
                         close=lambda: None, thread=NS(is_alive=lambda: False))
    if nome == 'autocalibracao_movimento_teste.py':
        from _autocalibracao_movimento import salvar_atomico
        evento_original = app._evento
        def evento_simulado(evento, **dados):
            dados['simulacao'] = True
            return evento_original(evento, **dados)
        app._evento = evento_simulado
        payload_original = app.caderno.payload
        def payload_simulado(*args, **kwargs):
            payload = payload_original(*args, **kwargs)
            payload['simulacao'] = True
            payload['observacao'] = 'SIMULACAO LOCAL: dados sinteticos, sem validacao fisica.'
            return payload
        app.caderno.payload = payload_simulado
        app.supervisor = SupervisorSimulado()
        salvar_atomico(app.geometria_path, dict(confirmada=True, largura_m=.2,
            comprimento_m=.37, lidar_desde_frente_m=.08, lidar_desde_esquerda_m=.1,
            altura_lidar_m=.17, frente_graus=None, simulacao=True))
        app._tick()
    elif nome == 'percurso_5m_teste.py':
        app._atualizar()
    else:
        app._atualizar_previa(); app._tick()
    app._veiculo_simulado = veiculo
    return app


def controle_bt(root, dados):
    """Console local: usa o decoder e controlador reais com PCA em memoria."""
    import tkinter as tk
    controller = dados['BluetoothController'](PcaSimulado())
    controller.initialize_off()
    root.title('Controle BT — SIMULACAO LOCAL')
    frame = tk.Frame(root); frame.pack(fill='both', expand=True, pady=(26, 4))
    tk.Label(frame, text='CONTROLE BT — comandos sinteticos, sem UART', font=('Arial', 18, 'bold')).pack()
    estado = tk.StringVar(value='DESARMADO — use ARMAR')
    tk.Label(frame, textvariable=estado, font=('Arial', 16), wraplength=800).pack(pady=12)
    decoder = dados['BTCommandDecoder'](80)
    def enviar(letra):
        try:
            if letra == 'X':
                controller.begin_arming()
                root.after(1000, lambda: (controller.complete_arming(), estado.set('SIMULADO: armado; envie PARAR antes de mover')))
            elif letra == 'x': controller.stop_traction_pwm()
            else:
                for frame_rx in decoder.feed(letra.encode('ascii'), time.monotonic()):
                    meaning = dados['COMMAND_MEANINGS'].get(frame_rx)
                    if meaning is None: raise ValueError('Comando desconhecido')
                    controller.apply_bt_command(meaning, time.monotonic(), invert_traction=False, invert_steering=False)
            estado.set(f'SIMULADO: {letra} | tracao {controller.traction_us} us | direcao {controller.steering_us} us')
        except Exception as exc: estado.set('SIMULADO: '+str(exc))
    botoes = tk.Frame(frame); botoes.pack(fill='both', expand=True)
    for i,(texto,letra) in enumerate([('ARMAR','X'),('FRENTE','F'),('DESARMAR','x'),
                                    ('ESQUERDA','L'),('PARAR','S'),('DIREITA','R'),
                                    ('TRAS ESQ','I'),('TRAS','B'),('TRAS DIR','J')]):
        botoes.grid_columnconfigure(i%3, weight=1)
        botoes.grid_rowconfigure(i//3, weight=1)
        tk.Button(botoes, text=texto, command=lambda l=letra: enviar(l),
                  font=('Arial', 16, 'bold')).grid(row=i//3, column=i%3, sticky='nsew', padx=3,pady=3)
    def tick():
        controller.check_watchdogs(time.monotonic())
        controller.advance_bt_transition(time.monotonic())
        if root.winfo_exists(): root.after(50,tick)
    root.after(50,tick)
    root.protocol('WM_DELETE_WINDOW', root.destroy)
    return NS(controller=controller, enviar=enviar)


def confirmar_instrucoes(nome, dados):
    """Mesma etapa de leitura do modo real, antes de criar os controles."""
    if nome == 'motores_teste.py':
        return dados['show_safety_window'](dados['parse_args']()) is True
    if nome == 'Controle_BT_teste.py':
        return dados['show_instruction_window']('SIMULADO', 115200, 80) is True
    funcao = 'instructions' if nome.startswith('lidar_') else 'mostrar_instrucoes'
    return dados[funcao]() is True


def executar(nome, dados):
    import tkinter as tk
    if not confirmar_instrucoes(nome, dados):
        print('Simulacao cancelada nas instrucoes; controles nao foram abertos.')
        return 0
    root = tk.Tk()
    if nome == 'motores_teste.py':
        args = dados['parse_args']()
        pca = PcaSimulado()
        dados['set_selected_neutral'](pca, args, [0, 4])
        app = dados['MotorControlWindow'](root, pca, args)
    elif nome == 'Controle_BT_teste.py':
        app = controle_bt(root, dados)
    elif nome in ('autocalibracao_movimento_teste.py', 'percurso_5m_teste.py', 'percurso_programado_teste.py'):
        app = movimento(root, dados, nome)
    else:
        if nome == 'lidar_c1_mapa_teste.py':
            dados['LidarMapApp'].__init__.__globals__['RPLidarSerial'] = LidarSimulado
            app = dados['LidarMapApp'](root, 'SIMULADO')
        else:
            globais = dados['SlamApp'].__init__.__globals__
            globais.update(RPLidarSerial=LidarSimulado, SensorHub=SensoresSlamSimulados)
            app = dados['SlamApp'](root, 'SIMULADO')
    root._aplicacao_simulada = app
    try: root.mainloop()
    finally:
        # Cancelamento/QA nao deve deixar workers sinteticos vivos.
        for atributo in ('stop_event',):
            evento = getattr(app, atributo, None)
            if evento is not None: evento.set()
    return 0
