"""Aquisicao por nivel: sem fila de bordas; filtro temporal com validade limitada."""
import math
import threading
import time

from sensores_ir_teste import PINS

SAMPLE_S = .005
STABLE_S = .020
MAX_SAMPLE_GAP_S = .050
MAX_UNSTABLE_S = .200


class StablePair:
    def __init__(self):
        self.last = None
        self.candidates = [None, None]
        self.since = [None, None]
        self.unstable = [None, None]
        self.accepted = [None, None]
        self.reason = 'IR em estabilizacao (20 ms)'
        self.fault = None

    def update(self, values, now):
        if len(values) != 2 or any(type(v) is not int or v not in (0, 1) for v in values):
            raise ValueError('Nivel IR invalido')
        if not math.isfinite(now) or (self.last is not None and now < self.last):
            raise ValueError('Tempo de aquisicao IR invalido')
        if self.fault is not None:return [None, None]
        gap = self.last is not None and now-self.last > MAX_SAMPLE_GAP_S
        if gap:
            self.candidates = [None, None]
            self.since = [None, None]
            self.unstable = [None, None]
            self.accepted = [None, None]
            self.fault = 'Aquisicao IR atrasou mais de 50 ms'
            self.reason = self.fault
            return [None, None]
        self.last = now
        result = self.accepted[:]
        for i, value in enumerate(values):
            if value != self.candidates[i]:
                self.candidates[i] = value
                self.since[i] = now
                if self.unstable[i] is None:
                    self.unstable[i] = now
            if now-self.since[i] >= STABLE_S-1e-9:
                self.accepted[i] = value
                self.unstable[i] = None
                result[i] = value
            elif self.unstable[i] is not None and now-self.unstable[i] >= MAX_UNSTABLE_S-1e-9:
                self.accepted[i] = None
                result[i] = None
                self.fault = 'IR instavel por 200 ms'
        if self.fault is not None:
            self.reason = self.fault
            return [None, None]
        if any(v is None for v in result):
            self.reason = ('IR instavel por 200 ms' if any(t is not None and now-t >= MAX_UNSTABLE_S-1e-9 for t in self.unstable)
                           else 'IR em estabilizacao (20 ms)')
        else:
            self.reason = 'IR filtrado: confirmacao 20 ms'
        return result


class FilteredReader:
    def __init__(self, state, simulated=False):
        self.state, self.simulated = state, simulated
        self.sim_values = [1, 1]
        self.thread = None
        self.stop_event = threading.Event()

    def start(self):
        if self.thread and self.thread.is_alive():return
        self.stop_event.clear()
        with self.state.lock:
            self.state.running = True
            self.state.status = 'Abrindo IR filtrado...'
        self.thread = threading.Thread(target=self.run, daemon=True, name='ir-level-filter')
        self.thread.start()

    def sample(self, read):
        filt = StablePair()
        while not self.stop_event.is_set():
            # Timestamp somente APOS a leitura; lacunas invalidam historico.
            raw = read()
            values = filt.update(raw, time.monotonic())
            if filt.fault is not None:raise RuntimeError(filt.fault+'; reabra o programa')
            self.state.read(values)
            with self.state.lock:
                self.state.status = ('SIMULACAO — ' if self.simulated else '')+filt.reason
            self.stop_event.wait(SAMPLE_S)

    def run_real(self):
        import gpiod
        from gpiod.line import Bias, Direction, Value
        from odometria_teste import resolve_gpio_line
        lines = [resolve_gpio_line(gpiod, pin, None, None) for pin in PINS]
        if lines[0][0] != lines[1][0]:raise RuntimeError('GPIOs IR em controladores diferentes')
        offsets = [line[1] for line in lines]
        # INPUT sem edge_detection: nao gera uma fila de eventos sujeita a overflow.
        settings = gpiod.LineSettings(direction=Direction.INPUT, bias=Bias.AS_IS)
        with gpiod.request_lines(lines[0][0], consumer='SignUrbNav-IR-filtro',
                                 config={tuple(offsets): settings}) as request:
            self.sample(lambda:[int(v == Value.ACTIVE) for v in request.get_values(offsets)])

    def run(self):
        try:
            if self.simulated:self.sample(lambda:self.sim_values[:])
            else:self.run_real()
        except Exception as exc:self.state.clear('FALHA IR: '+str(exc))
        else:self.state.clear('IR parado — entradas liberadas')

    def close(self):
        self.stop_event.set()
        if self.thread:
            self.thread.join(1)
            if self.thread.is_alive():raise RuntimeError('Aquisicao IR ainda encerrando')
