"""Politica pura para dois sensores ao redor da faixa, haste direita."""
import math
from sensores_ir_teste import DETECTED_LEVEL

MAX_AGE = .30
EVACUATION = 5.0
MAX_RUN = 10.0
MAX_CORRECTION = 1.0
CORRECTION_US = 60
SLEW_US_S = 180


class Policy:
    def __init__(self, inner_gpio, now):
        if inner_gpio not in (19, 26):
            raise ValueError('Confirme qual GPIO esta mais perto do carrinho.')
        self.inner = 0 if inner_gpio == 19 else 1
        self.begin = now
        self.started = None
        self.correction_since = None
        self.last_side = 0
        self.last = now
        self.delta = 0.0

    def step(self, now, values, sampled, alive, ui_heartbeat, stop=False):
        if stop:
            raise ValueError('PARAR solicitado')
        if not all(math.isfinite(x) for x in (now, sampled, ui_heartbeat)):
            raise ValueError('Tempo invalido')
        if not 0 <= now-sampled <= MAX_AGE or not alive:
            raise ValueError('Leitura IR indisponivel ou atrasada')
        if not 0 <= now-ui_heartbeat <= MAX_AGE:
            raise ValueError('Interface sem resposta')
        if len(values) != 2 or any(v not in (0, 1) for v in values):
            raise ValueError('Leitura IR invalida, instavel ou em estabilizacao')
        if all(v == DETECTED_LEVEL for v in values):
            raise ValueError('Dois sensores detectando: faixa larga/cruzamento ou posicionamento invalido')
        dt = now-self.last
        if not 0 <= dt <= MAX_AGE:
            raise ValueError(f'Ciclo de controle atrasado: {dt:.3f}s (limite {MAX_AGE:.2f}s)')
        self.last = now
        if self.started is None:
            if any(v == DETECTED_LEVEL for v in values):
                raise ValueError('Para largar, posicione faixa ENTRE os sensores (11)')
            if now-self.begin < EVACUATION:
                return 'NEUTRO', 0.0
            self.started = now
        if now-self.started >= MAX_RUN:
            raise ValueError('Limite de ensaio: 10 segundos')
        side = 1 if values[self.inner] == DETECTED_LEVEL else -1 if values[1-self.inner] == DETECTED_LEVEL else 0
        if side:
            if side != self.last_side:
                self.correction_since = now
            if now-self.correction_since >= MAX_CORRECTION:
                raise ValueError('Correcao continua por 1 segundo sem recuperar 11')
        else:
            self.correction_since = None
        self.last_side = side
        target = side*CORRECTION_US
        step = SLEW_US_S*dt
        self.delta += max(-step, min(step, target-self.delta))
        return 'FRENTE', self.delta
