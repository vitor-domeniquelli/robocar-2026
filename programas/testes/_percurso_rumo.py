"""Controle experimental de rumo e amostragem BNO, sem acesso a atuadores.

Ganhos/limites sao propostas de engenharia, nao calibracao fisica validada.
Mantem heading relativo, nao mede nem recupera erro lateral na pista.
"""
import math
import threading
import time

BNO_MAX_AGE_S = .30
BNO_MAX_READ_S = .20
KP_US_PER_DEG = 6.0
KP_MIN_US_PER_DEG = 1.0
KP_MAX_US_PER_DEG = 12.0
DEADBAND_DEG = .7
MAX_CORRECTION_US = 90.0
MAX_SLEW_US_S = 180.0
MAX_HEADING_ERROR_DEG = 20.0
MAX_HEADING_JUMP_DEG = 10.0


def angle_error(reference, current):
    if not all(math.isfinite(v) and 0 <= v < 360 for v in (reference, current)):
        raise ValueError("Heading invalido")
    return (current-reference+180) % 360-180


def validate_bno(values, mode="ndof"):
    if mode not in ("ndof", "imuplus"):
        raise ValueError("Modo de validacao BNO desconhecido")
    if len(values) != 7 or not all(math.isfinite(v) for v in values):
        raise ValueError("BNO: leitura ausente ou nao finita")
    h, p, r, *cal = values
    if not (0 <= h < 360 and -90 <= p <= 90 and -180 <= r <= 180):
        raise ValueError("BNO: orientacao fora da faixa")
    if any(v != int(v) or not 0 <= v <= 3 for v in cal):
        raise ValueError("BNO: calibracao invalida")
    if mode == "imuplus":
        if cal[1] != 3 or cal[2] != 3:
            raise ValueError("IMUPLUS: aguarde GYR=3 e ACC=3; SYS/MAG nao sao bloqueios")
    elif min(cal) < 3:
        raise ValueError("BNO nao calibrado: SYS/GYR/ACC/MAG devem estar em 3")


class ImuReadiness:
    """Janela experimental de estabilidade angular, nao prova de imobilidade."""
    def __init__(self, *, tolerance_deg=2.0, stable_s=3.0):
        if (type(tolerance_deg) not in (int, float)
                or not math.isfinite(tolerance_deg) or tolerance_deg <= 0):
            raise ValueError("Tolerancia angular de estabilidade invalida")
        self.tolerance_deg = float(tolerance_deg)
        if (type(stable_s) not in (int, float)
                or not math.isfinite(stable_s) or stable_s <= 0):
            raise ValueError("Tempo de estabilidade invalido")
        self.stable_s = float(stable_s)
        self.reset()

    def reset(self, reason="janela reiniciada"):
        self.anchor = self.since = self.last = None
        self.elapsed = 0.0
        self.ready = False
        self.diagnostic = {"motivo": reason, "variacao_graus": None,
                           "intervalo_s": None}

    def diagnostico(self):
        return dict(self.diagnostic, estavel_s=self.elapsed, necessario_s=self.stable_s,
                    limite_graus=self.tolerance_deg, limite_intervalo_s=BNO_MAX_AGE_S)

    def observe(self, values, now):
        try:
            validate_bno(values, mode="imuplus")
            if not math.isfinite(now):
                raise ValueError("Tempo invalido")
        except (ValueError, TypeError) as exc:
            self.reset()
            self.diagnostic["motivo"] = str(exc)
            return False
        angles = tuple(values[:3])
        if self.last is not None and now == self.last:
            return self.ready  # Um snapshot repetido nao conta como nova amostra.
        moved = self.anchor is None or any(
            abs((a-b+180)%360-180) > self.tolerance_deg
            for a,b in zip(angles,self.anchor))
        variacao = (None if self.anchor is None else
                    max(abs((a-b+180)%360-180) for a,b in zip(angles,self.anchor)))
        intervalo = None if self.last is None else now-self.last
        if moved or self.last is None or not 0 < now-self.last <= BNO_MAX_AGE_S:
            self.diagnostic = {
                "motivo": ("primeira amostra" if self.last is None else
                           "variacao angular acima do limite" if moved else
                           "intervalo entre amostras fora do limite"),
                "variacao_graus": variacao, "intervalo_s": intervalo,
            }
            self.anchor, self.since = angles, now
        self.last = now
        self.elapsed = max(0.0, now-self.since)
        self.ready = self.elapsed >= self.stable_s
        return self.ready


class HeadingHold:
    """P limitado e slew; erro positivo horario pede esquerda no servo padrao."""
    def __init__(self, reference, now, inverted=False, kp_us_per_deg=KP_US_PER_DEG, *, trim_us=None):
        if trim_us is None:
            from _perfil_movimento import carregar_perfil
            trim_us=carregar_perfil().valores['trim_us']
        if type(trim_us) is not int or not -60<=trim_us<=60:
            raise ValueError('Trim reto compartilhado invalido')
        self.trim_us=trim_us
        angle_error(reference, reference)
        if not math.isfinite(now):
            raise ValueError("Tempo inicial invalido")
        if (not math.isfinite(kp_us_per_deg)
                or not KP_MIN_US_PER_DEG <= kp_us_per_deg <= KP_MAX_US_PER_DEG):
            raise ValueError("Ganho AUTO RETA fora da faixa permitida")
        self.reference = self.previous = reference
        self.last_time = now
        self.correction = 0.0
        self.sign = -1 if inverted else 1
        self.kp_us_per_deg = float(kp_us_per_deg)

    def update(self, heading, now):
        error = angle_error(self.reference, heading)
        jump = angle_error(self.previous, heading)
        if abs(error) > MAX_HEADING_ERROR_DEG:
            raise ValueError("Desvio de rumo maior que 20 graus")
        if abs(jump) > MAX_HEADING_JUMP_DEG:
            raise ValueError("Salto de heading maior que 10 graus")
        if not math.isfinite(now) or now < self.last_time:
            raise ValueError("Tempo do controle invalido")
        target = (0.0 if abs(error) <= DEADBAND_DEG
                  else self.sign*self.kp_us_per_deg*error)
        target = max(-MAX_CORRECTION_US, min(MAX_CORRECTION_US, target))
        # Atraso da GUI nao pode liberar um salto arbitrario do servo.
        step = MAX_SLEW_US_S * min(.1, now-self.last_time)
        self.correction += max(-step, min(step, target-self.correction))
        self.previous, self.last_time = heading, now
        return error, round(1500+self.trim_us+self.correction)


class BnoSampler:
    """Leitura em thread; snapshot da GUI nao espera o sensor/I2C.

    Nao protege contra travamento do Pi ou do barramento usado pelo PCA.
    """
    def __init__(self, read):
        self.read = read
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._sample = None
        self._error = None
        self.thread = threading.Thread(target=self._run, daemon=True, name="percurso-bno")

    def start(self):
        self.thread.start()

    def _run(self):
        while not self._stop.is_set():
            started = time.monotonic()
            try:
                values = tuple(self.read())
                ended = time.monotonic()
                if ended-started > BNO_MAX_READ_S:
                    raise RuntimeError("BNO: leitura demorou mais de 200 ms")
                with self._lock:
                    self._sample, self._error = (values, started), None
            except Exception as exc:
                with self._lock:
                    self._sample, self._error = None, str(exc)
            self._stop.wait(.05)

    def snapshot(self):
        return self.snapshot_sample()[0]

    def snapshot_sample(self):
        """Valores e timestamp atomicos para nao contar a mesma leitura duas vezes."""
        with self._lock:
            sample, error = self._sample, self._error
        if error:
            raise RuntimeError(error)
        if sample is None:
            raise RuntimeError("Aguardando leitura do BNO")
        values, timestamp = sample
        age = time.monotonic()-timestamp
        if not 0 <= age <= BNO_MAX_AGE_S:
            raise RuntimeError("BNO: leitura vencida, mais de 300 ms")
        return values, timestamp

    def close(self):
        self._stop.set()
        self.thread.join(timeout=.3)
