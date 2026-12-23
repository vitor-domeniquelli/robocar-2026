"""Estimador experimental de giro PLANO; nao controla hardware.

Camera: gyro projetado no eixo vertical obtido em repouso pelo acelerometro.
BNO: heading IMUPLUS relativo (nao bussola). Filtro complementar, nao EKF.
Nao mistura aceleracoes em pontos diferentes do chassi nem estima posicao.
"""
from collections import deque
import math
import statistics as st


def wrap(a):
    return (a + 180) % 360 - 180


def norm(v):
    return math.sqrt(sum(x*x for x in v))


def dot(a, b):
    return sum(x*y for x, y in zip(a, b))


def finite(*values):
    return all(math.isfinite(float(x)) for x in values)


class Fusion:
    """Unico dono deve ser a thread de aquisicao. Tempos host sao monotonic.

    Device timestamp so calcula incrementos da camera; nunca e subtraido do
    relogio host do BNO. Pareamento por chegada e APROXIMADO, nao sincronismoHW.
    """
    def __init__(self, tau=1.0, bno_sign=1):
        if not finite(tau) or tau <= 0 or bno_sign not in (-1, 1):
            raise ValueError("Parametro de fusao invalido")
        self.tau, self.sign = tau, bno_sign
        self.axis = self.bias = None
        self.noise = None
        self.calibrating = False
        self.confirmed = False
        self.valid = False
        self.status = "Calibre parado por 5 s"
        self.cal = []
        self.history = deque(maxlen=800)
        self.last_g = None
        self.last_b = None
        self.rs_angle = self.bno_angle = self.fused = 0.0
        self.rs_origin = None
        self.skew = None
        self.gaps = 0
        self.reason = ""

    def invalidate(self, reason):
        # Uma perda invalida a referencia; nao conectar trechos separados.
        self.valid = self.confirmed = False
        self.axis = None
        self.calibrating = False
        self.last_b = self.last_g = None
        self.history.clear()
        self.reason = self.status = reason + " — recalibre"

    def begin_calibration(self, now):
        if not finite(now):
            raise ValueError("Tempo de calibracao invalido")
        self.invalidate("Nova calibracao")
        self.cal, self.since = [], now
        self.calibrating = True
        self.status = "PARADO: coletando 5 s"

    def calibrate_sample(self, now, gyro, accel, heading, tilt):
        if not self.calibrating:
            return
        if len(gyro) != 3 or len(accel) != 3 or len(tilt) != 2 or not finite(now, *gyro, *accel, heading, *tilt):
            raise ValueError("Calibracao: dado nao finito")
        if self.cal and now <= self.cal[-1][0]:
            raise ValueError("Calibracao: tempo nao crescente")
        self.cal.append((now, tuple(gyro), tuple(accel), heading, tuple(tilt)))
        if now-self.since < 5:
            self.status = f"PARADO: faltam {max(0, 5-(now-self.since)):.1f} s"
            return
        rows = self.cal
        if len(rows) < 100 or rows[-1][0]-rows[0][0] < 4.8:
            raise ValueError("Calibracao: amostras insuficientes")
        if max(b[0]-a[0] for a, b in zip(rows, rows[1:])) > .12:
            raise ValueError("Calibracao: lacuna de leitura")
        avg_g = tuple(st.mean(r[1][i] for r in rows) for i in range(3))
        avg_a = tuple(st.mean(r[2][i] for r in rows) for i in range(3))
        noise = tuple(st.pstdev(r[1][i] for r in rows) for i in range(3))
        an = norm(avg_a)
        if not 8.5 < an < 11 or norm(avg_g) > 3 or max(noise) > .6:
            raise ValueError("Movimento/vibracao: mantenha parado e repita")
        if max(norm(tuple(r[2][i]-avg_a[i] for i in range(3))) for r in rows) > .8:
            raise ValueError("Aceleracao instavel durante calibracao")
        if max(abs(wrap(r[3]-rows[0][3])) for r in rows) > 2:
            raise ValueError("BNO girou durante calibracao")
        # Acelerometro em repouso mede forca especifica para cima. Horario
        # visto de cima = velocidade angular para BAIXO, eixo negativo.
        self.axis = tuple(-v/an for v in avg_a)
        self.bias, self.noise = avg_g, noise
        self.tilt = rows[-1][4]
        self.calibrating = False
        self.last_g = self.last_b = None
        self.history.clear()
        self.rs_angle = self.bno_angle = self.fused = 0.0
        self.rs_origin = None
        self.reason = ""
        self.status = "Gire MANUALMENTE 20 a 90 graus HORARIO; confirme"

    def gyro(self, host, device, xyz, domain, sequence):
        if len(xyz) != 3 or not finite(host, device, *xyz):
            self.invalidate("Gyro nao finito"); return
        if self.axis is None:
            return
        rate = dot(tuple(v-b for v, b in zip(xyz, self.bias)), self.axis)
        if self.last_g is not None:
            ph, pd, pr, pdom, pn = self.last_g
            if domain != pdom or sequence <= pn or not 0 < device-pd <= .10 or host < ph:
                self.gaps += 1
                self.invalidate("Lacuna/reinicio no relogio D435i"); return
            if sequence != pn+1:
                self.gaps += sequence-pn-1
                self.invalidate("Quadros gyro perdidos"); return
            self.rs_angle += .5*(pr+rate)*(device-pd)
        self.last_g = host, device, rate, domain, sequence
        self.history.append((host, self.rs_angle))

    def bno(self, host, heading, tilt=(0, 0)):
        if self.axis is None:
            return
        if len(tilt) != 2 or not finite(host, heading, *tilt) or not 0 <= heading < 360:
            self.invalidate("BNO invalido"); return
        if any(abs(wrap(a-b)) > 12 for a, b in zip(tilt, self.tilt)):
            self.invalidate("Fora do teste plano: inclinacao >12 graus"); return
        if not self.history:
            return
        arrival, rs = min(self.history, key=lambda p: abs(p[0]-host))
        self.skew = abs(host-arrival)
        if self.skew > .04:
            self.invalidate("Pareamento BNO/camera atrasado"); return
        if self.last_b is None:
            self.last_b = host, heading, rs
            self.rs_origin = rs
            return
        pt, ph, prs = self.last_b
        dt = host-pt
        if not 0 < dt <= .12:
            self.invalidate("Lacuna/reinicio BNO"); return
        delta = self.sign*wrap(heading-ph)
        if abs(delta) > 20:
            self.invalidate("Salto BNO >20 graus"); return
        self.bno_angle += delta
        prediction = self.fused + (rs-prs)
        innovation = wrap(self.bno_angle-prediction)
        if self.confirmed and abs(innovation) > 25:
            self.invalidate("IMUs discordam >25 graus"); return
        self.fused = prediction + (1-math.exp(-dt/self.tau))*innovation
        self.last_b = host, heading, rs
        self.valid = self.confirmed
        if self.confirmed:
            self.status = "FUSAO EXPERIMENTAL — +horario / -anti-horario"

    def check_fresh(self, now):
        if not finite(now):
            self.invalidate("Tempo host invalido"); return
        if self.axis is not None:
            if self.last_g and now-self.last_g[0] > .3:
                self.invalidate("D435i sem amostra fresca")
            elif self.last_b and now-self.last_b[0] > .3:
                self.invalidate("BNO sem amostra fresca")

    def confirm(self):
        rs = self.camera_relative()
        if self.axis is None or self.last_b is None or not (15 <= self.bno_angle <= 100 and 15 <= rs <= 100):
            raise ValueError("Gire o carrinho 20–90 graus HORARIO; ambos devem ser positivos")
        if abs(rs-self.bno_angle) > max(6, abs(self.bno_angle)*.25):
            raise ValueError("Eixos discordam: confira montagem/sinal BNO e repita")
        self.confirmed = True
        self.zero()
        self.status = "Eixos confirmados — giro zerado"

    def zero(self):
        if not self.confirmed or self.last_b is None:
            raise ValueError("Calibre e confirme os eixos primeiro")
        self.bno_angle = self.fused = 0.0
        self.rs_origin = self.last_b[2]

    def camera_relative(self):
        return 0.0 if self.last_b is None or self.rs_origin is None else self.last_b[2]-self.rs_origin

    def snapshot(self):
        return dict(bno_deg=self.bno_angle, camera_deg=self.camera_relative(), fused_deg=self.fused,
                    valid=self.valid, confirmed=self.confirmed, calibrated=self.axis is not None,
                    calibrating=self.calibrating, status=self.status, skew_ms=None if self.skew is None else self.skew*1000,
                    axis=self.axis, bias_dps=self.bias, noise_dps=self.noise, gaps=self.gaps,
                    tau_s=self.tau, bno_sign=self.sign)
