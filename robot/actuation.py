"""Atuação: servo da direção e ESC do motor pela PCA9685 (I2C), a partir do script de teste do Marco.

Uso:
    atuador = iniciar(cfg)                    # tudo no neutro
    comandar(atuador, esterco, modo, cfg)     # a cada quadro (esterco em rad, > 0 vira à esquerda)
    parar(atuador)                            # sempre ao sair: neutro e depois remove o PWM

Segurança:
    - limites de cada canal vêm do config.yaml e nunca são ultrapassados;
    - o motor só anda para frente (sem ré), então não há reversão do ESC;
    - watchdog: se comandar() ficar mais de atuacao.watchdog segundos sem ser chamado, motor e direção
      vão para o neutro. A PCA9685 mantém o último PWM se o programa travar;
    - mesmo assim, manter o corte físico de energia ao alcance.

Precisa, na Pi: adafruit-blinka e adafruit-circuitpython-pca9685.
"""
import math
import threading
import time

FREQUENCIA_PWM = 50   # Hz, servo e ESC


# ------------------------------------------------------------------------------------------
# Conversões (sem hardware; dá para testar em qualquer computador)
# ------------------------------------------------------------------------------------------

def contagem_direcao(esterco, cfg):
    """Ângulo das rodas (rad, > 0 esquerda) -> contagem PWM da direção.
    Linear entre o neutro e cada limite; esterco_max corresponde ao limite."""
    a = cfg["atuacao"]
    fracao = max(-1.0, min(1.0, esterco / math.radians(cfg["carro"]["esterco_max"])))
    if a["inverter_direcao"]:
        fracao = -fracao
    if fracao >= 0:
        contagem = a["direcao_neutro"] + fracao * (a["direcao_max"] - a["direcao_neutro"])
    else:
        contagem = a["direcao_neutro"] + fracao * (a["direcao_neutro"] - a["direcao_min"])
    return int(round(max(a["direcao_min"], min(a["direcao_max"], contagem))))


def contagem_motor(modo, cfg):
    """Modo da decisão ("parado", "cruzeiro", "curva") -> contagem PWM do ESC, só para frente."""
    a, vel = cfg["atuacao"], cfg["velocidade"]
    contagem = {"parado": a["motor_neutro"],
                "cruzeiro": vel["motor_cruzeiro"],
                "curva": vel["motor_curva"]}[modo]
    return int(max(a["motor_neutro"], min(a["motor_max"], contagem)))


# ------------------------------------------------------------------------------------------
# Hardware
# ------------------------------------------------------------------------------------------

def _escrever(atuador, canal, contagem):
    atuador["pca"].channels[canal].duty_cycle = contagem << 4   # contagem de 12 bits -> 16 bits


def _neutro(atuador, cfg):
    a = cfg["atuacao"]
    _escrever(atuador, a["canal_direcao"], a["direcao_neutro"])
    _escrever(atuador, a["canal_motor"], a["motor_neutro"])


def _remover_pwm(atuador):
    for canal in range(16):
        atuador["pca"].channels[canal].duty_cycle = 0


def _vigiar(atuador, cfg):
    """Watchdog: sem comando recente, põe no neutro."""
    limite = cfg["atuacao"]["watchdog"]
    while atuador["ativo"]:
        time.sleep(0.05)
        with atuador["trava"]:
            if (atuador["ativo"] and not atuador["no_neutro"]
                    and time.monotonic() - atuador["ultimo"] > limite):
                _neutro(atuador, cfg)
                atuador["no_neutro"] = True
                print("watchdog: sem comando, motor e direção no neutro")


def iniciar(cfg):
    import board
    from adafruit_pca9685 import PCA9685

    i2c = board.I2C()
    pca = PCA9685(i2c, address=cfg["atuacao"]["endereco_pca"])
    atuador = {"i2c": i2c, "pca": pca, "trava": threading.Lock(), "ativo": True,
               "ultimo": time.monotonic(), "no_neutro": True}
    _remover_pwm(atuador)
    pca.frequency = FREQUENCIA_PWM
    _neutro(atuador, cfg)
    atuador["vigia"] = threading.Thread(target=_vigiar, args=(atuador, cfg), daemon=True)
    atuador["vigia"].start()
    return atuador


def comandar(atuador, esterco, modo, cfg):
    a = cfg["atuacao"]
    with atuador["trava"]:
        if not atuador["ativo"]:
            return
        _escrever(atuador, a["canal_direcao"], contagem_direcao(esterco, cfg))
        _escrever(atuador, a["canal_motor"], contagem_motor(modo, cfg))
        atuador["ultimo"] = time.monotonic()
        atuador["no_neutro"] = False


def emergencia(atuador):
    """Remove o PWM de todos os canais na hora, sem passar pelo neutro."""
    with atuador["trava"]:
        atuador["ativo"] = False
        if not atuador.get("fechado"):
            _remover_pwm(atuador)


def parar(atuador, cfg):
    """Encerramento normal: neutro, espera, remove o PWM e libera o I2C. Pode ser chamado mais de uma vez."""
    with atuador["trava"]:
        if atuador.get("fechado"):
            return
        estava_ativo = atuador["ativo"]
        atuador["ativo"] = False
        atuador["fechado"] = True
        try:
            if estava_ativo:
                _neutro(atuador, cfg)
                time.sleep(0.5)
        finally:
            try:
                _remover_pwm(atuador)
            finally:
                for nome in ("pca", "i2c"):
                    try:
                        atuador[nome].deinit()
                    except Exception:
                        pass