"""Calibração do robô na pista: direção, velocidade, giroscópio e curva. Menu no terminal (funciona por SSH).

Rodar sempre da raiz do repositório, com o robô PARADO ao abrir (o giroscópio mede o desvio do sensor):
    python3 -m tests.calibrate_turn

Cada teste imprime o valor a copiar para o config.yaml. Ctrl+C para tudo a qualquer momento.
SEGURANÇA: espaço livre à frente do robô e o corte de energia ao alcance.
"""
import math
import time

import yaml

from robot import actuation, vision

with open("config.yaml", encoding="utf-8") as f:
    cfg = yaml.safe_load(f)

MENU = """
1 - direção: esquerda, direita e centro (confere o lado das rodas)
2 - velocidade: anda reto por alguns segundos; com a distância medida, calcula cm/s
3 - giroscópio: mostra o giro por 10 s enquanto você gira o robô à mão para a DIREITA
4 - curva: esterço fixo até girar 90 graus, como na estratégia giroscopio
5 - círculo: esterço máximo até girar 180 graus; com o diâmetro medido, calcula esterco_max
0 - sair
"""


def perguntar(texto, padrao):
    resposta = input(f"{texto} [{padrao}]: ").strip()
    return type(padrao)(resposta) if resposta else padrao


def segurar(atuador, esterco, modo, segundos, gir=None, giro_alvo=None):
    """Mantém o comando (renovando antes do watchdog) por alguns segundos ou até girar giro_alvo (rad).
    Devolve (tempo decorrido, giro acumulado em rad, com sinal: > 0 para a direita)."""
    t0, girado = time.monotonic(), 0.0
    if gir is not None:
        vision.ler_giro(gir)                 # zera o acumulado
    while time.monotonic() - t0 < segundos:
        actuation.comandar(atuador, esterco, modo, cfg)
        time.sleep(0.05)
        if gir is not None:
            girado += vision.ler_giro(gir)
            if giro_alvo is not None and abs(girado) >= giro_alvo:
                break
    decorrido = time.monotonic() - t0
    actuation.comandar(atuador, 0.0, "parado", cfg)
    return decorrido, girado


def teste_direcao(atuador):
    emax = math.radians(cfg["carro"]["esterco_max"])
    for nome, esterco in (("ESQUERDA", emax), ("DIREITA", -emax), ("CENTRO", 0.0)):
        print(f"  {nome}: direção {actuation.contagem_direcao(esterco, cfg)}")
        segurar(atuador, esterco, "parado", 2.0)
    print("Se ESQUERDA virou as rodas para a direita: atuacao.inverter_direcao: true")


def teste_velocidade(atuador):
    modo = perguntar("modo (cruzeiro ou curva)", "cruzeiro")
    segundos = perguntar("segundos andando", 3.0)
    input(f"Robô no chão, rodas retas, {segundos:.0f} s de espaço livre. Enter para andar...")
    decorrido, _ = segurar(atuador, 0.0, modo, segundos)
    distancia = perguntar("distância percorrida (cm)", 0.0)
    if distancia > 0:
        print(f"-> velocidade.cm_s_{modo}: {distancia / decorrido:.1f}   (motor {actuation.contagem_motor(modo, cfg)})")


def teste_giroscopio(gir):
    print("Gire o robô à mão para a DIREITA (sentido horário, visto de cima)...")
    vision.ler_giro(gir)
    total, t0 = 0.0, time.monotonic()
    while time.monotonic() - t0 < 10.0:
        time.sleep(0.2)
        total += vision.ler_giro(gir)
        print(f"\r  giro acumulado: {math.degrees(total):+7.1f} graus", end="", flush=True)
    print("\nVirando para a direita tem que dar POSITIVO; se deu negativo: giroscopio.inverter: true")


def teste_curva(atuador, gir):
    cc = cfg["curva"]
    lado = perguntar("lado (esquerda ou direita)", "esquerda")
    esterco = math.radians(cc["esterco_giroscopio"]) * (1 if lado == "esquerda" else -1)
    input("Robô no chão com espaço para a curva. Enter para virar...")
    decorrido, girado = segurar(atuador, esterco, "curva", cc["tempo_max"], gir, math.radians(cc["giro_alvo"]))
    print(f"  girou {math.degrees(girado):+.0f} graus em {decorrido:.1f} s (giroscópio)")
    print("Confira no chão se o robô girou mesmo uns 90 graus. Raio grande demais ou pequeno demais:"
          " ajuste curva.esterco_giroscopio")


def teste_circulo(atuador, gir):
    emax = math.radians(cfg["carro"]["esterco_max"])
    input("Marque no chão o centro do eixo traseiro. Robô com espaço para meia volta. Enter para virar...")
    decorrido, girado = segurar(atuador, emax, "curva", 20.0, gir, math.pi)
    print(f"  girou {math.degrees(girado):+.0f} graus em {decorrido:.1f} s")
    diametro = perguntar("distância entre a marca inicial e a final do centro do eixo traseiro (cm)", 0.0)
    if diametro > 0:
        raio = diametro / 2
        print(f"-> carro.esterco_max: {math.degrees(math.atan(cfg['carro']['entre_eixos'] / raio)):.1f}"
              f"   (raio mínimo {raio:.0f} cm)")


print("abrindo o giroscópio (robô parado)...")
gir = vision.abrir_giroscopio(cfg)
atuador = actuation.iniciar(cfg)
try:
    while True:
        print(MENU)
        opcao = input("opção: ").strip()
        if opcao == "0":
            break
        if opcao in ("3", "4", "5") and gir["fonte"] != "realsense":
            print("Este teste precisa do giroscópio da RealSense (giroscopio.fonte: realsense).")
            continue
        if opcao == "1":
            teste_direcao(atuador)
        elif opcao == "2":
            teste_velocidade(atuador)
        elif opcao == "3":
            teste_giroscopio(gir)
        elif opcao == "4":
            teste_curva(atuador, gir)
        elif opcao == "5":
            teste_circulo(atuador, gir)
except KeyboardInterrupt:
    print("\nCtrl+C: parando")
finally:
    actuation.parar(atuador, cfg)
    vision.fechar_giroscopio(gir)