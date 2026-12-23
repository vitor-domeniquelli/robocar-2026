#!/usr/bin/env python3
"""Diagnostico do controlador Stanley sobre a borda branca da D435i do piso.

SOMENTE LEITURA. Calcula o esterco que o Stanley PEDIRIA em cada quadro e
imprime ao lado do esterco que o controle de imagem ativo comanda hoje, para
comparar as duas leis com a mesma percepcao. Nao abre PCA9685, GPIO, UART nem
motores, e nao importa modulo de atuacao: por isso e um programa de terminal e
nao recebe o sufixo _teste, que o painel usa no glob de programas com GUI.

A percepcao e inteiramente reaproveitada de seguidor_borda_branca_teste
(deteccao, projecao no solo, ajuste e erros), sem alterar aquele arquivo. O
teste validar_calibracao_compartilhada garante que a versao ativa continue
controlando por pixels; este programa nao muda isso.

Uso, a partir de programas/testes:
    python3 stanley_diagnostico.py --autoteste
    python3 stanley_diagnostico.py --simular --duracao 10
    python3 stanley_diagnostico.py --duracao 20 --csv ../../resultados/stanley.csv

A relacao angulo de roda -> pulso do servo NAO esta calibrada (ver
ConfigDirecao em _seguimento_linha). Os numeros servem para comparar leis e
observar sinal/ordem de grandeza, nao como calibracao de pista.
"""
from __future__ import annotations

import argparse
import csv
import math
import queue
import signal
import sys
import time
from datetime import datetime
from pathlib import Path

from seguidor_borda_branca_teste import (
    CAMERA_LINHA_SERIAL_PADRAO,
    CameraRGB,
    PREVIEW_M,
    processar_quadro,
)
from _seguimento_linha import (
    ConfigDirecao,
    ControladorStanley,
    ErrosSeguimento,
    angulo_para_pulso,
)

MODULOS_PROIBIDOS = (
    "board", "busio", "adafruit_pca9685", "adafruit_blinka",
    "gpiod", "RPi", "serial", "Controle_BT_teste", "motores_teste",
)

GRAU = 180.0 / math.pi


def conferir_sem_atuacao() -> list[str]:
    """Lista modulos de atuacao que tenham entrado em sys.modules."""
    return [nome for nome in MODULOS_PROIBIDOS if nome in sys.modules]


def esterco_stanley(
    resultado,
    controlador: ControladorStanley,
    velocidade_m_s: float,
    angulo_anterior_rad: float,
    dt: float,
):
    """Converte os erros do quadro no esterco pedido pelo Stanley.

    O Stanley usa apenas ey_m e ephi_rad; os campos de preview entram como
    zero porque ResultadoQuadro nao os expoe e a lei nao os consulta.
    """
    erros = ErrosSeguimento(
        ey_m=float(resultado.ey_m),
        ephi_rad=float(resultado.ephi_rad),
        curvatura=float(resultado.curvatura),
        preview_x_m=0.0,
        preview_y_m=0.0,
        preview_heading_rad=0.0,
    )
    angulo = controlador.atualizar(erros, dt=dt, velocidade_m_s=velocidade_m_s)
    comando = angulo_para_pulso(
        angulo, ConfigDirecao(), anterior=angulo_anterior_rad, dt=dt,
    )
    return comando, erros


def autoteste() -> int:
    """Valida a cadeia sem camera, sem GUI e sem hardware."""
    import numpy as np

    intr = {"fx": 600.0, "fy": 600.0, "cx": 320.0, "cy": 240.0}
    x, y, valido = CameraRGB._malha_solo(intr)
    linha = valido & (x >= 0.09) & (x <= 0.42) & (np.abs(y - 0.10) <= 0.025)
    imagem = np.full((480, 640, 3), 45, dtype=np.uint8)
    imagem[linha] = 245

    resultado = processar_quadro(imagem, intr, preview_m=PREVIEW_M)
    if not resultado.detectou or resultado.ey_m is None:
        print(f"AUTOTESTE_FALHOU deteccao detectou={resultado.detectou}")
        return 1

    controlador = ControladorStanley()
    comando, _ = esterco_stanley(resultado, controlador, 0.15, 0.0, 0.0)
    if not math.isfinite(comando.angulo_rad):
        print("AUTOTESTE_FALHOU angulo nao finito")
        return 1

    # A lei do Stanley amacia com a velocidade: mais rapido, esterco menor.
    lento, _ = esterco_stanley(resultado, controlador, 0.10, 0.0, 0.0)
    rapido, _ = esterco_stanley(resultado, controlador, 0.60, 0.0, 0.0)
    if abs(rapido.angulo_rad) >= abs(lento.angulo_rad):
        print(
            "AUTOTESTE_FALHOU velocidade nao amacia: "
            f"v=0.10 -> {lento.angulo_rad * GRAU:+.2f}deg, "
            f"v=0.60 -> {rapido.angulo_rad * GRAU:+.2f}deg"
        )
        return 1

    # O slew precisa limitar o primeiro quadro a partir do neutro.
    limitado, _ = esterco_stanley(resultado, controlador, 0.15, 0.0, 0.033)
    passo_max = ConfigDirecao().slew_rad_s * 0.033
    if abs(limitado.angulo_rad) > passo_max + 1e-9:
        print("AUTOTESTE_FALHOU slew nao limitou o primeiro quadro")
        return 1

    # Nao deve existir pulso fora da faixa fisica do servo.
    if not 1054 <= comando.pulse_us <= 1932:
        print(f"AUTOTESTE_FALHOU pulso fora da faixa: {comando.pulse_us}")
        return 1

    # A percepcao ativa continua controlando por pixels, intocada.
    imagem_pulso = resultado.pulso_us

    vazados = conferir_sem_atuacao()
    if vazados:
        print(f"AUTOTESTE_FALHOU modulo de atuacao importado: {vazados}")
        return 1

    print(
        f"AUTOTESTE_OK ey={resultado.ey_m:+.4f}m "
        f"ephi={resultado.ephi_rad * GRAU:+.2f}deg "
        f"stanley={comando.angulo_rad * GRAU:+.2f}deg/{comando.pulse_us}us "
        f"imagem={imagem_pulso}us slew=limita velocidade=amacia "
        "atuadores=NAO_IMPORTADOS"
    )
    return 0


def executar(args) -> int:
    camera = CameraRGB(simular=args.simular, camera_serial=args.camera_serial)
    controlador = ControladorStanley(
        ganho=args.ganho, amaciamento_m_s=args.amaciamento,
    )
    linhas_csv = []
    angulo_anterior = 0.0
    pulso_imagem_anterior = 1500
    instante_anterior = None
    quadros = 0
    detectados = 0
    inicio = time.monotonic()

    parar = {"pedido": False}

    def encerrar(*_):
        parar["pedido"] = True

    for sinal in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sinal, encerrar)

    camera.start()
    print(
        f"# stanley_diagnostico | {'SIMULACAO' if args.simular else 'camera ' + args.camera_serial}"
        f" | v={args.velocidade} m/s ganho={args.ganho} amaciamento={args.amaciamento}"
    )
    print("# SOMENTE LEITURA: nenhum atuador acessado")
    print(
        f"{'t(s)':>6} {'ey(cm)':>8} {'ephi(d)':>8} {'kappa':>8} "
        f"{'stanley(d)':>11} {'st(us)':>7} {'img(us)':>8} {'dif(us)':>8}"
    )

    try:
        while not parar["pedido"] and time.monotonic() - inicio < args.duracao:
            try:
                tipo, texto = camera.mensagens.get_nowait()
                print(f"# [{tipo}] {texto}")
                if tipo == "erro":
                    return 1
            except queue.Empty:
                pass

            try:
                imagem, intr, instante = camera.quadros.get(timeout=0.5)
            except queue.Empty:
                continue

            quadros += 1
            dt = 0.0 if instante_anterior is None else max(0.0, instante - instante_anterior)
            instante_anterior = instante

            # Realimenta o pulso do proprio controle de imagem: sem isso ele
            # mostraria so a resposta de um quadro saindo do neutro.
            resultado = processar_quadro(
                imagem, intr, velocidade_m_s=args.velocidade,
                pulso_anterior_us=pulso_imagem_anterior, preview_m=args.preview,
            )
            if not resultado.detectou or resultado.ey_m is None:
                print(f"{instante - inicio:6.2f} {'sem linha: ' + resultado.motivo:>8}")
                continue

            detectados += 1
            pulso_imagem_anterior = resultado.pulso_us
            comando, erros = esterco_stanley(
                resultado, controlador, args.velocidade, angulo_anterior, dt,
            )
            angulo_anterior = comando.angulo_rad
            diferenca = comando.pulse_us - resultado.pulso_us
            print(
                f"{instante - inicio:6.2f} {erros.ey_m * 100:8.2f} "
                f"{erros.ephi_rad * GRAU:8.2f} {erros.curvatura:8.4f} "
                f"{comando.angulo_rad * GRAU:11.2f} {comando.pulse_us:7d} "
                f"{resultado.pulso_us:8d} {diferenca:+8d}"
            )
            if args.csv:
                linhas_csv.append({
                    "t_s": round(instante - inicio, 4),
                    "ey_m": round(erros.ey_m, 5),
                    "ephi_rad": round(erros.ephi_rad, 5),
                    "curvatura": round(erros.curvatura, 5),
                    "stanley_angulo_rad": round(comando.angulo_rad, 5),
                    "stanley_pulso_us": comando.pulse_us,
                    "stanley_limitado": int(comando.limitado),
                    "imagem_pulso_us": resultado.pulso_us,
                    "confianca": round(resultado.confianca, 4),
                    "dt_s": round(dt, 4),
                })
    finally:
        camera.solicitar_parada()
        camera.join(timeout=3.0)

    print(f"# quadros={quadros} com_linha={detectados}")
    vazados = conferir_sem_atuacao()
    print(f"# atuacao importada: {vazados if vazados else 'nenhuma'}")

    if args.csv and linhas_csv:
        destino = Path(args.csv)
        destino.parent.mkdir(parents=True, exist_ok=True)
        with destino.open("w", newline="", encoding="utf-8") as arquivo:
            escritor = csv.DictWriter(arquivo, fieldnames=list(linhas_csv[0]))
            escritor.writeheader()
            escritor.writerows(linhas_csv)
        print(f"# csv: {destino} ({len(linhas_csv)} linhas)")

    return 0 if detectados else 1


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--autoteste", action="store_true",
                        help="valida a cadeia sem camera nem hardware")
    parser.add_argument("--simular", action="store_true",
                        help="linha sintetica que oscila; nao acessa USB")
    parser.add_argument("--duracao", type=float, default=20.0, help="segundos de ensaio")
    parser.add_argument("--velocidade", type=float, default=0.15,
                        help="velocidade nominal m/s usada pela lei de Stanley")
    parser.add_argument("--ganho", type=float, default=1.0, help="ganho do Stanley")
    parser.add_argument("--amaciamento", type=float, default=0.10,
                        help="amaciamento m/s do Stanley")
    parser.add_argument("--preview", type=float, default=PREVIEW_M, help="preview em metros")
    parser.add_argument("--camera-serial", default=CAMERA_LINHA_SERIAL_PADRAO,
                        help="serial SDK da D435i do piso")
    parser.add_argument("--csv", help="caminho para gravar o log por quadro")
    args = parser.parse_args(argv)
    if args.autoteste:
        return autoteste()
    return executar(args)


if __name__ == "__main__":
    raise SystemExit(main())
