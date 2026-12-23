#!/usr/bin/env python3
"""Teste grafico de dois canais selecionaveis do PCA9685.

Status epistemico:
    IMPLEMENTACAO criada em 01/10/2026 e revisada em 02/10/2026.
    O endereco padrao do projeto (0x40) e verificado no barramento I2C,
    mesmo quando outros sensores estao presentes. O PCA nao possui identificador exclusivo;
    portanto, endereco detectado nao equivale a identidade confirmada.
    DADOS OBSERVADOS informados pelo pesquisador: limites da direcao agora no CH0 e
    faixa/zona morta do ESC agora no CH4. A nova interface por contagem fisica ainda
    precisa de validacao visual e experimento no hardware.

Seguranca:
    - As duas barras iniciam no degrau 0 (neutro) nos canais 0 e 4.
    - Na direcao e nos canais gerais, cada posicao adjacente representa uma
      contagem fisica de 12 bits do PCA9685. No ESC/CH4, a transicao entre o
      neutro e o primeiro degrau ativo salta diretamente ao limiar de partida.
      Somente neste teste, degraus adicionais liberam a faixa ESC configurada.
      A 50 Hz, uma contagem equivale nominalmente a 4,8828125 us.
    - A porcentagem exibida representa apenas o curso relativo entre os limites
      configurados, nao potencia, velocidade nem angulo medidos.
    - A direcao no canal 0 preserva 1054..1932 us. O canal 4 permite a faixa
      configurada de 1250..1750 us, sem ampliar limites eletricos anteriores.
    - A reversao direta do ESC e bloqueada: o programa grava o neutro, reposiciona
      a barra em 0 e exige soltar o mouse e iniciar um novo clique para o sentido
      oposto.
    - Ao fechar normalmente, tenta neutralizar, aguarda e remove todos os sinais.
    - O botao EMERGENCIA remove imediatamente os 16 sinais PWM.
    - Um PCA9685 pode manter o ultimo PWM se a comunicacao falhar. Mantenha o
      desligamento da potencia ao alcance.

Uso:
    python motores_teste.py
    python3 motores_teste.py
    py motores_teste.py

Endereco explicito se os jumpers do controlador tiverem sido alterados:
    python motores_teste.py --address 0x40
"""

from __future__ import annotations

if __name__ == "__main__":
    import sys as _sys_sim
    if any(a in ("-simulacao", "--simulacao", "--simular") for a in _sys_sim.argv[1:]):
        from _simulacao_local import preparar_execucao
        preparar_execucao(__file__)


import argparse
from _display_ui import (
    configurar_janela_touch, criar_area_operacional, criar_area_rolavel,
)
import sys
from time import monotonic, sleep


CHANNEL_COUNT = 16
ALLCALL_ADDRESS = 0x70
PROJECT_PCA_ADDRESS = 0x40
PWM_FREQUENCY_HZ = 50
PCA_PWM_COUNTS = 4_096
PCA_MAX_COUNT = PCA_PWM_COUNTS - 1
PWM_COUNT_STEP_US = 1_000_000.0 / (PWM_FREQUENCY_HZ * PCA_PWM_COUNTS)
DEFAULT_MIN_PULSE_US = 1_400
DEFAULT_NEUTRAL_PULSE_US = 1_500
DEFAULT_MAX_PULSE_US = 1_600
STEERING_CHANNEL = 0
ESC_CHANNEL = 4
CHANNEL_NAMES = {STEERING_CHANNEL: "DIRECAO", ESC_CHANNEL: "ESC"}
# DADOS OBSERVADOS em 02/10/2026 na barra direta anterior: o carrinho parte em
# -20/+20 e para ao retornar a -16/+16. Pela conversao entao vigente, esses
# pontos correspondem as contagens abaixo. Isso caracteriza histerese; nao e
# medicao de velocidade e ainda precisa de repeticao experimental.
ESC_REVERSE_START_COUNT = 287
ESC_REVERSE_STOP_COUNT = 291
ESC_FORWARD_STOP_COUNT = 323
ESC_FORWARD_START_COUNT = 327
# Faixas por canal derivadas dos testes informados pelo pesquisador.
# Direcao: limite observado. ESC: limite estimado pelo som, sem medicao de RPM.
SPECIAL_CHANNEL_RANGES_US = {
    STEERING_CHANNEL: (1_054, 1_500, 1_932),
    ESC_CHANNEL: (1_250, 1_500, 1_750),
}


def parse_i2c_address(text: str) -> int:
    try:
        address = int(text, 0)
    except ValueError as exc:
        raise argparse.ArgumentTypeError(
            "endereco invalido; use, por exemplo, 0x40"
        ) from exc
    if not 0x08 <= address <= 0x77:
        raise argparse.ArgumentTypeError("endereco deve estar entre 0x08 e 0x77")
    if address == ALLCALL_ADDRESS:
        raise argparse.ArgumentTypeError(
            "0x70 e ALLCALL; informe o endereco individual"
        )
    return address


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Controla graficamente os 16 canais de um PCA9685."
    )
    parser.add_argument(
        "--address",
        type=parse_i2c_address,
        default=None,
        help="endereco individual; padrao do projeto: 0x40, verificado no barramento",
    )
    parser.add_argument("--self-test", action="store_true", help="valida selecao de endereco sem acessar hardware")
    parser.add_argument("--min-us", type=int, default=DEFAULT_MIN_PULSE_US)
    parser.add_argument("--neutral-us", type=int, default=DEFAULT_NEUTRAL_PULSE_US)
    parser.add_argument("--max-us", type=int, default=DEFAULT_MAX_PULSE_US)
    args = parser.parse_args()
    if not 500 <= args.min_us < args.neutral_us < args.max_us <= 2_500:
        parser.error(
            "use 500 <= --min-us < --neutral-us < --max-us <= 2500"
        )
    min_count = pulse_to_pwm_count(args.min_us)
    neutral_count = pulse_to_pwm_count(args.neutral_us)
    max_count = pulse_to_pwm_count(args.max_us)
    if not min_count < neutral_count < max_count:
        parser.error(
            "a faixa geral colapsa apos a conversao para 12 bits; "
            "afaste --min-us, --neutral-us e --max-us"
        )
    return args


def pulse_to_duty_cycle(pulse_us: int) -> int:
    """Conversao historica preservada para obter as contagens ja utilizadas."""
    duty_cycle = round(pulse_us * PWM_FREQUENCY_HZ * 0xFFFF / 1_000_000)
    return max(0, min(0xFFFF, duty_cycle))


def pulse_to_pwm_count(pulse_us: int) -> int:
    """Reproduz a contagem de 12 bits gerada pela biblioteca instalada."""
    return pulse_to_duty_cycle(pulse_us) >> 4


def pwm_count_to_duty_cycle(count: int) -> int:
    """Codifica uma contagem exata sem reconverter por microssegundos."""
    if not 0 <= count <= PCA_MAX_COUNT:
        raise ValueError(f"contagem PWM fora de 0..{PCA_MAX_COUNT}: {count}")
    return count << 4


def pwm_count_to_nominal_pulse_us(count: int) -> float:
    if not 0 <= count <= PCA_MAX_COUNT:
        raise ValueError(f"contagem PWM fora de 0..{PCA_MAX_COUNT}: {count}")
    return count * PWM_COUNT_STEP_US


def pulse_range_for_channel(
    channel: int, args: argparse.Namespace
) -> tuple[int, int, int]:
    return SPECIAL_CHANNEL_RANGES_US.get(
        channel, (args.min_us, args.neutral_us, args.max_us)
    )


def pwm_count_range_for_channel(
    channel: int, args: argparse.Namespace
) -> tuple[int, int, int]:
    return tuple(
        pulse_to_pwm_count(pulse_us)
        for pulse_us in pulse_range_for_channel(channel, args)
    )


def esc_hysteresis_counts(
    args: argparse.Namespace,
) -> tuple[int, int, int, int, int]:
    """Retorna partida-/parada-/neutro/parada+/partida+ em contagens."""
    min_count, neutral_count, max_count = pwm_count_range_for_channel(
        ESC_CHANNEL, args
    )
    start_negative = ESC_REVERSE_START_COUNT
    stop_negative = ESC_REVERSE_STOP_COUNT
    stop_positive = ESC_FORWARD_STOP_COUNT
    start_positive = ESC_FORWARD_START_COUNT
    if not (
        min_count
        <= start_negative
        < stop_negative
        < neutral_count
        < stop_positive
        < start_positive
        <= max_count
    ):
        raise ValueError("limiares de histerese do ESC fora da faixa configurada")
    return (
        start_negative,
        stop_negative,
        neutral_count,
        stop_positive,
        start_positive,
    )


def slider_step_bounds(
    channel: int, args: argparse.Namespace
) -> tuple[int, int]:
    min_count, neutral_count, max_count = pwm_count_range_for_channel(
        channel, args
    )
    if not min_count < neutral_count < max_count:
        raise ValueError(
            f"faixa do CH{channel} colapsa em 12 bits: "
            f"{min_count}/{neutral_count}/{max_count}"
        )
    if channel == ESC_CHANNEL:
        # Excecao autorizada SOMENTE para este programa de calibracao.
        start_negative, _, _, _, start_positive = esc_hysteresis_counts(args)
        return min_count - start_negative - 1, max_count - start_positive + 1
    return min_count - neutral_count, max_count - neutral_count


def slider_step_to_pwm_count(
    channel: int, step: int, args: argparse.Namespace
) -> int:
    min_step, max_step = slider_step_bounds(channel, args)
    bounded_step = max(min_step, min(max_step, int(step)))
    _, neutral_count, _ = pwm_count_range_for_channel(channel, args)
    if channel == ESC_CHANNEL:
        start_negative, _, _, _, start_positive = esc_hysteresis_counts(args)
        if bounded_step < 0:
            return start_negative + bounded_step + 1
        if bounded_step > 0:
            return start_positive + bounded_step - 1
        return neutral_count
    return neutral_count + bounded_step


def pwm_count_to_course_percent(
    channel: int, count: int, args: argparse.Namespace
) -> float:
    min_count, neutral_count, max_count = pwm_count_range_for_channel(
        channel, args
    )
    bounded = max(min_count, min(max_count, count))
    if bounded < neutral_count:
        return -100.0 * (neutral_count - bounded) / (neutral_count - min_count)
    if bounded > neutral_count:
        return 100.0 * (bounded - neutral_count) / (max_count - neutral_count)
    return 0.0


def pwm_count_side(
    channel: int, count: int, args: argparse.Namespace
) -> int:
    """Retorna -1, 0 ou +1 em relacao ao neutro configurado do canal."""
    _, neutral_count, _ = pwm_count_range_for_channel(channel, args)
    if count < neutral_count:
        return -1
    if count > neutral_count:
        return 1
    return 0


def esc_region_for_count(count: int, args: argparse.Namespace) -> str:
    (
        start_negative,
        stop_negative,
        neutral_count,
        stop_positive,
        start_positive,
    ) = esc_hysteresis_counts(args)
    if count == neutral_count:
        return "neutro"
    if count == start_negative:
        return "partida para tras observada"
    if count == start_positive:
        return "partida para frente observada"
    if count == stop_negative:
        return "parada no retorno de tras observada"
    if count == stop_positive:
        return "parada no retorno da frente observada"
    if start_negative < count < start_positive:
        return "zona central com histerese observada"
    return "faixa ativa alem do limiar de partida"


def format_pwm_position(
    channel: int, step: int, args: argparse.Namespace
) -> str:
    count = slider_step_to_pwm_count(channel, step, args)
    course_percent = pwm_count_to_course_percent(channel, count, args)
    nominal_pulse_us = pwm_count_to_nominal_pulse_us(count)
    region = (
        f" | {esc_region_for_count(count, args)}"
        if channel == ESC_CHANNEL
        else ""
    )
    return (
        f"degrau {step:+d} | PWM {count}/{PCA_MAX_COUNT} | "
        f"{course_percent:+.2f}% | {nominal_pulse_us:.3f} us nominal"
        f"{region}"
    )


def channel_role_text(channel: int, args: argparse.Namespace) -> str:
    role = CHANNEL_NAMES.get(channel, "CANAL GERAL")
    min_count, neutral_count, max_count = pwm_count_range_for_channel(
        channel, args
    )
    text = f"{role} | contagens {min_count} / {neutral_count} / {max_count}"
    if channel == ESC_CHANNEL:
        start_negative, _, _, _, start_positive = esc_hysteresis_counts(args)
        text += f" | partida {start_negative}/{start_positive}"
    return text


def format_slider_range(channel: int, args: argparse.Namespace) -> str:
    min_step, max_step = slider_step_bounds(channel, args)
    if channel == ESC_CHANNEL:
        start_negative, _, _, _, start_positive = esc_hysteresis_counts(args)
        return (
            f"ESC LIVRE: {min_step:+d}..{max_step:+d} | 0 neutro | "
            f"partida -1/{start_negative}, +1/{start_positive}"
        )
    return (
        f"faixa: degrau {min_step:+d} = -100% do curso | "
        f"degrau 0 = neutro | degrau {max_step:+d} = +100% do curso"
    )


def disable_all_channels(pca: object) -> None:
    failures: list[tuple[int, BaseException]] = []
    for index in range(CHANNEL_COUNT):
        try:
            pca.channels[index].duty_cycle = 0
        except BaseException as exc:
            failures.append((index, exc))
    if failures:
        details = "; ".join(
            f"CH{index}: {type(exc).__name__}: {exc}"
            for index, exc in failures
        )
        raise RuntimeError(
            "nao foi possivel remover PWM de todos os canais; " + details
        )


def set_selected_neutral(
    pca: object, args: argparse.Namespace, channels: list[int]
) -> None:
    for channel in channels:
        _, neutral_count, _ = pwm_count_range_for_channel(channel, args)
        pca.channels[channel].duty_cycle = pwm_count_to_duty_cycle(neutral_count)


def scan_i2c(i2c: object, timeout_s: float = 2.0) -> list[int]:
    deadline = monotonic() + timeout_s
    while not i2c.try_lock():
        if monotonic() >= deadline:
            raise TimeoutError("nao foi possivel obter acesso ao barramento I2C")
        sleep(0.01)
    try:
        return list(i2c.scan())
    finally:
        i2c.unlock()


def choose_address(detected: list[int], requested: int | None) -> int:
    individual = [
        address
        for address in detected
        if 0x08 <= address <= 0x77 and address != ALLCALL_ADDRESS
    ]
    if requested is not None:
        if requested == ALLCALL_ADDRESS:
            raise RuntimeError("0x70 e ALLCALL, nao um endereco individual")
        if requested not in individual:
            raise RuntimeError(
                f"endereco solicitado 0x{requested:02X} nao foi detectado; "
                f"detectados: {format_addresses(detected)}"
            )
        return requested
    if PROJECT_PCA_ADDRESS in individual:
        return PROJECT_PCA_ADDRESS
    raise RuntimeError(
        f"PCA9685 configurado em 0x{PROJECT_PCA_ADDRESS:02X} nao encontrado. "
        f"Enderecos detectados: {format_addresses(detected)}. "
        "Revise VCC, GND, SDA e SCL. Se alterou os jumpers, use --address. "
        "Nenhum outro sensor sera selecionado automaticamente."
    )


def format_addresses(addresses: list[int]) -> str:
    return ", ".join(f"0x{address:02X}" for address in addresses) or "nenhum"


def run_self_test() -> int:
    """Verifica a selecao sem abrir I2C, janela ou qualquer atuador."""
    for detected in ([0x40], [0x28, 0x36, 0x40], [0x28, 0x36, 0x40, 0x70]):
        assert choose_address(detected, None) == PROJECT_PCA_ADDRESS
    assert choose_address([0x28, 0x40, 0x41], 0x41) == 0x41
    for detected, requested in (
        ([], None), ([0x70], None), ([0x28], None),
        ([0x28, 0x36, 0x70], None), ([0x40], 0x41), ([0x70], 0x70),
    ):
        try:
            choose_address(detected, requested)
        except RuntimeError:
            pass
        else:
            raise AssertionError(f"endereco indevido aceito: {detected}, {requested}")
    args = argparse.Namespace(min_us=DEFAULT_MIN_PULSE_US,
                              neutral_us=DEFAULT_NEUTRAL_PULSE_US,
                              max_us=DEFAULT_MAX_PULSE_US)
    low, neutral, high = pwm_count_range_for_channel(ESC_CHANNEL, args)
    minimum, maximum = slider_step_bounds(ESC_CHANNEL, args)
    assert minimum < -1 and maximum > 1
    assert slider_step_to_pwm_count(ESC_CHANNEL, minimum, args) == low
    assert slider_step_to_pwm_count(ESC_CHANNEL, maximum, args) == high
    assert slider_step_to_pwm_count(ESC_CHANNEL, 0, args) == neutral
    assert slider_step_to_pwm_count(ESC_CHANNEL, -1, args) == ESC_REVERSE_START_COUNT
    assert slider_step_to_pwm_count(ESC_CHANNEL, 1, args) == ESC_FORWARD_START_COUNT
    assert all(slider_step_to_pwm_count(ESC_CHANNEL, step+1, args)
               - slider_step_to_pwm_count(ESC_CHANNEL, step, args) == 1
               for step in range(minimum, -1))
    assert all(slider_step_to_pwm_count(ESC_CHANNEL, step+1, args)
               - slider_step_to_pwm_count(ESC_CHANNEL, step, args) == 1
               for step in range(1, maximum))
    print(f"Autoteste OK: endereco/falhas e ESC livre {minimum}..{maximum}, PWM {low}/{neutral}/{high}.")
    return 0


def show_startup_error(message: str) -> None:
    """Mantem o erro visivel; chamar somente DEPOIS de liberar o hardware."""
    try:
        import tkinter as tk
        from tkinter import ttk

        root = tk.Tk()
        configurar_janela_touch(root)
    except Exception as exc:
        # Inclui ImportError/TclError se Tk ou a sessao nao estiver disponivel.
        print(f"Nao foi possivel abrir a janela de erro: {exc}", file=sys.stderr)
        return

    root.title("Motores PWM — falha ao iniciar")
    area = criar_area_operacional(root)
    frame = ttk.Frame(area, padding=20)
    frame.pack(fill="both", expand=True)
    ttk.Label(frame, text="Nao foi possivel iniciar", font=("Sans", 22, "bold")).pack(pady=(0, 12))
    ttk.Button(frame, text="Voltar ao painel", command=root.destroy, padding=16).pack(
        side="bottom", fill="x", pady=(12, 0)
    )
    ttk.Label(
        frame,
        text="Teste interrompido. Confira as conexoes e o log do teste.",
        wraplength=max(300, root.winfo_screenwidth() - 80),
        font=("Sans", 14),
    ).pack(side="bottom", pady=(10, 0))
    ttk.Label(
        frame, text=message[:600],
        wraplength=max(300, root.winfo_screenwidth() - 80),
        font=("Sans", 16), justify="left",
    ).pack(fill="both", expand=True)
    root.mainloop()


def safety_text(args: argparse.Namespace) -> str:
    address_text = (
        f"0x{args.address:02X} (informado)"
        if args.address is not None
        else f"0x{PROJECT_PCA_ADDRESS:02X} (configuracao do projeto; sera verificado)"
    )
    general_counts = pwm_count_range_for_channel(1, args)
    direction_counts = pwm_count_range_for_channel(STEERING_CHANNEL, args)
    esc_counts = pwm_count_range_for_channel(ESC_CHANNEL, args)
    (
        esc_start_negative,
        esc_stop_negative,
        _,
        esc_stop_positive,
        esc_start_positive,
    ) = esc_hysteresis_counts(args)
    return (
        "TESTE DOS 16 CANAIS PWM — PCA9685\n\n"
        f"Endereco: {address_text}\n"
        f"Frequencia: {PWM_FREQUENCY_HZ} Hz\n"
        f"Resolucao: 1 contagem = {PWM_COUNT_STEP_US:.7f} us nominal\n"
        f"Canais gerais: contagens {general_counts[0]}/{general_counts[1]}/"
        f"{general_counts[2]}\n"
        f"Canal {STEERING_CHANNEL} DIRECAO: contagens {direction_counts[0]}/"
        f"{direction_counts[1]}/{direction_counts[2]} "
        "(derivadas de 1054/1500/1932 us)\n"
        f"Canal {ESC_CHANNEL} ESC: calibracao preservada "
        f"{esc_counts[0]}/{esc_counts[1]}/{esc_counts[2]}, faixa liberada neste teste\n"
        f"Partida observada do ESC: contagens {esc_start_negative}/"
        f"{esc_start_positive} (degraus antigos -20/+20)\n"
        f"Parada no retorno: contagens {esc_stop_negative}/"
        f"{esc_stop_positive} (degraus antigos -16/+16)\n\n"
        "FUNCIONAMENTO\n"
        "• A janela principal possui duas barras longas com canal selecionavel.\n"
        f"• As barras iniciam em CH{STEERING_CHANNEL}/DIRECAO e "
        f"CH{ESC_CHANNEL}/ESC, ambas no neutro.\n"
        "• Direcao/canais gerais: cada posicao muda uma contagem fisica.\n"
        f"• ESC/CH{ESC_CHANNEL}: faixa configurada liberada SOMENTE neste teste.\n"
        "• -1 envia287, 0 envia307 e +1 envia327; cada degrau adicional muda1 contagem.\n"
        "• Percentual de curso PWM nao equivale a potencia ou velocidade medida.\n"
        "• A zona central/histerese do ESC e saltada entre 0 e +/-1.\n"
        f"• Reversao direta no CH{ESC_CHANNEL} e bloqueada: a primeira tentativa aplica "
        "neutro e volta a barra para 0; solte o mouse e inicie um novo clique "
        "para inverter.\n"
        "• Ao trocar um canal, a barra volta ao neutro e recalibra seus limites.\n"
        "• Arrasto rapido pode agrupar eventos em 8 ms; fora do intertravamento "
        "de reversao, a posicao final gera a contagem indicada.\n"
        "• EMERGENCIA remove o PWM dos 16 canais e fica travada. Somente "
        "REATIVAR NO NEUTRO volta a gerar sinal.\n\n"
        "SEGURANCA OBRIGATORIA\n"
        "• Suspenda as rodas e mantenha pessoas afastadas.\n"
        "• Confirme em quais canais estao os ESCs antes de mover as barras.\n"
        f"• CH{ESC_CHANNEL} pode acelerar alem do minimo: desligamento de potencia acessivel.\n"
        "• Os outros testes continuam limitados a velocidade minima.\n"
        "• Confirme alimentacao, GND comum e desligamento de potencia acessivel.\n"
        "• Microssegundos exibidos sao valores nominais calculados, nao medidos "
        "por osciloscopio.\n"
        "• A faixa geral e uma proposta conservadora, nao uma calibracao.\n"
        "• O endereco configurado e verificado no barramento, mas nao e uma "
        "identificacao eletronicamente comprovada do PCA9685.\n\n"
        "Ao continuar, o programa desabilitara todos os canais, configurara "
        "50 Hz e aplicara neutro somente aos dois canais selecionados."
    )


def show_safety_window(args: argparse.Namespace) -> bool:
    try:
        import tkinter as tk
        from tkinter import ttk
    except ImportError as exc:
        print(safety_text(args))
        print("Erro: Tkinter e necessario para este teste grafico.", file=sys.stderr)
        raise RuntimeError("Tkinter ausente") from exc

    try:
        root = tk.Tk()
        configurar_janela_touch(root)
    except tk.TclError as exc:
        print(safety_text(args))
        print(
            "Erro: este teste exige uma sessao grafica; nao sera iniciado por "
            f"SSH sem tela ({exc}).",
            file=sys.stderr,
        )
        return False

    result = {"continue": False}
    root.title("Teste dos motores — instrucoes e seguranca")
    root.grid_columnconfigure(0, weight=1)
    root.grid_rowconfigure(0, weight=1)
    root.grid_rowconfigure(1, minsize=64)
    corpo = ttk.Frame(root)
    corpo.grid(row=0, column=0, sticky="nsew")
    area = criar_area_rolavel(corpo)
    frame = ttk.Frame(area, padding=18)
    frame.pack(fill="both", expand=True)
    ttk.Label(
        frame,
        text="Teste de dois canais selecionaveis do PCA9685",
        font=("Sans", 16, "bold"),
    ).pack(anchor="w", pady=(0, 10))
    # Somente o texto rola; aceitar/cancelar ficam sempre fora do Canvas.
    text = ttk.Label(frame, text=safety_text(args), wraplength=760,
                     justify="left", font=("Sans", -18))
    text.pack(fill="both", expand=True)
    buttons = ttk.Frame(root, padding=(18, 4))
    buttons.grid(row=1, column=0, sticky="ew", pady=(0, 8))

    def continue_test() -> None:
        result["continue"] = True
        root.destroy()

    tk.Button(buttons, text="Cancelar", font=("Sans", -18), height=2,
              command=root.destroy).pack(side="right")
    tk.Button(
        buttons, text="Entendi — iniciar no neutro", command=continue_test,
        font=("Sans", -18, "bold"), height=2,
    ).pack(side="right", padx=(0, 10))
    root.protocol("WM_DELETE_WINDOW", root.destroy)
    root.bind("<Escape>", lambda _event: root.destroy())
    root.mainloop()
    return result["continue"]


class MotorControlWindow:
    def __init__(self, root: object, pca: object, args: argparse.Namespace) -> None:
        import tkinter as tk
        from tkinter import ttk

        self.root = root
        self.pca = pca
        self.args = args
        self.active = True
        self.closing = False
        self.emergency_latched = False
        self.pwm_state_uncertain = False
        self.selected_channels = [STEERING_CHANNEL, ESC_CHANNEL]
        self.channel_variables: list[object] = []
        self.slider_variables: list[object] = []
        self.scales: list[object] = []
        self.value_labels: list[object] = []
        self.range_labels: list[object] = []
        self.role_labels: list[object] = []
        self.pending_jobs: list[object | None] = [None, None]
        self.pending_values: list[tuple[int, int, int] | None] = [None, None]
        self.reversal_press_required = [False, False]
        self.last_pwm_counts = [
            pwm_count_range_for_channel(channel, args)[1]
            for channel in self.selected_channels
        ]

        root.title("Teste PWM — dois canais selecionaveis")
        area = criar_area_operacional(root)
        area.grid_columnconfigure(0, weight=1)
        area.grid_rowconfigure(0, weight=1, minsize=0)
        area.grid_rowconfigure(1, weight=0, minsize=72)
        main = ttk.Frame(area, padding=(10, 5))
        main.grid(row=0, column=0, sticky="nsew")
        main.grid_columnconfigure(0, weight=1)
        main.grid_rowconfigure((2, 3), weight=1, uniform="canais")
        ttk.Label(
            main,
            text="CONTROLE PWM — DOIS CANAIS",
            font=("Sans", -23, "bold"),
        ).grid(row=0, column=0, sticky="w")
        self.status = tk.Label(
            main,
            text=(
                f"ATIVO | resolucao PCA9685: 1 contagem = "
                f"{PWM_COUNT_STEP_US:.7f} us nominal | barras no neutro"
            ),
            font=("Sans", -15), anchor="w", justify="left",
            height=2, wraplength=810,
        )
        self.status.grid(row=1, column=0, sticky="ew", pady=(1, 3))

        estilo = ttk.Style(root)
        estilo.configure("Motor.TCombobox", padding=(6, 7))

        channel_options = [str(channel) for channel in range(CHANNEL_COUNT)]
        for index, initial_channel in enumerate(self.selected_channels):
            panel = ttk.LabelFrame(main, text=f"Controle {index + 1}", padding=(8, 3))
            panel.grid(row=2 + index, column=0, sticky="nsew", pady=3)
            panel.grid_columnconfigure(0, weight=1)

            header = ttk.Frame(panel)
            header.grid(row=0, column=0, sticky="ew")
            ttk.Label(header, text="CANAL", font=("Sans", -16, "bold")).pack(side="left")
            channel_variable = tk.StringVar(value=str(initial_channel))
            selector = ttk.Combobox(
                header,
                textvariable=channel_variable,
                values=channel_options,
                state="readonly",
                width=3,
                font=("Sans", -18),
                style="Motor.TCombobox",
            )
            selector.pack(side="left", padx=(8, 12))
            selector.bind(
                "<<ComboboxSelected>>",
                lambda _event, control=index: self.on_channel_changed(control),
            )
            role = channel_role_text(initial_channel, args)
            role_label = ttk.Label(header, text=role, font=("Sans", -15))
            role_label.pack(side="left", fill="x", expand=True)

            min_step, max_step = slider_step_bounds(initial_channel, args)
            slider_variable = tk.IntVar(value=0)
            scale = tk.Scale(
                panel,
                from_=min_step,
                to=max_step,
                resolution=1,
                variable=slider_variable,
                orient=tk.HORIZONTAL,
                length=500,
                showvalue=False,
                sliderlength=38,
                width=25,
                tickinterval=0,
                highlightthickness=0,
                command=lambda value, control=index: self.on_slider(control, value),
            )
            scale.bind(
                "<ButtonPress-1>",
                lambda _event, control=index: self.on_slider_press(control),
            )
            scale.grid(row=1, column=0, sticky="ew", pady=(4, 0))
            range_label = ttk.Label(
                panel, text=format_slider_range(initial_channel, args),
                font=("Sans", -14), anchor="center",
            )
            range_label.grid(row=2, column=0, sticky="ew")
            value_label = tk.Label(
                panel, text=format_pwm_position(initial_channel, 0, args),
                font=("Sans", -14, "bold"), height=1, wraplength=790,
            )
            value_label.grid(row=3, column=0, sticky="ew", pady=(1, 0))

            self.channel_variables.append(channel_variable)
            self.slider_variables.append(slider_variable)
            self.scales.append(scale)
            self.value_labels.append(value_label)
            self.range_labels.append(range_label)
            self.role_labels.append(role_label)

        # Faixa exclusiva: o corpo cede espaço, nunca os controles de parada.
        # A margem inferior também evita encostar os alvos na borda do display.
        controls = ttk.Frame(area, padding=(10, 4))
        controls.grid(row=1, column=0, sticky="ew", pady=(0, 8))
        controls.grid_rowconfigure(0, minsize=52)
        controls.grid_columnconfigure((0, 1, 2, 3), weight=1, uniform="acoes")
        tk.Button(
            controls,
            text="DOIS CANAIS\nNO NEUTRO", font=("Sans", -16, "bold"), height=2,
            command=self.all_neutral,
        ).grid(row=0, column=0, sticky="ew", padx=(0, 3))
        tk.Button(
            controls,
            text="REATIVAR\nNO NEUTRO", font=("Sans", -16, "bold"), height=2,
            command=self.reactivate_neutral,
        ).grid(row=0, column=1, sticky="ew", padx=3)
        tk.Button(
            controls,
            text="EMERGÊNCIA\nREMOVER PWM", font=("Sans", -16, "bold"), height=2,
            bg="#bd2424", fg="white", activebackground="#ef5350",
            command=self.emergency_stop,
        ).grid(row=0, column=2, sticky="ew", padx=3)
        tk.Button(controls, text="ENCERRAR", font=("Sans", -16, "bold"), height=2,
                  command=self.close).grid(row=0, column=3, sticky="ew", padx=(3, 0))

        def ajustar_textos(evento):
            largura = max(160, evento.width - 24)
            self.status.configure(wraplength=largura)
            for label in self.value_labels:
                label.configure(wraplength=max(150, largura - 20))

        main.bind("<Configure>", ajustar_textos, add="+")
        root.protocol("WM_DELETE_WINDOW", self.close)
        root.bind("<Escape>", lambda _event: self.emergency_stop())

    def cancel_pending(self, control: int) -> None:
        job = self.pending_jobs[control]
        if job is not None:
            self.root.after_cancel(job)
        self.pending_jobs[control] = None
        self.pending_values[control] = None

    def on_slider_press(self, control: int) -> None:
        """Libera a reversao somente quando comeca um novo gesto do mouse."""
        if self.emergency_latched or not self.active or self.closing:
            return
        if not self.reversal_press_required[control]:
            return
        self.reversal_press_required[control] = False
        self.cancel_pending(control)
        channel = self.selected_channels[control]
        _, neutral_count, _ = pwm_count_range_for_channel(channel, self.args)
        self.last_pwm_counts[control] = neutral_count
        self.slider_variables[control].set(0)
        self.value_labels[control].configure(
            text=format_pwm_position(channel, 0, self.args)
        )
        self.status.configure(
            text=(
                "INTERTRAVAMENTO LIBERADO: este novo clique pode selecionar "
                "o sentido oposto"
            )
        )

    def latch_pwm_error(self, context: str, exc: BaseException) -> None:
        """Trava a interface e tenta remover sinais apos uma falha de I2C."""
        self.active = False
        self.emergency_latched = True
        self.reversal_press_required = [False, False]
        for control in range(2):
            self.cancel_pending(control)
        removal_error = None
        try:
            disable_all_channels(self.pca)
        except BaseException as disable_exc:
            removal_error = disable_exc
        self.pwm_state_uncertain = removal_error is not None
        for variable in self.slider_variables:
            variable.set(0)
        self.last_pwm_counts = [
            pwm_count_range_for_channel(channel, self.args)[1]
            for channel in self.selected_channels
        ]
        for label in self.value_labels:
            label.configure(text="degrau 0 / estado PWM incerto")
        detail = f"{type(exc).__name__}: {exc}"
        if removal_error is not None:
            detail += (
                " | falha adicional ao remover PWM: "
                f"{type(removal_error).__name__}: {removal_error}"
            )
        self.status.configure(
            text=(
                f"FALHA {context}: emergencia travada; "
                "desligue a potencia e revise o I2C"
            )
        )
        print(f"Falha PWM ({context}): {detail}", file=sys.stderr)

    def on_channel_changed(self, control: int) -> None:
        new_channel = int(self.channel_variables[control].get())
        other_control = 1 - control
        if new_channel == self.selected_channels[other_control]:
            self.channel_variables[control].set(str(self.selected_channels[control]))
            if self.pwm_state_uncertain:
                self.status.configure(
                    text=(
                        "ESTADO PWM INCERTO: desligue a potencia. "
                        "Alem disso, selecione canais diferentes."
                    )
                )
            else:
                self.status.configure(
                    text="Selecione canais diferentes para os dois controles."
                )
            return

        self.cancel_pending(control)
        self.reversal_press_required[control] = False
        old_channel = self.selected_channels[control]
        self.active = False
        if not self.emergency_latched:
            try:
                self.pca.channels[old_channel].duty_cycle = 0
            except BaseException as exc:
                self.channel_variables[control].set(str(old_channel))
                self.latch_pwm_error("ao trocar de canal", exc)
                return
        self.selected_channels[control] = new_channel
        min_step, max_step = slider_step_bounds(new_channel, self.args)
        self.scales[control].configure(from_=min_step, to=max_step)
        self.slider_variables[control].set(0)
        _, neutral_count, _ = pwm_count_range_for_channel(
            new_channel, self.args
        )
        self.last_pwm_counts[control] = neutral_count
        self.value_labels[control].configure(
            text=format_pwm_position(new_channel, 0, self.args)
        )
        self.range_labels[control].configure(
            text=format_slider_range(new_channel, self.args)
        )

        role = channel_role_text(new_channel, self.args)
        self.role_labels[control].configure(text=role)
        if self.emergency_latched:
            if self.pwm_state_uncertain:
                self.status.configure(
                    text=(
                        "EMERGENCIA TRAVADA | estado PWM incerto; "
                        "desligue a potencia antes de continuar"
                    )
                )
            else:
                self.status.configure(
                    text=(
                        f"EMERGENCIA TRAVADA | CH {new_channel:02d} "
                        "selecionado com PWM removido; use REATIVAR NO NEUTRO"
                    )
                )
            return
        try:
            self.pca.channels[new_channel].duty_cycle = pwm_count_to_duty_cycle(
                neutral_count
            )
        except BaseException as exc:
            self.latch_pwm_error("ao neutralizar o novo canal", exc)
            return
        self.active = True
        self.status.configure(
            text=(
                f"Controle {control + 1}: CH {new_channel:02d} recalibrado | "
                f"degraus {min_step:+d}..{max_step:+d} | neutro {neutral_count}"
            )
        )

    def on_slider(self, control: int, value: str) -> None:
        channel = self.selected_channels[control]
        step = int(round(float(value)))
        min_step, max_step = slider_step_bounds(channel, self.args)
        step = max(min_step, min(max_step, step))
        if self.emergency_latched:
            self.slider_variables[control].set(0)
            _, neutral_count, _ = pwm_count_range_for_channel(
                channel, self.args
            )
            self.last_pwm_counts[control] = neutral_count
            if self.pwm_state_uncertain:
                self.value_labels[control].configure(
                    text="degrau 0 / estado PWM incerto"
                )
                self.status.configure(
                    text=(
                        "EMERGENCIA TRAVADA | estado PWM incerto; "
                        "desligue a potencia"
                    )
                )
            else:
                self.value_labels[control].configure(
                    text="degrau 0 / PWM removido (emergencia travada)"
                )
                self.status.configure(
                    text=(
                        "EMERGENCIA TRAVADA | use REATIVAR NO NEUTRO "
                        "antes de mover as barras"
                    )
                )
            return
        if self.reversal_press_required[control]:
            self.cancel_pending(control)
            _, neutral_count, _ = pwm_count_range_for_channel(
                channel, self.args
            )
            self.last_pwm_counts[control] = neutral_count
            if step != 0:
                self.slider_variables[control].set(0)
            self.value_labels[control].configure(
                text=format_pwm_position(channel, 0, self.args)
            )
            self.status.configure(
                text=(
                    "REVERSAO BLOQUEADA: solte o mouse e inicie um novo "
                    "clique para selecionar o sentido oposto"
                )
            )
            return
        pwm_count = slider_step_to_pwm_count(channel, step, self.args)
        if (
            channel == ESC_CHANNEL
            and self.active
            and not self.closing
            and pwm_count_side(
                channel, self.last_pwm_counts[control], self.args
            )
            * pwm_count_side(channel, pwm_count, self.args)
            == -1
        ):
            self.cancel_pending(control)
            self.reversal_press_required[control] = True
            _, neutral_count, _ = pwm_count_range_for_channel(
                channel, self.args
            )
            try:
                self.pca.channels[channel].duty_cycle = pwm_count_to_duty_cycle(
                    neutral_count
                )
            except BaseException as exc:
                self.latch_pwm_error("ao intertravar a reversao do ESC", exc)
                return
            self.last_pwm_counts[control] = neutral_count
            self.slider_variables[control].set(0)
            self.value_labels[control].configure(
                text=format_pwm_position(channel, 0, self.args)
            )
            self.status.configure(
                text=(
                    f"REVERSAO BLOQUEADA: neutro confirmado no CH{ESC_CHANNEL}; "
                    "solte o mouse e inicie um novo clique para inverter"
                )
            )
            return
        self.value_labels[control].configure(
            text=format_pwm_position(channel, step, self.args)
        )
        if (
            pwm_count == self.last_pwm_counts[control]
            and self.pending_jobs[control] is None
        ):
            return
        if not self.active or self.closing:
            self.last_pwm_counts[control] = pwm_count
            return

        self.pending_values[control] = (channel, step, pwm_count)
        job = self.pending_jobs[control]
        if job is not None:
            self.root.after_cancel(job)
        self.pending_jobs[control] = self.root.after(
            8, lambda selected=control: self.flush_slider(selected)
        )

    def flush_slider(self, control: int) -> None:
        pending = self.pending_values[control]
        self.pending_jobs[control] = None
        self.pending_values[control] = None
        if pending is None or not self.active or self.closing:
            return
        channel, step, pwm_count = pending
        if channel != self.selected_channels[control]:
            return
        started = monotonic()
        try:
            self.pca.channels[channel].duty_cycle = pwm_count_to_duty_cycle(
                pwm_count
            )
        except BaseException as exc:
            self.latch_pwm_error("durante a escrita do degrau", exc)
            return
        elapsed_ms = (monotonic() - started) * 1_000
        self.last_pwm_counts[control] = pwm_count
        channel_name = CHANNEL_NAMES.get(channel, "")
        course_percent = pwm_count_to_course_percent(
            channel, pwm_count, self.args
        )
        nominal_pulse_us = pwm_count_to_nominal_pulse_us(pwm_count)
        self.status.configure(
            text=(
                f"CH {channel:02d} {channel_name}: degrau {step:+d} | "
                f"contagem {pwm_count} | curso PWM {course_percent:+.2f}% | "
                f"{nominal_pulse_us:.3f} us nominal | "
                f"escrita I2C {elapsed_ms:.1f} ms"
            )
        )

    def all_neutral(self) -> None:
        self.active = False
        self.reversal_press_required = [False, False]
        for control in range(2):
            self.cancel_pending(control)
        for variable in self.slider_variables:
            variable.set(0)
        self.last_pwm_counts = [
            pwm_count_range_for_channel(channel, self.args)[1]
            for channel in self.selected_channels
        ]
        for control, label in enumerate(self.value_labels):
            channel = self.selected_channels[control]
            label.configure(text=format_pwm_position(channel, 0, self.args))
        if self.emergency_latched:
            if self.pwm_state_uncertain:
                self.status.configure(
                    text=(
                        "EMERGENCIA TRAVADA | barras no neutro visual, mas "
                        "estado PWM incerto; desligue a potencia"
                    )
                )
            else:
                self.status.configure(
                    text=(
                        "EMERGENCIA TRAVADA | barras no neutro visual; "
                        "PWM continua removido"
                    )
                )
            return
        try:
            set_selected_neutral(self.pca, self.args, self.selected_channels)
        except BaseException as exc:
            self.latch_pwm_error("ao neutralizar os dois canais", exc)
            return
        self.active = True
        self.status.configure(text="ATIVO | dois canais selecionados no neutro")

    def emergency_stop(self) -> None:
        self.active = False
        self.emergency_latched = True
        self.reversal_press_required = [False, False]
        for control in range(2):
            self.cancel_pending(control)
        removal_error = None
        try:
            disable_all_channels(self.pca)
        except BaseException as exc:
            removal_error = exc
        self.pwm_state_uncertain = removal_error is not None
        for variable in self.slider_variables:
            variable.set(0)
        self.last_pwm_counts = [
            pwm_count_range_for_channel(channel, self.args)[1]
            for channel in self.selected_channels
        ]
        if removal_error is None:
            for label in self.value_labels:
                label.configure(text="degrau 0 / PWM removido")
            self.status.configure(
                text=(
                    "EMERGENCIA TRAVADA: PWM removido dos 16 canais; "
                    "use REATIVAR NO NEUTRO para liberar"
                )
            )
        else:
            for label in self.value_labels:
                label.configure(text="degrau 0 / estado PWM incerto")
            self.status.configure(
                text=(
                    "EMERGENCIA TRAVADA, mas houve falha I2C ao remover PWM; "
                    "desligue a potencia"
                )
            )
            print(
                "Falha ao remover PWM na emergencia: "
                f"{type(removal_error).__name__}: {removal_error}",
                file=sys.stderr,
            )

    def reactivate_neutral(self) -> None:
        self.active = False
        self.reversal_press_required = [False, False]
        for control in range(2):
            self.cancel_pending(control)
        try:
            disable_all_channels(self.pca)
            set_selected_neutral(self.pca, self.args, self.selected_channels)
        except BaseException as exc:
            self.latch_pwm_error("ao reativar no neutro", exc)
            return
        for variable in self.slider_variables:
            variable.set(0)
        self.last_pwm_counts = [
            pwm_count_range_for_channel(channel, self.args)[1]
            for channel in self.selected_channels
        ]
        for control, label in enumerate(self.value_labels):
            channel = self.selected_channels[control]
            label.configure(text=format_pwm_position(channel, 0, self.args))
        self.emergency_latched = False
        self.pwm_state_uncertain = False
        self.active = True
        self.status.configure(text="ATIVO | dois canais reativados no neutro")

    def close(self) -> None:
        if self.closing:
            return
        self.closing = True
        self.active = False
        self.reversal_press_required = [False, False]
        for control in range(2):
            self.cancel_pending(control)
        self.status.configure(
            text=(
                "Encerrando: estado PWM incerto; desligue a potencia..."
                if self.emergency_latched and self.pwm_state_uncertain
                else (
                    "Encerrando: mantendo PWM removido..."
                    if self.emergency_latched
                    else "Encerrando: neutralizando..."
                )
            )
        )
        self.root.update_idletasks()
        try:
            if not self.emergency_latched:
                set_selected_neutral(self.pca, self.args, self.selected_channels)
                sleep(0.5)
        except BaseException as exc:
            print(
                "Aviso ao neutralizar no encerramento: "
                f"{type(exc).__name__}: {exc}",
                file=sys.stderr,
            )
        finally:
            try:
                disable_all_channels(self.pca)
            except BaseException as exc:
                print(
                    "Aviso ao remover PWM no encerramento: "
                    f"{type(exc).__name__}: {exc}",
                    file=sys.stderr,
                )
            self.root.destroy()


def main() -> int:
    args = parse_args()
    if args.self_test:
        return run_self_test()
    if not show_safety_window(args):
        print("Teste cancelado; nenhum hardware foi acessado.")
        return 0

    try:
        import board
        import tkinter as tk
        from adafruit_pca9685 import PCA9685
    except ImportError as exc:
        message = (
            "Dependencia ausente. Instale Adafruit-Blinka e "
            f"adafruit-circuitpython-pca9685. Detalhe: {exc}"
        )
        print(message, file=sys.stderr)
        show_startup_error(message)
        return 2

    i2c = None
    pca = None
    root = None
    startup_error = None
    try:
        i2c = board.I2C()
        detected = scan_i2c(i2c)
        print(f"Enderecos I2C detectados: {format_addresses(detected)}")
        if ALLCALL_ADDRESS in detected:
            print("Nota: 0x70 e o endereco coletivo ALLCALL e foi ignorado.")
        address = choose_address(detected, args.address)
        print(
            f"Candidato selecionado: 0x{address:02X}. "
            "A identidade PCA9685 ainda e uma inferencia."
        )
        pca = PCA9685(i2c, address=address)
        disable_all_channels(pca)
        pca.frequency = PWM_FREQUENCY_HZ
        disable_all_channels(pca)
        set_selected_neutral(pca, args, [STEERING_CHANNEL, ESC_CHANNEL])

        root = tk.Tk()
        configurar_janela_touch(root)
        MotorControlWindow(root, pca, args)
        root.mainloop()
        return 0
    except KeyboardInterrupt:
        print("\nCtrl+C: removendo PWM dos 16 canais.")
        return 130
    except Exception as exc:
        startup_error = f"Erro de I2C/PWM: {type(exc).__name__}: {exc}"
        print(startup_error, file=sys.stderr)
    finally:
        if pca is not None:
            try:
                disable_all_channels(pca)
            except BaseException as exc:
                print(f"Aviso ao remover PWM: {exc}", file=sys.stderr)
            try:
                pca.deinit()
            except BaseException as exc:
                print(f"Aviso ao liberar PCA9685: {exc}", file=sys.stderr)
        if i2c is not None:
            try:
                i2c.deinit()
            except BaseException as exc:
                print(f"Aviso ao liberar I2C: {exc}", file=sys.stderr)

    # Uma mensagem modal antes deste ponto manteria o PWM de uma inicializacao
    # parcial ate o usuario fechar o aviso. Primeiro limpar, so depois informar.
    if root is not None:
        try:
            root.destroy()
        except Exception:
            pass
    if startup_error is not None:
        show_startup_error(startup_error)
    return 1


if __name__ == "__main__":
    raise SystemExit(main())
