#!/usr/bin/env python3
"""Teste de contagem do sensor Hall KY-003 para a odometria do SignUrbNav.

Status epistemico (05/10/2026):
    DADO INFORMADO PELO PESQUISADOR: existem seis imas presos a uma
    engrenagem da reducao. Portanto, na montagem atual, seis pulsos aceitos
    correspondem a uma volta dessa engrenagem da reducao — nao da roda.

    IMPLEMENTACAO: este programa conta uma unica borda de descida por
    passagem do ima usando a interface de eventos GPIO do kernel por meio de
    libgpiod 2.x. Nao ha uma ISR Python: o kernel registra os eventos e uma
    thread Python os retira da fila.

    RESULTADO DE BANCADA INFORMADO EM 06/10/2026 APOS CORRECAO ELETRICA:
    sete ensaios zerados individualmente totalizaram 171 voltas da roda e
    1966 pulsos. A segunda serie produziu exatamente 690/60 = 11,5
    pulsos/volta; o total combinado difere apenas meio pulso dessa relacao.
    Com diametro informado de 65 mm, a calibracao nominal e 17,7568280
    mm/pulso. Validacao no piso sob carga permanece pendente.
    GPIO17/BCM e apenas o padrao proposto.

    LIMITACAO: um unico sensor Hall nao mede sentido. Contagem, distancia e
    velocidade exibidas por este teste sao magnitudes sem sinal.

Seguranca eletrica:
    A pagina do fornecedor do modulo informa alimentacao de 4,5 a 24 V e
    saida coletor aberto. O pesquisador informou que a montagem atual alimenta
    o KY-003 com 3V3 e GND. A origem dessa alimentacao ainda deve ser
    confirmada. Essa tensao esta abaixo da especificacao
    publicada, portanto o funcionamento confiavel ainda precisa ser testado.
    Meca S/OUT e nao troque para 5 V mantendo S/OUT direto no GPIO. O programa
    nao aciona motor, ESC, servo nem PCA9685.

Uso:
    python odometria_teste.py
    python3 odometria_teste.py
    py odometria_teste.py

Validacao sem GPIO:
    python odometria_teste.py --self-test
    python odometria_teste.py --simular
"""

from __future__ import annotations

if __name__ == "__main__":
    import sys as _sys_sim
    if any(a in ("-simulacao", "--simulacao", "--simular") for a in _sys_sim.argv[1:]):
        from _simulacao_local import preparar_execucao
        preparar_execucao(__file__)


import argparse
from _display_ui import configurar_janela_touch, criar_area_rolavel, criar_area_operacional
import glob
import math
import sys
import threading
from collections import deque
from dataclasses import dataclass
from datetime import timedelta
from pathlib import Path
from time import monotonic_ns, strftime
from typing import Any, Callable


DEFAULT_GPIO = 17
DEFAULT_PULSES_PER_REDUCTION_REV = 6
WHEEL_DIAMETER_MM = 65.0
BENCH_TOTAL_WHEEL_REVS = 171
BENCH_TOTAL_PULSES = 1_966
NOMINAL_PULSES_PER_WHEEL_REV = 11.5
OBSERVED_PULSES_PER_WHEEL_REV = BENCH_TOTAL_PULSES / BENCH_TOTAL_WHEEL_REVS
DEFAULT_MM_PER_PULSE = math.pi * WHEEL_DIAMETER_MM / NOMINAL_PULSES_PER_WHEEL_REV
DEFAULT_EVENT_BUFFER_SIZE = 256
DEFAULT_SPEED_WINDOW = 8
DEFAULT_SPEED_TIMEOUT_S = 2.0
DEFAULT_UI_INTERVAL_MS = 100
MAX_EVENTS_PER_READ = 64


def positive_float(text: str) -> float:
    try:
        value = float(text.replace(",", "."))
    except ValueError as exc:
        raise argparse.ArgumentTypeError("informe um numero") from exc
    if not math.isfinite(value) or value <= 0:
        raise argparse.ArgumentTypeError("o valor deve ser maior que zero")
    return value


def nonnegative_float(text: str) -> float:
    try:
        value = float(text.replace(",", "."))
    except ValueError as exc:
        raise argparse.ArgumentTypeError("informe um numero") from exc
    if not math.isfinite(value) or value < 0:
        raise argparse.ArgumentTypeError("o valor nao pode ser negativo")
    return value


def positive_int(text: str) -> int:
    try:
        value = int(text, 10)
    except ValueError as exc:
        raise argparse.ArgumentTypeError("informe um numero inteiro") from exc
    if value <= 0:
        raise argparse.ArgumentTypeError("o valor deve ser maior que zero")
    return value


def gpio_number(text: str) -> int:
    try:
        value = int(text, 10)
    except ValueError as exc:
        raise argparse.ArgumentTypeError("informe o numero BCM do GPIO") from exc
    if not 0 <= value <= 53:
        raise argparse.ArgumentTypeError("GPIO BCM deve estar entre 0 e 53")
    return value


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description=(
            "Conta voltas da engrenagem da reducao com um KY-003 e permite "
            "calibrar empiricamente a distancia por pulso."
        )
    )
    parser.add_argument(
        "--gpio",
        type=gpio_number,
        default=DEFAULT_GPIO,
        help=f"GPIO em numeracao BCM (proposta padrao: {DEFAULT_GPIO})",
    )
    parser.add_argument(
        "--chip",
        default=None,
        help=(
            "gpiochip explicito, por exemplo /dev/gpiochip0; se omitido, "
            "procura a linha pelo nome GPIO<n>"
        ),
    )
    parser.add_argument(
        "--offset",
        type=int,
        default=None,
        help="offset explicito dentro de --chip; use somente apos gpioinfo",
    )
    parser.add_argument(
        "--pulsos-por-volta-reducao",
        type=positive_int,
        default=DEFAULT_PULSES_PER_REDUCTION_REV,
        help=(
            "pulsos por volta da engrenagem sensoriada "
            f"(montagem atual: {DEFAULT_PULSES_PER_REDUCTION_REV})"
        ),
    )
    parser.add_argument(
        "--debounce-ms",
        type=nonnegative_float,
        default=0.0,
        help=(
            "filtro de eventos solicitado ao kernel, em ms (padrao: 0; "
            "aumente somente apos observar pulsos espurios)"
        ),
    )
    parser.add_argument(
        "--buffer-eventos",
        type=positive_int,
        default=DEFAULT_EVENT_BUFFER_SIZE,
        help=f"tamanho solicitado da fila de eventos (padrao: {DEFAULT_EVENT_BUFFER_SIZE})",
    )
    parser.add_argument(
        "--janela-velocidade",
        type=positive_int,
        default=DEFAULT_SPEED_WINDOW,
        help=f"quantidade de pulsos na estimativa de velocidade (padrao: {DEFAULT_SPEED_WINDOW})",
    )
    parser.add_argument(
        "--timeout-velocidade",
        type=positive_float,
        default=DEFAULT_SPEED_TIMEOUT_S,
        help=(
            "tempo sem pulso para declarar velocidade zero, em segundos "
            f"(padrao: {DEFAULT_SPEED_TIMEOUT_S:g})"
        ),
    )
    parser.add_argument(
        "--mm-por-pulso",
        type=positive_float,
        default=DEFAULT_MM_PER_PULSE,
        help=(
            "calibracao em mm/pulso; padrao de bancada combinado: "
            f"{DEFAULT_MM_PER_PULSE:.7f} (nominal 11,5 pulsos/volta)"
        ),
    )
    parser.add_argument(
        "--simular",
        action="store_true",
        help="nao abre GPIO e mostra um botao para gerar pulsos simulados",
    )
    parser.add_argument(
        "--self-test",
        action="store_true",
        help="executa testes logicos sem janela nem acesso ao hardware",
    )
    args = parser.parse_args()
    if (args.chip is None) != (args.offset is None):
        parser.error("--chip e --offset devem ser usados juntos")
    if args.offset is not None and args.offset < 0:
        parser.error("--offset nao pode ser negativo")
    if args.janela_velocidade < 2:
        parser.error("--janela-velocidade deve ser pelo menos 2")
    return args


def source_description(args: argparse.Namespace) -> str:
    if args.simular:
        return "SIMULACAO: nenhum GPIO sera aberto"
    if args.chip is not None:
        return f"{args.chip}, offset {args.offset} (selecao explicita)"
    return f"GPIO{args.gpio}/BCM (gpiochip descoberto pelo nome da linha)"


def instruction_text(args: argparse.Namespace) -> str:
    calibration = (
        f"{args.mm_por_pulso:.6f} mm/pulso (parametro informado)"
        if args.mm_por_pulso is not None
        else "NAO CALIBRADA"
    )
    return (
        "TESTE DE ODOMETRIA — SENSOR HALL KY-003\n\n"
        "OBJETIVO E ESTADO DO CONHECIMENTO\n"
        "• Dado informado: ha 6 imas em uma engrenagem da reducao.\n"
        "• Na montagem atual, 6 pulsos = 1 volta dessa reducao, nao da roda.\n"
        "• Apos correcao eletrica, 7 ensaios zerados totalizaram 171 voltas "
        "e 1966 pulsos.\n"
        "• A segunda serie confirmou exatamente 11,5 pulsos/volta.\n"
        f"• Calibracao nominal: {DEFAULT_MM_PER_PULSE:.7f} mm/pulso.\n"
        "• Valide no piso, com o peso do carrinho, antes do uso definitivo.\n"
        "• Um unico Hall nao informa o sentido; os valores sao magnitudes.\n"
        "• O teste nao aciona motor, ESC, servo nem PCA9685.\n\n"
        "SEGURANCA ELETRICA E MECANICA\n"
        "• O GPIO do Raspberry Pi aceita no maximo logica de 3,3 V.\n"
        "• Dado informado: o KY-003 esta alimentado com 3V3 e GND.\n"
        "  A origem dessa alimentacao ainda deve ser confirmada.\n"
        "• Isso fica abaixo dos 4,5 V minimos publicados para modulo/A3144;\n"
        "  a deteccao em 3,3 V e um experimento, nao funcionamento confirmado.\n"
        "• Meca S/OUT em relacao ao GND, sem e com o ima, e confirme <= 3,3 V.\n"
        "• Nao mude VCC para 5 V mantendo S/OUT ligado diretamente ao GPIO.\n"
        "• Confirme no proprio modulo os pinos S, + e - e mantenha GND comum.\n"
        "• Prenda os imas mecanicamente; no primeiro teste, gire a reducao a mao.\n\n"
        "COMO USAR\n"
        "1. A contagem inicia automaticamente depois desta confirmacao.\n"
        "2. Primeiro, gire manualmente 10 voltas completas e confirme 60 pulsos.\n"
        "3. Para calibrar, marque o inicio, percorra uma distancia medida,\n"
        "   informe a distancia em milimetros e calcule mm/pulso.\n"
        "4. Use um percurso longo e repita a medicao: a contagem e inteira e\n"
        "   inicio/fim arbitrarios introduzem quantizacao de pulso.\n"
        "5. Pausar ignora pulsos; zerar remove a contagem da sessao.\n"
        "6. Eventos perdidos diferentes de zero invalidam uma calibracao.\n\n"
        "CONFIGURACAO DESTA EXECUCAO\n"
        f"• Fonte: {source_description(args)}\n"
        f"• Pulsos por volta da reducao: {args.pulsos_por_volta_reducao}\n"
        f"• Borda contada: descida (sinal ativo em nivel baixo)\n"
        f"• Debounce solicitado ao kernel: {args.debounce_ms:g} ms\n"
        f"• Buffer solicitado: {args.buffer_eventos} eventos\n"
        f"• Calibracao inicial: {calibration}\n\n"
        "GPIO17 e apenas uma proposta configuravel. A ligacao real ainda deve "
        "ser confirmada e registrada."
    )


def show_instruction_window(args: argparse.Namespace) -> bool | None:
    """Retorna True/False; None significa que nenhuma GUI foi criada."""
    try:
        import tkinter as tk
        from tkinter import ttk
    except ImportError:
        print("Aviso: Tkinter ausente; a janela nao pode ser aberta.", file=sys.stderr)
        return None
    try:
        root = tk.Tk()
        configurar_janela_touch(root)
    except tk.TclError as exc:
        print(f"Aviso: sessao grafica indisponivel ({exc}).", file=sys.stderr)
        return None

    accepted = {"value": False}
    root.title("Odometria — instrucoes e seguranca")
    # A explicacao pode rolar, mas aceitar/cancelar sempre ficam na tela.
    buttons = ttk.Frame(root, padding=(12, 8))
    buttons.pack(side="bottom", fill="x")
    area = criar_area_rolavel(root)
    frame = ttk.Frame(area, padding=18)
    frame.pack(fill="both", expand=True)
    ttk.Label(
        frame,
        text="Teste de odometria com KY-003",
        font=("Sans", 16, "bold"),
    ).pack(anchor="w", pady=(0, 10))
    text = tk.Text(frame, wrap="word", padx=10, pady=10)
    text.insert("1.0", instruction_text(args))
    text.configure(state="disabled")
    text.pack(fill="both", expand=True)

    def proceed() -> None:
        accepted["value"] = True
        root.destroy()

    ttk.Button(buttons, text="Cancelar", command=root.destroy).pack(side="right", ipady=10)
    label = "Entendi — abrir simulacao" if args.simular else "Entendi — iniciar contagem"
    ttk.Button(buttons, text=label, command=proceed).pack(side="right", padx=(0, 10), ipady=10)
    root.protocol("WM_DELETE_WINDOW", root.destroy)
    root.bind("<Escape>", lambda _event: root.destroy())
    root.mainloop()
    return accepted["value"]


@dataclass(frozen=True)
class CounterSnapshot:
    pulses: int
    reduction_revolutions: float
    frequency_hz: float
    reduction_rpm: float
    last_interval_ms: float | None
    distance_mm: float | None
    speed_mm_s: float | None
    lost_events: int
    ignored_while_paused: int
    paused: bool
    mm_per_pulse: float | None


class PulseCounter:
    """Estado thread-safe da contagem e dos calculos derivados."""

    def __init__(
        self,
        pulses_per_reduction_rev: int,
        speed_window: int,
        speed_timeout_s: float,
        mm_per_pulse: float | None = None,
    ) -> None:
        self.pulses_per_reduction_rev = pulses_per_reduction_rev
        self.speed_timeout_ns = round(speed_timeout_s * 1_000_000_000)
        self._timestamps: deque[int] = deque(maxlen=speed_window)
        self._lock = threading.Lock()
        self._pulses = 0
        self._lost_events = 0
        self._ignored_while_paused = 0
        self._last_line_seqno: int | None = None
        self._paused = False
        self._mm_per_pulse = mm_per_pulse

    def record_edge(self, timestamp_ns: int, line_seqno: int | None = None) -> None:
        with self._lock:
            if line_seqno is not None:
                if (
                    self._last_line_seqno is not None
                    and line_seqno > self._last_line_seqno + 1
                ):
                    self._lost_events += line_seqno - self._last_line_seqno - 1
                self._last_line_seqno = line_seqno
            if self._paused:
                self._ignored_while_paused += 1
                return
            if self._timestamps and timestamp_ns <= self._timestamps[-1]:
                # Nao inventa um intervalo para timestamps fora de ordem.
                self._lost_events += 1
                return
            self._pulses += 1
            self._timestamps.append(timestamp_ns)

    def set_paused(self, paused: bool) -> None:
        with self._lock:
            self._paused = paused
            if not paused:
                # Nao misturar o intervalo anterior a pausa na velocidade.
                self._timestamps.clear()

    def reset(self) -> None:
        with self._lock:
            self._pulses = 0
            self._lost_events = 0
            self._ignored_while_paused = 0
            self._last_line_seqno = None
            self._timestamps.clear()

    def set_mm_per_pulse(self, value: float | None) -> None:
        if value is not None and (not math.isfinite(value) or value <= 0):
            raise ValueError("mm por pulso deve ser maior que zero")
        with self._lock:
            self._mm_per_pulse = value

    def snapshot(self, now_ns: int | None = None) -> CounterSnapshot:
        if now_ns is None:
            now_ns = monotonic_ns()
        with self._lock:
            timestamps = tuple(self._timestamps)
            pulses = self._pulses
            lost_events = self._lost_events
            ignored = self._ignored_while_paused
            paused = self._paused
            mm_per_pulse = self._mm_per_pulse

        frequency_hz = 0.0
        last_interval_ms: float | None = None
        if len(timestamps) >= 2:
            interval_ns = timestamps[-1] - timestamps[-2]
            if interval_ns > 0:
                last_interval_ms = interval_ns / 1_000_000.0
            span_ns = timestamps[-1] - timestamps[0]
            age_ns = max(0, now_ns - timestamps[-1])
            if span_ns > 0 and age_ns <= self.speed_timeout_ns and not paused:
                frequency_hz = (len(timestamps) - 1) * 1_000_000_000.0 / span_ns

        reduction_revolutions = pulses / self.pulses_per_reduction_rev
        reduction_rpm = frequency_hz * 60.0 / self.pulses_per_reduction_rev
        distance_mm = None if mm_per_pulse is None else pulses * mm_per_pulse
        speed_mm_s = None if mm_per_pulse is None else frequency_hz * mm_per_pulse
        return CounterSnapshot(
            pulses=pulses,
            reduction_revolutions=reduction_revolutions,
            frequency_hz=frequency_hz,
            reduction_rpm=reduction_rpm,
            last_interval_ms=last_interval_ms,
            distance_mm=distance_mm,
            speed_mm_s=speed_mm_s,
            lost_events=lost_events,
            ignored_while_paused=ignored,
            paused=paused,
            mm_per_pulse=mm_per_pulse,
        )


def normalize_chip_path(value: str) -> str:
    path = Path(value) if value.startswith("/") else Path("/dev") / value
    # Raspberry Pi OS pode manter aliases de compatibilidade, por exemplo
    # /dev/gpiochip4 -> /dev/gpiochip0. Resolver o link evita contar o mesmo
    # controlador fisico duas vezes durante a descoberta por nome.
    return str(path.resolve())


def scan_chip_line_names(gpiod_module: Any, chip_path: str) -> list[tuple[int, str]]:
    chip = gpiod_module.Chip(chip_path)
    try:
        info = chip.get_info()
        result: list[tuple[int, str]] = []
        for offset in range(info.num_lines):
            line_info = chip.get_line_info(offset)
            result.append((offset, line_info.name or ""))
        return result
    finally:
        chip.close()


def resolve_gpio_line(
    gpiod_module: Any,
    gpio: int,
    chip_hint: str | None,
    offset_hint: int | None,
) -> tuple[str, int, str]:
    """Localiza GPIO<n> sem supor que o cabecalho seja gpiochip0 no Pi 5."""
    if chip_hint is not None and offset_hint is not None:
        chip_path = normalize_chip_path(chip_hint)
        lines = scan_chip_line_names(gpiod_module, chip_path)
        if offset_hint >= len(lines):
            raise RuntimeError(
                f"offset {offset_hint} fora de {chip_path} (0..{len(lines) - 1})"
            )
        line_name = lines[offset_hint][1] or "sem nome"
        return chip_path, offset_hint, line_name

    wanted = {f"GPIO{gpio}".casefold(), f"GPIO {gpio}".casefold()}
    candidates: list[tuple[str, int, str]] = []
    errors: list[str] = []
    scanned_chips: set[str] = set()
    for discovered_path in sorted(glob.glob("/dev/gpiochip*")):
        chip_path = normalize_chip_path(discovered_path)
        if chip_path in scanned_chips:
            continue
        scanned_chips.add(chip_path)
        try:
            for offset, name in scan_chip_line_names(gpiod_module, chip_path):
                if name.casefold() in wanted:
                    candidates.append((chip_path, offset, name))
        except OSError as exc:
            errors.append(f"{chip_path}: {exc}")

    if len(candidates) == 1:
        return candidates[0]
    if len(candidates) > 1:
        detail = ", ".join(f"{path}:{offset} ({name})" for path, offset, name in candidates)
        raise RuntimeError(
            f"GPIO{gpio} apareceu em mais de um gpiochip: {detail}. "
            "Use --chip e --offset obtidos com gpioinfo."
        )
    suffix = f" Falhas de leitura: {'; '.join(errors)}" if errors else ""
    raise RuntimeError(
        f"nao foi encontrada uma linha chamada GPIO{gpio} em /dev/gpiochip*. "
        f"Confira gpiodetect/gpioinfo e use --chip/--offset.{suffix}"
    )


class GpiodEdgeSource:
    """Le eventos de borda registrados pelo kernel usando libgpiod 2.x."""

    def __init__(self, args: argparse.Namespace, counter: PulseCounter) -> None:
        try:
            import gpiod
            from gpiod.line import Bias, Clock, Direction, Edge
        except (ImportError, AttributeError) as exc:
            raise RuntimeError(
                "libgpiod Python 2.x nao esta disponivel. No Raspberry Pi OS "
                "Trixie, verifique/instale o pacote python3-libgpiod."
            ) from exc

        version = getattr(gpiod, "__version__", "desconhecida")
        if version != "desconhecida":
            try:
                major = int(str(version).split(".", 1)[0])
            except ValueError:
                major = 0
            if major < 2:
                raise RuntimeError(
                    f"libgpiod Python {version} encontrada; este teste exige a API 2.x"
                )

        try:
            chip_path, offset, line_name = resolve_gpio_line(
                gpiod, args.gpio, args.chip, args.offset
            )
            settings = gpiod.LineSettings(
                direction=Direction.INPUT,
                edge_detection=Edge.FALLING,
                # O KY-003 possui circuito de saida proprio e agora usa
                # condicionamento externo. Nao ativar o pull-up interno do Pi,
                # pois ele alteraria a tensao medida no divisor resistivo.
                bias=Bias.AS_IS,
                debounce_period=timedelta(milliseconds=args.debounce_ms),
                event_clock=Clock.MONOTONIC,
            )
            request = gpiod.request_lines(
                chip_path,
                consumer="signurbnav-odometria",
                config={offset: settings},
                event_buffer_size=args.buffer_eventos,
            )
        except RuntimeError:
            raise
        except (OSError, ValueError, TypeError) as exc:
            raise RuntimeError(
                f"nao foi possivel configurar/reservar a linha GPIO: {exc}"
            ) from exc

        self.description = (
            f"{chip_path}, offset {offset}, linha {line_name}, libgpiod {version}"
        )
        self._counter = counter
        self._request = request
        self._stop = threading.Event()
        self._thread = threading.Thread(
            target=self._read_loop,
            name="ky003-edge-reader",
            daemon=True,
        )
        self.error: str | None = None
        self._thread.start()

    def _read_loop(self) -> None:
        try:
            while not self._stop.is_set():
                if not self._request.wait_edge_events(timedelta(milliseconds=250)):
                    continue
                events = self._request.read_edge_events(max_events=MAX_EVENTS_PER_READ)
                for event in events:
                    self._counter.record_edge(event.timestamp_ns, event.line_seqno)
        except Exception as exc:  # comunicado a interface; nao morre silenciosamente
            if not self._stop.is_set():
                self.error = f"leitura GPIO interrompida: {exc}"

    def close(self) -> None:
        self._stop.set()
        self._thread.join(timeout=1.0)
        self._request.release()


class SimulatedEdgeSource:
    def __init__(self, counter: PulseCounter) -> None:
        self.description = "SIMULACAO — nenhum GPIO aberto"
        self.error: str | None = None
        self._counter = counter
        self._seqno = 0

    def pulse(self) -> None:
        self._seqno += 1
        self._counter.record_edge(monotonic_ns(), self._seqno)

    def close(self) -> None:
        return


def parse_entry_float(value: str, label: str) -> float:
    try:
        number = float(value.strip().replace(",", "."))
    except ValueError as exc:
        raise ValueError(f"{label}: informe um numero") from exc
    if not math.isfinite(number) or number <= 0:
        raise ValueError(f"{label}: o valor deve ser maior que zero")
    return number


def run_gui(args: argparse.Namespace) -> int:
    import tkinter as tk
    from tkinter import messagebox, ttk
    from _perfil_movimento import carregar_perfil, publicar_parametros, observar_perfil
    if args.mm_por_pulso is None:args.mm_por_pulso=carregar_perfil().valores['mm_por_pulso']
    else:publicar_parametros({'mm_por_pulso':args.mm_por_pulso},'Odometria/linha de comando')

    try:
        root = tk.Tk()
        configurar_janela_touch(root)
    except tk.TclError as exc:
        print(f"Erro: a sessao grafica deixou de estar disponivel: {exc}", file=sys.stderr)
        return 1
    root.withdraw()

    counter = PulseCounter(
        args.pulsos_por_volta_reducao,
        args.janela_velocidade,
        args.timeout_velocidade,
        args.mm_por_pulso,
    )
    try:
        source: GpiodEdgeSource | SimulatedEdgeSource
        source = SimulatedEdgeSource(counter) if args.simular else GpiodEdgeSource(args, counter)
    except RuntimeError as exc:
        print(f"Erro ao iniciar a leitura: {exc}", file=sys.stderr)
        messagebox.showerror("Falha ao iniciar odometria", str(exc), parent=root)
        root.destroy()
        return 1

    root.deiconify()
    root.title("SignUrbNav — teste de odometria")
    root.geometry("853x480")
    root.minsize(560, 320)
    closing = False
    calibration_mark: dict[str, int | None] = {
        "pulses": None,
        "lost": None,
        "ignored": None,
    }
    source_error_shown = False

    area = criar_area_operacional(root)
    outer = ttk.Frame(area, padding=8)
    outer.pack(fill="both", expand=True)
    # O corpo cede altura; mensagens/abas nunca empurram os controles para fora.
    outer.grid_columnconfigure(0, weight=1)
    outer.grid_rowconfigure(2, weight=1, minsize=0)
    outer.grid_rowconfigure(3, minsize=62)
    ttk.Label(
        outer,
        text="Odometria da reducao — KY-003",
        font=("Sans", 17, "bold"),
    ).grid(row=0, column=0, sticky="w")
    source_var = tk.StringVar(value=f"Fonte: {source.description}")
    tk.Label(outer, textvariable=source_var, wraplength=810, height=2,
              anchor="w").grid(row=1, column=0, sticky="ew", pady=(0, 4))
    pages = ttk.Notebook(outer)
    pages.grid(row=2, column=0, sticky="nsew")
    metrics_page = ttk.Frame(pages, padding=6)
    calibration_page = ttk.Frame(pages, padding=6)
    log_page = ttk.Frame(pages, padding=6)
    pages.add(metrics_page, text="Medidas")
    pages.add(calibration_page, text="Calibracao")
    pages.add(log_page, text="Registro")

    metrics = ttk.LabelFrame(metrics_page, text="6 pulsos = 1 volta da reducao sensoriada", padding=6)
    metrics.pack(fill="both", expand=True)
    metric_vars = {
        "pulses": tk.StringVar(value="0"),
        "revs": tk.StringVar(value="0"),
        "frequency": tk.StringVar(value="0,000 Hz"),
        "rpm": tk.StringVar(value="0,00 rpm"),
        "interval": tk.StringVar(value="—"),
        "distance": tk.StringVar(value="NAO CALIBRADA"),
        "speed": tk.StringVar(value="NAO CALIBRADA"),
        "lost": tk.StringVar(value="0"),
        "ignored": tk.StringVar(value="0"),
    }
    metric_layout = [
        ("Pulsos aceitos", "pulses"),
        ("Voltas da reducao", "revs"),
        ("Frequencia", "frequency"),
        ("Rotacao da reducao", "rpm"),
        ("Ultimo intervalo", "interval"),
        ("Distancia acumulada", "distance"),
        ("Velocidade linear", "speed"),
        ("Possiveis eventos perdidos", "lost"),
        ("Ignorados durante pausa", "ignored"),
    ]
    for index, (label, key) in enumerate(metric_layout):
        row, column = divmod(index, 3)
        cell = ttk.Frame(metrics, padding=(6, 4))
        cell.grid(row=row, column=column, sticky="nsew")
        ttk.Label(cell, text=label).pack(anchor="w")
        ttk.Label(
            cell,
            textvariable=metric_vars[key],
            font=("Sans", 13, "bold"),
        ).pack(anchor="w")
    for column in range(3):
        metrics.columnconfigure(column, weight=1)

    controls = ttk.Frame(outer)
    controls.grid(row=3, column=0, sticky="nsew", pady=(8, 4))
    controls.grid_rowconfigure(0, weight=1, minsize=46)
    controls.grid_columnconfigure(0, weight=1)
    state_var = tk.StringVar(value="CONTANDO")
    ttk.Label(
        controls,
        textvariable=state_var,
        font=("Sans", 12, "bold"),
        width=17,
    ).grid(row=0, column=0, sticky="w")

    log_entries: list[str] = []
    log_index = 0

    def show_log_entry(delta: int = 0) -> None:
        nonlocal log_index
        if not log_entries:
            return
        log_index = max(0, min(len(log_entries) - 1, log_index + delta))
        log.configure(state="normal")
        log.delete("1.0", "end")
        log.insert("1.0", log_entries[log_index])
        log.configure(state="disabled")
        log_position_var.set(f"Registro {log_index + 1} de {len(log_entries)}")

    def add_log(message: str) -> None:
        nonlocal log_index
        log_entries.append(f"[{strftime('%H:%M:%S')}] {message}")
        del log_entries[:-200]
        log_index = len(log_entries) - 1
        show_log_entry()

    def toggle_pause() -> None:
        snap = counter.snapshot()
        new_state = not snap.paused
        counter.set_paused(new_state)
        if new_state and calibration_mark["pulses"] is not None:
            clear_calibration_mark()
            add_log("Marcacao de calibracao cancelada porque a contagem foi pausada.")
        pause_button.configure(text="Retomar contagem" if new_state else "Pausar contagem")
        state_var.set("PAUSADO — PULSOS IGNORADOS" if new_state else "CONTANDO")
        add_log("Contagem pausada; novos pulsos serao ignorados." if new_state else "Contagem retomada.")

    def clear_calibration_mark() -> None:
        calibration_mark.update(pulses=None, lost=None, ignored=None)
        mark_var.set("Inicio da calibracao ainda nao marcado.")

    def reset_counter() -> None:
        counter.reset()
        clear_calibration_mark()
        add_log("Contadores da sessao zerados; mm/pulso foi preservado.")

    pause_button = ttk.Button(controls, text="Pausar contagem", command=toggle_pause)
    pause_button.grid(row=0, column=3, sticky="nsew", padx=(8, 0))
    ttk.Button(controls, text="Zerar contadores", command=reset_counter).grid(
        row=0, column=2, sticky="nsew", padx=(8, 0))
    if isinstance(source, SimulatedEdgeSource):
        ttk.Button(controls, text="+1 pulso", command=source.pulse).grid(
            row=0, column=1, sticky="nsew", padx=(8, 0))

    calibration = ttk.LabelFrame(calibration_page, text="Calibracao empirica", padding=6)
    calibration.pack(fill="both", expand=True)
    calibration_value_var = tk.StringVar(
        value=(
            f"ATIVA: {args.mm_por_pulso:.7f} mm/pulso (valor inicial)"
            if args.mm_por_pulso is not None
            else "NAO CALIBRADA — distancia e velocidade linear indisponiveis"
        )
    )
    tk.Label(
        calibration,
        textvariable=calibration_value_var,
        font=("Sans", 11, "bold"),
        wraplength=780,
        height=2,
    ).grid(row=0, column=0, columnspan=4, sticky="w", pady=(0, 5))
    mark_var = tk.StringVar(value="Inicio da calibracao ainda nao marcado.")
    tk.Label(calibration, textvariable=mark_var, wraplength=780, height=1).grid(
        row=1, column=0, columnspan=4, sticky="w", pady=(0, 5)
    )

    def mark_calibration_start() -> None:
        snap = counter.snapshot()
        if snap.paused:
            messagebox.showwarning(
                "Contagem pausada",
                "Retome a contagem antes de marcar o inicio.",
                parent=root,
            )
            return
        calibration_mark["pulses"] = snap.pulses
        calibration_mark["lost"] = snap.lost_events
        calibration_mark["ignored"] = snap.ignored_while_paused
        mark_var.set(f"Inicio marcado em {snap.pulses} pulsos aceitos.")
        add_log(f"Inicio da calibracao marcado em {snap.pulses} pulsos.")

    distance_entry = ttk.Entry(calibration, width=16)
    direct_entry = ttk.Entry(calibration, width=16)

    def calculate_calibration() -> None:
        if calibration_mark["pulses"] is None:
            messagebox.showerror(
                "Inicio nao marcado",
                "Clique em Marcar inicio antes do percurso medido.",
                parent=root,
            )
            return
        try:
            measured_mm = parse_entry_float(distance_entry.get(), "distancia medida")
        except ValueError as exc:
            messagebox.showerror("Valor invalido", str(exc), parent=root)
            return
        snap = counter.snapshot()
        if snap.paused or source.error is not None:
            clear_calibration_mark()
            messagebox.showerror(
                "Calibracao invalida",
                "A contagem esta pausada ou a leitura GPIO falhou. "
                "Corrija a leitura, retome e marque um novo inicio.",
                parent=root,
            )
            return
        pulse_delta = snap.pulses - int(calibration_mark["pulses"])
        if pulse_delta <= 0:
            messagebox.showerror(
                "Sem pulsos",
                "Nenhum pulso novo foi aceito desde a marcacao.",
                parent=root,
            )
            return
        if (
            snap.lost_events != calibration_mark["lost"]
            or snap.ignored_while_paused != calibration_mark["ignored"]
        ):
            messagebox.showerror(
                "Calibracao invalida",
                "Houve evento perdido ou pulso ignorado durante o percurso. "
                "Repita a medicao antes de adotar mm/pulso.",
                parent=root,
            )
            return
        mm_per_pulse = measured_mm / pulse_delta
        try:publicar_parametros({'mm_por_pulso':mm_per_pulse},'Odometria/calculada')
        except (OSError,ValueError) as exc:
            messagebox.showerror('Calibracao nao compartilhada',str(exc),parent=root);return
        counter.set_mm_per_pulse(mm_per_pulse)
        calibration_value_var.set(
            f"ATIVA: {mm_per_pulse:.6f} mm/pulso — calculada com "
            f"{measured_mm:.3f} mm / {pulse_delta} pulsos"
        )
        add_log(
            f"Calibracao calculada: {measured_mm:.3f} mm / {pulse_delta} pulsos "
            f"= {mm_per_pulse:.6f} mm/pulso. Repita o percurso para estimar "
            "a dispersao; as casas exibidas nao representam precisao garantida. "
            "Zere os contadores antes de iniciar uma nova medicao de distancia."
        )
        clear_calibration_mark()

    def apply_direct_calibration() -> None:
        try:
            value = parse_entry_float(direct_entry.get(), "mm por pulso")
            publicar_parametros({'mm_por_pulso':value},'Odometria/manual')
        except ValueError as exc:
            messagebox.showerror("Valor invalido", str(exc), parent=root)
            return
        counter.set_mm_per_pulse(value)
        calibration_value_var.set(
            f"ATIVA: {value:.6f} mm/pulso — parametro informado manualmente"
        )
        add_log(
            f"Aplicado {value:.6f} mm/pulso como parametro informado; "
            "nao e resultado experimental deste programa."
        )

    def remove_calibration() -> None:
        counter.set_mm_per_pulse(None)
        calibration_value_var.set(
            "NAO CALIBRADA — distancia e velocidade linear indisponiveis"
        )
        clear_calibration_mark()
        add_log("Calibracao removida.")

    ttk.Button(calibration, text="Marcar inicio", command=mark_calibration_start).grid(
        row=2, column=0, sticky="w", pady=4
    )
    ttk.Label(calibration, text="Distancia real percorrida (mm):").grid(
        row=3, column=0, sticky="w", pady=4
    )
    distance_entry.grid(row=3, column=1, sticky="w", padx=6)
    ttk.Button(calibration, text="Calcular mm/pulso", command=calculate_calibration).grid(
        row=3, column=2, sticky="w", padx=(8, 0)
    )
    ttk.Button(calibration, text="Remover calibracao", command=remove_calibration).grid(
        row=2, column=2, sticky="w", padx=(8, 0)
    )
    ttk.Label(calibration, text="Ou informar mm/pulso:").grid(
        row=4, column=0, sticky="w", pady=(8, 0)
    )
    direct_entry.grid(row=4, column=1, sticky="w", padx=6, pady=(8, 0))
    ttk.Button(calibration, text="Aplicar valor", command=apply_direct_calibration).grid(
        row=4, column=2, sticky="w", padx=(8, 0), pady=(8, 0)
    )
    ttk.Label(
        calibration,
        text=(
            "Use muitos pulsos e repita o percurso. O calculo e uma estimativa; "
            "as casas decimais exibidas nao sao precisao metrologica."
        ),
        wraplength=780,
    ).grid(row=5, column=0, columnspan=4, sticky="w", pady=(8, 0))
    calibration.columnconfigure(3, weight=1)

    log_frame = ttk.LabelFrame(log_page, text="Registro da sessao — um evento por pagina", padding=8)
    log_frame.pack(fill="both", expand=True)
    log_frame.grid_columnconfigure(0, weight=1)
    log_frame.grid_rowconfigure(0, weight=1, minsize=0)
    log_frame.grid_rowconfigure(1, minsize=48)
    log = tk.Text(log_frame, height=6, wrap="word", state="disabled", padx=8, pady=8)
    log.grid(row=0, column=0, sticky="nsew")
    log_controls = ttk.Frame(log_frame)
    log_controls.grid(row=1, column=0, sticky="nsew", pady=(4, 0))
    log_controls.grid_columnconfigure(1, weight=1)
    log_controls.grid_rowconfigure(0, weight=1)
    ttk.Button(log_controls, text="Anterior", command=lambda: show_log_entry(-1)).grid(row=0, column=0, sticky="nsw")
    ttk.Button(log_controls, text="Proximo", command=lambda: show_log_entry(1)).grid(row=0, column=2, sticky="nse")
    log_position_var = tk.StringVar(value="Sem registros")
    ttk.Label(log_controls, textvariable=log_position_var).grid(row=0, column=1)

    def refresh() -> None:
        nonlocal source_error_shown
        if closing:
            return
        snap = counter.snapshot()
        metric_vars["pulses"].set(str(snap.pulses))
        metric_vars["revs"].set(f"{snap.reduction_revolutions:.3f}")
        metric_vars["frequency"].set(f"{snap.frequency_hz:.3f} Hz")
        metric_vars["rpm"].set(f"{snap.reduction_rpm:.2f} rpm")
        metric_vars["interval"].set(
            "—" if snap.last_interval_ms is None else f"{snap.last_interval_ms:.3f} ms"
        )
        if snap.distance_mm is None or snap.speed_mm_s is None:
            metric_vars["distance"].set("NAO CALIBRADA")
            metric_vars["speed"].set("NAO CALIBRADA")
        else:
            metric_vars["distance"].set(
                f"{snap.distance_mm:.2f} mm ({snap.distance_mm / 1000:.4f} m)"
            )
            metric_vars["speed"].set(
                f"{snap.speed_mm_s:.2f} mm/s ({snap.speed_mm_s * 0.0036:.3f} km/h)"
            )
        metric_vars["lost"].set(str(snap.lost_events))
        metric_vars["ignored"].set(str(snap.ignored_while_paused))
        if source.error is not None and not source_error_shown:
            source_error_shown = True
            counter.set_paused(True)
            clear_calibration_mark()
            state_var.set("ERRO NA LEITURA — CONTAGEM PAUSADA")
            source_var.set(f"Erro: {source.error}")
            add_log(source.error)
            messagebox.showerror("Erro na leitura GPIO", source.error, parent=root)
        root.after(DEFAULT_UI_INTERVAL_MS, refresh)

    def close() -> None:
        nonlocal closing
        if closing:
            return
        closing = True
        try:
            source.close()
        except Exception as exc:
            print(f"Aviso ao liberar GPIO: {exc}", file=sys.stderr)
        root.destroy()

    root.protocol("WM_DELETE_WINDOW", close)
    root.bind("<Escape>", lambda _event: close())
    add_log("Interface aberta; a contagem esta ativa. Nenhum atuador foi comandado.")
    if args.mm_por_pulso is None:
        add_log("Distancia e velocidade linear permanecem indisponiveis ate a calibracao.")
    def atualizar_perfil(perfil):
        counter.set_mm_per_pulse(perfil.valores['mm_por_pulso'])
        calibration_value_var.set(f"ATIVA: {perfil.valores['mm_por_pulso']:.6f} mm/pulso — perfil compartilhado")
    observar_perfil(root,lambda:calibration_mark['pulses'] is not None,atualizar_perfil)
    root.after(DEFAULT_UI_INTERVAL_MS, refresh)
    root.mainloop()
    return 0


def run_self_test() -> int:
    counter = PulseCounter(
        pulses_per_reduction_rev=1,
        speed_window=4,
        speed_timeout_s=2.0,
    )
    base = 10_000_000_000
    counter.record_edge(base, 1)
    counter.record_edge(base + 500_000_000, 2)
    counter.record_edge(base + 1_000_000_000, 4)  # seqno 3 ausente
    snap = counter.snapshot(base + 1_100_000_000)
    assert snap.pulses == 3
    assert snap.reduction_revolutions == 3.0
    assert math.isclose(snap.frequency_hz, 2.0)
    assert math.isclose(snap.reduction_rpm, 120.0)
    assert snap.lost_events == 1
    assert snap.distance_mm is None and snap.speed_mm_s is None

    counter.set_mm_per_pulse(125.0)
    snap = counter.snapshot(base + 1_100_000_000)
    assert math.isclose(snap.distance_mm or 0.0, 375.0)
    assert math.isclose(snap.speed_mm_s or 0.0, 250.0)

    counter.set_paused(True)
    counter.record_edge(base + 1_500_000_000, 5)
    snap = counter.snapshot(base + 1_600_000_000)
    assert snap.pulses == 3 and snap.ignored_while_paused == 1
    assert snap.frequency_hz == 0.0

    counter.set_paused(False)
    counter.record_edge(base + 2_000_000_000, 6)
    counter.record_edge(base + 2_500_000_000, 7)
    snap = counter.snapshot(base + 5_000_000_001)
    assert snap.frequency_hz == 0.0

    six_magnets = PulseCounter(
        pulses_per_reduction_rev=DEFAULT_PULSES_PER_REDUCTION_REV,
        speed_window=8,
        speed_timeout_s=2.0,
    )
    for index in range(6):
        six_magnets.record_edge(base + index * 100_000_000, index + 1)
    snap = six_magnets.snapshot(base + 510_000_000)
    assert snap.pulses == 6
    assert math.isclose(snap.reduction_revolutions, 1.0)
    assert math.isclose(snap.frequency_hz, 10.0)
    assert math.isclose(snap.reduction_rpm, 100.0)
    assert math.isclose(OBSERVED_PULSES_PER_WHEEL_REV, 1_966 / 171)
    assert math.isclose(NOMINAL_PULSES_PER_WHEEL_REV, 11.5)
    assert math.isclose(
        DEFAULT_MM_PER_PULSE * NOMINAL_PULSES_PER_WHEEL_REV,
        math.pi * WHEEL_DIAMETER_MM,
    )

    print(
        "SELF-TEST OK: contagem, seqno, pausa, RPM, timeout, calibracao "
        "6 pulsos/volta e calibracao combinada de bancada."
    )
    print("Nenhum GPIO, janela ou atuador foi acessado.")
    return 0


def main() -> int:
    args = parse_args()
    if args.self_test:
        return run_self_test()

    decision = show_instruction_window(args)
    if decision is False:
        print("Teste cancelado; nenhum GPIO foi aberto.")
        return 0
    if decision is None:
        print("\n" + instruction_text(args))
        print(
            "\nA janela obrigatoria nao pode ser aberta nesta sessao. "
            "Por seguranca, nenhum GPIO foi acessado. Use --self-test para "
            "validacao logica ou execute na sessao grafica da Raspberry."
        )
        return 0
    return run_gui(args)


if __name__ == "__main__":
    raise SystemExit(main())
