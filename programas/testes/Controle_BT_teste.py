#!/usr/bin/env python3
"""Teste de controle do carrinho pelo app BT Car Controller via HC-06.

Status epistemico:
    IMPLEMENTACAO criada em 01/10/2026.
    CONFIRMADO NA LISTAGEM DO APP: comandos e configuracoes sao personalizaveis.
    COMANDOS CONFIRMADOS PELO PESQUISADOR: S, F, B, L, R, G, H, I, J, X e x.
    DECISAO EM 07/10/2026: V ou v salva timestamp+pulsos e depois zera.
    IMPLEMENTACAO DE ATUACAO: PCA9685 CH4 para tracao e CH0 para direcao.
    DADO OBSERVADO EM 06/10/2026: L/R estavam fisicamente invertidos.
    IMPLEMENTACAO ATUAL: pulsos de esquerda/direita corrigidos; F/B permanecem
    sem alteracao; o KY-003 e contado por eventos no GPIO17 no mesmo processo.

O teste inicia desarmado, exige confirmacao grafica e aplica 4% da escala
compensada de tracao: o primeiro percentual inteiro que avanca uma contagem
fisica do PCA9685 em cada sentido. Esse percentual e um comando de software,
nao uma medicao de potencia. Um watchdog retorna ambos os canais ao neutro
quando os comandos deixam de chegar.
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
import os
import select
import sys
try:
    import termios
except ImportError:  # Windows: somente simulacao; UART real exige POSIX.
    termios = None
from datetime import datetime
from pathlib import Path
from time import monotonic, sleep
from types import SimpleNamespace


DEFAULT_PORT = "/dev/ttyAMA0"
DEFAULT_BAUD = 115_200
DEFAULT_IDLE_FRAME_MS = 80
READ_SIZE = 512
POLL_MS = 20
MAX_PENDING_BYTES = 4_096
MAX_READS_PER_POLL = 8
MAX_LOG_LINES = 60
PCA_ADDRESS = 0x40
PWM_FREQUENCY_HZ = 50
STEERING_CHANNEL = 0
TRACTION_CHANNEL = 4
STEERING_LEFT_US = 1_932
STEERING_NEUTRAL_US = 1_500
STEERING_RIGHT_US = 1_054
ODOMETRY_GPIO = 17
ODOMETRY_PULSES_PER_REDUCTION_REV = 6
ODOMETRY_PULSES_PER_WHEEL_REV = 11.5
ODOMETRY_MM_PER_PULSE = 17.756828042029266
ODOMETRY_SPEED_WINDOW = 8
ODOMETRY_SPEED_TIMEOUT_S = 2.0
ODOMETRY_EVENT_BUFFER_SIZE = 256
ODOMETRY_LOG_PATH = Path(__file__).resolve().with_name("ODOMETRIAS.txt")
# Frente minima historica preservada. Em28/10/2026 o pesquisador autorizou
# um unico degrau adicional na re do BT por resposta intermitente:
# 1406us/287 -> 1401us/286. Novo limiar experimental, nao potencia medida.
TRACTION_BACKWARD_US = 1_401
TRACTION_NEUTRAL_US = 1_500
TRACTION_FORWARD_US = 1_598
DEFAULT_WATCHDOG_SECONDS = 1
WATCHDOG_OPTIONS_SECONDS = (1, 2, 3, 4, 5)
ARMING_SECONDS = 2.0
# Espera experimental entre sentidos. Nao mede nem garante parada fisica.
BT_REVERSAL_NEUTRAL_SECONDS = 0.5
CONTROL_LOCK_PATH = "/tmp/signurbnav_pca9685.lock"
CONFLICTING_PROGRAMS = frozenset(
    {
        "master_teste.py",
        "motores_teste.py",
        "direcao_teste.py",
        "odometria_teste.py",
        "percurso_5m_teste.py",
        "percurso_programado_teste.py",
        "autocalibracao_movimento_teste.py",
        "seguimento_linha_teste.py",
        "seguidor_borda_branca_teste.py",
        "uart_hc06_teste.py",
        "Controle_BT_teste.py",
        "coleta_placas_teste.py",
    }
)

BAUD_RATES = {} if termios is None else {
    1_200: termios.B1200,
    2_400: termios.B2400,
    4_800: termios.B4800,
    9_600: termios.B9600,
    19_200: termios.B19200,
    38_400: termios.B38400,
    57_600: termios.B57600,
    115_200: termios.B115200,
}

COMMAND_MEANINGS = {
    b"X": "ARMAR",
    b"x": "DESARMAR",
    b"V": "SALVAR_E_ZERAR_ODOMETRIA",
    b"v": "SALVAR_E_ZERAR_ODOMETRIA",
    b"S": "PARADO",
    b"F": "FRENTE",
    b"B": "TRAS",
    b"L": "ESQUERDA",
    b"R": "DIREITA",
    b"G": "FRENTE_ESQUERDA",
    b"H": "FRENTE_DIREITA",
    b"I": "TRAS_ESQUERDA",
    b"J": "TRAS_DIREITA",
}

COMMAND_COMPONENTS = {
    "FRENTE": ("FRENTE", None),
    "TRAS": ("TRAS", None),
    "ESQUERDA": (None, "ESQUERDA"),
    "DIREITA": (None, "DIREITA"),
    "FRENTE_ESQUERDA": ("FRENTE", "ESQUERDA"),
    "FRENTE_DIREITA": ("FRENTE", "DIREITA"),
    "TRAS_ESQUERDA": ("TRAS", "ESQUERDA"),
    "TRAS_DIREITA": ("TRAS", "DIREITA"),
}


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description=(
            "Testa, com armamento e watchdog, o controle do carrinho pelo "
            "app BT Car Controller."
        )
    )
    parser.add_argument(
        "--porta",
        default=DEFAULT_PORT,
        help=f"dispositivo UART (padrao: {DEFAULT_PORT})",
    )
    parser.add_argument(
        "--baud",
        type=int,
        choices=sorted(BAUD_RATES),
        default=DEFAULT_BAUD,
        help=f"velocidade UART (padrao: {DEFAULT_BAUD})",
    )
    parser.add_argument(
        "--intervalo-frame-ms",
        type=int,
        default=DEFAULT_IDLE_FRAME_MS,
        help=(
            "pausa que encerra texto sem CR/LF no monitor sem atuacao "
            f"(padrao: {DEFAULT_IDLE_FRAME_MS} ms)"
        ),
    )
    parser.add_argument("--somente-uart", action="store_true",
                        help="diagnostico RX/TX sem abrir PCA9685, Hall ou motores")
    args = parser.parse_args()
    if not 20 <= args.intervalo_frame_ms <= 2_000:
        parser.error("--intervalo-frame-ms deve ficar entre 20 e 2000")
    return args


def instruction_text(port: str, baud: int, idle_ms: int) -> str:
    return (
        "ESCOLHA O MODO ANTES DE ABRIR O HARDWARE\n"
        "• SOMENTE UART: recebe/envia texto e hex, sem PCA9685/Hall/motores.\n"
        "• CONTROLAR CARRINHO: abre tambem os atuadores, com armamento protegido.\n"
        "• Envio: escolha Nenhum, LF (0A) ou CRLF (0D 0A).\n"
        "• UART: HC-06 TXD -> GPIO15/pino10; RXD <- GPIO14/pino8; GND comum.\n"
        "• Confira a alimentacao do breakout. Abrir nao envia dados automaticamente.\n\n"
        "TESTE DO APP BT CAR CONTROLLER — COM ATUACAO CONTROLADA\n\n"
        f"Porta: {port}\nConfiguracao: {baud} baud, 8N1\n"
        "Controle: cada letra e um comando, sem esperar CR/LF ou pausa.\n"
        f"Monitor de texto sem atuacao: pausa de {idle_ms} ms.\n\n"
        "OBJETIVO\n"
        "• Receber os comandos do aplicativo pelo HC-06.\n"
        "• Mostrar texto, bytes hexadecimais e delimitadores CR/LF.\n"
        f"• Controlar tracao no CH{TRACTION_CHANNEL} e direcao no "
        f"CH{STEERING_CHANNEL} somente apos ARMAR.\n\n"
        "COMO TESTAR\n"
        "1. Conecte o smartphone ao HC-06 no aplicativo.\n"
        "2. Suspenda as rodas e mantenha o desligamento ao alcance.\n"
        "3. Abra o monitor e clique em ARMAR ATUACAO ou envie X.\n"
        "4. Aguarde 2 s, envie S e teste L/R, F/B e depois G/H/I/J.\n"
        "5. Envie x para neutralizar os dois canais e DESARMAR.\n"
        "6. Use as opcoes de inversao se a polaridade estiver trocada.\n\n"
        "SEGURANCA\n"
        "• Este programa ACESSA o PCA9685 e pode movimentar o carrinho.\n"
        f"• Inicia DESARMADO e com CH{TRACTION_CHANNEL}/"
        f"CH{STEERING_CHANNEL} em FULL OFF.\n"
        "• Ao armar, aplica 1500 us aos dois canais por 2 s antes de liberar.\n"
        f"• F/B usam {TRACTION_FORWARD_US}/{TRACTION_BACKWARD_US} us: frente minima "
        "historica e re com um degrau adicional autorizado (experimental).\n"
        "• Isso nao e uma medicao de potencia, torque ou velocidade.\n"
        "• A 50 Hz, esses pulsos geram as contagens PCA9685 327/286.\n"
        "• L/R usam os limites observados 1054/1932 us.\n"
        "• F/B seguem em linha reta: tracao e direcao centralizada.\n"
        "• L/R alteram somente a direcao; mantem a tracao anterior.\n"
        "• G/H/I/J combinam tracao e direcao no mesmo comando.\n"
        "• X maiusculo inicia o armamento protegido de 2 s.\n"
        "• x minusculo neutraliza os dois canais e desarma imediatamente.\n"
        "• G/H/I/J comandam curva; F/B seguintes centralizam a direcao.\n"
        "• S para a tracao e centraliza a direcao.\n"
        f"• Trocar F/B aplica neutro por {BT_REVERSAL_NEUTRAL_SECONDS:.1f} s "
        "e depois o novo sentido, sem precisar enviar S entre eles.\n"
        "• A espera e experimental; nao confirma que o carrinho parou.\n"
        "• Durante a espera, o comando mais recente vale; S/x cancelam.\n"
        "• O watchdog neutraliza ambos se nenhum comando valido chegar "
        "dentro do tempo selecionado.\n"
        "• O dropdown oferece 1 a 5 s; o padrao ao abrir e 1 s.\n"
        "• No controle, CR/LF sao opcionais e ignorados entre letras.\n"
        "• Um watchdog de software NAO protege contra travamento do Pi/I2C; "
        "mantenha o desligamento fisico ao alcance.\n"
        "• Eco automatico inicia desligado para evitar ciclos de mensagens.\n"
        "• A listagem do app informa que os comandos sao personalizaveis; "
        "o mapeamento abaixo foi informado pelo pesquisador.\n\n"
        "MAPEAMENTO INFORMADO\n"
        "• X = ARMAR\n"
        "• x = DESARMAR\n"
        "• V ou v = SALVAR timestamp+pulsos em ODOMETRIAS.txt e ZERAR\n"
        "• S = PARADO\n"
        "• F = FRENTE EM LINHA RETA\n"
        "• B = TRAS EM LINHA RETA\n"
        "• L = ESQUERDA\n"
        "• R = DIREITA\n"
        "• G = FRENTE + ESQUERDA\n"
        "• H = FRENTE + DIREITA\n"
        "• I = TRAS + ESQUERDA\n"
        "• J = TRAS + DIREITA"
    )


def show_instruction_window(port: str, baud: int, idle_ms: int, *, uart_only=False) -> bool | str | None:
    """True=controle, 'uart'=RX/TX sem atuadores; False=cancelar, None=semGUI."""
    try:
        import tkinter as tk
        from tkinter import ttk
    except ImportError:
        print("Aviso: Tkinter ausente; usando o terminal.", file=sys.stderr)
        return None
    try:
        root = tk.Tk()
        configurar_janela_touch(root)
    except tk.TclError as exc:
        print(f"Aviso: sessao grafica indisponivel ({exc}).", file=sys.stderr)
        return None

    result = {"continue": False}
    root.title("Controle BT — instrucoes do teste")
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
        text="Controle BT — escolha controle ou somente UART",
        font=("Sans", 16, "bold"),
    ).pack(anchor="w", pady=(0, 10))
    text = ttk.Label(frame, text=instruction_text(port, baud, idle_ms),
                     wraplength=760, justify="left", font=("Sans", -18))
    text.pack(fill="both", expand=True)
    buttons = ttk.Frame(root, padding=(10, 4))
    buttons.grid(row=1, column=0, sticky="ew", pady=(0, 8))

    def proceed(mode=True) -> None:
        result["continue"] = mode
        root.destroy()

    tk.Button(buttons, text="Cancelar", font=("Sans", -16), height=2,
              command=root.destroy).pack(side="right")
    if not uart_only:
        tk.Button(buttons, text="CONTROLAR CARRINHO", command=proceed,
                  font=("Sans", -16, "bold"), height=2).pack(side="right", padx=6)
    tk.Button(buttons, text="SOMENTE UART — sem motores", command=lambda:proceed("uart"),
              font=("Sans", -16, "bold"), height=2).pack(side="right", padx=6)
    root.protocol("WM_DELETE_WINDOW", root.destroy)
    root.bind("<Escape>", lambda _event: root.destroy())
    root.mainloop()
    return result["continue"]


def configure_uart(fd: int, baud: int) -> list[object]:
    previous = termios.tcgetattr(fd)
    attributes = termios.tcgetattr(fd)
    attributes[0] = 0
    attributes[1] = 0
    attributes[2] = termios.CLOCAL | termios.CREAD | termios.CS8
    attributes[3] = 0
    attributes[4] = BAUD_RATES[baud]
    attributes[5] = BAUD_RATES[baud]
    attributes[6][termios.VMIN] = 0
    attributes[6][termios.VTIME] = 0
    termios.tcsetattr(fd, termios.TCSANOW, attributes)
    termios.tcflush(fd, termios.TCIFLUSH)
    return previous


def console_conflict(port: str) -> bool:
    try:
        with open("/proc/cmdline", encoding="utf-8") as handle:
            command_line = handle.read().split()
    except OSError:
        command_line = []
    resolved = os.path.basename(os.path.realpath(port))
    consoles = {
        item.removeprefix("console=").split(",", 1)[0]
        for item in command_line
        if item.startswith("console=")
    }
    return resolved in consoles or (port == "/dev/serial0" and "serial0" in consoles)


def open_uart(port: str, baud: int) -> tuple[int, list[object]]:
    if console_conflict(port):
        raise RuntimeError(f"{port} esta reservado como console do sistema")
    fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    try:
        import fcntl
        fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        return fd, configure_uart(fd, baud)
    except Exception:
        os.close(fd)
        raise


def printable_text(data: bytes) -> str:
    decoded = data.decode("utf-8", errors="backslashreplace")
    return decoded.encode("unicode_escape").decode("ascii")


UART_TERMINATORS = {"Nenhum": b"", "LF": b"\n", "CRLF": b"\r\n"}


def encode_uart_text(value: str, ending: str) -> bytes:
    """Mesmos terminadores no controle e no diagnostico; sem interpretar comandos."""
    if ending not in UART_TERMINATORS:
        raise ValueError("Terminador UART desconhecido")
    return value.encode("utf-8") + UART_TERMINATORS[ending]


def now_text() -> str:
    return datetime.now().strftime("%H:%M:%S.%f")[:-3]


def append_odometry_record(
    pulses: int,
    *,
    timestamp: datetime | None = None,
    path: Path = ODOMETRY_LOG_PATH,
) -> str:
    """Acrescenta uma medicao ao arquivo e a confirma em disco."""
    if pulses < 0:
        raise ValueError("a quantidade de pulsos nao pode ser negativa")
    moment = timestamp or datetime.now().astimezone()
    timestamp_text = moment.isoformat(timespec="milliseconds")
    line = f"{timestamp_text} | pulsos={pulses}\n"
    with path.open("a", encoding="utf-8", newline="\n") as handle:
        handle.write(line)
        handle.flush()
        os.fsync(handle.fileno())
    return timestamp_text


def write_all(fd: int, data: bytes) -> None:
    sent = 0
    while sent < len(data):
        try:
            count = os.write(fd, data[sent:])
        except BlockingIOError:
            _, writable, _ = select.select([], [fd], [], 0.5)
            if not writable:
                raise TimeoutError("tempo esgotado ao aguardar a UART")
            continue
        if count == 0:
            raise OSError("a UART nao aceitou os dados")
        sent += count
    termios.tcdrain(fd)


def pulse_to_duty_cycle(pulse_us: int) -> int:
    """Usa a mesma conversao aplicada durante a calibracao dos atuadores."""
    duty_cycle = round(pulse_us * PWM_FREQUENCY_HZ * 0xFFFF / 1_000_000)
    return max(0, min(0xFFFF, duty_cycle))


def set_channel_pulse(pca: object, channel: int, pulse_us: int) -> None:
    pca.channels[channel].duty_cycle = pulse_to_duty_cycle(pulse_us)


def disable_control_channels(pca: object) -> None:
    """Desliga primeiro a tracao e depois a direcao."""
    pca.channels[TRACTION_CHANNEL].duty_cycle = 0
    pca.channels[STEERING_CHANNEL].duty_cycle = 0


def conflicting_control_processes() -> list[str]:
    """Detecta programas conhecidos que possam disputar UART ou PCA9685."""
    conflicts: list[str] = []
    own_pid = os.getpid()
    try:
        entries = os.listdir("/proc")
    except OSError:
        return conflicts
    for entry in entries:
        if not entry.isdigit() or int(entry) == own_pid:
            continue
        try:
            raw = open(
                f"/proc/{entry}/cmdline", "rb", buffering=0
            ).read().replace(b"\x00", b" ")
        except (FileNotFoundError, PermissionError, ProcessLookupError, OSError):
            continue
        command_line = raw.decode("utf-8", errors="replace")
        if any(name in command_line for name in CONFLICTING_PROGRAMS):
            conflicts.append(f"PID {entry}: {command_line.strip()}")
    return conflicts


def acquire_control_lock() -> int:
    import fcntl

    lock_fd = os.open(CONTROL_LOCK_PATH, os.O_CREAT | os.O_RDWR, 0o600)
    try:
        fcntl.flock(lock_fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        os.close(lock_fd)
        raise RuntimeError(
            "outro teste ja possui o bloqueio do PCA9685: "
            f"{CONTROL_LOCK_PATH}"
        ) from None
    return lock_fd


class FrameDecoder:
    """Separa frames por CR/LF ou por periodo de inatividade."""

    def __init__(self, idle_ms: int) -> None:
        self.idle_seconds = idle_ms / 1_000
        self.pending = bytearray()
        self.last_byte_time: float | None = None

    def feed(self, data: bytes, current_time: float) -> list[bytes]:
        frames: list[bytes] = []
        for byte in data:
            if byte in (0x0D, 0x0A):
                if self.pending:
                    frames.append(bytes(self.pending))
                    self.pending.clear()
            else:
                self.pending.append(byte)
                if len(self.pending) >= MAX_PENDING_BYTES:
                    frames.append(bytes(self.pending))
                    self.pending.clear()
            self.last_byte_time = current_time
        return frames

    def flush_idle(self, current_time: float) -> bytes | None:
        if (
            self.pending
            and self.last_byte_time is not None
            and current_time - self.last_byte_time >= self.idle_seconds
        ):
            frame = bytes(self.pending)
            self.pending.clear()
            return frame
        return None

    def reset(self) -> None:
        self.pending.clear()
        self.last_byte_time = None


class BTCommandDecoder:
    """Protocolo do app: uma letra por comando, independente do pacote UART.

    O monitor de texto continua usando FrameDecoder. Bytes desconhecidos
    tambem sao entregues: register_frame deve desarmar, nunca ignora-los.
    """

    def __init__(self, idle_ms: int) -> None:
        self.pending = b""

    def feed(self, data: bytes, current_time: float) -> list[bytes]:
        return [bytes((byte,)) for byte in data if byte not in (0x0D, 0x0A)]

    def flush_idle(self, current_time: float) -> None:
        return None

    def reset(self) -> None:
        self.pending = b""


class VehicleController:
    """Estado de seguranca e comandos dos dois canais do carrinho."""

    def __init__(
        self,
        pca: object,
        watchdog_seconds: int = DEFAULT_WATCHDOG_SECONDS,
    ) -> None:
        self.pca = pca
        from _perfil_movimento import carregar_perfil
        self.perfil_movimento = carregar_perfil()
        self.perfil_fixo = False
        self.armed = False
        self.arming = False
        self.requires_stop = True
        self.traction_us: int | None = None
        self.steering_us: int | None = None
        self.watchdog_seconds = DEFAULT_WATCHDOG_SECONDS
        self.watchdog_deadline: float | None = None
        self.last_movement_command_time: float | None = None
        self.last_traction_direction: str | None = None
        self.fault: str | None = None
        self.set_watchdog_seconds(watchdog_seconds)

    def set_watchdog_seconds(self, seconds: int) -> None:
        if seconds not in WATCHDOG_OPTIONS_SECONDS:
            raise ValueError(
                "watchdog deve ser um valor inteiro entre 1 e 5 segundos"
            )
        self.watchdog_seconds = seconds
        if (
            self.watchdog_deadline is not None
            and self.last_movement_command_time is not None
        ):
            self.watchdog_deadline = (
                self.last_movement_command_time + self.watchdog_seconds
            )

    def mark_fault(self, message: str) -> None:
        self.armed = False
        self.arming = False
        self.requires_stop = True
        self.watchdog_deadline = None
        self.last_movement_command_time = None
        self.last_traction_direction = None
        self.fault = message

    def initialize_off(self) -> None:
        disable_control_channels(self.pca)
        self.traction_us = None
        self.steering_us = None

    def pulso_direcao(self, lado=None):
        v=self.perfil_movimento.valores
        return (1500+v['trim_us']) if lado is None else v['esterco_'+lado.lower()+'_us']

    def _write_traction(self, pulse_us: int) -> None:
        allowed = {
            TRACTION_BACKWARD_US,
            TRACTION_NEUTRAL_US,
            TRACTION_FORWARD_US,
        }
        if pulse_us not in allowed:
            raise ValueError(
                f"tracao recusada por seguranca: {pulse_us} us; "
                "somente re minima, neutro e frente minima sao permitidos"
            )
        set_channel_pulse(self.pca, TRACTION_CHANNEL, pulse_us)
        self.traction_us = pulse_us

    def _write_steering(self, pulse_us: int) -> None:
        set_channel_pulse(self.pca, STEERING_CHANNEL, pulse_us)
        self.steering_us = pulse_us

    def set_neutral(self, *, disarm: bool) -> None:
        """Solicita neutro na tracao primeiro e depois centraliza a direcao."""
        if disarm:
            self.armed = False
            self.arming = False
            self.requires_stop = True
        self.watchdog_deadline = None
        self.last_movement_command_time = None
        self.last_traction_direction = None
        errors: list[str] = []
        try:
            self._write_traction(TRACTION_NEUTRAL_US)
        except Exception as exc:  # falha de hardware/barramento
            errors.append(f"CH{TRACTION_CHANNEL}: {exc}")
        try:
            self._write_steering(self.pulso_direcao())
        except Exception as exc:  # falha de hardware/barramento
            errors.append(f"CH{STEERING_CHANNEL}: {exc}")
        if errors:
            message = "falha ao solicitar neutro; estado fisico desconhecido: " + "; ".join(errors)
            self.mark_fault(message)
            raise RuntimeError(message)

    def set_traction_neutral(self) -> None:
        """Neutraliza somente a tracao; preserva a posicao atual da direcao."""
        self.last_traction_direction = None
        try:
            self._write_traction(TRACTION_NEUTRAL_US)
        except Exception as exc:
            message = (
                f"falha ao solicitar neutro no CH{TRACTION_CHANNEL}; "
                f"estado fisico desconhecido: {exc}"
            )
            self.mark_fault(message)
            raise RuntimeError(message) from exc

    def stop_traction_pwm(self) -> None:
        """Solicita parada e depois FULL OFF no CH4, inclusive se o neutro falhar.

        Usado pelo percurso: neutro sozinho ainda gera pulsos de 1500 us.
        FULL OFF desabilita a saída PWM; não comprova frenagem física do ESC.
        """
        neutral_error = None
        try:
            self.set_neutral(disarm=True)
        except Exception as exc:
            neutral_error = exc
        try:
            self.pca.channels[TRACTION_CHANNEL].duty_cycle = 0
            self.traction_us = None
        except Exception as exc:
            message = f"falha ao desabilitar PWM CH{TRACTION_CHANNEL}; estado fisico desconhecido: {exc}"
            self.mark_fault(message)
            raise RuntimeError(message) from exc
        if neutral_error is not None:
            raise RuntimeError(f"PWM CH{TRACTION_CHANNEL} desabilitado, mas falhou o neutro: {neutral_error}")

    def begin_arming(self) -> None:
        if not self.perfil_fixo:
            from _perfil_movimento import carregar_perfil
            self.perfil_movimento=carregar_perfil()
        self.set_neutral(disarm=True)
        self.arming = True
        self.fault = None

    def complete_arming(self) -> None:
        if not self.arming:
            return
        self.arming = False
        self.armed = True
        self.requires_stop = True
        self.watchdog_deadline = None
        self.last_movement_command_time = None

    def apply_command(
        self,
        meaning: str,
        current_time: float,
        *,
        invert_traction: bool,
        invert_steering: bool,
    ) -> str:
        if meaning == "PARADO":
            was_armed = self.armed
            self.set_neutral(disarm=False)
            if was_armed:
                self.requires_stop = False
                return "S: tracao neutra e direcao central; comandos liberados"
            return "S: neutro solicitado; sistema continua desarmado"

        if not self.armed:
            return f"{meaning} ignorado: sistema desarmado"
        if self.requires_stop:
            return f"{meaning} ignorado: envie S antes do primeiro movimento"

        try:
            traction_direction, steering_direction = COMMAND_COMPONENTS[meaning]
        except KeyError as exc:
            raise ValueError(f"comando sem implementacao: {meaning}") from exc

        traction_pulse_us: int | None = None
        steering_pulse_us: int | None = None

        if traction_direction is not None:
            if (
                self.last_traction_direction is not None
                and self.last_traction_direction != traction_direction
            ):
                self.set_traction_neutral()
                self.requires_stop = True
                return (
                    f"reversao direta bloqueada: somente CH{TRACTION_CHANNEL} "
                    "foi neutralizado; "
                    "envie S antes de trocar F/B"
                )
            forward = traction_direction == "FRENTE"
            if invert_traction:
                forward = not forward
            traction_pulse_us = (
                TRACTION_FORWARD_US if forward else TRACTION_BACKWARD_US
            )
            self._write_traction(traction_pulse_us)
            self.last_traction_direction = traction_direction

        if steering_direction is not None:
            left = steering_direction == "ESQUERDA"
            if invert_steering:
                left = not left
            steering_pulse_us = (
                self.pulso_direcao('ESQUERDA' if left else 'DIREITA')
            )
            self._write_steering(steering_pulse_us)

        if traction_pulse_us is not None or steering_pulse_us is not None:
            self.last_movement_command_time = current_time
            self.watchdog_deadline = current_time + self.watchdog_seconds

        if traction_pulse_us is not None and steering_pulse_us is not None:
            return (
                f"{meaning}: CH{TRACTION_CHANNEL} -> {traction_pulse_us} us e "
                f"CH{STEERING_CHANNEL} -> {steering_pulse_us} us; estado "
                f"mantido; watchdog={self.watchdog_seconds} s"
            )
        if traction_pulse_us is not None:
            return (
                f"{meaning}: somente CH{TRACTION_CHANNEL} -> "
                f"{traction_pulse_us} us; estado mantido; "
                f"watchdog={self.watchdog_seconds} s"
            )
        if steering_pulse_us is not None:
            return (
                f"{meaning}: somente CH{STEERING_CHANNEL} -> "
                f"{steering_pulse_us} us; estado mantido; "
                f"watchdog={self.watchdog_seconds} s"
            )
        raise ValueError(f"comando sem componentes: {meaning}")

    def apply_bt_command(
        self,
        meaning: str,
        current_time: float,
        *,
        invert_traction: bool,
        invert_steering: bool,
    ) -> str:
        """Semantica do app: F/B sao reta; diagonais sao curvas.

        apply_command permanece por eixo para consumidores como Percurso,
        cujo reenvio FRENTE nao pode apagar a correcao CH0 feita pelo BNO.
        Comando bloqueado/desarmado nao ganha atuacao de direcao aqui.
        """
        event = self.apply_command(
            meaning, current_time,
            invert_traction=invert_traction, invert_steering=invert_steering,
        )
        if meaning in ("FRENTE", "TRAS") and self.armed and not self.requires_stop:
            self._write_steering(self.pulso_direcao())
            return (
                f"{meaning} RETA: CH{TRACTION_CHANNEL} -> {self.traction_us} us e "
                f"CH{STEERING_CHANNEL} -> {STEERING_NEUTRAL_US} us (centro); "
                f"watchdog={self.watchdog_seconds} s"
            )
        return event

    def check_watchdogs(self, current_time: float) -> list[str]:
        events: list[str] = []
        if (
            self.watchdog_deadline is not None
            and current_time >= self.watchdog_deadline
        ):
            self.set_neutral(disarm=False)
            events.append(
                f"WATCHDOG: CH{TRACTION_CHANNEL}/CH{STEERING_CHANNEL} "
                "neutralizados; sistema permanece armado"
            )
        return events


class BluetoothController(VehicleController):
    """Transicao F/B exclusiva do app; Percurso mantem VehicleController.

    Nao dorme na GUI. O tick so e chamado apos esvaziar a UART, para S/x
    recebidos vencerem uma reversao pendente. Nao renova watchdog no tick.
    """

    def __init__(self, pca: object, watchdog_seconds: int = DEFAULT_WATCHDOG_SECONDS,
                 *, clock=None) -> None:
        self._clock = clock or monotonic
        self.pending_reversal: tuple[str, bool, bool] | None = None
        self.reversal_ready_at: float | None = None
        self._last_drive_pulse: int | None = None
        self._neutral_since: float | None = None
        super().__init__(pca, watchdog_seconds)

    def _cancel_reversal(self) -> None:
        self.pending_reversal = None
        self.reversal_ready_at = None

    def _write_traction(self, pulse_us: int) -> None:
        super()._write_traction(pulse_us)
        if pulse_us == TRACTION_NEUTRAL_US:
            if self._last_drive_pulse is not None and self._neutral_since is None:
                self._neutral_since = self._clock()
        else:
            self._last_drive_pulse = pulse_us
            self._neutral_since = None

    def set_neutral(self, *, disarm: bool) -> None:
        self._cancel_reversal()
        super().set_neutral(disarm=disarm)

    def mark_fault(self, message: str) -> None:
        self._cancel_reversal()
        super().mark_fault(message)

    def apply_bt_command(self, meaning: str, current_time: float, *,
                         invert_traction: bool, invert_steering: bool) -> str:
        if meaning == "PARADO" or not self.armed or self.requires_stop:
            return super().apply_bt_command(
                meaning, current_time, invert_traction=invert_traction,
                invert_steering=invert_steering)

        traction, steering = COMMAND_COMPONENTS[meaning]
        if traction is None:
            # L/R alteram a direcao tambem da manobra pendente, sem a perder.
            if self.pending_reversal is not None:
                old, old_invert, _ = self.pending_reversal
                old_traction = COMMAND_COMPONENTS[old][0]
                self.pending_reversal = (
                    f"{old_traction}_{steering}", old_invert, invert_steering)
            return super().apply_bt_command(
                meaning, current_time, invert_traction=invert_traction,
                invert_steering=invert_steering)

        forward = (traction == "FRENTE") != invert_traction
        target_pulse = TRACTION_FORWARD_US if forward else TRACTION_BACKWARD_US
        reversing = self._last_drive_pulse is not None and target_pulse != self._last_drive_pulse
        if reversing:
            if self.traction_us != TRACTION_NEUTRAL_US:
                self.set_traction_neutral()
            ready_at = self._neutral_since + BT_REVERSAL_NEUTRAL_SECONDS
            if current_time < ready_at:
                self.pending_reversal = (meaning, invert_traction, invert_steering)
                self.reversal_ready_at = ready_at
                if steering is None:
                    pulse = self.pulso_direcao()
                else:
                    left = (steering == "ESQUERDA") != invert_steering
                    pulse = self.pulso_direcao('ESQUERDA' if left else 'DIREITA')
                self._write_steering(pulse)
                self.last_movement_command_time = current_time
                self.watchdog_deadline = current_time + self.watchdog_seconds
                return (f"{meaning}: transicao em neutro por mais "
                        f"{max(0.0, ready_at - current_time):.2f} s; "
                        "novo sentido pendente (S/x cancelam)")

        self._cancel_reversal()
        return super().apply_bt_command(
            meaning, current_time, invert_traction=invert_traction,
            invert_steering=invert_steering)

    def advance_bt_transition(self, current_time: float) -> list[str]:
        events = self.check_watchdogs(current_time)
        if self.pending_reversal is None:
            return events
        if not self.armed or self.arming or self.requires_stop or self.fault:
            self._cancel_reversal()
            return events
        if current_time < self.reversal_ready_at:
            return events
        meaning, invert_traction, invert_steering = self.pending_reversal
        received_at, deadline = self.last_movement_command_time, self.watchdog_deadline
        self._cancel_reversal()
        event = super().apply_bt_command(
            meaning, current_time, invert_traction=invert_traction,
            invert_steering=invert_steering)
        # Aplicar comando pendente nao e receber um novo comando.
        self.last_movement_command_time, self.watchdog_deadline = received_at, deadline
        events.append("TRANSICAO CONCLUIDA: " + event)
        return events


def run_gui(port: str, baud: int, idle_ms: int, *, host=None):
    """Abre janela propria ou incorpora no host, devolvendo callback de cleanup.

    No modo incorporado o chamador deve executar o callback antes de destruir
    a janela ou iniciar operacoes demoradas. Nao cria outro mainloop.
    """
    import tkinter as tk
    from tkinter import messagebox, ttk

    root = tk.Tk() if host is None else tk.Frame(host)
    if host is None:
        configurar_janela_touch(root)
        root.withdraw()
    else:
        root.pack(fill="both", expand=True)
    lock_fd: int | None = None
    fd: int | None = None
    previous: list[object] | None = None
    i2c: object | None = None
    pca: object | None = None
    odometry_source: object | None = None
    odometry_counter: object | None = None
    try:
        conflicts = conflicting_control_processes()
        if conflicts:
            raise RuntimeError(
                "outro programa de controle/diagnostico esta em execucao:\n"
                + "\n".join(conflicts)
            )
        lock_fd = acquire_control_lock()
        import board
        from adafruit_pca9685 import PCA9685

        fd, previous = open_uart(port, baud)
        i2c = board.I2C()
        pca = PCA9685(i2c, address=PCA_ADDRESS)
        pca.frequency = PWM_FREQUENCY_HZ
        controller = BluetoothController(pca)
        controller.initialize_off()
        from odometria_teste import GpiodEdgeSource, PulseCounter

        odometry_counter = PulseCounter(
            ODOMETRY_PULSES_PER_REDUCTION_REV,
            ODOMETRY_SPEED_WINDOW,
            ODOMETRY_SPEED_TIMEOUT_S,
            controller.perfil_movimento.valores['mm_por_pulso'],
        )
        odometry_args = SimpleNamespace(
            gpio=ODOMETRY_GPIO,
            chip=None,
            offset=None,
            debounce_ms=0.0,
            buffer_eventos=ODOMETRY_EVENT_BUFFER_SIZE,
        )
        odometry_source = GpiodEdgeSource(odometry_args, odometry_counter)
    except Exception as exc:
        if pca is not None:
            try:
                pca.deinit()
            except Exception:
                pass
        if odometry_source is not None:
            try:
                odometry_source.close()
            except Exception:
                pass
        if i2c is not None and hasattr(i2c, "deinit"):
            try:
                i2c.deinit()
            except Exception:
                pass
        if fd is not None:
            if previous is not None:
                try:
                    termios.tcsetattr(fd, termios.TCSANOW, previous)
                except OSError:
                    pass
            os.close(fd)
        if lock_fd is not None:
            os.close(lock_fd)
        messagebox.showerror("Falha ao iniciar o controle", str(exc), parent=root)
        print(f"Erro ao iniciar o controle: {exc}", file=sys.stderr)
        root.destroy()
        return 1

    if host is None:
        root.deiconify()
        root.title("Controle BT — tracao e direcao")
    closed = False
    decoder = BTCommandDecoder(idle_ms)
    frame_count = 0
    rx_byte_count = 0
    tx_byte_count = 0
    arming_job: str | None = None
    arm_generation = 0
    arming_time_elapsed = False
    odometry_error_reported = False

    area = criar_area_operacional(root)
    outer = ttk.Frame(area, padding=8)
    outer.pack(fill="both", expand=True)
    outer.columnconfigure(0, weight=1)
    outer.rowconfigure(2, weight=1)
    outer.rowconfigure(3, weight=0, minsize=64)
    title_label = ttk.Label(
        outer,
        text="Controle Bluetooth",
        font=("Sans", 17, "bold"),
    )
    title_label.grid(row=0, column=0, sticky="w")
    if host is not None:
        title_label.grid_remove()
    status_var = tk.StringVar(
        value=f"UART aberta: {port} • {baud} baud • PCA9685 0x{PCA_ADDRESS:02X}"
    )
    tk.Label(outer, textvariable=status_var, height=2 if host is None else 1, wraplength=810,
             anchor="w", justify="left").grid(
        row=1, column=0, sticky="ew", pady=(0, 4)
    )
    style = ttk.Style(root)
    style.configure("BT.TNotebook.Tab", padding=(18, 9), font=("Sans", 12))
    style.configure("BT.TButton", padding=(12, 9), font=("Sans", -17, "bold"))
    # Faixa fixa compartilhada por todas as abas. Armar/desarmar não depende
    # da altura pedida pela telemetria nem da aba atualmente selecionada.
    footer = ttk.Frame(outer)
    footer.grid(row=3, column=0, sticky="ew", pady=(6, 4))
    footer.columnconfigure((0, 1), weight=1, uniform="bt_acoes")
    footer.rowconfigure(0, minsize=48)
    tabs = ttk.Notebook(outer, style="BT.TNotebook")
    tabs.grid(row=2, column=0, sticky="nsew")
    control_tab = ttk.Frame(tabs, padding=8)
    odometry_tab = ttk.Frame(tabs, padding=8)
    learn_frame = ttk.Frame(tabs, padding=8)
    monitor_frame = ttk.Frame(tabs, padding=8)
    for page, title in (
        (control_tab, "Controle"), (odometry_tab, "Odometria"),
        (learn_frame, "UART / comandos"), (monitor_frame, "Monitor"),
    ):
        tabs.add(page, text=title)
        page.columnconfigure(0, weight=1)
    monitor_frame.rowconfigure(1, weight=1)
    ttk.Label(monitor_frame, text="Eventos recentes — acompanhamento ao vivo").grid(
        row=0, column=0, sticky="w"
    )
    log = tk.Text(
        monitor_frame, wrap="word", state="disabled", padx=6, pady=6,
        height=4, width=20, font=("Sans", 11),
    )
    log.grid(row=1, column=0, sticky="nsew", pady=(4, 0))
    for sequence in ("<MouseWheel>", "<Button-4>", "<Button-5>"):
        log.bind(sequence, lambda _event: "break")
    log.tag_configure("rx", foreground="#146c2e")
    log.tag_configure("frame", foreground="#6842a6")
    log.tag_configure("tx", foreground="#145aa3")
    log.tag_configure("info", foreground="#666666")
    log.tag_configure("control", foreground="#005a8d")
    log.tag_configure("warning", foreground="#8a4d00")
    log.tag_configure("error", foreground="#b00020")

    summary_var = tk.StringVar(value="Frames: 0 • RX: 0 bytes • TX: 0 bytes")
    ttk.Label(monitor_frame, textvariable=summary_var).grid(
        row=2, column=0, sticky="w", pady=(4, 0)
    )

    ttk.Label(
        learn_frame,
        text="Comandos do aplicativo",
        font=("Sans", 12, "bold"),
    ).pack(anchor="w")
    ttk.Label(
        learn_frame,
        text=(
            "X = armar • x = desarmar • S = parar\n"
            "F = frente • B = tras • L = esquerda • R = direita\n"
            "G = F+L • H = F+R • I = B+L • J = B+R\n"
            "V/v = salvar pulsos e zerar (ODOMETRIAS.txt)"
        ),
        wraplength=760,
        justify="left",
    ).pack(anchor="w", pady=(4, 8))

    actuation_var = tk.StringVar()
    pulse_var = tk.StringVar()
    mapping_info_var = tk.StringVar()
    invert_traction_var = tk.BooleanVar(value=False)
    invert_steering_var = tk.BooleanVar(value=False)
    watchdog_var = tk.IntVar(value=DEFAULT_WATCHDOG_SECONDS)
    odometry_var = tk.StringVar(value="Odometria: iniciando...")
    arm_button: ttk.Button | None = None

    def add_log(message: str, tag: str = "info") -> None:
        log.configure(state="normal")
        log.insert("end", message + "\n", tag)
        line_count = int(log.index("end-1c").split(".", 1)[0])
        if line_count > MAX_LOG_LINES:
            log.delete("1.0", f"{line_count - MAX_LOG_LINES}.0")
        log.see("end")
        log.configure(state="disabled")

    def pulse_text(value: int | None) -> str:
        return "FULL OFF" if value is None else f"{value} us solicitado"

    def refresh_actuation() -> None:
        if controller.fault is not None:
            state = "FALHA — estado fisico deve ser verificado"
        elif controller.arming:
            state = (
                "ARMANDO — processando entrada UART pendente"
                if arming_time_elapsed
                else f"ARMANDO — neutro por {ARMING_SECONDS:.0f} s"
            )
        elif controller.armed:
            state = (
                "ARMADO — AGUARDANDO S"
                if controller.requires_stop
                else "ARMADO — TRANSICAO EM NEUTRO"
                if controller.pending_reversal is not None
                else "ARMADO"
            )
        else:
            state = "DESARMADO"
        actuation_var.set(
            f"{state} — watchdog {controller.watchdog_seconds} s"
        )
        pulse_var.set(
            f"CH{TRACTION_CHANNEL} tracao: {pulse_text(controller.traction_us)}  •  "
            f"CH{STEERING_CHANNEL} direcao: {pulse_text(controller.steering_us)}"
        )
        forward_us = (
            TRACTION_BACKWARD_US
            if invert_traction_var.get()
            else TRACTION_FORWARD_US
        )
        backward_us = (
            TRACTION_FORWARD_US
            if invert_traction_var.get()
            else TRACTION_BACKWARD_US
        )
        left_us = (
            controller.pulso_direcao('DIREITA')
            if invert_steering_var.get()
            else controller.pulso_direcao('ESQUERDA')
        )
        right_us = (
            controller.pulso_direcao('ESQUERDA')
            if invert_steering_var.get()
            else controller.pulso_direcao('DIREITA')
        )
        mapping_info_var.set(
            f"F→CH{TRACTION_CHANNEL}/{forward_us} us  "
            f"B→CH{TRACTION_CHANNEL}/{backward_us} us  "
            f"L→CH{STEERING_CHANNEL}/{left_us} us  "
            f"R→CH{STEERING_CHANNEL}/{right_us} us"
        )
        if arm_button is not None:
            arm_button.configure(
                state=(
                    "disabled"
                    if controller.armed or controller.arming or controller.fault
                    else "normal"
                )
            )

    def refresh_summary() -> None:
        summary_var.set(
            f"Frames: {frame_count} • RX: {rx_byte_count} bytes • "
            f"TX: {tx_byte_count} bytes"
        )

    def refresh_odometry() -> None:
        nonlocal odometry_error_reported
        snapshot = odometry_counter.snapshot()
        wheel_revolutions = snapshot.pulses / ODOMETRY_PULSES_PER_WHEEL_REV
        distance_m = (snapshot.distance_mm or 0.0) / 1_000.0
        odometry_var.set(
            f"{snapshot.pulses} pulsos   •   {distance_m:.3f} m\n"
            f"Reducao: {snapshot.reduction_revolutions:.3f} voltas\n"
            f"Roda: {wheel_revolutions:.3f} voltas   •   "
            f"perdidos: {snapshot.lost_events}"
        )
        source_error = getattr(odometry_source, "error", None)
        if source_error and not odometry_error_reported:
            odometry_error_reported = True
            fail_safe(f"falha na odometria: {source_error}")

    def save_and_reset_odometry(origin: str) -> bool:
        snapshot = odometry_counter.snapshot()
        try:
            timestamp_text = append_odometry_record(snapshot.pulses)
        except (OSError, ValueError) as exc:
            add_log(
                f"[{now_text()}] ERRO: odometria nao foi zerada porque "
                f"nao foi possivel salvar {snapshot.pulses} pulsos em "
                f"{ODOMETRY_LOG_PATH}: {exc}",
                "error",
            )
            return False
        odometry_counter.reset()
        refresh_odometry()
        add_log(
            f"[{now_text()}] ODOMETRIA SALVA: {timestamp_text} | "
            f"pulsos={snapshot.pulses}; zerada por {origin}. Atuacao e "
            "watchdog nao foram alterados.",
            "control",
        )
        return True

    def cancel_arming_timer() -> None:
        nonlocal arming_job, arm_generation, arming_time_elapsed
        arm_generation += 1
        arming_time_elapsed = False
        if arming_job is not None:
            try:
                root.after_cancel(arming_job)
            except tk.TclError:
                pass
            arming_job = None

    def fail_safe(message: str) -> None:
        """Tenta neutro, desarma e nunca afirma parada se o I2C falhar."""
        cancel_arming_timer()
        final_message = message
        try:
            controller.set_neutral(disarm=True)
        except RuntimeError as exc:
            final_message = f"{message}; {exc}"
        controller.mark_fault(final_message)
        add_log(f"[{now_text()}] FALHA SEGURA: {final_message}", "error")
        refresh_actuation()

    def emergency_stop(reason: str = "botao de emergencia") -> None:
        cancel_arming_timer()
        try:
            controller.set_neutral(disarm=True)
        except RuntimeError as exc:
            controller.mark_fault(str(exc))
            add_log(f"[{now_text()}] EMERGENCIA COM FALHA: {exc}", "error")
        else:
            add_log(
                f"[{now_text()}] PARADA/DESARME: {reason}; "
                f"neutro solicitado primeiro no CH{TRACTION_CHANNEL} e depois "
                f"no CH{STEERING_CHANNEL}",
                "warning",
            )
        refresh_actuation()

    def mark_arming_delay_elapsed(generation: int) -> None:
        nonlocal arming_job, arming_time_elapsed
        arming_job = None
        if closed or generation != arm_generation or not controller.arming:
            return
        arming_time_elapsed = True
        add_log(
            f"[{now_text()}] Os {ARMING_SECONDS:.0f} s de neutro terminaram; "
            "processando toda entrada UART pendente antes de concluir o armamento.",
            "warning",
        )
        refresh_actuation()

    def request_arm(origin: str = "botao ARMAR ATUACAO") -> None:
        nonlocal arming_job, arm_generation, arming_time_elapsed
        if controller.fault is not None:
            add_log(
                f"[{now_text()}] ARMAR ignorado ({origin}): existe uma falha; "
                "reinicie o programa e verifique o estado fisico.",
                "error",
            )
            return
        if controller.armed:
            add_log(
                f"[{now_text()}] ARMAR ignorado ({origin}): sistema ja armado.",
                "info",
            )
            return
        if controller.arming:
            add_log(
                f"[{now_text()}] ARMAR ignorado ({origin}): armamento ja em andamento.",
                "info",
            )
            return
        try:
            controller.begin_arming()
            odometry_counter.set_mm_per_pulse(controller.perfil_movimento.valores['mm_por_pulso'])
        except RuntimeError as exc:
            fail_safe(f"falha ao iniciar armamento: {exc}")
            return
        arming_time_elapsed = False
        arm_generation += 1
        generation = arm_generation
        arming_job = root.after(
            round(ARMING_SECONDS * 1_000),
            lambda: mark_arming_delay_elapsed(generation),
        )
        add_log(
            f"[{now_text()}] Armamento solicitado por {origin}: "
            f"CH{TRACTION_CHANNEL}/CH{STEERING_CHANNEL} em neutro por "
            f"{ARMING_SECONDS:.0f} s.",
            "warning",
        )
        refresh_actuation()

    def inversion_changed() -> None:
        if controller.armed or controller.arming:
            emergency_stop("inversao alterada")
        refresh_actuation()

    def watchdog_changed(_event: object | None = None) -> None:
        try:
            seconds = int(watchdog_var.get())
            controller.set_watchdog_seconds(seconds)
        except (TypeError, ValueError) as exc:
            watchdog_var.set(controller.watchdog_seconds)
            add_log(f"[{now_text()}] Watchdog invalido: {exc}", "error")
            return
        add_log(
            f"[{now_text()}] Watchdog ajustado para {seconds} s; "
            "o prazo foi recalculado a partir do ultimo comando recebido.",
            "info",
        )
        refresh_actuation()

    control_frame = ttk.LabelFrame(
        control_tab, text="Atuacao protegida", padding=8
    )
    control_frame.grid(row=0, column=0, sticky="nsew")
    tk.Label(
        control_frame,
        textvariable=actuation_var,
        font=("Sans", 16, "bold"),
        foreground="#8a1c00",
        wraplength=760,
        height=2,
    ).pack(anchor="w")
    tk.Label(
        control_frame,
        textvariable=pulse_var,
        wraplength=760,
        justify="left",
        height=2,
    ).pack(anchor="w", pady=(3, 0))
    tk.Label(
        control_frame,
        textvariable=mapping_info_var,
        wraplength=760,
        justify="left",
        height=2,
    ).pack(anchor="w", pady=(3, 6))
    watchdog_row = ttk.Frame(control_frame)
    watchdog_row.pack(fill="x", pady=(2, 6))
    ttk.Label(watchdog_row, text="Watchdog:").pack(
        side="left"
    )
    watchdog_combo = ttk.Combobox(
        watchdog_row,
        textvariable=watchdog_var,
        values=WATCHDOG_OPTIONS_SECONDS,
        state="readonly",
        width=4,
        font=("Sans", 14),
    )
    watchdog_combo.pack(side="left", padx=(8, 4))
    ttk.Label(watchdog_row, text="segundos").pack(side="left")
    watchdog_combo.bind("<<ComboboxSelected>>", watchdog_changed)
    arm_button = ttk.Button(
        footer, text="ARMAR ATUACAO (X)", command=request_arm,
        style="BT.TButton",
    )
    arm_button.grid(row=0, column=0, sticky="nsew", padx=(0, 4))
    ttk.Button(
        footer,
        text="PARAR E DESARMAR (x)",
        command=lambda: emergency_stop("botao de emergencia"),
        style="BT.TButton",
    ).grid(row=0, column=1, sticky="nsew", padx=(4, 0))
    inversion_row = ttk.Frame(control_frame)
    inversion_row.pack(fill="x", pady=(6, 0))
    ttk.Checkbutton(
        inversion_row,
        text="Inverter F/B",
        variable=invert_traction_var,
        command=inversion_changed,
    ).pack(side="left", padx=(0, 18))
    ttk.Checkbutton(
        inversion_row,
        text="Inverter L/R (alterar desarma)",
        variable=invert_steering_var,
        command=inversion_changed,
    ).pack(side="left")

    odometry_frame = ttk.LabelFrame(
        odometry_tab, text="Odometria integrada — KY-003", padding=10
    )
    odometry_frame.grid(row=0, column=0, sticky="nsew")
    # Reservar a ação antes do conteúdo flexível na ordem do pack.
    ttk.Button(
        odometry_frame,
        text="SALVAR E ZERAR ODOMETRIA (V/v)",
        command=lambda: save_and_reset_odometry("botao da interface"),
        style="BT.TButton",
    ).pack(side="bottom", fill="x", pady=(12, 0))
    tk.Label(
        odometry_frame,
        textvariable=odometry_var,
        wraplength=760,
        justify="left",
        font=("Sans", 20, "bold"),
        height=3,
    ).pack(anchor="w")
    ttk.Label(
        odometry_frame,
        text=(
            f"GPIO{ODOMETRY_GPIO} • {ODOMETRY_PULSES_PER_REDUCTION_REV} "
            "pulsos/volta da reducao • 11,5 pulsos/volta da roda • "
            f"{controller.perfil_movimento.valores['mm_por_pulso']:.7f} mm/pulso"
        ),
        wraplength=760,
        foreground="#555555",
    ).pack(anchor="w", pady=(3, 6))
    echo_var = tk.BooleanVar(value=False)
    ttk.Checkbutton(
        learn_frame,
        text="Eco: devolver exatamente os bytes recebidos",
        variable=echo_var,
    ).pack(anchor="w")
    ttk.Label(learn_frame, text="Enviar texto ao aplicativo:").pack(anchor="w")
    send_entry = ttk.Entry(learn_frame, font=("Sans", 16))
    send_entry.pack(fill="x", pady=(4, 4))
    tx_ending = tk.StringVar(value="CRLF")
    ending_frame=ttk.Frame(learn_frame)
    ending_frame.pack(fill="x")
    ttk.Label(ending_frame,text="Final: Nenhum / LF (0A) / CRLF (0D 0A)").pack(side="left")
    ttk.Combobox(ending_frame, textvariable=tx_ending, values=tuple(UART_TERMINATORS),
                 state="readonly", width=10, font=("Sans",-18)).pack(side="left",padx=8)

    def send_text(_event: object | None = None) -> str | None:
        nonlocal tx_byte_count
        value = send_entry.get()
        if not value and tx_ending.get() == "Nenhum":
            return "break" if _event is not None else None
        data = encode_uart_text(value, tx_ending.get())
        try:
            write_all(fd, data)
            tx_byte_count += len(data)
            add_log(
                f"[{now_text()}] TX texto={printable_text(data)} "
                f"hex={data.hex(' ').upper()}",
                "tx",
            )
            refresh_summary()
            send_entry.delete(0, "end")
        except (OSError, TimeoutError) as exc:
            add_log(f"[{now_text()}] ERRO no envio: {exc}", "error")
            fail_safe(f"falha na UART durante envio: {exc}")
        return "break" if _event is not None else None

    ttk.Button(
        learn_frame, text="Enviar ao smartphone", command=send_text,
        style="BT.TButton",
    ).pack(
        side="bottom", fill="x", pady=(6, 0), before=learn_frame.winfo_children()[0]
    )
    send_entry.bind("<Return>", send_text)

    def register_frame(frame: bytes, origin: str) -> None:
        nonlocal frame_count
        frame_count += 1
        meaning = COMMAND_MEANINGS.get(frame)
        add_log(
            f"[{now_text()}] FRAME #{frame_count} ({origin}) "
            f"texto={printable_text(frame)} hex={frame.hex(' ').upper()} "
            f"interpretacao={meaning or 'NAO MAPEADO'}",
            "frame",
        )
        if meaning is None:
            if controller.armed or controller.arming:
                emergency_stop("frame desconhecido recebido")
            add_log(
                f"[{now_text()}] Frame desconhecido ignorado; "
                "se havia atuacao, o sistema foi desarmado.",
                "warning",
            )
            refresh_summary()
            return
        if meaning == "ARMAR":
            request_arm("comando X recebido pela UART")
            refresh_summary()
            return
        if meaning == "DESARMAR":
            emergency_stop("comando x recebido pela UART")
            refresh_summary()
            return
        if meaning == "SALVAR_E_ZERAR_ODOMETRIA":
            save_and_reset_odometry(
                f"comando {printable_text(frame)} recebido pela UART"
            )
            refresh_summary()
            return
        try:
            event = controller.apply_bt_command(
                meaning,
                monotonic(),
                invert_traction=invert_traction_var.get(),
                invert_steering=invert_steering_var.get(),
            )
        except Exception as exc:
            fail_safe(f"falha ao executar {meaning}: {exc}")
        else:
            add_log(f"[{now_text()}] CONTROLE: {event}", "control")
            refresh_actuation()
        refresh_summary()

    def complete_arming_if_input_processed(*, uart_drained: bool) -> None:
        nonlocal arming_time_elapsed
        if (
            not arming_time_elapsed
            or not controller.arming
            or not uart_drained
            or decoder.pending
        ):
            return
        controller.complete_arming()
        arming_time_elapsed = False
        add_log(
            f"[{now_text()}] ARMADO. Envie S antes de L/R/F/B/G/H/I/J. "
            "O estado fica mantido ate outro comando ou ate o watchdog; "
            "x desarma a qualquer momento.",
            "warning",
        )
        refresh_actuation()

    def poll_uart() -> None:
        nonlocal rx_byte_count, tx_byte_count
        if closed:
            return
        current_time = monotonic()
        # O prazo vencido deve ser tratado antes de qualquer byte novo. Assim,
        # um comando que chegou tarde nao renova retroativamente o watchdog.
        try:
            for event in controller.check_watchdogs(current_time):
                add_log(f"[{now_text()}] {event}", "warning")
                refresh_actuation()
        except Exception as exc:
            fail_safe(f"falha durante watchdog: {exc}")
            return
        uart_drained = False
        try:
            for _ in range(MAX_READS_PER_POLL):
                # Uma letra por leitura limita a oito atuacoes por ciclo.
                # Um bloco de512 letras nao pode monopolizar Tk/I2C antes
                # de voltar ao watchdog; o modo somenteUART continua em512.
                data = os.read(fd, 1)
                if not data:
                    uart_drained = True
                    break
                rx_byte_count += len(data)
                add_log(
                    f"[{now_text()}] RX bruto texto={printable_text(data)} "
                    f"hex={data.hex(' ').upper()}",
                    "rx",
                )
                if echo_var.get():
                    write_all(fd, data)
                    tx_byte_count += len(data)
                    add_log(
                        f"[{now_text()}] TX eco texto={printable_text(data)} "
                        f"hex={data.hex(' ').upper()}",
                        "tx",
                    )
                for frame in decoder.feed(data, current_time):
                    register_frame(frame, "letra imediata do app")
        except BlockingIOError:
            uart_drained = True
        except (OSError, TimeoutError) as exc:
            add_log(f"[{now_text()}] ERRO na UART: {exc}", "error")
            status_var.set(f"Erro em {port}")
            fail_safe(f"falha de leitura/eco na UART: {exc}")
            return
        idle_frame = decoder.flush_idle(monotonic())
        if idle_frame is not None:
            register_frame(idle_frame, f"pausa >= {idle_ms} ms")
        complete_arming_if_input_processed(uart_drained=uart_drained)
        if uart_drained:
            try:
                events = controller.advance_bt_transition(monotonic())
                for event in events:
                    add_log(f"[{now_text()}] {event}", "control")
                if events:
                    refresh_actuation()
            except Exception as exc:
                fail_safe(f"falha na transicao de sentido: {exc}")
                return
        refresh_odometry()
        refresh_summary()
        if not closed:
            root.after(POLL_MS, poll_uart)

    def clear_log() -> None:
        log.configure(state="normal")
        log.delete("1.0", "end")
        log.configure(state="disabled")

    ttk.Button(
        monitor_frame, text="Limpar eventos", command=clear_log,
        style="BT.TButton",
    ).grid(
        row=3, column=0, sticky="ew", pady=(4, 0)
    )

    def close() -> None:
        nonlocal closed, arm_generation
        if closed:
            return
        closed = True
        arm_generation += 1
        if arming_job is not None:
            try:
                root.after_cancel(arming_job)
            except tk.TclError:
                pass
        neutral_ok = False
        try:
            controller.set_neutral(disarm=True)
            neutral_ok = True
        except RuntimeError as exc:
            print(
                f"Aviso: estado fisico desconhecido ao encerrar: {exc}",
                file=sys.stderr,
            )
        if neutral_ok:
            sleep(0.15)
        try:
            controller.initialize_off()
        except Exception as exc:
            print(
                f"Aviso: nao foi possivel aplicar FULL OFF: {exc}",
                file=sys.stderr,
            )
        try:
            odometry_source.close()
        except Exception as exc:
            print(f"Aviso ao liberar GPIO da odometria: {exc}", file=sys.stderr)
        try:
            pca.deinit()
        except Exception as exc:
            print(f"Aviso ao liberar PCA9685: {exc}", file=sys.stderr)
        if hasattr(i2c, "deinit"):
            try:
                i2c.deinit()
            except Exception as exc:
                print(f"Aviso ao liberar I2C: {exc}", file=sys.stderr)
        try:
            termios.tcsetattr(fd, termios.TCSANOW, previous)
        except OSError as exc:
            print(f"Aviso: nao foi possivel restaurar a UART: {exc}", file=sys.stderr)
        try:
            os.close(fd)
        except OSError as exc:
            print(f"Aviso ao fechar UART: {exc}", file=sys.stderr)
        try:
            os.close(lock_fd)
        except OSError as exc:
            print(f"Aviso ao liberar bloqueio: {exc}", file=sys.stderr)
        root.destroy()

    if host is None:
        root.protocol("WM_DELETE_WINDOW", close)
        root.bind("<Escape>", lambda _event: close())
    add_log(
        f"[{now_text()}] Monitor aberto DESARMADO; CH{TRACTION_CHANNEL} e "
        f"CH{STEERING_CHANNEL} em FULL OFF. "
        "Arme somente com as rodas suspensas.",
        "warning",
    )
    add_log(
        f"[{now_text()}] Tracao limitada: frente minima historica, re +1 degrau experimental: "
        f"B={TRACTION_BACKWARD_US} us e "
        f"F={TRACTION_FORWARD_US} us. Nao e uma medicao de potencia, torque "
        "ou velocidade. Na resolucao de 12 bits a 50 Hz, correspondem as "
        "contagens PCA9685 286/327.",
        "info",
    )
    add_log(
        f"[{now_text()}] Watchdog padrao: {DEFAULT_WATCHDOG_SECONDS} s. "
        "Selecione entre 1 e 5 s no dropdown.",
        "info",
    )
    add_log(
        f"[{now_text()}] Odometria ativa em GPIO{ODOMETRY_GPIO}; V ou v salva "
        f"timestamp+pulsos em {ODOMETRY_LOG_PATH.name} e depois zera, sem "
        "alterar a atuacao.",
        "info",
    )
    refresh_actuation()
    refresh_odometry()
    root.after(POLL_MS, poll_uart)
    if host is not None:
        return close
    root.mainloop()
    return 0


def terminal_monitor(port: str, baud: int, idle_ms: int) -> int:
    try:
        fd, previous = open_uart(port, baud)
    except (OSError, RuntimeError) as exc:
        print(f"Erro ao abrir {port}: {exc}", file=sys.stderr)
        return 1
    decoder = FrameDecoder(idle_ms)
    frame_count = 0
    try:
        print(
            f"Monitorando {port} em {baud} baud; este modo nao transmite "
            "e nao acessa o PCA9685."
        )
        while True:
            readable, _, _ = select.select([fd], [], [], 0.02)
            current_time = monotonic()
            if readable:
                data = os.read(fd, READ_SIZE)
                if data:
                    print(
                        f"[{now_text()}] RX bruto texto={printable_text(data)} "
                        f"hex={data.hex(' ').upper()}",
                        flush=True,
                    )
                    for frame in decoder.feed(data, current_time):
                        frame_count += 1
                        print(
                            f"[{now_text()}] FRAME #{frame_count} "
                            f"texto={printable_text(frame)} "
                            f"hex={frame.hex(' ').upper()}",
                            flush=True,
                        )
            idle_frame = decoder.flush_idle(monotonic())
            if idle_frame is not None:
                frame_count += 1
                print(
                    f"[{now_text()}] FRAME #{frame_count} "
                    f"texto={printable_text(idle_frame)} "
                    f"hex={idle_frame.hex(' ').upper()}",
                    flush=True,
                )
    except KeyboardInterrupt:
        return 0
    finally:
        termios.tcsetattr(fd, termios.TCSANOW, previous)
        os.close(fd)


def main() -> int:
    args = parse_args()
    result = show_instruction_window(
        args.porta, args.baud, args.intervalo_frame_ms, uart_only=args.somente_uart
    )
    if result is False:
        print("Teste cancelado; a UART nao foi aberta.")
        return 0
    if result is None:
        print(
            "\n"
            + instruction_text(args.porta, args.baud, args.intervalo_frame_ms)
        )
        answer = input(
            "\nDigite MONITORAR para abrir somente a recepcao: "
        ).strip().upper()
        if answer != "MONITORAR":
            print("Teste cancelado; a UART nao foi aberta.")
            return 0
        return terminal_monitor(
            args.porta, args.baud, args.intervalo_frame_ms
        )
    if result == "uart" or args.somente_uart:
        from _uart_diagnostico import run_uart_gui
        return run_uart_gui(sys.modules[__name__], args.porta, args.baud)
    return run_gui(args.porta, args.baud, args.intervalo_frame_ms)


if __name__ == "__main__":
    raise SystemExit(main())
