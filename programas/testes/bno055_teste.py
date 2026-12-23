#!/usr/bin/env python3
"""Teste seguro de orientacao do BNO055 no SignUrbNav.

Status epistemico (08/10/2026):
    PROPOSTA DE IMPLEMENTACAO: este programa foi criado para ensaiar somente
    um BNO055 9DOF no barramento I2C ja habilitado da Raspberry Pi 5. Nenhum
    endereco, montagem mecanica, modelo de breakout, alimentacao, orientacao
    fisica dos eixos ou resultado de leitura foi confirmado no hardware.

    IMPLEMENTACAO: o codigo confirma o CHIP_ID oficial 0xA0, inicializa o
    sensor no modo NDOF (fusao de acelerometro, giroscopio e magnetometro),
    le Euler Heading/Roll/Pitch e o registro de calibracao. O giro relativo e
    acumulado por incrementos com passagem segura por 0/360 graus.

    LIMITACAO: o BNO055 mede a orientacao do proprio modulo. O sinal positivo
    sera chamado de "horario" somente na convencao em que o heading aumenta
    durante o giro fisico horario do carrinho. A orientacao de montagem deve
    ser verificada no ensaio; use --inverter-sentido se necessario.

Seguranca:
    - O programa NAO aciona motor, ESC, servo, PCA9685, UART ou Hailo.
      Buzzer usa PWM sonoro somenteGPIO20, ativo por padrao e desligavel na GUI.
    - I2C da Raspberry Pi e logica de 3,3 V. Confirme no breakout BNO055 os
      pinos VIN/VDD, GND, SDA e SCL e confirme que os pull-ups de I2C nao
      elevam SDA/SCL acima de 3,3 V antes de conectalos a Raspberry.
    - Fixe o modulo rigidamente ao chassi; nao use referencia angular de uma
      placa solta sobre a mesa para concluir algo sobre o robo.

Uso grafico:
    python bno055_teste.py
    python3 bno055_teste.py
    py bno055_teste.py

Validacao sem hardware:
    python bno055_teste.py --self-test
    python bno055_teste.py --simular
"""

from __future__ import annotations

if __name__ == "__main__":
    import sys as _sys_sim
    if any(a in ("-simulacao", "--simulacao", "--simular") for a in _sys_sim.argv[1:]):
        from _simulacao_local import preparar_execucao
        preparar_execucao(__file__)


import argparse
from _display_ui import configurar_janela_touch, criar_area_rolavel, criar_area_operacional
import math
import os
import sys
import threading
import time
from dataclasses import dataclass
from time import sleep, strftime
from typing import Final

try:
    import fcntl
except ImportError:  # Permite rodar --self-test no Windows, sem habilitar I2C nele.
    fcntl = None  # type: ignore[assignment]


# Registros e valores do BNO055, pagina 0. Fonte: datasheet Bosch BNO055.
CHIP_ID_REGISTER: Final = 0x00
CHIP_ID_VALUE: Final = 0xA0
PAGE_ID_REGISTER: Final = 0x07
EULER_H_LSB_REGISTER: Final = 0x1A
UNIT_SEL_REGISTER: Final = 0x3B
OPR_MODE_REGISTER: Final = 0x3D
PWR_MODE_REGISTER: Final = 0x3E
CALIB_STAT_REGISTER: Final = 0x35
SYS_STAT_REGISTER: Final = 0x39
SYS_ERR_REGISTER: Final = 0x3A

CONFIG_MODE: Final = 0x00
NDOF_MODE: Final = 0x0C
IMUPLUS_MODE: Final = 0x08
NORMAL_POWER_MODE: Final = 0x00
EULER_LSB_PER_DEGREE: Final = 16.0

I2C_SLAVE: Final = 0x0703
DEFAULT_I2C_DEVICE: Final = "/dev/i2c-1"
OFFICIAL_BNO055_ADDRESSES: Final = (0x28, 0x29)
DEFAULT_TOLERANCE_DEGREES: Final = 3.0
DEFAULT_INTERVAL_MS: Final = 150
DEFAULT_PROBE_RETRIES: Final = 5


class BNO055Error(RuntimeError):
    """Falha de comunicacao ou de identificacao do BNO055."""


@dataclass(frozen=True)
class Orientation:
    """Orientacao Euler em graus, conforme o registro do BNO055."""

    heading: float
    pitch: float
    roll: float


@dataclass(frozen=True)
class Calibration:
    """Niveis de calibracao 0..3 fornecidos pelo BNO055."""

    system: int
    gyro: int
    accel: int
    mag: int

    @property
    def fully_calibrated(self) -> bool:
        return all(value == 3 for value in (self.system, self.gyro, self.accel, self.mag))

    def compact(self) -> str:
        state = "CALIBRADO" if self.fully_calibrated else "EM CALIBRACAO"
        return (
            f"SYS={self.system}/3 GYR={self.gyro}/3 "
            f"ACC={self.accel}/3 MAG={self.mag}/3 [{state}]"
        )


@dataclass(frozen=True)
class TurnSnapshot:
    """Estado angular relativo a uma referencia definida pelo usuario."""

    reference_heading: float
    current_heading: float
    relative_degrees: float
    last_increment_degrees: float


def parse_i2c_address(text: str) -> int:
    try:
        value = int(text, 0)
    except ValueError as exc:
        raise argparse.ArgumentTypeError("endereco I2C invalido; use por exemplo 0x28") from exc
    if not 0x03 <= value <= 0x77:
        raise argparse.ArgumentTypeError("endereco I2C deve estar entre 0x03 e 0x77")
    return value


def positive_float(text: str) -> float:
    try:
        value = float(text.replace(",", "."))
    except ValueError as exc:
        raise argparse.ArgumentTypeError("informe um numero") from exc
    if not math.isfinite(value) or value <= 0:
        raise argparse.ArgumentTypeError("o valor deve ser positivo")
    return value


def positive_int(text: str) -> int:
    try:
        value = int(text, 10)
    except ValueError as exc:
        raise argparse.ArgumentTypeError("informe um numero inteiro") from exc
    if value <= 0:
        raise argparse.ArgumentTypeError("o valor deve ser positivo")
    return value


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Testa orientacao e giro relativo do BNO055 sem atuar no robo."
    )
    parser.add_argument(
        "--i2c",
        default=DEFAULT_I2C_DEVICE,
        help=f"dispositivo I2C Linux (padrao: {DEFAULT_I2C_DEVICE})",
    )
    parser.add_argument(
        "--endereco",
        type=parse_i2c_address,
        default=None,
        help="endereco I2C explicito; sem ele testa somente 0x28 e 0x29",
    )
    parser.add_argument(
        "--tolerancia-graus",
        type=positive_float,
        default=DEFAULT_TOLERANCE_DEGREES,
        help=(
            "tolerancia para reconhecer +/-90 graus "
            f"(padrao: {DEFAULT_TOLERANCE_DEGREES:g})"
        ),
    )
    parser.add_argument(
        "--intervalo-ms",
        type=positive_int,
        default=DEFAULT_INTERVAL_MS,
        help=f"periodo de leitura em ms (padrao: {DEFAULT_INTERVAL_MS})",
    )
    parser.add_argument(
        "--inverter-sentido",
        action="store_true",
        help=(
            "inverte o sinal do giro relativo; use somente se o ensaio fisico "
            "mostrar a convencao oposta"
        ),
    )
    parser.add_argument(
        "--simular",
        action="store_true",
        help="nao abre I2C; permite variar heading por botoes na interface",
    )
    parser.add_argument(
        "--self-test",
        action="store_true",
        help="testa matematica de giro e decodificacao sem janela ou I2C",
    )
    parser.add_argument("--buzzer-ativo-alto", action="store_true",
                        help="altera repouso do buzzer para baixo; padrao repouso alto (placa PNP)")
    parser.add_argument("--modo", choices=("imuplus", "ndof"), default="imuplus",
                        help="imuplus: relativo ACC+GYR (padrao); ndof: bussola/calibracao completa")
    return parser.parse_args()


def source_description(args: argparse.Namespace) -> str:
    if args.simular:
        return "SIMULACAO: nenhum I2C sera aberto"
    if args.endereco is not None:
        return f"{args.i2c}, endereco explicito 0x{args.endereco:02X}"
    addresses = ", ".join(f"0x{address:02X}" for address in OFFICIAL_BNO055_ADDRESSES)
    return f"{args.i2c}, deteccao restrita aos enderecos oficiais {addresses}"


def instruction_text(args: argparse.Namespace) -> str:
    return (
        "TESTE DE ORIENTACAO BNO055 — SOMENTE LEITURA I2C\n\n"
        "OBJETIVO\n"
        "• Ler Heading/Yaw, Pitch, Roll e calibracao do BNO055.\n"
        "• Definir uma referencia angular e medir giro relativo acumulado.\n"
        "• Detectar aproximadamente +90 ou -90 graus, com tolerancia configuravel.\n"
        "• Nao controla motor, direcao, ESC, PCA9685 ou UART. Buzzer opcional no GPIO20.\n\n"
        "SEGURANCA ELETRICA E MECANICA\n"
        "• I2C da Raspberry Pi usa logica de 3,3 V. Confirme VIN/VDD, GND, SDA e SCL\n"
        "  na serigrafia e no datasheet do breakout antes de energizar.\n"
        "• Confirme que pull-ups de SDA/SCL nunca chegam a 5 V no conector GPIO.\n"
        "• Desligue a alimentacao antes de modificar fios. Mantenha GND comum.\n"
        "• Fixe o modulo ao chassi antes de interpretar a orientacao do robo.\n"
        "• O teste consulta somente 0x28 e 0x29 e exige CHIP_ID 0xA0.\n\n"
        "MODO E CALIBRACAO\n"
        f"• Modo desta execucao: {args.modo.upper()}. IMUPLUS usa ACC+GYR sem bussola;\n"
        "  heading relativo pode derivar. NDOF (--modo ndof) usa tambem magnetometro.\n"
        "• IMUPLUS pronto: GYR/ACC=3; SYS/MAG informativos, nao bloqueiam o giro.\n"
        "• NDOF: SYS/GYR/ACC/MAG todos3 indicam calibracao completa.\n"
        "• GYR precisa ficar parado; ACC requer posicoes diferentes; MAG requer\n"
        "  movimentos suaves em varias orientacoes. Registre a calibracao observada.\n"
        "• O magnetometro pode ser afetado por motor, ESC, fios de potencia,\n"
        "  bateria e metal proximo. Calibre com o modulo ja fixado no chassi e\n"
        "  repita o giro de 90 graus antes de concluir que a medicao e valida.\n"
        "• Nao salve offsets de calibracao nesta primeira etapa.\n\n"
        "BUZZER OPCIONAL — CONECTAR COM TUDO DESLIGADO\n"
        "• Modulo RoboCore: VCC ->3V3/pino1; GND ->GND/pino39; SINAL ->BCM20/pino38.\n"
        "• Nao usar5V nesta ligacao direta. Conferir nomes impressos, nao a ordem da foto.\n"
        "• Buzzer inicia ativo automaticamente; desmarque Ativar buzzer para silenciar. Testar som emite um bipe.\n"
        "• 1bipe=troca de passo;2bipes=campo em3/pose estavel;3tons=GYR/ACC3 emIMU, todos3 emNDOF.\n"
        "• Aviso e emitido uma vez por campo/sessao sonora; nao comprova precisao.\n"
        "• PWM sonoro usa lgpio, nao hardware PWM. Falha sonora nao bloqueia leituraBNO.\n\n"
        "COMANDOS DA JANELA\n"
        "• R ou 'Definir referencia atual': zera somente o giro relativo.\n"
        "• Z ou 'Zerar eixos': usa Heading, Pitch e Roll atuais como zero e tambem zera o giro relativo.\n"
        "• A tela e o terminal mostram leituras continuas.\n"
        "• Em simulacao, use os botoes +/-5 graus para verificar a matematica.\n"
        "• Fechar encerra leitura e desliga/libera buzzer, se ativado.\n\n"
        "CONVENCAO DO SINAL\n"
        "• Heading crescente produz giro relativo positivo. O programa o rotula\n"
        "  como HORARIO por convencao. Confirme fisicamente a montagem.\n"
        "• Se o movimento horario fisico gerar valor negativo, reinicie com\n"
        "  --inverter-sentido. Isso nao altera o sensor, apenas o sinal exibido.\n"
        "• A passagem 358 -> 359 -> 0 -> 1 -> 2 soma aproximadamente +4 graus.\n\n"
        "CONFIGURACAO DESTA EXECUCAO\n"
        f"• Fonte: {source_description(args)}\n"
        f"• Tolerancia de 90 graus: +/- {args.tolerancia_graus:g} graus\n"
        f"• Intervalo de leitura: {args.intervalo_ms} ms\n"
        f"• Sinal invertido: {'SIM' if args.inverter_sentido else 'NAO'}\n"
    )


def show_instruction_window(args: argparse.Namespace) -> bool | None:
    """Mostra instrucoes antes de qualquer acesso a I2C."""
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
    root.title("BNO055 — instrucoes e seguranca")
    root.minsize(560, 320)
    # Aceite/cancelamento ficam fora da area rolavel, inclusive no primeiro Map.
    buttons = ttk.Frame(root, padding=(8,4,8,12))
    buttons.pack(side="bottom", fill="x")
    for col in range(2): buttons.grid_columnconfigure(col, weight=1)
    buttons.grid_rowconfigure(0,minsize=48)
    area = criar_area_rolavel(root)
    frame = ttk.Frame(area, padding=18)
    frame.pack(fill="both", expand=True)
    ttk.Label(frame, text="Teste BNO055: orientacao e giro relativo", font=("Sans", 16, "bold")).pack(
        anchor="w", pady=(0, 10)
    )
    text = tk.Text(frame, wrap="word", padx=10, pady=10)
    text.insert("1.0", instruction_text(args))
    text.configure(state="disabled")
    text.pack(fill="both", expand=True)
    def proceed() -> None:
        accepted["value"] = True
        root.destroy()

    tk.Button(buttons, text="Cancelar", font=("Sans",-20), command=root.destroy).grid(row=0,column=0,sticky="nsew",padx=4)
    label = "Entendi — abrir simulacao" if args.simular else "Entendi — iniciar leitura I2C"
    tk.Button(buttons, text=label, font=("Sans",-20), command=proceed).grid(row=0,column=1,sticky="nsew",padx=4)
    root.protocol("WM_DELETE_WINDOW", root.destroy)
    root.bind("<Escape>", lambda _event: root.destroy())
    root.mainloop()
    return accepted["value"]


def signed_16(low: int, high: int) -> int:
    value = low | (high << 8)
    return value - 0x10000 if value & 0x8000 else value


def calcular_giro_relativo(yaw_anterior: float, yaw_atual: float) -> float:
    """Retorna o menor incremento assinado, preservando a passagem 0/360."""
    return ((yaw_atual - yaw_anterior + 180.0) % 360.0) - 180.0


def detectar_giro_90(giro_relativo: float, tolerancia_graus: float) -> tuple[bool, int | None]:
    """Informa se o acumulado esta na faixa de +90 ou -90 graus."""
    if abs(giro_relativo - 90.0) <= tolerancia_graus:
        return True, 90
    if abs(giro_relativo + 90.0) <= tolerancia_graus:
        return True, -90
    return False, None


class RelativeTurnTracker:
    """Acumula incrementos angularmente pequenos desde uma referencia."""

    def __init__(self, invert_direction: bool = False) -> None:
        self.invert_direction = invert_direction
        self._reference_heading: float | None = None
        self._previous_heading: float | None = None
        self._relative_degrees = 0.0
        self._last_increment = 0.0

    def reset(self, heading: float) -> TurnSnapshot:
        normalized = heading % 360.0
        self._reference_heading = normalized
        self._previous_heading = normalized
        self._relative_degrees = 0.0
        self._last_increment = 0.0
        return self.snapshot(normalized)

    def update(self, heading: float) -> TurnSnapshot:
        normalized = heading % 360.0
        if self._previous_heading is None:
            return self.reset(normalized)
        increment = calcular_giro_relativo(self._previous_heading, normalized)
        if self.invert_direction:
            increment = -increment
        self._relative_degrees += increment
        self._last_increment = increment
        self._previous_heading = normalized
        return self.snapshot(normalized)

    def snapshot(self, current_heading: float | None = None) -> TurnSnapshot:
        if self._reference_heading is None or self._previous_heading is None:
            raise RuntimeError("referencia angular ainda nao foi definida")
        return TurnSnapshot(
            reference_heading=self._reference_heading,
            current_heading=self._previous_heading if current_heading is None else current_heading,
            relative_degrees=self._relative_degrees,
            last_increment_degrees=self._last_increment,
        )


class BNO055:
    """Acesso minimo ao BNO055 por /dev/i2c-* sem dependencias externas."""

    def __init__(self, device_path: str, address: int) -> None:
        self.device_path = device_path
        self.address = address
        if fcntl is None:
            raise BNO055Error(
                "acesso direto a /dev/i2c-* requer Linux; use --self-test neste sistema"
            )
        self._fd = -1
        try:
            self._fd = os.open(device_path, os.O_RDWR | os.O_CLOEXEC)
            # Cooperativo entre os leitoresBNO deste projeto; PCA nao usa flock.
            fcntl.flock(self._fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
            fcntl.ioctl(self._fd, I2C_SLAVE, address)
        except OSError as exc:
            self.close()
            raise BNO055Error(
                f"nao foi possivel abrir {device_path} em 0x{address:02X}; feche outros leitoresBNO: {exc}"
            ) from exc

    def close(self) -> None:
        fd, self._fd = self._fd, -1
        if fd >= 0:
            os.close(fd)

    def __enter__(self) -> "BNO055":
        return self

    def __exit__(self, _type: object, _value: object, _traceback: object) -> None:
        self.close()

    def read_registers(self, register: int, length: int) -> bytes:
        if not 0 <= register <= 0xFF or length <= 0:
            raise ValueError("registro ou tamanho invalido")
        try:
            written = os.write(self._fd, bytes((register,)))
            if written != 1:
                raise OSError(f"escrita parcial do ponteiro de registro: {written} byte(s)")
            data = os.read(self._fd, length)
        except OSError as exc:
            raise BNO055Error(f"falha I2C ao ler registro 0x{register:02X}: {exc}") from exc
        if len(data) != length:
            raise BNO055Error(
                f"leitura curta no registro 0x{register:02X}: {len(data)}/{length} byte(s)"
            )
        return data

    def write_register(self, register: int, value: int) -> None:
        if not 0 <= register <= 0xFF or not 0 <= value <= 0xFF:
            raise ValueError("registro ou valor invalido")
        try:
            written = os.write(self._fd, bytes((register, value)))
        except OSError as exc:
            raise BNO055Error(f"falha I2C ao escrever registro 0x{register:02X}: {exc}") from exc
        if written != 2:
            raise BNO055Error(
                f"escrita curta no registro 0x{register:02X}: {written}/2 byte(s)"
            )

    def chip_id(self) -> int:
        return self.read_registers(CHIP_ID_REGISTER, 1)[0]

    def initialize_ndof(self) -> None:
        """Seleciona pagina 0, unidades em graus e fusao NDOF."""
        self._initialize_mode(NDOF_MODE)

    def initialize_imuplus(self) -> None:
        """Fusao relativa ACC+GYR, sem magnetometro; heading pode derivar."""
        self._initialize_mode(IMUPLUS_MODE)

    def read_operation_mode(self) -> int:
        return self.read_registers(OPR_MODE_REGISTER, 1)[0] & 0x0F

    def read_system_health(self) -> tuple[int, int]:
        data = self.read_registers(SYS_STAT_REGISTER, 2)
        return data[0], data[1]

    def _initialize_mode(self, mode: int) -> None:
        if mode not in (NDOF_MODE, IMUPLUS_MODE):
            raise BNO055Error("Modo de fusao nao suportado")
        self.write_register(PAGE_ID_REGISTER, 0x00)
        self.write_register(OPR_MODE_REGISTER, CONFIG_MODE)
        sleep(0.025)
        self.write_register(PWR_MODE_REGISTER, NORMAL_POWER_MODE)
        sleep(0.010)
        self.write_register(UNIT_SEL_REGISTER, 0x00)  # Euler em graus, convencao padrao.
        sleep(0.010)
        self.write_register(OPR_MODE_REGISTER, mode)
        sleep(0.030)
        if self.read_operation_mode() != mode:
            raise BNO055Error("BNO nao confirmou o modo de fusao solicitado")

    def ler_orientacao(self) -> Orientation:
        data = self.read_registers(EULER_H_LSB_REGISTER, 6)
        heading = (data[0] | (data[1] << 8)) / EULER_LSB_PER_DEGREE
        roll = signed_16(data[2], data[3]) / EULER_LSB_PER_DEGREE
        pitch = signed_16(data[4], data[5]) / EULER_LSB_PER_DEGREE
        return Orientation(heading=heading % 360.0, pitch=pitch, roll=roll)

    def ler_calibracao(self) -> Calibration:
        value = self.read_registers(CALIB_STAT_REGISTER, 1)[0]
        return Calibration(
            system=(value >> 6) & 0x03,
            gyro=(value >> 4) & 0x03,
            accel=(value >> 2) & 0x03,
            mag=value & 0x03,
        )

    @classmethod
    def open_detected(cls, device_path: str, requested_address: int | None) -> "BNO055":
        addresses = (requested_address,) if requested_address is not None else OFFICIAL_BNO055_ADDRESSES
        failures: list[str] = []
        for address in addresses:
            sensor: BNO055 | None = None
            try:
                sensor = cls(device_path, address)
                for _attempt in range(DEFAULT_PROBE_RETRIES):
                    if sensor.chip_id() == CHIP_ID_VALUE:
                        detected = sensor
                        sensor = None
                        return detected
                    sleep(0.200)
                failures.append(f"0x{address:02X}: CHIP_ID diferente de 0x{CHIP_ID_VALUE:02X}")
            except BNO055Error as exc:
                failures.append(f"0x{address:02X}: {exc}")
            finally:
                if sensor is not None:
                    sensor.close()
        attempted = ", ".join(f"0x{address:02X}" for address in addresses)
        raise BNO055Error(
            "BNO055 nao confirmado. Endereco(s) consultado(s): "
            f"{attempted}. Detalhes: {'; '.join(failures)}"
        )


class SimulatedBNO055:
    """Fonte sem I2C para validar a interface e a matematica de giro."""

    address: Final[int] = 0x28

    def __init__(self) -> None:
        self.heading = 0.0
        self.pitch = 0.0
        self.roll = 0.0
        self._calibration = Calibration(system=3, gyro=3, accel=3, mag=3)

    def initialize_ndof(self) -> None:
        self.mode = NDOF_MODE

    def initialize_imuplus(self) -> None:
        self.mode = IMUPLUS_MODE
        self._calibration = Calibration(system=0, gyro=3, accel=3, mag=0)

    def read_operation_mode(self):
        return self.mode

    def read_system_health(self):
        return 5, 0

    def close(self) -> None:
        return None

    def turn(self, degrees: float) -> None:
        self.heading = (self.heading + degrees) % 360.0

    def ler_orientacao(self) -> Orientation:
        return Orientation(self.heading, self.pitch, self.roll)

    def ler_calibracao(self) -> Calibration:
        return self._calibration


def direction_label(relative_degrees: float) -> str:
    if relative_degrees > 0.0:
        return "HORARIO (+)"
    if relative_degrees < 0.0:
        return "ANTI-HORARIO (-)"
    return "SEM GIRO"


def run_gui(args: argparse.Namespace) -> int:
    import tkinter as tk
    from tkinter import messagebox, ttk

    root = tk.Tk()
    configurar_janela_touch(root)
    root.title("BNO055 — orientacao e giro relativo")
    root.geometry("853x480")
    root.minsize(560, 320)
    source: BNO055 | SimulatedBNO055 | None = None
    try:
        if args.simular:
            source = SimulatedBNO055()
        else:
            source = BNO055.open_detected(args.i2c, args.endereco)
        if args.modo == "imuplus": source.initialize_imuplus()
        else: source.initialize_ndof()
        orientation = source.ler_orientacao()
        calibration = source.ler_calibracao()
    except Exception as exc:
        if source is not None:
            source.close()
        root.withdraw()
        messagebox.showerror("Falha ao iniciar BNO055", str(exc), parent=root)
        root.destroy()
        return 1

    tracker = RelativeTurnTracker(args.inverter_sentido)
    tracker.reset(orientation.heading)
    state_lock = threading.Lock()
    current_orientation = orientation
    current_calibration = calibration
    zero_orientation = orientation
    from _percurso_rumo import ImuReadiness
    initial_stability = ImuReadiness()
    initial_reference_ready = args.modo != "imuplus"
    detected_target: int | None = None
    closing = False

    area = criar_area_operacional(root)
    frame = ttk.Frame(area, padding=8)
    frame.pack(fill="both", expand=True)
    frame.grid_columnconfigure(0, weight=1)
    frame.grid_rowconfigure(2, weight=1, minsize=0)
    frame.grid_rowconfigure(3, weight=0, minsize=60)
    ttk.Label(frame, text="BNO055: orientacao e giro relativo", font=("Sans", -23, "bold")).grid(row=0, column=0, sticky="w")
    source_label = ("SIMULACAO" if args.simular else f"I2C {args.i2c}, BNO055 em 0x{source.address:02X}") + f" | {args.modo.upper()}"
    ttk.Label(frame, text=source_label).grid(row=1, column=0, sticky="w", pady=(0, 4))
    pages = ttk.Notebook(frame)
    pages.grid(row=2, column=0, sticky="nsew")
    turn_page = ttk.Frame(pages, padding=8)
    axes_page = ttk.Frame(pages, padding=8)
    calibration_page = ttk.Frame(pages, padding=8)
    pages.add(turn_page, text="Giro relativo")
    pages.add(axes_page, text="Eixos")
    pages.add(calibration_page, text="Calibracao")

    values = ttk.LabelFrame(axes_page, text="Saida relativa IMUPLUS (graus)" if args.modo == "imuplus" else "Absoluta do BNO055 (graus)", padding=8)
    values.pack(side="left", fill="both", expand=True, padx=(0, 4))
    heading_var = tk.StringVar(value="Heading/Yaw: --")
    pitch_var = tk.StringVar(value="Pitch: --")
    roll_var = tk.StringVar(value="Roll: --")
    for variable in (heading_var, pitch_var, roll_var):
        ttk.Label(values, textvariable=variable, font=("Monospace", 14)).pack(anchor="w")

    zeroed = ttk.LabelFrame(axes_page, text="Ultima zeragem (graus)", padding=8)
    zeroed.pack(side="left", fill="both", expand=True, padx=(4, 0))
    zero_heading_var = tk.StringVar(value="Heading/Yaw zerado: --")
    zero_pitch_var = tk.StringVar(value="Pitch zerado: --")
    zero_roll_var = tk.StringVar(value="Roll zerado: --")
    for variable in (zero_heading_var, zero_pitch_var, zero_roll_var):
        ttk.Label(zeroed, textvariable=variable, font=("Monospace", 12)).pack(anchor="w", pady=8)

    relative = ttk.LabelFrame(turn_page, text="Giro relativo desde a referencia", padding=10)
    relative.pack(fill="both", expand=True)
    reference_var = tk.StringVar(value="Referencia: --")
    turn_var = tk.StringVar(value="Giro relativo: --")
    detection_var = tk.StringVar(value="Deteccao de 90 graus: aguardando")
    ttk.Label(relative, textvariable=reference_var, font=("Sans", 14)).pack(anchor="w", pady=5)
    ttk.Label(relative, textvariable=turn_var, font=("Sans", 22, "bold"), wraplength=760).pack(anchor="w", pady=8)
    ttk.Label(relative, textvariable=detection_var, font=("Sans", 14), wraplength=760).pack(anchor="w", pady=5)

    calibration_box = ttk.LabelFrame(calibration_page, text="Calibracao (0 a 3)", padding=12)
    calibration_box.pack(fill="both", expand=True)
    calibration_var = tk.StringVar(value="GYR=-- ACC=--" if args.modo == "imuplus" else "SYS=-- GYR=-- ACC=-- MAG=--")
    calibration_state_var = tk.StringVar(value="Estado: aguardando")
    ttk.Label(calibration_box, textvariable=calibration_var, font=("Sans", -24), wraplength=740).pack(anchor="w", pady=5)
    ttk.Label(calibration_box, textvariable=calibration_state_var, font=("Sans", -21, "bold"), wraplength=740).pack(anchor="w", pady=5)
    from _bno_calibracao_ui import CalibrationGuide
    from _buzzer_calibracao import CalibrationSound
    sound = CalibrationSound(simulated=args.simular, active_high=args.buzzer_ativo_alto)
    calibration_guide = CalibrationGuide(root, simulated=args.simular, sound=sound, mode=args.modo)
    calibration_guide.update(calibration)
    ttk.Label(calibration_box, text="Passo a passo com desenhos do carrinho. Tracao deve estar desligada.",
              font=("Sans", -17), wraplength=740).pack(anchor="w", pady=5)
    guide_buttons = tk.Frame(calibration_box)
    guide_buttons.pack(fill="x", pady=5)
    guide_options = (("GUIA COMPLETO", "all"), ("GYR", "gyro"), ("ACC", "accel"))
    if args.modo == "ndof": guide_options += (("MAG", "mag"),)
    for col, (label, kind) in enumerate(guide_options):
        guide_buttons.grid_columnconfigure(col, weight=1)
        tk.Button(guide_buttons, text=label, font=("Sans", -20, "bold"),
                  command=lambda k=kind: calibration_guide.open(k)).grid(row=0,column=col,sticky="ew",padx=3,ipady=8)
    audio_controls = tk.Frame(calibration_box)
    audio_controls.pack(fill="x", pady=2)
    audio_enabled = tk.BooleanVar(value=True)
    audio_status = tk.StringVar(value="GPIO20: som desligado")
    def toggle_sound():
        if audio_enabled.get():
            audio_enabled.set(sound.enable())
        else: sound.close()
        test_sound_button.config(state="normal" if sound.enabled else "disabled")
        audio_status.set("Falha: "+sound.error if sound.error else "GPIO20: som ativo" if sound.enabled else "GPIO20: som desligado")
    tk.Checkbutton(audio_controls,text="Ativar buzzer",variable=audio_enabled,command=toggle_sound,
                   font=("Sans",-19),pady=6).pack(side="left")
    test_sound_button = tk.Button(audio_controls,text="Testar som",command=lambda:sound.play("step"),
                                 font=("Sans",-19),pady=6,state="disabled")
    test_sound_button.pack(side="left",padx=8)
    tk.Label(audio_controls,textvariable=audio_status,font=("Sans",-16),wraplength=360,height=2,anchor="w").pack(side="left")

    controls = ttk.Frame(frame)
    controls.grid(row=3, column=0, sticky="ew", pady=(6, 4))
    controls.grid_rowconfigure(0, minsize=48)
    status_var = tk.StringVar(value="Leitura iniciada. Sem motores; buzzer ativo por padrao, desligavel na aba Calibracao.")
    tk.Label(frame, textvariable=status_var, wraplength=810, height=2, anchor="w",
             justify="left").grid(row=4, column=0, sticky="ew", pady=(4, 0))

    def define_reference(_event: object | None = None) -> None:
        nonlocal detected_target
        with state_lock:
            snap = tracker.reset(current_orientation.heading)
        detected_target = None
        status_var.set(f"Referencia redefinida em {snap.reference_heading:.2f} graus; giro relativo zerado.")
        print(f"{strftime('%H:%M:%S')} REFERENCIA heading={snap.reference_heading:.2f} relativo=+0.00")

    def zero_axes(_event: object | None = None) -> None:
        nonlocal zero_orientation, detected_target
        with state_lock:
            zero_orientation = current_orientation
            snap = tracker.reset(current_orientation.heading)
        detected_target = None
        status_var.set(
            "Eixos zerados em "
            f"Heading={zero_orientation.heading:.2f}, "
            f"Pitch={zero_orientation.pitch:+.2f}, "
            f"Roll={zero_orientation.roll:+.2f} graus."
        )
        print(
            f"{strftime('%H:%M:%S')} ZERO_EIXOS "
            f"heading={zero_orientation.heading:.2f} "
            f"pitch={zero_orientation.pitch:+.2f} "
            f"roll={zero_orientation.roll:+.2f} relativo={snap.relative_degrees:+.2f}"
        )

    tk.Button(controls, text="ZERAR CURVA 90 (Z)", font=("Sans", -20, "bold"),
              command=zero_axes).grid(row=0, column=0, sticky="nsew", padx=(0,6))
    controls.grid_columnconfigure(0, weight=2)
    # Fechar continua usando o mesmo encerramento de I2C/som, sem outro atalho.
    tk.Button(controls, text="FECHAR", font=("Sans", -20, "bold"),
              command=lambda: close()).grid(row=0,column=3,sticky="nsew",padx=(6,0))
    controls.grid_columnconfigure(3, weight=1)
    if args.simular:
        assert isinstance(source, SimulatedBNO055)
        controls.grid_columnconfigure(1,weight=1)
        controls.grid_columnconfigure(2,weight=1)
        ttk.Button(controls, text="-5 graus", command=lambda: source.turn(-5.0)).grid(row=0,column=1,sticky="nsew",padx=3)
        ttk.Button(controls, text="+5 graus", command=lambda: source.turn(5.0)).grid(row=0,column=2,sticky="nsew",padx=3)

    def update_screen() -> None:
        nonlocal current_orientation, current_calibration, detected_target, initial_reference_ready, zero_orientation
        if closing:
            return
        try:
            expected_mode = IMUPLUS_MODE if args.modo == "imuplus" else NDOF_MODE
            if source.read_operation_mode() != expected_mode:
                raise BNO055Error("Modo BNO mudou: feche outros programas do sensor")
            status, error = source.read_system_health()
            if status != 5 or error != 0:
                raise BNO055Error(f"Fusao BNO indisponivel: SYS_STAT={status} SYS_ERR={error}")
            orientation_now = source.ler_orientacao()
            calibration_now = source.ler_calibracao()
            if not initial_reference_ready:
                initial_stability.observe((orientation_now.heading,orientation_now.pitch,orientation_now.roll,
                                           calibration_now.system,calibration_now.gyro,calibration_now.accel,calibration_now.mag),
                                          time.monotonic())
                # Descartar referencia transitoria logo apos trocar modo de fusao.
                tracker.reset(orientation_now.heading)
                zero_orientation = orientation_now
                initial_reference_ready = initial_stability.ready
                status_var.set("IMUPLUS: referencia inicial definida; giro relativo zerado." if initial_reference_ready else
                               f"IMUPLUS: mantenha parado para referencia inicial {initial_stability.elapsed:.1f}/3s.")
            with state_lock:
                current_orientation = orientation_now
                current_calibration = calibration_now
                snap = tracker.update(orientation_now.heading)
            is_90, target = detectar_giro_90(snap.relative_degrees, args.tolerancia_graus)
            heading_var.set(f"Heading/Yaw: {orientation_now.heading:7.2f} graus")
            pitch_var.set(f"Pitch:       {orientation_now.pitch:+7.2f} graus")
            roll_var.set(f"Roll:        {orientation_now.roll:+7.2f} graus")
            zero_heading_var.set(
                "Heading/Yaw zerado: "
                f"{calcular_giro_relativo(zero_orientation.heading, orientation_now.heading):+7.2f} graus"
            )
            zero_pitch_var.set(
                "Pitch zerado:       "
                f"{calcular_giro_relativo(zero_orientation.pitch, orientation_now.pitch):+7.2f} graus"
            )
            zero_roll_var.set(
                "Roll zerado:        "
                f"{calcular_giro_relativo(zero_orientation.roll, orientation_now.roll):+7.2f} graus"
            )
            reference_var.set(f"Referencia: {snap.reference_heading:7.2f} graus")
            turn_var.set(
                f"Giro relativo: {snap.relative_degrees:+7.2f} graus  ({direction_label(snap.relative_degrees)})"
            )
            if is_90 and target is not None:
                detection_var.set(
                    f"DETECTADO: giro aproximado de {target:+d} graus "
                    f"(tolerancia +/-{args.tolerancia_graus:g})"
                )
                if detected_target != target:
                    print(
                        f"{strftime('%H:%M:%S')} DETECTADO GIRO {target:+d}: "
                        f"relativo={snap.relative_degrees:+.2f} graus"
                    )
                detected_target = target
            else:
                detection_var.set(
                    f"90 graus nao atingido (tolerancia +/-{args.tolerancia_graus:g} graus)"
                )
                detected_target = None
            calibration_var.set((f"GYR={calibration_now.gyro}/3  ACC={calibration_now.accel}/3"
                                 if args.modo == "imuplus" else calibration_now.compact()))
            sound.observe(calibration_now, mode=args.modo)
            if sound.error:
                audio_enabled.set(False)
                test_sound_button.config(state="disabled")
                audio_status.set("Som indisponivel: "+sound.error)
            calibration_guide.update(calibration_now, orientation_now)
            imu_ok = calibration_now.gyro == 3 and calibration_now.accel == 3
            calibration_state_var.set(("IMUPLUS PRONTO — GYR/ACC=3" if imu_ok else
                                       "IMUPLUS — aguarde GYR/ACC=3") if args.modo == "imuplus" else
                                      ("Estado: CALIBRACAO COMPLETA" if calibration_now.fully_calibrated else "Estado: ainda nao totalmente calibrado"))
            print(
                f"{strftime('%H:%M:%S')} yaw={orientation_now.heading:6.2f} "
                f"pitch={orientation_now.pitch:+6.2f} roll={orientation_now.roll:+6.2f} "
                f"relativo={snap.relative_degrees:+7.2f} {calibration_now.compact()}"
            )
        except Exception as exc:
            status_var.set(f"ERRO DE LEITURA: {exc}")
            messagebox.showerror("Falha na leitura BNO055", str(exc), parent=root)
            close()
            return
        root.after(args.intervalo_ms, update_screen)

    def close(_event: object | None = None) -> None:
        nonlocal closing
        if closing:
            return
        closing = True
        sound.close()
        try:
            source.close()
        except Exception as exc:
            print(f"Aviso ao liberar I2C: {exc}", file=sys.stderr)
        root.destroy()

    root.protocol("WM_DELETE_WINDOW", close)
    root.bind("<r>", define_reference)
    root.bind("<R>", define_reference)
    root.bind("<z>", zero_axes)
    root.bind("<Z>", zero_axes)
    root.bind("<Escape>", close)
    import signal
    old_handlers = {sig: signal.getsignal(sig) for sig in (signal.SIGTERM, signal.SIGINT)}
    for sig in old_handlers: signal.signal(sig, lambda signum, frame: root.after(0, close))
    print(f"{strftime('%H:%M:%S')} BNO055 iniciado: {source_label}; orientacao {args.modo}.")
    toggle_sound()  # Apos instrucoes aceitas e GUI pronta; falha sonora nao impede leitura.
    update_screen()
    try: root.mainloop()
    finally:
        sound.close()
        for sig, handler in old_handlers.items(): signal.signal(sig, handler)
    return 0


def run_self_test() -> int:
    assert math.isclose(calcular_giro_relativo(358.0, 359.0), 1.0)
    assert math.isclose(calcular_giro_relativo(359.0, 0.0), 1.0)
    assert math.isclose(calcular_giro_relativo(0.0, 1.0), 1.0)
    assert math.isclose(calcular_giro_relativo(1.0, 2.0), 1.0)
    assert math.isclose(calcular_giro_relativo(2.0, 358.0), -4.0)

    clockwise = RelativeTurnTracker()
    clockwise.reset(358.0)
    for heading in (359.0, 0.0, 1.0, 2.0):
        snapshot = clockwise.update(heading)
    assert math.isclose(snapshot.relative_degrees, 4.0)

    anti_clockwise = RelativeTurnTracker()
    anti_clockwise.reset(2.0)
    for heading in (1.0, 0.0, 359.0, 358.0):
        snapshot = anti_clockwise.update(heading)
    assert math.isclose(snapshot.relative_degrees, -4.0)

    ninety = RelativeTurnTracker()
    ninety.reset(0.0)
    for heading in (20.0, 40.0, 60.0, 80.0, 90.0):
        snapshot = ninety.update(heading)
    assert math.isclose(snapshot.relative_degrees, 90.0)
    assert detectar_giro_90(snapshot.relative_degrees, 3.0) == (True, 90)
    assert detectar_giro_90(87.0, 3.0) == (True, 90)
    assert detectar_giro_90(86.99, 3.0) == (False, None)
    assert detectar_giro_90(-92.0, 3.0) == (True, -90)

    inverted = RelativeTurnTracker(invert_direction=True)
    inverted.reset(0.0)
    inverted_snapshot = inverted.update(20.0)
    assert math.isclose(inverted_snapshot.relative_degrees, -20.0)

    raw = bytes((0xA0, 0x00, 0xF0, 0xFF, 0x10, 0x00))
    assert math.isclose((raw[0] | (raw[1] << 8)) / 16.0, 10.0)
    assert math.isclose(signed_16(raw[2], raw[3]) / 16.0, -1.0)
    assert math.isclose(signed_16(raw[4], raw[5]) / 16.0, 1.0)
    assert Calibration(3, 3, 3, 3).fully_calibrated
    assert not Calibration(3, 3, 3, 2).fully_calibrated

    print("SELF-TEST OK: wrapping 0/360, giro relativo, +/-90, inversao e calibracao.")
    print("Nenhum I2C, janela, GPIO ou atuador foi acessado.")
    return 0


def main() -> int:
    args = parse_args()
    if args.self_test:
        return run_self_test()

    decision = show_instruction_window(args)
    if decision is False:
        print("Teste cancelado; nenhum I2C foi aberto.")
        return 0
    if decision is None:
        print("\n" + instruction_text(args))
        print(
            "\nA janela obrigatoria nao pode ser aberta nesta sessao. Por seguranca, "
            "nenhum I2C foi acessado. Use --self-test para validacao logica ou execute "
            "na sessao grafica da Raspberry."
        )
        return 0
    return run_gui(args)


if __name__ == "__main__":
    raise SystemExit(main())
