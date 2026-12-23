"""Aquisicao opcional Hall + BNO055 para o teste SLAM, sem atuadores.

IMPLEMENTACAO (17/10/2026): reutiliza PulseCounter/GpiodEdgeSource e o
driver BNO055 locais. Nao importa PCA9685, Bluetooth ou controle de motores.
As amostras sao de chegada, em relogio monotonic, nao timestamps internos do
BNO055. A calibracao mm/pulso permanece uma estimativa de bancada.

Feche outros testes que usem estes sensores: GPIO reservado por outra
aplicacao e comunicado como indisponivel; I2C, por si so, nao reserva o BNO.
O modo NDOF e solicitado uma vez pela thread proprietaria do sensor.
"""

from __future__ import annotations

from collections import deque
from copy import deepcopy
import math
import threading
from time import monotonic
from types import SimpleNamespace
from typing import Any, Callable
from uuid import uuid4

from bno055_teste import BNO055, CHIP_ID_VALUE, OFFICIAL_BNO055_ADDRESSES
from odometria_teste import GpiodEdgeSource, PulseCounter


class SensorHub:
    """Le sensores fora da GUI; cada fonte pode falhar independentemente.

    ``snapshot(t)`` retorna a ultima amostra cujo timestamp seja <= t.
    Nao interpola, nao extrapola e nao reutiliza um heading apos erro de I2C.
    ``bno_ok`` significa leitura valida, nao calibracao completa. O consumidor
    deve verificar calibracao, perda de eventos e idade antes de usar a pose.

    As factories e o periodo sao injetaveis somente para validacao sem GPIO
    ou I2C. hall_factory(args, counter) e bno_factory(device, address).
    """

    def __init__(
        self,
        gpio: int = 17,
        mm_per_pulse: float = 17.756828042029266,
        i2c_device: str = "/dev/i2c-1",
        bno_address: int | None = None,
        chip: str | None = None,
        offset: int | None = None,
        debounce_ms: float = 0.0,
        *,
        hall_factory: Callable[..., Any] | None = None,
        bno_factory: Callable[..., Any] | None = None,
        sample_interval_s: float = 0.05,
        history_size: int = 256,
    ) -> None:
        if not math.isfinite(mm_per_pulse) or mm_per_pulse <= 0:
            raise ValueError("mm_per_pulse deve ser positivo e finito")
        if (chip is None) != (offset is None):
            raise ValueError("chip e offset devem ser informados juntos")
        if not math.isfinite(debounce_ms) or debounce_ms < 0:
            raise ValueError("debounce_ms deve ser finito e nao negativo")
        if not math.isfinite(sample_interval_s) or sample_interval_s <= 0:
            raise ValueError("periodo de amostragem deve ser positivo e finito")
        if history_size < 2:
            raise ValueError("historico deve guardar pelo menos 2 amostras")
        self.epoch = uuid4().hex
        self.mm_per_pulse = mm_per_pulse
        self._args = SimpleNamespace(
            gpio=gpio, chip=chip, offset=offset, debounce_ms=debounce_ms,
            buffer_eventos=256,
        )
        self._i2c_device = i2c_device
        self._bno_address = bno_address
        self._hall_factory = hall_factory or GpiodEdgeSource
        self._bno_factory = bno_factory or self._open_bno
        self._interval = sample_interval_s
        self._history: deque[dict[str, Any]] = deque(maxlen=history_size)
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self._closed = False
        self._status = "Sensores ainda nao iniciados"

    def _open_bno(self, device: str, requested: int | None) -> BNO055:
        """Consulta somente 0x28/0x29 (ou endereco explicito) e confirma ID.

        Um probe por endereco evita os sleeps/retries longos do teste isolado.
        Falha nao derruba o SLAM; reabrir o teste permite tentar novamente.
        """
        addresses = (requested,) if requested is not None else OFFICIAL_BNO055_ADDRESSES
        failures: list[str] = []
        for address in addresses:
            if self._stop.is_set():
                raise RuntimeError("inicializacao cancelada")
            sensor = None
            try:
                sensor = BNO055(device, address)
                chip_id = sensor.chip_id()
                if chip_id != CHIP_ID_VALUE:
                    raise RuntimeError(f"CHIP_ID=0x{chip_id:02X}, esperado 0x{CHIP_ID_VALUE:02X}")
                return sensor
            except Exception as exc:
                failures.append(f"0x{address:02X}: {exc}")
                if sensor is not None:
                    sensor.close()
        raise RuntimeError("BNO055 nao confirmado: " + "; ".join(failures))

    @property
    def status(self) -> str:
        with self._lock:
            return self._status

    @property
    def alive(self) -> bool:
        return self._thread is not None and self._thread.is_alive()

    def start(self) -> None:
        """Retorna sem esperar I2C; sensores ausentes nao sao falha fatal."""
        with self._lock:
            if self._closed:
                raise RuntimeError("SensorHub encerrado; crie outra instancia")
            if self._thread is not None:
                return
            self._status = "Inicializando Hall e BNO055 (sem atuadores)"
            self._thread = threading.Thread(
                target=self._run, name="slam-hall-bno-reader", daemon=True,
            )
            self._thread.start()

    def snapshot(self, timestamp: float | None = None) -> dict[str, Any] | None:
        """Copia JSON-serializavel da ultima amostra nao futura, ou None."""
        limit = monotonic() if timestamp is None else float(timestamp)
        if not math.isfinite(limit):
            return None
        with self._lock:
            for sample in reversed(self._history):
                if sample["t"] <= limit:
                    return deepcopy(sample)
        return None

    def close(self) -> None:
        """Solicita parada e espera ate 1 s, sem fechar I2C durante leitura.

        Se o kernel bloquear uma chamada I2C, nao existe cancelamento seguro
        portavel do descritor em outra thread: a GUI retorna e informa a
        pendencia; a thread daemon faz o cleanup assim que a chamada retornar.
        """
        with self._lock:
            self._closed = True
            self._stop.set()
            thread = self._thread
        if thread is not None and thread is not threading.current_thread():
            thread.join(timeout=1.0)
        with self._lock:
            self._status = (
                "Encerramento pendente: aguardando chamada de sensor retornar"
                if thread is not None and thread.is_alive()
                else "Sensores encerrados"
            )

    @staticmethod
    def _release(source: Any) -> str | None:
        if source is None:
            return None
        try:
            source.close()
        except Exception as exc:
            return f"falha ao liberar sensor: {exc}"
        return None

    def _publish(self, sample: dict[str, Any]) -> None:
        with self._lock:
            self._history.append(sample)
            self._status = sample["status"]

    def _run(self) -> None:
        # Uma unica thread possui BNO/I2C. GpiodEdgeSource mantem sua thread
        # original de retirada dos eventos do kernel; nao existe polling GPIO.
        hall = None
        bno = None
        hall_error = "Hall nao iniciado"
        bno_error = "BNO nao iniciado"
        cleanup_errors: list[str] = []
        counter = PulseCounter(6, 8, 2.0, self.mm_per_pulse)
        try:
            try:
                hall = self._hall_factory(self._args, counter)
                hall_error = ""
            except Exception as exc:
                hall_error = f"Hall indisponivel (feche outro teste GPIO): {exc}"
            if self._stop.is_set():
                return
            try:
                bno = self._bno_factory(self._i2c_device, self._bno_address)
                if not self._stop.is_set():
                    bno.initialize_ndof()
                bno_error = ""
            except Exception as exc:
                bno_error = f"BNO indisponivel: {exc}"
                failure = self._release(bno)
                if failure:
                    cleanup_errors.append(failure)
                bno = None
            while not self._stop.is_set():
                cycle_start = monotonic()
                pulses = None
                lost_events = 0
                heading = None
                calibration: list[int] = []
                hall_t = None
                bno_t = None
                bno_read_s = None
                bno_valid = False
                if bno is not None:
                    try:
                        bno_started = monotonic()
                        orientation = bno.ler_orientacao()
                        cal = bno.ler_calibracao()
                        bno_read_s = monotonic() - bno_started
                        heading = float(orientation.heading)
                        calibration = [cal.system, cal.gyro, cal.accel, cal.mag]
                        if not math.isfinite(heading) or any(
                            not isinstance(value, int) or not 0 <= value <= 3
                            for value in calibration
                        ):
                            raise RuntimeError("orientacao/calibracao invalida")
                        heading %= 360.0
                        if bno_read_s > 0.20:
                            # Uma leitura lenta nao vira orientacao "nova"
                            # so porque a publicacao ocorreu depois dela.
                            bno_error = f"BNO leitura lenta ({bno_read_s:.3f} s); amostra ignorada"
                            heading = None
                            calibration = []
                        else:
                            bno_t = bno_started  # Idade conservadora da leitura.
                            bno_valid = True
                    except Exception as exc:
                        bno_error = f"BNO sem leitura valida: {exc}"
                        heading = None
                        calibration = []
                        failure = self._release(bno)
                        if failure:
                            cleanup_errors.append(failure)
                        bno = None
                if self._stop.is_set():
                    break
                # O contador e consultado APOS o I2C: um atraso no BNO nao
                # promove uma contagem Hall antiga a frame recem-publicado.
                if hall is not None:
                    try:
                        if hall.error:
                            raise RuntimeError(hall.error)
                        hall_t = monotonic()
                        counted = counter.snapshot()
                        pulses = int(counted.pulses)
                        lost_events = int(counted.lost_events)
                    except Exception as exc:
                        hall_error = f"Hall sem leitura valida: {exc}"
                        failure = self._release(hall)
                        if failure:
                            cleanup_errors.append(failure)
                        hall = None
                        hall_t = None
                hall_status = (
                    f"Hall OK ({pulses} pulsos; perdas={lost_events})"
                    if hall is not None else hall_error
                )
                bno_status = (
                    "BNO OK; SYS/GYR/ACC/MAG=" + "/".join(map(str, calibration))
                    if bno_valid else bno_error
                )
                self._publish({
                    "t": monotonic(), "pulses": pulses,
                    "lost_events": lost_events, "hall_ok": hall is not None,
                    "heading_deg": heading, "calibration": calibration,
                    "bno_ok": bno_valid, "epoch": self.epoch,
                    "hall_t": hall_t, "bno_t": bno_t, "bno_read_s": bno_read_s,
                    "status": "; ".join((hall_status, bno_status, *cleanup_errors)),
                })
                self._stop.wait(max(0.0, self._interval - (monotonic() - cycle_start)))
        except Exception as exc:
            with self._lock:
                self._status = f"Aquisicao de sensores interrompida: {exc}"
        finally:
            for source in (hall, bno):
                failure = self._release(source)
                if failure:
                    cleanup_errors.append(failure)
            with self._lock:
                if self._closed:
                    self._status = "Sensores encerrados"
                if cleanup_errors:
                    self._status += "; " + "; ".join(cleanup_errors)
