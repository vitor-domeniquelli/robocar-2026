"""Avisos opcionais GPIO20; nao atua ESC/servo e nao grava offsetsBNO.

Modulo alimentado em3,3V. Repouso alto e hipotese para placa PNP da foto;
--buzzer-ativo-alto permite outra revisao. PWM software lgpio, nao tempo real.
"""
from pathlib import Path
import queue
import threading

GPIO = 20
PATTERNS = {
    "step": ((1800, .08, .04),),
    "ready": ((2400, .08, .07), (2400, .08, .04)),
    "done": ((1800, .10, .07), (2200, .10, .07), (2600, .15, .04)),
}


def detect_rp1():
    """Nao fixa numero gpiochip; BCM20 corresponde ao pino fisico38."""
    import gpiod
    matches, seen = [], set()
    for path in Path("/dev").glob("gpiochip*"):
        device = path.stat().st_rdev
        if device in seen: continue
        seen.add(device)
        with gpiod.Chip(str(path)) as chip:
            info = chip.get_info()
            if "rp1" in info.label.lower() and info.num_lines > GPIO:
                if chip.get_line_info(GPIO).name == f"GPIO{GPIO}":
                    matches.append(int(path.name.removeprefix("gpiochip")))
    if len(matches) != 1:
        raise RuntimeError(f"GPIO{GPIO}/RP1 nao identificado unicamente: {matches}")
    return matches[0]


class RP1Buzzer:
    def __init__(self, active_high=False):
        import lgpio
        self.api = lgpio
        self.idle = 0 if active_high else 1
        self.handle = lgpio.gpiochip_open(detect_rp1())
        if self.handle < 0: raise RuntimeError("Falha ao abrir gpiochipRP1")
        try:
            self._check(lgpio.gpio_claim_output(self.handle, GPIO, self.idle))
        except Exception:
            lgpio.gpiochip_close(self.handle)
            raise

    @staticmethod
    def _check(result):
        if result < 0: raise RuntimeError(f"Falha lgpio: {result}")

    def tone(self, hz, duration):
        # Ciclos FINITOS: nao deixa uma nota infinita se o chamador atrasar.
        self._check(self.api.tx_pwm(self.handle, GPIO, hz, 50, 0, max(1,round(hz*duration))))

    def stop(self):
        try:
            # O PWM finito pode ja ter terminado e seu registro ter sido
            # removido. Pedir0/0 sem registro pode darBAD_PWM_MICROS no lgpio.
            busy=self.api.tx_busy(self.handle,GPIO,self.api.TX_PWM)
            self._check(busy)
            if busy:
                try:
                    self._check(self.api.tx_pwm(self.handle, GPIO, 0, 0))
                except Exception as exc:
                    # Corrida: pulso acabou entre tx_busy e tx_pwm. So essa
                    # condicao especifica e aceita; demais falhas propagam.
                    expected=self.api.error_text(self.api.BAD_PWM_MICROS)
                    if getattr(exc,"value",None) != expected: raise
                    still_busy=self.api.tx_busy(self.handle,GPIO,self.api.TX_PWM)
                    self._check(still_busy)
                    if still_busy: raise
        finally:
            self._check(self.api.gpio_write(self.handle, GPIO, self.idle))

    def close(self):
        try:
            self.stop()
        finally:
            try: self._check(self.api.gpio_free(self.handle, GPIO))
            finally: self._check(self.api.gpiochip_close(self.handle))


class SimulatedBuzzer:
    def tone(self, hz, duration): pass
    def stop(self): pass
    def close(self): pass


class CalibrationSound:
    """Worker sonoro nao bloqueia Tk/I2C; fila curta, sem acumular bipes."""
    def __init__(self, simulated=False, active_high=False, factory=None):
        self.factory = factory or (SimulatedBuzzer if simulated else lambda: RP1Buzzer(active_high))
        self.enabled = False
        self.error = None
        self._thread = None
        self._stop = threading.Event()
        self._queue = queue.Queue(maxsize=1)
        self._announced = set()

    def enable(self):
        if self._thread is not None and self._thread.is_alive():
            return self.enabled
        self.error = None
        try: driver = self.factory()
        except Exception as exc:
            self.error = str(exc)
            return False
        self._stop.clear()
        self._queue = queue.Queue(maxsize=1)
        self._announced.clear()
        self.enabled = True
        self._thread = threading.Thread(target=self._run, args=(driver,), daemon=True)
        self._thread.start()
        return True

    def play(self, name):
        if name not in PATTERNS: raise ValueError("Padrao sonoro desconhecido")
        if not self.enabled: return
        try: self._queue.get_nowait()
        except queue.Empty: pass
        try: self._queue.put_nowait(name)
        except queue.Full: pass

    def observe(self, calibration, mode="ndof"):
        if not self.enabled or calibration is None: return
        values = [getattr(calibration, key, None) for key in ("system","gyro","accel","mag")]
        complete = values[1:3] == [3,3] if mode == "imuplus" else values == [3,3,3,3]
        if complete and "all" not in self._announced:
            self._announced.update(("all","gyro","accel","mag"))
            self.play("done")
        else:
            fields = ("gyro","accel") if mode == "imuplus" else ("gyro","accel","mag")
            new = {key for key in fields if getattr(calibration,key,None)==3}-self._announced
            if new:
                self._announced.update(new)
                self.play("ready")

    def _run(self, driver):
        try:
            while not self._stop.is_set():
                try: name = self._queue.get(timeout=.05)
                except queue.Empty: continue
                for hz, duration, pause in PATTERNS[name]:
                    if self._stop.is_set(): break
                    driver.tone(hz,duration)
                    cancelled = self._stop.wait(duration)
                    driver.stop()
                    if cancelled or self._stop.wait(pause): break
        except Exception as exc:
            self.error = str(exc)
        finally:
            self.enabled = False
            try: driver.close()
            except Exception as exc: self.error = f"Falha ao liberar buzzer: {exc}"

    def close(self):
        self.enabled = False
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=.5)
            if self._thread.is_alive(): self.error = "Worker do buzzer nao encerrou"

