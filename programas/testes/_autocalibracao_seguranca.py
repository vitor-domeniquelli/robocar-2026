"""Intertravamentos de proximidade para a autocalibracao de movimento.

O modulo nao controla atuadores. RPLIDAR e D435i rodam em threads independentes
e publicam distancia e falha. Somente o LiDAR determina o intertravamento;
a profundidade da D435i frontal permanece como telemetria independente.
"""
from __future__ import annotations

from dataclasses import dataclass
import math
from pathlib import Path
import sys
import threading
import time
from _autocalibracao_espaco import AvaliadorMovimento
from _autocalibracao_diagnostico import descrever_faixas


LIMITE_OBSTACULO_M = 0.30
CAMERA_FRONTAL_SERIAL = "920312072189"
TIMEOUT_SENSOR_S = 1.5
RAIO_AREA_M = 0.30
SETORES_AREA = 18
AREA_DURACAO_MIN_S = 3.0
AREA_DURACAO_MAX_S = 6.0
AREA_MIN_SCANS = 12
AREA_MIN_OBSERVACOES_LIVRES = 3
AREA_MIN_OBSERVACOES_BLOQUEADAS = 2


@dataclass(frozen=True)
class EstadoSeguranca:
    pronto: bool
    livre: bool
    lidar_m: float | None
    camera_m: float | None
    detalhe: str
    camera_pronta: bool = False
    camera_detalhe: str = ""


@dataclass(frozen=True)
class EstadoArea:
    concluido: bool
    aprovado: bool
    livres: int
    bloqueados: int
    desconhecidos: int
    scans: int
    decorrido_s: float
    detalhe: str
    faixas: tuple = ()


class AvaliadorArea:
    """Confirma um disco livre por evidencias repetidas em setores angulares.

    Um retorno alem do raio confirma que aquele raio optico ficou livre ate o
    alvo. Ausencia de retorno nunca e convertida em espaco livre. Dois scans
    com retorno proximo bloqueiam o setor; um unico retorno proximo deixa o
    setor desconhecido para evitar aprovar sobre uma leitura conflitante.
    """
    def __init__(self, *, inicio: float, raio_m: float = RAIO_AREA_M,
                 setores: int = SETORES_AREA):
        if not math.isfinite(float(raio_m)) or raio_m <= 0:
            raise ValueError("raio da area invalido")
        if int(setores) < 4:
            raise ValueError("quantidade de setores invalida")
        self.inicio = float(inicio)
        self.raio_m = float(raio_m)
        self.setores = int(setores)
        self.scans = 0
        self._livres = [0] * self.setores
        self._bloqueados = [0] * self.setores
        self._minimos = [None] * self.setores

    def observar_scan(self, scan) -> None:
        por_setor = [[] for _ in range(self.setores)]
        for ponto in scan:
            qualidade = int(getattr(ponto, "quality", 1))
            angulo = float(getattr(ponto, "angle_deg", float("nan"))) % 360.0
            distancia = float(getattr(ponto, "distance_mm", float("nan"))) / 1000.0
            if (qualidade <= 0 or not math.isfinite(angulo)
                    or not math.isfinite(distancia) or not 0.08 <= distancia <= 12.0):
                continue
            indice = min(self.setores - 1, int(angulo / 360.0 * self.setores))
            por_setor[indice].append(distancia)
        self.scans += 1
        for indice, distancias in enumerate(por_setor):
            if not distancias:
                continue
            anterior = self._minimos[indice]
            self._minimos[indice] = min(distancias + ([] if anterior is None else [anterior]))
            if min(distancias) < self.raio_m:
                self._bloqueados[indice] += 1
            elif len(distancias) >= 2:
                self._livres[indice] += 1

    def diagnostico(self, agora):
        from dataclasses import asdict
        return dict(asdict(self.estado(agora)), total=self.setores,
                    necessario_s=AREA_DURACAO_MIN_S, decorrido_s=max(0, agora-self.inicio),
                    scans_necessarios=AREA_MIN_SCANS,
                    leituras=[dict(angulo=i*360/self.setores, medido_m=d,
                                   necessario_m=self.raio_m)
                              for i, d in enumerate(self._minimos)
                              if d is not None and self._bloqueados[i] > 0])

    def estado(self, agora: float) -> EstadoArea:
        decorrido = max(0.0, float(agora) - self.inicio)
        bloqueados = sum(valor >= AREA_MIN_OBSERVACOES_BLOQUEADAS
                         for valor in self._bloqueados)
        livres = sum((self._livres[i] >= AREA_MIN_OBSERVACOES_LIVRES
                      and self._bloqueados[i] == 0)
                     for i in range(self.setores))
        desconhecidos = self.setores - livres - bloqueados
        amostra_suficiente = (decorrido >= AREA_DURACAO_MIN_S
                              and self.scans >= AREA_MIN_SCANS)
        aprovado = amostra_suficiente and livres == self.setores
        expirou = decorrido >= AREA_DURACAO_MAX_S
        concluido = aprovado or (amostra_suficiente and bloqueados > 0) or expirou
        if aprovado:
            detalhe = (f"AREA CONFIRMADA: {livres}/{self.setores} setores livres; "
                       f"raio {self.raio_m:.1f} m")
        elif bloqueados:
            detalhe = (f"AREA BLOQUEADA: L{livres} B{bloqueados} ?{desconhecidos}; "
                       f"raio {self.raio_m:.1f} m")
        elif expirou:
            detalhe = (f"AREA NAO CONFIRMADA: L{livres} B0 ?{desconhecidos}; "
                       "setores sem evidencia")
        else:
            detalhe = (f"VERIFICANDO AREA: L{livres} B{bloqueados} ?{desconhecidos}; "
                       f"{decorrido:.1f}/{AREA_DURACAO_MIN_S:.0f}s, {self.scans} scans")
        return EstadoArea(concluido, aprovado, livres, bloqueados, desconhecidos,
                          self.scans, decorrido, detalhe,
                          descrever_faixas(self._livres, self._bloqueados,
                                           self._minimos, [self.raio_m]*self.setores))


def menor_distancia_lidar(scan, *, meia_abertura_graus: float = 180.0) -> float | None:
    """Menor distancia valida; por padrao protege os 360 graus durante curvas."""
    valores = []
    for ponto in scan:
        angulo = float(getattr(ponto, "angle_deg", float("nan"))) % 360.0
        distancia = float(getattr(ponto, "distance_mm", float("nan"))) / 1000.0
        frontal = min(angulo, 360.0 - angulo) <= meia_abertura_graus
        if frontal and math.isfinite(distancia) and 0.08 <= distancia <= 12.0:
            valores.append(distancia)
    return min(valores) if valores else None


def distancia_camera_central(depth, escala_m: float) -> float | None:
    """Percentil 10 da ROI central inferior, robusto contra poucos pixels ruins."""
    if depth is None or not math.isfinite(float(escala_m)) or escala_m <= 0:
        return None
    altura, largura = depth.shape[:2]
    roi = depth[int(altura*.30):int(altura*.85), int(largura*.25):int(largura*.75)]
    valores = [float(v)*escala_m for v in roi.reshape(-1)
               if v and math.isfinite(float(v)*escala_m)
               and 0.10 <= float(v)*escala_m <= 10.0]
    if not valores:
        return None
    valores.sort()
    return valores[max(0, math.ceil(.10*len(valores))-1)]


def configurar_camera_frontal(rs):
    """Escolha obrigatoria: nunca usar a D435i de linha como substituta."""
    config = rs.config()
    config.enable_device(CAMERA_FRONTAL_SERIAL)
    config.enable_stream(rs.stream.depth, 640, 480, rs.format.z16, 30)
    return config


class SupervisorProximidade:
    def __init__(self, *, limite_m: float = LIMITE_OBSTACULO_M):
        self.limite_m = float(limite_m)
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._threads: list[threading.Thread] = []
        self._lidar = self._camera = None
        self._lidar_t = self._camera_t = None
        self._erro_lidar = self._erro_camera = None
        self._avaliador_area = None
        self._avaliador_movimento = None

    def iniciar(self) -> None:
        if self._threads:
            return
        self._stop.clear()
        lidar = threading.Thread(target=self._rodar_lidar, name="autocal-lidar", daemon=True)
        self._threads.append(lidar); lidar.start()
        # O C1 e a D435i foram observados falhando quando abertos no mesmo
        # instante. Esperar a primeira volta torna a inicializacao determinista.
        limite = time.monotonic()+5.0
        while time.monotonic() < limite and not self._stop.is_set():
            with self._lock:
                if self._lidar_t is not None or self._erro_lidar is not None:
                    break
            time.sleep(.05)
        camera = threading.Thread(target=self._rodar_camera, name="autocal-d435i", daemon=True)
        self._threads.append(camera); camera.start()

    def _rodar_lidar(self) -> None:
        dispositivo = None
        try:
            from lidar_c1_mapa_teste import RPLidarSerial, detect_port
            dispositivo = RPLidarSerial(detect_port())
            for scan in dispositivo.iter_scans(self._stop):
                valor = menor_distancia_lidar(scan)
                with self._lock:
                    self._lidar, self._lidar_t = valor, time.monotonic()
                    self._erro_lidar = None if valor is not None else "LiDAR sem pontos frontais"
                    if self._avaliador_area is not None:
                        self._avaliador_area.observar_scan(scan)
                    if self._avaliador_movimento is not None:
                        self._avaliador_movimento.observar_scan(scan, self._lidar_t)
                if self._stop.is_set():
                    break
        except Exception as exc:
            with self._lock: self._erro_lidar = str(exc)
        finally:
            if dispositivo is not None:
                try: dispositivo.close()
                except Exception: pass

    def _rodar_camera(self) -> None:
        pipeline = None
        try:
            local = (Path(__file__).resolve().parents[1] / "dependencias" /
                     "realsense-2.59.1-py313" / "python")
            if local.is_dir() and str(local) not in sys.path:
                sys.path.insert(0, str(local))
            import pyrealsense2 as rs
            import numpy as np
            pipeline = rs.pipeline(); config = configurar_camera_frontal(rs)
            perfil = pipeline.start(config)
            serial = perfil.get_device().get_info(rs.camera_info.serial_number)
            if serial != CAMERA_FRONTAL_SERIAL:
                raise RuntimeError("D435i frontal incorreta: selecao por serial nao confirmada")
            escala = perfil.get_device().first_depth_sensor().get_depth_scale()
            while not self._stop.is_set():
                frames = pipeline.poll_for_frames()
                if not frames:
                    time.sleep(.01); continue
                frame = frames.get_depth_frame()
                valor = distancia_camera_central(np.asanyarray(frame.get_data()), escala)
                with self._lock:
                    self._camera, self._camera_t = valor, time.monotonic()
                    self._erro_camera = None if valor is not None else "D435i sem profundidade valida"
        except Exception as exc:
            with self._lock: self._erro_camera = str(exc)
        finally:
            if pipeline is not None:
                try: pipeline.stop()
                except Exception: pass

    def estado(self, agora: float | None = None) -> EstadoSeguranca:
        agora = time.monotonic() if agora is None else float(agora)
        with self._lock:
            lidar, camera = self._lidar, self._camera
            lt, ct = self._lidar_t, self._camera_t
            el, ec = self._erro_lidar, self._erro_camera
        erros = []
        if el: erros.append(f"LiDAR: {el}")
        if lt is None or agora-lt > TIMEOUT_SENSOR_S: erros.append("LiDAR sem leitura recente")
        if lidar is None: erros.append("LiDAR sem distancia valida")
        erros_camera = []
        if ec: erros_camera.append(f"D435i: {ec}")
        if ct is None or agora-ct > TIMEOUT_SENSOR_S:
            erros_camera.append("D435i sem leitura recente")
        if camera is None: erros_camera.append("D435i sem distancia valida")
        camera_pronta = not erros_camera
        pronto = not erros
        livre = pronto and lidar is not None and lidar > self.limite_m
        if pronto and not livre:
            erros.append(f"obstaculo <= {self.limite_m:.2f} m")
        return EstadoSeguranca(pronto, livre, lidar, camera if camera_pronta else None,
                               "OK" if pronto and livre else "; ".join(erros),
                               camera_pronta, "; ".join(erros_camera) or "OK")

    def diagnostico(self, agora=None):
        agora = time.monotonic() if agora is None else agora
        with self._lock:
            return dict(limite_m=self.limite_m,
                        idade_s=None if self._lidar_t is None else agora-self._lidar_t,
                        limite_idade_s=TIMEOUT_SENSOR_S,
                        area=None if self._avaliador_area is None else self._avaliador_area.diagnostico(agora),
                        movimento=None if self._avaliador_movimento is None else self._avaliador_movimento.diagnostico(agora))

    def iniciar_verificacao_area(self, agora: float | None = None) -> None:
        agora = time.monotonic() if agora is None else float(agora)
        with self._lock:
            self._avaliador_area = AvaliadorArea(inicio=agora)

    def iniciar_verificacao_movimento(self, geometria, modo, distancia_m, agora=None):
        agora = time.monotonic() if agora is None else agora
        with self._lock:
            self._avaliador_movimento = AvaliadorMovimento(geometria, modo, distancia_m, agora)

    def estado_movimento(self, agora=None):
        agora = time.monotonic() if agora is None else agora
        with self._lock:
            return None if self._avaliador_movimento is None else self._avaliador_movimento.estado(agora)

    def cancelar_verificacao_movimento(self):
        with self._lock:
            self._avaliador_movimento = None

    def estado_area(self, agora: float | None = None) -> EstadoArea | None:
        agora = time.monotonic() if agora is None else float(agora)
        with self._lock:
            return (None if self._avaliador_area is None
                    else self._avaliador_area.estado(agora))

    def cancelar_verificacao_area(self) -> None:
        with self._lock:
            self._avaliador_area = None

    def fechar(self) -> None:
        self._stop.set()
        for thread in self._threads:
            thread.join(timeout=1.0)
        self._threads.clear()
        self.cancelar_verificacao_area()
        self.cancelar_verificacao_movimento()


def autoteste() -> None:
    from types import SimpleNamespace
    scan = [SimpleNamespace(angle_deg=0, distance_mm=700),
            SimpleNamespace(angle_deg=90, distance_mm=100),
            SimpleNamespace(angle_deg=350, distance_mm=500)]
    assert abs(menor_distancia_lidar(scan)-.1) < 1e-9
    assert menor_distancia_lidar([]) is None

    def scan_livre(omitir=None, bloqueado=None):
        pontos = []
        for setor in range(SETORES_AREA):
            if setor == omitir:
                continue
            centro = (setor + .5) * 360 / SETORES_AREA
            distancia = 100 if setor == bloqueado else 3000
            pontos.extend(SimpleNamespace(quality=20, angle_deg=centro+d,
                                          distance_mm=distancia)
                          for d in (-1, 1))
        return pontos
    area = AvaliadorArea(inicio=0)
    assert area.setores == 18 and 360 / area.setores == 20
    for _ in range(AREA_MIN_SCANS): area.observar_scan(scan_livre())
    assert area.estado(AREA_DURACAO_MIN_S).aprovado
    area = AvaliadorArea(inicio=0)
    for _ in range(AREA_MIN_SCANS): area.observar_scan(scan_livre(bloqueado=4))
    estado = area.estado(AREA_DURACAO_MIN_S)
    assert estado.concluido and not estado.aprovado and estado.bloqueados == 1
    for omitir in range(SETORES_AREA):
        area = AvaliadorArea(inicio=0)
        for _ in range(AREA_MIN_SCANS): area.observar_scan(scan_livre(omitir=omitir))
        estado = area.estado(AREA_DURACAO_MAX_S)
        assert estado.concluido and not estado.aprovado and estado.desconhecidos == 1
        assert estado.livres == 17
    # Cobertura nas bordas de cada setor de 20 graus, incluindo 0/360.
    bordas = [SimpleNamespace(quality=20, angle_deg=20*setor+delta, distance_mm=3000)
              for setor in range(SETORES_AREA) for delta in (0, 19.999)]
    area = AvaliadorArea(inicio=0)
    for _ in range(AREA_MIN_SCANS): area.observar_scan(bordas)
    assert area.estado(AREA_DURACAO_MIN_S).livres == 18
    assert area.estado(AREA_DURACAO_MIN_S).aprovado
    obstaculos = [SimpleNamespace(quality=20, angle_deg=angulo, distance_mm=100)
                  for angulo in (359.999, 360.0, 20.0)]
    for _ in range(AREA_MIN_OBSERVACOES_BLOQUEADAS):
        area.observar_scan(obstaculos)
    estado = area.estado(AREA_DURACAO_MAX_S)
    assert estado.bloqueados == 3 and not estado.aprovado
    assert RAIO_AREA_M == LIMITE_OBSTACULO_M == 0.30
    # O preflight exige retornos repetidos alem do raio solicitado.
    area = AvaliadorArea(inicio=0)
    scan_31cm = [SimpleNamespace(quality=20, angle_deg=(s+.5)*20+d, distance_mm=310)
                 for s in range(SETORES_AREA) for d in (-1, 1)]
    for _ in range(AREA_MIN_SCANS): area.observar_scan(scan_31cm)
    assert area.estado(AREA_DURACAO_MIN_S).aprovado
    perto = [SimpleNamespace(quality=20, angle_deg=10+d, distance_mm=299)
             for d in (-1, 1)]
    for _ in range(AREA_MIN_OBSERVACOES_BLOQUEADAS): area.observar_scan(perto)
    assert area.estado(AREA_DURACAO_MAX_S).bloqueados == 1
    assert not area.estado(AREA_DURACAO_MAX_S).aprovado
    # Critico inclui exatamente 30 cm, exclusivamente no LiDAR.
    supervisor = SupervisorProximidade()
    supervisor._lidar_t = supervisor._camera_t = 100.0
    for distancia, livre in ((.299, False), (.300, False), (.301, True)):
        supervisor._lidar, supervisor._camera = distancia, .18
        estado = supervisor.estado(100.0)
        assert estado.pronto and estado.livre == livre
        assert estado.camera_pronta and estado.camera_m == .18
    supervisor._lidar = supervisor._camera = .5
    assert not supervisor.estado(100.0 + TIMEOUT_SENSOR_S + .001).pronto

