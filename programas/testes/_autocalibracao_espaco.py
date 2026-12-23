"""Envelope previo de movimento; calculos puros, sem sensores ou atuadores."""
from dataclasses import dataclass
import json
import math
from pathlib import Path

MARGEM_FRENTE_M = .50
MARGEM_LATERAL_M = .10
RAIO_VERIFICACAO_CURVA_M = .30
LIMITE_ESPACO_RETA_M = .45
PASSO_ANGULAR_GRAUS = 18  #20faixas nos360graus, por pedido humano
MIN_SCANS = 12
MIN_TEMPO_S = 3.0
MAX_TEMPO_S = 6.0
MAX_IDADE_SCAN_S = .5


@dataclass(frozen=True)
class Geometria:
    largura_m: float
    comprimento_m: float
    lidar_desde_frente_m: float
    lidar_desde_esquerda_m: float
    frente_graus: float | None
    altura_lidar_m: float | None = None

    def __post_init__(self):
        for nome, valor in vars(self).items():
            if nome in ('frente_graus', 'altura_lidar_m') and valor is None:
                continue
            if type(valor) not in (int, float) or not math.isfinite(valor):
                raise ValueError('Geometria invalida: ' + nome)
        if not (.05 <= self.largura_m <= 2 and .05 <= self.comprimento_m <= 3):
            raise ValueError('Dimensoes do carrinho fora da faixa')
        if not (0 <= self.lidar_desde_frente_m <= self.comprimento_m and
                0 <= self.lidar_desde_esquerda_m <= self.largura_m):
            raise ValueError('Posicao do LiDAR deve estar dentro do contorno informado')
        if self.frente_graus is not None and not 0 <= self.frente_graus < 360:
            raise ValueError('Angulo frontal deve ficar entre 0 e 360 graus')
        if self.altura_lidar_m is not None and not 0 < self.altura_lidar_m <= 2:
            raise ValueError('Altura do LiDAR invalida')


def carregar_geometria(caminho: Path) -> Geometria:
    try:
        dados = json.loads(Path(caminho).read_text(encoding='utf-8-sig'))
        if dados.get('confirmada') is not True:
            raise ValueError('confirme medidas e orientacao do LiDAR')
        return Geometria(**{nome: dados.get(nome) for nome in Geometria.__dataclass_fields__})
    except (OSError, ValueError, TypeError, KeyError, AttributeError) as exc:
        raise ValueError('Configure AUTOCALIBRACAO_GEOMETRIA.json antes de mover: ' + str(exc)) from None


def _raio_retangulo(angulo, frente, tras, meia_largura):
    c, s = math.cos(angulo), math.sin(angulo)
    x = frente / c if c > 1e-12 else (-tras / c if c < -1e-12 else math.inf)
    y = meia_largura / abs(s) if abs(s) > 1e-12 else math.inf
    return min(x, y)


def requisitos_movimento(g: Geometria, modo: str, distancia_m: float):
    """Limite radial maximo em cada faixa angular, incluindo seus cantos.

    Retas: envelope geometrico limitado a45cm do LiDAR por pedido humano.
    Esse limite nao reserva todo o corredor futuro do movimento.
    Curvas: somente entorno imediato de30cm, por pedido humano; nao reserva
    o arco futuro. O percurso total da curva nao tem limite por distancia.
    """
    if modo not in ('RETA_AUTO', 'PARADA', 'CURVA_ESQ', 'CURVA_DIR'):
        raise ValueError('Modo sem envelope definido')
    if type(distancia_m) not in (float, int) or not math.isfinite(distancia_m) or not 1 <= distancia_m <= 3:
        raise ValueError('Distancia do movimento invalida')
    n = 360 // PASSO_ANGULAR_GRAUS
    if modo.startswith('CURVA'):
        return [RAIO_VERIFICACAO_CURVA_M] * n
    frente = g.lidar_desde_frente_m + distancia_m + MARGEM_FRENTE_M
    tras = g.comprimento_m - g.lidar_desde_frente_m + MARGEM_LATERAL_M
    lateral = max(g.lidar_desde_esquerda_m, g.largura_m - g.lidar_desde_esquerda_m) + MARGEM_LATERAL_M
    if g.frente_graus is None:
        # Sem azimute frontal, disco limitado ao alcance solicitado.
        return [min(LIMITE_ESPACO_RETA_M, math.hypot(max(frente, tras), lateral))] * n
    cantos = [math.atan2(y, x) for x in (frente, -tras) for y in (-lateral, lateral)]
    result = []
    for i in range(n):
        a = math.radians(i * PASSO_ANGULAR_GRAUS - g.frente_graus)
        b = a + math.radians(PASSO_ANGULAR_GRAUS)
        candidatos = [a, b]
        for canto in cantos:
            for volta in range(-2, 3):
                t = canto + volta * 2 * math.pi
                if a <= t <= b:
                    candidatos.append(t)
        result.append(max(_raio_retangulo(t, frente, tras, lateral) for t in candidatos))
    return [min(LIMITE_ESPACO_RETA_M, raio) for raio in result]


@dataclass(frozen=True)
class EstadoEspaco:
    concluido: bool
    aprovado: bool
    livres: int
    bloqueados: int
    desconhecidos: int
    scans: int
    detalhe: str
    angulos_bloqueados: tuple = ()
    faixas: tuple = ()


class AvaliadorMovimento:
    def __init__(self, geometria, modo, distancia_m, inicio):
        self.requisitos = requisitos_movimento(geometria, modo, distancia_m)
        self.inicio = inicio
        self.ultimo_scan = None
        self.scans = 0
        self.livres = [0] * len(self.requisitos)
        self.bloqueados = [0] * len(self.requisitos)
        self.minimos = [None] * len(self.requisitos)

    def observar_scan(self, scan, agora):
        if agora < self.inicio or (self.ultimo_scan is not None and agora <= self.ultimo_scan):
            return
        celulas = [[] for _ in self.requisitos]
        for p in scan:
            try:
                ang, dist, qualidade = float(p.angle_deg), float(p.distance_mm) / 1000, float(p.quality)
                if not all(math.isfinite(x) for x in (ang, dist, qualidade)) or qualidade <= 0 or not .08 <= dist <= 12:
                    continue
            except (AttributeError, ValueError, TypeError):
                continue
            celulas[int((ang % 360) // PASSO_ANGULAR_GRAUS)].append(dist)
        self.scans += 1
        self.ultimo_scan = agora
        for i, valores in enumerate(celulas):
            if valores:
                self.minimos[i] = min(valores + ([self.minimos[i]] if self.minimos[i] is not None else []))
            if valores and min(valores) <= self.requisitos[i]:
                self.bloqueados[i] += 1
            elif len(valores) >= 2:
                self.livres[i] += 1

    def diagnostico(self, agora):
        from dataclasses import asdict
        return dict(asdict(self.estado(agora)), total=len(self.requisitos),
                    necessario_s=MIN_TEMPO_S, decorrido_s=max(0, agora-self.inicio),
                    scans_necessarios=MIN_SCANS,
                    idade_scan_s=None if self.ultimo_scan is None else agora-self.ultimo_scan,
                    limite_idade_scan_s=MAX_IDADE_SCAN_S,
                    leituras=[dict(angulo=i*PASSO_ANGULAR_GRAUS, medido_m=d,
                                   necessario_m=self.requisitos[i])
                              for i, d in enumerate(self.minimos)
                              if d is not None and self.bloqueados[i] > 0])

    def estado(self, agora):
        bloqueados = sum(x >= 2 for x in self.bloqueados)
        livres = sum(l >= 3 and b == 0 for l, b in zip(self.livres, self.bloqueados))
        desconhecidos = len(self.requisitos) - livres - bloqueados
        recente = self.ultimo_scan is not None and 0 <= agora - self.ultimo_scan <= MAX_IDADE_SCAN_S
        suficiente = agora - self.inicio >= MIN_TEMPO_S and self.scans >= MIN_SCANS
        aprovado = suficiente and recente and desconhecidos == bloqueados == 0
        concluido = aprovado or bloqueados > 0 or agora - self.inicio >= MAX_TEMPO_S
        texto = 'ESPACO APROVADO' if aprovado else ('ESPACO BLOQUEADO' if bloqueados else 'ESPACO NAO CONFIRMADO' if concluido else 'VERIFICANDO ESPACO')
        detalhe = f'{texto}: L{livres} B{bloqueados} ?{desconhecidos}; {self.scans} scans'
        if not recente:
            detalhe += '; aguardando scan recente'
        angulos = tuple(i * PASSO_ANGULAR_GRAUS for i, n in enumerate(self.bloqueados) if n >= 2)
        from _autocalibracao_diagnostico import descrever_faixas
        return EstadoEspaco(concluido, aprovado, livres, bloqueados, desconhecidos,
                            self.scans, detalhe, angulos,
                            descrever_faixas(self.livres, self.bloqueados,
                                             self.minimos, self.requisitos))
