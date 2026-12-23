"""Nucleo de seguimento lateral de uma linha branca a direita (sem hardware).

Nao abre camera, nao acessa PCA9685, nao aciona motor nem servo. Todas as
funcoes sao calculos sobre arrays NumPy, para poderem ser testadas sem a Pi.

Cadeia implementada: limiar de branco em S/V (sem OpenCV) -> centroide por
linha da imagem -> projecao de pixel para o plano do solo -> ajuste quadratico
da linha -> erros lateral/angular/curvatura/preview -> controladores PID,
Pure Pursuit e Stanley -> conversao para pulso de direcao -> supervisor de
perda de deteccao.

STATUS: implementacao nao validada em pista. Constantes de camera, ganhos e
limites sao hipoteses de engenharia; exigem calibracao e ensaio fisico.
Escala milimetrica sem calibracao real nao deve ser tratada como medida.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

# Limites fisicos ja observados no servo do projeto (Controle_BT_teste.py).
DIRECAO_ESQUERDA_US = 1932
DIRECAO_NEUTRO_US = 1500
DIRECAO_DIREITA_US = 1054


def _finito(valor: float) -> bool:
    return isinstance(valor, (int, float)) and math.isfinite(valor)


def converter_sv(imagem_bgr: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Saturacao e brilho (0..255) sem depender de OpenCV."""
    imagem = np.asarray(imagem_bgr)
    if imagem.ndim != 3 or imagem.shape[2] < 3:
        raise ValueError("Imagem BGR deve ter forma (H, W, 3)")
    amostra = imagem[:, :, :3].astype(np.float32)
    valor = amostra.max(axis=2)
    minimo = amostra.min(axis=2)
    saturacao = np.where(valor > 0, (valor - minimo) / np.maximum(valor, 1e-6) * 255.0, 0.0)
    return saturacao, valor


def _minimo_vizinhanca(mascara: np.ndarray) -> np.ndarray:
    preenchida = np.pad(mascara, 1, mode="constant", constant_values=False)
    altura, largura = mascara.shape
    saida = np.ones_like(mascara)
    for dy in range(3):
        for dx in range(3):
            saida &= preenchida[dy:dy + altura, dx:dx + largura]
    return saida


def _maximo_vizinhanca(mascara: np.ndarray) -> np.ndarray:
    preenchida = np.pad(mascara, 1, mode="constant", constant_values=False)
    altura, largura = mascara.shape
    saida = np.zeros_like(mascara)
    for dy in range(3):
        for dx in range(3):
            saida |= preenchida[dy:dy + altura, dx:dx + largura]
    return saida


@dataclass(frozen=True)
class ConfigDeteccao:
    """Hipoteses iniciais de segmentacao; precisam de ajuste com a pista real.

    Padrao pensado para a montagem confirmada: D435i a 0,225 m do chao, eixo
    otico horizontal (0 grau). Nessa montagem o horizonte cai perto do centro da
    imagem e a escala metros/pixel explode nas linhas proximas a ele. Com
    roi_topo=0.60 a ROI comeca em ~2,85 m (cerca de 6 cm de solo por linha);
    roi_topo=0.45 incluiria a faixa inutil de horizonte. A base 0.95 deixa a
    linha mais proxima em ~0,63 m. Ajustar se a montagem mudar.
    """

    v_minimo: float = 140.0
    s_maximo: float = 90.0
    roi_topo: float = 0.60
    roi_base: float = 0.95
    roi_esquerda: float = 0.0
    roi_direita: float = 1.0
    minimo_pixels_linha: int = 6
    preferir_centro_roi: bool = False
    maximo_residuo_px: float = 6.0
    iteracoes_ajuste: int = 3
    morfologia: bool = True

    def validar(self) -> None:
        if not 0.0 <= self.roi_topo < self.roi_base <= 1.0:
            raise ValueError("ROI deve satisfazer 0 <= topo < base <= 1")
        if not 0.0 <= self.roi_esquerda < self.roi_direita <= 1.0:
            raise ValueError("ROI deve satisfazer 0 <= esquerda < direita <= 1")
        if not 0.0 <= self.s_maximo <= 255.0 or not 0.0 <= self.v_minimo <= 255.0:
            raise ValueError("Limiares S/V devem ficar entre 0 e 255")
        if self.minimo_pixels_linha < 1:
            raise ValueError("minimo_pixels_linha deve ser >= 1")
        if self.maximo_residuo_px <= 0 or self.iteracoes_ajuste < 1:
            raise ValueError("Ajuste robusto invalido")


@dataclass(frozen=True)
class DeteccaoLinha:
    linhas: np.ndarray
    colunas: np.ndarray
    mascara: np.ndarray
    roi: tuple[int, int]
    roi_horizontal: tuple[int, int]
    confianca: float
    motivo: str

    @property
    def valida(self) -> bool:
        return self.confianca > 0.0 and self.linhas.size >= 5


def detectar_linha(imagem_bgr: np.ndarray, cfg: ConfigDeteccao = ConfigDeteccao()) -> DeteccaoLinha:
    """Segmenta branco na ROI e extrai um centroide horizontal por linha."""
    cfg.validar()
    saturacao, valor = converter_sv(imagem_bgr)
    altura, largura = saturacao.shape
    topo = int(round(cfg.roi_topo * (altura - 1)))
    base = int(round(cfg.roi_base * (altura - 1)))
    esquerda = int(round(cfg.roi_esquerda * (largura - 1)))
    direita = int(round(cfg.roi_direita * (largura - 1)))
    if base - topo + 1 < 5:
        raise ValueError("ROI pequena demais para a imagem")
    if direita - esquerda + 1 < cfg.minimo_pixels_linha:
        raise ValueError("ROI horizontal pequena demais para a imagem")

    mascara = np.zeros((altura, largura), dtype=bool)
    mascara[topo:base + 1, esquerda:direita + 1] = (
        (valor[topo:base + 1, esquerda:direita + 1] >= cfg.v_minimo)
        & (saturacao[topo:base + 1, esquerda:direita + 1] <= cfg.s_maximo)
    )
    if cfg.morfologia:
        mascara = _maximo_vizinhanca(_minimo_vizinhanca(mascara))
        # Dilatacao nao pode fazer a classificacao escapar da ROI decidida.
        mascara[:topo, :] = False
        mascara[base + 1:, :] = False
        mascara[:, :esquerda] = False
        mascara[:, direita + 1:] = False

    linhas: list[int] = []
    colunas: list[float] = []
    mascara_selecionada = np.zeros_like(mascara) if cfg.preferir_centro_roi else mascara
    centro_roi = (esquerda + direita) / 2.0
    for y in range(topo, base + 1):
        xs = np.flatnonzero(mascara[y])
        if xs.size < cfg.minimo_pixels_linha:
            continue
        cortes = np.flatnonzero(np.diff(xs) > 1) + 1
        grupos = np.split(xs, cortes)
        elegiveis = [grupo for grupo in grupos if grupo.size >= cfg.minimo_pixels_linha]
        if not elegiveis:
            continue
        if cfg.preferir_centro_roi:
            grupo = min(elegiveis, key=lambda item: abs(float(item.mean()) - centro_roi))
            mascara_selecionada[y, grupo] = True
        else:
            grupo = max(elegiveis, key=lambda item: item.size)
        linhas.append(y)
        colunas.append(float(grupo.mean()))

    linhas_array = np.asarray(linhas, dtype=float)
    colunas_array = np.asarray(colunas, dtype=float)
    esperadas = max(1, base - topo + 1)
    cobertura = linhas_array.size / esperadas
    confianca = float(min(1.0, cobertura))
    motivo = "ok" if linhas_array.size >= 5 else "poucas linhas com branco"
    return DeteccaoLinha(
        linhas=linhas_array,
        colunas=colunas_array,
        mascara=mascara_selecionada,
        roi=(topo, base),
        roi_horizontal=(esquerda, direita),
        confianca=confianca,
        motivo=motivo,
    )


@dataclass(frozen=True)
class ModeloImagem:
    """Ajuste u(v) = c2*v^2 + c1*v + c0 na imagem; util para diagnostico."""

    coeficientes: tuple[float, float, float]
    residuo_px: float
    pontos_usados: int


def ajustar_na_imagem(deteccao: DeteccaoLinha, cfg: ConfigDeteccao = ConfigDeteccao()) -> ModeloImagem | None:
    """Ajuste quadratico robusto dos centroides, rejeitando outliers por residuo."""
    if deteccao.linhas.size < 5:
        return None
    y = deteccao.linhas
    x = deteccao.colunas
    manter = np.ones(y.size, dtype=bool)
    coeficientes = np.polyfit(y, x, 2)
    for _ in range(max(1, cfg.iteracoes_ajuste)):
        residuo = x - np.polyval(coeficientes, y)
        centro = np.median(residuo[manter])
        candidato = np.abs(residuo - centro) <= cfg.maximo_residuo_px
        if candidato.sum() < 5 or np.array_equal(candidato, manter):
            break
        manter = candidato
        coeficientes = np.polyfit(y[manter], x[manter], 2)
    residuo = np.abs(x[manter] - np.polyval(coeficientes, y[manter]))
    return ModeloImagem(
        coeficientes=tuple(float(valor) for valor in coeficientes),
        residuo_px=float(residuo.mean()) if residuo.size else float("inf"),
        pontos_usados=int(manter.sum()),
    )


@dataclass(frozen=True)
class GeometriaCamera:
    """Camera inclinada para baixo sobre o plano do solo.

    Sistema do veiculo: X para frente, Y para a direita, Z para cima, origem no
    centro do carrinho no plano do solo. A camera fica a `altura_m` acima do
    solo, `deslocamento_lateral_m` para a direita e `deslocamento_frontal_m`
    a frente da origem. `inclinacao_deg` e o angulo optico abaixo da horizontal.
    Intrinsecos devem vir do SDK (fx, fy, ppx, ppy) na resolucao usada.
    """

    altura_m: float
    inclinacao_deg: float
    fx: float
    fy: float
    cx: float
    cy: float
    deslocamento_lateral_m: float = 0.0
    deslocamento_frontal_m: float = 0.0

    def validar(self) -> None:
        for nome, valor in (
            ("altura_m", self.altura_m),
            ("fx", self.fx),
            ("fy", self.fy),
        ):
            if not _finito(valor) or valor <= 0:
                raise ValueError(f"{nome} deve ser positivo")
        if not 0.0 <= self.inclinacao_deg < 90.0:
            raise ValueError("inclinacao_deg deve ficar em [0, 90)")

    @property
    def eixos(self) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        self.validar()
        tau = math.radians(self.inclinacao_deg)
        # Eixos da camera expressos no sistema do veiculo (Z para cima).
        x_camera = np.array([0.0, 1.0, 0.0])
        y_camera = np.array([-math.sin(tau), 0.0, -math.cos(tau)])
        z_camera = np.array([math.cos(tau), 0.0, -math.sin(tau)])
        return x_camera, y_camera, z_camera

    @property
    def centro(self) -> np.ndarray:
        return np.array(
            [self.deslocamento_frontal_m, self.deslocamento_lateral_m, self.altura_m]
        )


def projetar_solo(
    colunas: np.ndarray,
    linhas: np.ndarray,
    geo: GeometriaCamera,
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Pixel -> ponto no plano do solo. Retorna X (frente), Y (direita) e valido."""
    geo.validar()
    u = np.asarray(colunas, dtype=float)
    v = np.asarray(linhas, dtype=float)
    if u.shape != v.shape:
        raise ValueError("colunas e linhas devem ter o mesmo tamanho")
    dx = (u - geo.cx) / geo.fx
    dy = (v - geo.cy) / geo.fy
    dz = np.ones_like(dx)
    x_axis, y_axis, z_axis = geo.eixos
    frente = dx * x_axis[0] + dy * y_axis[0] + dz * z_axis[0]
    direita = dx * x_axis[1] + dy * y_axis[1] + dz * z_axis[1]
    vertical = dx * x_axis[2] + dy * y_axis[2] + dz * z_axis[2]
    valido = vertical < -1e-6
    escala = np.where(valido, -geo.centro[2] / np.where(valido, vertical, -1.0), np.nan)
    centro = geo.centro
    x_solo = centro[0] + escala * frente
    y_solo = centro[1] + escala * direita
    return x_solo, y_solo, valido


def solo_para_pixel(x: np.ndarray, y: np.ndarray, geo: GeometriaCamera) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Ponto do plano do solo -> pixel. Usado para gerar alvos sinteticos."""
    geo.validar()
    x = np.asarray(x, dtype=float)
    y = np.asarray(y, dtype=float)
    if x.shape != y.shape:
        raise ValueError("x e y devem ter o mesmo tamanho")
    ponto = np.stack([x, y, np.zeros_like(x)], axis=-1) - geo.centro
    x_axis, y_axis, z_axis = geo.eixos
    x_camera = ponto @ x_axis
    y_camera = ponto @ y_axis
    z_camera = ponto @ z_axis
    valido = z_camera > 1e-6
    com_z = np.where(valido, z_camera, 1.0)
    u = geo.fx * x_camera / com_z + geo.cx
    v = geo.fy * y_camera / com_z + geo.cy
    return u, v, valido


@dataclass(frozen=True)
class ModeloLinha:
    """Linha no solo: Y(X) = a + b*X + c*X^2 (Y positivo para a direita)."""

    a: float
    b: float
    c: float
    x_min: float
    x_max: float
    residuo_m: float
    pontos_usados: int

    def y(self, x: float) -> float:
        return self.a + self.b * x + self.c * x * x

    def derivada(self, x: float) -> float:
        return self.b + 2.0 * self.c * x

    def segunda_derivada(self) -> float:
        return 2.0 * self.c

    def curvatura(self, x: float) -> float:
        derivada = self.derivada(x)
        return self.c * 2.0 / (1.0 + derivada * derivada) ** 1.5


def ajustar_linha_no_solo(
    x: np.ndarray,
    y: np.ndarray,
    valido: np.ndarray | None = None,
    *,
    x_minimo: float = 0.15,
    x_maximo: float = 2.5,
    maximo_residuo_m: float = 0.02,
    iteracoes: int = 3,
    minimo_pontos: int = 8,
) -> ModeloLinha | None:
    """Ajuste quadratico robusto da linha projetada no solo."""
    x = np.asarray(x, dtype=float)
    y = np.asarray(y, dtype=float)
    if x.shape != y.shape:
        raise ValueError("x e y devem ter o mesmo tamanho")
    if valido is not None:
        valido = np.asarray(valido, dtype=bool)
        if valido.shape != x.shape:
            raise ValueError("valido deve ter o mesmo tamanho de x")
        x = x[valido]
        y = y[valido]
    filtro = np.isfinite(x) & np.isfinite(y) & (x >= x_minimo) & (x <= x_maximo)
    x = x[filtro]
    y = y[filtro]
    if x.size < minimo_pontos:
        return None
    if x.max() - x.min() < 0.05:
        return None

    manter = np.ones(x.size, dtype=bool)
    coeficientes = np.polyfit(x, y, 2)
    for _ in range(max(1, iteracoes)):
        residuo = y - np.polyval(coeficientes, x)
        centro = np.median(residuo[manter])
        candidato = np.abs(residuo - centro) <= maximo_residuo_m
        if candidato.sum() < minimo_pontos or np.array_equal(candidato, manter):
            break
        manter = candidato
        coeficientes = np.polyfit(x[manter], y[manter], 2)
    residuo = np.abs(y[manter] - np.polyval(coeficientes, x[manter]))
    return ModeloLinha(
        a=float(coeficientes[2]),
        b=float(coeficientes[1]),
        c=float(coeficientes[0]),
        x_min=float(x[manter].min()),
        x_max=float(x[manter].max()),
        residuo_m=float(residuo.mean()) if residuo.size else float("inf"),
        pontos_usados=int(manter.sum()),
    )


@dataclass(frozen=True)
class ErrosSeguimento:
    """Erros em relacao a trajetoria virtual (linha deslocada para a esquerda).

    ey_m > 0: a referencia esta a direita do centro do carrinho (corrigir
    virando a direita). ephi_rad > 0: a referencia aponta para a direita.
    """

    ey_m: float
    ephi_rad: float
    curvatura: float
    preview_x_m: float
    preview_y_m: float
    preview_heading_rad: float

    def resumo(self) -> str:
        return (
            f"ey={self.ey_m:+.3f} m | ephi={math.degrees(self.ephi_rad):+.1f} deg | "
            f"kappa={self.curvatura:+.3f} 1/m | preview=({self.preview_x_m:.2f}, "
            f"{self.preview_y_m:+.3f}) m"
        )


def erros_seguimento(
    modelo: ModeloLinha,
    distancia_lateral_m: float,
    preview_m: float = 0.65,
) -> ErrosSeguimento:
    """Trajetoria virtual = linha detectada deslocada `distancia_lateral_m` a esquerda.

    O preview padrao de 0,65 m assume a camera horizontal a 0,225 m: a linha mais
    proxima visivel (ROI base 0.95) fica em ~0,63 m, entao um preview de 0,5 m
    exigiria extrapolar para fora do que a camera enxerga.
    """
    if not _finito(distancia_lateral_m) or distancia_lateral_m <= 0:
        raise ValueError("distancia_lateral_m deve ser positiva")
    if not _finito(preview_m) or preview_m <= 0:
        raise ValueError("preview_m deve ser positiva")
    # A linha esta a direita do carrinho; a referencia fica a esquerda dela.
    a = modelo.a - distancia_lateral_m
    b, c = modelo.b, modelo.c
    ey = a
    ephi = math.atan(b)
    curvatura = modelo.curvatura(0.0)
    y_preview = a + b * preview_m + c * preview_m * preview_m
    heading_preview = math.atan(b + 2.0 * c * preview_m)
    return ErrosSeguimento(
        ey_m=ey,
        ephi_rad=ephi,
        curvatura=curvatura,
        preview_x_m=preview_m,
        preview_y_m=y_preview,
        preview_heading_rad=heading_preview,
    )


@dataclass(frozen=True)
class ConfigDirecao:
    """Conversao angulo de roda -> pulso. Relacao angular NAO calibrada."""

    angulo_maximo_rad: float = math.radians(25.0)
    slew_rad_s: float = math.radians(90.0)
    morto_rad: float = math.radians(0.3)

    def validar(self) -> None:
        if not _finito(self.angulo_maximo_rad) or not 0 < self.angulo_maximo_rad <= math.pi / 2:
            raise ValueError("angulo_maximo_rad deve ficar em (0, pi/2]")
        if not _finito(self.slew_rad_s) or self.slew_rad_s <= 0:
            raise ValueError("slew_rad_s deve ser positivo")


@dataclass(frozen=True)
class ComandoDirecao:
    angulo_rad: float
    normalizado: float
    pulse_us: int
    limitado: bool

    def resumo(self) -> str:
        limite = " (LIMITADO)" if self.limitado else ""
        return f"delta={math.degrees(self.angulo_rad):+.1f} deg -> {self.pulse_us} us{limite}"


def angulo_para_pulso(angulo_rad: float, cfg: ConfigDirecao = ConfigDirecao(), anterior: float = 0.0, dt: float = 0.0) -> ComandoDirecao:
    """Converte angulo de roda (positivo = esquerda) em pulso do servo."""
    cfg.validar()
    if not _finito(angulo_rad):
        raise ValueError("angulo nao finito")
    alvo = angulo_rad
    if abs(alvo) <= cfg.morto_rad:
        alvo = 0.0
    limitado = False
    if dt > 0 and _finito(anterior):
        passo = cfg.slew_rad_s * dt
        alvo = min(max(alvo, anterior - passo), anterior + passo)
    if abs(alvo) > cfg.angulo_maximo_rad:
        alvo = math.copysign(cfg.angulo_maximo_rad, alvo)
        limitado = True
    normalizado = alvo / cfg.angulo_maximo_rad
    if normalizado >= 0:
        pulse = DIRECAO_NEUTRO_US + normalizado * (DIRECAO_ESQUERDA_US - DIRECAO_NEUTRO_US)
    else:
        pulse = DIRECAO_NEUTRO_US + normalizado * (DIRECAO_NEUTRO_US - DIRECAO_DIREITA_US)
    return ComandoDirecao(
        angulo_rad=alvo,
        normalizado=normalizado,
        pulse_us=int(round(pulse)),
        limitado=limitado,
    )


class ControladorPID:
    """PID sobre erro lateral/angular. Sinal: saida positiva vira a esquerda."""

    def __init__(self, kp: float = 1.2, kphi: float = 0.8, ki: float = 0.0, limite_integral: float = 0.5) -> None:
        if kp <= 0 or kphi < 0 or ki < 0:
            raise ValueError("ganhos devem ser positivos")
        self.kp, self.kphi, self.ki = kp, kphi, ki
        self.limite_integral = limite_integral
        self.integral = 0.0

    def reiniciar(self) -> None:
        self.integral = 0.0

    def atualizar(self, erros: ErrosSeguimento, dt: float) -> float:
        if dt < 0 or not math.isfinite(dt):
            raise ValueError("dt invalido")
        self.integral = max(
            -self.limite_integral,
            min(self.limite_integral, self.integral + erros.ey_m * dt),
        )
        # ey > 0 (referencia a direita) exige angulo negativo (direita).
        return -(self.kp * erros.ey_m + self.kphi * erros.ephi_rad + self.ki * self.integral)


class ControladorPurePursuit:
    """Curvatura geometrica ate o ponto de preview; saida positiva = esquerda."""

    def __init__(self, entreeixos_m: float = 0.20, lookahead_m: float = 0.65) -> None:
        if entreeixos_m <= 0 or lookahead_m <= 0:
            raise ValueError("entreeixos e lookahead devem ser positivos")
        self.entreeixos_m = entreeixos_m
        self.lookahead_m = lookahead_m

    def reiniciar(self) -> None:
        return None

    def atualizar(self, erros: ErrosSeguimento, dt: float = 0.0) -> float:
        dobro = erros.preview_x_m ** 2 + erros.preview_y_m ** 2
        if dobro <= 1e-9:
            return 0.0
        # Y positivo a direita: curvatura negativa para virar a direita.
        curvatura = -2.0 * erros.preview_y_m / dobro
        return math.atan(self.entreeixos_m * curvatura)


class ControladorStanley:
    """Lei de Stanley com amaciamento; saida positiva = esquerda."""

    def __init__(self, ganho: float = 1.0, amaciamento_m_s: float = 0.10, entreeixos_m: float = 0.20) -> None:
        if ganho <= 0 or amaciamento_m_s <= 0 or entreeixos_m <= 0:
            raise ValueError("parametros devem ser positivos")
        self.ganho = ganho
        self.amaciamento_m_s = amaciamento_m_s
        self.entreeixos_m = entreeixos_m

    def reiniciar(self) -> None:
        return None

    def atualizar(self, erros: ErrosSeguimento, dt: float = 0.0, velocidade_m_s: float = 0.15) -> float:
        if not _finito(velocidade_m_s) or velocidade_m_s <= 0:
            raise ValueError("velocidade_m_s deve ser positiva")
        termo = math.atan(self.ganho * erros.ey_m / (self.amaciamento_m_s + velocidade_m_s))
        return -(erros.ephi_rad + termo)


OPERANDO = "OPERANDO"
PARANDO = "PARANDO"
PARADO = "PARADO"


@dataclass(frozen=True)
class EstadoSeguranca:
    estado: str
    parar_tracao: bool
    motivo: str


class SupervisorLinha:
    """Perda de deteccao -> para a tracao; exige deteccao estavel para retomar.

    Nao existe hoje velocidade intermediaria: a unica tracao permitida fora do
    neutro e o degrau minimo de frente. Portanto "reduzir" equivale a parar.
    """

    def __init__(self, perda_max_s: float = 0.30, recuperacao_s: float = 0.50) -> None:
        if perda_max_s <= 0 or recuperacao_s <= 0:
            raise ValueError("tempos devem ser positivos")
        self.perda_max_s = perda_max_s
        self.recuperacao_s = recuperacao_s
        self._inicio_perda: float | None = None
        self._inicio_deteccao: float | None = None

    def reiniciar(self) -> None:
        self._inicio_perda = None
        self._inicio_deteccao = None

    def atualizar(self, detectado: bool, agora: float) -> EstadoSeguranca:
        if not _finito(agora):
            raise ValueError("tempo invalido")
        if detectado:
            self._inicio_perda = None
            if self._inicio_deteccao is None:
                self._inicio_deteccao = agora
            if agora - self._inicio_deteccao >= self.recuperacao_s:
                return EstadoSeguranca(OPERANDO, False, "linha estavel")
            return EstadoSeguranca(PARANDO, True, "confirmando recuperacao da linha")
        self._inicio_deteccao = None
        if self._inicio_perda is None:
            self._inicio_perda = agora
        decorrido = agora - self._inicio_perda
        if decorrido >= self.perda_max_s:
            return EstadoSeguranca(PARADO, True, "linha perdida")
        return EstadoSeguranca(PARANDO, True, "linha instavel")
