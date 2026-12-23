"""Faixa pelo ponto de fuga, com Canny + Hough, usando os dois lados.

Portado de robocar-2026/robot/vision.py (detectar_borda_direita), que por sua
vez veio do simulador. Diferencas de proposito:

- aqui as distancias sao em METROS, nao em centimetros como no original, para
  casar com o resto do SignUrbNav;
- a entrada e RGB, como sai da RealSense neste projeto, e nao BGR do OpenCV;
- os parametros vem num dataclass em vez do cfg inteiro do config.yaml;
- o original so olhava a borda direita. Aqui os dois lados sao separados pelo
  SINAL de k, e quando os dois aparecem o alvo passa a ser o meio da rua.

A matematica e a mesma: cada segmento de reta branca e extrapolado ate o
horizonte, o ponto de fuga da o angulo psi e a inclinacao do segmento da a
distancia lateral d. Diferente do seguidor de borda deste projeto, nada aqui
supoe que a faixa corre de cima para baixo na imagem.

Por que o sinal de k basta para saber o lado: d e proporcional a k, entao
k > 0 <=> d > 0 <=> a linha esta a direita do carro. Vale com o carro torto,
porque toda reta paralela a rua converge para o mesmo ponto de fuga.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import cv2
import numpy as np


@dataclass(frozen=True)
class MontagemFrontal:
    """Camera olhando para frente, levemente caida."""
    altura_m: float
    inclinacao_deg: float
    fx: float
    fy: float
    cx: float
    cy: float

    def validar(self) -> None:
        if not (self.altura_m > 0 and math.isfinite(self.altura_m)):
            raise ValueError("altura_m deve ser positiva")
        if not 0.0 <= self.inclinacao_deg < 90.0:
            raise ValueError("inclinacao_deg deve ficar em [0, 90)")
        if not (self.fx > 0 and self.fy > 0):
            raise ValueError("fx e fy devem ser positivos")


@dataclass(frozen=True)
class ParametrosBorda:
    """Padroes do config.yaml do simulador, em metros, com dois acrescimos.

    d_minimo_m existe porque aresta quase vertical no fundo da cena (pe de
    mesa, quina de parede) produz k minusculo, logo d minusculo, e sequestrava
    o agrupamento que ancora na linha mais proxima.

    d_max_m subiu de 0,60 para 0,90 para caber a rua de 100 cm do regulamento
    com os dois lados visiveis mesmo com o carro deslocado.

    minimo_segmentos e ajustavel na tela. Com 1, basta um pedaco de fita na
    cena: e o que o MASTER precisa para reencontrar o meio da rua logo depois
    de uma curva programada, quando ainda nao ha nada sendo rastreado. Os
    filtros de d_minimo_m, d_max_m e psi_max_deg seguem valendo e sao a unica
    defesa contra ruido quando esse minimo esta em 1.
    """
    limiar_branco: int = 180
    margem_horizonte_px: int = 15
    d_minimo_m: float = 0.05
    d_max_m: float = 0.90
    psi_max_deg: float = 35.0
    agrupamento_m: float = 0.04
    largura_minima_m: float = 0.30
    largura_maxima_m: float = 1.50
    hough_limiar: int = 30
    hough_comprimento_min: int = 30
    hough_vao_max: int = 10
    minimo_segmentos: int = 1
    # Com False, um quadro em que so a linha da esquerda aparece nao autoriza
    # tracao. A deteccao continua igual; quem recusa e o portao_faixa.
    aceitar_so_esquerda: bool = True


@dataclass(frozen=True)
class LadoDetectado:
    """Um lado da rua. d_m tem SINAL: positivo a direita, negativo a esquerda."""
    psi_rad: float
    d_m: float
    segmentos: list[tuple[int, int, int, int]]
    candidatos: int


@dataclass(frozen=True)
class FaixaDetectada:
    """O que o controle usa.

    erro_lateral_m e positivo quando o carro esta longe demais da linha da
    direita, ou seja, quando ele precisa ir para a direita. Mesmo sentido do
    antigo (d - d_alvo), entao a lei de Stanley nao muda de sinal.
    """
    psi_rad: float
    erro_lateral_m: float
    modo: str                      # "centro", "direita" ou "esquerda"
    direita: LadoDetectado | None
    esquerda: LadoDetectado | None
    largura_m: float | None

    @property
    def segmentos(self) -> list[tuple[int, int, int, int]]:
        saida = []
        for lado in (self.direita, self.esquerda):
            if lado is not None:
                saida.extend(lado.segmentos)
        return saida

    @property
    def candidatos(self) -> int:
        return sum(l.candidatos for l in (self.direita, self.esquerda) if l is not None)


@dataclass(frozen=True)
class BordaDetectada:
    """Compatibilidade: so a borda direita, como no porte original."""
    psi_rad: float
    d_m: float
    segmentos: list[tuple[int, int, int, int]]
    candidatos: int


def horizonte_px(m: MontagemFrontal) -> float:
    """Linha da imagem onde fica o horizonte, pela inclinacao."""
    return m.cy - m.fy * math.tan(math.radians(m.inclinacao_deg))


def distancia_chao_m(v: float, m: MontagemFrontal) -> float | None:
    """Distancia a frente do ponto que aparece na linha v da imagem."""
    beta = math.radians(m.inclinacao_deg) + math.atan((v - m.cy) / m.fy)
    if beta <= 1e-6:
        return None
    return m.altura_m / math.tan(beta)


def ponto_no_chao_m(u: float, v: float, m: MontagemFrontal) -> tuple[float, float] | None:
    """Pixel -> (frente, direita) em metros a partir da camera."""
    xn, yn = (u - m.cx) / m.fx, (v - m.cy) / m.fy
    co, s = math.cos(math.radians(m.inclinacao_deg)), math.sin(math.radians(m.inclinacao_deg))
    desce = yn * co + s
    if desce <= 1e-6:
        return None
    t = m.altura_m / desce
    return t * (co - yn * s), t * xn


def segmentos_brancos(imagem_rgb: np.ndarray, m: MontagemFrontal,
                      p: ParametrosBorda = ParametrosBorda()) -> list[list[int]]:
    """Segmentos de reta das marcacoes brancas abaixo do horizonte."""
    cinza = cv2.cvtColor(imagem_rgb, cv2.COLOR_RGB2GRAY)
    _, branco = cv2.threshold(cinza, p.limiar_branco, 255, cv2.THRESH_BINARY)
    corte = max(0, int(horizonte_px(m)) + p.margem_horizonte_px)
    branco[:corte] = 0
    bordas = cv2.Canny(branco, 50, 150)
    segmentos = cv2.HoughLinesP(
        bordas, 1, np.pi / 180, threshold=p.hough_limiar,
        minLineLength=p.hough_comprimento_min, maxLineGap=p.hough_vao_max,
    )
    return [] if segmentos is None else segmentos.reshape(-1, 4).tolist()


def _candidatos(imagem_rgb: np.ndarray, m: MontagemFrontal, p: ParametrosBorda):
    """Separa os segmentos plausiveis em (direita, esquerda) pelo sinal de k."""
    hor = horizonte_px(m)
    cos_incl = math.cos(math.radians(m.inclinacao_deg))
    direita, esquerda = [], []
    for u1, v1, u2, v2 in segmentos_brancos(imagem_rgb, m, p):
        if v1 == v2:
            continue
        k = (u2 - u1) / (v2 - v1)   # > 0 desce para a direita, logo d > 0
        if k == 0.0:
            continue
        u_fuga = u1 + k * (hor - v1)
        psi = math.atan((u_fuga - m.cx) * cos_incl / m.fx)
        d = m.altura_m * (k * m.fy / m.fx) / cos_incl
        if abs(psi) >= math.radians(p.psi_max_deg):
            continue
        if not p.d_minimo_m <= abs(d) <= p.d_max_m:
            continue
        alvo = direita if d > 0 else esquerda
        alvo.append((psi, d, math.hypot(u2 - u1, v2 - v1), (u1, v1, u2, v2)))
    return direita, esquerda


def _lado(candidatos: list, p: ParametrosBorda) -> LadoDetectado | None:
    """Ancora na linha mais proxima do carro; o resto entra por media.

    Ancorar no mais proximo e o que descarta sozinho a linha mais externa
    quando duas aparecem do mesmo lado: a de dentro e a borda da faixa.
    """
    if not candidatos:
        return None
    perto = min(abs(c[1]) for c in candidatos)
    grupo = [c for c in candidatos if abs(c[1]) < perto + p.agrupamento_m]
    pesos = np.array([c[2] for c in grupo], dtype=float)
    return LadoDetectado(
        psi_rad=float(np.average([c[0] for c in grupo], weights=pesos)),
        d_m=float(np.average([c[1] for c in grupo], weights=pesos)),
        segmentos=[c[3] for c in grupo],
        candidatos=len(candidatos),
    )


def detectar_faixa(imagem_rgb: np.ndarray, m: MontagemFrontal,
                   p: ParametrosBorda = ParametrosBorda(),
                   d_alvo_m: float = 0.20) -> FaixaDetectada | None:
    """Os dois lados da rua. Com os dois, o alvo e o meio e d_alvo nao entra."""
    m.validar()
    cand_dir, cand_esq = _candidatos(imagem_rgb, m, p)
    direita, esquerda = _lado(cand_dir, p), _lado(cand_esq, p)

    if direita is not None and esquerda is not None:
        largura = direita.d_m - esquerda.d_m          # d_esq e negativo
        if p.largura_minima_m <= largura <= p.largura_maxima_m:
            peso_d = sum(math.hypot(s[2] - s[0], s[3] - s[1]) for s in direita.segmentos)
            peso_e = sum(math.hypot(s[2] - s[0], s[3] - s[1]) for s in esquerda.segmentos)
            total = peso_d + peso_e
            psi = ((direita.psi_rad * peso_d + esquerda.psi_rad * peso_e) / total
                   if total > 0 else direita.psi_rad)
            # Zero quando as duas distancias sao iguais, ou seja, no meio.
            return FaixaDetectada(psi, (direita.d_m + esquerda.d_m) / 2.0,
                                  "centro", direita, esquerda, largura)
        # Largura implausivel: nao da para confiar no par, cai para um lado so.

    if direita is not None:
        return FaixaDetectada(direita.psi_rad, direita.d_m - d_alvo_m,
                              "direita", direita, None, None)
    if esquerda is not None:
        # Mantem |d_esq| em d_alvo. Longe demais da esquerda = erro negativo.
        return FaixaDetectada(esquerda.psi_rad, d_alvo_m + esquerda.d_m,
                              "esquerda", None, esquerda, None)
    return None


def detectar_borda_direita(imagem_rgb: np.ndarray, m: MontagemFrontal,
                           p: ParametrosBorda = ParametrosBorda()) -> BordaDetectada | None:
    """So a borda direita, como no porte original."""
    m.validar()
    lado = _lado(_candidatos(imagem_rgb, m, p)[0], p)
    if lado is None:
        return None
    return BordaDetectada(lado.psi_rad, lado.d_m, lado.segmentos, lado.candidatos)


def esterco_faixa_rad(psi_rad: float, erro_lateral_m: float,
                      velocidade_m_s: float = 0.15, k_psi: float = 1.0,
                      k_d: float = 2.0, v_suave_m_s: float = 0.10) -> float:
    """Stanley na forma do decision.py do robocar-2026, com o erro ja pronto."""
    return -(k_psi * psi_rad
             + math.atan2(k_d * erro_lateral_m, velocidade_m_s + v_suave_m_s))


def esterco_fuga_rad(psi_rad: float, d_m: float, d_alvo_m: float = 0.20,
                     velocidade_m_s: float = 0.15, k_psi: float = 1.0,
                     k_d: float = 2.0, v_suave_m_s: float = 0.10) -> float:
    """Mesma lei, na forma antiga de uma borda so."""
    return esterco_faixa_rad(psi_rad, d_m - d_alvo_m, velocidade_m_s,
                             k_psi, k_d, v_suave_m_s)


# Minimos para deixar o carrinho andar. Diferente da confianca por fileiras,
# aqui o criterio e geometrico: precisa de segmentos de reta concordantes a
# uma distancia plausivel, o que ruido de teto e arquibancada nao produz.
MINIMO_SEGMENTOS = 2          # usado so pelo portao_borda antigo
D_MINIMO_M = 0.05
IDADE_MAXIMA_S = 0.40


def portao_faixa(faixa: FaixaDetectada | None, idade_s: float,
                 p: ParametrosBorda = ParametrosBorda()) -> tuple[bool, str]:
    """Funcao pura: a percepcao autoriza tracao? Devolve (pode, motivo)."""
    if faixa is None:
        return False, "sem faixa detectada"
    if faixa.modo == "esquerda" and not p.aceitar_so_esquerda:
        return False, "so a linha da esquerda, desativada"
    if not math.isfinite(idade_s) or idade_s < 0 or idade_s > IDADE_MAXIMA_S:
        return False, "quadro atrasado"
    if len(faixa.segmentos) < max(1, p.minimo_segmentos):
        return False, (f"so {len(faixa.segmentos)} segmento, "
                       f"o minimo da tela e {p.minimo_segmentos}")
    if not math.isfinite(faixa.psi_rad) or abs(faixa.psi_rad) >= math.radians(p.psi_max_deg):
        return False, "psi fora da faixa plausivel"
    if not math.isfinite(faixa.erro_lateral_m) or abs(faixa.erro_lateral_m) > p.d_max_m:
        return False, "erro lateral fora da faixa plausivel"
    for lado in (faixa.direita, faixa.esquerda):
        if lado is not None and not p.d_minimo_m <= abs(lado.d_m) <= p.d_max_m:
            return False, f"linha a {lado.d_m * 100:.0f} cm, fora do plausivel"
    if faixa.modo == "centro":
        if faixa.largura_m is None or not (p.largura_minima_m <= faixa.largura_m
                                           <= p.largura_maxima_m):
            return False, "largura de rua implausivel"
    return True, f"faixa valida ({faixa.modo})"


def portao_borda(borda: BordaDetectada | None, idade_s: float,
                 p: ParametrosBorda = ParametrosBorda()) -> tuple[bool, str]:
    """Versao antiga, de uma borda so."""
    if borda is None:
        return False, "sem borda detectada"
    if not math.isfinite(idade_s) or idade_s < 0 or idade_s > IDADE_MAXIMA_S:
        return False, "quadro atrasado"
    if len(borda.segmentos) < MINIMO_SEGMENTOS:
        return False, f"so {len(borda.segmentos)} segmento concordante"
    if not math.isfinite(borda.d_m) or not D_MINIMO_M <= borda.d_m <= p.d_max_m:
        return False, f"d fora da faixa plausivel: {borda.d_m * 100:.0f} cm"
    if not math.isfinite(borda.psi_rad) or abs(borda.psi_rad) >= math.radians(p.psi_max_deg):
        return False, "psi fora da faixa plausivel"
    return True, "borda valida"


VERDE = (0, 255, 0)
LARANJA = (255, 160, 0)


def desenhar(imagem_rgb: np.ndarray, m: MontagemFrontal,
             faixa: FaixaDetectada | None,
             p: ParametrosBorda = ParametrosBorda()) -> np.ndarray:
    """Copia anotada: horizonte, todo segmento branco e os dois lados."""
    vis = imagem_rgb.copy()
    altura, largura = vis.shape[:2]
    corte = int(horizonte_px(m)) + p.margem_horizonte_px
    if 0 <= corte < altura:
        vis[max(0, corte - 1):corte + 1, :] = (255, 200, 0)
        # Escurece de leve so para marcar o que foi ignorado. Escuro demais
        # vira uma tarja preta e o pesquisador perde a referencia da cena.
        vis[:max(0, corte), :] = (vis[:max(0, corte), :] * 0.78).astype(vis.dtype)
    for u1, v1, u2, v2 in segmentos_brancos(imagem_rgb, m, p):
        cv2.line(vis, (u1, v1), (u2, v2), (90, 90, 255), 1)
    if faixa is None:
        return vis
    for lado, cor in ((faixa.direita, VERDE), (faixa.esquerda, LARANJA)):
        if lado is None:
            continue
        for u1, v1, u2, v2 in lado.segmentos:
            cv2.line(vis, (u1, v1), (u2, v2), cor, 3)
    # ponto de fuga do resultado final, na linha do horizonte
    u_fuga = m.cx + m.fx * math.tan(faixa.psi_rad) / max(1e-6, math.cos(
        math.radians(m.inclinacao_deg)))
    u, v = int(round(u_fuga)), int(round(horizonte_px(m)))
    if 0 <= u < largura and 0 <= v < altura:
        cv2.drawMarker(vis, (u, v), (255, 80, 80), cv2.MARKER_CROSS, 18, 2)
    # No modo centro, marca na base onde esta o meio da rua e onde esta o carro
    if faixa.modo == "centro" and faixa.largura_m:
        base = altura - 6
        meio = pixel_do_chao_m(1.0, (faixa.direita.d_m + faixa.esquerda.d_m) / 2.0, m)
        if meio is not None and 0 <= int(meio[0]) < largura:
            cv2.drawMarker(vis, (int(meio[0]), base), LARANJA, cv2.MARKER_TRIANGLE_UP, 16, 2)
        carro = pixel_do_chao_m(1.0, 0.0, m)
        if carro is not None and 0 <= int(carro[0]) < largura:
            cv2.drawMarker(vis, (int(carro[0]), base), (255, 255, 255),
                           cv2.MARKER_TRIANGLE_UP, 16, 2)
    return vis


def pixel_do_chao_m(X: float, Y: float, m: MontagemFrontal) -> tuple[float, float] | None:
    """Inverso de ponto_no_chao_m: (frente, direita) em metros -> pixel (u, v)."""
    co, s = math.cos(math.radians(m.inclinacao_deg)), math.sin(math.radians(m.inclinacao_deg))
    zc = co * X + s * m.altura_m
    if zc <= 1e-6:
        return None
    return (m.cx + m.fx * Y / zc,
            m.cy + m.fy * (-s * X + co * m.altura_m) / zc)
