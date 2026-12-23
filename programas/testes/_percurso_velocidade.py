"""Velocidade escalar estimada pelos pulsos Hall, sem hardware.

O Hall do projeto nao tem sentido: pulsos contam em qualquer direcao. A
velocidade aqui e sempre >= 0 e NAO distingue frente de re. A distancia por
pulso vem da calibracao de bancada (17,756828 mm/pulso); nao substitui medida
em fita. A media de percurso inclui a aceleracao inicial.

Usado pelo Percurso Reto para registrar a velocidade real de cada corrida e,
depois, servir de referencia aos controladores de seguimento lateral.
"""
from __future__ import annotations

import math
from collections import deque

JANELA_PADRAO_S = 1.0
TIMEOUT_PADRAO_S = 0.6
MINIMO_AMOSTRAS = 2
INTERVALO_MINIMO_S = 0.05
INTERVALO_MEDIA_MINIMO_S = 0.2  # media com menos de 0,2 s nao tem significado util


def _validar_tempo(agora: float) -> float:
    if not isinstance(agora, (int, float)) or not math.isfinite(agora):
        raise ValueError("tempo invalido")
    return float(agora)


def _validar_pulsos(pulsos: int) -> int:
    if isinstance(pulsos, bool) or not isinstance(pulsos, int) or pulsos < 0:
        raise ValueError("pulsos devem ser inteiros >= 0")
    return pulsos


class Velocimetro:
    """Velocidade por janela deslizante de contagem Hall.

    `janela_s` controla o amortecimento: janela curta responde rapido e treme;
    janela longa e estavel e atrasa. `timeout_s` marca leitura vencida quando o
    chamador para de atualizar.
    """

    def __init__(
        self,
        mm_por_pulso: float,
        janela_s: float = JANELA_PADRAO_S,
        timeout_s: float = TIMEOUT_PADRAO_S,
        maximo_amostras: int = 64,
    ) -> None:
        if not isinstance(mm_por_pulso, (int, float)) or not math.isfinite(mm_por_pulso) or mm_por_pulso <= 0:
            raise ValueError("mm_por_pulso deve ser positivo")
        if not 0.05 <= janela_s <= 10.0:
            raise ValueError("janela_s deve ficar entre 0,05 e 10 s")
        if not 0.1 <= timeout_s <= 10.0:
            raise ValueError("timeout_s deve ficar entre 0,1 e 10 s")
        if maximo_amostras < 4:
            raise ValueError("maximo_amostras deve ser >= 4")
        self.mm_por_pulso = float(mm_por_pulso)
        self.janela_s = float(janela_s)
        self.timeout_s = float(timeout_s)
        self.maximo_amostras = int(maximo_amostras)
        self._historico: deque[tuple[float, int]] = deque(maxlen=self.maximo_amostras)
        self.velocidade_m_s: float | None = None
        self.velocidade_maxima_m_s = 0.0
        self.ultima_atualizacao_s: float | None = None

    def reiniciar(self, agora: float, pulsos: int = 0) -> None:
        agora = _validar_tempo(agora)
        self._historico.clear()
        self._historico.append((agora, _validar_pulsos(pulsos)))
        self.velocidade_m_s = None
        self.velocidade_maxima_m_s = 0.0
        self.ultima_atualizacao_s = agora

    def atualizar(self, pulsos: int, agora: float) -> float | None:
        """Registra a contagem no instante `agora` e devolve m/s (None se indefinido)."""
        agora = _validar_tempo(agora)
        pulsos = _validar_pulsos(pulsos)
        if self.ultima_atualizacao_s is not None and agora < self.ultima_atualizacao_s:
            raise ValueError("tempo regressivo no velocimetro")
        if self._historico and pulsos < self._historico[-1][1]:
            raise ValueError("contagem de pulsos regressiva")
        if self._historico and pulsos == self._historico[-1][1] and agora == self._historico[-1][0]:
            return self.velocidade_m_s  # mesma leitura: nao inventa tempo novo

        self._historico.append((agora, pulsos))
        self.ultima_atualizacao_s = agora
        while len(self._historico) > MINIMO_AMOSTRAS and agora - self._historico[0][0] > self.janela_s:
            self._historico.popleft()

        if len(self._historico) < MINIMO_AMOSTRAS:
            self.velocidade_m_s = None
            return None
        inicio_t, inicio_p = self._historico[0]
        decorrido = agora - inicio_t
        if decorrido < INTERVALO_MINIMO_S:
            return self.velocidade_m_s
        delta = pulsos - inicio_p
        self.velocidade_m_s = delta * self.mm_por_pulso / 1000.0 / decorrido
        self.velocidade_maxima_m_s = max(self.velocidade_maxima_m_s, self.velocidade_m_s)
        return self.velocidade_m_s

    def vencida(self, agora: float) -> bool:
        agora = _validar_tempo(agora)
        if self.ultima_atualizacao_s is None:
            return True
        return agora - self.ultima_atualizacao_s > self.timeout_s

    def media_desde(self, pulsos: int, agora: float, inicio: float) -> float | None:
        """Velocidade media escalar entre `inicio` e `agora` (inclui aceleracao).

        Devolve None quando a janela e curta demais (< 0,2 s) ou nao ha tempo.
        """
        agora = _validar_tempo(agora)
        inicio = _validar_tempo(inicio)
        pulsos = _validar_pulsos(pulsos)
        if agora - inicio < INTERVALO_MEDIA_MINIMO_S:
            return None
        return pulsos * self.mm_por_pulso / 1000.0 / (agora - inicio)

    @staticmethod
    def texto(velocidade_m_s: float | None, *, casas: int = 3) -> str:
        if velocidade_m_s is None:
            return "--- m/s"
        return f"{velocidade_m_s:.{casas}f} m/s".replace(".", ",")
