"""Modelo puro do percurso misto; nao acessa GPIO, BNO, PCA ou interface."""
from __future__ import annotations

from dataclasses import dataclass
import math
import re

DIRECOES = ("VAZIO", "FRENTE", "ESQUERDA", "DIREITA")
SETAS = {"VAZIO": "＋", "FRENTE": "↑", "ESQUERDA": "←", "DIREITA": "→", "TRAS": "↓"}
ROTULOS = {"VAZIO": "VAZIO", "FRENTE": "FRENTE", "ESQUERDA": "ESQUERDA", "DIREITA": "DIREITA", "TRAS": "TRAS"}
COMANDOS = {"FRENTE": "FRENTE", "ESQUERDA": "FRENTE_ESQUERDA", "DIREITA": "FRENTE_DIREITA", "TRAS": "TRAS"}
RETAS = ('FRENTE', 'TRAS')
MAX_ETAPAS_MANUAIS = 20
TOLERANCIA_GRAUS = 3.0


def limites(direcao: str) -> tuple[int, int, int, str]:
    if direcao in RETAS:
        return 10, 2000, 10, "cm"
    if direcao in ("ESQUERDA", "DIREITA"):
        return 5, 180, 5, "°"
    return 0, 0, 0, ""


@dataclass(frozen=True)
class Etapa:
    direcao: str
    valor: int

    def validar(self, arquivo=False) -> "Etapa":
        if arquivo:
            if self.direcao not in COMANDOS:
                raise ValueError('comando deve ser FRENTE, ESQUERDA, DIREITA ou TRAS')
            if isinstance(self.valor, bool) or not isinstance(self.valor, int) or self.valor <= 0:
                raise ValueError('valor deve ser inteiro positivo')
            if self.direcao not in RETAS and self.valor > 180:
                raise ValueError('ângulo deve estar entre 1 e 180 graus')
            return self
        if self.direcao not in DIRECOES or self.direcao == "VAZIO":
            raise ValueError("etapa deve ter direcao Frente, Esquerda ou Direita")
        minimo, maximo, passo, _ = limites(self.direcao)
        if isinstance(self.valor, bool) or not isinstance(self.valor, int):
            raise ValueError("valor da etapa deve ser inteiro")
        if not minimo <= self.valor <= maximo or (self.valor - minimo) % passo:
            unidade = "centimetros" if self.direcao == "FRENTE" else "graus"
            raise ValueError(f"{unidade} fora da faixa/passos permitidos")
        return self

    @property
    def unidade(self) -> str:
        return limites(self.direcao)[3]


def pulsos_para_metros(metros: int, mm_por_pulso: float) -> int:
    if isinstance(metros, bool) or not isinstance(metros, int) or metros <= 0:
        raise ValueError("metros devem ser inteiros positivos")
    if not isinstance(mm_por_pulso, (int, float)) or not math.isfinite(mm_por_pulso) or mm_por_pulso <= 0:
        raise ValueError("mm_por_pulso deve ser positivo")
    return math.ceil(metros * 1000.0 / float(mm_por_pulso))


def normalizar_etapas(configuracao, arquivo=False) -> list[Etapa]:
    etapas: list[Etapa] = []
    for item in configuracao:
        if isinstance(item, Etapa):
            etapa = item
        else:
            direcao, valor = item
            if direcao == "VAZIO":
                continue
            etapa = Etapa(str(direcao), int(valor))
        if etapa.direcao == "VAZIO":
            continue
        etapas.append(etapa.validar(arquivo=arquivo))
    if not etapas:
        raise ValueError("configure pelo menos uma etapa")
    if not arquivo and len(etapas) > MAX_ETAPAS_MANUAIS:
        raise ValueError(f"o percurso aceita no maximo {MAX_ETAPAS_MANUAIS} etapas manuais")
    return etapas


def ler_percurso_texto(texto: str) -> list[Etapa]:
    """Formato de dados estrito, sem eval/comandos; valida todas as linhas."""
    etapas = []
    for numero, original in enumerate(texto.lstrip('\ufeff').splitlines(), 1):
        linha = original.split('#', 1)[0].strip()
        if not linha:
            continue
        campos = linha.upper().split()
        if len(campos) != 2 or not re.fullmatch(r'[0-9]+', campos[1]):
            raise ValueError(f'linha {numero}: use COMANDO VALOR, com valor inteiro positivo')
        try:
            etapas.append(Etapa(campos[0], int(campos[1])).validar(arquivo=True))
        except ValueError as exc:
            raise ValueError(f'linha {numero}: {exc}') from exc
    if not etapas:
        raise ValueError('arquivo sem instruções de percurso')
    return etapas


def diferenca_angular(atual: float, anterior: float) -> float:
    if not all(isinstance(v, (int, float)) and math.isfinite(v) and 0 <= v < 360
               for v in (atual, anterior)):
        raise ValueError("heading invalido")
    return (atual - anterior + 180.0) % 360.0 - 180.0


class RastreadorGiro:
    """Acumula heading sem descontinuidade em 0/360 e aplica o sentido pedido."""

    def __init__(self, direcao: str, heading_inicial: float):
        if direcao not in ("ESQUERDA", "DIREITA"):
            raise ValueError("rastreador exige Esquerda ou Direita")
        diferenca_angular(heading_inicial, heading_inicial)
        self.direcao = direcao
        self.anterior = float(heading_inicial)
        self.acumulado = 0.0

    def atualizar(self, heading: float) -> float:
        incremento = diferenca_angular(float(heading), self.anterior)
        if abs(incremento) > 25.0:
            raise ValueError("salto de heading maior que 25 graus")
        self.acumulado += incremento
        self.anterior = float(heading)
        return self.progresso

    @property
    def progresso(self) -> float:
        # Convencao BNO do projeto: heading cresce no giro horario/direita.
        return self.acumulado if self.direcao == "DIREITA" else -self.acumulado


class PlanoPercurso:
    def __init__(self, etapas, mm_por_pulso: float, parada_antes_pulsos: int = 22, arquivo=False):
        self.arquivo = bool(arquivo)
        self.etapas = normalizar_etapas(etapas, arquivo=arquivo)
        if isinstance(parada_antes_pulsos, bool) or not isinstance(parada_antes_pulsos, int) or parada_antes_pulsos < 0:
            raise ValueError("parada_antes_pulsos deve ser inteiro >= 0")
        self.mm_por_pulso = float(mm_por_pulso)
        pulsos_para_metros(1, self.mm_por_pulso)  # valida inclusive planos somente angulares
        self.parada_antes_pulsos = parada_antes_pulsos
        self.pulsos_retos = sum(math.ceil(e.valor * 10 / self.mm_por_pulso)
                                 for e in self.etapas if e.direcao in RETAS)

    @property
    def usa_bno(self) -> bool:
        return any(e.direcao in ("ESQUERDA", "DIREITA") for e in self.etapas)

    def meta_pulsos(self, indice: int) -> int | None:
        etapa = self.etapas[indice]
        return math.ceil(etapa.valor * 10 / self.mm_por_pulso) if etapa.direcao in RETAS else None

    def limiar_reta(self, indice: int) -> int:
        meta = self.meta_pulsos(indice)
        if meta is None:
            raise ValueError("etapa nao e reta")
        # Toda reta corta a tracao antes da meta; a GUI continua medindo a
        # inercia ate a meta real antes de avancar para a proxima etapa.
        return max(1, meta - self.parada_antes_pulsos)

    def resumo(self) -> str:
        return "  |  ".join(f"{SETAS[e.direcao]} {e.valor}{e.unidade}" for e in self.etapas)
