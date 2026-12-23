"""Parada do Percurso Reto: desligar o motor N pulsos Hall ANTES da meta.

Decisao do pesquisador (20/10/2026): sem re. O carro continua rolando por
inercia depois do corte (neutro + FULL OFF); o corte antecipado compensa isso.
N foi calibrado so para meta de 1 m, tracao minima, uma bateria/superficie:
recalibrar para outras metas. Nao e freio; o Hall nao mede sentido.
"""
from __future__ import annotations

ANTES_MIN, ANTES_MAX = 1, 45
ANTES_PADRAO = 22  # 1 m com neutro mantido apos o corte: N=22 deu 56..58 p de 57 (20/10/2026)


def parametro_padrao(modo="ANTES"):
    return ANTES_PADRAO


def ajustar(modo, valor, delta):
    """Aplica +/-1 pulso ao N, respeitando os limites."""
    return min(ANTES_MAX, max(ANTES_MIN, valor + delta))


def gatilho_pulsos(modo, pulsos_meta, antecipar):
    """Pulsos em que o motor deve ser desligado (nunca antes de 1 pulso)."""
    return max(1, pulsos_meta - antecipar)


def self_test():
    assert gatilho_pulsos("ANTES", 57, 30) == 27
    assert gatilho_pulsos("ANTES", 57, 45) == 12
    assert gatilho_pulsos("ANTES", 10, 45) == 1
    assert ajustar("ANTES", 1, -1) == 1 and ajustar("ANTES", 45, 1) == 45
    assert ajustar("ANTES", 22, 1) == 23 and parametro_padrao() == 22
    print("SELF-TEST OK: parada ANTES (corte N pulsos antes da meta) simulada; sem hardware")


if __name__ == "__main__":
    self_test()
