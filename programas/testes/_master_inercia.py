"""Tempos de estabilizacao exclusivos MASTER (75% menores, CC315414)."""
ESTAVEL_S = .25
OBSERVACAO_MINIMA_S = .30
OBSERVACAO_MAXIMA_S = 1.

def inercia_estavel(janela, agora, coordenada, pulsos):
    janela.append((agora, coordenada, pulsos))
    # Margem de amostragem proporcional a anterior; exige janela completa.
    while janela and agora-janela[0][0] > ESTAVEL_S+.0375:
        janela.popleft()
    return (agora-janela[0][0] >= ESTAVEL_S
        and max(x[1] for x in janela)-min(x[1] for x in janela) <= 1.
        and max(x[2] for x in janela) == min(x[2] for x in janela))
