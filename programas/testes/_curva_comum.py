"""Criterio de inercia compartilhado Auto/MASTER/Programado, sem atuadores."""
ESTAVEL_S=1.
OBSERVACAO_MINIMA_S=1.2
OBSERVACAO_MAXIMA_S=4.
from _autocalibracao_movimento import TOLERANCIA_CURVA_GRAUS as TOLERANCIA_GRAUS

def inercia_estavel(janela,agora,coordenada,pulsos,estavel_s=ESTAVEL_S):
    janela.append((agora,coordenada,pulsos))
    while janela and agora-janela[0][0]>estavel_s+.15:janela.popleft()
    return (agora-janela[0][0]>=estavel_s-.10
        and max(x[1] for x in janela)-min(x[1] for x in janela)<=1.
        and max(x[2] for x in janela)==min(x[2] for x in janela))
