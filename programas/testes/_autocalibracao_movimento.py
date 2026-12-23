"""Cálculos puros da autocalibração supervisionada de movimento.

Não importa GPIO, I2C, Tk ou atuadores. As recomendações são internas aos
sensores Hall+BNO e não comprovam distância real, posição lateral ou raio.
"""
from __future__ import annotations

from dataclasses import asdict, dataclass
from datetime import datetime
import json
import math
import os
from pathlib import Path
import statistics


SCHEMA = 1
MODOS = ("RETA_AUTO", "PARADA", "CURVA_ESQ", "CURVA_DIR")
GANHOS_CANDIDATOS = (4, 6, 8)
GANHOS_SEQUENCIA = (4, 6, 8, 8, 6, 4)
REPETICOES_POR_GANHO = 2
REPETICOES_MINIMAS = 3
ZONA_MORTA_GRAUS = 0.7
TOLERANCIA_PARADA_PULSOS = 2
TOLERANCIA_CURVA_GRAUS = 3.0
MAX_ENSAIOS_ADAPTATIVOS = 6
# Curvas executadas depois de cada trecho reto no roteiro compacto. Os tres
# primeiros giros para um lado e os tres seguintes para o outro fazem o robo
# retornar sobre uma regiao pequena, em vez de somar seis metros em linha.
TURNOS_COMPACTOS = (
    "ESQUERDA", "ESQUERDA", "ESQUERDA",
    "DIREITA", "DIREITA", "DIREITA",
    "DIREITA", "DIREITA", "DIREITA",
    "ESQUERDA", "ESQUERDA", "ESQUERDA",
)


def lado_curva_compacta(indice_reta: int) -> str:
    """Lado do giro de 90 graus após a reta, repetindo o roteiro fechado."""
    indice = int(indice_reta)
    if indice < 0:
        raise ValueError("indice da reta nao pode ser negativo")
    return TURNOS_COMPACTOS[indice % len(TURNOS_COMPACTOS)]


def _finito(valor: float, nome: str) -> float:
    numero = float(valor)
    if not math.isfinite(numero):
        raise ValueError(f"{nome} deve ser finito")
    return numero


def percentil_nearest_rank(valores: list[float], fracao: float) -> float:
    if not valores or not 0 < fracao <= 1:
        raise ValueError("percentil inválido")
    ordenados = sorted(float(v) for v in valores)
    indice = max(0, math.ceil(fracao * len(ordenados)) - 1)
    return ordenados[indice]


def proximo_corte_reta(antecipacao_atual: int, pulsos_finais: int,
                       meta_pulsos: int) -> int:
    """Atualiza antecipacao: excesso corta antes; falta corta mais tarde."""
    atual, final, meta = map(int, (antecipacao_atual, pulsos_finais, meta_pulsos))
    if meta < 2:
        raise ValueError("meta de parada invalida")
    erro = final-meta
    passo = 0 if abs(erro) <= TOLERANCIA_PARADA_PULSOS else erro
    return max(0, min(meta-1, atual+passo))


def proximo_corte_curva(antecipacao_atual: float, angulo_final: float,
                        alvo_graus: float) -> float:
    """Atualiza graus de antecipacao usando o erro final da curva."""
    atual = _finito(antecipacao_atual, "antecipacao")
    final = _finito(angulo_final, "angulo final")
    alvo = _finito(alvo_graus, "alvo")
    erro = final-alvo
    passo = 0.0 if abs(erro) <= TOLERANCIA_CURVA_GRAUS else erro
    return round(max(0.0, min(alvo-1.0, atual+passo)), 3)


def convergiu(valores: list[float], alvo: float, tolerancia: float,
              consecutivos: int = 2) -> bool:
    if len(valores) < consecutivos:
        return False
    return all(abs(float(v)-float(alvo)) <= tolerancia
               for v in valores[-consecutivos:])


def cruzamentos_reais(erros: list[float], zona_morta: float = ZONA_MORTA_GRAUS) -> int:
    sinais: list[int] = []
    for erro in erros:
        erro = _finito(erro, "erro de rumo")
        if abs(erro) <= zona_morta:
            continue
        sinal = 1 if erro > 0 else -1
        if not sinais or sinais[-1] != sinal:
            sinais.append(sinal)
    return max(0, len(sinais) - 1)


@dataclass(frozen=True)
class EnsaioReta:
    ganho_us_grau: int
    distancia_m: int
    rms_graus: float
    p95_graus: float
    max_graus: float
    cruzamentos: int
    score: float
    amostras: int


@dataclass(frozen=True)
class EnsaioParada:
    distancia_m: int
    pulsos_corte: int
    pulsos_finais: int
    inercia_pulsos: int
    tempo_ate_estavel_s: float
    velocidade_corte_m_s: float | None


@dataclass(frozen=True)
class EnsaioCurva:
    lado: str
    alvo_graus: int
    angulo_corte_graus: float
    angulo_final_graus: float
    inercia_graus: float
    tempo_ate_estavel_s: float


def medir_reta(ganho_us_grau: int, erros: list[float], distancia_m: int = 1) -> EnsaioReta:
    if ganho_us_grau not in range(1, 13):
        raise ValueError("ganho deve estar entre 1 e 12 us/grau")
    if len(erros) < 2:
        raise ValueError("ensaio de reta precisa de ao menos duas amostras")
    if not 1 <= int(distancia_m) <= 3:
        raise ValueError("distancia de reta deve ficar entre 1 e 3 m")
    absolutos = [abs(_finito(e, "erro de rumo")) for e in erros]
    rms = math.sqrt(sum(v * v for v in absolutos) / len(absolutos))
    p95 = percentil_nearest_rank(absolutos, .95)
    maximo = max(absolutos)
    cruzamentos = cruzamentos_reais(erros)
    score = rms + .25 * p95 + .40 * cruzamentos
    return EnsaioReta(
        ganho_us_grau=int(ganho_us_grau), distancia_m=int(distancia_m),
        rms_graus=round(rms, 4),
        p95_graus=round(p95, 4), max_graus=round(maximo, 4),
        cruzamentos=cruzamentos, score=round(score, 4), amostras=len(erros))


def medir_parada(pulsos_corte: int, pulsos_finais: int, tempo_s: float,
                  velocidade_corte_m_s: float | None,
                  distancia_m: int = 1) -> EnsaioParada:
    if min(pulsos_corte, pulsos_finais) < 0 or pulsos_finais < pulsos_corte:
        raise ValueError("contagem de parada inválida")
    tempo_s = _finito(tempo_s, "tempo")
    if tempo_s < 0:
        raise ValueError("tempo negativo")
    if not 1 <= int(distancia_m) <= 3:
        raise ValueError("distancia de parada deve ficar entre 1 e 3 m")
    velocidade = None
    if velocidade_corte_m_s is not None:
        velocidade = _finito(velocidade_corte_m_s, "velocidade")
        if velocidade < 0:
            raise ValueError("velocidade negativa")
    return EnsaioParada(
        distancia_m=int(distancia_m), pulsos_corte=int(pulsos_corte),
        pulsos_finais=int(pulsos_finais),
        inercia_pulsos=int(pulsos_finais - pulsos_corte),
        tempo_ate_estavel_s=round(tempo_s, 3),
        velocidade_corte_m_s=None if velocidade is None else round(velocidade, 4))


def medir_curva(lado: str, alvo_graus: int, angulo_corte: float,
                 angulo_final: float, tempo_s: float) -> EnsaioCurva:
    lado = lado.upper()
    if lado not in ("ESQUERDA", "DIREITA"):
        raise ValueError("lado inválido")
    if not 5 <= int(alvo_graus) <= 180:
        raise ValueError("alvo angular inválido")
    corte = _finito(angulo_corte, "ângulo de corte")
    final = _finito(angulo_final, "ângulo final")
    tempo_s = _finito(tempo_s, "tempo")
    if corte < 0 or final < corte or tempo_s < 0:
        raise ValueError("medição angular inválida")
    return EnsaioCurva(
        lado=lado, alvo_graus=int(alvo_graus),
        angulo_corte_graus=round(corte, 3), angulo_final_graus=round(final, 3),
        inercia_graus=round(final - corte, 3), tempo_ate_estavel_s=round(tempo_s, 3))


class CadernoCalibracao:
    def __init__(self) -> None:
        self.retas: list[EnsaioReta] = []
        self.paradas: list[EnsaioParada] = []
        self.curvas: list[EnsaioCurva] = []

    def adicionar_reta(self, ganho: int, erros: list[float],
                       distancia_m: int = 1) -> EnsaioReta:
        ensaio = medir_reta(ganho, erros, distancia_m)
        self.retas.append(ensaio); return ensaio

    def adicionar_parada(self, corte: int, final: int, tempo_s: float,
                          velocidade: float | None,
                          distancia_m: int = 1) -> EnsaioParada:
        ensaio = medir_parada(corte, final, tempo_s, velocidade, distancia_m)
        self.paradas.append(ensaio); return ensaio

    def adicionar_curva(self, lado: str, alvo: int, corte: float,
                         final: float, tempo_s: float) -> EnsaioCurva:
        ensaio = medir_curva(lado, alvo, corte, final, tempo_s)
        self.curvas.append(ensaio); return ensaio

    def proximo_ganho(self) -> int | None:
        return GANHOS_SEQUENCIA[len(self.retas)] if len(self.retas) < len(GANHOS_SEQUENCIA) else None

    def recomendar_ganho(self) -> dict:
        distancias = {ensaio.distancia_m for ensaio in self.retas}
        if len(distancias) > 1:
            return {"status": "CONDICOES_MISTAS", "ganho_us_grau": None,
                    "motivo": "distancias diferentes na mesma serie"}
        grupos = {
            ganho: [e.score for e in self.retas if e.ganho_us_grau == ganho]
            for ganho in GANHOS_CANDIDATOS
        }
        if any(len(valores) < REPETICOES_POR_GANHO for valores in grupos.values()):
            return {"status": "INSUFICIENTE", "ganho_us_grau": None,
                    "faltam": sum(max(0, REPETICOES_POR_GANHO-len(v)) for v in grupos.values())}
        medianas = {ganho: statistics.median(valores) for ganho, valores in grupos.items()}
        escolhido = min(medianas, key=lambda ganho: (medianas[ganho], ganho))
        return {"status": "PROPOSTO", "ganho_us_grau": escolhido,
                "scores_medianos": {str(k): round(v, 4) for k, v in medianas.items()},
                "distancia_m": next(iter(distancias)), "faixa_testada_us_grau": [4, 8]}

    def recomendar_parada(self) -> dict:
        if len(self.paradas) < REPETICOES_MINIMAS:
            return {"status": "INSUFICIENTE", "pulsos": None,
                    "faltam": REPETICOES_MINIMAS-len(self.paradas)}
        distancias = {ensaio.distancia_m for ensaio in self.paradas}
        if len(distancias) > 1:
            return {"status": "CONDICOES_MISTAS", "pulsos": None,
                    "motivo": "distancias diferentes na mesma serie"}
        velocidades = [ensaio.velocidade_corte_m_s for ensaio in self.paradas]
        if any(valor is None or valor <= 0 for valor in velocidades):
            return {"status": "VELOCIDADE_INDEFINIDA", "pulsos": None}
        velocidades_validas = [float(valor) for valor in velocidades if valor is not None]
        mediana_velocidade = statistics.median(velocidades_validas)
        dispersao_relativa = ((max(velocidades_validas)-min(velocidades_validas))
                              / mediana_velocidade)
        if dispersao_relativa > .30:
            return {"status": "VELOCIDADE_INSTAVEL", "pulsos": None,
                    "velocidade_mediana_m_s": round(mediana_velocidade, 4),
                    "variacao_relativa": round(dispersao_relativa, 4)}
        valores = [e.inercia_pulsos for e in self.paradas]
        mediana = statistics.median(valores)
        dispersao = max(valores)-min(valores)
        if dispersao > max(5, mediana * .5):
            return {"status": "INSTAVEL", "pulsos": None,
                    "mediana": mediana, "min": min(valores), "max": max(valores)}
        recomendado = max(0, min(50, math.ceil(percentil_nearest_rank(valores, .8))))
        return {"status": "PROPOSTO", "pulsos": recomendado,
                "mediana": mediana, "min": min(valores), "max": max(valores),
                "distancia_m": next(iter(distancias)),
                "velocidade_mediana_m_s": round(mediana_velocidade, 4)}

    def recomendar_curva(self, lado: str, alvo: int) -> dict:
        lado = lado.upper()
        amostras = [e for e in self.curvas if e.lado == lado and e.alvo_graus == alvo]
        if len(amostras) < REPETICOES_MINIMAS:
            return {"status": "INSUFICIENTE", "graus": None,
                    "faltam": REPETICOES_MINIMAS-len(amostras)}
        valores = [e.inercia_graus for e in amostras]
        mediana = statistics.median(valores)
        dispersao = max(valores)-min(valores)
        if dispersao > 5.0:
            return {"status": "INSTAVEL", "graus": None,
                    "mediana": round(mediana, 2), "min": min(valores), "max": max(valores)}
        recomendado = max(3, min(30, math.ceil(percentil_nearest_rank(valores, .8))))
        return {"status": "PROPOSTO", "graus": recomendado,
                "mediana": round(mediana, 2), "min": min(valores), "max": max(valores)}

    def payload(self, *, aprovado: bool, observacao: str = "") -> dict:
        curvas: dict[str, dict] = {}
        for ensaio in self.curvas:
            chave = f"{ensaio.lado.lower()}_{ensaio.alvo_graus}"
            curvas[chave] = self.recomendar_curva(ensaio.lado, ensaio.alvo_graus)
        ganho = self.recomendar_ganho()
        parada = self.recomendar_parada()
        curvas_propostas = [valor for valor in curvas.values()
                            if valor.get("status") == "PROPOSTO"]
        lados = {ensaio.lado for ensaio in self.curvas
                 if curvas.get(f"{ensaio.lado.lower()}_{ensaio.alvo_graus}", {}).get("status") == "PROPOSTO"}
        completo = (ganho.get("status") == "PROPOSTO"
                    and parada.get("status") == "PROPOSTO"
                    and lados == {"ESQUERDA", "DIREITA"}
                    and len(curvas_propostas) == len(curvas))
        if not aprovado:
            status = "PROPOSTO"
        else:
            status = "APROVADO" if completo else "APROVADO_PARCIAL"
        return {
            "schema": SCHEMA,
            "salvo_em": datetime.now().astimezone().isoformat(timespec="seconds"),
            "status": status,
            "escopo": "calibracao interna Hall+BNO; nao valida distancia real/desvio lateral",
            "recomendacoes": {
                "ganho_auto_reta": ganho,
                "parada_reta": parada,
                "curvas": curvas,
            },
            "ensaios": {
                "retas": [asdict(e) for e in self.retas],
                "paradas": [asdict(e) for e in self.paradas],
                "curvas": [asdict(e) for e in self.curvas],
            },
            "observacao": observacao,
        }


def salvar_atomico(caminho: Path, payload: dict) -> None:
    caminho = Path(caminho)
    caminho.parent.mkdir(parents=True, exist_ok=True)
    temporario = caminho.with_name(caminho.name + ".tmp")
    try:
        with temporario.open("w", encoding="utf-8", newline="\n") as arquivo:
            json.dump(payload, arquivo, ensure_ascii=False, indent=2, sort_keys=True)
            arquivo.write("\n"); arquivo.flush(); os.fsync(arquivo.fileno())
        os.replace(temporario, caminho)
    finally:
        if temporario.exists():
            temporario.unlink(missing_ok=True)


def salvar_versionado(caminho_atual: Path, payload: dict) -> Path:
    """Preserva cada aprovacao e atualiza a copia corrente atomicamente."""
    caminho_atual = Path(caminho_atual)
    pasta_historico = caminho_atual.with_name("calibracoes_movimento")
    carimbo = datetime.now().astimezone().strftime("%Y%m%d_%H%M%S_%f")
    historico = pasta_historico / f"calibracao_movimento_{carimbo}.json"
    salvar_atomico(historico, payload)
    salvar_atomico(caminho_atual, payload)
    return historico


def _banco_ajustes(caminho: Path) -> dict:
    if not Path(caminho).exists():
        return {"schema": 1, "status": "EXPERIMENTAL", "perfis": {}}
    banco = json.loads(Path(caminho).read_text(encoding="utf-8"))
    if (not isinstance(banco, dict) or banco.get("schema") != 1
            or banco.get("status") != "EXPERIMENTAL"
            or not isinstance(banco.get("perfis"), dict)):
        raise ValueError("arquivo de ajustes experimentais invalido")
    return banco


def _condicoes_ajustes(distancia_m: int, angulo_graus: int, mm_por_pulso: float) -> tuple[str, dict]:
    if type(distancia_m) is not int or not 1 <= distancia_m <= 3:
        raise ValueError("distancia experimental invalida")
    if type(angulo_graus) is not int or not 30 <= angulo_graus <= 90:
        raise ValueError("angulo experimental invalido")
    escala = _finito(mm_por_pulso, "escala Hall")
    if escala <= 0:
        raise ValueError("escala Hall invalida")
    condicoes = dict(distancia_m=distancia_m, angulo_graus=angulo_graus, mm_por_pulso=escala)
    return json.dumps(condicoes, sort_keys=True), condicoes


def _validar_cortes(ajuste: dict, condicoes: dict) -> dict:
    if not isinstance(ajuste, dict) or ajuste.get("condicoes") != condicoes:
        raise ValueError("condicoes dos ajustes nao correspondem ao ensaio")
    reta = ajuste.get("corte_reta_pulsos")
    limite = math.ceil(condicoes["distancia_m"] * 1000 / condicoes["mm_por_pulso"]) - 1
    if type(reta) is not int or not 0 <= reta <= limite:
        raise ValueError("corte experimental de reta invalido")
    curvas = ajuste.get("corte_curva")
    if not isinstance(curvas, dict) or set(curvas) != {"ESQUERDA", "DIREITA"}:
        raise ValueError("cortes experimentais de curvas invalidos")
    for valor in curvas.values():
        if isinstance(valor, bool) or not isinstance(valor, (int, float)):
            raise ValueError("corte angular invalido")
        if not 0 <= _finito(valor, "corte angular") <= condicoes["angulo_graus"] - 1:
            raise ValueError("corte angular fora da faixa")
    return ajuste


def carregar_ajustes_experimentais(caminho: Path, distancia_m: int,
                                  angulo_graus: int, mm_por_pulso: float) -> dict | None:
    chave, condicoes = _condicoes_ajustes(distancia_m, angulo_graus, mm_por_pulso)
    ajuste = _banco_ajustes(caminho)["perfis"].get(chave)
    return None if ajuste is None else _validar_cortes(ajuste, condicoes)


def salvar_ajustes_experimentais(caminho: Path, distancia_m: int, angulo_graus: int,
                                mm_por_pulso: float, corte_reta_pulsos: int,
                                corte_curva: dict, sessao_origem: str, *, parametros_aprendidos=None) -> dict:
    chave, condicoes = _condicoes_ajustes(distancia_m, angulo_graus, mm_por_pulso)
    ajuste = _validar_cortes({
        "condicoes": condicoes,
        "corte_reta_pulsos": corte_reta_pulsos,
        "corte_curva": dict(corte_curva),
        "sessao_origem": str(sessao_origem),
        "atualizado_em": datetime.now().astimezone().isoformat(timespec="seconds"),
    }, condicoes)
    banco = _banco_ajustes(caminho)
    if parametros_aprendidos is not None:
        ajuste['parametros_aprendidos'] = sorted(set(parametros_aprendidos))
    banco["perfis"][chave] = ajuste
    salvar_atomico(caminho, banco)
    return ajuste
