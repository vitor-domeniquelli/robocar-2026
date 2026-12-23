"""Maquina MASTER pura. Nao importa camera, Hailo ou atuadores."""
from __future__ import annotations

from dataclasses import asdict, dataclass, field
from collections import deque
from _curva_comum import TOLERANCIA_GRAUS
from _master_inercia import inercia_estavel, OBSERVACAO_MINIMA_S, OBSERVACAO_MAXIMA_S
import json
import math
from pathlib import Path

from _percurso_programado import RastreadorGiro
from _percurso_rumo import HeadingHold

ACOES_PLACA = ("IGNORAR", "ESQUERDA", "DIREITA", "FRENTE",
               "PROIBIDO_ESQUERDA", "PROIBIDO_DIREITA", "PROIBIDO_FRENTE")
ACOES_FAROL = ("IGNORAR", "VERDE", "AMARELO", "VERMELHO")
MOVENDO = {"ANDANDO", "AVANCO", "CURVA", "SAIDA"}
CONTAGEM_MANOBRA_S = .05
# MODO COMPETICAO: unico prazo da maquina de estados que continua encerrando.
COMPETICAO_SEM_FAIXA_S = 10.


@dataclass
class ConfigMaster:
    seguir_borda: bool = False
    confirmar_frames: int = 3
    sumir_frames: int = 20
    confianca: float = .60
    confiancas_classes: dict = field(default_factory=dict)
    areas_minimas_classes: dict = field(default_factory=dict)
    larguras_minimas_classes: dict = field(default_factory=dict)
    avanco_esquerda_m: float = .20
    avanco_direita_m: float = .10
    avanco_frente_m: float = .40
    angulo_esquerda: float = 90.
    angulo_direita: float = 90.
    esterco_esquerda_us: int = 1932
    esterco_direita_us: int = 1054
    antecipacao_esquerda: float = 0.
    antecipacao_direita: float = 0.
    trim_us: int = 0
    ganho_reta: float = 6.
    bno_retas: bool = True
    mm_por_pulso: float = 17.756828042029266
    saida_m: float = .15
    rearmar_m: float = .40
    timeout_curva_s: float = 12.
    timeout_borda_s: float = 2.
    timeout_visao_s: float = .80
    timeout_hall_s: float = 3.
    tempo_max_s: float = 180.
    distancia_max_m: float = 30.
    semaforos_percurso: bool = False
    teste_e_semaforo: bool = True
    teste_d_semaforo: bool = True
    operacao_semaforo: bool = True
    parar_sinalizacao: bool = True
    validar_tolerancia_curva: bool = True
    modo_competicao: bool = False
    proibido_esquerda: str = "PARAR"
    proibido_direita: str = "PARAR"
    proibido_frente: str = "PARAR"

    def validar(self):
        if type(self.larguras_minimas_classes) is not dict:
            raise ValueError('Larguras por classe: objeto esperado')
        for papel, modelos in self.larguras_minimas_classes.items():
            if papel not in ('placas','farol') or type(modelos) is not dict:
                raise ValueError('Papel de largura invalido')
            for modelo, classes in modelos.items():
                if not isinstance(modelo,str) or len(modelo)!=64 or any(c not in '0123456789abcdef' for c in modelo) or type(classes) is not dict:
                    raise ValueError('Modelo de largura invalido')
                for idx, valor in classes.items():
                    if not isinstance(idx,str) or not idx.isdecimal() or str(int(idx))!=idx or type(valor) not in (int,float) or not math.isfinite(valor) or not 0<=valor<=640:
                        raise ValueError('Largura minima invalida: use 0..640 px por ID')
        if type(self.areas_minimas_classes) is not dict:
            raise ValueError('Areas por classe: objeto esperado')
        for papel, modelos in self.areas_minimas_classes.items():
            if papel not in ('placas', 'farol') or type(modelos) is not dict:
                raise ValueError('Papel de area invalido')
            for modelo, classes in modelos.items():
                if not isinstance(modelo,str) or len(modelo)!=64 or any(c not in '0123456789abcdef' for c in modelo) or type(classes) is not dict:
                    raise ValueError('Modelo de area invalido')
                for idx, valor in classes.items():
                    if not isinstance(idx,str) or not idx.isdecimal() or str(int(idx))!=idx or type(valor) not in (int,float) or not math.isfinite(valor) or not 0<=valor<=100:
                        raise ValueError('Area minima invalida: use 0..100% por ID')
        if type(self.confiancas_classes) is not dict:
            raise ValueError('Confiancas por classe: objeto esperado')
        for papel, modelos in self.confiancas_classes.items():
            if papel not in ('placas', 'farol') or type(modelos) is not dict:
                raise ValueError('Papel de confianca invalido')
            for modelo, classes in modelos.items():
                if not isinstance(modelo,str) or len(modelo)!=64 or any(c not in '0123456789abcdef' for c in modelo) or type(classes) is not dict:
                    raise ValueError('Modelo de confianca invalido')
                for idx, valor in classes.items():
                    if not isinstance(idx,str) or not idx.isdecimal() or str(int(idx))!=idx or type(valor) not in (int,float) or not math.isfinite(valor) or not .05<=valor<=1:
                        raise ValueError('Confianca individual invalida: use 0,05..1 por ID')
        for nome, valor in asdict(self).items():
            if isinstance(valor, (int, float)) and not isinstance(valor, bool):
                if not math.isfinite(valor):
                    raise ValueError(f"{nome}: valor nao finito")
        for nome in ("seguir_borda", "semaforos_percurso", "teste_e_semaforo", "teste_d_semaforo", "operacao_semaforo", "parar_sinalizacao", "validar_tolerancia_curva", "bno_retas", "modo_competicao"):
            if type(getattr(self, nome)) is not bool:
                raise ValueError(f"{nome}: use verdadeiro/falso")
        for nome in ("confirmar_frames", "sumir_frames"):
            v = getattr(self, nome)
            if type(v) is not int or not 2 <= v <= 60:
                raise ValueError(f"{nome}: inteiro de 2 a 60")
        if not .05 <= self.confianca <= 1:
            raise ValueError("Confianca fora de .05..1")
        for lado in ("esquerda", "direita"):
            alvo = getattr(self, "angulo_" + lado)
            ante = getattr(self, "antecipacao_" + lado)
            if not 5 <= alvo <= 180 or not 0 <= ante < alvo:
                raise ValueError("Angulo/antecipacao de curva invalidos")
        if type(self.esterco_esquerda_us) is not int or not 1500 < self.esterco_esquerda_us <= 1932:
            raise ValueError("Esterco esquerdo comum: 1501..1932 us")
        if type(self.esterco_direita_us) is not int or not 1054 <= self.esterco_direita_us < 1500:
            raise ValueError("Esterco direito comum: 1054..1499 us")
        if not -60 <= self.trim_us <= 60 or not 1 <= self.ganho_reta <= 12:
            raise ValueError("Trim/ganho de reta invalidos")
        for nome in ("avanco_esquerda_m", "avanco_direita_m", "avanco_frente_m", "saida_m"):
            if not 0 <= getattr(self, nome) <= 3:
                raise ValueError(f"{nome}: 0..3 metros")
        for nome in ("rearmar_m", "mm_por_pulso", "timeout_curva_s", "timeout_borda_s",
                     "timeout_visao_s", "timeout_hall_s", "tempo_max_s", "distancia_max_m"):
            if not 0 < getattr(self, nome) <= 600:
                raise ValueError(f"{nome}: deve ser positivo, ate 600")
        if self.timeout_visao_s > 2 or self.timeout_curva_s > 30:
            raise ValueError("Timeout visao <=2s; curva <=30s")
        for lado in ("esquerda", "direita", "frente"):
            escolha = getattr(self, "proibido_" + lado)
            if escolha not in {"PARAR", "ESQUERDA", "DIREITA", "FRENTE"} - {lado.upper()}:
                raise ValueError("Alternativa de proibicao invalida")
        return self

    def limites_largura(self, papel, chave):
        larguras=self.larguras_minimas_classes.get(papel,{}).get(chave,{})
        antigas=self.areas_minimas_classes.get(papel,{}).get(chave,{})
        if any(v>0 and idx not in larguras for idx,v in antigas.items()):
            raise ValueError('Filtro antigo em area: configure a largura em Classes e clique APLICAR')
        return larguras


def salvar_config(caminho, conteudo):
    destino = Path(caminho)
    temporario = destino.with_suffix(destino.suffix + ".tmp")
    temporario.write_text(json.dumps(conteudo, ensure_ascii=False, indent=2), encoding="utf-8")
    temporario.replace(destino)


@dataclass(frozen=True)
class Placa:
    acao: str
    caixa: tuple[float, float, float, float]  # normalizada 0..1


@dataclass(frozen=True)
class Observacao:
    sequencia: int
    instante: float  # captura monotonic, nao conclusao da inferencia
    placas: tuple[Placa, ...] = ()
    farol: str | None = None
    farol_avaliado: bool = False


def mesma_placa(a: Placa, b: Placa):
    if a.acao != b.acao:
        return False
    ax = (a.caixa[0] + a.caixa[2]) / 2
    ay = (a.caixa[1] + a.caixa[3]) / 2
    bx = (b.caixa[0] + b.caixa[2]) / 2
    by = (b.caixa[1] + b.caixa[3]) / 2
    return math.hypot(ax - bx, ay - by) <= .25


class MissaoMaster:
    def __init__(self, cfg: ConfigMaster, registrar=lambda *a, **k: None, *, teste_lado=None):
        if teste_lado not in (None, 'ESQUERDA', 'DIREITA'):
            raise ValueError('Lado de teste invalido')
        self.teste_lado = teste_lado
        self.cfg = cfg.validar()
        self.registrar = registrar
        self.estado = "DESARMADO"
        self.motivo = ""
        self.instrucao = None
        self.ultima_seq = -1
        self.ultima_captura = None
        self.verdes = self.sumidas = self.confirmadas = 0
        self.candidata = self.placa = None
        self.farol_pendente = False
        self.giro = 0.
        self.completadas = 0
        self.rearmar_apos = 0.
        self.carencia_borda_ate = 0.
        self.sem_faixa_desde = None
        self.avisou_oposto = False
        self.hold = None
        self.diagnostico = False
        self.preparadas_diagnostico = 0
        self.ultimo_numero = None

    def mudar(self, estado, agora, motivo=""):
        anterior = self.estado
        self.estado, self.entrou, self.motivo = estado, agora, motivo
        self.registrar("estado", anterior=anterior, estado=estado, motivo=motivo)

    def iniciar(self, agora, heading, pulsos, *, diagnostico=False, aguardar_verde=True):
        if self.estado != "DESARMADO":
            raise ValueError("Crie nova sessao apos parar")
        self.inicio = self.ultimo_hall = agora
        self.diagnostico = bool(diagnostico)
        self.pulsos_iniciais = self.ultimo_pulso = pulsos if not diagnostico else None
        self.heading_ref = heading
        self.hold = None if diagnostico else HeadingHold(heading, agora, kp_us_per_deg=self.cfg.ganho_reta, trim_us=self.cfg.trim_us)
        self.registrar('inicio_missao', diagnostico=self.diagnostico)
        aguardar = aguardar_verde if diagnostico else not (
            (self.teste_lado == 'ESQUERDA' and not self.cfg.teste_e_semaforo)
            or (self.teste_lado == 'DIREITA' and not self.cfg.teste_d_semaforo)
            or (self.teste_lado is None and not self.cfg.operacao_semaforo))
        if aguardar:
            self.mudar("AGUARDAR_VERDE", agora)
        else:
            self._movimentar(agora, heading, pulsos)

    def parar(self, agora, motivo="Parada solicitada", falha=False):
        self.mudar("FALHA" if falha else "FINALIZADO", agora, motivo)

    def _movimentar(self, agora, heading, pulsos):
        self.hold = None if self.diagnostico else HeadingHold(heading, agora, kp_us_per_deg=self.cfg.ganho_reta, trim_us=self.cfg.trim_us)
        self.ultimo_hall = agora
        self.carencia_borda_ate = 0.
        self.sem_faixa_desde = None
        self.mudar("ANDANDO", agora)

    def observar(self, obs, agora, heading, pulsos):
        if self.estado in {"DESARMADO", "FALHA", "FINALIZADO"}:
            return
        if obs.sequencia <= self.ultima_seq:
            return  # nao contar o mesmo quadro duas vezes
        if not 0 <= agora - obs.instante <= self.cfg.timeout_visao_s:
            raise ValueError("Quadro de inferencia vencido")
        if self.ultima_captura is not None and obs.instante <= self.ultima_captura:
            raise ValueError("Camera repetiu/regrediu timestamp")
        self.ultima_seq, self.ultima_captura = obs.sequencia, obs.instante
        # Paradas obrigatorias prevalecem sobre manobras, rearmamento e alternativas.
        # As observacoes ja passaram pelos filtros salvos de confianca/largura.
        em_percurso = self.estado in MOVENDO | {'CONTAGEM','INERCIA_CURVA','PARADO_FAROL'}
        sinal = None
        if self.cfg.parar_sinalizacao and em_percurso and obs.farol_avaliado and obs.farol == 'VERMELHO':
            sinal = 'Semaforo VERMELHO identificado — parada obrigatoria'
        elif self.cfg.semaforos_percurso and em_percurso and obs.farol_avaliado and obs.farol == 'AMARELO':
            sinal = 'Semaforo AMARELO identificado — parada configurada'
        elif self.cfg.parar_sinalizacao and em_percurso and any(p.acao == 'PROIBIDO_FRENTE' for p in obs.placas):
            sinal = 'SENTIDO PROIBIDO (proibido seguir em frente) identificado — parada obrigatoria'
        if sinal:
            self.registrar('parada_sinalizacao',motivo=sinal,estado=self.estado,
                quadro=obs.sequencia,placas=[p.acao for p in obs.placas],farol=obs.farol)
            self.parar(agora,sinal)
            return
        placas_ativas=obs.placas if self.cfg.parar_sinalizacao else tuple(p for p in obs.placas if p.acao != 'PROIBIDO_FRENTE')
        if obs.farol_avaliado:
            if obs.farol in {"VERMELHO", "AMARELO"}:
                self.verdes = 0
                if obs.farol == 'AMARELO' and self.estado in MOVENDO | {'CONTAGEM','INERCIA_CURVA'} and self.cfg.semaforos_percurso:
                    if self.estado != "ANDANDO":
                        raise ValueError("Farol de parada durante manobra: reavaliar posicao")
                    self.mudar("PARADO_FAROL", agora)
            elif obs.farol == "VERDE":
                self.verdes += 1
            else:
                self.verdes = 0
        if self.estado in {"AGUARDAR_VERDE", "PARADO_FAROL"}:
            if self.verdes >= self.cfg.confirmar_frames:
                self._movimentar(agora, heading, pulsos)
            return
        if self.estado != "ANDANDO" or (not self.diagnostico and self.distancia(pulsos) < self.rearmar_apos):
            return
        if self.placa is None:
            # Mais de uma sinalizacao concorrente nao vira uma escolha por score.
            if len(placas_ativas) != 1:
                self.confirmadas, self.candidata = 0, None
                return
            p = placas_ativas[0]
            if self.teste_lado and p.acao != self.teste_lado:
                self.confirmadas, self.candidata = 0, None
                return
            self.confirmadas = self.confirmadas + 1 if self.candidata and mesma_placa(p, self.candidata) else 1
            self.candidata = p
            if self.confirmadas >= self.cfg.confirmar_frames:
                if p.acao not in ACOES_PLACA[1:]:
                    raise ValueError("Acao de placa desconhecida")
                self.placa, self.instrucao, self.sumidas = p, p.acao, 0
                self.registrar("placa_confirmada", instrucao=self.instrucao, caixa=p.caixa)
            return
        encontradas = [p for p in placas_ativas if mesma_placa(p, self.placa)]
        if encontradas:
            self.placa, self.sumidas = encontradas[0], 0
            return
        # Uma deteccao distante ou conflitante nao comprova ausencia da original.
        if placas_ativas:
            self.sumidas = 0
            return
        self.sumidas += 1
        if self.sumidas < self.cfg.sumir_frames:
            return
        self.registrar("passagem_assumida", instrucao=self.instrucao, frames=self.sumidas)
        acao = self.instrucao
        if acao.startswith("PROIBIDO_"):
            acao = getattr(self.cfg, acao.lower())
            if acao == "PARAR":
                if self.diagnostico:
                    self.mudar('PLACA_SEM_MOVIMENTO', agora, 'Proibicao sem alternativa configurada')
                    return
                raise ValueError("Proibicao sem alternativa configurada; decisao ambigua")
        self.manobra = acao
        self.base_manobra = pulsos
        self.ultimo_numero = None
        self.mudar("CONTAGEM", agora, acao)

    def aviso(self, agora):
        if self.estado == 'PLACA_SEM_MOVIMENTO':
            return 'PLACA SEM MOVIMENTO DEFINIDO', ''
        if self.estado == 'CONTAGEM':
            n = f'{max(.01,CONTAGEM_MANOBRA_S - (agora - self.entrou)):.2f}s'
            texto = ('Preparando seguir em frente em...' if self.manobra == 'FRENTE' else
                     'Preparando curva para ' + self.manobra.lower() + ' em...')
            return texto, str(n)
        if self.estado == 'ROTINA_DIAGNOSTICA':
            texto = ('Seguir em frente preparado' if self.manobra == 'FRENTE' else
                     'Curva para ' + self.manobra.lower() + ' preparada')
            return texto, 'SEM MOVIMENTO'
        return '', ''

    def _atualizar_contagem(self, agora, heading, pulsos):
        if self.estado != 'CONTAGEM':
            return
        restante = CONTAGEM_MANOBRA_S - (agora - self.entrou)
        if restante > 0:
            numero = round(restante,2)
            if numero != self.ultimo_numero:
                self.ultimo_numero = numero
                self.registrar('contagem_manobra', manobra=self.manobra, segundos=numero, diagnostico=self.diagnostico)
            return
        if self.diagnostico:
            self.preparadas_diagnostico += 1
            self.mudar('ROTINA_DIAGNOSTICA', agora, self.manobra + ' — nenhum comando enviado')
        else:
            self.base_manobra = pulsos
            self.ultimo_hall = agora
            self.hold = HeadingHold(heading, agora, kp_us_per_deg=self.cfg.ganho_reta, trim_us=self.cfg.trim_us)
            self.mudar('AVANCO', agora, self.manobra)

    def distancia(self, pulsos):
        if self.diagnostico:
            return None  # nao inventar odometria no diagnostico de camera
        return (pulsos - self.pulsos_iniciais) * self.cfg.mm_por_pulso / 1000

    def _metros(self, pulsos, base):
        return (pulsos - base) * self.cfg.mm_por_pulso / 1000

    def _concluir(self, agora, heading, pulsos):
        self.completadas += 1
        if self.teste_lado:
            self.parar(agora, 'Teste ' + self.teste_lado + ' concluido')
            return
        self.rearmar_apos = self.distancia(pulsos) + self.cfg.rearmar_m
        self.placa = self.candidata = self.instrucao = None
        self.confirmadas = self.sumidas = 0
        self._movimentar(agora, heading, pulsos)
        # Logo apos a manobra o Stanley recomeca sem memoria: por este prazo a
        # falta de faixa segue reto pelo BNO em vez de encerrar a missao.
        self.carencia_borda_ate = agora + self.cfg.timeout_borda_s

    def _novo_rumo(self, heading, agora):
        return HeadingHold(heading, agora, kp_us_per_deg=self.cfg.ganho_reta, trim_us=self.cfg.trim_us)

    def _pulso_rumo(self, heading, agora):
        try:
            _, pulso = self.hold.update(heading, agora)
        except ValueError as exc:
            if not self.cfg.modo_competicao:
                raise
            self.registrar('competicao_rumo_adotado', erro=str(exc), fase=self.estado, heading=heading)
            self.hold = self._novo_rumo(heading, agora)
            pulso = 1500 + self.cfg.trim_us
        return max(1054, min(1932, pulso))

    def _ler_giro(self, heading):
        try:
            return self.rastreador.atualizar(heading)
        except ValueError as exc:
            if not self.cfg.modo_competicao:
                raise
            # Adota a leitura atual sem somar o salto ao angulo ja percorrido.
            self.registrar('competicao_rumo_adotado', erro=str(exc), fase=self.estado, heading=heading)
            self.rastreador.anterior = float(heading)
            return self.rastreador.progresso

    def _iniciar_saida(self, agora, heading, pulsos):
        self.base_manobra = pulsos
        self.ultimo_hall = agora
        self.hold = self._novo_rumo(heading, agora)
        self.mudar('SAIDA', agora)

    def _desistir_curva(self, agora, heading, pulsos, motivo):
        """Fora da competicao encerra a missao; nela passa direto para a saida."""
        if not self.cfg.modo_competicao:
            raise ValueError(motivo)
        self.registrar('competicao_curva_encerrada', motivo=motivo, giro=self.giro)
        self._iniciar_saida(agora, heading, pulsos)

    def retomar(self, agora, heading, pulsos, pausa_s):
        """Competicao: o tempo parado esperando sensores nao conta nos prazos da fase."""
        for nome in ('entrou', 'ultimo_hall', 'inicio_curva', 'sem_faixa_desde'):
            if getattr(self, nome, None) is not None:
                setattr(self, nome, getattr(self, nome) + pausa_s)
        if self.carencia_borda_ate:
            self.carencia_borda_ate += pausa_s
        if self.hold:
            self.hold.previous, self.hold.last_time = heading, agora
        if self.estado == 'INERCIA_CURVA':
            self.janela_inercia.clear()

    def atualizar(self, agora, heading, pulsos, *, borda_valida=False, borda_us=1500):
        """Retorna (avancar, pulso direcao). Ausencia prevista de borda so na manobra."""
        if self.estado in {"DESARMADO", "FALHA", "FINALIZADO"}:
            return False, 1500+self.cfg.trim_us
        if self.diagnostico:
            if not math.isfinite(agora) or agora - self.inicio > self.cfg.tempo_max_s:
                raise ValueError('Limite de tempo do diagnostico')
            if self.ultima_captura is None or not 0 <= agora-self.ultima_captura <= self.cfg.timeout_visao_s:
                raise ValueError('Visao ausente ou vencida')
            self._atualizar_contagem(agora, None, None)
            if self.estado == 'PLACA_SEM_MOVIMENTO' and agora-self.entrou >= 3.:
                self.placa = self.candidata = self.instrucao = None
                self.confirmadas = self.sumidas = 0
                self._movimentar(agora, None, None)
            if self.estado == 'ROTINA_DIAGNOSTICA' and agora-self.entrou >= 2.:
                if self.teste_lado:
                    self.parar(agora, 'Teste diagnostico ' + self.teste_lado + ' concluido sem movimento')
                    return False, 1500+self.cfg.trim_us
                self.placa = self.candidata = self.instrucao = None
                self.confirmadas = self.sumidas = 0
                self._movimentar(agora, None, None)
            return False, 1500+self.cfg.trim_us
        if (not math.isfinite(agora) or not math.isfinite(heading) or not 0 <= heading < 360
                or type(pulsos) is not int or pulsos < self.ultimo_pulso):
            raise ValueError("Tempo/BNO/Hall invalido")
        if agora - self.inicio > self.cfg.tempo_max_s or self.distancia(pulsos) > self.cfg.distancia_max_m:
            raise ValueError("Limite de tempo/distancia da sessao")
        if self.ultima_captura is None or not 0 <= agora - self.ultima_captura <= self.cfg.timeout_visao_s:
            raise ValueError("Visao ausente ou vencida")
        if pulsos != self.ultimo_pulso:
            if self.estado == "AGUARDAR_VERDE":
                raise ValueError("Hall detectou movimento antes do verde")
            self.ultimo_hall = agora
        self.ultimo_pulso = pulsos
        self._atualizar_contagem(agora, heading, pulsos)
        if self.estado=='INERCIA_CURVA' and agora-self.inicio_curva>self.cfg.timeout_curva_s:
            self._desistir_curva(agora,heading,pulsos,'Timeout da curva')
        if self.estado=='INERCIA_CURVA':
            self.giro=self._ler_giro(heading)
            estavel=inercia_estavel(self.janela_inercia,agora,self.giro,pulsos)
            decorrido=agora-self.entrou
            if decorrido>=OBSERVACAO_MINIMA_S and estavel:
                if (self.cfg.validar_tolerancia_curva and not self.cfg.modo_competicao
                        and abs(self.giro-getattr(self.cfg,'angulo_'+self.manobra.lower()))>TOLERANCIA_GRAUS):
                    raise ValueError('Curva fora da tolerancia compartilhada; recalibre o corte')
                self._iniciar_saida(agora,heading,pulsos)
            elif decorrido>=OBSERVACAO_MAXIMA_S:
                self._desistir_curva(agora,heading,pulsos,'Curva nao estabilizou apos corte')
            else:return False,getattr(self.cfg,'esterco_'+self.manobra.lower()+'_us')
        if self.estado not in MOVENDO:
            return False, 1500+self.cfg.trim_us
        if agora - self.ultimo_hall > self.cfg.timeout_hall_s:
            raise ValueError("Hall sem pulsos durante movimento")
        if self.estado == "AVANCO":
            if self._metros(pulsos, self.base_manobra) >= getattr(self.cfg, "avanco_" + self.manobra.lower() + "_m"):
                self.base_manobra = pulsos
                if self.manobra == "FRENTE":
                    self.mudar("SAIDA", agora)
                else:
                    self.rastreador = RastreadorGiro(self.manobra, heading)
                    self.avisou_oposto = False
                    self.inicio_curva=agora
                    self.mudar("CURVA", agora)
        if self.estado == "CURVA" and agora - self.entrou > self.cfg.timeout_curva_s:
            self._desistir_curva(agora, heading, pulsos, "Timeout da curva")
        if self.estado == "CURVA":
            self.giro = self._ler_giro(heading)
            if self.giro < -10:
                if not self.cfg.modo_competicao:
                    raise ValueError("Giro no sentido oposto")
                if not self.avisou_oposto:
                    # Mantem a contagem desde a entrada, para terminar no rumo certo.
                    self.avisou_oposto = True
                    self.registrar('competicao_giro_oposto', giro=self.giro)
            lado = self.manobra.lower()
            corte = getattr(self.cfg, "angulo_" + lado) - getattr(self.cfg, "antecipacao_" + lado)
            if self.giro >= corte:
                # Igual a Auto: neutro na tracao, preservando esterco ate estabilizar.
                self.janela_inercia=deque(maxlen=80)
                self.mudar('INERCIA_CURVA',agora)
                inercia_estavel(self.janela_inercia,agora,self.giro,pulsos)
                return False,getattr(self.cfg,'esterco_'+lado+'_us')
            else:
                return True, getattr(self.cfg, "esterco_" + lado + "_us")
        if self.estado == "SAIDA":
            if self.cfg.seguir_borda and agora - self.entrou > self.cfg.timeout_borda_s:
                if not self.cfg.modo_competicao:
                    raise ValueError("Borda da saida nao recuperada")
                self.registrar('competicao_saida_sem_faixa', metros=self._metros(pulsos, self.base_manobra))
                self._concluir(agora, heading, pulsos)
            elif self._metros(pulsos, self.base_manobra) >= self.cfg.saida_m:
                if not self.cfg.seguir_borda or borda_valida:
                    self._concluir(agora, heading, pulsos)
        if self.estado == 'FINALIZADO':
            return False, 1500+self.cfg.trim_us
        if self.cfg.seguir_borda and self.estado == "ANDANDO":
            carencia = agora <= self.carencia_borda_ate
            if borda_valida:
                if self.sem_faixa_desde is not None:
                    self.registrar('competicao_faixa_voltou', sem_faixa_s=agora - self.sem_faixa_desde)
                    self.sem_faixa_desde = None
                if carencia or self.cfg.modo_competicao:
                    # O rumo reserva passa a ser o ultimo em que havia faixa.
                    self.hold = self._novo_rumo(heading, agora)
                from _perfil_movimento import pulso_visual
                return True, pulso_visual(borda_us,asdict(self.cfg))
            if self.cfg.modo_competicao:
                if self.sem_faixa_desde is None:
                    self.sem_faixa_desde = agora
                    self.registrar('competicao_sem_faixa', heading=heading)
                elif agora - self.sem_faixa_desde > COMPETICAO_SEM_FAIXA_S:
                    raise ValueError("Faixa nao voltou em 10 s (modo competicao)")
            elif not carencia:
                raise ValueError("Borda perdida fora da manobra")
            # Carencia ou competicao: cai no controle por BNO logo abaixo.
        if self.cfg.seguir_borda and self.estado == "SAIDA" and borda_valida:
            from _perfil_movimento import pulso_visual
            return True, pulso_visual(borda_us,asdict(self.cfg))
        if not self.cfg.bno_retas:
            return True, 1500 + self.cfg.trim_us
        return True, self._pulso_rumo(heading, agora)
