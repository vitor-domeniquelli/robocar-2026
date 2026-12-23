"""Configuracao e controle Stanley compartilhados; importar nao acessa hardware."""
from dataclasses import replace
import json
import math
from pathlib import Path
import os
import tempfile
import _borda_fuga as fuga
from _seguimento_linha import ConfigDirecao, angulo_para_pulso

VELOCIDADES = (.10, .15, .20, .30, .45, .60)
GANHOS = (.5, 1., 2., 3., 4., 6.)
SUAVIZACOES = (0., .3, .5, .7, .85)

def validar(d):
    limites = {'altura_m':(.05,1.5), 'inclinacao_deg':(0,89),
               'd_alvo_m':(.05,.6), 'limiar_branco':(60,250),
               'margem_horizonte_px':(0,240), 'minimo_segmentos':(1,3),
               'quadros_tolerados':(0,25)}
    for k,(lo,hi) in limites.items():
        v=d[k]
        if isinstance(v,bool) or not isinstance(v,(int,float)) or not math.isfinite(v) or not lo <= v <= hi:
            raise ValueError('Stanley: valor invalido em '+k)
        if k in ('limiar_branco','margem_horizonte_px','minimo_segmentos','quadros_tolerados') and int(v)!=v:
            raise ValueError('Stanley: inteiro esperado em '+k)
    for k,op in [('velocidade_m_s',VELOCIDADES),('k_d',GANHOS),('suavizacao',SUAVIZACOES)]:
        if type(d[k]) not in (int,float) or d[k] not in op:
            raise ValueError('Stanley: opcao invalida em '+k)
    if not isinstance(d.get('aceitar_so_esquerda',True),bool):
        raise ValueError('Stanley: aceitar_so_esquerda deve ser verdadeiro/falso')
    if not isinstance(d['serial'],str) or not d['serial'].isdigit():
        raise ValueError('Stanley: selecione o serial da camera frontal')
    return dict(d)

def carregar(caminho):
    d=dict(serial='920312072189',altura_m=.20,inclinacao_deg=10.,d_alvo_m=.20,
           limiar_branco=180,margem_horizonte_px=15,minimo_segmentos=1,
           quadros_tolerados=12,velocidade_m_s=.15,k_d=2.,suavizacao=.5,
           aceitar_so_esquerda=True)
    p=Path(caminho)
    if p.exists():
        obj=json.loads(p.read_text(encoding='utf-8-sig'))
        if not isinstance(obj,dict):raise ValueError('Stanley: JSON deve ser objeto')
        d.update(obj)
    return validar(d)

def salvar(caminho,dados):
    p=Path(caminho)
    d=carregar(p)
    d.update(dados)
    validar(d)
    fd,tmp=tempfile.mkstemp(prefix=p.name+'.',dir=p.parent)
    try:
        with os.fdopen(fd,'w',encoding='utf-8') as f:
            json.dump(d,f,indent=2,ensure_ascii=False);f.write('\n');f.flush();os.fsync(f.fileno())
        os.replace(tmp,p)
    finally:
        if os.path.exists(tmp):os.unlink(tmp)

class ControleStanley:
    """Uma chamada por quadro novo. Sem hardware, GUI, ou escrita de arquivos."""
    def __init__(self,config):
        self.config=validar(dict(config))
        self.parametros=fuga.ParametrosBorda(**{k:int(config[k]) for k in
            ('limiar_branco','margem_horizonte_px','minimo_segmentos')},
            aceitar_so_esquerda=config.get('aceitar_so_esquerda',True))
        self.reset()
    def reset(self):
        self.memoria=None;self.psi=self.erro=None;self.angulo=0.
        self.ultimo=self.bom=None;self.perdas=0
    def processar(self,rgb,intr,instante,agora):
        if (not math.isfinite(instante) or not 0 <= agora-instante <= fuga.IDADE_MAXIMA_S
                or (self.ultimo is not None and instante <= self.ultimo)):
            self.reset();return False,1500,'Stanley: quadro atrasado/repetido'
        dt=0 if self.ultimo is None else instante-self.ultimo
        if dt > .5:self.reset();dt=0
        self.ultimo=instante
        m=fuga.MontagemFrontal(altura_m=self.config['altura_m'],inclinacao_deg=self.config['inclinacao_deg'],
            **{k:float(intr[k]) for k in ('fx','fy','cx','cy')})
        faixa=fuga.detectar_faixa(rgb,m,self.parametros,self.config['d_alvo_m'])
        pode,motivo=fuga.portao_faixa(faixa,agora-instante,self.parametros)
        if pode:
            self.memoria=faixa;self.bom=instante;self.perdas=0
        else:
            self.perdas+=1
            if (self.memoria is None or self.perdas>self.config['quadros_tolerados']
                    or self.bom is None or instante-self.bom>.5):
                self.memoria=None;self.psi=self.erro=None;self.angulo=0
                return False,1500,'Stanley: '+motivo
            faixa=self.memoria
            motivo=f'memoria {self.perdas}/{self.config["quadros_tolerados"]}'
        a=self.config['suavizacao']
        self.psi=faixa.psi_rad if self.psi is None else a*self.psi+(1-a)*faixa.psi_rad
        self.erro=faixa.erro_lateral_m if self.erro is None else a*self.erro+(1-a)*faixa.erro_lateral_m
        ang=fuga.esterco_faixa_rad(self.psi,self.erro,self.config['velocidade_m_s'],1.,self.config['k_d'],.10)
        c=angulo_para_pulso(ang,ConfigDirecao(),anterior=self.angulo,dt=dt)
        self.angulo=c.angulo_rad
        return True,c.pulse_us,'Stanley: '+motivo
