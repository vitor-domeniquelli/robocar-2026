"""Conversao entre configuracao de missao e perfil comum do veiculo."""
from dataclasses import replace
from _perfil_movimento import chave_curva

CAMPOS=('trim_us','ganho_reta','mm_por_pulso','esterco_esquerda_us','esterco_direita_us','timeout_curva_s')

def aplicar_master(cfg,perfil):
    d={n:perfil.valores[n] for n in CAMPOS}
    for lado in ('esquerda','direita'):
        d['antecipacao_'+lado]=perfil.curva(lado,getattr(cfg,'angulo_'+lado),0.)
    return replace(cfg,**d).validar()

def delta_master(cfg,base):
    d={n:getattr(cfg,n) for n in CAMPOS if base is None or getattr(cfg,n)!=getattr(base,n)}
    for lado in ('esquerda','direita'):
        alvo=getattr(cfg,'angulo_'+lado);v=getattr(cfg,'antecipacao_'+lado)
        if base is None or v!=getattr(base,'antecipacao_'+lado) or alvo!=getattr(base,'angulo_'+lado):
            d[chave_curva(lado,alvo)]=v
    return d

def legado_master(dados):
    d=dict(dados)
    # Schema antigo do MASTER tinha o sentido contrario ao controlador comum.
    if d.get('esterco_esquerda_us',1932)<1500<d.get('esterco_direita_us',1054):
        d['esterco_esquerda_us']=3000-d['esterco_esquerda_us']
        d['esterco_direita_us']=3000-d['esterco_direita_us']
    return d
