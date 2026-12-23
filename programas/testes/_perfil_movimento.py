"""Perfil comum do veiculo. Unidades internas SI/us; nenhum hardware.

Edicoes sao deltas, publicadas sob lock e replace atomico. Cada movimento
recebe um snapshot; uma revisao nova nunca altera uma manobra em andamento.
"""
from contextlib import contextmanager
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path
import hashlib,json,math,os,time,uuid

ARQUIVO='PERFIL_MOVIMENTO.json'
PADROES=dict(trim_us=0,ganho_reta=6.,mm_por_pulso=17.756828042029266,
             esterco_esquerda_us=1932,esterco_direita_us=1054,parada_pulsos=22,timeout_curva_s=12.)
LIMITES=dict(trim_us=(-60,60,True),ganho_reta=(1,12,False),mm_por_pulso=(.001,600,False),
             esterco_esquerda_us=(1501,1932,True),esterco_direita_us=(1054,1499,True),
             parada_pulsos=(0,50,True),velocidade=(.001,5,False),timeout_curva_s=(1,30,False))

def pasta(diretorio=None):
    if os.environ.get('SIGNURB_SIMULACAO_ATIVA')=='1':
        raiz=os.environ.get('SIGNURB_SIMULACAO_DIR')
        if not raiz:raise ValueError('Simulacao sem diretorio isolado definido')
        return Path(raiz).resolve()/'perfil_compartilhado'
    return Path(diretorio) if diretorio is not None else Path(__file__).resolve().parent

def chave_curva(lado,alvo):
    lado=str(lado).upper();alvo=float(alvo)
    if lado not in ('ESQUERDA','DIREITA') or not math.isfinite(alvo) or not 5<=alvo<=180:
        raise ValueError('Lado/alvo de curva invalido')
    return f'curva_{lado}_{alvo:g}'

def validar(chave,valor):
    limite=LIMITES.get(chave)
    if chave.startswith('curva_'):
        try:
            lado,angulo=chave[6:].rsplit('_',1);alvo=float(angulo)
            if chave_curva(lado,alvo)!=chave:raise ValueError()
            limite=(0,alvo-1,False)
        except (ValueError,TypeError):raise ValueError('Chave de curva invalida') from None
    if limite is None:raise ValueError('Parametro de movimento desconhecido: '+chave)
    lo,hi,inteiro=limite
    if (type(valor) not in (int,float) or not math.isfinite(valor) or not lo<=valor<=hi
            or (inteiro and int(valor)!=valor)):
        raise ValueError(f'{chave}: valor/unidade fora de {lo}..{hi}')
    return int(valor) if inteiro else float(valor)

@dataclass(frozen=True)
class PerfilMovimento:
    valores: dict
    origens: dict
    revisao: str
    def curva(self,lado,alvo,padrao=0.):return self.valores.get(chave_curva(lado,alvo),padrao)
    def registro(self):return dict(revisao=self.revisao,valores=dict(self.valores),origens=dict(self.origens))

def _ler(p):
    if not p.exists():return None
    d=json.loads(p.read_text(encoding='utf-8'))
    if type(d) is not dict or type(d.get('schema')) is not int or d['schema']!=1 or type(d.get('valores')) is not dict:
        raise ValueError('Perfil compartilhado invalido: '+str(p))
    if d.get('simulacao') is True and os.environ.get('SIGNURB_SIMULACAO_ATIVA')!='1':
        raise ValueError('Perfil sintetico nao pode ser usado no veiculo real')
    for k,v in d['valores'].items():validar(k,v)
    completo={**PADROES,**d['valores']}
    if not completo['esterco_direita_us']<1500+completo['trim_us']<completo['esterco_esquerda_us']:
        raise ValueError('Centro/trim deve ficar entre os estercos direito e esquerdo')
    if type(d.get('origens',{})) is not dict:raise ValueError('Origens do perfil invalidas')
    return d

def carregar_perfil(diretorio=None):
    base=pasta(diretorio);d=_ler(base/ARQUIVO)
    valores=dict(PADROES);origens={k:dict(programa='padrao comum') for k in valores}
    if d is None:
        # Migra resultados legados somente ao nao haver banco comum. Nao grava.
        from _calibracao_compartilhada import carregar_calibracao
        cal=carregar_calibracao(base,incluir_perfil=False)
        for k,v in cal.valores.items():
            nome={'ganho':'ganho_reta','parada':'parada_pulsos'}.get(k,k)
            try:valores[nome]=validar(nome,v);origens[nome]=cal.origens[k]
            except ValueError:continue
        # A Auto retoma pelos cortes adaptativos atuais, nao pela mediana do
        # relatorio. Na migracao, os consumidores devem retomar os mesmos cortes.
        arq=base/'AUTOCALIBRACAO_AJUSTES_EXPERIMENTAIS.json'
        if arq.exists():
            try:
                from _autocalibracao_movimento import _banco_ajustes,_validar_cortes
                from _calibracao_compartilhada import instante
                entradas=sorted((x for x in _banco_ajustes(arq)['perfis'].values() if isinstance(x,dict)),key=lambda x:instante(x.get('atualizado_em')))
                for entrada in entradas:
                    cond=entrada.get('condicoes',{})
                    try:
                        _validar_cortes(entrada,cond)
                        if abs(cond['mm_por_pulso']-PADROES['mm_por_pulso'])>1e-9:continue
                        alvo=cond['angulo_graus'];aprendidos=entrada.get('parametros_aprendidos')
                        campos={'parada_pulsos':('parada',entrada['corte_reta_pulsos'])}
                        campos.update({chave_curva(lado,alvo):('curva_'+lado,v) for lado,v in entrada['corte_curva'].items()})
                        for chave,(aprendido,v) in campos.items():
                            if aprendidos is not None and aprendido not in aprendidos:continue
                            origem=origens.get(chave,{})
                            if origem.get('status') in ('APROVADO','APROVADO_PARCIAL') and instante(origem.get('data'))>instante(entrada.get('atualizado_em')):continue
                            valores[chave]=validar(chave,v)
                            origens[chave]=dict(arquivo=arq.name,status='EXPERIMENTAL',data=entrada.get('atualizado_em'),condicoes=cond)
                    except (KeyError,TypeError,ValueError):continue
            except (OSError,KeyError,TypeError,ValueError):pass
    else:
        valores.update(d['valores']);origens.update(d.get('origens',{}))
    revisao=hashlib.sha256(json.dumps([valores,origens],sort_keys=True).encode()).hexdigest()
    return PerfilMovimento(valores,origens,revisao)

@contextmanager
def _lock(base):
    base.mkdir(parents=True,exist_ok=True)
    with (base/(ARQUIVO+'.lock')).open('a+b') as f:
        if os.name=='nt':
            import msvcrt
            f.seek(0,2)
            if f.tell()==0:f.write(b'0');f.flush()
            fim=time.monotonic()+3
            while True:
                try:f.seek(0);msvcrt.locking(f.fileno(),msvcrt.LK_NBLCK,1);break
                except OSError:
                    if time.monotonic()>fim:raise TimeoutError('Perfil em uso por outro salvamento')
                    time.sleep(.02)
        else:
            import fcntl
            fim=time.monotonic()+3
            while True:
                try:fcntl.flock(f,fcntl.LOCK_EX|fcntl.LOCK_NB);break
                except BlockingIOError:
                    if time.monotonic()>fim:raise TimeoutError('Perfil em uso por outro salvamento')
                    time.sleep(.02)
        try:yield
        finally:
            if os.name=='nt':f.seek(0);msvcrt.locking(f.fileno(),msvcrt.LK_UNLCK,1)
            else:fcntl.flock(f,fcntl.LOCK_UN)

def publicar_parametros(alteracoes,programa,diretorio=None,*,condicoes=None,base_fisica=None,revisao_base=None):
    delta={k:validar(k,v) for k,v in alteracoes.items()}
    base=pasta(diretorio)
    if not delta and revisao_base is None and base_fisica is None:return carregar_perfil(base)
    with _lock(base):
        anterior=carregar_perfil(base);valores=dict(anterior.valores);origens=dict(anterior.origens)
        if revisao_base is not None and anterior.revisao!=revisao_base:
            raise ValueError('Perfil mudou durante ensaio; zere a serie antes de recalibrar')
        if base_fisica is not None and any(base_fisica.get(k)!=valores[k]
                for k in ('trim_us','mm_por_pulso','esterco_esquerda_us','esterco_direita_us')):
            raise ValueError('Base fisica mudou durante ensaio; resultado nao pode atualizar o perfil')
        if not delta:return anterior
        data=datetime.now().astimezone().isoformat(timespec='microseconds')
        for k,v in delta.items():
            valores[k]=v;origens[k]=dict(programa=programa,data=data,condicoes=condicoes or {})
        # Uma antecipacao aprendida com outro esterco/escala nao continua validada.
        lados=set()
        for k in ('trim_us','mm_por_pulso','esterco_esquerda_us','esterco_direita_us'):
            if k in delta and delta[k]!=anterior.valores.get(k):
                lados.update(('ESQUERDA','DIREITA') if k in ('trim_us','mm_por_pulso') else
                             ('ESQUERDA',) if k=='esterco_esquerda_us' else ('DIREITA',))
        if lados:
            for k in list(valores):
                if any(k.startswith('curva_'+lado+'_') for lado in lados) and k not in delta:
                    valores.pop(k);origens.pop(k,None)
        if not valores['esterco_direita_us']<1500+valores['trim_us']<valores['esterco_esquerda_us']:
            raise ValueError('Centro/trim deve ficar entre os estercos direito e esquerdo')
        d=dict(schema=1,simulacao=os.environ.get('SIGNURB_SIMULACAO_ATIVA')=='1',atualizado_em=data,valores=valores,origens=origens)
        corpo=json.dumps(d,ensure_ascii=False,indent=2,allow_nan=False)
        hist=base/'perfis_movimento';hist.mkdir(exist_ok=True)
        (hist/(uuid.uuid4().hex+'.json')).write_text(corpo,encoding='utf-8')
        tmp=base/(ARQUIVO+'.'+uuid.uuid4().hex+'.tmp')
        try:
            with tmp.open('w',encoding='utf-8') as f:f.write(corpo);f.flush();os.fsync(f.fileno())
            os.replace(tmp,base/ARQUIVO)
        finally:
            if tmp.exists():tmp.unlink()
        return carregar_perfil(base)

def observar_perfil(root,ocupado,aplicar,diretorio=None):
    """Atualizacao entre ensaios, nunca durante movimento/armamento."""
    anterior=[None];job=[None]
    def tick():
        try:
            if not root.winfo_exists():return
            if not ocupado():
                p=carregar_perfil(diretorio)
                if p.revisao!=anterior[0]:aplicar(p);anterior[0]=p.revisao
        except (OSError,ValueError):pass  # a largada rele o perfil e bloqueia erro
        job[0]=root.after(750,tick)
    def encerrar(event):
        if event.widget==root and job[0]:
            try:root.after_cancel(job[0])
            except Exception:pass
            job[0]=None
    root.bind('<Destroy>',encerrar,add='+')
    job[0]=root.after(750,tick)

def aplicar_controller(controller,perfil):
    if controller is not None:
        controller.perfil_movimento=perfil
        controller.perfil_fixo=True

def pulso_visual(pulso,valores):
    centro=1500+valores['trim_us'];d=pulso-1500
    v=centro+(d/432*(valores['esterco_esquerda_us']-centro) if d>=0 else
              d/446*(centro-valores['esterco_direita_us']))
    return round(max(1054,min(1932,v)))
