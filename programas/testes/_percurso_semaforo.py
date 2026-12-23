"""Semáforo de largada do Programado. Importar não abre câmera/Hailo/PWM."""
from dataclasses import dataclass
from pathlib import Path
import hashlib,json,math,os,threading,time

MASTER_CONFIG=Path(__file__).resolve().with_name('MASTER_CONFIG.json')
TEMPO_PREPARAR_S=20.

@dataclass(frozen=True)
class LeituraSemaforo:
    sequencia:int
    instante:float
    cor:str|None

class ConfirmacaoVerde:
    def __init__(self,quadros,timeout,inicio):
        if type(quadros) is not int or not 2<=quadros<=60:raise ValueError('confirmação verde inválida')
        if not math.isfinite(timeout) or timeout<=0:raise ValueError('timeout de visão inválido')
        self.quadros=quadros;self.timeout=timeout;self.inicio=inicio
        self.verdes=0;self.ultima_seq=None;self.ultima_captura=None
    def atualizar(self,leitura,agora):
        if leitura is None:
            if agora-self.inicio>TEMPO_PREPARAR_S:raise ValueError('Semáforo: câmera/modelo sem quadro pronto em 20 s')
            return False
        if leitura.instante<self.inicio:return False
        if not all(math.isfinite(t) for t in (leitura.instante,agora)) or not 0<=agora-leitura.instante<=self.timeout:
            raise ValueError('Semáforo: quadro vencido ou timestamp inválido')
        if self.ultima_seq is not None and leitura.sequencia==self.ultima_seq:return False
        if self.ultima_seq is not None and (leitura.sequencia<self.ultima_seq or leitura.instante<=self.ultima_captura):
            raise ValueError('Semáforo: sequência/timestamp regrediu')
        self.ultima_seq=leitura.sequencia;self.ultima_captura=leitura.instante
        self.verdes=self.verdes+1 if leitura.cor=='VERDE' else 0
        return self.verdes>=self.quadros

@dataclass(frozen=True)
class ConfiguracaoSemaforo:
    cfg:object
    modelo:object
    registro:dict

def carregar_semaforo(caminho=MASTER_CONFIG):
    """Usa somente o papel farol salvo, verifica SHA e mapa deste treino."""
    from _master_estado import ConfigMaster
    from _master_perfil import legado_master
    from _master_runtime import ModeloMaster,interpretar_mapa,SERIAL_FRONTAL
    try:
        bruto=Path(caminho).read_bytes();obj=json.loads(bruto.decode('utf-8'))
        if obj.get('schema')!=1:raise ValueError('schema MASTER desconhecido')
        cfg=ConfigMaster(**legado_master(obj['config'])).validar()
        salvo=obj['modelos']['farol'];hef=Path(salvo['caminho'])
        atual=hashlib.sha256(hef.read_bytes()).hexdigest()
        if atual!=salvo['sha256']:raise ValueError('HEF de semáforo mudou; selecione e salve novamente no MASTER')
        modelo=ModeloMaster(str(hef),interpretar_mapa(json.dumps(salvo['mapa']),'farol'),'farol').validar()
        cfg.limites_largura('farol',atual)
        registro=dict(caminho=str(hef),sha256=atual,acoes=list(modelo.acoes),
            confirmar_frames=cfg.confirmar_frames,timeout_visao_s=cfg.timeout_visao_s,
            confianca=cfg.confianca,confiancas_classes=cfg.confiancas_classes.get('farol',{}).get(atual,{}),
            larguras_minimas_classes=cfg.limites_largura('farol',atual),camera_serial=SERIAL_FRONTAL,
            config_sha256=hashlib.sha256(bruto).hexdigest())
        return ConfiguracaoSemaforo(cfg,modelo,registro)
    except (OSError,ValueError,KeyError,TypeError) as exc:
        raise ValueError('Configure e SALVE o modelo de SEMÁFORO no MASTER. '+str(exc)) from exc

class ObservadorSemaforo(threading.Thread):
    """Somente câmera frontal e rede farol; nunca importa atuadores."""
    def __init__(self,configuracao):
        super().__init__(daemon=True,name='programado-semaforo')
        self.configuracao=configuracao;self.parar=threading.Event();self.lock=threading.Lock()
        self.leitura=None;self.erro=None
    def snapshot(self):
        with self.lock:return self.leitura,self.erro
    def run(self):
        pipeline=None
        try:
            if os.environ.get('SIGNURB_SIMULACAO_ATIVA')=='1':
                raise ValueError('Semáforo real não abre câmera/Hailo no modo de simulação')
            from contextlib import ExitStack
            import numpy as np
            from _master_runtime import RedesHailo,processar_visao,SERIAL_FRONTAL,sha
            from placas_hailo_teste import carregar_realsense
            class RedeFarol(RedesHailo):
                def __init__(self,modelo):
                    self.modelos={'farol':modelo.validar()}
                    self.chaves_modelos={'farol':sha(modelo.caminho)}
                    self.stack=ExitStack()
            c=self.configuracao
            if hashlib.sha256(Path(c.modelo.caminho).read_bytes()).hexdigest()!=c.registro['sha256']:
                raise ValueError('HEF de semáforo alterado após START')
            rs=carregar_realsense();pipeline=rs.pipeline();cfg=rs.config()
            cfg.enable_device(SERIAL_FRONTAL);cfg.enable_stream(rs.stream.color,640,480,rs.format.rgb8,30)
            with RedeFarol(c.modelo) as redes:
                if self.parar.is_set():return
                pipeline.start(cfg);ultimo=None;seq=0
                while not self.parar.is_set():
                    color=pipeline.wait_for_frames(1000).get_color_frame()
                    if not color:raise ValueError('Semáforo: câmera sem quadro RGB')
                    numero=color.get_frame_number()
                    if numero==ultimo:raise ValueError('Semáforo: câmera repetiu quadro')
                    ultimo=numero;captura=time.monotonic()
                    rgb=np.asanyarray(color.get_data()).copy()
                    _,cor,_,_,_=processar_visao(redes,rgb,'AGUARDAR_VERDE',c.cfg)
                    seq+=1
                    with self.lock:self.leitura=LeituraSemaforo(seq,captura,cor)
        except Exception as exc:
            with self.lock:self.erro=f'{type(exc).__name__}: {exc}'
        finally:
            if pipeline:
                try:pipeline.stop()
                except Exception:pass
