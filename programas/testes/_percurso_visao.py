"""Câmera única para Stanley e semáforo; sem atuadores."""
from contextlib import ExitStack
from dataclasses import dataclass
import hashlib, os, time
from pathlib import Path
from _percurso_semaforo import ObservadorSemaforo, LeituraSemaforo

@dataclass(frozen=True)
class LeituraStanley:
    etapa: object
    instante: float
    valida: bool
    pulso: float
    motivo: str

def carregar_stanley():
    from _stanley_controle import carregar
    caminho=Path(__file__).with_name('STANLEY_MONTAGEM.json')
    config=carregar(caminho)
    if config['serial']!='920312072189':
        raise ValueError('Stanley: use a câmera frontal compartilhada com o MASTER')
    return config

class VisaoPercurso(ObservadorSemaforo):
    def __init__(self, config_stanley, configuracao=None):
        super().__init__(configuracao)
        import threading
        self.config_stanley=dict(config_stanley)
        self.etapa=None; self.stanley=None
        self.liberar_farol=threading.Event()
        self.farol_encerrado=threading.Event()
    def definir_etapa(self, etapa):
        with self.lock:
            self.etapa=etapa; self.stanley=None
    def snapshot_stanley(self):
        with self.lock:return self.stanley,self.erro
    def run(self):
        pipeline=None
        try:
            if os.environ.get('SIGNURB_SIMULACAO_ATIVA')=='1':
                raise ValueError('Stanley real indisponível em simulação')
            import numpy as np
            from _stanley_controle import ControleStanley
            from placas_hailo_teste import carregar_realsense
            controle=ControleStanley(self.config_stanley)
            with ExitStack() as recursos:
                redes=None; c=self.configuracao
                if c:
                    from _master_runtime import RedesHailo,processar_visao,sha
                    class RedeFarol(RedesHailo):
                        def __init__(self,modelo):
                            self.modelos={'farol':modelo.validar()}
                            self.chaves_modelos={'farol':sha(modelo.caminho)}
                            self.stack=ExitStack()
                    if hashlib.sha256(Path(c.modelo.caminho).read_bytes()).hexdigest()!=c.registro['sha256']:
                        raise ValueError('HEF alterado após START')
                    farol=ExitStack();recursos.callback(farol.close)
                    redes=farol.enter_context(RedeFarol(c.modelo))
                else:self.farol_encerrado.set()
                rs=carregar_realsense();pipeline=rs.pipeline();cfg=rs.config()
                cfg.enable_device(self.config_stanley['serial'])
                cfg.enable_stream(rs.stream.color,640,480,rs.format.rgb8,30)
                if self.parar.is_set():return
                perfil=pipeline.start(cfg)
                intr=perfil.get_stream(rs.stream.color).as_video_stream_profile().get_intrinsics()
                intrinsecos={k:getattr(intr,k) for k in ('fx','fy','cx','cy')}
                anterior=object();ultimo=None;seq=0
                while not self.parar.is_set():
                    color=pipeline.wait_for_frames(1000).get_color_frame()
                    if not color:raise ValueError('Câmera frontal sem quadro')
                    numero=color.get_frame_number()
                    if ultimo is not None and numero<=ultimo:raise ValueError('Câmera repetiu/regrediu quadro')
                    ultimo=numero;captura=time.monotonic()
                    rgb=np.asanyarray(color.get_data()).copy()
                    with self.lock:etapa=self.etapa
                    if etapa!=anterior:controle.reset();anterior=etapa
                    valido,us,motivo=False,1500,'Stanley suspenso'
                    if etapa and etapa[1]=='FRENTE':
                        valido,us,motivo=controle.processar(rgb,intrinsecos,captura,time.monotonic())
                    if redes and self.liberar_farol.is_set():
                        farol.close();redes=None;self.farol_encerrado.set()
                    cor=None
                    if redes:_,cor,_,_,_=processar_visao(redes,rgb,'AGUARDAR_VERDE',c.cfg)
                    seq+=1
                    with self.lock:
                        self.leitura=LeituraSemaforo(seq,captura,cor)
                        if etapa==self.etapa:self.stanley=LeituraStanley(etapa,captura,valido,us,motivo)
        except Exception as exc:
            with self.lock:self.erro=f'{type(exc).__name__}: {exc}'
        finally:
            if pipeline:
                try:pipeline.stop()
                except Exception:pass
