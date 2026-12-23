"""Adaptadores MASTER. Importar este modulo nao abre dispositivos."""
from __future__ import annotations

from contextlib import ExitStack
from dataclasses import dataclass
import hashlib
import json
import math
import os
from pathlib import Path
import queue
import re
import threading
import time
import traceback
import unicodedata

import numpy as np
from PIL import Image, ImageDraw, ImageFont

from _hailo_detector import (ModeloHailo, _desembrulhar_nms, arquitetura_interna_hef,
    detectar_arquitetura_hardware, interpretar_nms, preparar_letterbox,
    validar_modelo_para_hardware, descobrir_modelos_compativeis)
from _master_estado import ACOES_FAROL, ACOES_PLACA, COMPETICAO_SEM_FAIXA_S, Observacao, Placa

SERIAL_FRONTAL = "920312072189"
SERIAL_BORDA = "918512072307"
RAIZ_MODELOS = Path(__file__).resolve().parents[1] / "modelos"


def catalogo_master(raiz=RAIZ_MODELOS):
    """Exatamente a mesma descoberta de pacotes usada pelo Placas + Hailo."""
    hardware, _ = detectar_arquitetura_hardware()
    modelos, rejeitados = descobrir_modelos_compativeis(Path(raiz), hardware)
    return hardware, modelos, rejeitados


def validar_selecao_catalogo(modelos, raiz=RAIZ_MODELOS):
    hardware, compativeis, _ = catalogo_master(raiz)
    por_caminho = {m.caminho.resolve(): m for m in compativeis}
    for modelo in modelos:
        pacote = por_caminho.get(Path(modelo.caminho).resolve())
        if pacote is None:
            raise ValueError(f"{modelo.papel}: HEF fora do catalogo compativel; atualize os modelos")
        validar_modelo_para_hardware(pacote, hardware)
    return hardware


def sha(caminho):
    return hashlib.sha256(Path(caminho).read_bytes()).hexdigest()


@dataclass(frozen=True)
class ModeloMaster:
    caminho: str
    acoes: tuple[str, ...]
    papel: str

    def validar(self):
        if self.papel not in ("placas", "farol"):
            raise ValueError("Papel de modelo desconhecido")
        if not Path(self.caminho).is_file() or Path(self.caminho).suffix.lower() != ".hef":
            raise ValueError(f"Selecione um HEF existente para {self.papel}")
        permitidas = ACOES_PLACA if self.papel == "placas" else ACOES_FAROL
        if not self.acoes or any(a not in permitidas for a in self.acoes):
            raise ValueError(f"Mapeamento de classes invalido: {self.papel}")
        if self.papel == "farol" and not {"VERDE", "AMARELO", "VERMELHO"} <= set(self.acoes):
            raise ValueError("Modelo de semaforo precisa mapear verde, amarelo e vermelho")
        if self.papel == "placas" and not set(self.acoes) & set(ACOES_PLACA[1:]):
            raise ValueError("Mapeie ao menos uma classe de placa")
        return self


def interpretar_mapa(texto, papel):
    """IDs explicitos e contiguos; nunca usa a lista global do teste Placas+Hailo."""
    obj = json.loads(texto)
    if not isinstance(obj, dict) or not obj:
        raise ValueError("Informe um objeto JSON: ID da classe -> acao")
    if set(obj) != {str(i) for i in range(len(obj))}:
        raise ValueError("IDs devem ser contiguos de 0 ao ultimo ID do treino")
    resultado = tuple(obj[str(i)] for i in range(len(obj)))
    permitidas = ACOES_PLACA if papel == "placas" else ACOES_FAROL
    if any(a not in permitidas for a in resultado):
        raise ValueError("Acao desconhecida no mapeamento de " + papel)
    return resultado


def mapa_metadata(caminho_hef, papel):
    """Le somente o bloco names numerado do YAML Ultralytics, sem executar YAML.

    Formatos desconhecidos exigem mapa explicito. IDs nunca sao deduzidos pela
    ordem de arquivos ou reutilizados de outro modelo.
    """
    meta = Path(caminho_hef).with_name("metadata.yaml")
    if not meta.is_file():
        raise ValueError("Sem metadata.yaml; importe/preencha o mapa de IDs deste treino")
    nomes, bloco = {}, False
    for linha in meta.read_text(encoding="utf-8-sig").splitlines():
        if linha.strip() == "names:":
            bloco = True
            continue
        if bloco:
            achado = re.match(r"^\s+(\d+):\s*['\"]?([^'\"#]+?)['\"]?\s*$", linha)
            if achado:
                nomes[achado.group(1)] = achado.group(2)
            elif linha and not linha[0].isspace():
                break
    def normalizar(s):
        s = unicodedata.normalize("NFKD", s).encode("ascii", "ignore").decode().lower()
        return re.sub(r"[^a-z0-9]", "", s)
    aliases = {
        "ESQUERDA": ("esquerda", "left", "turnleft", "r25aesquerda"),
        "DIREITA": ("direita", "right", "turnright", "r25bdireita"),
        "FRENTE": ("frente", "straight", "forward", "r26frente"),
        "PROIBIDO_ESQUERDA": ("proibidoesquerda", "noleft", "r4aproibidoesquerda"),
        "PROIBIDO_DIREITA": ("proibidodireita", "noright", "r4bproibidodireita"),
        "PROIBIDO_FRENTE": ("proibidofrente", "nostraight", "r3sentidoproibido"),
        "VERDE": ("verde", "green", "semaforoverde", "trafficlightgreen"),
        "AMARELO": ("amarelo", "yellow", "semaforoamarelo", "trafficlightyellow"),
        "VERMELHO": ("vermelho", "red", "semaforovermelho", "trafficlightred"),
    }
    resultado = {}
    permitidas = ACOES_PLACA if papel == "placas" else ACOES_FAROL
    for idx, nome in nomes.items():
        acao = next((a for a, valores in aliases.items() if normalizar(nome) in valores), None)
        if acao is None:
            raise ValueError(f"Classe {idx} '{nome}' desconhecida; mapeie manualmente")
        resultado[idx] = acao if acao in permitidas else "IGNORAR"
    interpretar_mapa(json.dumps(resultado), papel)
    return resultado


class RedesHailo:
    """Dois HEFs independentes no MESMO VDevice, ativados sequencialmente.

    Nao abre dois VDevices concorrentes nem depende de classes globais.
    """
    def __init__(self, placas, farol):
        self.modelos = {"placas": placas.validar(), "farol": farol.validar()}
        self.chaves_modelos = {p: sha(m.caminho) for p,m in self.modelos.items()}
        self.stack = ExitStack()

    def __enter__(self):
        try:
            from hailo_platform import (HEF, VDevice, InferVStreams, InputVStreamParams,
                OutputVStreamParams, FormatType)
            validar_selecao_catalogo(self.modelos.values())
            self.device = VDevice()
            self.stack.callback(self.device.release)
            self.redes = {}
            for papel, m in self.modelos.items():
                hef = HEF(m.caminho)
                entradas, saidas = hef.get_input_vstream_infos(), hef.get_output_vstream_infos()
                if len(entradas) != 1 or tuple(entradas[0].shape) != (640, 640, 3):
                    raise ValueError(f"{papel}: esperado HEF RGB640 com uma entrada")
                if len(saidas) != 1 or "nms" not in saidas[0].name.lower():
                    raise ValueError(f"{papel}: use HEF com uma saida NMS integrada")
                grupo = self.device.configure(hef)[0]
                pi = InputVStreamParams.make_from_network_group(grupo, format_type=FormatType.UINT8)
                po = OutputVStreamParams.make_from_network_group(grupo, format_type=FormatType.FLOAT32)
                self.redes[papel] = (grupo, pi, po, entradas[0].name)
            self.InferVStreams = InferVStreams
            # Warm-up verifica ambas as redes e o numero real de classes antes do START.
            entrada = np.zeros((640, 640, 3), dtype=np.uint8)
            for papel in self.redes:
                self._inferir(papel, entrada)
            return self
        except BaseException:
            self.stack.close()
            raise

    def _inferir(self, papel, entrada):
        grupo, pi, po, nome = self.redes[papel]
        with grupo.activate():
            with self.InferVStreams(grupo, pi, po, tf_nms_format=False) as pipe:
                saidas = pipe.infer({nome: entrada[None, ...]})
        classes = _desembrulhar_nms(next(iter(saidas.values())))
        if len(classes) != len(self.modelos[papel].acoes):
            raise ValueError(f"{papel}: HEF possui {len(classes)} classes, mapa possui "
                             f"{len(self.modelos[papel].acoes)}. Confira IDs do treino.")
        return saidas

    def detectar(self, papel, rgb, confianca):
        entrada, transf = preparar_letterbox(rgb)
        saidas = self._inferir(papel, entrada)
        for caixas in _desembrulhar_nms(next(iter(saidas.values()))):
            if np.asarray(caixas).size and not np.isfinite(np.asarray(caixas, dtype=float)).all():
                raise ValueError("Hailo retornou valores nao finitos")
        deteccoes = interpretar_nms(saidas, transf, confianca)
        if any(not 0 <= d.confianca <= 1 for d in deteccoes):
            raise ValueError("Confianca Hailo fora de0..1")
        return [(self.modelos[papel].acoes[d.classe], d) for d in deteccoes]

    def __exit__(self, *exc):
        self.stack.close()


def papeis_visao(estado, cfg):
    if estado == 'DIAGNOSTICO':
        return ('placas', 'farol')
    if estado in {'AGUARDAR_VERDE', 'PARADO_FAROL'}:
        return ('farol',)
    # Vermelho e sempre monitorado no percurso; o legado opcional controla amarelo.
    return ('placas', 'farol') if cfg.parar_sinalizacao or cfg.semaforos_percurso else ('placas',)


def area_caixa_percentual(d, largura, altura):
    """Area visivel, limitada ao quadro RGB original; nao e distancia metrica."""
    coordenadas=(d.x1,d.y1,d.x2,d.y2)
    if not all(math.isfinite(v) for v in coordenadas):
        raise ValueError('Coordenadas de bounding box nao finitas')
    x1,x2=sorted((max(0.,min(float(largura),d.x1)),max(0.,min(float(largura),d.x2))))
    y1,y2=sorted((max(0.,min(float(altura),d.y1)),max(0.,min(float(altura),d.y2))))
    return 100.*(x2-x1)*(y2-y1)/(largura*altura)


def largura_caixa_px(d, largura):
    if not all(math.isfinite(v) for v in (d.x1,d.x2)):
        raise ValueError('Largura de bounding box nao finita')
    return abs(max(0.,min(float(largura),d.x2))-max(0.,min(float(largura),d.x1)))


def processar_visao(redes, rgb, estado, cfg):
    """Inferencia no RGB bruto; desenho usa exclusivamente os mapas de cada papel."""
    papeis = papeis_visao(estado, cfg)
    h, w = rgb.shape[:2]
    resultados = {}
    leituras=[]
    inferencia_s=0.
    for p in papeis:
        chave = getattr(redes, 'chaves_modelos', {}).get(p)
        limiares = cfg.confiancas_classes.get(p, {}).get(chave, {})
        larguras = cfg.limites_largura(p,chave)
        minimo = min([cfg.confianca, *limiares.values()])
        inicio=time.perf_counter()
        ds=redes.detectar(p,rgb,minimo)
        inferencia_s+=time.perf_counter()-inicio
        resultados[p]=[]
        for acao,d in ds:
            largura=largura_caixa_px(d,w)
            minimo_l=larguras.get(str(d.classe),0.)
            conf_ok=d.confianca >= limiares.get(str(d.classe),cfg.confianca)
            aceita=conf_ok and largura>=minimo_l
            if aceita:resultados[p].append((acao,d))
            if acao!='IGNORAR':leituras.append((p,acao,d,largura,minimo_l,aceita,conf_ok))
    sinais = resultados.get('farol', ())
    cores = {acao for acao, _ in sinais if acao != 'IGNORAR'}
    farol = 'VERMELHO' if 'VERMELHO' in cores else (
        'AMARELO' if 'AMARELO' in cores else 'VERDE' if cores == {'VERDE'} else None)
    h, w = rgb.shape[:2]
    placas = tuple(Placa(a, (d.x1/w, d.y1/h, d.x2/w, d.y2/h))
                   for a,d in resultados.get('placas', ()) if a != 'IGNORAR')
    imagem = Image.fromarray(rgb.copy())
    draw = ImageDraw.Draw(imagem)
    try:
        fonte = ImageFont.truetype('DejaVuSans.ttf', 18)
        grande = ImageFont.truetype('DejaVuSans.ttf', 44)
    except OSError:
        fonte = ImageFont.load_default(size=18)
        grande = ImageFont.load_default(size=44)
    contagens = {p: sum(a != 'IGNORAR' for a,d in ds) for p,ds in resultados.items()}
    resumo = f'Inferencia {inferencia_s*1000:.1f} ms | '+ ' | '.join(f'{p}: {contagens[p]}' for p in papeis)
    abreviar={'ESQUERDA':'ESQ','DIREITA':'DIR','PROIBIDO_ESQUERDA':'PROIB.E','PROIBIDO_DIREITA':'PROIB.D','PROIBIDO_FRENTE':'PROIB.F'}
    textos=[]
    principal=max((l for l in leituras if l[0]=='placas'),key=lambda l:(l[3],-l[2].x1,-l[2].classe),default=None)
    for leitura in sorted(leituras,key=lambda x:x[3],reverse=True):
        papel,acao,d,largura,minimo_l,aceita,conf_ok=leitura
        cor=((50,230,90) if leitura is principal else (255,65,65)) if papel=='placas' else ((255,195,30) if aceita else (190,190,190))
        status='OK' if aceita else ('IGNORADA LARG' if conf_ok else 'IGNORADA CONF')
        ident=f'{"P" if papel=="placas" else "F"}{d.classe} {abreviar.get(acao,acao)}'
        draw.rectangle((d.x1,d.y1,d.x2,d.y2),outline=cor,width=4)
        ranking=(' MAIOR' if leitura is principal else ' MENOR') if papel=='placas' else ''
        titulo=f'{ident}{ranking} {status}'
        numeros=f'{d.confianca:.0%}  |  {largura:.0f} px'
        bw=max(draw.textbbox((0,0),titulo,font=fonte)[2],draw.textbbox((0,0),numeros,font=grande)[2])+8
        x=max(0,min(int(d.x1),w-int(bw)))
        y=max(30,min(int(d.y1)-80,h-82))
        draw.text((x+4,y),titulo,fill=cor,font=fonte,stroke_width=1,stroke_fill='black')
        draw.text((x+4,y+23),numeros,fill=cor,font=grande,stroke_width=1,stroke_fill='black')
        textos.append(f'{ident} {d.confianca:.0%} L{largura:.0f}/{minimo_l:g}px {"OK" if aceita else "IGN"}')
    draw.text((3,0),resumo,fill='white',font=fonte,stroke_width=1,stroke_fill='black')
    detalhes=' | '.join(textos[:2]) if textos else 'Caixas: nenhuma deteccao'
    if len(textos)>2:detalhes+=f' | +{len(textos)-2} caixa(s)'
    return placas, farol, 'farol' in papeis, np.asarray(imagem), resumo+'\n'+detalhes


# MODO COMPETICAO: falha de camera, visao, BNO ou Hall que nao volta neste prazo.
COMPETICAO_RECUPERAR_S = 5.


class VisaoMaster(threading.Thread):
    def __init__(self, cfg, placas, farol, serial=SERIAL_FRONTAL):
        super().__init__(daemon=True)
        self.cfg, self.placas, self.farol, self.serial = cfg, placas, farol, serial
        self.parar = threading.Event()
        self.lock = threading.Lock()
        self.obs = self.rgb = None
        self.erro = None
        self.pronto = False
        self.estado = "DIAGNOSTICO"
        self.resumo = "Aguardando inferencia dos modelos"
        self.stanley = None
        self.stanley_resultado = (False, 1500, 0., "Stanley aguardando quadro")
        # Ligado pela sessao so depois do armamento, no modo competicao.
        self.tolerante = False
        self.falha = None
        self.seq = 0
        self.estado_stanley = None

    def snapshot(self):
        with self.lock:
            return self.obs, self.rgb, self.erro, self.pronto

    def snapshot_stanley(self):
        with self.lock:
            return self.stanley_resultado

    def run(self):
        try:
            from placas_hailo_teste import carregar_realsense
            rs = carregar_realsense()
            while True:
                try:
                    self._capturar(rs)
                    return
                except Exception as exc:
                    if not self.tolerante or self.parar.is_set():
                        raise
                    # Competicao: reabre redes e camera; o prazo e da sessao.
                    self._anotar_falha(exc)
                    if self.parar.wait(.2):
                        return
        except Exception as exc:
            with self.lock:
                self.erro = f"{type(exc).__name__}: {exc}"

    def _anotar_falha(self, exc):
        with self.lock:
            self.falha = f"{type(exc).__name__}: {exc}"

    def _abrir_camera(self, rs):
        pipeline = rs.pipeline()
        config = rs.config()
        config.enable_device(self.serial)
        config.enable_stream(rs.stream.color, 640, 480, rs.format.rgb8, 30)
        try:
            perfil_camera = pipeline.start(config)
            intr = perfil_camera.get_stream(rs.stream.color).as_video_stream_profile().get_intrinsics()
            # O SDK expoe o ponto principal como ppx/ppy; o Stanley espera cx/cy.
            intrinsecos = {'fx': float(intr.fx), 'fy': float(intr.fy),
                           'cx': float(intr.ppx), 'cy': float(intr.ppy)}
        except BaseException:
            self._fechar_camera(pipeline)
            raise
        return pipeline, intrinsecos

    @staticmethod
    def _fechar_camera(pipeline):
        if pipeline:
            try:
                pipeline.stop()
            except Exception:
                pass

    def _capturar(self, rs):
        pipeline = None
        try:
            with RedesHailo(self.placas, self.farol) as redes:
                pipeline, intrinsecos = self._abrir_camera(rs)
                ultimo_frame, ruins = None, 0
                while not self.parar.is_set():
                    try:
                        frames = pipeline.wait_for_frames(1000)
                    except Exception as exc:
                        if not self.tolerante:
                            raise
                        self._anotar_falha(exc)
                        frames, ruins = None, 15
                    if frames is not None:
                        color = frames.get_color_frame()
                        numero = color.get_frame_number() if color else None
                        if not color or numero == ultimo_frame:
                            exc = ValueError("Camera frontal sem quadro RGB" if not color
                                             else "Camera frontal repetiu frame")
                            if not self.tolerante:
                                raise exc
                            self._anotar_falha(exc)
                            frames, ruins = None, ruins + 1
                    if frames is None:
                        if ruins >= 15:
                            # Reinicia so a camera, com as redes ja carregadas.
                            self._fechar_camera(pipeline)
                            pipeline = None
                            pipeline, intrinsecos = self._abrir_camera(rs)
                            ultimo_frame, ruins = None, 0
                        continue
                    ultimo_frame, ruins = numero, 0
                    captura = time.monotonic()
                    rgb = np.asanyarray(color.get_data()).copy()
                    resultado_stanley = (False,1500,captura,'Stanley desligado')
                    if self.stanley:
                        # Descartar a memoria da reta antes/depois da manobra.
                        if self.estado != self.estado_stanley:
                            self.stanley.reset()
                            self.estado_stanley = self.estado
                        valido,us,detalhe = self.stanley.processar(rgb,intrinsecos,captura,time.monotonic())
                        resultado_stanley = (valido,us,captura,detalhe)
                    placas, farol, avaliou, anotado, resumo = processar_visao(redes, rgb, self.estado, self.cfg)
                    self.seq += 1
                    with self.lock:
                        self.obs = Observacao(self.seq, captura, placas, farol, avaliou)
                        self.rgb, self.resumo, self.pronto = anotado, resumo, True
                        self.stanley_resultado = resultado_stanley
                        self.falha = None
        finally:
            self._fechar_camera(pipeline)


class DirecaoEstatica:
    """Direcao isolada: CH4 sempre FULL OFF, sem BNO/Hall/armamento."""
    def __init__(self):
        self.stack = ExitStack()
        self.pca = None

    def abrir(self, pulso):
        if type(pulso) is not int or not 1440 <= pulso <= 1560:
            raise ValueError('Centro da direcao fora de 1500 +/- 60 us')
        try:
            from Controle_BT_teste import (acquire_control_lock, conflicting_control_processes,
                PCA_ADDRESS, PWM_FREQUENCY_HZ, set_channel_pulse)
            conflitos = conflicting_control_processes()
            if conflitos:
                raise ValueError('Feche os outros programas de controle: ' + '; '.join(conflitos))
            fd = acquire_control_lock()
            self.stack.callback(os.close, fd)
            import board, busio
            from adafruit_pca9685 import PCA9685
            i2c = busio.I2C(board.SCL, board.SDA)
            self.stack.callback(i2c.deinit)
            self.pca = PCA9685(i2c, address=PCA_ADDRESS)
            self.stack.callback(self.pca.deinit)
            self.pca.channels[4].duty_cycle = 0
            self.pca.frequency = PWM_FREQUENCY_HZ
            set_channel_pulse(self.pca, 0, pulso)
        except BaseException:
            self.close()
            raise

    def close(self):
        try:
            if self.pca:
                try:
                    self.pca.channels[4].duty_cycle = 0
                finally:
                    self.pca.channels[0].duty_cycle = 0
        finally:
            self.pca = None
            self.stack.close()


class AlinhamentoDirecao(threading.Thread):
    def __init__(self, trim_us):
        super().__init__(daemon=True)
        if type(trim_us) is not int or not -60 <= trim_us <= 60:
            raise ValueError('Trim reto deve ser inteiro de -60 a 60 us')
        self.pulso = 1500 + trim_us
        self.parar = threading.Event()
        self.erro = None
        self.estado = 'ALINHANDO DIRECAO — TRACAO DESLIGADA'

    def run(self):
        direcao = DirecaoEstatica()
        try:
            if not self.parar.is_set():
                direcao.abrir(self.pulso)
                self.estado = f'DIRECAO RETA {self.pulso}us — TRACAO DESLIGADA'
                self.parar.wait()
        except Exception as exc:
            self.erro = f'{type(exc).__name__}: {exc}'
        finally:
            try:
                direcao.close()
            except Exception as exc:
                self.erro = f'Falha ao liberar direcao: {exc}'


class HardwareMaster:
    """Dono unico de PCA/BNO/Hall; criado somente ao solicitar sessao real."""
    def __init__(self):
        self.stack = ExitStack()
        self.controller = None
        self.armado = False
        self.pwm_iniciado = False
        # Competicao: ignora calibracao do BNO e aceita perda isolada do Hall.
        self.tolerante = False
        self.hall_perdas_aceitas = 0
        self.hall_aberto = False
        self.hall_reaberto_em = 0.

    def abrir(self, mm_por_pulso):
        try:
            import board, busio
            from adafruit_pca9685 import PCA9685
            from Controle_BT_teste import (acquire_control_lock, conflicting_control_processes,
                PCA_ADDRESS, PWM_FREQUENCY_HZ)
            from bno055_teste import BNO055
            from odometria_teste import PulseCounter, GpiodEdgeSource, DEFAULT_GPIO, DEFAULT_EVENT_BUFFER_SIZE
            from _percurso_rumo import BnoSampler
            from types import SimpleNamespace
            conflitos = conflicting_control_processes()
            if conflitos:
                raise ValueError("Feche os outros programas de controle: " + "; ".join(conflitos))
            fd = acquire_control_lock()
            self.stack.callback(os.close, fd)
            i2c = busio.I2C(board.SCL, board.SDA)
            self.stack.callback(i2c.deinit)
            pca = PCA9685(i2c, address=PCA_ADDRESS)
            self.stack.callback(pca.deinit)
            pca.frequency = PWM_FREQUENCY_HZ
            from _master_tracao import ControladorMaster
            self.controller = ControladorMaster(pca, watchdog_seconds=1)
            self.controller.initialize_off()
            self.bno = BNO055.open_detected("/dev/i2c-1", None)
            self.stack.callback(self.bno.close)
            self.bno.initialize_imuplus()
            self.sampler = BnoSampler(self._ler_bno)
            self.sampler.start()
            self.stack.callback(self.sampler.close)
            self.counter = PulseCounter(6, 6, 1., mm_por_pulso)
            args = SimpleNamespace(gpio=DEFAULT_GPIO, chip=None, offset=None, debounce_ms=0.,
                                   buffer_eventos=DEFAULT_EVENT_BUFFER_SIZE)
            self._criar_hall = lambda: GpiodEdgeSource(args, self.counter)
            self.edges = self._criar_hall()
            self.hall_aberto = True
            self.stack.callback(self._fechar_hall)
        except BaseException:
            self.close()
            raise

    def _ler_bno(self):
        if self.bno.read_operation_mode() != 0x08:
            raise ValueError("BNO fora de IMUPLUS")
        status, erro = self.bno.read_system_health()
        if status != 5 or erro:
            raise ValueError(f"BNO SYS_STAT={status}, SYS_ERR={erro}")
        o, c = self.bno.ler_orientacao(), self.bno.ler_calibracao()
        return (float(o.heading), float(o.pitch), float(o.roll), c.system, c.gyro, c.accel, c.mag)

    def _fechar_hall(self):
        if self.hall_aberto:
            self.hall_aberto = False
            self.edges.close()

    def recuperar(self, agora):
        """Competicao: recria a leitura do Hall se a thread GPIO morreu."""
        if not self.edges.error or agora - self.hall_reaberto_em < .5:
            return
        self.hall_reaberto_em = agora
        try:
            self._fechar_hall()
        except Exception:
            pass
        try:
            self.edges = self._criar_hall()
            self.hall_aberto = True
        except Exception:
            pass  # o erro antigo permanece e o prazo da sessao continua correndo

    def snapshot(self):
        from _percurso_rumo import validate_bno
        if self.edges.error:
            raise ValueError(self.edges.error)
        s = self.counter.snapshot()
        if s.lost_events > self.hall_perdas_aceitas:
            if self.tolerante:
                self.hall_perdas_aceitas = s.lost_events  # acusa uma vez
            raise ValueError("Hall perdeu eventos")
        v, self.imu_timestamp = self.sampler.snapshot_sample()
        # Na corrida de competicao so a orientacao e conferida, nao a calibracao.
        validate_bno((*v[:3], 3, 3, 3, 3) if self.tolerante else v, mode="imuplus")
        return v, int(s.pulses)

    def begin(self):
        self.pwm_iniciado = True
        self.controller.begin_arming()

    def complete(self):
        self.controller.complete_arming()
        self.controller.apply_command("PARADO", time.monotonic(), invert_traction=False, invert_steering=False)
        self.armado = True

    def aplicar(self, frente, pulso, agora):
        if not self.armado or not self.controller.armed or self.controller.requires_stop:
            raise ValueError("Movimento bloqueado: controlador nao armado")
        if not 1054 <= pulso <= 1932:
            raise ValueError("Direcao fora dos limites")
        # Checar prazo ANTES de renovar. O laço de controle independe do Hailo/Tk.
        expirados = self.controller.check_watchdogs(agora)
        if expirados:
            raise ValueError("Watchdog do controlador expirou")
        if frente:
            self.controller._write_steering(pulso)
            self.controller.apply_command("FRENTE", agora, invert_traction=False, invert_steering=False)
        else:
            self.controller.set_traction_neutral()
            self.controller._write_steering(pulso)
            self.controller.last_movement_command_time=agora
            self.controller.watchdog_deadline=agora+self.controller.watchdog_seconds

    def close(self):
        self.armado = False
        erro = None
        if self.controller:
            try:
                if self.pwm_iniciado:
                    self.controller.stop_traction_pwm()
            except Exception as exc:
                erro = str(exc)
            finally:
                try:
                    from Controle_BT_teste import disable_control_channels
                    disable_control_channels(self.controller.pca)
                except Exception as exc:
                    erro = (erro or "") + "; " + str(exc)
            self.controller = None
        self.stack.close()
        if erro:
            raise RuntimeError("Falha ao desabilitar saidas: " + erro)


class SessaoMaster(threading.Thread):
    """Controla em 50Hz; Hailo e Tk nunca renovam PWM diretamente."""
    def __init__(self, cfg, placas, farol, *, permitir_atuacao=False, serial=SERIAL_FRONTAL, registrar=lambda *a, **k: None, teste_lado=None, stanley_path=None, verificar_log=lambda: None):
        super().__init__(daemon=True)
        from _master_estado import MissaoMaster
        self.cfg, self.registrar = cfg, registrar
        self.verificar_log = verificar_log
        self.encerramento = None
        self.motivo_parada = "Parada solicitada pelo operador"
        self.ultima_amostra = {}
        self.ultima_gravacao = 0.
        self.missao = MissaoMaster(cfg, registrar, teste_lado=teste_lado)
        self.teste_lado = teste_lado
        self.visao = VisaoMaster(cfg, placas, farol, serial)
        self.permitir_atuacao = permitir_atuacao
        self.parar = threading.Event()
        self.iniciar = threading.Event()
        self.hardware = None
        self.borda = None
        self.stanley_path = Path(stanley_path) if stanley_path else Path(__file__).with_name("STANLEY_MONTAGEM.json")
        self.estado = "PREPARANDO VISAO"
        self.erro = None
        self.rgb = None
        self.telemetria = ""
        self.aviso = ('', '')
        self.pronto = False
        self.competindo = False
        self.aviso_log = None

    def _checar_log(self):
        try:
            self.verificar_log()
        except Exception as exc:
            if not self.competindo:
                raise
            self.aviso_log = str(exc)

    def _exigir_visao_recente(self, obs, agora):
        if obs is None or not 0 <= agora - obs.instante <= self.cfg.timeout_visao_s:
            falha = self.visao.falha
            raise ValueError('Visao ausente ou vencida' + (f' ({falha})' if falha else ''))

    def _run_diagnostico(self):
        """Camera real e mesma confirmacao/contagem; nao instancia hardware fisico."""
        agora = time.monotonic()
        self.missao.iniciar(agora, None, None, diagnostico=True,
                           aguardar_verde=(self.teste_lado == 'ESQUERDA' and self.cfg.teste_e_semaforo)
                           or (self.teste_lado == 'DIREITA' and self.cfg.teste_d_semaforo))
        anterior = self.visao.snapshot()[0]
        if anterior:
            self.missao.ultima_seq = anterior.sequencia
            self.missao.ultima_captura = anterior.instante
        self.visao.estado = 'DIAGNOSTICO'
        while not self.parar.wait(.02):
            self.verificar_log()
            obs, self.rgb, erro, _ = self.visao.snapshot()
            agora = time.monotonic()
            if erro:
                raise ValueError(erro)
            if obs:
                self.missao.observar(obs, agora, None, None)
            frente, _ = self.missao.atualizar(agora, None, None)
            if frente:
                raise RuntimeError('Diagnostico tentou autorizar movimento')
            self.aviso = self.missao.aviso(agora)
            self.estado = 'DIAGNOSTICO SEM PWM — ' + self.missao.estado
            self.telemetria = (f"Camera real | instrucao {self.missao.instrucao or 'aguardando placa'} | "
                f"sumiu {self.missao.sumidas}/{self.cfg.sumir_frames} | "
                f"rotinas preparadas {self.missao.preparadas_diagnostico} | BNO/Hall nao usados")
            if self.missao.estado == 'FINALIZADO':
                break

    def run(self):
        try:
            from _percurso_rumo import ImuReadiness
            if self.cfg.seguir_borda:
                from _stanley_controle import ControleStanley, carregar
                ajustes = carregar(self.stanley_path)
                if ajustes['serial'] != self.visao.serial:
                    raise ValueError('Stanley e placas devem usar a mesma camera frontal; confira a aba Stanley')
                self.visao.stanley = ControleStanley(ajustes)
                self.registrar('stanley_snapshot', ajustes=ajustes)
            self.visao.start()
            while not self.parar.wait(.02):
                self.verificar_log()
                obs, self.rgb, erro, pronto = self.visao.snapshot()
                if erro:
                    raise ValueError(erro)
                self.pronto = pronto
                self.telemetria = self.visao.resumo
                self.estado = ("VISAO PRONTA — SEGURE START" if self.permitir_atuacao else
                               "DIAGNOSTICO PLACAS + FAROL — SEM PWM") if pronto else "PREPARANDO VISAO"
                if pronto and self.permitir_atuacao and self.cfg.modo_competicao:
                    self.estado += " — COMPETICAO"
                if self.iniciar.is_set():
                    if not pronto:
                        raise ValueError("Aguarde visao pronta")
                    break
            if self.parar.is_set():
                return
            if not self.permitir_atuacao:
                self._run_diagnostico()
                return
            self.verificar_log()
            self.registrar("preparo_sensores",fase="BNO ESTAVEL + HALL IMOVEL")
            self.hardware = HardwareMaster()
            self.hardware.abrir(self.cfg.mm_por_pulso)
            from types import SimpleNamespace
            from dataclasses import asdict
            self.hardware.controller.perfil_movimento=SimpleNamespace(valores=asdict(self.cfg))
            self.hardware.controller.perfil_fixo=True
            readiness = ImuReadiness()
            inicio, base = time.monotonic(), None
            self.estado = "BNO ESTAVEL + HALL IMOVEL"
            while not self.parar.wait(.02):
                self.verificar_log()
                agora = time.monotonic()
                try:
                    v, pulsos = self.hardware.snapshot()
                except (ValueError, RuntimeError):
                    if agora - inicio > 20:
                        raise
                    continue
                if base is None:
                    base = pulsos
                if pulsos != base:
                    raise ValueError("Hall detectou movimento na preparacao")
                readiness.observe(v, self.hardware.imu_timestamp)
                if readiness.ready:
                    break
                if agora - inicio > 20:
                    raise ValueError("BNO nao ficou pronto em20s")
            if self.parar.is_set():
                return
            self.verificar_log()
            self.registrar("armamento_neutro",duracao_s=5.)
            self.hardware.begin()
            self.estado = "NEUTRO — AFASTE-SE 5s"
            if self.parar.wait(5.):
                return
            v, pulsos = self.hardware.snapshot()
            if pulsos != base:
                raise ValueError("Hall moveu durante armamento")
            self.verificar_log()
            self.hardware.complete()
            self.registrar("armamento_concluido")
            self.missao.iniciar(time.monotonic(), v[0], pulsos)
            self.visao.estado = self.missao.estado
            # Descartar qualquer verde contado antes do START/evacuacao.
            anterior = self.visao.snapshot()[0]
            if anterior:
                self.missao.ultima_seq = anterior.sequencia
                self.missao.ultima_captura = anterior.instante
            resultado_borda, instante_borda = None, 0.
            if self.cfg.modo_competicao:
                # Verificacoes anteriores ao START continuam estritas.
                self.competindo = True
                self.hardware.tolerante = True
                self.visao.tolerante = True
                self.registrar('modo_competicao', recuperar_s=COMPETICAO_RECUPERAR_S,
                               sem_faixa_s=COMPETICAO_SEM_FAIXA_S)
            falha_desde = None
            pulso = 1500 + self.cfg.trim_us
            while not self.parar.wait(.02):
                self._checar_log()
                try:
                    v, pulsos = self.hardware.snapshot()
                    obs, self.rgb, erro, _ = self.visao.snapshot()
                    agora = time.monotonic()
                    if erro:
                        raise ValueError(erro)
                    if self.competindo:
                        self._exigir_visao_recente(obs, agora)
                except (ValueError, RuntimeError, OSError) as exc:
                    if not self.competindo:
                        raise
                    agora = time.monotonic()
                    if falha_desde is None:
                        falha_desde = agora
                        self.registrar('competicao_pausa', erro=str(exc), fase=self.missao.estado)
                    elif agora - falha_desde > COMPETICAO_RECUPERAR_S:
                        raise ValueError(f'Falha nao se recuperou em {COMPETICAO_RECUPERAR_S:g} s: {exc}')
                    # Tracao em neutro, mantendo o ultimo estercamento.
                    self.hardware.aplicar(False, pulso, agora)
                    self.hardware.recuperar(agora)
                    self.estado = 'AGUARDANDO SENSOR VOLTAR — NEUTRO'
                    self.telemetria = f'{agora - falha_desde:.1f}/{COMPETICAO_RECUPERAR_S:g}s | {exc}'
                    continue
                if falha_desde is not None:
                    self.missao.retomar(agora, v[0], pulsos, agora - falha_desde)
                    self.registrar('competicao_retomada', pausa_s=agora - falha_desde)
                    falha_desde = None
                self.visao.estado = self.missao.estado
                if obs:
                    self.missao.observar(obs, agora, v[0], pulsos)
                valida, pulso_borda, instante_borda, detalhe = self.visao.snapshot_stanley()
                valida = bool(valida and 0 <= agora-instante_borda <= .4)
                # Retrato deste ciclo, para o registro de falha: a telemetria
                # e amostrada a cada 0,5 s e nao mostra o quadro que parou.
                self.stanley_ciclo = dict(valido=valida, detalhe=detalhe, fase=self.missao.estado,
                    idade_s=agora-instante_borda if self.cfg.seguir_borda else None,
                    carencia_restante_s=max(0., self.missao.carencia_borda_ate-agora))
                frente, pulso = self.missao.atualizar(agora, v[0], pulsos, borda_valida=valida, borda_us=pulso_borda)
                self.aviso = self.missao.aviso(agora)
                self.hardware.aplicar(frente, pulso, agora)
                self.ultima_amostra = dict(fase=self.missao.estado,heading=v[0],hall=pulsos,
                    distancia_m=self.missao.distancia(pulsos),giro=self.missao.giro,
                    direcao_us=pulso,tracao_solicitada=frente,stanley_valido=valida,
                    stanley_detalhe=detalhe,idade_stanley_s=agora-instante_borda if self.cfg.seguir_borda else None,
                    carencia_borda_s=max(0.,self.missao.carencia_borda_ate-agora),
                    quadros_sem_placa=self.missao.sumidas,instrucao=self.missao.instrucao)
                if agora-self.ultima_gravacao >= .5:
                    self.registrar('telemetria',**self.ultima_amostra)
                    self.ultima_gravacao=agora
                if self.missao.estado == 'FINALIZADO':
                    break
                self.estado = self.missao.estado
                self.telemetria = (("LOG COM FALHA (ignorado) | " if self.aviso_log else "") +
                    f"Hall {pulsos} | {self.missao.distancia(pulsos):.2f}m estimados | "
                    f"BNO {v[0]:.1f}° | giro {self.missao.giro:.1f}° | CH0 {pulso}us | "
                    f"sumiu {self.missao.sumidas}/{self.cfg.sumir_frames} | {detalhe if self.cfg.seguir_borda else 'BNO'}")
        except Exception as exc:
            self.fase_erro = self.estado
            self.erro = f"{type(exc).__name__}: {exc}"
            self.estado = "FALHA — " + self.erro
            self.registrar("falha", erro=self.erro, fase=self.estado, traceback=traceback.format_exc(),ultima_amostra=self.ultima_amostra,
                           stanley_ciclo=getattr(self,'stanley_ciclo',None))
        finally:
            fase_final = getattr(self,'fase_erro',getattr(self.missao,'estado',self.estado))
            motivo_final = self.erro or getattr(self.missao,'motivo','') or self.motivo_parada
            if self.parar.is_set() and not self.erro and self.missao.estado not in {'FINALIZADO','FALHA'}:motivo_final=self.motivo_parada
            saidas = 'Sem atuacao PWM nesta sessao'
            self.pronto = False
            self.aviso = ('', '')
            self.visao.parar.set()
            if self.borda:
                self.borda.solicitar_parada()
            if self.hardware:
                try:
                    self.hardware.close()
                    saidas = "Comando de desabilitacao das saidas concluido"
                except Exception as exc:
                    self.erro = (self.erro + "; " if self.erro else "") + str(exc)
                    motivo_final = self.erro
                    saidas = "FALHA AO DESABILITAR SAIDAS — confira a parada fisica"
                    self.estado = "FALHA PARADA — " + self.erro
            if not self.erro:
                concluido = self.teste_lado and self.missao.estado == 'FINALIZADO' and ('concluido' in getattr(self.missao,'motivo','').lower())
                if self.missao.estado not in {'FINALIZADO','FALHA'}:
                    self.missao.parar(time.monotonic(), self.motivo_parada)
                self.estado = (f'TESTE {self.teste_lado} CONCLUIDO' + (' — SEM MOVIMENTO' if not self.hardware else ' — SAIDAS DESABILITADAS')) if concluido else ("FINALIZADO — SAIDAS DESABILITADAS" if self.hardware else "DIAGNOSTICO ENCERRADO — SEM PWM")
            self.encerramento = dict(erro=self.erro,motivo=motivo_final,fase=fase_final,
                saidas=saidas,telemetria=self.telemetria,ultima_amostra=self.ultima_amostra)
            self.registrar("fim", estado=self.estado,**self.encerramento)
            # A sessao so termina quando libera cameras e o VDevice; nao permitir
            # nova preparacao enquanto uma inferencia antiga ainda possui recursos.
            if self.borda:
                self.borda.join()
            if getattr(self.visao,'ident',True) is not None:
                self.visao.join()
