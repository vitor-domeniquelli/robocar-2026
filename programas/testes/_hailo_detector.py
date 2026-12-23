#!/usr/bin/env python3
"""Funcoes puras e backend HailoRT do teste visual de placas."""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
import csv
import re
import subprocess
import time

import numpy as np
from PIL import Image, ImageDraw, ImageFont


TAMANHO_MODELO = 640
CLASSES = (
    "R-25a_esquerda",
    "R-25b_direita",
    "R-26_frente",
    "R-3_sentido-proibido",
    "R-4a_proibido-esquerda",
    "R-4b_proibido-direita",
    "semaforo_amarelo",
    "semaforo_verde",
    "semaforo_vermelho",
)
CORES = (
    (255, 90, 70), (80, 170, 255), (80, 230, 140),
    (255, 205, 55), (220, 100, 255), (80, 230, 230),
    (255, 205, 50), (70, 230, 90), (255, 65, 65),
)
ARQUITETURAS_HAILO = ("hailo8l", "hailo8", "hailo10h")


@dataclass(frozen=True)
class ModeloHailo:
    caminho: Path
    arquitetura: str
    nome: str

    @property
    def rotulo(self) -> str:
        return f"{self.nome} · {self.arquitetura}"


def normalizar_arquitetura(texto: str) -> str | None:
    compacto = re.sub(r"[^A-Z0-9]", "", texto.upper())
    for token, normalizada in (("HAILO10H", "hailo10h"), ("HAILO8L", "hailo8l"), ("HAILO8", "hailo8")):
        if token in compacto:
            return normalizada
    return None


def _executar_hailortcli(argumentos: list[str], timeout: int = 8) -> str:
    try:
        proc = subprocess.run(
            ["hailortcli", *argumentos], capture_output=True, text=True,
            timeout=timeout, check=False,
        )
    except (OSError, subprocess.SubprocessError) as exc:
        raise RuntimeError(f"hailortcli indisponivel: {type(exc).__name__}: {exc}") from exc
    texto = (proc.stdout + "\n" + proc.stderr).replace("\x00", " ")
    if proc.returncode != 0:
        resumo = " ".join(texto.split())[:300]
        raise RuntimeError(f"hailortcli retornou codigo {proc.returncode}: {resumo}")
    return texto


def detectar_arquitetura_hardware() -> tuple[str, str]:
    """Identifica o acelerador fisico; nunca presume arquitetura por compatibilidade."""
    texto = _executar_hailortcli(["fw-control", "identify"])
    arquitetura = normalizar_arquitetura(texto)
    if arquitetura is None:
        raise RuntimeError("Arquitetura do AI HAT nao apareceu na identificacao do HailoRT")
    return arquitetura, " ".join(texto.split())[:240]


def arquitetura_interna_hef(caminho: Path) -> str:
    texto = _executar_hailortcli(["parse-hef", str(caminho)], timeout=15)
    arquitetura = normalizar_arquitetura(texto)
    if arquitetura is None:
        raise RuntimeError(f"Arquitetura interna nao encontrada em {caminho.name}")
    return arquitetura


def _arquitetura_metadata(caminho: Path) -> str | None:
    for linha in caminho.read_text(encoding="utf-8", errors="replace").splitlines():
        achado = re.match(r"\s*hailo_arch\s*:\s*['\"]?([^'\"#\s]+)", linha, re.IGNORECASE)
        if achado:
            return normalizar_arquitetura(achado.group(1))
    return None


def _resumo_rodada_valido(hef: Path, raiz_modelos: Path) -> tuple[bool, str]:
    try:
        relativo = hef.relative_to(raiz_modelos)
    except ValueError:
        return False, "HEF fora da raiz de modelos"
    if not relativo.parts or relativo.parts[0] != "conversions":
        return True, "pacote legado anterior ao versionamento de rodadas"
    if len(relativo.parts) < 4:
        return False, "estrutura de rodada incompleta"
    rodada = raiz_modelos / relativo.parts[0] / relativo.parts[1]
    resumo = rodada / "conversion_summary.csv"
    if not resumo.is_file():
        return False, "rodada sem conversion_summary.csv"
    try:
        with resumo.open(encoding="utf-8", newline="") as stream:
            linhas = list(csv.DictReader(stream))
    except (OSError, csv.Error) as exc:
        return False, f"resumo ilegivel: {exc}"
    esperadas = ["hailo8l", "hailo8", "hailo10h"]
    if [item.get("architecture") for item in linhas] != esperadas:
        return False, "resumo nao contem exatamente as tres arquiteturas"
    if any(item.get("status") != "success" for item in linhas):
        return False, "rodada nao concluiu as tres arquiteturas"
    return True, "rodada completa"


def descobrir_modelos_compativeis(raiz_modelos: Path, arquitetura_hardware: str) -> tuple[list[ModeloHailo], list[str]]:
    """Lista apenas pacotes cujo target, metadata e HEF concordam com o hardware."""
    hardware = normalizar_arquitetura(arquitetura_hardware)
    if hardware is None:
        raise ValueError(f"Arquitetura de hardware invalida: {arquitetura_hardware}")
    validos: list[ModeloHailo] = []
    rejeitados: list[str] = []
    raiz_modelos = Path(raiz_modelos)
    for hef in sorted(raiz_modelos.rglob("*.hef"), key=lambda item: str(item).casefold()):
        rodada_ok, motivo_rodada = _resumo_rodada_valido(hef, raiz_modelos)
        if not rodada_ok:
            rejeitados.append(f"{hef}: {motivo_rodada}")
            continue
        target = hef.with_name("target_architecture.txt")
        metadata = hef.with_name("metadata.yaml")
        if not target.is_file() or not metadata.is_file():
            rejeitados.append(f"{hef}: pacote sem target_architecture.txt ou metadata.yaml")
            continue
        alvo = normalizar_arquitetura(target.read_text(encoding="utf-8", errors="replace"))
        meta = _arquitetura_metadata(metadata)
        try:
            interna = arquitetura_interna_hef(hef)
        except RuntimeError as exc:
            rejeitados.append(f"{hef}: {exc}")
            continue
        if not alvo or not meta or len({alvo, meta, interna}) != 1:
            rejeitados.append(f"{hef}: divergencia target={alvo} metadata={meta} hef={interna}")
            continue
        if interna != hardware:
            rejeitados.append(f"{hef}: {interna} incompatível com hardware {hardware}")
            continue
        validos.append(ModeloHailo(hef, interna, hef.parent.name))
    return validos, rejeitados


def validar_modelo_para_hardware(modelo: ModeloHailo, arquitetura_hardware: str) -> None:
    """Segunda barreira imediatamente antes de abrir o dispositivo."""
    atual, _ = detectar_arquitetura_hardware()
    esperado = normalizar_arquitetura(arquitetura_hardware)
    interna = arquitetura_interna_hef(modelo.caminho)
    if atual != esperado or modelo.arquitetura != esperado or interna != esperado:
        raise RuntimeError(
            f"HEF bloqueado: hardware atual={atual}, detectado na tela={esperado}, "
            f"pacote={modelo.arquitetura}, HEF={interna}"
        )


@dataclass(frozen=True)
class Transformacao:
    escala: float
    deslocamento_x: int
    deslocamento_y: int
    largura_original: int
    altura_original: int


@dataclass(frozen=True)
class Deteccao:
    classe: int
    confianca: float
    x1: float
    y1: float
    x2: float
    y2: float
    nome: str | None = None

    @property
    def rotulo(self) -> str:
        if self.nome is not None:
            return self.nome
        return CLASSES[self.classe] if 0 <= self.classe < len(CLASSES) else f"classe_{self.classe}"


def nomes_modelo(caminho_hef: Path) -> tuple[str, ...]:
    """IDs do pacote selecionado; sem importar/executar YAML."""
    meta = Path(caminho_hef).with_name('metadata.yaml')
    nomes, bloco = {}, False
    for linha in meta.read_text(encoding='utf-8-sig').splitlines():
        if linha.strip() == 'names:':
            bloco = True
            continue
        if bloco:
            m = re.match(r'^\s+(\d+):\s*[\'\"]?([^\'\"#]+?)[\'\"]?\s*$', linha)
            if m:
                nomes[int(m[1])] = m[2]
            elif linha and not linha[0].isspace():
                break
    if not nomes or set(nomes) != set(range(len(nomes))):
        raise ValueError('metadata.yaml precisa informar nomes contiguos por ID')
    return tuple(nomes[i] for i in range(len(nomes)))


def preparar_letterbox(imagem_rgb: np.ndarray) -> tuple[np.ndarray, Transformacao]:
    """Redimensiona sem deformar e completa para 640x640."""
    if imagem_rgb.ndim != 3 or imagem_rgb.shape[2] != 3 or imagem_rgb.dtype != np.uint8:
        raise ValueError("imagem deve ser RGB uint8 HxWx3")
    altura, largura = imagem_rgb.shape[:2]
    if altura <= 0 or largura <= 0:
        raise ValueError("imagem vazia")
    escala = min(TAMANHO_MODELO / largura, TAMANHO_MODELO / altura)
    nova_largura = max(1, round(largura * escala))
    nova_altura = max(1, round(altura * escala))
    dx = (TAMANHO_MODELO - nova_largura) // 2
    dy = (TAMANHO_MODELO - nova_altura) // 2
    redimensionada = np.asarray(
        Image.fromarray(imagem_rgb).resize((nova_largura, nova_altura), Image.Resampling.BILINEAR),
        dtype=np.uint8,
    )
    entrada = np.full((TAMANHO_MODELO, TAMANHO_MODELO, 3), 114, dtype=np.uint8)
    entrada[dy:dy + nova_altura, dx:dx + nova_largura] = redimensionada
    return entrada, Transformacao(escala, dx, dy, largura, altura)


def _desembrulhar_nms(valor):
    """Normaliza a saida Hailo NMS: lote -> classes -> [y1,x1,y2,x2,score]."""
    if isinstance(valor, np.ndarray) and valor.dtype == object:
        valor = valor.tolist()
    if not isinstance(valor, (list, tuple)) or not valor:
        raise ValueError("saida NMS Hailo vazia ou inesperada")
    # InferVStreams retorna uma lista por frame; o teste usa lote 1.
    primeiro = valor[0]
    if isinstance(primeiro, np.ndarray) and primeiro.ndim == 2 and primeiro.shape[-1] >= 5:
        # Algumas versoes omitem a dimensao de lote.
        return valor
    if isinstance(primeiro, np.ndarray) and primeiro.dtype == object:
        primeiro = primeiro.tolist()
    if isinstance(primeiro, (list, tuple)):
        return primeiro
    raise ValueError("estrutura NMS Hailo nao reconhecida")


def interpretar_nms(saidas: dict, transformacao: Transformacao, confianca_minima: float,
                    nomes: tuple[str, ...] | None = None) -> list[Deteccao]:
    if not saidas:
        raise ValueError("HailoRT nao devolveu saidas")
    valor = next(iter(saidas.values()))
    por_classe = _desembrulhar_nms(valor)
    if nomes is not None and len(por_classe) != len(nomes):
        raise ValueError('Numero de classes NMS difere dos nomes do modelo')
    deteccoes: list[Deteccao] = []
    for classe, caixas in enumerate(por_classe):
        matriz = np.asarray(caixas)
        if matriz.size == 0:
            continue
        matriz = matriz.reshape((-1, matriz.shape[-1]))
        if matriz.shape[1] < 5:
            raise ValueError(f"caixa NMS tem {matriz.shape[1]} valores; esperado >=5")
        for linha in matriz:
            y1, x1, y2, x2, score = map(float, linha[:5])
            if score < confianca_minima:
                continue
            # O NMS Hailo usa coordenadas normalizadas no quadro 640x640.
            if max(abs(x1), abs(y1), abs(x2), abs(y2)) <= 2.0:
                x1 *= TAMANHO_MODELO; x2 *= TAMANHO_MODELO
                y1 *= TAMANHO_MODELO; y2 *= TAMANHO_MODELO
            ox1 = (x1 - transformacao.deslocamento_x) / transformacao.escala
            ox2 = (x2 - transformacao.deslocamento_x) / transformacao.escala
            oy1 = (y1 - transformacao.deslocamento_y) / transformacao.escala
            oy2 = (y2 - transformacao.deslocamento_y) / transformacao.escala
            ox1, ox2 = sorted((max(0.0, min(ox1, transformacao.largura_original - 1.0)),
                               max(0.0, min(ox2, transformacao.largura_original - 1.0))))
            oy1, oy2 = sorted((max(0.0, min(oy1, transformacao.altura_original - 1.0)),
                               max(0.0, min(oy2, transformacao.altura_original - 1.0))))
            if ox2 - ox1 >= 2 and oy2 - oy1 >= 2:
                deteccoes.append(Deteccao(classe, score, ox1, oy1, ox2, oy2,
                                         nomes[classe] if nomes is not None else None))
    return sorted(deteccoes, key=lambda item: item.confianca, reverse=True)


def desenhar_deteccoes(imagem_rgb: np.ndarray, deteccoes: list[Deteccao]) -> np.ndarray:
    imagem = Image.fromarray(imagem_rgb.copy())
    desenho = ImageDraw.Draw(imagem)
    try:
        fonte = ImageFont.load_default(size=15)
    except TypeError:  # Pillow antigo da distribuicao
        fonte = ImageFont.load_default()
    for det in deteccoes:
        cor = CORES[det.classe % len(CORES)]
        caixa = (round(det.x1), round(det.y1), round(det.x2), round(det.y2))
        desenho.rectangle(caixa, outline=cor, width=4)
        texto = f"{det.rotulo} {det.confianca * 100:.0f}%"
        bb = desenho.textbbox((caixa[0], caixa[1]), texto, font=fonte, stroke_width=1)
        altura_texto = bb[3] - bb[1] + 6
        y = max(0, caixa[1] - altura_texto)
        desenho.rectangle((caixa[0], y, min(imagem.width - 1, caixa[0] + bb[2] - bb[0] + 8),
                           y + altura_texto), fill=cor)
        desenho.text((caixa[0] + 4, y + 2), texto, fill="black", font=fonte, stroke_width=0)
    return np.asarray(imagem, dtype=np.uint8)


def identificar_hailo_cli() -> str:
    """Retorna a identificacao observada, sem transformar ausencia em modelo presumido."""
    try:
        proc = subprocess.run(
            ["hailortcli", "fw-control", "identify"], capture_output=True, text=True,
            timeout=8, check=False,
        )
    except (OSError, subprocess.SubprocessError) as exc:
        return f"nao identificado ({type(exc).__name__})"
    texto = " ".join((proc.stdout + " " + proc.stderr).replace("\x00", " ").split())
    return texto[:240] if texto else f"hailortcli codigo {proc.returncode}, sem identificacao"


class DetectorHailo:
    """Sessao sincrona HailoRT, criada e usada pela mesma thread da camera."""

    def __init__(self, caminho_hef: Path):
        self.caminho_hef = Path(caminho_hef)
        self.dispositivo = None
        self.configurado = None
        self.pipeline = None
        self.ativacao = None
        self.input_name = ""
        self.output_names: tuple[str, ...] = ()
        self.identificacao = identificar_hailo_cli()

    def __enter__(self):
        if not self.caminho_hef.is_file():
            raise FileNotFoundError(f"HEF ausente: {self.caminho_hef}")
        try:
            from hailo_platform import (  # type: ignore
                HEF, VDevice, InferVStreams, InputVStreamParams,
                OutputVStreamParams, FormatType,
            )
        except ImportError as exc:
            raise RuntimeError("Pacote Python hailo_platform ausente; instale o runtime oficial Hailo") from exc
        hef = HEF(str(self.caminho_hef))
        entradas = hef.get_input_vstream_infos()
        saidas = hef.get_output_vstream_infos()
        if len(entradas) != 1:
            raise RuntimeError(f"HEF tem {len(entradas)} entradas; esperado 1")
        forma = tuple(int(v) for v in entradas[0].shape)
        if forma != (TAMANHO_MODELO, TAMANHO_MODELO, 3):
            raise RuntimeError(f"entrada HEF inesperada: {forma}; esperado (640,640,3)")
        self.input_name = entradas[0].name
        self.output_names = tuple(item.name for item in saidas)
        self.dispositivo = VDevice()
        self.configurado = self.dispositivo.configure(hef)[0]
        parametros_in = InputVStreamParams.make_from_network_group(
            self.configurado, format_type=FormatType.UINT8,
        )
        parametros_out = OutputVStreamParams.make_from_network_group(
            self.configurado, format_type=FormatType.FLOAT32,
        )
        self.pipeline = InferVStreams(self.configurado, parametros_in, parametros_out, tf_nms_format=False)
        self.pipeline.__enter__()
        self.ativacao = self.configurado.activate()
        self.ativacao.__enter__()
        return self

    def inferir(self, entrada_rgb_640: np.ndarray) -> tuple[dict, float]:
        if self.pipeline is None:
            raise RuntimeError("Detector Hailo nao inicializado")
        if entrada_rgb_640.shape != (TAMANHO_MODELO, TAMANHO_MODELO, 3):
            raise ValueError("entrada do Hailo deve ser 640x640x3")
        inicio = time.perf_counter()
        saidas = self.pipeline.infer({self.input_name: entrada_rgb_640[None, ...]})
        return saidas, time.perf_counter() - inicio

    def __exit__(self, exc_type, exc, tb):
        if self.ativacao is not None:
            self.ativacao.__exit__(exc_type, exc, tb)
            self.ativacao = None
        if self.pipeline is not None:
            self.pipeline.__exit__(exc_type, exc, tb)
            self.pipeline = None
        if self.dispositivo is not None:
            self.dispositivo.release()
            self.dispositivo = None
        return False
