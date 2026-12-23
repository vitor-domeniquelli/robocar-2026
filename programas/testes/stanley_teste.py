#!/usr/bin/env python3
"""Seguimento da borda direita por ponto de fuga, com a lei de Stanley.

A deteccao e o controle vieram do simulador, pelo robocar-2026
(robot/vision.py e robot/decision.py): segmentos de reta brancos achados por
Canny+Hough sao extrapolados ate o horizonte; o ponto de fuga da o angulo psi
entre o carro e a faixa, e a inclinacao do segmento da a distancia lateral d.
Nada aqui supoe que a faixa corre de cima para baixo na imagem, entao serve
para a camera montada olhando para frente.

Isso e diferente do seguidor_borda_branca_teste deste projeto, que varre
fileira por fileira e precisa da camera apontada para o chao. Aquele programa
continua como estava; este nao mexe nele.

ATUACAO: este programa pode comandar o carrinho. Nenhum modulo de hardware e
importado ate alguem segurar ARMAR por 2 s com borda valida na tela. Perder a
borda para o carrinho; nao existe rotina de recuperacao aqui.

NAO CALIBRADO: a relacao angulo de roda para pulso e os ganhos nao foram
ajustados em pista. Altura e inclinacao da camera precisam ser medidas e
ajustadas na tela, em MONTAGEM.
"""
from __future__ import annotations

if __name__ == "__main__":
    import sys as _sys_sim
    if any(a in ("-simulacao", "--simulacao", "--simular") for a in _sys_sim.argv[1:]):
        from _simulacao_local import preparar_execucao
        preparar_execucao(__file__)

import argparse
import collections
import dataclasses
import json
import math
import os
import queue
import signal
import time
import traceback
import uuid
import tkinter as tk
from pathlib import Path

import numpy as np

import _borda_fuga as fuga
from _display_ui import configurar_janela_touch, excluir_widget_do_gesto_saida
from _log_assincrono_ir import EventLog
from _perfil_movimento import carregar_perfil, pulso_visual
from _seguimento_linha import ConfigDirecao, angulo_para_pulso
from seguidor_borda_branca_teste import ALTURA, CameraRGB, LARGURA
from stanley_diagnostico import GRAU, conferir_sem_atuacao

INTERVALO_LACO_MS = 40
FUNDO = "#11151a"
PAINEL = "#1b222a"

# Ganhos da lei do simulador. k_psi e v_suave ficam fixos como no config.yaml
# de la; k_d e o knob "Ganho", que e o que muda a agressividade na pratica.
K_PSI = 1.0
V_SUAVE_M_S = 0.10
VELOCIDADES = (0.10, 0.15, 0.20, 0.30, 0.45, 0.60)
GANHOS = (0.5, 1.0, 2.0, 3.0, 4.0, 6.0)
# Filtro exponencial sobre psi e d. 0 = cru, como sai do Hough quadro a
# quadro; 0,85 = bem pesado. Nao inventa borda: so suaviza a que existe.
SUAVIZACOES = (0.0, 0.3, 0.5, 0.7, 0.85)
# Quantos quadros seguidos sem faixa valida o carro aceita antes de parar.
# Enquanto tolera, segue esterçando com a ultima leitura boa. A 40 ms por
# quadro, 12 quadros sao 0,48 s.
TOLERANCIAS_QUADROS = (0, 3, 6, 12, 25)
# Minimo de segmentos concordantes para o portao aceitar o quadro.
MINIMOS_SEGMENTOS = (1, 2, 3)
# Depois disso o valor suavizado e velho demais e o filtro recomeca.
IDADE_MAXIMA_SUAVIZACAO_S = 0.5
# Janela do contador de acerto mostrado na tela.
JANELA_TAXA = 50

# Camera de cima, a mesma que o MASTER usa para placas. Este algoritmo e
# para camera olhando para frente, entao o padrao e ela, nao a do piso.
CAMERA_FRONTAL_SERIAL = "920312072189"

# Montagem e parametros de deteccao, ajustaveis na tela porque dependem de
# onde a camera foi parafusada. Os padroes sao os do simulador.
ARQUIVO_MONTAGEM = Path(__file__).resolve().parent / "STANLEY_MONTAGEM.json"
# Diario do ensaio, uma linha JSON por evento. Mesmo padrao dos outros
# testes; a escrita vai para uma thread separada porque fsync dentro do
# laco de controle ja atrasou o ciclo do seguidor IR (CC315328).
ARQUIVO_EVENTOS = Path(__file__).resolve().parent / "STANLEY_EVENTOS.jsonl"
PASSO_ALTURA_CM = 0.5
LIMITE_ALTURA_CM = (5.0, 150.0)
PASSO_INCLINACAO_DEG = 1.0
LIMITE_INCLINACAO_DEG = (0.0, 89.0)
PASSO_D_ALVO_CM = 0.5
LIMITE_D_ALVO_CM = (5.0, 60.0)
PASSO_LIMIAR = 5
LIMITE_LIMIAR = (60, 250)
PASSO_MARGEM_PX = 5
LIMITE_MARGEM_PX = (0, 240)

# Atuacao: mesma sequencia ja validada no carrinho pelo seguidor de borda.
TEMPO_SEGURAR_ARMAR_S = 2.0
TEMPO_NEUTRO_ARMAMENTO_S = 2.0
TEMPO_NEUTRO_CONFIRMADO_S = 0.5


def _indice_mais_perto(opcoes, valor) -> int:
    """Indice da opcao mais proxima do valor salvo; nunca estoura."""
    try:
        alvo = float(valor)
    except (TypeError, ValueError):
        alvo = float(opcoes[0])
    return min(range(len(opcoes)), key=lambda i: abs(float(opcoes[i]) - alvo))


def montagem_padrao() -> dict:
    p = fuga.ParametrosBorda()
    return {
        "serial": CAMERA_FRONTAL_SERIAL,
        "altura_m": 0.20,
        "inclinacao_deg": 10.0,
        "d_alvo_m": 0.20,
        "limiar_branco": p.limiar_branco,
        "margem_horizonte_px": p.margem_horizonte_px,
        "minimo_segmentos": p.minimo_segmentos,
        "quadros_tolerados": 12,
        "aceitar_so_esquerda": p.aceitar_so_esquerda,
    }


def carregar_montagem(caminho: Path = ARQUIVO_MONTAGEM) -> tuple[dict, str]:
    """Le a montagem salva. Devolve sempre algo usavel, mais um aviso."""
    base = montagem_padrao()
    if not caminho.is_file():
        return base, ""
    try:
        dados = json.loads(caminho.read_text(encoding="utf-8"))
        if not isinstance(dados, dict):
            raise ValueError("conteudo nao e um objeto JSON")
        if "serial" in dados:
            base["serial"] = str(dados["serial"])
        for chave, conversor in (("altura_m", float), ("inclinacao_deg", float),
                                 ("d_alvo_m", float), ("limiar_branco", int),
                                 ("margem_horizonte_px", int),
                                 ("minimo_segmentos", int),
                                 ("quadros_tolerados", int), ("velocidade_m_s", float),
                                 ("k_d", float), ("suavizacao", float)):
            if chave in dados:
                base[chave] = conversor(dados[chave])
        if isinstance(dados.get("aceitar_so_esquerda"), bool):
            base["aceitar_so_esquerda"] = dados["aceitar_so_esquerda"]
    except Exception as erro:
        return montagem_padrao(), f"{caminho.name} ignorado ({erro}); usando os padroes"
    return base, ""


def seriais_presentes() -> list[str]:
    """Enumera as D435i ligadas. Nao abre pipeline nem move nada."""
    try:
        from seguidor_borda_branca_teste import carregar_sdk
        rs = carregar_sdk()
        return sorted(d.get_info(rs.camera_info.serial_number)
                      for d in rs.context().query_devices())
    except Exception:
        return []


class Atuacao:
    """Dona exclusiva do PCA9685. Fechada ate armar, FULL OFF em toda saida.

    Os imports de hardware ficam dentro de abrir() de proposito: enquanto o
    pesquisador nao armar, nenhum modulo de atuacao entra em sys.modules.
    """

    def __init__(self) -> None:
        self.controller = None
        self.pca = None
        self.i2c = None
        self.lock_fd = None

    @property
    def aberta(self) -> bool:
        return self.controller is not None

    def abrir(self) -> None:
        from Controle_BT_teste import (
            PCA_ADDRESS, PWM_FREQUENCY_HZ, VehicleController,
            acquire_control_lock, conflicting_control_processes,
        )
        conflitos = conflicting_control_processes()
        if conflitos:
            raise RuntimeError("outro teste de controle esta ativo: " + "; ".join(conflitos))
        self.lock_fd = acquire_control_lock()
        import board
        from adafruit_pca9685 import PCA9685
        self.i2c = board.I2C()
        self.pca = PCA9685(self.i2c, address=PCA_ADDRESS)
        self.pca.frequency = PWM_FREQUENCY_HZ
        self.controller = VehicleController(self.pca, watchdog_seconds=1)
        self.controller.initialize_off()
        self.controller.begin_arming()

    def confirmar_neutro(self, agora: float) -> str:
        if self.controller is None:
            raise RuntimeError("atuacao fechada")
        self.controller.complete_arming()
        return self.controller.apply_command(
            "PARADO", agora, invert_traction=False, invert_steering=False,
        )

    def dirigir(self, pulso_us: int, perfil, agora: float) -> None:
        """Esterco pelo Stanley, tracao no mesmo degrau minimo ja adotado."""
        if self.controller is None:
            raise RuntimeError("atuacao fechada")
        if not 1054 <= int(pulso_us) <= 1932:
            raise ValueError(f"pulso de direcao fora do limite: {pulso_us}")
        self.controller._write_steering(pulso_visual(int(pulso_us), perfil))
        mensagem = self.controller.apply_command(
            "FRENTE", agora, invert_traction=False, invert_steering=False,
        )
        from Controle_BT_teste import TRACTION_FORWARD_US
        if self.controller.traction_us != TRACTION_FORWARD_US:
            raise RuntimeError(f"F nao aplicado: {mensagem}; CH4={self.controller.traction_us}")

    def fechar(self) -> str:
        """Sempre tenta neutro e FULL OFF, mesmo se um passo falhar."""
        problemas = []
        if self.controller is not None:
            try:
                self.controller.apply_command(
                    "PARADO", time.monotonic(), invert_traction=False, invert_steering=False,
                )
            except Exception as erro:
                problemas.append(f"neutro: {erro}")
        if self.pca is not None:
            try:
                from Controle_BT_teste import disable_control_channels
                disable_control_channels(self.pca)
            except Exception as erro:
                problemas.append(f"full off: {erro}")
        if self.lock_fd is not None:
            try:
                os.close(self.lock_fd)
            except Exception as erro:
                problemas.append(f"lock: {erro}")
        self.controller = None
        self.pca = None
        self.i2c = None
        self.lock_fd = None
        return "; ".join(problemas)


class Aplicacao:
    """Janela do ensaio. Nenhum caminho energiza nada sem passar por ARMAR."""

    def __init__(self, root: tk.Tk, simular: bool, montagem: dict,
                 aviso_montagem: str = "", permitir_atuacao: bool = False, *, embutido=False,
                 montagem_path=None, pode_usar=lambda: True, qa=False) -> None:
        self.root = root
        self.embutido = embutido
        self.montagem_path = Path(montagem_path) if montagem_path else ARQUIVO_MONTAGEM
        self.pode_usar = pode_usar
        self.encerrado = False
        self.simular = simular
        self.camera = None
        self.quadros = 0
        self.detectados = 0
        self.instante_anterior = None
        self.angulo_anterior = 0.0

        self.camera_serial = str(montagem["serial"])
        self.altura_m = float(montagem["altura_m"])
        self.inclinacao_deg = float(montagem["inclinacao_deg"])
        self.d_alvo_m = float(montagem["d_alvo_m"])
        self.limiar_branco = int(montagem["limiar_branco"])
        self.margem_horizonte_px = int(montagem["margem_horizonte_px"])
        self.aceitar_so_esquerda = bool(montagem.get("aceitar_so_esquerda", True))
        self.aviso_montagem = aviso_montagem
        self.seriais = [] if qa or simular else seriais_presentes()
        self.paradas = 0
        self.janela_aviso = None
        self.controles_ajuste = []
        # Se a camera salva nao estiver ligada e houver exatamente uma outra,
        # usa essa e avisa; a geometria salva continua sendo a de antes.
        if len(self.seriais) == 1 and self.camera_serial not in self.seriais:
            ausente = self.camera_serial
            self.camera_serial = self.seriais[0]
            recado = (f"camera {ausente[-4:]} nao esta ligada; usando "
                      f"{self.camera_serial[-4:]}. Confira a MONTAGEM.")
            self.aviso_montagem = (f"{aviso_montagem} | {recado}"
                                   if aviso_montagem else recado)

        self.indice_velocidade = _indice_mais_perto(VELOCIDADES, montagem.get("velocidade_m_s", .15))
        self.indice_ganho = _indice_mais_perto(GANHOS, montagem.get("k_d", 2.))
        self.indice_suavizacao = _indice_mais_perto(SUAVIZACOES, montagem.get("suavizacao", .5))
        self.indice_tolerancia = _indice_mais_perto(
            TOLERANCIAS_QUADROS, montagem["quadros_tolerados"])
        self.indice_minimo_segmentos = _indice_mais_perto(
            MINIMOS_SEGMENTOS, montagem["minimo_segmentos"])
        # Memoria curta da percepcao: ultima faixa valida e quantos quadros
        # seguidos ja se passaram sem nenhuma.
        self.faixa_memoria = None
        self.quadros_sem_faixa = 0
        self.quadros_de_memoria = 0
        self.historico = collections.deque(maxlen=JANELA_TAXA)
        self.psi_suave = None
        self.erro_suave = None
        self.instante_suave = None
        self.ultima_borda = None
        self.ultimo_quadro_s = None
        self.ultimo_pulso = None

        self.log = None
        self.sessao = uuid.uuid4().hex[:8]
        self.falha_log = None
        self.perdido_desde = None
        self.quadros_no_estado = 0
        self.ultimo_portao = None

        self.permitir_atuacao = permitir_atuacao
        self.atuacao = Atuacao()
        self.perfil_movimento = None
        self.armando = False
        self.movimento_armado = False
        self.inicio_pressao_armar = None
        self.job_armamento = None
        self.atuacao_var = tk.StringVar(
            value="SOMENTE LEITURA - NENHUM ATUADOR" if not permitir_atuacao
            else "DESARMADO - FULL OFF")

        if not embutido:
            configurar_janela_touch(root)

        cabecalho = tk.Frame(root, bg=FUNDO)
        cabecalho.pack(fill="x", padx=8, pady=(6, 2))
        tk.Label(cabecalho, text="Stanley - borda por ponto de fuga", bg=FUNDO,
                 fg="white", font=("Sans", -20, "bold")).pack(side="left")
        tk.Label(cabecalho, textvariable=self.atuacao_var, bg="#7a1420", fg="white",
                 font=("Sans", -14, "bold"), padx=8, pady=2).pack(side="right")

        corpo = tk.Frame(root, bg=FUNDO)
        corpo.columnconfigure(0, weight=1)
        corpo.rowconfigure(0, weight=1)
        self.canvas = tk.Canvas(corpo, bg="black", highlightthickness=0)
        self.canvas.grid(row=0, column=0, sticky="nsew")

        lateral = tk.Frame(corpo, bg=PAINEL, padx=8, pady=1)
        lateral.grid(row=0, column=1, sticky="nsew", padx=(8, 0))

        # O estado fica FORA da lateral, numa faixa de largura inteira com
        # altura fixa de 2 linhas. Dentro da lateral ele roubava altura dos
        # botoes de ajuste quando o texto quebrava em duas linhas, e era isso
        # que espremia o "Memoria qd" a 6 px na tela de 853x480.
        self.estado = tk.StringVar(value="PARADO - camera fechada")
        self.rotulo_estado = tk.Label(root, textvariable=self.estado, bg=FUNDO,
                                      fg="#ffe45c", font=("Sans", -14, "bold"),
                                      wraplength=830, justify="left",
                                      anchor="w", height=2)

        self.painel_stanley = tk.Frame(lateral, bg=PAINEL)
        self.painel_stanley.pack(anchor="w", fill="x")
        self.metricas = tk.StringVar(value=self._texto_metricas(None, None))
        tk.Label(self.painel_stanley, textvariable=self.metricas, bg=PAINEL,
                 fg="white", font=("Monospace", -14), justify="left").pack(anchor="w")
        ajustes = tk.Frame(self.painel_stanley, bg=PAINEL)
        ajustes.pack(anchor="w", fill="x")
        self.rotulo_velocidade = tk.StringVar()
        self.rotulo_ganho = tk.StringVar()
        self.rotulo_d_alvo = tk.StringVar()
        self.rotulo_suavizacao = tk.StringVar()
        self.rotulo_tolerancia = tk.StringVar()
        self.rotulo_minimo_segmentos = tk.StringVar()
        self._linha_ajuste(ajustes, "Velocidade", self.rotulo_velocidade, self._mudar_velocidade)
        self._linha_ajuste(ajustes, "Ganho k_d", self.rotulo_ganho, self._mudar_ganho)
        self._linha_ajuste(ajustes, "d alvo cm", self.rotulo_d_alvo, self._mudar_d_alvo)
        self._linha_ajuste(ajustes, "Suavizar", self.rotulo_suavizacao, self._mudar_suavizacao)
        self._linha_ajuste(ajustes, "Memoria qd", self.rotulo_tolerancia,
                           self._mudar_tolerancia)

        self.var_so_esquerda = tk.BooleanVar(master=root, value=self.aceitar_so_esquerda)
        caixa_esquerda = tk.Checkbutton(
            ajustes, text="ACEITAR SO ESQUERDA", variable=self.var_so_esquerda,
            command=self._mudar_so_esquerda, bg=PAINEL, fg="white",
            selectcolor="#11151a", activebackground=PAINEL, activeforeground="white",
            font=("Sans", -14, "bold"), anchor="w", pady=0)
        caixa_esquerda.pack(anchor="w", fill="x")
        self.controles_ajuste.append(("so esquerda", caixa_esquerda))
        excluir_widget_do_gesto_saida(caixa_esquerda)

        self.painel_montagem = tk.Frame(lateral, bg=PAINEL)
        tk.Label(self.painel_montagem, text="MONTAGEM DA CAMERA", bg=PAINEL,
                 fg="#8ecae6", font=("Sans", -13, "bold")).pack(anchor="w", pady=(0, 2))
        self.rotulo_camera = tk.StringVar()
        self.rotulo_altura = tk.StringVar()
        self.rotulo_inclinacao = tk.StringVar()
        self.rotulo_limiar = tk.StringVar()
        self.rotulo_margem = tk.StringVar()
        for titulo, variavel, acao in (
            ("Camera", self.rotulo_camera, self._mudar_camera),
            ("Altura cm", self.rotulo_altura, self._mudar_altura),
            ("Inclin gr", self.rotulo_inclinacao, self._mudar_inclinacao),
            ("Limiar", self.rotulo_limiar, self._mudar_limiar),
            ("Margem px", self.rotulo_margem, self._mudar_margem),
            ("Min segm", self.rotulo_minimo_segmentos, self._mudar_minimo_segmentos),
        ):
            self._linha_ajuste(self.painel_montagem, titulo, variavel, acao)
        tk.Label(self.painel_montagem,
                 text=("Altura da lente ate o chao, inclinacao" + chr(10)
                       + "abaixo da horizontal, margem = px sob o" + chr(10)
                       + "horizonte. Salva em STANLEY_MONTAGEM."),
                 bg=PAINEL, fg="#adb5bd", font=("Sans", -11),
                 justify="left").pack(anchor="w", pady=(4, 0))

        self._atualizar_rotulos()
        if self.aviso_montagem:
            self.estado.set(self.aviso_montagem)

        # O rodape entra ANTES do corpo, empacotado por baixo: assim nenhuma
        # quantidade de conteudo na lateral consegue esconder os botoes.
        # Era isso que escondia ARMAR, PARAR e SAIR na tela de 853x480.
        rodape = tk.Frame(root, bg=FUNDO)
        rodape.pack(side="bottom", fill="x", padx=8, pady=(2, 8))
        self.rotulo_estado.pack(side="top", fill="x", padx=8)
        corpo.pack(fill="both", expand=True, padx=8, pady=(0, 4))
        self.botao_camera = tk.Button(
            rodape, text="ABRIR CAMERA", font=("Sans", -15, "bold"), bg="#2d6a4f",
            fg="white", activebackground="#1b4332", command=self.alternar_camera, height=2)
        self.botao_camera.pack(side="left", fill="x", expand=True, padx=(0, 4))
        excluir_widget_do_gesto_saida(self.botao_camera)
        self.botao_montagem = tk.Button(
            rodape, text="MONTAGEM", font=("Sans", -15, "bold"), bg="#34495e",
            fg="white", command=self.alternar_montagem, height=2, width=11)
        self.botao_montagem.pack(side="left", padx=(0, 4))
        excluir_widget_do_gesto_saida(self.botao_montagem)
        self.botao_armar = tk.Button(
            rodape, text="SEGURE 2 s" + chr(10) + "PARA ARMAR", font=("Sans", -12, "bold"),
            bg="#7a1420", fg="white", state="disabled", height=2, width=12)
        self.botao_armar.pack(side="left", padx=(0, 4))
        self.botao_armar.bind("<ButtonPress-1>", self._pressionar_armar)
        self.botao_armar.bind("<ButtonRelease-1>", self._soltar_armar)
        excluir_widget_do_gesto_saida(self.botao_armar)
        self.botao_parar = tk.Button(
            rodape, text="PARAR", font=("Sans", -15, "bold"), bg="#b5171f", fg="white",
            state="disabled", height=2, width=7,
            command=lambda: self.parar_movimento("parada solicitada"))
        self.botao_parar.pack(side="left", padx=(0, 4))
        excluir_widget_do_gesto_saida(self.botao_parar)
        self.botao_sair = tk.Button(rodape, text="SAIR", font=("Sans", -15, "bold"),
                                    bg="#495057", fg="white", command=self.fechar,
                                    height=2, width=7)
        self.botao_sair.pack(side="right")
        excluir_widget_do_gesto_saida(self.botao_sair)

        if not embutido:
            self.root.protocol("WM_DELETE_WINDOW", self.fechar)
        else:
            cabecalho.pack_forget()
            tk.Label(self.painel_stanley,text="SALVAR vale para o MASTER.",bg=PAINEL,fg="#adb5bd",font=("Sans",-11)).pack(anchor="w")
            self.botao_sair.configure(text="SALVAR", command=self._guardar_montagem)
            self.rotulo_estado.configure(height=2, font=("Sans", -12, "bold"))
        self.root.after(INTERVALO_LACO_MS, self._laco)

    # ---------------- ajustes ----------------

    def _linha_ajuste(self, pai, titulo, variavel, acao) -> None:
        linha = tk.Frame(pai, bg=PAINEL)
        self.controles_ajuste.append((titulo, linha))
        linha.pack(anchor="w", fill="x", pady=1)
        tk.Label(linha, text=titulo, bg=PAINEL, fg="white", font=("Sans", -13),
                 width=10, anchor="w").pack(side="left")
        menos = tk.Button(linha, text="-", font=("Sans", -14, "bold"), width=3,
                          command=lambda: acao(-1))
        menos.pack(side="left")
        tk.Label(linha, textvariable=variavel, bg=PAINEL, fg="#8ecae6",
                 font=("Monospace", -14, "bold"), width=8).pack(side="left")
        mais = tk.Button(linha, text="+", font=("Sans", -14, "bold"), width=3,
                         command=lambda: acao(1))
        mais.pack(side="left")
        excluir_widget_do_gesto_saida(menos)
        excluir_widget_do_gesto_saida(mais)

    @property
    def velocidade(self) -> float:
        return VELOCIDADES[self.indice_velocidade]

    @property
    def ganho(self) -> float:
        return GANHOS[self.indice_ganho]

    @property
    def suavizacao(self) -> float:
        return SUAVIZACOES[self.indice_suavizacao]

    @property
    def quadros_tolerados(self) -> int:
        return TOLERANCIAS_QUADROS[self.indice_tolerancia]

    @property
    def minimo_segmentos(self) -> int:
        return MINIMOS_SEGMENTOS[self.indice_minimo_segmentos]

    def _atualizar_rotulos(self) -> None:
        self.rotulo_velocidade.set(f"{self.velocidade:.2f} m/s")
        self.rotulo_ganho.set(f"{self.ganho:.2f}")
        self.rotulo_suavizacao.set(f"{self.suavizacao:.2f}")
        self.rotulo_tolerancia.set(f"{self.quadros_tolerados:d} qd")
        self.rotulo_minimo_segmentos.set(f"{self.minimo_segmentos:d}")
        self.rotulo_d_alvo.set(f"{self.d_alvo_m * 100:.1f}")
        self.rotulo_camera.set(self.camera_serial[-4:])
        self.rotulo_altura.set(f"{self.altura_m * 100:.1f}")
        self.rotulo_inclinacao.set(f"{self.inclinacao_deg:.0f}")
        self.rotulo_limiar.set(f"{self.limiar_branco:d}")
        self.rotulo_margem.set(f"{self.margem_horizonte_px:d}")

    def alternar_montagem(self) -> None:
        if self.painel_montagem.winfo_ismapped():
            self.painel_montagem.pack_forget()
            self.painel_stanley.pack(anchor="w", fill="x")
            self.botao_montagem.configure(text="MONTAGEM")
        else:
            self.painel_stanley.pack_forget()
            self.painel_montagem.pack(anchor="w", fill="x")
            self.botao_montagem.configure(text="STANLEY")

    def _mudar_velocidade(self, passo: int) -> None:
        self.indice_velocidade = max(0, min(len(VELOCIDADES) - 1,
                                            self.indice_velocidade + passo))
        self._guardar_montagem()

    def _mudar_ganho(self, passo: int) -> None:
        self.indice_ganho = max(0, min(len(GANHOS) - 1, self.indice_ganho + passo))
        self._guardar_montagem()

    def _mudar_suavizacao(self, passo: int) -> None:
        self.indice_suavizacao = max(0, min(len(SUAVIZACOES) - 1,
                                            self.indice_suavizacao + passo))
        self._esquecer_suavizacao()
        self._guardar_montagem()

    def _mudar_tolerancia(self, passo: int) -> None:
        self.indice_tolerancia = max(0, min(len(TOLERANCIAS_QUADROS) - 1,
                                            self.indice_tolerancia + passo))
        self._guardar_montagem()

    def _mudar_minimo_segmentos(self, passo: int) -> None:
        self.indice_minimo_segmentos = max(0, min(len(MINIMOS_SEGMENTOS) - 1,
                                                  self.indice_minimo_segmentos + passo))
        self._guardar_montagem()

    def _mudar_so_esquerda(self) -> None:
        self.aceitar_so_esquerda = bool(self.var_so_esquerda.get())
        # A memoria pode ter vindo de um quadro que a nova opcao recusa.
        self._esquecer_memoria()
        self._esquecer_suavizacao()
        self._guardar_montagem()

    def _esquecer_memoria(self) -> None:
        self.faixa_memoria = None
        self.quadros_sem_faixa = 0

    def _esquecer_suavizacao(self) -> None:
        self.psi_suave = None
        self.erro_suave = None
        self.instante_suave = None

    def _suavizar(self, faixa, instante: float):
        """Filtro exponencial sobre psi e o erro lateral; devolve o que usar.

        Suaviza so o que vai para o controle. As distancias de cada lado
        continuam cruas no painel, senao o pesquisador nao consegue conferir
        com a trena o que a tela mostra.
        """
        alfa = self.suavizacao
        velho = (self.instante_suave is None
                 or instante - self.instante_suave > IDADE_MAXIMA_SUAVIZACAO_S)
        if alfa <= 0.0 or velho or self.psi_suave is None:
            self.psi_suave, self.erro_suave = faixa.psi_rad, faixa.erro_lateral_m
        else:
            self.psi_suave = alfa * self.psi_suave + (1 - alfa) * faixa.psi_rad
            self.erro_suave = (alfa * self.erro_suave
                               + (1 - alfa) * faixa.erro_lateral_m)
        self.instante_suave = instante
        return dataclasses.replace(faixa, psi_rad=self.psi_suave,
                                   erro_lateral_m=self.erro_suave)

    def _mudar_camera(self, passo: int) -> None:
        opcoes = list(self.seriais) or [self.camera_serial]
        if self.camera_serial not in opcoes:
            opcoes = [self.camera_serial] + opcoes
        self.camera_serial = opcoes[(opcoes.index(self.camera_serial) + passo) % len(opcoes)]
        self._guardar_montagem()

    def _mudar_altura(self, passo: int) -> None:
        minimo, maximo = LIMITE_ALTURA_CM
        cm = self.altura_m * 100 + passo * PASSO_ALTURA_CM
        self.altura_m = max(minimo, min(maximo, cm)) / 100.0
        self._guardar_montagem()

    def _mudar_inclinacao(self, passo: int) -> None:
        minimo, maximo = LIMITE_INCLINACAO_DEG
        self.inclinacao_deg = max(minimo, min(maximo,
                                              self.inclinacao_deg + passo * PASSO_INCLINACAO_DEG))
        self._guardar_montagem()

    def _mudar_d_alvo(self, passo: int) -> None:
        minimo, maximo = LIMITE_D_ALVO_CM
        cm = self.d_alvo_m * 100 + passo * PASSO_D_ALVO_CM
        self.d_alvo_m = max(minimo, min(maximo, cm)) / 100.0
        self._guardar_montagem()

    def _mudar_limiar(self, passo: int) -> None:
        minimo, maximo = LIMITE_LIMIAR
        self.limiar_branco = int(max(minimo, min(maximo,
                                                 self.limiar_branco + passo * PASSO_LIMIAR)))
        self._guardar_montagem()

    def _mudar_margem(self, passo: int) -> None:
        minimo, maximo = LIMITE_MARGEM_PX
        self.margem_horizonte_px = int(max(minimo, min(maximo,
                                                       self.margem_horizonte_px + passo * PASSO_MARGEM_PX)))
        self._guardar_montagem()

    def montagem_atual(self) -> dict:
        return {
            "serial": self.camera_serial,
            "altura_m": round(self.altura_m, 4),
            "inclinacao_deg": round(self.inclinacao_deg, 2),
            "d_alvo_m": round(self.d_alvo_m, 4),
            "limiar_branco": int(self.limiar_branco),
            "margem_horizonte_px": int(self.margem_horizonte_px),
            "minimo_segmentos": int(self.minimo_segmentos),
            "quadros_tolerados": int(self.quadros_tolerados),
            "velocidade_m_s": self.velocidade, "k_d": self.ganho,
            "suavizacao": self.suavizacao,
            "aceitar_so_esquerda": self.aceitar_so_esquerda,
        }

    def _guardar_montagem(self) -> None:
        """Grava o ajuste da tela. Falha de escrita nao derruba o ensaio."""
        self._atualizar_rotulos()
        self._registrar("ajuste", montagem=self.montagem_atual(),
                        ajustes=self._ajustes())
        try:
            from _stanley_controle import salvar
            salvar(self.montagem_path, self.montagem_atual())
        except (OSError, ValueError) as erro:
            self.estado.set(f"montagem nao salva: {erro}")

    def montagem_frontal(self, intrinsecos: dict) -> fuga.MontagemFrontal:
        return fuga.MontagemFrontal(
            altura_m=self.altura_m, inclinacao_deg=self.inclinacao_deg,
            fx=float(intrinsecos["fx"]), fy=float(intrinsecos["fy"]),
            cx=float(intrinsecos["cx"]), cy=float(intrinsecos["cy"]))

    def parametros_borda(self) -> fuga.ParametrosBorda:
        return fuga.ParametrosBorda(limiar_branco=self.limiar_branco,
                                    margem_horizonte_px=self.margem_horizonte_px,
                                    minimo_segmentos=self.minimo_segmentos,
                                    aceitar_so_esquerda=self.aceitar_so_esquerda)

    # ---------------- atuacao ----------------

    # ---------------- diario do ensaio ----------------

    def _abrir_log(self) -> None:
        """Extra, para conferir depois. Nunca bloqueia ensaio nem armamento."""
        if self.log is not None:
            return
        try:
            self.log = EventLog(self.montagem_path.with_name("STANLEY_EVENTOS.jsonl"))
            self.falha_log = None
        except Exception as erro:
            self.log = None
            self.falha_log = str(erro)
            return
        self._registrar("sessao", simular=self.simular,
                        permitir_atuacao=self.permitir_atuacao,
                        montagem=self.montagem_atual(), ajustes=self._ajustes())

    def _ajustes(self) -> dict:
        return {"velocidade_m_s": self.velocidade, "k_d": self.ganho,
                "k_psi": K_PSI, "v_suave_m_s": V_SUAVE_M_S,
                "d_alvo_m": self.d_alvo_m, "suavizacao": self.suavizacao,
                "quadros_tolerados": self.quadros_tolerados,
                "minimo_segmentos": self.minimo_segmentos,
                "aceitar_so_esquerda": self.aceitar_so_esquerda}

    def _instantaneo(self) -> dict:
        """O que a percepcao estava vendo agora, para carimbar nas paradas."""
        # Todas as chaves existem SEMPRE. Quando faltava "taxa" no caso sem
        # faixa, o aviso estourava KeyError dentro de parar_movimento e a
        # atuacao nao chegava a ser desligada.
        v = {"modo": None, "psi_deg": None, "d_esq_cm": None, "d_dir_cm": None,
             "largura_cm": None, "erro_cm": None, "pulso_us": self.ultimo_pulso,
             "segmentos": 0, "taxa": self._taxa(),
             "memoria": f"{self.quadros_sem_faixa}/{self.quadros_tolerados}"}
        faixa = self.ultima_borda
        if faixa is None:
            return v

        def cm(lado):
            return None if lado is None else round(lado.d_m * 100, 1)

        v.update({
            "modo": faixa.modo,
            "psi_deg": round(math.degrees(faixa.psi_rad), 2),
            "d_esq_cm": cm(faixa.esquerda),
            "d_dir_cm": cm(faixa.direita),
            "largura_cm": (None if faixa.largura_m is None
                           else round(faixa.largura_m * 100, 1)),
            "erro_cm": round(faixa.erro_lateral_m * 100, 1),
            "segmentos": len(faixa.segmentos),
        })
        return v

    def _registrar(self, tipo: str, **campos) -> None:
        """Nunca deixa o log derrubar o laco; mas se o carro estiver andando e
        o diario falhar, para o carro: andar sem registro nao vale a pena."""
        if self.log is None:
            return
        registro = {"t": time.strftime("%Y-%m-%dT%H:%M:%S"),
                    "mono": round(time.monotonic(), 3),
                    "sessao": self.sessao, "tipo": tipo}
        registro.update(campos)
        try:
            self.log.send(registro)
        except Exception as erro:
            self.falha_log = str(erro)
            self.log = None
            if self.movimento_armado or self.armando:
                self.parar_movimento(f"diario de bordo falhou: {erro}")

    def _fechar_log(self, motivo: str) -> None:
        if self.log is None:
            return
        self._registrar("fim", motivo=motivo)
        registrador, self.log = self.log, None
        try:
            registrador.close()
        except Exception as erro:
            self.falha_log = str(erro)

    def _pode_armar(self) -> tuple[bool, str]:
        if not self.pode_usar():
            return False, "MASTER ocupado; encerre a outra sessao"
        if not self.permitir_atuacao:
            return False, "atuacao desabilitada neste processo"
        if self.simular:
            return False, "modo simulacao nao comanda atuador"
        idade = (math.inf if self.ultimo_quadro_s is None
                 else time.monotonic() - self.ultimo_quadro_s)
        pode, motivo = fuga.portao_faixa(self.ultima_borda, idade, self.parametros_borda())
        if not pode:
            return False, motivo
        if self.ultimo_pulso is None or not 1054 <= int(self.ultimo_pulso) <= 1932:
            return False, "esterco fora do limite"
        return True, "borda valida"

    def _atualizar_botao_armar(self) -> None:
        if not self.permitir_atuacao or self.armando or self.movimento_armado:
            return
        pode, _motivo = self._pode_armar()
        self.botao_armar.configure(state="normal" if pode else "disabled")

    def _pressionar_armar(self, _evento=None) -> None:
        if str(self.botao_armar.cget("state")) == "disabled":
            return
        self.inicio_pressao_armar = time.monotonic()
        self._contar_armar()

    def _contar_armar(self) -> None:
        if self.inicio_pressao_armar is None:
            return
        restante = max(0.0, TEMPO_SEGURAR_ARMAR_S
                       - (time.monotonic() - self.inicio_pressao_armar))
        self.botao_armar.configure(text=f"SEGURE... {restante:.1f} s")
        self.job_armamento = self.root.after(100, self._contar_armar)

    def _soltar_armar(self, _evento=None) -> None:
        inicio = self.inicio_pressao_armar
        self.inicio_pressao_armar = None
        if self.job_armamento is not None:
            try:
                self.root.after_cancel(self.job_armamento)
            except tk.TclError:
                pass
            self.job_armamento = None
        self.botao_armar.configure(text="SEGURE 2 s" + chr(10) + "PARA ARMAR")
        if inicio is None or time.monotonic() - inicio < TEMPO_SEGURAR_ARMAR_S:
            segurou = 0.0 if inicio is None else time.monotonic() - inicio
            self._registrar("armar_cancelado", motivo="soltou antes dos 2 s",
                            segurou_s=round(segurou, 2))
            self.estado.set("Armamento cancelado: segure os 2 segundos inteiros")
            return
        self._iniciar_armamento()

    def _iniciar_armamento(self) -> None:
        pode, motivo = self._pode_armar()
        if not pode:
            self._registrar("armar_bloqueado", motivo=motivo, **self._instantaneo())
            self._avisar("NAO ARMOU", motivo)
            self._dizer(f"ARMAMENTO BLOQUEADO - {motivo}", "#ffe45c")
            return
        self._registrar("armamento_iniciado", ajustes=self._ajustes(),
                        montagem=self.montagem_atual(), **self._instantaneo())
        try:
            self.perfil_movimento = carregar_perfil(self.montagem_path.parent)
            self.atuacao.abrir()
            self.armando = True
            self.botao_armar.configure(state="disabled")
            self.botao_parar.configure(state="normal")
            self.atuacao_var.set("ARMAMENTO - NEUTRO 2 s")
            self.estado.set("Borda valida; estabilizando ESC em neutro por 2 s")
            self.root.after(int(TEMPO_NEUTRO_ARMAMENTO_S * 1000), self._confirmar_neutro)
        except Exception as erro:
            self._avisar("FALHA AO ARMAR", str(erro))
            self._registrar("falha", etapa="abrir_atuacao", erro=str(erro),
                            traceback=traceback.format_exc())
            self._dizer(f"FALHA AO ARMAR - {erro}", "#ff6b6b")
            self.parar_movimento("falha ao armar")

    def _confirmar_neutro(self) -> None:
        if not self.armando or not self.atuacao.aberta:
            return
        pode, motivo = self._pode_armar()
        if not pode:
            self._registrar("armamento_cancelado", etapa="neutro", motivo=motivo,
                            **self._instantaneo())
            self._avisar("CANCELOU NO NEUTRO", motivo)
            self.estado.set(f"ARMAMENTO CANCELADO - {motivo}")
            self.parar_movimento(motivo)
            return
        try:
            self.atuacao.confirmar_neutro(time.monotonic())
            self._registrar("neutro_confirmado")
            self.atuacao_var.set("ARMADO - NEUTRO CONFIRMADO")
            self.estado.set("Neutro confirmado; 0,5 s antes de liberar a frente")
            self.root.after(int(TEMPO_NEUTRO_CONFIRMADO_S * 1000), self._liberar_movimento)
        except Exception as erro:
            self._avisar("FALHA NO NEUTRO", str(erro))
            self._registrar("falha", etapa="neutro", erro=str(erro),
                            traceback=traceback.format_exc())
            self._dizer(f"FALHA NO NEUTRO - {erro}", "#ff6b6b")
            self.parar_movimento("falha no neutro")

    def _liberar_movimento(self) -> None:
        if not self.armando or not self.atuacao.aberta:
            return
        pode, motivo = self._pode_armar()
        if not pode:
            self._registrar("armamento_cancelado", etapa="liberacao", motivo=motivo,
                            **self._instantaneo())
            self._avisar("CANCELOU AO LIBERAR", motivo)
            self.estado.set(f"LIBERACAO CANCELADA - {motivo}")
            self.parar_movimento(motivo)
            return
        self.armando = False
        self.movimento_armado = True
        self._registrar("movimento_liberado", **self._instantaneo())
        self.atuacao_var.set("ARMADO - STANLEY NO COMANDO")
        self._dizer("MOVIMENTO LIBERADO - seguindo a borda direita", "#52b788")

    def _aplicar_movimento(self, borda, pulso_us: int, instante: float) -> None:
        """Perder a borda para o carrinho; aqui nao existe recuperacao."""
        if not self.movimento_armado or not self.atuacao.aberta:
            return
        idade = max(0.0, time.monotonic() - instante)
        pode, motivo = fuga.portao_faixa(borda, idade, self.parametros_borda())
        if not pode:
            self.parar_movimento(motivo)
            return
        try:
            self.atuacao.dirigir(pulso_us, self.perfil_movimento.valores, time.monotonic())
        except Exception as erro:
            self._avisar("FALHA DE ATUACAO", str(erro))
            self._registrar("falha", etapa="dirigir", erro=str(erro),
                            pulso_us=int(pulso_us), traceback=traceback.format_exc())
            self._dizer(f"FALHA DE ATUACAO - {erro}", "#ff6b6b")
            self.parar_movimento("falha de atuacao")

    def parar_movimento(self, motivo: str = "parada solicitada") -> None:
        estava = self.movimento_armado or self.armando or self.atuacao.aberta
        andava, armando = self.movimento_armado, self.armando
        visto = {}
        if estava:
            try:
                visto = self._instantaneo()
            except Exception:
                visto = {}

        # Desliga ANTES de qualquer coisa de tela ou de disco: nada entre a
        # decisao de parar e o FULL OFF pode falhar e deixar o motor ligado.
        self.movimento_armado = False
        self.armando = False
        self.inicio_pressao_armar = None
        problemas = self.atuacao.fechar()

        if self.permitir_atuacao:
            self.atuacao_var.set("DESARMADO - FULL OFF")
            self.botao_parar.configure(state="disabled")
        if not estava:
            return
        self.estado.set(f"PARADO - {motivo}" + (f" | {problemas}" if problemas else ""))
        try:
            self._registrar("parada", motivo=motivo, andava=andava,
                            armando=armando, **visto)
            if andava:
                self._avisar("PAROU ANDANDO", motivo)
            elif armando:
                self._avisar("PAROU ARMANDO", motivo)
        except Exception as erro:
            self.estado.set(f"PARADO - {motivo} | aviso falhou: {erro}")

    # ---------------- camera e laco ----------------

    def alternar_camera(self) -> None:
        if not self.pode_usar():
            self.estado.set("MASTER ocupado; encerre a outra sessao")
            return
        if self.camera is None:
            self._abrir_log()
            self.camera = CameraRGB(simular=self.simular, camera_serial=self.camera_serial)
            self.camera.start()
            self._registrar("camera_abriu", serial=self.camera_serial)
            self.botao_camera.configure(text="FECHAR CAMERA", bg="#9d0208")
            self.estado.set("Abrindo camera...")
        else:
            self._parar_camera()

    def _parar_camera(self) -> None:
        self.parar_movimento("camera fechada")
        self._registrar("camera_fechou", quadros=self.quadros,
                        com_faixa=self.detectados,
                        quadros_de_memoria=self.quadros_de_memoria)
        if self.camera is not None:
            self.camera.solicitar_parada()
            self.camera.join(timeout=3.0)
            if self.camera.is_alive():
                self.estado.set("ENCERRANDO CAMERA - aguarde liberar")
                return
            self.camera = None
        self.botao_camera.configure(text="ABRIR CAMERA", bg="#2d6a4f")
        self.estado.set("PARADO - camera fechada")
        self.angulo_anterior = 0.0
        self.instante_anterior = None
        self.ultima_borda = None
        self.ultimo_pulso = None
        self.historico.clear()
        self._esquecer_memoria()
        self._esquecer_suavizacao()

    def _laco(self) -> None:
        if self.encerrado:
            return
        if self.camera is not None:
            # Drena a fila inteira e guarda o erro para o fim: _parar_camera
            # reescreve o rotulo de estado e engoliria a mensagem de falha.
            falha = None
            while True:
                try:
                    tipo, mensagem = self.camera.mensagens.get_nowait()
                except queue.Empty:
                    break
                if tipo == "erro":
                    falha = mensagem
                else:
                    self.estado.set(mensagem)
            if falha is not None:
                self._avisar("FALHA DA CAMERA", falha)
                self._registrar("falha", etapa="camera", erro=falha)
                self._parar_camera()
                self._dizer("FALHA: " + falha, "#ff6b6b")

        if self.camera is not None:
            try:
                imagem, intr, instante = self.camera.quadros.get_nowait()
            except queue.Empty:
                imagem = None
            if imagem is not None:
                self._processar(imagem, intr, instante)

        self.root.after(INTERVALO_LACO_MS, self._laco)

    def _dizer(self, texto: str, cor: str = "#ffe45c") -> None:
        """Rotulo de estado. Vermelho e so para falha de verdade."""
        self.estado.set(texto)
        try:
            self.rotulo_estado.configure(fg=cor)
        except tk.TclError:
            pass

    def _texto_aviso(self, titulo: str, motivo: str) -> str:
        """Tudo que o pesquisador precisa para entender a parada, num lugar so."""
        v = self._instantaneo()
        linhas = [f"MOTIVO", f"   {motivo}", "", "O QUE A CAMERA VIA NESSE INSTANTE"]
        if v["modo"] is None:
            linhas.append("   nao via faixa nenhuma")
        else:
            rotulo = {"centro": "DOIS LADOS", "direita": "SO A DIREITA",
                      "esquerda": "SO A ESQUERDA"}[v["modo"]]
            def valor(x, unidade="cm"):
                return "--" if x is None else f"{x} {unidade}"
            linhas += [
                f"   modo             {rotulo}",
                f"   linha esquerda   {valor(v['d_esq_cm'])}",
                f"   linha direita    {valor(v['d_dir_cm'])}",
                f"   largura da rua   {valor(v['largura_cm'])}",
                f"   psi angular      {valor(v['psi_deg'], 'deg')}",
                f"   erro lateral     {valor(v['erro_cm'])}",
                f"   pulso            {valor(v['pulso_us'], 'us')}",
                f"   segmentos        {v['segmentos']}",
            ]
        linhas += [
            f"   acerto           {v['taxa']} quadros",
            f"   memoria          {v['memoria']} quadros seguidos sem linha",
            "", "COMO ESTAVAM OS AJUSTES",
            f"   velocidade {self.velocidade:.2f}   k_d {self.ganho:.2f}   "
            f"d alvo {self.d_alvo_m * 100:.1f} cm   suavizar {self.suavizacao:.2f}",
            f"   memoria {self.quadros_tolerados} quadros   "
            f"minimo {self.minimo_segmentos} segmento(s)",
            f"   altura {self.altura_m * 100:.1f} cm   inclin {self.inclinacao_deg:.0f} deg"
            f"   limiar {self.limiar_branco}   margem {self.margem_horizonte_px} px",
        ]
        return chr(10).join(linhas)

    def _avisar(self, titulo: str, motivo: str) -> None:
        """Caixa que exige OK, no padrao dos outros testes.

        Nao usa rotulo na lateral: isso empurrava o rodape para fora da tela
        de 853x480 e escondia os botoes. A caixa e aberta so depois que a
        atuacao ja foi desligada, entao nenhum controle fica inalcancavel.
        """
        self.paradas += 1
        texto = self._texto_aviso(titulo, motivo)
        if self.janela_aviso is not None and self.janela_aviso.winfo_exists():
            return                       # ja tem uma aberta; nao empilha
        janela = tk.Toplevel(self.root)
        self.janela_aviso = janela
        janela.title(titulo)
        janela.geometry("853x480+0+0")
        janela.configure(bg=FUNDO)
        janela.transient(self.root.winfo_toplevel())
        janela.protocol("WM_DELETE_WINDOW", lambda: None)
        janela.bind("<Escape>", lambda _e: "break")

        tk.Label(janela, text=f"{titulo}   (parada #{self.paradas}  "
                              f"{time.strftime('%H:%M:%S')})",
                 font=("Sans", -22, "bold"), fg="#ff6b6b", bg=FUNDO).pack(pady=8)

        # O rodape entra ANTES da area: assim o OK nunca e espremido para fora.
        rodape = tk.Frame(janela, bg=FUNDO)
        rodape.pack(side="bottom", fill="x")
        area = tk.Frame(janela, bg=FUNDO)
        area.pack(fill="both", expand=True, padx=12)
        barra = tk.Scrollbar(area)
        barra.pack(side="right", fill="y")
        corpo = tk.Text(area, wrap="word", font=("Monospace", -14), bg=PAINEL,
                        fg="white", yscrollcommand=barra.set, padx=8, pady=8,
                        relief="flat", height=1)
        corpo.insert("1.0", texto)
        corpo.configure(state="disabled")
        corpo.pack(fill="both", expand=True)
        barra.configure(command=corpo.yview)

        def confirmar():
            if self.janela_aviso is not janela:
                return
            self.janela_aviso = None
            try:
                janela.grab_release()
                janela.destroy()
            except tk.TclError:
                pass
            self._registrar("aviso_confirmado", titulo=titulo, motivo=motivo)

        botao = tk.Button(rodape, text="OK", font=("Sans", -18, "bold"), height=2,
                          bg="#495057", fg="white", command=confirmar)
        botao.pack(fill="x", padx=12, pady=8)
        excluir_widget_do_gesto_saida(janela)
        excluir_widget_do_gesto_saida(botao)

        # grab_set so quando a janela ja esta visivel: era a origem dos erros
        # "window not viewable" registrados na CC269.
        def capturar(_evento=None):
            if janela.winfo_exists() and janela.winfo_viewable():
                try:
                    janela.grab_set()
                except tk.TclError:
                    pass
        janela.bind("<Map>", capturar, add="+")
        janela.lift()

    def _fechar_aviso(self) -> None:
        janela, self.janela_aviso = self.janela_aviso, None
        if janela is not None:
            try:
                janela.grab_release()
                janela.destroy()
            except tk.TclError:
                pass

    def _taxa(self) -> str:
        if not self.historico:
            return "0/0"
        return f"{sum(self.historico)}/{len(self.historico)}"

    def _processar(self, imagem, intr, instante: float) -> None:
        self.quadros += 1
        dt = 0.0
        if self.instante_anterior is not None:
            dt = max(0.0, instante - self.instante_anterior)
        self.instante_anterior = instante

        try:
            montagem = self.montagem_frontal(intr)
            parametros = self.parametros_borda()
            borda = fuga.detectar_faixa(imagem, montagem, parametros, self.d_alvo_m)
        except ValueError as erro:
            self.ultima_borda = None
            self._dizer(f"MONTAGEM INVALIDA: {erro}", "#ff6b6b")
            return
        self.ultima_borda = borda
        self.ultimo_quadro_s = instante

        pode, motivo = fuga.portao_faixa(borda, max(0.0, time.monotonic() - instante),
                                         parametros)
        self.historico.append(bool(pode))
        if self.ultimo_portao is None or bool(pode) != self.ultimo_portao:
            self._registrar("percepcao", achou=bool(pode), motivo=motivo,
                            quadros_no_estado_anterior=self.quadros_no_estado,
                            **self._instantaneo())
            self.ultimo_portao = bool(pode)
            self.quadros_no_estado = 1
        else:
            self.quadros_no_estado += 1
        # Linha esquerda recusada continua desenhada, para se ver por que parou.
        recusada = (borda if borda is not None and borda.modo == "esquerda"
                    and not parametros.aceitar_so_esquerda else None)
        if not pode:
            self.quadros_sem_faixa += 1
            memoria = self.faixa_memoria
            if memoria is not None and self.quadros_sem_faixa <= self.quadros_tolerados:
                self._seguir_de_memoria(imagem, montagem, parametros, memoria,
                                        instante, dt, motivo, recusada)
                return
            self._esquecer_memoria()
            self._esquecer_suavizacao()
            self.ultimo_pulso = None
            self._desenhar(fuga.desenhar(imagem, montagem, recusada, parametros))
            if self.movimento_armado or self.armando:
                self.parar_movimento(motivo)
            else:
                # Nao e falha: e a percepcao dizendo que esta cena nao tem
                # borda. Vermelho fica reservado para erro de verdade.
                self._dizer(f"procurando faixa ({self._taxa()} quadros)"
                            f"{chr(10)}{motivo}", "#adb5bd")
            self._atualizar_botao_armar()
            return

        self.detectados += 1
        self.quadros_sem_faixa = 0
        self.faixa_memoria = borda
        usada = self._suavizar(borda, instante)
        self._desenhar(fuga.desenhar(imagem, montagem, usada, parametros))
        angulo = fuga.esterco_faixa_rad(usada.psi_rad, usada.erro_lateral_m,
                                        self.velocidade, K_PSI, self.ganho, V_SUAVE_M_S)
        comando = angulo_para_pulso(angulo, ConfigDirecao(),
                                    anterior=self.angulo_anterior, dt=dt)
        self.angulo_anterior = comando.angulo_rad
        self.ultimo_pulso = comando.pulse_us
        self._aplicar_movimento(borda, comando.pulse_us, instante)
        self._atualizar_botao_armar()
        rotulo = {"centro": "DOIS LADOS", "direita": "SO A DIREITA",
                  "esquerda": "SO A ESQUERDA"}[usada.modo]
        self._dizer(f"{rotulo} ({self._taxa()} quadros) - "
                    f"{len(usada.segmentos)} segmentos"
                    + (" - SIMULACAO" if self.simular else ""), "#8ecae6")
        self.metricas.set(self._texto_metricas(usada, comando))

    def _seguir_de_memoria(self, imagem, montagem, parametros, memoria,
                           instante: float, dt: float, motivo: str,
                           recusada=None) -> None:
        """Intermitencia: um quadro sem linha nao encerra a corrida.

        Segue esterçando com a ultima leitura boa por, no maximo,
        quadros_tolerados quadros seguidos. O filtro continua correndo sobre
        essa leitura para nao dar salto quando a linha voltar.

        Nao desenha as linhas velhas sobre o quadro novo: nesta cena nao ha
        linha, e desenhar onde ela estava seria mentira na tela. Quem olha
        sabe pelo rotulo amarelo que o esterco esta vindo da memoria.
        """
        self.quadros_de_memoria += 1
        usada = self._suavizar(memoria, instante)
        self._desenhar(fuga.desenhar(imagem, montagem, recusada, parametros))
        angulo = fuga.esterco_faixa_rad(usada.psi_rad, usada.erro_lateral_m,
                                        self.velocidade, K_PSI, self.ganho, V_SUAVE_M_S)
        comando = angulo_para_pulso(angulo, ConfigDirecao(),
                                    anterior=self.angulo_anterior, dt=dt)
        self.angulo_anterior = comando.angulo_rad
        self.ultimo_pulso = comando.pulse_us
        # O portao dentro de _aplicar_movimento reconfere a geometria da
        # memoria com a idade do quadro de AGORA: o quadro e novo, so nao
        # tinha linha. Quem limita a idade da memoria e o contador acima.
        self._aplicar_movimento(memoria, comando.pulse_us, instante)
        self._atualizar_botao_armar()
        self._dizer(f"DE MEMORIA {self.quadros_sem_faixa}/{self.quadros_tolerados}"
                    f" quadros{chr(10)}{motivo}", "#ffe45c")

    def _texto_metricas(self, faixa, comando) -> str:
        """As distancias saem cruas, para conferir com a trena."""
        if faixa is None or comando is None:
            return chr(10).join([
                "modo            : --", "psi angular     : --",
                "linha esquerda  : --", "linha direita   : --",
                "largura da rua  : --", "erro lateral    : --",
                "esterco pedido  : --",
                "quadros         : --",
            ])
        limite = " LIM" if comando.limitado else ""
        rotulo = {"centro": "DOIS LADOS", "direita": "SO DIREITA",
                  "esquerda": "SO ESQUERDA"}[faixa.modo]

        def cm(lado):
            return "--" if lado is None else f"{abs(lado.d_m) * 100:7.1f} cm"

        largura = ("--" if faixa.largura_m is None
                   else f"{faixa.largura_m * 100:7.1f} cm")
        return chr(10).join([
            f"modo            : {rotulo}",
            f"psi angular     : {math.degrees(faixa.psi_rad):+7.2f} deg",
            f"linha esquerda  : {cm(faixa.esquerda)}",
            f"linha direita   : {cm(faixa.direita)}",
            f"largura da rua  : {largura}",
            f"erro lateral    : {faixa.erro_lateral_m * 100:+7.1f} cm",
            f"esterco pedido  : {comando.angulo_rad * GRAU:+6.2f} deg"
            f" = {comando.pulse_us:4d} us{limite}",
            f"quadros         : {self.detectados}/{self.quadros} faixa,"
            f" {self.quadros_de_memoria} memoria",
        ])

    def _desenhar(self, imagem_rgb) -> None:
        from PIL import Image, ImageTk
        largura = max(1, self.canvas.winfo_width())
        altura = max(1, self.canvas.winfo_height())
        fator = min(largura / LARGURA, altura / ALTURA)
        nova = (max(1, int(LARGURA * fator)), max(1, int(ALTURA * fator)))
        self.foto = ImageTk.PhotoImage(Image.fromarray(imagem_rgb).resize(nova))
        self.canvas.delete("all")
        self.canvas.create_image((largura - nova[0]) // 2, (altura - nova[1]) // 2,
                                 image=self.foto, anchor="nw")

    def fechar(self) -> None:
        self._fechar_aviso()
        self.parar_movimento("programa encerrado")
        self._parar_camera()
        self._fechar_log("programa encerrado")
        self.encerrado = True
        try:
            self.root.destroy()
        except tk.TclError:
            pass


def faixa_sintetica(m: fuga.MontagemFrontal, d_dir_m: float, psi_deg: float,
                    largura_rua_m: float | None = None,
                    espessura_m: float = 0.05) -> np.ndarray:
    """Quadro com uma ou duas linhas retas em posicao conhecida, para o teste.

    d_dir_m e a distancia lateral da linha da DIREITA (positiva). Com
    largura_rua_m, desenha tambem a da esquerda, do outro lado do carro.
    """
    img = np.full((ALTURA, LARGURA, 3), 40, dtype=np.uint8)
    inclinacao = math.tan(math.radians(psi_deg))
    lados = [d_dir_m]
    if largura_rua_m is not None:
        lados.append(d_dir_m - largura_rua_m)
    for base in lados:
        for X in np.arange(0.25, 4.0, 0.002):
            for borda in (-espessura_m / 2, 0.0, espessura_m / 2):
                p = fuga.pixel_do_chao_m(float(X), base + float(X) * inclinacao + borda, m)
                if p is None:
                    continue
                u, v = int(round(p[0])), int(round(p[1]))
                if 0 <= u < LARGURA and 0 <= v < ALTURA:
                    img[max(0, v - 1):v + 2, max(0, u - 1):u + 2] = 250
    return img


def quadro_vazio() -> np.ndarray:
    return np.full((ALTURA, LARGURA, 3), 40, dtype=np.uint8)


def _descendente(widget, ancestral) -> bool:
    """O widget esta dentro desse ancestral? Sobe pela arvore, sem truque
    de prefixo de caminho, que erra quando os nomes se parecem."""
    atual = widget
    while True:
        pai = atual.winfo_parent()
        if not pai or pai == ".":
            return False
        if pai == str(ancestral):
            return True
        atual = atual.nametowidget(pai)


def autoteste_tela(simular: bool = True) -> int:
    """Confere que NADA da tela fica escondido ou espremido em 853x480.

    Existe porque duas vezes seguidas um acrescimo na lateral empurrou
    controles para fora: primeiro o rodape com ARMAR, PARAR e SAIR, depois
    o proprio botao "Memoria qd", que ficou com 6 px de altura. O criterio
    e duplo, e os dois pegam coisas diferentes:

      visivel  - mapeado e inteiro dentro da janela
      inteiro  - a altura que o widget tem e pelo menos a que ele pede
                 (um widget espremido continua "dentro da janela")

    Precisa de tela. No robo: DISPLAY=:0 python3 stanley_teste.py --autoteste-tela
    """
    montagem, aviso = carregar_montagem()
    root = tk.Tk()
    app = Aplicacao(root, simular, montagem, aviso, permitir_atuacao=False)
    root.geometry("853x480+0+0")
    falhas = []
    medida = "?"

    def conferir(cena: str) -> None:
        nonlocal medida
        root.update_idletasks()
        root.update()
        larg, alt = root.winfo_width(), root.winfo_height()
        medida = f"{larg}x{alt}"
        essenciais = [("camera", app.botao_camera), ("montagem", app.botao_montagem),
                      ("armar", app.botao_armar), ("parar", app.botao_parar),
                      ("sair", app.botao_sair), ("estado", app.rotulo_estado)]
        pagina = (app.painel_montagem if app.painel_montagem.winfo_ismapped()
                  else app.painel_stanley)
        essenciais += [(f"ajuste {nome}", w) for nome, w in app.controles_ajuste
                       if _descendente(w, pagina)]
        for nome, w in essenciais:
            if not w.winfo_ismapped():
                falhas.append(f"{cena}: {nome} nao esta na tela")
                continue
            x = w.winfo_rootx() - root.winfo_rootx()
            y = w.winfo_rooty() - root.winfo_rooty()
            if x < 0 or y < 0 or x + w.winfo_width() > larg or y + w.winfo_height() > alt:
                falhas.append(f"{cena}: {nome} fora da janela em ({x},{y})")
            if w.winfo_height() < w.winfo_reqheight():
                falhas.append(f"{cena}: {nome} espremido, "
                              f"{w.winfo_height()} px de {w.winfo_reqheight()}")
        lateral = app.painel_stanley.master
        if lateral.winfo_reqheight() > lateral.winfo_height():
            falhas.append(f"{cena}: a lateral pede {lateral.winfo_reqheight()} px "
                          f"e so tem {lateral.winfo_height()}")
        print(f"  {cena}: ok" if not falhas else f"  {cena}: PROBLEMA")

    conferir("inicial")
    # estado em duas linhas: era o que roubava altura dos ajustes
    app.estado.set("DE MEMORIA 11/12 quadros" + chr(10)
                   + "so 1 segmento, o minimo da tela e 2")
    conferir("estado em duas linhas")
    app.alternar_montagem()
    conferir("pagina MONTAGEM")
    app.alternar_montagem()
    conferir("de volta ao STANLEY")
    app._avisar("PAROU ANDANDO", "sem faixa detectada")
    conferir("com a caixa de erro aberta")
    caixa = app.janela_aviso
    ok = None
    if caixa is None or not caixa.winfo_exists():
        falhas.append("a caixa de erro nao abriu")
    else:
        pilha = list(caixa.winfo_children())
        while pilha:
            w = pilha.pop(0)
            pilha.extend(w.winfo_children())
            if isinstance(w, tk.Button) and str(w.cget("text")).strip() == "OK":
                ok = w
        if ok is None or not ok.winfo_ismapped():
            falhas.append("o OK da caixa de erro nao esta visivel")
        else:
            print(f"  caixa de erro: OK visivel em y={ok.winfo_rooty() - caixa.winfo_rooty()}")
            ok.invoke()
            conferir("depois de fechar a caixa")

    root.destroy()
    if falhas:
        for f in falhas:
            print(f"  - {f}")
        print(f"AUTOTESTE_TELA_FALHOU {len(falhas)} problema(s)")
        return 1
    print(f"AUTOTESTE_TELA_OK  nada escondido nem espremido em {medida} "
          f"({len(app.controles_ajuste)} linhas de ajuste conferidas)")
    return 0


def autoteste() -> int:
    """Valida deteccao, esterco e portoes sem GUI, camera nem hardware."""
    m = fuga.MontagemFrontal(altura_m=0.20, inclinacao_deg=10.0,
                             fx=615.0, fy=615.0, cx=320.0, cy=240.0)

    # 1) uma borda so e recuperada de uma faixa posta em posicao conhecida
    pior_psi = pior_d = 0.0
    for d_real in (0.15, 0.25, 0.40):
        for psi_real in (-15.0, 0.0, 15.0):
            borda = fuga.detectar_borda_direita(faixa_sintetica(m, d_real, psi_real), m)
            if borda is None:
                print(f"AUTOTESTE_FALHOU nao achou faixa em d={d_real} psi={psi_real}")
                return 1
            pior_psi = max(pior_psi, abs(math.degrees(borda.psi_rad) - psi_real))
            pior_d = max(pior_d, abs(borda.d_m - d_real) * 100)
    if pior_psi > 2.0:
        print(f"AUTOTESTE_FALHOU erro de psi grande demais: {pior_psi:.2f} deg")
        return 1

    # 2) com as duas linhas, o alvo e o meio: erro zero quando centrado
    pior_centro = pior_largura = 0.0
    for largura in (0.50, 0.80):
        for desvio in (-0.10, 0.0, 0.10):     # + = carro deslocado para a direita
            faixa = fuga.detectar_faixa(
                faixa_sintetica(m, largura / 2 - desvio, 0.0, largura), m)
            if faixa is None or faixa.modo != "centro":
                print(f"AUTOTESTE_FALHOU nao centrou com largura {largura} desvio {desvio}")
                return 1
            # erro positivo = longe da direita = precisa ir para a direita
            pior_centro = max(pior_centro, abs(faixa.erro_lateral_m - (-desvio)) * 100)
            pior_largura = max(pior_largura, abs(faixa.largura_m - largura) * 100)
    if pior_centro > 4.0:
        print(f"AUTOTESTE_FALHOU erro de centralizacao alto: {pior_centro:.1f} cm")
        return 1
    if pior_largura > 6.0:
        print(f"AUTOTESTE_FALHOU largura de rua errada por {pior_largura:.1f} cm")
        return 1

    # 3) centrado, a lei nao pede esterco; deslocado, pede para o lado certo
    centrada = fuga.detectar_faixa(faixa_sintetica(m, 0.40, 0.0, 0.80), m)
    if abs(fuga.esterco_faixa_rad(centrada.psi_rad, centrada.erro_lateral_m)) > math.radians(5):
        print("AUTOTESTE_FALHOU pediu esterco com o carro centrado")
        return 1
    esquerda_demais = fuga.detectar_faixa(faixa_sintetica(m, 0.55, 0.0, 0.80), m)
    if fuga.esterco_faixa_rad(esquerda_demais.psi_rad, esquerda_demais.erro_lateral_m) >= 0:
        print("AUTOTESTE_FALHOU deslocado para a esquerda deveria esterçar para a direita")
        return 1

    # 4) um lado so: cai para d_alvo, e o sinal do erro respeita o lado
    so_direita = fuga.detectar_faixa(faixa_sintetica(m, 0.35, 0.0), m, d_alvo_m=0.20)
    if so_direita is None or so_direita.modo != "direita" or so_direita.erro_lateral_m <= 0:
        print("AUTOTESTE_FALHOU modo de uma borda a direita")
        return 1
    so_esquerda = fuga.detectar_faixa(faixa_sintetica(m, -0.35, 0.0), m, d_alvo_m=0.20)
    if so_esquerda is None or so_esquerda.modo != "esquerda" or so_esquerda.erro_lateral_m >= 0:
        print("AUTOTESTE_FALHOU modo de uma borda a esquerda")
        return 1

    # 5) duas linhas do MESMO lado (faixa dupla do meio) nao viram rua:
    #    ancora na de dentro e segue em modo de um lado so
    dupla = fuga.detectar_faixa(faixa_sintetica(m, -0.25, 0.0, 0.08), m, d_alvo_m=0.20)
    if dupla is None or dupla.modo != "esquerda":
        print(f"AUTOTESTE_FALHOU faixa dupla virou {None if dupla is None else dupla.modo}")
        return 1
    if abs(abs(dupla.esquerda.d_m) - 0.25) > 0.05:
        print("AUTOTESTE_FALHOU faixa dupla nao ancorou na linha de dentro")
        return 1

    # 6) cena sem faixa nenhuma nao pode produzir nada
    if fuga.detectar_faixa(quadro_vazio(), m) is not None:
        print("AUTOTESTE_FALHOU achou faixa num quadro vazio")
        return 1

    # 7) portoes: nada anda sem faixa, com quadro velho ou com um segmento so
    um_lado = fuga.LadoDetectado(0.0, 0.20, [(0, 0, 1, 1)], 1)
    dois = fuga.LadoDetectado(0.0, 0.20, [(0, 0, 1, 1), (2, 2, 3, 3)], 2)
    exige_dois = fuga.ParametrosBorda(minimo_segmentos=2)
    for teste, idade, parametros, rotulo in (
        (None, 0.0, None, "sem faixa"),
        (fuga.FaixaDetectada(0.0, 0.0, "direita", dois, None, None), 9.0, None,
         "quadro atrasado"),
        (fuga.FaixaDetectada(0.0, 0.0, "direita", um_lado, None, None), 0.0, exige_dois,
         "um segmento com o minimo em 2"),
        (fuga.FaixaDetectada(0.0, 2.0, "direita", dois, None, None), 0.0, None,
         "erro absurdo"),
        (fuga.FaixaDetectada(0.0, 0.0, "centro", dois, dois, 0.10), 0.0, None,
         "rua estreita demais"),
        (fuga.FaixaDetectada(0.0, 0.0, "centro", dois, dois, 9.00), 0.0, None,
         "rua larga demais"),
    ):
        p_teste = parametros or fuga.ParametrosBorda()
        if fuga.portao_faixa(teste, idade, p_teste)[0]:
            print(f"AUTOTESTE_FALHOU portao liberou com {rotulo}")
            return 1
    valida = fuga.FaixaDetectada(0.0, 0.01, "centro", dois,
                                 fuga.LadoDetectado(0.0, -0.40, [(0, 0, 1, 1)], 1), 0.80)
    if not fuga.portao_faixa(valida, 0.0)[0]:
        print("AUTOTESTE_FALHOU portao barrou faixa valida")
        return 1

    # 8) a atuacao nasce fechada e barra pulso fora do limite antes do PCA
    import inspect
    if inspect.signature(Aplicacao.__init__).parameters["permitir_atuacao"].default is not False:
        print("AUTOTESTE_FALHOU atuacao deveria nascer desabilitada")
        return 1
    atuacao = Atuacao()
    if atuacao.aberta:
        print("AUTOTESTE_FALHOU Atuacao nasce aberta")
        return 1
    try:
        atuacao.dirigir(1500, {}, 0.0)
    except RuntimeError:
        pass
    else:
        print("AUTOTESTE_FALHOU dirigir funcionou com a atuacao fechada")
        return 1

    class _ControladorFalso:
        traction_us = 0

        def _write_steering(self, *_):
            raise AssertionError("escreveu esterco fora do limite")

    atuacao.controller = _ControladorFalso()
    for pulso in (1053, 1933, 0, -1):
        try:
            atuacao.dirigir(pulso, {}, 0.0)
        except ValueError:
            continue
        print(f"AUTOTESTE_FALHOU pulso {pulso} passou pelo limite")
        return 1
    atuacao.controller = None

    # 9) o filtro reduz o tremor sem inventar faixa nem atrasar demais
    class _Falsa:
        psi_suave = erro_suave = instante_suave = None
        suavizacao = 0.7
        _esquecer_suavizacao = Aplicacao._esquecer_suavizacao
        _suavizar = Aplicacao._suavizar
    falsa = _Falsa()
    cru, suave = [], []
    for i in range(40):
        tremor = 0.08 * (1 if i % 2 else -1)        # +-4,6 graus quadro a quadro
        entrada = fuga.FaixaDetectada(0.10 + tremor, 0.02 * (1 if i % 2 else -1),
                                      "centro", dois, dois, 0.80)
        saida = falsa._suavizar(entrada, i * 0.04)
        cru.append(entrada.psi_rad)
        suave.append(saida.psi_rad)
    tremor_cru = float(np.std(np.diff(cru[10:])))
    tremor_suave = float(np.std(np.diff(suave[10:])))
    if tremor_suave > tremor_cru / 3:
        print(f"AUTOTESTE_FALHOU filtro quase nao suavizou: {tremor_suave:.4f}")
        return 1
    if abs(float(np.mean(suave[20:])) - 0.10) > 0.01:
        print("AUTOTESTE_FALHOU filtro deslocou a media de psi")
        return 1
    falsa._esquecer_suavizacao()
    if falsa.psi_suave is not None:
        print("AUTOTESTE_FALHOU esquecer nao limpou o filtro")
        return 1
    falsa.suavizacao = 0.0
    if falsa._suavizar(fuga.FaixaDetectada(0.33, 0.44, "centro", dois, dois, 0.80),
                       9.0).psi_rad != 0.33:
        print("AUTOTESTE_FALHOU alfa 0 deveria passar o valor cru")
        return 1

    # 10) sem arquivo salvo a montagem e a padrao, e nada de atuacao foi importado
    vazia, aviso = carregar_montagem(Path(__file__).with_name("_sem_montagem.json"))
    if vazia != montagem_padrao() or aviso:
        print("AUTOTESTE_FALHOU sem arquivo a montagem deveria ser a padrao")
        return 1
    vazados = conferir_sem_atuacao()
    if vazados:
        print(f"AUTOTESTE_FALHOU modulo de atuacao importado: {vazados}")
        return 1

    # 11) parar com a tela vazia tem de desligar o motor de qualquer jeito.
    #     O aviso lia v["taxa"], que _instantaneo nao devolvia no caso sem
    #     faixa: o KeyError estourava ANTES de atuacao.fechar() e o carro
    #     seguia andando. Aqui o diario e o aviso falham de proposito.
    class _VarFalsa:
        def __init__(self):
            self.texto = ""

        def set(self, valor):
            self.texto = str(valor)

    class _BotaoFalso:
        def configure(self, **_):
            pass

    class _AtuacaoFalsa:
        def __init__(self):
            self.aberta = True
            self.fechou = 0

        def fechar(self):
            self.fechou += 1
            self.aberta = False
            return ""

    class _Desligamento:
        permitir_atuacao = True
        velocidade, ganho, d_alvo_m, suavizacao = 0.60, 2.0, 0.20, 0.70
        altura_m, inclinacao_deg = 0.225, 0.0
        limiar_branco, margem_horizonte_px = 180, 0
        quadros_sem_faixa, quadros_tolerados, minimo_segmentos = 0, 12, 1
        paradas = 0
        janela_aviso = None
        _instantaneo = Aplicacao._instantaneo
        _texto_aviso = Aplicacao._texto_aviso
        _taxa = Aplicacao._taxa
        parar_movimento = Aplicacao.parar_movimento

        def __init__(self, faixa):
            self.historico = collections.deque([True, False])
            self.ultima_borda = faixa
            self.ultimo_pulso = 1500
            self.movimento_armado = True
            self.armando = False
            self.inicio_pressao_armar = None
            self.atuacao = _AtuacaoFalsa()
            self.estado = _VarFalsa()
            self.atuacao_var = _VarFalsa()
            self.botao_parar = _BotaoFalso()

        def _registrar(self, *_a, **_k):
            raise RuntimeError("diario indisponivel")

        def _avisar(self, *_a, **_k):
            raise RuntimeError("tela indisponivel")

    cheia = fuga.FaixaDetectada(0.05, 0.01, "centro", dois, dois, 0.80)
    sem_faixa, com_faixa = _Desligamento(None), _Desligamento(cheia)
    if set(sem_faixa._instantaneo()) != set(com_faixa._instantaneo()):
        print("AUTOTESTE_FALHOU _instantaneo muda de chaves quando nao ha faixa")
        return 1
    for painel, rotulo in ((sem_faixa, "sem faixa"), (com_faixa, "com faixa")):
        try:
            painel._texto_aviso("PAROU ANDANDO", "teste")
        except Exception as erro:
            print(f"AUTOTESTE_FALHOU texto do aviso estourou {rotulo}: {erro!r}")
            return 1
        painel.parar_movimento("teste de desligamento")
        if painel.atuacao.fechou != 1 or painel.atuacao.aberta:
            print(f"AUTOTESTE_FALHOU atuacao nao desligou {rotulo}")
            return 1
        if painel.movimento_armado or painel.armando:
            print(f"AUTOTESTE_FALHOU continuou armado {rotulo}")
            return 1
        if painel.atuacao_var.texto != "DESARMADO - FULL OFF":
            print(f"AUTOTESTE_FALHOU painel nao mostrou FULL OFF {rotulo}")
            return 1
        if "teste de desligamento" not in painel.estado.texto:
            print(f"AUTOTESTE_FALHOU motivo nao apareceu na tela {rotulo}")
            return 1

    # 12) o minimo de segmentos e um botao da tela, e vale nos dois sentidos
    um_segmento = fuga.FaixaDetectada(0.0, 0.01, "esquerda", None, um_lado, None)
    if not fuga.portao_faixa(um_segmento, 0.0,
                             fuga.ParametrosBorda(minimo_segmentos=1))[0]:
        print("AUTOTESTE_FALHOU minimo 1 deveria aceitar um segmento so")
        return 1
    if fuga.portao_faixa(um_segmento, 0.0,
                         fuga.ParametrosBorda(minimo_segmentos=2))[0]:
        print("AUTOTESTE_FALHOU minimo 2 deveria recusar um segmento so")
        return 1

    # 13) intermitencia: quadro sem linha nao encerra a corrida enquanto a
    #     tolerancia aguenta, e encerra no primeiro quadro depois dela.
    #     Era aqui que a corrida morria: um unico quadro com 1 segmento.
    class _Quadros:
        _processar = Aplicacao._processar
        _seguir_de_memoria = Aplicacao._seguir_de_memoria
        _suavizar = Aplicacao._suavizar
        _esquecer_suavizacao = Aplicacao._esquecer_suavizacao
        _esquecer_memoria = Aplicacao._esquecer_memoria
        _instantaneo = Aplicacao._instantaneo
        _taxa = Aplicacao._taxa
        _texto_metricas = Aplicacao._texto_metricas
        montagem_frontal = Aplicacao.montagem_frontal
        parametros_borda = Aplicacao.parametros_borda
        velocidade, ganho, suavizacao, d_alvo_m = 0.60, 2.0, 0.50, 0.25
        limiar_branco, margem_horizonte_px = 180, 15
        minimo_segmentos = 2
        aceitar_so_esquerda = True
        camera_serial = "0000"
        simular = False
        movimento_armado, armando = True, False

        def __init__(self, tolerancia, montagem):
            self.quadros_tolerados = tolerancia
            self.altura_m = montagem.altura_m
            self.inclinacao_deg = montagem.inclinacao_deg
            self.quadros = self.detectados = self.quadros_de_memoria = 0
            self.quadros_no_estado = 0
            self.instante_anterior = None
            self.ultimo_portao = None
            self.ultima_borda = None
            self.ultimo_quadro_s = None
            self.ultimo_pulso = None
            self.angulo_anterior = 0.0
            self.psi_suave = self.erro_suave = self.instante_suave = None
            self.faixa_memoria = None
            self.quadros_sem_faixa = 0
            self.historico = collections.deque(maxlen=JANELA_TAXA)
            self.metricas = _VarFalsa()
            self.pulsos = []
            self.parou = None

        def _desenhar(self, _q):
            pass

        def _dizer(self, *_a, **_k):
            pass

        def _registrar(self, *_a, **_k):
            pass

        def _atualizar_botao_armar(self):
            pass

        def _aplicar_movimento(self, faixa, pulso, instante):
            pode, motivo = fuga.portao_faixa(
                faixa, max(0.0, time.monotonic() - instante), self.parametros_borda())
            if not pode:
                self.parar_movimento(motivo)
                return
            self.pulsos.append(int(pulso))

        def parar_movimento(self, motivo="parada solicitada"):
            self.movimento_armado = False
            if self.parou is None:
                self.parou = (self.quadros, motivo)

    intr = {"fx": m.fx, "fy": m.fy, "cx": m.cx, "cy": m.cy}
    bom = faixa_sintetica(m, 0.25, 0.0, 0.50)
    vazio = quadro_vazio()
    for tolerancia, esperado in ((0, 4), (3, 7), (12, 16)):
        painel = _Quadros(tolerancia, m)
        for _ in range(3):
            painel._processar(bom, intr, time.monotonic())
        if painel.parou is not None:
            print(f"AUTOTESTE_FALHOU parou com a faixa na tela: {painel.parou}")
            return 1
        pulsos_com_faixa = len(painel.pulsos)
        for _ in range(20):
            painel._processar(vazio, intr, time.monotonic())
        if painel.parou is None:
            print(f"AUTOTESTE_FALHOU nunca parou com tolerancia {tolerancia}")
            return 1
        if painel.parou[0] != esperado:
            print(f"AUTOTESTE_FALHOU tolerancia {tolerancia} parou no quadro "
                  f"{painel.parou[0]}, esperado {esperado}")
            return 1
        if painel.quadros_de_memoria != tolerancia:
            print(f"AUTOTESTE_FALHOU tolerancia {tolerancia} seguiu de memoria "
                  f"{painel.quadros_de_memoria} quadros")
            return 1
        if len(painel.pulsos) != pulsos_com_faixa + tolerancia:
            print(f"AUTOTESTE_FALHOU tolerancia {tolerancia} nao esterçou "
                  "durante a memoria")
            return 1
        if painel.faixa_memoria is not None or painel.quadros_sem_faixa:
            print("AUTOTESTE_FALHOU memoria nao foi esquecida ao parar")
            return 1

    # a faixa valida sempre zera o contador: piscada nao acumula
    painel = _Quadros(3, m)
    for i in range(30):
        painel._processar(vazio if i % 4 == 3 else bom, intr, time.monotonic())
    if painel.parou is not None:
        print(f"AUTOTESTE_FALHOU piscada de 1 em 4 quadros parou: {painel.parou}")
        return 1

    print(f"AUTOTESTE_OK psi_erro_max={pior_psi:.2f}deg d_erro_max={pior_d:.1f}cm "
          f"centro_erro_max={pior_centro:.1f}cm largura_erro_max={pior_largura:.1f}cm "
          f"tremor_filtrado={tremor_suave / tremor_cru:.2f}x "
          "modos=centro+direita+esquerda faixa_dupla=nao_vira_rua "
          "portoes=faixa+idade+segmentos+erro+largura armar=3_etapas "
          "memoria=0+3+12_quadros min_segmentos=1_ou_2 "
          "desliga=antes_do_aviso "
          "atuadores=NAO_IMPORTADOS_ATE_ARMAR")
    return 0


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--simular", action="store_true",
                        help="linha sintetica que oscila; nao acessa USB")
    parser.add_argument("--autoteste", action="store_true",
                        help="valida a cadeia sem GUI, camera nem hardware")
    parser.add_argument("--autoteste-tela", action="store_true",
                        help="confere que nada da tela fica escondido nem "
                             "espremido em 853x480; precisa de DISPLAY")
    parser.add_argument("--camera-serial", default=None,
                        help="serial SDK da camera; sobrepoe a montagem salva")
    parser.add_argument("--somente-diagnostico", action="store_true",
                        help="bloqueia PCA9685 e motores; so camera e percepcao")
    args = parser.parse_args(argv)
    if args.autoteste:
        return autoteste()
    if args.autoteste_tela:
        return autoteste_tela()
    try:
        from PIL import Image, ImageTk  # noqa: F401
    except ImportError as exc:
        print(f"Pillow ausente: {exc}; camera e hardware nao acessados")
        return 1
    montagem, aviso = carregar_montagem()
    if args.camera_serial:
        montagem["serial"] = args.camera_serial
    root = tk.Tk()
    app = Aplicacao(root, args.simular, montagem, aviso,
                    permitir_atuacao=not args.somente_diagnostico and not args.simular)
    for sinal in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sinal, lambda *_: root.after(0, app.fechar))
    root.mainloop()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
