#!/usr/bin/env python3
"""Teste integrado: avanca por Hall e corrige rumo relativo pelo BNO055.

IMPORTANTE: a distancia e estimada pela calibracao atual de bancada
(17,756828 mm/pulso). Ela ainda precisa ser validada fisicamente sob carga.
A velocidade (m/s) usa os mesmos pulsos Hall e tambem nao foi validada em fita;
o Hall nao tem sentido, entao a velocidade e sempre >= 0.
Hall: mesmo GpiodEdgeSource da odometria isolada, borda de descida,
debounce zero e buffer de 256 eventos; nao ha polling de GPIO na GUI.
"""

from __future__ import annotations

if __name__ == "__main__":
    import sys as _sys_sim
    if any(a in ("-simulacao", "--simulacao", "--simular") for a in _sys_sim.argv[1:]):
        from _simulacao_local import preparar_execucao
        preparar_execucao(__file__)


import argparse
import math
import os
import signal
import threading
import time
import tkinter as tk
from dataclasses import dataclass
from tkinter import messagebox, ttk
from types import SimpleNamespace
from _percurso_rumo import (
    BnoSampler, HeadingHold, ImuReadiness, KP_US_PER_DEG,
    KP_MIN_US_PER_DEG, KP_MAX_US_PER_DEG,
    MAX_CORRECTION_US, MAX_SLEW_US_S, validate_bno,
)
from _percurso_parada import (
    ANTES_MAX, ANTES_MIN, ANTES_PADRAO, ajustar, gatilho_pulsos,
    parametro_padrao,
)
from _percurso_velocidade import Velocimetro
from _calibracao_compartilhada import carregar_calibracao, registrar_uso
from _perfil_movimento import carregar_perfil, publicar_parametros, observar_perfil, aplicar_controller
import json
from datetime import datetime
from pathlib import Path

from _display_ui import (
    configurar_janela_touch, criar_area_operacional, criar_area_rolavel,
    excluir_widget_do_gesto_saida,
)


DISTANCIA_INICIAL_M = 5
DISTANCIA_MINIMA_M = 1
DISTANCIA_MAXIMA_M = 50
MM_POR_PULSO = 17.756828042029266
PERIODO_ATUALIZACAO_MS = 50
PERIODO_REENVIO_ESC_S = 0.25
TEMPO_SEM_PULSO_S = 5.0
TEMPO_SEGURAR_INICIO_S = 2.0
TEMPO_APOS_SOLTAR_S = 3.0  # neutro (PWM) so comeca ao soltar; 3 s = antes 2 s segurando + 1 s
LOG_EVENTOS = Path(__file__).resolve().with_name("PERCURSO_EVENTOS.txt")
LOG_PARADAS = Path(__file__).resolve().with_name("PERCURSO_PARADAS.txt")
CONFIG_PARAMETROS = Path(__file__).resolve().with_name("PERCURSO_RETO_CONFIG.json")
CONFIG_SCHEMA = 1
TEMPO_OBSERVAR_PARADA_S = 3.0  # Hall continua contando apos o corte; registrar parada final.
TEMPO_MAXIMO_IMU_S = 60.0  # Limite experimental por trecho, nao deriva validada.


def pulsos_para_distancia(distancia_m: int) -> int:
    """Converte a meta para pulsos sem parar antes da distancia selecionada."""
    return math.ceil(distancia_m * 1000.0 / MM_POR_PULSO)


def calcular_giro_relativo(referencia: float, atual: float) -> float:
    """Retorna a menor diferenca assinada, inclusive na passagem 0/360."""
    return (atual - referencia + 180.0) % 360.0 - 180.0


def carregar_parametros_config(caminho):
    """Le PARADA ANTES e AJUSTE AUTO RETA salvos; nao acessa hardware.

    Arquivo ausente devolve os padroes do modulo. Conteudo invalido tambem
    devolve os padroes, com um aviso: falha de config nao impede o teste.
    """
    parada, ganho, aviso = ANTES_PADRAO, KP_US_PER_DEG, None
    caminho = Path(caminho)
    if not caminho.exists():
        return parada, ganho, None
    try:
        payload = json.loads(caminho.read_text(encoding="utf-8"))
        if not isinstance(payload, dict) or payload.get("schema") != CONFIG_SCHEMA:
            raise ValueError("schema de configuracao incompativel")
        bruto_parada = payload.get("parada_antes_pulsos", parada)
        if isinstance(bruto_parada, bool) or not float(bruto_parada).is_integer():
            raise ValueError("parada antes deve ser inteiro")
        parada = min(ANTES_MAX, max(ANTES_MIN, int(bruto_parada)))
        ganho = min(
            KP_MAX_US_PER_DEG,
            max(KP_MIN_US_PER_DEG,
                float(payload.get("auto_reta_us_por_grau", ganho))))
    except (OSError, ValueError, TypeError) as exc:
        parada, ganho = ANTES_PADRAO, KP_US_PER_DEG
        aviso = (f"Config de parametros ignorada ({exc}); voltaram ao padrao "
                 f"(-{ANTES_PADRAO}p e {KP_US_PER_DEG:.0f} us/grau).")
    return parada, ganho, aviso


def salvar_parametros_config(caminho, *, parada_antes, ganho_auto):
    """Grava PARADA ANTES e AJUSTE AUTO RETA em JSON atomico (tmp+replace).

    Persistencia pura: nenhum PWM, GPIO, I2C ou sensor e acessado.
    """
    payload = {
        "schema": CONFIG_SCHEMA,
        "salvo_em": datetime.now().astimezone().isoformat(timespec="seconds"),
        "parada_antes_pulsos": int(parada_antes),
        "auto_reta_us_por_grau": float(ganho_auto),
    }
    caminho = Path(caminho)
    temporario = caminho.with_name(caminho.name + ".tmp")
    try:
        with temporario.open("w", encoding="utf-8", newline="\n") as arquivo:
            json.dump(payload, arquivo, ensure_ascii=False, indent=2)
            arquivo.write("\n")
            arquivo.flush()
            os.fsync(arquivo.fileno())
        os.replace(temporario, caminho)
    finally:
        if temporario.exists():
            try:
                temporario.unlink()
            except OSError:
                pass
    return payload


def argumentos_odometria():
    """Mesmo leitor de borda FALLING do teste Hall, sem filtrar pulsos curtos."""
    from odometria_teste import DEFAULT_GPIO, DEFAULT_EVENT_BUFFER_SIZE
    return SimpleNamespace(gpio=DEFAULT_GPIO, chip=None, offset=None,
                           debounce_ms=0.0, buffer_eventos=DEFAULT_EVENT_BUFFER_SIZE)


@dataclass
class Leitura:
    pulsos: int = 0
    heading: float = 0.0
    pitch: float = 0.0
    roll: float = 0.0
    sys: int = 0
    gyr: int = 0
    acc: int = 0
    mag: int = 0


class Aplicacao:
    def __init__(self, root: tk.Tk, *, inicializar_hardware: bool = True, calibracao_dir=None):
        self.root = root
        self.root.title("Teste de percurso reto configurável")
        configurar_janela_touch(self.root)
        self.root.configure(bg="#101820")
        self.conteudo = criar_area_operacional(self.root)
        self.conteudo.configure(bg="#101820")

        self.controller = None
        self.pca = None
        self.i2c = None
        self.lock = None
        self.bno = None
        self.bno_sampler = None
        self.rumo = None
        self.ultimo_bno = None
        self.correcao_pwm_us = 1500
        self.bno_pronto = False
        self.imu_ready = ImuReadiness()
        self.bno_sample_time = None
        self.counter = None
        self.edge_source = None
        self.movendo = False
        self.armando = False
        self.inicio_s = 0.0
        self.ultimo_reenvio_s = 0.0
        self.ultimo_pulso_s = 0.0
        self.pulsos_inicio = 0
        self.arme_info = None
        self.neutro_enviado = False  # PWM de neutro so e emitido APOS soltar o botao
        self.pulsos_atuais = 0
        self.referencia_bno = None
        self.finalizado = False
        self.fechando = False
        self.distancia_meta_m = DISTANCIA_INICIAL_M
        self.pulsos_meta = pulsos_para_distancia(self.distancia_meta_m)
        self.inicio_pressao_s = None
        self.agendamento_pressao = None
        self.pressao_pronta = False
        self.soltou_em = None
        self.armou_em = None
        self.agendamento_largada = None
        self.geracao_largada = 0
        self.confirmou_sentido = tk.BooleanVar(value=False)
        self.inverter_correcao = tk.BooleanVar(value=False)
        self.auto_corrigir_direcao = tk.BooleanVar(value=True)
        self.executar_sem_imu = tk.BooleanVar(value=False)

        self.estado_var = tk.StringVar(value="PRONTO — pressione INICIAR")
        self.distancia_var = tk.StringVar(value="0,000 m")
        self.meta_var = tk.StringVar(value=f"{self.distancia_meta_m} m")
        self.modo_parada = "ANTES"  # unico modo: desliga N pulsos Hall antes da meta
        self.config_parametros = CONFIG_PARAMETROS
        (self.param_parada, self.ganho_auto_reta,
         self.param_aviso) = carregar_parametros_config(self.config_parametros)
        self.calibracao_movimento = carregar_calibracao(calibracao_dir)
        self.perfil_dir=calibracao_dir
        self.param_parada = self.calibracao_movimento.parada(self.param_parada)
        self.ganho_auto_reta = self.calibracao_movimento.ganho(self.ganho_auto_reta)
        self._ajuste_manual = False
        self.modo_var = tk.StringVar(value=self._texto_modo())
        self.ganho_auto_var = tk.StringVar(value=self._texto_ganho_auto())
        self.registro_parada = None
        self.velocimetro = Velocimetro(MM_POR_PULSO)
        self.velocidade_corte_m_s = None
        self.velocidade_titulo_var = tk.StringVar(value="VELOCIDADE HALL")
        self.velocidade_var = tk.StringVar(value="--- m/s")
        self.velocidade_detalhe_var = tk.StringVar(value="Máx: --- m/s   |   Corte: --- m/s")
        self.progresso_var = tk.StringVar(
            value=f"0 / {self.pulsos_meta} pulsos   •   0,0%   •   --- m/s")
        self.bno_abs_var = tk.StringVar(value="Heading  ---°   Pitch  ---°   Roll  ---°")
        self.bno_rel_var = tk.StringVar(value="Relativo H  ---°   P  ---°   R  ---°")
        self.cal_var = tk.StringVar(value="Calibração: GYR -  ACC -")
        self.aviso_var = tk.StringVar(
            value="Distância ESTIMADA pela calibração de bancada; validação sob carga pendente."
        )
        if self.param_aviso:
            self.aviso_var.set(self.param_aviso)
        elif any(k in self.calibracao_movimento.valores for k in ('ganho','parada')):
            self.aviso_var.set(f"Auto calibração {self.calibracao_movimento.situacao(('ganho','parada'))}: "
                               f"parada {self.param_parada}p; rumo {self.ganho_auto_reta:g} µs/°")

        self._montar_interface()
        self._sincronizar_perfil(carregar_perfil(self.perfil_dir))
        observar_perfil(root,lambda:self.movendo or self.armando or self.fechando or self.registro_parada is not None,
                        self._sincronizar_perfil,self.perfil_dir)
        self.root.protocol("WM_DELETE_WINDOW", self.fechar)
        if inicializar_hardware:
            self.root.after(100, self._inicializar_hardware)

    def _sincronizar_perfil(self,perfil):
        global MM_POR_PULSO
        if getattr(self,'_ajuste_manual',False):return
        self.perfil_movimento=perfil
        self.param_parada=perfil.valores['parada_pulsos'];self.ganho_auto_reta=perfil.valores['ganho_reta']
        MM_POR_PULSO=perfil.valores['mm_por_pulso']
        self.calibracao_movimento=carregar_calibracao(self.perfil_dir)
        self.modo_var.set(self._texto_modo());self.ganho_auto_var.set(self._texto_ganho_auto())
        self.pulsos_meta=pulsos_para_distancia(self.distancia_meta_m)
        self.barra.configure(maximum=self.pulsos_meta,value=0)
        if self.counter:self.counter.set_mm_per_pulse(MM_POR_PULSO)
        self.velocimetro=Velocimetro(MM_POR_PULSO)
        aplicar_controller(self.controller,perfil)

    def _montar_interface(self):
        """Uma tela: telemetria, meta e parada permanecem visíveis em 853x480."""
        estilo = ttk.Style()
        estilo.configure("Grande.Horizontal.TProgressbar", thickness=12)
        self.conteudo.grid_columnconfigure(0, weight=1)
        self.conteudo.grid_rowconfigure(1, weight=1)
        # Rodapé com espaço próprio: mensagens/sensores nunca empurram INICIAR
        # ou a emergência para fora da área lógica do Touch Display.
        self.conteudo.grid_rowconfigure(4, weight=0, minsize=72)
        margem = 12

        topo = tk.Frame(self.conteudo, bg="#101820")
        topo.grid(row=0, column=0, sticky="ew", padx=margem, pady=(6, 2))
        tk.Label(topo, text="PERCURSO RETO", font=("Sans", -20, "bold"),
                 fg="white", bg="#101820").pack(side="left", padx=(0, 12))
        estado = tk.Label(topo, textvariable=self.estado_var,
                          font=("Sans", -16, "bold"), height=2,
                          fg="#62d9ff", bg="#101820", wraplength=600)
        estado.pack(side="left", fill="x", expand=True)

        # Uma tela: confirmacao obrigatoria e estado IMU sempre junto da meta.
        # A linha de medidas nao expande; o espaco restante acomoda o BNO.
        self.abas = tk.Frame(self.conteudo, bg="#101820")
        self.abas.grid(row=1, column=0, sticky="nsew", padx=margem)
        self.abas.grid_columnconfigure(0, weight=1)
        self.abas.grid_rowconfigure(1, weight=1)
        pagina_percurso = tk.Frame(self.abas, bg="#101820")
        pagina_bno = tk.Frame(self.abas, bg="#1d2a34")
        pagina_percurso.grid(row=0, column=0, sticky="ew")
        pagina_bno.grid(row=1, column=0, sticky="nsew")
        for pagina in (pagina_percurso, pagina_bno):
            pagina.grid_columnconfigure(0, weight=1)
            pagina.grid_rowconfigure(0, weight=1)

        centro = tk.Frame(pagina_percurso, bg="#101820")
        centro.grid(row=0, column=0, sticky="nsew")
        centro.grid_columnconfigure((0, 1), weight=1, uniform="medidas")
        centro.grid_rowconfigure(0, weight=0)
        seletor = tk.Frame(centro, bg="#101820")
        seletor.grid(row=0, column=0, sticky="nsew")
        selecao = tk.Frame(seletor, bg="#101820")
        selecao.pack()
        tk.Label(selecao, text="META", font=("Sans", -17, "bold"),
                 fg="#c9d6df", bg="#101820").pack(side="left", padx=(0, 6))
        self.botao_menos = tk.Button(
            selecao, text="−", font=("Sans", -26, "bold"), width=3,
            bg="#34536b", fg="white", activebackground="#4a7597",
            command=lambda: self._alterar_meta(-1)
        )
        self.botao_menos.pack(side="left", padx=4)
        tk.Label(selecao, textvariable=self.meta_var, font=("Sans", -36, "bold"),
                 width=5, fg="#ffd166", bg="#101820").pack(side="left")
        self.botao_mais = tk.Button(
            selecao, text="+", font=("Sans", -26, "bold"), width=3,
            bg="#34536b", fg="white", activebackground="#4a7597",
            command=lambda: self._alterar_meta(1)
        )
        self.botao_mais.pack(side="left", padx=4)
        parada = tk.Frame(seletor, bg="#101820")
        parada.pack()
        self.botao_param_menos = tk.Button(
            parada, text="-", font=("Sans", -16, "bold"), width=2,
            bg="#34536b", fg="white", command=lambda: self._ajustar_parada(-1))
        self.botao_param_menos.pack(side="left", padx=2)
        self.botao_modo = tk.Label(
            parada, textvariable=self.modo_var, font=("Sans", -14, "bold"), width=26,
            bg="#5a4a1d", fg="white")
        self.botao_modo.pack(side="left", padx=2)
        self.botao_param_mais = tk.Button(
            parada, text="+", font=("Sans", -16, "bold"), width=2,
            bg="#34536b", fg="white", command=lambda: self._ajustar_parada(1))
        self.botao_param_mais.pack(side="left", padx=2)
        ajuste_auto = tk.Frame(seletor, bg="#101820")
        ajuste_auto.pack(pady=(2, 0))
        self.botao_ganho_menos = tk.Button(
            ajuste_auto, text="-", font=("Sans", -16, "bold"), width=2,
            bg="#34536b", fg="white", command=lambda: self._ajustar_ganho_auto(-1))
        self.botao_ganho_menos.pack(side="left", padx=2)
        tk.Label(
            ajuste_auto, textvariable=self.ganho_auto_var,
            font=("Sans", -14, "bold"), width=26,
            bg="#174f62", fg="white").pack(side="left", padx=2)
        self.botao_ganho_mais = tk.Button(
            ajuste_auto, text="+", font=("Sans", -16, "bold"), width=2,
            bg="#34536b", fg="white", command=lambda: self._ajustar_ganho_auto(1))
        self.botao_ganho_mais.pack(side="left", padx=2)
        # Linha propria: na area logica 853x480 a linha do ganho nao comporta o
        # botao e o pack cortaria "SALVAR" na borda; assim ele nunca compete
        # largura com os labels das configuracoes.
        self.botao_salvar_parametros = tk.Button(
            seletor, text="SALVAR PARAMETROS", font=("Sans", -15, "bold"), width=18,
            bg="#2e7d32", fg="white", activebackground="#43a047",
            command=lambda: self._salvar_parametros("botao SALVAR"))
        self.botao_salvar_parametros.pack(pady=(4, 0), ipady=6)
        percorrido = tk.Frame(centro, bg="#101820")
        percorrido.grid(row=0, column=1, sticky="nsew")
        tk.Label(percorrido, text="DISTÂNCIA ESTIMADA", font=("Sans", -17, "bold"),
                 fg="#c9d6df", bg="#101820").pack()
        tk.Label(percorrido, textvariable=self.distancia_var,
                 font=("Sans", -38, "bold"), fg="#68f294", bg="#101820").pack()
        tk.Label(percorrido, textvariable=self.velocidade_titulo_var,
                 font=("Sans", -15, "bold"),
                 fg="#c9d6df", bg="#101820").pack(pady=(1, 0))
        tk.Label(percorrido, textvariable=self.velocidade_var,
                 font=("Sans", -34, "bold"), fg="#62d9ff", bg="#101820").pack()
        tk.Label(percorrido, textvariable=self.velocidade_detalhe_var,
                 font=("Sans", -12, "bold"), fg="#d6e4ec", bg="#101820").pack()
        tk.Label(centro, textvariable=self.progresso_var, font=("Sans", -18, "bold"),
                 fg="white", bg="#101820").grid(row=1, column=0, columnspan=2)
        self.barra = ttk.Progressbar(centro, maximum=self.pulsos_meta,
                                     style="Grande.Horizontal.TProgressbar")
        self.barra.grid(row=2, column=0, columnspan=2, sticky="ew", pady=(3, 5))

        caixa_bno = tk.Frame(pagina_bno, bg="#1d2a34", bd=1, relief="ridge")
        caixa_bno.grid(row=0, column=0, sticky="nsew", pady=3)
        cabecalho_bno = tk.Frame(caixa_bno, bg="#1d2a34")
        cabecalho_bno.pack(fill="x")
        tk.Label(cabecalho_bno, text="BNO055 — IMUPLUS relativo", font=("Sans", -14, "bold"),
                 fg="#ffd166", bg="#1d2a34").pack(side="left")
        self.check_inverter = tk.Checkbutton(cabecalho_bno, text="Inverter correção",
                                             variable=self.inverter_correcao,
                                             font=("Sans", -12))
        self.check_inverter.pack(side="right")
        self.botao_zerar_bno = tk.Button(cabecalho_bno, text="ZERAR BNO", font=("Sans", -13, "bold"),
                                         command=self._zerar_bno)
        self.botao_zerar_bno.pack(side="right", padx=5)
        tk.Label(caixa_bno, textvariable=self.bno_abs_var,
                 font=("Monospace", -15, "bold"), height=1, fg="white", bg="#1d2a34").pack()
        tk.Label(caixa_bno, textvariable=self.bno_rel_var,
                 font=("Monospace", -14, "bold"), height=1, fg="#9be7ff", bg="#1d2a34").pack()
        linha_opcoes = tk.Frame(caixa_bno, bg="#1d2a34")
        linha_opcoes.pack(fill="x", pady=(0, 1))
        tk.Label(linha_opcoes, textvariable=self.cal_var, font=("Sans", -12, "bold"),
                 height=1, fg="#c9d6df", bg="#1d2a34").pack(side="left", padx=(3, 5))
        self.check_sentido = tk.Checkbutton(
            linha_opcoes, text="Sentido conferido", variable=self.confirmou_sentido,
            font=("Sans", -12), pady=0)
        self.check_sentido.pack(side="left", padx=3)
        self.check_auto_correcao = tk.Checkbutton(
            linha_opcoes, text="AUTO RETA (BNO)", variable=self.auto_corrigir_direcao,
            command=self._alternar_auto_correcao, font=("Sans", -12, "bold"), pady=0,
            fg="#005b96")
        self.check_auto_correcao.pack(side="left", padx=3)
        self.check_sem_imu = tk.Checkbutton(
            linha_opcoes, text="EXECUTAR SEM IMU", variable=self.executar_sem_imu,
            command=self._alternar_modo_sem_imu, font=("Sans", -12, "bold"), pady=0,
            fg="#8b0000")
        self.check_sem_imu.pack(side="right", padx=3)

        aviso = tk.Label(self.conteudo, textvariable=self.aviso_var,
                        font=("Sans", -15, "bold"), height=2,
                        fg="#ffcc66", bg="#101820", wraplength=800)
        aviso.grid(row=3, column=0, sticky="ew", padx=margem, pady=3)

        botoes = tk.Frame(self.conteudo, bg="#101820")
        botoes.grid(row=4, column=0, sticky="ew", padx=margem, pady=(3, 8))
        botoes.grid_columnconfigure((0, 1), weight=1, uniform="acoes")
        botoes.grid_rowconfigure(0, minsize=52)
        self.botao_iniciar = tk.Button(
            botoes, text="SEGURE 2 s PARA INICIAR", font=("Sans", -20, "bold"),
            bg="#159447", fg="white", activebackground="#20b85b", height=2,
            state="disabled"
        )
        self.botao_iniciar.bind("<ButtonPress-1>", self._iniciar_pressao)
        self.botao_iniciar.bind("<ButtonRelease-1>", self._soltar_pressao)
        self.botao_iniciar.bind("<Leave>", self._cancelar_pressao)
        excluir_widget_do_gesto_saida(self.botao_iniciar)
        self.botao_iniciar.grid(row=0, column=0, sticky="ew", padx=(0, 6))
        tk.Button(
            botoes, text="PARADA DE EMERGÊNCIA", font=("Sans", -19, "bold"),
            bg="#c62828", fg="white", activebackground="#ef5350", height=2,
            command=lambda: self.parar("PARADA DE EMERGÊNCIA", erro=True)
        ).grid(row=0, column=1, sticky="ew", padx=(6, 0))

        def ajustar_textos(evento):
            largura = max(200, evento.width - 2 * margem)
            estado.configure(wraplength=max(200, largura-210))
            aviso.configure(wraplength=largura)

        self.conteudo.bind("<Configure>", ajustar_textos, add="+")

    def _inicializar_hardware(self):
        try:
            import board
            import busio
            from adafruit_pca9685 import PCA9685
            from Controle_BT_teste import (
                PCA_ADDRESS, PWM_FREQUENCY_HZ, VehicleController, acquire_control_lock
            )
            from bno055_teste import BNO055
            from odometria_teste import GpiodEdgeSource, PulseCounter

            self.lock = acquire_control_lock()
            self.i2c = busio.I2C(board.SCL, board.SDA)
            self.pca = PCA9685(self.i2c, address=PCA_ADDRESS)
            self.pca.frequency = PWM_FREQUENCY_HZ
            self.controller = VehicleController(self.pca, watchdog_seconds=1)
            self.controller.initialize_off()

            self.bno = BNO055.open_detected("/dev/i2c-1", None)
            self.bno.initialize_imuplus()
            self.bno_sampler = BnoSampler(self._ler_bno)
            self.bno_sampler.start()

            self.counter = PulseCounter(
                pulses_per_reduction_rev=6,
                speed_window=6,
                speed_timeout_s=1.0,
                mm_per_pulse=MM_POR_PULSO,
            )
            # GpiodEdgeSource solicita Edge.FALLING e drena eventos em thread;
            # nao ha polling da tela nem debounce de 8 ms nesta aquisicao.
            argumentos_gpio = argumentos_odometria()
            self.edge_source = GpiodEdgeSource(argumentos_gpio, self.counter)

            self.estado_var.set("PRONTO — pressione INICIAR")
            self._atualizar()
        except Exception as exc:
            self.estado_var.set("FALHA NA INICIALIZAÇÃO")
            messagebox.showerror("Falha ao iniciar", str(exc))
            self.fechar()

    @staticmethod
    def _valor(objeto, *nomes, padrao=0):
        for nome in nomes:
            if isinstance(objeto, dict) and nome in objeto:
                return objeto[nome]
            if hasattr(objeto, nome):
                return getattr(objeto, nome)
        return padrao

    def _snapshot_pulsos(self) -> int:
        snap = self.counter.snapshot()
        return int(self._valor(snap, "pulses", "pulsos", "pulse_count", "total_pulses"))

    def _texto_modo(self) -> str:
        return f"PARADA ANTES -{self.param_parada}p ({self.param_parada * MM_POR_PULSO:.0f} mm)"

    def _texto_ganho_auto(self) -> str:
        return f"AJUSTE AUTO RETA {self.ganho_auto_reta:g} µs/°"

    def _parada_bloqueada(self) -> bool:
        return self.movendo or self.armando

    def _ajustar_parada(self, delta: int):
        if self._parada_bloqueada():
            return
        self.param_parada = ajustar(self.modo_parada, self.param_parada, delta)
        self._ajuste_manual = True
        self.modo_var.set(self._texto_modo())
        self._salvar_parametros('ajuste manual')

    def _ajustar_ganho_auto(self, delta: int):
        """Ajusta a intensidade proporcional; limite absoluto permanece +/-90 us."""
        if self._parada_bloqueada():
            return
        self._ajuste_manual = True
        self.ganho_auto_reta = min(
            KP_MAX_US_PER_DEG,
            max(KP_MIN_US_PER_DEG, self.ganho_auto_reta + delta),
        )
        self.ganho_auto_var.set(self._texto_ganho_auto())
        self.aviso_var.set(
            f"AUTO RETA: ajuste {self.ganho_auto_reta:.0f} µs/°; "
            f"limite de segurança permanece ±{MAX_CORRECTION_US:.0f} µs.")
        self._atualizar_botoes_meta()
        self._salvar_parametros('ajuste manual')

    def _salvar_parametros(self, origem: str) -> bool:
        """Persiste PARADA ANTES e AJUSTE AUTO RETA; nao escreve PWM nem abre hardware."""
        if (origem == 'ao clicar INICIAR' and not getattr(self, '_ajuste_manual', False)
                and getattr(self, 'calibracao_movimento', None)
                and self.calibracao_movimento.valores):
            return True  # leitura central nao sobrescreve a configuracao manual
        try:
            salvar_parametros_config(
                self.config_parametros,
                parada_antes=self.param_parada,
                ganho_auto=self.ganho_auto_reta,
            )
            base=getattr(self,'perfil_movimento',carregar_perfil(getattr(self,'perfil_dir',None)))
            valores=dict(parada_pulsos=self.param_parada,ganho_reta=self.ganho_auto_reta)
            delta={k:v for k,v in valores.items() if v!=base.valores[k]}
            self.perfil_movimento=publicar_parametros(delta,'Percurso Reto',getattr(self,'perfil_dir',None))
            self._ajuste_manual=False
        except (OSError,ValueError) as exc:
            self.aviso_var.set(
                f"NAO FOI POSSIVEL SALVAR ({origem}): {exc}. "
                "Os valores valem apenas nesta sessao.")
            return False
        self.aviso_var.set(
            f"Parametros salvos ({origem}): PARADA ANTES -{self.param_parada}p; "
            f"AUTO RETA {self.ganho_auto_reta:.0f} us/grau. "
            "Serao restaurados na proxima abertura.")
        return True

    def _alterar_meta(self, incremento: int):
        if self.movendo or self.armando:
            return
        nova = min(DISTANCIA_MAXIMA_M,
                   max(DISTANCIA_MINIMA_M, self.distancia_meta_m + incremento))
        self.distancia_meta_m = nova
        self.pulsos_meta = pulsos_para_distancia(nova)
        self.meta_var.set(f"{nova} m")
        self.barra.configure(maximum=self.pulsos_meta, value=0)
        self.progresso_var.set(self._texto_progresso(0, 0.0, None))
        self._atualizar_botoes_meta()

    def _texto_progresso(self, pulsos: int, percentual: float,
                         velocidade_m_s: float | None) -> str:
        """Linha unica do progresso: pulsos, percentual e velocidade Hall."""
        texto = (f"{pulsos} / {self.pulsos_meta} pulsos   •   {percentual:.1f}%   •   "
                 f"{Velocimetro.texto(velocidade_m_s)}")
        return texto.replace(".", ",")

    def _atualizar_velocidade_ui(self, atual: float | None) -> None:
        """Atualiza o painel grande sem alterar a estimativa ou o controle."""
        self.velocidade_var.set(Velocimetro.texto(atual))
        maxima = Velocimetro.texto(self.velocimetro.velocidade_maxima_m_s)
        corte = Velocimetro.texto(self.velocidade_corte_m_s)
        self.velocidade_detalhe_var.set(f"Máx: {maxima}   |   Corte: {corte}")

    def _atualizar_botoes_meta(self):
        bloqueado = self.movendo or self.armando
        self.botao_menos.config(
            state="disabled" if bloqueado or self.distancia_meta_m <= DISTANCIA_MINIMA_M else "normal"
        )
        self.botao_mais.config(
            state="disabled" if bloqueado or self.distancia_meta_m >= DISTANCIA_MAXIMA_M else "normal"
        )
        sem_imu = self.executar_sem_imu.get()
        auto_correcao = self.auto_corrigir_direcao.get()
        self.check_sentido.config(
            state="disabled" if bloqueado or sem_imu or not auto_correcao else "normal")
        self.check_inverter.config(
            state="disabled" if bloqueado or sem_imu or not auto_correcao else "normal")
        self.botao_zerar_bno.config(state="disabled" if bloqueado or sem_imu else "normal")
        self.check_auto_correcao.config(state="disabled" if bloqueado or sem_imu else "normal")
        self.check_sem_imu.config(state="disabled" if bloqueado else "normal")
        ajuste = "disabled" if self._parada_bloqueada() else "normal"
        self.botao_param_menos.config(state=ajuste)
        self.botao_param_mais.config(state=ajuste)
        ajuste_auto = ("disabled" if bloqueado or sem_imu or not auto_correcao
                       else "normal")
        self.botao_ganho_menos.config(
            state="disabled" if ajuste_auto == "disabled"
            or self.ganho_auto_reta <= KP_MIN_US_PER_DEG else "normal")
        self.botao_ganho_mais.config(
            state="disabled" if ajuste_auto == "disabled"
            or self.ganho_auto_reta >= KP_MAX_US_PER_DEG else "normal")
        self.botao_salvar_parametros.config(state=ajuste)

    def _zerar_bno(self):
        """Zera o relativo exibido (H/P/R) no ultimo valor; nao calibra nem atua."""
        if self.movendo or self.armando or self.ultimo_bno is None:
            return
        self.referencia_bno = self.ultimo_bno
        self.bno_rel_var.set("Relativo H  +0.0   P  +0.0   R  +0.0  (zerado)")

    def _alternar_modo_sem_imu(self):
        """Seleciona percurso sem correcao de rumo; nunca usa IMU nao pronta."""
        if self.movendo or self.armando:
            return
        self.referencia_bno = None
        self.rumo = None
        self.ultimo_bno = None
        self.imu_ready.reset()
        self.bno_pronto = False
        if self.executar_sem_imu.get():
            self.bno_abs_var.set("IMU ignorada — telemetria suspensa")
            self.bno_rel_var.set("Direção CH0 centralizada; sem correção de rumo")
            self.cal_var.set("MODO SEM IMU")
            self.aviso_var.set(
                "SEM IMU: direção centralizada, sem compensação de desvio. Hall continua obrigatório."
            )
        else:
            self.bno_abs_var.set("Heading  ---°   Pitch  ---°   Roll  ---°")
            self.bno_rel_var.set("Relativo H  ---°   P  ---°   R  ---°")
            self.cal_var.set("IMU: aguarde GYR/ACC=3 e 3 s parado")
            self.aviso_var.set(
                "Distância ESTIMADA pela calibração de bancada; validação sob carga pendente."
            )
        self._atualizar_botoes_meta()

    def _alternar_auto_correcao(self):
        """Atualiza a indicação; a escolha só passa a valer na próxima largada."""
        if self.movendo or self.armando or self.executar_sem_imu.get():
            return
        if self.auto_corrigir_direcao.get():
            self.aviso_var.set(
                "AUTO RETA ativo: confira o sentido; o BNO corrigirá CH0 para manter o rumo inicial.")
        else:
            self.aviso_var.set(
                "AUTO RETA desligado: BNO somente em telemetria; direção CH0 centralizada.")
        self._atualizar_botoes_meta()

    def _amostra_bno(self):
        if self.bno_sampler is None:
            raise RuntimeError("Leitor BNO indisponível")
        if hasattr(self.bno_sampler, "snapshot_sample"):
            values, self.bno_sample_time = self.bno_sampler.snapshot_sample()
            return values
        return self.bno_sampler.snapshot()  # Fonte sintetica dos testes.

    def _validar_largada(self):
        if self.controller is None or getattr(self.controller, "fault", None):
            raise RuntimeError("Controlador indisponível ou em falha")
        if getattr(self.edge_source, "error", None):
            raise RuntimeError(f"Falha Hall: {self.edge_source.error}")
        if self.executar_sem_imu.get():
            return None
        if self.auto_corrigir_direcao.get() and not self.confirmou_sentido.get():
            raise RuntimeError("Confirme primeiro o sentido BNO/direção")
        values = self._amostra_bno()
        validate_bno(values, mode="imuplus")
        stamp = self.bno_sample_time if self.bno_sample_time is not None else time.monotonic()
        self.imu_ready.observe(values, stamp)
        if not self.imu_ready.ready:
            raise RuntimeError("IMUPLUS: mantenha parado por 3 s com GYR/ACC=3 antes de iniciar")
        return values

    def _iniciar_pressao(self, _evento=None):
        if self.movendo or self.armando or not self.controller or self.inicio_pressao_s is not None:
            return
        if str(self.botao_iniciar.cget("state")) == "disabled":
            return
        self.geracao_largada += 1
        self.inicio_pressao_s = time.monotonic()
        self.pressao_pronta = False
        self.soltou_em = None
        # Arma somente em neutro durante a pressão; FRENTE só após soltura+1s.
        self.iniciar()
        if not self.armando:
            return
        self.botao_iniciar.config(text="SEGURE... 2,0 s", bg="#d28b16")
        self._acompanhar_pressao()

    def _acompanhar_pressao(self, token=None):
        if token is not None and token != self.geracao_largada:
            return
        if self.inicio_pressao_s is None or not self.armando:
            return
        decorrido = time.monotonic() - self.inicio_pressao_s
        restante = max(0.0, TEMPO_SEGURAR_INICIO_S - decorrido)
        self.botao_iniciar.config(text=f"SEGURE... {restante:.1f} s".replace(".", ","))
        if restante <= 0:
            self.pressao_pronta = True
            self.agendamento_pressao = None
            self.botao_iniciar.config(text="PRONTO — SOLTE O BOTÃO", bg="#d28b16")
            self.estado_var.set("PRONTO \u2014 SOLTE para armar no neutro; sem PWM ate soltar")
            return
        token = self.geracao_largada
        self.agendamento_pressao = self.root.after(50, lambda: self._acompanhar_pressao(token))

    def _soltar_pressao(self, _evento=None):
        if self.inicio_pressao_s is None:
            return
        if time.monotonic()-self.inicio_pressao_s < TEMPO_SEGURAR_INICIO_S:
            self.parar("CANCELADO — segure por 2 segundos")
            return
        if not self.armando:
            return
        self.inicio_pressao_s = None
        self.soltou_em = time.monotonic()
        try:  # primeiro PWM do ciclo: neutro, so depois de soltar o botao
            if self.arme_info is not None:
                self.arme_info["pulsos_ate_soltar"] = self._snapshot_pulsos() - self.arme_info["p0"]
            self.neutro_enviado = True  # antes: se begin_arming falhar, parar() faz FULL OFF
            self.controller.begin_arming()
        except Exception as exc:
            self.parar(f"ERRO AO ARMAR: {exc}", erro=True)
            return
        if self.agendamento_pressao is not None:
            self.root.after_cancel(self.agendamento_pressao)
            self.agendamento_pressao = None
        self.botao_iniciar.config(state="disabled", text="AGUARDE 3 s \u2014 AFASTE-SE")
        self.estado_var.set("SOLTOU \u2014 neutro por 3 s (armando o ESC); afaste-se")
        token = self.geracao_largada
        self.agendamento_largada = self.root.after(int(TEMPO_APOS_SOLTAR_S * 1000), lambda: self._aguardar_largada(token))

    def _aguardar_largada(self, token):
        if token != self.geracao_largada or not self.armando or self.soltou_em is None or self.fechando:
            return
        restante = TEMPO_APOS_SOLTAR_S-(time.monotonic()-self.soltou_em)
        if restante > 0:
            self.agendamento_largada = self.root.after(max(1, math.ceil(restante*1000)),
                                                       lambda: self._aguardar_largada(token))
            return
        self.agendamento_largada = None
        self._iniciar_movimento(token)

    def _cancelar_pressao(self, _evento=None):
        if self.inicio_pressao_s is None:
            return
        self.parar("CANCELADO — toque saiu do botão")

    def _ler_bno(self):
        if self.bno.read_operation_mode() != 0x08:
            raise RuntimeError("BNO saiu do modo IMUPLUS; feche outros testes do sensor")
        status, error = self.bno.read_system_health()
        if status != 5 or error != 0:
            raise RuntimeError(f"BNO fusao indisponivel: SYS_STAT={status}, SYS_ERR={error}")
        orientacao = self.bno.ler_orientacao()
        calibracao = self.bno.ler_calibracao()
        if self.bno.read_operation_mode() != 0x08:
            raise RuntimeError("Modo BNO mudou durante a leitura")
        if isinstance(orientacao, dict):
            h = orientacao["heading"] if "heading" in orientacao else orientacao["yaw"]
            p = orientacao["pitch"]
            r = orientacao["roll"]
        else:
            h = orientacao.heading
            p = orientacao.pitch
            r = orientacao.roll
        if isinstance(calibracao, dict):
            sys = calibracao["system"] if "system" in calibracao else calibracao["sys"]
            gyr = calibracao["gyro"] if "gyro" in calibracao else calibracao["gyr"]
            acc = calibracao["accel"] if "accel" in calibracao else calibracao["acc"]
            mag = calibracao["mag"]
        else:
            sys = calibracao.system
            gyr = calibracao.gyro
            acc = calibracao.accel
            mag = calibracao.mag
        return float(h), float(p), float(r), sys, gyr, acc, mag

    def iniciar(self):
        if self.movendo or self.armando or not self.controller:
            return
        if self.registro_parada is not None:
            self.aviso_var.set('Aguarde terminar a medicao da inercia antes da proxima largada')
            return
        try:
            self._sincronizar_perfil(carregar_perfil(getattr(self,'perfil_dir',None)))
            self._validar_largada()
            registrar_uso('percurso_reto', self.calibracao_movimento,
                          dict(ganho=self.ganho_auto_reta, parada=self.param_parada,
                               ajuste_manual=self._ajuste_manual))
            self.finalizado = False
            self.armando = True
            self.armou_em = time.monotonic()
            self._atualizar_botoes_meta()
            self.estado_var.set("SEGURE 2 s \u2014 SEM PWM ate soltar")
            self._salvar_parametros("ao clicar INICIAR")
            try:  # diagnostico: o carro anda ao clicar? contar pulsos do clique ate a largada
                self.arme_info = dict(t_clique=time.monotonic(), p0=self._snapshot_pulsos(),
                                      pwm_antes_us=self.controller.traction_us,
                                      primeiro_pulso_s=None)
            except Exception:
                self.arme_info = None
        except Exception as exc:
            self.parar(f"ERRO AO INICIAR: {exc}", erro=True)

    def _iniciar_movimento(self, token=None):
        if (self.fechando or not self.armando or token != self.geracao_largada
                or self.inicio_pressao_s is not None or self.soltou_em is None
                or time.monotonic()-self.soltou_em < TEMPO_APOS_SOLTAR_S
                or self.armou_em is None or time.monotonic()-self.armou_em < 2.0):
            return
        try:
            values = self._validar_largada()
            self.controller.complete_arming()
            self.controller.apply_command(
                "PARADO", time.monotonic(), invert_traction=False, invert_steering=False
            )
            if getattr(self.edge_source, "error", None):
                raise RuntimeError(f"Falha na odometria: {self.edge_source.error}")
            # Não contar pulsos de manipulação durante a armação do ESC.
            self._registrar_arme()
            self.pulsos_inicio = self._snapshot_pulsos()
            agora = time.monotonic()
            if values is None:
                self.referencia_bno = None
                self.rumo = None
                self.controller._write_steering(self.controller.pulso_direcao())
            else:
                h, p, r, *_ = values
                self.referencia_bno = (h, p, r)
                if self.auto_corrigir_direcao.get():
                    self.rumo = HeadingHold(
                        h, agora, self.inverter_correcao.get(), self.ganho_auto_reta,
                        trim_us=self.perfil_movimento.valores['trim_us'])
                else:
                    self.rumo = None
                    self.controller._write_steering(self.controller.pulso_direcao())
            self.correcao_pwm_us = 1500
            self.controller.apply_command(
                "FRENTE", agora, invert_traction=False, invert_steering=False
            )
            self.armando = False
            self.movendo = True
            self.inicio_s = agora
            self.ultimo_reenvio_s = agora
            self.ultimo_pulso_s = agora
            self.pulsos_atuais = 0
            self.velocimetro.reiniciar(agora, 0)
            self.velocidade_corte_m_s = None
            self.velocidade_titulo_var.set("VELOCIDADE ATUAL")
            self._atualizar_velocidade_ui(None)
            self.estado_var.set(
                f"EM MOVIMENTO — avançando até {self.distancia_meta_m} m estimados"
            )
        except Exception as exc:
            self.parar(f"ERRO NO ESC: {exc}", erro=True)

    def _marcar_parada(self, pulsos: int):
        agora = time.monotonic()
        self.velocidade_corte_m_s = self.velocimetro.velocidade_m_s
        velocidade_media_motor = self.velocimetro.media_desde(
            pulsos, agora, self.inicio_s)
        # A velocidade instantanea deixa de existir no corte. Em vez de trocar
        # o numero principal por 0,000 m/s (o que parecia uma falha de calculo),
        # manter em destaque a media do trecho efetivamente motorizado.
        self.velocidade_titulo_var.set("MÉDIA DO PERCURSO")
        self.velocidade_var.set(Velocimetro.texto(velocidade_media_motor))
        maxima = Velocimetro.texto(self.velocimetro.velocidade_maxima_m_s)
        corte = Velocimetro.texto(self.velocidade_corte_m_s)
        self.velocidade_detalhe_var.set(f"Máx: {maxima}   |   Corte: {corte}")
        self.registro_parada = dict(
            modo=self.modo_parada, param=self.param_parada, pulsos_corte=pulsos,
            t_corte=agora, inicio_s=self.inicio_s, fim=None,
            usa_imu=not self.executar_sem_imu.get(),
            auto_correcao=(not self.executar_sem_imu.get()
                           and self.auto_corrigir_direcao.get()),
            auto_kp_us_por_grau=self.ganho_auto_reta,
            auto_limite_us=MAX_CORRECTION_US,
            auto_rampa_us_s=MAX_SLEW_US_S,
            velocidade_no_corte_m_s=self.velocimetro.velocidade_m_s,
            velocidade_maxima_m_s=self.velocimetro.velocidade_maxima_m_s,
            velocidade_media_motor_m_s=velocidade_media_motor)

    def _acompanhar_registro_parada(self, pulsos: int):
        r = self.registro_parada
        if r is None:
            return
        if self.movendo or self.armando:  # nova partida: nao misturar registros
            self.registro_parada = None
            return
        agora = time.monotonic()
        if agora - r["t_corte"] < TEMPO_OBSERVAR_PARADA_S:
            return
        excesso = pulsos - self.pulsos_meta
        duracao = agora - r["inicio_s"]
        media = self.velocimetro.media_desde(pulsos, agora, r["inicio_s"])
        registro = dict(
            timestamp=datetime.now().astimezone().isoformat(timespec="seconds"),
            modo=r["modo"], parametro=r["param"], parametro_unidade="pulsos_antes",
            usa_imu=r["usa_imu"],
            auto_correcao=r["auto_correcao"],
            auto_kp_us_por_grau=r["auto_kp_us_por_grau"],
            auto_limite_us=r["auto_limite_us"],
            auto_rampa_us_s=r["auto_rampa_us_s"],
            meta_m=self.distancia_meta_m, pulsos_meta=self.pulsos_meta,
            pulsos_corte=r["pulsos_corte"], pulsos_finais=pulsos,
            excesso_pulsos=excesso, excesso_mm_hall=round(excesso * MM_POR_PULSO, 1),
            duracao_ate_parar_s=round(duracao, 3),
            velocidade_no_corte_m_s=self._arredondar_velocidade(r["velocidade_no_corte_m_s"]),
            velocidade_maxima_m_s=self._arredondar_velocidade(r["velocidade_maxima_m_s"]),
            velocidade_media_motor_m_s=self._arredondar_velocidade(r["velocidade_media_motor_m_s"]),
            velocidade_media_m_s=self._arredondar_velocidade(media),
            nota=("Hall estima distancia e velocidade escalar (calibracao de bancada); "
                  "sem medida em fita e sem sentido de marcha"))
        try:
            with LOG_PARADAS.open("a", encoding="utf-8") as arquivo:
                arquivo.write(json.dumps(registro, ensure_ascii=False) + "\n")
                arquivo.flush()
                os.fsync(arquivo.fileno())
            salvo = "registrado"
        except Exception as exc:
            salvo = f"NAO registrado ({exc})"
        self.aviso_var.set(
            f"Corte em {r['pulsos_corte']} p; parou em {pulsos} p "
            f"= {pulsos * MM_POR_PULSO / 1000:.3f} m Hall ({excesso:+d} p vs meta); "
            f"media {Velocimetro.texto(media)}. {salvo}.")
        self.registro_parada = None

    @staticmethod
    def _arredondar_velocidade(valor: float | None) -> float | None:
        return None if valor is None else round(float(valor), 4)

    def _registrar_arme(self):
        """Registra quantos pulsos Hall ocorreram entre o clique e a largada."""
        info, self.arme_info = self.arme_info, None
        if info is None:
            return
        try:
            andou = self._snapshot_pulsos() - info["p0"]
            ate_soltar = info.get("pulsos_ate_soltar")
            linha = dict(
                timestamp=datetime.now().astimezone().isoformat(timespec="milliseconds"),
                evento="ARME", pulsos_durante_arme=andou, pulsos_ate_soltar=ate_soltar,
                pulsos_apos_soltar=None if ate_soltar is None else andou - ate_soltar,
                primeiro_pulso_apos_clique_s=info["primeiro_pulso_s"],
                pwm_antes_do_clique_us=info["pwm_antes_us"],
                clique_ate_largada_s=round(time.monotonic() - info["t_clique"], 2),
                nota="Hall sem sentido; manuseio manual do carro tambem conta")
            with LOG_EVENTOS.open("a", encoding="utf-8") as arquivo:
                arquivo.write(json.dumps(linha, ensure_ascii=False) + "\n")
            if andou > 0:
                self.aviso_var.set(f"ATENCAO: {andou} pulso(s) Hall durante a armacao, antes da largada.")
        except Exception:
            pass

    def _registrar_evento(self, motivo, erro):
        """Diagnostico: por que o programa parou (so quando havia movimento/arme)."""
        try:
            agora = time.monotonic()
            movendo = self.movendo
            media = (self.velocimetro.media_desde(self.pulsos_atuais, agora, self.inicio_s)
                     if movendo else None)
            linha = dict(
                timestamp=datetime.now().astimezone().isoformat(timespec="milliseconds"),
                motivo=motivo, erro=erro, movendo=self.movendo, armando=self.armando,
                pulsos=self.pulsos_atuais, pulsos_inicio=self.pulsos_inicio,
                meta_pulsos=self.pulsos_meta, modo=self.modo_parada,
                usa_imu=not self.executar_sem_imu.get(),
                auto_correcao=(not self.executar_sem_imu.get()
                               and self.auto_corrigir_direcao.get()),
                auto_kp_us_por_grau=self.ganho_auto_reta,
                auto_limite_us=MAX_CORRECTION_US,
                auto_rampa_us_s=MAX_SLEW_US_S,
                erro_rumo_graus=getattr(self, "ultimo_erro_rumo", None),
                velocidade_m_s=(self._arredondar_velocidade(self.velocimetro.velocidade_m_s)
                                if movendo else None),
                velocidade_maxima_m_s=(self._arredondar_velocidade(
                    self.velocimetro.velocidade_maxima_m_s) if movendo else None),
                velocidade_media_m_s=self._arredondar_velocidade(media),
                decorrido_s=round(agora - self.inicio_s, 2) if movendo else None)
            info = self.arme_info
            if info is not None:  # armacao cancelada: quanto o carro girou desde o clique
                linha["pulsos_desde_clique"] = self._snapshot_pulsos() - info["p0"]
                linha["primeiro_pulso_apos_clique_s"] = info["primeiro_pulso_s"]
                linha["pwm_antes_do_clique_us"] = info["pwm_antes_us"]
                linha["clique_ate_agora_s"] = round(time.monotonic() - info["t_clique"], 2)
            with LOG_EVENTOS.open("a", encoding="utf-8") as arquivo:
                arquivo.write(json.dumps(linha, ensure_ascii=False) + "\n")
        except Exception:
            pass  # diagnostico nunca pode atrapalhar a parada

    def parar(self, motivo="PARADO", erro=False, manter_neutro=False):
        """manter_neutro: ao concluir a meta, deixa o neutro (PWM ligado) em CH4, sem FULL OFF,
        para o ESC nao rearmar (e dar tranco) na proxima largada. Emergencia/erros: FULL OFF."""
        if self.movendo or self.armando:
            self._registrar_evento(motivo, erro)
        sem_pwm = self.armando and not self.neutro_enviado and not self.movendo
        self.geracao_largada += 1
        for atributo in ("agendamento_pressao", "agendamento_largada"):
            job = getattr(self, atributo)
            if job is not None:
                self.root.after_cancel(job)
                setattr(self, atributo, None)
        self.inicio_pressao_s = self.soltou_em = self.armou_em = None
        self.pressao_pronta = False
        self.rumo = None
        self.arme_info = None
        self.neutro_enviado = False
        self.ultimo_bno = None
        self.imu_ready.reset()
        self.bno_pronto = False
        self.correcao_pwm_us = 1500
        self.movendo = False
        self.armando = False
        falha_parada = None
        if self.controller and not sem_pwm:  # cancelado durante o toque: nenhum PWM foi emitido
            try:
                if manter_neutro:
                    self.controller.set_neutral(disarm=True)
                else:
                    self.controller.stop_traction_pwm()
            except Exception as exc:
                falha_parada = exc
                self.finalizado = False
                if manter_neutro:  # neutro falhou: garantir FULL OFF
                    try:
                        self.controller.stop_traction_pwm()
                    except Exception:
                        pass
        self.estado_var.set("FALHA NA PARADA — verifique o hardware" if falha_parada else motivo)
        self.botao_iniciar.config(
            state="disabled",  # Nova partida so apos nova janela estavel3s.
            text="SEGURE 2 s PARA INICIAR", bg="#159447"
        )
        self._atualizar_botoes_meta()
        if falha_parada and not self.fechando:
            self.aviso_var.set(f"Parada não confirmada: {falha_parada}")
        elif erro and not self.fechando:
            self.aviso_var.set("Teste interrompido por segurança. Verifique a mensagem e o hardware.")
        return falha_parada is None

    def _atualizar(self):
        if self.fechando:
            return
        try:
            pulsos_total = self._snapshot_pulsos()
            info = self.arme_info
            if (self.armando and info is not None and info["primeiro_pulso_s"] is None
                    and pulsos_total > info["p0"]):
                info["primeiro_pulso_s"] = round(time.monotonic() - info["t_clique"], 2)
            pulsos = max(0, pulsos_total - self.pulsos_inicio)
            if pulsos != self.pulsos_atuais:
                self.ultimo_pulso_s = time.monotonic()
                self.pulsos_atuais = pulsos
            distancia_mm = pulsos * MM_POR_PULSO
            # Velocidade so e atualizada durante o movimento: os pulsos sao
            # relativos a largada e o historico nao pode regredir na nova partida.
            velocidade = None
            if self.movendo:
                self.velocimetro.atualizar(pulsos, time.monotonic())
                velocidade = self.velocimetro.velocidade_m_s
                self._atualizar_velocidade_ui(velocidade)
            # A saída de tração tem prioridade sobre telemetria BNO e reenvios.
            erro_gpio = getattr(self.edge_source, "error", None)
            if self.movendo and erro_gpio:
                self.parar(f"ERRO NA ODOMETRIA: {erro_gpio}", erro=True)
                return
            gatilho = gatilho_pulsos("ANTES", self.pulsos_meta, self.param_parada)
            if self.movendo and pulsos >= gatilho:
                self._marcar_parada(pulsos)
                self.finalizado = self.parar(
                    f"CONCLU\u00cdDO \u2014 {self.distancia_meta_m} m; neutro mantido (sem FULL OFF)",
                    manter_neutro=True,
                )
                if self.finalizado:
                    self.aviso_var.set(
                        f"{pulsos} pulsos = {distancia_mm/1000:.3f} m estimados. "
                        "Neutro mantido em CH4 (PWM ligado, sem FULL OFF)."
                    )
            self._acompanhar_registro_parada(pulsos)
            percentual = min(100.0, 100.0 * pulsos / self.pulsos_meta)
            self.distancia_var.set(f"{distancia_mm / 1000.0:.3f} m".replace(".", ","))
            self.progresso_var.set(self._texto_progresso(pulsos, percentual, velocidade))
            self.barra["value"] = min(pulsos, self.pulsos_meta)

            if self.executar_sem_imu.get():
                self.bno_pronto = False
                self.bno_abs_var.set("IMU ignorada — telemetria suspensa")
                self.bno_rel_var.set("Direção CH0 centralizada; sem correção de rumo")
                self.cal_var.set("MODO SEM IMU")
                agora = time.monotonic()
                if self.movendo:
                    if agora - self.inicio_s >= TEMPO_MAXIMO_IMU_S:
                        self.parar("SEGURANÇA: tempo máximo excedido", erro=True)
                    elif pulsos == 0 and agora - self.inicio_s >= TEMPO_SEM_PULSO_S:
                        self.parar("SEGURANÇA: nenhum pulso de odometria", erro=True)
                    elif pulsos > 0 and agora - self.ultimo_pulso_s >= TEMPO_SEM_PULSO_S:
                        self.parar("SEGURANÇA: odometria parou de atualizar", erro=True)
                    elif agora - self.ultimo_reenvio_s >= PERIODO_REENVIO_ESC_S:
                        self.controller.apply_command(
                            "FRENTE", agora, invert_traction=False, invert_steering=False
                        )
                        self.ultimo_reenvio_s = agora
                if not self.movendo and not self.armando:
                    liberado = (self.controller is not None
                                and not getattr(self.controller, "fault", None))
                    self.botao_iniciar.config(state="normal" if liberado else "disabled")
                return

            try:
                values = self._amostra_bno()
            except Exception as exc:
                self.bno_pronto = False
                self.imu_ready.reset()
                self.cal_var.set(str(exc))
                if self.movendo or self.armando:
                    self.parar(f"SEGURANÇA BNO: {exc}", erro=True)
                else:
                    self.botao_iniciar.config(state="disabled")
                return
            h, p, r, sys, gyr, acc, mag = values
            self.ultimo_bno = (h, p, r)
            try:
                validate_bno(values, mode="imuplus")
                if not self.movendo:
                    stamp = self.bno_sample_time if self.bno_sample_time is not None else time.monotonic()
                    self.imu_ready.observe(values, stamp)
                self.bno_pronto = self.movendo or self.imu_ready.ready
            except ValueError as exc:
                self.bno_pronto = False
                self.imu_ready.reset()
                if self.movendo or self.armando:
                    self.cal_var.set(f"IMU BLOQUEADO: GYR {gyr} ACC {acc}")
                    raise RuntimeError(str(exc)) from exc
            if self.referencia_bno:  # apos ZERAR BNO/largada, mostrar Heading/Pitch/Roll zerados
                hd, pd, rd = (calcular_giro_relativo(a, b) for a, b in zip(self.referencia_bno, (h, p, r)))
            else:
                hd, pd, rd = h, p, r
            self.bno_abs_var.set(f"Heading {hd:6.1f}°   Pitch {pd:6.1f}°   Roll {rd:6.1f}°")
            if self.referencia_bno:
                rh = calcular_giro_relativo(self.referencia_bno[0], h)
                rp = calcular_giro_relativo(self.referencia_bno[1], p)
                rr = calcular_giro_relativo(self.referencia_bno[2], r)
                self.bno_rel_var.set(f"Relativo H {rh:+6.1f}°   P {rp:+6.1f}°   R {rr:+6.1f}°")
            pronto = "PRONTO" if self.bno_pronto else f"AGUARDE PARADO {self.imu_ready.elapsed:.1f}/3s"
            self.cal_var.set(f"IMU {pronto} | GYR {gyr} ACC {acc}")

            agora = time.monotonic()
            if self.movendo:
                if agora - self.inicio_s >= TEMPO_MAXIMO_IMU_S:
                    self.parar("SEGURANÇA: tempo máximo excedido", erro=True)
                elif pulsos == 0 and agora - self.inicio_s >= TEMPO_SEM_PULSO_S:
                    self.parar("SEGURANÇA: nenhum pulso de odometria", erro=True)
                elif pulsos > 0 and agora - self.ultimo_pulso_s >= TEMPO_SEM_PULSO_S:
                    self.parar("SEGURANÇA: odometria parou de atualizar", erro=True)
                elif self.auto_corrigir_direcao.get():
                    if self.rumo is None:
                        raise RuntimeError("Controle de rumo não inicializado")
                    error, pulse = self.rumo.update(h, agora)
                    self.ultimo_erro_rumo = round(error, 2)
                    if pulse != self.correcao_pwm_us:
                        self.controller._write_steering(pulse)
                        self.correcao_pwm_us = pulse
                    self.bno_rel_var.set(
                        f"Erro rumo {error:+5.1f}° | CH0 {pulse} µs "
                        f"(P {self.ganho_auto_reta:.0f}; ±{MAX_CORRECTION_US:.0f} máx.)")
                else:
                    if self.correcao_pwm_us != 1500:
                        self.controller._write_steering(1500)
                        self.correcao_pwm_us = 1500
                    self.ultimo_erro_rumo = None
                    self.bno_rel_var.set("AUTO RETA DESLIGADO | CH0 1500 µs centralizado")
                if self.movendo and agora - self.ultimo_reenvio_s >= PERIODO_REENVIO_ESC_S:
                    self.controller.apply_command(
                        "FRENTE", agora, invert_traction=False, invert_steering=False
                    )
                    self.ultimo_reenvio_s = agora

            erro_gpio = getattr(self.edge_source, "error", None)
            if erro_gpio:
                self.parar(f"ERRO NA ODOMETRIA: {erro_gpio}", erro=True)
            if not self.movendo and not self.armando:
                sentido_ok = (not self.auto_corrigir_direcao.get()
                              or self.confirmou_sentido.get())
                liberado = (self.bno_pronto and sentido_ok
                            and self.controller is not None
                            and not getattr(self.controller, "fault", None))
                self.botao_iniciar.config(state="normal" if liberado else "disabled")
        except Exception as exc:
            self.parar(f"ERRO DURANTE O TESTE: {exc}", erro=True)
        finally:
            if not self.fechando:
                self.root.after(PERIODO_ATUALIZACAO_MS, self._atualizar)

    def fechar(self):
        if self.fechando:
            return
        self.fechando = True
        self.parar("ENCERRANDO")
        if self.bno_sampler is not None:
            self.bno_sampler.close()
        for objeto in (self.edge_source, self.bno, self.pca, self.i2c):
            if objeto is None:
                continue
            if objeto is self.bno and self.bno_sampler is not None and self.bno_sampler.thread.is_alive():
                # Nao fechar FD em uso por leitura bloqueada; processo encerrara.
                continue
            for metodo in ("close", "deinit", "release"):
                funcao = getattr(objeto, metodo, None)
                if callable(funcao):
                    try:
                        funcao()
                    except Exception:
                        pass
                    break
        if self.lock is not None:
            try:
                os.close(self.lock)
            except OSError:
                pass
            self.lock = None
        self.root.destroy()


def self_test():
    from odometria_teste import DEFAULT_EVENT_BUFFER_SIZE
    args = argumentos_odometria()
    assert args.debounce_ms == 0.0
    assert args.buffer_eventos == DEFAULT_EVENT_BUFFER_SIZE == 256
    assert pulsos_para_distancia(5) == 282
    for metros in (1, 5, 12, 50):
        pulsos = pulsos_para_distancia(metros)
        estimado = pulsos * MM_POR_PULSO
        assert estimado >= metros * 1000
        assert estimado - metros * 1000 < MM_POR_PULSO
    assert calcular_giro_relativo(358.0, 2.0) == 4.0
    assert calcular_giro_relativo(2.0, 358.0) == -4.0
    import tempfile
    with tempfile.TemporaryDirectory() as pasta:
        caminho = Path(pasta) / "PERCURSO_RETO_CONFIG.json"
        salvar_parametros_config(caminho, parada_antes=45, ganho_auto=12)
        assert carregar_parametros_config(caminho)[:2] == (45, 12.0)
        assert not Path(str(caminho) + ".tmp").exists()
        salvar_parametros_config(caminho, parada_antes=0, ganho_auto=99)
        assert carregar_parametros_config(caminho)[:2] == (ANTES_MIN, KP_MAX_US_PER_DEG)
        caminho.write_text("{corrompido", encoding="utf-8")
        parada, ganho, aviso = carregar_parametros_config(caminho)
        assert (parada, ganho) == (ANTES_PADRAO, KP_US_PER_DEG) and aviso
        ausente = carregar_parametros_config(Path(pasta) / "ausente.json")
        assert ausente[:2] == (ANTES_PADRAO, KP_US_PER_DEG) and ausente[2] is None
    print("SELF-TEST OK: metas inteiras de 1 a 50 m e persistencia PARADA/AUTO RETA "
          "validadas sem hardware")


def mostrar_instrucoes() -> bool:
    janela = tk.Tk()
    configurar_janela_touch(janela)
    janela.title("Percurso reto — instruções")
    resposta = {"continuar": False}
    texto = (
        "TESTE DE PERCURSO RETO CONFIGURÁVEL\n\n"
        "1. Posicione o carrinho em uma área livre e reta.\n"
        "2. Use − e + para selecionar a distância em passos de 1 metro.\n"
        "3. AUTO RETA (BNO) marcado: captura o rumo na largada e corrige CH0; desmarcado: CH0 central.\n"
        "4. Segure INICIAR por 2 s (SEM PWM enquanto segura), SOLTE e afaste-se: neutro por 3 s e so entao o movimento.\n"
        "5. Use PARADA DE EMERGÊNCIA a qualquer momento.\n\n"
        "PARADA ANTES DA META: o motor e desligado (neutro + FULL OFF) N pulsos Hall antes da meta\n"
        "(17,8 mm cada; ajuste com - e +; padrao 22), porque o carro continua rolando por inercia.\n"
        "N foi calibrado so para 1 m, tracao minima, esta bateria/superficie: recalibre para outras\n"
        "metas. Cada parada e registrada em PERCURSO_PARADAS.txt (pulsos Hall, sem sentido).\n"
        "A velocidade escalar (m/s) e estimada pelos mesmos pulsos Hall, em janela de ~1 s,\n"
        "e registrada na tela e nos arquivos de parada/eventos. E >= 0: nao indica frente ou re.\n\n"
        "Ao atingir a meta, o programa solicita neutro e desabilita o PWM da tração (CH4).\n\n"
        "Faixa selecionável: 1 a 50 m; valor inicial: 5 m.\n\n"
        "Hall: borda de descida pelo kernel, sem debounce; fila de 256 eventos.\n\n"
        "BNO em IMUPLUS: ACC+GYR, sem magnetometro. GYR/ACC=3 e 3s estaveis antes da largada.\n"
        "Falha de fusao/modo/leitura ainda PARA o teste.\n"
        "Feche outros programasBNO. Referencia capturada na largada; limite60s por trecho.\n"
        "Rodas suspensas: antes de usar AUTO RETA, confira BNO e servo. Heading crescente horário deve pedir\n"
        "correção à esquerda (pulso maior); se montagem inverte isso, marque Inverter correção.\n"
        "Só marque Conferi o sentido após verificar; não há atuação automática neste aviso.\n"
        f"AUTO RETA: ajuste selecionável de {KP_MIN_US_PER_DEG:.0f} a "
        f"{KP_MAX_US_PER_DEG:.0f} µs/° (padrão {KP_US_PER_DEG:.0f}); "
        f"limite ±{MAX_CORRECTION_US:.0f} µs; "
        f"rampa {MAX_SLEW_US_S:.0f} µs/s. Rumo >20° ou salto >10°: solicita parada.\n"
        "PARADA ANTES e AJUSTE AUTO RETA sao gravados em PERCURSO_RETO_CONFIG.json ao\n"
        "clicar INICIAR ou pelo botao SALVAR, e restaurados na proxima abertura. Falha de\n"
        "gravacao e avisada na tela; salvar nunca escreve no hardware.\n"
        "Heading relativo pode derivar; valide rumo/giros curtos. Nao mede posicao lateral.\n"
        "Software não protege contra travamento do Pi/PCA/I²C: mantenha corte de potência acessível.\n\n"
        "ATENÇÃO: a distância é uma estimativa baseada na calibração de bancada. "
        "O teste físico sob carga é que permitirá validar ou corrigir essa calibração."
    )
    janela.grid_columnconfigure(0, weight=1)
    janela.grid_rowconfigure(0, weight=1)
    janela.grid_rowconfigure(1, minsize=64)
    corpo = tk.Frame(janela)
    corpo.grid(row=0, column=0, sticky="nsew")
    area = criar_area_rolavel(corpo)
    mensagem = tk.Label(area, text=texto, justify="left", anchor="nw",
                        wraplength=760, padx=18, pady=18, font=("Sans", 14))
    mensagem.pack(fill="both", expand=True)
    rodape = tk.Frame(janela)
    rodape.grid(row=1, column=0, sticky="ew", padx=18, pady=(4, 8))

    def continuar():
        resposta["continuar"] = True
        janela.destroy()

    tk.Button(rodape, text="CANCELAR", font=("Sans", -18), height=2,
              command=janela.destroy).pack(side="right", padx=6)
    tk.Button(rodape, text="ENTENDI — CONTINUAR", font=("Sans", -18, "bold"),
              height=2, command=continuar).pack(side="right", padx=6)
    janela.protocol("WM_DELETE_WINDOW", janela.destroy)
    janela.mainloop()
    return resposta["continuar"]


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--self-test", action="store_true")
    args = parser.parse_args()
    if args.self_test:
        self_test()
        return 0
    if not mostrar_instrucoes():
        return 0
    root = tk.Tk()
    app = Aplicacao(root)
    signal.signal(signal.SIGTERM, lambda *_: root.after(0, app.fechar))
    root.mainloop()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
