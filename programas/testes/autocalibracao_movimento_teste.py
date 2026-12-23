#!/usr/bin/env python3
"""Calibracao completa automatica supervisionada de movimento.

Um unico START encadeia os ensaios. BNO+Hall ajustam os candidatos; LiDAR e
o intertravamento de proximidade; D435i mede profundidade como telemetria. O programa gera recomendacoes, mas nao
altera Percurso Reto ou Percurso Programado automaticamente.
"""
from __future__ import annotations

if __name__ == "__main__":
    import sys as _sys_sim
    if any(a in ("-simulacao", "--simulacao", "--simular") for a in _sys_sim.argv[1:]):
        from _simulacao_local import preparar_execucao
        preparar_execucao(__file__)


import argparse
from collections import deque
from dataclasses import asdict
from datetime import datetime
import json
import math
import os
from pathlib import Path
import signal
import sys
import tempfile
import time
import tkinter as tk
from tkinter import messagebox
from _autocalibracao_diagnostico import explicar_start, nome_etapa, desenhar_lidar
from _perfil_movimento import carregar_perfil, publicar_parametros, observar_perfil, aplicar_controller, chave_curva, pasta as pasta_perfil
from _curva_comum import inercia_estavel, ESTAVEL_S, OBSERVACAO_MINIMA_S, OBSERVACAO_MAXIMA_S
from types import SimpleNamespace

from _autocalibracao_movimento import (
    CadernoCalibracao, MODOS, REPETICOES_MINIMAS, MAX_ENSAIOS_ADAPTATIVOS,
    TOLERANCIA_CURVA_GRAUS, TOLERANCIA_PARADA_PULSOS, convergiu,
    lado_curva_compacta, proximo_corte_curva, proximo_corte_reta,
    salvar_versionado,
    carregar_ajustes_experimentais, salvar_ajustes_experimentais,
    salvar_atomico,
)
from _autocalibracao_seguranca import (
    LIMITE_OBSTACULO_M, RAIO_AREA_M, SETORES_AREA, SupervisorProximidade,
)
from _autocalibracao_eventos import RegistroEventos
from _autocalibracao_espaco import (
    carregar_geometria,
    MARGEM_FRENTE_M, MARGEM_LATERAL_M,
    RAIO_VERIFICACAO_CURVA_M, LIMITE_ESPACO_RETA_M,
)
from _display_ui import (
    configurar_janela_touch, criar_area_operacional, criar_area_rolavel,
    excluir_widget_do_gesto_saida, marcar_pressao_excluida_saida,
)
from _percurso_programado import RastreadorGiro
from _percurso_rumo import BnoSampler, HeadingHold, ImuReadiness, validate_bno
from _percurso_velocidade import Velocimetro


MM_POR_PULSO = 17.756828042029266
CORTE_RETA_INICIAL_PULSOS = 22
CORTE_CURVA_INICIAL_GRAUS = 8
PERIODO_MS = 50
REENVIO_S = .25
HOLD_S = 2.0
FATOR_TOLERANCIA_VIBRACAO_BNO = 2.0
TEMPO_ESTABILIDADE_BNO_S = 1.0
TOLERANCIA_ESTABILIDADE_BNO_GRAUS = round(2.0 * FATOR_TOLERANCIA_VIBRACAO_BNO, 6)
MAX_DESVIO_HOLD_GRAUS = round(3.0 * FATOR_TOLERANCIA_VIBRACAO_BNO, 6)
MAX_DESVIO_ESPACO_GRAUS = round(1.0 * FATOR_TOLERANCIA_VIBRACAO_BNO, 6)
APOS_SOLTAR_S = 3.0
EVACUACAO_INICIAL_S = 5.0
INTERVALO_ETAPAS_S = 3.0
LARGADA_ESTABILIDADE_EXTRA_S = 2.0
SEM_PULSO_S = 5.0
TEMPO_RETA_MAX_S = 20.0
TEMPO_CURVA_MAX_S = 12.0
CONFIG = Path(__file__).resolve().with_name("CALIBRACAO_MOVIMENTO.json")
LOG = Path(__file__).resolve().with_name("AUTOCALIBRACAO_MOVIMENTO.txt")
EVENTOS_LOG = Path(__file__).resolve().with_name("AUTOCALIBRACAO_EVENTOS.jsonl")
RAIO_AREA_TEXTO = f"{RAIO_AREA_M:.2f}".replace(".", ",")

ROTULOS = {
    "RETA_AUTO": "AUTO RETA",
    "PARADA": "PARADA",
    "CURVA_ESQ": "CURVA ESQ.",
    "CURVA_DIR": "CURVA DIR.",
}


def pendencias_calibracao_imu(valores) -> list[str]:
    """Retorna somente os blocos exigidos pelo modo IMUPLUS."""
    if valores is None or len(valores) != 7:
        return ["LEITURA"]
    gyr, acc = valores[4], valores[5]
    pendentes = []
    if gyr != 3:
        pendentes.append("GYR")
    if acc != 3:
        pendentes.append("ACC")
    return pendentes


def desvio_pose_graus(inicial, atual) -> float:
    """Maior mudanca Euler entre duas amostras, tratando a passagem 0/360."""
    if inicial is None or atual is None or len(inicial) < 3 or len(atual) < 3:
        raise ValueError("amostras BNO insuficientes para confirmar o hold")
    desvios = []
    for antes, depois in zip(inicial[:3], atual[:3]):
        if not (math.isfinite(antes) and math.isfinite(depois)):
            raise ValueError("amostra BNO nao finita durante o hold")
        desvios.append(abs((depois-antes+180) % 360-180))
    return max(desvios)


def argumentos_odometria():
    from odometria_teste import DEFAULT_EVENT_BUFFER_SIZE, DEFAULT_GPIO
    return SimpleNamespace(gpio=DEFAULT_GPIO, chip=None, offset=None,
                           debounce_ms=0.0, buffer_eventos=DEFAULT_EVENT_BUFFER_SIZE)


class Aplicacao:
    def __init__(self, root: tk.Tk, *, inicializar_hardware: bool = True,
                 config_path: Path = CONFIG, log_path: Path = LOG,
                 eventos_path: Path = EVENTOS_LOG, ajustes_path: Path | None = None):
        self.root = root
        self.registro = RegistroEventos(eventos_path)
        root.report_callback_exception = self._callback_nao_tratado
        configurar_janela_touch(root)
        root.title("Autocalibração de movimento")
        root.configure(bg="#101820")
        self.conteudo = criar_area_operacional(root)
        self.conteudo.configure(bg="#101820")

        self.config_path, self.log_path = Path(config_path), Path(log_path)
        self.geometria_path = self.config_path.with_name("AUTOCALIBRACAO_GEOMETRIA.json")
        self.geometria_espaco = None
        self.verificacao_movimento_iniciada = False
        self.pose_verificacao = None
        self._ultimo_espaco_log = None
        self.ajustes_path = (Path(ajustes_path) if ajustes_path is not None else
                            self.config_path.with_name("AUTOCALIBRACAO_AJUSTES_EXPERIMENTAIS.json"))
        self.ajustes_status = "iniciais"
        self.parametros_aprendidos = set()
        self.caderno = CadernoCalibracao()
        self.controller = self.pca = self.i2c = self.lock = None
        self.bno = self.bno_sampler = self.counter = self.edge_source = None
        self.supervisor = None
        self.ultima_calibracao = self.ultima_orientacao = None
        self.guia_calibracao = self.som_calibracao = None
        self.fechando = self.armando = self.executando = False
        self.neutro_enviado = False
        self.modo = "RETA_AUTO"
        self.distancia_m = 1
        self.angulo_graus = 90
        self.geracao = 0
        self.job_pressao = self.job_largada = self.job_transicao = None
        self.retomada_pendente = None
        self.inicio_pressao = self.soltou_em = None
        self.espera_largada_s = APOS_SOLTAR_S
        self.preflight_area_pendente = self.preflight_area_iniciado = False
        self._ultimo_estado_area_log = None
        self._ultimo_erro_tick = None
        self._ultimo_gate_log = None
        self.pulsos_confirmacao = None
        self.valores_confirmacao = None
        self.pose_hold_excedida = False
        self.imu_ready = ImuReadiness(tolerance_deg=TOLERANCIA_ESTABILIDADE_BNO_GRAUS,
                                      stable_s=TEMPO_ESTABILIDADE_BNO_S)
        self.bno_sample_time = None
        self.automatico = tk.BooleanVar(value=True)
        # Opcao deliberadamente nao persistida: cada nova abertura volta ao
        # comportamento seguro, com a verificacao 360 graus obrigatoria.
        self.ignorar_preflight = tk.BooleanVar(value=False)
        self.sem_lidar = tk.BooleanVar(value=False)
        self.sessao_sem_lidar = False
        self.diagnostico_start = tk.BooleanVar(value=False)
        self.sessao_automatica = False
        self.sessao_ignora_preflight = False
        self.sessao_diagnostico_start = False
        self.sessao_concluida = False
        self.corte_reta_pulsos = CORTE_RETA_INICIAL_PULSOS
        self.corte_curva = {"ESQUERDA": float(CORTE_CURVA_INICIAL_GRAUS),
                            "DIREITA": float(CORTE_CURVA_INICIAL_GRAUS)}

        self.fase = "PRONTO"
        self.inicio_ensaio = self.ultimo_reenvio = self.ultimo_pulso = None
        self.inicio_corte = None
        self.pulsos_base = self.pulsos_atuais = self.pulsos_corte = 0
        self.perdidos_base = 0
        self.heading_base = self.ultimo_heading = self.angulo_corte = 0.0
        self.giro_atual = 0.0
        self.ganho_atual = None
        self.rumo = self.rastreador = None
        self.erros_rumo: list[float] = []
        self.velocimetro = Velocimetro(MM_POR_PULSO)
        self.velocidade_corte = None
        self.janela_inercia = deque(maxlen=80)

        self.estado_var = tk.StringVar(value="INICIALIZANDO — nenhum movimento")
        self.alvo_var = tk.StringVar()
        self.ensaio_var = tk.StringVar(value="Circuito: reta -> curva; espaco verificado por etapa")
        self.telemetria_var = tk.StringVar(value="BNO --- | Hall ---")
        self.resultado_var = tk.StringVar(value="Nenhuma recomendação pronta")

        self._carregar_ajustes_experimentais()

        self._montar_interface()
        self._atualizar_alvo()
        self._atualizar_resultados()
        root.protocol("WM_DELETE_WINDOW", self.fechar)
        self._sincronizar_perfil(carregar_perfil(self.config_path.parent))
        observar_perfil(root,self._perfil_ocupado,self._sincronizar_perfil,self.config_path.parent)
        self._evento("aplicacao_iniciada", inicializar_hardware=inicializar_hardware,
                     bno_estabilidade_s=TEMPO_ESTABILIDADE_BNO_S,
                     bno_tolerancias_graus={"estabilidade": TOLERANCIA_ESTABILIDADE_BNO_GRAUS,
                                           "hold": MAX_DESVIO_HOLD_GRAUS,
                                           "pose_espaco": MAX_DESVIO_ESPACO_GRAUS},
                     config_path=self.config_path, ensaios_log=self.log_path,
                     eventos_log=Path(eventos_path))
        if inicializar_hardware:
            root.after(80, self._inicializar_hardware)

    def _evento(self, evento: str, *, nivel: str = "INFO", **dados) -> None:
        registro = getattr(self, "registro", None)
        if registro is not None:
            registro.registrar(evento, nivel=nivel, **dados)

    def _perfil_ocupado(self):
        return bool(self.fechando or self.executando or self.armando or self.retomada_pendente
                    or self.caderno.retas or self.caderno.paradas or self.caderno.curvas)

    def _sincronizar_perfil(self,perfil):
        global MM_POR_PULSO
        self.perfil_movimento=perfil
        MM_POR_PULSO=perfil.valores['mm_por_pulso']
        self.corte_reta_pulsos=perfil.valores['parada_pulsos']
        self.corte_curva={lado:perfil.curva(lado,self.angulo_graus,0.) for lado in ('ESQUERDA','DIREITA')}
        aplicar_controller(self.controller,perfil)
        if self.counter:self.counter.set_mm_per_pulse(MM_POR_PULSO)
        self.velocimetro=Velocimetro(MM_POR_PULSO)
        self.ajustes_status='perfil compartilhado'
        self._atualizar_resultados()

    def _carregar_ajustes_experimentais(self):
        self.parametros_aprendidos = set()
        self.corte_reta_pulsos = CORTE_RETA_INICIAL_PULSOS
        self.corte_curva = {"ESQUERDA": float(CORTE_CURVA_INICIAL_GRAUS),
                            "DIREITA": float(CORTE_CURVA_INICIAL_GRAUS)}
        self.ajustes_status = "iniciais"
        try:
            ajuste = carregar_ajustes_experimentais(
                self.ajustes_path, self.distancia_m, self.angulo_graus, MM_POR_PULSO)
            if ajuste is not None:
                self.corte_reta_pulsos = ajuste["corte_reta_pulsos"]
                self.corte_curva = dict(ajuste["corte_curva"])
                self.parametros_aprendidos = set(ajuste.get('parametros_aprendidos',
                    ('parada', 'curva_ESQUERDA', 'curva_DIREITA')))
                self.ajustes_status = "recuperados"
                self._evento("ajustes_experimentais_carregados", arquivo=self.ajustes_path,
                             ajuste=ajuste, aprovado=False)
        except (OSError, ValueError, TypeError) as exc:
            self.ajustes_status = "iniciais; arquivo invalido"
            self._excecao("ajustes_experimentais_leitura_falhou", exc)
        if hasattr(self,'perfil_movimento'):self._sincronizar_perfil(self.perfil_movimento)

    def _salvar_ajustes_experimentais(self) -> bool:
        try:
            ajuste = salvar_ajustes_experimentais(
                self.ajustes_path, self.distancia_m, self.angulo_graus, MM_POR_PULSO,
                self.corte_reta_pulsos, self.corte_curva, self.registro.sessao_id,
                parametros_aprendidos=getattr(self, 'parametros_aprendidos', set()))
            resultados = self.caderno.payload(aprovado=False)
            resultados.update(sessao_origem=self.registro.sessao_id,
                              condicoes=dict(distancia_m=self.distancia_m,
                                             angulo_graus=self.angulo_graus,
                                             mm_por_pulso=MM_POR_PULSO))
            salvar_atomico(self.ajustes_path.with_name('AUTOCALIBRACAO_RESULTADOS.json'), resultados)
            delta={}
            if hasattr(self,'perfil_movimento'):
                base=self.perfil_movimento
                if self.corte_reta_pulsos!=base.valores['parada_pulsos']:
                    delta['parada_pulsos']=self.corte_reta_pulsos
                for lado in ('ESQUERDA','DIREITA'):
                    if self.corte_curva[lado]!=base.curva(lado,self.angulo_graus,0.):
                        delta[chave_curva(lado,self.angulo_graus)]=self.corte_curva[lado]
            if self.modo=='PARADA':delta['parada_pulsos']=self.corte_reta_pulsos
            elif self.modo in ('CURVA_ESQ','CURVA_DIR'):
                lado='ESQUERDA' if self.modo=='CURVA_ESQ' else 'DIREITA'
                delta[chave_curva(lado,self.angulo_graus)]=self.corte_curva[lado]
            ganho=resultados.get('recomendacoes',{}).get('ganho_auto_reta',{})
            if self.modo=='RETA_AUTO' and ganho.get('status')=='PROPOSTO':delta['ganho_reta']=ganho['ganho_us_grau']
            self.perfil_movimento=publicar_parametros(delta,'Auto calibracao',self.config_path.parent,
                base_fisica=self.perfil_movimento.valores if hasattr(self,'perfil_movimento') else None,
                revisao_base=(self.perfil_movimento.revisao if hasattr(self,'perfil_movimento')
                    and (pasta_perfil(self.config_path.parent)/'PERFIL_MOVIMENTO.json').exists() else None),
                condicoes=dict(angulo=self.angulo_graus,mm_por_pulso=MM_POR_PULSO,
                               base=dict(getattr(self,'perfil_movimento',carregar_perfil(self.config_path.parent)).valores)))
            self.ajustes_status = "salvos"
            self._evento("ajustes_experimentais_salvos", arquivo=self.ajustes_path,
                         ajuste=ajuste, aprovado=False)
            return True
        except (OSError, ValueError, TypeError) as exc:
            self._excecao("ajustes_experimentais_gravacao_falhou", exc)
            return False

    def _excecao(self, evento: str, exc: BaseException, **dados) -> None:
        registro = getattr(self, "registro", None)
        if registro is not None:
            registro.registrar_excecao(evento, exc, **dados)

    def _callback_nao_tratado(self, tipo, valor, rastreio) -> None:
        registro = getattr(self, "registro", None)
        if registro is not None:
            registro.registrar_callback(
                tipo, valor, rastreio, fase=getattr(self, "fase", None),
                armando=getattr(self, "armando", False),
                executando=getattr(self, "executando", False))
        # Preserva o traceback textual capturado pelo painel.
        sys.__excepthook__(tipo, valor, rastreio)

    def _sem_lidar_ativo(self):
        if self.armando or self.executando or self.sessao_automatica:
            return bool(getattr(self, "sessao_sem_lidar", False))
        return bool(getattr(getattr(self, "sem_lidar", None), "get", lambda: False)())

    def _snapshot_diagnostico(self) -> dict:
        dados = {
            "sem_lidar": self._sem_lidar_ativo(),
            "fase": getattr(self, "fase", None),
            "modo": getattr(self, "modo", None),
            "armando": bool(getattr(self, "armando", False)),
            "executando": bool(getattr(self, "executando", False)),
            "sessao_automatica": bool(getattr(self, "sessao_automatica", False)),
            "ignorar_preflight_selecionado": bool(
                getattr(getattr(self, "ignorar_preflight", None), "get", lambda: False)()),
            "sessao_ignora_preflight": bool(
                getattr(self, "sessao_ignora_preflight", False)),
            "sessao_diagnostico_start": bool(
                getattr(self, "sessao_diagnostico_start", False)),
            "imu_ready": bool(getattr(getattr(self, "imu_ready", None), "ready", False)),
            "retomada": getattr(self, "retomada_pendente", None),
            "preflight_pendente": bool(getattr(self, "preflight_area_pendente", False)),
            "preflight_iniciado": bool(getattr(self, "preflight_area_iniciado", False)),
        }
        calibracao = getattr(self, "ultima_calibracao", None)
        imu = getattr(self, "imu_ready", None)
        if hasattr(imu, "diagnostico"):
            dados["bno_estabilidade"] = imu.diagnostico()
        dados["hall_referencia"] = getattr(self, "pulsos_confirmacao", None)
        dados["pose_diagnostico"] = getattr(self, "_pose_diagnostico", None)
        amostra = getattr(self, "bno_sample_time", None)
        dados["bno_idade_s"] = None if amostra is None else max(0, time.monotonic()-amostra)
        dados["controlador_falha"] = getattr(getattr(self, "controller", None), "fault", None)
        if calibracao is not None:
            dados["bno_calibracao"] = {
                "sys": int(getattr(calibracao, "system", -1)),
                "gyr": int(getattr(calibracao, "gyro", -1)),
                "acc": int(getattr(calibracao, "accel", -1)),
                "mag": int(getattr(calibracao, "mag", -1)),
            }
        try:
            if getattr(self, "counter", None) is not None:
                dados["hall_pulsos"], dados["hall_perdidos"] = self._snapshot_hall()
        except Exception as exc:
            dados["hall_erro_snapshot"] = f"{type(exc).__name__}: {exc}"
        try:
            if getattr(self, "supervisor", None) is not None:
                estado = self.supervisor.estado()
                if hasattr(self.supervisor, "diagnostico"):
                    dados["lidar_diagnostico"] = self.supervisor.diagnostico()
                dados["proximidade"] = {
                    "pronto": estado.pronto, "livre": estado.livre,
                    "lidar_m": estado.lidar_m, "camera_m": estado.camera_m,
                    "camera_pronta": estado.camera_pronta,
                    "camera_detalhe": estado.camera_detalhe,
                    "detalhe": estado.detalhe,
                }
        except Exception as exc:
            dados["proximidade_erro_snapshot"] = f"{type(exc).__name__}: {exc}"
        return dados

    def _montar_interface(self):
        self.conteudo.grid_columnconfigure(0, weight=1)
        self.conteudo.grid_rowconfigure(3, weight=1)

        topo = tk.Frame(self.conteudo, bg="#101820")
        topo.grid(row=0, column=0, sticky="ew", padx=10, pady=(5, 2))
        tk.Label(topo, text="AUTOCALIBRAÇÃO", font=("Sans", -21, "bold"),
                 fg="white", bg="#101820").pack(side="left")
        tk.Label(topo, textvariable=self.estado_var, font=("Sans", -14, "bold"),
                 fg="#62d9ff", bg="#101820").pack(side="right")

        modos = tk.Frame(self.conteudo, bg="#101820")
        modos.grid(row=1, column=0, sticky="ew", padx=10, pady=2)
        for coluna in range(4): modos.grid_columnconfigure(coluna, weight=1, uniform="modo")
        self.botoes_modo = {}
        for coluna, modo in enumerate(MODOS):
            botao = tk.Button(
                modos, text=ROTULOS[modo], font=("Sans", -14, "bold"),
                bg="#34536b", fg="white", height=1,
                command=lambda valor=modo: self._selecionar_modo(valor))
            botao.grid(row=0, column=coluna, sticky="ew", padx=3)
            excluir_widget_do_gesto_saida(botao)
            self.botoes_modo[modo] = botao

        configuracao = tk.Frame(self.conteudo, bg="#15232d", bd=1, relief="ridge")
        configuracao.grid(row=2, column=0, sticky="ew", padx=10, pady=3)
        configuracao.grid_columnconfigure(1, weight=1)
        configuracao.grid_columnconfigure(3, weight=1)
        self.menos_btn = tk.Button(configuracao, text="−", width=3,
                                   font=("Sans", -18, "bold"),
                                   command=lambda: self._ajustar_alvo(-1))
        self.menos_btn.grid(row=0, column=0, padx=(8, 3), pady=(4, 2))
        tk.Label(configuracao, textvariable=self.alvo_var, width=22,
                 font=("Sans", -16, "bold"), fg="#ffd166", bg="#15232d").grid(
                     row=0, column=1, sticky="w")
        self.mais_btn = tk.Button(configuracao, text="+", width=3,
                                  font=("Sans", -18, "bold"),
                                  command=lambda: self._ajustar_alvo(1))
        self.mais_btn.grid(row=0, column=2, padx=3, pady=(4, 2))
        self.auto_check = tk.Checkbutton(
            configuracao, text="CICLO AUTOMATICO",
            variable=self.automatico, command=self._alternar_automatico,
            font=("Sans", -12, "bold"), fg="#00695c")
        self.auto_check.grid(row=0, column=3, sticky="w", padx=(8, 6))
        self.preflight_check = tk.Checkbutton(
            configuracao, text=f"PULAR PREFLIGHT {RAIO_AREA_TEXTO} m",
            variable=self.ignorar_preflight,
            font=("Sans", -11, "bold"), fg="#b23c17",
            selectcolor="#ffe0b2")
        self.preflight_check.grid(row=1, column=0, columnspan=2, sticky="w",
                                  padx=8, pady=(1, 4))
        self.diagnostico_check = tk.Checkbutton(
            configuracao, text="TESTAR START SEM MOVER",
            variable=self.diagnostico_start,
            font=("Sans", -11, "bold"), fg="#5e35b1")
        self.diagnostico_check.grid(row=1, column=2, columnspan=2, sticky="w",
                                    padx=8, pady=(1, 4))
        self.sem_lidar_check = tk.Checkbutton(
            configuracao, text="RODAR SEM LiDAR (sem protecao de obstaculos)",
            variable=self.sem_lidar, command=self._atualizar_habilitacao,
            font=("Sans", -11, "bold"), fg="#b00020")
        self.sem_lidar_check.grid(row=2, column=0, columnspan=4, sticky="w", padx=8)
        excluir_widget_do_gesto_saida(self.sem_lidar_check)
        for widget in (self.menos_btn, self.mais_btn, self.auto_check,
                       self.preflight_check, self.diagnostico_check):
            excluir_widget_do_gesto_saida(widget)

        painel = tk.Frame(self.conteudo, bg="#1d2a34", bd=1, relief="ridge")
        painel.grid(row=3, column=0, sticky="nsew", padx=10, pady=3)
        painel.grid_columnconfigure(0, weight=1)
        painel.grid_rowconfigure(1, weight=1)
        tk.Label(painel, textvariable=self.ensaio_var, font=("Sans", -16, "bold"),
                 fg="white", bg="#1d2a34", anchor="w").grid(
                     row=0, column=0, sticky="ew", padx=10, pady=(5, 1))
        tk.Label(painel, textvariable=self.telemetria_var, font=("Monospace", -15, "bold"),
                 fg="#9be7ff", bg="#1d2a34", anchor="center").grid(
                     row=1, column=0, sticky="nsew", padx=10)
        tk.Label(painel, textvariable=self.resultado_var, font=("Sans", -13, "bold"),
                 fg="#69f0ae", bg="#1d2a34", anchor="w", justify="left").grid(
                     row=2, column=0, sticky="ew", padx=10, pady=(1, 5))

        util = tk.Frame(self.conteudo, bg="#101820")
        util.grid(row=4, column=0, sticky="ew", padx=10, pady=2)
        util.grid_columnconfigure((0, 1), weight=1, uniform="util")
        self.salvar_btn = tk.Button(
            util, text="APROVAR E SALVAR", font=("Sans", -14, "bold"),
            bg="#00695c", fg="white", command=self._aprovar_salvar)
        self.salvar_btn.grid(row=0, column=0, sticky="ew", padx=(0, 4))
        self.zerar_btn = tk.Button(
            util, text="ZERAR SESSÃO", font=("Sans", -14, "bold"),
            bg="#5d4037", fg="white", command=self._zerar_sessao)
        self.zerar_btn.grid(row=0, column=1, sticky="ew", padx=(4, 0))
        excluir_widget_do_gesto_saida(self.salvar_btn)
        excluir_widget_do_gesto_saida(self.zerar_btn)

        rodape = tk.Frame(self.conteudo, bg="#101820")
        rodape.grid(row=5, column=0, sticky="ew", padx=10, pady=(2, 7))
        rodape.grid_columnconfigure((0, 1), weight=1, uniform="acao")
        self.iniciar_btn = tk.Button(
            rodape, text="SEGURE 2 s PARA CALIBRAR", font=("Sans", -19, "bold"),
            height=2, bg="#159447", fg="white", state="disabled")
        self.iniciar_btn.grid(row=0, column=0, sticky="ew", padx=(0, 5))
        # Registre a exclusao antes do callback funcional: _pressionar pode
        # abrir dialogo modal de calibracao e nao pode atrasar o aviso ao painel.
        excluir_widget_do_gesto_saida(self.iniciar_btn)
        self.iniciar_btn.bind("<ButtonPress-1>", self._pressionar, add="+")
        self.iniciar_btn.bind("<ButtonRelease-1>", self._soltar)
        self.iniciar_btn.bind("<Leave>", self._cancelar_pressao)
        emergencia = tk.Button(
            rodape, text="PARADA DE EMERGÊNCIA", font=("Sans", -18, "bold"),
            height=2, bg="#c62828", fg="white",
            command=lambda: self.parar("PARADA DE EMERGÊNCIA", erro=True))
        emergencia.grid(row=0, column=1, sticky="ew", padx=(5, 0))
        excluir_widget_do_gesto_saida(emergencia)
        self._selecionar_modo(self.modo)

    def _alternar_automatico(self):
        if self.executando or self.armando or getattr(self, "retomada_pendente", None):
            if getattr(self, "retomada_pendente", None): self.automatico.set(True)
            return
        if self.automatico.get():
            self.modo = "RETA_AUTO"
            self.distancia_m = 1
            self.angulo_graus = 90
            self._carregar_ajustes_experimentais()
            self.ensaio_var.set("Um START: RETA 1 m -> CURVA 90° -> RETA")
            self._atualizar_alvo()
        self._atualizar_habilitacao()

    def _selecionar_modo(self, modo: str):
        if (self.executando or self.armando or modo not in MODOS
                or getattr(self, "retomada_pendente", None)):
            return
        self.modo = modo
        for chave, botao in self.botoes_modo.items():
            botao.config(bg="#1976d2" if chave == modo else "#34536b")
        self._atualizar_alvo(); self._atualizar_resultados(); self._atualizar_habilitacao()

    def _ajustar_alvo(self, delta: int):
        if self.executando or self.armando or getattr(self, "retomada_pendente", None):
            return
        if ((self.modo == "RETA_AUTO" and self.caderno.retas)
                or (self.modo == "PARADA" and self.caderno.paradas)):
            self.estado_var.set("ZERE A SESSÃO PARA TROCAR A DISTÂNCIA DESTA SÉRIE")
            return
        if self.modo in ("RETA_AUTO", "PARADA"):
            self.distancia_m = max(1, min(3, self.distancia_m + delta))
        else:
            self.angulo_graus = max(30, min(90, self.angulo_graus + 5 * delta))
        self._carregar_ajustes_experimentais()
        self._atualizar_alvo()

    def _atualizar_alvo(self):
        if self.modo in ("RETA_AUTO", "PARADA"):
            self.alvo_var.set(f"DISTÂNCIA DE ENSAIO: {self.distancia_m} m")
        else:
            self.alvo_var.set(f"ÂNGULO DE ENSAIO: {self.angulo_graus}°")

    def _resumo_modo(self) -> str:
        if self.modo == "RETA_AUTO":
            ganho = self.caderno.proximo_ganho()
            total = len(self.caderno.retas)
            return (f"Ensaio {min(total+1, 6)}/6 • próximo ganho {ganho} µs/°"
                    if ganho is not None else "AUTO RETA concluído • zere para repetir")
        if self.modo == "PARADA":
            return f"Parada: {len(self.caderno.paradas)}/{REPETICOES_MINIMAS} ensaios mínimos"
        lado = "ESQUERDA" if self.modo == "CURVA_ESQ" else "DIREITA"
        quantidade = sum(1 for e in self.caderno.curvas
                         if e.lado == lado and e.alvo_graus == self.angulo_graus)
        return f"{lado} {self.angulo_graus}°: {quantidade}/{REPETICOES_MINIMAS} ensaios mínimos"

    def _atualizar_resultados(self):
        self.ensaio_var.set(self._resumo_modo())
        ganho = self.caderno.recomendar_ganho()
        parada = self.caderno.recomendar_parada()
        partes = [f"Ganho: {ganho.get('ganho_us_grau') or '---'} µs/°",
                  f"Parada: {parada.get('pulsos') if parada.get('pulsos') is not None else '---'} p"]
        curvas_prontas = []
        chaves = sorted({(e.lado, e.alvo_graus) for e in self.caderno.curvas})
        for lado, alvo in chaves:
            rec = self.caderno.recomendar_curva(lado, alvo)
            if rec.get("graus") is not None:
                curvas_prontas.append(f"{lado[0]}{alvo}:{rec['graus']}°")
        partes.append("Curvas: " + (" ".join(curvas_prontas) or "---"))
        cortes = (f"CORTES EXPERIMENTAIS ({self.ajustes_status}): reta {self.corte_reta_pulsos}p"
                  f" | E {self.corte_curva['ESQUERDA']:g}° | D {self.corte_curva['DIREITA']:g}°")
        self.resultado_var.set(cortes + "\nRECOMENDAÇÕES INTERNAS — " + " | ".join(partes))
        pronto = (ganho["status"] == "PROPOSTO" or parada["status"] == "PROPOSTO"
                  or bool(curvas_prontas))
        self.salvar_btn.config(state="normal" if pronto and not self.executando and not self.armando
                               else "disabled")

    def _inicializar_hardware(self):
        self._evento("hardware_inicializacao_iniciada")
        try:
            import board, busio
            from adafruit_pca9685 import PCA9685
            from Controle_BT_teste import (
                PCA_ADDRESS, PWM_FREQUENCY_HZ, VehicleController, acquire_control_lock)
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
            self.counter = PulseCounter(pulses_per_reduction_rev=6, speed_window=6,
                                        speed_timeout_s=1.0, mm_per_pulse=MM_POR_PULSO)
            self.edge_source = GpiodEdgeSource(argumentos_odometria(), self.counter)
            self.supervisor = SupervisorProximidade()
            self.supervisor.iniciar()
            self._evento("hardware_inicializacao_concluida", **self._snapshot_diagnostico())
            self.estado_var.set("AGUARDE BNO ESTÁVEL")
            self._tick()
        except Exception as exc:
            self._excecao("hardware_inicializacao_falhou", exc,
                          **self._snapshot_diagnostico())
            try:
                messagebox.showerror("Falha ao inicializar", str(exc))
            except tk.TclError as erro_tk:
                self._excecao("dialogo_falhou_apos_inicializacao", erro_tk)
            self.fechar()

    def _ler_bno(self):
        if self.bno.read_operation_mode() != 0x08:
            raise RuntimeError("BNO saiu do modo IMUPLUS")
        status, erro = self.bno.read_system_health()
        if status != 5 or erro != 0:
            raise RuntimeError(f"BNO com falha: SYS_STAT={status} SYS_ERR={erro}")
        orientacao = self.bno.ler_orientacao(); calibracao = self.bno.ler_calibracao()
        self.ultima_orientacao = orientacao
        self.ultima_calibracao = calibracao
        if self.bno.read_operation_mode() != 0x08:
            raise RuntimeError("BNO mudou de modo durante a leitura")
        return (float(orientacao.heading), float(orientacao.pitch), float(orientacao.roll),
                calibracao.system, calibracao.gyro, calibracao.accel, calibracao.mag)

    @staticmethod
    def _valor(objeto, *nomes, padrao=0):
        for nome in nomes:
            if isinstance(objeto, dict) and nome in objeto: return objeto[nome]
            if hasattr(objeto, nome): return getattr(objeto, nome)
        return padrao

    def _snapshot_hall(self) -> tuple[int, int]:
        snap = self.counter.snapshot()
        pulsos = int(self._valor(snap, "pulses", "pulsos", "pulse_count", "total_pulses"))
        perdidos = int(self._valor(snap, "lost_events", "eventos_perdidos", padrao=0))
        return pulsos, perdidos

    def _amostra_bno(self, *, validar: bool = True):
        valores, self.bno_sample_time = self.bno_sampler.snapshot_sample()
        if validar:
            validate_bno(valores, mode="imuplus")
        return valores

    def _abrir_guia_calibracao(self, pendentes: list[str]):
        self._evento("guia_bno_solicitado", pendentes=pendentes)
        try:
            from _bno_calibracao_ui import CalibrationGuide
            from _buzzer_calibracao import CalibrationSound
            if self.som_calibracao is None:
                self.som_calibracao = CalibrationSound(simulated=False)
                self.som_calibracao.enable()
            if self.guia_calibracao is None:
                self.guia_calibracao = CalibrationGuide(
                    self.root, simulated=False, sound=self.som_calibracao,
                    mode="imuplus")
            tipo = ("all" if len(pendentes) > 1 else
                    "gyro" if pendentes == ["GYR"] else "accel")
            self.guia_calibracao.update(
                self.ultima_calibracao, self.ultima_orientacao)
            self.guia_calibracao.open(tipo)
            self._evento("guia_bno_aberto", tipo=tipo)
        except Exception as exc:
            self._excecao("guia_bno_falhou", exc, pendentes=pendentes)
            try:
                messagebox.showerror("Falha ao abrir calibração", str(exc))
            except tk.TclError:
                pass

    def _confirmar_calibracao_para_start(self, valores) -> bool:
        pendentes = pendencias_calibracao_imu(valores)
        if not pendentes:
            self._evento("bno_barreira_aprovada", gyr=int(valores[4]), acc=int(valores[5]))
            return True
        if pendentes == ["LEITURA"]:
            self._evento("bno_barreira_rejeitada", nivel="AVISO", pendentes=pendentes)
            messagebox.showwarning(
                "BNO sem leitura",
                "Ainda não existe uma leitura válida do BNO055.\n"
                "O carrinho não será armado.")
            return False
        gyr, acc = int(valores[4]), int(valores[5])
        self._evento("bno_barreira_rejeitada", nivel="AVISO", pendentes=pendentes,
                     gyr=gyr, acc=acc)
        componentes = " e ".join(pendentes)
        self.estado_var.set(
            f"BNO NÃO CALIBRADO — GYR {gyr}/3 ACC {acc}/3")
        deseja = messagebox.askyesno(
            "BNO não calibrado",
            f"IMUPLUS exige GYR=3/3 e ACC=3/3.\n\n"
            f"Leitura atual:\nGYR={gyr}/3\nACC={acc}/3\n\n"
            f"Falta calibrar: {componentes}.\n"
            "Nenhum motor será armado.\n\n"
            "Deseja abrir agora a calibração guiada?")
        if deseja:
            self._abrir_guia_calibracao(pendentes)
        return False

    def _atualizar_habilitacao(self):
        self._atualizar_alvo()
        bloqueado = (self.executando or self.armando or self.sessao_automatica
                     or getattr(self, "_falha_start_pendente", False))
        configuracao_travada = bloqueado or bool(getattr(self, "retomada_pendente", None))
        for modo, botao in self.botoes_modo.items():
            botao.config(state="disabled" if configuracao_travada or self.automatico.get() else "normal",
                         bg="#1976d2" if modo == self.modo else "#34536b")
        self.zerar_btn.config(state="disabled" if bloqueado else "normal")
        alvo_travado = ((self.modo == "RETA_AUTO" and bool(self.caderno.retas))
                        or (self.modo == "PARADA" and bool(self.caderno.paradas)))
        for botao in (self.menos_btn, self.mais_btn):
            botao.config(state="disabled" if configuracao_travada or alvo_travado else "normal")
        self.auto_check.config(state="disabled" if configuracao_travada else "normal")
        self.preflight_check.config(state="disabled" if configuracao_travada else "normal")
        self.diagnostico_check.config(state="disabled" if configuracao_travada else "normal")
        if hasattr(self, "sem_lidar_check"):
            self.sem_lidar_check.config(state="disabled" if bloqueado else "normal")
        ganho_disponivel = self.modo != "RETA_AUTO" or self.caderno.proximo_ganho() is not None
        seguranca = self.supervisor.estado() if self.supervisor is not None else None
        # Antes da evacuacao, o proprio operador pode aparecer como obstaculo.
        # Permitir o gesto somente exige sensores saudaveis; a area livre sera
        # confirmada em neutro depois que ele se afastar.
        sensores_ok = self._sem_lidar_ativo() or bool(seguranca and seguranca.pronto)
        pronto = (not bloqueado and not self.sessao_concluida
                  and self.controller is not None and self.ultima_calibracao is not None
                  and sensores_ok and ganho_disponivel
                  and not getattr(self.controller, "fault", None))
        self.iniciar_btn.config(state="normal" if pronto else "disabled")
        if getattr(self, "retomada_pendente", None) and not (self.armando or self.executando or self.inicio_pressao is not None):
            self.iniciar_btn.config(text="SEGURE 2 s PARA RETOMAR")
        gate = (pronto, bloqueado, self.sessao_concluida,
                self.controller is not None, self.ultima_calibracao is not None,
                sensores_ok, ganho_disponivel, str(getattr(self.controller, "fault", None)))
        if gate != self._ultimo_gate_log:
            self._ultimo_gate_log = gate
            self._evento(
                "start_gate", liberado=pronto, bloqueado=bool(bloqueado),
                sessao_concluida=bool(self.sessao_concluida),
                controlador_pronto=self.controller is not None,
                bno_com_leitura=self.ultima_calibracao is not None,
                sensores_prontos=sensores_ok, ganho_disponivel=ganho_disponivel,
                falha_controlador=getattr(self.controller, "fault", None))
        self._atualizar_resultados()

    def _pressionar(self, _evento=None):
        # Barreira sincrona adicional para o START, inclusive antes de avisos
        # modais de BNO. A liberacao continua sob responsabilidade do helper.
        marcar_pressao_excluida_saida()
        if getattr(self, "fechando", False) or getattr(self, "_falha_start_pendente", False):
            return
        if (self.executando or self.armando or self.inicio_pressao is not None):
            self._evento("start_pressao_ignorada", nivel="AVISO",
                         **self._snapshot_diagnostico())
            return
        self._start_solicitado = True
        self._pose_diagnostico = None
        self._pico_pose_hold = 0.0
        if getattr(self, "retomada_pendente", None):
            etapa = self.retomada_pendente
            self.modo, self.distancia_m, self.angulo_graus = etapa["modo"], etapa["distancia_m"], etapa["angulo_graus"]
            self.automatico.set(True)
            self._evento("retomada_solicitada", etapa=etapa)
        self._evento("start_pressao_recebida", **self._snapshot_diagnostico())
        try:
            if str(self.iniciar_btn.cget("state")) == "disabled":
                raise RuntimeError("START indisponível: verifique as condições e o estado dos sensores abaixo")
            perfil=carregar_perfil(self.config_path.parent)
            if self._perfil_ocupado():
                if getattr(self,'perfil_movimento',perfil).revisao!=perfil.revisao:
                    raise RuntimeError('Perfil de movimento mudou. ZERE os ensaios antes de uma nova serie.')
            else:self._sincronizar_perfil(perfil)
            valores = self._amostra_bno(validar=False)
            if pendencias_calibracao_imu(valores):
                raise RuntimeError("BNO não calibrado: é necessário GYR=3 e ACC=3")
            if not self.imu_ready.ready:
                self._evento("start_rejeitado_imobilidade_bno", nivel="AVISO",
                             tempo_estavel_s=self.imu_ready.elapsed)
                raise RuntimeError(f"BNO não confirmou {TEMPO_ESTABILIDADE_BNO_S:g} s de estabilidade")
            self.pulsos_confirmacao, perdidos = self._snapshot_hall()
            if perdidos:
                raise RuntimeError("Hall registra eventos perdidos")
            self.valores_confirmacao = tuple(valores)
            self.pose_hold_excedida = False
        except Exception as exc:
            self._excecao("start_confirmacao_falhou", exc,
                          **self._snapshot_diagnostico())
            self.parar(f"NÃO FOI POSSÍVEL CONFIRMAR IMOBILIDADE: {exc}", erro=True)
            return
        self.geracao += 1; self.inicio_pressao = time.monotonic()
        self._evento("start_hold_iniciado", geracao=self.geracao,
                     hall_pulsos=self.pulsos_confirmacao)
        self._acompanhar_pressao(self.geracao)

    def _acompanhar_pressao(self, token):
        if token != self.geracao or self.inicio_pressao is None: return
        restante = max(0.0, HOLD_S - (time.monotonic()-self.inicio_pressao))
        if restante <= 0:
            self._evento("start_hold_concluido", geracao=token)
            self.iniciar_btn.config(text="PRONTO — SOLTE", bg="#d28b16")
            self.estado_var.set("SOLTE PARA ARMAR")
            return
        self.iniciar_btn.config(text=f"SEGURE... {restante:.1f}s".replace(".", ","), bg="#d28b16")
        self.job_pressao = self.root.after(50, lambda: self._acompanhar_pressao(token))

    def _soltar(self, _evento=None):
        if self.inicio_pressao is None: return
        duracao = time.monotonic()-self.inicio_pressao; self.inicio_pressao = None
        if duracao < HOLD_S:
            self._evento("start_hold_curto", nivel="AVISO", duracao_s=duracao)
            self.parar("CANCELADO — segure por 2 s"); return
        self._evento("start_solto_apos_hold", duracao_s=duracao,
                     **self._snapshot_diagnostico())
        try:
            # A estabilidade configurada ja foi exigida ao pressionar. Durante o hold,
            # tocar o display pode causar pequenas vibracoes ou uma lacuna
            # isolada de I2C; validar deslocamento angular observado e Hall evita
            # exigir outra janela inteira no instante da soltura.
            valores = self._amostra_bno()
            desvio_hold = desvio_pose_graus(self.valores_confirmacao, valores)
            self._pico_pose_hold = max(getattr(self, "_pico_pose_hold", 0), desvio_hold)
            self._pose_diagnostico = f"Maior desvio de pose durante o toque: {self._pico_pose_hold:.2f}°; máximo {MAX_DESVIO_HOLD_GRAUS:.2f}°."
            if self.pose_hold_excedida or desvio_hold > MAX_DESVIO_HOLD_GRAUS:
                raise RuntimeError(
                    f"carrinho mudou {desvio_hold:.1f} graus durante o START")
            seguranca = self.supervisor.estado()
            if not self._sem_lidar_ativo() and not seguranca.pronto:
                raise RuntimeError(f"intertravamento: {seguranca.detalhe}")
            pulsos, perdidos = self._snapshot_hall()
            if perdidos:
                raise RuntimeError("Hall registra eventos perdidos; reinicie a sessão")
            if pulsos != self.pulsos_confirmacao:
                raise RuntimeError("Hall detectou movimento enquanto o botão era segurado")
            if getattr(self.controller, "fault", None):
                raise RuntimeError(self.controller.fault)
            self._evento("start_pose_hold_confirmada",
                         desvio_graus=round(desvio_hold, 3),
                         limite_graus=MAX_DESVIO_HOLD_GRAUS)
            self.sessao_sem_lidar = self._sem_lidar_ativo()
            self._evento("modo_lidar_confirmado", sem_lidar=self.sessao_sem_lidar,
                         protecao_obstaculos=not self.sessao_sem_lidar)
            self.sessao_diagnostico_start = bool(self.diagnostico_start.get())
            if not self.sessao_diagnostico_start:
                # Configuracao validada antes ate mesmo do neutro de armamento.
                self.geometria_espaco = (None if self.sessao_sem_lidar else
                                          carregar_geometria(self.geometria_path))
                self._evento("geometria_movimento_confirmada",
                             geometria=asdict(self.geometria_espaco) if self.geometria_espaco else None,
                             limite_espaco_reta_m=LIMITE_ESPACO_RETA_M,
                             margem_frente_m=MARGEM_FRENTE_M,
                             margem_lateral_m=MARGEM_LATERAL_M,
                             limite_percurso_curva_m=None)
                self.controller.begin_arming(); self.neutro_enviado = True
            self._reiniciar_verificacao_movimento()
            self.imu_ready.reset()
            self.imu_ready.observe(valores, self.bno_sample_time)
        except Exception as exc:
            self._excecao("armamento_falhou", exc, **self._snapshot_diagnostico())
            self.parar(f"FALHA AO ARMAR: {exc}", erro=True); return
        self.armando = True; self.soltou_em = time.monotonic(); token = self.geracao
        self.espera_largada_s = EVACUACAO_INICIAL_S
        # Congela a escolha nesta sessao. Alterar o checkbox depois do START
        # nao pode modificar uma calibracao ja armada.
        self.sessao_ignora_preflight = (
            bool(self.ignorar_preflight.get()) or self.sessao_diagnostico_start
            or self.sessao_sem_lidar)
        self.preflight_area_pendente = not self.sessao_ignora_preflight
        self.preflight_area_iniciado = False
        self._ultimo_estado_area_log = None
        self.sessao_automatica = bool(self.automatico.get())
        if self.sessao_ignora_preflight:
            self._evento(
                "preflight_area_ignorado", nivel="AVISO",
                motivo="opcao_explicita_no_display",
                raio_preflight_m=RAIO_AREA_M, intertravamento_critico_m=LIMITE_OBSTACULO_M,
                sensores_runtime_ativos=not self.sessao_sem_lidar)
        if self.sessao_diagnostico_start:
            self._evento(
                "diagnostico_start_iniciado", sem_movimento=True,
                pwm_armado=False, preflight_ignorado=True)
        self._atualizar_habilitacao()
        self.iniciar_btn.config(text="EVACUE A ÁREA — 5 s", bg="#455a64")
        self.estado_var.set("ARMADO EM NEUTRO — AFASTE-SE")
        self._evento("evacuacao_iniciada", duracao_s=self.espera_largada_s,
                     automatico=self.sessao_automatica,
                     preflight_ignorado=self.sessao_ignora_preflight,
                     diagnostico_sem_movimento=self.sessao_diagnostico_start,
                     **self._snapshot_diagnostico())
        self.job_largada = self.root.after(
            int(self.espera_largada_s*1000), lambda: self._largar(token))

    def _cancelar_pressao(self, _evento=None):
        if self.inicio_pressao is not None:
            self._evento("start_hold_cancelado", nivel="AVISO")
            self.parar("CANCELADO — toque saiu do botão")

    def _largar(self, token):
        if token != self.geracao or not self.armando or self.soltou_em is None: return
        restante = self.espera_largada_s-(time.monotonic()-self.soltou_em)
        if restante > 0:
            self.job_largada = self.root.after(max(1, math.ceil(restante*1000)),
                                                lambda: self._largar(token)); return
        try:
            if self.preflight_area_pendente:
                if not self.preflight_area_iniciado:
                    self.supervisor.iniciar_verificacao_area()
                    self.preflight_area_iniciado = True
                    self._evento("preflight_area_iniciado", raio_m=RAIO_AREA_M,
                                 setores=SETORES_AREA, **self._snapshot_diagnostico())
                    self.estado_var.set("VERIFICANDO ÁREA 360° — PERMANEÇA FORA")
                area = self.supervisor.estado_area()
                if area is None:
                    raise RuntimeError("verificação LiDAR da área indisponível")
                estado_area_log = (area.concluido, area.aprovado, area.livres,
                                   area.bloqueados, area.desconhecidos, area.scans)
                if estado_area_log != self._ultimo_estado_area_log:
                    self._ultimo_estado_area_log = estado_area_log
                    self._evento(
                        "preflight_area_estado", concluido=area.concluido,
                        aprovado=area.aprovado, livres=area.livres,
                        bloqueados=area.bloqueados,
                        desconhecidos=area.desconhecidos, scans=area.scans,
                        decorrido_s=area.decorrido_s, detalhe=area.detalhe,
                        faixas=getattr(area, "faixas", ()))
                if not area.concluido:
                    self.estado_var.set(area.detalhe)
                    self.iniciar_btn.config(
                        text=f"ÁREA L{area.livres} B{area.bloqueados} ?{area.desconhecidos}")
                    self.job_largada = self.root.after(100, lambda: self._largar(token))
                    return
                if not area.aprovado:
                    self._evento(
                        "preflight_area_rejeitado", nivel="AVISO",
                        livres=area.livres, bloqueados=area.bloqueados,
                        desconhecidos=area.desconhecidos, scans=area.scans,
                        decorrido_s=area.decorrido_s, detalhe=area.detalhe,
                        faixas=getattr(area, "faixas", ()))
                    raise RuntimeError(area.detalhe)
                self._evento(
                    "preflight_area_aprovado", livres=area.livres,
                    bloqueados=area.bloqueados,
                    desconhecidos=area.desconhecidos, scans=area.scans,
                    decorrido_s=area.decorrido_s, faixas=getattr(area, "faixas", ()))
                self.preflight_area_pendente = False
                self.preflight_area_iniciado = False
                self.supervisor.cancelar_verificacao_area()
                self.estado_var.set("ÁREA CONFIRMADA — PREPARANDO LARGADA")
            valores = self._amostra_bno(); heading = float(valores[0])
            pulsos, perdidos = self._snapshot_hall()
            if perdidos: raise RuntimeError("Hall perdeu eventos")
            seguranca = self.supervisor.estado()
            if not self._sem_lidar_ativo() and not seguranca.pronto:
                raise RuntimeError(f"intertravamento: {seguranca.detalhe}")
            if pulsos != self.pulsos_confirmacao:
                raise RuntimeError("Hall detectou movimento antes da largada")
            if not self.imu_ready.ready:
                limite_estabilidade = (self.espera_largada_s
                                       + LARGADA_ESTABILIDADE_EXTRA_S)
                if time.monotonic()-self.soltou_em < limite_estabilidade:
                    self._evento("largada_aguardando_imobilidade_bno",
                                 tempo_estavel_s=self.imu_ready.elapsed)
                    self.estado_var.set("AGUARDE O CARRINHO FICAR IMÓVEL")
                    self.job_largada = self.root.after(100, lambda: self._largar(token))
                    return
                raise RuntimeError(f"BNO não confirmou {TEMPO_ESTABILIDADE_BNO_S:g} s de imobilidade")
            if getattr(self.controller, "fault", None):
                raise RuntimeError(self.controller.fault)
            if self.sessao_diagnostico_start:
                self._evento(
                    "largada_simulada", resultado="START_VALIDADO_SEM_MOVIMENTO",
                    heading_base=heading, hall_pulsos_iniciais=pulsos,
                    sensores_prontos=True, pwm_enviado=False,
                    **self._snapshot_diagnostico())
                self.armando = self.sessao_automatica = False
                self.sessao_ignora_preflight = False
                self.sessao_diagnostico_start = False
                self.fase = "DIAGNOSTICO"
                self.soltou_em = None
                self.estado_var.set("START VALIDADO — NENHUM MOVIMENTO/PWM")
                self.iniciar_btn.config(
                    text="SEGURE 2 s PARA CALIBRAR", bg="#159447")
                self._atualizar_habilitacao()
                return
            if not self._sem_lidar_ativo() and not seguranca.livre:
                raise RuntimeError(f"intertravamento: {seguranca.detalhe}")
            # Obrigatorio antes de CADA comando de movimento. O checkbox de
            # preflight antigo e o diagnostico nao liberam atuacao sem este gate.
            if not self._verificar_espaco_movimento(token, valores, pulsos):
                return
            self.controller.complete_arming()
            self.controller.apply_command("PARADO", time.monotonic(),
                                          invert_traction=False, invert_steering=False)
            agora = time.monotonic()
            self.pulsos_base = pulsos; self.pulsos_atuais = 0; self.perdidos_base = perdidos
            self.heading_base = self.ultimo_heading = heading
            self.inicio_ensaio = self.ultimo_reenvio = self.ultimo_pulso = agora
            self.inicio_corte = None
            self.rumo = self.rastreador = None; self.erros_rumo = []
            self.giro_atual = self.angulo_corte = 0.0
            self.velocimetro.reiniciar(agora, 0); self.velocidade_corte = None
            self.janela_inercia.clear()
            if self.modo == "RETA_AUTO":
                self.ganho_atual = self.caderno.proximo_ganho()
                if self.ganho_atual is None: raise RuntimeError("sequência de ganhos concluída")
                self.rumo = HeadingHold(heading, agora, kp_us_per_deg=self.ganho_atual,
                                        trim_us=self.perfil_movimento.valores['trim_us'])
            elif self.modo == "PARADA":
                self.ganho_atual = self.perfil_movimento.valores['ganho_reta']
                self.rumo = HeadingHold(heading, agora, kp_us_per_deg=self.ganho_atual,
                                        trim_us=self.perfil_movimento.valores['trim_us'])
            else:
                lado = "ESQUERDA" if self.modo == "CURVA_ESQ" else "DIREITA"
                self.rastreador = RastreadorGiro(lado, heading)
            comando = {"RETA_AUTO": "FRENTE", "PARADA": "FRENTE",
                       "CURVA_ESQ": "FRENTE_ESQUERDA",
                       "CURVA_DIR": "FRENTE_DIREITA"}[self.modo]
            self.controller.apply_command(comando, agora,
                                          invert_traction=False, invert_steering=False)
            self.fase = "EXECUTANDO"; self.executando = True; self.armando = False
            self.retomada_pendente = None
            self._start_solicitado = False
            self._evento(
                "movimento_iniciado", comando=comando, heading_base=heading,
                pulsos_base=pulsos, perdidos_base=perdidos,
                ganho_us_grau=self.ganho_atual,
                corte_reta_pulsos=self.corte_reta_pulsos,
                corte_curva_graus=self.corte_curva,
                **self._snapshot_diagnostico())
            self.estado_var.set("ENSAIO EM MOVIMENTO")
            self._atualizar_habilitacao()
        except Exception as exc:
            self._excecao("largada_falhou", exc, **self._snapshot_diagnostico())
            self.parar(f"FALHA NA LARGADA: {exc}", erro=True)

    def _reiniciar_verificacao_movimento(self):
        self.verificacao_movimento_iniciada = False
        self.pose_verificacao = None
        self._ultimo_espaco_log = None
        if self.supervisor is not None:
            self.supervisor.cancelar_verificacao_movimento()

    def _verificar_espaco_movimento(self, token, valores, pulsos):
        if self._sem_lidar_ativo():
            self._evento("espaco_movimento_dispensado", modo=self.modo, sem_lidar=True)
            return True
        if self.geometria_espaco is None:
            raise RuntimeError("Geometria do movimento nao confirmada")
        if not self.verificacao_movimento_iniciada:
            self.supervisor.iniciar_verificacao_movimento(
                self.geometria_espaco, self.modo, self.distancia_m)
            self.verificacao_movimento_iniciada = True
            self.pose_verificacao = (tuple(valores), pulsos)
            self._evento("espaco_movimento_iniciado", modo=self.modo,
                         distancia_m=self.distancia_m,
                         geometria=asdict(self.geometria_espaco) if self.geometria_espaco else None,
                         limite_espaco_reta_m=LIMITE_ESPACO_RETA_M,
                         margem_frente_m=MARGEM_FRENTE_M,
                         margem_lateral_m=MARGEM_LATERAL_M,
                         limite_percurso_curva_m=None,
                         raio_verificacao_curva_m=RAIO_VERIFICACAO_CURVA_M,
                         limite_pose_bno_graus=MAX_DESVIO_ESPACO_GRAUS)
        self._pose_diagnostico = (f"Pose durante verificação: {desvio_pose_graus(self.pose_verificacao[0], valores):.2f}°; "
                                 f"máximo {MAX_DESVIO_ESPACO_GRAUS:.2f}°. Hall {pulsos}; referência {self.pose_verificacao[1]}.")
        if (pulsos != self.pose_verificacao[1] or
                desvio_pose_graus(self.pose_verificacao[0], valores) > MAX_DESVIO_ESPACO_GRAUS):
            raise RuntimeError("Carrinho mudou de pose durante a verificacao de espaco")
        estado = self.supervisor.estado_movimento()
        if estado is None:
            raise RuntimeError("Verificacao de espaco indisponivel")
        dados = asdict(estado)
        if dados != self._ultimo_espaco_log:
            self._ultimo_espaco_log = dados
            self._evento("espaco_movimento_estado", modo=self.modo, **dados)
        if not estado.concluido:
            self.estado_var.set(f"ESPACO: L{estado.livres} B{estado.bloqueados} ?{estado.desconhecidos}")
            self.iniciar_btn.config(text="VERIFICANDO ESPACO")
            self.job_largada = self.root.after(100, lambda: self._largar(token))
            return False
        if not estado.aprovado:
            self._evento("espaco_movimento_rejeitado", nivel="AVISO", modo=self.modo, **dados)
            raise RuntimeError("ESPACO BLOQUEADO" if estado.bloqueados else "ESPACO NAO CONFIRMADO")
        self._evento("espaco_movimento_aprovado", modo=self.modo, **dados)
        self.supervisor.cancelar_verificacao_movimento()
        self.verificacao_movimento_iniciada = False
        return True

    def _cortar(self, agora: float):
        self.pulsos_corte = self.pulsos_atuais
        self.angulo_corte = self.giro_atual
        self.velocidade_corte = self.velocimetro.velocidade_m_s
        # Entre etapas, preservar o sinal neutro evita que o ESC passe por um
        # novo ciclo FULL OFF -> 1500 us. Esse religamento causou um pequeno
        # avanço físico e sete pulsos Hall antes da primeira curva. FULL OFF
        # continua reservado a fim de sequência, erro, emergência e fechamento.
        self.controller.set_traction_neutral()
        self.fase = "INERCIA"; self.inicio_corte = agora
        self._evento(
            "tracao_cortada", pulsos_corte=self.pulsos_corte,
            angulo_corte_graus=self.angulo_corte,
            velocidade_corte_m_s=self.velocidade_corte,
            estrategia_saida="NEUTRO_CONTINUO",
            **self._snapshot_diagnostico())
        self.janela_inercia.clear()
        self.estado_var.set("TRAÇÃO EM NEUTRO — MEDINDO INÉRCIA")

    def _finalizar_ensaio(self, agora: float):
        tempo = agora-self.inicio_corte
        if self.modo == "RETA_AUTO":
            ensaio = self.caderno.adicionar_reta(
                self.ganho_atual, self.erros_rumo, self.distancia_m)
        elif self.modo == "PARADA":
            ensaio = self.caderno.adicionar_parada(
                self.pulsos_corte, self.pulsos_atuais, tempo,
                self.velocidade_corte, self.distancia_m)
        else:
            lado = "ESQUERDA" if self.modo == "CURVA_ESQ" else "DIREITA"
            ensaio = self.caderno.adicionar_curva(
                lado, self.angulo_graus, self.angulo_corte, self.giro_atual, tempo)
        self._registrar_ensaio(ensaio)
        self._evento("ensaio_finalizado", resultado=asdict(ensaio),
                     duracao_total_s=agora-self.inicio_ensaio,
                     **self._snapshot_diagnostico())
        self._adaptar_corte(ensaio)
        self.executando = False; self.fase = "RESULTADO"
        if not self._salvar_ajustes_experimentais():
            self.parar("FALHA AO SALVAR AJUSTES — sequência interrompida", erro=True)
            return
        self._atualizar_resultados()
        if self.sessao_automatica and self._selecionar_proxima_etapa():
            self._evento("proxima_etapa_agendada", proximo_modo=self.modo,
                         atraso_s=INTERVALO_ETAPAS_S)
            self.estado_var.set("ETAPA SALVA — PROXIMO ENSAIO EM 3 s")
            token = self.geracao
            self.job_transicao = self.root.after(
                int(INTERVALO_ETAPAS_S*1000), lambda: self._armar_proxima_automatica(token))
        else:
            try:
                self.controller.stop_traction_pwm()
            except Exception as exc:
                self._excecao("full_off_final_falhou", exc,
                              **self._snapshot_diagnostico())
                self.parar(f"FALHA AO DESLIGAR TRAÇÃO: {exc}", erro=True)
                return
            self.sessao_automatica = False
            self.sessao_concluida = True
            self.estado_var.set("CALIBRACAO AUTOMATICA CONCLUIDA")
            self._evento("sequencia_concluida", payload=self.caderno.payload(aprovado=False))
            self.iniciar_btn.config(text="SEGURE 2 s PARA CALIBRAR", bg="#159447")
            self._salvar_proposta_automatica()
            self._atualizar_habilitacao()

    def _salvar_proposta_automatica(self):
        try:
            payload = self.caderno.payload(
                aprovado=False,
                observacao=("Gerado automaticamente com BNO+Hall e "
                            "proximidade por LiDAR; D435i telemetria; ainda nao promovido."))
            historico = salvar_versionado(self.config_path, payload)
            self._evento("proposta_salva", config=self.config_path,
                         historico=historico, status=payload.get("status"))
            self.resultado_var.set(self.resultado_var.get()+f" | SALVO: {historico.name}")
        except Exception as exc:
            self._excecao("proposta_salvamento_falhou", exc)
            self.estado_var.set(f"CALIBROU, MAS NAO SALVOU: {exc}")

    def _adaptar_corte(self, ensaio):
        if self.modo == "PARADA":
            self.parametros_aprendidos.add('parada')
            meta = math.ceil(self.distancia_m*1000/MM_POR_PULSO)
            self.corte_reta_pulsos = proximo_corte_reta(
                self.corte_reta_pulsos, ensaio.pulsos_finais, meta)
        elif self.modo in ("CURVA_ESQ", "CURVA_DIR"):
            lado = "ESQUERDA" if self.modo == "CURVA_ESQ" else "DIREITA"
            self.parametros_aprendidos.add(f'curva_{lado}')
            self.corte_curva[lado] = proximo_corte_curva(
                self.corte_curva[lado], ensaio.angulo_final_graus, self.angulo_graus)

    def _parada_pendente(self) -> bool:
        meta = math.ceil(self.distancia_m*1000/MM_POR_PULSO)
        finais = [e.pulsos_finais for e in self.caderno.paradas]
        return (len(finais) < REPETICOES_MINIMAS or
                (not convergiu(finais, meta, TOLERANCIA_PARADA_PULSOS)
                 and len(finais) < MAX_ENSAIOS_ADAPTATIVOS))

    def _curvas_pendentes(self) -> list[tuple[str, str]]:
        pendentes = []
        for modo, lado in (("CURVA_ESQ", "ESQUERDA"),
                           ("CURVA_DIR", "DIREITA")):
            finais_curva = [e.angulo_final_graus for e in self.caderno.curvas
                            if e.lado == lado and e.alvo_graus == self.angulo_graus]
            if (len(finais_curva) < REPETICOES_MINIMAS or
                    (not convergiu(finais_curva, self.angulo_graus,
                                   TOLERANCIA_CURVA_GRAUS)
                     and len(finais_curva) < MAX_ENSAIOS_ADAPTATIVOS)):
                pendentes.append((modo, lado))
        return pendentes

    def _proxima_reta(self) -> str | None:
        if self.caderno.proximo_ganho() is not None:
            return "RETA_AUTO"
        if self._parada_pendente():
            return "PARADA"
        return None

    def _selecionar_proxima_etapa(self) -> bool:
        """Alterna trecho reto e curva; espaco e confirmado antes de cada etapa.

        As curvas de reposicionamento tambem sao amostras validas. Quando as
        retas terminam, apenas repeticoes angulares ainda pendentes podem ficar
        consecutivas; nunca se cria movimento oculto sem medicao.
        """
        modo_concluido = self.modo
        proxima_reta = self._proxima_reta()
        curvas_pendentes = self._curvas_pendentes()

        if modo_concluido in ("RETA_AUTO", "PARADA"):
            if proxima_reta is not None:
                indice = len(self.caderno.retas) + len(self.caderno.paradas) - 1
                lado_desejado = lado_curva_compacta(indice)
                modo_desejado = ("CURVA_ESQ" if lado_desejado == "ESQUERDA"
                                  else "CURVA_DIR")
                # O giro mantem o circuito compacto e simultaneamente alimenta
                # a calibracao angular, mesmo se esse lado ja tiver convergido.
                self.modo = modo_desejado
                return True
            if curvas_pendentes:
                self.modo = curvas_pendentes[0][0]
                return True
            return False

        if proxima_reta is not None:
            self.modo = proxima_reta
            return True
        if curvas_pendentes:
            self.modo = curvas_pendentes[0][0]
            return True
        return False

    def _armar_proxima_automatica(self, token=None):
        if (not self.sessao_automatica or self.fechando
                or (token is not None and token != self.geracao)
                or getattr(self, "_falha_start_pendente", False)
                or getattr(self, "retomada_pendente", None)):
            return
        self.job_transicao = None
        try:
            if hasattr(self,'perfil_movimento') and hasattr(self,'config_path'):
                if carregar_perfil(self.config_path.parent).revisao!=self.perfil_movimento.revisao:
                    raise RuntimeError('Perfil mudou; zere a serie antes de prosseguir')
            valores = self._amostra_bno(validar=False)
            pendentes = pendencias_calibracao_imu(valores)
            if pendentes:
                raise RuntimeError(
                    "BNO perdeu calibracao IMUPLUS: " + ",".join(pendentes))
            seguranca = self.supervisor.estado()
            if not self._sem_lidar_ativo() and (not seguranca.pronto or not seguranca.livre):
                raise RuntimeError(f"intertravamento: {seguranca.detalhe}")
            self.pulsos_confirmacao, perdidos = self._snapshot_hall()
            if perdidos: raise RuntimeError("Hall registra eventos perdidos")
            # A primeira etapa já armou o ESC. Nas transições, o neutro foi
            # mantido continuamente por _cortar(); rearmar aqui reproduziria o
            # transitório FULL OFF -> neutro que movimentou o carrinho.
            if not self.controller.armed or self.controller.arming:
                raise RuntimeError("ESC perdeu o estado armado entre etapas")
            self.neutro_enviado = True
            self._reiniciar_verificacao_movimento()
            self.imu_ready.reset(); self.armando = True
            self.soltou_em = time.monotonic(); self.geracao += 1
            token_largada = self.geracao
            self.espera_largada_s = APOS_SOLTAR_S
            self.preflight_area_pendente = self.preflight_area_iniciado = False
            self._atualizar_habilitacao()
            self.job_largada = self.root.after(
                int(APOS_SOLTAR_S*1000), lambda: self._largar(token_largada))
            self._evento("etapa_automatica_armada", espera_s=APOS_SOLTAR_S,
                         neutro_continuo=True, rearmamento_esc=False,
                         **self._snapshot_diagnostico())
        except Exception as exc:
            self._excecao("etapa_automatica_falhou", exc,
                          **self._snapshot_diagnostico())
            self.parar(f"SEQUENCIA ABORTADA: {exc}", erro=True)

    def _registrar_ensaio(self, ensaio):
        linha = {
            "timestamp": datetime.now().astimezone().isoformat(timespec="milliseconds"),
            "modo": self.modo, "alvo_distancia_m": self.distancia_m,
            "alvo_angulo_graus": self.angulo_graus,
            "resultado": asdict(ensaio),
            "nota": "Hall+BNO internos; não valida metros reais, lateral ou raio",
        }
        try:
            with self.log_path.open("a", encoding="utf-8") as arquivo:
                arquivo.write(json.dumps(linha, ensure_ascii=False)+"\n")
                arquivo.flush(); os.fsync(arquivo.fileno())
        except Exception as exc:
            self._excecao("ensaio_log_texto_falhou", exc, ensaio=linha)
            self.resultado_var.set(f"Ensaio calculado, mas log falhou: {exc}")

    def _inercia_estavel(self, agora: float, coordenada: float, pulsos: int) -> bool:
        """Exige uma janela inteira sem pulsos e com amplitude angular <= 1 grau."""
        return inercia_estavel(self.janela_inercia,agora,coordenada,pulsos,ESTAVEL_S)

    def _tick_execucao(self, valores, agora: float, pulsos: int):
        heading = float(valores[0])
        if pulsos != self.pulsos_atuais:
            self.pulsos_atuais = pulsos; self.ultimo_pulso = agora
        self.velocimetro.atualizar(self.pulsos_atuais, agora)
        if self.modo in ("RETA_AUTO", "PARADA"):
            erro, pulso = self.rumo.update(heading, agora)
            if self.fase == "EXECUTANDO":
                self.erros_rumo.append(erro)
                if getattr(self.controller, "steering_us", None) != pulso:
                    self.controller._write_steering(pulso)
            meta = math.ceil(self.distancia_m*1000/MM_POR_PULSO)
            antecipacao = self.corte_reta_pulsos
            corte = max(1, meta-antecipacao)
            self.telemetria_var.set(
                ("SEM LiDAR | " if self._sem_lidar_ativo() else "") +
                f"Hall {self.pulsos_atuais}/{meta}p | erro {erro:+.1f}° | "
                f"{Velocimetro.texto(self.velocimetro.velocidade_m_s, casas=2)}")
            if self.fase == "EXECUTANDO" and self.pulsos_atuais >= corte:
                self._cortar(agora)
        else:
            self.giro_atual = self.rastreador.atualizar(heading)
            if self.giro_atual < -10:
                raise RuntimeError("BNO detectou giro no sentido oposto")
            lado = "ESQUERDA" if self.modo == "CURVA_ESQ" else "DIREITA"
            corte = max(1.0, self.angulo_graus-self.corte_curva[lado])
            self.telemetria_var.set(
                ("SEM LiDAR | " if self._sem_lidar_ativo() else "") +
                f"Giro {self.giro_atual:+.1f}/{self.angulo_graus}° | Hall {self.pulsos_atuais}p")
            if self.fase == "EXECUTANDO" and self.giro_atual >= corte:
                self._cortar(agora)
        self.ultimo_heading = heading

        if self.fase == "INERCIA":
            tempo_corte = agora-self.inicio_corte
            coordenada = erro if self.modo in ("RETA_AUTO", "PARADA") else self.giro_atual
            estavel = self._inercia_estavel(agora, coordenada, self.pulsos_atuais)
            if tempo_corte >= OBSERVACAO_MINIMA_S and estavel:
                self._finalizar_ensaio(agora); return
            if tempo_corte >= OBSERVACAO_MAXIMA_S:
                self._evento("ensaio_descartado", nivel="AVISO",
                             motivo="carrinho_nao_estabilizou",
                             tempo_desde_corte_s=tempo_corte,
                             **self._snapshot_diagnostico())
                self.parar("ENSAIO DESCARTADO — O CARRINHO NÃO ESTABILIZOU", erro=False)
                return
        elif agora-self.ultimo_reenvio >= REENVIO_S:
            comando = {"RETA_AUTO": "FRENTE", "PARADA": "FRENTE",
                       "CURVA_ESQ": "FRENTE_ESQUERDA", "CURVA_DIR": "FRENTE_DIREITA"}[self.modo]
            self.controller.apply_command(comando, agora,
                                          invert_traction=False, invert_steering=False)
            self.ultimo_reenvio = agora

    def _tick(self):
        if self.fechando: return
        try:
            valores = self._amostra_bno(validar=self.executando); agora = time.monotonic()
            if self.som_calibracao is not None:
                self.som_calibracao.observe(self.ultima_calibracao, mode="imuplus")
            if self.guia_calibracao is not None:
                self.guia_calibracao.update(
                    self.ultima_calibracao, self.ultima_orientacao)
            pulsos_total, perdidos = self._snapshot_hall()
            if getattr(self.edge_source, "error", None):
                raise RuntimeError(self.edge_source.error)
            if self.executando:
                seguranca = self.supervisor.estado(agora)
                if not self._sem_lidar_ativo() and (not seguranca.pronto or not seguranca.livre):
                    raise RuntimeError(f"INTERTRAVAMENTO: {seguranca.detalhe}")
                if perdidos != self.perdidos_base:
                    raise RuntimeError("Hall perdeu eventos durante o ensaio")
                pulsos = max(0, pulsos_total-self.pulsos_base)
                limite = self.perfil_movimento.valores['timeout_curva_s'] if "CURVA" in self.modo else TEMPO_RETA_MAX_S
                if agora-self.inicio_ensaio > limite:
                    raise RuntimeError("tempo máximo do ensaio excedido")
                if self.fase == "EXECUTANDO" and agora-self.ultimo_pulso > SEM_PULSO_S:
                    raise RuntimeError("Hall sem pulsos")
                self._tick_execucao(valores, agora, pulsos)
            else:
                self.imu_ready.observe(valores, self.bno_sample_time)
                if self.inicio_pressao is not None and self.valores_confirmacao is not None:
                    desvio_hold = desvio_pose_graus(self.valores_confirmacao, valores)
                    self._pico_pose_hold = max(getattr(self, "_pico_pose_hold", 0), desvio_hold)
                    if desvio_hold > MAX_DESVIO_HOLD_GRAUS and not self.pose_hold_excedida:
                        self.pose_hold_excedida = True
                        self._evento("start_pose_hold_excedida", nivel="AVISO",
                                     desvio_graus=round(desvio_hold, 3),
                                     limite_graus=MAX_DESVIO_HOLD_GRAUS)
                h, _p, _r, _sys, gyr, acc, _mag = valores
                pronto = "PRONTO" if self.imu_ready.ready else f"PARADO {self.imu_ready.elapsed:.1f}/{TEMPO_ESTABILIDADE_BNO_S:g}s"
                seg = self.supervisor.estado(agora) if self.supervisor else None
                lidar_txt = f"{seg.lidar_m:.2f}" if seg and seg.lidar_m is not None else "--"
                camera_txt = f"{seg.camera_m:.2f}" if seg and seg.camera_m is not None else "--"
                texto_seg = ("SEM LiDAR" if self._sem_lidar_ativo() else f"L {lidar_txt}") + f" C {camera_txt}m"
                self.telemetria_var.set(
                    f"BNO {h:5.1f}° G{gyr} A{acc} | {pronto} | Hall {pulsos_total}p | {texto_seg}")
                if self.armando:
                    if (self.preflight_area_pendente and not self.preflight_area_iniciado
                            and self.soltou_em is not None):
                        restante = max(0, math.ceil(
                            self.espera_largada_s-(agora-self.soltou_em)))
                        self.iniciar_btn.config(text=f"EVACUE A ÁREA — {restante} s")
                        self.estado_var.set("ARMADO EM NEUTRO — AFASTE-SE")
                    elif self.preflight_area_iniciado:
                        area = self.supervisor.estado_area(agora)
                        if area is not None:
                            self.estado_var.set(area.detalhe)
                    elif self.verificacao_movimento_iniciada:
                        espaco = self.supervisor.estado_movimento(agora)
                        if espaco is not None:
                            self.estado_var.set(f"ESPACO: L{espaco.livres} B{espaco.bloqueados} ?{espaco.desconhecidos}")
                    else:
                        self.estado_var.set("ARMADO EM NEUTRO — AGUARDE IMOBILIDADE")
                else:
                    if getattr(self, "retomada_pendente", None):
                        self.estado_var.set(f"PAUSADO — {nome_etapa(self.modo).upper()} — NOVO START")
                    else:
                        self.estado_var.set("PRONTO PARA ENSAIO" if self.imu_ready.ready
                                            else "AGUARDE BNO ESTÁVEL")
                    self._atualizar_habilitacao()
            if self._ultimo_erro_tick is not None:
                self._evento("leituras_recuperadas", erro_anterior=self._ultimo_erro_tick,
                             **self._snapshot_diagnostico())
                self._ultimo_erro_tick = None
        except Exception as exc:
            erro_atual = f"{type(exc).__name__}: {exc}"
            if erro_atual != self._ultimo_erro_tick:
                self._ultimo_erro_tick = erro_atual
                self._excecao("tick_falhou", exc, **self._snapshot_diagnostico())
            if self.executando or self.armando:
                self.parar(f"ERRO: {exc}", erro=True)
            else:
                self.imu_ready.reset(reason=str(exc)); self.estado_var.set(f"AGUARDE: {exc}")
                self.iniciar_btn.config(state="disabled")
        finally:
            if not self.fechando: self.root.after(PERIODO_MS, self._tick)

    def _aprovar_salvar(self):
        try:
            payload = self.caderno.payload(aprovado=True,
                observacao="Aprovação local no display; parâmetros ainda exigem validação física.")
            historico = salvar_versionado(self.config_path, payload)
            self._evento("calibracao_aprovada_salva", status=payload.get("status"),
                         config=self.config_path, historico=historico)
            self.estado_var.set("RECOMENDAÇÕES APROVADAS E SALVAS")
            messagebox.showinfo("Calibração salva",
                                f"Status: {payload['status']}\n"
                                f"Arquivo atual:\n{self.config_path}\n"
                                f"Histórico:\n{historico}\n\n"
                                "Os programas de percurso NÃO foram alterados automaticamente.")
        except Exception as exc:
            self._excecao("calibracao_aprovacao_falhou", exc)
            messagebox.showerror("Falha ao salvar", str(exc))

    def _zerar_sessao(self):
        if self.executando or self.armando: return
        if not messagebox.askyesno("Zerar sessão", "Descartar os ensaios desta sessão?\n"
                                  "Os cortes experimentais aprendidos serão mantidos."):
            return
        self.caderno = CadernoCalibracao()
        self.sessao_concluida = False
        self.retomada_pendente = None
        self.geracao += 1
        if self.automatico.get():
            self.modo = "RETA_AUTO"
            self._atualizar_alvo()
        self.iniciar_btn.config(text="SEGURE 2 s PARA CALIBRAR")
        self.estado_var.set("SESSÃO ZERADA")
        self._evento("sessao_ensaios_zerada", cortes_mantidos=True,
                     corte_reta_pulsos=self.corte_reta_pulsos, corte_curva=self.corte_curva)
        self._atualizar_resultados(); self._atualizar_habilitacao()

    def _abrir_falha_start(self, texto, evidencia=None):
        if self.fechando or not getattr(self, "_falha_start_pendente", False):
            return
        janela = tk.Toplevel(self.root)
        self._janela_falha_start = janela
        janela.title("START não realizado")
        janela.geometry("853x480+0+0")
        janela.transient(self.root)
        janela.protocol("WM_DELETE_WINDOW", lambda: None)
        janela.bind("<Escape>", lambda _e: "break")
        titulo = "CALIBRAÇÃO PAUSADA" if getattr(self, "retomada_pendente", None) else "START NÃO REALIZADO"
        tk.Label(janela, text=titulo, font=("Arial", 18, "bold"),
                 fg="#b00020").pack(pady=8)
        rodape = tk.Frame(janela)
        rodape.pack(side="bottom", fill="x")
        area = tk.Frame(janela)
        area.pack(fill="both", expand=True, padx=12)
        desenhar_lidar(area, evidencia)
        barra = tk.Scrollbar(area)
        barra.pack(side="right", fill="y")
        mensagem = tk.Text(area, wrap="word", font=("Arial", 14),
                           yscrollcommand=barra.set, padx=8, pady=8)
        mensagem.insert("1.0", texto)
        mensagem.config(state="disabled")
        mensagem.pack(fill="both", expand=True)
        barra.config(command=mensagem.yview)
        def confirmar():
            if self.fechando:
                return
            janela.grab_release()
            janela.destroy()
            self._janela_falha_start = None
            self._falha_start_pendente = False
            self._evento("falha_start_confirmada_ok")
            if getattr(self, "retomada_pendente", None):
                self.estado_var.set(f"PAUSADO — {nome_etapa(self.modo).upper()} — NOVO START")
            self._atualizar_habilitacao()
        tk.Button(rodape, text="OK", font=("Arial", 18, "bold"),
                  height=2, command=confirmar).pack(fill="x", padx=12, pady=8)
        calibracao = getattr(self, "ultima_calibracao", None)
        pendentes = ([] if calibracao is None else
                     [nome for nome, valor in (("GYR", calibracao.gyro),
                                                ("ACC", calibracao.accel)) if valor != 3])
        if pendentes:
            def confirmar_e_calibrar():
                confirmar()
                if not self.fechando:
                    self._abrir_guia_calibracao(pendentes)
            tk.Button(rodape, text="OK e abrir calibração BNO", font=("Arial", 14),
                      command=confirmar_e_calibrar).pack(fill="x", padx=12, pady=(0, 8))
        excluir_widget_do_gesto_saida(janela)
        def capturar(_evento=None):
            if janela.winfo_exists() and janela.winfo_viewable():
                janela.grab_set()
        janela.bind("<Map>", capturar, add="+")
        janela.lift()
        self._evento("falha_start_janela_aberta", mensagem=texto)

    def parar(self, motivo="PARADO", erro=False):
        pausa_auto = (not getattr(self, "fechando", False) and self.sessao_automatica
                      and not self.sessao_diagnostico_start and not self.sessao_concluida)
        if pausa_auto:
            self.retomada_pendente = dict(
                modo=self.modo, distancia_m=self.distancia_m, angulo_graus=self.angulo_graus,
                retas=len(self.caderno.retas), paradas=len(self.caderno.paradas),
                curvas_esq=sum(e.lado == "ESQUERDA" for e in self.caderno.curvas),
                curvas_dir=sum(e.lado == "DIREITA" for e in self.caderno.curvas))
            self._evento("sequencia_pausada", etapa=self.retomada_pendente,
                         ensaio_incompleto_descartado=bool(self.executando))
        falha_start = (not getattr(self, "fechando", False)
                       and (pausa_auto or (not self.executando and
                            (self.armando or getattr(self, "_start_solicitado", False)))))
        evidencia = self._snapshot_diagnostico() if falha_start else None
        if falha_start:
            self._falha_start_pendente = True
        self._start_solicitado = False
        self._evento("parada_solicitada", nivel="ERRO" if erro else "INFO",
                     motivo=motivo, **self._snapshot_diagnostico())
        self.geracao += 1
        for nome in ("job_pressao", "job_largada", "job_transicao"):
            job = getattr(self, nome, None)
            if job is not None:
                try: self.root.after_cancel(job)
                except Exception: pass
                setattr(self, nome, None)
        # Toque curto/cancelado antes de armar não pode emitir nem mesmo neutro.
        # Emergência sempre força a tentativa de neutro+FULL OFF.
        diagnostico_nao_armado = (
            bool(getattr(self, "sessao_diagnostico_start", False))
            and not self.neutro_enviado and not self.executando)
        sem_pwm = (diagnostico_nao_armado
                   or (not erro and not self.neutro_enviado and not self.executando))
        self.armando = self.executando = self.sessao_automatica = False
        self.sessao_ignora_preflight = False
        self.sessao_diagnostico_start = False
        self.inicio_pressao = self.soltou_em = None
        self.preflight_area_pendente = self.preflight_area_iniciado = False
        if self.supervisor is not None:
            self.supervisor.cancelar_verificacao_area()
        self._reiniciar_verificacao_movimento()
        self.pulsos_confirmacao = None
        self.valores_confirmacao = None
        self.pose_hold_excedida = False
        self.fase = "ERRO" if erro else "PRONTO"; self.neutro_enviado = False
        if self.controller is not None and not sem_pwm:
            try: self.controller.stop_traction_pwm()
            except Exception as exc:
                self._excecao("parada_pwm_falhou", exc, motivo_original=motivo)
                motivo = f"{motivo}; falha de saída: {exc}"; erro = True
        self.imu_ready.reset()
        try:
            if self.root.winfo_exists():
                self.iniciar_btn.config(text="SEGURE 2 s PARA CALIBRAR", bg="#159447",
                                        state="disabled")
                self.estado_var.set(motivo)
                self._atualizar_habilitacao()
        except tk.TclError as exc:
            self._excecao("interface_indisponivel_durante_parada", exc, motivo=motivo)
        self._evento("parada_concluida", nivel="ERRO" if erro else "INFO",
                     motivo=motivo, sem_pwm=sem_pwm)
        if falha_start:
            texto = explicar_start(motivo, evidencia)
            self._evento("falha_start_diagnostico", motivo=motivo, evidencia=evidencia)
            self.root.after_idle(lambda: self._abrir_falha_start(texto, evidencia))

    def fechar(self):
        if self.fechando: return
        self._evento("fechamento_solicitado", **self._snapshot_diagnostico())
        self.fechando = True; self.parar("ENCERRANDO")
        janela = getattr(self, "_janela_falha_start", None)
        if janela is not None:
            try: janela.destroy()
            except tk.TclError: pass
        if self.bno_sampler is not None:
            try: self.bno_sampler.close()
            except Exception: pass
        if self.guia_calibracao is not None:
            try: self.guia_calibracao.close()
            except Exception: pass
        if self.som_calibracao is not None:
            try: self.som_calibracao.close()
            except Exception: pass
        if self.supervisor is not None:
            try: self.supervisor.fechar()
            except Exception: pass
        for objeto in (self.edge_source, self.bno, self.pca, self.i2c):
            if objeto is None: continue
            for nome in ("close", "deinit", "release"):
                funcao = getattr(objeto, nome, None)
                if callable(funcao):
                    try: funcao()
                    except Exception: pass
                    break
        if self.lock is not None:
            try: os.close(self.lock)
            except OSError: pass
        try: self.root.destroy()
        except tk.TclError: pass
        self._evento("aplicacao_encerrada")


def self_test() -> int:
    from _autocalibracao_eventos import autoteste as autoteste_eventos
    from _autocalibracao_movimento import (
        convergiu, proximo_corte_curva, proximo_corte_reta)
    assert EVACUACAO_INICIAL_S == 5.0
    assert APOS_SOLTAR_S == 3.0
    assert LARGADA_ESTABILIDADE_EXTRA_S == 2.0
    with tempfile.TemporaryDirectory(prefix="autocal-eventos-") as pasta:
        autoteste_eventos(Path(pasta) / "eventos.jsonl")
    caderno = CadernoCalibracao()
    for ganho, erros in ((4, [0, 2, 1, 2]), (4, [0, 2, 1, 2]),
                         (6, [0, 1, .5, 1]), (6, [0, 1, .5, 1]),
                         (8, [1, -1, 1, -1]), (8, [1, -1, 1, -1])):
        caderno.adicionar_reta(ganho, erros)
    assert caderno.recomendar_ganho()["ganho_us_grau"] == 6
    for valor in (21, 22, 23): caderno.adicionar_parada(30, 30+valor, 1.5, .5)
    assert caderno.recomendar_parada()["pulsos"] == 23
    for final in (90, 91, 92): caderno.adicionar_curva("ESQUERDA", 90, 82, final, 1.5)
    assert caderno.recomendar_curva("ESQUERDA", 90)["graus"] == 10
    assert proximo_corte_reta(22, 287, 282) == 27
    assert proximo_corte_reta(22, 280, 282) == 22
    assert proximo_corte_curva(8, 96, 90) == 14
    assert proximo_corte_curva(8, 92, 90) == 8
    assert convergiu([88, 91], 90, 3)
    assert not convergiu([80, 91], 90, 3)
    assert pendencias_calibracao_imu((0, 0, 0, 0, 3, 3, 0)) == []
    assert pendencias_calibracao_imu((0, 0, 0, 0, 2, 3, 0)) == ["GYR"]
    assert pendencias_calibracao_imu((0, 0, 0, 0, 3, 0, 0)) == ["ACC"]
    assert pendencias_calibracao_imu((0, 0, 0, 0, 0, 0, 0)) == ["GYR", "ACC"]
    assert desvio_pose_graus((359, 1, -179), (1, 2, 179)) == 2
    assert desvio_pose_graus((10, 20, 30), (13, 18, 31)) == 3
    class EstadoFalso:
        def __init__(self): self.valor = ""
        def set(self, valor): self.valor = valor
    app = Aplicacao.__new__(Aplicacao)
    app.estado_var = EstadoFalso()
    abriu = []
    app._abrir_guia_calibracao = lambda itens: abriu.append(list(itens))
    perguntar_original = messagebox.askyesno
    try:
        messagebox.askyesno = lambda *_args, **_kwargs: True
        assert not app._confirmar_calibracao_para_start((0, 0, 0, 0, 3, 0, 0))
        assert abriu == [["ACC"]]
        assert "GYR 3/3 ACC 0/3" in app.estado_var.valor
        assert app._confirmar_calibracao_para_start((0, 0, 0, 0, 3, 3, 0))
    finally:
        messagebox.askyesno = perguntar_original
    print("AUTOCALIBRACAO OK: cálculos puros; nenhum GPIO/I2C/PWM acessado")
    return 0


def mostrar_instrucoes() -> bool | None:
    try: janela = tk.Tk()
    except tk.TclError: return None
    configurar_janela_touch(janela); janela.title("Autocalibração — instruções")
    resposta = {"ok": False}
    corpo = criar_area_rolavel(janela)
    texto = (
        "CALIBRAÇÃO COMPLETA AUTOMÁTICA SUPERVISIONADA\n\n"
        "Prepare previamente uma área plana e livre. O programa não pede confirmação de área. "
        "O operador deve permanecer presente e com acesso à parada física.\n\n"
        f"BNO: tolerancias angulares ampliadas em 100% para vibracao: estabilidade "
        f"{TOLERANCIA_ESTABILIDADE_BNO_GRAUS:g} graus por {TEMPO_ESTABILIDADE_BNO_S:g} s, gesto START "
        f"{MAX_DESVIO_HOLD_GRAUS:g} graus e pose durante verificacao de espaco "
        f"{MAX_DESVIO_ESPACO_GRAUS:g} graus. Calibracao GYR/ACC3 e leitura recente permanecem obrigatorias.\n\n"
        "PAUSA: OK fecha o aviso. Reposicione e use novo START para retomar a etapa pendente; "
        "ensaios concluidos e ajustes sao mantidos enquanto este aplicativo estiver aberto. "
        "Ensaio interrompido e refeito do inicio; ZERAR descarta a serie.\n\n"
        "ROTEIRO: alterna cada trecho reto de 1 m com uma curva de 90°. "
        "O tamanho necessario depende do envelope de cada etapa; 5x5 m nao e garantia de espaco. "
        "AUTO RETA executa 6 ensaios (ganhos 4, 6 e 8 µs/°, duas vezes cada) e escolhe o menor "
        "erro de heading sem oscilação. Não mede desvio lateral.\n\n"
        "PARADA: varia automaticamente a antecipação do corte e compara o Hall final com a meta. "
        "Hall não detecta derrapagem nem comprova metros reais.\n\n"
        "CURVAS: varia o corte separadamente para esquerda/direita até aproximar o ângulo BNO da meta. "
        "O BNO não mede o raio da trajetória.\n\n"
        f"SEGURANÇA: apos os 5 s de evacuacao, o LiDAR observa por ate 6 s os {SETORES_AREA} setores de {360 // SETORES_AREA} graus "
        f"e so libera com evidencia repetida de {RAIO_AREA_TEXTO} m livres em todos. Setor bloqueado ou sem retorno "
        "suficiente cancela sem movimento. O LiDAR 2D nao enxerga objetos fora do plano do laser. "
        "Somente o LiDAR 360° determina o bloqueio por proximidade. "
        "A D435i frontal continua medindo profundidade como telemetria, sem bloquear a sessao. "
        f"Obstáculo LiDAR a {LIMITE_OBSTACULO_M*100:g} cm, LiDAR atrasado, perda Hall, salto/falha BNO ou timeout abortam a sessão.\n\n"
        "ANTES DE CADA MOVIMENTO: nova verificacao obrigatoria do espaco por LiDAR, "
        "inclusive entre retas e curvas, quando RODAR SEM LiDAR estiver desmarcado. "
        f"Reta/parada: alcance exigido limitado a {LIMITE_ESPACO_RETA_M:.2f} m do LiDAR. "
        "Sem direcao frontal confirmada, exige esse raio livre em360graus; nao reserva todo o corredor futuro. "
        f"Curva: verifica somente o entorno imediato de {RAIO_VERIFICACAO_CURVA_M:.2f} m; nao reserva o arco futuro. "
        "Curvas sem limite de distancia percorrida: o BNO determina o corte angular, "
        f"com antecipacao aprendida e medicao da inercia. Prazo da curva segue o perfil comum (padrao {TEMPO_CURVA_MAX_S:g} s). "
        "Falta de retorno/cobertura ou geometria invalida bloqueia. "
        "As margens sao iniciais e ainda exigem validacao fisica de parada.\n\n"
        f"OPÇÃO PULAR PREFLIGHT {RAIO_AREA_TEXTO} m: pula somente a varredura inicial dos {SETORES_AREA} setores. "
        f"O LiDAR continua obrigatorio durante todo o movimento e a parada crítica LiDAR a {LIMITE_OBSTACULO_M*100:g} cm "
        "continua obrigatória. A verificacao de espaco antes de cada movimento NAO pode ser pulada. "
        "A opção começa desmarcada a cada abertura e fica registrada no log.\n\n"
        "TESTAR START SEM MOVER: para locais sem área livre, valida o botão, BNO, Hall, sensores, "
        "evacuação e o ponto de largada. Não arma nem envia PWM, não move o carrinho e não gera "
        "calibração nem aprova o espaco para movimento real. O resultado LARGADA SIMULADA fica registrado no log.\n\n"
        "FLUXO: mantenha CALIBRAÇÃO COMPLETA AUTOMÁTICA marcada, segure INICIAR por 2 s, solte e "
        "afaste-se. A evacuacao inicial dura 5 s; depois o programa encadeia AUTO RETA, PARADA "
        "e CURVAS sem novas confirmações.\n\n"
        "AJUSTES ENTRE SESSÕES: os cortes aprendidos em ensaios concluídos são salvos "
        "como experimentais e recuperados nas próximas aberturas com a mesma distância e ângulo. "
        "ZERAR SESSÃO descarta as amostras atuais, mas mantém esses cortes.\n\n"
        "Resultados validos sao compartilhados com os programas de movimento ao abri-los; "
        "a origem experimental/aprovada fica registrada. APROVAR E SALVAR cria CALIBRACAO_MOVIMENTO.json. "
        "Emergência sempre solicita neutro e FULL OFF; "
        "isso não comprova frenagem mecânica. Mantenha corte físico de potência acessível."
    )
    tk.Label(corpo, text=texto, justify="left", anchor="nw", wraplength=760,
             padx=18, pady=16, font=("Sans", 14)).pack(fill="both", expand=True)
    botoes = tk.Frame(janela); botoes.pack(fill="x", padx=18, pady=(4, 9))
    def continuar(): resposta["ok"] = True; janela.destroy()
    tk.Button(botoes, text="ENTENDI — ABRIR AUTOCALIBRAÇÃO", font=("Sans", 16, "bold"),
              bg="#1976d2", fg="white", command=continuar).pack(fill="x")
    janela.protocol("WM_DELETE_WINDOW", janela.destroy); janela.mainloop()
    return resposta["ok"]


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--self-test", action="store_true")
    args = parser.parse_args()
    if args.self_test: return self_test()
    decisao = mostrar_instrucoes()
    if decisao is not True:
        print("Autocalibração cancelada; nenhum hardware foi acessado."); return 0
    root = tk.Tk(); app = Aplicacao(root)
    signal.signal(signal.SIGTERM, lambda *_: root.after(0, app.fechar))
    try: root.mainloop()
    finally:
        if not app.fechando: app.fechar()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
