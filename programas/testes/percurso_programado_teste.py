#!/usr/bin/env python3
"""Configura vinte cartões ou percurso TXT por direção e distância Hall."""
from __future__ import annotations

if __name__ == "__main__":
    import sys as _sys_sim
    if any(a in ("-simulacao", "--simulacao", "--simular") for a in _sys_sim.argv[1:]):
        from _simulacao_local import preparar_execucao
        preparar_execucao(__file__)


import argparse
from datetime import datetime
import json
import hashlib
import math
import os
from pathlib import Path
import signal
import time
import tkinter as tk
from tkinter import messagebox, ttk, filedialog
from types import SimpleNamespace

from _display_ui import (
    configurar_janela_touch, criar_area_operacional, criar_area_rolavel,
    excluir_widget_do_gesto_saida,
)
from _percurso_programado import (
    COMANDOS, DIRECOES, ROTULOS, SETAS, TOLERANCIA_GRAUS, Etapa,
    PlanoPercurso, RastreadorGiro, limites, normalizar_etapas, ler_percurso_texto, RETAS, MAX_ETAPAS_MANUAIS,
)
from _percurso_rumo import BnoSampler, HeadingHold, validate_bno
from _calibracao_compartilhada import carregar_calibracao, registrar_uso
from _perfil_movimento import carregar_perfil, publicar_parametros, observar_perfil, aplicar_controller, chave_curva
from _curva_comum import inercia_estavel, OBSERVACAO_MINIMA_S, OBSERVACAO_MAXIMA_S, TOLERANCIA_GRAUS
from collections import deque

MM_POR_PULSO = 17.756828042029266
PARADA_ANTES_PULSOS = 22
PARADA_ANTES_GRAUS = 8
TEMPO_APOS_CORTE_S = 0.1
TEMPO_LIMITE_APOS_CORTE_S = 3.0
TOLERANCIA_RETA_PULSOS = 2
PERIODO_MS = 50
REENVIO_S = 0.25
SEM_PULSO_S = 5.0
TEMPO_MAXIMO_S = 180.0
TEMPO_MAX_CURVA_S = 12.0
MARGEM_SENTIDO_OPPOSTO_GRAUS = 10.0
HOLD_S = 2.0
APOS_SOLTAR_S = 3.0
LOG = Path(__file__).resolve().with_name("PERCURSOS_PROGRAMADOS.txt")
CONFIG = Path(__file__).resolve().with_name("PERCURSO_PROGRAMADO_CONFIG.json")
CONFIG_SCHEMA = 3
ETAPAS_POR_PAGINA = 10
COLUNAS_CARTOES = 5
VELOCIDADE_MIN_US = 1598
VELOCIDADE_MAX_US = 1750
VELOCIDADE_PASSO_US = 5


def validar_slots(slots):
    if not isinstance(slots, list) or len(slots) not in (6, MAX_ETAPAS_MANUAIS):
        raise ValueError(f"configuração deve conter {MAX_ETAPAS_MANUAIS} etapas (ou 6 antigas)")
    resultado = []
    for indice, item in enumerate(slots, 1):
        if not isinstance(item, dict):
            raise ValueError(f"etapa {indice} inválida")
        direcao = item.get("direcao")
        valor = item.get("valor")
        if direcao == "VAZIO":
            resultado.append(("VAZIO", 1))
            continue
        etapa = Etapa(direcao, valor).validar()
        resultado.append((etapa.direcao, etapa.valor))
    return resultado + [('VAZIO',1)] * (MAX_ETAPAS_MANUAIS-len(resultado))


def _ler_payload(caminho: Path):
    if not caminho.exists():
        return None
    payload = json.loads(caminho.read_text(encoding="utf-8"))
    if not isinstance(payload, dict) or payload.get("schema") not in (1, 2, CONFIG_SCHEMA):
        raise ValueError("schema de configuração incompatível")
    if payload['schema'] == 1:
        # Validar na unidade antiga antes de converter, sem tocar no arquivo.
        for item in payload.get('etapas', []):
            if isinstance(item, dict) and item.get('direcao') == 'FRENTE':
                v = item.get('valor')
                if isinstance(v, bool) or not isinstance(v, int) or not 1 <= v <= 20:
                    raise ValueError('distância antiga inválida')
                item['valor'] = v * 100
        payload['schema'] = CONFIG_SCHEMA
    if not isinstance(payload.get('validar_tolerancia_reta', True), bool):
        raise ValueError('validar tolerância da reta deve ser booleano')
    if type(payload.get('aguardar_semaforo_verde',False)) is not bool:
        raise ValueError('aguardar semáforo deve ser booleano')
    if type(payload.get('usar_stanley',False)) is not bool:raise ValueError('usar Stanley deve ser booleano')
    validar_opcao_arquivo(payload.get('arquivo'))
    return payload


def validar_opcao_arquivo(opcao=None):
    if opcao is None:
        return dict(usar=False, caminho='')
    if not isinstance(opcao, dict) or not isinstance(opcao.get('usar'), bool) or not isinstance(opcao.get('caminho'), str):
        raise ValueError('opção de arquivo inválida')
    return dict(usar=opcao['usar'], caminho=opcao['caminho'])


def carregar_configuracao(caminho: Path):
    payload = _ler_payload(caminho)
    return None if payload is None else validar_slots(payload.get("etapas"))


def carregar_ajustes(caminho: Path):
    payload = _ler_payload(caminho)
    ajustes = {} if payload is None else payload.get("ajustes", {})
    if not isinstance(ajustes, dict):
        raise ValueError("ajustes inválidos")
    reta = ajustes.get("antecipacao_reta_pulsos", PARADA_ANTES_PULSOS)
    curva = ajustes.get("antecipacao_curva_graus", PARADA_ANTES_GRAUS)
    if isinstance(reta, bool) or not isinstance(reta, int) or not 0 <= reta <= 50:
        raise ValueError("antecipação da reta deve estar entre 0 e 50 pulsos")
    if isinstance(curva, bool) or not isinstance(curva, int) or not 3 <= curva <= 30:
        raise ValueError("antecipação da curva deve estar entre 3 e 30 graus")
    return reta, curva


def salvar_configuracao(caminho: Path, slots, ajustes=None, velocidade_us=VELOCIDADE_MIN_US, validar_tolerancia_reta=True, arquivo=None, aguardar_semaforo_verde=False, usar_stanley=False):
    if type(usar_stanley) is not bool:raise ValueError("usar Stanley deve ser booleano")
    if type(aguardar_semaforo_verde) is not bool:raise ValueError('aguardar semáforo deve ser booleano')
    if not isinstance(validar_tolerancia_reta, bool):
        raise ValueError('validar tolerância da reta deve ser booleano')
    etapas = validar_slots(slots)
    payload = {
        "schema": CONFIG_SCHEMA,
        "velocidade_us": validar_velocidade(velocidade_us),
        "validar_tolerancia_reta": validar_tolerancia_reta,
        "arquivo": validar_opcao_arquivo(arquivo),
        "aguardar_semaforo_verde": aguardar_semaforo_verde,
        "usar_stanley": usar_stanley,
        "salvo_em": datetime.now().astimezone().isoformat(timespec="seconds"),
        "etapas": [dict(direcao=direcao, valor=valor) for direcao, valor in etapas],
        "ajustes": dict(ajustes or {
            "antecipacao_reta_pulsos": PARADA_ANTES_PULSOS,
            "antecipacao_curva_graus": PARADA_ANTES_GRAUS,
        }),
    }
    caminho.parent.mkdir(parents=True, exist_ok=True)
    temporario = caminho.with_name(caminho.name + ".tmp")
    try:
        with temporario.open("w", encoding="utf-8", newline="\n") as arquivo:
            json.dump(payload, arquivo, ensure_ascii=False, indent=2)
            arquivo.write("\n"); arquivo.flush(); os.fsync(arquivo.fileno())
        os.replace(temporario, caminho)
        try:
            descritor = os.open(caminho.parent, os.O_RDONLY | getattr(os, "O_DIRECTORY", 0))
            try: os.fsync(descritor)
            finally: os.close(descritor)
        except OSError:
            pass
    finally:
        if temporario.exists():
            try: temporario.unlink()
            except OSError: pass


def validar_velocidade(valor):
    if isinstance(valor, bool) or not isinstance(valor, int) or not VELOCIDADE_MIN_US <= valor <= VELOCIDADE_MAX_US:
        raise ValueError('velocidade fora da faixa 1598–1750 us')
    return valor


def controller_programado(pca):
    from Controle_BT_teste import VehicleController, TRACTION_FORWARD_US, TRACTION_CHANNEL, set_channel_pulse
    class ControllerProgramado(VehicleController):
        velocidade_us = VELOCIDADE_MIN_US

        def _write_traction(self, pulse_us):
            if pulse_us == TRACTION_FORWARD_US:
                pulse_us = validar_velocidade(self.velocidade_us)
                set_channel_pulse(self.pca, TRACTION_CHANNEL, pulse_us)
                self.traction_us = pulse_us
            else:
                super()._write_traction(pulse_us)
    return ControllerProgramado(pca, watchdog_seconds=1)


def argumentos_odometria():
    from odometria_teste import DEFAULT_GPIO, DEFAULT_EVENT_BUFFER_SIZE
    return SimpleNamespace(gpio=DEFAULT_GPIO, chip=None, offset=None,
                           debounce_ms=0.0, buffer_eventos=DEFAULT_EVENT_BUFFER_SIZE)


class CartaoEtapa(tk.Frame):
    CORES = {"VAZIO": "#455a64", "FRENTE": "#1976d2", "ESQUERDA": "#7b1fa2", "DIREITA": "#ef6c00"}

    def __init__(self, master, numero: int, alterou, direcao="VAZIO", valor=1):
        super().__init__(master, bg="#1d2a34", bd=2, relief="ridge", padx=2, pady=2)
        self.numero = numero
        self.alterou = alterou
        self.direcao = direcao
        self.valor_etapa = valor
        self.bloqueado = False
        self.grid_columnconfigure(0, weight=1)
        self.grid_rowconfigure(1, weight=1)
        self.titulo = tk.Label(self, text=f"ETAPA {numero}", font=("Sans", -11, "bold"),
                               fg="#c9d6df", bg="#1d2a34")
        self.titulo.grid(row=0, column=0, sticky="ew")
        self.botao_direcao = tk.Button(self, font=("Sans", -18, "bold"), height=1, padx=1,
                                       fg="white", command=self.ciclar)
        self.botao_direcao.grid(row=1, column=0, sticky="nsew", pady=2)
        ajuste = tk.Frame(self, bg="#1d2a34")
        ajuste.grid(row=2, column=0, sticky="ew")
        ajuste.grid_columnconfigure(1, weight=1)
        self.menos = tk.Button(ajuste, text="−", font=("Sans", -17, "bold"), width=2, padx=1,
                               command=lambda: self.ajustar(-1))
        self.menos.grid(row=0, column=0, sticky="nsew")
        self.distancia = tk.Label(ajuste, font=("Sans", -16, "bold"),
                                  fg="#ffd166", bg="#1d2a34")
        self.distancia.grid(row=0, column=1, sticky="nsew")
        self.mais = tk.Button(ajuste, text="+", font=("Sans", -17, "bold"), width=2, padx=1,
                              command=lambda: self.ajustar(1))
        self.mais.grid(row=0, column=2, sticky="nsew")
        self.atualizar()

    def ciclar(self):
        if self.bloqueado: return
        self.direcao = DIRECOES[(DIRECOES.index(self.direcao) + 1) % len(DIRECOES)]
        self.valor_etapa = 45 if self.direcao in ("ESQUERDA", "DIREITA") else 100
        self.atualizar(); self.alterou()

    def ajustar(self, delta):
        if self.bloqueado or self.direcao == "VAZIO":
            return
        minimo, maximo, passo, _ = limites(self.direcao)
        self.valor_etapa = max(minimo, min(maximo, self.valor_etapa + delta * passo))
        self.atualizar(); self.alterou()

    def atualizar(self, ativo=False):
        texto = f"{SETAS[self.direcao]}  {ROTULOS[self.direcao]}"
        self.botao_direcao.config(text=texto, bg=self.CORES[self.direcao])
        minimo, maximo, _, unidade = limites(self.direcao)
        self.distancia.config(
            text="--" if self.direcao == "VAZIO" else f"{self.valor_etapa}{unidade}")
        estado = "disabled" if self.bloqueado or self.direcao == "VAZIO" else "normal"
        self.menos.config(state=estado if self.valor_etapa > minimo else "disabled")
        self.mais.config(state=estado if self.valor_etapa < maximo else "disabled")
        self.config(highlightthickness=4 if ativo else 0,
                    highlightbackground="#69f0ae", highlightcolor="#69f0ae")

    def bloquear(self, bloqueado: bool):
        self.bloqueado = bloqueado
        estado = "disabled" if bloqueado else "normal"
        self.botao_direcao.config(state=estado)
        if bloqueado:
            self.menos.config(state="disabled"); self.mais.config(state="disabled")
        else:
            self.atualizar()

    def valor(self):
        return self.direcao, self.valor_etapa

    def definir(self, direcao, valor):
        if direcao != "VAZIO":
            Etapa(direcao, valor).validar()
        self.direcao = direcao
        self.valor_etapa = 1 if direcao == "VAZIO" else valor
        self.atualizar()


class Aplicacao:
    def __init__(self, root: tk.Tk, inicializar_hardware=True, config_path=CONFIG, calibracao_dir=None):
        self.root = root
        configurar_janela_touch(root)
        root.title("Percurso programado")
        root.configure(bg="#101820")
        self.conteudo = criar_area_operacional(root); self.conteudo.configure(bg="#101820")
        self.controller = self.pca = self.i2c = self.counter = self.edge_source = self.lock = None
        self.bno = self.bno_sampler = None
        self.executando = self.armando = self.fechando = False
        self.neutro_enviado = False
        self.inicio_pressao = self.soltou_em = self.inicio_execucao = None
        self.job_pressao = self.job_largada = None
        self.geracao = 0
        self.pulsos_inicio = self.pulsos_atuais = 0
        self.indice_ativo = 0
        self.plano = None
        self.ultimo_reenvio = self.ultimo_pulso = None
        self.pulsos_inicio_etapa = 0
        self.inicio_etapa = None
        self.rastreador_giro = None
        self.giro_atual = 0.0
        self.heading_zero = self.referencia_reta = None
        self.rumo_reta = None
        self.erro_rumo = self.correcao_pwm_us = 0.0
        self.corte_ativo = False
        self.corte_inicio = None
        self.antecipacao_reta_pulsos = PARADA_ANTES_PULSOS
        self.antecipacao_curva_graus = PARADA_ANTES_GRAUS
        self.calibracao_movimento = carregar_calibracao(calibracao_dir)
        self.perfil_dir=calibracao_dir
        self.ganho_auto_reta = self.calibracao_movimento.ganho(6.0)
        self.curvas_manuais = False
        self.config_path = Path(config_path)
        self.config_persistencia_ok = True
        self.config_erro = None
        self.velocidade_us = VELOCIDADE_MIN_US
        self.validar_tolerancia_reta_var = tk.BooleanVar(value=True)
        self.validar_tolerancia_reta_sessao = True
        self.stanley_var = tk.BooleanVar(value=False)
        self.stanley_sessao = False
        self.config_stanley = None
        self.aguardando_faixa = False
        self.semaforo_var = tk.BooleanVar(value=False)
        self.semaforo_sessao = False
        self.config_semaforo = None
        self.observador_semaforo = None
        self.aguardando_verde = False
        self.verde_confirmado_em = None
        self.confirmacao_verde = None
        self.usar_arquivo_var = tk.BooleanVar(value=False)
        self.caminho_arquivo = ''
        self.etapas_arquivo = []
        self.arquivo_sha256 = None
        self.arquivo_erro = None
        self.arquivo_sessao = None
        self.pagina_cartoes = 0
        self.indices_cartoes_sessao = None
        self.nome_arquivo_var = tk.StringVar(value='Nenhum arquivo selecionado')
        self.estado_var = tk.StringVar(value="CONFIGURE AS ETAPAS")
        self.previa_var = tk.StringVar()
        self.progresso_var = tk.StringVar(value="Aguardando configuração")
        self._montar()
        self._restaurar_configuracao()
        self._ajustes_locais = dict(antecipacao_reta_pulsos=self.antecipacao_reta_pulsos,
                                   antecipacao_curva_graus=self.antecipacao_curva_graus)
        self.antecipacao_reta_pulsos = self.calibracao_movimento.parada(self.antecipacao_reta_pulsos)
        self._atualizar_ajustes()
        self.progresso_var.set(f"Auto calibração {self.calibracao_movimento.situacao()} — curvas por lado e ângulo")
        self._atualizar_previa()
        self._sincronizar_perfil(carregar_perfil(self.perfil_dir))
        observar_perfil(root,lambda:self.executando or self.armando or self.fechando,
                        self._sincronizar_perfil,self.perfil_dir)
        if inicializar_hardware:
            root.after(80, self._inicializar_hardware)

    def _sincronizar_perfil(self,perfil):
        global MM_POR_PULSO
        self.perfil_movimento=perfil;MM_POR_PULSO=perfil.valores['mm_por_pulso']
        self.ganho_auto_reta=perfil.valores['ganho_reta']
        self.ganho_compartilhado_var.set(f'RUMO: {self.ganho_auto_reta:g} us/grau')
        self.antecipacao_reta_pulsos=perfil.valores['parada_pulsos'];self.curvas_manuais=False
        self.calibracao_movimento=carregar_calibracao(self.perfil_dir)
        aplicar_controller(self.controller,perfil)
        if self.counter:self.counter.set_mm_per_pulse(MM_POR_PULSO)
        self._atualizar_ajustes();self._atualizar_previa()

    def _montar(self):
        self.conteudo.grid_columnconfigure(0, weight=1)
        self.conteudo.grid_rowconfigure(2, weight=1)
        topo = tk.Frame(self.conteudo, bg="#101820")
        topo.grid(row=0, column=0, sticky="ew", padx=8, pady=(4, 2))
        tk.Label(topo, text="PERCURSO PROGRAMADO", font=("Sans", -22, "bold"),
                 fg="white", bg="#101820").pack(side="left")
        tk.Label(topo, textvariable=self.estado_var, font=("Sans", -15, "bold"),
                 fg="#69f0ae", bg="#101820").pack(side="right")
        barra_arquivo = tk.Frame(self.conteudo, bg='#101820')
        barra_arquivo.grid(row=1, column=0, sticky='ew', padx=8)
        self.arquivo_check = tk.Checkbutton(barra_arquivo, text='USAR ARQUIVO DE PERCURSO',
            variable=self.usar_arquivo_var, command=self._modo_arquivo_alterado,
            font=('Sans', -12, 'bold'), fg='white', bg='#101820', selectcolor='#101820')
        self.arquivo_check.pack(side='left')
        self.selecionar_arquivo_btn = tk.Button(barra_arquivo, text='SELECIONAR TXT', command=self._selecionar_arquivo)
        self.selecionar_arquivo_btn.pack(side='left', padx=4)
        self.recarregar_arquivo_btn = tk.Button(barra_arquivo, text='RELER', command=self._reler_arquivo)
        self.recarregar_arquivo_btn.pack(side='left')
        tk.Label(barra_arquivo, textvariable=self.nome_arquivo_var, font=('Sans',-12),
                 fg='#ffd166', bg='#101820', anchor='w').pack(side='left', fill='x', expand=True, padx=4)
        for w in (self.arquivo_check,self.selecionar_arquivo_btn,self.recarregar_arquivo_btn):
            excluir_widget_do_gesto_saida(w)
        grade = self.grade_cartoes = tk.Frame(self.conteudo, bg="#101820")
        grade.grid(row=2, column=0, sticky="nsew", padx=8)
        for c in range(COLUNAS_CARTOES): grade.grid_columnconfigure(c, weight=1, uniform="etapa")
        for r in range(2): grade.grid_rowconfigure(r, weight=1, uniform="etapa")
        self.cartoes = []
        for i in range(MAX_ETAPAS_MANUAIS):
            direcao, valor = ("FRENTE", 100) if i == 0 else ("VAZIO", 1)
            cartao = CartaoEtapa(grade, i + 1, self._configuracao_alterada, direcao, valor)
            cartao.grid(row=(i % ETAPAS_POR_PAGINA) // COLUNAS_CARTOES,
                        column=i % COLUNAS_CARTOES, sticky="nsew", padx=2, pady=2)
            if i >= ETAPAS_POR_PAGINA:cartao.grid_remove()
            self.cartoes.append(cartao)
        nav = tk.Frame(grade,bg='#101820')
        nav.grid(row=2,column=0,columnspan=COLUNAS_CARTOES,sticky='ew')
        self.pagina_var = tk.StringVar()
        self.anterior_btn = tk.Button(nav,text='◀ ANTERIORES',command=lambda:self._mostrar_pagina(self.pagina_cartoes-1))
        self.anterior_btn.pack(side='left')
        self.proxima_btn = tk.Button(nav,text='PRÓXIMAS ▶',command=lambda:self._mostrar_pagina(self.pagina_cartoes+1))
        self.proxima_btn.pack(side='right')
        tk.Label(nav,textvariable=self.pagina_var,font=('Sans',-13,'bold'),fg='#ffd166',bg='#101820').pack(side='left',expand=True)
        for w in (self.anterior_btn,self.proxima_btn):excluir_widget_do_gesto_saida(w)
        self._mostrar_pagina(0)
        self.area_arquivo = tk.Frame(self.conteudo, bg='#101820')
        self.area_arquivo.grid(row=2,column=0,sticky='nsew',padx=8,pady=3)
        self.lista_arquivo = tk.Listbox(self.area_arquivo, font=('Sans',-18),
            bg='#1d2a34',fg='white',selectbackground='#1976d2',exportselection=False)
        rolagem = tk.Scrollbar(self.area_arquivo,command=self.lista_arquivo.yview,width=28)
        self.lista_arquivo.config(yscrollcommand=rolagem.set)
        rolagem.pack(side='right',fill='y');self.lista_arquivo.pack(side='left',fill='both',expand=True)
        self.area_arquivo.grid_remove()
        telemetria = tk.Frame(self.conteudo, bg="#15232d")
        telemetria.grid(row=3, column=0, sticky="ew", padx=8, pady=3)
        tk.Label(telemetria, textvariable=self.previa_var, font=("Sans", -15, "bold"),
                 fg="#ffd166", bg="#15232d", anchor="w").pack(fill="x", padx=8)
        tk.Label(telemetria, textvariable=self.progresso_var, font=("Sans", -16, "bold"),
                 fg="#9be7ff", bg="#15232d", anchor="w").pack(fill="x", padx=8)
        ajustes = tk.Frame(telemetria, bg="#15232d")
        ajustes.pack(fill="x", padx=8, pady=1)
        self.ganho_compartilhado_var=tk.StringVar(value=f'RUMO: {self.ganho_auto_reta:g} us/grau')
        tk.Label(ajustes, textvariable=self.ganho_compartilhado_var, font=("Sans", -12, "bold"),
                 fg="#69f0ae", bg="#15232d").pack(side="left", padx=(0, 12))
        self.ajuste_reta_var = tk.StringVar(); self.ajuste_curva_var = tk.StringVar()
        self.ajuste_botoes = []
        for nome, atributo, variavel in (
                ("CORTE RETA", "antecipacao_reta_pulsos", self.ajuste_reta_var),
                ("CURVA", "antecipacao_curva_graus", self.ajuste_curva_var)):
            tk.Label(ajustes, text=nome, font=("Sans", -11, "bold"), fg="white",
                     bg="#15232d").pack(side="left", padx=(6, 2))
            menos = tk.Button(ajustes, text="−", width=3,
                              command=lambda a=atributo: self._ajustar_antecipacao(a, -1))
            menos.pack(side="left")
            tk.Label(ajustes, textvariable=variavel, width=14 if atributo=='antecipacao_curva_graus' else 5, font=("Sans", -12, "bold"),
                     fg="#ffd166", bg="#15232d").pack(side="left")
            mais = tk.Button(ajustes, text="+", width=3,
                             command=lambda a=atributo: self._ajustar_antecipacao(a, 1))
            mais.pack(side="left")
            self.ajuste_botoes.extend((menos, mais))
            excluir_widget_do_gesto_saida(menos); excluir_widget_do_gesto_saida(mais)
        self._atualizar_ajustes()
        velocidade = tk.Frame(telemetria, bg='#15232d')
        velocidade.pack(fill='x', padx=8)
        tk.Label(velocidade, text='VELOCIDADE', fg='white', bg='#15232d', font=('Sans', -13, 'bold')).pack(side='left')
        self.velocidade_var = tk.StringVar(value=f'{self.velocidade_us} us')
        self.velocidade_botoes = []
        for texto, delta in (('−', -1), ('+', 1)):
            b = tk.Button(velocidade, text=texto, width=4, command=lambda d=delta: self._ajustar_velocidade(d))
            b.pack(side='left', padx=4)
            self.velocidade_botoes.append(b)
            excluir_widget_do_gesto_saida(b)
            if delta == -1:
                tk.Label(velocidade, textvariable=self.velocidade_var, fg='#ffd166', bg='#15232d', font=('Sans', -14, 'bold')).pack(side='left')
        self.tolerancia_check = tk.Checkbutton(
            velocidade, text='VALIDAR TOLERÂNCIAS', variable=self.validar_tolerancia_reta_var,
            command=self._configuracao_alterada, font=('Sans', -13, 'bold'),
            fg='#ffd166', bg='#15232d', selectcolor='#15232d', activebackground='#15232d')
        self.tolerancia_check.pack(side='left', padx=12)
        excluir_widget_do_gesto_saida(self.tolerancia_check)
        self.semaforo_check = tk.Checkbutton(velocidade,text='AGUARDAR VERDE',
            variable=self.semaforo_var,command=self._configuracao_alterada,font=('Sans',-12,'bold'),
            fg='#69f0ae',bg='#15232d',selectcolor='#15232d',activebackground='#15232d')
        self.semaforo_check.pack(side='left',padx=3)
        excluir_widget_do_gesto_saida(self.semaforo_check)
        self.stanley_check = tk.Checkbutton(telemetria,text='USAR STANLEY',
            variable=self.stanley_var,command=self._configuracao_alterada,
            font=('Sans',-12,'bold'),fg='#69f0ae',bg='#15232d',selectcolor='#15232d')
        self.stanley_check.pack(anchor='w',padx=8)
        excluir_widget_do_gesto_saida(self.stanley_check)
        self.barra = ttk.Progressbar(telemetria, maximum=100)
        self.barra.pack(fill="x", padx=8, pady=(1, 4))
        rodape = tk.Frame(self.conteudo, bg="#101820")
        rodape.grid(row=4, column=0, sticky="ew", padx=8, pady=(2, 7))
        rodape.grid_columnconfigure((0, 1), weight=1, uniform="acao")
        self.iniciar_btn = tk.Button(rodape, text="SEGURE 2 s PARA INICIAR",
                                     font=("Sans", -19, "bold"), height=2,
                                     bg="#159447", fg="white")
        self.iniciar_btn.grid(row=0, column=0, sticky="ew", padx=(0, 5))
        self.iniciar_btn.bind("<ButtonPress-1>", self._pressionar)
        self.iniciar_btn.bind("<ButtonRelease-1>", self._soltar)
        self.iniciar_btn.bind("<Leave>", self._cancelar_pressao)
        excluir_widget_do_gesto_saida(self.iniciar_btn)
        tk.Button(rodape, text="PARADA DE EMERGÊNCIA", font=("Sans", -19, "bold"),
                  height=2, bg="#c62828", fg="white",
                  command=lambda: self.parar("PARADA DE EMERGÊNCIA", erro=True)).grid(
                      row=0, column=1, sticky="ew", padx=(5, 0))

    def _configuracao(self):
        if self.usar_arquivo_var.get():
            if self.arquivo_erro or not self.etapas_arquivo:
                raise ValueError(self.arquivo_erro or 'selecione um arquivo de percurso válido')
            return list(self.etapas_arquivo)
        return normalizar_etapas([c.valor() for c in self.cartoes])

    def _mostrar_pagina(self, pagina, ativo=None):
        ultima = (MAX_ETAPAS_MANUAIS-1)//ETAPAS_POR_PAGINA
        self.pagina_cartoes = max(0,min(ultima,pagina))
        inicio = self.pagina_cartoes*ETAPAS_POR_PAGINA
        for i,c in enumerate(self.cartoes):
            if inicio <= i < inicio+ETAPAS_POR_PAGINA:c.grid()
            else:c.grid_remove()
            if ativo is not None:c.atualizar(ativo=i==ativo)
        self.pagina_var.set(f'ETAPAS {inicio+1}–{min(inicio+ETAPAS_POR_PAGINA,MAX_ETAPAS_MANUAIS)} / {MAX_ETAPAS_MANUAIS}')
        ocupado = self.executando or self.armando
        self.anterior_btn.config(state='disabled' if ocupado or self.pagina_cartoes==0 else 'normal')
        self.proxima_btn.config(state='disabled' if ocupado or self.pagina_cartoes==ultima else 'normal')

    def _ler_arquivo(self):
        self.etapas_arquivo = [];self.arquivo_sha256 = None;self.arquivo_erro = None
        self.lista_arquivo.delete(0, 'end')
        try:
            if not self.caminho_arquivo:raise ValueError('selecione um arquivo TXT')
            dados = Path(self.caminho_arquivo).read_bytes()
            etapas = ler_percurso_texto(dados.decode('utf-8-sig'))
            # Validar conversões e metas antes de permitir qualquer START.
            PlanoPercurso(etapas, MM_POR_PULSO, self.antecipacao_reta_pulsos, arquivo=True)
            self.etapas_arquivo = etapas
            self.arquivo_sha256 = hashlib.sha256(dados).hexdigest()
            for i,e in enumerate(etapas,1):
                self.lista_arquivo.insert('end',f'{i}.  {e.direcao} {e.valor} {e.unidade}')
            self.nome_arquivo_var.set(f'{Path(self.caminho_arquivo).name[:24]} — {len(etapas)} etapas')
            return True
        except (OSError,UnicodeError,ValueError,OverflowError) as exc:
            self.arquivo_erro = str(exc)
            self.nome_arquivo_var.set('ARQUIVO INVÁLIDO')
            self.lista_arquivo.insert('end',str(exc))
            return False

    def _selecionar_arquivo(self):
        if self.executando or self.armando or self.fechando:return
        caminho = filedialog.askopenfilename(parent=self.root,title='Selecionar percurso TXT',
            initialdir=str(Path(self.caminho_arquivo).parent) if self.caminho_arquivo else str(Path(__file__).resolve().parents[1]/'percursos'),
            filetypes=[('Instruções de percurso','*.txt'),('Todos os arquivos','*')])
        if not caminho:return
        self.caminho_arquivo = caminho
        self.usar_arquivo_var.set(True)
        self._reler_arquivo()

    def _reler_arquivo(self):
        if self.executando or self.armando or self.fechando:return
        ok = self._ler_arquivo()
        self._mostrar_modo_arquivo()
        self._configuracao_alterada()
        if not ok:messagebox.showerror('Arquivo de percurso inválido',self.arquivo_erro,parent=self.root)

    def _modo_arquivo_alterado(self):
        if self.usar_arquivo_var.get() and self.caminho_arquivo:self._ler_arquivo()
        self._mostrar_modo_arquivo()
        self._configuracao_alterada()

    def _mostrar_modo_arquivo(self):
        if self.usar_arquivo_var.get():
            self.grade_cartoes.grid_remove();self.area_arquivo.grid()
        else:
            self.area_arquivo.grid_remove();self.grade_cartoes.grid()

    def _novo_plano(self):
        return PlanoPercurso(self._configuracao(), MM_POR_PULSO,
                            self.antecipacao_reta_pulsos, arquivo=self.usar_arquivo_var.get())

    def _ajustar_velocidade(self, delta):
        if self.executando or self.armando or self.fechando:
            return
        self.velocidade_us = max(VELOCIDADE_MIN_US, min(VELOCIDADE_MAX_US, self.velocidade_us + delta * VELOCIDADE_PASSO_US))
        self.velocidade_var.set(f'{self.velocidade_us} us')
        self._configuracao_alterada()

    def _slots(self):
        return [dict(direcao=direcao, valor=valor) for direcao, valor in
                (cartao.valor() for cartao in self.cartoes)]

    def _ajustes(self):
        if hasattr(self, '_ajustes_locais'):
            return dict(self._ajustes_locais)
        return {"antecipacao_reta_pulsos": self.antecipacao_reta_pulsos,
                "antecipacao_curva_graus": self.antecipacao_curva_graus}

    def _atualizar_ajustes(self):
        self.ajuste_reta_var.set(f"{self.antecipacao_reta_pulsos}p")
        self.ajuste_curva_var.set(f"E{self._antecipacao_curva('ESQUERDA',90):g}° D{self._antecipacao_curva('DIREITA',90):g}°")

    def _antecipacao_curva(self, lado, alvo):
        if alvo < 5:return 0.0
        if getattr(self,'perfil_movimento',None):return self.perfil_movimento.curva(lado,alvo,0.)
        if getattr(self, 'curvas_manuais', False):return self.antecipacao_curva_graus
        return self.calibracao_movimento.curva(lado, alvo, self.antecipacao_curva_graus)

    def _ajustar_antecipacao(self, atributo, delta):
        if self.executando or self.armando:return
        if atributo=='antecipacao_reta_pulsos':
            valor=max(0,min(50,self.antecipacao_reta_pulsos+delta))
            mudancas={'parada_pulsos':valor}
        else:
            itens = [(e.direcao,e.valor) for e in self.etapas_arquivo] if self.usar_arquivo_var.get() else [(s['direcao'],s['valor']) for s in self._slots()]
            pares={(lado,alvo) for lado,alvo in itens if lado in ('ESQUERDA','DIREITA') and alvo>=5}
            if not pares:pares={(lado,90) for lado in ('ESQUERDA','DIREITA')}
            mudancas={chave_curva(lado,alvo):max(0,min(alvo-1,self.perfil_movimento.curva(lado,alvo,0)+delta))
                      for lado,alvo in pares}
        self._sincronizar_perfil(publicar_parametros(mudancas,'Percurso Programado',self.perfil_dir))
        self._atualizar_ajustes(); self._configuracao_alterada()

    def _restaurar_configuracao(self):
        try:
            slots = carregar_configuracao(self.config_path)
            payload = _ler_payload(self.config_path)
            self.velocidade_us = validar_velocidade((payload or {}).get('velocidade_us', VELOCIDADE_MIN_US))
            self.velocidade_var.set(f'{self.velocidade_us} us')
            self.validar_tolerancia_reta_var.set((payload or {}).get('validar_tolerancia_reta', True))
            self.stanley_var.set((payload or {}).get('usar_stanley',False))
            self.semaforo_var.set((payload or {}).get('aguardar_semaforo_verde',False))
            opcao = validar_opcao_arquivo((payload or {}).get('arquivo'))
            self.caminho_arquivo = opcao['caminho'];self.usar_arquivo_var.set(opcao['usar'])
            if opcao['usar']:self._ler_arquivo()
            self._mostrar_modo_arquivo()
            if slots is None:
                self._salvar_configuracao()
                return
            self.antecipacao_reta_pulsos, self.antecipacao_curva_graus = carregar_ajustes(self.config_path)
            self._atualizar_ajustes()
            for cartao, (direcao, valor) in zip(self.cartoes, slots):
                cartao.definir(direcao, valor)
            self.estado_var.set("ÚLTIMA ROTA RESTAURADA")
            self.config_persistencia_ok = True
            self.config_erro = None
        except Exception as exc:
            self.config_persistencia_ok = False
            self.config_erro = str(exc)
            self.estado_var.set("ERRO AO RESTAURAR ROTA")

    def _salvar_configuracao(self):
        try:
            salvar_configuracao(self.config_path, self._slots(), self._ajustes(), self.velocidade_us,
                                self.validar_tolerancia_reta_var.get(),
                                arquivo=dict(usar=self.usar_arquivo_var.get(),caminho=self.caminho_arquivo),
                                aguardar_semaforo_verde=self.semaforo_var.get(),usar_stanley=self.stanley_var.get())
            self.config_persistencia_ok = True
            self.config_erro = None
            return True
        except Exception as exc:
            self.config_persistencia_ok = False
            self.config_erro = str(exc)
            self.estado_var.set("ROTA NÃO FOI SALVA")
            return False

    def _configuracao_alterada(self):
        self._salvar_configuracao()
        self._atualizar_previa()

    def _atualizar_previa(self):
        try:
            plano = self._novo_plano()
            if plano.arquivo:
                resumo = ' | '.join(f'{e.direcao} {e.valor}{e.unidade}' for e in plano.etapas[:3])
                self.previa_var.set(f'ARQUIVO: {len(plano.etapas)} etapas • {resumo}'[:100])
            else:
                resumo = ' | '.join(f'{SETAS[e.direcao]} {e.valor}{e.unidade}' for e in plano.etapas[:4])
                self.previa_var.set(f'ROTA: {len(plano.etapas)} etapas • {resumo}' + (' …' if len(plano.etapas)>4 else ''))
            if not self.executando and not self.armando:
                liberado = (self.config_persistencia_ok and self.controller is not None
                            and not getattr(self.controller, "fault", None))
                self.iniciar_btn.config(state="normal" if liberado else "disabled")
        except (ValueError,OverflowError) as exc:
            self.previa_var.set(('ARQUIVO: ' + str(exc))[:100] if self.usar_arquivo_var.get() else "ROTA: configure pelo menos uma etapa")
            self.iniciar_btn.config(state="disabled")

    def _bloquear_config(self, bloquear):
        self.stanley_check.config(state="disabled" if bloquear else "normal")
        self.semaforo_check.config(state='disabled' if bloquear else 'normal')
        self._mostrar_pagina(self.pagina_cartoes)
        for w in (self.arquivo_check,self.selecionar_arquivo_btn,self.recarregar_arquivo_btn):
            w.config(state='disabled' if bloquear else 'normal')
        self.tolerancia_check.config(state='disabled' if bloquear else 'normal')
        for botao in self.velocidade_botoes:
            botao.config(state='disabled' if bloquear else 'normal')
        for c in self.cartoes: c.bloquear(bloquear)
        for botao in self.ajuste_botoes:
            botao.config(state="disabled" if bloquear else "normal")

    def _inicializar_hardware(self):
        try:
            import board, busio
            from adafruit_pca9685 import PCA9685
            from Controle_BT_teste import PCA_ADDRESS, PWM_FREQUENCY_HZ, VehicleController, acquire_control_lock
            from bno055_teste import BNO055
            from odometria_teste import GpiodEdgeSource, PulseCounter
            self.lock = acquire_control_lock()
            self.i2c = busio.I2C(board.SCL, board.SDA)
            self.pca = PCA9685(self.i2c, address=PCA_ADDRESS); self.pca.frequency = PWM_FREQUENCY_HZ
            self.controller = controller_programado(self.pca); self.controller.initialize_off()
            self.bno = BNO055.open_detected("/dev/i2c-1", None)
            self.bno.initialize_imuplus()
            self.bno_sampler = BnoSampler(self._ler_bno)
            self.bno_sampler.start()
            self.counter = PulseCounter(pulses_per_reduction_rev=6, speed_window=6,
                                        speed_timeout_s=1.0, mm_per_pulse=MM_POR_PULSO)
            self.edge_source = GpiodEdgeSource(argumentos_odometria(), self.counter)
            self.estado_var.set("PRONTO — CONFIGURE E INICIE")
            self._atualizar_previa(); self._tick()
        except Exception as exc:
            messagebox.showerror("Falha ao iniciar", str(exc)); self.fechar()

    @staticmethod
    def _valor(objeto, *nomes, padrao=0):
        for nome in nomes:
            if isinstance(objeto, dict) and nome in objeto: return objeto[nome]
            if hasattr(objeto, nome): return getattr(objeto, nome)
        return padrao

    def _snapshot(self):
        snap = self.counter.snapshot()
        return int(self._valor(snap, "pulses", "pulsos", "pulse_count", "total_pulses"))

    def _ler_bno(self):
        if self.bno.read_operation_mode() != 0x08:
            raise RuntimeError("BNO saiu do modo IMUPLUS")
        status, erro = self.bno.read_system_health()
        if status != 5 or erro != 0:
            raise RuntimeError(f"BNO com falha: SYS_STAT={status} SYS_ERR={erro}")
        orientacao = self.bno.ler_orientacao(); calibracao = self.bno.ler_calibracao()
        if self.bno.read_operation_mode() != 0x08:
            raise RuntimeError("BNO mudou de modo durante a leitura")
        return (float(orientacao.heading), float(orientacao.pitch), float(orientacao.roll),
                calibracao.system, calibracao.gyro, calibracao.accel, calibracao.mag)

    def _heading_valido(self):
        if self.bno_sampler is None:
            raise RuntimeError("BNO indisponível")
        valores = self.bno_sampler.snapshot()
        validate_bno(valores, mode="imuplus")
        return float(valores[0])

    def _pressionar(self, _evento=None):
        if self.executando or self.armando or not self.controller or self.inicio_pressao is not None:
            return
        if self.observador_semaforo and self.observador_semaforo.is_alive():
            messagebox.showerror('Câmera ocupada','Aguarde o encerramento da visão do semáforo.',parent=self.root)
            return
        if self.usar_arquivo_var.get():
            hash_anterior = self.arquivo_sha256
            if not self._ler_arquivo():
                self._atualizar_previa()
                messagebox.showerror('Arquivo de percurso inválido', self.arquivo_erro, parent=self.root)
                return
            if hash_anterior and hash_anterior != self.arquivo_sha256:
                self._atualizar_previa()
                messagebox.showwarning('Arquivo atualizado',
                    'O arquivo mudou. Revise a lista atualizada e pressione INICIAR novamente.',parent=self.root)
                return
        if not self._salvar_configuracao():
            messagebox.showerror(
                "Rota não salva",
                "Não foi possível salvar a configuração. A execução foi bloqueada.\n\n"
                + (self.config_erro or "erro desconhecido"))
            self._atualizar_previa()
            return
        try:
            self._sincronizar_perfil(carregar_perfil(getattr(self,'perfil_dir',None)))
            self.validar_tolerancia_reta_sessao = self.validar_tolerancia_reta_var.get()
            self.stanley_sessao = self.stanley_var.get()
            self.config_stanley = None
            if self.stanley_sessao:
                from _percurso_visao import carregar_stanley
                self.config_stanley = carregar_stanley()
            self.semaforo_sessao = self.semaforo_var.get()
            self.config_semaforo = None
            if self.semaforo_sessao:
                from _percurso_semaforo import carregar_semaforo
                self.config_semaforo = carregar_semaforo()
            self.plano = self._novo_plano()
            self.indices_cartoes_sessao = ([i for i,c in enumerate(self.cartoes) if c.direcao!='VAZIO']
                                           if not self.plano.arquivo else None)
            self.arquivo_sessao = (dict(caminho=self.caminho_arquivo,sha256=self.arquivo_sha256,
                                       quantidade=len(self.plano.etapas)) if self.plano.arquivo else None)
            registrar_uso('percurso_programado', self.calibracao_movimento,
                          dict(ganho=self.ganho_auto_reta, parada=self.antecipacao_reta_pulsos,
                               curvas=[dict(lado=e.direcao, alvo=e.valor,
                                            antecipacao=self._antecipacao_curva(e.direcao,e.valor))
                                       for e in self.plano.etapas if e.direcao in ('ESQUERDA','DIREITA')]))
            if getattr(self.edge_source, "error", None): raise RuntimeError(self.edge_source.error)
            # Zero logico no começo do toque: nao altera offsets/calibracao do BNO.
            self.heading_zero = self.referencia_reta = self._heading_valido()
        except Exception as exc:
            messagebox.showerror("Percurso inválido", str(exc)); return
        self.geracao += 1; self.armando = True; self.inicio_pressao = time.monotonic()
        self._bloquear_config(True); self._acompanhar_pressao(self.geracao)

    def _acompanhar_pressao(self, token):
        if token != self.geracao or self.inicio_pressao is None or not self.armando: return
        restante = max(0.0, HOLD_S - (time.monotonic() - self.inicio_pressao))
        if restante <= 0:
            self.iniciar_btn.config(text="PRONTO — SOLTE", bg="#d28b16")
            self.estado_var.set("SOLTE O BOTÃO PARA ARMAR")
            return
        self.iniciar_btn.config(text=f"SEGURE... {restante:.1f} s".replace(".", ","), bg="#d28b16")
        self.job_pressao = self.root.after(50, lambda: self._acompanhar_pressao(token))

    def _soltar(self, _evento=None):
        if self.inicio_pressao is None: return
        if time.monotonic() - self.inicio_pressao < HOLD_S:
            self.parar("CANCELADO — segure por 2 segundos"); return
        self.inicio_pressao = None; self.soltou_em = time.monotonic()
        try:
            self.neutro_enviado = True; self.controller.begin_arming()
        except Exception as exc:
            self.parar(f"ERRO AO ARMAR: {exc}", erro=True); return
        self.iniciar_btn.config(state="disabled", text="AGUARDE 3 s — AFASTE-SE")
        self.estado_var.set("ARMADO EM NEUTRO — AFASTE-SE")
        token = self.geracao
        self.job_largada = self.root.after(int(APOS_SOLTAR_S * 1000), lambda: self._largar(token))

    def _cancelar_pressao(self, _evento=None):
        if self.inicio_pressao is not None: self.parar("CANCELADO — toque saiu do botão")

    def _largar(self, token):
        if token != self.geracao or not self.armando or self.soltou_em is None: return
        restante = APOS_SOLTAR_S - (time.monotonic() - self.soltou_em)
        if restante > 0:
            self.job_largada = self.root.after(max(1, math.ceil(restante * 1000)), lambda: self._largar(token)); return
        if self.semaforo_sessao:
            try:
                from _percurso_semaforo import ObservadorSemaforo,ConfirmacaoVerde
                self.aguardando_verde = True;self.verde_confirmado_em = None
                self.hall_antes_verde = self._snapshot()
                self.confirmacao_verde = ConfirmacaoVerde(self.config_semaforo.cfg.confirmar_frames,
                    self.config_semaforo.cfg.timeout_visao_s,time.monotonic())
                if getattr(self,'stanley_sessao',False):
                    from _percurso_visao import VisaoPercurso
                    self.observador_semaforo = VisaoPercurso(self.config_stanley,self.config_semaforo)
                else:self.observador_semaforo = ObservadorSemaforo(self.config_semaforo)
                self.observador_semaforo.start()
                self.estado_var.set('AGUARDANDO SEMÁFORO VERDE')
                self.iniciar_btn.config(text='AGUARDANDO VERDE',state='disabled')
                self.job_largada = self.root.after(PERIODO_MS,lambda:self._aguardar_semaforo(token))
            except Exception as exc:self.parar(f'ERRO NO SEMÁFORO: {exc}',erro=True)
            return
        if getattr(self,'stanley_sessao',False):
            try:
                from _percurso_visao import VisaoPercurso
                self.observador_semaforo=VisaoPercurso(self.config_stanley)
                self.observador_semaforo.start()
            except Exception as exc:
                self.parar(f'ERRO STANLEY: {exc}',erro=True);return
        self._iniciar_percurso()

    def _aguardar_semaforo(self, token):
        if token!=self.geracao or not self.armando or not self.aguardando_verde:return
        try:
            if getattr(self.edge_source,'error',None):raise RuntimeError(self.edge_source.error)
            if self._snapshot()!=self.hall_antes_verde:raise RuntimeError('Hall detectou movimento antes do verde')
            self._heading_valido()
            leitura,erro = self.observador_semaforo.snapshot()
            agora = time.monotonic()
            if erro:raise RuntimeError(erro)
            if self.verde_confirmado_em is not None:
                pendente=(not self.observador_semaforo.farol_encerrado.is_set()
                          if getattr(self,'stanley_sessao',False) else self.observador_semaforo.is_alive())
                if pendente:
                    if agora-self.verde_confirmado_em>2.:raise RuntimeError('Câmera/modelo não encerrou após verde')
                else:
                    self.aguardando_verde=False
                    self.heading_zero=self.referencia_reta=self._heading_valido()
                    self._iniciar_percurso()
                    return
            elif self.confirmacao_verde.atualizar(leitura,agora):
                self.verde_confirmado_em=agora
                if getattr(self,'stanley_sessao',False):self.observador_semaforo.liberar_farol.set()
                else:self.observador_semaforo.parar.set()
                self.estado_var.set('VERDE CONFIRMADO — LIBERANDO VISÃO')
            else:
                cor=leitura.cor if leitura else 'PREPARANDO CÂMERA/MODELO'
                self.progresso_var.set(f'Semáforo: {cor or "NÃO DETECTADO"} • verde {self.confirmacao_verde.verdes}/{self.confirmacao_verde.quadros}')
            self.job_largada=self.root.after(PERIODO_MS,lambda:self._aguardar_semaforo(token))
        except Exception as exc:self.parar(f'ERRO NO SEMÁFORO: {exc}',erro=True)

    def _iniciar_percurso(self):
        try:
            self.controller.complete_arming()
            self.controller.apply_command("PARADO", time.monotonic(), invert_traction=False, invert_steering=False)
            self.pulsos_inicio = self._snapshot(); self.pulsos_atuais = 0; self.indice_ativo = 0
            agora = time.monotonic(); self.inicio_execucao = self.ultimo_reenvio = self.ultimo_pulso = agora
            self._iniciar_etapa(0, agora)
            self.armando = False; self.executando = True
            self.estado_var.set("EXECUTANDO ETAPA 1")
            self.iniciar_btn.config(text="PERCURSO EM EXECUÇÃO", bg="#455a64")
        except Exception as exc:
            self.parar(f"ERRO NA LARGADA: {exc}", erro=True)

    def _comandar_etapa(self, indice, agora):
        etapa = self.plano.etapas[indice]
        self.controller.velocidade_us = self.velocidade_us
        self.controller.apply_command(COMANDOS[etapa.direcao], agora,
                                      invert_traction=False, invert_steering=False)
        self.ultimo_reenvio = agora
        if getattr(self.plano, 'arquivo', False):
            self.lista_arquivo.selection_clear(0,'end');self.lista_arquivo.selection_set(indice)
            self.lista_arquivo.see(indice)
        else:
            if self.cartoes:
                indices = getattr(self,'indices_cartoes_sessao',None)
                cartao = indices[indice] if indices is not None else indice
                self._mostrar_pagina(cartao//ETAPAS_POR_PAGINA,ativo=cartao)

    def _corrigir_reta(self, agora):
        heading = self._heading_valido()
        if getattr(self,'stanley_sessao',False) and self.plano.etapas[self.indice_ativo].direcao=='FRENTE':
            pulso=self._pulso_stanley()
            self.erro_rumo=0.
        else:self.erro_rumo, pulso = self.rumo_reta.update(heading, agora)
        self.correcao_pwm_us = pulso - 1500
        if getattr(self.controller, "steering_us", None) != pulso:
            self.controller._write_steering(pulso)

    def _cortar_tracao(self, agora):
        # Mesmo corte da Auto: neutro continuo no CH4, mantendo o esterco.
        # FULL OFF fica para fim/falha, evitando novo armamento entre etapas.
        self.controller.set_traction_neutral()
        self.janela_inercia=deque(maxlen=80)
        self.corte_ativo = True; self.corte_inicio = agora
        self.estado_var.set("INÉRCIA — TRAÇÃO EM NEUTRO")

    def _iniciar_etapa(self, indice, agora):
        self.indice_ativo = indice
        self.inicio_etapa = agora
        self.pulsos_inicio_etapa = self.pulsos_atuais
        self.giro_atual = 0.0
        self.corte_ativo = False; self.corte_inicio = None
        etapa = self.plano.etapas[indice]
        heading = self._heading_valido()
        if etapa.direcao in ("ESQUERDA", "DIREITA"):
            self.rastreador_giro = RastreadorGiro(etapa.direcao, heading)
            self.rumo_reta = None
        else:
            self.rastreador_giro = None
            self.rumo_reta = HeadingHold(self.referencia_reta, agora, inverted=etapa.direcao == 'TRAS',
                                         kp_us_per_deg=self.ganho_auto_reta,
                                         trim_us=self.perfil_movimento.valores['trim_us'])
            self.controller._write_steering(1500 + self.perfil_movimento.valores['trim_us'])
        self.aguardando_faixa=False
        if getattr(self,'stanley_sessao',False):
            self.chave_stanley=(indice,etapa.direcao)
            self.observador_semaforo.definir_etapa(self.chave_stanley)
            if etapa.direcao=='FRENTE':
                self.controller.set_traction_neutral()
                self.aguardando_faixa=True
                self.espera_faixa_inicio=time.monotonic()
                return
        self._comandar_etapa(indice, agora)

    def _pulso_stanley(self):
        from _perfil_movimento import pulso_visual
        leitura,erro=self.observador_semaforo.snapshot_stanley()
        if erro:raise RuntimeError(erro)
        agora=time.monotonic()
        if (leitura is None or leitura.etapa!=self.chave_stanley or
            not 0<=agora-leitura.instante<=.4 or not leitura.valida):
            raise RuntimeError('Stanley: aguardando faixa válida e quadro recente')
        self.detalhe_stanley=leitura.motivo
        return pulso_visual(leitura.pulso,self.perfil_movimento.valores)

    def _progresso_etapa(self, agora):
        etapa = self.plano.etapas[self.indice_ativo]
        if etapa.direcao in RETAS:
            if getattr(self.plano,'arquivo',False) and agora - self.inicio_etapa > TEMPO_MAXIMO_S:
                raise RuntimeError(f'etapa linear excedeu {TEMPO_MAXIMO_S:g} s')
            self._corrigir_reta(agora)
            return self.pulsos_atuais - self.pulsos_inicio_etapa
        perfil=getattr(self,'perfil_movimento',None)
        limite=perfil.valores['timeout_curva_s'] if perfil else TEMPO_MAX_CURVA_S
        if agora - self.inicio_etapa > limite:
            raise RuntimeError(f"curva excedeu {limite:g} s")
        self.giro_atual = self.rastreador_giro.atualizar(self._heading_valido())
        if self.giro_atual < -MARGEM_SENTIDO_OPPOSTO_GRAUS:
            raise RuntimeError("BNO detectou giro no sentido oposto")
        return self.giro_atual

    def _avaliar_etapa(self, agora):
        etapa = self.plano.etapas[self.indice_ativo]
        progresso = self._progresso_etapa(agora)
        if etapa.direcao in RETAS:
            corte = self.plano.limiar_reta(self.indice_ativo)
            concluiu = False
        else:
            corte = max(1.0, etapa.valor - self._antecipacao_curva(etapa.direcao, etapa.valor))
            concluiu = False
        if not self.corte_ativo and progresso >= corte:
            self._cortar_tracao(agora)
        if self.corte_ativo and etapa.direcao in ('ESQUERDA','DIREITA'):
            estavel=inercia_estavel(self.janela_inercia,agora,progresso,self.pulsos_atuais)
            if agora-self.corte_inicio>=OBSERVACAO_MINIMA_S and estavel:
                if getattr(self, 'validar_tolerancia_reta_sessao', True) and abs(progresso-etapa.valor)>TOLERANCIA_GRAUS:
                    raise RuntimeError(f'Etapa {self.indice_ativo + 1}: curva {progresso:.2f}° / {etapa.valor}° (tolerância ±{TOLERANCIA_GRAUS:g}°); ajuste a antecipação da curva')
                return True,progresso
            if agora-self.corte_inicio>OBSERVACAO_MAXIMA_S:raise RuntimeError('Curva nao estabilizou')
            return False,progresso
        if self.corte_ativo and etapa.direcao in RETAS:
            estavel = inercia_estavel(self.janela_inercia, agora, progresso, self.pulsos_atuais)
            if agora - self.corte_inicio >= TEMPO_APOS_CORTE_S and estavel:
                diferenca = progresso - self.plano.meta_pulsos(self.indice_ativo)
                if getattr(self, 'validar_tolerancia_reta_sessao', True) and abs(diferenca) > TOLERANCIA_RETA_PULSOS:
                    situacao = 'faltaram' if diferenca < 0 else 'excederam'
                    ajuste = 'reduza' if diferenca < 0 else 'aumente'
                    raise RuntimeError(f'Etapa {self.indice_ativo + 1}: {situacao} {abs(diferenca)} pulsos (~{abs(diferenca) * MM_POR_PULSO / 10:.1f} cm) após corte; tolerância ±{TOLERANCIA_RETA_PULSOS}p; {ajuste} CORTE RETA')
                return True, progresso
            if agora - self.corte_inicio >= TEMPO_LIMITE_APOS_CORTE_S:
                raise RuntimeError(f'Etapa {self.indice_ativo + 1}: reta não estabilizou após corte')
        return concluiu, progresso

    def _tick(self):
        if self.fechando: return
        try:
            total = self._snapshot(); pulsos = max(0, total - self.pulsos_inicio)
            if pulsos != self.pulsos_atuais:
                self.pulsos_atuais = pulsos; self.ultimo_pulso = time.monotonic()
            if self.executando:
                agora = time.monotonic()
                if getattr(self,'stanley_sessao',False):
                    _,erro=self.observador_semaforo.snapshot_stanley()
                    if erro:raise RuntimeError(erro)
                if getattr(self.edge_source,'error',None):raise RuntimeError(self.edge_source.error)
                if getattr(self,'aguardando_faixa',False):
                    self._heading_valido()
                    try:pulso=self._pulso_stanley()
                    except RuntimeError:
                        limite=20. if self.indice_ativo==0 else 2.
                        if agora-self.espera_faixa_inicio>limite:
                            raise RuntimeError('Stanley: faixa não adquirida')
                        self.estado_var.set('STANLEY — AGUARDANDO FAIXA')
                        return
                    self._heading_valido()
                    self.controller._write_steering(pulso)
                    self.aguardando_faixa=False
                    self.ultimo_pulso=agora
                    self.inicio_etapa=agora
                    self._comandar_etapa(self.indice_ativo,agora)
                if getattr(self.edge_source, "error", None):
                    self.parar(f"ERRO HALL: {self.edge_source.error}", erro=True)
                elif not getattr(self.plano,'arquivo',False) and agora - self.inicio_execucao > TEMPO_MAXIMO_S:
                    self.parar("SEGURANÇA: tempo máximo excedido", erro=True)
                elif agora - self.ultimo_pulso > SEM_PULSO_S:
                    self.parar("SEGURANÇA: Hall sem pulsos", erro=True)
                else:
                    concluiu, progresso = self._avaliar_etapa(agora)
                    if concluiu and self.indice_ativo == len(self.plano.etapas) - 1:
                        self.parar("PERCURSO CONCLUÍDO")
                        return
                    elif concluiu:
                        etapa_concluida = self.plano.etapas[self.indice_ativo]
                        if etapa_concluida.direcao in ("ESQUERDA", "DIREITA"):
                            self.referencia_reta = self.rastreador_giro.anterior
                        if getattr(self,'stanley_sessao',False) and etapa_concluida.direcao=='FRENTE':
                            self.referencia_reta=self._heading_valido()
                        self._iniciar_etapa(self.indice_ativo + 1, agora)
                    elif not self.corte_ativo and agora - self.ultimo_reenvio >= REENVIO_S:
                        self._comandar_etapa(self.indice_ativo, agora)
                    etapa = self.plano.etapas[self.indice_ativo]
                    if self.corte_ativo:
                        self.estado_var.set("INÉRCIA — TRAÇÃO EM NEUTRO")
                    else:
                        self.estado_var.set(f"ETAPA {self.indice_ativo + 1}/{len(self.plano.etapas)} — {ROTULOS[etapa.direcao]}")
                    if etapa.direcao in RETAS:
                        meta = self.plano.meta_pulsos(self.indice_ativo)
                        feitos = self.pulsos_atuais - self.pulsos_inicio_etapa
                        self.progresso_var.set(
                            f"{SETAS[etapa.direcao]} {etapa.valor}cm • {feitos}/{meta}p • rumo {self.erro_rumo:+.1f}° • "
                            f"corte −{self.antecipacao_reta_pulsos}p • " +
                            (f"tol. ±{TOLERANCIA_RETA_PULSOS}p" if getattr(self, 'validar_tolerancia_reta_sessao', True) else "DISTÂNCIA SEM VALIDAÇÃO"))
                        self.barra["value"] = min(100, 100 * feitos / meta)
                    else:
                        self.progresso_var.set(
                            f"{SETAS[etapa.direcao]} {etapa.valor}° • giro {self.giro_atual:+.1f}° • "
                            f"corte −{self.antecipacao_curva_graus}° • " +
                            (f"tol. ±{TOLERANCIA_GRAUS:.0f}°" if getattr(self, 'validar_tolerancia_reta_sessao', True) else "ÂNGULO SEM VALIDAÇÃO"))
                        self.barra["value"] = min(100, max(0, 100 * self.giro_atual / etapa.valor))
        except Exception as exc:
            self.parar(f"ERRO: {exc}", erro=True)
        finally:
            if not self.fechando: self.root.after(PERIODO_MS, self._tick)

    def _registrar(self, motivo, erro):
        if self.plano is None: return
        linha = dict(timestamp=datetime.now().astimezone().isoformat(timespec="milliseconds"),
                     motivo=motivo, erro=erro,
                     etapa_atual=self.indice_ativo + 1, velocidade_us=self.velocidade_us,
                     arquivo_percurso=getattr(self,'arquivo_sessao',None),
                     usar_stanley=getattr(self,'stanley_sessao',False),
                     stanley=getattr(self,'config_stanley',None),
                     aguardar_semaforo_verde=getattr(self,'semaforo_sessao',False),
                     semaforo=(self.config_semaforo.registro if getattr(self,'config_semaforo',None) else None),
                     etapas=[dict(direcao=e.direcao, valor=e.valor, unidade=e.unidade)
                             for e in self.plano.etapas],
                     mm_por_pulso=MM_POR_PULSO,
                     antecipacao_reta_pulsos=self.antecipacao_reta_pulsos,
                     antecipacao_curva_graus=self.antecipacao_curva_graus,
                     calibracao_compartilhada=self.calibracao_movimento.registro(),
                     ganho_auto_reta=self.ganho_auto_reta,
                     auto_reta=True, heading_zero_graus=self.heading_zero,
                     erro_rumo_final_graus=round(self.erro_rumo, 2),
                     correcao_direcao_us=self.correcao_pwm_us,
                     pulsos=self.pulsos_atuais,
                     distancia_hall_m=round(self.pulsos_atuais * MM_POR_PULSO / 1000, 4),
                     duracao_s=(None if self.inicio_execucao is None else round(time.monotonic() - self.inicio_execucao, 3)),
                     giro_ultima_etapa_graus=round(self.giro_atual, 2),
                     tolerancia_graus=TOLERANCIA_GRAUS,
                     tolerancia_reta_pulsos=TOLERANCIA_RETA_PULSOS,
                     tempo_min_apos_corte_reta_s=TEMPO_APOS_CORTE_S,
                     tempo_limite_apos_corte_reta_s=TEMPO_LIMITE_APOS_CORTE_S,
                     validar_tolerancia_reta=getattr(self, 'validar_tolerancia_reta_sessao', True),
                     validar_tolerancia_curva=getattr(self, 'validar_tolerancia_reta_sessao', True),
                     validar_tolerancias=getattr(self, 'validar_tolerancia_reta_sessao', True),
                     nota="BNO zerado logicamente no toque; HeadingHold e perfil compartilhado; corte em neutro preserva esterco durante inercia; FULL OFF no fim/falha")
        try:
            with LOG.open("a", encoding="utf-8") as f:
                f.write(json.dumps(linha, ensure_ascii=False) + "\n"); f.flush(); os.fsync(f.fileno())
        except Exception: pass

    def parar(self, motivo="PARADO", erro=False):
        estava_ativo = self.executando or self.armando
        self.geracao += 1
        for nome in ("job_pressao", "job_largada"):
            job = getattr(self, nome)
            if job is not None:
                try: self.root.after_cancel(job)
                except Exception: pass
                setattr(self, nome, None)
        sem_pwm = self.armando and not self.neutro_enviado and not self.executando
        self.executando = self.armando = False
        self.inicio_pressao = self.soltou_em = None; self.neutro_enviado = False
        self.corte_ativo = False; self.corte_inicio = None; self.rumo_reta = None
        falha = None
        if self.controller and not sem_pwm:
            try: self.controller.stop_traction_pwm()
            except Exception as exc: falha = str(exc)
        self.aguardando_verde=False
        self.aguardando_faixa=False
        if self.observador_semaforo:self.observador_semaforo.parar.set()
        # A lista pode ser longa: parar a saída antes de serializar/gravar log.
        if estava_ativo: self._registrar(motivo, erro)
        self._bloquear_config(False)
        for c in self.cartoes: c.atualizar(False)
        self.iniciar_btn.config(text="SEGURE 2 s PARA INICIAR", bg="#159447")
        self.estado_var.set("FALHA — VERIFIQUE" if erro or falha else motivo)
        self.progresso_var.set(
            f"{self.pulsos_atuais} pulsos • {self.pulsos_atuais * MM_POR_PULSO / 1000:.3f} m Hall" +
            (f" • saída: {falha}" if falha else ""))
        self._atualizar_previa()
        if estava_ativo and (erro or falha) and not self.fechando:
            messagebox.showwarning('Percurso interrompido', motivo + (f'\nSaída: {falha}' if falha else ''), parent=self.root)

    def fechar(self):
        if self.fechando: return
        self._salvar_configuracao()
        self.fechando = True; self.parar("ENCERRANDO")
        if self.observador_semaforo:self.observador_semaforo.join(timeout=2.)
        if self.bno_sampler is not None:
            try: self.bno_sampler.close()
            except Exception: pass
        for obj in (self.edge_source, self.bno, self.pca, self.i2c):
            if obj is None: continue
            for nome in ("close", "deinit", "release"):
                fn = getattr(obj, nome, None)
                if callable(fn):
                    try: fn()
                    except Exception: pass
                    break
        if self.lock is not None:
            try: os.close(self.lock)
            except OSError: pass
        self.root.destroy()


def self_test():
    p = PlanoPercurso([Etapa("FRENTE", 200), Etapa("ESQUERDA", 45), Etapa("DIREITA", 90)], MM_POR_PULSO, 22)
    assert len(p.etapas) == 3 and p.meta_pulsos(0) == 113 and p.pulsos_retos == 113
    assert p.meta_pulsos(1) is None and p.usa_bno
    assert p.limiar_reta(0) == 91
    giro = RastreadorGiro("DIREITA", 358); assert giro.atualizar(2) == 4
    args = argumentos_odometria(); assert args.debounce_ms == 0.0 and args.buffer_eventos == 256
    print("PERCURSO PROGRAMADO OK: auto-reta BNO e corte antecipado com inércia")


def mostrar_instrucoes():
    janela = tk.Tk(); configurar_janela_touch(janela); janela.title("Percurso programado — instruções")
    resposta = {"ok": False}
    texto = (
        "PERCURSO PROGRAMADO — CARTÕES OU ARQUIVO\n\n"
        "AGUARDAR VERDE usa o modelo de SEMÁFORO selecionado e SALVO no MASTER, incluindo mapa, "
        "confiança e largura mínima por classe. Após segurar/soltar START e os 3 s em neutro, "
        "aguarda quadros novos de verde confirmados (quantidade do MASTER). Vermelho/amarelo/ausência "
        "não liberam a largada. Visão termina antes da etapa1. Sem modelo válido ou com erro de sensor, "
        "não inicia. Desmarcado mantém a largada normal. Só vale para a largada, não monitora faróis durante o percurso.\n\n"
        "USAR ARQUIVO DE PERCURSO troca os cartões por uma lista TXT, sem limite fixo de etapas. "
        "SELECIONAR TXT abre o arquivo; RELER atualiza a lista. Uma instrução por linha: "
        "FRENTE 120, ESQUERDA 45, DIREITA 90 ou TRAS 200 (cada comando em sua linha). "
        "Distâncias inteiras positivas em cm; curvas de 1–180° inteiros. Linhas vazias e # comentários são aceitos. "
        "O arquivo inteiro é validado antes de iniciar; a sessão usa uma cópia fixa das instruções. "
        "TRAS usa ré mínima 1401 us e correção de rumo invertida; a velocidade ajustável vale para frente. "
        "A troca de sentido ocorre após neutro e estabilização da etapa anterior. "
        "No arquivo, o limite de 180 s vale por etapa linear, sem teto de duração total; curvas mantêm seu timeout.\n\n"
        "Toque no botão grande de cada etapa para alternar: VAZIO → FRENTE → ESQUERDA → DIREITA.\n"
        "FRENTE usa 10–2000 cm em passos de 10 cm. VELOCIDADE +/− ajusta o comando ESC em 5 us (1598–1750 us), antes de iniciar; não é velocidade medida. ESQUERDA/DIREITA usam 5–180 graus em passos de 5° "
        "e começam em 45°. Etapas VAZIAS são ignoradas.\n\n"
        "Ao começar o toque em INICIAR, o heading é zerado logicamente. Nas retas, AUTO RETA fica sempre ativo "
        "e corrige a direção pelo BNO055 como no Percurso Reto. Nas curvas, o BNO em IMUPLUS mede o giro relativo, "
        "inclusive ao atravessar 0°/360°, com tolerância de ±3°. GYR e ACC precisam estar 3/3. "
        "Se o BNO detectar giro no sentido oposto ou a curva exceder 12s, o programa para.\n\n"
        "Segure INICIAR por 2 s, solte e afaste-se. O ESC fica 3 s em neutro antes da largada. "
        "A configuração trava durante o percurso. PARADA DE EMERGÊNCIA solicita neutro e FULL OFF no CH4.\n\n"
        "O Hall usa borda FALLING, sem debounce, e a distância de bancada de 17,756828 mm/pulso. "
        "Os botões CORTE RETA e CURVA ajustam quando a tração vai ao neutro antes da meta. "
        "Nas retas, o mínimo após corte é 0,1 s, mas exige Hall estável no último segundo: aceita ±2 pulsos "
        "em relação à meta (~±3,6 cm na escala atual). Fora da faixa ou sem estabilizar, para em falha. "
        "A espera real pode passar de 0,1 s para estabilizar, com limite de 3 s. "
        "Desmarcar VALIDAR TOLERÂNCIAS dispensa as faixas finais da reta (±2 pulsos) e da curva (±3°); "
        "continua após a inércia e estabilização mesmo fora dos alvos. Leitura dos sensores, limites de tempo, "
        "sentido do giro e emergência permanecem exigidos. "
        "Com o checkbox marcado, valida também o ângulo final da curva após estabilização. Não há tentativa automática de corrigir a distância. "
        "Resultados são gravados em PERCURSOS_PROGRAMADOS.txt. A última configuração dos vinte cartões "
        "é salva automaticamente em PERCURSO_PROGRAMADO_CONFIG.json ao editar, antes de executar e ao fechar. "
        "No modo manual são 20 cartões em duas páginas de 10; use ANTERIORES/PRÓXIMAS. "
        "Na execução a página acompanha o cartão ativo, pulando VAZIOS.\n\n"
        "Comece com rodas suspensas e rota curta. Mantenha corte físico de energia acessível."
    )
    janela.grid_rowconfigure(0, weight=1); janela.grid_columnconfigure(0, weight=1)
    corpo = tk.Frame(janela); corpo.grid(row=0, column=0, sticky="nsew")
    area = criar_area_rolavel(corpo)
    tk.Label(area, text=texto, justify="left", anchor="nw", wraplength=760,
             padx=18, pady=18, font=("Sans", 14)).pack(fill="both", expand=True)
    rodape = tk.Frame(janela); rodape.grid(row=1, column=0, sticky="ew", padx=18, pady=8)
    def ok(): resposta["ok"] = True; janela.destroy()
    tk.Button(rodape, text="CANCELAR", font=("Sans", -18), height=2,
              command=janela.destroy).pack(side="right", padx=6)
    tk.Button(rodape, text="ENTENDI — CONFIGURAR", font=("Sans", -18, "bold"), height=2,
              command=ok).pack(side="right", padx=6)
    janela.mainloop(); return resposta["ok"]


def main():
    parser = argparse.ArgumentParser(); parser.add_argument("--self-test", action="store_true"); args = parser.parse_args()
    if args.self_test: self_test(); return 0
    if not mostrar_instrucoes(): return 0
    root = tk.Tk(); app = Aplicacao(root)
    signal.signal(signal.SIGTERM, lambda *_: root.after(0, app.fechar))
    root.mainloop(); return 0


if __name__ == "__main__": raise SystemExit(main())
