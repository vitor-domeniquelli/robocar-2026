#!/usr/bin/env python3
"""MASTER: missao por placas e semaforo em modelos independentes."""
from __future__ import annotations

if __name__ == "__main__":
    import sys as _sys_sim
    if any(a in ("-simulacao", "--simulacao", "--simular") for a in _sys_sim.argv[1:]):
        from _simulacao_local import preparar_execucao
        preparar_execucao(__file__)


import argparse
from dataclasses import asdict, fields, replace
from datetime import datetime
import json
import os
from pathlib import Path
import queue
import signal
import threading
import time
import tkinter as tk
from tkinter import filedialog, messagebox, ttk
import uuid

from PIL import Image, ImageTk
from _display_ui import configurar_janela_touch, excluir_widget_do_gesto_saida
from _master_estado import ConfigMaster, MissaoMaster, Observacao, Placa, salvar_config
from _master_guiada import CAMPOS_CM, converter_config, valor_interface
from _perfil_movimento import carregar_perfil, publicar_parametros, observar_perfil
from _master_perfil import aplicar_master, delta_master, legado_master
from _master_runtime import ModeloMaster, SessaoMaster, AlinhamentoDirecao, interpretar_mapa, mapa_metadata, sha, catalogo_master
from _master_seletor import configurar_seletor, rotulo_modelo
from _master_checkbox_ui import PaginaRolavel, ampliar_checkboxes

BASE = Path(__file__).resolve().parent
CONFIG = BASE / "MASTER_CONFIG.json"
MODELOS = BASE.parent / "modelos"

INSTRUCOES = (
    "MASTER — placas e semaforo em HEFs separados.\n\n"
    "Escolha cada HEF e informe seus IDs de classe na aba Classes. "
    "Os IDs sao os do respectivo treino, nao uma lista compartilhada.\n\n"
    "Aba Stanley: calibre montagem, ganho, suavizacao e memoria. "
    "SALVAR compartilha os ajustes com a missao. Com USAR STANLEY marcado, "
    "segue a faixa e procura placas no mesmo RGB frontal. "
    "Na manobra, Hall/BNO assumem; na saida, retoma Stanley.\n\n"
    "Sem seguir borda: mantem rumo BNO; ajustes E/D definem avanco, "
    "esterco, angulo e antecipacao. Isso nao mede posicao lateral.\n\n"
    "Placa confirmada e ausente por N quadros novos validos inicia a rotina. "
    "O sumico e uma hipotese operacional de passagem, a validar.\n\n"
    "PREPARAR VISAO abre camera/Hailo sem PWM. Para mover, marque "
    "MOVIMENTO REAL, prepare, segure START por 2s e solte. "
    "Aguarde BNO/Hall, 5s em neutro e farol verde. "
    "PARAR encerra a sessao; uma falha nao retoma automaticamente.\n\n"
    "Marcado Parar: sentido proibido / semaforo vermelho encerra a sessao ao reconhecer esses sinais. "
    "Leia o motivo e confirme OK; nao ha retomada automatica.\n\n"
    "Sem LiDAR neste programa. Nao detecta automaticamente a chegada: "
    "use FINALIZAR/PARAR ou os limites de sessao. Limites sao guardas, "
    "nao reconhecimento da pista. Curvas naturais sem placa nao sao "
    "inferidas no modo sem borda. DEMO nao abre nenhum dispositivo."
)


class Demo(threading.Thread):
    """Ensaio sintetico da mesma maquina; nao importa adaptadores fisicos."""
    def __init__(self, cfg, registrar, *, teste_lado=None):
        super().__init__(daemon=True)
        self.cfg = cfg
        self.parar = threading.Event()
        self.iniciar = threading.Event()
        self.erro = self.rgb = None
        self.pronto = True
        self.estado = "DEMO — SEM HARDWARE"
        self.telemetria = "Dados sinteticos"
        self.aviso = ('', '')
        self.missao = MissaoMaster(cfg, registrar, teste_lado=teste_lado)
        self.registrar = registrar
        self.encerramento = None

    def run(self):
        h, p, seq, andando = 40., 0, 0, 0
        t0 = time.monotonic()
        self.missao.iniciar(t0, h, p)
        try:
            while not self.parar.wait(.10):
                agora = time.monotonic()
                seq += 1
                if self.missao.estado in {"ANDANDO", "AVANCO", "CURVA", "SAIDA"}:
                    p += 1
                if self.missao.estado == "CURVA":
                    passo=min(5,max(0,getattr(self.cfg,'angulo_'+self.missao.manobra.lower())-self.missao.giro))
                    h = (h + (passo if self.missao.manobra == "DIREITA" else -passo)) % 360
                elif self.missao.estado=='INERCIA_CURVA':
                    restante=getattr(self.cfg,'angulo_'+self.missao.manobra.lower())-self.missao.giro
                    if restante>0:
                        h=(h+(1 if self.missao.manobra=='DIREITA' else -1)*min(5,restante))%360
                        p+=1
                if self.missao.estado == "ANDANDO":
                    andando += 1
                else:
                    andando = 0
                placa = ()
                if (self.missao.distancia(p) >= self.missao.rearmar_apos
                        and self.missao.placa is None):
                    lado = self.missao.teste_lado or ("ESQUERDA" if self.missao.completadas % 2 == 0 else "DIREITA")
                    placa = (Placa(lado, (.7, .3, .8, .6)),)
                self.missao.observar(Observacao(seq, agora, placa, "VERDE", True), agora, h, p)
                frente, us = self.missao.atualizar(agora, h, p, borda_valida=True)
                self.aviso = self.missao.aviso(agora)
                self.estado = "DEMO — " + self.missao.estado
                self.telemetria = f"SIMULADO Hall{p} | BNO{h:.1f}° | CH0 pretendido{us}us | frente={frente}"
                if self.missao.estado == 'FINALIZADO' or self.missao.completadas >= 2:
                    self.estado = f'DEMO CONCLUIDA — {self.missao.completadas} MANOBRA(S) SIMULADA(S)'
                    break
        except Exception as exc:
            self.erro, self.estado = str(exc), "FALHA DEMO: " + str(exc)
        finally:
            self.pronto = False
            self.aviso = ('', '')
            self.encerramento=dict(erro=self.erro,motivo=self.erro or self.estado,fase=self.missao.estado,saidas='DEMO — nenhum hardware',telemetria=self.telemetria)
            self.registrar('fim',**self.encerramento)


class Aplicacao:
    def __init__(self, root, config_path=CONFIG, *, qa=False, somente_simulacao=False):
        self.root, self.config_path = root, Path(config_path)
        self.qa = qa
        self.guia = None
        self.stanley_app = None
        self.sessao = None
        self.fechando = False
        self.pressionou = None
        self.log_lock = threading.Lock()
        self.log_path = None
        self.registro = None
        self.log_erro = None
        self.aviso_parada = None
        self.sessao_avisada = None
        self.fechar_apos_aviso = False
        self.somente_simulacao = somente_simulacao
        self.consultar_hardware = not (qa or somente_simulacao)
        self.catalogo_pendente = False
        self.resultados_catalogo = queue.Queue()
        self.compativeis = set()
        self.selecoes_salvas = {}
        self.arquitetura = None
        self.catalogo_status = tk.StringVar(value="Catalogo nao consultado" if qa or somente_simulacao else "Identificando AI HAT...")
        self.cfg_vars = {}
        self.testes_ui = {}
        self.controles_testes = []
        self.controles_sumir = []
        self.alinhamento = None
        self.apos_alinhamento = None
        self.alinhamento_geracao = 0
        self.perfil_cfg = None
        self.modelos = {p: tk.StringVar() for p in ("placas", "farol")}
        self.rotulos_modelos = {p: tk.StringVar() for p in ("placas", "farol")}
        self.caminhos_por_rotulo = {}
        self.real = tk.BooleanVar(value=False)
        self.sem_borda = tk.BooleanVar(value=True)
        self.estado = tk.StringVar(value="DESARMADO — escolha modelos e confira os ajustes")
        self.telemetria = tk.StringVar(value="Sem LiDAR | diagnostico sem PWM por padrao")
        self.leitura_caixas = tk.StringVar(value='Inferencia: aguardando\nCaixas: aguardando')
        self._montar()
        self.cfg_vars['seguir_borda'].trace_add('write', lambda *a: self.sem_borda.set(not self.cfg_vars['seguir_borda'].get()))
        self._carregar()
        self.sincronizar_perfil(carregar_perfil(self.config_path.parent))
        observar_perfil(root,self.perfil_ocupado,self.sincronizar_perfil,self.config_path.parent)
        self.nb.bind('<<NotebookTabChanged>>', self.ao_mudar_aba, add='+')
        if somente_simulacao:
            self.real.set(False)
            self.modo_real.config(state="disabled")
        root.protocol("WM_DELETE_WINDOW", self.fechar)
        root.bind("<Escape>", lambda e: self.parar())
        if not qa:
            configurar_janela_touch(root)
        self.root.after(60, self.tick)
        if self.consultar_hardware:
            self.root.after(100, self.atualizar_modelos)

    def botao(self, parent, texto, comando, **kw):
        b = tk.Button(parent, text=texto, command=comando, font=("Sans", -17, "bold"), **kw)
        excluir_widget_do_gesto_saida(b)
        return b

    def _montar(self):
        self.root.title("MASTER")
        self.estado_label = tk.Label(self.root, textvariable=self.estado, font=("Sans", -18, "bold"),
                 wraplength=820, height=2)
        self.estado_label.pack(fill="x")
        self.nb = ttk.Notebook(self.root)
        self.nb.pack(fill="both", expand=True)
        self.abas = {}
        for nome in ("Operacao", "Modelos", "Classes", "Curvas", "Limites", "Ajuda"):
            aba = PaginaRolavel(self.nb, padx=8, pady=4)
            self.nb.add(aba, text=nome)
            self.abas[nome] = aba
        op = self.abas["Operacao"].conteudo
        preview_frame = tk.Frame(op, width=320, height=200, bg="#20252b")
        preview_frame.pack(fill="both", expand=True)
        preview_frame.pack_propagate(False)
        self.preview = tk.Label(preview_frame, text="MASTER\nModelos separados: placas / semaforo",
                                bg="#20252b", fg="white", font=("Sans", -22))
        self.preview.pack(fill="both", expand=True)
        self.aviso_frame = tk.Frame(preview_frame, bg='black')
        self.aviso_texto = tk.Label(self.aviso_frame, bg='black', fg='#ff3030', font=('Sans', -26, 'bold'), wraplength=790)
        self.aviso_texto.pack(fill='x')
        self.aviso_numero = tk.Label(self.aviso_frame, bg='black', fg='#ff3030', font=('Sans', -64, 'bold'))
        self.aviso_numero.pack(fill='x')
        tk.Label(op, textvariable=self.telemetria, font=("Sans", -13), wraplength=810,height=2).pack(fill="x")
        self.leituras_label=tk.Label(op,textvariable=self.leitura_caixas,font=('Sans',-18,'bold'),wraplength=810,height=2)
        self.leituras_label.pack(fill='x')
        modos = tk.Frame(op)
        modos.pack(fill="x")
        self.modo_real = tk.Checkbutton(modos, text="MOVIMENTO REAL (START 2s)", variable=self.real,
                                        font=("Sans", -16, "bold"), fg="#ad2200")
        self.modo_real.pack(anchor="w")
        self.sem_borda_btn = tk.Checkbutton(modos, text='USAR STANLEY', variable=self.sem_borda, onvalue=False, offvalue=True,
            command=self.alterar_sem_borda, font=('Sans', -15, 'bold'))
        self.sem_borda_btn.pack(anchor='w')
        excluir_widget_do_gesto_saida(self.sem_borda_btn)
        self.demo_btn = self.botao(modos, "DEMO SEM HARDWARE", self.demo)
        self.demo_btn.pack(anchor="w")
        self.guia_btn = self.botao(op, "CONFIGURAÇÃO GUIADA", self.abrir_guia, bg="#246c43", fg="white")
        self.guia_btn.pack(fill="x", pady=(3, 0))
        rodape = self.rodape = tk.Frame(self.root)
        rodape.pack(side='bottom',fill="x", padx=5, pady=5,before=self.nb)
        self.preparar_btn = self.botao(rodape, "PREPARAR VISAO", self.preparar)
        self.preparar_btn.pack(side="left", fill="x", expand=True)
        self.start_btn = self.botao(rodape, "START — SEGURE 2s", lambda: None)
        self.start_btn.pack(side="left", fill="x", expand=True)
        self.start_btn.bind("<ButtonPress-1>", self.press_start, add="+")
        self.start_btn.bind("<ButtonRelease-1>", self.release_start, add="+")
        self.start_btn.bind("<Leave>", lambda e: self.cancel_start())
        self.botao(rodape, "FINALIZAR / PARAR", self.parar, bg="#b71c1c", fg="white").pack(
            side="left", fill="x", expand=True)
        self.botao(rodape, "SAIR", self.fechar).pack(side="left")
        mod = self.abas["Modelos"].conteudo
        topo_modelos = tk.Frame(mod)
        topo_modelos.pack(fill="x")
        tk.Label(topo_modelos, textvariable=self.catalogo_status, font=("Sans", -15), wraplength=580).pack(side="left")
        self.atualizar_modelos_btn = self.botao(topo_modelos, "ATUALIZAR", self.atualizar_modelos)
        self.atualizar_modelos_btn.pack(side="right")
        self.combos = {}
        self.alturas_modelos = {}
        estilo = ttk.Style(self.root)
        estilo.configure("MasterModelo.TCombobox", font=("Sans", -20), arrowsize=32, padding=(8, 0))
        for papel, titulo in (("placas", "Modelo de PLACAS"), ("farol", "Modelo de SEMAFORO")):
            tk.Label(mod, text=titulo, font=("Sans", -17, "bold")).pack(anchor="w", pady=(6, 2))
            linha = tk.Frame(mod)
            linha.pack(fill="x")
            combo = ttk.Combobox(linha, textvariable=self.rotulos_modelos[papel], values=(), state="disabled", width=45)
            altura_base = combo.winfo_reqheight()
            self.alturas_modelos[papel] = altura_base
            linha.config(height=4 * altura_base)
            linha.pack_propagate(False)
            configurar_seletor(combo)
            combo.pack(fill="both", expand=True)
            self.combos[papel] = combo
            combo.bind("<<ComboboxSelected>>", lambda e, p=papel: self.selecionar_modelo(p))
            excluir_widget_do_gesto_saida(combo)
        self.botao(mod, "SALVAR CONFIGURACAO", self.salvar).pack(pady=6)
        tk.Label(mod, text="Treinos independentes. Confira a ordem das classes de CADA modelo na aba Classes.",
                 wraplength=790, font=("Sans", -16)).pack()
        cls = self.abas["Classes"].conteudo
        ajustes = tk.Frame(cls)
        ajustes.pack(fill='x')
        self.cfg_vars['confianca'] = tk.StringVar(value=str(ConfigMaster().confianca))
        self.cfg_vars['confiancas_classes'] = tk.StringVar(value='{}')
        self.cfg_vars['areas_minimas_classes'] = tk.StringVar(value='{}')
        self.cfg_vars['larguras_minimas_classes'] = tk.StringVar(value='{}')
        tk.Label(ajustes, text='Confianca e largura minima (px): ajuste por classe.',font=('Sans',-14)).pack(anchor='w')
        self.cfg_vars['bno_retas'] = tk.BooleanVar(value=True)
        self.bno_retas_check = tk.Checkbutton(ajustes, text='BNO nas retas (manter rumo)',
            variable=self.cfg_vars['bno_retas'], font=('Sans',-14))
        self.bno_retas_check.pack(anchor='w')
        for w in (self.bno_retas_check,):
            excluir_widget_do_gesto_saida(w)
        self.controles_classes = [self.bno_retas_check]
        self.editor_confiancas = None
        tk.Label(cls, text='Mapa JSON: "ID do treino": "ACAO". Preencha todos os IDs, inclusive IGNORAR.',
                 font=("Sans", -16)).pack(anchor="w")
        mapas = tk.Frame(cls)
        mapas.pack(fill="both", expand=True)
        self.mapas = {}
        for col, papel in enumerate(("placas", "farol")):
            area = tk.Frame(mapas)
            area.grid(row=0, column=col, sticky="nsew", padx=5)
            mapas.columnconfigure(col, weight=1)
            tk.Label(area, text=papel.upper(), font=("Sans", -18, "bold")).pack()
            btn=self.botao(area,'CONFIANCA / TAMANHO',lambda p=papel:self.editar_confiancas(p))
            btn.pack(fill='x');self.controles_classes.append(btn)
            txt = tk.Text(area, height=7, width=30, font=("Consolas", -16), undo=True)
            txt.insert("1.0", "{}")
            txt.pack(fill="both", expand=True)
            self.mapas[papel] = txt
            self.botao(area, "IMPORTAR MAPA JSON", lambda p=papel: self.importar_mapa(p)).pack(fill="x")
        mapas.rowconfigure(0, weight=1)
        tk.Label(cls, text="Placas: ESQUERDA, DIREITA, FRENTE, PROIBIDO_ESQUERDA, PROIBIDO_DIREITA, "
            "PROIBIDO_FRENTE, IGNORAR\nSemaforo: VERDE, AMARELO, VERMELHO, IGNORAR",
            wraplength=800, font=("Sans", -14)).pack()
        defaults = asdict(ConfigMaster())
        self.controles_tolerancia = []
        self.cfg_vars['validar_tolerancia_curva'] = tk.BooleanVar(value=defaults['validar_tolerancia_curva'])
        curvas = ["avanco_esquerda_m", "avanco_direita_m", "avanco_frente_m", "angulo_esquerda",
                  "angulo_direita", "esterco_esquerda_us", "esterco_direita_us", "antecipacao_esquerda",
                  "antecipacao_direita", "saida_m", "trim_us", "ganho_reta"]
        limites = [n for n in defaults if n not in curvas and n not in ('validar_tolerancia_curva', 'operacao_semaforo', 'parar_sinalizacao', 'teste_e_semaforo', 'teste_d_semaforo', 'confianca', 'confiancas_classes', 'areas_minimas_classes', 'larguras_minimas_classes', 'bno_retas', 'modo_competicao')]
        self.cfg_vars['operacao_semaforo'] = tk.BooleanVar(value=defaults['operacao_semaforo'])
        self.cfg_vars['parar_sinalizacao'] = tk.BooleanVar(value=defaults['parar_sinalizacao'])
        self.cfg_vars['teste_e_semaforo'] = tk.BooleanVar(value=defaults['teste_e_semaforo'])
        self.cfg_vars['teste_d_semaforo'] = tk.BooleanVar(value=defaults['teste_d_semaforo'])
        self.cfg_vars['modo_competicao'] = tk.BooleanVar(value=defaults['modo_competicao'])
        self.semaforo_testes = {}
        self.rotulos = {
            "avanco_esquerda_m": "Avanco antes E (cm)", "avanco_direita_m": "Avanco antes D (cm)",
            "avanco_frente_m": "Travessia frente (cm)", "angulo_esquerda": "Alvo E (graus)",
            "angulo_direita": "Alvo D (graus)", "esterco_esquerda_us": "Esterco E (us)",
            "esterco_direita_us": "Esterco D (us)", "antecipacao_esquerda": "Antecipacao E (graus)",
            "antecipacao_direita": "Antecipacao D (graus)", "saida_m": "Avanco apos curva (cm)",
            "trim_us": "Trim reto (us)", "ganho_reta": "Ganho rumo BNO (us/grau)",
            "seguir_borda": "Seguir borda (opcional)", "semaforos_percurso": "Parar tambem no amarelo",
            "confirmar_frames": "Quadros para confirmar placa/verde",
            "sumir_frames": "Quadros sem ver a placa (2..60)",
            "confianca": "Confianca minima (0..1)", "mm_por_pulso": "Hall (mm por pulso)",
            "rearmar_m": "Ignorar placas apos manobra (m)",
            "timeout_curva_s": "Tempo maximo da curva (s)",
            "timeout_borda_s": "Prazo para borda da saida (s)",
            "timeout_visao_s": "Imagem vencida apos (s)",
            "timeout_hall_s": "Parar sem pulsos apos (s)",
            "tempo_max_s": "Tempo maximo da sessao (s)",
            "distancia_max_m": "Distancia maxima estimada (m)",
            "proibido_esquerda": "Proibido E: alternativa",
            "proibido_direita": "Proibido D: alternativa",
            "proibido_frente": "Sentido proibido: opcao na Operacao",
            "modo_competicao": "Modo competicao",
        }
        for aba_nome, nomes in (("Curvas", curvas), ("Limites", limites)):
            area = self.abas[aba_nome].conteudo
            for i, nome in enumerate(nomes):
                valor = valor_interface(nome, defaults[nome])
                cell = tk.Frame(area)
                cell.grid(row=i // 3, column=i % 3, sticky="nsew", padx=5, pady=3)
                area.columnconfigure(i % 3, weight=1)
                texto = self.rotulos.get(nome, nome.replace("_", " "))
                tk.Label(cell, text=texto, font=("Sans", -13), wraplength=255).pack(anchor="w")
                var = tk.BooleanVar(value=valor) if type(valor) is bool else tk.StringVar(value=str(valor))
                self.cfg_vars[nome] = var
                if type(valor) is bool:
                    entrada = tk.Checkbutton(cell, text="Ativar", variable=var)
                elif nome == "proibido_frente":
                    entrada = tk.Label(cell,text="Conforme checkbox Operacao",fg="#b71c1c",font=("Sans",-14,"bold"))
                elif isinstance(valor, str):
                    lado = nome.removeprefix("proibido_").upper()
                    entrada = ttk.Combobox(cell, textvariable=var, state="readonly", width=15,
                        values=[v for v in ("PARAR", "FRENTE", "ESQUERDA", "DIREITA") if v != lado])
                else:
                    entrada = tk.Spinbox(cell, textvariable=var, from_=-60, to=2000,
                                         increment=1 if nome in CAMPOS_CM or type(valor) is int else .05, width=13, font=("Sans", -16))
                entrada.pack(fill="x")
                if nome=='sumir_frames':
                    entrada.config(from_=2,to=60,increment=1)
                    self.controles_sumir.append(entrada)
        linha_quadros=self.criar_ajuste_sumir(self.abas['Operacao'].conteudo)
        self.criar_tolerancia(self.abas['Limites'].conteudo).grid(row=(len(limites)+2)//3,column=0,columnspan=3,sticky='w')
        self.criar_tolerancia(self.abas['Operacao'].conteudo).pack(fill='x',before=self.guia_btn)
        linha_quadros.pack(fill='x',before=self.guia_btn)
        self.semaforo_operacao = tk.Checkbutton(op, text='Aguardar semaforo verde',
            variable=self.cfg_vars['operacao_semaforo'], font=('Sans', -14))
        self.semaforo_operacao.pack(fill='x',before=self.guia_btn)
        self.parar_sinais_check=tk.Checkbutton(op,text='Parar: sentido proibido / semaforo vermelho',
            variable=self.cfg_vars['parar_sinalizacao'],font=('Sans',-14,'bold'))
        self.parar_sinais_check.pack(fill='x',before=self.guia_btn)
        excluir_widget_do_gesto_saida(self.parar_sinais_check)
        excluir_widget_do_gesto_saida(self.semaforo_operacao)
        self.competicao_check=tk.Checkbutton(op,text='MODO COMPETICAO',
            variable=self.cfg_vars['modo_competicao'],font=('Sans',-14,'bold'),fg='#b00020')
        self.competicao_check.pack(fill='x',before=self.guia_btn)
        excluir_widget_do_gesto_saida(self.competicao_check)
        tk.Label(self.abas["Ajuda"].conteudo, text=INSTRUCOES, justify="left", wraplength=800,
                 font=("Sans", -15)).pack(anchor="nw")
        for lado, nome in (('ESQUERDA', 'Teste E'), ('DIREITA', 'Teste D')):
            pagina = PaginaRolavel(self.nb, padx=8, pady=4)
            self.nb.add(pagina, text=nome)
            self.abas[nome] = pagina
            aba=pagina.conteudo
            tk.Label(aba, text='TESTE: AVANCO + CURVA PARA ' + lado, font=('Sans', -18, 'bold')).pack()
            tk.Label(aba, text='Confirma somente a placa ' + lado + '. Ao sumir: contagem → avanço → curva → parada.\n'
                     'Ao abrir: alinha a direcao, sem tracao. Para andar: PREPARAR VISAO e START (BNO/Hall + 5s neutro).',
                     wraplength=800, font=('Sans', -13)).pack()
            grade = tk.Frame(aba);grade.pack(fill='x')
            for i, campo in enumerate(('avanco_' + lado.lower() + '_m', 'angulo_' + lado.lower(),
                                       'esterco_' + lado.lower() + '_us', 'antecipacao_' + lado.lower())):
                cell = tk.Frame(grade);cell.grid(row=i//2,column=i%2,sticky='ew',padx=5)
                grade.columnconfigure(i%2,weight=1)
                tk.Label(cell,text=self.rotulos[campo],font=('Sans',-13)).pack(anchor='w')
                w=tk.Spinbox(cell,textvariable=self.cfg_vars[campo],from_=0,to=2000,increment=1,font=('Sans',-16))
                w.pack(fill='x');self.controles_testes.append(w)
            self.criar_ajuste_sumir(aba).pack(fill='x')
            self.criar_tolerancia(aba).pack(fill='x')
            opcoes=tk.Frame(aba);opcoes.pack()
            campo_semaforo='teste_e_semaforo' if lado=='ESQUERDA' else 'teste_d_semaforo'
            farol=tk.Checkbutton(opcoes,text='Aguardar semaforo verde',variable=self.cfg_vars[campo_semaforo],font=('Sans',-14))
            farol.pack(anchor='w');excluir_widget_do_gesto_saida(farol);self.controles_testes.append(farol)
            self.semaforo_testes[lado]=farol
            real=tk.Checkbutton(opcoes,text='MOVIMENTO REAL (START 2s)',variable=self.real,font=('Sans',-14,'bold'))
            real.pack();excluir_widget_do_gesto_saida(real);self.controles_testes.append(real)
            tela=tk.Frame(aba,bg='#20252b',height=60);tela.pack(fill='both',expand=True);tela.pack_propagate(False)
            preview=tk.Label(tela,text='Aguardando preparo da visao',bg='#20252b',fg='white');preview.pack(fill='both',expand=True)
            aviso=tk.Frame(tela,bg='black')
            texto=tk.Label(aviso,bg='black',fg='#ff3030',font=('Sans',-21,'bold'),wraplength=790);texto.pack(fill='x')
            numero=tk.Label(aviso,bg='black',fg='#ff3030',font=('Sans',-38,'bold'));numero.pack(fill='x')
            tk.Label(aba,textvariable=self.telemetria,font=('Sans',-12),wraplength=810,height=2).pack()
            tk.Label(aba,textvariable=self.leitura_caixas,font=('Sans',-16,'bold'),wraplength=810,height=2).pack()
            self.testes_ui[lado]=(pagina,preview,aviso,texto,numero)

        self.aba_stanley = tk.Frame(self.nb, bg='#11151a')
        self.nb.add(self.aba_stanley,text='Stanley')
        self.abas['Stanley'] = self.aba_stanley
        ampliar_checkboxes(self.root)

    def stanley_disponivel(self):
        return (not self.fechando and not self.aviso_parada and self.nb.select()==str(self.aba_stanley)
                and not (self.sessao and self.sessao.is_alive())
                and self.alinhamento is None)

    def abrir_stanley(self):
        if not self.stanley_disponivel() or self.stanley_app:
            return
        from stanley_teste import Aplicacao as Stanley
        from _stanley_controle import carregar
        caminho = self.config_path.with_name('STANLEY_MONTAGEM.json')
        try:
            ajustes = carregar(caminho)
            self.stanley_app = Stanley(self.aba_stanley,self.qa or self.somente_simulacao,
                ajustes,permitir_atuacao=not(self.qa or self.somente_simulacao),
                embutido=True,montagem_path=caminho,pode_usar=self.stanley_disponivel,qa=self.qa)
        except Exception as exc:
            self.estado.set('STANLEY: '+str(exc))
            messagebox.showerror('Stanley',str(exc))

    def parar_stanley(self):
        if not self.stanley_app:
            return True
        self.stanley_app._parar_camera()
        self.stanley_app._fechar_aviso()
        self.stanley_app._fechar_log('retorno ao MASTER')
        return self.stanley_app.camera is None and not self.stanley_app.atuacao.aberta

    def _config(self):
        return converter_config({n: v.get() for n, v in self.cfg_vars.items()})

    def criar_tolerancia(self,parent):
        w=tk.Checkbutton(parent,text='Validar tolerancia da curva (±3 graus)',
            variable=self.cfg_vars['validar_tolerancia_curva'],font=('Sans',-14))
        excluir_widget_do_gesto_saida(w)
        self.controles_tolerancia.append(w)
        return w

    def criar_ajuste_sumir(self,parent):
        linha=tk.Frame(parent)
        tk.Label(linha,text='Quadros sem ver a placa (2..60):',font=('Sans',-14)).pack(side='left')
        spin=tk.Spinbox(linha,textvariable=self.cfg_vars['sumir_frames'],from_=2,to=60,increment=1,width=4,font=('Sans',-16))
        spin.pack(side='left',padx=6)
        salvar=tk.Button(linha,text='SALVAR QUADROS',command=self.salvar_quadros,font=('Sans',-13,'bold'),pady=2)
        salvar.pack(side='left')
        for w in (spin,salvar):
            excluir_widget_do_gesto_saida(w);self.controles_sumir.append(w)
        return linha

    def salvar_quadros(self):
        if self.sessao and self.sessao.is_alive():
            self.estado.set('Finalize a sessao antes de alterar os quadros');return
        try:
            n=int(self.cfg_vars['sumir_frames'].get())
            ConfigMaster(sumir_frames=n).validar()
            payload=json.loads(self.config_path.read_text(encoding='utf-8')) if self.config_path.exists() else {'schema':1,'config':{},'modelos':{}}
            if payload.get('schema')!=1:raise ValueError('Schema MASTER desconhecido')
            cfg=ConfigMaster(**legado_master(payload['config'])).validar()
            payload['config']=asdict(replace(cfg,sumir_frames=n).validar())
            salvar_config(self.config_path,payload)
        except Exception as exc:
            self.estado.set('Quadros nao salvos: '+str(exc));return
        self.estado.set(f'{n} quadros sem ver a placa SALVOS — comum a Operacao/Teste E/Teste D')

    def editar_confiancas(self, papel):
        if self.sessao and self.sessao.is_alive():
            return
        if self.editor_confiancas and self.editor_confiancas.winfo_exists():
            self.editor_confiancas.lift();return
        try:
            from _master_guiada import nomes_classes
            caminho=self.modelos[papel].get()
            chave=sha(caminho)
            mapa=interpretar_mapa(self.mapas[papel].get('1.0','end'),papel)
            nomes=nomes_classes(caminho,{str(i):a for i,a in enumerate(mapa)})
            cfg=self._config()
        except Exception as exc:
            self.estado.set('Selecione o modelo e confira Classes: '+str(exc));return
        janela=tk.Toplevel(self.root);self.editor_confiancas=janela
        janela.title('Confianca e tamanho por classe — '+papel);janela.geometry('853x480')
        janela.transient(self.root)
        if not self.qa:
            configurar_janela_touch(janela)
        tk.Label(janela,text=papel.upper()+' — CONFIANCA E LARGURA MINIMAS POR ID',font=('Sans',-20,'bold')).pack()
        tk.Label(janela,text=Path(caminho).name,font=('Sans',-14)).pack()
        tk.Label(janela,text='0,60 = 60%. APLICAR: rascunho. SALVAR: grava e mantem apos fechar.',font=('Sans',-14)).pack()
        tk.Label(janela,text='Largura = base da caixa no RGB original (px); 0 desativa. Area antiga exige novo ajuste.',font=('Sans',-13)).pack()
        valores=cfg.confiancas_classes.get(papel,{}).get(chave,{})
        variaveis={str(i):tk.StringVar(value=str(valores.get(str(i),cfg.confianca))) for i in range(len(mapa))}
        self.confianca_editor_vars=variaveis
        areas=cfg.larguras_minimas_classes.get(papel,{}).get(chave,{})
        areas_vars={str(i):tk.StringVar(value=str(areas.get(str(i),0.))) for i in range(len(mapa))}
        self.largura_editor_vars=areas_vars
        area=tk.Frame(janela);area.pack(fill='both',expand=True)
        pagina=[0];aviso=tk.StringVar();tk.Label(janela,textvariable=aviso,fg='red').pack()
        def desenhar():
            for w in area.winfo_children():w.destroy()
            tk.Label(area,text=f'Classes {pagina[0]*6+1} a {min(len(mapa),(pagina[0]+1)*6)} de {len(mapa)}',font=('Sans',-14)).pack()
            tk.Label(area,text='ID / nome / acao                                  Confianca       Largura min. (px)',font=('Sans',-14)).pack()
            for i in range(pagina[0]*6,min(len(mapa),(pagina[0]+1)*6)):
                linha=tk.Frame(area);linha.pack(fill='x',padx=12,pady=3)
                tk.Label(linha,text=f'{i}: {nomes.get(str(i),mapa[i])} ({mapa[i]})',font=('Sans',-14),anchor='w',width=58).pack(side='left')
                tk.Spinbox(linha,textvariable=variaveis[str(i)],from_=.05,to=1.,increment=.05,width=6,font=('Sans',-20)).pack(side='left')
                tk.Spinbox(linha,textvariable=areas_vars[str(i)],from_=0,to=640,increment=5,width=6,font=('Sans',-20)).pack(side='left',padx=8)
        def trocar(delta):
            pagina[0]=max(0,min((len(mapa)-1)//6,pagina[0]+delta));desenhar()
        def aplicar(persistir=False):
            try:
                v={i:float(x.get().replace(',','.')) for i,x in variaveis.items()}
                dados=json.loads(self.cfg_vars['confiancas_classes'].get())
                dados.setdefault(papel,{})[chave]=v
                tamanhos=json.loads(self.cfg_vars['larguras_minimas_classes'].get())
                tamanhos.setdefault(papel,{})[chave]={i:float(x.get().replace(',','.')) for i,x in areas_vars.items()}
                replace(cfg,confiancas_classes=dados,larguras_minimas_classes=tamanhos).validar()
                if persistir:
                    if sha(caminho)!=chave:raise ValueError('Modelo mudou durante edicao; reabra o editor')
                    self.salvar_ajustes_classes(papel,caminho,mapa,dados[papel][chave],tamanhos[papel][chave])
                self.cfg_vars['confiancas_classes'].set(json.dumps(dados))
                self.cfg_vars['larguras_minimas_classes'].set(json.dumps(tamanhos))
            except Exception as exc:aviso.set(str(exc));return
            if persistir:self.estado.set(papel.upper()+': confianca e largura SALVAS — permanecem apos fechar')
            janela.destroy();self.editor_confiancas=None
        botoes=tk.Frame(janela);botoes.pack(fill='x')
        for texto,cmd in (('ANTERIOR',lambda:trocar(-1)),('PROXIMA',lambda:trocar(1)),('CANCELAR',janela.destroy),('APLICAR',aplicar),('SALVAR',lambda:aplicar(True))):
            self.botao(botoes,texto,cmd).pack(side='left',expand=True,fill='x')
        desenhar();janela.grab_set()

    def salvar_ajustes_classes(self,papel,caminho,mapa,confiancas,larguras):
        """Grava somente o modelo/papel editado, relendo a configuracao atual."""
        chave=sha(caminho)
        payload=json.loads(self.config_path.read_text(encoding='utf-8')) if self.config_path.exists() else {'schema':1,'config':{},'modelos':{}}
        if payload.get('schema')!=1:raise ValueError('Schema MASTER desconhecido')
        atual=ConfigMaster(**legado_master(payload['config'])).validar()
        dados=asdict(atual)
        dados['confiancas_classes'].setdefault(papel,{})[chave]=dict(confiancas)
        dados['larguras_minimas_classes'].setdefault(papel,{})[chave]=dict(larguras)
        novo=ConfigMaster(**dados).validar();novo.limites_largura(papel,chave)
        payload['config']=asdict(novo)
        payload.setdefault('modelos',{}).setdefault(papel,{}).update({'caminho':str(caminho),'sha256':chave,'mapa':{str(i):a for i,a in enumerate(mapa)}})
        salvar_config(self.config_path,payload)

    def _modelos(self):
        if self.catalogo_pendente or not self.arquitetura:
            raise ValueError("Aguarde a identificacao do AI HAT e atualize a lista de modelos")
        if any(Path(v.get()).resolve() not in self.compativeis for v in self.modelos.values()):
            raise ValueError("Selecione os dois modelos no catalogo compativel")
        modelos=[ModeloMaster(self.modelos[p].get(), interpretar_mapa(self.mapas[p].get("1.0", "end"), p), p).validar()
                for p in ("placas", "farol")]
        cfg=self._config()
        for m in modelos:cfg.limites_largura(m.papel,sha(m.caminho))
        return modelos

    def _carregar(self):
        if not self.config_path.exists():
            return
        try:
            obj = json.loads(self.config_path.read_text(encoding="utf-8"))
            if obj.get("schema") != 1:
                raise ValueError("Schema MASTER desconhecido")
            dados=legado_master(obj['config'])
            ConfigMaster(**dados).validar()
            for n, v in dados.items():
                self.cfg_vars[n].set(valor_interface(n, v))
            for p, m in obj["modelos"].items():
                self.selecoes_salvas[p] = m["caminho"]
                if Path(m["caminho"]).is_file() and sha(m["caminho"]) == m["sha256"]:
                    self._set_mapa(p, m["mapa"])
                else:
                    self.estado.set("HEF alterado/ausente: confira e preencha novamente o mapa de classes")
        except Exception as exc:
            self.estado.set("Configuracao nao carregada: " + str(exc))

    def perfil_ocupado(self):
        return bool(self.fechando or self.guia or self.alinhamento or (self.sessao and self.sessao.is_alive()))

    def sincronizar_perfil(self, perfil):
        atual=self._config()
        novo=aplicar_master(atual,perfil)
        sujos=delta_master(atual,self.perfil_cfg) if self.perfil_cfg else {}
        for n,v in asdict(novo).items():
            chave=n
            if n.startswith('antecipacao_'):
                from _perfil_movimento import chave_curva
                lado=n.removeprefix('antecipacao_');chave=chave_curva(lado,getattr(atual,'angulo_'+lado))
            if chave not in sujos:self.cfg_vars[n].set(valor_interface(n,v))
        self.perfil_cfg=novo

    def publicar_config_master(self,cfg):
        atual=carregar_perfil(self.config_path.parent)
        if self.perfil_cfg:
            d={}
            for lado in ('esquerda','direita'):
                if (getattr(cfg,'angulo_'+lado)!=getattr(self.perfil_cfg,'angulo_'+lado)
                        and getattr(cfg,'antecipacao_'+lado)==getattr(self.perfil_cfg,'antecipacao_'+lado)):
                    d['antecipacao_'+lado]=atual.curva(lado,getattr(cfg,'angulo_'+lado),0.)
            cfg=replace(cfg,**d)
        perfil=publicar_parametros(delta_master(cfg,self.perfil_cfg),'MASTER',self.config_path.parent)
        novo=aplicar_master(cfg,perfil)
        self.perfil_cfg=novo
        for n,v in asdict(novo).items():self.cfg_vars[n].set(valor_interface(n,v))
        return novo

    def _set_mapa(self, p, mapa):
        self.mapas[p].delete("1.0", "end")
        self.mapas[p].insert("1.0", json.dumps(mapa, ensure_ascii=False, indent=2))

    def atualizar_modelos(self):
        if not self.consultar_hardware:
            self.catalogo_status.set("DEMO/QA — nenhum AI HAT consultado")
            return
        if self.catalogo_pendente or (self.sessao and self.sessao.is_alive()):
            return
        self.catalogo_pendente = True
        self.catalogo_status.set("Identificando AI HAT e conferindo pacotes...")
        self.atualizar_modelos_btn.config(state="disabled")
        for combo in self.combos.values():
            combo.config(state="disabled", values=())
        def consultar():
            try:
                self.resultados_catalogo.put(catalogo_master(MODELOS))
            except Exception as exc:
                self.resultados_catalogo.put((None, [], [f"{type(exc).__name__}: {exc}"]))
        threading.Thread(target=consultar, daemon=True).start()

    def _aplicar_catalogo(self, resultado):
        self.arquitetura, modelos, rejeitados = resultado
        self.catalogo_pendente = False
        self.compativeis = {m.caminho.resolve() for m in modelos}
        valores = [str(m.caminho) for m in modelos]
        self.caminhos_por_rotulo = {}
        for m in modelos:
            rotulo = rotulo_modelo(m.rotulo, self.root)
            if rotulo in self.caminhos_por_rotulo:
                rotulo = rotulo_modelo(m.rotulo + f" [{len(self.caminhos_por_rotulo) + 1}]", self.root)
            self.caminhos_por_rotulo[rotulo] = str(m.caminho)
        por_caminho = {v: k for k, v in self.caminhos_por_rotulo.items()}
        for papel, combo in self.combos.items():
            candidato = self.modelos[papel].get() or self.selecoes_salvas.get(papel, "")
            atual = next((v for v in valores if candidato and Path(v).resolve() == Path(candidato).resolve()), "")
            self.modelos[papel].set(atual)
            self.rotulos_modelos[papel].set(por_caminho.get(atual, ""))
            if not atual:
                self._set_mapa(papel, {})
            combo.config(values=list(self.caminhos_por_rotulo), state="readonly" if valores else "disabled")
        self.selecoes_salvas.clear()
        self.atualizar_modelos_btn.config(state="normal")
        if self.arquitetura:
            self.catalogo_status.set(f"AI HAT: {self.arquitetura.upper()} | {len(modelos)} modelo(s) compativel(is)")
            if not modelos:
                self.estado.set("Nenhum HEF compativel encontrado em modelos/")
        else:
            self.catalogo_status.set("AI HAT nao identificado — selecao bloqueada")
            self.estado.set("Nao foi possivel consultar modelos: " + (rejeitados[0] if rejeitados else "erro desconhecido"))
        self.erros_catalogo = rejeitados
        if self.guia:
            self.guia.atualizar_catalogo()

    def selecionar_modelo(self, papel):
        self.modelos[papel].set(self.caminhos_por_rotulo.get(self.rotulos_modelos[papel].get(), ""))
        if self.auto_mapa(papel):
            self.estado.set(papel.upper() + ': ' + Path(self.modelos[papel].get()).parent.name + ' — classes lidas')

    def abrir_guia(self):
        if self.sessao and self.sessao.is_alive():
            self.estado.set("Finalize a sessao antes de alterar a configuracao")
            return
        if self.guia:
            self.guia.janela.lift()
            return
        from _master_guiada import ConfiguracaoGuiada
        self.guia = ConfiguracaoGuiada(self)

    def alterar_sem_borda(self):
        if self.sessao and self.sessao.is_alive():
            self.sem_borda.set(not self.cfg_vars['seguir_borda'].get())
            self.estado.set('Finalize a sessao antes de alterar o acompanhamento da borda')
            return
        self.cfg_vars['seguir_borda'].set(not self.sem_borda.get())

    def mostrar_aviso(self, aviso):
        texto, numero = aviso
        for _, _, frame, rotulo, digito in self.testes_ui.values():
            rotulo.config(text=texto);digito.config(text=numero)
            if texto:
                frame.place(relx=.5,rely=.5,anchor='center',relwidth=.98);frame.lift()
            else:
                frame.place_forget()
        if texto:
            self.aviso_texto.config(text=texto)
            self.aviso_numero.config(text=numero, font=('Sans', -64 if numero.isdigit() else -27, 'bold'))
            self.aviso_frame.place(relx=.5, rely=.5, anchor='center', relwidth=.98)
            self.aviso_frame.lift()
        else:
            self.aviso_frame.place_forget()

    def auto_mapa(self, papel):
        self._set_mapa(papel, {})
        try:
            self._set_mapa(papel, mapa_metadata(self.modelos[papel].get(), papel))
            self.estado.set("Mapa lido do metadata de " + papel + " — confira os IDs na aba Classes")
            return True
        except Exception as exc:
            self.estado.set(str(exc))
            return False

    def importar_mapa(self, papel):
        caminho = filedialog.askopenfilename(filetypes=[("Mapa de classes MASTER", "*.json")])
        if caminho:
            try:
                texto = Path(caminho).read_text(encoding="utf-8-sig")
                mapa = interpretar_mapa(texto, papel)
                self._set_mapa(papel, {str(i): a for i, a in enumerate(mapa)})
            except Exception as exc:
                messagebox.showerror("Mapa invalido", str(exc))

    def salvar(self):
        try:
            cfg = self._config()
            modelos = self._modelos()
            cfg = self.publicar_config_master(cfg)
            salvar_config(self.config_path, {"schema": 1, "config": asdict(cfg), "modelos": {
                m.papel: {"caminho": m.caminho, "sha256": sha(m.caminho),
                    "mapa": {str(i): a for i, a in enumerate(m.acoes)}} for m in modelos}})
            self.estado.set("Configuracao salva — parametros de movimento compartilhados")
            return cfg, modelos
        except Exception as exc:
            messagebox.showerror("MASTER — configuracao invalida", str(exc))
            return None

    def registrar(self, evento, **dados):
        if not self.registro:
            return True
        try:
            self.registro.send(evento,**dados)
            return True
        except Exception as exc:
            self.log_erro = str(exc)
            return False

    def verificar_log(self):
        if self.log_erro:
            raise RuntimeError('Falha de log: '+self.log_erro)
        if self.registro:
            self.registro.check()

    def _novo_log(self, tipo, cfg):
        from _master_registro import RegistroMaster
        if self.registro and not self.registro.closed:
            self.registro.close()
        self.log_erro = None
        self.registro = None
        self.log_path = None
        self.registro = RegistroMaster(self.config_path.parent/'master_sessoes')
        self.log_path = self.registro.path
        self.sessao_avisada = None
        self.registrar('sessao',tipo=tipo,configuracao=asdict(cfg),movimento_real=tipo=='REAL')
        self.verificar_log()

    def mostrar_parada(self,dados):
        if self.aviso_parada:
            return
        from _master_aviso import AvisoParada
        dados=dict(dados,log=str(self.log_path) if self.log_path else 'Log nao pode ser criado')
        self.registrar('aviso_parada',**dados)
        self.aviso_parada=AvisoParada(self.root,dados,self.confirmar_parada)
        self._bloquear(True)

    def confirmar_parada(self):
        if self.sessao and self.sessao.is_alive():
            return
        self.registrar('aviso_confirmado',acao='ciencia; nenhuma retomada automatica')
        if self.registro and not self.registro.closed:
            try:self.registro.close()
            except Exception as exc:
                self.log_erro=str(exc)
                # A falha de armazenamento deve ser lida antes de liberar.
                if self.aviso_parada and not self.aviso_parada.dados.get('falha_fechamento_lida'):
                    self.aviso_parada.dados['falha_fechamento_lida']=True
                    self.aviso_parada.status.set('LOG NAO FINALIZADO: '+str(exc)+' — leia e confirme OK novamente')
                    return
        if self.aviso_parada:
            self.aviso_parada.fechar();self.aviso_parada=None
        self._bloquear(False)
        self.atualizar_start()
        if self.fechar_apos_aviso:
            self.fechando=True;self._aguardar_fim()

    def verificar_encerramento(self):
        s=self.sessao
        if not s:return
        final=getattr(s,'encerramento',None)
        if s is not self.sessao_avisada and (final is not None or not s.is_alive()):
            ocorreu=bool(final or getattr(s,'erro',None) or s.iniciar.is_set() or getattr(s,'ident',None))
            if ocorreu:
                self.sessao_avisada=s
                dados=final or dict(erro=getattr(s,'erro',None),motivo=getattr(s,'erro',None) or s.estado,
                    fase=getattr(getattr(s,'missao',None),'estado',s.estado),telemetria=s.telemetria,
                    saidas='Sessao encerrada; consulte o registro')
                self.mostrar_parada(dados)
        if self.aviso_parada:self.aviso_parada.pronto(not s.is_alive())

    def _bloquear(self, sim):
        for w in self.controles_tolerancia:w.config(state='disabled' if sim else 'normal')
        for w in self.controles_sumir:w.config(state='disabled' if sim else 'normal')
        for w in self.controles_classes:
            w.config(state='disabled' if sim else 'normal')
        atual=self.nb.select()
        for aba in self.nb.tabs():
            self.nb.tab(aba, state='disabled' if sim and aba != atual and aba != str(self.abas['Operacao']) else 'normal')
        for w in self.controles_testes:
            w.config(state='disabled' if sim or (self.somente_simulacao and isinstance(w,tk.Checkbutton)) else 'normal')
        for b in (self.preparar_btn, self.demo_btn, self.modo_real, self.sem_borda_btn, self.semaforo_operacao, self.parar_sinais_check, self.competicao_check, self.atualizar_modelos_btn, self.guia_btn):
            b.config(state="disabled" if sim else "normal")
        if self.somente_simulacao:
            self.modo_real.config(state="disabled")

    def ao_mudar_aba(self, event=None):
        if self.aviso_parada:
            return
        if self.nb.select()==str(self.aba_stanley):
            self.estado_label.pack_forget()
            self.rodape.pack_forget()
        else:
            self.estado_label.pack(fill='x',before=self.nb)
            self.rodape.pack(side='bottom',fill='x',padx=5,pady=5,before=self.nb)
            if not self.parar_stanley():
                self.estado.set('ENCERRANDO STANLEY; aguarde liberar a camera')
                self.root.after(100,self.ao_mudar_aba)
                return
        if self.fechando or (self.sessao and self.sessao.is_alive()):
            return
        self.sessao = None
        lado = next((lado for lado, ui in self.testes_ui.items() if str(ui[0]) == self.nb.select()), None)
        if self.nb.select()==str(self.aba_stanley):
            self.liberar_alinhamento(self.abrir_stanley)
        else:
            self.liberar_alinhamento((lambda: self.alinhar_teste(lado)) if lado else None)

    def alinhar_teste(self, lado):
        if self.aviso_parada:
            self.aviso_parada.focar()
            return
        if not self.parar_stanley():
            self.root.after(100,lambda: self.alinhar_teste(lado))
            return
        if (self.fechando or str(self.testes_ui[lado][0]) != self.nb.select()
                or (self.sessao and self.sessao.is_alive())):
            return
        if self.qa or self.somente_simulacao:
            self.estado.set('SIMULACAO: DIRECAO RETA — NENHUM PWM')
            return
        try:
            trim = int(self.cfg_vars['trim_us'].get())
            self.alinhamento = AlinhamentoDirecao(trim)
            self.alinhamento.start()
        except Exception as exc:
            self.alinhamento = None
            self.estado.set('NAO FOI POSSIVEL ALINHAR: ' + str(exc))

    def liberar_alinhamento(self, depois=None):
        self.alinhamento_geracao += 1
        geracao = self.alinhamento_geracao
        executar = (lambda: depois() if geracao == self.alinhamento_geracao else None) if depois else None
        self.apos_alinhamento = executar
        if self.alinhamento:
            self.alinhamento.parar.set()
        elif depois:
            self.apos_alinhamento = None
            self.root.after(0, executar)

    def preparar(self):
        if self.aviso_parada:
            self.aviso_parada.focar()
            return
        if not self.parar_stanley():
            self.estado.set("ENCERRANDO STANLEY; aguarde liberar a camera")
            return
        if self.alinhamento:
            self.liberar_alinhamento(self.preparar)
            return
        if self.somente_simulacao:
            self.demo()
            return
        if self.sessao and self.sessao.is_alive():
            return
        r = self.salvar()
        if r is None:
            return
        cfg, modelos = r
        teste_lado=next((lado for lado,ui in self.testes_ui.items() if str(ui[0])==self.nb.select()),None)
        try:
            self._novo_log("REAL" if self.real.get() else "DIAGNOSTICO", cfg)
        except Exception as exc:
            self.mostrar_parada(dict(erro=str(exc),motivo='Nao foi possivel abrir o log: '+str(exc),fase='PREPARACAO',saidas='Nenhum hardware foi aberto'))
            self.aviso_parada.pronto(True)
            return
        self.registrar("modelos", modelos=[dict(papel=m.papel, caminho=m.caminho, sha256=sha(m.caminho),
                                              acoes=m.acoes) for m in modelos])
        self.registrar('modo_teste',lado=teste_lado)
        self.sessao = SessaoMaster(cfg, *modelos, permitir_atuacao=self.real.get(), registrar=self.registrar,teste_lado=teste_lado,stanley_path=self.config_path.with_name("STANLEY_MONTAGEM.json"),verificar_log=self.verificar_log)
        self._bloquear(True)
        if self.nb.select()==str(self.abas["Operacao"]):self.abas["Operacao"].canvas.yview_moveto(0)
        self.sessao.start()

    def demo(self):
        if self.aviso_parada:
            self.aviso_parada.focar()
            return
        if not self.parar_stanley():
            self.estado.set("ENCERRANDO STANLEY; aguarde liberar a camera")
            return
        if self.alinhamento:
            self.liberar_alinhamento(self.demo)
            return
        if self.sessao and self.sessao.is_alive():
            return
        try:
            cfg = self._config()
            self._novo_log("DEMO", cfg)
            lado=next((lado for lado,ui in self.testes_ui.items() if str(ui[0])==self.nb.select()),None)
            self.sessao = Demo(cfg, self.registrar,teste_lado=lado)
            self._bloquear(True)
            self.sessao.start()
        except Exception as exc:
            messagebox.showerror("Demo", str(exc))

    def press_start(self, event=None):
        if self.aviso_parada:return
        if (isinstance(self.sessao, SessaoMaster) and self.sessao.is_alive() and self.sessao.pronto
                and not self.sessao.iniciar.is_set()):
            self.pressionou = time.monotonic()

    def release_start(self, event=None):
        if self.aviso_parada:return
        if self.pressionou is None:
            return
        duracao = time.monotonic() - self.pressionou
        self.cancel_start()
        if duracao >= 2 and self.sessao and self.sessao.is_alive():
            self.registrar("start_humano", hold_s=duracao, movimento_real=self.sessao.permitir_atuacao)
            try:self.verificar_log()
            except Exception as exc:
                self.sessao.erro=str(exc);self.sessao.parar.set()
                self.estado.set('FALHA DE LOG — START CANCELADO')
                return
            self.sessao.iniciar.set()
        self.atualizar_start()

    def cancel_start(self):
        self.pressionou = None
        self.atualizar_start()

    def atualizar_start(self):
        s = self.sessao
        texto, cor, estado = 'PREPARE A VISAO', '#d9d9d9', 'disabled'
        if s and s.is_alive():
            if s.parar.is_set():
                texto, cor = 'ENCERRANDO...', '#e5a832'
            elif isinstance(s, Demo) or s.iniciar.is_set():
                texto, cor = 'EM EXECUCAO', '#238348'
            elif s.pronto:
                texto, estado = 'START — SEGURE 2s', 'normal'
            else:
                texto = 'PREPARANDO VISAO...'
        elif s:
            texto = 'SESSAO ENCERRADA'
        if self.aviso_parada:
            texto,cor,estado="LEIA O MOTIVO / OK", "#e5a832", "disabled"
        self.start_btn.config(text=texto, bg=cor, activebackground=cor,
                              fg='white' if cor == '#238348' else 'black',
                              disabledforeground='white' if cor == '#238348' else '#444444', state=estado)

    def parar(self):
        self.parar_stanley()
        self.liberar_alinhamento()
        self.cancel_start()
        if self.sessao:
            self.sessao.motivo_parada='Programa fechado pelo operador' if self.fechar_apos_aviso else 'Parada solicitada pelo operador'
            self.registrar('parada_solicitada',motivo=self.sessao.motivo_parada)
            self.sessao.parar.set()
        self.atualizar_start()
        self.estado.set("PARADA SOLICITADA")

    def tick(self):
        if self.fechando:
            return
        if self.alinhamento:
            alinhamento = self.alinhamento
            if alinhamento.is_alive():
                if not alinhamento.parar.is_set():
                    self.estado.set(alinhamento.estado)
            else:
                self.alinhamento = None
                depois, self.apos_alinhamento = self.apos_alinhamento, None
                if alinhamento.erro:
                    self.estado.set('FALHA AO ALINHAR: ' + alinhamento.erro)
                elif depois:
                    self.root.after(0, depois)
        try:
            self._aplicar_catalogo(self.resultados_catalogo.get_nowait())
        except queue.Empty:
            pass
        if self.sessao:
            # Writer health is also checked by the 50Hz runtime, independently of Tk.
            if self.sessao.is_alive():
                try:self.verificar_log()
                except Exception as exc:
                    # Na corrida de competicao a falha de log so e avisada.
                    if not getattr(self.sessao,'competindo',False):
                        self.sessao.erro=str(exc);self.sessao.parar.set()
            self.verificar_encerramento()
            self.estado.set(self.sessao.estado)
            self.telemetria.set(self.sessao.telemetria.split('\n',1)[0])
            visao=getattr(self.sessao,'visao',None)
            self.leitura_caixas.set(getattr(visao,'resumo','Inferencia: modo simulado\nCaixas: dados sinteticos'))
            if self.sessao.rgb is not None:
                img = Image.fromarray(self.sessao.rgb)
                img.thumbnail((max(1, self.preview.winfo_width()), max(1, self.preview.winfo_height())))
                self.foto = ImageTk.PhotoImage(img)
                self.preview.config(image=self.foto, text="")
                for lado, (_, preview, _, _, _) in self.testes_ui.items():
                    if preview.winfo_ismapped():
                        imagem=Image.fromarray(self.sessao.rgb)
                        imagem.thumbnail((max(1,preview.winfo_width()),max(1,preview.winfo_height())))
                        preview.foto=ImageTk.PhotoImage(imagem);preview.config(image=preview.foto,text='')
            aviso = getattr(self.sessao, 'aviso', ('',''))
            if not self.sessao.is_alive():
                self._bloquear(bool(self.aviso_parada))
                aviso = ('','')
            if 'Proibicao sem alternativa' in (getattr(self.sessao, 'erro', None) or ''):
                aviso = ('PLACA SEM MOVIMENTO DEFINIDO', '')
            self.mostrar_aviso(aviso)
        else:
            self.mostrar_aviso(('',''))
        self.atualizar_start()
        if self.pressionou is not None:
            falta = max(0, 2 - (time.monotonic() - self.pressionou))
            self.start_btn.config(text=f"SEGURE {falta:.1f}s" if falta else "SOLTE PARA INICIAR")
        self.root.after(60, self.tick)

    def fechar(self):
        if self.aviso_parada:
            self.fechar_apos_aviso=True;self.aviso_parada.focar()
            return
        if self.sessao and self.sessao is not self.sessao_avisada:
            self.fechar_apos_aviso=True;self.parar()
            self.verificar_encerramento()
            if self.sessao.is_alive() or self.aviso_parada:return
            self.sessao_avisada=self.sessao
        if self.guia:
            self.guia.cancelar()
        self.parar()
        self.fechando = True
        self._aguardar_fim()

    def _aguardar_fim(self):
        if ((self.sessao and self.sessao.is_alive())
                or (self.alinhamento and self.alinhamento.is_alive())
                or not self.parar_stanley()):
            self.root.after(50, self._aguardar_fim)
        else:
            if self.registro and not self.registro.closed:
                try:self.registro.close()
                except Exception:pass
            if self.stanley_app:
                self.stanley_app.encerrado = True
            self.root.destroy()


def self_test():
    cfg = ConfigMaster(avanco_esquerda_m=0, saida_m=0)
    m = MissaoMaster(cfg)
    m.iniciar(0., 5., 0)
    seq, t = 0, 0.
    for _ in range(cfg.confirmar_frames):
        seq += 1; t += .05
        m.observar(Observacao(seq, t, farol="VERDE", farol_avaliado=True), t, 5., 0)
    assert m.estado == "ANDANDO"
    p = Placa("ESQUERDA", (.7, .2, .9, .7))
    for _ in range(cfg.confirmar_frames):
        seq += 1; t += .05
        m.observar(Observacao(seq, t, (p,)), t, 5., 0)
    for _ in range(cfg.sumir_frames):
        seq += 1; t += .05
        m.observar(Observacao(seq, t), t, 5., 0)
    assert m.atualizar(t, 5., 0) == (False, 1500)
    assert m.aviso(t)[1] == '0.05s'
    seq += 1; t += .051
    m.observar(Observacao(seq, t), t, 5., 0)
    assert m.atualizar(t, 5., 0) == (True, cfg.esterco_esquerda_us)
    for i in range(1, 7):
        seq += 1; t += .05
        m.observar(Observacao(seq, t), t, (5 - 15 * i) % 360, i)
        m.atualizar(t, (5 - 15 * i) % 360, i)
    for _ in range(28):
        seq+=1;t+=.05
        m.observar(Observacao(seq,t),t,275.,6)
        m.atualizar(t,275.,6)
    assert m.completadas == 1 and m.estado == "ANDANDO" and m.instrucao is None
    print("MASTER_SELF_TEST_OK — sem dispositivos/PWM")
    return 0


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--simular", action="store_true", help="Demo sintetica, sem dispositivos/PWM")
    parser.add_argument("--qa", action="store_true", help="GUI 853x480, sem fullscreen")
    parser.add_argument("--self-test", action="store_true", help="Testar fluxo sem GUI/dispositivos")
    args = parser.parse_args()
    if args.self_test:
        return self_test()
    root = tk.Tk()
    if args.qa:
        root.geometry("853x480")
    app = Aplicacao(root, qa=args.qa, somente_simulacao=args.simular)
    if args.simular:
        root.after(100, app.demo)
    for sig in (signal.SIGTERM, signal.SIGINT):
        signal.signal(sig, lambda *_: root.after(0, app.fechar))
    root.mainloop()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
