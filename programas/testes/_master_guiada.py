"""Assistente de configuracao MASTER. Nao abre sensores nem solicita START."""
from dataclasses import asdict
import json
from pathlib import Path
import re
import tkinter as tk
from tkinter import filedialog, ttk

from _display_ui import excluir_widget_do_gesto_saida, configurar_janela_touch
from _master_estado import ACOES_FAROL, ACOES_PLACA, ConfigMaster, salvar_config
from _master_runtime import ModeloMaster, interpretar_mapa, mapa_metadata, sha
from _master_checkbox_ui import ampliar_checkboxes
from _master_seletor import configurar_seletor

ETAPAS = (
    'Como deseja usar o MASTER?', 'Escolha o modelo de placas', 'Confira as classes de placas',
    'Escolha o modelo de semáforo', 'Confira as classes do semáforo', 'Ajuste a curva à esquerda',
    'Ajuste a curva à direita', 'Configure o gatilho e a saída', 'Defina os limites da sessão',
    'Revise antes de preparar o START',
)
CAMPOS = {
    5: ('avanco_esquerda_m', 'esterco_esquerda_us', 'angulo_esquerda', 'antecipacao_esquerda'),
    6: ('avanco_direita_m', 'esterco_direita_us', 'angulo_direita', 'antecipacao_direita'),
    7: ('confirmar_frames', 'sumir_frames', 'avanco_frente_m', 'saida_m'),
    8: ('tempo_max_s', 'distancia_max_m', 'timeout_hall_s', 'timeout_visao_s'),
}


CAMPOS_CM = {'avanco_esquerda_m', 'avanco_direita_m', 'avanco_frente_m', 'saida_m'}


def valor_interface(nome, valor):
    if isinstance(valor, dict):
        return json.dumps(valor)
    return round(valor * 100, 8) if nome in CAMPOS_CM else valor


def converter_config(valores):
    defaults = asdict(ConfigMaster())
    dados = {}
    for n, padrao in defaults.items():
        v = valores[n]
        if type(padrao) is dict:
            dados[n] = json.loads(v) if isinstance(v, str) else v
        elif type(padrao) is bool:
            if type(v) is not bool:
                raise ValueError(f'{n}: escolha sim ou nao')
            dados[n] = v
        elif type(padrao) is int:
            dados[n] = int(v)
        elif type(padrao) is float:
            dados[n] = float(str(v).replace(',', '.'))
            if n in CAMPOS_CM:
                dados[n] /= 100
        else:
            dados[n] = str(v)
    return ConfigMaster(**dados).validar()


def nomes_classes(hef, mapa):
    """Nomes informativos do treino; nao associa classes por ordem presumida."""
    arq = Path(hef).with_name('metadata.yaml')
    nomes, bloco = {}, False
    if arq.is_file():
        for linha in arq.read_text(encoding='utf-8-sig').splitlines():
            if linha.strip() == 'names:':
                bloco = True
                continue
            if bloco:
                m = re.match(r'^\s+(\d+):\s*[\'\"]?([^\'\"#]+?)[\'\"]?\s*$', linha)
                if m:
                    nomes[m.group(1)] = m.group(2)
                elif linha and not linha[0].isspace():
                    break
    if not nomes:
        nomes = {i: 'classe ' + i for i in mapa}
    if set(nomes) != {str(i) for i in range(len(nomes))}:
        raise ValueError('IDs do metadata incompletos; importe o mapa de classes do treino')
    return nomes


class ConfiguracaoGuiada:
    def __init__(self, app):
        self.app = app
        self.etapa = 0
        self.pagina_classes = 0
        self.cfg = {n: (tk.BooleanVar(value=v.get()) if isinstance(v, tk.BooleanVar) else tk.StringVar(value=v.get()))
                    for n, v in app.cfg_vars.items()}
        self.real = tk.BooleanVar(value=app.real.get() and not app.somente_simulacao)
        self.modelos = {p: tk.StringVar(value=v.get()) for p, v in app.modelos.items()}
        self.mapas = {}
        for p, txt in app.mapas.items():
            try:
                self.mapas[p] = json.loads(txt.get('1.0', 'end'))
                if not isinstance(self.mapas[p], dict):
                    raise ValueError('Mapa deve ser um objeto')
            except (ValueError, TypeError):
                self.mapas[p] = {}
        self.acoes_vars = {}
        self.janela = tk.Toplevel(app.root)
        self.janela.title('MASTER — Configuração guiada')
        self.janela.geometry('853x480+0+0')
        self.janela.transient(app.root)
        if not app.qa:
            configurar_janela_touch(self.janela)
        self.janela.protocol('WM_DELETE_WINDOW', self.cancelar)
        self.janela.bind('<Escape>', lambda e: self.cancelar())
        self.titulo = tk.StringVar()
        self.mensagem = tk.StringVar()
        tk.Label(self.janela, textvariable=self.titulo, font=('Sans', -23, 'bold'),
                 wraplength=820, anchor='w').pack(fill='x', padx=12, pady=(8, 2))
        self.progresso = ttk.Progressbar(self.janela, maximum=len(ETAPAS), value=1)
        self.progresso.pack(fill='x', padx=12, pady=3)
        self.corpo = tk.Frame(self.janela, padx=12, pady=5)
        self.corpo.pack(fill='both', expand=True)
        tk.Label(self.janela, textvariable=self.mensagem, fg='#a51e16', font=('Sans', -15),
                 wraplength=820, height=2).pack(fill='x', padx=10)
        nav = tk.Frame(self.janela, padx=10, pady=6)
        nav.pack(fill='x')
        self.voltar_btn = self.botao(nav, 'VOLTAR', self.voltar)
        self.voltar_btn.pack(side='left', fill='x', expand=True, padx=3)
        self.botao(nav, 'CANCELAR', self.cancelar).pack(side='left', fill='x', expand=True, padx=3)
        self.proximo_btn = self.botao(nav, 'PRÓXIMO', self.proximo)
        self.proximo_btn.pack(side='left', fill='x', expand=True, padx=3)
        self.mostrar()
        self.janela.after_idle(self._modal)

    def _modal(self):
        if self.janela.winfo_exists() and self.janela.winfo_viewable():
            self.janela.grab_set()

    def botao(self, pai, texto, func):
        b = tk.Button(pai, text=texto, command=func, font=('Sans', -17, 'bold'), pady=9)
        excluir_widget_do_gesto_saida(b)
        return b

    def texto(self, texto):
        tk.Label(self.corpo, text=texto, font=('Sans', -17), wraplength=805,
                 justify='left', anchor='w').pack(fill='x', pady=5)

    def _guardar_acoes(self):
        if self.etapa in (2, 4) and self.acoes_vars:
            papel = 'placas' if self.etapa == 2 else 'farol'
            self.mapas[papel] = {i: v.get() for i, v in self.acoes_vars.items()}

    def mostrar(self):
        for w in self.corpo.winfo_children():
            w.destroy()
        self.titulo.set(f'{self.etapa + 1}/{len(ETAPAS)} — {ETAPAS[self.etapa]}')
        self.progresso['value'] = self.etapa + 1
        self.voltar_btn.config(state='normal' if self.etapa else 'disabled')
        self.proximo_btn.config(text='SALVAR E VOLTAR' if self.etapa == 9 else 'PRÓXIMO')
        self.mensagem.set('')
        if self.etapa == 0:
            self.texto('Escolha o modo. O assistente apenas configura: não abre câmera, não arma e não movimenta.')
            for texto, valor in [('Diagnóstico de visão — sem PWM', False), ('Preparar para movimento real — START manual', True)]:
                b = tk.Radiobutton(self.corpo, text=texto, variable=self.real, value=valor, font=('Sans', -19))
                b.pack(anchor='w', pady=5)
                excluir_widget_do_gesto_saida(b)
                if valor and self.app.somente_simulacao:
                    b.config(state='disabled')
            b = tk.Checkbutton(self.corpo, text='USAR STANLEY',
                variable=self.cfg['seguir_borda'], font=('Sans', -19))
            b.pack(anchor='w', pady=7); excluir_widget_do_gesto_saida(b)
            self.texto('Desmarcado: segue pelo rumo BNO e pelos ajustes de curva. A posição lateral não é medida.')
        elif self.etapa in (1, 3):
            self._modelo('placas' if self.etapa == 1 else 'farol')
        elif self.etapa in (2, 4):
            self._classes('placas' if self.etapa == 2 else 'farol')
        elif self.etapa in CAMPOS:
            dicas = {
                5: 'Após a placa sumir, o carro avança a distância abaixo e faz a curva à esquerda. Valores precisam de ensaio.',
                6: 'A direita tem ajustes próprios. Antecipação centraliza a direção antes do alvo para compensar a inércia.',
                7: 'Primeiro confirma a placa; depois, sua ausência por quadros novos consecutivos inicia a rotina.',
                8: 'Estes limites interrompem a sessão. Para o START real, o BNO deve estar com GYR=3 e ACC=3, e o Hall sem movimento.',
            }
            self.texto(dicas[self.etapa])
            grade = tk.Frame(self.corpo)
            grade.pack(fill='both', expand=True)
            for i, n in enumerate(CAMPOS[self.etapa]):
                cell = tk.Frame(grade)
                cell.grid(row=i // 2, column=i % 2, padx=12, pady=10, sticky='ew')
                grade.columnconfigure(i % 2, weight=1)
                tk.Label(cell, text=self.app.rotulos[n], font=('Sans', -17)).pack(anchor='w')
                w = tk.Spinbox(cell, textvariable=self.cfg[n], from_=-60, to=2000,
                    increment=1 if n in CAMPOS_CM or type(getattr(ConfigMaster(), n)) is int else .05,
                    font=('Sans', -24), width=13)
                w.pack(fill='x'); excluir_widget_do_gesto_saida(w)
        else:
            self._resumo()
        ampliar_checkboxes(self.corpo)

    def _modelo(self, papel):
        self.texto('Escolha o treino de PLACAS.' if papel == 'placas' else 'Escolha o treino de SEMÁFORO. Ele pode ser diferente do treino de placas.')
        self.status_catalogo = tk.Label(self.corpo, textvariable=self.app.catalogo_status, font=('Sans', -16), wraplength=800)
        self.status_catalogo.pack(fill='x', pady=4)
        self.rotulo_escolhido = tk.StringVar()
        por_caminho = {v: k for k, v in self.app.caminhos_por_rotulo.items()}
        self.rotulo_escolhido.set(por_caminho.get(self.modelos[papel].get(), ''))
        frame = tk.Frame(self.corpo, height=80)
        frame.pack(fill='x', pady=8); frame.pack_propagate(False)
        self.combo = ttk.Combobox(frame, textvariable=self.rotulo_escolhido,
            values=list(self.app.caminhos_por_rotulo), state='readonly' if self.app.compativeis else 'disabled',
            style='MasterModelo.TCombobox', font=('Sans', -20), height=5)
        configurar_seletor(self.combo)
        self.combo.pack(fill='both', expand=True)
        excluir_widget_do_gesto_saida(self.combo)
        self.nome_completo = tk.StringVar(value=Path(self.modelos[papel].get()).parent.name if self.modelos[papel].get() else '')
        tk.Label(self.corpo, textvariable=self.nome_completo, wraplength=800, font=('Sans', -15)).pack(fill='x')
        def mudou(e=None):
            self.mensagem.set('')
            self.modelos[papel].set(self.app.caminhos_por_rotulo.get(self.rotulo_escolhido.get(), ''))
            self.nome_completo.set(Path(self.modelos[papel].get()).parent.name)
            try:
                self.mapas[papel] = mapa_metadata(self.modelos[papel].get(), papel)
            except Exception as exc:
                self.mapas[papel] = {}
                self.mensagem.set(str(exc))
        self.combo.bind('<<ComboboxSelected>>', mudou)
        self.botao(self.corpo, 'ATUALIZAR MODELOS COMPATÍVEIS', self.app.atualizar_modelos).pack(anchor='w', pady=5)
        self.texto('Só aparecem pacotes compatíveis com a AI HAT. Na próxima etapa, confira as classes desse treino.')

    def atualizar_catalogo(self):
        for papel, v in self.modelos.items():
            if v.get() and Path(v.get()).resolve() not in self.app.compativeis:
                v.set(''); self.mapas[papel] = {}
        if self.etapa in (1, 3):
            self.mostrar()

    def _classes(self, papel):
        self.texto('Confira cada nome do treino e a ação correspondente. Use IGNORAR nas classes que não pertencem a esta função.')
        try:
            nomes = nomes_classes(self.modelos[papel].get(), self.mapas[papel])
        except ValueError as exc:
            nomes = {}; self.mensagem.set(str(exc))
        self.acoes_vars = {i: tk.StringVar(value=self.mapas[papel].get(i, 'IGNORAR')) for i in nomes}
        permitidas = ACOES_PLACA if papel == 'placas' else ACOES_FAROL
        ids = sorted(nomes, key=int)
        pagina = ids[self.pagina_classes * 9: (self.pagina_classes + 1) * 9]
        grade = tk.Frame(self.corpo)
        grade.pack(fill='both', expand=True)
        for j, i in enumerate(pagina):
            cell = tk.Frame(grade)
            cell.grid(row=j // 3, column=j % 3, padx=5, pady=3, sticky='nsew')
            grade.columnconfigure(j % 3, weight=1)
            tk.Label(cell, text=f'ID {i}: {nomes[i]}', font=('Sans', -14), wraplength=250).pack(anchor='w')
            c = ttk.Combobox(cell, textvariable=self.acoes_vars[i], values=permitidas, state='readonly', font=('Sans', -15), width=22)
            c.pack(fill='x'); excluir_widget_do_gesto_saida(c)
        linha = tk.Frame(self.corpo)
        linha.pack(fill='x')
        self.botao(linha, 'IMPORTAR MAPA DE CLASSES', lambda: self.importar(papel)).pack(side='left')
        if len(ids) > 9:
            for texto, delta in [('◀ CLASSES', -1), ('CLASSES ▶', 1)]:
                def mover(d=delta):
                    self._guardar_acoes()
                    self.pagina_classes = max(0, min((len(ids) - 1) // 9, self.pagina_classes + d))
                    self.mostrar()
                self.botao(linha, texto, mover).pack(side='right')
        if not nomes:
            self.mensagem.set('Sem classes no metadata: importe o mapa de IDs do seu treino para continuar.')

    def importar(self, papel):
        nome = filedialog.askopenfilename(parent=self.janela, filetypes=[('Mapa de classes', '*.json')])
        if nome:
            try:
                ac = interpretar_mapa(Path(nome).read_text(encoding='utf-8-sig'), papel)
                self.mapas[papel] = {str(i): a for i, a in enumerate(ac)}
                self.pagina_classes = 0
                self.mostrar()
            except Exception as exc:
                self.mensagem.set(str(exc))

    def configuracao(self):
        return converter_config({n: v.get() for n, v in self.cfg.items()})

    def validar_etapa(self):
        self._guardar_acoes()
        if self.etapa in (1, 3):
            papel = 'placas' if self.etapa == 1 else 'farol'
            if self.app.catalogo_pendente or Path(self.modelos[papel].get()).resolve() not in self.app.compativeis:
                raise ValueError('Selecione um modelo compatível. Se a lista estiver vazia, clique ATUALIZAR.')
        if self.etapa in (2, 4):
            papel = 'placas' if self.etapa == 2 else 'farol'
            mapa = interpretar_mapa(json.dumps(self.mapas[papel]), papel)
            ModeloMaster(self.modelos[papel].get(), mapa, papel).validar()
        if self.etapa in CAMPOS or self.etapa == 9:
            self.configuracao()

    def proximo(self):
        try:
            self.validar_etapa()
            if self.etapa == 9:
                self.concluir()
                return
            self.etapa += 1
            self.pagina_classes = 0
            self.mostrar()
        except Exception as exc:
            self.mensagem.set(str(exc))

    def voltar(self):
        self._guardar_acoes()
        self.etapa = max(0, self.etapa - 1)
        self.pagina_classes = 0
        self.mostrar()

    def _resumo(self):
        cfg = self.configuracao()
        modo = 'MOVIMENTO REAL — ainda exige START manual' if self.real.get() else 'DIAGNÓSTICO — sem PWM'
        self.texto(modo + ' | ' + ('Com borda' if cfg.seguir_borda else 'Sem seguir borda'))
        for papel in ('placas', 'farol'):
            self.texto(papel.upper() + ': ' + Path(self.modelos[papel].get()).parent.name)
        self.texto(f'Esquerda: {cfg.angulo_esquerda:g}° / {cfg.esterco_esquerda_us}us / avanço {cfg.avanco_esquerda_m*100:g}cm\n'
                   f'Direita: {cfg.angulo_direita:g}° / {cfg.esterco_direita_us}us / avanço {cfg.avanco_direita_m*100:g}cm\n'
                   f'Confirmar: {cfg.confirmar_frames} quadros | sumir: {cfg.sumir_frames} quadros\n'
                   f'Limites: {cfg.tempo_max_s:g}s e {cfg.distancia_max_m:g}m estimados')
        self.texto('Depois de salvar: PREPARAR VISÃO → aguardar pronta. No modo real: segurar START 2s e soltar → BNO/Hall → 5s em neutro → verde.')

    def concluir(self):
        cfg = self.configuracao()
        modelos = []
        if self.app.catalogo_pendente:
            raise ValueError('Aguarde a atualização dos modelos')
        for papel in ('placas', 'farol'):
            caminho = self.modelos[papel].get()
            if Path(caminho).resolve() not in self.app.compativeis:
                raise ValueError('Modelo não está mais no catálogo compatível')
            acoes = interpretar_mapa(json.dumps(self.mapas[papel]), papel)
            modelos.append(ModeloMaster(caminho, acoes, papel).validar())
        cfg = self.app.publicar_config_master(cfg)
        payload = {'schema': 1, 'config': asdict(cfg), 'modelos': {
            m.papel: {'caminho': m.caminho, 'sha256': sha(m.caminho),
                      'mapa': {str(i): a for i, a in enumerate(m.acoes)}} for m in modelos}}
        # Salvar antes de alterar a tela principal; erro deixa o rascunho aberto.
        salvar_config(self.app.config_path, payload)
        for n, v in asdict(cfg).items():
            self.app.cfg_vars[n].set(valor_interface(n, v))
        por_caminho = {v: k for k, v in self.app.caminhos_por_rotulo.items()}
        for m in modelos:
            self.app.modelos[m.papel].set(m.caminho)
            self.app.rotulos_modelos[m.papel].set(por_caminho[m.caminho])
            self.app._set_mapa(m.papel, self.mapas[m.papel])
        self.app.real.set(self.real.get() and not self.app.somente_simulacao)
        self.app.nb.select(self.app.abas['Operacao'])
        self.app.estado.set('Configuração salva — clique PREPARAR VISÃO. START continua manual.')
        self.cancelar()

    def cancelar(self):
        try:
            if self.janela.grab_current() == self.janela:
                self.janela.grab_release()
            self.janela.destroy()
        finally:
            self.app.guia = None
