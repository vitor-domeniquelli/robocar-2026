"""Entrada explicita e isolada para simulacoes locais, Windows ou Linux.

Nao instala modulos ficticios board/GPIO no Python. Os programas com simulador
nativo continuam usando esse simulador; os demais recebem adaptadores locais.
"""
from pathlib import Path
import importlib.abc
import os
import shutil
import subprocess
import sys

FLAGS = {'-simulacao', '--simulacao', '--simular'}
ADAPTADOS = {'motores_teste.py', 'Controle_BT_teste.py',
             'autocalibracao_movimento_teste.py', 'percurso_5m_teste.py',
             'percurso_programado_teste.py', 'lidar_c1_mapa_teste.py',
             'lidar_c1_slam_teste.py'}


def solicitada(args=None):
    return bool(FLAGS.intersection(sys.argv[1:] if args is None else args))


def preparar_pasta(arquivo):
    arquivo = Path(arquivo).resolve()
    base = Path(os.environ.get('SIGNURB_SIMULACAO_DIR',
                              str(arquivo.parents[2]/'resultados'/'simulacao'))).expanduser().resolve()
    destino = base/arquivo.stem/'projeto'/'programas'/'testes'
    destino.mkdir(parents=True, exist_ok=True)
    for fonte in arquivo.parent.glob('*.py'):
        shutil.copy2(fonte, destino/fonte.name)
    import json
    (destino/'SIMULACAO_LOCAL.json').write_text(json.dumps(dict(
        simulacao=True, dados='SINTETICOS — NAO SAO CALIBRACAO FISICA',
        programa=arquivo.name), ensure_ascii=True), encoding='utf-8')
    # JSONs/resultados reais nao sao copiados nem sobrescritos.
    return destino/arquivo.name


def comando(arquivo, args=()):
    """Usado tambem pelo painel: subprocesso direto, sem supervisor intermediario."""
    script = preparar_pasta(arquivo)
    env = dict(os.environ, SIGNURB_SIMULACAO_ATIVA='1',
               SIGNURB_SIMULACAO_DIR=str(script.parents[4]),
               SIGNURB_SIMULACAO_SCRIPT=str(script.resolve()))
    argv = [a for a in args if a not in FLAGS]
    return [sys.executable, '-u', str(script), '--simular', *argv], env


class BloquearHardware(importlib.abc.MetaPathFinder):
    proibidos = {'board', 'busio', 'adafruit_pca9685', 'gpiod', 'RPi',
                 'serial', 'smbus', 'smbus2', 'pyrealsense2', 'hailo_platform'}

    def find_spec(self, fullname, path=None, target=None):
        if fullname.split('.')[0] in self.proibidos:
            raise ImportError('SIMULACAO LOCAL: acesso ao hardware bloqueado: '+fullname)


def configurar_gui():
    import tkinter as tk
    import _display_ui as display
    if os.environ.get('SIGNURB_SIMULACAO_QA') == '1':
        from tkinter import messagebox
        messagebox.askokcancel = lambda *a, **k: True
        def falhar(*args, **kwargs):
            raise RuntimeError('Erro de GUI durante QA: '+str(args))
        messagebox.showerror = falhar
    def janela(root):
        root.geometry('853x480')
        root.minsize(640, 360)
    display.configurar_janela_touch = janela
    original = tk.Tk.__init__
    def iniciar(root, *args, _original=original, **kwargs):
        _original(root, *args, **kwargs)
        jobs = []
        def cancelar(evento):
            if evento.widget is root:
                for job in jobs:
                    try: root.after_cancel(job)
                    except tk.TclError: pass
        root.bind('<Destroy>', cancelar, add='+')
        root.geometry('853x480')
        aviso = tk.Label(root, text='SIMULACAO LOCAL — dados sinteticos — SEM HARDWARE REAL',
                         bg='#a00020', fg='white', font=('Arial', -13, 'bold'))
        aviso.place(relx=0, rely=0, relwidth=1, height=20)
        espaco_reservado = False
        def levantar(_e=None):
            nonlocal espaco_reservado
            if not espaco_reservado:
                filhos = [w for w in root.winfo_children() if w is not aviso]
                for widget in filhos:
                    if widget.winfo_manager() == 'pack':
                        info = widget.pack_info()
                        valor = info.get('pady', 0)
                        partes = valor if isinstance(valor, tuple) else root.tk.splitlist(str(valor))
                        espaco_reservado = True
                        widget.pack_configure(pady=(int(partes[0])+20, int(partes[-1])))
                        break
                if not espaco_reservado:
                    grade = [w for w in filhos if w.winfo_manager() == 'grid']
                    if grade:
                        linha = min(int(w.grid_info()['row']) for w in grade)
                        espaco_reservado = True
                        for widget in grade:
                            if int(widget.grid_info()['row']) == linha:
                                widget.grid_configure(pady=(20, 0))
            if aviso.winfo_exists(): aviso.lift()
        root.bind('<Map>', levantar, add='+')
        root.bind('<Configure>', levantar, add='+')
        root._simulacao_aviso = aviso
        if os.environ.get('SIGNURB_SIMULACAO_QA') == '1':
            def verificar():
                if not root.winfo_exists(): return
                widgets = list(root.winfo_children())
                while widgets:
                    widget = widgets.pop()
                    widgets.extend(widget.winfo_children())
                    if isinstance(widget, tk.Button):
                        texto = str(widget.cget('text')).upper()
                        if texto.startswith(('ENTENDI', 'ACEITO', 'CONTROLAR CARRINHO')):
                            widget.invoke()
                            return
                from tkinter import ttk
                raiz = os.environ.get('SIGNURB_SIMULACAO_QA_LOG')
                if raiz:
                    import json
                    with open(raiz, 'a', encoding='utf-8') as f:
                        f.write(json.dumps(dict(script=sys.argv[0], tamanho=[root.winfo_width(), root.winfo_height()],
                                                banner=aviso.winfo_exists()))+'\n')
            jobs.append(root.after(500, verificar))
        # Gancho de QA exclusivo de processos explicitamente simulados.
        prazo = os.environ.get('SIGNURB_SIMULACAO_FECHAR_MS')
        if prazo:
            def fechar():
                protocolo = root.protocol('WM_DELETE_WINDOW')
                if protocolo: root.tk.call(protocolo)
                else: root.destroy()
            jobs.append(root.after(int(prazo), fechar))
    tk.Tk.__init__ = iniciar
    original_top = tk.Toplevel.__init__
    tk.Toplevel.__init__ = lambda root, *a, **k: iniciar(root, *a, _original=original_top, **k)


def preparar_execucao(arquivo):
    if not solicitada(): return
    if any(a in sys.argv for a in ('--self-test', '--autoteste')):
        sys.argv[:] = [a for a in sys.argv if a not in FLAGS]
        return
    if '--help' in sys.argv or '-h' in sys.argv:
        print('Simulacao local: -simulacao / --simulacao / --simular; sem hardware.')
        sys.argv[:] = [a for a in sys.argv if a not in FLAGS]
        return
    filho = (os.environ.get('SIGNURB_SIMULACAO_ATIVA') == '1' and
             os.environ.get('SIGNURB_SIMULACAO_SCRIPT') == str(Path(arquivo).resolve()))
    if not filho:
        argv, env = comando(arquivo, sys.argv[1:])
        print('SIMULACAO LOCAL — dados isolados em '+str(Path(argv[2]).parents[2]), flush=True)
        raise SystemExit(subprocess.call(argv, env=env, cwd=Path(argv[2]).parent))
    sys.meta_path.insert(0, BloquearHardware())
    def auditar(evento, args):
        if evento == 'open' and isinstance(args[0], (str, bytes)):
            nome = os.fsdecode(args[0])
            if nome.startswith('/dev/') or nome.startswith('\\\\.\\'):
                raise PermissionError('SIMULACAO: dispositivo bloqueado '+nome)
        if evento == 'socket.connect':
            raise PermissionError('SIMULACAO LOCAL: conexao de rede bloqueada')
    sys.addaudithook(auditar)
    configurar_gui()
    sys.argv[:] = [sys.argv[0], '--simular', *[a for a in sys.argv[1:] if a not in FLAGS]]
    if Path(arquivo).name in ADAPTADOS:
        import runpy
        from _simuladores_locais import executar
        sys.argv.remove('--simular')
        dados = runpy.run_path(str(arquivo), run_name='signurb_alvo_simulado')
        raise SystemExit(executar(Path(arquivo).name, dados))
