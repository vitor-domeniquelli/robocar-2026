"""Seletor WiFi do painel; nunca registra credenciais nem usa shell."""
import queue
import subprocess
import threading
import time
import tkinter as tk
from tkinter import simpledialog


def campos(linha):
    partes, atual, escape = [], '', False
    for caractere in linha:
        if escape:
            atual += caractere
            escape = False
        elif caractere == '\\':
            escape = True
        elif caractere == ':':
            partes.append(atual)
            atual = ''
        else:
            atual += caractere
    partes.append(atual)
    return partes


def comando(args, timeout=15, entrada=None):
    try:
        r = subprocess.run(['nmcli', *args], input=entrada, capture_output=True,
                           text=True, timeout=timeout, check=False)
    except (OSError, subprocess.SubprocessError):
        raise RuntimeError('WiFi indisponível ou tempo esgotado.') from None
    if r.returncode:
        # Não exibir stdout/stderr: podem conter dados de autenticação.
        raise RuntimeError('Falha no WiFi. Confira senha, sinal e permissões do NetworkManager.')
    return r.stdout


def _ultimo_scan(caminho):
    try:
        r = subprocess.run(['busctl', '--system', 'get-property',
                            'org.freedesktop.NetworkManager', caminho,
                            'org.freedesktop.NetworkManager.Device.Wireless', 'LastScan'],
                           capture_output=True, text=True, timeout=5, check=False)
        if r.returncode:
            raise ValueError()
        return int(r.stdout.split()[-1])
    except (OSError, subprocess.SubprocessError, ValueError, IndexError):
        raise RuntimeError('Não foi possível confirmar a atualização da busca WiFi.') from None


def solicitar_varredura():
    caminho = comando(['-g', 'GENERAL.DBUS-PATH', 'device', 'show', 'wlan0']).strip()
    anterior = _ultimo_scan(caminho)
    args = ['device', 'wifi', 'rescan', 'ifname', 'wlan0']
    try:
        comando(args)
    except RuntimeError:
        raise RuntimeError('Busca WiFi indisponível. Confira a permissão do painel e tente ATUALIZAR.') from None
    limite = time.monotonic() + 20
    while time.monotonic() < limite:
        if _ultimo_scan(caminho) > anterior:
            return
        time.sleep(.4)
    raise RuntimeError('A busca WiFi não terminou. Toque ATUALIZAR para tentar novamente.')


def listar_redes(run=comando, scan=solicitar_varredura):
    scan()
    perfis = {}
    for linha in run(['-t', '-f', 'UUID,TYPE', 'connection', 'show']).splitlines():
        itens = campos(linha)
        if len(itens) == 2 and itens[1] == '802-11-wireless':
            uuid = itens[0]
            ssid = run(['-g', '802-11-wireless.ssid', 'connection', 'show', 'uuid', uuid]).strip()
            # -g usa escaping de nmcli, inclusive para dois-pontos no SSID.
            ssid = campos(ssid)[0] if ssid else ''
            modo = run(['-g', '802-11-wireless.mode', 'connection', 'show', 'uuid', uuid]).strip()
            if ssid and modo != 'ap':
                perfis.setdefault(ssid, uuid)
    redes = {}
    saida = run(['-t', '-f', 'IN-USE,SSID,SIGNAL,SECURITY', 'device', 'wifi', 'list',
                 'ifname', 'wlan0', '--rescan', 'no'], timeout=15)
    for linha in saida.splitlines():
        itens = campos(linha)
        if len(itens) != 4 or not itens[1]:
            continue
        uso, ssid, sinal, seguranca = itens
        try:
            sinal = int(sinal)
        except ValueError:
            continue
        nova = dict(ssid=ssid, sinal=sinal, seguranca=seguranca,
                    ativa=uso == '*', uuid=perfis.get(ssid, ''))
        anterior = redes.get(ssid)
        if anterior is None or (nova['ativa'], sinal) > (anterior['ativa'], anterior['sinal']):
            redes[ssid] = nova
    return sorted(redes.values(), key=lambda r: (not bool(r['uuid']), not r['ativa'],
                                                 -r['sinal'], r['ssid'].casefold()))


def conectar(rede, senha=None, run=comando):
    if rede['uuid']:
        args = ['--wait', '25', 'connection', 'up', 'uuid', rede['uuid'], 'ifname', 'wlan0']
        run(args, timeout=30)
    else:
        args = ['--ask', '--wait', '25', 'device', 'wifi', 'connect', rede['ssid'],
                'ifname', 'wlan0', 'private', 'yes']
        # Senha somente no stdin do processo, nunca em argv ou logs.
        run(args, timeout=30, entrada=(senha or '') + '\n')
    return 'Conectado a ' + rede['ssid']


class SeletorWifi:
    def __init__(self, raiz):
        self.janela = tk.Toplevel(raiz)
        self.janela.title('Redes WiFi')
        self.janela.geometry('853x480+0+0')
        self.janela.configure(bg='#14232d')
        self.janela.transient(raiz)
        self.janela.grab_set()
        self.fila = queue.Queue()
        self.redes = []
        self.ocupado = False
        self.conectando = False
        self.janela.protocol('WM_DELETE_WINDOW', self.fechar)
        tk.Label(self.janela, text='REDES WIFI — conhecidas primeiro', font=('Arial', 20),
                 bg='#14232d', fg='white').pack(pady=8)
        quadro = tk.Frame(self.janela)
        quadro.pack(fill='both', expand=True, padx=15)
        barra = tk.Scrollbar(quadro, width=28)
        barra.pack(side='right', fill='y')
        self.lista = tk.Listbox(quadro, font=('Arial', 18), height=7, exportselection=False,
                               yscrollcommand=barra.set, activestyle='dotbox')
        self.lista.pack(fill='both', expand=True)
        barra.configure(command=self.lista.yview)
        self.status = tk.Label(self.janela, text='', wraplength=810, font=('Arial', 13),
                               bg='#14232d', fg='white')
        self.status.pack(pady=6)
        rodape = tk.Frame(self.janela, bg='#14232d')
        rodape.pack(fill='x', padx=15, pady=10)
        self.atualizar = tk.Button(rodape, text='ATUALIZAR', font=('Arial', 17), command=self.buscar)
        self.atualizar.pack(side='left')
        self.botao = tk.Button(rodape, text='CONECTAR SELECIONADA', font=('Arial', 17), command=self.escolher)
        self.botao.pack(side='left', padx=15)
        tk.Button(rodape, text='FECHAR', font=('Arial', 17), command=self.fechar).pack(side='right')
        self.janela.after(100, self.processar)
        self.buscar()

    def trabalhar(self, funcao, tipo):
        if self.ocupado:
            return
        self.ocupado = True
        self.atualizar.configure(state='disabled')
        self.botao.configure(state='disabled')
        def worker():
            try:
                self.fila.put((tipo, funcao()))
            except Exception as erro:
                self.fila.put(('erro', str(erro) if isinstance(erro, RuntimeError) else 'Falha ao consultar WiFi.'))
        threading.Thread(target=worker, daemon=True).start()

    def buscar(self):
        self.redes = []
        self.lista.delete(0, 'end')
        self.status.configure(text='Buscando redes disponíveis...')
        self.trabalhar(listar_redes, 'redes')

    def escolher(self):
        selecao = self.lista.curselection()
        if not selecao or self.ocupado:
            return
        rede = self.redes[selecao[0]]
        senha = None
        if not rede['uuid'] and rede['seguranca'] not in ('', '--'):
            senha = simpledialog.askstring('Senha WiFi', 'Senha de ' + rede['ssid'], show='*', parent=self.janela)
            self.janela.grab_set()
            if senha is None:
                return
        self.status.configure(text='Conectando a ' + rede['ssid'] + '...')
        self.conectando = True
        self.trabalhar(lambda: conectar(rede, senha), 'conexao')

    def fechar(self):
        if self.conectando:
            self.status.configure(text='Aguarde terminar a tentativa de conexão (até 30 segundos).')
            return
        self.janela.destroy()

    def processar(self):
        try:
            tipo, resultado = self.fila.get_nowait()
        except queue.Empty:
            pass
        else:
            self.ocupado = False
            self.conectando = False
            self.atualizar.configure(state='normal')
            self.botao.configure(state='normal')
            if tipo == 'redes':
                self.redes = resultado
                self.lista.delete(0, 'end')
                for r in resultado:
                    marca = 'CONECTADA' if r['ativa'] else ('CONHECIDA' if r['uuid'] else 'NOVA')
                    self.lista.insert('end', f"{r['ssid']}  |  {marca}  |  {r['sinal']}%  |  {r['seguranca']}")
                self.status.configure(text='Selecione a rede e toque CONECTAR.' if resultado else 'Nenhuma rede disponível. Toque ATUALIZAR.')
            else:
                self.status.configure(text=resultado)
                if tipo == 'conexao':
                    self.buscar()
        self.janela.after(100, self.processar)
