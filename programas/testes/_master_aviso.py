"""Aviso persistente de encerramento MASTER; importar nao abre janelas/hardware."""
import tkinter as tk
from tkinter import scrolledtext
from _display_ui import excluir_widget_do_gesto_saida

def categoria(motivo):
    s=motivo.lower()
    for termos,titulo in [
        (('vermelho','sentido proibido'),'PARADA OBRIGATORIA — SINALIZACAO'),
        (('log','armazen','fila'),'GRAVACAO DO LOG'),
        (('hall','puls'),'ODOMETRIA / HALL'),
        (('bno','imu','heading'),'ORIENTACAO / BNO'),
        (('borda','faixa','stanley'),'SEGUIMENTO DA FAIXA'),
        (('curva','giro'),'EXECUCAO DA CURVA'),
        (('camera','visao','hailo','frame','quadro'),'CAMERA / VISAO'),
        (('proibicao','placa'),'INSTRUCAO DA PLACA'),
        (('operador','solicitada'),'PARADA PELO OPERADOR')]:
        if any(t in s for t in termos):return titulo
    return 'ENCERRAMENTO DA SESSAO'

class AvisoParada:
    def __init__(self,root,dados,confirmar):
        self.dados=dict(dados);self.confirmar=confirmar
        w=self.janela=tk.Toplevel(root)
        w.title('MASTER — motivo da parada')
        w.configure(bg='#10151d');w.transient(root)
        w.overrideredirect(True)
        w.geometry(f'{max(640,root.winfo_width())}x{max(440,root.winfo_height())}+{root.winfo_rootx()}+{root.winfo_rooty()}')
        w.attributes('-topmost',True)
        w.protocol('WM_DELETE_WINDOW',self.focar)
        w.bind('<Escape>',lambda e:'break')
        erro=bool(dados.get('erro'));sinal=any(t in dados.get('motivo','').lower() for t in ('vermelho','sentido proibido'))
        cor='#ff6666' if erro or sinal else '#ffd166'
        self.titulo=tk.Label(w,text='ERRO — SESSAO INTERROMPIDA' if erro else 'CARRINHO PARADO',
            bg='#10151d',fg=cor,font=('Sans',-26,'bold'),wraplength=810)
        self.titulo.pack(fill='x',padx=12,pady=(10,2))
        tk.Label(w,text=categoria(dados.get('motivo','')),bg='#10151d',fg='#6cd4ff',
            font=('Sans',-18,'bold')).pack(fill='x')
        rodape=tk.Frame(w,bg='#10151d');rodape.pack(side='bottom',fill='x',padx=12,pady=8)
        self.status=tk.StringVar(value='Aguarde o encerramento dos recursos...')
        tk.Label(rodape,textvariable=self.status,bg='#10151d',fg='#ffd166',font=('Sans',-14,'bold'),wraplength=810).pack(fill='x')
        self.ok=tk.Button(rodape,text='OK — LI O MOTIVO',command=self.aceitar,state='disabled',
            bg='#176c43',fg='white',font=('Sans',-21,'bold'),height=2)
        self.ok.pack(fill='x',pady=(5,0));excluir_widget_do_gesto_saida(self.ok)
        self.texto=scrolledtext.ScrolledText(w,wrap='word',bg='#18212d',fg='white',font=('Sans',-16,'bold'),height=8)
        self.texto.pack(fill='both',expand=True,padx=12,pady=6)
        self.texto.tag_configure('motivo',foreground=cor,font=('Sans',-23,'bold'))
        self.texto.tag_configure('campo',foreground='#6cd4ff',font=('Sans',-16,'bold'))
        self.texto.tag_configure('aviso',foreground='#ffd166',font=('Sans',-17,'bold'))
        self.texto.insert('end',dados.get('motivo','Sessao encerrada')+'\n\n','motivo')
        for k,label in [('fase','Fase'),('saidas','Saidas'),('telemetria','Ultima leitura'),('log','Arquivo de log')]:
            if dados.get(k):
                self.texto.insert('end',label+': ','campo');self.texto.insert('end',str(dados[k])+'\n\n')
        self.texto.insert('end','OK confirma a leitura. Nao retoma o movimento. Corrija a causa e prepare uma NOVA sessao.','aviso')
        self.texto.configure(state='disabled')
        w.grab_set();self.focar()
    def focar(self):
        self.janela.lift();self.janela.focus_force()
    def pronto(self,pronto):
        self.ok.configure(state='normal' if pronto else 'disabled')
        self.status.set('Movimento nao sera retomado automaticamente.' if pronto else 'Encerrando recursos; OK sera liberado ao terminar.')
    def aceitar(self):
        if str(self.ok.cget('state'))!='disabled':self.confirmar()
    def fechar(self):
        self.janela.grab_release();self.janela.destroy()
