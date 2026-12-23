"""Controles grandes e paginas rolaveis do MASTER, sem hardware."""
import tkinter as tk
import tkinter.font as tkfont
from _display_ui import excluir_widget_do_gesto_saida

class PaginaRolavel(tk.Frame):
    def __init__(self,parent,**kw):
        super().__init__(parent)
        self.canvas=tk.Canvas(self,highlightthickness=0)
        self.barra=tk.Scrollbar(self,orient='vertical',command=self.canvas.yview,width=28)
        self.barra.pack(side='right',fill='y');self.canvas.pack(side='left',fill='both',expand=True)
        self.canvas.configure(yscrollcommand=self.barra.set)
        self.conteudo=tk.Frame(self.canvas,**kw)
        self.janela=self.canvas.create_window(0,0,anchor='nw',window=self.conteudo)
        self.canvas.bind('<Configure>',self._ajustar)
        self.conteudo.bind('<Configure>',self._ajustar)
        self.canvas.bind('<MouseWheel>',lambda e:self.canvas.yview_scroll(-int(e.delta/120),'units'))
        excluir_widget_do_gesto_saida(self.barra)
        self.ajustando=False
    def _ajustar(self,event=None):
        if self.ajustando:return
        self.ajustando=True
        try:
            w=max(1,self.canvas.winfo_width());h=max(self.conteudo.winfo_reqheight(),self.canvas.winfo_height())
            self.canvas.itemconfigure(self.janela,width=w,height=h)
            self.canvas.configure(scrollregion=(0,0,w,h))
        finally:self.ajustando=False
    def mostrar_widget(self,w):
        self.update_idletasks();self._ajustar();self.update_idletasks()
        y=w.winfo_rooty()-self.conteudo.winfo_rooty()
        total=max(1,self.conteudo.winfo_height())
        self.canvas.yview_moveto(max(0,y-10)/total)
        self.update_idletasks()

def ampliar_checkboxes(root):
    """Dobra uma unica vez a fonte original de cada checkbox, inclusive na guia."""
    for w in root.winfo_children():
        if isinstance(w,tk.Checkbutton) and not getattr(w,'fonte_duplicada',False):
            f=tkfont.Font(root=w,font=w.cget('font'))
            w.fonte_original=f.actual();f.configure(size=f.actual('size')*2)
            w.fonte_maior=f;w.fonte_duplicada=True
            w.configure(font=f,wraplength=760,justify='left',anchor='w')
        ampliar_checkboxes(w)
