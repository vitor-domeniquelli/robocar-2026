"""Modo UART do Controle BT: somente RX/TX, sem PCA, Hall ou comandos de motor.

Nao e um programa de teste independente nem abre hardware ao importar.
Usa a mesma API UART/terminadores do Controle_BT_teste.
"""
import os
import signal
import tkinter as tk
from tkinter import messagebox, ttk
from _display_ui import configurar_janela_touch, criar_area_operacional


class UartDiagnostic:
    def __init__(self, root, api, fd, previous, port, baud):
        self.root, self.api, self.fd, self.previous = root, api, fd, previous
        self.closed = False
        self.poll_job = None
        self.rx_bytes = self.tx_bytes = 0
        root.title("Controle BT — somente UART, sem motores")
        configurar_janela_touch(root)
        outer=tk.Frame(criar_area_operacional(root),padx=10,pady=10,bg="#e6e6e6")
        outer.pack(fill="both",expand=True)
        outer.columnconfigure(0,weight=1);outer.rowconfigure(2,weight=1)
        outer.rowconfigure(4,weight=0,minsize=52)
        ttk.Label(outer,text="UART RX/TX — SEM MOTORES",font=("Sans",-25,"bold")).grid(row=0,column=0,sticky="w")
        self.status=tk.StringVar(value=f"{port} | {baud} baud, 8N1 | RX 0 / TX 0 bytes")
        tk.Label(outer,textvariable=self.status,font=("Sans",-17),height=2,
                 anchor="w",justify="left",bg="#e6e6e6",fg="#111111",
                 wraplength=810).grid(row=1,column=0,sticky="ew",pady=5)
        self.log=tk.Text(outer,wrap="word",state="disabled",height=4,width=20,font=("Sans",-18))
        self.log.grid(row=2,column=0,sticky="nsew")
        for tag,color in (("rx","#146c2e"),("tx","#145aa3"),("error","#b00020"),("info","#555555")):
            self.log.tag_configure(tag,foreground=color)
        for event in ("<MouseWheel>","<Button-4>","<Button-5>"):
            self.log.bind(event,lambda e:"break")
        options=tk.Frame(outer,bg="#e6e6e6");options.grid(row=3,column=0,sticky="ew",pady=6)
        tk.Label(options,text="Final do envio:",font=("Sans",-18),bg="#e6e6e6",fg="#111111").pack(side="left")
        self.ending=tk.StringVar(value="Nenhum")
        ttk.Combobox(options,textvariable=self.ending,values=tuple(api.UART_TERMINATORS),
                     state="readonly",width=10,font=("Sans",-20)).pack(side="left",padx=8)
        self.echo=tk.BooleanVar(value=False)
        tk.Checkbutton(options,text="Eco RX",variable=self.echo,font=("Sans",-18),bg="#e6e6e6",fg="#111111").pack(side="left",padx=8)
        send_frame=tk.Frame(outer,bg="#e6e6e6");send_frame.grid(row=4,column=0,sticky="ew")
        self.entry=tk.Entry(send_frame,font=("Sans",-23),bg="white",fg="#111111");self.entry.pack(side="left",fill="x",expand=True)
        tk.Button(send_frame,text="Enviar",command=self.send,font=("Sans",-20,"bold"),bg="#145aa3",fg="white").pack(side="left",padx=8,ipady=8)
        tk.Button(send_frame,text="Limpar",command=self.clear,font=("Sans",-20,"bold"),bg="#555555",fg="white").pack(side="left",ipady=8)
        tk.Button(send_frame,text="Fechar",command=self.close,font=("Sans",-20,"bold"),
                  bg="#555555",fg="white").pack(side="left",padx=(8,0),ipady=8)
        tk.Label(outer,text="Nenhum comando recebido aciona o carrinho neste modo. LF=0A | CRLF=0D 0A",
                 font=("Sans",-16),height=2,wraplength=800,anchor="w",justify="left",
                 bg="#e6e6e6",fg="#111111").grid(row=5,column=0,sticky="ew",pady=(6,10))
        root.protocol("WM_DELETE_WINDOW",self.close)
        root.bind("<Escape>",lambda e:self.close())
        self.entry.bind("<Return>",self.send)
        self.add("Interface aberta: nenhum dado enviado automaticamente.","info")
        self.entry.focus_set()
        self.poll_job=root.after(api.POLL_MS,self.poll)

    def add(self, text, tag):
        self.log.configure(state="normal")
        self.log.insert("end",f"[{self.api.now_text()}] {text}\n",tag)
        count=int(self.log.index("end-1c").split(".")[0])
        if count>self.api.MAX_LOG_LINES:self.log.delete("1.0",f"{count-self.api.MAX_LOG_LINES+1}.0")
        self.log.see("end");self.log.configure(state="disabled")

    def log_bytes(self, direction, data, tag):
        self.add(f"{direction} texto={self.api.printable_text(data)} hex={data.hex(' ').upper()}",tag)
        self.status.set(f"Somente UART | RX {self.rx_bytes} / TX {self.tx_bytes} bytes — sem motores")

    def send(self, event=None):
        if self.closed:return "break"
        data=self.api.encode_uart_text(self.entry.get(),self.ending.get())
        if data:
            try:
                self.api.write_all(self.fd,data);self.tx_bytes+=len(data)
                self.log_bytes("TX",data,"tx");self.entry.delete(0,"end")
            except (OSError,TimeoutError) as exc:self.add(f"ERRO TX: {exc}","error")
        return "break" if event is not None else None

    def clear(self):
        self.log.configure(state="normal");self.log.delete("1.0","end");self.log.configure(state="disabled")

    def poll(self):
        self.poll_job=None
        if self.closed:return
        try:
            # Limite por ciclo para manter touch/saida responsivos com trafego continuo.
            for _ in range(self.api.MAX_READS_PER_POLL):
                data=os.read(self.fd,self.api.READ_SIZE)
                if not data:break
                self.rx_bytes+=len(data);self.log_bytes("RX",data,"rx")
                if self.echo.get():
                    self.api.write_all(self.fd,data);self.tx_bytes+=len(data)
                    self.log_bytes("TX ECO",data,"tx")
        except BlockingIOError:pass
        except (OSError,TimeoutError) as exc:
            self.add(f"ERRO UART: {exc}","error")
            self.status.set("Falha UART — feche e reabra para reconectar")
            return
        self.poll_job=self.root.after(self.api.POLL_MS,self.poll)

    def close(self):
        if self.closed:return
        self.closed=True
        if self.poll_job is not None:
            self.root.after_cancel(self.poll_job);self.poll_job=None
        try:
            self.api.termios.tcsetattr(self.fd,self.api.termios.TCSANOW,self.previous)
        except OSError as exc:print(f"Aviso ao restaurar UART: {exc}")
        finally:
            try:os.close(self.fd)
            finally:self.root.destroy()


def run_uart_gui(api, port, baud):
    """Entrada unica chamada pelo Controle BT apos aceitar instrucoes."""
    root=tk.Tk()
    try:fd,previous=api.open_uart(port,baud)
    except (OSError,RuntimeError) as exc:
        messagebox.showerror("Falha UART",str(exc),parent=root);root.destroy();return 1
    ui=None
    handlers={}
    try:
        ui=UartDiagnostic(root,api,fd,previous,port,baud)
        for sig in (signal.SIGTERM,signal.SIGINT):
            handlers[sig]=signal.getsignal(sig)
            signal.signal(sig,lambda *_:root.after(0,ui.close))
        root.mainloop();return 0
    finally:
        for sig,old in handlers.items():signal.signal(sig,old)
        if ui is not None and not ui.closed:ui.close()
        elif ui is None:
            try:api.termios.tcsetattr(fd,api.termios.TCSANOW,previous)
            finally:os.close(fd);root.destroy()
