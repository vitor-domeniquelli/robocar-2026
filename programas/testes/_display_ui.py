#!/usr/bin/env python3
"""Ajustes comuns das GUIs para o Raspberry Pi Touch Display 2."""

from __future__ import annotations

import tkinter as tk
import json
import os
from pathlib import Path
import time


def configurar_janela_touch(root) -> None:
    """Adapta a GUI à área lógica do painel mantendo a escala Wayland em 150%."""
    largura = max(640, int(root.winfo_screenwidth()))
    altura = max(360, int(root.winfo_screenheight()))

    root.geometry(f"{largura}x{altura}+0+0")
    root.minsize(min(560, largura), min(320, altura))
    try:
        root.attributes("-fullscreen", True)
    except Exception:
        try:
            root.state("zoomed")
        except Exception:
            pass

    pintura_job = None

    def repintar_controles():
        """Redesenha apos o compositor concluir o tamanho real da superficie.

        Na Pi/XWayland foi observado Tk reportar o retangulo correto, mas
        conservar apenas uma faixa desenhada do botao apos fullscreen.
        Expose pede somente pintura: nao gera clique nem executa comandos.
        """
        nonlocal pintura_job
        pintura_job = None
        try:
            if not root.winfo_exists():
                return
            root.update_idletasks()
            pending = list(root.winfo_children())
            while pending:
                widget = pending.pop()
                pending.extend(widget.winfo_children())
                if widget.winfo_ismapped() and widget.winfo_class() in (
                    "Button", "TButton", "Checkbutton", "TCheckbutton", "TCombobox",
                    "Label", "TLabel", "Radiobutton", "TRadiobutton", "Scale", "TScale",
                    "Entry", "TEntry"
                ):
                    widget.event_generate("<Expose>", when="tail")
        except tk.TclError:
            pass

    def agendar_pintura(_evento=None):
        nonlocal pintura_job
        try:
            if pintura_job is not None:
                root.after_cancel(pintura_job)
            pintura_job = root.after(120, repintar_controles)
        except tk.TclError:
            pass

    def reaplicar_tela_cheia():
        try:
            if root.winfo_exists():
                root.geometry(f"{largura}x{altura}+0+0")
                root.attributes("-fullscreen", True)
                agendar_pintura()
        except tk.TclError:
            pass

    def ao_mapear(evento):
        # Algumas GUIs ocultam a janela enquanto abrem o hardware. O compositor
        # precisa receber o fullscreen novamente depois de deiconify/mapear.
        if evento.widget is root:
            root.after(80, reaplicar_tela_cheia)

    root.bind("<Map>", ao_mapear, add="+")
    # Configure de controles tambem cobre abas/guias que surgem mais tarde.
    def ao_configurar(evento):
        try:
            if evento.widget is root or evento.widget.winfo_class() in (
                "Button", "TButton", "Checkbutton", "TCheckbutton", "TCombobox"
            ):
                agendar_pintura()
        except tk.TclError:
            pass
    root.bind("<Configure>", ao_configurar, add="+")
    root.after(350, reaplicar_tela_cheia)


def criar_area_rolavel(root, largura_barra: int = 32):
    """Área de instruções: rolagem 2D e barras largas adequadas ao toque.

    As barras só são exibidas no eixo em que o conteúdo exceder a área útil.
    O frame retornado deve ser usado como pai do contêiner principal da GUI.
    """
    recipiente = tk.Frame(root, bd=0, highlightthickness=0)
    recipiente.pack(fill="both", expand=True)
    recipiente.grid_rowconfigure(0, weight=1)
    recipiente.grid_columnconfigure(0, weight=1)

    canvas = tk.Canvas(recipiente, bd=0, highlightthickness=0)
    barra_v = tk.Scrollbar(
        recipiente,
        orient="vertical",
        width=largura_barra,
        command=canvas.yview,
    )
    barra_h = tk.Scrollbar(
        recipiente,
        orient="horizontal",
        width=largura_barra,
        command=canvas.xview,
    )
    canvas.configure(xscrollcommand=barra_h.set, yscrollcommand=barra_v.set)
    canvas.grid(row=0, column=0, sticky="nsew")

    conteudo = tk.Frame(canvas, bd=0, highlightthickness=0)
    janela = canvas.create_window((0, 0), window=conteudo, anchor="nw")

    def atualizar(_evento=None) -> None:
        canvas.update_idletasks()
        largura_canvas = max(1, canvas.winfo_width())
        altura_canvas = max(1, canvas.winfo_height())
        largura_pedida = max(1, conteudo.winfo_reqwidth())
        altura_pedida = max(1, conteudo.winfo_reqheight())

        canvas.itemconfigure(
            janela,
            width=max(largura_canvas, largura_pedida),
            height=max(altura_canvas, altura_pedida),
        )
        canvas.configure(scrollregion=canvas.bbox("all"))

        if largura_pedida > largura_canvas:
            barra_h.grid(row=1, column=0, sticky="ew")
        else:
            barra_h.grid_remove()
            canvas.xview_moveto(0)

        if altura_pedida > altura_canvas:
            barra_v.grid(row=0, column=1, sticky="ns")
        else:
            barra_v.grid_remove()
            canvas.yview_moveto(0)

    def rolar_mouse(evento) -> str:
        delta = getattr(evento, "delta", 0)
        if delta:
            canvas.yview_scroll(-1 if delta > 0 else 1, "units")
        return "break"

    conteudo.bind("<Configure>", atualizar)
    canvas.bind("<Configure>", atualizar)
    canvas.bind_all("<MouseWheel>", rolar_mouse, add="+")
    root.after_idle(atualizar)
    return conteudo


def criar_area_operacional(root):
    """Contêiner de operação sem Canvas/Scrollbar; o layout deve caber na tela.

    Conteúdo adicional deve ser organizado em abas ou painéis compactos, nunca
    escondido fora da janela. Não altera a escala de 150% do compositor.
    """
    area = tk.Frame(root, bd=0, highlightthickness=0)
    area.pack(fill="both", expand=True)
    return area


def caminho_exclusao_saida(pid):
    return Path.home() / ".cache" / "signurbnav-tests" / f"excluir-fechamento-{int(pid)}.json"


def limpar_exclusao_saida(pid):
    try:
        caminho_exclusao_saida(pid).unlink(missing_ok=True)
    except OSError:
        pass


def pressao_excluida_saida(pid, inicio_toque):
    """Sinal do mesmo processo/contato, sem depender da rotação do Goodix."""
    try:
        data = json.loads(caminho_exclusao_saida(pid).read_text(encoding="utf-8"))
        return (data["pid"] == pid
                and -.5 <= float(data["pressed_at"]) - inicio_toque <= 1.0)
    except (OSError, ValueError, KeyError, TypeError):
        return False


def marcar_pressao_excluida_saida(pid=None):
    """Publica imediatamente que o contato atual pertence a um controle.

    Deve ser chamada antes de validações ou diálogos modais do controle; assim
    o monitor global não interpreta a mesma pressão como gesto de fechamento.
    """
    pid = os.getpid() if pid is None else int(pid)
    path = caminho_exclusao_saida(pid)
    try:
        path.parent.mkdir(parents=True, exist_ok=True)
        temporary = path.with_suffix(".tmp")
        temporary.write_text(
            json.dumps({"pid": pid, "pressed_at": time.monotonic()}),
            encoding="utf-8",
        )
        temporary.replace(path)
        return True
    except OSError:
        # A protecao local do botao nao pode quebrar sua funcao principal.
        return False


def excluir_widget_do_gesto_saida(widget):
    """Pressão neste widget cancela o gesto de saída até soltar o dedo.

    Binding independente da ação do botão: continua válido após o botão ser
    desabilitado ao iniciar. Sair da área cancela a ação local, não a exclusão.
    """
    pid = os.getpid()
    root = widget.winfo_toplevel()
    path = caminho_exclusao_saida(pid)
    pressed = False

    def on_press(_event=None):
        nonlocal pressed
        if pressed:
            return
        pressed = True
        marcar_pressao_excluida_saida(pid)

    def on_release(_event=None):
        nonlocal pressed
        pressed = False
        limpar_exclusao_saida(pid)

    def on_destroy(event):
        if event.widget is root:
            on_release()

    widget.bind("<ButtonPress-1>", on_press, add="+")
    root.bind("<ButtonRelease-1>", on_release, add="+")
    root.bind("<Destroy>", on_destroy, add="+")
    return on_release

