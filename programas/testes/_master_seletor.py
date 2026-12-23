"""Fonte compartilhada dos seletores MASTER e da lista nativa aberta."""
import tkinter as tk
from tkinter import font as tkfont, ttk

FONTE_MODELO_PX = 60  # tres vezes os 20px usados anteriormente
FONTE_MODELO = ('Sans', -FONTE_MODELO_PX)


def abreviar(texto, medir, limite=730):
    if medir(texto) <= limite:
        return texto
    esquerda, direita = (len(texto) + 1) // 2, len(texto) // 2
    while esquerda + direita > 2:
        candidato = texto[:esquerda] + '…' + texto[-direita:]
        if medir(candidato) <= limite:
            return candidato
        if esquerda >= direita:
            esquerda -= 1
        else:
            direita -= 1
    return texto[:1] + '…' + texto[-1:]


def rotulo_modelo(texto, root):
    fonte = tkfont.Font(root=root, font=FONTE_MODELO)
    return abreviar(texto, fonte.measure)


def configurar_seletor(combo):
    root = combo.winfo_toplevel()
    ttk.Style(root).configure('MasterModelo.TCombobox', font=FONTE_MODELO,
                              arrowsize=32, padding=(8, 0))
    combo.config(style='MasterModelo.TCombobox', font=FONTE_MODELO, height=4)
    popup = root.tk.call('ttk::combobox::PopdownWindow', str(combo))
    lista = str(popup) + '.f.l'
    root.tk.call(lista, 'configure', '-font', FONTE_MODELO)
    return lista
