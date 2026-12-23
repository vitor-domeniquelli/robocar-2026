#!/usr/bin/env python3
"""Diagnostico de duas entradas IR: BCM19/p35 e BCM26/p37. Sem atuadores."""
import argparse
from datetime import timedelta
import threading
import time

PINS = (19, 26)
PHYSICAL = (35, 37)
CHANNELS = (3, 1)
DETECTED_LEVEL = 0  # Ensaio humano CC315337: ativo-alto ficou invertido.


def sensor_visual(value):
    if value is None:
        return '#929292', 'SEM LEITURA'
    if value == DETECTED_LEVEL:
        return '#25d366', 'DETECTANDO'
    return '#414953', 'SEM DETECCAO'


class State:
    def __init__(self):
        self.lock = threading.Lock()
        self.values = [None, None]
        self.transitions = [0, 0]
        self.lost = 0
        self.seq = None
        self.status = 'ABRINDO LEITURA...'
        self.running = False

    def read(self, values):
        with self.lock:
            self.values = list(values)

    def edge(self, index, seq):
        with self.lock:
            self.transitions[index] += 1
            if self.seq is not None:
                self.lost += max(0, seq - self.seq - 1)
            self.seq = seq

    def clear(self, status):
        with self.lock:
            self.values = [None, None]
            self.status = status
            self.running = False

    def snapshot(self):
        with self.lock:
            return self.values[:], self.status


class Reader:
    def __init__(self, state, simulated=False):
        self.state, self.simulated = state, simulated
        self.stop_event = threading.Event()
        self.thread = None
        self.sim_values = [0, 0]

    def start(self):
        if self.thread and self.thread.is_alive():
            return
        self.stop_event.clear()
        with self.state.lock:
            self.state.seq = None
            self.state.running = True
            self.state.status = 'ABRINDO ENTRADAS...'
        self.thread = threading.Thread(target=self.run, daemon=True)
        self.thread.start()

    def run(self):
        try:
            if self.simulated:
                with self.state.lock:
                    self.state.status = 'SIMULACAO — sem GPIO real'
                previous = None
                seq = 0
                while not self.stop_event.is_set():
                    values = self.sim_values[:]
                    if previous is not None:
                        for i in range(2):
                            if values[i] != previous[i]:
                                seq += 1
                                self.state.edge(i, seq)
                    self.state.read(values)
                    previous = values
                    self.stop_event.wait(.05)
            else:
                self.run_real()
        except Exception as exc:
            self.state.clear(f'FALHA: {exc}')
        else:
            self.state.clear('PARADO — entradas liberadas')

    def run_real(self):
        import gpiod
        from gpiod.line import Bias, Direction, Edge, Value
        from odometria_teste import resolve_gpio_line
        lines = [resolve_gpio_line(gpiod, pin, None, None) for pin in PINS]
        if lines[0][0] != lines[1][0]:
            raise RuntimeError('Entradas em controladores diferentes; confira gpioinfo.')
        offsets = [line[1] for line in lines]
        settings = gpiod.LineSettings(direction=Direction.INPUT,
                                      edge_detection=Edge.BOTH, bias=Bias.AS_IS)
        with gpiod.request_lines(lines[0][0], consumer='SignUrbNav-IR19-26',
                                 config={tuple(offsets): settings}, event_buffer_size=256) as request:
            with self.state.lock:
                self.state.status = 'LENDO — somente entradas, sem pull interno'
            while not self.stop_event.is_set():
                if request.wait_edge_events(timedelta(seconds=.05)):
                    for event in request.read_edge_events(max_events=256):
                        self.state.edge(offsets.index(event.line_offset), event.global_seqno)
                self.state.read([int(v == Value.ACTIVE) for v in request.get_values(offsets)])

    def close(self):
        self.stop_event.set()
        if self.thread:
            self.thread.join(timeout=1)
            if self.thread.is_alive():
                raise RuntimeError('Leitor ainda encerrando; aguarde antes de reabrir.')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--simular', '--simulacao', '-simulacao', action='store_true')
    args = parser.parse_args()
    import tkinter as tk
    from _display_ui import configurar_janela_touch
    root = tk.Tk()
    root.title('Sensores IR digitais')
    configurar_janela_touch(root)
    state = State()
    reader = Reader(state, args.simular)
    tk.Label(root, text='SENSORES IR DIGITAIS' + (' — SIMULACAO' if args.simular else ''),
             font=('Arial', 20, 'bold')).pack(pady=3)
    tk.Label(root, text='CH3: GPIO19 / pino35     CH1: GPIO26 / pino37     GND: pino39',
             font=('Arial', 14)).pack()
    tk.Label(root, text='Somente leitura. Saidas do modulo: 0 a 3,3 V. Nunca 5 V no GPIO.',
             fg='#a00000', font=('Arial', 12)).pack(pady=2)
    drawing = tk.Canvas(root, height=160, bg='#e9edf0', highlightthickness=0)
    drawing.pack(fill='x', padx=15, pady=2)
    # Vista superior: frente para cima e faixa ao lado DIREITO do carro.
    drawing.create_text(65, 15, text='FRENTE ↑', font=('Arial', 11, 'bold'))
    drawing.create_rectangle(35, 32, 105, 120, fill='#647484', width=2)
    for x in (24, 105):
        for y in (40, 92):
            drawing.create_rectangle(x, y, x+11, y+22, fill='#20252b')
    drawing.create_rectangle(325, 3, 353, 128, fill='white', outline='#bbbbbb')
    drawing.create_line(106, 78, 385, 78, fill='#526170', width=7)
    drawing.create_text(195, 60, text='Haste direita', font=('Arial', 11))
    lamps = []
    lamp_texts = []
    for i, x in enumerate((382, 299)):
        lamps.append(drawing.create_oval(x-15, 63, x+15, 93, fill='#929292', width=2))
        drawing.create_text(x, 43, text=f'CH{CHANNELS[i]}', font=('Arial', 11, 'bold'))
        lamp_texts.append(drawing.create_text(x, 110, text='—', font=('Arial', 10)))
    drawing.create_text(590, 40, text='Verde: detectando (0)\nEscuro: sem deteccao (1)\nCinza: sem leitura / falha',
                        font=('Arial', 12), justify='left')
    drawing.create_text(580, 101, text='Faixa desenhada = referencia fixa\nNao representa a posicao medida da linha.',
                        font=('Arial', 10), justify='left')
    cards = tk.Frame(root)
    cards.pack(fill='both', expand=True, padx=12)
    labels = []

    for i in range(2):
        card = tk.LabelFrame(cards, text=f'Canal {CHANNELS[i]} — GPIO{PINS[i]} / pino{PHYSICAL[i]}',
                             font=('Arial', 14), padx=7, pady=2)
        card.pack(side='left', fill='both', expand=True, padx=5)
        value = tk.Label(card, text='—', font=('Arial', 17, 'bold'))
        value.pack(pady=1)
        labels.append(value)
        if args.simular:
            def toggle(i=i):
                reader.sim_values[i] ^= 1
            tk.Button(card, text='Alternar 0 / 1 (simulado)', command=toggle).pack()
    status = tk.Label(root, text='', font=('Arial', 12), wraplength=800)
    status.pack(pady=2)
    bar = tk.Frame(root)
    bar.pack(fill='x', pady=4)

    def close():
        reader.close()
        root.destroy()

    tk.Button(bar, text='FECHAR', command=close, font=('Arial', 15)).pack(ipady=8)
    root.protocol('WM_DELETE_WINDOW', close)

    def tick():
        values, message = state.snapshot()
        status.config(text=message)
        for i, value_label in enumerate(labels):
            value = values[i]
            color, visual_text = sensor_visual(value)
            drawing.itemconfigure(lamps[i], fill=color)
            drawing.itemconfigure(lamp_texts[i], text=visual_text)
            value_label.config(text=visual_text, fg='#00833a' if value == DETECTED_LEVEL else '#333333')
        root.after(100, tick)
    reader.start()
    tick()
    try:
        root.mainloop()
    finally:
        reader.close()


if __name__ == '__main__':
    main()
