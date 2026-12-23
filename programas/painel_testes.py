#!/usr/bin/env python3
"""Painel touchscreen para iniciar os programas de teste do SignUrbNav."""

from __future__ import annotations

import argparse
import math
import os
import queue
import select
import signal
import struct
import subprocess
import sys
import threading
import time
import tkinter as tk
from pathlib import Path
from tkinter import messagebox
from testes._wifi_seletor import SeletorWifi
from testes._display_ui import limpar_exclusao_saida, pressao_excluida_saida
from testes._rede_status import ler_status, reconectar_wifi, texto_hotspot, texto_ssh, texto_tailscale, texto_wifi


INTERVALO_REDE_S = 10.0
TEMPO_PARA_INICIAR_S = 1.0
TEMPO_PARA_FECHAR_S = 2.0
ATRASO_ANTES_DA_CONTAGEM_S = 1.0
MOVIMENTO_MAXIMO_GESTO = 35
INTERVALO_CONTADOR_MS = 50
PASTA_PADRAO_TESTES = Path(__file__).resolve().parent / "testes"
PASTA_LOGS_TESTES = Path.home() / ".cache" / "signurbnav-tests"

NOMES_AMIGAVEIS = {
    "master_teste.py": "MASTER",
    "autocalibracao_movimento_teste.py": "Auto calibração",
    "fusao_imus_teste.py": "Fusão IMUs",
    "realsense_d435_teste.py": "RealSense D435i",
    "placas_hailo_teste.py": "Placas + Hailo",
    "coleta_placas_teste.py": "Coleta de placas",
    "lidar_c1_mapa_teste.py": "LiDAR obstáculos",
    "lidar_c1_slam_teste.py": "SLAM 2D",
    "percurso_5m_teste.py": "Percurso reto",
    "percurso_programado_teste.py": "Percurso programado",
    "seguimento_linha_teste.py": "Linha diagnóstico",
    "seguidor_borda_branca_teste.py": "Seguidor borda",
    "bno055_teste.py": "BNO055",
    "buzzer_teste.py": "Buzzer",
    "sensores_ir_teste.py": "Sensores IR digitais",
    "seguidor_linha_ir_teste.py": "Seguidor linha IR",
    "Controle_BT_teste.py": "Controle BT",
    "motores_teste.py": "Motores PWM",
    "odometria_teste.py": "Odometria",
}


def descobrir_testes(pasta: Path) -> list[Path]:
    """Retorna somente testes Python regulares, em ordem alfabética."""
    if not pasta.is_dir():
        return []
    return sorted(
        (arquivo for arquivo in pasta.glob("*_teste.py")
         if arquivo.is_file() and arquivo.name != "lidar_c1_slam_teste.py"),
        key=lambda arquivo: arquivo.name.casefold(),
    )


class BotaoPressaoLonga(tk.Frame):
    """Botão que executa uma ação após um segundo sem interrupção."""

    def __init__(self, master: tk.Misc, texto: str, comando) -> None:
        super().__init__(master, bg="#20252b", padx=6, pady=5)
        self._comando = comando
        self._inicio: float | None = None
        self._after_id: str | None = None
        self._executado = False

        self.botao = tk.Button(
            self,
            text=texto,
            font=("Sans", -24, "bold"),
            bg="#2d7dd2",
            fg="white",
            activebackground="#1f5f9f",
            activeforeground="white",
            relief="flat",
            bd=0,
            wraplength=220,
        )
        self.botao.pack(fill="both", expand=True)
        self.contador = tk.Label(
            self,
            text="",
            font=("Sans", -14),
            bg="#20252b",
            fg="#d8dee9",
            pady=1,
        )
        self.contador.pack(fill="x")

        self.botao.bind("<ButtonPress-1>", self._iniciar)
        self.botao.bind("<ButtonRelease-1>", self._cancelar)
        self.botao.bind("<Leave>", self._cancelar)

    def _iniciar(self, _evento=None) -> None:
        if self._inicio is not None:
            return
        self._inicio = time.monotonic()
        self._executado = False
        self.botao.configure(bg="#e09f3e")
        self._atualizar_contador()

    def _cancelar(self, _evento=None) -> None:
        if self._executado:
            return
        if self._after_id is not None:
            self.after_cancel(self._after_id)
            self._after_id = None
        self._inicio = None
        self.botao.configure(bg="#2d7dd2")
        self.contador.configure(text="", fg="#d8dee9")

    def _atualizar_contador(self) -> None:
        if self._inicio is None:
            return

        restante = max(0.0, TEMPO_PARA_INICIAR_S - (time.monotonic() - self._inicio))
        numero = int(math.ceil(restante))
        self.contador.configure(text=f"Iniciando em {numero}...", fg="#ffd166")

        if restante <= 0:
            self._executado = True
            self._inicio = None
            self._after_id = None
            self.contador.configure(text="0 — iniciando", fg="#80ed99")
            self.botao.configure(bg="#2a9d8f")
            self.after(120, self._comando)
            self.after(1000, self._restaurar)
            return

        self._after_id = self.after(INTERVALO_CONTADOR_MS, self._atualizar_contador)

    def _restaurar(self) -> None:
        self._executado = False
        self.botao.configure(bg="#2d7dd2")
        self.contador.configure(text="", fg="#d8dee9")


class PainelTestes:
    def __init__(self, raiz: tk.Tk, pasta_testes: Path, *, simular=False) -> None:
        self.raiz = raiz
        self.simular = simular
        self.pasta_testes = pasta_testes.resolve()
        self.pagina = 0
        self.processos: dict[Path, subprocess.Popen] = {}
        self.processo_ativo: subprocess.Popen | None = None
        self.arquivo_ativo: Path | None = None
        self.encerramento_solicitado = False
        self.overlay_saida: tk.Toplevel | None = None
        self.numero_overlay: tk.Label | None = None
        self.ultimo_numero_overlay: int | None = None
        self.gesto_saida_token = 0
        self.fila_rede: queue.Queue[dict] = queue.Queue(maxsize=1)
        self.fila_reconexao: queue.Queue[str] = queue.Queue(maxsize=1)
        self.reconectando_wifi = False

        raiz.title("SignUrbNav — Painel de testes")
        raiz.configure(bg="#11151a")
        raiz.minsize(560, 320)
        raiz.bind("<Escape>", lambda _evento: raiz.attributes("-fullscreen", False))
        raiz.bind("<Map>", lambda _evento: raiz.after(80, self._garantir_tela_cheia))
        raiz.grid_columnconfigure(0, weight=1)
        raiz.grid_rowconfigure(2, weight=1, minsize=0)
        raiz.grid_rowconfigure(3, minsize=20)
        raiz.grid_rowconfigure(4, minsize=20)
        raiz.grid_rowconfigure(5, minsize=20)
        raiz.grid_rowconfigure(6, minsize=40)

        cabecalho = tk.Frame(raiz, bg="#11151a", padx=18, pady=8)
        cabecalho.grid(row=0, column=0, sticky="ew")
        tk.Label(
            cabecalho,
            text="SignUrbNav — Testes",
            font=("Sans", 22, "bold"),
            bg="#11151a",
            fg="white",
        ).pack(side="left")
        tk.Button(
            cabecalho,
            text="Atualizar",
            command=self.montar_botoes,
            font=("Sans", 12, "bold"),
            bg="#495057",
            fg="white",
            relief="flat",
            padx=14,
            pady=8,
        ).pack(side="right")

        self.proxima_pagina = tk.Button(cabecalho,text="›",font=("Sans",-24,"bold"),
                                       command=lambda:self.mudar_pagina(1))
        self.proxima_pagina.pack(side="right",padx=4)
        self.pagina_label = tk.Label(cabecalho,text="1/1",font=("Sans",-18),bg="#11151a",fg="white")
        self.pagina_label.pack(side="right",padx=4)
        self.anterior_pagina = tk.Button(cabecalho,text="‹",font=("Sans",-24,"bold"),
                                        command=lambda:self.mudar_pagina(-1))
        self.anterior_pagina.pack(side="right",padx=4)

        self.instrucao = tk.Label(
            raiz,
            text="Segure o teste por 1 segundo para abrir.",
            font=("Sans", 14),
            bg="#11151a",
            fg="#c9d1d9",
            pady=4,
        )
        self.instrucao.grid(row=1, column=0, sticky="ew")

        self.wifi_label = tk.Label(
            raiz,
            text="WiFi: consultando...",
            anchor="w",
            font=("Sans", -14),
            bg="#11151a",
            fg="#d8dee9",
            padx=18,
        )
        self.wifi_label.grid(row=3, column=0, sticky="w")
        self.ssh_label = tk.Label(
            raiz,
            text="SSH: consultando...",
            anchor="e",
            font=("Sans", -16, "bold"),
            bg="#11151a",
            fg="#ff5c5c",
            padx=18,
        )
        self.ssh_label.grid(row=3, column=0, sticky="e")
        self.tailscale_label = tk.Label(
            raiz,
            text="Tailscale: consultando...",
            anchor="w",
            font=("Sans", -14),
            bg="#11151a",
            fg="#d8dee9",
            padx=18,
        )
        self.tailscale_label.grid(row=4, column=0, sticky="ew")
        self.hotspot_label = tk.Label(
            raiz,
            text="Hotspot: consultando...",
            anchor="w",
            font=("Sans", -14),
            bg="#11151a",
            fg="#d8dee9",
            padx=18,
        )
        self.hotspot_label.grid(row=5, column=0, sticky="ew")
        self.reconectar_btn = tk.Button(
            raiz, text="RECONECTAR WIFI", command=self._reconectar_wifi,
            font=("Sans", -13, "bold"), bg="#495057", fg="white",
            activebackground="#626b73", relief="flat", padx=10, pady=3,
        )
        self.reconectar_btn.grid(row=4, column=0, rowspan=2, sticky="e", padx=18)

        self.grade = tk.Frame(raiz, bg="#11151a", padx=12, pady=8)
        self.grade.grid(row=2, column=0, sticky="nsew")

        self.status = tk.Label(
            raiz,
            text="Pronto.",
            anchor="w",
            font=("Sans", 12),
            bg="#212529",
            fg="#f8f9fa",
            padx=14,
            pady=8,
            height=1,
        )
        self.status.grid(row=6, column=0, sticky="ew")
        self.montar_botoes()
        raiz.after(0, self._garantir_tela_cheia)
        raiz.after(400, self._garantir_tela_cheia)
        raiz.after(250, self._processar_fila_rede)
        if not simular:
            threading.Thread(target=self._monitorar_toque_global, daemon=True).start()
            threading.Thread(target=self._monitorar_rede, daemon=True).start()
        else:
            self.wifi_label.configure(text="SIMULACAO LOCAL — sem consultas ou alteracoes de rede", fg="#ffcc80")
            self.reconectar_btn.configure(state="disabled")

    def _garantir_tela_cheia(self) -> None:
        """Sincroniza geometria e estado fullscreen após mapear/restaurar."""
        if self.simular:
            self.raiz.geometry("853x480")
            return
        largura = self.raiz.winfo_screenwidth()
        altura = self.raiz.winfo_screenheight()
        self.raiz.geometry(f"{largura}x{altura}+0+0")
        self.raiz.attributes("-fullscreen", True)

    @staticmethod
    def _cor_status(estado: str) -> str:
        if estado in {"conectado", "ativo"}:
            return "#80ed99"
        if estado in {"indisponivel", "sem interface", "erro"} or estado.startswith("erro"):
            return "#ff6b6b"
        return "#ffd166"

    def _aplicar_status_rede(self, estado: dict) -> None:
        wifi = estado.get("wifi", {})
        hotspot = estado.get("hotspot", {})
        tailscale = estado.get("tailscale", {})
        self.wifi_label.configure(
            text=texto_wifi(wifi), fg=self._cor_status(wifi.get("estado", ""))
        )
        self.tailscale_label.configure(
            text=texto_tailscale(tailscale),
            fg=self._cor_status(tailscale.get("estado", "")),
        )
        self.hotspot_label.configure(
            text=texto_hotspot(hotspot),
            fg=self._cor_status(hotspot.get("estado", "")),
        )
        self.ssh_label.configure(text=texto_ssh(hotspot))

    def _processar_fila_rede(self) -> None:
        """Aplica na thread Tk apenas o ultimo estado publicado pelo worker."""
        try:
            while True:
                estado = self.fila_rede.get_nowait()
                self._aplicar_status_rede(estado)
        except queue.Empty:
            pass
        except (tk.TclError, RuntimeError):
            return
        try:
            resultado = self.fila_reconexao.get_nowait()
        except queue.Empty:
            pass
        else:
            self.reconectando_wifi = False
            self.reconectar_btn.configure(state="normal", text="RECONECTAR WIFI")
            self.status.configure(text=resultado)
        try:
            self.raiz.after(250, self._processar_fila_rede)
        except (tk.TclError, RuntimeError):
            pass

    def _reconectar_wifi(self) -> None:
        if self.simular:
            return
        if self.reconectando_wifi:
            return
        if self.processo_ativo is not None and self.processo_ativo.poll() is None:
            self.status.configure(text="Feche o teste antes de tentar reconectar o WiFi.")
            return
        existente = getattr(self, "seletor_wifi", None)
        if existente is not None and existente.janela.winfo_exists():
            existente.janela.lift()
            return
        self.seletor_wifi = SeletorWifi(self.raiz)

    def _monitorar_rede(self) -> None:
        """Consulta nmcli/tailscale em segundo plano, sem tocar na rede."""
        while True:
            estado = ler_status()
            if self.fila_rede.full():
                try:
                    self.fila_rede.get_nowait()
                except queue.Empty:
                    pass
            self.fila_rede.put(estado)
            time.sleep(INTERVALO_REDE_S)

    def montar_botoes(self) -> None:
        for filho in self.grade.winfo_children():
            filho.destroy()

        testes = descobrir_testes(self.pasta_testes)
        if not testes:
            tk.Label(
                self.grade,
                text=f"Nenhum programa *_teste.py encontrado em\n{self.pasta_testes}",
                font=("Sans", 18),
                bg="#11151a",
                fg="#ff6b6b",
            ).pack(expand=True)
            self.status.configure(text="Nenhum teste encontrado.")
            return

        colunas = 3 if self.raiz.winfo_screenwidth() >= 800 else 2
        capacidade = colunas*3
        paginas = max(1, math.ceil(len(testes)/capacidade))
        self.pagina = max(0,min(self.pagina,paginas-1))
        self.pagina_label.config(text=f"{self.pagina+1}/{paginas}")
        self.anterior_pagina.config(state="normal" if self.pagina>0 else "disabled")
        self.proxima_pagina.config(state="normal" if self.pagina+1<paginas else "disabled")
        visiveis = testes[self.pagina*capacidade:(self.pagina+1)*capacidade]
        # Não deixar pesos de linhas antigas criando espaço vazio após refresh.
        for index in range(max(len(testes), 3)):
            self.grade.grid_rowconfigure(index, weight=0)
            self.grade.grid_columnconfigure(index, weight=0)
        for coluna in range(colunas):
            self.grade.grid_columnconfigure(coluna, weight=1, uniform="testes")
        for linha in range(3):
            self.grade.grid_rowconfigure(linha, weight=1, uniform="testes")

        for indice, arquivo in enumerate(visiveis):
            linha, coluna = divmod(indice, colunas)
            nome = NOMES_AMIGAVEIS.get(arquivo.name, arquivo.stem.replace("_", " ").title())
            widget = BotaoPressaoLonga(
                self.grade,
                nome,
                lambda caminho=arquivo: self.iniciar_teste(caminho),
            )
            widget.grid(row=linha, column=coluna, sticky="nsew", padx=5, pady=5)

        self.status.configure(text=f"{len(testes)} testes disponíveis. Página {self.pagina+1}/{paginas}.")

    def mudar_pagina(self, delta):
        self.pagina += delta
        self.montar_botoes()

    def iniciar_teste(self, arquivo: Path) -> None:
        existente = self.processos.get(arquivo)
        if existente is not None and existente.poll() is None:
            self.status.configure(text=f"{arquivo.name} já está em execução.")
            messagebox.showinfo("Teste em execução", f"{arquivo.name} já está aberto.")
            return

        try:
            # O teste gráfico é aberto diretamente. O terminal intermediário
            # ficava sobre a janela Tk e confundia a interação touchscreen.
            self.raiz.withdraw()
            pasta_logs = PASTA_LOGS_TESTES / "simulacao" if self.simular else PASTA_LOGS_TESTES
            pasta_logs.mkdir(parents=True, exist_ok=True)
            caminho_log = pasta_logs / f"{arquivo.stem}.log"
            log = caminho_log.open("a", encoding="utf-8", buffering=1)
            log.write(
                f"\n=== {time.strftime('%Y-%m-%d %H:%M:%S')} | "
                f"iniciando {arquivo.name} ===\n"
            )
            comando_teste = [sys.executable, "-u", str(arquivo)]
            ambiente_teste = None
            if getattr(self, "simular", False):
                sys.path.insert(0, str(arquivo.parent))
                from _simulacao_local import comando
                comando_teste, ambiente_teste = comando(arquivo)
            processo = subprocess.Popen(
                comando_teste,
                env=ambiente_teste,
                cwd=arquivo.parent,
                stdout=log,
                stderr=subprocess.STDOUT,
                start_new_session=True,
            )
            log.close()
        except OSError as erro:
            try:
                log.close()
            except (NameError, OSError):
                pass
            self.raiz.deiconify()
            self.raiz.after(80, self._garantir_tela_cheia)
            self.status.configure(text=f"Falha ao abrir {arquivo.name}: {erro}")
            messagebox.showerror("Falha ao iniciar", f"Não foi possível abrir o teste:\n{erro}")
            return

        self.processos[arquivo] = processo
        limpar_exclusao_saida(processo.pid)
        self.processo_ativo = processo
        self.arquivo_ativo = arquivo
        self.encerramento_solicitado = False
        self.status.configure(
            text=f"Iniciado: {arquivo.name} (PID {processo.pid}); log em {caminho_log}"
        )
        self.raiz.after(500, lambda: self._acompanhar_teste(arquivo, processo))

    def _acompanhar_teste(self, arquivo: Path, processo: subprocess.Popen) -> None:
        """Restaura a seleção após a saída do teste, inclusive pelo gesto global."""
        if processo.poll() is None:
            self.raiz.after(500, lambda: self._acompanhar_teste(arquivo, processo))
            return

        self.processos.pop(arquivo, None)
        limpar_exclusao_saida(processo.pid)
        if self.processo_ativo is not None and self.processo_ativo is not processo:
            return
        if self.processo_ativo is processo:
            self.processo_ativo = None
            self.arquivo_ativo = None
            self.encerramento_solicitado = False
        self._ocultar_overlay_saida()
        self._restaurar_selecao()
        self.raiz.after(100, self._restaurar_selecao)
        self.raiz.after(500, self._restaurar_selecao)
        self.status.configure(
            text=f"Finalizado: {arquivo.name} (código {processo.returncode})"
        )

    def _restaurar_selecao(self) -> None:
        """Reapresenta o painel fullscreen depois de o compositor fechar o teste."""
        if self.processo_ativo is not None:
            return
        self.raiz.deiconify()
        self._garantir_tela_cheia()
        self.raiz.lift()
        try:
            self.raiz.attributes("-topmost", True)
            self.raiz.focus_force()
        finally:
            self.raiz.after(150, lambda: self.raiz.attributes("-topmost", False))

    @staticmethod
    def _localizar_goodix() -> Path | None:
        for evento in sorted(Path("/sys/class/input").glob("event*")):
            try:
                nome = (evento / "device" / "name").read_text(encoding="utf-8").strip()
            except OSError:
                continue
            if "Goodix Capacitive TouchScreen" in nome:
                return Path("/dev/input") / evento.name
        return None

    def _monitorar_toque_global(self) -> None:
        """Fecha após pressão sustentada fora de controles explicitamente excluídos."""
        formato_evento = struct.Struct("@llHHi")
        ev_key = 0x01
        ev_abs = 0x03
        btn_touch = 0x14A
        abs_mt_tracking_id = 0x39
        abs_mt_position_x = 0x35
        abs_mt_position_y = 0x36

        while True:
            dispositivo = self._localizar_goodix()
            if dispositivo is None:
                time.sleep(2)
                continue

            try:
                with dispositivo.open("rb", buffering=0) as entrada:
                    inicio_toque: float | None = None
                    tocando = False
                    gesto_cancelado = False
                    origem_x: int | None = None
                    origem_y: int | None = None
                    while True:
                        legivel, _, _ = select.select([entrada], [], [], 0.1)
                        if legivel:
                            dados = entrada.read(formato_evento.size)
                            if len(dados) != formato_evento.size:
                                continue
                            _, _, tipo, codigo, valor = formato_evento.unpack(dados)
                            inicio = (
                                (tipo == ev_key and codigo == btn_touch and valor != 0)
                                or (
                                    tipo == ev_abs
                                    and codigo == abs_mt_tracking_id
                                    and valor >= 0
                                )
                            )
                            fim = (
                                (tipo == ev_key and codigo == btn_touch and valor == 0)
                                or (
                                    tipo == ev_abs
                                    and codigo == abs_mt_tracking_id
                                    and valor < 0
                                )
                            )
                            if inicio and not tocando:
                                self.gesto_saida_token += 1
                                tocando = True
                                gesto_cancelado = False
                                origem_x = None
                                origem_y = None
                                if self.processo_ativo is not None:
                                    # Um toque iniciado antes de o teste abrir não arma
                                    # o fechamento. É necessário soltar e tocar de novo.
                                    inicio_toque = time.monotonic()
                            elif fim and tocando:
                                self.gesto_saida_token += 1
                                if self.processo_ativo is not None:
                                    limpar_exclusao_saida(self.processo_ativo.pid)
                                tocando = False
                                gesto_cancelado = False
                                origem_x = None
                                origem_y = None
                                inicio_toque = None
                                self.raiz.after(0, self._ocultar_overlay_saida)

                            if tocando and tipo == ev_abs and codigo == abs_mt_position_x:
                                if origem_x is None:
                                    origem_x = valor
                                elif abs(valor - origem_x) > MOVIMENTO_MAXIMO_GESTO:
                                    gesto_cancelado = True
                            if tocando and tipo == ev_abs and codigo == abs_mt_position_y:
                                if origem_y is None:
                                    origem_y = valor
                                elif abs(valor - origem_y) > MOVIMENTO_MAXIMO_GESTO:
                                    gesto_cancelado = True

                            if gesto_cancelado and inicio_toque is not None:
                                self.gesto_saida_token += 1
                                inicio_toque = None
                                self.raiz.after(0, self._ocultar_overlay_saida)

                        processo = self.processo_ativo
                        if (inicio_toque is not None and processo is not None
                                and pressao_excluida_saida(processo.pid, inicio_toque)):
                            # A exclusão dura até o fim deste contato, inclusive
                            # depois de INICIAR completar 2 s e ficar desabilitado.
                            gesto_cancelado = True
                            inicio_toque = None
                            self.gesto_saida_token += 1
                            self.raiz.after(0, self._ocultar_overlay_saida)
                        if inicio_toque is not None and processo is not None:
                            decorrido_total = time.monotonic() - inicio_toque
                            decorrido = decorrido_total - ATRASO_ANTES_DA_CONTAGEM_S
                            if decorrido >= 0:
                                restante = max(0.0, TEMPO_PARA_FECHAR_S - decorrido)
                                self.raiz.after(
                                    0,
                                    lambda valor_restante=restante, valor_decorrido=decorrido,
                                    token=self.gesto_saida_token, alvo=processo:
                                    self._mostrar_contagem_saida(
                                        valor_restante, valor_decorrido, token=token, processo=alvo
                                    ),
                                )
                        if (
                            inicio_toque is not None
                            and processo is not None
                            and processo.poll() is None
                            and time.monotonic() - inicio_toque
                            >= ATRASO_ANTES_DA_CONTAGEM_S + TEMPO_PARA_FECHAR_S
                        ):
                            inicio_toque = None
                            self.raiz.after(0, lambda token=self.gesto_saida_token, alvo=processo:
                                            self._encerrar_teste_ativo(token=token, processo=alvo))
            except (OSError, PermissionError) as erro:
                self.raiz.after(
                    0,
                    lambda mensagem=str(erro): self.status.configure(
                        text=f"Monitor do touch indisponível: {mensagem}"
                    ),
                )
                time.sleep(2)

    def _mostrar_contagem_saida(self, restante: float, decorrido: float, *, token=None, processo=None) -> None:
        """Exibe 5→0 no centro, com cada número desaparecendo em fade."""
        if token is not None and (token != self.gesto_saida_token or processo is not self.processo_ativo):
            return
        if self.processo_ativo is None or self.processo_ativo.poll() is not None:
            self._ocultar_overlay_saida()
            return

        numero = max(0, int(math.ceil(restante)))
        if self.overlay_saida is None or not self.overlay_saida.winfo_exists():
            overlay = tk.Toplevel(self.raiz)
            overlay.configure(bg="#000000")
            overlay.overrideredirect(True)
            overlay.attributes("-topmost", True)
            overlay.geometry(
                f"{overlay.winfo_screenwidth()}x{overlay.winfo_screenheight()}+0+0"
            )
            texto = tk.Label(
                overlay,
                text=str(numero),
                font=("Sans", 150, "bold"),
                bg="#000000",
                fg="#ffffff",
            )
            texto.place(relx=0.5, rely=0.5, anchor="center")
            self.overlay_saida = overlay
            self.numero_overlay = texto
            self.ultimo_numero_overlay = None

        if self.numero_overlay is not None and numero != self.ultimo_numero_overlay:
            self.numero_overlay.configure(text=str(numero))
            self.ultimo_numero_overlay = numero

        # Cada segundo começa nítido e perde opacidade até o próximo número.
        fase = decorrido % 1.0
        opacidade = max(0.35, min(0.92, 0.92 - (0.57 * fase)))
        try:
            self.overlay_saida.attributes("-alpha", opacidade)
            self.overlay_saida.lift()
        except tk.TclError:
            self._ocultar_overlay_saida()

    def _ocultar_overlay_saida(self) -> None:
        overlay = self.overlay_saida
        self.overlay_saida = None
        self.numero_overlay = None
        self.ultimo_numero_overlay = None
        if overlay is not None:
            try:
                overlay.destroy()
            except tk.TclError:
                pass

    def _encerrar_teste_ativo(self, *, token=None, processo=None) -> None:
        if token is not None and (token != self.gesto_saida_token or processo is not self.processo_ativo):
            return
        self._ocultar_overlay_saida()
        processo = self.processo_ativo
        if processo is not None and processo.poll() is not None:
            self._acompanhar_teste(self.arquivo_ativo, processo)
            return
        if (
            processo is None
            or processo.poll() is not None
            or self.encerramento_solicitado
        ):
            return

        self.encerramento_solicitado = True
        try:
            if os.name == "nt": processo.terminate()
            else: os.killpg(processo.pid, signal.SIGTERM)
        except ProcessLookupError:
            return
        self.raiz.after(2000, lambda: self._forcar_encerramento(processo))

    @staticmethod
    def _forcar_encerramento(processo: subprocess.Popen) -> None:
        if processo.poll() is None:
            try:
                if os.name == "nt": processo.kill()
                else: os.killpg(processo.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass


def analisar_argumentos() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("-simulacao", "--simulacao", "--simular", dest="simular",
                        action="store_true", help="abre todos os testes em simulacao local")
    parser.add_argument(
        "--diretorio",
        type=Path,
        default=PASTA_PADRAO_TESTES,
        help="pasta contendo os arquivos *_teste.py",
    )
    parser.add_argument(
        "--listar",
        action="store_true",
        help="lista os testes encontrados sem abrir a interface",
    )
    return parser.parse_args()


def main() -> int:
    argumentos = analisar_argumentos()
    testes = descobrir_testes(argumentos.diretorio)
    if argumentos.listar:
        for teste in testes:
            print(teste.name)
        return 0 if testes else 1

    raiz = tk.Tk()
    painel = PainelTestes(raiz, argumentos.diretorio, simular=argumentos.simular)
    if argumentos.simular:
        raiz.title("SIMULACAO LOCAL — Painel de testes")
    raiz.mainloop()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
