#!/usr/bin/env python3
"""Aplica rotação/escala ao primeiro display DSI detectado pelo Labwc."""

from __future__ import annotations

import os
import re
import subprocess
from datetime import datetime
from pathlib import Path
import xml.etree.ElementTree as ET


TRANSFORM = "90"
SCALE = "1.5"
EXPECTED_OUTPUT = "DSI-1"  # saída esperada após mover fisicamente para CAM/DISP 0
RC_XML = Path.home() / ".config" / "labwc" / "rc.xml"
LOG_FILE = Path.home() / ".cache" / "signurbnav-touch-display.log"
NAMESPACE = "http://openbox.org/3.4/rc"


def registrar(mensagem: str) -> None:
    LOG_FILE.parent.mkdir(parents=True, exist_ok=True)
    instante = datetime.now().astimezone().isoformat(timespec="seconds")
    with LOG_FILE.open("a", encoding="utf-8") as arquivo:
        arquivo.write(f"{instante} | {mensagem}\n")


def executar(*comando: str) -> subprocess.CompletedProcess[str]:
    return subprocess.run(comando, text=True, capture_output=True, check=False)


def detectar_saida_dsi() -> str | None:
    resultado = executar("wlr-randr")
    if resultado.returncode != 0:
        registrar(f"ERRO wlr-randr: {resultado.stderr.strip()}")
        return None

    for linha in resultado.stdout.splitlines():
        correspondencia = re.match(r"^(DSI-\d+)\s", linha)
        if correspondencia and correspondencia.group(1) == EXPECTED_OUTPUT:
            return EXPECTED_OUTPUT
    return None


def atualizar_mapeamento_touch(saida: str) -> bool:
    ET.register_namespace("", NAMESPACE)
    arvore = ET.parse(RC_XML)
    raiz = arvore.getroot()
    alterado = False

    # O elemento sem deviceName é intencional: aplica-se ao touchscreen que
    # o libinput enumerar, enquanto a saída DSI é descoberta em tempo de login.
    for touch in raiz.findall(f"{{{NAMESPACE}}}touch"):
        if "deviceName" not in touch.attrib and touch.get("mapToOutput") != saida:
            touch.set("mapToOutput", saida)
            alterado = True

    if alterado:
        arvore.write(RC_XML, encoding="utf-8", xml_declaration=True)
    return alterado


def main() -> int:
    os.environ.setdefault("XDG_RUNTIME_DIR", f"/run/user/{os.getuid()}")
    os.environ.setdefault("WAYLAND_DISPLAY", "wayland-0")

    saida = detectar_saida_dsi()
    if saida is None:
        registrar(f"PENDENTE: {EXPECTED_OUTPUT} (CAM/DISP 0 planejado) não foi enumerada")
        return 2

    aplicacao = executar(
        "wlr-randr",
        "--output",
        saida,
        "--transform",
        TRANSFORM,
        "--scale",
        SCALE,
    )
    if aplicacao.returncode != 0:
        registrar(f"ERRO ao configurar {saida}: {aplicacao.stderr.strip()}")
        return 1

    alterado = atualizar_mapeamento_touch(saida)
    if alterado:
        recarga = executar("labwc", "--reconfigure")
        if recarga.returncode != 0:
            registrar(f"ERRO ao recarregar Labwc: {recarga.stderr.strip()}")
            return 1

    registrar(f"OK: output={saida} transform={TRANSFORM} scale={SCALE}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
