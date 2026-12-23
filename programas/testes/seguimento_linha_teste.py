#!/usr/bin/env python3
"""Diagnostico visual da borda branca, sem acesso a PCA9685 ou motores.

Compartilha percepcao e controladores com ``seguidor_borda_branca_teste.py``,
mas forca o modo somente diagnostico para permitir ajuste seguro da camera.
"""
from __future__ import annotations

if __name__ == "__main__":
    import sys as _sys_sim
    if any(a in ("-simulacao", "--simulacao", "--simular") for a in _sys_sim.argv[1:]):
        from _simulacao_local import preparar_execucao
        preparar_execucao(__file__)


import sys
from seguidor_borda_branca_teste import main


if __name__ == "__main__":
    raise SystemExit(main(["--somente-diagnostico", *sys.argv[1:]]))
