"""Registro JSONL duravel para diagnostico da Auto calibracao.

Cada linha e independente, recebe identificador de sessao e e sincronizada no
disco. O registrador nao acessa sensores nem atuadores e nunca deve derrubar o
programa caso o armazenamento falhe.
"""
from __future__ import annotations

from dataclasses import asdict, is_dataclass
from datetime import datetime
import json
import math
import os
from pathlib import Path
import threading
import time
import traceback
import uuid


SCHEMA_EVENTOS = 1


def _json_seguro(valor):
    if is_dataclass(valor):
        return _json_seguro(asdict(valor))
    if isinstance(valor, Path):
        return str(valor)
    if isinstance(valor, dict):
        return {str(chave): _json_seguro(item) for chave, item in valor.items()}
    if isinstance(valor, (list, tuple, set)):
        return [_json_seguro(item) for item in valor]
    if isinstance(valor, float) and not math.isfinite(valor):
        return str(valor)
    if valor is None or isinstance(valor, (str, int, float, bool)):
        return valor
    return repr(valor)


class RegistroEventos:
    """Acrescenta eventos atomicos a um JSONL com flush+fsync."""

    def __init__(self, caminho: Path, *, sessao_id: str | None = None,
                 monotonic_fn=time.monotonic) -> None:
        self.caminho = Path(caminho)
        self.sessao_id = sessao_id or uuid.uuid4().hex
        self._monotonic = monotonic_fn
        self._inicio = float(self._monotonic())
        self._lock = threading.Lock()
        self.ultimo_erro: str | None = None

    def registrar(self, evento: str, *, nivel: str = "INFO", **dados) -> bool:
        registro = {
            "schema": SCHEMA_EVENTOS,
            "timestamp": datetime.now().astimezone().isoformat(timespec="milliseconds"),
            "monotonic_s": round(float(self._monotonic()) - self._inicio, 6),
            "sessao_id": self.sessao_id,
            "pid": os.getpid(),
            "nivel": str(nivel).upper(),
            "evento": str(evento),
            "dados": _json_seguro(dados),
        }
        try:
            linha = json.dumps(registro, ensure_ascii=False, sort_keys=True)
            with self._lock:
                self.caminho.parent.mkdir(parents=True, exist_ok=True)
                with self.caminho.open("a", encoding="utf-8", newline="\n") as arquivo:
                    arquivo.write(linha + "\n")
                    arquivo.flush()
                    os.fsync(arquivo.fileno())
            self.ultimo_erro = None
            return True
        except Exception as exc:  # log nunca pode esconder a falha original
            self.ultimo_erro = f"{type(exc).__name__}: {exc}"
            return False

    def registrar_excecao(self, evento: str, exc: BaseException, **dados) -> bool:
        return self.registrar(
            evento, nivel="ERRO", tipo_excecao=type(exc).__name__,
            mensagem=str(exc), traceback="".join(traceback.format_exception(exc)),
            **dados)

    def registrar_callback(self, tipo, valor, rastreio, **dados) -> bool:
        return self.registrar(
            "callback_nao_tratado", nivel="ERRO",
            tipo_excecao=getattr(tipo, "__name__", str(tipo)),
            mensagem=str(valor),
            traceback="".join(traceback.format_exception(tipo, valor, rastreio)),
            **dados)


def autoteste(caminho: Path) -> None:
    relogio = iter((10.0, 10.25, 10.5, 10.75))
    registro = RegistroEventos(caminho, sessao_id="teste", monotonic_fn=lambda: next(relogio))
    assert registro.registrar("inicio", valor=Path("abc"), infinito=float("inf"))
    try:
        raise RuntimeError("falha controlada")
    except RuntimeError as exc:
        assert registro.registrar_excecao("falha", exc, etapa="teste")
    linhas = [json.loads(linha) for linha in caminho.read_text(encoding="utf-8").splitlines()]
    assert [item["evento"] for item in linhas] == ["inicio", "falha"]
    assert all(item["sessao_id"] == "teste" for item in linhas)
    assert linhas[1]["dados"]["tipo_excecao"] == "RuntimeError"
    assert "falha controlada" in linhas[1]["dados"]["traceback"]
