#!/usr/bin/env python3
"""Leitura passiva do WiFi principal, hotspot USB e Tailscale para o painel."""

from __future__ import annotations

import argparse
import json
import re
import subprocess
import shlex
from pathlib import Path
from typing import Callable

TIMEOUT_S = 3.0
WIFI_PRINCIPAL = "wlan0"
HOTSPOT_INTERFACE = "wlan1"
HOTSPOT_CONEXAO = "SignUrbNav-Manutencao"
SSH_USUARIO = "alesana"
SSH_HOSTNAME = "supermarx"
Runner = Callable[[list[str], float], "subprocess.CompletedProcess[str] | None"]


def reconectar_wifi(runner: Runner | None = None) -> str:
    """Tenta os perfis salvos sem interromper conexoes ou ativacoes existentes."""
    runner = runner or executar
    perfil = "Marcuxo-S26"
    try:
        for linha in Path("/etc/default/signurbnav-network-recover").read_text().splitlines():
            if linha.strip().startswith("PROFILE="):
                valores = shlex.split(linha.strip().split("=", 1)[1], comments=True)
                if len(valores) == 1 and valores[0]:
                    perfil = valores[0]
    except (OSError, ValueError):
        pass
    radio = runner(["nmcli", "radio", "wifi", "on"], 5.0)
    privilegiado = radio is None or radio.returncode != 0
    if privilegiado:
        radio = runner(["sudo", "-n", "nmcli", "radio", "wifi", "on"], 5.0)
    if radio is None or radio.returncode:
        return "WiFi: nao foi possivel habilitar o radio; verifique as permissoes."
    mensagens = []
    for interface, conexao in ((WIFI_PRINCIPAL, perfil), (HOTSPOT_INTERFACE, HOTSPOT_CONEXAO)):
        estado = runner(["nmcli", "-g", "GENERAL.STATE", "device", "show", interface], 5.0)
        if estado is None or estado.returncode:
            mensagens.append(f"{interface}: indisponivel")
            continue
        codigo = estado.stdout.strip().split(" ", 1)[0]
        if codigo == "100":
            mensagens.append(f"{interface}: ja conectado")
            continue
        if codigo in {"40", "50", "60", "70", "80", "90"}:
            mensagens.append(f"{interface}: conexao em andamento")
            continue
        if codigo not in {"20", "30", "120"}:
            mensagens.append(f"{interface}: nao gerenciado")
            continue
        comando = ["nmcli", "--wait", "20", "connection", "up", "id", conexao, "ifname", interface]
        resultado = runner((["sudo", "-n"] if privilegiado else []) + comando, 25.0)
        if resultado is None:
            mensagens.append(f"{interface}: tempo esgotado")
        elif resultado.returncode:
            mensagens.append(f"{interface}: falha; confira rede salva e permissoes")
        else:
            mensagens.append(f"{interface}: reconectado")
    return " | ".join(mensagens)


def executar(comando: list[str], timeout: float = TIMEOUT_S) -> "subprocess.CompletedProcess[str] | None":
    """Executa um comando curto sem shell; falha nunca interrompe o painel."""
    try:
        return subprocess.run(
            comando,
            capture_output=True,
            text=True,
            timeout=timeout,
            check=False,
        )
    except (OSError, subprocess.SubprocessError):
        return None


def _ipv4_valido(texto: str) -> str:
    """Extrai o primeiro IPv4 nao link-local de uma linha curta."""
    for candidato in re.findall(r"\b\d{1,3}(?:\.\d{1,3}){3}\b", texto):
        partes = [int(parte) for parte in candidato.split(".")]
        if all(0 <= parte <= 255 for parte in partes) and not candidato.startswith("169.254."):
            return candidato
    return ""


def _ipv4_interface(runner: Runner, dispositivo: str) -> str:
    """IP da propria Raspberry na interface WiFi, somente leitura."""
    detalhe = runner(["nmcli", "-g", "IP4.ADDRESS", "device", "show", dispositivo], TIMEOUT_S)
    if detalhe is not None and detalhe.returncode == 0:
        for linha in detalhe.stdout.splitlines():
            ip = _ipv4_valido(linha)
            if ip:
                return ip

    enderecos = runner(["ip", "-4", "-o", "addr", "show", "dev", dispositivo], TIMEOUT_S)
    if enderecos is not None and enderecos.returncode == 0:
        ip = _ipv4_valido(enderecos.stdout)
        if ip:
            return ip

    todos = runner(["hostname", "-I"], TIMEOUT_S)
    if todos is not None and todos.returncode == 0:
        return _ipv4_valido(todos.stdout)
    return ""


def _ler_wifi_alvo(
    runner: Runner,
    *,
    dispositivo_alvo: str,
    conexao_alvo: str = "",
) -> dict[str, str]:
    """Lê uma interface específica sem confundir cliente e ponto de acesso."""
    resultado = runner(
        ["nmcli", "-t", "-f", "DEVICE,TYPE,STATE,CONNECTION", "device"], TIMEOUT_S
    )
    if resultado is None or resultado.returncode != 0:
        return {"estado": "indisponivel", "rede": "", "interface": "", "ip": ""}

    algum_wifi = False
    alvo_encontrado = False
    for linha in resultado.stdout.splitlines():
        partes = linha.split(":", 3)
        if len(partes) < 4:
            continue
        dispositivo, tipo, estado, conexao = (parte.strip() for parte in partes)
        if tipo != "wifi" or dispositivo.startswith("p2p-"):
            continue
        algum_wifi = True
        if dispositivo != dispositivo_alvo and conexao != conexao_alvo:
            continue
        alvo_encontrado = True
        if estado.startswith("connected"):
            rede = conexao
            if not rede:
                detalhe = runner(
                    ["nmcli", "-g", "GENERAL.CONNECTION", "device", "show", dispositivo],
                    TIMEOUT_S,
                )
                if detalhe is not None and detalhe.returncode == 0:
                    linhas = [item.strip() for item in detalhe.stdout.splitlines() if item.strip()]
                    rede = linhas[0] if linhas else ""
            return {
                "estado": "conectado",
                "rede": rede or "rede desconhecida",
                "interface": dispositivo,
                "ip": _ipv4_interface(runner, dispositivo),
            }

    if not algum_wifi or not alvo_encontrado:
        return {"estado": "sem interface", "rede": "", "interface": "", "ip": ""}
    return {
        "estado": "desconectado", "rede": "",
        "interface": dispositivo_alvo, "ip": "",
    }


def ler_wifi(runner: Runner = executar) -> dict[str, str]:
    """Estado do WiFi principal; nunca escolhe o hotspot só por vir primeiro."""
    return _ler_wifi_alvo(runner, dispositivo_alvo=WIFI_PRINCIPAL)


def ler_hotspot(runner: Runner = executar) -> dict[str, str]:
    """Estado do ponto de acesso de manutenção no adaptador USB."""
    return _ler_wifi_alvo(
        runner,
        dispositivo_alvo=HOTSPOT_INTERFACE,
        conexao_alvo=HOTSPOT_CONEXAO,
    )


def _primeira_linha(texto: str) -> str:
    linhas = [item.strip() for item in texto.splitlines() if item.strip()]
    return linhas[0] if linhas else ""


def ler_tailscale(runner: Runner = executar) -> dict[str, str]:
    """Estado do Tailscale e primeiro IPv4 conhecido, pela CLI local."""
    resultado = runner(["tailscale", "status", "--json"], TIMEOUT_S)
    if resultado is not None and resultado.returncode == 0:
        try:
            dados = json.loads(resultado.stdout)
        except (ValueError, TypeError):
            dados = None
        if isinstance(dados, dict):
            proprio = dados.get("Self")
            proprio = proprio if isinstance(proprio, dict) else {}
            backend = str(dados.get("BackendState", "")).strip().lower()
            online = bool(proprio.get("Online"))
            if backend == "running":
                estado = "ativo" if online else "desconectado"
            elif backend in {"stopped", "loggedout", "needslogin"}:
                estado = "inativo"
            elif backend:
                estado = backend
            else:
                estado = "desconhecido"
            ips = proprio.get("TailscaleIPs") or []
            ip = next((str(item) for item in ips if "." in str(item)), "")
            return {"estado": estado, "ip": ip}

    ip = ""
    resultado_ip = runner(["tailscale", "ip", "-4"], TIMEOUT_S)
    if resultado_ip is not None and resultado_ip.returncode == 0:
        ip = _primeira_linha(resultado_ip.stdout)
    if ip:
        resultado_status = runner(["tailscale", "status", "--peers=false"], TIMEOUT_S)
        estado = (
            "ativo"
            if resultado_status is not None and resultado_status.returncode == 0
            else "desconectado"
        )
    else:
        estado = "indisponivel"
    return {"estado": estado, "ip": ip}


def ler_status(runner: Runner = executar) -> dict[str, dict[str, str]]:
    """Nunca propaga erro de comando ausente para a interface."""
    try:
        return {
            "wifi": ler_wifi(runner),
            "hotspot": ler_hotspot(runner),
            "tailscale": ler_tailscale(runner),
        }
    except Exception as erro:  # pragma: no cover - barreira defensiva da GUI
        mensagem = type(erro).__name__
        return {
            "wifi": {"estado": f"erro ({mensagem})", "rede": "", "interface": "", "ip": ""},
            "hotspot": {"estado": f"erro ({mensagem})", "rede": "", "interface": "", "ip": ""},
            "tailscale": {"estado": f"erro ({mensagem})", "ip": ""},
        }


def texto_wifi(dados: dict[str, str]) -> str:
    estado = dados.get("estado", "indisponivel")
    rede = dados.get("rede", "")
    ip = dados.get("ip", "")
    if estado == "conectado":
        texto = f"WiFi: conectado — {rede}" if rede else "WiFi: conectado"
    else:
        texto = f"WiFi: {estado}"
    if ip:
        texto += f" — IP {ip}"
    return texto


def texto_tailscale(dados: dict[str, str]) -> str:
    estado = dados.get("estado", "indisponivel")
    ip = dados.get("ip", "")
    if ip:
        return f"Tailscale: {estado} — {ip}"
    return f"Tailscale: {estado}"


def texto_hotspot(dados: dict[str, str]) -> str:
    estado = dados.get("estado", "indisponivel")
    rede = dados.get("rede", "")
    interface = dados.get("interface", "")
    ip = dados.get("ip", "")
    if estado == "conectado":
        texto = f"Hotspot: conectado — {rede or HOTSPOT_CONEXAO}"
    else:
        texto = f"Hotspot: {estado}"
    if interface:
        texto += f" — {interface}"
    if ip:
        texto += f" — IP {ip}"
    return texto


def texto_ssh(dados_hotspot: dict[str, str]) -> str:
    """Identificação de acesso; usa o IP fixo somente quando o hotspot está ativo."""
    ip = dados_hotspot.get("ip", "") if dados_hotspot.get("estado") == "conectado" else ""
    destino = f"{SSH_USUARIO}@{ip}" if ip else f"{SSH_USUARIO}@{SSH_HOSTNAME}"
    return f"SSH: {destino}"


def _self_test() -> None:
    from subprocess import CompletedProcess

    def fake(respostas: dict[str, CompletedProcess[str]]) -> Runner:
        def runner(comando: list[str], _timeout: float) -> CompletedProcess[str] | None:
            return respostas.get(" ".join(comando))
        return runner

    comando_wifi = " ".join(["nmcli", "-t", "-f", "DEVICE,TYPE,STATE,CONNECTION", "device"])
    nmcli = CompletedProcess([], 0, (
        "wlan1:wifi:connected:SignUrbNav-Manutencao\n"
        "wlan0:wifi:connected:embarcados-IoT\n"
    ), "")
    ip_nmcli = CompletedProcess([], 0, "172.16.30.102/24\n", "")
    assert ler_wifi(fake({comando_wifi: nmcli, " ".join(["nmcli", "-g", "IP4.ADDRESS", "device", "show", "wlan0"]): ip_nmcli})) == {
        "estado": "conectado", "rede": "embarcados-IoT", "interface": "wlan0",
        "ip": "172.16.30.102",
    }
    ip_hotspot = CompletedProcess([], 0, "10.42.0.1/24\n", "")
    assert ler_hotspot(fake({
        comando_wifi: nmcli,
        " ".join(["nmcli", "-g", "IP4.ADDRESS", "device", "show", "wlan1"]): ip_hotspot,
    })) == {
        "estado": "conectado", "rede": "SignUrbNav-Manutencao",
        "interface": "wlan1", "ip": "10.42.0.1",
    }
    ip_fallback = CompletedProcess([], 0, "3: wlan0 inet 192.168.1.50/24 scope global wlan0\n", "")
    assert ler_wifi(fake({comando_wifi: nmcli, " ".join(["ip", "-4", "-o", "addr", "show", "dev", "wlan0"]): ip_fallback}))["ip"] == "192.168.1.50"
    ip_hostname = CompletedProcess([], 0, "169.254.1.1 10.0.0.7 100.117.86.10\n", "")
    assert ler_wifi(fake({comando_wifi: nmcli, " ".join(["hostname", "-I"]): ip_hostname}))["ip"] == "10.0.0.7"
    vazio = CompletedProcess([], 0, "wlan0:wifi:disconnected:\n", "")
    assert ler_wifi(fake({comando_wifi: vazio}))["estado"] == "desconectado"
    assert ler_wifi(fake({}))["estado"] == "indisponivel"

    ts_json = CompletedProcess([], 0, json.dumps({
        "BackendState": "Running",
        "Self": {"Online": True, "TailscaleIPs": ["100.117.86.10", "fd7a::1"]},
    }), "")
    assert ler_tailscale(fake({" ".join(["tailscale", "status", "--json"]): ts_json}))["ip"] == "100.117.86.10"
    parado = CompletedProcess([], 0, json.dumps({
        "BackendState": "Stopped", "Self": {"Online": False, "TailscaleIPs": []}
    }), "")
    assert ler_tailscale(fake({" ".join(["tailscale", "status", "--json"]): parado}))["estado"] == "inativo"
    ip = CompletedProcess([], 0, "100.117.86.10\n", "")
    status = CompletedProcess([], 0, "100.117.86.10 supermarx\n", "")
    assert ler_tailscale(fake({
        " ".join(["tailscale", "ip", "-4"]): ip,
        " ".join(["tailscale", "status", "--peers=false"]): status,
    })) == {"estado": "ativo", "ip": "100.117.86.10"}
    texto = texto_wifi({"estado": "conectado", "rede": "embarcados-IoT", "ip": "172.16.30.102"})
    assert "embarcados-IoT" in texto and "172.16.30.102" in texto
    assert "100.117.86.10" in texto_tailscale({"estado": "ativo", "ip": "100.117.86.10"})
    hotspot = {
        "estado": "conectado", "rede": HOTSPOT_CONEXAO,
        "interface": "wlan1", "ip": "10.42.0.1",
    }
    assert "10.42.0.1" in texto_hotspot(hotspot)
    assert texto_ssh(hotspot) == "SSH: alesana@10.42.0.1"
    print("SELF_TEST_OK")


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--self-test", action="store_true", help="testa o parser sem comandos reais")
    parser.add_argument("--json", action="store_true", help="imprime o estado atual em JSON")
    args = parser.parse_args()
    if args.self_test:
        _self_test()
        return 0
    estado = ler_status()
    if args.json:
        print(json.dumps(estado, ensure_ascii=False))
    else:
        print(texto_wifi(estado["wifi"]))
        print(texto_tailscale(estado["tailscale"]))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
