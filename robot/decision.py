"""Decisão: máquina de estados da competição (vinda do simulador, mais largada e placas).

LARGADA      parado; espera N quadros seguidos de semáforo verde
SEGUINDO     segue a borda direita (controle Stanley). Uma placa confirmada vira curva pendente.
             - Rua acaba à frente (linha atravessando o caminho): vai para APROXIMANDO, com o lado
               da placa pendente ou, sem placa, o lado decidido pela geometria (como no simulador).
             - Placa pendente e rua continuando: depois que a placa some, anda distancia_apos_placa
               e vai para GIRANDO.
APROXIMANDO  segue a borda até a distância certa da linha à frente; daí MANOBRA ou GIRANDO,
             conforme curva.estrategia
MANOBRA      usa a linha transversal como referência e recalcula a cada quadro o raio que encaixa
             o carro no centro da faixa de destino (simulador)
GIRANDO      esterço fixo até girar giro_alvo, ou até estourar tempo_max
REAQUISICAO  só aceita a borda direita alinhada; depois de alguns quadros volta para SEGUINDO

Uso, a cada quadro:
    esterco, modo = passo(estado, img, placas, semaforo, giro, t, dt, cfg)
    - estado: dicionário criado por novo_estado(), atualizado aqui dentro
    - placas, semaforo: detecções de vision.detect() (a mais confiante primeiro)
    - giro: quanto o carro girou desde o quadro anterior, em rad (> 0 para a direita)
    - t, dt: tempo atual e desde o quadro anterior, em s
    - esterco: ângulo das rodas em rad (> 0 vira para a esquerda)
    - modo: "parado", "cruzeiro" ou "curva" (a atuação converte em PWM do motor)
"""
import math

from robot.vision import detectar_borda_direita, fim_da_borda, linha_a_frente, referencia_manobra


def novo_estado(inicial="LARGADA"):
    return {
        "nome": inicial, "direcao": None, "v": 0.0,
        "verdes": 0,                                      # largada
        "z_frente": None, "girado": 0.0, "t_curva": 0.0,  # curva
        "reta_ref": None, "d_alvo_ref": 0.0, "estaveis": 0,
        "esterco": 0.0,
        "placa": None, "placa_quadros": 0, "sem_placa": 0,  # placas
        "pendente": None, "andado_apos_placa": None, "ignorar_ate": 0.0,
    }


# ------------------------------------------------------------------------------------------
# Controle e geometria (simulador)
# ------------------------------------------------------------------------------------------

def _limitar(esterco, cfg):
    m = math.radians(cfg["carro"]["esterco_max"])
    return max(-m, min(m, esterco))


def controle(psi, d, v, cfg):
    """Stanley: esterço > 0 vira para a esquerda, então os dois termos entram com sinal negativo."""
    s = cfg["seguidor"]
    esterco = -(s["k_psi"] * psi + math.atan2(s["k_d"] * (d - s["d_alvo"]), v + s["v_suave"]))
    return _limitar(esterco, cfg)


def esterco_encaixe(psi, d, d_alvo, cfg):
    """Raio da curva que, saindo da pose atual, termina tangente à reta de referência deslocada
    para d_alvo (centro da faixa de destino): R = e / (1 - cos(psi))."""
    ux, uy = math.cos(psi), math.sin(psi)
    ax = (d_alvo - d) * uy + cfg["camera"]["frente"]   # um ponto do caminho, no eixo traseiro
    ay = -(d_alvo - d) * ux
    e = ax * uy - ay * ux                              # > 0: o caminho se alcança virando à direita
    if abs(e) < 1.0 or e * psi <= 0:
        # Já chegou ou passou do caminho ainda torto: só resta alinhar o mais rápido possível
        return -math.copysign(math.radians(cfg["carro"]["esterco_max"]), psi)
    curvatura = (1 - math.cos(psi)) / e                # > 0 vira à direita
    return _limitar(-math.atan(cfg["carro"]["entre_eixos"] * curvatura), cfg)


def reta_no_eixo_traseiro(psi, d, cfg):
    ux, uy = math.cos(psi), math.sin(psi)
    return (-d * uy + cfg["camera"]["frente"], d * ux, ux, uy)


def reta_na_camera(reta, cfg):
    px, py, ux, uy = reta
    px -= cfg["camera"]["frente"]
    return math.atan2(uy, ux), ux * py - uy * px


def mover_reta(reta, ds, alfa):
    """Atualiza a reta (parada no mundo) depois de o carro andar ds e girar alfa para a direita."""
    px, py, ux, uy = reta
    px -= ds
    c, s = math.cos(alfa), math.sin(alfa)
    return (px * c + py * s, -px * s + py * c, ux * c + uy * s, -ux * s + uy * c)


def alvo_destino(direcao, cfg):
    """Distância da linha transversal até o centro da faixa de destino."""
    cc, d_alvo = cfg["curva"], cfg["seguidor"]["d_alvo"]
    if direcao == "direita":
        return cc["largura_rua"] - 2 * cc["largura_linha"] - d_alvo
    return d_alvo


def distancia_inicio(direcao, cfg):
    """Distância da câmera até a linha à frente em que a curva deve começar."""
    return alvo_destino(direcao, cfg) + cfg["curva"]["r_nominal"] - cfg["camera"]["frente"]


# ------------------------------------------------------------------------------------------
# Máquina de estados
# ------------------------------------------------------------------------------------------

def _velocidade(modo, cfg):
    vel = cfg["velocidade"]
    return {"parado": 0.0, "cruzeiro": vel["cm_s_cruzeiro"], "curva": vel["cm_s_curva"]}[modo]


def _atualizar_placas(e, placas, t, cfg):
    """Confirma a placa depois de N quadros seguidos e guarda a curva que ela pede."""
    pc = cfg["placas"]
    nome = placas[0][0] if placas and t >= e["ignorar_ate"] else None
    if nome is None:
        e["sem_placa"] += 1
        e["placa"], e["placa_quadros"] = None, 0
        return
    e["sem_placa"] = 0
    if nome == e["placa"]:
        e["placa_quadros"] += 1
    else:
        e["placa"], e["placa_quadros"] = nome, 1
    if e["placa_quadros"] >= pc["quadros_confirmacao"]:
        acao = pc["acoes"].get(nome, "reto")
        e["pendente"] = acao if acao in ("esquerda", "direita") else None
        e["andado_apos_placa"] = None          # a placa ainda está à vista


def _iniciar_curva(e, t, cfg):
    """Começa a curva já decidida em e["direcao"], com a z_frente atual (se houver)."""
    e["girado"], e["t_curva"] = 0.0, t
    if cfg["curva"]["estrategia"] == "manobra" and e["z_frente"] is not None:
        sinal = 1 if e["direcao"] == "direita" else -1
        # Linha transversal à frente, apontando para o lado da curva
        e["reta_ref"] = reta_no_eixo_traseiro(sinal * math.pi / 2, -sinal * e["z_frente"], cfg)
        e["d_alvo_ref"] = -sinal * alvo_destino(e["direcao"], cfg)
        e["nome"] = "MANOBRA"
    else:
        e["nome"] = "GIRANDO"


def passo(e, img, placas, semaforo, giro, t, dt, cfg):
    cc, pc, rq = cfg["curva"], cfg["placas"], cfg["reaquisicao"]

    # Movimento desde o quadro anterior
    ds = e["v"] * dt
    e["girado"] += abs(giro)
    if e["nome"] == "MANOBRA":
        e["reta_ref"] = mover_reta(e["reta_ref"], ds, giro)
    if e["andado_apos_placa"] is not None:
        e["andado_apos_placa"] += ds

    if e["nome"] == "LARGADA":
        verde = bool(semaforo) and semaforo[0][0] == "semaforo_verde"
        e["verdes"] = e["verdes"] + 1 if verde else 0
        e["esterco"] = 0.0
        if e["verdes"] >= cfg["largada"]["quadros_verde"]:
            e["nome"] = "SEGUINDO"
        else:
            e["v"] = 0.0
            return 0.0, "parado"

    deteccao = detectar_borda_direita(img, cfg)
    z_medido = linha_a_frente(img, cfg)
    if e["nome"] == "SEGUINDO":
        _atualizar_placas(e, placas, t, cfg)

    if e["nome"] == "SEGUINDO":
        if deteccao is not None:
            e["esterco"] = controle(deteccao[0], deteccao[1], e["v"], cfg)
        # Só vale com o carro alinhado com a borda; torto, o centro da imagem aponta para
        # linhas que não estão no caminho
        alinhado = deteccao is not None and abs(deteccao[0]) < math.radians(cc["psi_alinhado"])
        if alinhado and z_medido is not None and z_medido < cc["d_deteccao"]:
            # Rua acaba à frente: o lado vem da placa ou, sem placa, da geometria
            if e["pendente"] is not None:
                e["direcao"] = e["pendente"]
            else:
                z_fim = fim_da_borda(img, deteccao[0], deteccao[1], z_medido, cfg)
                e["direcao"] = "direita" if z_medido - z_fim > cc["gap_saida_direita"] else "esquerda"
            e["pendente"], e["andado_apos_placa"] = None, None
            e["z_frente"] = z_medido
            e["nome"] = "APROXIMANDO"
        elif e["pendente"] is not None and e["sem_placa"] >= pc["quadros_placa_perdida"]:
            # Rua continua e a placa já sumiu: conta a distância até começar a curva
            if e["andado_apos_placa"] is None:
                e["andado_apos_placa"] = 0.0
            if e["andado_apos_placa"] >= pc["distancia_apos_placa"]:
                e["direcao"], e["z_frente"] = e["pendente"], None
                e["pendente"], e["andado_apos_placa"] = None, None
                _iniciar_curva(e, t, cfg)

    elif e["nome"] == "APROXIMANDO":
        if deteccao is not None:
            e["esterco"] = controle(deteccao[0], deteccao[1], e["v"], cfg)
        # Perto do carro a linha sai por baixo da imagem; daí em diante estima pelo deslocamento
        e["z_frente"] = z_medido if z_medido is not None else e["z_frente"] - ds
        if e["z_frente"] <= distancia_inicio(e["direcao"], cfg):
            _iniciar_curva(e, t, cfg)

    if e["nome"] == "MANOBRA":
        # Não é elif: a manobra pode começar neste mesmo quadro
        psi_prev, d_prev = reta_na_camera(e["reta_ref"], cfg)
        referencia = referencia_manobra(img, psi_prev, d_prev, cfg)
        if referencia is not None:
            e["reta_ref"] = reta_no_eixo_traseiro(referencia[0], referencia[1], cfg)
        psi_ref, d_ref = reta_na_camera(e["reta_ref"], cfg)
        e["esterco"] = esterco_encaixe(psi_ref, d_ref, e["d_alvo_ref"], cfg)
        fim = abs(psi_ref) < math.radians(cc["psi_fim"]) and e["girado"] > math.radians(cc["giro_min_fim"])
        if fim or e["girado"] > math.radians(cc["giro_max"]):
            e["nome"], e["esterco"], e["estaveis"] = "REAQUISICAO", 0.0, 0

    elif e["nome"] == "GIRANDO":
        sinal = 1 if e["direcao"] == "esquerda" else -1
        e["esterco"] = _limitar(sinal * math.radians(cc["esterco_giroscopio"]), cfg)
        if e["girado"] >= math.radians(cc["giro_alvo"]) or t - e["t_curva"] > cc["tempo_max"]:
            e["nome"], e["esterco"], e["estaveis"] = "REAQUISICAO", 0.0, 0

    elif e["nome"] == "REAQUISICAO":
        valida = (deteccao is not None and abs(deteccao[0]) < math.radians(rq["psi_tolerancia"])
                  and deteccao[1] < rq["d_max"])
        if valida:
            e["estaveis"] += 1
            e["esterco"] = controle(deteccao[0], deteccao[1], e["v"], cfg)
        else:
            e["estaveis"] = 0
        if e["estaveis"] >= rq["quadros_estaveis"]:
            e["nome"] = "SEGUINDO"
            e["ignorar_ate"] = t + pc["ignorar_apos_curva"]

    modo = "curva" if e["nome"] in ("MANOBRA", "GIRANDO") else "cruzeiro"
    e["v"] = _velocidade(modo, cfg)
    return e["esterco"], modo