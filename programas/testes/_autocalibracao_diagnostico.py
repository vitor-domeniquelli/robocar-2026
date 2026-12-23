"""Apresentacao de evidencias capturadas antes de limpar a tentativa de START."""


def descrever_faixas(livres, bloqueados, minimos, requisitos):
    """Intervalos no referencial bruto do sensor, inclusive sem retornos."""
    passo = 360 / len(requisitos)
    return tuple(dict(indice=i, inicio_graus=i*passo, fim_graus=(i+1)*passo,
                      estado=('bloqueado' if b >= 2 else
                              'livre' if l >= 3 and b == 0 else 'sem_evidencia'),
                      minimo_m=m, necessario_m=r, scans_livres=l, scans_proximos=b)
                 for i, (l, b, m, r) in enumerate(zip(livres, bloqueados, minimos, requisitos)))


def desenhar_lidar(parent, evidencia):
    """Mapa de evidencias; dados legados nunca recebem angulos inventados."""
    import tkinter as tk
    painel = tk.Frame(parent, width=250)
    painel.pack(side='left', fill='y', padx=(0, 8))
    canvas = tk.Canvas(painel, width=245, height=210, highlightthickness=0)
    canvas.pack()
    diag = (evidencia or {}).get('lidar_diagnostico') or {}
    dados = diag.get('movimento') or diag.get('area') or {}
    faixas = dados.get('faixas') or ()
    cores = {'livre': '#43a047', 'bloqueado': '#e53935', 'sem_evidencia': '#ffb300'}
    canvas.create_oval(45, 20, 205, 180, fill='#b0bec5')
    for f in faixas:
        a, b = f['inicio_graus'], f['fim_graus']
        canvas.create_arc(45, 20, 205, 180, start=90-b, extent=b-a,
                          fill=cores[f['estado']], outline='white')
    canvas.create_oval(108, 83, 142, 117, fill='#263238')
    canvas.create_text(125, 100, text='LiDAR', fill='white', font=('Arial', 8))
    for x, y, texto in ((125, 8, '0°'), (225, 100, '90°'),
                        (125, 194, '180°'), (25, 100, '270°')):
        canvas.create_text(x, y, text=texto, font=('Arial', 9))
    texto = 'Verde: livre | Vermelho: bloqueado\nAmarelo: sem evidência'
    if not faixas:
        texto = 'Ângulos não registrados\nNão é possível localizar o setor.'
    tk.Label(painel, text=texto+'\nÂngulos do sensor;\nfrente não confirmada.',
             justify='left', font=('Arial', 9), wraplength=245).pack()


def numero(valor, casas=2):
    return "indisponível" if valor is None else f"{valor:.{casas}f}".replace(".", ",")


def nome_etapa(modo):
    return {"RETA_AUTO": "reta", "PARADA": "ensaio de parada",
            "CURVA_ESQ": "curva à esquerda", "CURVA_DIR": "curva à direita"}.get(modo, modo)


def explicar_start(motivo, dados):
    linhas = [f"Motivo: {motivo}", "", "CONDIÇÃO LIDA / CONDIÇÃO NECESSÁRIA"]
    etapa = dados.get("retomada")
    if etapa:
        linhas[1:1] = [f"Etapa pendente: {nome_etapa(etapa['modo'])}. Reposicione o carrinho; OK fecha o aviso e um novo START retoma esta etapa.",
                       f"Concluídos: {etapa['retas']} retas, {etapa['paradas']} paradas, {etapa['curvas_esq']} curvas à esquerda e {etapa['curvas_dir']} à direita.",
                       "Etapas concluídas serão mantidas. Um ensaio interrompido será refeito desde o início."]
    b = dados.get("bno_estabilidade", {})
    c = dados.get("bno_calibracao", {})
    linhas += [f"BNO calibração: GYR {c.get('gyr', 'indisponível')}/3 e ACC {c.get('acc', 'indisponível')}/3; exige ambos 3/3.",
               f"Idade da amostra BNO: {numero(dados.get('bno_idade_s'), 3)} s; máximo 0,300 s. Tempo máximo permitido para leitura: 0,200 s.",
               f"BNO estabilidade: {numero(b.get('estavel_s'))} s; exige {numero(b.get('necessario_s'))} s contínuos.",
               f"Último reinício da janela BNO: {b.get('motivo', 'sem diagnóstico registrado')}.",
               f"Variação nesse reinício: {numero(b.get('variacao_graus'))}°; limite {numero(b.get('limite_graus'))}° por eixo.",
               f"Intervalo nesse reinício: {numero(b.get('intervalo_s'), 3)} s; exige > 0 e ≤ {numero(b.get('limite_intervalo_s'), 3)} s."]
    p, s = dados.get("proximidade", {}), dados.get("lidar_diagnostico", {})
    distancia = p.get("lidar_m")
    if dados.get('sem_lidar'):
        linhas += ['', 'MODO SEM LiDAR: verificações de área, distância e disponibilidade dispensadas.']
    else:
        linhas += ["", f"LiDAR distância atual: {numero(None if distancia is None else distancia*100, 1)} cm; exige > {numero(s.get('limite_m', .3)*100, 1)} cm.",
               f"LiDAR idade da leitura: {numero(s.get('idade_s'), 3)} s; máximo {numero(s.get('limite_idade_s'), 3)} s.",
               f"LiDAR estado: {p.get('detalhe', 'leitura indisponível')}."]
    for chave, titulo in (("area", "Área inicial"), ("movimento", "Espaço do movimento")):
        a = s.get(chave)
        if not a:
            continue
        linhas += [f"{titulo}: {a['livres']}/{a['total']} faixas livres; exige {a['total']}/{a['total']}. Bloqueadas: {a['bloqueados']}; sem confirmação: {a['desconhecidos']}.",
                   f"Amostragem: {a['scans']}/{a['scans_necessarios']} scans; {numero(a['decorrido_s'])}/{numero(a['necessario_s'])} s mínimos."]
        if "idade_scan_s" in a:
            linhas.append(f"Idade do scan: {numero(a['idade_scan_s'], 3)} s; máximo {numero(a['limite_idade_scan_s'], 3)} s.")
        for leitura in a.get("leituras", []):
            operador = "≥" if chave == "area" else ">"
            linhas.append(f"Faixa {numero(leitura['angulo'], 0)}°: objeto a {numero(leitura['medido_m']*100, 1)} cm; espaço necessário {operador} {numero(leitura['necessario_m']*100, 1)} cm (observado nesta verificação).")
        if a['desconhecidos']:
            linhas.append("Faixa sem confirmação não significa objeto detectado: faltou evidência suficiente de espaço livre.")
        for faixa in a.get('faixas', ()):
            if faixa['estado'] != 'livre':
                linhas.append(f"Setor {faixa['inicio_graus']:g}–{faixa['fim_graus']:g}°: "
                              f"{faixa['estado']}; scans livres {faixa['scans_livres']}/3, "
                              f"próximos {faixa['scans_proximos']}/2.")
    if "hall_pulsos" in dados:
        linhas += ["", f"Hall: {dados['hall_pulsos']} pulsos; referência START: {dados.get('hall_referencia', 'indisponível')}; exige nenhuma mudança durante a espera.",
                   f"Eventos Hall perdidos: {dados.get('hall_perdidos', 'indisponível')}; exige 0."]
    if dados.get("pose_diagnostico"):
        linhas += [dados["pose_diagnostico"]]
    if dados.get("controlador_falha"):
        linhas += [f"Controlador: {dados['controlador_falha']}; exige ausência de falha."]
    linhas += ["", "Toque em OK para fechar. Depois solicite um novo START."]
    return "\n".join(linhas)
