"""Resultados Hall/BNO comuns, sem importar sensores, Tk ou atuadores.

Nao converte ganho de rumo (us/grau BNO) em ganho de PID visual.
Uma instancia e um snapshot: nao troca parametros durante um movimento.
"""
from dataclasses import dataclass, field
from pathlib import Path
import hashlib
import json
import math
from datetime import datetime

ESCALA_HALL_MM = 17.756828042029266


def numero(valor, minimo, maximo, inteiro=False):
    if (type(valor) not in (int, float) or not math.isfinite(valor)
            or not minimo <= valor <= maximo or (inteiro and int(valor) != valor)):
        raise ValueError('valor fora da faixa ou unidade esperada')
    return int(valor) if inteiro else float(valor)


def instante(valor):
    try:
        data=datetime.fromisoformat(valor)
        return data.timestamp() if data.tzinfo is not None else float('-inf')
    except (ValueError,TypeError,OverflowError):return float('-inf')


@dataclass
class CalibracaoMovimento:
    valores: dict = field(default_factory=dict)
    origens: dict = field(default_factory=dict)
    avisos: list = field(default_factory=list)

    def ganho(self, padrao):
        return self.valores.get('ganho', padrao)

    def parada(self, padrao):
        return self.valores.get('parada', padrao)

    def curva(self, lado, alvo, padrao):
        return self.valores.get(f'curva_{lado.upper()}_{alvo:g}', padrao)

    def distancia_parada_m(self):
        p = self.valores.get('parada')
        return None if p is None else p * self.valores.get('mm_por_pulso',ESCALA_HALL_MM) / 1000

    def velocidade(self, padrao):
        return self.valores.get('velocidade', padrao)

    def seguimento(self, preview_padrao, velocidade_padrao):
        # Preview nunca e encurtado pelo ajuste. Nao adia parada por perda de linha.
        return (max(preview_padrao, self.distancia_parada_m() or 0),
                self.velocidade(velocidade_padrao))

    def resumo(self):
        return 'AUTO: ' + (', '.join(sorted(self.valores)) if self.valores else 'sem resultados aplicáveis')

    def situacao(self, campos=None):
        usados = [o for k,o in self.origens.items() if campos is None or k in campos]
        if not usados: return 'sem resultados; ajustes locais'
        if any(o.get('status')=='COMPARTILHADO' for o in usados):return 'compartilhada'
        return ('experimental' if any(o['status'] in ('EXPERIMENTAL','PROPOSTO')
                                      for o in usados) else 'aprovada')

    def registro(self):
        return dict(valores=dict(self.valores), origens=dict(self.origens), avisos=list(self.avisos))


def carregar_calibracao(diretorio=None, *, usar_experimentais=True, incluir_perfil=True):
    """Aprovados primeiro; resultados/ajustes experimentais validos mais novos por campo.

    Curvas exigem lado E alvo correspondentes. Parada/ganho nao sao escalados
    pela distancia total da rota: sao parametros do acionamento, nao metas.
    Condicoes de origem continuam registradas; isso nao valida outra pista/carga.
    """
    pasta = Path(diretorio) if diretorio is not None else Path(__file__).resolve().parent
    saida = CalibracaoMovimento()
    candidatos = []
    for nome in ('CALIBRACAO_MOVIMENTO.json', 'AUTOCALIBRACAO_RESULTADOS.json',
                 'AUTOCALIBRACAO_AJUSTES_EXPERIMENTAIS.json'):
        p = pasta / nome
        if not p.exists():
            continue
        try:
            bruto = p.read_bytes()
            d = json.loads(bruto)
            if type(d) is not dict or type(d.get('schema')) is not int or d['schema'] != 1:
                raise ValueError('schema invalido')
            status = d.get('status')
            aprovado = status in ('APROVADO', 'APROVADO_PARCIAL')
            if not aprovado and (not usar_experimentais or status not in ('PROPOSTO', 'EXPERIMENTAL')):
                continue
            perfis = d.get('perfis')
            if nome.endswith('AJUSTES_EXPERIMENTAIS.json'):
                if type(perfis) is not dict: raise ValueError('perfis invalidos')
                entradas = list(perfis.values())
            else:
                entradas = [d]
            for entrada in entradas:
                if type(entrada) is not dict: raise ValueError('perfil invalido')
                candidatos.append((str(entrada.get('atualizado_em', entrada.get('salvo_em', ''))),
                                   nome, entrada, status, hashlib.sha256(bruto).hexdigest()))
        except (OSError, ValueError, TypeError) as exc:
            saida.avisos.append(f'{nome}: {exc}; preservados padrões/valores anteriores')

    def guardar(chave, valor, minimo, maximo, origem, inteiro=False):
        try:
            saida.valores[chave] = numero(valor, minimo, maximo, inteiro)
            saida.origens[chave] = dict(origem)
        except ValueError as exc:
            saida.avisos.append(f"{origem['arquivo']}/{chave}: {exc}")

    for data, nome, d, status, sha in sorted(candidatos, key=lambda c: (instante(c[0]), c[1])):
        cond = d.get('condicoes', {})
        if type(cond) is not dict:
            saida.avisos.append(f'{nome}: condicoes invalidas'); continue
        try:
            if 'distancia_m' in cond:numero(cond['distancia_m'],1,50,True)
            if 'angulo_graus' in cond:numero(cond['angulo_graus'],1,360)
        except ValueError:
            saida.avisos.append(f'{nome}: condicoes fora da faixa'); continue
        escala = cond.get('mm_por_pulso', ESCALA_HALL_MM)
        if type(escala) not in (int, float) or not math.isfinite(escala) or abs(escala-ESCALA_HALL_MM)>1e-9:
            saida.avisos.append(f'{nome}: escala Hall incompativel'); continue
        origem = dict(arquivo=nome, status=status, data=data, sha256=sha,
                      sessao=d.get('sessao_origem'), condicoes=cond)
        if 'corte_curva' in d:
            aprendidos = d.get('parametros_aprendidos')
            if aprendidos is not None and (type(aprendidos) is not list or any(type(x) is not str for x in aprendidos)):
                saida.avisos.append(f'{nome}: parametros aprendidos invalidos'); continue
            origem['legado_sem_contagem'] = aprendidos is None
            if aprendidos is None or 'parada' in aprendidos:
                guardar('parada', d.get('corte_reta_pulsos'), 0, 50, origem, True)
            try: alvo = numero(cond.get('angulo_graus'), 1, 360)
            except ValueError: continue
            curvas = d.get('corte_curva')
            if type(curvas) is not dict: continue
            for lado in ('ESQUERDA', 'DIREITA'):
                if aprendidos is None or f'curva_{lado}' in aprendidos:
                    guardar(f'curva_{lado}_{alvo:g}', curvas.get(lado), 0, alvo-1, origem)
            continue
        rec = d.get('recomendacoes', {})
        if type(rec) is not dict:
            saida.avisos.append(f'{nome}: recomendacoes invalidas'); continue
        for campo, chave, atributo, minimo, maximo, inteiro in (
            ('ganho_auto_reta','ganho','ganho_us_grau',1,12,False),
            ('parada_reta','parada','pulsos',0,50,True),
        ):
            r = rec.get(campo, {})
            if type(r) is dict and r.get('status')=='PROPOSTO':
                guardar(chave,r.get(atributo),minimo,maximo,origem,inteiro)
                if campo=='parada_reta' and r.get('velocidade_mediana_m_s') is not None:
                    guardar('velocidade',r['velocidade_mediana_m_s'],.001,5,origem)
        curvas=rec.get('curvas', {})
        if type(curvas) is not dict: continue
        for chave,r in curvas.items():
            if type(chave) is not str or type(r) is not dict or r.get('status')!='PROPOSTO':continue
            try:
                lado,angulo=chave.rsplit('_',1);alvo=numero(float(angulo),1,360)
                if lado.upper() not in ('ESQUERDA','DIREITA'):continue
                guardar(f'curva_{lado.upper()}_{alvo:g}',r.get('graus'),0,alvo-1,origem)
            except (ValueError,TypeError):
                saida.avisos.append(f'{nome}: chave angular invalida')
    from _perfil_movimento import pasta as pasta_perfil
    if incluir_perfil and (pasta_perfil(pasta)/'PERFIL_MOVIMENTO.json').exists():
        from _perfil_movimento import carregar_perfil
        perfil=carregar_perfil(pasta)
        for k,v in perfil.valores.items():
            chave={'ganho_reta':'ganho','parada_pulsos':'parada'}.get(k,k)
            saida.valores[chave]=v
            saida.origens[chave]=dict(arquivo='PERFIL_MOVIMENTO.json',status='COMPARTILHADO',
                                     revisao=perfil.revisao,origem=perfil.origens.get(k,{}))
        # Corte removido por troca de esterco nao pode ressurgir de um legado.
        for k in list(saida.valores):
            if k.startswith('curva_') and k not in perfil.valores:
                saida.valores.pop(k);saida.origens.pop(k,None)
    return saida


def registrar_uso(programa, calibracao, aplicados, diretorio=None):
    pasta=Path(diretorio) if diretorio is not None else Path(__file__).resolve().parent
    linha=dict(timestamp=datetime.now().astimezone().isoformat(), programa=programa,
               calibracao=calibracao.registro(), aplicados=aplicados)
    try:
        with (pasta/'CALIBRACAO_CONSUMO.jsonl').open('a',encoding='utf-8') as f:
            f.write(json.dumps(linha,ensure_ascii=False,allow_nan=False)+'\n')
    except (OSError,ValueError):pass  # log nao arma, atrasa parada ou altera atuacao
