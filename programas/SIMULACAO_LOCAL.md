# Simulação local dos programas

Use `-simulacao` para executar fora da Raspberry, tanto em Windows quanto em Linux com ambiente gráfico. Também são aceitos `--simulacao` e `--simular`. O parâmetro é explícito: sem ele o programa mantém o modo real. Não existe troca automática para simulação quando falta um driver.

## Comandos

Na pasta `programas/testes`, como no terminal do pesquisador:

```sh
py motores_teste.py -simulacao
```

No Linux:

```sh
python3 motores_teste.py -simulacao
```

O mesmo parâmetro funciona nos 17 programas do painel. Exemplos:

```sh
py autocalibracao_movimento_teste.py -simulacao
py percurso_programado_teste.py -simulacao
py lidar_c1_mapa_teste.py -simulacao
py master_teste.py -simulacao
```

Para usar o painel inteiro nesse modo, a partir de `programas/testes`:

```sh
py ../painel_testes.py -simulacao
# Linux: python3 ../painel_testes.py -simulacao
```

O painel simulado abre subprocessos com o mesmo Python que o iniciou, e mantém desativadas as consultas/trocas de WiFi e o monitor físico de toque da Raspberry.

## Dependências

O Motores PWM simulado precisa apenas de Python com Tkinter, sem instalar `board`, Blinka ou drivers PCA9685. As interfaces de imagem precisam de NumPy/Pillow. Gravação/replay de vídeo exige também PyAV; essa operação não foi exercitada na validação descrita abaixo.

Na raiz do projeto, usando o Python/ambiente virtual escolhido:

```sh
py -m pip install -r programas/requirements-simulacao.txt
# Linux, dentro de um ambiente virtual:
python3 -m pip install -r programas/requirements-simulacao.txt
```

Tkinter precisa estar disponível no interpretador e, no Linux, é necessário um ambiente gráfico. Não é um modo de GUI headless.

## Comportamento e arquivos

Uma faixa vermelha identifica SIMULAÇÃO LOCAL — SEM HARDWARE REAL nas janelas. Foram mantidas as GUIs dos programas; o Controle BT simulado usa um console local de botões com o decoder/controlador existente, sem UART ou Bluetooth reais.

Motores PWM usa os mesmos controles de canais, reversão e emergência sobre um PCA9685 em memória. Percursos/Auto usam BNO e pulsos sintéticos, modelo cinemático simplificado e o controlador existente em memória. LiDAR mostra uma sala sintética estática; o SLAM nesse cenário não comprova fusão ou odometria física. Os programas que já tinham simuladores reutilizam esses modos (câmeras, placas/Hailo, BNO, buzzer, odometria, borda e MASTER). Nenhuma simulação avalia a precisão dos sensores/modelos reais.

Cada programa roda em uma cópia de seus fontes em `resultados/simulacao/<programa>/projeto/`. JSONs e resultados reais não são copiados para ela. Configurações, logs e resultados gerados ficam nessa cópia, separados dos arquivos do programa real; configurações simuladas permanecem disponíveis na próxima execução simulada. `SIMULACAO_LOCAL.json` marca os dados dessa pasta; payloads/eventos da Auto adaptada também são marcados como simulados. Não promover resultados sintéticos a calibração física.

Os drivers de hardware usados pelo projeto são bloqueados no processo simulado, assim como aberturas de dispositivos `/dev/`/portas Windows e conexões de rede. Isso não instala módulos `board` falsos no ambiente Python. O modo real não depende dos novos helpers: eles só são importados quando o parâmetro de simulação está presente.

Para escolher outra pasta de simulação, defina `SIGNURB_SIMULACAO_DIR`. As variáveis `SIGNURB_SIMULACAO_QA*`/`FECHAR_MS` são ganchos exclusivos dos testes automatizados e não são necessárias para o uso normal.

## Validação observada — 02/12/2026, CC323

- 17 GUIs iniciadas por subprocessos no Windows com `-simulacao`, sem traceback, com faixa de simulação e geometria853 × 480 verificadas; JSONs reais preservados porhash.
- 93 testes locais aprovados (86regressões +7novos de simulação), seis autotestes de funções existentes.
- Interações nas sete interfaces adaptadas: barras/emergência de motores, comandos BT, estado BNO/pulsos/controlador dos percursos, aquisição LiDAR sintética e mapa SLAM com scans aceitos.
- Painel Windows abriu e aguardou um subprocesso Motores PWM simulado e manteve WiFi desativado.
- Captura nativa PrintWindow do Motores PWM853 × 480 inspecionada. A faixa recebeu espaço próprio para não cobrir o título/controles.
- Avisos Tk de callbacks/tema de roots já destruídos aparecem na suíte agregada de múltiplas janelas; as asserções passam e a rodada final por subprocessos encerrou com código0 nos 17 programas.

Evidências em `resultados/simulacao-local-cc323/`; scripts `scripts/qa_simulacao_local.py`, `scripts/qa_simulacao_interativa.py` e teste `validar_simulacao_local.py`.

## Implantação e pendências

Mudança destinada à execução local fora da Raspberry. Programas de produção da Raspberry não foram substituídos. O teste Linux permanece PENDENTE: os quatro caminhos SSH conhecidos ficaram indisponíveis e não há WSL instalado neste notebook. Não declarar GUI Linux validada apenas por portabilidade do código. Nenhum sensor/motor real ou START físico foi acionado.

Em MASTER, CC323 acrescentou somente o encaminhamento inicial do parâmetro; alterações de campos/abas das CC326/327 feitas em paralelo foram preservadas. Não atribuir essas alterações à simulação nem enviar essa cópia inteira sobre uma versão ativa diferente.

## Correção da janela de dicas — CC329

Mesmo com `-simulacao`, as instruções originais aparecem antes dos controles. É necessário confirmar a leitura pelo botão de aceite (por exemplo, **Entendi — iniciar no neutro**). **Cancelar** ou fechar a janela encerra sem abrir os controles. A faixa vermelha identifica a simulação também nessa janela; nenhuma confirmação aciona hardware real.

Corrigido nos sete adaptadores novos; os dez simuladores nativos mantêm suas instruções existentes. No Controle BT, o console simulado corresponde à opção CONTROLAR CARRINHO; não abre uma UART real.

Depois de atualizar os arquivos, feche a execução simulada anterior e execute novamente o mesmo comando. A cópia isolada dos fontes é atualizada automaticamente; não é necessário apagar suas configurações simuladas.

Validação Windows:96testes aprovados,17GUIs iniciadas,teste da janela original Motores PWM sem aceite automático verificando que aguarda,que CANCELAR não abre controles eque somente ENTENDI abre a janela principal. Capturas853×480 em `resultados/dicas-simulacao-cc329/`. Nenhuma fonte de produção da Raspberry foi substituída;Linuxcontinua semvalidação deexecução porindisponibilidadedeSSH.
