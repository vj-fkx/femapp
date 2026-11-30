# Requisitos — 014 project-files

Status: aprovado · Data: 2026-11-30

## 1. Contexto e objetivo

Da 005 à 013 o femapp desenha, prepara, malha, analisa e mostra pórticos,
mas tudo vive na memória: fechar o programa perde o trabalho. Esta feature
dá ao projeto um arquivo próprio, `.femapp`, que guarda e devolve o estado
inteiro: o desenho, o documento do modelo, a malha e os resultados
(REQ-G-23). Ela também exporta a malha e os resultados em VTK `.vtu`, para
o ParaView e outros programas (REQ-G-24).

Com o arquivo, finalmente dá para abrir um desenho de 100 mil trechos com a
malha de 1 milhão de Tet4, e medir o NFR-005-02, adiado desde a 005.

## 2. Histórias de usuário

- **US-1** Como engenheiro, quero salvar o projeto e abri-lo depois
  exatamente como estava, com o desenho, o modelo, a malha e os resultados,
  para continuar o trabalho sem refazer nada.
- **US-2** Como engenheiro, quero ser avisado antes de perder alterações não
  salvas, e ver no título da janela qual projeto está aberto e se há
  alterações.
- **US-3** Como engenheiro, quero reabrir rapidamente os últimos projetos e
  abrir um projeto pela linha de comando ou arrastando-o para a janela.
- **US-4** Como engenheiro, quero recuperar o trabalho depois de uma queda
  do programa.
- **US-5** Como engenheiro, quero reabrir o projeto com a mesma vista e as
  mesmas opções de exibição.
- **US-6** Como engenheiro, quero exportar a malha e todos os resultados em
  `.vtu`, para pós-processar no ParaView.
- **US-7** Como usuário, quero que salvar e abrir projetos grandes não
  trave a interface.
- **US-8** Como mantenedor, quero que um arquivo de uma versão antiga do
  femapp continue abrindo nas versões novas.

## 3. Requisitos funcionais (EARS)

### Projeto

| ID | Requisito | História |
|----|-----------|----------|
| REQ-014-01 | O sistema DEVE oferecer no menu File: New, Open, Save, Save As e Export VTU, com os atalhos padrão da plataforma (`QKeySequence::New`, `Open`, `Save`, `SaveAs`). | US-1, US-6 |
| REQ-014-02 | QUANDO o usuário salvar, O sistema DEVE gravar no arquivo `.femapp`: <br>• o desenho, com os ids das entidades e o próximo id; <br>• o documento do modelo, com os ids dos itens, as unidades, o caso ativo e as opções da análise; <br>• a malha (gerada pelo MESH ou importada), com os grupos e a origem de cada nó e elemento no desenho (REQ-009-10); <br>• todos os resultados, cada um com o que foi analisado e se está atual (REQ-011-11, 12); <br>• a vista (REQ-014-12). <br>O histórico de desfazer NÃO é salvo. | US-1 |
| REQ-014-03 | QUANDO o usuário abrir um `.femapp`, O sistema DEVE restaurar tudo o que o REQ-014-02 grava, de modo que salvar de novo produza o mesmo conteúdo. Um resultado salvo como atual DEVE abrir atual, e um desatualizado, desatualizado. Os ids das entidades e dos itens DEVEM se manter, e os novos DEVEM continuar depois dos maiores salvos. O histórico de desfazer começa vazio. | US-1 |
| REQ-014-04 | O arquivo DEVE ser um JSON único em UTF-8, com `"formatVersion"` e a versão do femapp que o gravou. Os arrays numéricos grandes (as coordenadas e a conectividade da malha e os valores dos resultados) DEVEM ir em binário little-endian codificado em base64; o resto, em JSON legível. Os números de ponto flutuante DEVEM voltar exatamente iguais (sem perda). | US-1, US-7 |
| REQ-014-05 | QUANDO o usuário pedir New ou Open, ou fechar a janela, com alterações não salvas, O sistema DEVE perguntar se salva, descarta ou cancela. Cancelar mantém tudo como está. | US-2 |
| REQ-014-06 | O título da janela DEVE mostrar o nome do projeto ("Untitled" antes de salvar) e um marcador de alterações não salvas. Uma alteração é qualquer edição do desenho ou do documento (inclusive desfazer e refazer), uma nova malha, um novo resultado ou uma mudança das opções de exibição (mover a câmera não conta; ela é salva junto quando o projeto é salvo). Desfazer até o ponto salvo volta a não ter alterações. | US-2 |
| REQ-014-07 | SE o arquivo não puder ser lido (inexistente, sem permissão, JSON inválido, campo faltando ou com tipo errado, dados binários incoerentes), ENTÃO O sistema DEVE informar o arquivo e o motivo, sem alterar o projeto aberto. SE o arquivo for de uma versão de formato mais nova que a do programa, ENTÃO O sistema DEVE recusá-lo, dizendo a versão necessária. | US-1, US-8 |
| REQ-014-08 | SE a gravação falhar (sem permissão, disco cheio), ENTÃO O sistema DEVE informar o motivo e manter intacto o arquivo anterior: a gravação vai para um arquivo temporário, que só substitui o anterior quando completa. | US-1 |
| REQ-014-09 | QUANDO o sistema abrir um arquivo de uma versão de formato anterior, O sistema DEVE convertê-lo para a atual na memória. A primeira versão do formato é a 1. | US-8 |

### Conveniências

| ID | Requisito | História |
|----|-----------|----------|
| REQ-014-10 | O sistema DEVE oferecer em File um submenu Recent Files com os 10 últimos projetos abertos ou salvos, o mais recente primeiro, guardados entre as sessões. Um arquivo que não existe mais DEVE ser avisado e tirado da lista ao ser escolhido. | US-3 |
| REQ-014-11 | QUANDO o femapp for iniciado com o caminho de um `.femapp` na linha de comando, ou um `.femapp` for arrastado para a janela, O sistema DEVE abri-lo (com o aviso do REQ-014-05, se for o caso). O arrastar de um `.msh` continua importando a malha (REQ-004-04). | US-3 |
| REQ-014-12 | A vista salva no projeto DEVE incluir a câmera (posição, alvo, projeção) e as opções de exibição: o modo e as cores da malha, os elementos e nós mostrados, a grade e os eixos, a exibição de resultados e da seção extrudada, o resultado escolhido e as opções da 012 e da 013 (grandeza, escalas, faixas, diagrama). Ao abrir, a vista volta como foi salva. | US-5 |
| REQ-014-13 | ENQUANTO houver alterações não salvas, O sistema DEVE gravar uma cópia de recuperação a cada 5 minutos (intervalo configurável, ou desligado), numa pasta de dados do aplicativo, sem tocar no arquivo do usuário. A cópia DEVE ser apagada ao salvar, ao descartar as alterações e ao fechar normalmente. | US-4 |
| REQ-014-14 | QUANDO o femapp iniciar e houver uma cópia de recuperação de uma sessão que não terminou normalmente, O sistema DEVE oferecer recuperá-la ou descartá-la. O projeto recuperado DEVE abrir com alterações não salvas, ligado ao arquivo original (se havia um), para que o usuário decida salvá-lo. | US-4 |

### Exportação VTK

| ID | Requisito | História |
|----|-----------|----------|
| REQ-014-15 | QUANDO o usuário pedir Export VTU e escolher um nome, O sistema DEVE gravar: <br>• um `.vtu` (VTK XML UnstructuredGrid) com a malha e os grupos, sem resultados, se não houver nenhum; <br>• senão, um `.vtu` por resultado (caso ou combinação; na flambagem, um por modo) e um `.pvd` que os reúne, legível pelo ParaView. <br>Os resultados desatualizados também vão, marcados como tais. | US-6 |
| REQ-014-16 | Cada `.vtu` DEVE ter: <br>• os nós e as células de todos os tipos da malha, com o tipo VTK correspondente (linear e quadrático; os de ordem acima de 2 como a célula linear dos vértices, com um aviso); <br>• os grupos da malha como dados de célula; <br>• os deslocamentos e as rotações nodais como vetores de ponto; <br>• as reações dos nós apoiados como vetores de ponto (zero nos demais); <br>• os esforços das barras (N, Vy, Vz, T, My, Mz) nas duas pontas de cada elemento, como dados de célula; <br>• na flambagem, o fator do modo como dado do campo; <br>• as unidades do documento nos nomes dos campos. | US-6 |
| REQ-014-17 | SE a exportação falhar, ENTÃO O sistema DEVE informar o motivo, sem deixar arquivos incompletos com os nomes escolhidos. | US-6 |

### Interface responsiva

| ID | Requisito | História |
|----|-----------|----------|
| REQ-014-18 | Abrir, salvar, autosalvar e exportar DEVEM rodar fora da thread da interface, sobre uma cópia do estado, com indicador de progresso. Durante abrir e salvar, as edições ficam bloqueadas; o autosalvamento NÃO bloqueia nada. | US-7 |

## 4. Requisitos não funcionais

| ID | Requisito | Como medir |
|----|-----------|------------|
| NFR-014-01 | Salvar e abrir um projeto com o desenho de 100 mil trechos e a malha de 1 milhão de Tet4 (o caso do NFR-005-02) DEVE levar no máximo 5 s cada, em Release, na máquina do mantenedor, sem bloquear a interface mais que 100 ms seguidos. | Benchmark `bench_project_file` |
| NFR-014-02 | Salvar e abrir o pórtico do `bench_line_mesh` (cerca de 10⁵ barras) com o resultado da sua combinação DEVE levar no máximo 2 s cada, nas mesmas condições. | O mesmo benchmark |
| NFR-005-02 | (Da 005.) A navegação DEVE manter ≥ 30 FPS com 100 mil trechos desenhados, junto com a malha de 1 milhão de tetraedros, aberta de um `.femapp`. | Roteiro manual com o contador de FPS |
| NFR-014-03 | A leitura, a escrita, as conversões de versão e a exportação DEVEM ser testadas sem interface e sem GPU, com arquivos de exemplo versionados em `tests/data`. | Testes unitários no CI |

## 5. Critérios de aceite

- [ ] **AC-1** (REQ-014-02, 03, 04) O pórtico 2×2 da 010 malhado, com os
  resultados de um caso estático, de uma combinação de segunda ordem e de
  uma flambagem, salvo e aberto: o desenho, o documento, a malha, a origem
  dos nós e elementos e os resultados são iguais aos originais (bit a bit
  nos números), os atuais continuam atuais, e salvar de novo produz o
  mesmo arquivo.
- [ ] **AC-2** (REQ-014-03) Depois de abrir, uma entidade e um item novos
  recebem ids maiores que os salvos; uma malha importada de `.msh` (sem
  desenho) também volta.
- [ ] **AC-3** (REQ-014-07, 09) Arquivos com JSON inválido, campo faltando,
  base64 inválido, tamanho binário incoerente, índice de nó fora da malha e
  versão mais nova são recusados com mensagem que diz o motivo, e o projeto
  aberto não muda; um arquivo de exemplo da versão 1 em `tests/data`
  continua abrindo.
- [ ] **AC-4** (REQ-014-08, 17) Com a gravação forçada a falhar no meio, o
  arquivo anterior fica intacto e nenhum arquivo incompleto fica com o nome
  escolhido.
- [ ] **AC-5** (REQ-014-05, 06) O marcador de alterações aparece após uma
  edição, some ao salvar e ao desfazer até o ponto salvo; New, Open e
  fechar perguntam, e Cancelar mantém tudo.
- [ ] **AC-6** (REQ-014-10, 11) A lista de recentes guarda no máximo 10, sem
  repetidos, o último primeiro, e tira um arquivo que sumiu; o caminho na
  linha de comando abre o projeto.
- [ ] **AC-7** (REQ-014-12) A câmera e as opções de exibição salvas voltam
  iguais ao abrir.
- [ ] **AC-8** (REQ-014-13, 14) Com o intervalo encurtado no teste, a cópia
  de recuperação é gravada só com alterações, apagada ao salvar e ao fechar
  normalmente, e oferecida no início quando sobra de uma sessão
  interrompida; o projeto recuperado abre com alterações.
- [ ] **AC-9** (REQ-014-15, 16) O pórtico 2×2 com dois resultados e uma
  flambagem de 3 modos exporta 5 `.vtu` e um `.pvd`; os arquivos são XML
  VTK válidos, com os tipos de célula, os campos e as unidades esperados, e
  os valores iguais aos do `core`; a malha de Tet4, Hex8 e quadráticos do
  `.msh` de teste exporta os tipos VTK certos.
- [ ] **AC-10** (REQ-014-01, 11, 14, 18, NFR-005-02, roteiro manual): os
  menus e atalhos, o arrastar, o progresso sem travar, a recuperação após
  matar o processo, a abertura no ParaView e os 30 FPS do NFR-005-02.
- [ ] **AC-11** (NFR-014-01, 02, 03) O benchmark dentro dos limites, os
  testes sem interface e o CI verde nas quatro configurações.

## 6. Fora de escopo

- Exportar imagens, vídeo da animação, relatórios ou CSV (citados na 011 a
  013 como da 014): ficam para uma feature própria.
- Importar `.vtu` ou outros formatos de resultado.
- Malha referenciada num arquivo externo: a malha vai sempre dentro do
  `.femapp`.
- Compressão do arquivo, criptografia e projetos com vários arquivos.
- Salvar o histórico de desfazer ou o estado de comandos em andamento
  (linha de comando, MESH aberto, análise rodando).
- Opções do aplicativo que não são do projeto (snaps, ortogonal, tamanho da
  janela): continuam como estão.
- Associar a extensão `.femapp` ao femapp no sistema operacional: fica para
  os instaladores (039).
- Tradução pt_BR dos textos novos (pendência do roadmap, como da 009 à 013).

## 7. Requisitos globais relacionados

REQ-G-23 (salvar e reabrir sem perda), REQ-G-24 (exportar `.vtu`),
REQ-G-05 (interface responsiva), REQ-G-20 e NFR-005-02 (≥ 30 FPS),
constituição §2.3 e §2.4 (caminhos e UTF-8), §4.1 (`io` sem Qt) e §7.2
(nlohmann/json, já prevista na arquitetura, MIT).

## 8. Questões em aberto

- [x] Formato: JSON único com os arrays grandes em binário base64 (decidido
  em 2026-11-30).
- [x] Resultados: sempre no arquivo (decidido em 2026-11-30).
- [x] `.vtu`: todos os resultados, um arquivo por resultado e um `.pvd`
  (decidido em 2026-11-30).
- [x] Extras: arquivos recentes, a vista no projeto, abrir pela linha de
  comando e arrastando, e autosalvamento (decidido em 2026-11-30).
- [x] Os limites do NFR-014-01 (5 s) e do NFR-014-02 (2 s) e o intervalo de
  5 minutos do autosalvamento (decidido em 2026-11-30).

## 9. Histórico

- 2026-11-30, no design: mover a câmera não marca alteração (REQ-014-06), e
  os elementos de ordem acima de 2 saem no `.vtu` como a célula linear dos
  vértices (REQ-014-16). Aprovado pelo mantenedor.
