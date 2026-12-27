# Requisitos — 020 cad-import-export

Status: aprovado, emendado em 2026-12-26 · Data: 2026-12-16

> **Emenda de 2026-12-26 (mantenedor, [ADR 0029](../../decisions/0029-retirada-do-dxf.md)):
> o DXF saiu do aplicativo, para simplificar.** Ficam a importação de STEP e
> IGES e a exportação de STEP. Retirados: REQ-020-15 a 20, 23 e 24, a parte de
> DXF dos outros requisitos (01, 03, 21, 26), da NFR-020-01 a 05 e dos
> critérios de aceite, o fuzzer e a auditoria do `ezdxf`. O texto abaixo
> fica como foi aprovado; onde fala de DXF, não vale mais.

## 1. Contexto e objetivo

O engenheiro raramente começa do zero: a geometria chega de outro CAD, em
STEP ou IGES (peças e montagens 3D) ou em DXF (plantas e pórticos do
AutoCAD). E o que ele modela no femapp precisa voltar para esses programas.
O produto trata a interoperabilidade como requisito (product §2,
REQ-G-07a). Com as curvas (015 a 018), as regiões (019) e os sólidos
(019b), o desenho já tem onde pôr o que vem de fora. Esta feature dá:

- a **importação** de STEP, IGES e DXF para o desenho atual, com o
  **reparo** da geometria 3D e um **relatório** do que entrou, do que foi
  reparado ou aproximado e do que ficou de fora, com o motivo;
- a **exportação** do desenho em **STEP** (os sólidos como sólidos) e em
  **DXF** (as curvas, as cotas e as camadas);
- a conversão das **unidades** do arquivo para as do projeto.

Decisões do mantenedor em 2026-12-16 (na especificação):

- STEP e IGES trazem os sólidos fechados, as cascas fechadas costuradas em
  sólidos e os fios e arestas soltos como curvas do desenho; as superfícies
  abertas ficam de fora, no relatório (o desenho não tem superfícies).
- No DXF exportado, as regiões e os sólidos saem como as suas arestas
  (o DXF guarda regiões e sólidos em ACIS, um formato fechado); o STEP os
  leva como sólidos.
- Os blocos do DXF (INSERT) são explodidos na importação.
- Do DXF entram as cotas; textos e hachuras ficam de fora, no relatório.

## 2. Histórias de usuário

- **US-1** Como engenheiro, quero importar a peça ou a montagem que recebi
  em STEP ou IGES, para malhar e analisar sem redesenhá-la.
- **US-2** Como engenheiro, quero importar a planta ou o pórtico de um DXF
  do AutoCAD, com as camadas, para atribuir barras e apoios às linhas.
- **US-3** Como engenheiro, quero saber exatamente o que não entrou e o que
  foi reparado, para confiar no modelo importado.
- **US-4** Como engenheiro, quero exportar os sólidos em STEP e o desenho
  em DXF, para devolver a geometria a quem usa outro CAD.

## 3. Requisitos funcionais (EARS)

### Importação: comum aos formatos

| ID | Requisito | História |
|----|-----------|----------|
| REQ-020-01 | O sistema DEVE oferecer File ▸ Import CAD... e o comando IMPORT, que escolhem um arquivo `.step`/`.stp`, `.iges`/`.igs` ou `.dxf`; o formato DEVE ser confirmado pelo conteúdo (o cabeçalho), não só pela extensão. | US-1, US-2 |
| REQ-020-02 | QUANDO a importação terminar, O sistema DEVE acrescentar as entidades ao desenho atual, sem mudar as que já existem, num único passo do desfazer, e deixá-las selecionadas. | US-1, US-2 |
| REQ-020-03 | O sistema DEVE converter as medidas da unidade de comprimento do arquivo (as unidades SI do STEP, a unidade global do IGES, o `$INSUNITS` do DXF) para a do sistema de unidades do projeto (m, mm, cm ou in); SE o arquivo não declarar unidade, ENTÃO O sistema DEVE tomar a do projeto e dizê-lo no relatório. | US-1, US-2 |
| REQ-020-04 | QUANDO a importação terminar, O sistema DEVE mostrar um relatório, também no console: as contagens do que entrou por tipo de entidade; do que foi reparado ou aproximado; e do que ficou de fora, por tipo, com o motivo (não suportado, inválido mesmo após o reparo, fora do espaço do modelo). | US-3 |
| REQ-020-05 | SE o arquivo não puder ser lido (inexistente, de outro formato, corrompido, truncado, de versão não suportada), ENTÃO O sistema DEVE recusá-lo com o motivo e, quando houver, a linha ou a entidade do problema, sem mudar o desenho. | US-3 |
| REQ-020-06 | ENQUANTO a importação estiver em curso, O sistema DEVE mantê-la numa thread de trabalho, com progresso e cancelamento (REQ-G-05); QUANDO o usuário cancelar, O sistema DEVE deixar o desenho como estava. | US-1 |
| REQ-020-07 | SE nada do arquivo puder entrar, ENTÃO O sistema DEVE dizê-lo, mostrar o relatório e não criar passo do desfazer. | US-3 |

### Importação de STEP e IGES

| ID | Requisito | História |
|----|-----------|----------|
| REQ-020-08 | O sistema DEVE importar STEP (AP203, AP214 e AP242, a geometria B-rep) e IGES (5.3, as entidades de superfície e de sólido B-rep e as curvas); as montagens DEVEM ser achatadas, cada peça na sua posição. | US-1 |
| REQ-020-09 | Cada sólido fechado do arquivo DEVE virar um sólido do desenho (019b), válido (REQ-019b-02); um composto DEVE ser separado nos seus sólidos. | US-1 |
| REQ-020-10 | O sistema DEVE reparar a geometria antes de criar os sólidos: tolerâncias, arestas pequenas demais, faces e fios mal orientados, e a costura de faces soltas que fecham uma casca, que vira um sólido; o relatório DEVE contar os sólidos reparados e os costurados. | US-1, US-3 |
| REQ-020-11 | SE um sólido ou uma casca fechada continuar inválido depois do reparo, ENTÃO O sistema DEVE deixá-lo de fora e listá-lo no relatório, com o nome da peça quando o arquivo o tiver. | US-3 |
| REQ-020-12 | Os fios e as arestas soltos (fora de faces) DEVEM virar curvas do desenho: retas, círculos, arcos, elipses e B-splines como as entidades da 016; as outras curvas (offset, Bézier, cônicas abertas, curvas sobre superfícies) DEVEM virar splines dentro da tolerância de aproximação (NFR-020-03) e ser contadas como aproximadas. | US-1 |
| REQ-020-13 | As faces e as cascas abertas que não fecham um sólido, e os pontos soltos, DEVEM ficar de fora, contados no relatório (faces de superfícies abertas, sem entidade no desenho). | US-3 |
| REQ-020-14 | QUANDO o arquivo tiver camadas (as camadas do STEP, os níveis do IGES) ou cores, O sistema DEVE pôr as entidades em camadas com esses nomes (criando as que faltam) e com essas cores; SE não tiver, ENTÃO DEVE usar a camada atual e a cor "ByLayer". | US-1 |

### Importação de DXF

| ID | Requisito | História |
|----|-----------|----------|
| REQ-020-15 | O sistema DEVE importar DXF ASCII das versões R12 a 2018 (AC1009 a AC1032), do espaço do modelo; as entidades do espaço do papel DEVEM ficar de fora, contadas. | US-2 |
| REQ-020-16 | As entidades POINT, LINE, LWPOLYLINE (com os bulges, a elevação e a extrusão), POLYLINE 2D e 3D, CIRCLE, ARC, ELLIPSE e SPLINE DEVEM virar as entidades correspondentes do desenho (005, 016), no plano dado pela extrusão (o *arbitrary axis*). | US-2 |
| REQ-020-17 | A tabela LAYER DEVE virar camadas: o nome, a cor (ACI ou *true color*), desligada ou congelada como invisível, travada como travada; SE já existir uma camada com o nome, ENTÃO as entidades DEVEM ir para ela, sem mudar as propriedades dela. A cor de cada entidade (ByLayer, ACI ou *true color*) DEVE ser mantida. | US-2 |
| REQ-020-18 | Os INSERT (e os MINSERT) DEVEM ser explodidos nas entidades do bloco, com a posição, a rotação, a escala e a extrusão do insert, também nos blocos aninhados; as entidades na camada "0" do bloco DEVEM ir para a camada do insert, e as de cor ByBlock tomar a cor dele. Um círculo ou um arco sob escala não uniforme DEVE virar uma elipse. | US-2 |
| REQ-020-19 | As cotas DIMENSION linear (girada), alinhada, angular (por duas retas e por três pontos), de raio e de diâmetro DEVEM virar cotas do desenho (018), sem âncoras (não associativas), no estilo de cota com o nome do DIMSTYLE quando existir no desenho, senão no atual, com o texto substituído quando o arquivo o tiver; as outras (ordenada, comprimento de arco) DEVEM ficar de fora, contadas. | US-2 |
| REQ-020-20 | TEXT, MTEXT, HATCH, SOLID, TRACE, 3DFACE, POLYLINE de malha e de *polyface*, MESH, REGION, 3DSOLID, BODY, SURFACE, LEADER, MLEADER, TABLE, IMAGE, XREF, as entidades *proxy* e as desconhecidas DEVEM ficar de fora, contadas por tipo no relatório. | US-3 |

### Exportação

| ID | Requisito | História |
|----|-----------|----------|
| REQ-020-21 | O sistema DEVE oferecer File ▸ Export CAD... e o comando EXPORT, que gravam STEP ou DXF; o que sai é o desenho inteiro ou, com a opção Selection, só a seleção; SE não houver nada a exportar, ENTÃO O sistema DEVE dizê-lo sem gravar. | US-4 |
| REQ-020-22 | O STEP (AP214) DEVE levar os sólidos como sólidos, as regiões como faces planas, as curvas como arestas e os pontos como pontos, com as camadas e as cores, na unidade de comprimento do projeto; as cotas DEVEM ficar de fora, contadas. | US-4 |
| REQ-020-23 | O DXF (ASCII, versão 2013, AC1027) DEVE levar os pontos, as retas, as polilinhas (LWPOLYLINE quando planas, POLYLINE 3D quando não), os círculos, os arcos, as elipses, as splines e as cotas (com o bloco da sua geometria, como o DXF pede); as regiões e os sólidos DEVEM sair como as suas arestas, na camada e na cor deles, contados no relatório. | US-4 |
| REQ-020-24 | O DXF DEVE levar a tabela de camadas (nome, cor, visível, travada), a cor de cada entidade (ByLayer ou *true color*) e o `$INSUNITS` da unidade do projeto. | US-4 |
| REQ-020-25 | A exportação DEVE gravar num arquivo temporário e só então substituí-lo (como o projeto, 014); SE a gravação falhar, ENTÃO O sistema DEVE dizer o motivo e deixar o arquivo anterior intacto. Ao terminar, DEVE mostrar o relatório do que saiu e do que ficou de fora. | US-4 |

### Módulos, interface e projeto

| ID | Requisito | História |
|----|-----------|----------|
| REQ-020-26 | A leitura e a escrita de STEP e IGES DEVEM ficar em `geom` (o OpenCASCADE, sem headers dele nos públicos), e as do DXF em `io` (leitor e escritor próprios); nenhum dos dois com Qt, ambos testáveis sem interface. | US-1, US-2, US-4 |
| REQ-020-27 | Os comandos, os menus, o relatório e as mensagens DEVEM estar em inglês no código e traduzidos por `tr()` (pt_BR incluso). | US-3 |
| REQ-020-28 | As entidades importadas DEVEM ser entidades comuns do desenho, que se salvam no projeto sem mudança do formato (versão 5), se editam, se malham e recebem atribuições como as desenhadas. | US-1, US-2 |

## 4. Requisitos não funcionais

| ID | Requisito | Como medir |
|----|-----------|------------|
| NFR-020-01 | Importar um STEP com 1 mil cilindros com furo DEVE levar no máximo 5 s; um DXF com 100 mil retas, arcos e polilinhas, no máximo 2 s; exportar cada um, no máximo 5 s e 1 s. | Benchmark em Release (`bench_cad_io`) |
| NFR-020-02 | Nenhum arquivo, por pior que seja (truncado, códigos de grupo errados, números inválidos, laços de blocos, índices fora do intervalo), DEVE derrubar o programa: ou entra, ou é recusado (REQ-020-05). | Testes com arquivos corrompidos e um fuzzer do leitor DXF no CI |
| NFR-020-03 | Exportar e importar de volta DEVE dar a mesma geometria: no DXF, as coordenadas a 1e-9 relativo (17 algarismos significativos); no STEP, os volumes e as áreas dos sólidos a 1e-6 relativo. As curvas aproximadas DEVEM ficar a 1e-6 da diagonal da caixa delas. | Testes de ida e volta |
| NFR-020-04 | Os arquivos exportados DEVEM abrir no AutoCAD ou no DWG TrueView (DXF) e no FreeCAD (STEP e DXF), sem erros e com as camadas. | Roteiro manual |
| NFR-020-05 | A cobertura de linhas de `geom` DEVE seguir em pelo menos 80%, e a do leitor e do escritor DXF em `io` também. | Job de cobertura no CI |

## 5. Critérios de aceite

- [x] **AC-1** (REQ-020-08 a 14, NFR-020-03) Testes de `geom`: a leitura de
  arquivos STEP e IGES de referência (uma peça, uma montagem com peças
  repetidas, um arquivo com faces soltas que fecham uma casca, um com
  superfícies abertas, um com fios soltos, um em mm e um em polegadas),
  com as contagens, os volumes, as posições, as camadas e as cores
  esperadas; a ida e a volta dos sólidos pelo STEP.
- [x] **AC-2** (REQ-020-15 a 20) Testes de `io`: a leitura de DXF de
  referência de cada versão de R12 a 2018, com cada entidade suportada
  (no plano XY e numa extrusão inclinada), as camadas e as cores, os
  blocos aninhados com escala não uniforme e o MINSERT, as cotas de cada
  tipo, e as entidades deixadas de fora com as contagens.
- [x] **AC-3** (REQ-020-21 a 25, NFR-020-03) Testes de `io` e `geom`: a
  ida e a volta de um desenho com todas as entidades pelo DXF (as regiões
  e os sólidos voltando como arestas) e pelo STEP, com a seleção e com o
  desenho inteiro; a gravação que falha deixa o arquivo anterior.
- [x] **AC-4** (REQ-020-03) Testes: o mesmo arquivo em m, mm e in importado
  num projeto em mm dá as mesmas medidas; sem unidade, a do projeto, com
  o aviso.
- [x] **AC-5** (REQ-020-05, 07, NFR-020-02) Testes: cada tipo de arquivo
  ruim recusado com o motivo e o desenho intacto; o fuzzer do DXF sem
  quedas no CI.
  Em 2026-12-17: os arquivos ruins testados. Em 2026-12-26: o fuzzer saiu
  com o DXF.
- [x] **AC-6** (REQ-020-01, 02, 04, 06, 27, 28) Testes do `app`: o menu e
  os comandos; a importação num passo do desfazer, com as entidades
  selecionadas; o relatório; o cancelamento que deixa o desenho como
  estava; salvar e reabrir o projeto com o importado.
- [ ] **AC-7** (NFR-020-04, REQ-020-01 a 28) Roteiro manual: importar um
  STEP de uma montagem real e um DXF de planta do AutoCAD, ler o
  relatório, malhar o importado; exportar e abrir no FreeCAD e no DWG
  TrueView.
- [ ] **AC-8** (REQ-020-26, NFR-020-01, 05) Benchmarks dentro dos limites,
  com os números em `tasks.md`; `geom` sem Qt nem OpenCASCADE nos
  headers, `io` sem Qt; cobertura e CI verdes.
  Em 2026-12-17: os benchmarks dentro dos limites e os headers limpos; a
  cobertura e o CI aguardam o push.

## 6. Fora de escopo

- DWG (formato fechado; product §6, pós-1.0).
- DXF binário e DXB; exportar IGES (o roadmap pede STEP e DXF).
- Superfícies abertas como entidade do desenho (ficam para a malha de
  superfícies, 027, se ela as pedir).
- Ler as regiões e os sólidos ACIS do DXF (REGION, 3DSOLID, BODY).
- Textos, hachuras, *leaders*, tabelas e imagens, na ida e na volta; tipos
  e espessuras de linha.
- Blocos como entidade do desenho (os INSERT são explodidos) e referências
  externas (XREF).
- Os dados de PMI, de produto e de material do STEP (AP242 semântico);
  atribuições do modelo vindas do arquivo.
- Abrir STEP, IGES ou DXF como projeto novo: a importação sempre vai para
  o desenho atual (um projeto vazio serve para isso).

## 7. Requisitos globais relacionados

REQ-G-07a (importar STEP, IGES e DXF com o relatório do que ficou de
fora), REQ-G-05 (thread de trabalho, progresso, cancelamento), REQ-G-06
(desfazer), REQ-G-12 (atribuições às entidades importadas) e o item
"Importação/Exportação" de product §3.3.

## 8. Questões em aberto

Nenhuma. Decididas pelo mantenedor em 2026-12-16: o conteúdo do STEP e do
IGES (sólidos, cascas costuradas e curvas soltas), as regiões e os sólidos
no DXF como arestas, os blocos explodidos e as cotas do DXF sim, textos e
hachuras não.
