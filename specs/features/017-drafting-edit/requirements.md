# Requisitos — 017 drafting-edit

Status: aprovado · Data: 2026-12-08

## 1. Contexto e objetivo

A 016 deu ao desenho as curvas do AutoCAD (círculo, arco, elipse, spline,
polilinha com arcos), as camadas, os snaps e a entrada dinâmica. Para editar,
porém, só existem MOVE, COPY e ERASE (005). Esta feature dá ao engenheiro os
comandos de edição de um CAD:

- girar, espelhar e escalar;
- offset, aparar (trim), estender, concordância (fillet) e chanfro;
- matriz retangular (também em níveis, para os andares de um pórtico) e polar;
- explodir e unir;
- os grips: arrastar os marcadores da seleção para esticar a entidade, ou
  movê-la, girá-la, escalá-la e espelhá-la a partir de um grip.

O desenho é a base do modelo (010): as atribuições apontam para os IDs das
entidades. Por isso, quando uma edição parte, junta ou troca entidades, as
atribuições precisam acompanhar as peças, num só passo do desfazer.

A seleção por janela e por cruzamento já existe desde a 005 e vale para as
curvas desde a 016; esta feature só a usa.

## 2. Histórias de usuário

- **US-1** Como engenheiro, quero girar, espelhar e escalar partes do desenho
  com medidas exatas, para montar a geometria a partir de peças repetidas.
- **US-2** Como engenheiro, quero offset, aparar, estender, concordar e
  chanfrar, para acertar os encontros das barras sem redesenhá-las.
- **US-3** Como engenheiro, quero copiar em matriz retangular, em níveis e
  polar, para gerar vãos, andares e estruturas radiais de uma vez.
- **US-4** Como engenheiro, quero explodir polilinhas e unir linhas e arcos,
  para trocar entre um contorno e barras separadas.
- **US-5** Como engenheiro, quero arrastar os grips das entidades
  selecionadas, para ajustar pontas, vértices, centros e raios direto no
  desenho.
- **US-6** Como engenheiro, quero que as seções, os apoios e as cargas
  atribuídos a uma barra continuem nas peças dela depois de aparar, explodir
  ou unir, para não refazer o modelo a cada edição.

## 3. Requisitos funcionais (EARS)

### Regras comuns

Os comandos novos seguem as regras da 005 e da 016: nome e atalho, opções
por letra, Enter, Esc, a repetição do último comando, a seleção prévia ou o
pedido "Selecione objetos" (REQ-005-27), um passo de desfazer por comando,
os snaps, o rastreamento polar, o ortogonal e a entrada dinâmica.

| ID | Requisito | História |
|----|-----------|----------|
| REQ-017-01 | As entidades de camadas bloqueadas ou invisíveis NÃO DEVEM ser alteradas por um comando de edição nem pelos grips; os comandos DEVEM deixá-las de fora com a mensagem da 016 (REQ-016-25). As de camadas bloqueadas DEVEM continuar valendo como arestas de corte e de limite no TRIM e no EXTEND. | US-1, US-2 |
| REQ-017-02 | Uma entidade editada no lugar (girada, escalada, aparada numa ponta, estendida, concordada) DEVE manter o ID, a camada e a cor. Uma entidade nova criada a partir de outra (cópia, espelho, offset, matriz) DEVE ir para a camada da original, com a cor dela; a concordância e o chanfro entre duas entidades DEVEM ir para a camada da primeira escolhida. | US-1, US-2 |
| REQ-017-03 | ENQUANTO um comando novo pede um ponto, um ângulo ou uma distância, O sistema DEVE mostrar a pré-visualização do resultado com o cursor (as entidades giradas, escaladas, espelhadas, o offset, a matriz). | US-1 |
| REQ-017-04 | Os ângulos digitados DEVEM ser graus, anti-horários a partir de +X, como os da 005 e da 016. Um ponto DEVE ser aceito no lugar de um número: dá a distância ao ponto base ou o ângulo dele. | US-1 |
| REQ-017-05 | Os comandos que trabalham num plano (ROTATE, MIRROR, as matrizes e os grips de girar e espelhar) DEVEM usar o plano XY: girar em torno de um eixo paralelo a Z pelo ponto base, e espelhar por um plano vertical (paralelo a Z) que contém a linha dada. As entidades 3D DEVEM ser transformadas inteiras (todas as cotas). | US-1, US-3 |

### Girar, espelhar e escalar

| ID | Requisito | História |
|----|-----------|----------|
| REQ-017-06 | O comando ROTATE (RO) DEVE pedir o ponto base e o ângulo de rotação, com as opções Reference (o ângulo de referência e o novo ângulo, por número ou por dois pontos) e Copy (gira uma cópia e mantém a original). | US-1 |
| REQ-017-07 | O comando MIRROR (MI) DEVE pedir dois pontos da linha de espelho e perguntar se apaga as originais (Yes/No, o padrão é No). Com No, as cópias espelhadas são entidades novas. | US-1 |
| REQ-017-08 | O comando SCALE (SC) DEVE pedir o ponto base e o fator (positivo), com as opções Reference (o comprimento de referência e o novo) e Copy. A escala é uniforme nas três direções. | US-1 |
| REQ-017-09 | Girar, espelhar e escalar DEVEM valer para todas as entidades e preservar o tipo: um círculo continua círculo, um arco continua arco (o espelho mantém o arco sobre os mesmos pontos, com a normal e os ângulos acertados), a elipse continua elipse, a spline transforma os pontos de controle e os de passagem, e a polilinha transforma os vértices e mantém os arcos. | US-1 |

### Offset

| ID | Requisito | História |
|----|-----------|----------|
| REQ-017-10 | O comando OFFSET (O) DEVE pedir a distância (ou a opção Through, por um ponto), depois a entidade e o lado (um ponto), repetindo até Enter, com a mesma distância. A opção Erase DEVE apagar a original depois de cada offset (padrão No). | US-2 |
| REQ-017-11 | O offset DEVE ser exato em linhas, arcos, círculos e polilinhas (retas e com arcos): uma linha dá uma linha paralela no plano que contém a linha e o ponto do lado; um arco ou círculo dá o concêntrico; uma polilinha dá uma polilinha no plano dela, com os trechos retos estendidos até se encontrarem nos cantos convexos e os trechos que somem retirados. | US-2 |
| REQ-017-12 | O offset de uma elipse, de um arco de elipse ou de uma spline DEVE dar uma spline que fica a menos da tolerância do NFR-017-02 da curva paralela exata. | US-2 |
| REQ-017-13 | SE o offset não existe (círculo, arco ou trecho de polilinha com raio menor ou igual à distância do lado de dentro, uma polilinha que some inteira, uma polilinha não plana, uma distância nula), ENTÃO O sistema DEVE recusar com uma mensagem e manter o pedido da entidade. | US-2 |

### Aparar e estender

| ID | Requisito | História |
|----|-----------|----------|
| REQ-017-14 | O comando TRIM (TR) DEVE pedir as arestas de corte (Enter sem nenhuma: todas as entidades visíveis) e depois, repetindo até Enter, a entidade a aparar, pelo clique na parte a retirar. A parte retirada é a que fica entre os dois cortes vizinhos do clique (ou entre o corte e a ponta). As opções Fence (uma linha de cerca: apara cada entidade que ela cruza) e Undo (desfaz a última aparada, sem sair) DEVEM existir. | US-2 |
| REQ-017-15 | O comando EXTEND (EX) DEVE pedir as arestas de limite (Enter: todas) e depois a entidade a estender, pelo clique perto da ponta a estender, que vai até a primeira interseção com um limite. Estendem-se linhas, arcos (pelo círculo), arcos de elipse (pela elipse) e as pontas das polilinhas abertas (o trecho da ponta, reto ou em arco). As opções Fence e Undo valem como no TRIM. | US-2 |
| REQ-017-16 | Os cortes e os limites DEVEM ser as interseções reais em 3D, na tolerância do desenho (REQ-015-04), entre todas as curvas. Curvas que só se cruzam na vista NÃO DEVEM cortar nem limitar. | US-2 |
| REQ-017-17 | Aparar uma entidade fechada (círculo, elipse, spline fechada, polilinha fechada) DEVE exigir dois cortes nela e dar a entidade aberta (arco, arco de elipse, spline aberta, polilinha aberta) com a parte de fora do clique. Aparar a parte do meio de uma entidade aberta DEVE dividi-la em duas (REQ-017-29). | US-2 |
| REQ-017-18 | SE a entidade clicada não tem corte (no TRIM) ou a ponta não alcança nenhum limite (no EXTEND), ou se a entidade não pode ser estendida (spline, entidade fechada), ENTÃO O sistema DEVE avisar e continuar pedindo. | US-2 |

### Concordância e chanfro

| ID | Requisito | História |
|----|-----------|----------|
| REQ-017-19 | O comando FILLET (F) DEVE pedir duas entidades (linhas, arcos ou trechos de polilinha) e ligá-las por um arco tangente do raio atual (opção Radius), aparando ou estendendo as duas até as pontas do arco. Com raio 0, DEVE aparar ou estender as duas até o canto. A opção Polyline DEVE concordar todos os cantos entre trechos retos de uma polilinha. | US-2 |
| REQ-017-20 | O comando CHAMFER (CHA) DEVE pedir duas entidades (linhas ou trechos retos de polilinha) e ligá-las por um trecho reto, pelas duas distâncias (opção Distance) ou por uma distância e um ângulo (opção Angle), aparando ou estendendo as duas. A opção Polyline DEVE chanfrar todos os cantos entre trechos retos de uma polilinha. | US-2 |
| REQ-017-21 | Entre dois trechos da mesma polilinha, o arco ou o chanfro DEVE entrar na polilinha. Entre duas entidades, a concordância e o chanfro DEVEM ser uma entidade nova (um arco ou uma linha). | US-2 |
| REQ-017-22 | SE as duas entidades não estão num mesmo plano, são paralelas, ou o raio ou as distâncias não cabem nelas, ENTÃO O sistema DEVE recusar com uma mensagem e continuar pedindo. | US-2 |
| REQ-017-23 | O comando RECTANG (016) DEVE ganhar as opções Fillet e Chamfer, que fazem os cantos do retângulo com o raio ou as distâncias dados. | US-2 |

### Matriz

| ID | Requisito | História |
|----|-----------|----------|
| REQ-017-24 | O comando ARRAYRECT (AR) DEVE copiar as entidades em colunas (ao longo de X), linhas (ao longo de Y) e níveis (ao longo de Z), pedindo o número e o espaçamento de cada um (o padrão é um nível), com a pré-visualização. As cópias são entidades independentes (a matriz não fica associada). | US-3 |
| REQ-017-25 | O comando ARRAYPOLAR (AP) DEVE pedir o centro, o número de itens e o ângulo a preencher (360° por padrão; um ângulo negativo vai no sentido horário), com a opção Rotate (girar as cópias, o padrão é Yes). | US-3 |

### Explodir e unir

| ID | Requisito | História |
|----|-----------|----------|
| REQ-017-26 | O comando EXPLODE (X) DEVE trocar cada polilinha (também retângulos e polígonos) por linhas e arcos, um por trecho, com a camada e a cor dela. As outras entidades NÃO DEVEM mudar, com uma mensagem que diz quantas ficaram. | US-4 |
| REQ-017-27 | O comando JOIN (J) DEVE juntar as entidades escolhidas que se tocam ponta com ponta (na tolerância do desenho): linhas colineares numa linha; arcos do mesmo círculo num arco (ou num círculo, se fecharem); e os demais encadeamentos de linhas, arcos e polilinhas numa polilinha, fechada se a cadeia fechar. Uma cadeia com arcos DEVE ser plana. | US-4 |
| REQ-017-28 | SE uma entidade escolhida no JOIN não se liga às outras, não está no plano da cadeia, ou é um círculo, uma elipse ou uma spline, ENTÃO O sistema DEVE deixá-la de fora e dizer quantas ficaram. | US-4 |

### Atribuições do modelo

| ID | Requisito | História |
|----|-----------|----------|
| REQ-017-29 | QUANDO uma edição dividir uma entidade em peças (TRIM no meio, EXPLODE), O sistema DEVE manter o ID na primeira peça (a do início da entidade) e DEVE pôr cada peça nova em todos os alvos do documento (010) em que a entidade estava: material e seção, detalhes de viga, apoios e cargas. | US-6 |
| REQ-017-30 | QUANDO o JOIN juntar entidades, O sistema DEVE manter o ID da primeira escolhida e retirar as outras dos alvos do documento. SE as entidades juntadas tinham atribuições diferentes, ENTÃO O sistema DEVE avisar, com os IDs que perderam as suas. | US-6 |
| REQ-017-31 | A entidade nova de uma concordância ou de um chanfro entre duas entidades DEVE entrar nos alvos que as duas têm em comum. As cópias (ROTATE e SCALE com Copy, MIRROR sem apagar, OFFSET, as matrizes) NÃO DEVEM receber atribuições, como as do COPY. | US-6 |
| REQ-017-32 | A mudança do desenho e a dos alvos do documento DEVEM ser um só passo do desfazer, que restaura as entidades com os mesmos IDs e os alvos como eram. A malha DEVE ficar desatualizada, como em toda edição do desenho. | US-6 |

### Grips

| ID | Requisito | História |
|----|-----------|----------|
| REQ-017-33 | Sem comando ativo, os marcadores das entidades selecionadas (REQ-005-25, REQ-016-28) DEVEM ser grips: um clique num grip o torna quente e inicia a edição dele, que pede o novo ponto com os snaps, o rastreamento, o ortogonal, a entrada digitada e a dinâmica. | US-5 |
| REQ-017-34 | O modo inicial do grip quente DEVE ser esticar, conforme o grip: a ponta de uma linha ou de um arco move a ponta (o arco mantém o ponto do meio); o meio de uma linha move a linha; o vértice de uma polilinha move o vértice; o centro de um círculo, arco ou elipse move a entidade; os quadrantes do círculo mudam o raio; as pontas dos eixos da elipse mudam o eixo; os pontos de passagem ou de controle da spline movem o ponto e a curva se refaz; um ponto se move. | US-5 |
| REQ-017-35 | Os grips de várias entidades selecionadas que coincidem com o grip quente DEVEM ser esticados juntos, para que as barras ligadas num nó continuem ligadas. | US-5 |
| REQ-017-36 | Com um grip quente, Espaço ou Enter DEVEM passar pelos modos esticar, mover, girar, escalar e espelhar, que agem sobre toda a seleção com o grip como ponto base (girar e escalar com as opções Reference; espelhar com o grip como primeiro ponto da linha). A opção Copy DEVE fazer cópias e continuar até Enter, e a opção Base point DEVE trocar o ponto base. Esc DEVE cancelar a edição do grip. | US-5 |
| REQ-017-37 | Cada edição pelos grips DEVE ser um passo do desfazer, com as regras de atribuições do REQ-017-31 e 32. As entidades de camadas bloqueadas NÃO DEVEM mostrar grips. | US-5, US-6 |

### Integração

| ID | Requisito | História |
|----|-----------|----------|
| REQ-017-38 | As transformações, o offset, o trim, o extend, a concordância, o chanfro, a matriz, o explodir, o unir, os comandos e a lógica dos grips DEVEM ficar em `geom`, sem Qt nem GPU, testados sem interface. A divisão das peças e a lista de IDs que as atribuições seguem DEVEM sair de `geom` como dados; a mudança dos alvos fica no `app` (ou no `setup`), porque `geom` não depende do documento. | US-1 a 6 |
| REQ-017-39 | O arquivo de projeto NÃO DEVE mudar de versão: as edições só produzem as entidades da 016. | US-1 |
| REQ-017-40 | Os comandos novos DEVEM estar nos menus Modify (e o RECTANG com as opções) e na linha de comando, com os textos por `tr()`. Os nomes e os atalhos dos comandos ficam em inglês; a tradução pt_BR vai para a passada de traduções. | US-1 |

## 4. Requisitos não funcionais

| ID | Requisito | Como medir |
|----|-----------|------------|
| NFR-017-01 | As transformações e o offset exato, o trim, o extend, a concordância e o chanfro DEVEM dar os pontos, raios e ângulos exatos (pela fórmula fechada) na tolerância do desenho, também com o desenho transladado para 1e6 e escalado (REQ-015-15). | Testes automatizados |
| NFR-017-02 | A spline do offset de uma elipse ou de uma spline DEVE ficar a no máximo 1e-6 × a diagonal da caixa da curva da paralela exata, medida em pontos densos dos dois lados. | Testes automatizados |
| NFR-017-03 | Num desenho de 100 mil trechos (NFR-005-01), cada clique do TRIM e do EXTEND com todas as arestas DEVE responder em no máximo 100 ms, e a pré-visualização dos grips e dos comandos DEVE seguir a busca de snap do NFR-016-01 (5 ms). | Benchmark em Release |
| NFR-017-04 | Uma matriz de 100 × 100 de um vão com 10 entidades (100 mil entidades novas) DEVE sair em no máximo 2 s, com o passo do desfazer. | Benchmark em Release |
| NFR-017-05 | A cobertura de linhas de `geom` DEVE seguir em pelo menos 80%. | Job de cobertura no CI |

## 5. Critérios de aceite

- [x] **AC-1** (REQ-017-05 a 09, NFR-017-01) Testes de `geom`: ROTATE,
  MIRROR e SCALE de cada tipo de entidade, com e sem Copy e Reference, contra
  as transformações exatas; o espelho de arcos e de elipses mantém os pontos
  e o tipo.
- [x] **AC-2** (REQ-017-10 a 13, NFR-017-01, 02) Testes do offset: linhas em
  3D, arcos, círculos e polilinhas com arcos contra a geometria exata (os
  cantos e os trechos que somem); elipses e splines dentro da tolerância; as
  recusas.
- [x] **AC-3** (REQ-017-14 a 18) Testes do TRIM e do EXTEND: cortes entre
  todos os tipos, as fechadas abertas por dois cortes, a divisão em duas, o
  Fence, o Undo dentro do comando, as curvas que só se cruzam na vista não
  cortam, os avisos.
- [x] **AC-4** (REQ-017-19 a 23) Testes do FILLET e do CHAMFER: linha com
  linha, linha com arco, arco com arco, dentro de uma polilinha e na
  polilinha inteira, raio 0, as recusas, e o RECTANG com cantos.
- [x] **AC-5** (REQ-017-24 a 28) Testes da matriz retangular com níveis e
  da polar com e sem Rotate; do EXPLODE das polilinhas com arcos; do JOIN
  em linha, arco, círculo e polilinha, e as entidades deixadas de fora.
- [x] **AC-6** (REQ-017-29 a 32) Testes do `app`: um pórtico com seção,
  apoio e carga numa barra; aparar o meio dela, explodir e unir põem as
  atribuições nas peças como pedido; um desfazer volta o desenho e o
  documento; a análise (011) das peças dá o mesmo resultado da barra
  inteira, nas tolerâncias do teste.
- [x] **AC-7** (REQ-017-33 a 37) Testes da lógica dos grips em `geom`:
  esticar cada tipo de grip, os grips coincidentes juntos, os modos mover,
  girar, escalar e espelhar com Copy e Base point, Esc, e o passo do
  desfazer.
- [ ] **AC-8** (REQ-017-01 a 40) Roteiro manual: editar um pórtico com
  todos os comandos novos pelo mouse, pela linha de comando e pela entrada
  dinâmica; arrastar grips; camadas bloqueadas intocadas; malhar e analisar
  depois das edições.
- [x] **AC-9** (REQ-017-38 a 40, NFR-017-03 a 05) Benchmarks dentro dos
  limites, com os números em `tasks.md`; `geom` sem Qt nem OpenCASCADE nos
  headers; o formato do projeto na versão 2; cobertura e CI verdes.

## 6. Fora de escopo

- BREAK, LENGTHEN, STRETCH (o comando; esticar existe pelos grips), PEDIT,
  SPLINEDIT e ALIGN.
- O modo rápido do TRIM e do EXTEND do AutoCAD atual (apagar a entidade sem
  corte) e o Shift para trocar entre aparar e estender.
- Interseções aparentes (só na vista) no TRIM e no EXTEND.
- Estender splines, e concordar ou chanfrar elipses e splines.
- Concordância entre linhas paralelas (o semicírculo do AutoCAD) e o modo
  sem aparar do FILLET e do CHAMFER.
- Matriz por caminho e matrizes associativas.
- Os grips multifuncionais (acrescentar ou retirar vértices, mudar o arco
  de um trecho da polilinha pelo grip do meio) e vários grips quentes ao
  mesmo tempo escolhidos com Shift.
- ROTATE3D, MIRROR3D e os comandos em planos de trabalho: feature 019
  (UCS).
- Medição e cotas: feature 018.
- A tradução pt_BR dos textos novos (vai para a passada de traduções).

## 7. Requisitos globais relacionados

REQ-G-06 (desfazer e refazer), REQ-G-07 (criar e editar geometria no estilo
CAD), REQ-G-07b (entrada numérica exata nos comandos de edição), REQ-G-12
(atribuições às entidades que sobrevivem às edições); constituição §4.1
(`geom` sem Qt e sem GPU) e §5.3 (tolerâncias explícitas).

## 8. Questões em aberto

- [x] Ao dividir ou juntar entidades, as atribuições acompanham as peças: a
  primeira peça mantém o ID, as novas entram nos mesmos alvos, e o JOIN
  mantém o da primeira e avisa (decidido em 2026-12-08).
- [x] O offset de elipses e splines dá uma spline aproximada (decidido em
  2026-12-08).
- [x] O TRIM e o EXTEND usam só as interseções reais em 3D (decidido em
  2026-12-08).
- [x] Os grips esticam e também passam pelos modos mover, girar, escalar e
  espelhar com Espaço (decidido em 2026-12-08).
- [x] As peças de uma barra dividida herdam também os detalhes de ponta
  (ligações, excentricidades e empenamento por ponta, REQ-010-08). Isso
  põe a ligação da ponta também no ponto da divisão. Proposta: herdam como
  os outros alvos, e a edição avisa quando a entidade tinha detalhes de
  ponta, para o usuário conferir; separar as pontas exigiria itens novos no
  documento. Aprovado em 2026-12-08.
- [x] As cópias (matriz, espelho, offset, Copy) não recebem atribuições,
  como o COPY de hoje (REQ-017-31). Proposta: manter assim; copiar as
  atribuições fica para uma feature futura, se for pedido. Aprovado em 2026-12-08.
- [x] A tolerância do offset aproximado (1e-6 × a diagonal, NFR-017-02) e
  os limites do NFR-017-03 e 04 ficam como propostos; o design pode
  revê-los depois de medir, com a aprovação do mantenedor. Aprovado em 2026-12-08.

## 9. Histórico

- 2026-12-08: criado. As atribuições nas peças, o offset aproximado das
  elipses e splines, o TRIM só em 3D e os modos dos grips foram decididos
  pelo mantenedor antes da escrita.
- 2026-12-08: requisitos aprovados pelo mantenedor, com as três propostas
  das questões em aberto.
