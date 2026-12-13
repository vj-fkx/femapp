# Requisitos — 019 ucs-regions

Status: aprovado · Data: 2026-12-11

## 1. Contexto e objetivo

Até a 018, o desenho só sabe trabalhar nos planos dos eixos globais: os
pontos caem no plano XY (ou no da vista padrão), e as coordenadas digitadas
são sempre globais. Para desenhar a face inclinada de um pórtico ou a chapa
de uma ligação, o engenheiro precisa de **planos de trabalho** quaisquer.
E as malhas 2D (021, 022) precisam de **regiões**: faces planas fechadas,
com furos, que viram o domínio de uma chapa ou de um estado plano. Esta
feature dá:

- os **planos de trabalho (UCS)** do AutoCAD: o UCS atual, que muda a
  entrada de coordenadas, o plano do cursor, a grade, o ortogonal, o
  rastreamento polar e o plano das entidades e das cotas novas; os UCS com
  nome, salvos no projeto; o ícone do UCS e a vista em planta (PLAN);
- as **regiões**: entidades planas com um contorno externo e furos, feitas
  pelo REGION a partir de curvas fechadas ou de cadeias de curvas; as
  operações booleanas entre regiões (UNION, SUBTRACT, INTERSECT); a área, o
  perímetro e as propriedades geométricas (MASSPROP);
- as regiões na tela (preenchidas, com as bordas), na seleção, nos snaps,
  nos comandos de edição e no painel de propriedades;
- o projeto na versão 4 do formato, com os UCS e as regiões, abrindo os da
  versão 3.

Os sólidos (extrusão, revolução, primitivas, booleanas de sólidos, SLICE e
concordância de arestas) ficam para a nova **019b solids-modeling**, que
reaproveita os UCS e as regiões daqui.

Decisões do mantenedor em 2026-12-11: dividir a 019 do roadmap em 019 (UCS
e regiões) e 019b (sólidos); na 019b, as primitivas BOX, CYLINDER, SPHERE,
CONE, WEDGE e TORUS e a edição com SLICE e concordância e chanfro de
arestas; o REGION (e na 019b o EXTRUDE e o REVOLVE) apaga as curvas de
origem por padrão, com uma opção para mantê-las.

## 2. Histórias de usuário

- **US-1** Como engenheiro, quero definir um plano de trabalho qualquer
  (por três pontos, por uma entidade, pela vista, por rotação) e desenhar
  nele com coordenadas locais, para modelar as partes inclinadas de uma
  estrutura 3D.
- **US-2** Como engenheiro, quero salvar planos de trabalho com nome e
  voltar a eles, para alternar entre as faces do modelo.
- **US-3** Como engenheiro, quero transformar contornos fechados em regiões
  com furos, e combiná-las por união, subtração e interseção, para preparar
  o domínio de uma chapa ou de um estado plano.
- **US-4** Como engenheiro, quero a área, o perímetro, o centroide e os
  momentos de inércia de uma região, para conferir a geometria e as
  propriedades de uma seção.
- **US-5** Como engenheiro, quero mover, copiar, girar, espelhar e explodir
  regiões como as outras entidades, e salvá-las no projeto.

## 3. Requisitos funcionais (EARS)

### Planos de trabalho (UCS)

| ID | Requisito | História |
|----|-----------|----------|
| REQ-019-01 | O desenho DEVE ter um UCS atual: uma origem e três eixos ortonormais destros, dados no sistema global (WCS). Ao abrir um desenho novo, o UCS atual DEVE ser o World (o WCS). | US-1 |
| REQ-019-02 | O sistema DEVE oferecer o comando UCS com as opções World, Origin (nova origem, mesmos eixos), 3point (origem, um ponto no +X e um ponto no lado +Y do plano XY), Object (o plano de uma entidade plana, com a origem e o X dela), View (o plano XY paralelo à tela, pela origem atual), X, Y e Z (rotação em graus em torno do eixo), ZAxis (origem e um ponto no +Z), Previous e Named. O pedido padrão DEVE aceitar a origem direto (como o Origin), e Enter sem nada DEVE escolher o World. | US-1 |
| REQ-019-03 | SE os pontos do 3point ou do ZAxis forem coincidentes ou colineares (a menos da tolerância do desenho), ou a entidade do Object não for plana, ENTÃO O sistema DEVE recusar com uma mensagem e repetir o pedido. | US-1 |
| REQ-019-04 | O UCS Previous DEVE voltar aos UCS anteriores, até os 10 últimos da sessão. | US-1 |
| REQ-019-05 | O UCS Named DEVE ter Save (com um nome), Restore, Delete e "?" (lista). Os nomes DEVEM seguir as regras das camadas (016): únicos sem diferença de maiúsculas, sem os caracteres proibidos, e "World" reservado. SE o nome já existir no Save, ENTÃO O sistema DEVE perguntar se substitui. | US-2 |
| REQ-019-06 | ENQUANTO um UCS estiver atual, as coordenadas digitadas (absolutas, relativas e polares, 2D e 3D) DEVEM ser lidas nele, e as absolutas com o prefixo `*` (`*x,y,z`) DEVEM ser lidas no WCS. Os ângulos polares e do rastreamento polar DEVEM ser medidos no plano XY do UCS a partir do +X dele. | US-1 |
| REQ-019-07 | ENQUANTO um UCS que não é o World estiver atual, o plano de trabalho DEVE ser o XY do UCS: o cursor DEVE cair nele, e a grade, o ortogonal e o rastreamento polar DEVEM seguir os eixos dele. ENQUANTO o World estiver atual, o plano de trabalho DEVE seguir a regra da 018 (o plano da vista padrão, ou o XY). | US-1 |
| REQ-019-08 | As entidades planas criadas por pontos (círculo, arco, elipse, retângulo, polígono, polilinha com arcos) e as cotas (018) DEVEM ficar no plano de trabalho do REQ-019-07, com o X do UCS como referência dos ângulos e da horizontal das cotas lineares. | US-1 |
| REQ-019-09 | O viewport DEVE mostrar o ícone do UCS (os eixos X, Y e Z, com rótulos) num canto da tela, e na origem do UCS QUANDO ela estiver visível; e a barra de status DEVE mostrar as coordenadas do cursor no UCS atual. | US-1 |
| REQ-019-10 | O sistema DEVE oferecer o comando PLAN, com as opções Current (padrão), World e Named, que põe a câmera olhando o plano XY do UCS escolhido de cima, com o +X para a direita, enquadrando o desenho. | US-1 |
| REQ-019-11 | As mudanças do UCS atual NÃO DEVEM entrar no desfazer; a lista de UCS com nome e o UCS atual DEVEM ser salvos no projeto. | US-2 |

### Regiões

| ID | Requisito | História |
|----|-----------|----------|
| REQ-019-12 | O desenho DEVE ter a entidade região: uma face plana com um contorno externo e zero ou mais furos, cada laço uma sequência fechada de trechos (retas, arcos, arcos de elipse e splines), com camada e cor como as outras entidades (016). | US-3 |
| REQ-019-13 | QUANDO o usuário der REGION (REG) e escolher entidades, O sistema DEVE achar os laços fechados: as entidades fechadas (círculo, elipse, polilinha fechada, spline fechada) e as cadeias de entidades abertas ligadas ponta a ponta (a menos da tolerância), cada laço plano; e DEVE criar uma região por laço externo, com os laços contidos nele como furos (e os laços dentro de um furo como novas regiões). | US-3 |
| REQ-019-14 | SE um laço não for plano, cruzar a si mesmo ou cruzar outro laço, ou uma cadeia não fechar (ou se ramificar), ENTÃO O sistema DEVE deixá-lo de fora e informar quantos laços foram aproveitados, quantas regiões criadas e quantas entidades ignoradas, por motivo. | US-3 |
| REQ-019-15 | O REGION DEVE apagar as entidades que viraram laços, no mesmo passo do desfazer, a menos que a configuração de manter as origens esteja ligada (uma opção do comando, guardada no desenho, como o DELOBJ do AutoCAD). SE uma entidade de origem tiver uma atribuição do modelo (010), ENTÃO O sistema DEVE mantê-la e avisar. | US-3 |
| REQ-019-16 | O sistema DEVE oferecer UNION (UNI), SUBTRACT (SU) e INTERSECT (IN) entre regiões: o UNION e o INTERSECT de um conjunto; o SUBTRACT de um segundo conjunto (as que saem) do primeiro (as que ficam). O resultado DEVE ser uma ou mais regiões (uma por parte conexa), no lugar das de entrada, num só passo do desfazer, com a camada e a cor da primeira escolhida. | US-3 |
| REQ-019-17 | SE as regiões de uma booleana não forem coplanares (a menos da tolerância do desenho), ENTÃO O sistema DEVE recusar a operação com uma mensagem, sem mudar o desenho. SE o resultado for vazio, ENTÃO O sistema DEVE apagar as regiões de entrada e avisar (como o AutoCAD), num passo do desfazer. | US-3 |
| REQ-019-18 | As booleanas DEVEM tratar as bordas que se tocam e os laços com trechos curvos de forma exata: o resultado DEVE ter as retas, os arcos e as elipses das entradas, sem aproximação por polígonos. | US-3 |
| REQ-019-19 | A AREA (018), com a opção Object, e o MEASUREGEOM Area DEVEM aceitar regiões: a área sem os furos e o perímetro de todos os laços. | US-4 |
| REQ-019-20 | O sistema DEVE oferecer MASSPROP para regiões: a área, o perímetro, a caixa envolvente, o centroide, os momentos de inércia, o produto de inércia, os raios de giração e os momentos e direções principais em torno do centroide, nos eixos do plano da região (o X e o Y do UCS atual QUANDO a região estiver no plano XY dele; senão o sistema da entidade), mostrados na linha de comando. Com mais de uma região, os valores DEVEM ser os do conjunto, se forem coplanares, e SE não forem, ENTÃO O sistema DEVE recusar com uma mensagem. | US-4 |

### As regiões no desenho

| ID | Requisito | História |
|----|-----------|----------|
| REQ-019-21 | O viewport DEVE desenhar as regiões preenchidas com a cor delas, semitransparentes, e as bordas como linhas, sem esconder as linhas que estão no mesmo plano. | US-3 |
| REQ-019-22 | As regiões DEVEM ser escolhidas pelo clique nas bordas ou no interior (fora dos furos), pela janela (inteiras dentro) e pelo cruzamento (qualquer borda ou parte do interior dentro), e realçadas como as outras entidades. | US-5 |
| REQ-019-23 | Os snaps de extremidade, meio, centro, interseção, perpendicular, tangente e mais próximo (005, 016) DEVEM valer nas bordas das regiões, trecho a trecho, como nas curvas. | US-5 |
| REQ-019-24 | MOVE, COPY, ROTATE, MIRROR, SCALE, ARRAY e ERASE DEVEM aceitar regiões; as regiões DEVEM ter um grip no centroide, que só move. As cotas associadas às bordas de uma região NÃO são requisito: a cota feita por snap numa borda fica sem associação. | US-5 |
| REQ-019-25 | QUANDO o usuário der EXPLODE numa região, O sistema DEVE trocá-la pelas curvas dos laços (linhas, arcos, arcos de elipse e splines), com a camada e a cor dela, num passo do desfazer. | US-5 |
| REQ-019-26 | OFFSET, TRIM, EXTEND, FILLET, CHAMFER, JOIN e BREAK DEVEM deixar as regiões de fora, como fazem com as cotas (018), com a mensagem de entidades ignoradas. | US-5 |
| REQ-019-27 | O painel de propriedades DEVE mostrar, para uma região, a camada, a cor, a área, o perímetro, o número de furos e o centroide, só para leitura, menos a camada e a cor. | US-4 |
| REQ-019-28 | As regiões NÃO DEVEM receber atribuições do modelo nem entrar no MESH nesta feature (ficam para a 021, 022 e 024); uma atribuição ou um MESH com regiões escolhidas DEVE ignorá-las com um aviso. Criar, mudar ou apagar uma região DEVE deixar a malha desatualizada (009), por ser geometria. | US-3 |

### Projeto, módulos e interface

| ID | Requisito | História |
|----|-----------|----------|
| REQ-019-29 | O projeto (014) DEVE passar à versão 4 do formato, nos dois formatos (binário e texto), com as regiões (os laços e os trechos exatos, a camada e a cor), a lista de UCS com nome, o UCS atual e a configuração de manter as origens. Salvar, abrir e salvar de novo DEVE dar o mesmo arquivo. | US-2, US-5 |
| REQ-019-30 | QUANDO o usuário abrir um projeto da versão 3, O sistema DEVE convertê-lo em memória para a versão 4, com o UCS World, nenhum UCS com nome e nenhuma região. SE o arquivo for de uma versão mais nova, ENTÃO O sistema DEVE recusá-lo como hoje (014). | US-5 |
| REQ-019-31 | Os UCS, as regiões, os comandos e as propriedades geométricas DEVEM ficar no módulo `geom`, sem Qt nem GPU, com testes automáticos; o OpenCASCADE, se usado, só dentro de `geom` e fora dos headers públicos (ADR 0001). O desenho das regiões e do ícone fica no `render`, e os painéis no `app`. | US-1, US-3 |
| REQ-019-32 | Os comandos novos DEVEM estar nos menus (Tools ▸ UCS com World, Origin, 3 Point, Object, View, Previous, Named UCS...; View ▸ Plan View; Draw ▸ Region; Modify ▸ Region Booleans ▸ Union, Subtract e Intersect; Tools ▸ Inquiry ▸ Region/Mass Properties) e na linha de comando, com os textos por `tr()`. Os nomes e atalhos dos comandos ficam em inglês; a tradução pt_BR vai para a passada de traduções. | US-1, US-3 |
| REQ-019-33 | O sistema DEVE oferecer um painel de UCS com nome (lista, tornar atual, renomear, apagar), como o de camadas. | US-2 |
| REQ-019-34 | A criação, a booleana, o EXPLODE e a edição das regiões, e o Save, o Delete e o renomear dos UCS com nome, DEVEM ser passos do desfazer. | US-2, US-3 |

## 4. Requisitos não funcionais

| ID | Requisito | Como medir |
|----|-----------|------------|
| NFR-019-01 | A entrada de coordenadas e as entidades criadas num UCS DEVEM bater com a transformação exata para o WCS a 1e-12 relativo, também longe da origem (1e6) e com o UCS girado em torno dos três eixos. | Testes de `geom` |
| NFR-019-02 | A área, o perímetro, o centroide e os momentos das regiões DEVEM bater com as fórmulas fechadas a 1e-9 relativo (retângulos, círculos, anéis, polígonos com furos, regiões com arcos), e as booleanas de figuras conhecidas DEVEM dar as áreas exatas a 1e-9 relativo. | Testes de `geom` |
| NFR-019-03 | O REGION de 10 mil trechos em 1 mil laços DEVE levar no máximo 1 s, e uma booleana entre duas regiões de 1 mil trechos cada no máximo 1 s. | Benchmark em Release |
| NFR-019-04 | Com 100 mil trechos e 1 mil regiões, o viewport DEVE manter ≥ 30 FPS na órbita (NFR-005-02). | Benchmark em Release; roteiro manual |
| NFR-019-05 | A cobertura de linhas de `geom` DEVE seguir em pelo menos 80%. | Job de cobertura no CI |

## 5. Critérios de aceite

- [x] **AC-1** (REQ-019-01 a 06, 11, NFR-019-01) Testes de `geom`: cada
  opção do UCS pela sessão, com as recusas; o Previous; os UCS com nome
  com as regras de nome; as coordenadas absolutas, relativas, polares e
  com `*` num UCS girado, contra a transformação exata; nenhum passo no
  desfazer.
- [x] **AC-2** (REQ-019-07, 08) Testes de `geom`: o cursor, a grade, o
  ortogonal e o polar no plano do UCS; um círculo, um retângulo e uma cota
  linear criados num UCS inclinado ficam no plano dele, com o X dele; no
  World, a regra da 018 segue valendo.
- [x] **AC-3** (REQ-019-09, 10) Testes de `render` e do `app`: o ícone do
  UCS e a posição dele; as coordenadas da barra de status no UCS; o PLAN
  põe a câmera no plano do UCS.
- [x] **AC-4** (REQ-019-12 a 15) Testes de `geom`: o REGION de um
  círculo, de uma polilinha fechada, de uma cadeia de linhas e arcos, de um
  retângulo com dois furos e de uma ilha dentro de um furo; as recusas (não
  plano, autointerseção, cadeia aberta ou ramificada) com as contagens; as
  origens apagadas, mantidas pela opção e mantidas pela atribuição.
- [x] **AC-5** (REQ-019-16 a 18, NFR-019-02) Testes de `geom`: UNION,
  SUBTRACT e INTERSECT de retângulos, círculos e regiões com furos, com as
  áreas exatas e os arcos preservados; as bordas que se tocam; o resultado
  em partes; a recusa fora do plano; o resultado vazio; um passo do
  desfazer.
- [x] **AC-6** (REQ-019-19, 20, 27) Testes de `geom` e do `app`: a AREA e
  o MASSPROP contra as fórmulas fechadas; o conjunto coplanar e a recusa;
  o painel de propriedades.
- [x] **AC-7** (REQ-019-21 a 26) Testes de `geom` e `render`: a geometria
  preenchida e as bordas; a seleção pelo clique, pela janela e pelo
  cruzamento, fora e dentro dos furos; os snaps nas bordas; os comandos de
  transformação, o grip, o EXPLODE e os comandos que deixam as regiões de
  fora.
- [x] **AC-8** (REQ-019-28, 32 a 34) Testes do `app`: os menus e os
  textos; o painel de UCS com nome; MESH e uma atribuição com regiões; a
  malha desatualizada por uma região nova; os passos do desfazer.
- [x] **AC-9** (REQ-019-29, 30) Testes de `io`: o projeto com regiões e
  UCS salvo e aberto nos dois formatos, idêntico; um arquivo da versão 3
  aberto e convertido; um da versão 5 recusado.
- [ ] **AC-10** (REQ-019-01 a 34, NFR-019-04) Roteiro manual: num pórtico
  3D, definir um UCS por três pontos numa face inclinada, desenhar e cotar
  nela, salvar o UCS com nome e voltar a ele; fazer regiões com furos,
  combiná-las, medir com o MASSPROP, explodir, salvar e reabrir; os 30 FPS
  com 1 mil regiões.
- [x] **AC-11** (REQ-019-31, NFR-019-03 a 05) Benchmarks dentro dos
  limites, com os números em `tasks.md`; `geom` sem Qt nem OpenCASCADE nos
  headers; cobertura e CI verdes.

## 6. Fora de escopo

- Sólidos, extrusão, revolução, primitivas, booleanas de sólidos, SLICE e
  concordância e chanfro de arestas: ficam para a 019b.
- O BOUNDARY (região por um ponto dentro de um contorno), hachuras e
  preenchimentos.
- UCS por face de sólido, UCSFOLLOW (a vista que segue o UCS), UCS por
  viewport e vistas com nome (VIEW).
- Grips nas bordas das regiões (mudar um laço pelo grip) e cotas
  associadas às bordas.
- Malha das regiões e atribuições nelas (021, 022, 024).
- Importar e exportar regiões e UCS em DXF, STEP e IGES (020).
- A tradução pt_BR dos textos novos, além dos menus (passada de traduções).

## 7. Requisitos globais relacionados

REQ-G-06 (desfazer e refazer), REQ-G-07 (geometria 2D e 3D no estilo CAD,
por mouse e linha de comando), REQ-G-07b (entrada numérica exata), REQ-G-23
(salvar e reabrir sem perda), e a linha 3D da §3.3 do `product.md` ("Planos
de trabalho (UCS) [...] regiões a partir de contornos [...] operações
booleanas").

## 8. Questões em aberto

- [x] **Booleanas de regiões aqui ou na 019b.** Proposta: aqui (REQ-019-16
  a 18), porque as chapas com furos e as figuras compostas das malhas 2D
  (021, 022) dependem delas; a 019b estende os mesmos comandos aos sólidos.
- [x] **Furos automáticos no REGION.** Proposta no REQ-019-13: um laço
  dentro de outro vira furo (como as ilhas da hachura). O AutoCAD faz uma
  região por laço e deixa o furo para o SUBTRACT; aqui as duas vias
  funcionam.
- [x] **MASSPROP nesta feature.** Proposta no REQ-019-20: os momentos de
  inércia de regiões ajudam a conferir seções; o MASSPROP de sólidos (volume
  e inércia) vem na 019b.
- [x] **UCS fora do desfazer.** Proposta no REQ-019-11: o UCS atual é
  estado de trabalho (o Previous cobre a volta); só o Save, o Delete e o
  renomear de UCS com nome entram no desfazer (REQ-019-34). O AutoCAD
  desfaz também a troca do UCS atual.

As quatro propostas foram aprovadas pelo mantenedor em 2026-12-11.
