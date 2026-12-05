# Requisitos — 016 drafting-entities

Status: aprovado · Data: 2026-12-05

## 1. Contexto e objetivo

Hoje o desenho só tem pontos, linhas e polilinhas retas (005). A 015 trocou a
base: snaps, malha, tela e seleção já leem o desenho por uma interface de
curva própria, com os algoritmos genéricos verificados em curvas de teste.
Esta feature dá ao engenheiro as curvas do desenho no estilo AutoCAD:

- círculo, arco, elipse (e arco de elipse) e spline, mais retângulo,
  polígono e trechos em arco na polilinha;
- camadas e cor por entidade;
- os snaps de centro, perpendicular, tangente e mais próximo, o rastreamento
  polar e a entrada dinâmica junto ao cursor.

As curvas novas também entram na malha de linhas (009): um arco vira uma
viga curva (`Line3` da 008b) sem desenhá-lo trecho a trecho. E entram no
arquivo de projeto (014), que passa à versão 2.

## 2. Histórias de usuário

- **US-1** Como engenheiro, quero desenhar círculos, arcos, elipses e splines
  com o mouse e com medidas exatas, para modelar arcos, anéis e eixos curvos.
- **US-2** Como engenheiro, quero retângulos, polígonos e polilinhas com
  trechos em arco, para desenhar contornos comuns num comando só.
- **US-3** Como engenheiro, quero me prender ao centro, à perpendicular, à
  tangente e ao ponto mais próximo das curvas, e seguir ângulos fixos com o
  rastreamento polar, para ligar barras sem erro.
- **US-4** Como engenheiro, quero digitar distâncias e ângulos junto ao
  cursor, sem tirar os olhos do desenho.
- **US-5** Como engenheiro, quero organizar o desenho em camadas com cor,
  visibilidade e bloqueio, para separar eixos, auxiliares e partes do modelo.
- **US-6** Como engenheiro, quero malhar as curvas com o mesmo comando MESH e
  atribuir seções e cargas a elas, para analisar pórticos com barras curvas.
- **US-7** Como engenheiro, quero salvar e reabrir o desenho com as curvas e
  as camadas, e abrir os projetos antigos sem perda.

## 3. Requisitos funcionais (EARS)

### Entidades (`geom`)

| ID | Requisito | História |
|----|-----------|----------|
| REQ-016-01 | O sistema DEVE oferecer as entidades círculo (centro, raio, normal do plano) e arco (centro, raio, normal, ângulo inicial e final, no sentido anti-horário visto da ponta da normal), com coordenadas 3D em `double`. | US-1 |
| REQ-016-02 | O sistema DEVE oferecer a entidade elipse (centro, vetor do semieixo maior, razão entre os semieixos em (0, 1], normal) e o arco de elipse (a mesma elipse com o parâmetro inicial e final). | US-1 |
| REQ-016-03 | O sistema DEVE oferecer a entidade spline, guardada como NURBS (grau de 1 a 5, pontos de controle, pesos e nós), aberta ou fechada (periódica). Quando criada por pontos de passagem, DEVE guardar também esses pontos, que definem a curva. | US-1 |
| REQ-016-04 | A polilinha DEVE aceitar trechos em arco: cada trecho é reto ou um arco circular entre os seus dois vértices, no plano da polilinha, definido por um valor de curvatura do trecho (o *bulge* do DXF). Uma polilinha só com trechos retos DEVE continuar igual à de hoje. | US-2 |
| REQ-016-05 | Cada entidade nova e cada polilinha com arcos DEVEM ser lidas como uma curva da 015 (`curveOf`), com o parâmetro contínuo nas compostas (o vértice k em t = k). O círculo, a elipse e a spline fechada são curvas fechadas. Ponto, derivadas, caixa, comprimento, ponto mais próximo, interseção, divisão, aproximação e pedaço DEVEM valer para todas, nas tolerâncias da 015 (REQ-015-02 a 07). | US-1, US-6 |
| REQ-016-06 | SE um comando receber dados que não formam a entidade (raio ou eixo nulo, três pontos colineares para um arco ou círculo, pontos coincidentes, razão fora de (0, 1], spline com menos pontos que o grau pede), ENTÃO O sistema DEVE recusar a entrada com uma mensagem e manter o comando no mesmo passo. Os valores pequenos são julgados pela tolerância do desenho. | US-1 |

### Comandos de desenho

Os comandos novos seguem as regras da 005: nome e atalho, opções por letra,
Enter, Esc, a repetição do último comando e um passo de desfazer por comando.
O ponto do mouse é o do plano Z = 0 (REQ-005-14), salvo quando o ponto vem de
um snap ou é digitado. O plano de um círculo ou arco por três pontos é o dos
três pontos. Nos demais, o plano é paralelo ao XY, na cota do primeiro ponto.

| ID | Requisito | História |
|----|-----------|----------|
| REQ-016-07 | O comando CIRCLE (C) DEVE criar um círculo por centro e raio (padrão), centro e diâmetro (opção Diameter), dois pontos opostos do diâmetro (2P) ou três pontos da circunferência (3P). | US-1 |
| REQ-016-08 | O comando ARC (A) DEVE criar um arco por três pontos (padrão, início, um ponto do arco e fim); por início, centro e fim, ângulo ou comprimento da corda; por centro, início e fim; e por dois pontos (início e fim) com o raio, o ângulo incluído ou a direção da tangente no início. | US-1 |
| REQ-016-09 | O comando ELLIPSE (EL) DEVE criar uma elipse pelas duas pontas de um eixo e a metade do outro (padrão) ou pelo centro (opção Center). A opção Arc DEVE criar um arco de elipse, pedindo depois o ângulo inicial e o final. | US-1 |
| REQ-016-10 | O comando SPLINE (SPL) DEVE criar uma spline pelo método Fit (pontos de passagem, interpolação cúbica, o padrão) ou CV (pontos de controle, com a opção Degree de 1 a 5, padrão 3). As opções Undo e Close valem como na PLINE, e Enter encerra com pontos suficientes. | US-1 |
| REQ-016-11 | O comando RECTANG (REC) DEVE criar uma polilinha fechada de quatro vértices pelos dois cantos opostos, com os lados paralelos a X e Y. | US-2 |
| REQ-016-12 | O comando POLYGON (POL) DEVE criar uma polilinha fechada regular de 3 a 1024 lados: pelo centro e o raio, inscrito (Inscribed, o padrão) ou circunscrito (Circumscribed) a um círculo, ou por um lado (opção Edge, os dois pontos do lado). | US-2 |
| REQ-016-13 | O comando PLINE DEVE ter a opção Arc, que passa aos trechos em arco: o próximo ponto é o fim de um arco tangente ao trecho anterior (no primeiro trecho, a direção vem do cursor). No modo arco, a opção Second pt DEVE pedir um ponto do arco e o fim (arco por três pontos), e a opção Line DEVE voltar aos trechos retos. Undo e Close valem também no modo arco. | US-2 |
| REQ-016-14 | ENQUANTO um comando novo pede um ponto, O sistema DEVE mostrar a pré-visualização elástica da entidade com o cursor como próximo ponto (por exemplo, o círculo com o raio até o cursor). | US-1, US-2 |

### Precisão: snaps, rastreamento polar e entrada dinâmica

| ID | Requisito | História |
|----|-----------|----------|
| REQ-016-15 | Os snaps da 005 DEVEM valer para as curvas novas: extremidade (pontas e vértices, também os das polilinhas com arcos), meio (no meio do comprimento de cada pedaço, como no REQ-015-12) e interseção (REQ-015-04, entre quaisquer curvas). | US-3 |
| REQ-016-16 | O sistema DEVE oferecer os snaps de centro (o centro de círculos, arcos, elipses e trechos em arco das polilinhas, com o cursor perto da curva ou do centro), perpendicular (o pé da perpendicular do ponto anterior a qualquer curva), tangente (os pontos de tangência do ponto anterior a círculos, arcos, elipses e trechos em arco) e mais próximo (o ponto da curva mais próximo do cursor). Perpendicular e tangente só existem quando o pedido tem ponto anterior. | US-3 |
| REQ-016-17 | Cada snap novo DEVE ter o seu marcador (círculo para centro, ângulo reto para perpendicular, círculo com uma reta tangente para tangente, ampulheta para mais próximo) e o nome perto do cursor. Cada modo DEVE ser ligado e desligado no menu dos snaps. Por padrão, ficam ligados extremidade, meio, interseção e centro. | US-3 |
| REQ-016-18 | O sistema DEVE oferecer o rastreamento polar (F10), com um ângulo de incremento configurável (90, 45, 30, 22,5, 18, 15, 10 ou 5 graus, ou um valor digitado). ENQUANTO ligado e com ponto anterior, QUANDO a direção do cursor estiver a poucos pixels de um múltiplo do incremento, O sistema DEVE prender o ponto a essa direção, desenhar a linha de rastreamento e mostrar a distância e o ângulo. A distância digitada (REQ-005-13) DEVE seguir essa direção. | US-3 |
| REQ-016-19 | O rastreamento polar e o modo ortogonal DEVEM ser exclusivos: ligar um desliga o outro. O snap a objetos tem prioridade sobre os dois, e a grade não se aplica a um ponto preso pelo rastreamento. A barra de status DEVE ter o botão do rastreamento polar. | US-3 |
| REQ-016-20 | O sistema DEVE oferecer a entrada dinâmica (F12): ENQUANTO ligada e um ponto for pedido, caixas junto ao cursor mostram o pedido e os valores do cursor, x e y sem ponto anterior, e a distância e o ângulo com ponto anterior. As teclas digitadas com o foco no viewport DEVEM entrar nas caixas, Tab passa de uma caixa à outra e trava o valor digitado, e Enter aceita. As opções do pedido continuam valendo pelo texto. | US-4 |
| REQ-016-21 | Na entrada dinâmica, os valores do segundo ponto em diante DEVEM ser relativos ao ponto anterior (como `@`). O prefixo `#` DEVE tornar a coordenada absoluta. As caixas aceitam a mesma sintaxe da linha de comando (REQ-005-10 a 13), e a linha de comando DEVE mostrar a entrada aceita no histórico. Com a entrada dinâmica desligada, tudo segue como hoje. | US-4 |

### Camadas e cor

| ID | Requisito | História |
|----|-----------|----------|
| REQ-016-22 | O desenho DEVE ter camadas, cada uma com nome (único, sem diferenciar maiúsculas), cor, visibilidade e bloqueio. A camada "0" sempre existe e não pode ser apagada nem renomeada. Há sempre uma camada atual, e as entidades novas vão para ela. | US-5 |
| REQ-016-23 | Cada entidade DEVE ter uma camada e uma cor, que é "da camada" (o padrão) ou uma cor própria. | US-5 |
| REQ-016-24 | O sistema DEVE oferecer um painel de camadas (comando LAYER, LA) para criar, renomear, apagar, escolher a cor, ligar e desligar a visibilidade e o bloqueio, e definir a camada atual. SE o usuário apagar uma camada com entidades, ENTÃO O sistema DEVE recusar, dizendo quantas entidades ela tem. Não é possível esconder nem bloquear a camada atual. | US-5 |
| REQ-016-25 | As entidades de uma camada invisível NÃO DEVEM ser desenhadas, selecionadas nem oferecer snaps. As de uma camada bloqueada DEVEM ser desenhadas esmaecidas e oferecer snaps, mas NÃO DEVEM ser selecionadas nem alteradas por um comando de edição. | US-5 |
| REQ-016-26 | O painel de propriedades (010) DEVE mostrar, com entidades do desenho selecionadas, o tipo, a camada e a cor (editáveis) e os dados que definem a entidade (somente leitura: centro, raio, ângulos, eixos, comprimento, grau). | US-5 |
| REQ-016-27 | Cada mudança de camada (criar, renomear, apagar, cor, visibilidade, bloqueio, atual) e cada troca de camada ou cor de entidades DEVE ser um passo do desfazer, na pilha compartilhada. | US-5 |

### Seleção, edição e exibição

| ID | Requisito | História |
|----|-----------|----------|
| REQ-016-28 | As curvas novas DEVEM ser selecionadas com os gestos da 005 (clique perto da curva, janela, cruzamento) e realçadas, com marcadores nos pontos que as definem (centro e pontas; os pontos de passagem ou de controle da spline). | US-1 |
| REQ-016-29 | MOVE, COPY e ERASE DEVEM valer para todas as entidades, com pré-visualização. Mover preserva a forma, a camada e a cor; uma cópia vai para a camada da original. | US-1 |
| REQ-016-30 | O sistema DEVE desenhar as curvas lisas em qualquer zoom (a corda a menos de um pixel da curva), sem tremor longe da origem, na cor da entidade (ou da camada). | US-1, US-5 |

### Malha das curvas (009)

| ID | Requisito | História |
|----|-----------|----------|
| REQ-016-31 | O MESH DEVE dividir em elementos de barra, além das linhas e polilinhas, os círculos, arcos, elipses, arcos de elipse, splines e polilinhas com arcos, com as mesmas regras da 009: trechos entre nós obrigatórios, contagem, comprimento alvo e graduação pelo comprimento ao longo da curva (REQ-009-05, 06), nós em T, cruzamentos e sobreposições pelas interseções da 015 (REQ-009-03, 04). | US-6 |
| REQ-016-32 | Os nós da malha de uma curva DEVEM ficar sobre a curva, e o nó do meio de um `Line3` DEVE ficar sobre a curva, no meio do comprimento do elemento. | US-6 |
| REQ-016-33 | Uma curva fechada sem nenhum nó obrigatório DEVE começar no seu ponto inicial (o ângulo zero do círculo e da elipse, o primeiro nó da spline). SE a divisão de uma curva fechada der, somando todos os seus estirões (também quando nós em T a dividem), menos de três elementos, ENTÃO o sistema DEVE subir para três, dividindo mais os estirões mais longos, e anotar no relatório. *(Alterado em 2026-12-05, no design §5.8: evita dois `Line2` sobre a mesma corda.)* | US-6 |
| REQ-016-34 | Cada entidade nova DEVE virar um grupo de dimensão 1, com o nome estável derivado do ID (REQ-009-09), de modo que as atribuições da 010 (barras, seções, cargas distribuídas, a formulação das vigas curvas) valham para ela como valem para uma linha. A malha DEVE ser determinística (REQ-009-08). | US-6 |

### Arquivo de projeto (014)

| ID | Requisito | História |
|----|-----------|----------|
| REQ-016-35 | O arquivo de projeto DEVE passar à versão 2 do formato, com as entidades novas, os trechos em arco, as camadas, a camada atual e a cor de cada entidade, nos dois formatos (binário e texto), com a mesma garantia de byte a byte ao salvar de novo (REQ-014-03). | US-7 |
| REQ-016-36 | QUANDO o usuário abrir um projeto da versão 1, O sistema DEVE migrá-lo: as entidades ficam na camada "0", com a cor da camada. Os exemplos da versão 1 em `tests/data/project` DEVEM abrir e dar o mesmo desenho, o mesmo documento e as mesmas malhas e resultados. | US-7 |

### Integração

| ID | Requisito | História |
|----|-----------|----------|
| REQ-016-37 | As entidades, os comandos, os snaps, o rastreamento polar, a interpretação da entrada dinâmica e as camadas DEVEM ficar em `geom`, sem Qt nem GPU, testados sem interface. Os headers públicos de `geom` NÃO DEVEM incluir Qt nem OpenCASCADE (REQ-015-16). | US-1 |
| REQ-016-38 | Os textos novos da interface e dos pedidos DEVEM passar por `tr()`. Os nomes e os atalhos dos comandos ficam em inglês. A tradução pt_BR vai para a passada de traduções pendente no roadmap. | US-1 |

## 4. Requisitos não funcionais

| ID | Requisito | Como medir |
|----|-----------|------------|
| NFR-016-01 | A busca de snap DEVE seguir abaixo de 5 ms por movimento do mouse com 100 mil trechos (NFR-005-01), também num desenho misto: 100 mil entidades, das quais um quarto são círculos e arcos, com todos os modos ligados. | Benchmark em Release, na máquina do mantenedor |
| NFR-016-02 | A malha dos 100 mil trechos retos DEVE seguir em no máximo 2 s (NFR-009-01). A malha do desenho misto do NFR-016-01 DEVE sair em no máximo 4 s. | `bench_line_mesh`, em Release |
| NFR-016-03 | Os caminhos de cada curva nova (comprimento, ponto mais próximo, interseções com retas e entre círculos e arcos, divisão e aproximação) DEVEM ser verificados contra os valores exatos, com as tolerâncias escritas nos testes, também com o desenho transladado para 1e6 e escalado (REQ-015-15). | Testes automatizados |
| NFR-016-04 | A navegação DEVE manter ≥ 30 quadros por segundo com o desenho misto do NFR-016-01 na tela. | Contador de quadros em Release (roteiro manual) |
| NFR-016-05 | A cobertura de linhas de `geom` e de `mesher` DEVE seguir em pelo menos 80%. | Job de cobertura no CI |

## 5. Critérios de aceite

- [ ] **AC-1** (REQ-016-01 a 05, NFR-016-03) Testes de `geom`: cada entidade
  nova como curva (ponto, derivadas, fechada ou não, comprimento exato do
  círculo, do arco e da polilinha com arcos, a elipse contra a integral de
  referência, a spline contra os pontos de passagem e de controle), com a
  translação e a escala.
- [ ] **AC-2** (REQ-016-06 a 14) Testes das máquinas de estado sem interface:
  cada forma de cada comando (CIRCLE, ARC, ELLIPSE, SPLINE, RECTANG, POLYGON,
  PLINE com Arc e Second pt) dá a entidade esperada; as entradas degeneradas
  são recusadas com mensagem; Undo, Close, Enter e Esc; um passo de desfazer
  por comando, com os IDs restaurados.
- [ ] **AC-3** (REQ-016-15 a 19) Testes de snap: extremidade, meio e
  interseção nas curvas novas; centro, perpendicular, tangente e mais próximo
  contra os pontos exatos; a abertura em pixels; as prioridades entre snap,
  rastreamento polar, ortogonal e grade; a exclusão entre polar e ortogonal.
- [ ] **AC-4** (REQ-016-20, 21) Testes da interpretação da entrada dinâmica:
  relativo por padrão, `#` absoluto, distância e ângulo travados com Tab, e
  a mesma entidade que a linha de comando daria.
- [ ] **AC-5** (REQ-016-22 a 27) Testes de `geom`: criar, renomear e apagar
  camadas (com as recusas), a camada atual, a cor da camada e a própria, a
  visibilidade e o bloqueio na seleção e nos snaps, e o desfazer de cada
  mudança.
- [ ] **AC-6** (REQ-016-31 a 34) Testes da malha: um arco, um círculo, uma
  elipse e uma spline com `Line2` e `Line3` (nós e nós do meio sobre a curva,
  contagem e graduação pelo comprimento), um anel de vigas cruzado por retas
  (nós nos cruzamentos e em T), uma curva fechada curta (três elementos e o
  aviso), os grupos por entidade, o determinismo com 1 e várias threads e as
  malhas dos testes da 009 iguais às de hoje.
- [ ] **AC-7** (REQ-016-34) Um arco de 180° malhado com `Line3`, com a seção,
  o apoio e a carga atribuídos pela 010, resolvido pela 011: o resultado bate
  com o do arco da 008b no mesmo problema, nas tolerâncias daquele teste.
- [ ] **AC-8** (REQ-016-35, 36) Testes de `io`: um projeto com todas as
  entidades novas, camadas e cores salvo e reaberto nos dois formatos dá o
  mesmo projeto e os mesmos bytes; os exemplos da versão 1 abrem migrados.
- [ ] **AC-9** (REQ-016-07 a 30) Roteiro manual: desenhar um pórtico com um
  arco, um anel, uma elipse e uma spline, retângulos e polígonos, pelo mouse,
  pela linha de comando e pela entrada dinâmica, com os snaps novos e o
  rastreamento polar; camadas no painel e nas propriedades; seleção, MOVE,
  COPY e ERASE; desenho liso no zoom; salvar, reabrir e malhar.
- [ ] **AC-10** (REQ-016-37, 38, NFR-016-01, 02, 04, 05) Benchmarks de snap e
  de malha dentro dos limites, com os números em `tasks.md`; os FPS no
  roteiro manual; `geom` sem Qt e sem OpenCASCADE nos headers; cobertura e
  CI verdes.

## 6. Fora de escopo

- Círculo tangente a dois objetos com raio (CIRCLE TTR) e tangente a três
  (3P com tangentes).
- Snaps de quadrante, extensão, interseção aparente e paralelo; rastreamento
  de snaps a objetos (OTRACK).
- Edição das curvas (rotacionar, espelhar, escalar, offset, trim, estender,
  fillet, chanfro, explodir, unir), grips e edição dos pontos da spline:
  feature 017. Também as opções de canto (fillet e chanfro) do RECTANG.
- Tolerância de ajuste e tangentes nas pontas da spline por pontos de
  passagem.
- Tipos e espessuras de linha, transparência, hachuras, textos e blocos.
- Medição e cotas: feature 018.
- Planos de trabalho (UCS) e o mouse fora do plano Z = 0: feature 019.
- Importação e exportação DXF, STEP e IGES: feature 020.
- Refinamento da malha pela curvatura (a divisão segue a contagem, o
  comprimento e a graduação).
- A tradução pt_BR dos textos novos (vai para a passada de traduções).

## 7. Requisitos globais relacionados

REQ-G-06 (desfazer e refazer), REQ-G-07 (desenho no estilo CAD com snaps),
REQ-G-07b (entrada numérica exata), REQ-G-08 (a malha respeita a geometria),
REQ-G-12 (atribuições a entidades), REQ-G-23 (salvar e reabrir sem perda);
constituição §4.1 (`geom` sem Qt e sem GPU) e §5.3 (tolerâncias explícitas).

## 8. Questões em aberto

- [x] O MESH divide as curvas novas já nesta feature, com o nó do meio do
  `Line3` sobre a curva (decidido em 2026-12-04).
- [x] A spline por pontos de passagem e por pontos de controle (decidido em
  2026-12-04).
- [x] Os trechos em arco da PLINE e a entrada dinâmica, adiados pela 005,
  entram nesta feature (decidido em 2026-12-04).
- [x] Arcos por dois pontos (início e fim, com raio, ângulo ou direção)
  entram no ARC, como pedido em 2026-12-04 (REQ-016-08). O CIRCLE ganha
  também o 2P (REQ-016-07).
- [x] As entidades das camadas invisíveis entram na malha: sim. A camada
  organiza o desenho, e a malha cobre todo o desenho, como hoje (decidido
  em 2026-12-05).
- [x] Os limites do desenho misto (NFR-016-01 e 02: um quarto de círculos e
  arcos, 4 s para a malha) ficam como propostos; o design pode revê-los
  depois de medir, com a aprovação do mantenedor (decidido em 2026-12-05).

## 9. Histórico

- 2026-12-04: criado. A malha das curvas, os dois métodos da spline, os
  arcos na PLINE, a entrada dinâmica e os arcos por dois pontos foram
  decididos pelo mantenedor antes da escrita.
- 2026-12-05: requisitos aprovados pelo mantenedor, com as duas propostas
  das questões em aberto.
- 2026-12-05, no design: o REQ-016-33 passa a valer para a curva fechada
  inteira, também quando nós em T a dividem (design §5.8). Aprovado pelo
  mantenedor.
