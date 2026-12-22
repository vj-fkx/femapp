# Requisitos — 027 mesh-surface

Status: aprovado · Data: 2026-12-21

## 1. Contexto e objetivo

Hoje as superfícies curvas só existem como faces de sólidos (019b, 020): as
faces e as cascas abertas de um STEP são descartadas (REQ-020-13), não há como
desenhar uma superfície, e o MESH só malha regiões planas (021, 022) e sólidos
que se varrem (026). As cascas (035) precisam de superfícies onde morar, e a
malha de tetraedros (037), da pele dos sólidos.

Esta feature traz:
- a entidade **superfície**: uma casca aberta de uma ou mais faces de
  qualquer forma (plana, cilíndrica, cônica, esférica, toroidal, de revolução,
  de extrusão, B-spline), com furos;
- os modos de criá-la: importar, EXTRUDE e REVOLVE de curvas abertas,
  **EDGESURF** (quatro curvas que se encontram nas pontas), **PLANESURF** e a
  cópia de faces de sólidos;
- a **malha de superfície** em `Tri3` e `Quad4`, feita no espaço paramétrico
  de cada face mas medida sobre ela, nas superfícies e na **pele** dos sólidos;
- a ligação dos nós entre superfícies, com as barras e com os sólidos
  varridos.

A malha de superfície é vista, conferida pela qualidade (023), salva e
exportada; ela só entra no cálculo com as cascas (035).

## 2. Histórias de usuário

- **US-1** Como engenheiro, quero importar um STEP de chapas e cascas finas e
  ter as superfícies dele no desenho, para malhá-las.
- **US-2** Como engenheiro, quero desenhar superfícies: extrudar ou girar uma
  curva aberta, cobrir quatro curvas com uma superfície, fazer uma superfície
  plana e copiar faces de um sólido.
- **US-3** Como engenheiro, quero malhar superfícies curvas em triângulos ou
  quadriláteros de bom formato, mais finos onde a superfície curva mais, com
  o tamanho que eu escolher.
- **US-4** Como engenheiro, quero malhar só a pele de um sólido.
- **US-5** Como engenheiro, quero uma malha só para um tanque com
  enrijecedores: as superfícies que se tocam pelas arestas, as barras sobre
  elas e os sólidos varridos encostados, todos nos mesmos nós.
- **US-6** Como engenheiro, quero saber quais superfícies ficaram sem malha e
  por quê, e ver a qualidade da malha.
- **US-7** Como engenheiro, quero salvar e reabrir o projeto e exportar as
  superfícies em STEP e a malha em `.vtu`.

## 3. Requisitos funcionais (EARS)

### A entidade superfície

| ID | Requisito | História |
|----|-----------|----------|
| REQ-027-01 | O desenho DEVE ter a entidade **superfície**: uma casca aberta e válida de uma ou mais faces ligadas pelas arestas, cada face de qualquer geometria do núcleo (plana, cilíndrica, cônica, esférica, toroidal, de revolução, de extrusão, Bézier, B-spline) e recortada por um contorno externo e furos; com camada e cor como as outras entidades. Uma casca fechada é um sólido (019b, 020), não uma superfície. | US-1, US-2 |
| REQ-027-02 | Toda operação que cria ou muda superfícies DEVE dar superfícies válidas (sem autointerseção nem face de área nula); SE não der, ENTÃO O sistema DEVE recusá-la com o motivo, sem mudar o desenho (como o REQ-019b-02). | US-2 |

### Criar superfícies

| ID | Requisito | História |
|----|-----------|----------|
| REQ-027-03 | QUANDO o usuário der EXTRUDE ou REVOLVE (019b) e escolher **curvas abertas** (reta, arco, arco de elipse, polilinha e spline abertas), O sistema DEVE criar uma superfície por curva, com uma face por trecho, nas mesmas opções de altura, direção, eixo e ângulo dos sólidos. A opção nova **Mode** (Solid/Surface, padrão Solid) DEVE fazer dos perfis fechados também superfícies (só as paredes, sem tampas). As recusas e o apagar das origens seguem os REQ-019b-09 e 10. | US-2 |
| REQ-027-04 | O sistema DEVE oferecer **EDGESURF**: escolher quatro curvas (retas, arcos, arcos de elipse, splines, polilinhas abertas, em 2D ou 3D) que se encontram ponta com ponta num laço fechado, e criar uma superfície de uma face cujas bordas são as quatro curvas (uma superfície de Coons), sem apagar as curvas. SE as pontas não se encontrarem dentro da tolerância do desenho, ou houver mais ou menos de quatro curvas, ENTÃO O sistema DEVE recusar e dizer onde está a falha. | US-2 |
| REQ-027-05 | O sistema DEVE oferecer **PLANESURF**: um retângulo por dois cantos no plano de trabalho, ou a opção **Object**, que faz uma superfície plana de cada região (com os furos) ou curva plana fechada escolhida; as origens seguem a regra de manter (REQ-019-15). | US-2 |
| REQ-027-06 | O sistema DEVE oferecer **EXTRACTFACES**: escolher faces de sólidos clicando nelas (como no REQ-026-21) e criar uma superfície por grupo de faces escolhidas ligadas pelas arestas, sem mudar o sólido. | US-2, US-4 |
| REQ-027-07 | A importação de STEP e IGES (020) DEVE trazer as faces soltas e as cascas abertas como superfícies (uma por casca conexa), depois do reparo do REQ-020-10, e o relatório DEVE contá-las; o REQ-020-13 passa a valer só para os pontos soltos. A exportação STEP DEVE levar as superfícies como cascas abertas, com camada e cor; a DXF DEVE deixá-las de fora, contadas. | US-1, US-7 |

### Mostrar e editar

| ID | Requisito | História |
|----|-----------|----------|
| REQ-027-08 | O viewport DEVE desenhar as superfícies como os sólidos (REQ-019b-18, 30): as faces sombreadas na cor delas, iluminadas dos dois lados, as arestas como linhas e as isolinhas, nos dois estilos visuais. | US-2 |
| REQ-027-09 | As superfícies DEVEM ser escolhidas pelo clique, pela janela e pelo cruzamento, e os snaps DEVEM valer nas arestas delas, como nos sólidos (REQ-019b-19, 20). | US-2 |
| REQ-027-10 | MOVE, COPY, ROTATE, MIRROR, SCALE, ARRAY e ERASE DEVEM aceitar superfícies, com um grip no centroide que só move; OFFSET, TRIM, EXTEND, FILLET, CHAMFER, JOIN, BREAK, EXPLODE, as booleanas, o SLICE, o FILLETEDGE e o CHAMFEREDGE DEVEM deixá-las de fora com a mensagem de entidades ignoradas. | US-2 |
| REQ-027-11 | O painel de propriedades DEVE mostrar, para uma superfície, a camada e a cor (editáveis), a área, o número de faces e o centroide (só leitura), e as opções de malha (REQ-027-12). | US-2, US-3 |

### A malha

| ID | Requisito | História |
|----|-----------|----------|
| REQ-027-12 | Cada superfície DEVE ter as suas opções de malha: tamanho (ou o do MESH; sem nenhum, 1/20 da diagonal da caixa), elemento (**Tri**, o padrão, ou **Quad**) e método (**Livre**, o padrão, ou **Estruturado**). Elas DEVEM acompanhar a superfície nas cópias e nas transformações. O comando **MESHSURFACE** DEVE editá-las nas superfícies escolhidas, também no menu e no painel, cada mudança um passo de desfazer. | US-3 |
| REQ-027-13 | As opções de malha dos sólidos (REQ-026-17) DEVEM ganhar o tipo **Surface**: o MESH dá só os elementos das faces do sólido, com o elemento, o método e o tamanho do sólido, e nenhum elemento 3D. Um sólido que não se varre continua de fora (REQ-026-04), e o relatório DEVE sugerir também o tipo Surface. | US-4 |
| REQ-027-14 | O sistema DEVE malhar cada face por uma triangulação de Delaunay restrita no espaço paramétrico dela, com os comprimentos, os ângulos e o tamanho medidos **sobre a superfície** (a métrica da face), e os nós sobre a face dentro da tolerância do desenho. As arestas DEVEM ser divididas pelo comprimento 3D, com os nós sobre a curva da aresta. | US-3 |
| REQ-027-15 | Todo `Tri3` DEVE ter ângulo mínimo, medido em 3D, de pelo menos 20°, exceto os que tocam um canto do contorno de ângulo menor que 60°, um trecho de aresta partilhado com outra face, superfície, sólido ou barra (nós congelados) ou um ponto singular (REQ-027-17). | US-3 |
| REQ-027-16 | O tamanho local NÃO DEVE passar de R·π/8, sendo R o menor raio de curvatura principal da face ali, nem da metade da distância entre arestas que não se tocam; o crescimento entre vizinhos DEVE ficar limitado à razão de 1,3 (como no REQ-022-06). | US-3 |
| REQ-027-17 | Nas faces periódicas (cilindro, cone, esfera, toro, revolução), a costura NÃO DEVE aparecer na malha: os nós dos dois lados dela são os mesmos. Num polo ou num vértice de cone, DEVE haver um só nó, sem elemento de aresta nula. | US-3 |
| REQ-027-18 | Com o elemento **Quad**, O sistema DEVE juntar os triângulos em `Quad4` e dividir tudo em quadriláteros como no REQ-022-08, com os nós novos sobre a face, e suavizar sem piorar nenhum elemento, como no REQ-022-09, com os nós presos à face. Os `Quad4` DEVEM ter os ângulos entre 10° e 170°, medidos em 3D. | US-3 |
| REQ-027-19 | Com o método **Estruturado**, uma face de quatro lados (ou três) DEVE ser malhada pela interpolação transfinita no espaço paramétrico, com as divisões como na 021 e os nós sobre a face; SE a face não puder ser estruturada (mais lados, furos, elemento invertido), ENTÃO O sistema DEVE malhá-la como Livre e dizer o motivo no relatório. | US-3 |
| REQ-027-20 | Todo elemento DEVE ter a normal do mesmo lado da normal da face, e jacobiano positivo nessa orientação (023). SE uma face não puder ser malhada (elemento invertido, parametrização degenerada), ENTÃO O sistema DEVE deixar a superfície (ou o sólido) de fora, malhar os demais e dizer qual face e por quê (REQ-G-10). | US-3, US-6 |
| REQ-027-21 | A geração DEVE mostrar o progresso e aceitar o cancelamento pelo Esc, mantendo a malha anterior (REQ-G-05, REQ-G-10); o resultado DEVE ser o mesmo com qualquer número de threads. | US-3 |

### Ligações

| ID | Requisito | História |
|----|-----------|----------|
| REQ-027-22 | As faces de uma superfície ou da pele de um sólido, e as superfícies e peles diferentes, que partilham uma aresta DEVEM partilhar os nós dela: a aresta comum é dividida uma vez e usada por todas. QUANDO uma aresta coincidir só com parte de outra, a maior DEVE ser dividida nas pontas da menor e os trechos comuns partilhados. | US-5 |
| REQ-027-23 | As barras e os pontos sobre uma aresta de superfície DEVEM partilhar os nós dela; as barras e os pontos que estão sobre uma face (dentro da tolerância, em todo o comprimento) DEVEM entrar como restrições da triangulação, cada barra uma sequência de arestas da malha com os seus elementos de barra nos mesmos nós, como nos REQ-022-12 e 13. Uma barra que só cruza a face DEVE ser avisada como solta dela. | US-5 |
| REQ-027-24 | QUANDO uma superfície (ou face de pele) coincidir com uma face inteira de um sólido varrido (026), ela DEVE usar a malha dessa face: os mesmos nós e elementos `Tri3`/`Quad4` sobre as faces dos elementos 3D. QUANDO uma aresta dela coincidir com uma aresta de um sólido varrido, DEVE partilhar os nós dela, com as divisões propagadas como no REQ-026-14. Um contato parcial com um sólido DEVE ser avisado como solto, sem recusar a malha. | US-5 |
| REQ-027-25 | SE duas superfícies se cruzarem fora das arestas, ou se sobrepuserem, ENTÃO O sistema DEVE malhá-las sem ligação ali e avisar quais e onde. | US-5, US-6 |

### Relatório, análise e qualidade

| ID | Requisito | História |
|----|-----------|----------|
| REQ-027-26 | O relatório do MESH DEVE dizer, por superfície e por sólido de tipo Surface, o método usado, os elementos por tipo, o menor ângulo e a pior qualidade; as faces Estruturadas que caíram para Livre; os itens deixados de fora e os avisos de ligação, com o motivo. | US-6 |
| REQ-027-27 | O modo By Quality, o destaque e o painel Mesh Quality (023) DEVEM valer para os `Tri3` e `Quad4` fora de um plano, com as medidas feitas em 3D. | US-6 |
| REQ-027-28 | Os elementos de superfície NÃO DEVEM entrar em nenhuma análise nesta feature (as cascas são da 035): a análise DEVE ignorá-los com um aviso, e as atribuições do modelo a superfícies DEVEM ser recusadas com um aviso, como no REQ-019b-24. Um sólido de tipo Surface DEVE ser tratado como sólido sem malha (REQ-026-24). | US-3 |

### Projeto, módulos e textos

| ID | Requisito | História |
|----|-----------|----------|
| REQ-027-29 | O projeto DEVE passar à versão 11, com as superfícies (topologia e geometria exatas, camada, cor e opções de malha) e o tipo Surface dos sólidos; os projetos anteriores DEVEM abrir sem mudança. | US-7 |
| REQ-027-30 | A malha DEVE ter um grupo de superfície por superfície e por sólido de tipo Surface, também no `.vtu`. | US-7 |
| REQ-027-31 | A superfície, os comandos e o reconhecimento da geometria DEVEM ficar no `geom` (o OpenCASCADE só ali, fora dos headers públicos); o `mesher` DEVE malhar as faces sem conhecer o OpenCASCADE, como na ADR 0025. Nenhum dos dois com Qt. | — |
| REQ-027-32 | Os comandos novos DEVEM estar nos menus (Draw ▸ Surfaces com Planar, Edge Surface e Extract Faces; Mesh com Surface Options) e na linha de comando; os textos novos em `tr()` com a tradução pt_BR. | US-2, US-3 |

## 4. Requisitos não funcionais

| ID | Requisito | Como medir |
|----|-----------|------------|
| NFR-027-01 | Uma face B-spline de 1 milhão de `Tri3` DEVE ser malhada em até 10 s, a mesma toda de `Quad4` em até 12 s, e 1000 superfícies ligadas somando 1 milhão de `Tri3` em até 10 s (Release, 8 núcleos ou mais, o melhor de três). | `bench_surface` |
| NFR-027-02 | A área da malha DEVE tender à da superfície com o quadrado do tamanho, e a distância do centro de cada elemento à superfície, ficar abaixo de 1/8 do tamanho local, num cilindro, numa esfera, num toro e numa B-spline. | Testes de `mesher` |
| NFR-027-03 | Testes de conformidade (toda aresta interna em exatamente dois elementos, a borda igual à divisão das arestas, as arestas comuns iguais dos dois lados, nenhum nó solto nem repetido), de qualidade (REQ-027-15, 18, 20) e de casos degenerados (polos, costuras, cone, faces estreitas, parametrização muito esticada, furo encostado na costura, faces minúsculas), com semente fixa. | Testes de `mesher` |
| NFR-027-04 | As bordas da superfície do EDGESURF DEVEM ficar sobre as quatro curvas dentro da tolerância do desenho. | Testes de `geom` |
| NFR-027-05 | O viewport DEVE manter ≥ 30 FPS com 1 milhão de elementos de superfície e com 1000 superfícies sombreadas (REQ-G-20). | Roteiro manual |
| NFR-027-06 | A cobertura de linhas de `mesher` DEVE seguir em pelo menos 80%. | CI |

## 5. Critérios de aceite

- [ ] **AC-1** (REQ-027-01 a 07, NFR-027-04) Testes de `geom`: EXTRUDE e
  REVOLVE de uma reta, de um arco, de uma polilinha e de uma spline abertas e
  de um círculo com Mode Surface; EDGESURF de quatro curvas 3D e as recusas;
  PLANESURF por cantos e de uma região com furos; EXTRACTFACES de faces
  ligadas e separadas; um STEP com cascas abertas importado e exportado.
- [ ] **AC-2** (REQ-027-08 a 11) Testes de `geom`, `render` e `app`: o
  desenho, a escolha, os snaps, as transformações, as entidades ignoradas e
  o painel.
- [ ] **AC-3** (REQ-027-12 a 21, NFR-027-02, 03) Testes da malha: plano,
  cilindro, cone, esfera, toro, revolução e B-spline, com furos, livre e
  estruturada, `Tri3` e `Quad4`; o tamanho pela curvatura; costuras e polos;
  a pele de um sólido; a face que não se malha; cancelamento; 1 e várias
  threads iguais.
- [ ] **AC-4** (REQ-027-22 a 25) Testes: um tanque de superfícies ligadas
  pelas arestas, com uma aresta que encosta em parte de outra; enrijecedores
  como barras sobre a borda e dentro de uma face; uma superfície sobre a face
  de um bloco varrido e outra encostada numa aresta dele; o cruzamento e o
  contato parcial avisados.
- [ ] **AC-5** (REQ-027-26 a 28) Testes do `mesher`, do `setup` e do `app`:
  o relatório, a qualidade em 3D, a análise que ignora as superfícies e a
  atribuição recusada.
- [ ] **AC-6** (REQ-027-29, 30) Testes de `io`: ida e volta; um projeto da
  versão 10 abre; os grupos no `.vtu`.
- [ ] **AC-7** (REQ-027-31, 32) Os módulos sem Qt (`geom`, `mesher`) e o
  `mesher` sem OpenCASCADE; o teste das traduções.
- [ ] **AC-8** (NFR-027-01) O benchmark com o número em `tasks.md`.
- [ ] **AC-9** (NFR-027-05) Roteiro manual: importar um STEP de chapas,
  desenhar um tanque por REVOLVE de uma polilinha aberta com um bocal por
  EDGESURF, pôr enrijecedores, malhar em `Tri` e em `Quad`, ver a qualidade,
  salvar e reabrir, exportar; os 30 FPS.

## 6. Fora de escopo

- Cascas e qualquer cálculo com os elementos de superfície (035); a
  compatibilização de graus de liberdade entre barra, casca e sólido (036).
- Tetraedros a partir da pele (037); elementos quadráticos (028, 029).
- LOFT, SWEEP ao longo de um caminho, superfícies de rede, offset, espessura
  (THICKEN), aparar ou unir superfícies, booleanas e SLICE com superfícies,
  transformar superfícies em sólido.
- Superfícies fechadas como entidade (uma casca fechada é um sólido).
- Juntar faces pequenas numa face virtual; malha anisotrópica.
- As entidades SURFACE, 3DFACE e MESH do DXF (continuam de fora, 020).

## 7. Requisitos globais relacionados

REQ-G-05, REQ-G-07, REQ-G-07a, REQ-G-08, REQ-G-09, REQ-G-10, REQ-G-20.

## 8. Questões em aberto

- [x] **Aresta de uma superfície sobre a face de outra** (uma nervura em T
  sobre o costado). Proposta: fica de fora nesta feature, avisada como solta
  pelo REQ-027-25; a ligação no meio de uma face é da 036. Incluí-la aqui
  pede projetar a aresta no espaço paramétrico da outra face, como as barras
  do REQ-027-23, e é a forma mais comum de enrijecer uma casca.
- [x] **Uma superfície de várias faces** (REQ-027-01). Proposta: sim, como
  uma casca aberta, para que uma polilinha extrudada ou uma casca importada
  seja uma entidade só; a outra opção, uma face por entidade, faria muitas
  entidades num STEP.
- [x] **Nome do comando de copiar faces.** Proposta: EXTRACTFACES (no AutoCAD
  a cópia de faces fica dentro do SOLIDEDIT).

As três propostas foram aprovadas pelo mantenedor em 2026-12-21.
