# Requisitos — 021 mesh-structured-2d

Status: aprovado · Data: 2026-12-17

## 1. Contexto e objetivo

A 019 criou as regiões (faces planas com laços, em qualquer plano) e a 009
e a 016 malham as linhas e as curvas do desenho em barras. As regiões ainda
ficam de fora do MESH, com um aviso (REQ-019-28).

Esta feature dá o primeiro gerador de malha 2D do `mesher`: a malha
**estruturada por interpolação transfinita** das regiões sem furos, em
quadriláteros `Quad4` ou triângulos `Tri3`. Os quatro cantos de cada
região são achados sozinhos e podem ser escolhidos pelo usuário. As
divisões vêm do tamanho do MESH ou da região, e são casadas entre as
regiões vizinhas e com as barras nas bordas, para que tudo forme uma malha
conforme só. As opções de cada região ficam no projeto.

A malha não estruturada (regiões com furos, Delaunay) é da 022; as
métricas de qualidade, da 023; os elementos de elasticidade 2D e as
atribuições às regiões, da 024.

## 2. Histórias de usuário

- **US-1** Como engenheiro, quero malhar uma chapa desenhada como região
  (retângulo, trapézio, setor de anel, peça com bordas curvas) em
  quadriláteros ou triângulos regulares, digitando MESH.
- **US-2** Como engenheiro, quero que os cantos da malha sejam achados
  sozinhos e, quando o palpite não servir (um círculo, uma borda com muitos
  vértices), escolher eu mesmo os três ou quatro cantos.
- **US-3** Como engenheiro, quero controlar a densidade: o tamanho do MESH
  para tudo e, numa região, o número de divisões em cada direção.
- **US-4** Como engenheiro, quero que regiões vizinhas e as barras nas
  bordas delas fiquem ligadas nos mesmos nós, sem ter que acertar as
  divisões à mão.
- **US-5** Como engenheiro, quero salvar o projeto e reabri-lo com as
  opções de malha de cada região.
- **US-6** Como desenvolvedor da 024, quero saber de que região veio cada
  elemento e em que borda fica cada nó, para atribuir espessura, material,
  apoios e cargas às regiões e às suas bordas.

## 3. Requisitos funcionais (EARS)

### Regiões aceitas e cantos

| ID | Requisito | História |
|----|-----------|----------|
| REQ-021-01 | O sistema DEVE gerar a malha estruturada de toda região sem furos (um laço só) cujas bordas formem três ou quatro **lados**: os trechos do laço entre dois **cantos** consecutivos. Cada lado pode ter várias arestas (retas, arcos, elipses, splines, trechos de polilinha). | US-1 |
| REQ-021-02 | QUANDO uma região não tiver cantos escolhidos pelo usuário, O sistema DEVE tomar como cantos os vértices do laço onde a direção da borda vira 30° ou mais (o ângulo entre as tangentes de chegada e de saída). Com exatamente três ou quatro desses vértices, eles são os cantos. | US-2 |
| REQ-021-03 | O sistema DEVE permitir escolher os cantos de uma região: três ou quatro pontos sobre o laço externo, em qualquer lugar dele (não só nos vértices; um ponto no meio de uma aresta a divide para a malha, sem mudar o desenho). Os cantos escolhidos valem no lugar dos automáticos até serem apagados. | US-2 |
| REQ-021-04 | SE uma região tiver furos, ou SE não tiver três nem quatro cantos (automáticos ou escolhidos), ENTÃO O sistema DEVE deixá-la fora da malha e dizer o motivo no relatório, com a região; as demais entidades seguem para a malha. | US-2 |

### Divisões e conformidade

| ID | Requisito | História |
|----|-----------|----------|
| REQ-021-05 | Numa região de quatro lados, os lados opostos DEVEM ter o mesmo número de divisões: um número por **direção** (lados 1 e 3; lados 2 e 4, a partir do primeiro canto). Numa região de três lados, os dois lados que se encontram no canto que colapsa DEVEM ter o mesmo número; o terceiro tem o seu. | US-3 |
| REQ-021-06 | Sem divisões próprias, cada direção DEVE receber n = max(1, ⌈L/h − tol⌉) divisões, com h o tamanho do MESH e L o maior comprimento dos lados daquela direção (o mesmo arredondamento do REQ-009-06). Sem tamanho no MESH (Enter no pedido), cada direção tem uma divisão, como o padrão de um elemento por trecho das barras. | US-3 |
| REQ-021-07 | O sistema DEVE permitir dar a uma região as divisões de cada direção (inteiros ≥ 1), que valem no lugar das do tamanho. | US-3 |
| REQ-021-08 | Os nós de um lado DEVEM ficar sobre a borda da região, distribuídos de modo uniforme pelo comprimento ao longo do lado (medido nas curvas). Os cantos DEVEM ser nós. | US-1 |
| REQ-021-09 | QUANDO duas regiões tiverem um lado inteiro em comum (as mesmas arestas, a menos da tolerância do desenho), O sistema DEVE usar o mesmo número de divisões nos dois e os mesmos nós. As divisões DEVEM se propagar pelas cadeias de lados ligados (lado oposto, lado comum, lado oposto...), com o maior número da cadeia. | US-4 |
| REQ-021-10 | SE uma cadeia do REQ-021-09 tiver divisões próprias diferentes em regiões diferentes, ou SE duas regiões tocarem uma na outra só em parte de um lado (os nós não casariam), ENTÃO O sistema DEVE recusar a malha e listar as regiões e o lado em conflito, mantendo a malha anterior (REQ-G-10). | US-4 |
| REQ-021-11 | QUANDO uma linha, polilinha ou curva do desenho correr sobre a borda de uma região malhada, O sistema DEVE dividi-la nos nós da região naquele trecho, e as barras e a região DEVEM usar os mesmos nós. Uma barra que termina sobre a borda DEVE ter a ponta num nó da região: o nó mais próximo é movido para ela quando estiver a menos de meio elemento, senão a malha é recusada com a barra e a região. | US-4 |
| REQ-021-12 | QUANDO uma linha ou um ponto ficar no interior de uma região malhada, O sistema DEVE malhá-los como na 009, sem ligação com a região, e avisar no relatório que não estão ligados. | US-4 |

### Geração e elementos

| ID | Requisito | História |
|----|-----------|----------|
| REQ-021-13 | O sistema DEVE posicionar os nós do interior pela interpolação transfinita (Coons) dos quatro lados, no plano da região. Numa região de três lados, o canto oposto ao terceiro lado é um lado de comprimento zero (o nó dele é um só). | US-1 |
| REQ-021-14 | Cada região DEVE ter um tipo de elemento: `Quad4` (o padrão) ou `Tri3`, este pela divisão de cada quadrilátero na diagonal mais curta. Numa região de três lados com `Quad4`, a fileira do canto que colapsa DEVE ser de `Tri3`. | US-1 |
| REQ-021-15 | Os elementos DEVEM ter a orientação da normal da região (nós no sentido anti-horário em torno dela). SE algum elemento ficar invertido ou com área menor que a tolerância (uma região muito côncava para a interpolação), ENTÃO O sistema DEVE recusar aquela região, com o motivo e a região no relatório, e malhar as demais. | US-1 |
| REQ-021-16 | O resultado DEVE ser determinístico (os mesmos nós e elementos, na mesma ordem, em qualquer número de threads) e DEVE trazer, além da malha: um grupo por região (`entity <id>`, como no REQ-009-09); para cada elemento, a região de origem; para cada nó de borda, a região, o lado e as entidades de borda por onde passa. | US-6 |
| REQ-021-17 | O relatório DEVE trazer: o número de nós e de elementos por tipo; para cada região malhada, as divisões de cada direção e se os cantos foram automáticos ou escolhidos; as regiões deixadas de fora com o motivo (REQ-021-04, 15); as divisões ajustadas pela propagação do REQ-021-09; as barras e os pontos não ligados (REQ-021-12). | US-3 |
| REQ-021-18 | O gerador DEVE ficar em `mesher` (`TransfiniteMesher`), sem Qt, e DEVE se juntar ao `LineMesher` numa malha só, com os nós comuns fundidos. A geração DEVE aceitar progresso e cancelamento. | US-6 |

### Interface

| ID | Requisito | História |
|----|-----------|----------|
| REQ-021-19 | O comando MESH DEVE passar a incluir as regiões, com o mesmo pedido de tamanho (REQ-009-12), e mostrar a malha (os quadriláteros e os triângulos com as arestas) no viewport junto com o desenho. O aviso do REQ-019-28 sobre as regiões no MESH deixa de existir; o das atribuições fica até a 024. | US-1 |
| REQ-021-20 | QUANDO o usuário digitar `MESHREGION` (atalho `MR`), O sistema DEVE pedir as regiões e oferecer as opções: `Corners` (escolher três ou quatro pontos sobre o laço, com os snaps, ou `Auto` para voltar aos automáticos), `Divisions` (as duas direções, ou `Auto`) e `Type` (`Quad` ou `Tri`). Cada mudança DEVE entrar no desfazer. | US-2, US-3 |
| REQ-021-21 | ENQUANTO uma região estiver selecionada, O sistema DEVE mostrar no painel de propriedades as opções de malha (cantos automáticos ou escolhidos, as divisões e o tipo) e permitir mudar as divisões e o tipo ali, também com o desfazer. | US-3 |
| REQ-021-22 | ENQUANTO o comando MESHREGION estiver pedindo os cantos, O sistema DEVE marcar no viewport os cantos atuais da região (automáticos ou escolhidos). | US-2 |
| REQ-021-23 | Mudar as opções de malha de uma região DEVE deixar a malha desatualizada (REQ-009-15). As opções DEVEM seguir a região nas edições que a mantêm (MOVE, ROTATE, MIRROR, SCALE, cópias com COPY e ARRAY, os grips) e ser apagadas quando a região for recriada por uma booleana ou explodida. Cantos que deixarem de cair sobre o laço DEVEM ser descartados, voltando aos automáticos, com aviso no console. | US-2 |
| REQ-021-24 | Os textos novos (comando, pedidos, opções, mensagens e relatório) DEVEM passar por `tr()`, com a tradução pt_BR. | US-1 |

### Projeto

| ID | Requisito | História |
|----|-----------|----------|
| REQ-021-25 | O arquivo de projeto DEVE ir à versão 6, com as opções de malha de cada região (cantos escolhidos, divisões, tipo). A migração da versão 5 DEVE dar as regiões sem opções (cantos automáticos, divisões do tamanho, `Quad4`). | US-5 |

## 4. Requisitos não funcionais

| ID | Requisito | Como medir |
|----|-----------|------------|
| NFR-021-01 | Gerar 1 milhão de `Quad4` (uma região de 1000 × 1000 divisões, ou 1000 regiões de 32 × 32 com lados comuns) em até 2 s em Release, e a cena da malha no viewport a ≥ 30 FPS (constituição §3.4). | `bench_transfinite`, o melhor de três; roteiro manual para os FPS |
| NFR-021-02 | A malha de um retângulo, de um paralelogramo e de um setor de anel DEVE dar os nós exatos (a 1e-12 relativo) da grade analítica. | Testes de `mesher` |
| NFR-021-03 | A cobertura de linhas de `mesher` DEVE seguir em pelo menos 80%. | Job de cobertura no CI |
| NFR-021-04 | Os geradores passam por testes de conformidade (toda aresta interna de elemento partilhada por exatamente dois elementos; nenhum nó solto), de qualidade mínima (nenhum elemento invertido) e de casos degenerados (lados de comprimento quase zero, cantos quase colineares, região de três lados), como manda a constituição §7.4. | Testes de `mesher` |

## 5. Critérios de aceite

- [ ] **AC-1** (REQ-021-01, 02, 05, 06, 08, 13, 14, NFR-021-02) Testes de
  `mesher`: retângulo, paralelogramo, trapézio, setor de anel e uma peça
  com um lado em spline, em `Quad4` e `Tri3`, com os nós analíticos onde
  houver; uma região de três lados em `Quad4` com a fileira de `Tri3`.
- [ ] **AC-2** (REQ-021-03, 04, 15) Testes: um círculo e uma polilinha com
  seis cantos recusados sem cantos escolhidos e malhados com eles; uma
  região com furo recusada; uma região muito côncava recusada pela
  inversão, com as demais malhadas.
- [ ] **AC-3** (REQ-021-09, 10, 11, 12, NFR-021-04) Testes: uma faixa de
  regiões em L com lados comuns e as divisões propagadas; um conflito de
  divisões próprias e um toque parcial recusados; uma viga sobre a borda
  de uma chapa com os nós comuns; uma barra no interior avisada; a
  conformidade de cada malha.
- [ ] **AC-4** (REQ-021-16, 17, 18) Testes: o mapa das origens e o
  relatório; o mesmo resultado com 1 e com várias threads; o cancelamento.
- [ ] **AC-5** (REQ-021-19 a 24) Testes do `app`: o MESH com regiões e
  linhas; o MESHREGION com cada opção, desfazer e refazer; o painel de
  propriedades; as opções seguindo MOVE e COPY e apagadas por uma
  booleana; os textos traduzidos.
- [ ] **AC-6** (REQ-021-25) Testes de `io`: ida e volta das opções; a
  migração da versão 5.
- [ ] **AC-7** (NFR-021-01) Benchmark dentro do limite, com o número em
  `tasks.md`.
- [ ] **AC-8** (REQ-021-19 a 22, NFR-021-01) Roteiro manual: malhar uma
  chapa com furo dividida em quatro regiões, uma viga na borda; escolher os
  cantos de um disco; os 30 FPS com 1 milhão de `Quad4`.

## 6. Fora de escopo

- Regiões com furos e malha não estruturada (022); a recombinação em
  quadriláteros (022).
- Métricas de qualidade, destaque de elementos ruins e suavização
  (Laplace, Winslow) da malha (023).
- Elementos quadráticos (`Quad8`, `Quad9`, `Tri6`): a elevação de ordem
  fica para a v0.6.
- Graduação (progressão geométrica) das divisões de uma região.
- Atribuições às regiões (espessura, material, estado plano) e a análise
  2D (024).
- Malha de faces de sólidos e de superfícies curvas (027).

## 7. Requisitos globais relacionados

REQ-G-05, REQ-G-06, REQ-G-08, REQ-G-10, REQ-G-20, REQ-G-23.

## 8. Questões em aberto

Nenhuma. Decididas pelo mantenedor em 2026-12-17: cantos automáticos com a
escolha manual; `Quad4` e `Tri3` lineares; tamanho do MESH com divisões
por região, casadas entre vizinhas e com as barras; opções salvas no
projeto (versão 6).
