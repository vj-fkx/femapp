# Tarefas — 013 frame-postprocessing

Status: em andamento
Design: [design.md](design.md) · Requisitos: [requirements.md](requirements.md)

Regras:
- Uma tarefa = uma mudança pequena, compilável e testável.
- Testes vêm antes ou junto da implementação que verificam.
- `[P]` marca tarefas que podem ser feitas em paralelo com a anterior.
- `[M]` marca tarefas que dependem de ação do mantenedor.
- Marque `[x]` somente com build e testes passando.
- Os IDs abaixo omitem o prefixo: `01` significa `REQ-013-01`; `N01`
  significa `NFR-013-01`.
- Em toda tarefa, as suítes da 001 a 012 continuam passando.
- Textos da interface em inglês, por `tr()`.
- Antes de cada push: o g++ 13 com `-Wall -Wextra -Wpedantic -Werror` e
  `-O2` nos arquivos alterados **e nos arquivos gerados pelo moc** das
  classes com sinais alterados, e o clang-tidy (aprendido na 012: o
  clang-tidy 19 do Linux é mais estrito com `optional`; acesse por uma
  referência local ou por ponteiro).

## Fase 1 — `core`

- [x] **T01** Eixos e rotações por amostra (design §5.1):
  - testes primeiro: com `frames`, os eixos de cada amostra são os de
    `placementAt` e a rotação, `axes · at().rotation`, em 1e−12, numa viga
    reta, num arco e numa `Line3`; nas estações de nó e nas treliças, os
    eixos da barra e a rotação nodal; sem `frames`, os vetores ficam vazios;
  - depois `SampleOptions::frames`, `ShapeSamples::axes` e `rotations`.
  Arquivos: `result_sampling.hpp/.cpp`, `test_result_sampling.cpp`.
  Cobre: 02, 09.
  *Feito:* o laço de cada barra virou `fillBar`. As treliças têm os eixos da
  corda (`chordAxes`, público: x ao longo dela, z para cima quando ela não
  é vertical).
- [x] **T02** [P] A direção dos diagramas: `diagramAxis` (Vy, N, T → +y;
  Vz → +z; Mz → −y; My → +z), com o teste do lado tracionado
  (σ = −Mz y/Iz, σ = My z/Iy). Arquivos: `result_sampling.hpp/.cpp`,
  `test_result_sampling.cpp`. Cobre: 02.
  *Feito:* o teste confere o lado tracionado com o `normalStress` do
  `core`: um momento positivo desenhado para o seu lado estica as fibras
  dali.
- [x] **T03** Os extremos dentro da barra (design §5.2):
  - testes primeiro (`test_bar_extremes.cpp`):
    - biapoiada com q: Mz máximo qL²/8 em L/2 (1e−9 no valor, 1e−6·L na
      posição), nenhum extremo interno de Vy (linear) (AC-1);
    - carga concentrada a 0,3 L: o extremo de Mz na carga, nenhum outro
      (AC-2);
    - engastada-apoiada com q: 9qL²/128 em 5L/8 do engaste, entre as
      amostras (AC-3);
    - uma barra da segunda ordem e uma com fundação elástica: o extremo
      bate com uma varredura fina em 1e−9;
    - o mesmo resultado com 1 thread e com todas;
  - depois `BarExtreme` e `barExtremes` (intervalos entre estações
    separados nas cargas, 8 pontos internos, seção áurea).
  Arquivos: `result_sampling.hpp/.cpp`, `tests/unit/core/test_bar_extremes.cpp`,
  `tests/CMakeLists.txt`. Cobre: 05.
  *Feito, com uma mudança no algoritmo:* as 8 avaliações por intervalo e a
  seção áurea custariam cerca de 1,6·10⁷ chamadas ao `core` no pórtico de
  10⁵ barras. O extremo parte da melhor amostra de `field` (os valores
  que o diagrama já tem) e é refinado pelo método de Brent (parábolas,
  com recurso à seção áurea) entre as amostras vizinhas, sem atravessar
  uma carga concentrada; num esforço quadrático, a parábola acerta em um
  passo. Por isso `barExtremes` recebe também o `FieldSamples` (design §4
  anotado). Uma quina numa carga é o extremo na própria estação. Custo
  medido: numa viga exata da segunda ordem, cada `at()` custa caro (em
  Debug, cerca de 15 ms), um risco para o benchmark da T15 com
  resultados de segunda ordem.
- [x] **T04** A geometria do modelo sem análise (design §4):
  - testes primeiro (`test_bar_geometry.cpp`): para vigas retas com
    excentricidade, arcos, `Line3` e treliças, `geometryOf(model)` dá as
    mesmas posições e eixos (`placementAt`) que a análise do mesmo modelo,
    em 1e−12; os nomes das seções por elemento; os deslocamentos zero;
  - depois `ModelGeometry` e `geometryOf` (a partir de `detail::beamSetup`
    e do que a análise já faz para montar cada `BeamResult`).
  Arquivos: `core/include/fem/core/bar_geometry.hpp`, `bar_geometry.cpp`,
  `core/CMakeLists.txt`, `tests/unit/core/test_bar_geometry.cpp`.
  Cobre: 07, 08.
  *Feito:* cada viga é um `BeamResult` com a origem, os eixos, o arco
  (marcado exato, com o estado das pontas zero do tamanho que o elemento
  exato lê) ou a curva `Line3` (com os valores nodais zero), e sem
  deslocamentos; as treliças têm `axialForce` 0; os elementos sem
  atribuição ou cuja montagem falha ficam de fora. A primeira versão
  esquecia o tamanho do estado das pontas no arco: uma asserção do Eigen
  abriu a janela de erro do Debug do Windows na tela do mantenedor.

## Fase 2 — `render` e contornos, sem GPU

- [x] **T05** A cena do diagrama (design §5.3):
  - testes primeiro: as ordenadas dos vértices são valor × direção nas
    estações (AC-1); o salto numa carga concentrada (dois valores no mesmo
    ponto) (AC-2); num pórtico 3D com ângulo de rotação de 30°, o plano
    girado com a barra, e numa barra curva, o plano ao longo dela (AC-4);
    `diagramAutoScale` = 8% da maior dimensão; bytes por vértice;
  - depois `DiagramScene`, `buildDiagramScene` e `diagramAutoScale`.
  Arquivos: `render/include/fem/render/diagram_scene.hpp`, `.cpp`,
  `tests/unit/render/test_diagram_scene.cpp`. Cobre: 02, 03, 04.
  *Feito:* dois vértices por amostra (no eixo e na ponta), as faixas por
  índices e o contorno ao longo das pontas, fechado nas pontas da barra;
  entre os dois lados de uma carga a faixa é plana e o contorno faz o
  degrau. Num arco horizontal o y local fica vertical (008b): My, ao
  longo de z, gira com o anel, e Vy não.
- [x] **T06** [P] O contorno nos eixos principais (design §5.4):
  - testes primeiro (`test_section_outlines.cpp`): retângulo com ângulo
    principal 0, cantoneira (ângulo principal ≠ 0), perfil I, tubo
    (anel e furo), polígono com furo, seção genérica (quadrado de área A,
    `generic`) (AC-5);
  - depois `sectionOutline`.
  Arquivos: `app/section_outlines.hpp/.cpp`,
  `tests/unit/app/test_section_outlines.cpp`, `tests/CMakeLists.txt`.
  Cobre: 08.
  *Feito:* o tipo `SectionOutline` ficou em
  `render/include/fem/render/section_outline.hpp` (a T07 o usa), e o `app`
  ganhou também `toPrincipal`, o inverso de `toDrawing`. O teste confere,
  por integrais de polígono sobre o próprio contorno, que a área é a do
  `core` e que o centróide e o produto de inércia se anulam nos eixos
  principais, em todas as formas, a cantoneira inclinada incluída.
- [x] **T07** A cena da seção extrudada (design §5.5):
  - testes primeiro (`test_section_scene.cpp`):
    - um retângulo b × h numa barra girada 30°: os vértices em 1e−6
      (float) nas posições esperadas (AC-5);
    - numa barra curva, os anéis seguem o arco;
    - tampas nos contornos sem furo, nenhuma nos com furo;
    - o orçamento: simplificado (anéis de 16 pontos, barras retas com 2
      estações) e, abaixo dele, `Lines` (AC-7);
    - `sectionValues` por vértice; bytes por vértice;
  - depois `SectionOutline`, `SectionScene`, `buildSectionScene`,
    `sectionValues` e o ear clipping das tampas.
  Arquivos: `render/include/fem/render/section_scene.hpp`, `.cpp`,
  `tests/unit/render/test_section_scene.cpp`. Cobre: 08, 10.
  *Feito:* cada ponto do anel vira dois vértices por estação, um por aresta
  vizinha, com a normal da aresta (faces planas, quinas nítidas): cerca de
  um vértice de 60 B por triângulo, mais o valor (4 B). Só as estações
  flexíveis são extrudadas; uma treliça usa as pontas. As tampas são
  feitas por ear clipping (`triangulate`, público), só em contornos sem
  furo. Uma barra é reta quando os eixos não mudam ao longo dela.

## Fase 3 — `render` na GPU e no viewport

- [x] **T08** A camada do diagrama: `DiagramLayer`, `diagram.vert/.frag`
  (ponta × escala × valor × direção; duas cores translúcidas, contorno
  opaco; sem escrever profundidade), no `SceneRenderer`; teste de fumaça
  no backend `Null`, e a escala sem reenviar a geometria (contadores).
  Arquivos: `diagram_layer.hpp/.cpp`, `shaders/diagram.*`,
  `scene_renderer.*`, `render/CMakeLists.txt`, `test_scene_renderer.cpp`.
  Cobre: 04, 06, N03.
  *Feito:* `DiagramDisplay` (escala e rótulos) em `result_display.hpp` e o
  `DiagramFrame` no `FrameParams`; o diagrama é desenhado depois das barras
  e do desenho, antes dos símbolos, com dois blocos de uniformes (o
  preenchimento e o contorno). O backend `Null` grava os quadros; as
  cores na tela ficam para o roteiro T16.
- [x] **T09** A camada da seção: `SectionLayer`, `section.vert/.frag`
  (centro + r + escala · (deslocamento + rotação × r); sombreado dos dois
  lados; cor pela textura da 012 ou a cor 1D), no `SceneRenderer`; teste de
  fumaça no backend `Null`; escala, grandeza e faixas sem reenviar a
  geometria (AC-6). Arquivos: `section_layer.hpp/.cpp`,
  `shaders/section.*`, `scene_renderer.*`, `test_scene_renderer.cpp`.
  Cobre: 08, 09, N03.
  *Feito:* o `SectionFrame` no `FrameParams` (a cena, os valores, as opções
  da 012 e a escala do quadro, 0 no modelo); a luz é a das faces da 004,
  com a normal de cada vértice; a seção é desenhada antes do desenho e
  dos símbolos, com teste de profundidade. O g++ 13 deu um falso
  `-Warray-bounds` ao atribuir uma lista a um `std::vector<bool>` no
  teste: trocado por `assign`.
- [x] **T10** O viewport e os rótulos:
  - `setDiagramScene`, `setDiagramDisplay`, `setSectionScene`,
    `setSectionValues`, `setSectionsShown`;
  - `ResultLabel::Kind::Diagram` com a escala do diagrama na sobreposição
    e a prioridade depois das reações (teste da disposição);
  - testes com o backend `Null` dos passes ligados e desligados.
  Arquivos: `viewport.hpp/.cpp`, `result_display.hpp/.cpp`,
  `result_overlay.*`, `test_result_overlay.cpp`. Cobre: 05, 07.
  *Feito:* o diagrama vai com o resultado mostrado; as seções movem-se e
  colorem-se com ele, e sem ele são o modelo, sem cor. `placeLabels` ganhou
  o fator do diagrama (1 por padrão). Ocultar as seções guarda os buffers
  (`SectionFrame::shown`): mostrar de novo não reenvia nada; trocar entre
  resultado e modelo reenvia só os valores. Testes no `Null` pelo
  `SceneRenderer` (o `Viewport` não tem teste próprio).

## Fase 4 — App

- [x] **T11** As opções e os rótulos do diagrama:
  - `ResultDisplaySettings`: o esforço do diagrama, a escala (Auto, User)
    e os rótulos;
  - `diagramAnnotations`: pontas e extremos com a unidade do documento e
    "x = …" e as pontas da barra em `ResultLabel::bar`; nenhum diagrama
    na flambagem;
  - `placeLabels` omite o rótulo de diagrama cuja barra tem menos de
    `kMinDiagramBarPx` (40 px) na tela (mudança aprovada no design §5.6);
  - testes com o pórtico 2×2 (valores, unidades, extremos do
    `barExtremes`) e da disposição com barra curta e longa.
  Arquivos: `result_display_settings.*`, `test_result_display.cpp`,
  `result_display.hpp/.cpp`, `test_result_overlay.cpp`.
  Cobre: 01, 05.
  *Feito:* `shownDiagram` (um esforço, nunca na flambagem),
  `diagramDisplayFor` e `diagramAnnotations`: o valor nas pontas de cada
  barra e os extremos de `barExtremes` com "x = …", na ponta da ordenada,
  cada um com as pontas da barra. A posição e os eixos do extremo saem de
  `placementAt`. O teste usa o pórtico 2×2 com uma carga uniforme nas vigas
  do último andar, para haver extremos no vão.
- [x] **T12** O `ResultView` com o diagrama e a seção do resultado:
  - o trabalho da thread pede `frames` quando preciso, faz a
    `DiagramScene`, os extremos e a `SectionScene` (contornos do
    documento, só se a malha do resultado é a do modelo);
  - trocar a escala do diagrama não refaz nada; trocar o esforço refaz só
    o diagrama; trocar a grandeza da 012 refaz só os valores da seção;
  - testes com a interface falsa (`ResultSink` ampliada) e contadores
    (AC-6).
  Arquivos: `result_view.*`, `test_result_view.cpp`. Cobre: 01, 04, 09.
  *Feito:* os trabalhos viraram sinalizadores somados enquanto um roda
  (valores, diagrama, seções, tudo); o primeiro diagrama ou as primeiras
  seções refazem a amostragem, porque ela só tem `frames` quando
  preciso. Os contornos saem de `setup::buildModel` + `geometryOf` sobre
  uma cópia do documento, do desenho e da malha (`SectionSource`), na
  thread. O `ResultSink` ganhou os quatro métodos, já ligados ao
  `Viewport` na janela principal; o `bench_result_view` passou a compilar
  `section_outlines.cpp`.
- [x] **T13** [P] O `ModelSectionView` (a seção do modelo): o `setup::build`
  do caso ativo, `geometryOf`, a amostragem com `frames` e a
  `SectionScene` numa `QThread`, depois de cada mudança do modelo,
  enquanto ligado; o modelo que não monta deixa as seções indisponíveis;
  testes com a interface falsa. Arquivos: `model_section_view.hpp/.cpp`,
  `tests/unit/app/test_model_section_view.cpp`. Cobre: 07, 08, 10.
  *Feito:* renomeado de `SectionView` (o nome já era do desenho da seção
  da 010; mudança aprovada). "Não monta" é `geometryOf` falhar, isto é,
  sem malha: as atribuições inválidas só deixam suas barras de fora. Os
  sinais de uma mudança (documento, pilha de desfazer) viram um trabalho
  só, na volta seguinte do laço de eventos. `barOutlines` foi para
  `section_outlines`, usada também pelo `ResultView`. A troca entre a
  seção do modelo e a do resultado é `setResultShown`, ligada na T14.
- [x] **T14** A interface:
  - a barra de opções: Diagram (None, N, Vy, Vz, T, My, Mz), a escala do
    diagrama e Values, desabilitados na flambagem;
  - View ▸ Show Sections, ligando o `ModelSectionView` ou o `ResultView`;
  - o aviso da barra de status quando a seção vira linhas;
  - teste da barra no `test_app_widgets`.
  Arquivos: `result_display_bar.*`, `main_window.*`,
  `tests/unit/app_widgets/test_result_display_bar.cpp`. Cobre: 01, 07, 10.
  *Feito:* uma terceira linha na barra (Diagram, Scale Auto/User e Values);
  a escala e os valores só se habilitam com um diagrama; na flambagem o
  diagrama fica desabilitado e a escolha é mantida. View ▸ Show Sections
  liga o viewport, o `ModelSectionView` e o `ResultView`; o
  `ResultView::shownChanged` passa a vez entre as seções do modelo e as do
  resultado. O mesmo `ViewportSink` serve aos dois. O aviso aparece na
  barra de status quando uma das duas cenas sai em linhas. O desenho e o
  menu numa janela de verdade ficam para o roteiro T16.
- [x] **T15** O benchmark dos diagramas: `bench_diagrams` com o pórtico do
  `bench_line_mesh` (Release): o diagrama de Mz com os extremos, tempo
  ≤ 2 s e maior intervalo do laço ≤ 100 ms; a seção extrudada do pórtico
  de 10⁴ barras: triângulos e memória. Arquivos:
  `tests/perf/bench_diagrams.cpp`, `tests/CMakeLists.txt`. Cobre: N01, N02.
  *Feito:* medido em Release nesta máquina (pórtico de 102 546 barras,
  929 880 amostras, 47 883 extremos, 419 835 rótulos):
  - o resultado com o diagrama de Mz: 0,76 s, maior intervalo 36,5 ms;
  - outro fator do diagrama: 36 ms na thread da interface;
  - outro esforço (Vy): 0,63 s, maior intervalo 49,1 ms;
  - a seção extrudada de 19 188 barras: 0,26 s, intervalo 11,6 ms,
    684 684 triângulos, 96 MB na GPU, simplificada.
  A primeira medição deu 602 ms de intervalo: os rótulos do diagrama eram
  feitos na thread da interface (508 ms). Mudança aprovada: eles vão com o
  diagrama para a thread (`PreparedResult::diagramLabels`, design §5.7 e
  §6); a troca de unidade refaz o diagrama. Restavam 230 ms, do próprio
  bench: os símbolos do modelo ainda não existiam e eram feitos na
  primeira exibição; o bench os faz antes, como o `bench_result_view` e
  como o app os tem. Os 30 FPS (N01, N02) ficam para o roteiro T16.
- [ ] **T16** [M] Roteiro manual (AC-8, N01, N02): os seis diagramas no
  pórtico 2×2 e num pórtico 3D, com os rótulos; a seção extrudada de
  perfis I, cantoneiras, tubos e uma barra curva, no modelo e no resultado
  deformado e colorido; 30 FPS com o pórtico grande (diagrama) e com 10⁴
  barras (seção). Adiado para a sessão de testes manuais, como os da 009 a
  012.
  *Pendente: a sessão de testes manuais.*
- [x] **T17** [P] Documentação: `architecture.md` (§3: `geometryOf`,
  `frames`, `barExtremes`; §4: as duas camadas; §5: diagrama e seções no
  `ResultView` e no `ModelSectionView`) e o `README.md`.
  *Feito:* `architecture.md` §3 (pós-processamento de barras), §4
  (diagramas e seções extrudadas) e §5 (diagramas e seções no app); o
  `README.md` ganhou "Diagramas e seções extrudadas" e o `bench_diagrams`.

## Fase 5 — Fechamento

- [x] **T90** Build e testes verdes nos presets das três plataformas (CI)
  *CI verde em `26ae42f` (run 46338081910): Windows, macOS, Linux gcc e
  clang (com o clang-tidy), cobertura e formatação. Uma correção antes: o
  `std::move` do resultado preparado, pedido pelo clang-tidy 19.*
- [x] **T91** `clang-format` e `clang-tidy` sem pendências; `core` sem
  headers do Qt (`check_no_qt_includes`)
  *Conferido em 2026-11-30: `clang-format --dry-run -Werror` limpo nos 47
  arquivos C++ alterados pela 013; `clang-tidy` local sem avisos nos 30
  `.cpp`, e o clang-tidy 19 do CI (linux-clang) verde; `check_no_qt_includes`
  passa, e `core`, `geom`, `mesher` e `setup` não incluem Qt.*
- [x] **T92** Conferir todos os critérios de aceite de `requirements.md`
  *Conferido em 2026-11-30:*
  - *AC-1: `test_diagram_scene.cpp` ("the diagram of a simply supported
    beam": as ordenadas são os valores do `core` na direção −y local, em
    1e−6 por serem float; o fator automático de 8% em 1e−9),
    `test_bar_extremes.cpp` (qL²/8 em 1e−9, em L/2 em 1e−6·L, também com
    as amostras fora do meio) e `test_result_sampling.cpp` (as pontas em
    0, em 1e−9).*
  - *AC-2: `test_diagram_scene.cpp` (as duas ordenadas de Vy na mesma
    base, com o degrau no contorno) e `test_bar_extremes.cpp` (o extremo
    de Mz na carga, Pab/L em 1e−9).*
  - *AC-3: `test_bar_extremes.cpp` ("the extremes of a propped
    cantilever": 9qL²/128 em 1e−9, em 5L/8 em 1e−6·L, entre as amostras
    de L/6).*
  - *AC-4: `test_diagram_scene.cpp` ("the plane of a diagram turns with
    the bar": My, Mz e Vz nos eixos locais com o ângulo de 30°; num quarto
    de anel, My gira um quarto de volta e Vy fica vertical).*
  - *AC-5: `test_section_outlines.cpp` (os contornos nos eixos principais
    em 1e−12; retângulo, cantoneira, tubo e polígono com furo; a genérica
    vira o quadrado da área), `test_result_sampling.cpp` (os eixos das
    amostras, com o ângulo de rotação e no arco, em 1e−12) e
    `test_section_scene.cpp` (o retângulo girado 30° e a barra curva, em
    1e−6 por serem float).*
  - *AC-6: `test_scene_renderer.cpp` (com o backend `Null`: a escala, as
    faixas e a grandeza não reenviam a geometria; os contadores de envio),
    `test_result_view.cpp` e `test_section_scene.cpp` (cada vértice leva o
    deslocamento e a rotação da sua amostra do `core`, em 1e−7). A conta do
    shader (`section.vert`) só se vê na tela: roteiro T16.*
  - *AC-7: `test_section_scene.cpp` (orçamento → simplificado → linhas) e
    `test_model_section_view.cpp` (o detalhe `Lines` com orçamento 1). O
    aviso na barra de status só se vê na janela: roteiro T16.*
  - *AC-8: pendente, o roteiro manual T16 (com o NFR-013-01 e 02, 30 FPS).*
  - *AC-9: `bench_diagrams` (T15: o resultado com Mz em 0,756 s e a
    interface parada no máximo 36,5 ms; outra força em 0,625 s, 49,1 ms;
    as seções de 19 188 barras em 0,256 s, 11,6 ms); os testes sem GPU; o
    teste de fumaça com o backend `Null`; o CI verde (T90).*
- [ ] **T93** Atualizar `specs/roadmap.md` (status) e documentação afetada
  *Aguarda a T16. Feito por ora: a 013 fica em `implementando`, e o
  roadmap lista a 013 T16 (com o AC-8 e os NFR-013-01 e 02) e as traduções
  pt_BR da 013 nas pendências; a documentação (arquitetura e README) é a
  da T17.*

## Matriz de rastreabilidade

| Requisito | Tarefas | Testes |
|-----------|---------|--------|
| REQ-013-01 | T11, T12, T14 | `test_result_display.cpp`, `test_result_view.cpp`, `test_result_display_bar.cpp`, roteiro T16 |
| REQ-013-02 | T01, T02, T05 | `test_result_sampling.cpp`, `test_diagram_scene.cpp` |
| REQ-013-03 | T05 | `test_diagram_scene.cpp` |
| REQ-013-04 | T05, T08, T12 | `test_diagram_scene.cpp`, `test_scene_renderer.cpp`, `test_result_view.cpp` |
| REQ-013-05 | T03, T10, T11 | `test_bar_extremes.cpp`, `test_result_overlay.cpp`, `test_result_display.cpp` |
| REQ-013-06 | T08 | `test_scene_renderer.cpp`, roteiro T16 |
| REQ-013-07 | T04, T10, T13, T14 | `test_bar_geometry.cpp`, `test_model_section_view.cpp`, roteiro T16 |
| REQ-013-08 | T04, T06, T07, T09, T13 | `test_bar_geometry.cpp`, `test_section_outlines.cpp`, `test_section_scene.cpp`, `test_scene_renderer.cpp` |
| REQ-013-09 | T01, T09, T12 | `test_result_sampling.cpp`, `test_scene_renderer.cpp`, `test_result_view.cpp` |
| REQ-013-10 | T07, T13, T14 | `test_section_scene.cpp`, `test_model_section_view.cpp` |
| NFR-013-01 | T15, T16 | `bench_diagrams.cpp`, roteiro T16 |
| NFR-013-02 | T15, T16 | `bench_diagrams.cpp`, roteiro T16 |
| NFR-013-03 | T08, T09, T91 | `test_scene_renderer.cpp` (Null), testes sem GPU |
