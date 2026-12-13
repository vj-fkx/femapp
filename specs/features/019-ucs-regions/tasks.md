# Tarefas — 019 ucs-regions

Status: em andamento
Design: [design.md](design.md) · Requisitos: [requirements.md](requirements.md) · ADR: [0017](../../decisions/0017-regioes-com-lacos-proprios.md)

Regras:
- Uma tarefa = uma mudança pequena, compilável e testável.
- Testes vêm antes ou junto da implementação que verificam.
- `[P]` marca tarefas que podem ser feitas em paralelo com a anterior.
- `[M]` marca roteiros manuais na interface.
- Marque `[x]` somente com build e testes passando.
- Os IDs abaixo omitem o prefixo: `01` significa `REQ-019-01`; `N01`
  significa `NFR-019-01`.
- Em toda tarefa, as suítes da 001 a 018 continuam passando sem mudar o que
  verificam, inclusive as impressões digitais da malha e os arquivos
  `frame_v1` e `frame_v2`. A única exceção prevista é o cursor
  no World com a vista Front (design §5.2): os testes que dependem dele são
  revistos na T05, e a revisão fica registrada lá.
- Antes de cada commit: clang-format, o g++ 13 com `-Wall -Wextra
  -Wpedantic -Werror -O2` e o clang-tidy nos arquivos alterados; `geom`
  sem headers do Qt e sem OCCT nos headers públicos.
- As tolerâncias são as do design §8: 1e-12 relativo nas transformações do
  UCS (também a 1e6 da origem); 1e-9 relativo nas propriedades e nas áreas
  das booleanas.

## Fase 1 — UCS e plano de trabalho em `geom`

- [x] **T01** O `Ucs` e as construções (design §4.1, §5.1):
  - `Ucs` (`isWorld`, `toWorld`, `toLocal`, `directionToWorld`), `UcsId`,
    `NamedUcs`, `WorkPlane` e `ViewOrientation`;
  - `ucsFrom3Points`, `ucsFromZAxis`, `ucsFromView` e `ucsRotated`, com
    Gram-Schmidt e a conferência da destreza; as recusas por pontos
    coincidentes ou colineares.

  Testes: ida e volta das conversões num UCS girado nos três eixos e a
  1e6 da origem; cada construção (ortonormal, destro, os eixos esperados);
  as recusas.
  Arquivos: `include/fem/geom/ucs.hpp`, `src/geom/ucs.cpp`,
  `src/geom/CMakeLists.txt`, `tests/unit/geom/test_ucs.cpp`.
  Cobre: 01, 03, N01.
  Feito em 2026-12-11: `Ucs`, `UcsId` e `NamedUcs` ficaram em `drawing.hpp`
  (o `Drawing` e o `DrawingEdit` os guardam), com `z()` e as conversões em
  `ucs.cpp`; `ucs.hpp` tem `WorkPlane`, `ViewOrientation` e as construções.
  O ZAxis toma o X e o Y do `planeFrame` da normal (o algoritmo do eixo
  arbitrário do DXF). Testes em `test_ucs.cpp`.
- [x] **T02** Os UCS no `Drawing` (design §4.1):
  - `currentUcs`/`setCurrentUcs` (sem revisão, sem desfazer), `namedUcs`,
    `findUcs` por ID e por nome, `nextUcsId`, `keepRegionSources`;
  - `DrawingEdit::ucsRemoved/ucsAdded` no `apply`, `revert`, `append` e
    `empty`; o `restore` com os UCS, o atual e a opção;
  - `saveUcs` (substitui o de mesmo nome), `renameUcs` e `deleteUcs`, com
    as regras de nome das camadas e "World" reservado.

  Testes: o UCS atual não mexe na revisão nem no desfazer; salvar,
  substituir, renomear e apagar, e desfazer cada um; cada `UcsRefusal`; o
  `restore`.
  Arquivos: `drawing.hpp`, `drawing.cpp`, `ucs.hpp`, `ucs.cpp`,
  `tests/unit/geom/test_ucs.cpp`.
  Cobre: 01, 05, 11, 34.
  Feito em 2026-12-11: o `restore` de oito argumentos recebe um `UcsTable`
  (atual, com nome, `lastId`) e o `keepRegionSources`; os outros `restore`
  dão o World. "Os caracteres proibidos" do REQ-019-05 (as camadas não têm
  essa regra) ficaram os dos nomes de tabela do AutoCAD: `< > / \ " : ; ?
  * | , = `` ` `` e os de controle (`UcsRefusal::BadName`). Testes em
  `test_ucs.cpp`.
- [x] **T03** [P] `workPlaneOf` (design §5.2): o XY do UCS; no World, o
  plano da vista padrão pela origem, com o x e o y da tela; senão o XY.

  Testes: um UCS inclinado; o World com cada uma das seis vistas padrão
  (o mesmo plano que o `dimensionPlane` da 018 dá hoje); o World sem vista
  padrão.
  Arquivos: `ucs.hpp`, `ucs.cpp`, `tests/unit/geom/test_ucs.cpp`.
  Cobre: 07.
  Feito em 2026-12-11: no World com vista padrão, os eixos do
  `dimensionPlane` da 018 (x, normal × x, normal). Testes em `test_ucs.cpp`.
- [x] **T04** A entrada de coordenadas no UCS (design §4.3, §5.1):
  - o prefixo `*` em `parseInput` (absolutas e polares);
  - `resolvePoint` com o `Ucs`: absolutas no UCS (no WCS com `*`),
    relativas e polares nos eixos dele; a distância direta segue o cursor;
  - a entrada dinâmica (`#` absoluto no UCS; os campos em coordenadas do
    UCS); os chamadores passam o `currentUcs()`.

  Testes: cada forma de entrada, 2D e 3D, num UCS girado, contra a
  transformação exata; `*` dá o WCS; no World nada muda; a entrada
  dinâmica.
  Arquivos: `command_input.hpp`, `command_input.cpp`, `dynamic_input.cpp`,
  `commands.cpp`, `tests/unit/geom/test_command_input.cpp`.
  Cobre: 06, N01.
  Feito em 2026-12-11: `resolvePoint` recebe o `Ucs` (o World por padrão);
  a sessão passa o `currentUcs()`. A `DynamicInput` converte o cursor e o
  ponto anterior para o UCS antes de montar a linha e o ponto preso de
  volta para o WCS; um campo com `*` passa como está. Testes em
  `test_command_input.cpp` e `test_dynamic_input.cpp`.

## Fase 2 — O plano de trabalho nos comandos

- [x] **T05** O `PointResolver` no `WorkPlane` (design §4.3, §5.2):
  - o plano no lugar de z = 0; com ortogonal ou polar e um ponto anterior,
    o plano paralelo pelo ponto anterior;
  - a grade, o ortogonal e o polar nos eixos do plano;
  - os testes da 005 e da 016 que dependem do cursor no World com a vista
    Front são revistos, com a revisão anotada aqui.

  Testes: cursor, grade, ortogonal e polar num UCS inclinado; o World com
  a vista Top igual à 018; o World com a vista Front cai no XZ.
  Arquivos: `point_resolver.hpp`, `point_resolver.cpp`,
  `tests/unit/geom/test_point_resolver.cpp`.
  Cobre: 07.
  Feito em 2026-12-11: o `resolve` recebe o `WorkPlane` (o XY do WCS por
  padrão) e trabalha nos eixos do plano a partir da origem dele, o que no
  XY do WCS dá exatamente as contas de antes. Nenhum teste da 005 e da 016
  precisou de revisão: o `app` só passa o plano da sessão na T30, onde a
  mudança da vista Front aparece. Testes em `test_point_resolver.cpp`.
- [x] **T06** A sessão com a orientação da vista (design §4.3):
  - `setViewOrientation` no lugar do `setWorkPlane` da 018; `workPlane()`
    da sessão e do `DraftCommand` (com `view()`);
  - o `dimensionPlane` da 018 recebe o `WorkPlane`;
  - o `app` passa um `ViewOrientation` mínimo (a vista padrão e os eixos da
    câmera), só para compilar; o cursor no plano vem na T30.

  Testes: o `workPlane()` da sessão pelo UCS e pela vista; as cotas da 018
  seguem iguais no World.
  Arquivos: `commands.hpp`, `commands.cpp`, `detail/draft_command.hpp`,
  `dimension.cpp`, `dimension_commands.cpp`, `drafting_controller.cpp`,
  `tests/unit/geom/test_commands.cpp`.
  Cobre: 07.
  Feito em 2026-12-11: `setViewOrientation`, `viewOrientation()` e
  `workPlane()` na sessão; `workPlane()` e `view()` no `Context`; o DIM toma
  a normal e o x do `WorkPlane`; o `DraftingController` passa a vista
  padrão e os eixos da câmera. O `WorkPlane` local de
  `dimension_commands.cpp` virou `DimensionPlane`. Testes em
  `test_commands.cpp` e `test_dimension_commands.cpp`.
- [x] **T07** As entidades planas e as cotas no plano de trabalho (design
  §5.2): CIRCLE, ARC pelo centro, ELLIPSE e os arcos da PLINE tomam a
  normal; RECTANG e POLYGON tomam a normal e o x; as cotas tomam o plano e
  o x como horizontal.

  Testes: um círculo, um arco, uma elipse, um retângulo, um polígono, uma
  PLINE com arco e uma DIMLINEAR horizontal num UCS inclinado: no plano
  dele, com o X dele, a 1e-12; no World, iguais à 018.
  Arquivos: `draw_commands.cpp`, `pline_command.cpp`,
  `dimension_commands.cpp`, `tests/unit/geom/test_draw_commands.cpp`,
  `tests/unit/geom/test_dimension_commands.cpp`.
  Cobre: 08.
  Feito em 2026-12-11: o `DrawCommand` guarda o plano no `start`, leva os
  pontos para os eixos dele, usa as construções da 016 como estão e põe o
  resultado no plano com `transformed` (017); no XY do WCS nada é
  convertido. O CIRCLE e o ARC por três pontos seguem no plano dos pontos;
  a SPLINE não muda. A PLINE toma a normal do plano para os arcos (as
  retas seguem com +Z). Testes em `test_draw_commands.cpp` e
  `test_dimension_commands.cpp`.
- [x] **T08** [P] `ucsFromObject` (design §5.3): círculo, arco, elipse,
  polilinha plana, linha, spline plana e cota (a região vem na T12); a
  recusa de ponto, de curva não plana e de linha paralela ao Z atual.

  Testes: a origem e os eixos de cada tipo; cada recusa.
  Arquivos: `ucs.cpp`, `tests/unit/geom/test_ucs.cpp`.
  Cobre: 02, 03.
  Feito em 2026-12-11: polilinha sem arcos e spline pelo plano de Newell
  dos pontos, do lado do Z atual; pontos numa reta viram o caso da linha.
  Testes em `test_ucs.cpp`.
- [x] **T09** O comando UCS (design §5.3): o pedido inicial com as opções
  World, Origin, 3point, Object, View, X, Y, Z, ZAxis, Previous e Named;
  um ponto direto é a origem; Enter vazio é o World; o histórico do
  Previous (10) na sessão; as recusas repetem o pedido; nada no desfazer.

  Testes: cada opção pela sessão; Previous com 11 mudanças; as recusas;
  o desfazer não volta o UCS.
  Arquivos: `src/geom/ucs_commands.cpp`, `commands.hpp`, `commands.cpp`,
  `command_input.cpp`, `src/geom/CMakeLists.txt`,
  `tests/unit/geom/test_ucs_commands.cpp`.
  Cobre: 02, 03, 04, 11.
  Feito em 2026-12-11: `UcsCommand` em `ucs_commands.cpp`; o 3point é
  `3P` (um "3" sozinho é uma distância) e o Object é `OB` (o `O` é o
  Origin), com o `OptionId::ObjectPlane`. Enter no 3point e no ZAxis aceita
  a origem e os eixos atuais; no X, Y e Z, 90°. O histórico fica na
  sessão (`Context::ucsHistory`). Os textos dos prompts, opções e
  mensagens novos já entraram no `DraftingController`, porque os `switch`
  dele não têm `default`. Testes em `test_ucs_commands.cpp`.
- [x] **T10** O UCS Named: Save (com Yes/No para substituir), Restore,
  Delete e "?" (a lista numa mensagem); Save e Delete como passos do
  desfazer.

  Testes: cada opção; o nome inválido, "World" e o inexistente; o
  desfazer e o refazer do Save e do Delete.
  Arquivos: `ucs_commands.cpp`, `commands.hpp`,
  `tests/unit/geom/test_ucs_commands.cpp`.
  Cobre: 05, 34.
  Feito em 2026-12-11: o nome e a opção do Named são lidos como texto
  (`wantsText`), para aceitar "?" e nomes com espaços; a lista e o nome
  desconhecido vão em `Message::names` (`Context::list`). Testes em
  `test_ucs_commands.cpp`.
- [x] **T11** [P] O PLAN: Current, World e Named; `takePlanRequest()` com
  o pedido `Plan`.

  Testes: cada opção dá o UCS certo; o nome inexistente.
  Arquivos: `ucs_commands.cpp`, `commands.hpp`, `commands.cpp`,
  `tests/unit/geom/test_ucs_commands.cpp`.
  Cobre: 10.
  Feito em 2026-12-11: `PlanCommand`; `Context::requestPlan` põe o pedido
  `Plan` e o UCS. Testes em `test_ucs_commands.cpp`.

## Fase 3 — As regiões em `geom`

- [x] **T12** A entidade região no `EntityShape` (design §4.2, ADR 0017):
  - `EdgeShape`, `RegionEdge`, `RegionLoop`, `RegionEntity`, `isRegion`;
  - o caso da região em cada `std::visit`: `segmentsOf` e `bounds` pelas
    arestas, `translated` e `transformed` aresta a aresta (o espelho
    reorienta os laços), sem grips por enquanto, `offsetOf` Vanishes; o
    `line_mesher` e o `EdgeSet` a ignoram; a `geometryRevision` avança com
    ela; `writeShape` recusa até a versão 4 (T25);
  - `regionCurves`, `explodedRegion` e a região no `ucsFromObject`.

  Testes: um desenho com uma região posta à mão: a malha e o `EdgeSet`
  iguais sem ela; `bounds`; mover, girar e espelhar (os laços seguem
  anti-horário e horário); as curvas e o explodido de cada tipo de aresta;
  a revisão de geometria.
  Arquivos: `drawing.hpp`, `drawing.cpp`, `include/fem/geom/region.hpp`,
  `src/geom/region.cpp`, `curve.cpp`, `transform.cpp`, `grips.cpp`,
  `ucs.cpp`, `src/mesher/line_mesher.cpp`, `src/geom/CMakeLists.txt`,
  `tests/unit/geom/test_region.cpp`.
  Cobre: 12, 25, 28.
  Feito em 2026-12-11: `RegionEntity`, `RegionEdge` e `EdgeShape` em
  `drawing.hpp`; `region.hpp` com `edgeShape`/`asEdgeShape`, `edgeStart`/
  `edgeEnd`, `regionCurves`, `explodedRegion`, `loopPoints`, `reverseLoop` e
  `orientLoops`. O `curveOf` da região é nulo (como o da cota), por isso o
  `EdgeSet`, o `offsetOf` (Vanishes), os cortes e as medidas já a deixavam
  de fora; o `segmentsOf`, a caixa e os vértices vão pelas arestas. No
  espelho, a aresta cuja curva passou a correr ao contrário troca o
  `reversed`, e os laços são orientados de novo. O `writeShape` lança
  `std::logic_error` até a T25, e o painel de propriedades só mostra o tipo
  até a T32. O teste da malha ficou em `test_line_mesher.cpp` (o
  `test_geom` não liga o mesher); os outros em `test_region.cpp`.
- [x] **T13** A área e as propriedades (design §5.5):
  - o integrando da quadratura da `measure.cpp` vira um parâmetro;
  - a área com sinal de um laço; `areaProperties` (área, perímetro, caixa,
    centroide, momentos, produto, raios de giração, principais) e
    `massPropFrame`; a recusa de regiões não coplanares.

  Testes: retângulo, círculo, anel, L, polígono com furo, setor e uma
  região com arco de elipse contra as fórmulas fechadas a 1e-9; duas
  regiões coplanares somadas; a recusa; a área da 018 sem mudança.
  Arquivos: `region.hpp`, `region.cpp`, `measure.cpp`,
  `tests/unit/geom/test_region.cpp`.
  Cobre: 19, 20, N02.
  Feito em 2026-12-11: a quadratura saiu para `detail/quadrature.hpp`
  (`integrateCurve<N>`, que agora divide cada trecho ao meio até a mudança
  ficar abaixo de 1e-13, como o design pedia); o AREA da 018 usa a mesma.
  A caixa no sistema pelo extremo de cada aresta (amostras e seção áurea).
  `signedLoopArea` é a área com sinal; `orientLoops` passou a usá-la.
- [x] **T14** `buildRegions`, parte 1 (design §5.4, passos 1 a 3 e 7): as
  candidatas; as curvas fechadas (a polilinha em retas e arcos pelos
  bulges); as cadeias pela grade de hash, com `open` e `branched`; a
  orientação dos laços e a normal da região.

  Testes: um círculo, uma polilinha fechada com bulges, uma cadeia de
  linhas e arcos com sentidos trocados e pontas a menos da tolerância;
  cadeia aberta e ramificada com as contagens.
  Arquivos: `region.cpp`, `tests/unit/geom/test_region.cpp`.
  Cobre: 13, 14.
  Feito em 2026-12-11: o `buildRegions` ganhou o parâmetro `facing` (o
  normal do plano de trabalho, +Z por padrão), que o passo 7 precisa e a
  assinatura do design não trazia. As pontas soldadas são as das linhas e
  das splines presas; arcos e elipses ficam como estão (já a menos da
  tolerância). A área da polilinha com bulges bate com o AREA da 018.
- [x] **T15** `buildRegions`, parte 2 (design §5.4, passos 4 a 6): a
  planaridade por Newell, as autointerseções e os cruzamentos entre laços
  pelo `BoxTree`, e o aninhamento (furos e ilhas).

  Testes: um retângulo com dois furos; uma ilha dentro de um furo (duas
  regiões); um laço não plano, um que cruza a si mesmo e dois que se
  cruzam, com as contagens; laços em planos diferentes não se aninham.
  Arquivos: `region.cpp`, `tests/unit/geom/test_region.cpp`.
  Cobre: 13, 14.
  Feito em 2026-12-11: o ponto no polígono usa cordas a 1e-6 do tamanho do
  laço maior; um laço de normal nula (Newell) conta como não plano.
- [x] **T16** [P] `regionTriangles` (design §5.6): os laços pela flecha,
  as pontes dos furos e o corte de orelhas no plano.

  Testes: a soma das áreas dos triângulos bate com a área da região
  (a 1e-3 com a flecha) para um retângulo com furos, um círculo e uma
  região côncava; os triângulos não caem nos furos; a normal dos
  triângulos é a da região.
  Arquivos: `region.cpp`, `tests/unit/geom/test_region.cpp`.
  Cobre: 21.
  Feito em 2026-12-11: duas correções do corte de orelhas: o vértice na
  reta dos vizinhos (uma ponte que segue um lado do furo) sai sem
  triângulo, e a ponte que cai num vértice já dobrado por outra ponte
  entra pela cópia cujo ângulo interno contém a direção ao furo. Uma volta
  sem orelha (arredondamento) corta o vértice mais convexo. Nos testes, a
  perda de área das cordas é limitada por flecha × perímetro.
- [x] **T17** A ponte com o OCCT (design §5.8, passos 2 e 4):
  - `TKGeomAlgo`, `TKBO`, `TKBool` e `TKShHealing` no `geom`, com a
    verificação de link dinâmico;
  - `detail/occt_region.hpp/.cpp`: aresta, laço e região para
    `TopoDS_Face`, e a face de volta para `RegionEntity`.

  Testes: ida e volta de uma região com cada tipo de aresta (reta, arco,
  círculo, arco de elipse, spline) e com furos: os mesmos tipos, as mesmas
  pontas e a mesma área com sinal.
  Arquivos: `src/geom/detail/occt_region.hpp`,
  `src/geom/detail/occt_region.cpp`, `src/geom/CMakeLists.txt`,
  `tests/unit/geom/test_region_boolean.cpp`.
  Cobre: 18, 31.
  Feito em 2026-12-11: `detail/occt_region.hpp` não tem tipo do OCCT (o
  teste o inclui); a face fica em `occt_region.cpp`, que expõe
  `throughOcct` (ida e volta) e `occtBoolean`. OCCT 8.0.1: `occ::handle` e
  `NCollection_Array1`. A verificação de biblioteca compartilhada do
  `CMakeLists.txt` cobre os quatro toolkits novos.
- [x] **T18** `regionBoolean` (design §5.8, passos 1, 3 e 5): a
  coplanaridade, `Fuse`/`Cut`/`Common` com o `SetFuzzyValue`, o
  `UnifySameDomain`, o resultado em partes, o vazio e o `Failed`.

  Testes: UNION de dois retângulos com uma borda comum (um retângulo, 4
  arestas); SUBTRACT de um círculo de um quadrado (o arco preservado);
  INTERSECT de dois círculos (a lente, dois arcos); um resultado em duas
  partes; o vazio; a recusa não coplanar; as áreas a 1e-9.
  Arquivos: `region.hpp`, `region.cpp`, `detail/occt_region.cpp`,
  `tests/unit/geom/test_region_boolean.cpp`.
  Cobre: 16, 17, 18, N02.
  Feito em 2026-12-11: as regiões viradas para o outro lado são viradas
  para a normal da primeira antes do OCCT; o resultado sai com essa
  normal. A UNION de uma região só a devolve como está.

## Fase 4 — Os comandos das regiões e o formato

- [x] **T19** O REGION (REG) (design §5.4, passo 8): a opção de manter as
  origens (guardada no desenho), o predicado `keepEntity` da sessão, a
  troca das origens pelas regiões num passo do desfazer, e as mensagens
  com as contagens (`NoRegionsCreated`, `RegionSourcesKept`).

  Testes: as origens apagadas; mantidas pela opção; mantidas pelo
  predicado, com o aviso; nenhum laço válido; um passo do desfazer.
  Arquivos: `src/geom/region_commands.cpp`, `commands.hpp`, `commands.cpp`,
  `command_input.cpp`, `src/geom/CMakeLists.txt`,
  `tests/unit/geom/test_region_commands.cpp`.
  Cobre: 13, 14, 15, 34.
  Feito em 2026-12-12: o predicado é `CommandSession::setKeepEntity`
  (sem ele, nenhuma entidade tem atribuição); o `app` o instala com as
  atribuições (fase 6). A região nova leva a camada e a cor da primeira
  entidade do contorno externo (`RegionBuild::firstSources`). As contagens
  por motivo vão em `RegionsLeftOut`, antes de `NoRegionsCreated` ou de
  `RegionsCreated` {laços, regiões}.
- [x] **T20** UNION (UNI), SUBTRACT (SU) e INTERSECT (IN): a escolha das
  regiões (o SUBTRACT em dois conjuntos), as que não são regiões
  ignoradas, a camada e a cor da primeira, o resultado num passo do
  desfazer; as mensagens `RegionsNotCoplanar`, `RegionBooleanEmpty` e
  `RegionBooleanFailed`.

  Testes: cada comando pela sessão; a recusa não coplanar sem mudança; o
  vazio apaga as entradas; o desfazer e o refazer.
  Arquivos: `region_commands.cpp`, `commands.hpp`, `command_input.cpp`,
  `tests/unit/geom/test_region_commands.cpp`.
  Cobre: 16, 17, 34.
  Feito em 2026-12-12: o INTERSECT de mais de duas regiões é feito duas a
  duas (`regionBoolean` com o segundo conjunto vazio); as que não são
  regiões saem com `NotRegionsSkipped`.
- [x] **T21** [P] O MASSPROP e as regiões na AREA Object e no
  MEASUREGEOM Area: os valores na linha de comando, no sistema do
  `massPropFrame`; a recusa não coplanar.

  Testes: o MASSPROP de uma região no UCS atual e fora dele; de duas
  coplanares; a recusa; a AREA e o MEASUREGEOM de uma região com furo.
  Arquivos: `region_commands.cpp`, `measure_commands.cpp`, `commands.hpp`,
  `tests/unit/geom/test_region_commands.cpp`,
  `tests/unit/geom/test_measure_commands.cpp`.
  Cobre: 19, 20.
  Feito em 2026-12-12: `areaOf` (018) ganhou o caso da região (a soma das
  áreas com sinal dos laços e o perímetro de todos), e com ele a AREA
  Object e o MEASUREGEOM Area. O MASSPROP manda 19 valores em
  `MassProperties` (área, perímetro, caixa, centroide, Ixx, Iyy, Ixy na
  origem do sistema, raios de giração, momentos e direções principais).
- [x] **T22** A edição das regiões: MOVE, COPY, ROTATE, MIRROR, SCALE,
  ARRAY e ERASE; o grip `Grip::Kind::Centroid`, que só move; o EXPLODE
  com a camada e a cor, num passo do desfazer.

  Testes: cada comando com uma região com furo (a área e a orientação
  depois); o grip move; o EXPLODE dá as curvas certas.
  Arquivos: `grips.cpp`, `grip_command.cpp`, `modify_commands.cpp`,
  `array_join.cpp`, `drawing.hpp`, `tests/unit/geom/test_region_commands.cpp`.
  Cobre: 24, 25, 34.
  Feito em 2026-12-12: o MOVE, COPY, ROTATE, SCALE, MIRROR, ARRAY e ERASE
  já valiam pelo `transformed`/`translated` da T12; ficaram os testes. O
  grip `Centroid` vem de `regionCentroid` (novo em `region.hpp`). O
  EXPLODE dá peças novas, sem linhagem; a mensagem `Exploded` passou a
  dizer "objeto(s)".
- [x] **T23** [P] Os snaps nas bordas: uma `CachedCurve` por aresta no
  `PointResolver::refresh`, com a `EntityId` da região; `anchorAt` não dá
  âncora nas regiões.

  Testes: extremidade, meio, centro, interseção, perpendicular, tangente e
  mais próximo numa região com arco e furo; uma cota por snap na borda fica
  sem associação.
  Arquivos: `point_resolver.cpp`, `associate.cpp`,
  `tests/unit/geom/test_point_resolver.cpp`.
  Cobre: 23, 24.
  Feito em 2026-12-12: sem mudar a `CachedCurve`: o `refresh` chama o
  `addCurve` uma vez por aresta, com a `EntityId` da região.
- [x] **T24** [P] Os cortes deixam as regiões de fora: o `isDimension` da
  018 vira `isAnnotationOrRegion` em OFFSET, TRIM, EXTEND, FILLET,
  CHAMFER, JOIN e BREAK, com `EntitiesIgnored`.

  Testes: cada comando com uma região na seleção (e como fronteira do
  TRIM e do EXTEND).
  Arquivos: `drawing.hpp`, `trim_commands.cpp`, `offset_commands.cpp`,
  `modify_commands.cpp`, `array_join.cpp`, `fillet_chamfer.cpp`,
  `trim_extend.cpp`, `offset.cpp`, `tests/unit/geom/test_region_commands.cpp`.
  Cobre: 26.
  Feito em 2026-12-12: o BREAK não existe no programa (nada a filtrar). As
  cotas continuam com a mensagem `DimensionsSkipped` da 018 (os testes da
  018 a conferem) e as regiões têm `RegionsSkipped`; o design chama as
  duas de `EntitiesIgnored`. `skipAnnotationsAndRegions` no lugar do
  `skipDimensions` no TRIM/EXTEND e no JOIN (o EXPLODE aceita regiões).
- [x] **T25** O formato na versão 4 (design §5.9): a região, os UCS (o
  atual, os com nome e o `lastId`) e o `keepRegionSources`, no binário e
  no texto; a migração 3 → 4; a versão 5 recusada; o `writeShape` das
  regiões.

  Testes: um projeto com regiões de cada tipo de aresta, UCS com nome e a
  opção ligada, salvo e aberto nos dois formatos, idêntico na segunda
  gravação; um `frame_v3` (gravado pelo código da 018 antes da mudança e
  guardado como dado de teste) aberto e convertido; a versão 5 recusada.
  Arquivos: `include/fem/io/project.hpp`, `src/io/project_model.cpp`,
  `src/io/project_model.hpp`, `src/io/binary_format.hpp`,
  `src/io/project_migration.cpp`, `tests/unit/io/test_project_v4.cpp`,
  `tests/data/project/frame_v3.femapp`, `frame_v3.femapp.json`.
  Cobre: 29, 30.
  Feito em 2026-12-12: os `frame_v3` são o projeto `dimensioned()` de
  `test_project_v3.cpp`, gravados pelo código da versão 3 antes da
  mudança (README dos dados). O `kBinaryFormatVersion` também foi a 4. A
  região e os UCS são escritos e lidos no `project_model`; o binário é a
  mesma árvore. Os testes da 014 e 018 de "versão mais
  nova" passaram a usar `kProjectFormatVersion + 1`. A torção da câmera
  (`"twist"`, design §5.9) fica com o `app` (fase 6).

## Fase 5 — `render`

- [x] **T26** A câmera (design §4.4, §5.3): a torção (a órbita e as vistas
  padrão zeram; pan e zoom mantêm), `setPose` com ela, `setPlanView` e
  `planePoint`; `standardView()` nulo com torção.

  Testes: `setPlanView` num UCS inclinado põe o X à direita e o Z para o
  olho; com o Z vertical, torção zero; `planePoint` num plano qualquer; a
  órbita zera a torção; o pan a mantém.
  Arquivos: `include/fem/render/camera.hpp`, `src/render/camera.cpp`,
  `tests/unit/render/test_camera.cpp`.
  Cobre: 10.
  Feito em 2026-12-12: a direita é a horizontal girada pela torção em
  torno da direção de visada; `setPlanView` tira o pitch e o yaw do Z do
  UCS (olhando reto para baixo, o yaw vem do X) e a torção do ângulo do X
  com a direita sem torção, zerada abaixo de 1e-12 (no World dava -6e-17).
  O `workPlanePoint` passou a chamar o `planePoint` com o plano Z = 0.
- [x] **T27** O preenchimento (design §5.6): os triângulos e as bordas das
  regiões no `drawing_detail` (uma vez por revisão); os shaders
  `region_fill.vert/.frag` e o pipeline no `DrawingGpu` (alfa 0,25, sem
  escrita de profundidade, `depthBias`, depois das linhas); o realce.

  Testes: a geometria de uma região com furo (os triângulos e as bordas,
  a cor, o realce); o pipeline criado no backend nulo.
  Arquivos: `drawing_detail.hpp`, `drawing_detail.cpp`, `drawing_gpu.hpp`,
  `drawing_gpu.cpp`, `src/render/shaders/region_fill.vert`,
  `src/render/shaders/region_fill.frag`, `src/render/CMakeLists.txt`,
  `tests/unit/render/test_drawing_detail.cpp`.
  Cobre: 21.
  Feito em 2026-12-12: `detail::fillOf` (os `regionTriangles` com flecha
  `kRelativeSag` da diagonal da caixa) e `detail::regionBox`; as bordas
  vão pelo mesmo caminho das curvas por nível de detalhe, com a caixa da
  região (o `curveOf` dela é nulo). O preenchimento é enviado uma vez por
  revisão, num buffer à parte, e desenhado depois das linhas e antes da
  prévia; a cor e o realce usam a mesma marca de seleção das linhas (o
  shader troca pela cor de realce). O `drawing_gpu.hpp` não mudou. O
  teste no backend nulo está em `test_scene_renderer.cpp` (uma região
  selecionada no desenho já existente).
- [x] **T28** [P] A seleção das regiões no `DrawingPicker`: o clique nas
  bordas e no interior fora dos furos; a janela; o cruzamento.

  Testes: o clique no interior, no furo, na borda; a janela com a região
  inteira e pela metade; o cruzamento por uma borda e por dentro do
  interior sem tocar bordas.
  Arquivos: `drawing_picker.cpp`, `tests/unit/render/test_drawing_picker.cpp`.
  Cobre: 22.
  Feito em 2026-12-12: o interior é achado pelo raio do pixel no plano da
  região e pelos triângulos do preenchimento (distância 0); de perfil, só
  as bordas. No cruzamento, um retângulo sem bordas dentro seleciona a
  região quando o seu centro cai no interior.
- [x] **T29** [P] O ícone do UCS no `DrawingGpu` (design §5.10): três eixos
  com rótulos, 60 px, na origem quando ela está a mais de 60 px das bordas,
  senão no canto inferior direito; o "W" no World.

  Testes: a posição na origem e no canto; os eixos nas direções do UCS
  projetadas; o "W".
  Arquivos: `drawing_gpu.hpp`, `drawing_gpu.cpp`, `drawing_detail.cpp`,
  `tests/unit/render/test_drawing_detail.cpp`.
  Cobre: 09.
  Feito em 2026-12-12: `detail::ucsIcon` monta as linhas (eixos e letras
  em traços, no plano da tela) e o `DrawingGpu` as desenha com o pipeline
  da prévia, por cima de tudo, refeitas quando a câmera ou o UCS mudam. O
  canto fica a 74 px das bordas direita e inferior. O `drawing_gpu.hpp`
  não mudou.

## Fase 6 — `app`

- [x] **T30** O `DraftingController` (design §5.10):
  - o `ViewOrientation` à sessão a cada mudança da câmera; o cursor por
    `Camera::planePoint` no `workPlane()`;
  - a barra de status com o cursor no UCS;
  - o pedido `Plan` chama `setPlanView` com a caixa do desenho;
  - a torção no JSON de vista (`view_state`), lida como 0 quando falta;
  - o predicado `keepEntity` pelas atribuições do modelo;
  - os textos novos por `tr()` (prompts, opções, mensagens com contagens e
    o MASSPROP).

  Testes do `app`: todo ID novo tem texto; as coordenadas da barra num UCS;
  o PLAN muda a câmera; a vista salva com torção; o REGION mantém uma
  linha com atribuição.
  Arquivos: `drafting_controller.hpp`, `drafting_controller.cpp`,
  `view_state.cpp`, `tests/unit/app_widgets/test_regions.cpp`.
  Cobre: 06, 07, 09, 10, 15, 32.
  Feito em 2026-12-12: o `Viewport` não tem sinal de câmera; o
  `ViewOrientation` vai à sessão antes de cada entrada (início, texto,
  ponto) e a cada movimento do cursor, que o `PointResolver` resolve no
  `workPlane()` da sessão (o mesmo cálculo do `planePoint`). O PLAN chama
  `setPlanView` com a caixa do desenho (sem desenho, a caixa padrão na
  origem). O `keepEntity` vem de `ModelController::hasAssignment`. Os
  textos dos IDs já estavam desde a T25; o teste de "todo ID tem texto"
  passou aos últimos enumeradores novos. Na troca do UCS atual o
  controlador avisa o dock (`currentUcsChanged`) e redesenha o ícone.
- [x] **T31** O modelo e a malha: `ModelController::targetsFrom` e o MESH
  ignoram as regiões com `RegionsIgnored`; uma região nova deixa a malha
  desatualizada.

  Testes do `app`: uma atribuição e um MESH com regiões na seleção; o
  aviso de malha desatualizada depois de um REGION.
  Arquivos: `model_controller.cpp`, `tests/unit/app_widgets/test_regions.cpp`.
  Cobre: 28.
  Feito em 2026-12-12: o `line_mesher` já deixava as regiões de fora
  (fase 3); o MESH avisa com `regionsIgnored` (em `line_mesh_text`) e a
  atribuição pelo `selectedTargets` do `MainWindow` avisa na barra de
  status. A malha desatualizada vem da `geometryRevision`, que avança com
  as regiões.
- [x] **T32** [P] As propriedades das regiões: camada e cor editáveis;
  área, perímetro, número de furos e centroide (no UCS) só leitura.

  Testes do `app`: os campos de uma região; a troca da camada como um
  passo do desfazer; numa seleção mista, só os campos comuns.
  Arquivos: `fields.hpp`, `fields.cpp`, `property_panel.cpp`,
  `tests/unit/app_widgets/test_regions.cpp`.
  Cobre: 27.
  Feito em 2026-12-12: só o `fields.cpp` mudou (o painel já mostra os
  campos de dados como texto); área e perímetro pelo `areaOf`. Numa
  seleção com regiões e outras entidades, só Tipo, Camada e Cor.
- [x] **T33** O dock de UCS com nome: `UcsModel` e `UcsPanel` (nome
  editável, origem e eixos só leitura, Set Current e Delete, o atual em
  negrito, "World" e "Unnamed"); as recusas na barra de status; o
  renomear e o apagar no desfazer.

  Testes do `app`: a lista depois de um Save; renomear, apagar e tornar
  atual; cada recusa; o desfazer.
  Arquivos: `ucs_model.hpp`, `ucs_model.cpp`, `ucs_panel.hpp`,
  `ucs_panel.cpp`, `main_window.cpp`, `src/app/CMakeLists.txt`,
  `tests/unit/app_widgets/test_regions.cpp`.
  Cobre: 33, 34.
  Feito em 2026-12-12: a linha "World" é sempre a primeira; "Unnamed"
  aparece quando o atual não é o World nem um com nome. O Set Current vai
  à sessão como `UCS W` ou `UCS NA R nome` (`makeUcsCurrent`), para o
  Previous continuar valendo e ficar fora do desfazer. O dock abre por
  Tools ▸ UCS ▸ Named UCS... .
- [x] **T34** Os menus: Tools ▸ UCS (World, Origin, 3 Point, Object, View,
  Previous, Named UCS...), View ▸ Plan View (Current UCS, World), Draw ▸
  Region, Modify ▸ Region Booleans (Union, Subtract, Intersect), Tools ▸
  Inquiry ▸ Region/Mass Properties; os textos dos menus no
  `femapp_pt_BR.ts`.

  Testes do `app`: os menus e cada ação inicia o seu comando.
  Arquivos: `main_window.cpp`, `main_window.hpp`, `i18n/femapp_pt_BR.ts`,
  `tests/unit/app_widgets/test_regions.cpp`.
  Cobre: 32.
  Feito em 2026-12-12: o "&View" da opção do UCS leva o comentário de
  desambiguação "UCS option" (o menu View já tinha tradução). Os testes
  dos menus Draw, Modify e Inquiry da 016 a 018 passaram a incluir os
  itens novos.

## Fase 7 — Medidas, roteiro e documentação

- [x] **T35** `bench_regions` em Release, o melhor de três: REGION de 10 mil
  trechos em 1 mil laços; booleana de duas regiões de 1 mil trechos; a
  geometria de 1 mil regiões com 100 mil trechos; os números registrados
  aqui.

  Arquivos: `tests/perf/bench_regions.cpp`, `tests/CMakeLists.txt`.
  Cobre: N03, N04.
  Feito em 2026-12-12, Release no Windows (MSVC), o melhor de três: REGION
  de 10 mil retas em 1 mil laços (decágonos): 109 ms (1 000 regiões);
  UNION de dois polígonos de 1 mil lados sobrepostos: 328 ms, SUBTRACT
  301 ms, INTERSECT 297 ms (uma parte cada); a geometria de 1 mil regiões
  de 100 lados (100 mil trechos): os triângulos do preenchimento à flecha
  da tela, 61,3 ms (98 mil), e as curvas das bordas, 6,1 ms. Uma rodada
  anterior deu 81 ms no REGION e de 322 a 354 ms nas booleanas. Os dois
  limites do NFR-019-03 (1 s) ficam com folga; os 30 FPS do NFR-019-04 na
  órbita ficam para o roteiro manual (T36), já que a geometria é montada
  uma vez por revisão, não por quadro. O build Release mostrou um C4456
  em `point_resolver.cpp` (o lambda `direction` da T05 escondido por uma
  variável da 016); o lambda virou `localDirection`.
- [ ] **T36** [M] Roteiro manual (AC-10): num pórtico 3D, um UCS por três
  pontos numa face inclinada; desenhar e cotar nela; salvar o UCS com nome
  e voltar a ele; o PLAN; regiões com furos, as booleanas, o MASSPROP, o
  EXPLODE; salvar e reabrir; as linhas no plano visíveis sobre o
  preenchimento; os 30 FPS com 1 mil regiões.
  Cobre: 01 a 34, N04.

  Adiado em 2026-12-12, como os roteiros da 009 à 018: fica para a sessão
  de testes manuais, registrado no roadmap (pendências). A feature segue em
  `implementando` até ele.
- [x] **T37** A documentação: `architecture.md` (os UCS e o plano de
  trabalho, as regiões e a ponte com o OCCT, o preenchimento e o ícone, os
  menus e o dock, a versão 4) e o README (os comandos novos, os UCS e as
  regiões).

  Arquivos: `specs/architecture.md`, `README.md`.
  Feito em 2026-12-12: §3a (UCS, plano de trabalho, regiões e a ponte com
  o OCCT, com os números do `bench_regions`), §4 (torção, preenchimento,
  ícone e seleção), §5 (cursor e PLAN, o dock, os menus, o modelo e as
  propriedades) e §6 (versão 4). No README, os comandos UCS, PLAN,
  REGION, as booleanas e MASSPROP, o parágrafo dos UCS e das regiões, e o
  plano do mouse, que deixou de ser sempre o Z = 0.

## Fase 8 — Fechamento

- [x] **T90** Build e testes verdes nos presets das três plataformas (CI)
  Primeiro CI (run 73, 2026-12-12, com a 016 à 019 juntas): Windows e
  formato verdes; Linux (gcc, clang, cobertura) parou no build, porque o
  sinal `Viewport::entityPicked` da 017 levava um `geom::EntityId`, que o
  moc não serializa no Linux (enum de `unsigned long`) — passou a levar
  `quint64`, como os IDs da 010 e da 012. O macOS falhou no teste da 016
  das interseções de polilinhas com arcos: os dois sorteios num mesmo
  argumento davam pares diferentes no clang, e um deles achou um defeito do
  caminho geral da 015 (dois pontos de uma curva que roça a outra no mesmo
  par de passos; design 015 §5.3, passo 3, revisado). O teste sorteia em
  ordem fixa, e o `test_curve_algorithms` ganhou o caso da reta que roça o
  círculo. O `bench_curves` em Release: 81 → 86 µs por par de círculos
  (+6%), com 13 894 pontos em vez de 13 890.
  Segundo CI (run 74): os builds e os testes das três plataformas e a
  cobertura verdes; só o `clang-tidy` 19 do Linux falhou, com 40 achados
  da 016 à 019 que o `clang-tidy` local não vê: acessos a `optional` que
  só o `REQUIRE` ou um invariante garantem (nos testes, o `checked` que
  outros testes já usam; no código, o valor conferido num local), campos
  sem valor inicial, o preenchimento da `DrawingGpu::Impl` (os membros
  reordenados) e um laço do `bench_drafting`.
  CI verde em `dd9f2da` (run 75, 2026-12-12): Windows, macOS, Linux gcc e
  clang (com o clang-tidy 19), cobertura e formatação.
- [x] **T91** `clang-format` e `clang-tidy` sem pendências; `core`, `geom`,
  `mesher`, `setup` e `io` sem headers do Qt (`check_no_qt_includes`) e
  `geom` sem OCCT nos headers (`check_no_occt_in_public_headers`). Cobre: 31.
  Feito em 2026-12-12: os 82 arquivos `.cpp`/`.hpp` mudados na 019 passam
  pelo `clang-format`; o `clang-tidy` rodou nos 61 `.cpp` mudados, sem
  avisos; o g++ 13 com `-Werror -O2` compila todos. O `bench_regions` deu
  um falso positivo de `-Wmaybe-uninitialized` do variant das entidades
  (o mesmo dos testes do `core`) e ganhou o mesmo `pragma`; o
  `occt_region.cpp` só passa no MinGW com `_USE_MATH_DEFINES`, porque os
  headers do OCCT usam `M_PI`, que a glibc do Linux define e o MinGW em
  modo estrito não (o CI confere). `check_no_qt_includes` e
  `check_no_occt_in_public_headers` passam no `ctest` (1177 testes, todos
  verdes, no preset `dev` do Windows).
- [x] **T92** Conferir todos os critérios de aceite de `requirements.md`,
  com a cobertura de `geom` ≥ 80% no CI. Cobre: N05.
  Conferido em 2026-12-12:
  - AC-1: `test_ucs.cpp` e `test_ucs_commands.cpp` (cada opção, as recusas,
    o Previous, os nomes, o UCS fora do desfazer) e `test_command_input.cpp`
    (as coordenadas e o `*` num UCS girado).
  - AC-2: `test_point_resolver.cpp`, `test_draw_commands.cpp` e
    `test_dimension_commands.cpp` (o cursor, a grade, o ortogonal e o polar
    no plano; as entidades e a cota num UCS inclinado; o World da 018).
  - AC-3: `test_drawing_detail.cpp` (o ícone), `test_camera.cpp` (a torção e
    o `setPlanView`) e `test_regions.cpp` do `app` (a barra de status e o
    PLAN).
  - AC-4: `test_region.cpp` e `test_region_commands.cpp` (círculo,
    polilinha, cadeias, furos e ilhas, as recusas com as contagens, as
    origens apagadas, pela opção e pela atribuição).
  - AC-5: `test_region_boolean.cpp` e `test_region_commands.cpp` (áreas
    exatas, arcos preservados, lado comum, resultado em partes, fora do
    plano, vazio, um passo do desfazer).
  - AC-6: `test_region.cpp`, `test_measure_commands.cpp` e `test_regions.cpp`
    do `app` (AREA e MASSPROP, o conjunto coplanar e a recusa, o painel).
  - AC-7: `test_drawing_detail.cpp`, `test_drawing_picker.cpp` e
    `test_region_commands.cpp` (preenchimento, seleção fora e dentro dos
    furos, snaps, transformações, grip, EXPLODE, os comandos que as deixam
    de fora).
  - AC-8: `test_regions.cpp`, `test_drafting_commands.cpp` e
    `test_dimensions.cpp` do `app` (menus, o painel de UCS, MESH e
    atribuições, a malha desatualizada, o desfazer).
  - AC-9: `test_project_v4.cpp` (os dois formatos, a versão 3, a versão 5).
  - AC-11: os números da T35; `check_no_qt_includes` e
    `check_no_occt_in_public_headers` no CI; a cobertura de linhas de `geom`
    no CI em 92,8% (12 269 de 13 216).
  - AC-10 fica com o roteiro manual (T36), adiado.
- [ ] **T93** Atualizar `specs/roadmap.md` (status) e documentação afetada
  Aguarda a T36. Feito por ora (2026-12-12): a 019 fica em `implementando`,
  e o roadmap lista a 019 T36 (com o AC-10 e o NFR-019-04) entre os
  roteiros manuais adiados; a documentação é a da T37.

## Matriz de rastreabilidade

| Requisito | Tarefas | Testes |
|-----------|---------|--------|
| REQ-019-01 | T01, T02 | `test_ucs.cpp` |
| REQ-019-02 | T08, T09 | `test_ucs.cpp`, `test_ucs_commands.cpp` |
| REQ-019-03 | T01, T08, T09 | `test_ucs.cpp`, `test_ucs_commands.cpp` |
| REQ-019-04 | T09 | `test_ucs_commands.cpp` |
| REQ-019-05 | T02, T10 | `test_ucs.cpp`, `test_ucs_commands.cpp` |
| REQ-019-06 | T04, T30 | `test_command_input.cpp`, `test_regions.cpp` (app) |
| REQ-019-07 | T03, T05, T06, T30 | `test_ucs.cpp`, `test_point_resolver.cpp`, `test_commands.cpp`, `test_regions.cpp` (app) |
| REQ-019-08 | T07 | `test_draw_commands.cpp`, `test_dimension_commands.cpp` |
| REQ-019-09 | T29, T30 | `test_drawing_detail.cpp`, `test_regions.cpp` (app) |
| REQ-019-10 | T11, T26, T30 | `test_ucs_commands.cpp`, `test_camera.cpp`, `test_regions.cpp` (app) |
| REQ-019-11 | T02, T09 | `test_ucs.cpp`, `test_ucs_commands.cpp` |
| REQ-019-12 | T12 | `test_region.cpp` |
| REQ-019-13 | T14, T15, T19 | `test_region.cpp`, `test_region_commands.cpp` |
| REQ-019-14 | T14, T15, T19 | `test_region.cpp`, `test_region_commands.cpp` |
| REQ-019-15 | T19, T30 | `test_region_commands.cpp`, `test_regions.cpp` (app) |
| REQ-019-16 | T18, T20 | `test_region_boolean.cpp`, `test_region_commands.cpp` |
| REQ-019-17 | T18, T20 | `test_region_boolean.cpp`, `test_region_commands.cpp` |
| REQ-019-18 | T17, T18 | `test_region_boolean.cpp` |
| REQ-019-19 | T13, T21 | `test_region.cpp`, `test_region_commands.cpp`, `test_measure_commands.cpp` |
| REQ-019-20 | T13, T21 | `test_region.cpp`, `test_region_commands.cpp` |
| REQ-019-21 | T16, T27 | `test_region.cpp`, `test_drawing_detail.cpp` |
| REQ-019-22 | T28 | `test_drawing_picker.cpp` |
| REQ-019-23 | T23 | `test_point_resolver.cpp` |
| REQ-019-24 | T22, T23 | `test_region_commands.cpp`, `test_point_resolver.cpp` |
| REQ-019-25 | T12, T22 | `test_region.cpp`, `test_region_commands.cpp` |
| REQ-019-26 | T24 | `test_region_commands.cpp` |
| REQ-019-27 | T32 | `test_regions.cpp` (app) |
| REQ-019-28 | T12, T31 | `test_region.cpp`, `test_regions.cpp` (app) |
| REQ-019-29 | T25 | `test_project_v4.cpp` |
| REQ-019-30 | T25 | `test_project_v4.cpp` |
| REQ-019-31 | T17, T91 | `check_no_qt_includes`, `check_no_occt_in_public_headers` |
| REQ-019-32 | T30, T34 | `test_regions.cpp` (app) |
| REQ-019-33 | T33 | `test_regions.cpp` (app) |
| REQ-019-34 | T02, T10, T19, T20, T22, T33 | `test_ucs.cpp`, `test_ucs_commands.cpp`, `test_region_commands.cpp`, `test_regions.cpp` (app) |
| NFR-019-01 | T01, T04 | `test_ucs.cpp`, `test_command_input.cpp` |
| NFR-019-02 | T13, T18 | `test_region.cpp`, `test_region_boolean.cpp` |
| NFR-019-03 | T35 | `bench_regions.cpp` |
| NFR-019-04 | T35, T36 | `bench_regions.cpp`; roteiro manual |
| NFR-019-05 | T92 | job de cobertura no CI |
