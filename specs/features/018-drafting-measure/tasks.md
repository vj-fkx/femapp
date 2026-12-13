# Tarefas — 018 drafting-measure

Status: em andamento
Design: [design.md](design.md) · Requisitos: [requirements.md](requirements.md) · ADR: [0016](../../decisions/0016-cotas-associativas.md)

Regras:
- Uma tarefa = uma mudança pequena, compilável e testável.
- Testes vêm antes ou junto da implementação que verificam.
- `[P]` marca tarefas que podem ser feitas em paralelo com a anterior.
- `[M]` marca roteiros manuais na interface.
- Marque `[x]` somente com build e testes passando.
- Os IDs abaixo omitem o prefixo: `01` significa `REQ-018-01`; `N01`
  significa `NFR-018-01`.
- Em toda tarefa, as suítes da 001 a 017 continuam passando sem mudar o que
  verificam, inclusive os comandos da 005, 016 e 017, as impressões
  digitais da malha e os arquivos `frame_v1` e `frame_v2`.
- Antes de cada commit: clang-format, o g++ 13 com `-Wall -Wextra
  -Wpedantic -Werror -O2` e o clang-tidy nos arquivos alterados; `geom`
  sem headers do Qt.
- As tolerâncias são as do design §8: 1e-12 relativo nas fórmulas
  fechadas; elipse e spline a 1e-9; 1e-9 × a diagonal longe da origem.

## Fase 1 — Base

- [x] **T01** A entidade cota no `EntityShape` (design §4.1, ADR 0016):
  - `DimStyleId`, `DimensionKind`, `Anchor`, `DimensionGraphics` e
    `DimensionEntity`; o `Grip` desce de `modify.hpp` para `drawing.hpp`;
  - o caso da cota em cada `std::visit`: sem curva (`curveOf` nulo),
    `segmentsOf` dá as linhas da `graphics`, sem grips por enquanto, e os
    módulos que só querem curvas a ignoram: `PointResolver`, `EdgeSet`,
    `meshLines`, a seção desenhada e o `setup`.

  Testes: um desenho com uma cota (geometria posta à mão): a malha, os
  snaps e o `EdgeSet` são os mesmos sem ela.
  Arquivos: `drawing.hpp`, `modify.hpp`, `curve.cpp`, `drawing.cpp`,
  `grips.cpp`, `point_resolver.cpp`, `trim_extend.cpp`,
  `src/mesher/line_mesher.cpp`, `src/setup/build.cpp`,
  `src/app/section_geometry.cpp`, `tests/unit/geom/test_dimension_edit.cpp`.
  Cobre: 06, 18, 31.
  Feito em 2026-12-11: `isDimension` e `mapPoints` em `drawing.hpp`;
  `translated` e `transformed` levam todos os pontos (e o plano); `segmentsOf`
  dá as linhas da `graphics` e as caixas (`bounds`) a deixam de fora; sem grips
  (`stretchGrip` recusa); `offsetOf` dá Vanishes; `fields.cpp` mostra o tipo
  "Dimension" (os dados vêm na T28); `writeShape` recusa até o formato v3
  (T23). `section_geometry.cpp` e `setup/build.cpp` não precisaram mudar: a
  seção já recusa o que não é polilinha fechada, e o `setup` só vê os
  elementos da malha. Testes: `test_dimension_edit.cpp` (snaps, `EdgeSet`,
  `bounds`, movimento) e um caso em `test_line_mesher.cpp` (a malha igual, e
  só a cota pedida dá NoLines). 1016 testes passando, clang-tidy limpo, g++
  limpo.
- [x] **T02** A tabela de estilos no `Drawing` (design §4.2, §5.2):
  - `DimStyle`, `dimStyles`, `findDimStyle`, `currentDimStyle`,
    `nextDimStyleId`; o "Standard" com ID 0;
  - `DrawingEdit::stylesRemoved/stylesAdded/currentStyle` no `apply`, no
    `revert`, no `append` e no `empty`;
  - `restore` com os estilos e o atual (e a versão sem eles, só o
    "Standard").

  Testes: aplicar e desfazer estilos e o atual; o `restore`.
  Arquivos: `drawing.hpp`, `drawing.cpp`, `dim_style.hpp`,
  `tests/unit/geom/test_dim_style.cpp`.
  Cobre: 25.
  Feito em 2026-12-11: `DimStyle` no `drawing.hpp` (o "Standard" com ID 0),
  `dimStyles`, `findDimStyle` por ID e por nome, `currentDimStyle`,
  `nextDimStyleId`; `stylesRemoved/stylesAdded/currentStyle` no `apply`,
  `revert`, `append` e `empty`; o `restore` de seis argumentos. Testes em
  `test_dim_style.cpp`.
- [x] **T03** [P] A `geometryRevision` (design §5.8): avança e volta como a
  `revision`, só quando o edit mexe em entidades que não são cotas ou nas
  camadas.

  Testes: uma edição só de cotas, só de estilos, uma de linhas, e o
  desfazer de cada uma.
  Arquivos: `drawing.hpp`, `drawing.cpp`, `tests/unit/geom/test_drawing.cpp`.
  Cobre: 33.
  Feito em 2026-12-11: a `geometryRevision` com a pilha própria
  (`m_earlierGeometry`), que só anda com `changesGeometry`. Testes em
  `test_drawing.cpp`.
- [x] **T04** O índice `dimensionsOn` e as cópias no `DrawingEdit`
  (design §4.2, §5.3):
  - o índice entidade → cotas, mantido no `insert` e no `erase`;
  - `DrawingEdit::copies`, concatenado no `append` e ignorado no `apply`.

  Testes: o índice depois de acrescentar, mudar, apagar e desfazer.
  Arquivos: `drawing.hpp`, `drawing.cpp`, `tests/unit/geom/test_drawing.cpp`.
  Cobre: 20, 23 (a base).
  Feito em 2026-12-11: o índice `dimensionsOn` no `insert`/`erase`;
  `DrawingEdit::copies` (pares origem → cópia) no `append`. Testes em
  `test_drawing.cpp`.
- [x] **T05** [P] A fonte de traços (design §5.5): `strokeGlyph` e
  `strokeText`, ASCII 32 a 126 mais °, ±, Ø, ², ³ e µ, "?" para o resto.

  Testes: todo glifo dentro da grade e com avanço positivo; a largura de um
  texto é a soma; UTF-8 com os especiais; o desconhecido.
  Arquivos: `stroke_font.hpp`, `stroke_font.cpp`,
  `tests/unit/geom/test_stroke_font.cpp`.
  Cobre: 13.
  Feito em 2026-12-11: `stroke_font.*` com ASCII, °, ±, Ø, ², ³ e µ; "?" para
  o resto. Testes em `test_stroke_font.cpp`.
- [x] **T06** [P] As medições puras (design §4.4, §5.6): `distanceBetween`,
  `areaOf` de pontos e de entidades (círculo, elipse, arco, arco de elipse,
  polilinha com bulges, spline), `angleBetween`, e as recusas.

  Testes: contra as fórmulas fechadas, em 3D e transladado para 1e6; não
  plano; a entidade aberta fechada pela corda.
  Arquivos: `measure.hpp`, `measure.cpp`, `tests/unit/geom/test_measure.cpp`.
  Cobre: 01, 02, 03, 04, N01.
  Feito em 2026-12-11: `measure.*` com as recusas em `MeasureError`. Testes
  em `test_measure.cpp`.
## Fase 2 — A cota em `geom`

- [x] **T07** Medida, texto e plano (design §5.1): `measureOf`, `textOf`,
  `dimensionPlane` e `StandardPlane`.

  Testes: os cinco tipos (decimais, escala, prefixo, sufixo, "<>", R e Ø, o
  replemento do ângulo); o plano das seis vistas e o de nenhuma.
  Arquivos: `dimension.hpp`, `dimension.cpp`, `tests/unit/geom/test_dimension.cpp`.
  Cobre: 06, 11, 12.
  Feito em 2026-12-11: `dimension.*`: `StandardPlane`, `dimensionPlane`,
  `measureOf`, `formatMeasure`, `textOf`. Testes em `test_dimension.cpp`.
- [x] **T08** A geometria derivada da linear e da alinhada (design §5.4):
  chamadas com afastamento e prolongamento, linha de cota, setas, texto
  sobre a linha ou no meio, legível, as setas e o texto para fora quando
  não cabem, `textAt` e `textAngle`.

  Testes: as posições contra o desenho à mão; o texto legível nas seis
  vistas; o caso que não cabe.
  Arquivos: `dimension.cpp`, `tests/unit/geom/test_dimension.cpp`.
  Cobre: 13, 14.
  Feito em 2026-12-11: `dimensionGraphics` da linear e da alinhada, com
  `refreshGraphics`. Testes em `test_dimension.cpp`.
- [x] **T09** A geometria derivada da angular, do raio e do diâmetro
  (design §5.4).

  Testes: o arco de cota e as setas nos dois setores; as radiais por
  dentro e por fora da curva.
  Arquivos: `dimension.cpp`, `tests/unit/geom/test_dimension.cpp`.
  Cobre: 09, 10, 13.
  Feito em 2026-12-11: `dimensionGraphics` da angular e das radiais. Testes
  em `test_dimension.cpp`.
- [x] **T10** As mudanças da tabela de estilos (design §4.2, §5.2):
  `addDimStyle`, `changeDimStyle` (com as cotas do estilo refeitas no
  mesmo edit), `deleteDimStyle`, `setCurrentDimStyle`, `assignDimStyle`,
  `assignDimText` e as recusas.

  Testes: cada mudança e o desfazer; cada recusa sem mudar nada; as cotas
  refeitas.
  Arquivos: `dim_style.hpp`, `dim_style.cpp`, `tests/unit/geom/test_dim_style.cpp`.
  Cobre: 25, 26, 27, 28.
  Feito em 2026-12-11: `dim_style.*` com `styleOf` e
  `refreshGraphics(Entity&, const Drawing&)`. Testes em `test_dim_style.cpp`.
- [x] **T11** Grips e transformações das cotas (design §5.4):
  - `gripsOf`: as origens, a linha e o texto; `stretchGrip` de cada um (a
    linha e o texto só mudam a posição);
  - `transformed` dos pontos e do plano; no espelho, o plano refeito sem
    inverter a normal.

  Testes: os grips de cada tipo; o arrasto de cada grip; ROTATE, SCALE e
  MIRROR de uma cota, com o texto legível.
  Arquivos: `grips.cpp`, `transform.cpp`, `tests/unit/geom/test_dimension.cpp`.
  Cobre: 15, 16.
  Feito em 2026-12-11: quatro grips numa linear/alinhada (as origens, a linha
  e o texto); o caso da T01 em `test_dimension_edit.cpp` passou a esperar 4.
  Testes em `test_dimension.cpp`.
## Fase 3 — A associação

- [x] **T12** As âncoras (design §4.3): `SnapSource` no `ResolvedPoint`,
  `anchorAt` e `evaluate` (grip, interseção mais próxima, radial).

  Testes: a âncora de cada snap (ponta, meio, vértice, centro, interseção,
  ponto, ponto de spline) e nenhuma para o mais próximo e o ponto sem
  snap; `evaluate` depois de mudar a entidade, e nulo quando o ponto some.
  Arquivos: `point_resolver.*`, `associate.hpp`, `associate.cpp`,
  `tests/unit/geom/test_associate.cpp`.
  Cobre: 19.
  Feito em 2026-12-11: `SnapSource` no `ResolvedPoint`; `anchorAt`,
  `radialAnchor` e `evaluate` em `associate.*`. Testes em
  `test_associate.cpp`.
- [x] **T13** `followDimensions` sem linhagem (design §5.3, passos 1, 4 a
  7) e o gancho no `SessionContext::apply`, com a mensagem
  `Disassociated`.

  Testes: uma cota nas pontas de uma linha segue MOVE, ROTATE, SCALE e o
  grip da linha, num só passo do desfazer; a linha e o texto arrastados;
  apagar a linha desassocia só as suas origens; a cota movida sozinha perde
  a âncora; uma cota não tocada fica fora do edit.
  Arquivos: `associate.cpp`, `commands.cpp`, `tests/unit/geom/test_associate.cpp`.
  Cobre: 20, 22.
  Feito em 2026-12-11: `followDimensions` (passos 1, 4 a 7; o passo 5 mantém
  a âncora que ainda dá a origem, o que permite a reassociação pelo grip)
  chamado no `SessionContext::apply`. Testes em `test_associate.cpp`.
- [x] **T14** A linhagem em `followDimensions` (design §5.3, passo 3).

  Testes: TRIM da ponta e do meio, EXPLODE e JOIN com cotas nas pontas e
  nos vértices; o caso sem candidata desassocia.
  Arquivos: `associate.cpp`, `tests/unit/geom/test_associate.cpp`.
  Cobre: 21, 22.
  Feito em 2026-12-11: a linhagem com o ID que ficou à frente das peças (um
  JOIN não perde a entidade que manteve o ID). Um círculo aparado perde as
  duas âncoras de quadrante. Testes em `test_associate.cpp`.
- [x] **T15** As cópias (design §5.3, passo 2): COPY, ROTATE e SCALE com
  Copy, MIRROR sem apagar, ARRAYRECT, ARRAYPOLAR e o grip com Copy
  registram `copies`; `followDimensions` associa as cópias às cópias.

  Testes: cada comando com a cota e a linha juntas, e a cota sozinha.
  Arquivos: `modify_commands.cpp`, `grip_command.cpp`, `associate.cpp`,
  `tests/unit/geom/test_associate.cpp`.
  Cobre: 23.
  Feito em 2026-12-11: `copies` em COPY, ROTATE/SCALE/MIRROR com cópia, nas
  matrizes e nas duas cópias do grip. Testes em `test_associate.cpp` (COPY,
  MIRROR, ROTATE C, ARRAYRECT, ARRAYPOLAR, grip com Copy e a cota copiada
  sozinha).
## Fase 4 — Os comandos

- [x] **T16** As entradas novas da sessão (design §4.5):
  - os `CommandName`, `PromptId`, `OptionId` e `MessageId` novos, com os
    atalhos;
  - `Message::values`; `feedPoint` com a âncora; `setWorkPlane`;
  - DIMSTYLE como pedido ao `app`.

  Testes: os nomes e atalhos; a âncora chega ao comando; um ponto digitado
  não tem âncora.
  Arquivos: `commands.hpp`, `commands.cpp`, `command_input.cpp`,
  `detail/draft_command.hpp`, `tests/unit/geom/test_commands.cpp`.
  Cobre: 19, 32 (a base).
  Feito em 2026-12-11: `DraftCommand::wantsText/feedText` para o texto cru da
  cota (o `InputKind::Text` também é das seleções); `Context::report`,
  `pointAnchor`, `workPlane`; `skipDimensions`. Testes em
  `test_command_input.cpp` e `test_commands.cpp`.
- [x] **T17** DIST, MEASUREGEOM e AREA (design §5.6).

  Testes: pela sessão, com os valores nas mensagens; as quatro opções da
  MEASUREGEOM e Exit; AREA por pontos, Object, Add e Subtract; nenhum
  edit nem passo do desfazer.
  Arquivos: `measure_commands.cpp`, `tests/unit/geom/test_measure_commands.cpp`.
  Cobre: 01, 02, 03, 04, 05.
  Feito em 2026-12-11: `measure_commands.cpp`. Testes em
  `test_measure_commands.cpp`.
- [x] **T18** DIMLINEAR e DIMALIGNED (design §5.7).

  Testes: por pontos e por objeto (linha, trecho de polilinha, arco); as
  opções Text, Angle, Horizontal, Vertical e Rotated; horizontal ou
  vertical pelo cursor; o plano da vista; as âncoras dos snaps;
  `ZeroLength`; a pré-visualização; um passo do desfazer.
  Arquivos: `dimension_commands.cpp`, `tests/unit/geom/test_dimension_commands.cpp`.
  Cobre: 07, 08, 11, 12, 19, 33.
  Feito em 2026-12-11: `dimension_commands.cpp`; `DimensionCreated` leva
  {medida, tipo}. Testes em `test_dimension_commands.cpp`.
- [x] **T19** DIMANGULAR (design §5.7).

  Testes: duas linhas (os quatro setores pelo ponto do arco), um arco, um
  círculo por dois pontos, vértice e dois pontos; paralelas recusadas; as
  âncoras.
  Arquivos: `dimension_commands.cpp`, `tests/unit/geom/test_dimension_commands.cpp`.
  Cobre: 09.
  Feito em 2026-12-11: os braços escolhidos ao posicionar pelo setor do ponto
  do arco. Testes em `test_dimension_commands.cpp`.
- [x] **T20** DIMRADIUS e DIMDIAMETER (design §5.7).

  Testes: arco, círculo e trecho em arco de polilinha; outro objeto
  recusado; a âncora radial segue o círculo escalado.
  Arquivos: `dimension_commands.cpp`, `tests/unit/geom/test_dimension_commands.cpp`.
  Cobre: 10.
  Feito em 2026-12-11: o texto do lado do cursor, com a âncora radial. Testes
  em `test_dimension_commands.cpp`.
- [x] **T21** DIMREASSOCIATE, DIMDISASSOCIATE e a reassociação pelo grip.

  Testes: reassociar uma origem livre pelo snap, pular com Enter;
  desassociar todas; o grip de uma origem levado a um snap associa, e sem
  snap desassocia.
  Arquivos: `dimension_commands.cpp`, `grip_command.cpp`,
  `tests/unit/geom/test_dimension_commands.cpp`.
  Cobre: 24.
  Feito em 2026-12-11: `AssociationCommand` para os dois; o grip de uma
  origem grava `pointAnchor()`. Testes em `test_dimension_commands.cpp`.
- [x] **T22** As cotas nos comandos de edição (design §7): MOVE, COPY,
  ROTATE, SCALE, MIRROR, ERASE e as matrizes as levam; TRIM, EXTEND,
  OFFSET, FILLET, CHAMFER, JOIN e EXPLODE as deixam de fora com
  `DimensionsSkipped` e a contagem, e nunca como arestas.

  Testes: cada comando com uma seleção que tem cotas.
  Arquivos: `modify_commands.cpp`, `trim_commands.cpp`,
  `offset_commands.cpp`, `tests/unit/geom/test_dimension_edit.cpp`.
  Cobre: 16.
  Feito em 2026-12-11: JOIN e EXPLODE com `skipDimensions`; OFFSET,
  FILLET/CHAMFER e TRIM/EXTEND recusam a cota com `DimensionsSkipped`. Testes
  em `test_dimension_edit.cpp`.
## Fase 5 — O arquivo

- [x] **T23** O projeto na versão 3 (design §5.9):
  - as cotas, os estilos e o estilo atual nos dois formatos, com as
    conferências da leitura; a geometria refeita no `restore`;
  - `fromVersion2` na migração; `frame_v2` continua abrindo.

  Testes: um projeto com cotas, estilos e âncoras salvo e aberto nos dois
  formatos, idêntico na volta; `frame_v2` convertido com só o "Standard";
  versão 4 recusada; cada erro de leitura com o ponteiro.
  Arquivos: `src/io/project_model.cpp`, `src/io/project_migration.*`,
  `src/io/include/fem/io/project.hpp`, `tests/unit/io/test_project_v3.cpp`,
  `tests/data/project/…`.
  Cobre: 29, 30.
  Feito em 2026-12-11: `kProjectFormatVersion` e `kBinaryFormatVersion` 3;
  `fromVersion2` põe o "Standard"; as conferências com o ponteiro (estilo,
  âncoras, origens, normal); o `restore` refaz a geometria. Testes em
  `test_project_v3.cpp`; `test_project_file.cpp` compara o `frame_v2` pela
  árvore regravada.
## Fase 6 — A tela

- [x] **T24** O `render` (design §4.5):
  - `Camera::standardView()`;
  - o pipeline de triângulos do `DrawingGpu` com as setas, na cor da
    entidade e da seleção;
  - o `DrawingPicker` escolhe uma cota pelas linhas e pela caixa do texto,
    no clique, na janela e no cruzamento.

  Testes: a vista padrão antes e depois de uma órbita; os triângulos no
  buffer; a seleção de uma cota pelo texto, pela linha, por janela e por
  cruzamento.
  Arquivos: `camera.*`, `drawing_gpu.*`, `drawing_detail.cpp`,
  `drawing_picker.cpp`, `tests/unit/render/…`.
  Cobre: 12, 13, 15.
  Feito em 2026-12-11: `Camera::standardView()` sem estado;
  `detail::trianglesOf` e o pipeline de triângulos (o shader das linhas); o
  `DrawingPicker` com a caixa do texto no clique e as linhas e a caixa na
  janela e no cruzamento. Testes em `test_camera.cpp`,
  `test_drawing_detail.cpp` e `test_drawing_picker.cpp`.
## Fase 7 — O `app`

- [x] **T25** O `DraftingController` (design §4.5):
  - os textos novos por `tr()` (prompts, opções, mensagens com valores,
    as casas do estilo atual e a unidade de comprimento);
  - a âncora do cursor no `feedPoint`; o plano pela vista;
  - a `geometryRevision` no aviso da malha e no estado dos resultados
    (`ModelController`).

  Testes do `app`: todo ID novo tem texto; as medições com a unidade; uma
  cota nova não avisa malha desatualizada nem desatualiza um resultado.
  Arquivos: `drafting_controller.*`, `model_controller.cpp`,
  `tests/unit/app_widgets/test_dimensions.cpp`.
  Cobre: 05, 12, 19, 32, 33.
  Feito em 2026-12-11: `MeasureFormat` e `setLengthUnit` (ligado ao
  `documentChanged`); a âncora de `anchorAt` no `feedPoint`; `syncWorkPlane`
  antes de cada entrada; a `geometryRevision` no `LineMeshJob`, no aviso, no
  `ModelController` e na árvore; o `restore` do controlador leva os estilos.
  Testes em `test_dimensions.cpp` e os laços de `test_drafting_commands.cpp`.
- [x] **T26** Os menus: Dimension (Linear, Aligned, Angular, Radius,
  Diameter, Reassociate, Disassociate, Dimension Style) e Tools ▸ Inquiry
  (Distance, Radius, Angle, Area); os textos dos menus no
  `femapp_pt_BR.ts`.

  Testes do `app`: os menus e cada ação inicia o seu comando.
  Arquivos: `main_window.cpp`, `i18n/femapp_pt_BR.ts`,
  `tests/unit/app_widgets/test_dimensions.cpp`.
  Cobre: 32.
  Feito em 2026-12-11: Radius e Angle da Inquiry iniciam a MEASUREGEOM com a
  opção. Testes em `test_dimensions.cpp`.
- [x] **T27** O dock DIMSTYLE: `DimStyleModel` e `DimStylePanel`, com New,
  Delete, Set Current e os valores editáveis; as recusas na barra de
  status e no console; tudo na pilha de desfazer.

  Testes do `app`: criar, renomear, mudar um valor, apagar, tornar atual;
  cada recusa; o desfazer.
  Arquivos: `dim_style_model.*`, `dim_style_panel.*`, `main_window.cpp`,
  `src/app/CMakeLists.txt`, `tests/unit/app_widgets/test_dimensions.cpp`.
  Cobre: 26, 27.
  Feito em 2026-12-11: `dim_style_model.*` e `dim_style_panel.*`, o dock pelo
  `dimStylePanelRequested`. Testes em `test_dimensions.cpp`.
- [x] **T28** As propriedades e o modelo:
  - o `PropertyPanel` das cotas: tipo, medida, estilo e texto editáveis,
    camada, cor e a associação de cada origem;
  - `ModelController::targetsFrom` e as atribuições deixam as cotas de fora.

  Testes do `app`: as propriedades de uma cota, a troca do estilo e do
  texto como um passo do desfazer; uma atribuição com cotas na seleção.
  Arquivos: `property_panel.*`, `fields.cpp`, `model_controller.cpp`,
  `tests/unit/app_widgets/test_dimensions.cpp`.
  Cobre: 17, 18, 28.
  Feito em 2026-12-11: `EntityFieldRole::DimStyle` e `DimText`; Kind,
  Measure, Style, Text e "Origin N associated"; numa seleção mista com cotas
  só os campos comuns; `targetsFrom` tira as cotas. Testes em
  `test_dimensions.cpp`.
## Fase 8 — Medidas, roteiro e documentação

- [x] **T29** `bench_dimensions` em Release, o melhor de três: 100 mil
  trechos e 10 mil cotas associadas; a edição de uma entidade e o MOVE de
  todas, com e sem as cotas; a geometria das 10 mil cotas; os números
  registrados aqui.

  Arquivos: `tests/perf/bench_dimensions.cpp`, `tests/CMakeLists.txt`.
  Cobre: N02, N03.
  Feito em 2026-12-11 (Release, Windows, MSVC; o melhor de três):

  | Medida | Com as cotas | Sem | Diferença | Limite |
  |--------|--------------|-----|-----------|--------|
  | Edição de uma linha cotada | 8,73 ms | 8,29 ms | +0,43 ms | +10 ms |
  | MOVE de todas as 100 mil linhas | 174,5 ms | 84,9 ms | +89,6 ms | +500 ms |
  | Geometria de 10 mil cotas | 33,3 ms | — | — | 200 ms |

  A primeira medida do MOVE deu +2 080 ms: o `EditFacts` do
  `followDimensions` procurava cada cota no edit inteiro (`before`,
  `isCopy`, `copiesOf` e a linhagem). Agora ele indexa o edit por ID uma
  vez.
- [ ] **T30** [M] Roteiro manual (AC-8): cotar um pórtico 3D nas vistas
  Front e Top com os cinco tipos; editar a geometria (MOVE, grips, TRIM,
  EXPLODE, JOIN) e ver as cotas seguirem; medir com DIST, MEASUREGEOM e
  AREA; trocar o estilo; salvar e reabrir; os 30 FPS com 10 mil cotas.
  Cobre: 01 a 33, N03.

  Adiado em 2026-12-11, como os roteiros da 009 à 017: fica para a sessão
  de testes manuais, registrado no roadmap (pendências). A feature segue em
  `implementando` até ele.
- [x] **T31** A documentação: `architecture.md` (§3a com as cotas, os
  estilos, a fonte e a associação; §4 com os triângulos; §5 com os menus, o
  dock e as propriedades; §6 com a versão 3) e o README (os comandos, as
  cotas, os estilos e as medições).

  Arquivos: `specs/architecture.md`, `README.md`.
  Feito em 2026-12-11: `architecture.md` §3a, §4, §5 e §6 e o README
  (comandos e o parágrafo das cotas).
## Fase 9 — Fechamento

- [x] **T90** Build e testes verdes nos presets das três plataformas (CI)
  CI verde em `dd9f2da` (run 75, 2026-12-12), com a 016 à 019 juntas:
  Windows, macOS, Linux gcc e clang (com o clang-tidy 19), cobertura e
  formatação. Antes, as runs 73 e 74 pediram as correções registradas na
  T90 da 019 (o sinal `entityPicked` em `quint64`, o caminho geral das
  interseções e os achados do clang-tidy 19).
- [x] **T91** `clang-format` e `clang-tidy` sem pendências; `core`, `geom`,
  `mesher`, `setup` e `io` sem headers do Qt (`check_no_qt_includes`) e
  `geom` sem OCCT nos headers (`check_no_occt_in_public_headers`). Cobre: 31.
  Feito em 2026-12-11: os 73 arquivos `.cpp`/`.hpp` mudados na 018 passaram
  pelo `clang-format`; o `clang-tidy` rodou em todos os `.cpp` mudados e
  ficou sem avisos depois das correções; o g++ 13 com `-Werror -O2` compila
  todos; `check_no_qt_includes` e `check_no_occt_in_public_headers` passam
  no `ctest` (1093 testes, todos verdes, no preset `dev` do Windows).
- [x] **T92** Conferir todos os critérios de aceite de `requirements.md`,
  com a cobertura de `geom` ≥ 80% no CI. Cobre: N04.
  Conferido em 2026-12-12: os critérios automáticos pelos testes da matriz
  de rastreabilidade (todos os arquivos existem e passam no CI) e pelos
  benchmarks registrados na fase de medidas; a cobertura de linhas do CI (run 75): `geom` 92,8%. O AC-8 fica com o
  roteiro manual (T30), adiado.
- [ ] **T93** Atualizar `specs/roadmap.md` (status) e documentação afetada
  Aguarda a T30; o roadmap já a lista entre os roteiros manuais adiados.

## Matriz de rastreabilidade

| Requisito | Tarefas | Testes |
|-----------|---------|--------|
| REQ-018-01 | T06, T17 | `test_measure.cpp`, `test_measure_commands.cpp` |
| REQ-018-02 | T06, T17 | `test_measure.cpp`, `test_measure_commands.cpp` |
| REQ-018-03 | T06, T17 | `test_measure.cpp`, `test_measure_commands.cpp` |
| REQ-018-04 | T06, T17 | `test_measure.cpp`, `test_measure_commands.cpp` |
| REQ-018-05 | T17, T25 | `test_measure_commands.cpp`, `test_dimensions.cpp` (app) |
| REQ-018-06 | T01, T07 | `test_dimension_edit.cpp`, `test_dimension.cpp` |
| REQ-018-07 | T18 | `test_dimension_commands.cpp` |
| REQ-018-08 | T18 | `test_dimension_commands.cpp` |
| REQ-018-09 | T09, T19 | `test_dimension.cpp`, `test_dimension_commands.cpp` |
| REQ-018-10 | T09, T20 | `test_dimension.cpp`, `test_dimension_commands.cpp` |
| REQ-018-11 | T07, T18 | `test_dimension.cpp`, `test_dimension_commands.cpp` |
| REQ-018-12 | T07, T18, T24, T25 | `test_dimension.cpp`, `test_dimension_commands.cpp`, render, app |
| REQ-018-13 | T05, T08, T09, T24 | `test_stroke_font.cpp`, `test_dimension.cpp`, render |
| REQ-018-14 | T08 | `test_dimension.cpp` |
| REQ-018-15 | T11, T24 | `test_dimension.cpp`, `test_drawing_picker.cpp` |
| REQ-018-16 | T11, T22 | `test_dimension.cpp`, `test_dimension_edit.cpp` |
| REQ-018-17 | T28 | `test_dimensions.cpp` (app) |
| REQ-018-18 | T01, T28 | `test_dimension_edit.cpp`, `test_dimensions.cpp` (app) |
| REQ-018-19 | T12, T16, T18, T25 | `test_associate.cpp`, `test_commands.cpp`, `test_dimension_commands.cpp` |
| REQ-018-20 | T04, T13 | `test_drawing.cpp`, `test_associate.cpp` |
| REQ-018-21 | T14 | `test_associate.cpp` |
| REQ-018-22 | T13, T14 | `test_associate.cpp` |
| REQ-018-23 | T04, T15 | `test_drawing.cpp`, `test_associate.cpp` |
| REQ-018-24 | T21 | `test_dimension_commands.cpp` |
| REQ-018-25 | T02, T10 | `test_dim_style.cpp` |
| REQ-018-26 | T10, T27 | `test_dim_style.cpp`, `test_dimensions.cpp` (app) |
| REQ-018-27 | T10, T27 | `test_dim_style.cpp`, `test_dimensions.cpp` (app) |
| REQ-018-28 | T10, T28 | `test_dim_style.cpp`, `test_dimensions.cpp` (app) |
| REQ-018-29 | T23 | `test_project_v3.cpp` |
| REQ-018-30 | T23 | `test_project_v3.cpp` |
| REQ-018-31 | T01, T91 | `check_no_qt_includes`, `check_no_occt_in_public_headers` |
| REQ-018-32 | T16, T25, T26 | `test_commands.cpp`, `test_dimensions.cpp` (app) |
| REQ-018-33 | T03, T18, T25 | `test_drawing.cpp`, `test_dimension_commands.cpp`, `test_dimensions.cpp` (app) |
| NFR-018-01 | T06 | `test_measure.cpp` |
| NFR-018-02 | T29 | `bench_dimensions.cpp` |
| NFR-018-03 | T29, T30 | `bench_dimensions.cpp`; roteiro manual |
| NFR-018-04 | T92 | job de cobertura no CI |
