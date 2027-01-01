# Tarefas — 021 mesh-structured-2d

Status: em andamento
Design: [design.md](design.md) · Requisitos: [requirements.md](requirements.md) · ADR: [0020](../../decisions/0020-opcoes-de-malha-na-regiao.md)

Regras:
- Uma tarefa = uma mudança pequena, compilável e testável.
- Testes vêm antes ou junto da implementação que verificam.
- `[P]` marca tarefas que podem ser feitas em paralelo com a anterior.
- `[M]` marca roteiros manuais na interface.
- Marque `[x]` somente com build e testes passando.
- Os IDs abaixo omitem o prefixo: `01` significa `REQ-021-01`; `N01`
  significa `NFR-021-01`.

Aprovado pelo mantenedor em 2026-12-17, com a ordem de seguir até o fim
da feature ("move along doing the tasks"), em paralelo onde der.

## Fase 1 — As opções e os cantos em `geom`

- [x] **T01** `RegionMeshOptions` e o campo `mesh` da `RegionEntity`
  (design §4, ADR 0020); os cantos transformados com a região no
  `transformed` (§5.9); as cópias levam as opções; REGION e as booleanas
  dão as padrão.

  Testes: o padrão; MOVE, ROTATE, MIRROR e SCALE levam os cantos; COPY
  copia; UNION e REGION dão o padrão; a igualdade.
  Arquivos: `src/geom/include/fem/geom/drawing.hpp`, `src/geom/transform.cpp`,
  `tests/unit/geom/test_region_corners.cpp`.
  Cobre: 23.

- [x] **T02** `regionCorners` e `regionSides` (design §5.1, §5.2): os
  automáticos pela virada de 30°, o ápice dos três lados, os escolhidos
  projetados e ordenados, a partição dos lados com cantos no meio de
  arestas, os problemas.

  Testes: retângulo, trapézio, setor de anel; triângulo com o ápice no mais
  agudo; círculo (0), hexágono (6); vértices a 29° e 31°; com furo;
  escolhidos no meio de uma aresta; fora do laço (`PickedOffLoop`).
  Arquivos: `src/geom/include/fem/geom/region_corners.hpp`,
  `src/geom/region_corners.cpp`, `src/geom/CMakeLists.txt`,
  `tests/unit/geom/test_region_corners.cpp`.
  Cobre: 01, 02, 03, 04, 23.

## Fase 2 — O gerador em `mesher`

- [x] **T03** `MeshProgress` e o gerador de uma região
  (`transfinite_mesher`, design §5.4 sem a propagação, §5.6): divisões
  pelo tamanho ou próprias, nós dos lados por comprimento de arco, a
  interpolação discreta, `Quad4` e `Tri3`, os três lados, a checagem de
  inversão.

  Testes: a grade de retângulo, paralelogramo e setor de anel contra a
  analítica (1e-12); `Tri3` pela diagonal mais curta; três lados com a
  fileira de `Tri3`; lado em spline; nós de lado não uniformes; a
  conformidade (cada aresta interna em dois elementos); a região côncava
  recusada; lados quase zero e cantos quase colineares.
  Arquivos: `src/mesher/include/fem/mesher/mesh_progress.hpp`,
  `transfinite_mesher.hpp`, `src/mesher/transfinite_mesher.cpp`,
  `src/mesher/CMakeLists.txt`, `tests/unit/mesher/test_transfinite.cpp`.
  Cobre: 05, 06, 07, 08, 13, 14, 15, N02, N04.

- [x] **T04** Os lados comuns e a propagação (design §5.3, §5.4): os
  lados canônicos pelo `BoxTree`, o union-find das classes, o maior da
  cadeia, o conflito das divisões próprias.

  Testes: a faixa em L com lados comuns e a propagação; o lado comum com
  sentido trocado; o conflito com o par e o ponto.
  Arquivos: `src/mesher/transfinite_mesher.cpp`,
  `tests/unit/mesher/test_transfinite.cpp`.
  Cobre: 09, 10.

- [x] **T05** As âncoras no `meshLines` (design §5.7): as âncoras partem
  as peças sem entrar nas `splits`; o trecho entre âncoras vizinhas de um
  lado vira um elemento.

  Testes: os da 009 e da 016 sem mudança; uma barra sobre âncoras com os
  trechos inteiros, `Line2` e `Line3`.
  Arquivos: `src/mesher/detail/line_anchors.hpp`,
  `src/mesher/line_mesher.cpp`, `tests/unit/mesher/test_line_mesher.cpp`.
  Cobre: 11.

- [x] **T06** `meshDrawing` (design §5.5, §5.8): o puxão dos nós pelas
  pontas das barras, a junção com o `meshLines`, a fusão, os grupos, o
  mapa com as bordas, o relatório, a conformidade (`PartialContact`), as
  barras e os pontos no interior, o paralelismo por região, o progresso e
  o cancelamento.

  Testes: a viga na borda com os nós comuns; ponta puxada e longe demais
  (`BarOffNode`); toque parcial; barra e ponto no interior; o mapa e o
  relatório; 1 e 8 threads iguais; o cancelamento; `Nothing`.
  Arquivos: `src/mesher/include/fem/mesher/drawing_mesher.hpp`,
  `src/mesher/drawing_mesher.cpp`, `tests/unit/mesher/test_drawing_mesher.cpp`.
  Cobre: 10, 11, 12, 16, 17, 18.

- [x] **T07** [P] `bench_transfinite` em Release, o melhor de três: uma
  região 1000 × 1000 e 1000 regiões 32 × 32 com lados comuns, até 2 s;
  os números anotados aqui.
  Medido (Release, 12 núcleos, 2026-12-18): uma região 1000 × 1000,
  1 000 000 de `Quad4` em 0,85 s; 1000 regiões 32 × 32, 1 024 000 de
  `Quad4` em 0,67 s. A primeira medida deu 2,3 s e 2,1 s: a conferência de
  contato parcial passava por todas as arestas dos elementos; agora só pelo
  contorno de cada grade.
  Arquivos: `tests/perf/bench_transfinite.cpp`, `tests/CMakeLists.txt`.
  Cobre: N01.

## Fase 3 — O projeto em `io`

- [x] **T08** [P] Versão 6 (design §5.12): `"mesh"` da região escrito só
  fora do padrão; a leitura com as recusas; a migração 5 → 6.

  Testes: ida e volta em texto e binário; v5 lido com o padrão; `mesh`
  inválido recusado; projeto sem opções igual ao de antes, menos a versão.
  Arquivos: `src/io/project_model.cpp`, `src/io/include/fem/io/project.hpp`,
  `src/io/project*.cpp`, `tests/unit/io/test_project_*.cpp`.
  Cobre: 25.

## Fase 4 — O comando e a interface

- [x] **T09** [P] O MESHREGION em `geom` (design §5.10): a seleção, as
  opções Corners (com Auto e o ponto fora), Divisions e Type, o
  `DrawingEdit` de cada uma, a pré-visualização numerada, as mensagens.

  Testes: cada opção, várias regiões, Corners recusado com várias, ponto
  fora, desfazer pela edição, a pré-visualização dos cantos.
  Arquivos: `src/geom/mesh_region_command.cpp`, `src/geom/commands.cpp`,
  `src/geom/include/fem/geom/messages.hpp`,
  `tests/unit/geom/test_mesh_region_command.cpp`.
  Cobre: 20, 22, 23.

- [x] **T10** O MESH no `app` (design §5.13): o `LineMeshJob` com
  `meshDrawing` e o cancelamento por Esc; o relatório e os erros das
  regiões no `line_mesh_text`; sai o aviso das regiões do MESH; o
  `DrawingMeshMap` onde o `LineMeshMap` era usado; as mensagens do
  MESHREGION no `DraftingController`.

  Testes: MESH com regiões e linhas, o relatório; os erros; o Esc.
  Arquivos: `src/app/line_mesh_job.*`, `src/app/line_mesh_text.*`,
  `src/app/drafting_controller.cpp`, `src/app/main_window.cpp`,
  `tests/unit/app_widgets/test_region_mesh.cpp`.
  Cobre: 19.

- [x] **T11** O painel de propriedades (design §5.11): os três campos,
  "*varies*", o desfazer.
  Arquivos: `src/app/fields.cpp`, `tests/unit/app_widgets/test_region_mesh.cpp`.
  Cobre: 21.

- [x] **T12** As traduções: os textos novos em pt_BR, com o teste dos
  contextos no `.ts`.
  Arquivos: `src/app/i18n/femapp_pt_BR.ts`,
  `tests/unit/app_widgets/test_region_mesh.cpp`.
  Cobre: 24.

## Fase 5 — Roteiro e documentação

- [ ] **T13** [M] Roteiro manual (AC-8): uma chapa com furo em quatro
  regiões, uma viga na borda; os cantos de um disco; os 30 FPS com 1 milhão
  de `Quad4`.
  Cobre: 19, 20, 21, 22, N01.

- [x] **T14** A documentação: `architecture.md` (o `TransfiniteMesher`, o
  `meshDrawing`, as opções na região) e `README.md` (MESH com regiões, o
  MESHREGION).
  Arquivos: `specs/architecture.md`, `README.md`.

## Fase 6 — Fechamento

- [x] **T90** Build e testes verdes nos presets das três plataformas (CI)
  Local (windows-msvc, dev): 1379 testes verdes em 2026-12-18, com o
  `test_app_widgets` refeito depois do último caso. Falta o CI, que pede o
  push.
  Em 2026-12-31, os seis jobs do CI passaram (commit 94d2acc, execução 53044170007).
- [x] **T91** `clang-format` e `clang-tidy` sem pendências; `geom` e
  `mesher` sem Qt
- [ ] **T92** Conferir todos os critérios de aceite de `requirements.md`,
  com a cobertura de `mesher` ≥ 80% (N03)
  Em 2026-12-18: AC-1 a AC-7 conferidos e marcados; o AC-8 é o roteiro
  T13. A cobertura de `mesher` é medida pelo gate do CI (NFR-009-03, o
  mesmo filtro `src/mesher/`), que roda no T90.
- [x] **T93** Atualizar `specs/roadmap.md` (status) e documentação afetada

## Matriz de rastreabilidade

| Requisito | Tarefas | Testes |
|-----------|---------|--------|
| REQ-021-01 | T02 | `test_region_corners.cpp` |
| REQ-021-02 | T02 | `test_region_corners.cpp` |
| REQ-021-03 | T02 | `test_region_corners.cpp` |
| REQ-021-04 | T02, T06 | `test_region_corners.cpp`, `test_drawing_mesher.cpp` |
| REQ-021-05 | T03 | `test_transfinite.cpp` |
| REQ-021-06 | T03 | `test_transfinite.cpp` |
| REQ-021-07 | T03 | `test_transfinite.cpp` |
| REQ-021-08 | T03 | `test_transfinite.cpp` |
| REQ-021-09 | T04 | `test_transfinite.cpp` |
| REQ-021-10 | T04, T06 | `test_transfinite.cpp`, `test_drawing_mesher.cpp` |
| REQ-021-11 | T05, T06 | `test_line_mesher.cpp`, `test_drawing_mesher.cpp` |
| REQ-021-12 | T06 | `test_drawing_mesher.cpp` |
| REQ-021-13 | T03 | `test_transfinite.cpp` |
| REQ-021-14 | T03 | `test_transfinite.cpp` |
| REQ-021-15 | T03 | `test_transfinite.cpp` |
| REQ-021-16 | T06 | `test_drawing_mesher.cpp` |
| REQ-021-17 | T06 | `test_drawing_mesher.cpp` |
| REQ-021-18 | T06 | `test_drawing_mesher.cpp` |
| REQ-021-19 | T10, T13 | `test_region_mesh.cpp`, roteiro |
| REQ-021-20 | T09, T13 | `test_mesh_region_command.cpp`, roteiro |
| REQ-021-21 | T11, T13 | `test_region_mesh.cpp`, roteiro |
| REQ-021-22 | T09, T13 | `test_mesh_region_command.cpp`, roteiro |
| REQ-021-23 | T01, T02, T09 | `test_region_corners.cpp`, `test_mesh_region_command.cpp` |
| REQ-021-24 | T12 | `test_region_mesh.cpp` |
| REQ-021-25 | T08 | `test_project_*.cpp` |
| NFR-021-01 | T07, T13 | `bench_transfinite.cpp`, roteiro |
| NFR-021-02 | T03 | `test_transfinite.cpp` |
| NFR-021-03 | T92 | CI (cobertura) |
| NFR-021-04 | T03 | `test_transfinite.cpp` |
