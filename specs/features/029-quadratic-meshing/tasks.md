# Tarefas — 029 quadratic-meshing

Status: em andamento
Design: [design.md](design.md) · Requisitos: [requirements.md](requirements.md) · ADR: [0028](../../decisions/0028-nos-de-ordem-alta-sobre-a-geometria-apos-a-uniao.md)

Aprovado pelo mantenedor em 2026-12-22 ("Approve and implement"), em paralelo
onde der.

Regras:
- Uma tarefa = uma mudança pequena, compilável e testável.
- Testes vêm antes ou junto da implementação que verificam.
- `[P]` marca tarefas que podem ser feitas em paralelo com a anterior.
- `[M]` marca roteiros manuais na interface.
- Marque `[x]` somente com build e testes passando.
- Os IDs abaixo omitem o prefixo: `01` significa `REQ-029-01`; `N01`
  significa `NFR-029-01`.

## Fase 1 — Fundações (quatro frentes em paralelo)

- [x] **T01** `core`: `Pyramid14` em `shape_functions.cpp` (design §5.6:
  `Pyramid13` menos cᵢ·b, limite no ápice); aceita em
  `element_integration` (regra e recuperação da `Pyramid13`),
  `quadratic_continuum`, `solid_element` (faces: base `Quad9`, laterais
  `Tri6`) e `model_validation`. Testes: partição, Kronecker, derivadas por
  diferenças, faces iguais às do `Quad9`/`Tri6`, patch test, pressão na
  base. Cobre: 12.
- [x] **T02** [P] `geom`: `ElementFamily` em `MeshSettings` (desfazer);
  opção Family do `MESHORDER` (§5.9) com textos; `sweepChart` em
  `sweep.hpp` (extrusão, revolução parcial e volta completa com
  `nearFraction`, fora do alcance). Testes de `geom`. Cobre: 03, 10.
- [x] **T03** [P] `mesher`: a família na elevação (`elevatedType(type,
  family)`, faces quadrilaterais únicas, nós de face partilhados e de
  centro do `Quad9`/`Hex27` no ponto da Serendipity, `NodeOrigin` dos nós
  novos, `ElevationReport::centreNodes`); `DrawingMeshOptions::family`.
  Testes: contagem de nós (V + A + F + C), partilha entre elementos e
  itens, malha mista `Hex27`/`Wedge18`/`Pyramid14` conforme, cancelamento,
  1 e várias threads. Cobre: 10, 11.
- [x] **T04** [P] `mesher`: `ElementOrigin::segment` = índice da
  `SweepShape` nos elementos varridos (ADR 0028); teste com um sólido de
  várias varreduras. Cobre: 03 (preparação).

## Fase 2 — Colocação sobre a geometria (mesher)

- [x] **T05** `detail/geometry_lookup`: as três fontes (curvas das regiões
  por (loop, edge); `ShellTopology` por face de casca com a aresta de
  borda; carta da varredura por elemento), com o cache por nó de canto
  (parâmetro na curva, (u, v) na face, coordenadas da carta). Testes
  unitários de cada fonte em malhas pequenas. Cobre: 01, 02, 03.
- [x] **T06** `detail/curved_placement`, os alvos (§5.1, prioridade fixa):
  meio por comprimento de arco (curva fechada, costura), (u, v) médio com
  período, os três casos da varredura, os nós de centro; bordas retas,
  faces planas e importados iguais à 028. Testes por tipo de curva e de
  face, nós partilhados no mesmo ponto, 1 e várias threads. Cobre: 01–04,
  08, 09, 11.
- [x] **T07** Suavização (§5.2), verificação e correção (§5.3), volta à
  corda e `CurvingReport`; a escrita só no fim e a parada (§5.4). Testes:
  furo pequeno em malha grossa sem invertidos, caso que só passa com a
  correção, caso com volta à corda e os itens no relatório, parada sem
  mudança, determinismo. Cobre: 05, 06, 07, 09.
- [x] **T08** O passo no `meshDrawing` (`MeshStage::Curving`, os campos do
  `DrawingMeshReport`) e a família do desenho no `setup`. Teste de ponta a
  ponta com região, superfície e varredura no mesmo desenho. Cobre: 04, 07,
  10.
- [x] **T09** Testes de convergência geométrica: disco (`Tri6`, `Quad8`),
  cilindro e esfera (`Tet10`, `Hex20`, varridos e de pele), 4
  refinamentos, taxa ≥ 3,5, com a taxa da corda registrada. Cobre: N01.

## Fase 3 — Projeto, io, render e app

- [x] **T10** [P] `io`: `Pyramid14` no `.msh` (tipo 14) e no `.vtu`
  (`VTK_LAGRANGE_PYRAMID` com a ordem do VTK); projeto versão 13 com a
  família, migração da 12 (Serendipity), recusa da 14. Cobre: 13, 17.
- [x] **T11** [P] `render`: `detail/adaptive_levels` (flecha por face,
  níveis 1–8, níveis das arestas, orçamento pelas menos curvas);
  `faceSubdivision` em qualquer nível e o encaixe nas arestas mais
  grossas; uso nas cenas da malha, dos resultados, da deformada (com as
  posições deformadas), nas bordas e no picking; a `Pyramid14` no corte e
  nas faces. Testes: níveis, orçamento, vértices comuns iguais bit a bit,
  picking. Cobre: 13, 14, 15, 16.
- [x] **T12** `app`: Tools ▸ Mesh Order com Serendipity/Lagrange (com
  desfazer), o relatório do `MESH` (nós sobre a geometria, arestas
  retas e itens), textos e pt_BR com o teste. Cobre: 07, 10, 18.

## Fase 4 — Medidas e fechamento

- [x] **T13** Benchmarks de verificação: Kirsch (`Quad8`, 8 elementos no
  quarto do furo, ≤ 2%, com o erro da corda) e Lamé 3D (`Hex20`, 4 no
  quarto de volta, ≤ 1%). Cobre: N02.
  - Kirsch `Quad8`: 2,9751 sobre a geometria (0,83%), 0,76% na corda;
    com a recuperação da T18, nos nós, 0,34%.
  - Lamé `Hex20` (16 através × 4 no quarto de volta, T17 e T18): nos
    pontos σr 0,024% e σθ 0,066%, u_r 0,0131%; nos nós 0,63%.
  - Peles quadráticas: `Quad9` em superfície curva converge com taxa
    4,62 (a `Quad8`, ~2).
- [x] **T14** `bench_sweep` e `bench_surface` com bordas curvas (limite:
  40% ou 0,6 s por milhão de elementos) e `bench_quadratic_scene`
  adaptativo × fixo (≤ 1,5×), com os números aqui. Cobre: N03, N04.
  - Limite emendado para 2,5 s por milhão (2026-12-24).
  - Medido em 2026-12-24, Release, máquina sem outra carga:

    | Caso | Elementos | Elevação | Curvatura | Acréscimo | Limite | Resultado |
    |---|---|---|---|---|---|---|
    | Placa com furos, varrida | 1.070.480 | 0,248 s | 3,197 s | +3,434 s | 2,676 s | falha |
    | Toro, volta completa | 988.395 | 0,180 s | 3,408 s | +3,552 s | 2,471 s | falha |
    | Cilindro, `Quad4` | 1.036.079 | — | — | +1,608 s | 2,590 s | passa |
    | Esfera, `Tri3` | 1.007.246 | — | — | +1,074 s | 2,518 s | passa |

  - Depois de acelerar a curvatura das varreduras (as posições dos nós
    idênticas bit a bit; o custo estava em `layerTouchesCurvedWall`),
    medido no `main`:

    | Caso | Curvatura | Acréscimo | Limite | Resultado |
    |---|---|---|---|---|
    | Placa com furos, varrida | 1,279 s | +1,878 s | 2,676 s | passa |
    | Toro, volta completa | 1,525 s | +1,670 s | 2,471 s | passa |
    | Cilindro, `Quad4` | 1,347 s | +1,509 s | 2,590 s | passa |
    | Esfera, `Tri3` | 0,862 s | +0,992 s | 2,518 s | passa |

  - Cena adaptativa × fixa (nível 4): razões 0,92 a 1,05, passa.
- [x] **T15** `specs/architecture.md`, `README.md`, `specs/roadmap.md`.
- [ ] **T16** [M] O roteiro do AC-9 (peça de revolução com furos e
  filetes, Serendipity e Lagrange, curva no viewport, análise, deformada,
  corte, 30 FPS). Cobre: 14, 15.
- [x] **T17** (emenda de 2026-12-24, design §5.1) Varreduras: as arestas
  internas da camada recebem como alvo o meio da corda quando o elemento
  não tem aresta na camada sobre borda curva da seção; o teste de Lamé
  volta ao erro de u_r da posição exata; os limites dos benchmarks de
  NFR-029-03 passam a 2,5 s por milhão. Cobre: 03, 05, N03.
- [x] **T18** (emenda de 2026-12-24, design §5.10) Recuperação das tensões
  dos quadráticos por polinômio quadrático completo pelos pontos da regra
  completa; Lamé nos nós dentro de 1% (16 × 4); LE10 `Hex20` na malha
  9×18×6. Cobre: N02 (e REQ-028-18).
- [x] **T19** (pedido de 2026-12-24, design §5.10) Todos os benchmarks de
  tensão (024, 025, 028, 029) medidos nos nós com a média que o programa
  mostra, nas tolerâncias de cada requisito; se algum linear não passar,
  propor a revisão da recuperação dos lineares.
  - Feito: todos nos nós; Lamé lineares em 128 através da parede; a esfera
    oca fica com os erros nos nós registrados (WARN) e as verificações nos
    centroides (decisão do mantenedor em 2026-12-24, design §5.10). Cobre: NFR-024-02, NFR-025-02, NFR-028-02,
  N02.
- [x] **T90** Build e testes verdes nas três plataformas (CI). Cobre: N05.
  Em 2026-12-31, os seis jobs do CI passaram (commit 94d2acc, execução 53044170007).
- [x] **T91** `clang-format` e `clang-tidy` sem pendências.
- [x] **T92** Conferir os critérios de aceite.

## Matriz de rastreabilidade

| Requisito | Tarefas | Testes |
|-----------|---------|--------|
| REQ-029-01 | T05, T06 | `tests/unit/mesher/test_curved_placement.cpp` |
| REQ-029-02 | T05, T06 | `tests/unit/mesher/test_curved_placement.cpp` |
| REQ-029-03 | T02, T04, T05, T06 | `tests/unit/geom/test_sweep_chart.cpp`, `test_curved_placement.cpp` |
| REQ-029-04 | T06, T08 | `test_curved_placement.cpp`, `tests/unit/mesher/test_drawing_curving.cpp` |
| REQ-029-05 | T07, T17 | `tests/unit/mesher/test_curving_fix.cpp` |
| REQ-029-06 | T07 | `test_curving_fix.cpp` |
| REQ-029-07 | T07, T08, T12 | `test_curving_fix.cpp`, `tests/unit/app_widgets/test_quadratic_ui.cpp` |
| REQ-029-08 | T06 | `test_curved_placement.cpp` |
| REQ-029-09 | T06, T07 | `test_curved_placement.cpp`, `test_curving_fix.cpp` |
| REQ-029-10 | T02, T03, T08, T12 | `tests/unit/geom/test_mesh_order_command.cpp`, `tests/unit/mesher/test_order_elevator.cpp`, `test_quadratic_ui.cpp` |
| REQ-029-11 | T03, T06 | `test_order_elevator.cpp`, `test_curved_placement.cpp` |
| REQ-029-12 | T01 | `tests/unit/core/test_pyramid14.cpp` |
| REQ-029-13 | T10, T11 | `tests/unit/io/test_vtu_export.cpp`, `tests/unit/io/test_gmsh_*.cpp`, `tests/unit/render/test_quadratic_faces.cpp` |
| REQ-029-14 | T11, T16 | `tests/unit/render/test_adaptive_levels.cpp` |
| REQ-029-15 | T11, T16 | `test_adaptive_levels.cpp` |
| REQ-029-16 | T11 | `test_adaptive_levels.cpp` |
| REQ-029-17 | T10 | `tests/unit/io/test_project_v13.cpp` |
| REQ-029-18 | T12 | `test_quadratic_ui.cpp` (traduções) |
| NFR-029-01 | T09 | `tests/unit/mesher/test_curved_convergence.cpp` |
| NFR-029-02 | T13, T18 | `tests/unit/setup/test_curved_benchmarks.cpp` |
| NFR-029-03 | T14, T17 | `tests/perf/bench_sweep.cpp`, `bench_surface.cpp` |
| NFR-029-04 | T14 | `tests/perf/bench_quadratic_scene.cpp` |
| NFR-029-05 | T90 | CI |
