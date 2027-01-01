# Tarefas — 028 quadratic-solids

Status: em andamento
Design: [design.md](design.md) · Requisitos: [requirements.md](requirements.md) · ADR: [0027](../../decisions/0027-resultados-por-no-do-elemento-em-tabelas-planas.md)

Regras:
- Uma tarefa = uma mudança pequena, compilável e testável.
- Testes vêm antes ou junto da implementação que verificam.
- `[P]` marca tarefas que podem ser feitas em paralelo com a anterior.
- `[M]` marca roteiros manuais na interface.
- Marque `[x]` somente com build e testes passando.
- Os IDs abaixo omitem o prefixo: `01` significa `REQ-028-01`; `N01`
  significa `NFR-028-01`.

Aprovado pelo mantenedor em 2026-12-22 ("approve and go to the tasks
implementations and list"), junto com o design e a ADR 0027, em paralelo
onde der.

## Fase 1 — Fundações (três frentes em paralelo)

- [x] **T01** ADR 0027: `element_tensors.hpp`; `StaticResult::planes` e
  `solids` como `PlaneTensors`/`SolidTensors`; `appendPlaneResult` e
  `appendSolidResult` no lugar de `planeResult`/`solidResult`;
  `sideSpringForces`/`faceSpringForces` com `std::vector`; `PlaneCorners`
  e `SolidCorners` com todos os nós do elemento; `interpolateNodes`; os
  leitores em `render`, `app`, `io` (`project_results`, `.vtu`) e os
  testes. Sem comportamento novo: os testes da 024 e da 025 passam iguais.
  Cobre: 18 (estrutura).
- [x] **T02** [P] `Pyramid13` em `shape_functions.cpp` (Bedrosian, ordem do
  Gmsh, limite no ápice) com os testes de partição, Kronecker, completude
  linear e das faces contra `Tet10` e `Hex20`. Cobre: 02.
- [x] **T03** [P] `element_integration.hpp/.cpp`: `Integration`,
  `hasReducedIntegration`, `integrationRule` (tabela do design §5.2) e
  `recoveryRule` (pontos de Barlow e `toNodes`, §5.3), com testes (grau de
  exatidão das regras, `toNodes` reproduz campo linear). Cobre: 03, 18.
- [x] **T04** [P] `geom`: `ElementOrder`, `MeshSettings` no `Drawing` com
  desfazer; comando `MESHORDER` (Linear/Quadratic) com textos e testes.
  Cobre: 13.
- [x] **T05** `mesher`: `detail/order_elevator` (`elevateToQuadratic`,
  §5.5) e o passo no `meshDrawing` (`DrawingMeshOptions::order`,
  `MeshStage::Elevation`, `DrawingMeshReport::order`), a qualidade nos
  quadráticos; testes: regiões vizinhas, sólidos que se tocam, superfície
  sobre sólido varrido, bordas só externas, contagem de nós, cancelamento,
  1 e várias threads. Cobre: 14, 15, 16, 17.

## Fase 2 — Elementos (core)

- [x] **T06** `detail/quadratic_continuum`: rigidez, corpo, temperatura,
  deformação inicial dos 2D quadráticos (três estados) e despacho no
  `PlaneElement`; `PlaneData::integration`; bordas `Line3` (tração e
  molas); tensões em todos os nós. Testes: patch tests (distorcidos, meios
  deslocados), forças consistentes, flexão pura recuperada. Cobre: 01, 03,
  04, 05, 06, 18.
- [x] **T07** O mesmo para os 3D (`Tet10`, `Hex20`, `Hex27`, `Wedge15`,
  `Wedge18`, `Pyramid13`) no `SolidElement`; faces quadráticas (pressão,
  tração, molas). Cobre: 02, 03, 04, 05, 06, 18.
- [x] **T08** Validação (§5.7): tipos aceitos e recusados, jacobiano nos
  pontos e nos nós, aviso de malha não conforme, a dica da reduzida
  singular no solver; média nos nós com os meios. Cobre: 07, 08, 09, 11,
  19.
- [x] **T09** Testes de convergência (taxas) e os benchmarks Cook, LE1,
  LE10, Lamé e balanço. Cobre: N01, N02.

## Fase 3 — Modelo, projeto, render e app

- [x] **T10** `core`/`setup`: `PlaneAssignment::integration`,
  `SolidAssignment::integration`, montagem com a ordem do desenho no
  `MESH`; barras em nós de meio; testes com `.msh` de cada tipo. Cobre:
  10, 12, 13.
- [x] **T11** `io`: versão 12 (`meshSettings`, integração, resultados por
  nó), migração da 11, recusa da 13; `.vtu` com `Wedge18` e `Pyramid13` e
  valores por nó. Cobre: 22, 24.
- [x] **T12** [P] `render`: `detail/quadratic_faces`, faces externas com os
  nós de face em `mesh_surface`, subdivisão nas cenas da malha, dos
  resultados e da deformada, bordas, picking e o corte por subelementos.
  Cobre: 20, 23.
- [x] **T13** `app`: integração no painel e na árvore (com desfazer),
  Tools ▸ Mesh Order, ordem e elevação no relatório do `MESH`, o clique e
  as tabelas com todos os nós, textos e pt_BR com o teste. Cobre: 10, 13,
  17, 21, 25.

## Fase 4 — Medidas e fechamento

- [x] **T14** `bench_elasticity_3d` (`hex20`, `tet10`) e `bench_sweep`/
  `bench_surface` com `--order quadratic`, com os números aqui. Cobre: N03,
  N04.
  - Núcleos quadráticos refeitos (funções de forma tabeladas por regra,
    rigidez por blocos de pares de nós só no triângulo superior, carga no
    mesmo laço) e a verificação de det J do `prepare()` em paralelo; os
    resultados mudam só por arredondamento.
  - Montagem, todas as threads, cubo de ~0,53 M GDL, Release (máquina com
    outro build em paralelo, ±30%):

    | Tipo | GDL livres | Montagem | µs/GDL | Razão ao Hex8 | Limite | PCG (iterações, tempo) |
    |---|---|---|---|---|---|---|
    | Hex8 | 517.440 | 2,61 s | 5,04 | 1 | – | 347; 6,9 s |
    | Hex20 | 536.760 | 3,50 s | 6,52 | 1,30 | ≤ 6 | 725; 29,2 s |
    | Tet4 | 517.440 | 4,29 s | 8,29 | 1,65 | – | 839; 10,4 s |
    | Tet10 | 545.832 | 2,60 s | 4,77 | 0,95 | ≤ 4 | 1009; 22,1 s |

    Antes da reescrita: Hex20 3,5× e Tet10 2,0×. O laço de elementos escala
    ~7× de 1 para 12 threads; o que resta serial é o padrão de esparsidade
    (`pattern()` em `assembler.cpp`, comum a todos os tipos). A escolha
    automática do solver (iterativo a partir de 5000 GDL) continua certa:
    abaixo disso o direto leva < 0,45 s; acima, o iterativo vence por ≥ 4×.
  - Elevação (NFR-028-04, limite: 20% ou 0,3 s por milhão de elementos, o
    que for maior):

    | Caso | Malha linear | Elevação | Resultado |
    |---|---|---|---|
    | Varredura, 1 bloco, 1 M Hex8 | 0,43 s | 0,224 s (+52%) | ok (≤ 0,30 s) |
    | Varredura, 1000 blocos, 1 M Hex8 | 0,75 s | 0,233 s (+31%) | ok (≤ 0,30 s) |
    | Superfície, 995 k Tri3 | 3,56 s | 0,11 s (+3,0%) | ok |
    | Superfície, 980 k Quad4 | 5,04 s | 0,17 s (+3,3%) | ok |
    | Superfície, 1000 faces, 973 k Tri3 | 1,47 s | 0,08 s (+5,7%) | ok |
- [x] **T15** `specs/architecture.md`, `README.md`, `specs/roadmap.md`.
- [ ] **T16** [M] O roteiro do AC-8. Cobre: 23.
- [x] **T90** Build e testes verdes nas três plataformas (CI). Cobre: N05.
  Em 2026-12-31, os seis jobs do CI passaram (commit 94d2acc, execução 53044170007).
- [x] **T91** `clang-format` e `clang-tidy` sem pendências.
- [x] **T92** Conferir os critérios de aceite.

## Matriz de rastreabilidade

| Requisito | Tarefas |
|-----------|---------|
| REQ-028-01 | T06 |
| REQ-028-02 | T02, T07 |
| REQ-028-03 | T03, T06, T07 |
| REQ-028-04 | T06, T07 |
| REQ-028-05 | T06, T07 |
| REQ-028-06 | T06, T07 |
| REQ-028-07 | T08 |
| REQ-028-08 | T08 |
| REQ-028-09 | T08 |
| REQ-028-10 | T10, T13 |
| REQ-028-11 | T08 |
| REQ-028-12 | T10 |
| REQ-028-13 | T04, T05, T10, T13 |
| REQ-028-14 | T05 |
| REQ-028-15 | T05 |
| REQ-028-16 | T05 |
| REQ-028-17 | T05, T13 |
| REQ-028-18 | T01, T03, T06, T07 |
| REQ-028-19 | T08 |
| REQ-028-20 | T12 |
| REQ-028-21 | T13 |
| REQ-028-22 | T11 |
| REQ-028-23 | T12, T16 |
| REQ-028-24 | T11 |
| REQ-028-25 | T13 |
| NFR-028-01 | T09 |
| NFR-028-02 | T09 |
| NFR-028-03 | T14 |
| NFR-028-04 | T14 |
| NFR-028-05 | T90 |
