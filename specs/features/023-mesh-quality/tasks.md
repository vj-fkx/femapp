# Tarefas — 023 mesh-quality

Status: em andamento
Design: [design.md](design.md) · Requisitos: [requirements.md](requirements.md) · ADR: [0022](../../decisions/0022-qualidade-da-malha-sem-dependencias.md)

Regras:
- Uma tarefa = uma mudança pequena, compilável e testável.
- Testes vêm antes ou junto da implementação que verificam.
- `[P]` marca tarefas que podem ser feitas em paralelo com a anterior.
- `[M]` marca roteiros manuais na interface.
- Marque `[x]` somente com build e testes passando.
- Os IDs abaixo omitem o prefixo: `01` significa `REQ-023-01`; `N01`
  significa `NFR-023-01`.

Aprovado pelo mantenedor em 2026-12-18, junto com o design ("Continue to
the task list and implement those tasks without stopping"), em paralelo
onde der.

## Fase 1 — As interfaces e as métricas

- [x] **T01** Os headers públicos do design §4: `mesh_quality.hpp`,
  `MeshStage` em `mesh_progress.hpp`, `quality_display.hpp`,
  `ColorMode::ByQuality`, `ResultLegend::mark`; a troca nos `switch` de
  `ColorMode`.
  Arquivos: `src/mesher/include/fem/mesher/mesh_quality.hpp`,
  `src/mesher/include/fem/mesher/mesh_progress.hpp`,
  `src/render/include/fem/render/quality_display.hpp`,
  `src/render/include/fem/render/display_options.hpp`,
  `src/render/include/fem/render/result_display.hpp`. Cobre: 01, 05.

- [x] **T02** [P] As métricas por elemento (design §5.1) e o
  `computeQuality` em várias threads, com `isPoor`, `qualityStats`,
  `qualityHistogram`, `binOf`; o menor ângulo da 022 pelos mesmos cálculos.
  Testes: ideais, casos à mão, invertidos, degenerados, invariância, plano
  XZ, threads, cancelamento, estatísticas, histograma, o menor ângulo da
  022.
  Arquivos: `src/mesher/detail/quality_kernels.*`, `src/mesher/mesh_quality.cpp`,
  `src/mesher/detail/quad_split.cpp`, `tests/unit/mesher/test_mesh_quality.cpp`.
  Cobre: 01 a 07, N03.
  Nota: o jacobiano escalado dos de ordem 2 é o menor entre o dos cantos e o
  das funções de forma nos nós (um `Tri6` reto dá o mesmo que o `Tri3`); os
  ângulos de um elemento de área invertido são medidos pela normal oposta
  (só o jacobiano fica negativo). Tolerâncias de 1e-6 (valores em `float`).

- [x] **T03** [P] As etapas no `meshDrawing` (Bars, Regions k de n) e o
  progresso das regiões; testes das etapas e da fração que só cresce.
  Arquivos: `src/mesher/drawing_mesher.cpp`,
  `tests/unit/mesher/test_drawing_mesher.cpp`. Cobre: 19.
  Nota: as regiões vêm antes das barras no `meshDrawing`, então a ordem
  das etapas só é garantida da qualidade em diante. Os campos de tamanho
  passam a ser feitos em paralelo, com o stop entre regiões, para o Cancel
  caber em 0,5 s.

## Fase 2 — `render`

- [x] **T04** [P] `qualityColors`, o modo `ByQuality` e o destaque no
  `mesh_gpu`; `setQualityDisplay`, `setQualityLegend` e `fitBounds` na
  viewport; a marca do limite e a legenda da qualidade na `ResultOverlay`.
  Testes: cores por modo, destaque, invertidos sempre, cinza sem valor.
  Arquivos: `src/render/quality_display.cpp`, `src/render/mesh_gpu.cpp`,
  `src/render/viewport.*`, `src/render/result_overlay.*`,
  `tests/unit/render/test_quality_display.cpp`. Cobre: 09, 10, 11, 14.

## Fase 3 — `app`

- [x] **T05** [P] O `MeshRunner` no lugar do `LineMeshJob`: malha,
  qualidade e cena, a fração e as etapas, o cancelamento antes da cena; a
  `DraftingController` passa a qualidade no `drawingMeshed`. Testes:
  etapas, fração que só cresce, leituras por segundo, cancelamento mantendo
  a malha.
  Arquivos: `src/app/mesh_runner.*`, `src/app/drafting_controller.*`,
  testes do `app`. Cobre: 18, 19, 20, N04.
  Nota: o `buildMeshScene` passa a aceitar o stop entre as etapas e não
  monta a tabela das faces de sólidos numa malha só 2D (1 milhão de `Quad4`:
  de 800 para 560 ms); o Cancel espera no máximo a etapa mais longa
  (`extractSurface`, ~270 ms).

- [x] **T06** [P] Os textos: nomes das métricas, a legenda, o relatório
  (design §5.7) e as etapas. Testes do texto exato, com e sem invertidos.
  Arquivos: `src/app/quality_text.*`. Cobre: 17, 19, 21.
  Nota: os nomes das métricas com iniciais maiúsculas e 3 algarismos
  significativos ("Aspect Ratio", "128°") no relatório.

- [x] **T07** [P] O `QualityController`: a malha mostrada, o cálculo das
  importadas e abertas numa thread (descartando o velho), a métrica, os
  limites no `QSettings`, o destaque, o `QualityDisplay` e a legenda, o
  `reportReady`. Testes offscreen.
  Arquivos: `src/app/quality_controller.*`. Cobre: 07, 08, 12, 17.

- [x] **T08** [P] O histograma e o painel `Mesh Quality`: métrica, limite,
  estatísticas, Select Poor, Zoom to Worst, clique numa barra, sem malha.
  Arquivos: `src/app/quality_histogram.*`, `src/app/quality_panel.*`.
  Cobre: 13, 14, 16.

- [x] **T09** As métricas de um elemento no painel de propriedades.
  Arquivos: `src/app/property_panel.*`. Cobre: 15.

- [x] **T10** A janela: View ▸ Mesh Quality (Metric, Highlight Poor
  Elements, Panel), o modo By Quality junto dos outros, o dock, o progresso
  e o Cancel do MESH na barra de status, as três trocas de malha ligadas ao
  `QualityController`, o relatório no console.
  Arquivos: `src/app/main_window.*`. Cobre: 09 a 13, 17, 19.

- [x] **T11** As traduções pt_BR dos textos novos e o teste delas.
  Arquivos: `translations/femapp_pt_BR.ts`. Cobre: 21.

## Fase 4 — Desempenho, roteiro e documentação

- [x] **T12** `bench_quality`: 1 milhão de `Quad4` e de `Tet4`; a troca de
  métrica numa cena de 1 milhão.
  Arquivos: `tests/perf/bench_quality.cpp`. Cobre: N01, N02, N03.
  Release, 2026-12-18: 1 milhão de `Quad4` em 38 ms com todos os núcleos
  (218 ms com um; limite 500); 998 250 `Tet4` em 52 ms (340 ms com um;
  limite 1000); troca de métrica em 46 ms (limite 200); 16 bytes por
  elemento; cena de 1 milhão em 560 ms, a etapa mais longa 270 ms.

- [ ] **T13** [M] Roteiro manual (AC-9).
  Cobre: 09 a 15, N02.

- [x] **T14** A documentação: `architecture.md` e `README.md`.

## Fase 5 — Fechamento

- [x] **T90** Build e testes verdes nos presets das três plataformas (CI)
  Local (windows-msvc, dev): 1472 testes verdes em 2026-12-18, depois das
  correções do clang-tidy; g++ estrito nos arquivos novos do `mesher` e do
  `render`. Falta o CI, que pede o push.
  Em 2026-12-31, os seis jobs do CI passaram (commit 94d2acc, execução 53044170007).
- [x] **T91** `clang-format` e `clang-tidy` sem pendências; `core`, `geom` e
  `mesher` sem Qt
- [ ] **T92** Conferir todos os critérios de aceite de `requirements.md`
  Em 2026-12-18: AC-1 a AC-8 conferidos e marcados; o AC-9 é o roteiro T13.
- [x] **T93** Atualizar `specs/roadmap.md` (status) e documentação afetada

## Matriz de rastreabilidade

| Requisito | Tarefas | Testes |
|-----------|---------|--------|
| REQ-023-01 | T01, T02 | `test_mesh_quality.cpp` |
| REQ-023-02 | T02 | `test_mesh_quality.cpp` |
| REQ-023-03 | T02 | `test_mesh_quality.cpp` |
| REQ-023-04 | T02 | `test_mesh_quality.cpp` |
| REQ-023-05 | T01, T02 | `test_mesh_quality.cpp` |
| REQ-023-06 | T02 | `test_mesh_quality.cpp` |
| REQ-023-07 | T02, T07 | `test_mesh_quality.cpp`, `test_mesh_quality_ui.cpp` |
| REQ-023-08 | T07 | `test_mesh_quality_ui.cpp` |
| REQ-023-09 | T04, T10 | `test_quality_display.cpp`, `test_mesh_quality_ui.cpp` |
| REQ-023-10 | T04, T10 | `test_quality_display.cpp`, `test_mesh_quality_ui.cpp` |
| REQ-023-11 | T04, T07 | `test_quality_display.cpp`, `test_mesh_quality_ui.cpp` |
| REQ-023-12 | T07, T10 | `test_mesh_quality_ui.cpp` |
| REQ-023-13 | T08 | `test_mesh_quality_ui.cpp` |
| REQ-023-14 | T04, T08 | `test_mesh_quality_ui.cpp` |
| REQ-023-15 | T09 | `test_mesh_quality_ui.cpp` |
| REQ-023-16 | T08 | `test_mesh_quality_ui.cpp` |
| REQ-023-17 | T06, T07, T10 | `test_mesh_quality_ui.cpp` |
| REQ-023-18 | T05 | `test_mesh_runner.cpp` |
| REQ-023-19 | T03, T05, T06, T10 | `test_drawing_mesher.cpp`, `test_mesh_runner.cpp` |
| REQ-023-20 | T05 | `test_mesh_runner.cpp` |
| REQ-023-21 | T06, T11 | `test_mesh_quality_ui.cpp` |
| NFR-023-01 | T12 | `bench_quality.cpp` |
| NFR-023-02 | T12, T13 | `bench_quality.cpp`, roteiro |
| NFR-023-03 | T02, T12 | `test_mesh_quality.cpp` |
| NFR-023-04 | T05 | `test_mesh_runner.cpp` |
