# Tarefas — 025 elasticity-3d

Status: em andamento
Design: [design.md](design.md) · Requisitos: [requirements.md](requirements.md) · ADR: [0024](../../decisions/0024-solver-iterativo-proprio-e-corte-na-cpu.md)

Regras:
- Uma tarefa = uma mudança pequena, compilável e testável.
- Testes vêm antes ou junto da implementação que verificam.
- `[P]` marca tarefas que podem ser feitas em paralelo com a anterior.
- `[M]` marca roteiros manuais na interface.
- Marque `[x]` somente com build e testes passando.
- Os IDs abaixo omitem o prefixo: `01` significa `REQ-025-01`; `N01`
  significa `NFR-025-01`.

Aprovado pelo mantenedor em 2026-12-18 ("Requirements approved. Go to the
designs and do the tasks… move along this feature non-stop unless you need
my input"), junto com o design e a ADR 0024, em paralelo onde der.

## Fase 1 — Interfaces

- [x] **T01** Os headers públicos do design §4: `core/solid.hpp`,
  `solid_element.hpp`, `iterative_solver.hpp`, `solid_fields.hpp`; as
  adições a `model.hpp`, `static_analysis.hpp`, `run_control.hpp`,
  `result_sampling.hpp` (Syz, Szx, Gyz, Gzx), `mesh_surface.hpp`;
  `setup/document.hpp` (alvo de face, item, ações), `analysis_settings.hpp`;
  `render/solid_scene.hpp`, `cut_scene.hpp`, `face_pick.hpp` e as adições ao
  viewport; registro no CMake e stubs; os `switch`/`visit` com os casos
  novos compilando. Cobre: 01, 06, 09, 11, 13, 16, 17, 21.

## Fase 2 — `core`

- [x] **T02** O tensor 3D: D, principais, von Mises, Tresca. Testes: valores
  à mão. Arquivos: `src/core/solid.cpp`, `tests/unit/core/test_solid_tensor.cpp`.
  Cobre: 01, 21.
- [x] **T03** O `SolidElement`: `Tet4`, `Wedge6`, `Pyramid5`, `Hex8` padrão e
  com modos incompatíveis (correção pelo volume), ΔT, deformação inicial,
  peso, faces com pressão, tração e mola, det J; `solidResult`,
  `faceSpringForces`. Testes: simetria, 6 modos rígidos, resultante das
  faces, patch test distorcido e misto (5 formulações). Arquivos:
  `src/core/solid_element.cpp`, `tests/unit/core/test_solid_element.cpp`,
  `test_solid_patch.cpp`. Cobre: 01 a 05, 11, 13.
- [x] **T04** [P] O `IterativeSolver`: CSR cheio, Jacobi por blocos, PCG com
  TBB, progresso com o resíduo, cancelamento, pᵀKp ≤ 0, estagnação. Testes:
  igual ao direto (1e-6), 1 e N threads, progresso, cancelamento,
  indefinido, sem convergir. Arquivos: `src/core/iterative_solver.cpp`,
  `tests/unit/core/test_iterative_solver.cpp`. Cobre: 16, 18, 19, N03. Nota: pᵀKp ≤ 1e-14·max(diag)·pᵀp conta como mecanismo; estagnação = o menor resíduo não cai 0,1 % numa janela de 2000 iterações.
- [x] **T05** A análise: `prepare` com o conjunto 3D (atribuição, faces,
  inativos, molas de nó), validação 3D, escolha do solver com o limite
  medido, `SolverReport`, recuperação das tensões, recusa na segunda ordem e
  na flambagem; `solidField`/`solidCorners`. Testes:
  `test_solid_analysis.cpp`, `test_solid_fields.cpp`. Cobre: 05, 07, 08, 13,
  15, 17, 19, 20, 21, N03. Nota: `kIterativeThreshold` = 5000, medido na T14; `ModelIssue` ganhou `warning` (REQ-025-08).
- [x] **T06** Os benchmarks: flexão pura, Lamé 3D, esfera oca, NAFEMS LE10,
  bloco aquecido, iterativo = direto. Arquivo:
  `tests/unit/core/test_elasticity_3d_benchmarks.cpp`. Cobre: N02. Nota: flexão exata (modos incompatíveis); Lamé σr 0,50 %; esfera (Hex8) σr 1,43 %; LE10 −5,455 (+1,4 %). As cunhas do polo da esfera (fatias de 7,5°) dão σt 3,4 % e ficam verificadas a 5 %.
- [x] **T07** [P] `FaceIndex`, `matchFaces`, `growFaces`. Testes:
  `tests/unit/core/test_face_index.cpp`. Cobre: 09, 10. Nota: o casamento grupo→faces (`matchFaces`) fica no `setup` (T08), sobre `FaceIndex::find`, como no design §5.3.

## Fase 3 — `setup` e `io`

- [x] **T08** O `setup`: alvo de face, `SolidAssignmentItem`, `FaceLoad`,
  `SolidInitialStrain`, `SpringItem` com faces; `buildModel` (grupos de
  superfície → faces, faces → nós, inativos, `UnmatchedFaces`,
  `StaleFaces`); configurações do solver para o `core`; `editing`,
  `convert`, `follow_entities`. Testes: `tests/unit/setup/test_build_solid.cpp`.
  Cobre: 06 a 14, 17.
- [x] **T09** [P] Projeto versão 9 e `.vtu` 3D. Testes:
  `tests/unit/io/test_project_solid.cpp`. Cobre: 25, 26. Nota: o relatório do solver só é gravado com resultados 3D (os exemplos de barras ficam idênticos).

## Fase 4 — `render`

- [x] **T10** [P] `buildSolidScene`, `buildCutScene`, `cutValues`, recorte
  na `PlaneLayer`/`plane.frag`, camadas da superfície e da seção no
  viewport, `pickFace`, destaque de faces, `pickSolidAt`. Testes:
  `tests/unit/render/test_solid_scene.cpp`, `test_cut_scene.cpp`. Cobre: 09,
  22, 23, 24.

## Fase 5 — `app`

- [x] **T11** O lado do modelo: `solid_text.*`, diálogos de atribuição 3D,
  carga e mola de face, apoios com faces, modo de escolha de faces com a
  extensão por ângulo, árvore, painel, símbolos, verificação; solver nas
  configurações da análise; progresso com iteração e resíduo; relatório.
  Testes: `tests/unit/app_widgets/test_solid_ui.cpp`. Cobre: 06, 09 a 14,
  17, 18, 20, 27. Nota: o ângulo da extensão fica na sessão (não no QSettings); a mola de face não tem símbolo.
- [x] **T12** O lado dos resultados: grandezas 3D no dock, superfície
  pintada, plano de corte (eixo, posição, arraste, troca de grandeza),
  consulta, tabelas. Testes: `tests/unit/app/test_solid_results.cpp`.
  Cobre: 21 a 24. Nota: o corte se move pelo controle deslizante (arraste) ou pela caixa de valor, sem alça no viewport; a consulta usa o rótulo de consulta do 024, não o painel de propriedades; trocar só o UCS não move um corte ativo.
- [x] **T13** As traduções pt_BR. Teste: `tests/unit/app_widgets/test_solid_i18n.cpp`. Cobre: 27. Nota: entraram também os textos de `AnalysisText` e do diálogo de configurações, que ainda não tinham tradução.

## Fase 6 — Fechamento

- [x] **T14** `bench_elasticity_3d` em Release (N01) com os números aqui.
  Cubo de `Hex8` (modos incompatíveis), base presa, pressão no topo, todas
  as threads: 68³ = 314 432 elementos, **971 244 GDL**, iterativo, 428
  iterações (resíduo 9,3e-9): montagem 3,95 s, pré-condicionador 0,58 s,
  solução 14,73 s, tensões 2,48 s, **total 21,9 s**, **pico de memória
  2,19 GB** (< 8 GB; já abaixo dos 60 s do REQ-G-21). Direto × iterativo
  (total): 882 GDL 0,02 × 0,01 s; 3630 GDL 0,16 × 0,05 s; 6084 GDL 0,49 ×
  0,07 s; 13 872 GDL 4,3 × 0,15 s; 45 000 GDL 60 × 0,5 s; 86 490 GDL 258 ×
  1,1 s. `kIterativeThreshold` = 5000: abaixo disso o direto leva < 0,3 s
  e é o mais robusto.
- [x] **T15** Documentação: `architecture.md`, `README.md`, roadmap.
- [ ] **T16** [M] Roteiro manual (AC-9).
- [x] **T90** CI nas três plataformas.
  Em 2026-12-31, os seis jobs do CI passaram (commit 94d2acc, execução 53044170007).
- [x] **T91** clang-tidy (em paralelo) e clang-format nos arquivos novos e
  alterados; sem Qt em `core`, `geom`, `mesher`, `setup`. Nota: 62 arquivos no clang-tidy em paralelo (11 threads), achados corrigidos e a nova passada limpa; suíte completa 1641 de 1641 (os dois testes de fumaça só estouram o tempo com `-j 8` e passam sozinhos, como na 024).

## Matriz de rastreabilidade

| Requisito | Tarefas | Testes |
|-----------|---------|--------|
| 01, 02 | T01, T02, T03 | test_solid_tensor, test_solid_element |
| 03 | T03 | test_solid_patch |
| 04, 05 | T03, T05 | test_solid_element, test_solid_analysis |
| 06 | T01, T08, T11 | test_build_solid, test_solid_ui |
| 07, 08 | T05, T08 | test_solid_analysis, test_build_solid |
| 09, 10 | T07, T08, T10, T11 | test_face_index, test_build_solid, test_solid_scene, test_solid_ui |
| 11 a 14 | T03, T08, T11 | test_solid_element, test_build_solid, test_solid_ui |
| 15 | T05 | test_solid_analysis |
| 16, 18, 19 | T04, T05, T11 | test_iterative_solver, test_solid_ui |
| 17, 20 | T05, T08, T11 | test_solid_analysis, test_solid_ui |
| 21 | T02, T05, T12 | test_solid_tensor, test_solid_fields, test_solid_results |
| 22 a 24 | T10, T12 | test_solid_scene, test_cut_scene, test_solid_results |
| 25, 26 | T09 | test_project_solid |
| 27 | T11, T13 | test_solid_ui |
| N01 | T14 | bench_elasticity_3d |
| N02 | T06 | test_elasticity_3d_benchmarks |
| N03 | T04, T05 | test_iterative_solver, test_solid_analysis |
| N04 | T90 | CI |
