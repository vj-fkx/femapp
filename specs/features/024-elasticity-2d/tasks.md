# Tarefas — 024 elasticity-2d

Status: em andamento
Design: [design.md](design.md) · Requisitos: [requirements.md](requirements.md) · ADR: [0023](../../decisions/0023-cargas-de-borda-nos-dados-do-elemento.md)

Regras:
- Uma tarefa = uma mudança pequena, compilável e testável.
- Testes vêm antes ou junto da implementação que verificam.
- `[P]` marca tarefas que podem ser feitas em paralelo com a anterior.
- `[M]` marca roteiros manuais na interface.
- Marque `[x]` somente com build e testes passando.
- Os IDs abaixo omitem o prefixo: `01` significa `REQ-024-01`; `N01`
  significa `NFR-024-01`.

Aprovado pelo mantenedor em 2026-12-18, junto com o design ("Everything
approved… get it done today"), em paralelo onde der.

## Fase 1 — Interfaces

- [ ] **T01** Os headers públicos do design §4: `core/plane.hpp`,
  `core/plane_element.hpp`, `core/plane_fields.hpp`, as adições a
  `model.hpp` e `static_analysis.hpp`; `setup/document.hpp` (alvo de borda,
  itens e ações); `Derivation::Kind::Reversed`; `render/plane_scene.hpp`,
  `region_edge_pick.hpp`; o registro no CMake; os `switch`/`visit` que
  precisam dos casos novos compilando. Cobre: 01, 06, 10 a 14.

## Fase 2 — `core`

- [ ] **T02** O tensor plano: D, principais, von Mises, Tresca.
  Testes: valores à mão. Arquivos: `src/core/plane.cpp`,
  `tests/unit/core/test_plane_tensor.cpp`. Cobre: 01, 05.
- [ ] **T03** O `PlaneElement`: `Tri3`, `Quad4` padrão e QM6 com a correção
  pelo volume, três estados, ΔT, deformação inicial, peso, lados com tração
  e mola; `planeResult` (tensões nos cantos e no centroide). Testes:
  simetria, modos rígidos, patch test distorcido (3 estados × 3 elementos),
  cargas de lado, barra aquecida impedida. Arquivos:
  `src/core/plane_element.cpp`, `tests/unit/core/test_plane_element.cpp`,
  `tests/verification/test_plane_patch.cpp`. Cobre: 01 a 05, 11, 14.
- [ ] **T04** A análise: `resolve` com a dimensão, `Model::inactive`, a
  validação 2D, o conjunto 2D no `prepare`, o eixo do axissimétrico, as
  molas nos nós, a recuperação (`planes`, `springForces`) em paralelo; a
  recusa na segunda ordem e na flambagem. Testes: validação, molas, eixo,
  chapa com enrijecedor `Beam2D`, threads iguais. Arquivos:
  `src/core/model.cpp`, `model_validation.cpp`, `static_analysis.cpp`,
  `detail/*`, `second_order.cpp`, `buckling.cpp`,
  `tests/unit/core/test_plane_analysis.cpp`. Cobre: 08, 09, 13 a 16, N03.
- [ ] **T05** [P] Os campos: `planeField` (média por grupo e por
  elemento), extremos, `planeValueAt`. Testes. Arquivos:
  `src/core/plane_fields.cpp`, `tests/unit/core/test_plane_fields.cpp`.
  Cobre: 17 a 19.
- [ ] **T06** Os benchmarks de verificação: flexão pura, Cook, Kirsch,
  Lamé (plano de deformação e axissimétrico), NAFEMS LE1. Arquivo:
  `tests/verification/test_elasticity_2d_benchmarks.cpp`. Cobre: N02.

## Fase 3 — `geom`, `mesher`, `setup`

- [ ] **T07** [P] `Derivation::Reversed` no espelhamento de região; `loop`
  e `edge` nos nós da borda da malha estruturada. Testes. Arquivos:
  `src/geom/transform.cpp` (e o comando MIRROR), `src/mesher/drawing_mesher.cpp`,
  testes em `tests/unit/geom` e `tests/unit/mesher`. Cobre: 10.
- [ ] **T08** O `setup`: `MeshContext::map` como `DrawingMeshMap`; o
  `buildModel` das atribuições 2D, das bordas (lados e valores lineares),
  das molas, das ações novas e das linhas inativas; `followEntities` com
  `Reversed`; `editing`, `convert`, `document.cpp`. Testes: região, grupo,
  elementos; borda livre e estruturada; nova malha; MOVE e MIRROR; linhas
  inativas; molas; unidades. Arquivos: `src/setup/*`,
  `tests/unit/setup/test_build_plane.cpp`. Cobre: 06, 08 a 14.

## Fase 4 — `io`

- [ ] **T09** [P] Projeto versão 8: itens, ações, alvos de borda, bordas do
  mapa, resultados 2D; migração; o `.vtu` com as tensões. Testes: ida e
  volta, v7 abre, campos do `.vtu`. Arquivos: `src/io/*`,
  `tests/unit/io/test_project_plane.cpp`. Cobre: 21, 22.

## Fase 5 — `render`

- [ ] **T10** [P] `PlaneScene`, `PlaneLayer` e shaders, desenho no modo
  resultado, `pickPlane`, `pickRegionEdge`, o destaque dos lados
  escolhidos. Testes. Arquivos: `src/render/plane_*`,
  `src/render/region_edge_pick.*`, `src/render/shaders/plane*`,
  `result_picker.*`, `viewport.*`, `scene_renderer.cpp`,
  `tests/unit/render/test_plane_scene.cpp`. Cobre: 10, 17, 19, 20.

## Fase 6 — `app`

- [ ] **T11** Os textos (`plane_text.*`), os diálogos e os campos da
  atribuição 2D, das molas e da carga de borda; a árvore, os símbolos, o
  painel de propriedades; os menus; a escolha de lados de região; o
  `selectedTargets` aceitando regiões. Testes. Cobre: 06, 07, 10 a 14, 23.
- [ ] **T12** Os resultados: as grandezas 2D no dock (nomes pelo estado),
  média/por elemento, a cena e os valores, a consulta, os extremos, as
  forças nas molas, a tabela "Plane stresses". Testes. Cobre: 17 a 20, 23.
- [ ] **T13** As traduções pt_BR. Teste. Cobre: 23.

## Fase 7 — Fechamento

- [ ] **T14** `bench_elasticity_2d` em Release (N01) com o número aqui.
- [ ] **T15** Documentação: `architecture.md`, `README.md`, roadmap.
- [ ] **T16** [M] Roteiro manual (AC-9).
- [ ] **T90** CI nas três plataformas.
- [ ] **T91** clang-tidy e clang-format nos arquivos novos e alterados;
  sem Qt em `core`, `geom`, `mesher`, `setup`.

## Matriz de rastreabilidade

| Requisito | Tarefas | Testes |
|-----------|---------|--------|
| 01 | T01, T02, T03 | test_plane_tensor, test_plane_element |
| 02, 03 | T03 | test_plane_element, test_plane_patch |
| 04, 05 | T02, T03 | test_plane_element, test_plane_tensor |
| 06, 07 | T01, T08, T11 | test_build_plane, test_plane_ui |
| 08, 09 | T04, T08 | test_plane_analysis, test_build_plane |
| 10 | T01, T07, T08, T10, T11 | test_build_plane, test_region_edge_pick, geom/mesher |
| 11, 12 | T03, T08, T11 | test_plane_element, test_build_plane |
| 13, 14 | T03, T04, T08, T11 | test_plane_analysis, test_build_plane |
| 15, 16 | T04 | test_plane_analysis |
| 17 a 20 | T05, T10, T12 | test_plane_fields, test_plane_scene, test_plane_ui |
| 21, 22 | T09 | test_project_plane |
| 23 | T11 a T13 | test_plane_ui |
| N01 | T14 | bench_elasticity_2d |
| N02 | T06 | test_elasticity_2d_benchmarks |
| N03 | T04 | test_plane_analysis |
| N04 | T90 | CI |
