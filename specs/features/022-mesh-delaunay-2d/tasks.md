# Tarefas — 022 mesh-delaunay-2d

Status: em andamento
Design: [design.md](design.md) · Requisitos: [requirements.md](requirements.md) · ADR: [0021](../../decisions/0021-malha-livre-padrao-e-borda-fixa.md)

Regras:
- Uma tarefa = uma mudança pequena, compilável e testável.
- Testes vêm antes ou junto da implementação que verificam.
- `[P]` marca tarefas que podem ser feitas em paralelo com a anterior.
- `[M]` marca roteiros manuais na interface.
- Marque `[x]` somente com build e testes passando.
- Os IDs abaixo omitem o prefixo: `01` significa `REQ-022-01`; `N01`
  significa `NFR-022-01`.

Aprovado pelo mantenedor em 2026-12-18, junto com o design ("perform all
the tasks for this feature without stopping"), em paralelo onde der.

## Fase 1 — As opções em `geom` e os blocos do gerador

- [x] **T01** `RegionMethod`, `RegionMeshOptions::method` e `size` (o
  SCALE escala o tamanho); os testes da 021 que esperam a grade pedem
  `Structured`.
  Arquivos: `src/geom/include/fem/geom/drawing.hpp`, `src/geom/transform.cpp`,
  `tests/unit/geom/test_region_corners.cpp`. Cobre: 01, 02.

- [x] **T02** [P] Os predicados exatos (design §5.1), com
  `-ffp-contract=off`; testes quase degenerados contra a aritmética exata
  de inteiros.
  Arquivos: `src/mesher/detail/predicates.*`, `tests/unit/mesher/test_predicates.cpp`.
  Cobre: N02.

- [x] **T03** [P] A triangulação de Delaunay restrita (design §5.2):
  inserção, restrições, dentro e fora; testes de Delaunay restrito,
  colineares, cocirculares e polígonos aleatórios.
  Arquivos: `src/mesher/detail/cdt.*`, `tests/unit/mesher/test_cdt.cpp`.
  Cobre: 04, N02, N04.
  Nota: sem a translação para a origem da caixa (design §5.2, ajustado).

- [x] **T04** [P] O campo de tamanho (design §5.3); testes do furo pequeno,
  da faixa estreita e da inclinação 0,3.
  Arquivos: `src/mesher/detail/size_field.*`, `tests/unit/mesher/test_size_field.cpp`.
  Cobre: 02, 06.

- [x] **T05** O refinamento (design §5.6): circuncentros, segmentos
  invadidos, cascas concêntricas, trechos congelados, limites, cancelamento.
  Arquivos: `src/mesher/detail/cdt.*` (refine), `tests/unit/mesher/test_cdt.cpp`.
  Cobre: 05, N02.

- [x] **T06** [P] A recombinação, a divisão em `Quad4` e a suavização
  (design §5.7, §5.8).
  Arquivos: `src/mesher/detail/quad_split.*`, `tests/unit/mesher/test_free_mesher.cpp`.
  Cobre: 08, 09, 10.

- [x] **T07** `freeRegionMesh` (design §4): a borda e as barras de uma
  região em 2D, o refinamento, `Tri3` ou `Quad4`, a volta ao 3D.
  Testes: quadrado, chapa com três furos, disco, spline, cantos de 10° e
  1°, ângulos, nós sobre as curvas, conformidade.
  Arquivos: `src/mesher/free_mesher.cpp`, `src/mesher/include/fem/mesher/free_mesher.hpp`,
  `tests/unit/mesher/test_free_mesher.cpp`. Cobre: 04, 05, 07 a 10, N04.

## Fase 2 — A junção no `meshDrawing`

- [x] **T08** Os trechos de borda, a sobreposição, as barras internas, os
  lados pares e o `meshDrawing` novo (design §5.4, §5.5, §5.7.4, §5.9):
  o método por região, a queda para livre, o mapa e o relatório.
  Testes: livres e estruturadas vizinhas, viga na borda, enrijecedor
  dentro, ponto dentro, sobreposição, 1 e 8 threads, cancelamento.
  Arquivos: `src/mesher/detail/region_border.*`, `src/mesher/transfinite_mesher.*`,
  `src/mesher/drawing_mesher.*`, `tests/unit/mesher/test_drawing_mesher.cpp`.
  Cobre: 03, 11 a 14, 17 a 19.

- [x] **T09** `bench_delaunay` em Release, o melhor de três; os números
  aqui.
  Arquivos: `tests/perf/bench_delaunay.cpp`, `tests/CMakeLists.txt`. Cobre: N01.
  Em 2026-12-18 (Release, 12 núcleos): 1 região, 1 001 170 `Tri3` em
  2,2 s (limite 5 s); 999 806 `Quad4` em 3,6 s (limite 6 s); 1000 regiões
  com lados comuns, 1 012 722 `Tri3` em 0,9 s (limite 4 s). A suavização
  usa vizinhança em vetores planos e guarda a qualidade de cada elemento.

## Fase 3 — Projeto, comando e `app`

- [x] **T10** [P] Versão 7 (design §5.10) e as migrações 5 → 6 (Free) e
  6 → 7 (Structured).
  Arquivos: `src/io/*`, `tests/unit/io/test_project_v5.cpp`. Cobre: 21.

- [x] **T11** [P] O MESHREGION com Método e Tamanho (design §5.11).
  Arquivos: `src/geom/mesh_region_command.cpp`, `src/geom/include/fem/geom/commands.hpp`,
  `tests/unit/geom/test_mesh_region_command.cpp`. Cobre: 15.

- [x] **T12** O `app`: o painel (método, tamanho, só leitura), o relatório e
  os erros novos, as mensagens do MESHREGION, o pt_BR; os testes do `app`
  da 021 com `Structured`.
  Arquivos: `src/app/fields.*`, `src/app/line_mesh_text.*`,
  `src/app/drafting_controller.cpp`, `src/app/i18n/femapp_pt_BR.ts`,
  `tests/unit/app_widgets/test_region_mesh.cpp`. Cobre: 16, 17, 20.

## Fase 4 — Roteiro e documentação

- [ ] **T13** [M] Roteiro manual (AC-9).
  Cobre: 01 a 17, N01.

- [x] **T14** A documentação: `architecture.md` e `README.md`.

## Fase 5 — Fechamento

- [x] **T90** Build e testes verdes nos presets das três plataformas (CI)
  Local (windows-msvc, dev): 1434 testes verdes em 2026-12-18; depois das
  correções do clang-tidy e da suavização mais rápida, `test_mesher` e os
  testes de região do `test_app_widgets` refeitos, verdes. Falta o CI, que
  pede o push.
  Em 2026-12-31, os seis jobs do CI passaram (commit 94d2acc, execução 53044170007).
- [x] **T91** `clang-format` e `clang-tidy` sem pendências; `geom` e
  `mesher` sem Qt
- [ ] **T92** Conferir todos os critérios de aceite de `requirements.md`,
  com a cobertura de `mesher` ≥ 80% (N03)
  Em 2026-12-18: AC-1 a AC-8 conferidos e marcados; o AC-9 é o roteiro
  T13. A cobertura de `mesher` é medida pelo gate do CI, que roda no T90.
- [x] **T93** Atualizar `specs/roadmap.md` (status) e documentação afetada

## Matriz de rastreabilidade

| Requisito | Tarefas | Testes |
|-----------|---------|--------|
| REQ-022-01 | T01, T08 | `test_region_corners.cpp`, `test_drawing_mesher.cpp` |
| REQ-022-02 | T01, T04 | `test_size_field.cpp` |
| REQ-022-03 | T08 | `test_drawing_mesher.cpp` |
| REQ-022-04 | T03, T07 | `test_cdt.cpp`, `test_free_mesher.cpp` |
| REQ-022-05 | T05, T07 | `test_cdt.cpp`, `test_free_mesher.cpp` |
| REQ-022-06 | T04 | `test_size_field.cpp` |
| REQ-022-07 | T07 | `test_free_mesher.cpp` |
| REQ-022-08 | T06, T07 | `test_free_mesher.cpp` |
| REQ-022-09 | T06 | `test_free_mesher.cpp` |
| REQ-022-10 | T06, T07 | `test_free_mesher.cpp` |
| REQ-022-11 | T08 | `test_drawing_mesher.cpp` |
| REQ-022-12 | T08 | `test_drawing_mesher.cpp` |
| REQ-022-13 | T08 | `test_drawing_mesher.cpp` |
| REQ-022-14 | T08 | `test_drawing_mesher.cpp` |
| REQ-022-15 | T11 | `test_mesh_region_command.cpp` |
| REQ-022-16 | T12 | `test_region_mesh.cpp` |
| REQ-022-17 | T08, T12 | `test_drawing_mesher.cpp`, `test_region_mesh.cpp` |
| REQ-022-18 | T08 | `test_drawing_mesher.cpp` |
| REQ-022-19 | T08 | `test_drawing_mesher.cpp` |
| REQ-022-20 | T12 | `test_region_mesh.cpp` |
| REQ-022-21 | T10 | `test_project_v5.cpp` |
| NFR-022-01 | T09, T13 | `bench_delaunay.cpp`, roteiro |
| NFR-022-02 | T02, T03, T05 | `test_predicates.cpp`, `test_cdt.cpp` |
| NFR-022-03 | T92 | CI |
| NFR-022-04 | T03, T07 | `test_cdt.cpp`, `test_free_mesher.cpp` |
