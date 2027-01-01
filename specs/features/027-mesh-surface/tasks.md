# Tarefas — 027 mesh-surface

Status: em andamento
Design: [design.md](design.md) · Requisitos: [requirements.md](requirements.md) · ADR: [0026](../../decisions/0026-superficies-no-solidshape-e-faces-sem-opencascade-no-mesher.md)

Regras:
- Uma tarefa = uma mudança pequena, compilável e testável.
- Testes vêm antes ou junto da implementação que verificam.
- `[P]` marca tarefas que podem ser feitas em paralelo com a anterior.
- `[M]` marca roteiros manuais na interface.
- Marque `[x]` somente com build e testes passando.
- Os IDs abaixo omitem o prefixo: `01` significa `REQ-027-01`; `N01`
  significa `NFR-027-01`.

Aprovado pelo mantenedor em 2026-12-21 ("Start the design and the
implementation of all tasks. Go ahead and do it without stopping."), junto
com o design e a ADR 0026, em paralelo onde der.

## Fase 1 — Interfaces

- [x] **T01** Os headers do design §4 (`drawing.hpp`, `surface.hpp`,
  `face_geometry.hpp`, `surface_contacts.hpp`, `surface_mesher.hpp`, os
  enums de comandos, opções e mensagens), a `SurfaceEntity` no fim do
  `EntityShape` e todos os `visit`/`if constexpr` compilando, com stubs.
  `SolidShape` de casca aberta e `detail::surfaceOf`. Cobre: 01, 31.

## Fase 2 — `geom`

- [x] **T02** A entidade: caixa, resumo, transformação, `translated`, grip,
  snaps, entidades ignoradas, `bodyOf`, sobrecargas de `solidMesh` e afins.
  Testes: `test_surface.cpp`. Cobre: 01, 02, 09, 10, 11.
- [x] **T03** [P] `shellTopology`, `FaceSurface`, `FaceCurve2d` sobre o
  OpenCASCADE, costuras e polos. Testes: `test_face_geometry.cpp`.
  Cobre: 14, 17, 31.
- [x] **T04** [P] O registro de casca aberta (`surfaceRecord`,
  `surfaceFromRecord`). Testes: `test_surface.cpp`. Cobre: 29.
- [x] **T05** Criação: `surfaceProfileOf`, `extrudeSurface`,
  `revolveSurface`, `edgeSurface`, `planeSurface`, `extractFaces`. Testes:
  `test_surface.cpp`. Cobre: 03 a 06, N04.
- [x] **T06** Os comandos: Mode no EXTRUDE e no REVOLVE, EDGESURF,
  PLANESURF, EXTRACTFACES, MESHSURFACE e o tipo Surface no MESHSOLID.
  Testes: `test_surface_commands.cpp`. Cobre: 03 a 06, 12, 13.
- [x] **T07** [P] Importação de cascas abertas e exportação STEP das
  superfícies; `surfaceContacts`. Testes: `test_cad_exchange` (casos
  novos), `test_surface.cpp`. Cobre: 07, 24, 25.

## Fase 3 — `mesher`

- [x] **T08** [P] A métrica no refinamento da CDT. Testes: `test_cdt.cpp`.
  Cobre: 14, 15.
- [x] **T09** A malha de uma face (uv, escala, costura, polo, flips em 3D,
  conferência) com superfícies analíticas de teste. Testes:
  `test_surface_face.cpp`. Cobre: 14 a 17, 20, N02, N03.
- [x] **T10** `Quad4`, suavização e estruturada nas faces. Testes:
  `test_surface_face.cpp`. Cobre: 18, 19.
- [x] **T11** O registro de arestas: partes comuns, nós fixos, divisão.
  Testes: `test_surface_edges.cpp`. Cobre: 16, 22.
- [x] **T12** `meshSurfaces`: itens, tamanho, paralelo, resumo, ligações com
  barras e sólidos varridos. Testes: `test_surface_mesher.cpp`.
  Cobre: 12, 13, 21, 23, 24, 26.
- [x] **T13** `meshDrawing`: etapa, mapa, grupos, relatório, avisos. Testes:
  `test_drawing_mesher_surface.cpp`. Cobre: 13, 21, 22 a 26, 30.

## Fase 4 — `setup` e `io`

- [x] **T14** [P] Elementos de superfície inativos e o aviso. Testes:
  `test_build` (casos novos). Cobre: 28.
- [x] **T15** [P] Projeto na versão 11, a entidade e as opções; o DXF que
  deixa as superfícies de fora. Testes: `test_project_v11.cpp`,
  `test_dxf_writer`. Cobre: 07, 29, 30.

## Fase 5 — `render` e `app`

- [x] **T16** [P] Desenho e escolha das superfícies. Testes:
  `test_drawing_detail`, `test_drawing_picker`, `test_solid_face_pick`.
  Cobre: 08, 09.
- [x] **T17** [P] Menus, painel, comandos, relatório, avisos, atribuições
  recusadas. Testes: `test_surface_ui.cpp`, `test_app`. Cobre: 11, 12, 26,
  28, 32.
- [x] **T18** As traduções pt_BR. Testes: `test_solid_i18n.cpp`. Cobre: 32.

## Fase 6 — Fechamento

- [x] **T19** `bench_surface` em Release, com os números aqui. Cobre: N01.
  Medido em 2026-12-21, com outra compilação (4 processos) em paralelo, o
  melhor de três: uma face curva de 995 mil `Tri3` em 3,28 s (limite: 10 s,
  menor ângulo 22,7°), a mesma de 980 mil `Quad4` em 4,25 s (limite: 12 s) e
  1000 faces ligadas, 973 mil `Tri3`, em 1,09 s (limite: 10 s). A suavização
  com projeções completas custava 5 a 12 s e foi trocada por passos locais de
  Gauss-Newton, em paralelo por cores de nós (o mesmo resultado com 1 ou
  várias threads).
- [x] **T20** `specs/architecture.md`, `README.md`, `specs/roadmap.md`.
- [ ] **T21** [M] O roteiro do AC-9. Cobre: N05.
- [x] **T90** Build e testes verdes nas três plataformas (CI). Cobre: N06.
  Em 2026-12-31, os seis jobs do CI passaram (commit 94d2acc, execução 53044170007).
- [x] **T91** `clang-format` e `clang-tidy` sem pendências.
- [x] **T92** Conferir os critérios de aceite.

## Matriz de rastreabilidade

| Requisito | Tarefas |
|-----------|---------|
| REQ-027-01 | T01, T02 |
| REQ-027-02 | T02, T05 |
| REQ-027-03 a 06 | T05, T06 |
| REQ-027-07 | T07, T15 |
| REQ-027-08 | T16 |
| REQ-027-09 | T02, T16 |
| REQ-027-10 | T02 |
| REQ-027-11 | T02, T17 |
| REQ-027-12 | T06, T12, T17 |
| REQ-027-13 | T06, T12, T13 |
| REQ-027-14, 15 | T08, T09 |
| REQ-027-16 | T09, T11 |
| REQ-027-17 | T03, T09 |
| REQ-027-18, 19 | T10 |
| REQ-027-20 | T09 |
| REQ-027-21 | T12, T13 |
| REQ-027-22 | T11, T13 |
| REQ-027-23, 24 | T07, T12, T13 |
| REQ-027-25 | T07, T13 |
| REQ-027-26 | T12, T13, T17 |
| REQ-027-27 | T09 (qualidade em 3D da 023), T17 |
| REQ-027-28 | T14, T17 |
| REQ-027-29 | T04, T15 |
| REQ-027-30 | T13, T15 |
| REQ-027-31 | T01, T03 |
| REQ-027-32 | T17, T18 |
| NFR-027-01 | T19 |
| NFR-027-02, 03 | T09, T10 |
| NFR-027-04 | T05 |
| NFR-027-05 | T21 |
| NFR-027-06 | T90 |
