# Tarefas — 026 mesh-sweep-3d

Status: em andamento
Design: [design.md](design.md) · Requisitos: [requirements.md](requirements.md) · ADR: [0025](../../decisions/0025-varredura-reconhecida-no-geom-e-faces-por-indice.md)

Regras:
- Uma tarefa = uma mudança pequena, compilável e testável.
- Testes vêm antes ou junto da implementação que verificam.
- `[P]` marca tarefas que podem ser feitas em paralelo com a anterior.
- `[M]` marca roteiros manuais na interface.
- Marque `[x]` somente com build e testes passando.
- Os IDs abaixo omitem o prefixo: `01` significa `REQ-026-01`; `N01`
  significa `NFR-026-01`.

Aprovado pelo mantenedor em 2026-12-21 ("Approved. Move on to the feature
implementation fully"), junto com o design e a ADR 0025, em paralelo onde
der.

## Fase 1 — Interfaces

- [ ] **T01** Os headers do design §4 e §5, o registro no CMake, os stubs e
  os `switch`/`visit` com os casos novos compilando. Cobre: 05, 17, 22, 27.

## Fase 2 — `geom`

- [ ] **T02** O reconhecimento: `solidSweeps`, `regionSweep`, `sweepPoint`,
  com o cache. Testes: `test_sweep.cpp`. Cobre: 01, 02, 03, 05.
- [ ] **T03** [P] `nearestFace` e `matchFaces`. Testes:
  `test_solid_faces_follow.cpp`. Cobre: 21, 23.
- [ ] **T04** [P] As opções que acompanham cópias e transformações e as
  derivações das faces nos comandos de sólidos. Cobre: 17, 23.
- [ ] **T05** [P] MESHSOLID, MESHSWEEP e as edições do painel. Testes:
  `test_mesh_solid_command.cpp`, `test_mesh_sweep_command.cpp`. Cobre: 05,
  17, 18.

## Fase 3 — `mesher`

- [ ] **T06** O item como volume. Testes: `test_sweep_volume.cpp`. Cobre: 13, 15.
- [ ] **T07** [P] O plano: contatos, modos, cortes, classes, divisões,
  origem das seções. Testes: `test_sweep_plan.cpp`. Cobre: 03, 08, 13, 14, 15.
- [ ] **T08** [P] As seções, as camadas, o eixo, a união e o jacobiano.
  Testes: `test_sweep_mesher.cpp`. Cobre: 06 a 14, N02, N03.
- [ ] **T09** A conferência de interseção, contato parcial e toques. Testes:
  `test_sweep_check.cpp`. Cobre: 15, 16.
- [ ] **T10** `meshDrawing` com os itens varridos, o mapa e o relatório.
  Testes: `test_drawing_mesher_sweep.cpp`. Cobre: 04, 05, 12, 16, 19, 22, 27.

## Fase 4 — `setup` e `io`

- [ ] **T11** [P] O alvo de face de sólido, a resolução, as verificações e
  os grupos. Testes: `test_solid_faces.cpp`. Cobre: 20, 21, 22, 24, 25, 27.
- [ ] **T12** [P] As atribuições que seguem edições e cópias. Cobre: 23.
- [ ] **T13** [P] O projeto versão 10. Testes: `test_project_v10.cpp`.
  Cobre: 26.
- [ ] **T14** [P] Os grupos de superfície no `.vtu`. Cobre: 27.

## Fase 5 — `render` e `app`

- [ ] **T15** [P] A escolha e o destaque das faces no desenho e na malha, e
  as atribuições com elas. Cobre: 20, 21.
- [ ] **T16** [P] O painel de propriedades, os menus e os textos dos
  comandos. Cobre: 17, 18.
- [ ] **T17** [P] O relatório, os erros, o progresso e as verificações.
  Cobre: 04, 12, 15, 16, 19, 23, 24, 25.
- [ ] **T18** As traduções pt_BR. Cobre: 28.

## Fase 6 — Fechamento

- [ ] **T19** O caminho inteiro: Lamé e viga em balanço. Testes:
  `test_sweep_benchmarks.cpp`. Cobre: N04.
- [ ] **T20** `bench_sweep` em Release, com os números aqui. Cobre: N01.
- [ ] **T21** `specs/architecture.md`, `README.md`, `specs/roadmap.md`.
- [ ] **T22** [M] O roteiro do AC-9. Cobre: N05.
- [ ] **T90** Build e testes verdes nas três plataformas (CI). Cobre: N06.
- [ ] **T91** `clang-format` e `clang-tidy` sem pendências.
- [ ] **T92** Conferir os critérios de aceite.

## Matriz de rastreabilidade

| Requisito | Tarefas |
|-----------|---------|
| REQ-026-01, 02 | T02 |
| REQ-026-03 | T02, T07 |
| REQ-026-04 | T10, T17 |
| REQ-026-05 | T01, T02, T05, T10 |
| REQ-026-06, 07, 09, 10, 11 | T08 |
| REQ-026-08 | T07, T08 |
| REQ-026-12 | T08, T10, T17 |
| REQ-026-13 | T06, T07, T08 |
| REQ-026-14 | T07, T08 |
| REQ-026-15 | T06, T07, T09, T17 |
| REQ-026-16 | T09, T10, T17 |
| REQ-026-17 | T01, T04, T05, T16 |
| REQ-026-18 | T05, T16 |
| REQ-026-19 | T10, T17 |
| REQ-026-20, 21 | T03, T11, T15 |
| REQ-026-22 | T01, T10, T11 |
| REQ-026-23 | T03, T04, T12, T17 |
| REQ-026-24, 25 | T11, T17 |
| REQ-026-26 | T13 |
| REQ-026-27 | T01, T10, T11, T14 |
| REQ-026-28 | T18 |
| NFR-026-01 | T20 |
| NFR-026-02, 03 | T08 |
| NFR-026-04 | T19 |
| NFR-026-05 | T22 |
| NFR-026-06 | T90 |
