# Tarefas — 036 mixed-models

Status: em andamento
Design: [design.md](design.md) · Requisitos: [requirements.md](requirements.md)

- [ ] **T01** `core`: GDL ligados no `DofMap` e no `assembler`. Cobre: partes de 03 e 05.
- [ ] **T02** `core`: localização no sólido e as combinações. Cobre: 02 a 04.
- [ ] **T03** `core`: validação, `StaticProblem`, afastamento pela normal, solver.
  Cobre: 01, 05 a 08, NFR-01 a 04.
- [ ] **T04** `setup`: a ligação no documento, na construção e nas edições. Cobre: 02, 04, 07, 10.
- [ ] **T05** `io`: versão 17. Cobre: 09.
- [ ] **T06** `app` e `render`: comando, propriedades, árvore, símbolos, pt_BR. Cobre: 10.
- [ ] **T07** `bench_mixed`; do desenho ao projeto reaberto. Cobre: NFR-05, AC-2.
- [ ] **T08** `architecture.md`, `roadmap.md`, `README.md`.
- [ ] **T09** [M] O roteiro do AC-6.
- [ ] **T90** Build e testes nas três plataformas (CI).
- [ ] **T91** `clang-format` e `clang-tidy` sem pendências.
- [ ] **T92** Conferir os critérios de aceite.

## Rastreabilidade

| Requisito | Tarefas | Testes |
|---|---|---|
| REQ-036-01, 08 | T03 | `test_mixed_models.cpp` |
| REQ-036-02 a 04 | T02, T04 | `test_solid_ties.cpp`, `test_build_mixed.cpp` |
| REQ-036-05, 06 | T01, T03 | `test_solid_ties.cpp` |
| REQ-036-07 | T03, T04 | `test_mixed_models.cpp`, `test_build_mixed.cpp` |
| REQ-036-09 | T05 | `test_project_v17.cpp` |
| REQ-036-10 | T04, T06 | `test_mixed_ui.cpp` |
| NFR-036-01 a 04 | T01 a T03 | `test_solid_ties.cpp`, `test_mixed_models.cpp` |
| NFR-036-05 | T07 | `bench_mixed` |
