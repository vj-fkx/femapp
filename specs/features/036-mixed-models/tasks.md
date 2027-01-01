# Tarefas — 036 mixed-models

Status: em andamento
Design: [design.md](design.md) · Requisitos: [requirements.md](requirements.md)

- [x] **T01** `core`: GDL ligados no `DofMap` e no `assembler`. Cobre: partes de 03 e 05.
- [x] **T02** `core`: localização no sólido e as combinações. Cobre: 02 a 04.
- [x] **T03** `core`: validação, `StaticProblem`, afastamento pela normal, solver.
  Cobre: 01, 05 a 08, NFR-01 a 04.
- [x] **T04** `setup`: a ligação no documento, na construção e nas edições. Cobre: 02, 04, 07, 10.
- [x] **T05** `io`: versão 17. Cobre: 09.
- [x] **T06** `app` e `render`: comando, propriedades, árvore, símbolos, pt_BR. Cobre: 10.
- [x] **T07** `bench_mixed`; do desenho ao projeto reaberto. Cobre: NFR-05, AC-2.
  - `bench_mixed`, Release (2026-12-28): 96 591 GDL, solver direto, 94,6 s e pico de
    1,23 GB. Limites: 150 s e 6 GB. O iterativo dá o mesmo resultado em 12 s, mas não
    converge com uma parede de 0,02 m.
- [x] **T08** `architecture.md`, `roadmap.md`, `README.md`.
- [ ] **T09** [M] O roteiro do AC-6.
- [x] **T90** Build e testes nas três plataformas (CI).
  Em 2026-12-31, os seis jobs do CI passaram (commit 94d2acc, execução 53044170007).
- [x] **T91** `clang-format` e `clang-tidy` sem pendências.
- [x] **T92** Conferir os critérios de aceite.
  - 2026-12-29, Windows (MSVC, Debug): 2389 de 2390 testes e os 3 de fumaça. A falha
    era do próprio teste (`test_mixed_ui.cpp` lia os símbolos antes de serem
    refeitos); corrigido, os 3 casos `[mixed]` de `test_app_widgets` passam. `test_core`
    em Release: 597/597. `clang-tidy` limpo nos 30 arquivos mudados; depois das correções
    dele, 116 testes das 025, 035 e 036 repetidos, todos passam. Faltam o roteiro (T09, AC-6) e o CI (T90).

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
