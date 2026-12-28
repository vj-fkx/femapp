# Tarefas — 035 shell-elements

Status: em andamento
Design: [design.md](design.md) · Requisitos: [requirements.md](requirements.md)

- [x] **T01** O esqueleto comum: os tipos de `core`, `mesher` e `setup`, a versão
  16 do projeto. Cobre: partes de 03 a 06, 09 e 14.
- [ ] **T02** [P] `core`: `ShellElement` (rigidez, cargas, molas, massa,
  recuperação), testes de malha e benchmarks. Cobre: 01, 02, 04, 05, 08, 09,
  NFR-01 a 04.
- [ ] **T03** [P] `core`: validação, `StaticProblem`, campos e médias, análises.
  Cobre: 03 a 05, 07, 08, 10, 11, NFR-06.
- [ ] **T04** [P] `mesher` e `setup`: bordas de superfície, alvos, atribuição,
  cargas, unidades, seguimento. Cobre: 03 a 07, 13.
- [ ] **T05** [P] `io`: projeto e `.vtu`. Cobre: 14, 15.
- [ ] **T06** [P] `app` e `render`: atribuição, cargas, escolha de bordas,
  símbolos, resultados. Cobre: 06, 10, 12, 16.
- [ ] **T07** Do desenho ao projeto salvo e reaberto; `bench_shell`. Cobre: AC-1
  a AC-6, NFR-05.
- [ ] **T08** `architecture.md`, `roadmap.md`, `README.md`.
- [ ] **T09** [M] O roteiro do AC-7.
- [ ] **T90** Build e testes nas três plataformas (CI).
- [ ] **T91** `clang-format` e `clang-tidy` sem pendências.
- [ ] **T92** Conferir os critérios de aceite.

## Rastreabilidade

| Requisito | Tarefas | Testes |
|---|---|---|
| REQ-035-01, 02 | T02 | `test_shell_element.cpp`, `test_shell_patch.cpp` |
| REQ-035-03, 04, 05, 07 | T03, T04 | `test_shell_analysis.cpp`, `test_build_shell.cpp` |
| REQ-035-06, 13 | T04, T06 | `test_build_shell.cpp`, `test_follow_entities.cpp`, `test_shell_ui.cpp` |
| REQ-035-08 | T02, T03 | `test_shell_element.cpp`, `test_shell_analysis.cpp` |
| REQ-035-09 a 11 | T02, T03 | `test_shell_analysis.cpp` |
| REQ-035-12, 16 | T06 | `test_shell_ui.cpp` |
| REQ-035-14, 15 | T05 | `test_project_v16.cpp`, `test_vtu_export.cpp` |
| NFR-035-01 a 04 | T02 | `test_shell_patch.cpp`, `test_shell_benchmarks.cpp` |
| NFR-035-05, 06 | T03, T07 | `bench_shell`, `test_shell_analysis.cpp` |
