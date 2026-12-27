# Tarefas — 034 transient-dynamics

Status: em andamento
Design: [design.md](design.md) · Requisitos: [requirements.md](requirements.md)

- [x] **T01** O esqueleto comum: `time_function`, `transient_analysis.hpp`,
  `CoreResult`, `AnalysisSettings`, `LoadCase::time`, as parcelas na `setup`, a
  versão 15 do projeto. Cobre: 05, partes de 11, 13 e 17.
- [ ] **T02** [P] `core`: Newmark, superposição modal, amortecimento, base,
  recuperação, verificações, `bench_transient`. Cobre: 01 a 04, 06 a 13, NFR-01 a 04.
- [ ] **T03** [P] `app`: o diálogo da análise, a função do tempo do caso, o
  relatório. Cobre: 13, 14, parte do 19.
- [ ] **T04** [P] `io`: funções, opções e resultado no projeto, o `.vtu`. Cobre: 17, 18.
- [ ] **T05** [P] `app`: os instantes nas tabelas e na vista, a animação, o
  gráfico e o CSV. Cobre: 15, 16, parte do 19.
- [ ] **T06** Do desenho ao projeto salvo e reaberto. Cobre: AC-1, 3, 4.
- [ ] **T07** `architecture.md`, `roadmap.md`, `README.md`.
- [ ] **T08** [M] O roteiro do AC-6.
- [ ] **T90** Build e testes nas três plataformas (CI).
- [ ] **T91** `clang-format` e `clang-tidy` sem pendências.
- [ ] **T92** Conferir os critérios de aceite.

## Rastreabilidade

| Requisito | Tarefas | Testes |
|---|---|---|
| REQ-034-01 a 04, 06 a 13 | T02 | `test_transient_analysis.cpp` |
| REQ-034-05, 11 | T01, T02 | `test_time_function.cpp`, `test_analysis.cpp` |
| REQ-034-13, 14 | T01, T03 | os de `app`, `test_transient_ui.cpp` |
| REQ-034-15, 16 | T05 | `test_transient_ui.cpp`, `test_time_history.cpp` |
| REQ-034-17, 18 | T04 | `test_project_v15.cpp`, `test_vtu_export.cpp` |
| REQ-034-19 | T03, T05 | teste de tradução existente |
| NFR-034-01, 02, 04 | T02 | `test_transient_benchmarks.cpp`, `test_transient_analysis.cpp` |
| NFR-034-03 | T02 | `bench_transient` |
