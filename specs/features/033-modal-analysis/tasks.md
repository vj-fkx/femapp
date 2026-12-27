# Tarefas — 033 modal-analysis

Status: em andamento
Design: [design.md](design.md) · Requisitos: [requirements.md](requirements.md)

- [ ] **T01** O esqueleto comum: `modal_analysis.hpp`, `CoreResult`,
  `AnalysisSettings`, `fieldsOf` do modo, a versão 14 do projeto.
- [ ] **T02** [P] `core`: o Lanczos, `runModal`, a contagem, as massas efetivas,
  `bench_modal`. Cobre: 01 a 08, 10, NFR-02 a 04.
- [ ] **T03** [P] Massas pontuais: `core`, `setup`, `app`, projeto. Cobre: 09,
  parte do 13.
- [ ] **T04** [P] `io`: o resultado e as opções no projeto, o `.vtu`. Cobre: 13, 14.
- [ ] **T05** [P] `app`: o diálogo, a tabela dos modos, o relatório, a vista, uma
  análise só para todos os casos. Cobre: 10 a 12, 15.
- [ ] **T06** Os benchmarks NAFEMS e exatos. Cobre: NFR-01.
- [ ] **T07** `architecture.md`, `roadmap.md`, `README.md`.
- [ ] **T08** [M] O roteiro do AC-7.
- [ ] **T90** Build e testes nas três plataformas (CI).
- [ ] **T91** `clang-format` e `clang-tidy` sem pendências.
- [ ] **T92** Conferir os critérios de aceite.

## Rastreabilidade

| Requisito | Tarefas | Testes |
|---|---|---|
| REQ-033-01 a 08 | T02 | `test_lanczos.cpp`, `test_modal_analysis.cpp` |
| REQ-033-09 | T03 | `test_nodal_mass.cpp`, `setup`, `io`, `app` |
| REQ-033-10 a 12, 15 | T02, T05 | `test_analysis.cpp`, os de `app` |
| REQ-033-13, 14 | T03, T04 | `test_project_v14.cpp`, `test_vtu_export.cpp` |
| NFR-033-01 | T06 | `test_modal_benchmarks.cpp` |
| NFR-033-02, 04 | T02 | `test_modal_analysis.cpp` |
| NFR-033-03 | T02 | `bench_modal` |
