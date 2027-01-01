# Tarefas — 033 modal-analysis

Status: em andamento
Design: [design.md](design.md) · Requisitos: [requirements.md](requirements.md)

- [x] **T01** O esqueleto comum: `modal_analysis.hpp`, `CoreResult`,
  `AnalysisSettings`, `fieldsOf` do modo, a versão 14 do projeto.
- [x] **T02** [P] `core`: o Lanczos, `runModal`, a contagem, as massas efetivas,
  `bench_modal`. Cobre: 01 a 08, 10, NFR-02 a 04.
  - `bench_modal`, Release, 12 threads, 10 modos (2026-12-27; os dois primeiros
    sem outra carga):

    | Caso | Solver | Tempo | Pico | Limite |
    |---|---|---|---|---|
    | Pórtico, 1800 nós (~10 mil GDL) | direto | 1,44 s | 0,11 GB | 5 s |
    | `Hex8` 32³ (~105 mil GDL) | iterativo | 50,4 s | 0,82 GB | 300 s |
    | `Hex8` 68³ (~970 mil GDL) | iterativo | 1135 s | 6,87 GB | 8 GB |
- [x] **T03** [P] Massas pontuais: `core`, `setup`, `app`, projeto. Cobre: 09,
  parte do 13.
- [x] **T04** [P] `io`: o resultado e as opções no projeto, o `.vtu`. Cobre: 13, 14.
- [x] **T05** [P] `app`: o diálogo, a tabela dos modos, o relatório, a vista, uma
  análise só para todos os casos. Cobre: 10 a 12, 15.
- [x] **T06** Os benchmarks NAFEMS e exatos. Cobre: NFR-01.
  - Erros contra as referências (o maior modo de cada um): FV2 0,51%; FV4
    0,90%; FV5 0,78%; FV32 0,56% (`Quad8`) e 0,73% (`Quad4`); FV52 com os lados
    presos 0,81% (`Hex20`) e 1,82% (`Hex8`). Os dados e as referências são de
    memória, não conferidos com o relatório da NAFEMS.
- [x] **T07** `architecture.md`, `roadmap.md`, `README.md`.
- [ ] **T08** [M] O roteiro do AC-7.
- [x] **T90** Build e testes nas três plataformas (CI).
  Em 2026-12-31, os seis jobs do CI passaram (commit 94d2acc, execução 53044170007).
- [x] **T91** `clang-format` e `clang-tidy` sem pendências.
- [x] **T92** Conferir os critérios de aceite.
  - 2026-12-27, Windows (MSVC, Debug): 2187/2187 testes e os 3 de fumaça;
    `clang-tidy` limpo. Faltam o roteiro (T08, AC-7) e o CI (T90).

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
