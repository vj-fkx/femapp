# Tarefas — 034 transient-dynamics

Status: em andamento
Design: [design.md](design.md) · Requisitos: [requirements.md](requirements.md)

- [x] **T01** O esqueleto comum: `time_function`, `transient_analysis.hpp`,
  `CoreResult`, `AnalysisSettings`, `LoadCase::time`, as parcelas na `setup`, a
  versão 15 do projeto. Cobre: 05, partes de 11, 13 e 17.
- [x] **T02** [P] `core`: Newmark, superposição modal, amortecimento, base,
  recuperação, verificações, `bench_transient`. Cobre: 01 a 04, 06 a 13, NFR-01 a 04.
  - `bench_transient`, Release, sem outra carga (2026-12-27):

    | Caso | Trabalho | Tempo | Pico | Limite |
    |---|---|---|---|---|
    | Pórtico, 10 200 GDL, direto | 1000 passos, 101 instantes | 7,1 s | 1,05 GB | 15 s |
    | `Hex8` 32³, 104 544 GDL, iterativo | 100 passos, 5 instantes | 81 s | ≤ 1,05 GB | 300 s, 8 GB |
  - Ordem do Newmark: 1,97 a 2,00. Viga com carga súbita: flecha 0,004% e momento
    no meio 0,35% da série exata.
  - Os instantes de um modelo sem barras não guardam os lugares do `BeamResult`.
- [x] **T03** [P] `app`: o diálogo da análise, a função do tempo do caso, o
  relatório. Cobre: 13, 14, parte do 19.
- [x] **T04** [P] `io`: funções, opções e resultado no projeto, o `.vtu`. Cobre: 17, 18.
- [x] **T05** [P] `app`: os instantes nas tabelas e na vista, a animação, o
  gráfico e o CSV. Cobre: 15, 16, parte do 19.
  - `bench_instants`, sem o desenho na GPU: 3 a 13 ms por instante num sólido de
    ~20 mil `Hex8`; 8 ms (deslocamento) a 152 ms (seções extrudadas) num pórtico de
    3396 elementos.
- [x] **T06** Do desenho ao projeto salvo e reaberto. Cobre: AC-1, 3, 4.
- [x] **T07** `architecture.md`, `roadmap.md`, `README.md`.
- [ ] **T08** [M] O roteiro do AC-6.
- [x] **T90** Build e testes nas três plataformas (CI).
  Em 2026-12-31, os seis jobs do CI passaram (commit 94d2acc, execução 53044170007).
- [x] **T91** `clang-format` e `clang-tidy` sem pendências.
- [x] **T92** Conferir os critérios de aceite.
  - 2026-12-27, Windows (MSVC, Debug): 2258/2258 testes e os 3 de fumaça;
    `clang-tidy` limpo. Faltam o roteiro (T08, AC-6) e o CI (T90).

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
