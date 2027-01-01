# Tarefas — 035 shell-elements

Status: em andamento
Design: [design.md](design.md) · Requisitos: [requirements.md](requirements.md)

- [x] **T01** O esqueleto comum: os tipos de `core`, `mesher` e `setup`, a versão
  16 do projeto. Cobre: partes de 03 a 06, 09 e 14.
- [x] **T02** [P] `core`: `ShellElement` (rigidez, cargas, molas, massa,
  recuperação), testes de malha e benchmarks. Cobre: 01, 02, 04, 05, 08, 09,
  NFR-01 a 04.
  - Calculado / referência:

    | Caso | `Quad4` | `Tri3` |
    |---|---|---|
    | Placa apoiada 16×16, t/L 1e-2 / 1e-3 / 1e-4 | 0,9993 / 0,9987 / 0,9987 | 0,9900 / 0,9894 / 0,9893 |
    | Placa engastada 16×16, idem | 0,9991 / 0,9971 / 0,9971 | 0,9847 / 0,9821 / 0,9820 |
    | Scordelis-Lo, 8 / 16 / 32 | 1,012 / 0,999 / 0,997 | 1,014 / 1,000 / 0,997 |
    | Cilindro pinçado, 8 / 16 / 32 | 0,763 / 0,933 / 0,989 | 0,742 / 0,915 / 0,980 |
    | Hemisfério com furo, 8 / 16 / 32 | 0,887 / 0,988 / 0,994 | 0,492 / 0,926 / 0,990 |
    | Viga torcida, no plano, 8 / 16 / 32 | 0,989 / 0,996 / 0,998 | 0,994 / 0,996 / 0,998 |
    | Viga torcida, fora dele, 8 / 16 / 32 | 0,970 / 0,992 / 0,998 | 1,003 / 1,000 / 0,999 |
    | Cook, 4 / 8 / 16 | 1,035 / 1,000 / 0,996 | 0,880 / 0,946 / 0,979 |
  - Pior de cinco frequências, massa consistente / concentrada: 32×32, 0,97% / 0,21%
    (`Quad4`) e 1,10% / 0,29% (`Tri3`); 16×16, 3,98% / 0,84% e 4,50% / 1,22%.
  - O cortante transversal constante passa no `Quad4`, não no `Tri3`.
- [x] **T03** [P] `core`: validação, `StaticProblem`, campos e médias, análises.
  Cobre: 03 a 05, 07, 08, 10, 11, NFR-06.
- [x] **T04** [P] `mesher` e `setup`: bordas de superfície, alvos, atribuição,
  cargas, unidades, seguimento. Cobre: 03 a 07, 13.
- [x] **T05** [P] `io`: projeto e `.vtu`. Cobre: 14, 15.
- [x] **T06** [P] `app` e `render`: atribuição, cargas, escolha de bordas,
  símbolos, resultados. Cobre: 06, 10, 12, 16.
- [x] **T07** Do desenho ao projeto salvo e reaberto; `bench_shell`. Cobre: AC-1
  a AC-6, NFR-05.
  - `bench_shell`, Release, sem outra carga (2026-12-28): cobertura de 99 329 GDL,
    `Quad4` 5,5 s e `Tri3` 4,4 s, quase tudo na fatoração; pico de 0,43 GB. Limites:
    15 s e 4 GB.
- [x] **T08** `architecture.md`, `roadmap.md`, `README.md`.
- [ ] **T09** [M] O roteiro do AC-7.
- [x] **T90** Build e testes nas três plataformas (CI).
  Em 2026-12-31, os seis jobs do CI passaram (commit 94d2acc, execução 53044170007).
- [x] **T91** `clang-format` e `clang-tidy` sem pendências.
- [x] **T92** Conferir os critérios de aceite.
  - 2026-12-28, Windows (MSVC, Debug): 2365/2365 testes e os 3 de fumaça;
    `clang-tidy` limpo. Faltam o roteiro (T09, AC-7) e o CI (T90).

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
