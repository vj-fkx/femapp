# Tarefas — 032 mass-matrices

Status: concluída
Design: [design.md](design.md) · Requisitos: [requirements.md](requirements.md)

- [x] **T01** Interface: `MassKind`, `mass()`, `assembleMass`, os dados de massa
  das formulações, `StaticProblem::assembleMass` e `checkMass`, `massSummary`;
  a massa da treliça. Testes: `test_mass_assembly.cpp`.
  Cobre: 03, 07 a 10, NFR-04.
- [x] **T02** [P] Sólidos 2D e 3D: `massRule`, consistente e HRZ, lineares e
  quadráticos. Testes: `test_mass_continuum.cpp`, `test_mass_frequencies.cpp`.
  Cobre: 01, 02, 07, NFR-01, 02.
- [x] **T03** [P] Viga reta (`BeamElement`) e exata sem arco e com empenamento
  e arco (`ExactBeamElement`). Testes: `test_mass_beam.cpp`.
  Cobre: 04 a 07, 11, NFR-01, 02.
- [x] **T04** [P] Viga isoparamétrica (`IsoBeamElement`). Testes:
  `test_mass_beam_curved.cpp`. Cobre: 04 a 07, 11, NFR-01, 02.
- [x] **T05** `bench_mass` com o número aqui. Cobre: NFR-03.
  - 2026-12-27, Release, máquina sem outra carga, melhor de três: cubo de
    68³ `Hex8`, 985.527 GDL. K 3,627 s; M consistente 2,535 s (0,70 K); M
    concentrada 1,249 s (0,34 K). Passa.
- [x] **T06** `specs/architecture.md`, `specs/roadmap.md`, `README.md`.
- [x] **T90** Build e testes nas três plataformas (CI).
  Em 2026-12-31, os seis jobs do CI passaram (commit 94d2acc, execução 53044170007).
- [x] **T91** `clang-format` e `clang-tidy` sem pendências.
- [x] **T92** Conferir os critérios de aceite.
  - 2026-12-27, Windows (MSVC, Debug): 2116/2116 testes e os 3 de fumaça, sem
    avisos; `clang-tidy` limpo nos 20 arquivos. Falta só o CI (T90).

## Erros medidos em ω² (o último refino de cada caso)

| Caso | Consistente | Concentrada |
|---|---|---|
| Barra axial `Quad4`, `Hex8` | ordem 2 | ordem 2 |
| Barra axial `Quad8`, `Hex20`, `Tet10` | ordem 4 | ordem 2 (refinando a seção) |
| Viga reta de Euler-Bernoulli, 16 elementos | 2,1e-6, ordem 4 | -9,9e-4, ordem 2 |
| Viga reta de Timoshenko (L = 1,5), 16 | 3,2e-4, ordem 2 | -3,2e-4, ordem 2 |
| Eixo em torção, também inclinado, 16 | 8,0e-4, ordem 2 | -8,0e-4, ordem 2 |
| Isoparamétrica de Euler-Bernoulli, 16 | 6,1e-6, ordem 4 | -4,9e-4, ordem 2 |
| Isoparamétrica de Timoshenko, 16 | 6,2e-6, ordem 4 | 3,1e-6, ordem 4 |
| Anel no plano, n = 2, isoparamétrica, 32 | 7,4e-5, ordem 4 | -8,4e-4, ordem 2 |

## Rastreabilidade

| Requisito | Tarefas | Testes |
|---|---|---|
| REQ-032-01, 02 | T02 | `test_mass_continuum.cpp` |
| REQ-032-03 | T01 | `test_mass_assembly.cpp` |
| REQ-032-04 a 06, 11 | T03, T04 | `test_mass_beam.cpp`, `test_mass_beam_curved.cpp` |
| REQ-032-07 | T01 a T04 | todos os `test_mass_*` |
| REQ-032-08 a 10 | T01 | `test_mass_assembly.cpp` |
| NFR-032-01 | T02 a T04 | `test_mass_continuum.cpp`, `test_mass_beam*.cpp` |
| NFR-032-02 | T02 a T04 | `test_mass_frequencies.cpp`, `test_mass_beam*.cpp` |
| NFR-032-03 | T05 | `bench_mass.cpp` |
| NFR-032-04 | T01 | `test_mass_assembly.cpp` |
