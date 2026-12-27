# Tarefas — 032 mass-matrices

Status: em andamento
Design: [design.md](design.md) · Requisitos: [requirements.md](requirements.md)

- [ ] **T01** Interface: `MassKind`, `mass()`, `assembleMass`, os dados de massa
  das formulações, `StaticProblem::assembleMass` e `checkMass`, `massSummary`;
  a massa da treliça. Testes: `test_mass_assembly.cpp`.
  Cobre: 03, 07 a 10, NFR-04.
- [ ] **T02** [P] Sólidos 2D e 3D: `massRule`, consistente e HRZ, lineares e
  quadráticos. Testes: `test_mass_continuum.cpp`, `test_mass_frequencies.cpp`.
  Cobre: 01, 02, 07, NFR-01, 02.
- [ ] **T03** [P] Viga reta (`BeamElement`) e exata sem arco e com empenamento
  e arco (`ExactBeamElement`). Testes: `test_mass_beam.cpp`.
  Cobre: 04 a 07, 11, NFR-01, 02.
- [ ] **T04** [P] Viga isoparamétrica (`IsoBeamElement`). Testes:
  `test_mass_beam_curved.cpp`. Cobre: 04 a 07, 11, NFR-01, 02.
- [ ] **T05** `bench_mass` com o número aqui. Cobre: NFR-03.
- [ ] **T06** `specs/architecture.md`, `specs/roadmap.md`, `README.md`.
- [ ] **T90** Build e testes nas três plataformas (CI).
- [ ] **T91** `clang-format` e `clang-tidy` sem pendências.
- [ ] **T92** Conferir os critérios de aceite.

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
