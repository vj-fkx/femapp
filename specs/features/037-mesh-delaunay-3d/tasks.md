# Tarefas — 037 mesh-delaunay-3d

Status: em andamento
Design: [design.md](design.md) · Requisitos: [requirements.md](requirements.md)

- [ ] **T01** Predicados exatos 3D. Cobre: 08.
- [ ] **T02** A estrutura e a triangulação de Delaunay. Cobre: partes de 03 e 08.
- [ ] **T03** Recuperação da borda e retirada dos pontos de Steiner. Cobre: 03, 09.
- [ ] **T04** Refinamento, pirâmides e melhora. Cobre: 05, 07, NFR-02, 05.
- [ ] **T05** As faces comuns e a ligação ao `meshDrawing`. Cobre: 02, 04 a 06, 09, NFR-01.
- [ ] **T06** Ordem quadrática sobre a geometria. Cobre: 11.
- [ ] **T07** `geom` e `io`: o tipo, o comando, a versão 18. Cobre: 01, 12.
- [ ] **T08** `setup`: do desenho ao resultado. Cobre: 10, NFR-06.
- [ ] **T09** `app`: painel, relatório, progresso, pt_BR. Cobre: 01, 13.
- [ ] **T10** `bench_tetra`. Cobre: NFR-04.
- [ ] **T11** `architecture.md`, `roadmap.md`, `README.md`.
- [ ] **T12** [M] O roteiro do AC-6.
- [ ] **T90** Build e testes nas três plataformas (CI).
- [ ] **T91** `clang-format` e `clang-tidy` sem pendências.
- [ ] **T92** Conferir os critérios de aceite.

## Rastreabilidade

| Requisito | Tarefas | Testes |
|---|---|---|
| REQ-037-01, 13 | T07, T09 | `test_mesh_options.cpp`, `test_tetra_ui.cpp` |
| REQ-037-02, 04 a 06, 11 | T05, T06 | `test_drawing_mesher_tetra.cpp` |
| REQ-037-03, 07 a 09 | T01 a T05 | `test_predicates_3d.cpp`, `test_tetra_mesher.cpp` |
| REQ-037-10 | T08 | `test_build_tetra.cpp` |
| REQ-037-12 | T07 | `test_project_v18.cpp` |
| NFR-037-01 a 03, 05 | T02 a T05 | `test_tetra_mesher.cpp` |
| NFR-037-04 | T10 | `bench_tetra` |
| NFR-037-06 | T08 | `test_build_tetra.cpp` |
