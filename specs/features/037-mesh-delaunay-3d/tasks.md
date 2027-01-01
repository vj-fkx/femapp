# Tarefas — 037 mesh-delaunay-3d

Status: em andamento
Design: [design.md](design.md) · Requisitos: [requirements.md](requirements.md)

- [x] **T01** Predicados exatos 3D. Cobre: 08.
- [x] **T02** A estrutura e a triangulação de Delaunay. Cobre: partes de 03 e 08.
- [x] **T03** Recuperação da borda e retirada dos pontos de Steiner. Cobre: 03, 09.
- [x] **T04** Refinamento, pirâmides e melhora. Cobre: 05, 07, NFR-02, 05.
- [x] **T05** As faces comuns e a ligação ao `meshDrawing`. Cobre: 02, 04 a 06, 09, NFR-01.
- [x] **T06** Ordem quadrática sobre a geometria. Cobre: 11.
- [x] **T07** `geom` e `io`: o tipo, o comando, a versão 18. Cobre: 01, 12.
- [x] **T08** `setup`: do desenho ao resultado. Cobre: 10, NFR-06.
- [x] **T09** `app`: painel, relatório, progresso, pt_BR. Cobre: 01, 13.
- [x] **T10** `bench_tetra`. Cobre: NFR-04.
  - Release (2026-12-29), pelo `meshDrawing`: bloco, 1,730 milhão de `Tet4` em 14,0 s
    (8,1 s por milhão) e pico de 213 MB; bola, 1,538 milhão em 24,4 s (15,8 s por
    milhão) e 247 MB. Limites: 90 s por milhão e 4 GB.
- [x] **T11** `architecture.md`, `roadmap.md`, `README.md`.
- [ ] **T12** [M] O roteiro do AC-6.
- [x] **T90** Build e testes nas três plataformas (CI).
  Em 2026-12-31, os seis jobs do CI passaram (commit 94d2acc, execução 53044170007).
- [x] **T91** `clang-format` e `clang-tidy` sem pendências.
- [x] **T92** Conferir os critérios de aceite.
  - 2026-12-29, Windows (MSVC, Debug): 2410 de 2412 testes e os 3 de fumaça. As duas
    falhas foram corrigidas: o cancelamento demorava 5,5 s (as etapas conferem agora a
    cada 16 operações) e um texto antigo no teste das traduções. Depois das correções,
    413 testes ligados à mudança repetidos em Debug, todos passam, e `test_mesher` e
    `test_setup` em Release. `clang-tidy` limpo. AC-1 a AC-5 atendidos; faltam o
    roteiro (T12, AC-6) e o CI (T90).
  - Limitação: junto aos polos de uma bola, a pele da 027 tem triângulos finos, e os
    tetraedros sobre eles ficam com jacobiano escalado de até 0,05 (menos de 0,05% dos
    elementos nas bolas medidas). Está nas pendências do roadmap.

## Rastreabilidade

| Requisito | Tarefas | Testes |
|---|---|---|
| REQ-037-01, 13 | T07, T09 | `test_surface_commands.cpp`, `test_fields.cpp`, `test_line_mesh_text.cpp`, `test_check_issues.cpp`, `test_solid_i18n.cpp` |
| REQ-037-02, 04 a 06, 11 | T05, T06 | `test_drawing_mesher_tetra.cpp` |
| REQ-037-03, 07 a 09 | T01 a T05 | `test_predicates.cpp`, `test_tetra_mesher.cpp` |
| REQ-037-10 | T08 | `test_build_tetra.cpp` |
| REQ-037-12 | T07 | `test_project_v18.cpp` |
| NFR-037-01 a 03, 05 | T02 a T05 | `test_tetra_mesher.cpp` |
| NFR-037-04 | T10 | `bench_tetra` |
| NFR-037-06 | T08 | `test_build_tetra.cpp` |
