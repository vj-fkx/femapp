# Tarefas — 038 performance

Status: em andamento
Design: [design.md](design.md)

## Fase 1 — Solver direto
- [x] **T01** Módulo `platform` (AVX2/FMA, memória disponível) e testes — REQ-038-03, 09
- [x] **T02** Ordenação por dissecção aninhada e testes — REQ-038-01
- [x] **T03** Núcleos densos, comum e AVX2, e testes — REQ-038-03
- [x] **T04** Multifrontal: simbólica, fatoração, solução e testes — REQ-038-01, 02, 12; NFR-038-07
- [x] **T05** `SparseCholesky` sobre o motor novo; threads e controle em todas as análises — REQ-038-01, 02, 12

## Fase 2 — Montagem, recuperação e iterativo
- [x] **T06** Padrão da matriz e recuperação em paralelo — REQ-038-13
- [x] **T07** Blocos 3×3 e precisão mista na CPU — REQ-038-05, 12
- [x] **T08** Interface `SparseAccelerator`, refino e volta à CPU, com acelerador simulado — REQ-038-05, 06
- [x] **T09** `GpuSolver` no `render` com compute shaders e testes — REQ-038-04, 05, 12
- [x] **T10** Reforço do pré-condicionador, se as metas pedirem — NFR-038-03, 04

## Fase 3 — Escolha, opções e arquivo
- [x] **T11** Automatic por custo e memória; aviso de memória — REQ-038-08, 09
- [x] **T12** Passagem ao direto na modal e na transiente — REQ-038-07
- [x] **T13** Opção da GPU, relatório, formato 19, tradução — REQ-038-10, 11
- [x] **T14** Salvamento em partes — REQ-038-14

## Fase 4 — Fechamento
- [x] **T15** Benchmarks antes e depois, inclusive 30 FPS — NFR-038-01 a 08, 10
- [ ] **T16** [M] Roteiro manual na tela — REQ-038-10, 11, 12
- [x] **T90** Build e testes verdes nas três plataformas (CI)
  Em 2026-12-31, os seis jobs do CI passaram (commit 94d2acc, execução 53044170007).
  No macOS, o teste da placa de vídeo (REQ-038-04) foi pulado na execução anterior.
- [x] **T91** `clang-format` e `clang-tidy` sem pendências; NFR-038-09
- [x] **T92** Conferir os critérios de aceite
- [x] **T93** Atualizar roadmap, arquitetura, produto e README

## Matriz de rastreabilidade

| Requisito | Tarefas | Testes |
|-----------|---------|--------|
| REQ-038-01, 02 | T02, T04, T05 | `test_ordering`, `test_multifrontal`, suíte numérica |
| REQ-038-03 | T01, T03 | `test_dense_kernels` |
| REQ-038-04, 05, 06 | T07, T08, T09 | `test_iterative_solver`, `test_gpu_solver` |
| REQ-038-07, 08, 09 | T01, T11, T12 | `test_solver_choice` |
| REQ-038-10, 11 | T13 | `test_project_v19`, testes do diálogo |
| REQ-038-12 | T04, T05, T07, T09 | testes de cancelamento |
| REQ-038-13 | T06 | testes do montador, benchmarks |
| REQ-038-14 | T14 | `test_project_v19` |
| NFR-038-01 a 10 | T04, T10, T15, T91 | benchmarks, teste de threads |
