# Requisitos — 038 performance

Status: aprovado · Data: 2026-12-29

## 1. Contexto e objetivo

A malha de 1 milhão de elementos já sai em segundos; a solução, não. O solver
direto usa um só núcleo e instruções SSE2, e a placa de vídeo só desenha. Esta
feature leva a solução a todos os núcleos, às instruções vetoriais do
processador e à GPU, e faz toda análise linear chegar a uma resposta mesmo
quando o solver iterativo não converge.

Medido em 2026-12-29, Release, i7-10750H (6 núcleos, 12 threads), 16 GB, RTX 2060:

| Caso | GDL | Hoje | Onde está o tempo |
|------|-----|------|-------------------|
| Cubo de `Hex8`, direto | 11 520 | 2,8 s | fatoração 2,67 s |
| Cubo de `Hex8`, direto | 34 914 | 41,7 s | fatoração 41,35 s |
| Cubo de `Hex8` 28³, direto | ~73 mil | interrompido em 150 s | fatoração |
| Cobertura em casca `Quad4`, direto | 99 329 | 5,9 s | fatoração 5,52 s |
| Modelo misto, direto (036, 2026-12-28) | 96 591 | 94,6 s | não detalhado |
| Cubo de `Hex8`, iterativo | 971 244 | 23,0 s | solução 14,6; montagem 4,9; recuperação 2,7 |
| Modal, 10 modos, iterativo | ~100 mil | 49,7 s | não detalhado |
| Modal, 10 modos (roadmap, 033) | ~1 milhão | 19 min | não detalhado |
| Malha: varredura / superfície / livre 2D | 1 M elem. | 0,3 / 2,3 / 2,0 s | — |
| Malha: tetraedros, um sólido | 1,73 M elem. | 13,9 s | — |

## 2. Histórias de usuário

- **US-1** Como engenheiro, quero que a análise com o solver direto use o
  computador inteiro, para não esperar minutos por um modelo médio.
- **US-2** Como engenheiro com placa de vídeo, quero que ela resolva os modelos
  grandes, para ter a resposta em segundos.
- **US-3** Como engenheiro, quero que toda análise linear bem posta termine com
  uma resposta verificada, para confiar no programa.
- **US-4** Como engenheiro, quero saber o que foi usado (CPU ou GPU) e quanto
  tempo levou, para escolher bem.

## 3. Requisitos funcionais (EARS)

| ID | Requisito | História |
|----|-----------|----------|
| REQ-038-01 | O sistema DEVE fatorar e resolver o sistema do solver direto com todos os núcleos, em todas as análises que o usam. | US-1 |
| REQ-038-02 | O sistema DEVE manter no solver direto novo o que o atual informa: a equação singular, os pivôs negativos (contagem de Sturm), o primeiro negativo e o pivô mais fraco. | US-1, US-3 |
| REQ-038-03 | QUANDO o processador tiver AVX2 e FMA, O sistema DEVE usá-los nos núcleos densos do solver; sem eles, DEVE funcionar com o caminho comum. | US-1 |
| REQ-038-04 | QUANDO o solver iterativo for usado e houver uma GPU capaz com memória suficiente, O sistema DEVE resolver o sistema na GPU, de qualquer fabricante aceito pelo Qt RHI. | US-2 |
| REQ-038-05 | O sistema DEVE conferir na CPU, em precisão dupla, o resíduo de toda solução vinda da GPU, com a mesma tolerância da CPU. | US-2, US-3 |
| REQ-038-06 | SE a GPU faltar, falhar, for perdida ou não atingir a tolerância, ENTÃO O sistema DEVE continuar na CPU, sem perder a análise, e registrar o motivo no relatório. | US-3 |
| REQ-038-07 | SE o solver iterativo escolhido pelo Automatic não convergir na modal ou na transiente, ENTÃO O sistema DEVE passar ao direto, como na estática linear. | US-3 |
| REQ-038-08 | QUANDO o Automatic escolher o solver, O sistema DEVE considerar o custo e a memória estimados do direto e preferi-lo sempre que couber e o tempo for comparável. | US-1, US-3 |
| REQ-038-09 | SE a memória estimada do solver direto passar da disponível, ENTÃO O sistema DEVE avisar com o valor, antes de fatorar, em vez de travar o computador. | US-3 |
| REQ-038-10 | O sistema DEVE oferecer nas opções da análise o uso da GPU (Automatic ou Off). | US-4 |
| REQ-038-11 | O relatório da análise DEVE dizer o solver, o dispositivo (CPU ou nome da GPU), os threads, a memória do fator e o tempo de cada etapa. | US-4 |
| REQ-038-12 | ENQUANTO a análise roda, na CPU ou na GPU, O sistema DEVE mostrar o progresso, aceitar o Cancel e manter a interface responsiva. | US-1, US-2 |
| REQ-038-13 | O sistema DEVE reduzir o tempo da montagem e da recuperação dos resultados, em paralelo. | US-1 |
| REQ-038-14 | QUANDO um projeto for salvo, O sistema DEVE gravar os resultados em partes, sem montar o arquivo inteiro na memória. | US-1 |

## 4. Requisitos não funcionais

Em Release, no computador da tabela da seção 1. São metas, ainda não medidas.

| ID | Requisito | Como medir |
|----|-----------|------------|
| NFR-038-01 | Direto, cubo de 34 914 GDL: ≤ 2 s (hoje 41,7 s); 28³: ≤ 8 s | `bench_elasticity_3d` |
| NFR-038-02 | Casca de 99 329 GDL: ≤ 1,5 s (hoje 5,9 s); misto de 96 591 GDL: ≤ 10 s (hoje 94,6 s) | `bench_shell`, `bench_mixed` |
| NFR-038-03 | Estática de 971 244 GDL: ≤ 10 s com GPU e ≤ 18 s só com CPU (hoje 23,0 s) | `bench_elasticity_3d` |
| NFR-038-04 | Modal, 10 modos: ~100 mil GDL em ≤ 10 s (hoje 49,7 s); ~1 milhão em ≤ 3 min com GPU (hoje 19 min) | `bench_modal` |
| NFR-038-05 | Transiente do cubo de ~100 mil GDL: ≤ 1/3 do tempo medido antes da mudança | `bench_transient` |
| NFR-038-06 | Os pórticos pequenos não ficam mais que 10% mais lentos | `bench_frame`, `bench_truss` |
| NFR-038-07 | Na CPU, o resultado não depende do número de threads | teste com 1 e N threads |
| NFR-038-08 | Pico de memória ≤ 8 GB no caso de 1 milhão de GDL; o salvamento usa no máximo 256 MB além do resultado | benchmarks |
| NFR-038-09 | `core`, `geom` e `mesher` continuam sem Qt e sem GPU; nenhuma dependência nova | busca de includes, CMake |
| NFR-038-10 | ≥ 30 FPS ao girar 1 milhão de elementos (REQ-G-20), medido e, se faltar, corrigido | benchmark de render |

## 5. Critérios de aceite

- [ ] **AC-1** (REQ-038-01, 02, 03) Os testes numéricos existentes passam com o
  solver direto novo, com e sem AVX2, e os pivôs negativos e a equação singular
  coincidem com os de matrizes de resposta conhecida.
- [ ] **AC-2** (REQ-038-04, 05) Num cubo e num modelo com furo, a solução da GPU
  difere da do direto no máximo pela tolerância pedida.
- [ ] **AC-3** (REQ-038-06) Com a GPU ausente, sem memória ou perdida no meio
  (falhas simuladas), a análise termina na CPU e o relatório diz por quê.
- [ ] **AC-4** (REQ-038-07) Uma modal e uma transiente em que o iterativo é
  forçado a falhar terminam pelo direto.
- [ ] **AC-5** (REQ-038-08, 09) O Automatic escolhe o esperado em modelos pequenos,
  médios e grandes, e um modelo acima da memória é avisado sem fatorar.
- [ ] **AC-6** (REQ-038-10, 11, 12) A opção é salva no projeto, o relatório mostra o
  dispositivo e o Cancel para a fatoração e a GPU em até 0,5 s.
- [ ] **AC-7** (REQ-038-14) Um projeto salvo em partes reabre idêntico.
- [ ] **AC-8** (NFR-038-01 a 08, 10; REQ-038-13) Todas as metas medidas, antes e
  depois, numa tabela.
- [ ] **AC-9** [M] Roteiro manual na tela, com a GPU ligada e desligada.

## 6. Fora de escopo

- **Paralelizar os geradores de malha:** já cumprem as suas metas com folga; os
  tetraedros de um só sólido (8 s por milhão) ficam para depois.
- **CUDA e outras bibliotecas de um só fabricante:** só placas NVIDIA, com
  licença proprietária.
- **Fatoração direta na GPU:** em precisão dupla, as placas de consumo rendem
  pouco mais que o processador; pode vir depois, em precisão simples corrigida.
- **Solver externo (PARDISO, MUMPS):** dependência pesada nas três plataformas.
- **Triângulos finos nos polos da esfera:** é qualidade de malha, não desempenho;
  continua pendente no roadmap.

## 7. Requisitos globais relacionados

REQ-G-20, REQ-G-21, REQ-G-22.

## 8. Questões em aberto

- [x] Metas e escopo aprovados pelo mantenedor em 2026-12-29.
