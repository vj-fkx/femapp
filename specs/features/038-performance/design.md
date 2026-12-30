# Design — 038 performance

Status: aprovado (o mantenedor pediu a execução direta até o fim em 2026-12-29) · Data: 2026-12-29
Requisitos: [requirements.md](requirements.md)

## 1. Resumo da abordagem

O `SparseCholesky` mantém a interface e troca o motor: em vez do
`SimplicialLDLT` do Eigen, uma fatoração LDLᵀ **multifrontal** própria, com
dissecção aninhada, blocos densos em AVX2 e a árvore de eliminação em TBB. Todas
as análises ganham sem mudar. O `IterativeSolver` passa a guardar a matriz em
blocos 3×3 de precisão simples, com os vetores e o resíduo final em dupla, e
aceita um **acelerador** abstrato; o `render` o implementa com compute shaders
do Qt RHI. A montagem e a recuperação são paralelizadas onde a medição aponta.

## 2. Verificação da constituição

| Princípio | Atende? | Observação |
|-----------|---------|------------|
| Multiplataforma (§2) | Sim | AVX2 e memória do sistema atrás do módulo novo `platform`; sem AVX2, o núcleo comum |
| GPU somente via QRhi (§3) | Sim | Todo uso de QRhi fica em `render` (`CheckRhiConfined`) |
| Camadas / `core` sem Qt e sem GPU (§4) | Sim | O `core` só conhece a interface `SparseAccelerator` |
| Correção numérica (§5) | Sim | Resíduo verdadeiro em dupla na CPU; suíte numérica existente mais testes próprios |
| Simplicidade / dependências (§7) | Sim | Nenhuma dependência nova |

## 3. Módulos e arquivos afetados

| Módulo | Arquivo | Novo/Alterado | Responsabilidade |
|--------|---------|---------------|------------------|
| platform | `src/platform/` (`cpu_features`, `system_memory`) | novo | AVX2/FMA e memória disponível |
| core | `detail/ordering.{hpp,cpp}` | novo | compressão do grafo, dissecção aninhada, AMD nas folhas |
| core | `detail/dense_kernels.{hpp,cpp}`, `detail/dense_kernels_avx2.cpp` | novo | micronúcleo e LDLᵀ denso parcial |
| core | `detail/multifrontal.{hpp,cpp}` | novo | análise simbólica, fatoração, solução |
| core | `linear_solver.{hpp,cpp}` | alterado | `SparseCholesky` sobre o motor novo; opções e estimativa |
| core | `iterative_solver.{hpp,cpp}`, `detail/block_matrix.{hpp,cpp}` | alterado/novo | blocos 3×3, precisão mista, acelerador |
| core | `sparse_accelerator.hpp` | novo | interface da GPU |
| core | `static_analysis.cpp`, `detail/vibration.cpp`, `transient_analysis.cpp`, `second_order.cpp`, `buckling.cpp` | alterado | escolha, passagem ao direto, relatório |
| core | `assembler.cpp`, recuperação | alterado | padrão da matriz em paralelo |
| render | `gpu_solver.{hpp,cpp}`, `shaders/solver_*.comp` | novo | gradientes conjugados na GPU |
| setup, io, app | opções, formato 19, relatório, diálogo | alterado | REQ-038-10, 11, 14 |

## 4. Interfaces públicas

```cpp
struct DirectOptions { int threads = 0; RunControl control{}; };
struct DirectEstimate { std::int64_t factorEntries, bytes; double operations; };
class SparseCholesky { explicit SparseCholesky(DirectOptions = {});
                       Expected<DirectEstimate> analyze(const SparseMatrix&); /* o resto igual */ };

class SparseAccelerator {            // core, sem GPU
    virtual std::string name() const = 0;
    virtual Expected<std::unique_ptr<AcceleratedMatrix>> load(const BlockMatrix&) = 0;
};
class AcceleratedMatrix {            // resolve A x ≈ b em precisão simples
    virtual Expected<InnerReport> solve(std::span<const float> b, std::span<float> x,
                                        int lanes, double reduction, int maxIterations,
                                        const RunControl&) = 0;
};
// StaticOptions ganha: std::shared_ptr<SparseAccelerator> accelerator; (vazio: CPU)
```

## 5. Dados e algoritmos

### 5.1 Ordenação
As equações com a mesma vizinhança (os GDL de um nó) viram um vértice com peso.
Bissecção multinível: emparelhamento por arestas pesadas, corte inicial por
crescimento de região, separador de vértices refinado por Fiduccia–Mattheyses em
cada nível. As metades seguem em paralelo; as folhas usam o AMD do Eigen. Sem
sorteio: a mesma matriz dá sempre a mesma ordem. Matrizes pequenas ficam só com
o AMD. O limite é medido.

### 5.2 Simbólica e fatoração
Árvore de eliminação, pós-ordem, contagem por coluna, supernós fundamentais e
fusão dos pequenos (guardam alguns zeros de propósito). Cada supernó é uma frente
densa: recebe as entradas da matriz e as contribuições dos filhos, em ordem fixa,
elimina as suas colunas em blocos (triângulo do bloco, painel, atualização por
ladrilhos) e passa o complemento de Schur ao pai. Paralelismo na árvore
(`task_group`) e dentro das frentes grandes. A partição não depende dos threads,
logo o resultado também não (NFR-038-07).

Sem pivotamento, como hoje: D tem os pivôs, dos quais saem a equação singular, os
negativos, o primeiro negativo e o mais fraco (REQ-038-02). Um pivô exatamente
nulo é anotado e a coluna anulada, para a varredura seguir na ordem de eliminação.

### 5.3 Núcleo denso
C −= A·Bᵀ com painéis empacotados de 12 linhas e 4 colunas: AVX2/FMA por
intrínsecos num arquivo compilado à parte, sem templates da biblioteca padrão
(evita funções AVX2 vazando para o resto), e a versão comum em C++. A escolha é
feita uma vez, em tempo de execução (REQ-038-03).

### 5.4 Iterativo na CPU
Blocos 3×3 por nó, com os GDL ausentes completados pela identidade: o
pré-condicionador passa a casar com os nós também onde há apoio parcial. Matriz
em `float`, vetores em `double`; no fim, r = b − K x com a matriz original em
dupla. Acima da tolerância, novo ciclo sobre r.

### 5.5 Iterativo na GPU
Matriz em fatias de 64 linhas (SELL), vetores em `float`, produtos internos por
redução em dois níveis, α e β calculados na GPU; a CPU lê o resíduo a cada lote.
Lotes curtos, para o sistema não reiniciar o driver e o Cancel responder. Refino
externo em dupla na CPU, igual ao 5.4. Quatro colunas por vez para a modal. O
contexto é criado e usado na thread da análise.

### 5.6 Reforço do pré-condicionador (se a medição pedir)
Espaço grosseiro com os movimentos de corpo rígido de agregados de nós, somado ao
Jacobi por blocos; a matriz grosseira é densa e pequena. Entra só se as metas
NFR-038-03 e 04 não saírem sem ele.

### 5.7 Escolha automática e memória
`analyze()` dá operações e bytes antes de fatorar. O Automatic prefere o direto se
couber e o tempo previsto for comparável; os limites são medidos. Se o previsto
passa da memória disponível, o direto falha antes de alocar, com os dois valores
(REQ-038-09), ou, no Automatic de sólidos, o iterativo é usado.

### 5.7a Ajustes feitos na implementação
- Na CPU os blocos ficaram em `double`: com o espaço grosseiro a solução já cabe na
  meta (100 iterações em vez de 428), e o resíduo recursivo dispensa reinícios. A
  precisão simples ficou só na GPU.
- O espaço grosseiro (5.6) entrou: até 512 grupos de nós, por bisseção, com os 6
  movimentos de corpo rígido, para modelos com 2000 nós ou mais.
- A GPU volta à CPU a cada queda de 100 vezes do resíduo, e também quando para de
  progredir em 200 iterações: além disso a precisão simples estagna.
- Cada passo da GPU é um *compute pass* próprio: o Qt só promete barreiras entre
  passes.
- Automatic: direto abaixo de 5000 GDL; até 2e11 operações, se o fator couber em
  metade da memória livre; acima de 200 mil GDL, iterativo sem nem analisar.
- O Cancel também é verificado na preparação do iterativo (blocos, espaço grosseiro e
  cópia para a placa): com 971 244 GDL, para em até 0,36 s em 25 instantes medidos
  (`bench_elasticity_3d ... cancel=<s>`); no direto 28³, em até 0,10 s.
- `FallbackSolver` passa ao direto na modal e na transiente, com a matriz refeita dos
  blocos.

### 5.8 Salvamento
A árvore guarda os blobs pequenos como hoje; o arquivo é escrito em partes, com os
CRC calculados no caminho e o cabeçalho gravado por último. O layout não muda.
Formato 19: opção da GPU e os campos novos do relatório.

Na implementação: blobs de 1 MB ou mais vão, durante a montagem da árvore, para
`<arquivo>.blobs.tmp` (`BlobSpill`), e a árvore guarda só o lugar; blobs iguais
recebem o mesmo lugar, porque a transiente compara nós. As tabelas de tensão e os
vetores por nó também são gerados em pedaços. O arquivo auxiliar some no fim, e o
disco precisa ter lugar para as duas cópias enquanto se salva. O formato de texto
continua montado na memória: é o de inspeção, não o dos modelos grandes.

### 5.9 Medido antes e depois
2026-12-29, Release, i7-10750H, 16 GB, RTX 2060. "Antes" é o commit `fe990db`, ou a
tabela dos requisitos.

| Caso | Antes | CPU | Com GPU | Meta |
|------|-------|-----|---------|------|
| Cubo direto, 34 914 GDL | 41,7 s | 1,04 s | — | ≤ 2 s |
| Cubo direto 28³, 70 644 GDL | > 150 s | 2,36 s | — | ≤ 8 s |
| Casca `Quad4`, 99 329 GDL | 5,9 s | 0,61 s | — | ≤ 1,5 s |
| Modelo misto, 96 591 GDL | 94,6 s | 1,85 s | — | ≤ 10 s |
| Estática, 971 244 GDL | 23,0 s | 8,66 s | 5,82 s | ≤ 18 s CPU, ≤ 10 s GPU |
| Modal 32³, ~100 mil GDL, 10 modos | 49,7 s | 14,0 s | 6,4 a 7,4 s | ≤ 10 s |
| Modal 68³, ~1 milhão, 10 modos | 19 min | não medido | 46,7 s | ≤ 3 min (GPU) |
| Transiente 32³, 104 544 GDL, 100 passos | 80,9 s | 29,1 s | 14,4 s | ≤ 27 s |
| Pórtico, 29 040 GDL | 3,25 s | 0,35 s | — | ≤ 110% |
| Treliça, 16 524 GDL | 3,76 s | 0,25 s | — | ≤ 110% |

As metas da modal e da transiente de ~100 mil GDL são cumpridas com a GPU; só com o
processador, ficam um pouco acima (14,0 s e 29,1 s). Pico de memória: 3,06 GB na
estática e 7,33 GB na modal de 1 milhão (limite de 8 GB).

Salvar 1 milhão de `Hex8` com tensões (903 MB) leva 2,5 s e 38 MB além do projeto
(meta: 256 MB); abrir, 2,6 s, com tudo igual. Desenhar, a 1920×1080 com 4 amostras e
fora da tela, na RTX 2060 (95% dos quadros): malha de 1 milhão de `Hex8` em 0,8 ms,
resultado colorido em 0,8 ms, 1 milhão de `Quad4` todos à vista em 5,7 ms (177 FPS;
meta: 30). Não foi preciso corrigir nada.

## 6. Fluxo

Thread da análise → `prepare` → montagem → escolha → (direto | iterativo na GPU →
iterativo na CPU → direto) → recuperação. Cada passagem fica no relatório.

## 7. Tratamento de erros

| Situação | Comportamento | Requisito |
|----------|---------------|-----------|
| Pivô nulo ou desprezível | mesma mensagem de hoje, com a equação | REQ-038-02 |
| GPU ausente, sem memória, perdida ou estagnada | CPU, com o motivo no relatório | REQ-038-06 |
| Iterativo automático não converge | direto | REQ-038-07 |
| Memória insuficiente para o fator | erro com o previsto e o disponível | REQ-038-09 |
| Cancel | verificado por frente, por bloco e por lote da GPU | REQ-038-12 |

## 8. Estratégia de testes

| Teste | Tipo | Requisito | Referência/tolerância |
|-------|------|-----------|-----------------------|
| `test_ordering` | unitário | 01 | permutação válida, separador separa, preenchimento ≤ AMD em grade 3D |
| `test_dense_kernels` | unitário | 03 | AVX2 = comum = Eigen, 1e-12 relativo |
| `test_multifrontal` | unitário | 01, 02, NFR-07 | resíduo ≤ 1e-12; inércia conhecida; 1 e N threads idênticos em bits |
| `test_linear_solver`, `test_iterative_solver` | unitário | 02, 04–06 | acelerador simulado que falha de cada modo |
| `test_gpu_solver` | integração | 04, 05, 12 | contra o direto; pulado com aviso sem GPU |
| suíte numérica existente | verificação | 01, 02 | tolerâncias atuais |
| `test_project_v19` | unitário | 10, 11, 14 | ida e volta idêntica; bytes iguais ao caminho antigo |
| benchmarks | medição | NFR-01 a 08, 10 | metas |

## 9. Alternativas consideradas

Ver ADR 0036 (solver direto) e ADR 0037 (GPU).

## 10. Riscos e mitigação

- Nova ordem de eliminação muda qual nó um mecanismo aponta → AMD nos pequenos e
  testes existentes de mensagem.
- `float` insuficiente em matriz mal condicionada → refino em dupla e, por fim, o direto.
- Driver reiniciado por comando longo → lotes curtos e volta à CPU.
- Só Windows e NVIDIA testados aqui → os demais dependem do CI e de teste manual.

## 11. Novas dependências

Nenhuma.
