# Design — 034 transient-dynamics

Status: aprovado · Data: 2026-12-27
Requisitos: [requirements.md](requirements.md) · ADR: [0032](../../decisions/0032-instantes-como-resultados-estaticos.md)

## 1. Resumo

`core::runTransient` recebe a estrutura e as parcelas de carga, cada uma com a
sua função do tempo, integra (Newmark ou modos) e devolve instantes. Cada
instante guarda um `StaticResult` completo, e por isso as tabelas, os diagramas,
a vista, o projeto e o `.vtu` mostram um instante como mostram a estática.

## 2. Constituição

Sem dependência nova: o gráfico é um widget próprio com `QPainter` (o Qt Charts
é GPL). `core`, `setup` e `io` sem Qt. Nada muda nas outras análises.

## 3. Interfaces

`core/time_function.hpp`: `TimeFunction` (`valueAt`, `before`, `checkTimeFunction`).
`core/transient_analysis.hpp`: `LoadPart`, `GroundMotion`, `Damping`,
`TransientOptions`, `TransientFrame`, `TransientResult`, `runTransient`,
`rayleighFrom`.
`setup`: `AnalysisType::Transient`, `TransientSettings` em `AnalysisSettings`,
`LoadCase::time`, `TransientResult` no `CoreResult`, `staticOf(result, index)`.

## 4. Decisões

### 4.1 As cargas (REQ-034-05, 08)

O `model` dá a estrutura e os recalques já somados. Cada `LoadPart` é o modelo
de um caso (com o seu fator) de que só as cargas contam. F(t) = Σ fᵢ(t) Fᵢ, e
Fᵢ é o vetor de cargas do `StaticProblem` sobre a parcela com os recalques em
zero. A solução estática só dos recalques é somada em todos os instantes; num
modelo com recalques e sem apoios bastantes ela falha com o mecanismo.

`valueAt(t)` é contínua à direita: um degrau em t = 0 já vale 1 em t = 0;
`before()` é o valor de antes, usado pelo equilíbrio inicial (REQ-034-07): 1 na
constante, 0 nos pulsos, na harmônica, no degrau e na rampa; a tabela dá o seu
primeiro valor se começa em t ≤ 0. Fora da tabela: 0 antes, o último valor
depois.

### 4.2 A base (REQ-034-06)

Força −M r a_g(t), com r a translação do vetor em todos os GDL (`massTimes`).
Deslocamentos, velocidades e acelerações são relativos. As reações somam M r a_g.

### 4.3 Newmark (REQ-034-02)

Forma em deslocamentos, passo constante, uma só fatoração de
K + γ/(βΔt) C + 1/(βΔt²) M. A aceleração inicial vem de M a₀ = F(0) − C v₀ − K u₀;
onde M não tem massa (semidefinida), a direção sem massa acompanha a carga
súbita sem inércia, e sem βK as suas velocidades e acelerações vêm de diferenças
finitas (T02). Resolve-se a variação contra a previsão, com a mesma matriz: as
acelerações não perdem dígitos com passos curtos. Com o iterativo, a tolerância é a menor entre a
pedida e 1e-10, para o erro não se acumular nos passos.

### 4.4 Superposição modal (REQ-034-03)

Os modos vêm do caminho da 033 (`detail/`), sem passar pela forma normalizada.
Cada equação modal é resolvida exatamente com carga linear no passo, nos
casos sub, crítico, superamortecido e de corpo rígido (ω = 0). A
correção estática é, por parcela e pela base, K⁻¹Fᵢ menos a parte dos modos usados,
vezes fᵢ(t); sem apoios bastantes ela é omitida, com uma nota. O início em equilíbrio
projeta a solução estática nos modos. Uma nota avisa quando o passo passa de 1/10
do menor período usado, e a massa efetiva alcançada.

### 4.5 Amortecimento (REQ-034-04)

Rayleigh usa α e β; `rayleighFrom` resolve ζ = α/(2ω) + βω/2 em duas
frequências e recusa coeficientes negativos. No modal, ζᵢ = α/(2ωᵢ) + βωᵢ/2 ou a
razão dada (um corpo rígido fica sem amortecimento com ela). A razão modal com
Newmark é recusada. α amortece também o corpo rígido relativo à base; as molas
e bases elásticas entram em K e por isso em βK.

### 4.6 A recuperação de cada instante (REQ-034-09)

`recover` com as cargas daquele instante: as ações de vão, térmicas e deformações
iniciais entram vezes fᵢ(t). As reações somam C u̇ + M (ü + r a_g) nas
linhas presas. Memória estimada antes de integrar; limite `kTransientMemory`.

### 4.7 Interface (REQ-034-14 a 16)

O índice do instante ocupa o lugar do modo na vista e no dock Results. Tocar pede
o instante seguinte quando o anterior está pronto, nunca antes. A escala vem do
maior deslocamento de todos os instantes, e a faixa automática, dos extremos da
grandeza em todos eles, calculados uma vez na thread de trabalho e guardados. O
gráfico fica num dock novo, "Time History", só para resultados transientes.

### 4.8 Projeto (REQ-034-17)

Versão 15. A função do tempo do caso e as opções só são gravadas quando
diferentes do padrão. Cada instante usa o mesmo formato do resultado estático.

## 5. Testes

| Teste | Requisitos |
|---|---|
| `test_time_function.cpp` | 05, 11 |
| `test_transient_analysis.cpp` | 01 a 13, NFR-02, 04 |
| `test_transient_benchmarks.cpp` | NFR-01 |
| `test_analysis.cpp`, `test_build.cpp` de `setup` | 05 a 07, 13 |
| `test_transient_ui.cpp`, `test_time_history.cpp` e os de `app` | 13 a 16, 19 |
| `test_project_v15.cpp`, `test_vtu_export.cpp` | 17, 18 |
| `bench_transient` | NFR-03 |

## 6. Riscos

- Memória: um instante de um sólido de 100 mil GDL ocupa ~80 MB (estimativa da
  T02), a maior parte no lugar vazio do `BeamResult` de cada elemento. O limite e a
  mensagem resolvem o caso extremo; guardar só deslocamentos fica para depois.
- Um pico entre dois instantes guardados não aparece no gráfico: o maior
  deslocamento de todos os passos (REQ-034-10) o revela.
- Um degrau no meio de um passo é atrasado até o passo seguinte.
