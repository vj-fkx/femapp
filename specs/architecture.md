# Arquitetura — femapp

> Design técnico global. Cada `design.md` de feature deve ser coerente com este
> documento; mudanças estruturais aqui exigem ADR em `specs/decisions/`.

## 1. Stack tecnológica

| Item | Escolha | Motivo |
|------|---------|--------|
| Linguagem | C++20 | Concepts, ranges, `std::span`, `std::jthread` |
| Build | CMake ≥ 3.25 + `CMakePresets.json` | Padrão multiplataforma |
| Dependências | vcpkg (modo manifesto) para libs C++; Qt via instalador oficial/`aqtinstall` | Reprodutível; evita compilar Qt do zero |
| GUI | Qt ≥ 6.7 — Widgets | Maturidade para apps de engenharia (docks, árvores, tabelas) |
| GPU | Qt RHI (`QRhiWidget`) | Um código de render → D3D11/12, Metal, Vulkan, OpenGL |
| Shaders | GLSL 440 → `qsb` (`qt_add_shaders`) | Compilação cruzada automática para HLSL/MSL/SPIR-V |
| Álgebra linear | Eigen 3.4 | Header-only, esparsa + solvers, MPL-2.0 |
| Núcleo geométrico | OpenCASCADE (OCCT) ≥ 7.8, link dinâmico | B-rep: regiões, sólidos, booleanas e STEP/IGES; as curvas do desenho são próprias (ADR 0014); LGPL 2.1 com exceção (ver ADR-0001) |
| Autovalores | Spectra | Header-only sobre Eigen, Lanczos com shift-invert, MPL-2.0 |
| Paralelismo | oneTBB | Montagem, geração de malha e índice espacial multithread, Apache-2.0 |
| Predicados geométricos | Predicados exatos de Shewchuk (domínio público) | Robustez do Delaunay |
| Testes | Catch2 v3 + CTest | Leve, bom suporte a comparações de ponto flutuante |
| Logging | spdlog | Rápido, sinks customizáveis (console da UI) |
| JSON | nlohmann/json | Arquivo de projeto |
| CI | GitHub Actions (matriz Windows/macOS/Linux) | Garante o princípio multiplataforma |

> `QRhi` tem garantia de compatibilidade limitada entre versões menores do Qt.
> A versão do Qt é fixada no CI e todo uso de RHI fica confinado ao módulo `render`.

## 2. Módulos

```
fem_app/
├── CMakeLists.txt
├── CMakePresets.json
├── vcpkg.json
├── src/
│   ├── core/      # fem::core   — núcleo numérico (sem Qt, sem GPU)
│   ├── geom/      # fem::geom   — modelador geométrico (sem Qt, sem GPU)
│   ├── mesher/    # fem::mesher — geradores de malha (sem Qt, sem GPU)
│   ├── setup/     # fem::setup  — documento do modelo (sem Qt; ADR 0010)
│   ├── io/        # fem::io     — leitura/escrita de arquivos
│   ├── render/    # fem::render — renderização via QRhi
│   └── app/       # fem::app    — interface Qt Widgets, executável
├── shaders/       # *.vert / *.frag
├── resources/     # ícones, traduções, .qrc
├── tests/
│   ├── unit/          # por módulo
│   ├── verification/  # patch tests, convergência, benchmarks
│   └── data/          # malhas e resultados de referência
└── specs/
```

### Dependências permitidas

```
app ──► render ──────────► core
 │                          ▲
 ├────► io ─────────────────┤
 │       │                  │
 │       ▼                  │
 ├────► setup ──────────────┤
 │       │ └──────► geom    │
 │       ▼                  │
 └────► mesher ──► geom     │
          └─────────────────┘
```

| Módulo | Tipo | Pode depender de |
|--------|------|------------------|
| `core` | lib estática | STL, Eigen, `tl-expected`, Spectra, oneTBB, spdlog |
| `geom` | lib estática | STL, Eigen, `tl-expected` (as recusas das camadas e das construções; feature 016), OpenCASCADE, oneTBB (privado: os pares do `BoxTree`; ADR 0004, feature 015) |
| `mesher` | lib estática | `core` (apenas `Mesh`), `geom`, oneTBB |
| `setup` | lib estática | `core`, `geom`, `mesher` (o documento do modelo e a montagem do `core::Model`; ADR 0010, feature 010) |
| `io` | lib estática | `core`, `geom`, `mesher`, `setup`, nlohmann/json (o arquivo de projeto e o `.vtu`; ADR 0012, feature 014) |
| `render` | lib estática | `core`, `geom`, Qt Gui (RHI, headers privados), Qt Widgets (`QRhiWidget`); Qt Shader Tools no build — ver ADR 0002 |
| `app` | executável | todos, Qt Widgets |

## 3. Núcleo (`core`)

Conceitos principais:

- **`Mesh`** — coordenadas nodais (SoA, `double`), conectividade por bloco de
  tipo de elemento (índices de 32 bits), ids externos comprimidos em faixas,
  grupos nomeados de elementos por dimensão. Imutável, construída e validada
  por `MeshBuilder`. Aceita os 90 tipos de elemento de número fixo de nós do
  Gmsh (ordem 1 a 10), com a ordem local de nós do Gmsh; a tabela de tipos é
  gerada da API do Gmsh por `tools/generate_element_types.py` (feature 003).
- **`extractSurface`** — faces dos elementos 2D e casca externa dos 3D
  (faces de um só elemento, orientadas para fora), com as arestas, pelos
  vértices (feature 004).
- **`ShapeFunctions` / `Quadrature`** — por topologia (linha, triângulo,
  quadrilátero, tetraedro, hexaedro, cunha) e ordem (linear, quadrática);
  independentes da física. *Feita na 006:* 16 tipos (mais a pirâmide de 5
  nós), funções de Lagrange obtidas da Vandermonde inversa nos nós de
  referência do Gmsh (ordem do Gmsh por construção), avaliadas sem alocação;
  quadraturas de Gauss (grau ≤ 9) e simétricas positivas nos simplexos
  (grau ≤ 5); `evaluateGeometry` com jacobiano e medida de linhas e
  superfícies em 3D.
- **`Element`** (interface por formulação, sem alocação por elemento) — declara
  os GDL que usa em cada nó e calcula rigidez `K`, massa `M`, capacidade/condutividade
  e forças locais. Formulações: treliça, viga, sólido estrutural, casca MITC
  (a condução de calor está adiada).
  *Massa, na 032:* `mass()` dá a matriz de massa de cada formulação, nos mesmos
  GDL da rigidez, consistente ou concentrada (`MassKind`). Nos sólidos, ∫ρNᵀN
  com uma regra própria (`massRule`) e a concentrada HRZ, diagonal. Nas vigas,
  o campo estático exato com a condensação da rigidez, e a concentrada como um
  corpo rígido por nó (ADR 0030). `assembleMass` monta nos GDL livres com as
  mesmas cores da rigidez; `massSummary` dá a massa total e o centro de massa.
- **`Material`** — propriedades (E, ν, ρ, k, c) e matriz constitutiva `D`.
- **`Section`** — seção de barra/viga (A, I, J, orientação) e espessura de casca.
  *Feito na 008:* `section.hpp` com a seção genérica (A, Iy, Iz, Iyz, J,
  centro de cisalhamento, áreas de cisalhamento) ou oito formas paramétricas
  (retângulo, círculo, tubos circular e retangular, perfis I, U, T e
  cantoneira); `sectionProperties` devolve tudo nos eixos principais, e
  `stressPoints` dá os pontos característicos para as tensões.
  *Ampliado na 008b:* Iw e coordenada setorial ω das formas; seção de paredes
  finas pela linha média (`ThinWalled`: grafo, Bredt com várias células,
  setorial, centro de Trefftz, áreas pelo fluxo) e polígono maciço com furos
  (`SolidPolygon`), triangulado em `core` (`detail/section_mesh.hpp`, ADR
  0005) e resolvido em T6 (empenamento de Saint-Venant, funções de
  cisalhamento); `solveSection` resolve uma vez e guarda os campos
  (`SectionSolution`), usados por `stressAt` e `largestVonMises`.
- **`Model`** — malha + materiais + seções + atribuições + condições de contorno
  + cargas. É o documento editado pela UI.
  *Feito na 007:* agregado de valor (`model.hpp`) com a malha em
  `shared_ptr<const Mesh>` (cópia barata para o instantâneo da 011);
  `Material` e `Section` (`material.hpp`) referenciados pelo nome; alvos por
  grupo da malha ou por ids externos (`ElementIds`, `NodeIds`); um caso de
  carga com forças nodais, peso próprio, ΔT e pré-deformação.
  *Ampliado na 008:* vigas (`ElementKind::Beam2D/Beam3D`, teoria e
  orientação na atribuição), momentos nodais e rotações prescritas, e os
  itens só de viga: ligações de extremidade (liberação ou mola por esforço),
  excentricidades rígidas, base elástica, cargas distribuídas (inteiras ou
  parciais, uniformes ou trapezoidais), cargas concentradas no vão e
  gradiente de temperatura.
  *Ampliado na 008b:* vigas curvas em `Line3`, com a formulação na atribuição
  (`CurvedFormulation`: arco ou isoparamétrica) e torque distribuído nas
  cargas.
  *Ampliado na 008d:* empenamento por atribuição (`Assignment::warping`),
  condições por ponta (`WarpingEnd`: livre, impedido, mola ou contínuo entre
  barras), bimomento nodal (`NodalForce::bimoment`), ponto de aplicação das
  cargas do vão na seção (altura da carga) e os coeficientes de
  monossimetria opcionais na seção genérica.
- **Análise estática** (`static_analysis.hpp`, feita na 007) — `validate`
  lista todos os problemas do modelo; `runLinearStatic` monta, verifica a
  diagonal (nó sem rigidez numa direção), fatora (equação singular →
  mecanismo com nó e direção, via `SparseCholesky::singularEquation`) e
  devolve deslocamentos e reações por nó e N, ε e σ por barra
  (`StaticResult`). Elemento: `TrussElement` 2D/3D (`truss_element.hpp`).
  *Ampliada na 008:* a validação mora em `model_validation.cpp` (privado,
  `detail/`), que também resolve cada viga (`beamSetup`); treliças e vigas
  são montadas juntas, e só nós de viga têm rotações. `BeamElement` 2D/3D
  (`beam_element.hpp`): fórmula fechada de Timoshenko com o parâmetro φ (φ = 0
  é Euler-Bernoulli), centro de cisalhamento, excentricidades, ligações
  condensadas no elemento e base elástica consistente, sem alocação.
  `beam_loads.hpp` leva as cargas do vão aos eixos principais e às cargas
  nodais equivalentes. O `StaticResult` traz rotações, momentos de reação e
  um `BeamResult` por viga (`beam_result.hpp`), com os esforços nas pontas,
  `at(x)` exato ao longo da barra e `sectionStresses`.
  *Ampliada na 008b:* um motor exato de viga por espaço de estados
  (`beam_state.hpp`: exponencial de matriz do Eigen, ADR 0006; partes
  condensadas para não perder precisão; base elástica exata; cargas fixas no
  espaço sobre arcos; `stateAt` em qualquer ponto) e duas formulações novas:
  `ExactBeamElement` (arco de circunferência pelos três nós, nó do meio sem
  GDL) e `IsoBeamElement` (`beam_iso.hpp`: quadrática com integração reduzida
  seletiva, nó do meio com GDL). Cada seção é resolvida uma vez por modelo.
  O empenamento (Vlasov) existe no motor e no elemento exato, sem acesso pelo
  `Model`: fica para a 008d.
  *Ampliada na 008c:* segunda ordem e flambagem (`stability_analysis.hpp`).
  O esforço normal de referência (`AxialProfile` em `BeamData`, constante ou
  linear por partes; `BarData::axialForce` na treliça) entra exatamente no
  motor (termo N·u' no equilíbrio de momentos, cortante de Engesser; Magnus
  de 4ª ordem quando N varia), na isoparamétrica e na treliça pela rigidez
  geométrica, e no braço rígido pelo termo de segunda ordem. As etapas da
  análise estática ficam em `detail::StaticProblem` (preparar uma vez;
  montar com os perfis, resolver, recuperar). `runSecondOrderStatic` itera
  os esforços normais com aceleração de Anderson, resolvendo cada iteração
  por gradiente conjugado pré-condicionado pela fatoração da análise
  linear; `runLinearBuckling` resolve o problema de autovalor não linear
  K(λ)φ = 0 (subespaço, iteração inversa residual e contagem de Sturm de
  Wittrick-Williams, ADR 0007), inclusive os modos de uma barra que flamba
  com os nós parados. Flexo-torção e o termo de Wagner ficam para a 008d.
  *Ampliada na 008d:* o empenamento (7º GDL `Warp`, ψ e o bimomento nos
  resultados e nas tensões) chega pelo `Model` às vigas retas, aos arcos e à
  isoparamétrica (ψ nos três nós, Vlasov por penalidade). O perfil de
  referência passa a ter os seis esforços (`ReferenceProfile`; nas barras
  retas, exato pela estática a partir do início). A flexo-torção entra na
  segunda ordem e na flambagem de toda viga 3D, pela segunda variação de um
  funcional (ADR 0008 e adendos): acoplamento do giro com os momentos e o
  torque, Wagner, monossimetria, excentricidade do centro de cisalhamento e
  altura da carga; K continua simétrica, os momentos aplicados são
  semitangenciais, e o arco leva os termos de curvatura do referencial
  móvel. A isoparamétrica tem a rigidez geométrica completa em componentes
  globais. A segunda ordem é um P-δ simétrico (os esforços espaciais do
  equilíbrio deslocado); a rotação da seção antes da flambagem fica para a
  008e. A flambagem estima os fatores pelo pencil quadrático e acha os
  perdidos por bissecção grossa e refinamento (ADR 0007, adendo); a
  fatoração indefinida julga o pivô nulo pela diagonal da própria equação.
- **`DofMap`** — GDL **variáveis por nó** (u, v, w, θx, θy, θz, T e, desde a
  008d, o empenamento ψ das vigas com empenamento contínuo), definidos
  pelos elementos conectados; trata restrições e a compatibilização entre barras,
  cascas e sólidos (REQ-G-13). *Feito na 006:* máscara por nó vinda das
  `ElementFormulation`, numeração determinística, apoios e recalques por
  eliminação. *Na 036:* GDL ligados (`tie`, `termsOf`), sem equação própria, cada
  um uma combinação dos GDL de um sólido.
- **`Assembler`** — monta matrizes esparsas e vetores; paralelo por coloração
  de elementos (oneTBB, ADR 0004). *Feito na 006:* padrão do triângulo
  inferior montado uma vez a partir dos GDL dos elementos e preenchido direto,
  cor por cor, sem travas; o resultado não depende do número de threads;
  reações por uma segunda passada.
- **`LinearSolver`** (interface) — `SparseCholesky` e o iterativo próprio.
  *Desde a 038 (ADR 0036)* o direto é um LDLᵀ multifrontal próprio, no lugar do
  `SimplicialLDLT`: dissecção aninhada, frentes densas em blocos com AVX2 e FMA
  quando o processador os tem, árvore em TBB; o resultado é o mesmo, bit a bit,
  com qualquer número de threads. Continua a dar a equação singular, os pivôs
  negativos (Sturm) e o pivô mais fraco. As operações e a memória são previstas
  antes de fatorar, e o que não cabe é recusado com os dois valores.
- **`SparseAccelerator`** (038, ADR 0037) — interface sem Qt para resolver o
  iterativo fora da CPU. `render::GpuSolver` a implementa com *compute shaders*
  do Qt RHI (D3D11/12, Vulkan, Metal, OpenGL), em precisão simples; o resíduo é
  sempre refeito na CPU em precisão dupla, e qualquer falha volta à CPU, com o
  motivo no relatório.
- **`detail::BlockLanczos`** (feita na 033, ADR 0031, no lugar do Spectra) —
  `K φ = ω² M φ` por Lanczos em blocos com deslocamento e inversão, sobre o
  `LinearSolver` (direto ou iterativo), com a contagem de Sturm no direto.
  *A flambagem da 008c não usa o Spectra* (ADR 0007): o problema dela é não
  linear em λ.
- **`runTransient`** (feita na 034, ADR 0032) — M ü + C u̇ + K u = F(t) por
  Newmark, com uma só fatoração, ou por superposição modal (`detail/modal_step`,
  exata para cargas lineares no passo). Cada caso de carga tem a sua
  `TimeFunction`, e cada instante guardado é um `StaticResult` completo, que a
  interface, o projeto e o `.vtu` tratam como o da estática
  (`setup::staticOf(result, instante)`). `detail/vibration` tem o que ela divide
  com a modal.
- **Cascas** (feitas na 035, ADR 0033, `shell_element.hpp`) — `ShellElement` em
  `Tri3` (MITC3+ com a membrana de Felippa) e `Quad4` (MITC4 com os modos do QM6),
  6 GDL por nó, com a normal do próprio elemento em cada nó. Entram no
  `StaticProblem` como mais um conjunto, e por isso valem na estática, na modal e
  na transiente. O `StaticResult` guarda os esforços por comprimento
  (`ShellTensors`), a espessura e os eixos; `surfaceStress` dá as tensões no topo,
  no meio e na base. `planeCorners` e `planeField` as incluem, e a média nos nós
  para nas dobras e entre atribuições. `detail/shell_points` tem as deformações por
  ponto e o fator do giro em torno da normal, com as medidas que o escolheram.
- **Modelos mistos** (feitos na 036, ADR 0034) — uma `SolidConnection` liga os nós
  de barras e cascas ao elemento 3D que tocam, com ou sem nós em comum.
  `detail/solid_locator` acha o ponto no elemento e `detail/solid_ties` ajusta um
  campo linear aos deslocamentos do sólido na pegada do membro (a seção da barra,
  a espessura da casca); dele saem as translações e os giros. O `Assembler` monta
  os elementos com GDL ligados em sequência, depois dos coloridos. Um apoio
  prevalece sobre a ligação. `RigidOffset::alongNormal` afasta uma viga pela normal
  da casca. O projeto passa à versão 17.
- **`Analysis`** (interface) — `StaticAnalysis`,
  `ModalAnalysis`, `TransientAnalysis`; orquestram montagem → solução →
  recuperação de resultados, reportam progresso e aceitam cancelamento por
  `std::stop_token`.
- **`RunControl`** (feito na 011, ADR 0011, `run_control.hpp`) — no lugar
  do `std::stop_token`, as análises estáticas linear e de segunda ordem e a
  flambagem recebem um controle opcional:
  - uma bandeira atômica de cancelamento, lida entre as etapas, por bloco
    de elementos na montagem e na recuperação, e a cada iteração. No pior
    caso, cancelar espera o fim de uma fatoração;
  - um retorno de progresso com a etapa (montagem, fatoração, solução,
    recuperação, iteração), a fração conhecida e a iteração.
  Cancelada, a análise volta com um `Error` marcado `cancelled`, sem
  resultado. Sem controle, nada muda, e o custo dele é medido pelo
  `bench_run_control`.
- **`ResultSet`** — campos nodais/elementares nomeados, por passo de tempo ou modo
  (deslocamento, tensão, von Mises, esforços de barra…).
- **Onde fica cada ponto da barra** (feito na 012): o `BeamResult` guarda a
  origem do comprimento flexível, e `placementAt(x)` dá a posição e os
  eixos principais em x. Nas barras retas, é a linha a partir da origem.
  Nos arcos, é o círculo, com a rotação integrada em forma fechada. Nas
  `Line3`, é a curva flexível, com os eixos de `isoBeamAt`.
- **Amostragem de resultados** (feita na 012, `result_sampling.hpp`):
  - `sampleShape` dá as estações de cada barra e a deformada global nelas.
    As estações são pontos uniformes, ímpares e com o meio; os dois lados
    de cada carga concentrada; as junções de um modo; e o nó de cada
    ligação rígida. Os pontos por viga vêm de um orçamento de 10⁶ amostras
    (17 a 5). As treliças têm só os dois nós;
  - `sampleField` dá uma grandeza em cada amostra (deslocamentos e
    rotações globais; esforços por barra, sem média nos nós) e os
    extremos;
  - `valueAt`, `displacementAt` e `positionAt` avaliam um ponto qualquer;
  - `autoScale` dá o fator que leva o maior deslocamento a 10% do tamanho.

  Os laços são paralelos (oneTBB), e o resultado não depende do número de
  threads. Num modo de flambagem, as treliças são os elementos de linha
  sem `BeamResult`.
- **Pós-processamento de barras** (feito na 013):
  - **Eixos por amostra.** Com `SampleOptions::frames`, `sampleShape` dá
    também os eixos principais e a rotação global em cada amostra. As
    treliças têm os eixos da corda (`chordAxes`). Só o diagrama e as
    seções pedem os eixos.
  - **Lado do diagrama.** `diagramAxis` dá o eixo local e o sinal de cada
    esforço: Vy, N e T em +y; Vz em +z; Mz em −y e My em +z, o lado
    tracionado.
  - **Extremos.** `barExtremes` acha o extremo de um esforço dentro de cada
    barra, na posição exata, pelo método de Brent a partir da melhor
    amostra. O extremo numa carga concentrada fica na estação dela.
  - **Modelo sem análise.** `geometryOf` (`bar_geometry.hpp`) põe as barras
    de um `Model` onde a análise as poria: um `BeamResult` por viga, sem
    deslocamentos, e a seção de cada elemento. A amostragem dos resultados
    dá então as estações e os eixos do modelo.

**Elasticidade 2D (feature 024, ADR 0023).** O `PlaneElement`
(`plane_element.hpp`) é uma formulação a mais na montagem paralela da 006:
`Tri3` (deformação constante) e `Quad4` padrão (2×2) ou com modos
incompatíveis (QM6, com o B dos modos corrigido pela média no volume, o que
passa o patch test também no axissimétrico), nos estados plano de tensão,
plano de deformação e axissimétrico (`plane.hpp`: D, principais, von Mises,
Tresca). Temperatura, deformação inicial e peso entram no vetor do elemento;
as cargas e as molas de borda viajam nos dados do elemento (`PlaneSide`, um
por lado), sem caminho novo de montagem. O `Model` ganha
`planeAssignments`, `edgeLoads`, `edgeSprings`, `nodalSprings`,
`planeInitialStrains` e `inactive`; as molas nos nós entram na diagonal; no
axissimétrico, os nós do eixo têm u = 0 sozinhos. Barras `Truss2D`/`Beam2D`
partilham nós com os elementos 2D no plano de tensão. O `StaticResult`
ganha as tensões nos cantos e no centroide (`planes`), o grupo de cada
elemento, o estado e as forças nas molas. `plane_fields.hpp` dá os valores
por canto de elemento (`planeField`), com média nos nós por atribuição ou
por elemento, as grandezas `Sxx` a `Ezz` do `ResultQuantity`. Os
benchmarks (flexão pura, Cook, Kirsch, Lamé, NAFEMS LE1) ficam em
`test_elasticity_2d_benchmarks`, e o `bench_elasticity_2d` mede 100 mil
`Quad4` (5,3 s em Release).

**Elasticidade 3D (feature 025, ADR 0024).** O `SolidElement`
(`solid_element.hpp`) é mais uma formulação na mesma montagem: `Tet4` (1
ponto), `Wedge6` (3×2), `Pyramid5` (as funções racionais de Bedrosian,
integradas no hexaedro colapsado) e `Hex8` padrão (2×2×2) ou com modos
incompatíveis (9 modos de Wilson–Taylor, J0, B corrigido pela média no
volume, condensados no elemento). `solid.hpp` dá o D, as principais, von
Mises e Tresca. Cargas e molas de face viajam em `SolidData::faces[6]`, como
os lados do 024. O `Model` ganha `solidAssignments`, `faceLoads`,
`faceSprings` e `solidInitialStrains`; `ModelIssue` ganha `warning` (o
elemento 3D sem atribuição fica de fora com um aviso). As faces são
`ElementFace` (elemento e face local de `elementFaces`); `FaceIndex`
(`mesh_surface.hpp`, chaves ordenadas em TBB) acha a face de um grupo de
superfície pelos vértices, e `growFaces` estende a escolha pelo ângulo entre
normais. O **solver iterativo próprio** (`iterative_solver.hpp`) é um PCG
sobre CSR cheio com Jacobi por blocos nodais 3×3, em TBB, com a redução em
blocos fixos (o resultado não depende das threads), progresso com o resíduo,
cancelamento a cada iteração e a parada por curvatura não positiva
(mecanismo) ou estagnação. *Na 038* a matriz fica em blocos 3×3 por nó, com um
espaço grosseiro (grupos de nós com os movimentos de corpo rígido) somado ao
Jacobi. `StaticOptions::solver` escolhe Auto, direto ou iterativo; o Auto usa o
iterativo só em modelos de elementos 3D sem vigas nem cascas, com GDL livres ≥
`kIterativeThreshold` e quando o direto seria caro (`kDirectOperations`) ou não
caberia na memória; na estática linear (036), na modal e na transiente (038)
passa ao direto se ele não convergir. O `StaticResult` ganha `solids` (cantos e tensões),
`solidGroup` e o `SolverReport` (solver, GDL, iterações, resíduo, tempo de
cada etapa). `solid_fields.hpp` dá os valores por canto (`solidField`), e
`ResultQuantity` ganha `Syz`, `Szx`, `Gyz`, `Gzx`. No `render`, a superfície
externa dos elementos com resultado é uma `PlaneScene` (`buildSolidScene`);
o **plano de corte** é feito na CPU (`buildCutScene`, marching tets em TBB,
cancelável), e a superfície é recortada no `plane.frag` por descarte de
fragmentos, com a seção desenhada por cima. Os benchmarks (flexão pura,
Lamé, esfera oca, NAFEMS LE10, bloco aquecido, iterativo = direto) ficam em
`test_elasticity_3d_benchmarks`, e o `bench_elasticity_3d` mede
um cubo de `Hex8` com 971 mil GDL (21,9 s e 2,2 GB em Release, pelo
iterativo; `kIterativeThreshold` = 5000 GDL, medido).

## 3a. Geometria (`geom`)

Duas camadas (ADR-0001):

**Camada de desenho (própria)** — o que o usuário manipula, no estilo AutoCAD:

- `Drawing` — documento geométrico: entidades, camadas (`Layer`), planos de
  trabalho (`WorkPlane`/UCS).
- `Entity` — `Point`, `Line`, `Polyline`, `Circle`, `Arc`, `Ellipse`, `Spline`,
  `Region`, `Solid`. Cada uma tem **ID estável**: atribuições do modelo
  (material, seção, apoio, carga) referenciam o ID e sobrevivem a edições e à
  regeneração da malha.
- `SnapEngine` — snaps a objetos, grade, ortogonal e rastreamento polar; usa
  índice espacial para responder em tempo de movimento do mouse.
- `Command` (máquina de estados por comando: `LineCommand`, `TrimCommand`…) —
  recebe pontos, números e opções vindos do mouse **ou** da linha de comando; é
  independente de Qt e testável sem interface.
- `CommandParser` — nomes e atalhos, coordenadas absolutas, relativas e polares.

**Curvas do desenho (próprias, ADR 0014)** — C++ puro, com a tolerância do
desenho (`1e-9 × diagonal`):

- `Curve` (`curve.hpp`): a interface de toda curva paramétrica, com domínio,
  ponto e derivadas, caixa, `breaks` e `piece(a, b)`. `LineCurve` e
  `PolylineCurve` (com pedaços em arco desde a 016), `ArcCurve` (círculo
  e arco), `EllipseCurve` e `NurbsCurve` (de Boor e Piegl e Tiller, sem
  OCCT), e `curveOf` dá a curva de uma entidade.
- Os algoritmos (`curve_algorithms.hpp`): comprimento e parâmetro por
  comprimento, ponto mais próximo, interseção e autointerseção, divisão por
  frações graduadas e aproximação poligonal por flecha. As retas e as
  polilinhas têm caminhos exatos, e os arcos também (comprimento, ponto
  mais próximo, interseção com retas e arcos). A elipse e a spline usam a
  aproximação e Gauss-Newton, verificados contra curvas analíticas de
  teste.
  `intersectLines` é a interseção de duas retas sem alocação, para a malha.
- `BoxTree` (`box_tree.hpp`): o índice espacial de caixas, com os pares em
  paralelo (oneTBB) e a busca por raio. É usado pela malha de linhas.
- `segmentsOf`, `verticesOf`, os snaps e a malha de linhas passam pelas
  curvas (feature 015). O offset, o trim, o extend, o fillet e o chanfro
  vêm a partir da 017.

**Núcleo geométrico (OpenCASCADE)** — restrito ao B-rep (ADR 0014),
encapsulado e nunca exposto fora de `geom`:

- Regiões e suas booleanas (019); sólidos, extrusão, revolução e booleanas de sólidos (019b).
- Leitura e escrita de STEP e IGES, com o reparo da geometria importada (020).
- As superfícies das faces que o `SurfaceMesher` vai malhar.
- A ponte com as curvas próprias: elas viram arestas do OCCT, e as arestas
  importadas viram curvas nossas (019, 019b, 020).

Os headers públicos de `geom` não incluem headers do OCCT (padrão pimpl), para
manter os tempos de compilação e permitir trocar o núcleo no futuro. O teste
`check_no_occt_in_public_headers` confere isso.

**Já implementado (feature 005):** `Drawing` com pontos, linhas e polilinhas
retas em `double` e IDs estáveis; `DrawingEdit` (entidades que saem e que
entram, com os IDs), base do desfazer; `parseInput` (comandos, opções,
coordenadas absolutas, relativas, polares e distância direta, com o ponto
como separador decimal em qualquer locale); `PointResolver` (snaps de
extremidade, meio e interseção 3D por força bruta, grade e ortogonal, a partir
de uma projeção de tela passada como matriz); `CommandSession` (POINT, LINE,
PLINE, MOVE, COPY, ERASE, um `DrawingEdit` por comando). Os pedidos e as
mensagens saem como IDs e são traduzidos no `app`. O desenho não usa o OCCT
(ADR 0014).

**Já implementado (feature 016):**

- **Entidades.** Círculo, arco, elipse (e arco de elipse), spline (NURBS,
  por pontos de passagem ou de controle) e a polilinha com arcos
  (*bulge*). Os dados ficam no formato do DXF: centro, raio, a normal e os
  ângulos no sistema da entidade (`planeFrame`, o *arbitrary axis*), e a
  NURBS com nós e pesos.
- **Camadas.** O `Drawing` tem uma tabela de camadas com IDs estáveis
  (nome, cor, visível, bloqueada) e a camada atual; a camada "0" sempre
  existe. Cada entidade aponta para uma camada e tem uma cor opcional
  (`colorOf` resolve o "ByLayer"). Criar, apagar, renomear e mudar
  camadas, e trocar a camada ou a cor de entidades, viajam no mesmo
  `DrawingEdit`, então desfazem como as outras edições. Apagar uma camada
  com entidades é recusado.
- **Construções** (`construction.hpp`): funções puras para o círculo (por
  dois e três pontos), o arco (pelas combinações de início, centro, fim,
  ângulo, corda, direção e raio), a elipse, o retângulo, o polígono, a
  spline e o arco da polilinha, com as recusas como `MessageId`.
- **Comandos.** O `CommandSession` guarda a parte comum (o comando ativo,
  a repetição, a seleção e o último ponto) e delega a uma `DraftCommand`
  por comando, uma máquina de estados com pedido, tipo de entrada e
  pré-visualização. Os novos são CIRCLE, ARC, ELLIPSE, SPLINE, RECTANG,
  POLYGON, o modo arco da PLINE e LAYER. As entidades novas vão para a
  camada atual; os comandos de edição deixam de fora as de camadas
  bloqueadas ou invisíveis.
- **Snaps.** O `PointResolver` tem sete modos (extremidade, meio,
  interseção, centro, perpendicular, tangente e mais próximo; os quatro
  primeiros ligados por padrão), o rastreamento polar (exclusivo com o
  ortogonal) e ignora as camadas invisíveis. Por revisão do desenho, ele
  guarda a aproximação de cada curva com os meios e os centros de cada
  pedaço; a cada movimento, uma curva só é examinada se a caixa dela, na
  tela, chega perto do cursor. O snap no desenho misto de referência fica
  abaixo de 5 ms (`bench_drafting`).
- **`DynamicInput`**: as caixas junto ao cursor (x e y, distância e
  ângulo, um número ou texto), com Tab para travar, e o `accept` que monta
  a linha da sintaxe da linha de comando. O prefixo `#` marca um ponto
  absoluto nas duas.

**Já implementado (feature 017, ADR 0015):**

- **Transformações** (`modify.hpp`): `Similarity` (rotação em Z, escala,
  espelho vertical e translação) e `transformed`, que leva cada forma na
  mesma forma, com a camada e a cor. ROTATE, SCALE e MIRROR usam a base e
  a referência; com Copy, as cópias não recebem atribuições.
- **Offset**: exato para linha, arco, círculo e polilinha (com os cantos
  refeitos e os trechos que somem tirados); a elipse e a spline viram uma
  spline aproximada a 1e-6 × a diagonal. As recusas são `OffsetError`.
- **TRIM e EXTEND**: o `EdgeSet` guarda as curvas das arestas numa
  `BoxTree` e acrescenta ao lado o que muda, até reconstruir. `trimAt`
  corta entre os cortes vizinhos ao clique (uma fechada precisa de dois);
  `extendAt` leva a ponta mais perto até a primeira aresta no caminho. O
  clique chega como raio (`pickParameter`) e a cerca como o par de raios,
  em vista ortográfica ou em perspectiva.
- **Cantos**: FILLET e CHAMFER entre duas entidades ou em todos os cantos
  de uma polilinha (opção Polyline), e o RECTANG com as opções Fillet e
  Chamfer.
- **Matrizes, EXPLODE e JOIN**: ARRAYRECT e ARRAYPOLAR (até 1 milhão de
  cópias, a pré-visualização limitada a 2 000 fantasmas); EXPLODE de
  polilinhas em retas e arcos; JOIN de retas colineares, arcos do mesmo
  círculo e trechos que se tocam numa polilinha.
- **Linhagem**: o `DrawingEdit` traz `derived` (`Derivation` com Piece,
  Joined ou Bridge, a entidade e as de origem). A primeira peça mantém o
  ID; o `setup` a usa para que os alvos do modelo sigam a edição.
- **Grips** (`grip_command.cpp`): `gripsOf` dá as pontas, o meio, os
  vértices, o centro, os quadrantes e os pontos de spline; `stretchGrip`
  refaz a forma pelo grip arrastado. O `GripCommand` alterna Stretch,
  Move, Rotate, Scale e Mirror com Enter, com Base point, Copy, Reference
  e Exit; cada ponto aceito sem Copy é um passo do desfazer.

**Já implementado (feature 018, ADR 0016):**

- **Cotas** (`dimension.hpp`): a `DimensionEntity` (linear, alinhada,
  angular, raio e diâmetro) guarda o plano (normal e eixo x, de
  `dimensionPlane` pela vista padrão; sem vista, o XY), as origens, o
  ponto da linha, a rotação, o texto do usuário ("<>" é a medida), o
  estilo e uma âncora opcional por origem. A geometria derivada
  (`DimensionGraphics`: linhas, setas em triângulos e a caixa do texto) é
  refeita por `refreshGraphics` e não vai ao arquivo. O texto é desenhado
  em traços pela `stroke_font` (ASCII, "°", "Ø" e "²"), sem Qt.
- **Estilos** (`dim_style.hpp`): a tabela vive no `Drawing` como as
  camadas, com o "Standard" (ID 0) sempre presente e o atual;
  `addDimStyle`, `changeDimStyle`, `deleteDimStyle`, `setCurrentDimStyle`
  devolvem edições com as recusas em `DimStyleProblem`. Trocar um estilo
  redesenha as cotas dele no mesmo passo.
- **Associação** (`associate.hpp`): `anchorAt` dá a âncora de um ponto de
  snap (um grip, uma interseção ou um ponto radial), `evaluate` o ponto de
  agora, e `followDimensions`, chamado pelo `SessionContext::apply` depois
  de toda edição, move as cotas das entidades editadas (índice
  `dimensionsOn`), passa as âncoras às cópias (`DrawingEdit::copies`) e às
  peças da linhagem, e desassocia as que perdem o ponto. A
  `geometryRevision` do `Drawing` só anda com o que não é cota: a malha e
  os resultados não ficam desatualizados por uma cota.
- **Medições** (`measure.hpp`, `measure_commands.cpp`): DIST,
  MEASUREGEOM (distância, raio, ângulo e área) e AREA (com somar e
  subtrair), com os valores nas `Message::values`. Os comandos das cotas
  (`dimension_commands.cpp`) e DIMREASSOCIATE/DIMDISASSOCIATE; TRIM,
  EXTEND, OFFSET, FILLET, JOIN e EXPLODE deixam as cotas de fora.

**Já implementado (feature 019, ADR 0017):**

- **UCS** (`ucs.hpp`): o `Ucs` (origem e eixos X e Y ortonormais, Z = X ×
  Y) converte entre o UCS e o WCS (`toLocal`, `toWorld`). O `Drawing`
  guarda o UCS atual, fora do desfazer, e a tabela de UCS com nome, com
  IDs estáveis e mudanças pelo `DrawingEdit`, como as camadas. O comando
  UCS (World, Origin, 3 Point, Object, View, X/Y/Z, ZAxis, Previous e
  Named) e o PLAN (Current, World, Named) ficam em `ucs_commands.cpp`; o
  histórico do Previous (até 10) fica na `CommandSession`, e o PLAN sai
  como pedido para o `app`.
- **Plano de trabalho**: o `WorkPlane` sai de uma regra só, o XY do UCS
  atual, ou, no World, o plano da vista padrão (018) pela origem. A
  sessão o calcula da orientação da vista que o `app` passa; o
  `PointResolver` o usa no cursor, na grade, no ortogonal e no polar, e as
  entidades planas e as cotas tomam dele a normal e o X. A entrada de
  coordenadas passa pelo UCS; o prefixo `*` marca o WCS.
- **Regiões** (`region.hpp`): a `RegionEntity` (normal e laços de
  arestas, cada aresta uma forma de curva do desenho com um sentido; o
  contorno anti-horário, os furos horários) entra no `EntityShape` como a
  cota. `buildRegions` acha os laços fechados e os furos (as pontas por
  grade de hash, os cruzamentos pelo `BoxTree`, o aninhamento pela área)
  e conta as entidades deixadas de fora pelo motivo; as origens saem do
  desenho, menos as que têm atribuição do modelo (o predicado
  `keepEntity` que o `app` instala) ou com a opção Keep. `areaProperties`
  dá área, perímetro, centroide, momentos e eixos principais pelo teorema
  de Green (o MASSPROP); `regionTriangles` triangula por orelhas, com os
  furos ligados por pontes. Snaps, MOVE e as transformações, o grip do
  centroide e o EXPLODE valem para as regiões; OFFSET, TRIM, EXTEND,
  FILLET, CHAMFER e JOIN as deixam de fora (`isAnnotationOrRegion`).
- **A ponte com o OCCT** (`detail/occt_region.cpp`, fora dos headers):
  só as booleanas (`regionBoolean`: UNION, SUBTRACT e INTERSECT) usam o
  OpenCASCADE. As arestas viram `TopoDS_Edge`, os laços fios e a região
  uma face; `BRepAlgoAPI_Fuse`/`Cut`/`Common` com a tolerância do desenho
  e o `UnifySameDomain`; as faces do resultado voltam como regiões, com
  os arcos preservados. O `bench_regions` mede o REGION de 10 mil trechos
  em 1 mil laços (cerca de 0,1 s) e as booleanas de duas regiões de 1 mil
  trechos (cerca de 0,3 s).

**Já implementado (feature 019b, ADR 0018):**

- **Sólidos** (`solid.hpp`): a `SolidEntity` guarda um
  `shared_ptr<const SolidShape>`, a forma do OCCT escondida atrás do pimpl
  (`detail/solid_shape.hpp`), com caches preguiçosos sob um mutex: as
  arestas como formas de curva do desenho (`solidEdges`), as isolinhas do
  último número pedido (`solidIsolines`), a malha de tela
  (`solidMesh`, `BRepMesh` numa cópia, flecha relativa 1e-3), a caixa e o
  resumo (volume, área, faces, centroide). Cópias, MOVE e as
  transformações fazem uma forma nova (`transformed`), nunca mudam a
  compartilhada.
- **Operações** (`detail/occt_solid.cpp`, `occt_isolines.cpp`): as
  primitivas (BOX, WEDGE, CYLINDER, CONE, SPHERE,
  TORUS) no plano de trabalho; EXTRUDE e REVOLVE de perfis (`profileOf`:
  regiões ou curvas fechadas planas, com os recusados contados pelo
  motivo); as booleanas pelo `solidBoolean` (com `UnifySameDomain`, um
  sólido por parte conexa); SLICE por um plano; FILLETEDGE e CHAMFEREDGE
  por índices em `solidEdges`, com a cadeia tangente; o MASSPROP pelo
  `BRepGProp` numa cópia perto da origem (Gauss-Kronrod quando há faces
  fora das analíticas) e os eixos principais pelo Eigen. As isolinhas são
  recortadas pelo contorno de cada face curva com o `Geom2dHatch_Hatcher`.
- **Comandos** (`solid_commands.cpp`): os pedidos e as opções do AutoCAD;
  o `SolidSettings` do desenho (estilo visual, raio e distâncias das
  arestas, número de isolinhas) fica fora do desfazer, como a opção do
  REGION. Os cortes e o EXPLODE deixam os sólidos de fora
  (`isLeftOutByCuts`); a malha de linhas e as atribuições também.
- **Registro próprio** (`solid_record.cpp`, ADR 0018): a geometria e a
  topologia de um sólido em tabelas de números (superfícies, curvas 3D e
  2D, vértices, arestas, laços, faces, cascas), sem o formato BRep do
  OCCT, para o arquivo de projeto não depender da versão do núcleo.

## 3b. Geração de malha (`mesher`)

| Gerador | Algoritmo |
|---------|-----------|
| `LineMesher` | Divisão uniforme ou graduada de curvas |
| `TransfiniteMesher` | Interpolação transfinita (quad/tri estruturado) |
| `DelaunayMesher2D` | Delaunay restrito + refinamento de Ruppert/Chew; predicados exatos (`freeRegionMesh`, 022) |
| `QuadRecombiner` | Recombinação de triângulos em quadriláteros e divisão em quadriláteros (022) |
| `SurfaceMesher` | Delaunay no espaço paramétrico de superfícies curvas (faces de sólidos e CAD importado) |
| `SweepMesher` | Extrusão/revolução de malha 2D → Hex8/Wedge6 |
| `DelaunayMesher3D` | Delaunay 3D com recuperação de fronteira e refinamento (`meshTetrahedra`, 037) |
| `OrderElevator` | Linear → quadrática, com nós de meio de aresta sobre a curva |
| `QualityMetrics` | Razão de aspecto, jacobiano escalado, ângulos mínimo/máximo (`computeQuality`, 023) |

Todos produzem `core::Mesh` com grupos ligados às entidades de `geom`, reportam
progresso e aceitam cancelamento. `DelaunayMesher3D` é o componente de maior
risco técnico do projeto.

**Já implementado (feature 009):** `meshLines` (`line_mesher.hpp`) divide as
linhas e polilinhas retas do desenho em `Line2` ou `Line3`, e os pontos viram
`Point1`. Ele:

- lê cada entidade pelas suas curvas (`curveOf`), um trecho por reta;
- acha os contatos pelo `geom::BoxTree` das caixas dos trechos (pares em
  paralelo e ordenados);
- classifica cada contato pelo `geom::intersectLines`, a distância entre
  segmentos 3D em coordenadas relativas: cruzamento, nó em T, ponta com
  ponta ou sobreposição, que é recusada;
- divide os trechos nos contatos e nos pontos;
- funde os nós a menos da tolerância do desenho (grade de hash e
  union-find, posição do primeiro desenhado);
- divide cada trecho por contagem ou comprimento alvo, com graduação
  geométrica para a ponta final ou simétrica.

O resultado é determinístico em qualquer número de threads, com um grupo por
entidade (`entity <id>`), o mapa de elementos e nós para as entidades e um
relatório. Os erros saem como dados, e o `app` os escreve. O comando `MESH`
é do `app`, porque `geom` não pode depender de `mesher`:

- o `DraftingController` faz o pedido de tamanho;
- o `LineMeshJob` (o `MeshRunner` desde a 023) gera a malha e a cena numa thread de trabalho;
- o `line_mesh_text` tem os textos (os da 021 traduzidos para pt_BR);
- desde a 021 o `LineMeshJob` chama o `meshDrawing`, e o Esc cancela.

**Curvas (feature 016):** os arcos das polilinhas, os círculos, os arcos, as
elipses e as splines entram como pedaços curvos. As interseções delas usam
o `intersect` das curvas (exato nos arcos), cada estirão curvo é dividido
pelo comprimento ao longo da curva (`divide`), e o nó do meio de um `Line3`
fica no meio do elemento medido na curva. Uma curva fechada que daria menos
de três elementos ganha divisões até três, e o relatório lista as
entidades (`closedCurvesRaised`). As retas seguem o caminho de antes, com
os mesmos resultados.

Ainda não há progresso nem cancelamento: a geração de 100 mil trechos leva
0,68 s (0,64 s antes da 015).

**Regiões estruturadas (feature 021, ADR 0020):** as opções de malha moram
na própria região (`RegionEntity::mesh`: cantos escolhidos, divisões e
`Quad`/`Tri`), vão junto nas transformações e no projeto (versão 6).

- `geom::regionCorners` acha os cantos (giro ≥ 30°, ou os escolhidos, que
  valem se estão sobre o contorno) e `regionSides` divide o contorno externo
  em 3 ou 4 lados; furos ficam de fora.
- `planRegions` (`transfinite_mesher.hpp`) acha os lados comuns pelo
  `BoxTree`, propaga as divisões por union-find (o maior vence; divisões
  próprias diferentes num lado comum são um conflito) e põe os nós dos lados
  por comprimento de arco; `pullSideNode` puxa um nó para a ponta de uma
  barra a até meio elemento.
- `regionGrid` faz a interpolação transfinita discreta (a fórmula de
  Thompson, exata para grades retas), `Tri3` no ápice de uma região de três
  lados e a diagonal mais curta no `Tri`; elementos invertidos deixam a
  região de fora.
- `meshDrawing` (`drawing_mesher.hpp`) junta tudo: o plano, as barras com
  os nós dos lados como âncoras (`detail::LineAnchors` no `meshLines`), as
  grades em paralelo por blocos (juntadas em ordem: determinístico), a fusão
  dos nós das bordas com os das barras e a conferência de contato parcial
  entre regiões. O mapa (`DrawingMeshMap`, um `LineMeshMap` com as bordas
  de cada nó) e o relatório saem como no 009. Aceita progresso e
  cancelamento (`MeshProgress`, `std::stop_token`).

O `bench_transfinite` gera 1 milhão de `Quad4` em 0,85 s (uma região
1000 × 1000) e 0,67 s (1000 regiões 32 × 32 com lados comuns).

**Malha livre (feature 022, ADR 0021):** o método padrão de uma região é o
livre (`RegionMethod::Free`; o `Structured` é o da 021), com um tamanho
próprio opcional (`RegionMeshOptions::size`; projeto na versão 7).

- `detail/predicates`: `orient2d` e `incircle` exatos (Shewchuk), compilados
  sem contração de ponto flutuante.
- `detail/cdt`: Delaunay restrito (Bowyer–Watson em ordem de Hilbert,
  recuperação de restrições por flips, dentro/fora por paridade só das
  arestas dos loops) e o refinamento de Ruppert/Chew (razão R/ℓ ≤ √2, tamanho
  R ≤ 1,15·h/√3, segmentos invadidos divididos no meio do parâmetro da curva,
  cascas concêntricas em cantos < 60°; trechos congelados não ganham pontos).
- `detail/size_field`: h(x) = min(h_r, min_s(h_s + 0,3·|x − s|)), com
  limites de curvatura (R·π/8) e de proximidade (metade da distância).
- `detail/quad_split`: pares de triângulos viram quadriláteros (qualidade
  ≥ 0,3) e tudo é dividido em quadriláteros (borda já dividida em número par);
  suavização de Laplace que nunca piora um elemento.
- `freeRegionMesh` (`free_mesher.hpp`) faz a malha de uma região a partir da
  borda dividida; `meshDrawing` junta regiões livres e estruturadas: as
  bordas comuns são divididas uma vez e congeladas, barras dentro da região
  viram restrições, uma estruturada inviável cai para a livre (com o motivo)
  e regiões sobrepostas são recusadas.

O `bench_delaunay` mede 1 milhão de `Tri3`, 1 milhão de `Quad4` e 1000
regiões com lados comuns (`build/release/bin/bench_delaunay`).

**Qualidade da malha (feature 023, ADR 0022):** `computeQuality`
(`mesh_quality.hpp`) dá, para todo elemento de área e de volume de uma
`core::Mesh` qualquer, o jacobiano escalado, a razão de aspecto e os ângulos
mínimo e máximo (diedros nos de volume), normalizados pelo elemento ideal,
como na Verdict mas escritos aqui (`detail/quality_kernels`). Roda em várias
threads com resultado igual ao de uma, aceita o cancelamento e cabe em 16
bytes por elemento. `QualityLimits`, `isPoor`, `qualityStats` e
`qualityHistogram` dão o "ruim", as estatísticas e o histograma; o menor
ângulo do relatório da 022 sai dos mesmos cálculos. O `render` não conhece o
`mesher`: recebe um `QualityDisplay` (um valor e uma marca por elemento) para
o modo `ColorMode::ByQuality` e o destaque. No `app`, o `MeshRunner`
(antes `LineMeshJob`) faz malha, qualidade e cena numa thread, com a etapa e
a porcentagem; o `QualityController` guarda a qualidade da malha mostrada e
os limites (`QSettings`), e o painel `Mesh Quality` tem o histograma. O
`bench_quality` mede 1 milhão de `Quad4` e de `Tet4`.

**Malha por varredura (feature 026, ADR 0025):** o `geom` reconhece as
formas de varrer um sólido (`solidSweeps`, só ele com o OpenCASCADE) ou uma
região com varredura (`regionSweep`) e as entrega como `SweepShape`: uma
seção plana, uma translação ou rotação e a face do sólido de cada parede. O
`meshSweeps` (`sweep_mesher.hpp`) trabalha em etapas:

1. **plano** (`detail/sweep_plan`): acha as faces comuns inteiras, escolhe o
   modo de cada item e propaga divisões, graduação e seções entre os ligados;
2. **seções:** a malha livre (022), a estruturada (021), a cópia da de um
   vizinho ou a grade da parede em que a ponta encosta;
3. **camadas:** `Hex8` e `Wedge6`, com `Pyramid5` e `Tet4` no eixo de uma
   revolução, e a união dos nós só nas faces em contato;
4. **conferência** (`detail/sweep_check`): interseções e contatos parciais,
   com cada item como volume exato (`detail/sweep_volume`).

O `meshDrawing` junta o resultado às barras e às regiões 2D, sem ligar os
nós. O mapa da malha guarda os elementos de cada face geométrica
(`LineMeshMap::solidFaces`), por onde o `setup` resolve as atribuições. O
`bench_sweep` mede um bloco de 1 milhão de `Hex8` e 1000 blocos ligados.

**Superfícies e malha de superfície (feature 027, ADR 0026):** a
`SurfaceEntity` é uma casca aberta guardada na mesma `SolidShape` dos sólidos
(raiz sólido ou casca; `bodyOf` dá a forma dos dois ao `render`). O `geom`
entrega ao `mesher` a topologia sem OpenCASCADE (`shellTopology`,
`face_geometry.hpp`): por face uma `FaceSurface` (ponto com derivadas e
projeção) e os laços de usos de arestas com a curva no espaço paramétrico
(`FaceCurve2d`); por aresta a `Curve` 3D ou o polo. O `meshSurfaces`
(`surface_mesher.hpp`):

1. **arestas** (`detail/surface_edges`): um registro global das arestas de
   todas as superfícies e peles e das cadeias fixas (barras, arestas de faces
   varridas); partes comuns cortadas e casadas por union-find; cada trecho
   dividido uma vez por ∫ds/h (pares no `Quad`);
2. **faces** (`detail/surface_face`), em paralelo: a borda levada a uv pelas
   curvas 2D, costuras como o mesmo nó e polos como um nó só; uv escalado por
   √E e √G médios; a CDT da 022 com a **métrica** (primeira forma fundamental)
   no refinamento (`RefineOptions::metric`); flips e refinamento pelo ângulo
   em 3D; `Quad4` e suavização com a qualidade em 3D; estruturada pela
   transfinita em uv;
3. **ligações**: barras como restrições congeladas; faces iguais a faces de
   sólidos varridos usam as faces de elemento deles; `surfaceContacts`
   (OpenCASCADE, no `geom`) dá os avisos de cruzamento e contato parcial.

O `meshDrawing` roda as superfícies depois das varreduras (etapa
`MeshStage::Surfaces`), com um grupo `entity <id>` de dimensão 2 por item e os
mapas `LineMeshMap::surfaceFaces` e, desde a 035, `surfaceEdges` (os nós de cada
borda, em ordem). O `setup` deixa inativos os elementos sem casca
(`IssueKind::IgnoredSurfaces`); as bordas são alvos do desenho
(`SurfaceEdgeTarget`), perdidos quando uma edição as renumera. O `bench_surface` mede uma
face de 1 milhão de `Tri3` e de `Quad4` e 1000 faces ligadas.

**Tetraedros (feature 037, ADR 0035):** um sólido do tipo `Tetrahedra`, ou que
nenhuma varredura faz, tem a pele malhada pelo mesmo `meshSurfaces`
(`SurfaceItem::volume`, sempre `Tri3`; as faces iguais entre itens são malhadas
uma vez, e as de sólidos varridos trazem os elementos deles). O
`detail::fillSolids` entrega cada pele ao `meshTetrahedra` (`tetra_mesher.hpp`),
um sólido por thread:

1. **Delaunay** dos nós da pele (`detail/tetra_complex`), com `orient3d` e
   `insphere` exatos;
2. **recuperação** das arestas e faces da pele (`detail/tetra_recovery`) por trocas
   e pontos de Steiner, depois tirados da pele, que fica como veio;
3. **interior** pelas faces orientadas, e uma `Pyramid5` em cada `Quad4`;
4. **refinamento e melhora** (`detail/tetra_refine`): circuncentros pelo tamanho
   local, retirada de arestas, trocas 2-3 e movimento dos nós internos.

Uma pele que se cruza é refeita com metade do tamanho, até duas vezes; depois o
sólido fica de fora (`SkinCrosses`). Os elementos levam
`ElementOrigin::segment` = `kTetrahedraSegment` (−1), por onde a curvatura (029)
usa as faces da pele. A etapa é `MeshStage::Tetrahedra`; o relatório,
`SweepReport::tetrahedra`. Projeto versão 18.

**Elementos quadráticos (feature 028, ADR 0027):** o `PlaneElement` e o
`SolidElement` mandam os tipos quadráticos (`Tri6`, `Quad8`, `Quad9`,
`Tet10`, `Hex20`, `Hex27`, `Wedge15`, `Wedge18`, `Pyramid13`) ao caminho
isoparamétrico genérico `detail/quadratic_continuum`, com as regras de
`element_integration.hpp` (completa por padrão, o `Tet10` com 14 pontos;
reduzida nos quadriláteros, hexaedros e prismas) e as bordas `Line3` e faces
`Tri6`/`Quad8`/`Quad9` consistentes. As tensões são calculadas nos pontos de
Barlow (`recoveryRule`) e levadas a todos os nós por um campo linear. Os
resultados por elemento ficam em `ElementTensors` (offsets por elemento,
valores por nó do elemento), no lugar dos arrays fixos de cantos. O
`meshDrawing`, com `MeshSettings::order` Quadrática, termina com
`detail/order_elevator` (etapa `MeshStage::Elevation`): um nó no meio de cada
aresta única da malha já unida, com o mapa (bordas por região) estendido; a
`MeshBuilder` ganhou um caminho em bloco para isso. O `render` subdivide as
faces e bordas quadráticas (`detail/quadratic_faces`, nível 4 até 250 mil
faces, 2 acima) e corta os elementos em subelementos lineares no plano de
corte. Projeto versão 12.

**Malha quadrática sobre a geometria (feature 029, ADR 0028):** depois da
elevação, a etapa `MeshStage::Curving` (`detail/curving_fix::curveToGeometry`)
move os nós de ordem alta para a geometria do desenho: `detail/geometry_lookup`
reúne as curvas das bordas das regiões, as faces e arestas das cascas
(`shellTopology`) e as cartas das varreduras (`sweepChart`, a inversa de
`sweepPoint`; `ElementOrigin::segment` diz a varredura de cada elemento);
`detail/curved_placement` dá o alvo de cada nó (meio por comprimento de arco
nas curvas, (u, v) médio nas faces, `sweepPoint` ao longo da varredura).
Depois, suavização de Jacobi dos nós internos numa faixa de duas camadas,
verificação do jacobiano escalado (≥ 0,2), busca local nos nós sem alvo e,
por fim, volta à corda, com o relatório dos itens. A família Lagrange
(`MeshSettings::family`) dá `Quad9`, `Hex27`, `Wedge18` e a `Pyramid14`
(`Pyramid13` menos uma bolha racional da base), com nós de face partilhados.
O `render` escolhe o nível de cada face (1 a 8) pela flecha dos nós de meio
(`detail/adaptive_levels`), com orçamento de 3 milhões de triângulos que
rebaixa primeiro as faces menos curvas; cada aresta fica no menor nível das
suas faces, e a face mais fina encaixa o contorno na poligonal dela, sem
frestas. Projeto versão 13.

Erros: `std::expected`-like (`tl::expected` enquanto C++23 não for o piso) para
falhas esperadas (arquivo inválido, modelo singular); exceções apenas para bugs.

## 3c. Documento do modelo (`setup`)

**Já implementado (feature 010, ADR 0010):** o `setup` (`fem::setup`, sem
Qt) guarda o que o usuário prepara sobre o desenho e a malha, e monta dele o
`core::Model` de um caso ou de uma combinação.

- **`Document`**: tipo valor com os itens em ordem de id. Os itens são os
  próprios tipos do `core` mais os alvos:
  - materiais, com norma, classe e propriedades informativas;
  - seções;
  - atribuições de barra;
  - ligações, excentricidades, base elástica e pontas de empenamento;
  - apoios por GDL;
  - casos de carga, com norma e categoria da ação;
  - cargas;
  - combinações.
- **Alvos (`Targets`)**: entidades do desenho pelo id estável, grupos da
  malha por nome e dimensão, ou elementos e nós escolhidos numa geração da
  malha pelos ids externos.
- **Edições** (`editing.hpp`): cada operação devolve um `DocumentEdit`
  (removidos, acrescentados, unidades e caso ativo antes e depois) ou uma
  recusa (`InUse`, `DuplicateName`, `NotFound`, `NoTargets`, `Unsupported`).
  O `app` embrulha cada edição num `QUndoCommand` na pilha de desfazer do
  desenho.
- **Unidades** (`units.hpp`): cinco sistemas coerentes; cada grandeza é um
  conjunto de expoentes de força, comprimento, tempo e temperatura. A troca
  de sistema converte o documento inteiro numa edição. O desenho não é
  convertido.
- **Tabelas por norma** (`library.hpp`, `actions.hpp`): a biblioteca de
  materiais e as categorias de ação com os ψ. Uma norma, um material ou uma
  categoria nova é uma linha a mais.
- **Montagem** (`build.hpp`): `buildModel` lê o mapa do `MESH` (entidade →
  elementos e nós) uma vez e emite os alvos por ids. Uma combinação vira a
  soma ponderada das ações. Os problemas voltam como `BuildIssue` com o
  item. `checkModel` acrescenta os do `core::validate`.

**Feature 011 (execução da análise):**

- **Opções** (`analysis_settings.hpp`): o tipo (linear, segunda ordem,
  flambagem), a tolerância, as iterações e os modos ficam no `Document`.
  Mudá-las é uma edição desfeita como as outras.
- **Revisões que voltam**: `Document` e `Drawing` dão uma revisão nova a
  cada edição, e o desfazer devolve a revisão de antes. Um resultado guarda
  o `AnalysedState`, com as revisões do documento e do desenho e a geração
  da malha. Ele está atual enquanto esse estado é o de agora, sem
  comparar conteúdo. Desfazer até o estado analisado o torna atual de novo.
- **`runCase`** (`analysis.hpp`): monta o modelo do caso ou da combinação
  e confere. Com algum erro, recusa e devolve os problemas. Senão, roda a
  análise das opções com o `RunControl`. O `AnalysisResult` traz o
  resultado do `core`, a malha, os avisos e os nós apoiados.
- **`ResultSet`**: um resultado por caso ou combinação, em ordem de id.
  Uma falha mantém o resultado anterior, que fica desatualizado. Cada
  resultado fica num `shared_ptr` (`share`): a exibição da 012 o usa sem
  copiá-lo, e ele continua vivo para ela quando uma nova análise o
  substitui.
- **`summarize`**: os extremos de deslocamento, rotação e esforços, com os
  ids externos, as somas das reações e das cargas, as iterações e os
  fatores de flambagem.

**Já implementado (feature 017):** `followEntities` (`follow_entities.hpp`)
recebe as derivações de uma edição do desenho e devolve a `DocumentEdit`
dos alvos e um relatório. Uma peça entra no fim dos alvos de cada item que
tem a entidade dividida; as entidades absorvidas pelo JOIN saem de todos os
alvos (e vão para `lostAssignments` quando tinham itens diferentes dos da
que fica); a entidade de uma concordância ou de um chanfro entra nos itens
que têm as duas. Ligações, excentricidades e pontas de empenamento da
entidade dividida vão para `endDetails`, para o aviso.

## 4. Renderização (`render`)

- **`Viewport`** (`QRhiWidget`) — dono do `QRhi`, do laço de render e dos eventos de entrada.
- **`Camera`** — órbita/pan/zoom (arcball), projeção perspectiva e ortográfica.
- **`MeshScene`** — montada fora da thread da interface a partir de `core::Mesh`
  e de `core::extractSurface`: triângulos, segmentos e pontos em `float`
  relativos ao centro da malha, faixas por dimensão e cores por dimensão ou
  grupo; `MeshGpu` envia-a à GPU (feature 004).
- **Passes**: faces sombreadas → arestas (wireframe sem z-fighting) →
  realce de seleção → sobreposições (eixos, legenda).
- **Símbolos** (feature 010, `SymbolLayer`): apoios (engaste, articulação,
  rolete, genérico), forças, momentos, cargas distribuídas e eixos locais.
  Cada glifo é um molde de linhas de tamanho unitário, e cada símbolo é uma
  instância dele (posição, base, tamanho em pixels). O vertex shader escala o
  molde pelo `w` do clip para manter o tamanho na tela. Há um draw por molde,
  por cima do modelo. O `Viewport` recebe o `SymbolSet` por `setSymbols`.
- **Resultados** (feito na 012):
  - **Cena.** A `ResultScene` guarda as amostras do `core` em float, a
    partir do centro das barras, com um segmento entre amostras
    consecutivas de cada barra. Os dois lados de uma carga não geram
    segmento. São 60 bytes por segmento na GPU.
  - **Desenho.** A `ResultLayer` desenha os segmentos como quads de tela
    (3 px), com posição + escala × deslocamento no vertex shader. A cor sai
    do valor de cada ponta e da faixa, contínua ou em faixas, por uma
    textura 256×1 da escala azul→vermelho. A forma original vem embaixo,
    fina e neutra, e os nós selecionados por cima.
  - **O que é reenviado.** A escala, a faixa, as faixas e a animação são
    uniformes. Trocar a grandeza reenvia só os valores.
  - **No viewport.** O resultado é desenhado no lugar da malha. O clique
    vai para `pickResult`, sobre a forma desenhada, e os textos (legenda,
    cabeçalho, rótulos de consulta, extremos e reações) são pintados com
    `QPainter` pela `ResultOverlay`, depois de cada quadro.
- **Seleção (picking)**: calculada na CPU pela `MeshPicker` — raio contra os
  triângulos visíveis no clique, projeção dos vértices em janela e cruzamento
  (ADR 0003, feature 004). Itens selecionáveis, combináveis: elementos, faces e
  arestas da casca externa dos sólidos e nós.
- **Geometria**: curvas e superfícies de `geom` tesseladas para exibição e seleção.
- **Barras e cascas**: linhas com opção de seção extrudada; cascas com espessura
  opcional; diagramas de esforços como geometria gerada sobre os elementos.
- **Elementos quadráticos**: faces subdivididas na geração dos buffers para
  mostrar a curvatura, num nível por face conforme a flecha (029).
- **Animação**: modos e passos de tempo interpolados no vertex shader. Na
  012, a escala de cada quadro é `animatedScale` (de 0 a f num caso
  estático, de −f a +f num modo), e o viewport pede um quadro novo a cada
  vsync enquanto toca.
- **Diagramas de esforços** (feito na 013):
  - **Cena.** A `DiagramScene` guarda dois vértices por amostra, um no
    eixo e outro na ponta da ordenada (a direção de `diagramAxis`). As
    faixas entre amostras viram triângulos, e as pontas, o contorno.
  - **Desenho.** A `DiagramLayer` desenha o diagrama sobre a forma
    original: preenchimento translúcido, uma cor para os valores positivos
    e outra para os negativos, e o contorno contínuo. A escala das
    ordenadas é uniforme; a automática leva o maior valor a 8% do tamanho
    da estrutura (`diagramAutoScale`).
  - **Rótulos.** São `ResultLabel` de tipo `Diagram`, depois das reações na
    prioridade, com a ordenada escalada pelo fator do diagrama. Cada um
    leva as pontas da sua barra, e `placeLabels` o tira quando a barra tem
    menos de 40 px na tela.
- **Seções extrudadas** (feito na 013):
  - **Cena.** A `SectionScene` extruda o contorno de cada barra, nos eixos
    principais, ao longo das amostras, com tampas nas pontas. Acima de
    4·10⁶ triângulos, os contornos são simplificados; se ainda não couber,
    a cena fica vazia e as barras viram linhas (`SectionDetail`).
  - **Desenho.** A `SectionLayer` ilumina as faces dos dois lados, como as
    da malha, e move cada vértice pela deformada (deslocamento e rotação)
    no vertex shader. A cor sai do valor por vértice, pela escala da 012,
    ou é neutra no modelo. Ocultar as seções guarda os buffers na GPU.
- **Cotas** (feature 018): o `DrawingGpu` desenha as linhas de uma cota
  com as retas e as setas num pipeline de triângulos, na cor da entidade e
  da seleção. O `DrawingPicker` escolhe uma cota pelas linhas e pela caixa
  do texto. `Camera::standardView()` diz a vista padrão em que a câmera
  está (nenhuma depois de uma órbita), o plano das cotas novas.
- **UCS e regiões** (feature 019): a `Camera` ganha a torção (rotação em
  torno da direção de vista), zerada pela órbita e pelas vistas padrão;
  `setPlanView` olha o −Z de um UCS com o +X para a direita e enquadra uma
  caixa, e `planePoint` leva o raio do cursor a um plano de trabalho. O
  `DrawingGpu` triangula cada região uma vez por revisão (`fillOf`, à
  flecha da tela) e desenha o preenchimento num pipeline próprio
  (`region_fill`: alfa 0,25, sem escrita de profundidade, com
  `depthBias`), depois das linhas, para que as linhas no plano da região
  fiquem visíveis; as bordas vão como curvas. O ícone do UCS (X, Y e Z
  com as letras em traços, 60 px) fica na origem do UCS quando ela cabe
  na tela, senão no canto inferior direito, com um "W" no World. O
  `DrawingPicker` escolhe uma região pelas bordas ou pelo interior (o raio
  do clique no plano dela), e o cruzamento também pelo centro do
  retângulo dentro dela.
- **Sólidos** (feature 019b): o `DrawingGpu` junta as malhas dos sólidos
  (`FaceBatch`, uma vez por revisão) num pipeline de faces sombreadas com
  profundidade, na cor da entidade; as arestas e as isolinhas
  (`drawnSegments`) vão como curvas, por nível de detalhe, nos dois
  estilos (Shaded with Edges e Wireframe, este sem as faces). A geometria
  é refeita quando o estilo ou o número de isolinhas muda. O
  `DrawingPicker` escolhe um sólido pela face mais próxima sob o raio (só
  no Shaded with Edges) ou pelas arestas e isolinhas, e pela janela e pelo cruzamento pelos
  segmentos e pelos triângulos.
- Backends: Windows → D3D11 (D3D12 opcional); macOS → Metal; Linux → Vulkan,
  com fallback OpenGL. Sobreposição por variável de ambiente `FEM_RHI_BACKEND`.

## 5. Aplicação (`app`)

- **`MainWindow`** com docks: árvore do modelo, propriedades, console.
- **Documento/Comando**: toda edição do `Model` é um `QUndoCommand` (REQ-G-06).
  Para o desenho (feature 005), cada comando concluído vira um `QUndoCommand`
  que embrulha o `geom::DrawingEdit`, testado sem Qt em `geom`.
- **`CommandLineWidget`**: linha de comando estilo CAD com histórico e
  autocompletar; encaminha texto ao `geom::CommandParser`.
- **`DraftingController`**: liga eventos de mouse do viewport ao comando ativo e
  ao `PointResolver` (o `SnapEngine` desta seção); desenha pré-visualização
  elástica e marcadores de snap (grips na feature 017). O `Viewport` tem o modo
  "pedir ponto" e o alvo da seleção (desenho ou malha).
- **Barra de status** com alternadores (SNAP, GRID, ORTHO, POLAR, DYN).
- **Modelo (feature 010)**:
  - O `ModelController` guarda o `setup::Document` e a malha corrente
    (com a geração e o mapa do `MESH`). Cada edição vai para a pilha de
    desfazer compartilhada com o desenho. Os símbolos são refeitos uma vez
    por volta do laço de eventos, depois de cada mudança.
  - A árvore do modelo (`ModelTree`, um `QAbstractItemModel`) agrupa os
    itens:
    - unidades, materiais, seções, barras, detalhes e apoios;
    - casos, com o ativo em negrito;
    - combinações e malha.
  - O estado dos alvos aparece em cada item. Selecionar um item realça os
    alvos dele no viewport.
  - O painel de propriedades monta o formulário a partir de descritores de
    campo (`fields.hpp`, sem widgets): cada edição é um `changeItem`. As
    seções mostram as propriedades do `core`, o desenho da seção e o editor
    de paredes finas.
  - Os diálogos do menu Model (material, seção, barras, detalhes, apoios,
    cargas, casos e combinações) usam os mesmos campos.
  - O dock da conferência lista os problemas da montagem e os do
    `core::validate` com a gravidade e o item. Um clique seleciona o item ou
    realça os elementos e nós citados.
- **Análise (feature 011)**:
  - O `AnalysisJob` roda os casos pedidos, um a um, numa `QThread`, sobre
    cópias do documento e do desenho feitas ao iniciar. Edições feitas
    durante a análise não a atingem. Os resultados voltam por sinal
    enfileirado (`caseFinished`, depois `finished`). O progresso fica em
    atômicos lidos por um temporizador de 100 ms da interface, e o cancelamento liga a
    bandeira do `RunControl`. Só há uma análise por vez.
  - O `ModelController` guarda o `ResultSet` e emite `resultsChanged`. O
    resultado de um item apagado sai com ele.
  - O menu Analysis tem Settings, Run analysis (F5), Run all, Cancel e
    Show Results. A barra de status mostra o progresso e um botão de
    cancelar. O Esc cancela antes de chegar ao comando do desenho. O
    console recebe o resumo de cada caso; recusas e falhas vão também ao
    dock da conferência, com os nós e elementos citados realçados.
  - A árvore mostra em cada caso e combinação o tipo do resultado e se está
    atual ("linear · current", "buckling · out of date").
  - O dock Results usa um `ResultsModel` virtual (`QAbstractTableModel`),
    que lê o resultado ao desenhar cada célula. As tabelas são
    deslocamentos, reações dos nós apoiados, esforços nas duas pontas das
    barras e os modos de flambagem, com as unidades do documento.
    Selecionar linhas realça os nós ou elementos no viewport.
- **Exibição de resultados (feature 012)**:
  - **`ResultView`.** Segue o resultado escolhido no dock Results (o caso
    ou a combinação e o modo). Prepara a amostragem, a cena e os valores
    numa `QThread`, sobre o resultado compartilhado; o trabalho de um
    pedido antigo é descartado. Ao viewport, passa só o que mudou, por uma
    interface pequena (`ResultSink`).
  - **Textos.** `annotationsFor` monta a legenda, o cabeçalho (caso,
    escala, modo e fator, aviso de desatualizado) e os rótulos, nas
    unidades do documento. O dock e o viewport usam o mesmo formato dos
    números (`formatResult`).
  - **Símbolos.** O `ModelController` guarda os símbolos do modelo prontos.
    Com a exibição ligada, `withResults` tira as cargas e põe as reações
    sobre eles, sem refazê-los.
  - **Interface.** O dock Results tem uma barra de opções: mostrar no
    viewport, a grandeza, a escala, deformada e original, faixas, faixa
    fixada, reações, extremos e animação. O menu View tem Show Results in
    Viewport.
- **Diagramas e seções (feature 013)**:
  - **No `ResultView`.** O trabalho da thread é feito de partes somadas
    enquanto uma roda: os valores, o diagrama, as seções ou tudo. As
    amostras só têm os eixos quando há diagrama ou seções. O diagrama vem
    com seus extremos e rótulos, feitos na thread (são centenas de
    milhares num pórtico grande). As seções do resultado usam os contornos
    do modelo atual, montado numa cópia, e só aparecem quando a malha do
    resultado é a do modelo.
  - **O que cada troca refaz.** O fator e os rótulos do diagrama não
    refazem nada; outro esforço refaz só o diagrama; outra grandeza, só os
    valores das linhas e das seções.
  - **`ModelSectionView`.** Sem resultado na tela, monta a seção extrudada
    do modelo (o `setup::buildModel` do caso ativo, `geometryOf`, a
    amostragem com eixos) numa `QThread`, depois de cada mudança do modelo.
    Com um resultado na tela, não envia nada, e devolve as seções do
    modelo quando ele sai. Os contornos de cada barra saem de
    `barOutlines`, comum aos dois.
  - **Interface.** A barra de opções do dock Results tem o diagrama (None,
    N, Vy, Vz, T, My, Mz), a escala dele (Auto ou User) e Values,
    desabilitados na flambagem. O menu View tem Show Sections, e a barra
    de status avisa quando as seções viram linhas.
- **Arquivos de projeto (feature 014)**:
  - **`ProjectJob`.** Abre, salva, grava a cópia de recuperação e exporta
    o VTU numa `QThread`, um trabalho por vez, com o resultado por sinal
    enfileirado e a mensagem do erro pronta (`projectErrorMessage`).
    - Ao salvar, o `ModelController::snapshot` tira o retrato na thread
      da interface: copia o desenho e o documento e compartilha as malhas
      e os resultados (`shared_ptr<const>`).
    - Ao abrir, a leitura e a cena da malha são feitas no worker. Na
      thread da interface, o `DraftingController` e o `ModelController`
      restauram o projeto (`restore`), e a vista volta (`view_state`).
      Um resultado que só o projeto aberto segura é assumido sem cópia.
    - Enquanto um projeto abre ou salva, a janela bloqueia as edições
      (o viewport, os docks e as ações, menos Exit). A cópia de
      recuperação e a exportação não bloqueiam; um Open ou Save pedido
      nesse tempo roda depois delas, e fechar espera.
  - **`ProjectSession`.** O caminho, o formato e as alterações não
    salvas: o ponto limpo do `QUndoStack` mais um marcador para o que não
    passa pela pilha (malha nova, resultado novo, opções de exibição). O
    título mostra o nome e o `[*]`.
  - **`RecentFiles`.** Os 10 últimos projetos, em `QSettings`.
  - **`Recovery`.** Com alterações, a cada N minutos (File ▸ Autosave), uma
    cópia binária em `AppDataLocation/recovery`, com um arquivo ao lado (o
    original e a data) e uma `QLockFile` da sessão. Ela é apagada ao
    salvar, ao trocar de projeto e ao fechar normalmente. No início, as
    cópias com a trava livre são oferecidas.
  - **Menu File.** New, Open, Save, Save As (o filtro escolhe o formato),
    Recent Files, Autosave, Import Mesh, Export VTU e Exit. As perguntas
    (salvar, onde, recuperar) passam pela interface `ProjectPrompts`, que
    os testes respondem. A linha de comando e o arrastar abrem `.femapp` e
    `.femapp.json`.
- **Entidades do desenho (feature 016)**:
  - **Comandos.** O menu Draw ganha Circle, Arc, Ellipse, Rectangle,
    Polygon, Spline e Layers; os pedidos e as opções vêm de `geom` como
    IDs e são traduzidos no `DraftingController`. O menu Tools tem os sete
    modos de snap (Object Snap Modes), Polar Tracking (F10) e Dynamic Input
    (F12); o diálogo Drafting Settings ganha os modos e o incremento polar.
  - **Tela.** O `DrawingGpu` separa as retas (um buffer por revisão) das
    curvas (um segundo buffer, aproximadas com o nível de detalhe da vista:
    a flecha cai pela metade a cada nível, então só um zoom por um fator 2
    refaz o buffer). Cada linha leva a cor da entidade ou da camada; as
    camadas bloqueadas saem esmaecidas e as invisíveis ficam de fora. A
    seleção (`DrawingPicker`) ignora as duas, e os snaps, as invisíveis. O `SelectionOverlay`
    pinta os marcadores novos (centro, perpendicular, tangente, mais
    próximo), a linha polar e as caixas da entrada dinâmica.
  - **Painel de camadas.** O dock `LayerPanel` mostra o `LayerModel`
    (`QAbstractTableModel`): atual, nome, visível, bloqueada e cor, com New,
    Delete e Set Current. Cada mudança é um `DrawingEdit` na pilha de
    desfazer compartilhada; uma recusa (nome repetido, camada com
    entidades, a camada "0" ou a atual) vai para a barra de status e o
    console. O comando LAYER mostra e foca o dock.
  - **Propriedades.** Com entidades selecionadas e nenhum item do modelo, o
    `PropertyPanel` mostra o tipo, a camada e a cor (editáveis, viram
    `assignLayer` e `assignColor`) e os dados da forma e o comprimento,
    somente leitura. Com várias entidades, os campos que diferem ficam
    vazios.
  - **Entrada dinâmica.** Com DYN ligado e o foco no viewport, o
    `DraftingController` manda as teclas à `geom::DynamicInput`: Enter
    aceita e manda a linha à sessão (e ao histórico da linha de comando),
    Tab trava a caixa, e Esc limpa as caixas e depois cancela.
  - **Os outros usuários.** Abrir um projeto restaura as camadas e a atual.
    A seção desenhada (010) aproxima os arcos das polilinhas com flecha de
    1e-5 × a diagonal. O relatório do `MESH` lista as curvas fechadas que
    ganharam elementos.
- **Edição do desenho (feature 017)**:
  - **Comandos.** O menu Modify ganha Rotate, Mirror, Scale, Offset, Trim,
    Extend, Fillet, Chamfer, Array (Rectangular e Polar), Explode e Join;
    os textos novos dos pedidos, das opções e das mensagens são traduzidos
    no `DraftingController`.
  - **Pick.** O modo do viewport segue o `InputKind` da sessão: `Pick` usa
    o `MouseMode::PickEntity`, e o viewport emite `entityPicked(id, raio)`
    com a entidade do `DrawingPicker`; a cerca recebe o raio do clique
    (`rayAt`).
  - **Grips.** Os marcadores da seleção são os grips; sem comando, um
    clique num grip de uma entidade editável emite `gripClicked`, o
    controlador inicia o `GripCommand` e o grip quente sai em vermelho. A
    seleção continua depois da edição.
  - **Passo composto.** Um comando com linhagem vira um `QUndoCommand` pai
    com dois filhos: o `DrawingUndoCommand` (já aplicado) e, quando os
    alvos mudam, o `DocumentUndoCommand` do `ModelController::followEntities`.
    Desfazer volta o documento e depois o desenho. Os avisos (JOIN que tira
    atribuições, peças com detalhes de ponta) vão para o histórico com os
    IDs.
- **Cotas e medições (feature 018)**:
  - **Comandos.** O menu Dimension (Linear, Aligned, Angular, Radius,
    Diameter, Reassociate, Disassociate e Dimension Style) e Tools ▸
    Inquiry (Distance, Radius, Angle e Area). O `DraftingController`
    escreve as medições com as casas do estilo atual e a unidade de
    comprimento do modelo, passa à sessão a âncora do ponto de snap e o
    plano da vista padrão.
  - **Estilos.** O dock `DimStylePanel` (`DimStyleModel`, como o das
    camadas), aberto pelo DIMSTYLE: New, Delete, Set Current e os valores
    editáveis; as recusas vão à barra de status e ao console.
  - **Propriedades.** Para cotas: tipo, medida, estilo e texto editáveis,
    camada, cor e a associação de cada origem. As atribuições do modelo
    deixam as cotas da seleção de fora.
- **UCS e regiões (feature 019)**:
  - **Cursor e PLAN.** O `DraftingController` passa à sessão a
    orientação da vista e usa `Camera::planePoint` com o plano de trabalho
    dela; a barra de status mostra o cursor no UCS atual. O pedido de PLAN
    vira `setPlanView` com a caixa do desenho, e a torção vai no JSON de
    vista (`"twist"`, 0 quando falta).
  - **Painel de UCS.** O dock `UcsPanel` (`UcsModel`, como o das camadas):
    World, os UCS com nome e "Unnamed" quando o atual não é nenhum deles,
    o atual em negrito; o nome é editável, Set Current passa pelo comando
    UCS (para o Previous) e Delete se desfaz; as recusas vão à barra de
    status e ao console.
  - **Menus.** Tools ▸ UCS (World, Origin, 3 Point, Object, View,
    Previous, Named UCS...), View ▸ Plan View (Current UCS, World), Draw ▸
    Region, Modify ▸ Region Booleans (Union, Subtract, Intersect) e Tools
    ▸ Inquiry ▸ Region/Mass Properties.
  - **Modelo e propriedades.** As regiões ficam fora das atribuições e da
    malha, com aviso; o REGION mantém as origens com atribuição
    (`ModelController::hasAssignment`). As propriedades de uma região
    mostram área, perímetro, furos e centroide no UCS, com camada e cor
    editáveis.
- **Sólidos (feature 019b)**:
  - **Menus.** Draw ▸ Solids (Box, Cylinder, Cone, Sphere, Wedge, Torus,
    Extrude, Revolve), Modify ▸ Solid Editing (Slice, Fillet Edges,
    Chamfer Edges), Modify ▸ Booleans (o Region Booleans da 019, para
    regiões e sólidos) e View ▸ Visual Style (Shaded with Edges, Wireframe,
    Isolines..., que roda o ISOLINES).
  - **Configurações.** O `DraftingController` avisa
    (`solidSettingsChanged`) quando o `SolidSettings` muda fora do
    desfazer; a janela marca o projeto como mudado e o menu do estilo
    acompanha. Abrir um projeto restaura o desenho inteiro, com os UCS, a
    opção do REGION e o `SolidSettings`.
  - **Realce.** As arestas escolhidas pelo FILLETEDGE e pelo CHAMFEREDGE
    (`pickedEdges`) vão para a prévia, na cor dela.
  - **Modelo e propriedades.** Os sólidos ficam fora das atribuições e da
    malha, com aviso (`solidsIgnored`). As propriedades de um sólido
    mostram volume, área da superfície, faces e centroide no UCS, só para
    leitura, com camada e cor editáveis.
- **`MeshRunner`** (023): mesma mecânica do `AnalysisJob`, para os geradores de malha: malha, qualidade e cena numa thread, com a etapa e a porcentagem na barra de status e o Cancel.
- Internacionalização com `tr()` + arquivos `.ts`.

## 6. Arquivos (`io`)

- `readGmsh` — `.msh` 4.1 ASCII e binário (parser próprio, sem SDK do Gmsh): nós,
  elementos dos tipos suportados e grupos físicos (feature 003).
- **Arquivo de projeto** (feature 014; ADR 0012 e 0013) — `fem::io::Project`
  é o retrato do programa: o desenho, o documento, as malhas (a atual e as
  dos resultados, cada uma uma vez), os resultados com a marca de
  atualizados e a vista (um objeto JSON do `app`).
  - **A árvore.** O codec converte o projeto numa árvore `nlohmann::json`,
    campo a campo, com os arrays grandes como nós binários (little-endian,
    o tipo no `subtype`). A versão do formato (`kProjectFormatVersion`)
    vai no arquivo; uma versão antiga passa pelas migrações ao abrir, e
    uma mais nova é recusada.
  - **Versão 2** (feature 016): as curvas (círculo, arco, elipse, spline e
    a polilinha com arcos), as camadas com a atual, e a camada e a cor de
    cada entidade. A migração da versão 1 põe tudo na camada "0".
  - **Versão 3** (feature 018): as cotas (sem a geometria derivada, refeita
    ao abrir) com as âncoras, os estilos de cota e o atual. A migração da
    versão 2 põe só o "Standard".
  - **Versão 4** (feature 019): as regiões (a normal e os laços, cada
    aresta com o sentido e a forma escrita como a entidade), os UCS (o
    atual e os com nome) e a opção de manter as origens do REGION. A
    migração da versão 3 põe o World e a lista vazia.
  - **Versão 5** (feature 019b): os sólidos, cada um pelas tabelas do
    registro próprio (blocos no binário, arrays no texto), e o
    `drawing.solids` com o estilo visual, o raio e as distâncias das
    arestas e o número de isolinhas. A migração da versão 4 não põe
    sólidos e as configurações padrão.
  - **Versão 8** (feature 024): as atribuições 2D, as molas, as cargas de
    borda e a deformação inicial plana; os alvos por borda de região
    (`regionEdges`); as bordas do mapa da malha (`borders`, blocos por nó);
    no resultado estático, as tensões dos elementos 2D, o grupo de cada
    elemento, o estado e as forças nas molas, gravados só quando existem.
    A migração da versão 7 não muda nada (os campos novos têm padrão). O
    `.vtu` leva as tensões por célula (no centroide) e a média nos nós.
  - **Versão 9** (feature 025): as atribuições 3D, as cargas e molas de
    face e a deformação inicial de sólido; os alvos por face de elemento
    (`faces`, pares elemento e face); o solver, a tolerância e o máximo de
    iterações nas configurações; no resultado estático, as tensões dos
    elementos 3D, o grupo de cada elemento e o relatório do solver, gravados
    só quando existem. A migração da versão 8 não muda nada. O `.vtu` leva
    as seis componentes e von Mises por célula e a média nos nós.
  - **Versão 10** (feature 026): as opções de malha dos sólidos, a varredura
    das regiões, os alvos por face de sólido (`solidFaces`, pares sólido e
    face; −1 é uma face perdida numa edição) e, no mapa da malha, os
    elementos de cada face e os sólidos deixados de fora. A migração da
    versão 9 não muda nada. O `.vtu` leva um grupo de superfície por face
    com atribuição.
  - **Dois formatos da mesma árvore**, reconhecidos pelo conteúdo
    (`projectFormatOf`), não pela extensão:
    - **binário** (`.femapp`, o padrão): assinatura `89 FEMAPP 1A`,
      cabeçalho com versões, a árvore compacta e os arrays em blocos
      contíguos alinhados a 8 bytes, cada parte com CRC32;
    - **texto** (`.femapp.json`): JSON indentado, escrito em fluxo, com os
      arrays como números.
  - **Em partes (038, projeto versão 19).** No binário, os blobs de 1 MB ou mais
    vão, enquanto a árvore é montada, para um arquivo ao lado (`BlobSpill`); o
    `.tmp` é escrito em pedaços, com os CRC no caminho e o cabeçalho por último.
    O layout não muda. O texto segue montado na memória.
  - **Gravação e leitura.** `saveProject` grava num `.tmp` e só então
    substitui o arquivo. `loadProject` confere a integridade e a
    consistência e devolve o erro com o tipo e o ponto da árvore
    (`ProjectError`). Os dois formatos dão o mesmo projeto, e converter de
    um ao outro e de volta dá o mesmo arquivo.
- **Troca de arquivos de CAD** (feature 020; ADR 0019). O resultado comum
  fica em `geom` (`cad_exchange.hpp`): `CadImport` (camadas, entidades e
  `CadReport`), os erros (`CadReadError`, `CadWriteError`) e o
  `CadProgress` (o progresso e o `stop_token`). O `importEdit` faz dele um
  `DrawingEdit` (camadas casadas pelo nome sem caixa), e o `exportedEntities` escolhe o que sai (tudo ou a
  seleção).
  - **STEP e IGES** ficam em `geom` (`detail/occt_exchange.cpp`), pelo XCAF
    do OCCT (toolkits TKDE, TKXSBase, TKDESTEP, TKDEIGES, TKXCAF, TKLCAF,
    TKCAF, TKCDF, TKVCAF, TKV3d, TKService): o percurso das montagens com
    as localizações, o reparo (`ShapeFix_Shape`), as faces soltas
    costuradas em sólidos, as curvas soltas como curvas do desenho (as
    offset aproximadas por B-spline), os nomes, as cores e as camadas. As
    folhas são lidas em paralelo (TBB) e o leitor do OCCT fica sob um mutex.
    O `writeStep` grava AP214 com as cores e as camadas, num `.tmp`
    renomeado no fim. O DXF, que ficava em `io`, foi retirado (ADR 0029).
  - **No `app`**, o `CadJob` roda a leitura ou a escrita numa thread, um
    por vez, com o progresso e o cancelamento; a janela aplica o
    importado como um passo do desfazer e mostra o relatório.
- **`exportVtu`** (feature 014) — XML VTK escrito à mão, sem VTK: um
  `.vtu` (UnstructuredGrid, arrays em base64) com a malha e os grupos, ou
  um por resultado (na flambagem, um por modo) e um `.pvd` que os reúne.
  Cada `.vtu` leva os tipos de célula do VTK (os de ordem acima de 2 como
  a célula linear, com aviso), os deslocamentos, as rotações e as reações
  por ponto, os esforços das pontas das barras por célula e as unidades
  nos nomes. Os arquivos são gravados como `.tmp` e renomeados só quando
  todos ficam prontos.

## 7. Estratégia de testes

| Nível | Onde | O que verifica |
|-------|------|----------------|
| Unitário | `tests/unit/` | funções de forma, quadratura, montagem, parsers |
| Verificação | `tests/verification/` | patch tests, taxas de convergência, benchmarks NAFEMS |
| Malha | `tests/unit/mesher/` | conformidade, propriedade de Delaunay, limites de qualidade, casos degenerados |
| Render | `tests/unit/render/` | lógica sem GPU (câmera, geração de buffers); smoke test com backend `Null` do QRhi |
| UI | manual + smoke test de inicialização | janela abre e fecha em cada plataforma no CI |

## 8. Riscos conhecidos

| Risco | Mitigação |
|-------|-----------|
| API do QRhi mudar entre versões do Qt | Fixar versão; isolar em `render` |
| Diferenças entre backends gráficos | CI nas 3 plataformas; evitar recursos opcionais do RHI |
| Desempenho do solver direto em 3D grande | Multifrontal paralelo próprio e iterativo na CPU ou na GPU (038) |
| Precisão `float` na GPU em modelos grandes | Coordenadas relativas ao centro do modelo |
| Gerador de tetraedros próprio (recuperação de fronteira, slivers) | Feito na 037 com predicados exatos; um sólido que falha fica de fora com o motivo, e a varredura e o `.msh` seguem disponíveis |
| Travamento (locking) em cascas e vigas | Formulações MITC / integração reduzida; benchmarks específicos |
| GDL heterogêneos (barra + casca + sólido) | `DofMap` com GDL por nó desde a primeira feature do núcleo |
| OCCT: build pesado, API extensa, geometria importada defeituosa | vcpkg com cache binário no CI; encapsular em `geom`; etapa de reparo na importação |
| Módulo de desenho CAD é um produto em si | Entregar em fatias: básico para barras (v0.2), completo depois (v0.3) |
| Escopo amplo da 1.0 | Versões intermediárias utilizáveis (roadmap) |
