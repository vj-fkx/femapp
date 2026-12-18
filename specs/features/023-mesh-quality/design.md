# Design — 023 mesh-quality

Status: aprovado · Data: 2026-12-18
Requisitos: [requirements.md](requirements.md)

## 1. Resumo da abordagem

- **`mesher`** ganha `mesh_quality.hpp`: as quatro métricas de cada elemento
  de uma `core::Mesh` qualquer (`computeQuality`), em várias threads, com o
  cancelamento, mais os limites, o "ruim", as estatísticas e o histograma.
  Os cálculos por elemento ficam em `detail/quality_kernels`, que a 022
  passa a usar para o menor ângulo do relatório.
- **`render`** não conhece o `mesher` (só `core` e `geom`, como hoje). Ele
  recebe um `QualityDisplay` já pronto: um valor por elemento e uma marca
  (ruim, invertido) por elemento. Com isso ele faz o modo de cor
  `ByQuality`, o destaque por cima de qualquer modo e a legenda com a marca
  do limite, que reaproveita a legenda da 012.
- **`app`**:
  - o `MeshRunner` substitui o `LineMeshJob`: malha, qualidade e cena numa
    só thread, com a etapa e a porcentagem;
  - o `QualityController` guarda a qualidade da malha mostrada, a métrica, os
    limites (`QSettings`) e o destaque, e alimenta a viewport, o painel e o
    relatório;
  - o painel `Mesh Quality` tem um histograma desenhado à mão (sem Qt Charts,
    que é GPL);
  - o painel de propriedades mostra as métricas de um elemento.

Nada muda no arquivo de projeto.

## 2. Verificação da constituição

| Princípio | Atende? | Observação |
|-----------|---------|------------|
| Multiplataforma (§2) | Sim | Só C++20 padrão e Qt Widgets; nenhum código de plataforma. |
| GPU somente via QRhi (§3) | Sim | As cores por elemento entram no buffer de cores que o `mesh_gpu` já monta; nenhum shader novo. 30 FPS: a troca de métrica só refaz as cores (NFR-023-02). |
| Camadas / `core` sem Qt (§4) | Sim | As métricas ficam em `mesher`, sem Qt. O `render` continua dependendo só de `core` e `geom`. O cálculo roda fora da thread da interface. |
| Correção numérica (§5) | Sim | Definições fechadas (§5.1), normalizadas pelo elemento ideal; testes com valores à mão, invariância e tolerâncias explícitas. |
| Simplicidade / dependências (§7) | Sim | Nenhuma dependência nova: as fórmulas seguem as da Verdict, escritas no `mesher`, e o histograma é um `QWidget` próprio (ADR 0022). |

## 3. Módulos e arquivos afetados

| Módulo | Arquivo | Novo/Alterado | Responsabilidade |
|--------|---------|---------------|------------------|
| mesher | `include/fem/mesher/mesh_quality.hpp`, `mesh_quality.cpp` | novo | `ElementQuality`, `MeshQuality`, `QualityMetric`, `QualityLimits`, `computeQuality`, `isPoor`, `qualityStats`, `qualityHistogram` (REQ-023-01 a 05, 07) |
| mesher | `detail/quality_kernels.hpp/.cpp` | novo | Métricas de um elemento pelos seus pontos; ângulos de triângulo e quadrilátero (REQ-023-02 a 04, 06) |
| mesher | `include/fem/mesher/mesh_progress.hpp` | alterado | `MeshStage` e o retorno `stage` (REQ-023-19) |
| mesher | `drawing_mesher.cpp` | alterado | Informa a etapa: barras, região k de n (REQ-023-19) |
| mesher | `detail/quad_split.cpp` | alterado | `minAngle` passa a usar `quality_kernels` (REQ-023-06) |
| render | `include/fem/render/display_options.hpp` | alterado | `ColorMode::ByQuality` (REQ-023-10) |
| render | `include/fem/render/quality_display.hpp`, `quality_display.cpp` | novo | `QualityDisplay`, as cores de destaque e `qualityColors` (REQ-023-09, 10) |
| render | `mesh_gpu.cpp` | alterado | Usa `qualityColors` no lugar de `elementColors` quando há `QualityDisplay` (REQ-023-09, 10) |
| render | `result_display.hpp`, `result_overlay.cpp` | alterado | `ResultLegend::mark` (o limite) e a legenda da qualidade fora dos resultados (REQ-023-11) |
| render | `viewport.hpp/.cpp` | alterado | `setQualityDisplay`, `setQualityLegend`, `fitBounds` (REQ-023-09 a 11, 14) |
| app | `mesh_runner.hpp/.cpp` (era `line_mesh_job.*`) | novo/removido | Malha, qualidade e cena; etapa e porcentagem (REQ-023-18 a 20) |
| app | `quality_controller.hpp/.cpp` | novo | Qualidade da malha mostrada, métrica, limites, destaque, cálculo das importadas e abertas (REQ-023-07, 08, 12, 17) |
| app | `quality_panel.hpp/.cpp`, `quality_histogram.hpp/.cpp` | novo | Painel e histograma (REQ-023-13, 14, 16) |
| app | `quality_text.hpp/.cpp` | novo | Nomes das métricas, legenda, relatório, etapas (REQ-023-17, 19, 21) |
| app | `drafting_controller.*` | alterado | Usa o `MeshRunner`; `drawingMeshed` leva a qualidade (REQ-023-18) |
| app | `main_window.*` | alterado | Menu View ▸ Mesh Quality, o dock, a barra de status do MESH, as três trocas de malha (REQ-023-09 a 13, 19) |
| app | `property_panel.*` | alterado | `showElementQuality` (REQ-023-15) |
| app | `translations/femapp_pt_BR.ts` | alterado | Textos novos (REQ-023-21) |
| tests | `unit/mesher/test_mesh_quality.cpp`, `unit/render/test_quality_display.cpp`, `app/test_mesh_quality_ui.cpp`, `perf/bench_quality.cpp` | novo | §8 |

## 4. Interfaces públicas

```cpp
// mesher/include/fem/mesher/mesh_quality.hpp
namespace fem::mesher {

enum class QualityMetric : std::uint8_t { ScaledJacobian, AspectRatio, MinAngle, MaxAngle };

// 16 bytes (NFR-023-03). NaN in all four for point and line elements.
// Angles in degrees; aspect ratio may be +inf (degenerate).
struct ElementQuality
{
    float scaledJacobian = 0.0F;
    float aspectRatio = 0.0F;
    float minAngle = 0.0F;
    float maxAngle = 0.0F;
    [[nodiscard]] float value(QualityMetric metric) const noexcept;
};

struct MeshQuality
{
    std::vector<ElementQuality> elements; // one per element of the mesh
};

// REQ-023-07: defaults; angles of volume elements are dihedral.
struct QualityLimits
{
    double scaledJacobian = 0.3;  // poor below
    double aspectRatio = 5.0;     // poor above
    double minAngle2d = 20.0;     // poor below
    double maxAngle2d = 150.0;    // poor above
    double minAngle3d = 10.0;
    double maxAngle3d = 165.0;
};

// Lower values are worse for ScaledJacobian and MinAngle.
[[nodiscard]] bool lowerIsWorse(QualityMetric metric) noexcept;
// The limit of `metric` for an element of `dimension` (2 or 3).
[[nodiscard]] double limitOf(const QualityLimits& limits, QualityMetric metric, int dimension) noexcept;

// REQ-023-01 to 05: nothing when cancelled. `threads` 0 = all cores; the
// result does not depend on it. progress.report goes 0..1.
[[nodiscard]] std::optional<MeshQuality>
computeQuality(const core::Mesh& mesh, const MeshProgress& progress = {}, int threads = 0);

// The quality of one element (also used by tests and the property panel).
[[nodiscard]] ElementQuality elementQuality(const core::Mesh& mesh, core::ElementIndex element);

[[nodiscard]] bool isInverted(const ElementQuality& q) noexcept; // scaledJacobian <= 0
// REQ-023-07: past the limit of `metric`, or inverted. False without quality.
[[nodiscard]] bool isPoor(const ElementQuality& q, int dimension, QualityMetric metric,
                          const QualityLimits& limits) noexcept;

struct QualityStats
{
    int measured = 0;  // area and volume elements
    double min = 0.0, mean = 0.0, max = 0.0; // finite values only; mean of finite
    core::ElementIndex worst = -1;           // lowest or highest by lowerIsWorse; first on ties
    double worstValue = 0.0;                 // may be +inf
    int poor = 0;
    int inverted = 0;
    core::ElementIndex firstInverted = -1;
};
[[nodiscard]] QualityStats qualityStats(const core::Mesh& mesh, const MeshQuality& quality,
                                        QualityMetric metric, const QualityLimits& limits);

struct QualityHistogram
{
    double lower = 0.0, upper = 1.0;  // range of the bins
    std::vector<int> counts;          // equal bins; +inf and values above go to the last
};
// REQ-023-13: `bins` equal bins over [stats.min, finite max]; all values in one
// bin when they are equal. binOf gives the bin of a value with the same rule.
[[nodiscard]] QualityHistogram qualityHistogram(const MeshQuality& quality, QualityMetric metric,
                                                double lower, double upper, int bins);
[[nodiscard]] int binOf(double value, double lower, double upper, int bins) noexcept;

} // namespace fem::mesher

// mesher/include/fem/mesher/mesh_progress.hpp (added)
enum class MeshStage : std::uint8_t { Bars, Regions, Quality, Scene };
struct MeshProgress
{
    std::function<void(double)> report{};
    std::stop_token stop{};
    // REQ-023-19: the stage and, for Regions, regions done of total; any thread.
    std::function<void(MeshStage, int, int)> stage{};
};

// render/include/fem/render/quality_display.hpp
namespace fem::render {
enum class QualityMark : std::uint8_t { None, Poor, Inverted };
inline constexpr Rgba kPoorColor = 0x00FF00FFU;     // magenta
inline constexpr Rgba kInvertedColor = 0x00202020U; // near black
struct QualityDisplay
{
    std::shared_ptr<const std::vector<float>> values;      // per element, NaN = none
    std::shared_ptr<const std::vector<QualityMark>> marks; // per element
    double worst = 0.0, best = 1.0; // colormap: worst red, best blue
    bool highlight = false;         // REQ-023-09
};
// Per element, for ColorMode::ByQuality (values) or any other mode (`base`),
// with the highlight on top. Elements without a value: kNoGroupColor.
[[nodiscard]] std::vector<Rgba> qualityColors(const QualityDisplay& display, ColorMode mode,
                                              std::span<const Rgba> base);
}

// render/viewport.hpp (added)
void setQualityDisplay(std::optional<fem::render::QualityDisplay> display); // new color version
void setQualityLegend(std::optional<fem::render::ResultLegend> legend);     // shown while no result
void fitBounds(const fem::render::Aabb& bounds);                            // REQ-023-14
// result_display.hpp: ResultLegend gains std::optional<double> mark; // drawn as a tick in kPoorColor

// app/mesh_runner.hpp
class MeshRunner : public QObject {
public:
    struct Progress { mesher::MeshStage stage; int done; int total; double fraction; };
    bool start(const geom::Drawing&, const mesher::DrawingMeshOptions&);
    void cancel();
    [[nodiscard]] bool isRunning() const noexcept;
    [[nodiscard]] Progress progress() const; // monotonic fraction (REQ-023-19)
signals:
    void started();
    void finished(std::shared_ptr<const render::MeshScene> scene, const mesher::DrawingMeshReport&,
                  std::shared_ptr<const mesher::LineMeshMap> map,
                  std::shared_ptr<const mesher::MeshQuality> quality, std::uint64_t revision);
    void failed(const mesher::DrawingMeshError&); // Cancelled too (REQ-023-20)
};

// app/quality_controller.hpp
class QualityController : public QObject {
public:
    QualityController(render::Viewport*, QSettings*, QObject* parent);
    // REQ-023-12: the mesh shown changed. `quality` null: computed here on a
    // worker thread (an older computation is stopped). `report`: write the
    // REQ-023-17 lines once it is known (MESH, import; not open).
    void setMesh(std::shared_ptr<const render::MeshScene> scene,
                 std::shared_ptr<const mesher::MeshQuality> quality, bool report);
    void setMetric(mesher::QualityMetric); void setLimit(mesher::QualityMetric, int dimension, double);
    void setHighlight(bool); void setColorByQuality(bool);
    [[nodiscard]] mesher::QualityMetric metric() const; [[nodiscard]] const mesher::QualityLimits& limits() const;
    [[nodiscard]] const mesher::MeshQuality* quality() const; // null while computing or without mesh
    [[nodiscard]] std::vector<core::ElementIndex> poorElements() const;
    [[nodiscard]] std::vector<core::ElementIndex> elementsInBin(int bin, int bins) const;
signals:
    void changed();                       // panel, legend, property panel refresh
    void reportReady(const QStringList&); // to the console
};
```

## 5. Dados e algoritmos

### 5.1 Métricas (REQ-023-02 a 04)

Notação: `p_i` são os cantos e `e` são as arestas que saem de um canto, nas
direções da numeração do Gmsh. Para elementos de área, `n̂` é o eixo +Z
quando a malha está no plano XY (a mesma regra de `elementMeasure`). Nos
outros casos, `n̂` é a normal média do elemento (o produto das diagonais no
quadrilátero). O "determinante" em 2D é então `(a × b)·n̂`.

**Jacobiano escalado.** Num ponto de avaliação, é
`det J / (|J₁|·|J₂|[·|J₃|])`, onde `J_k` são as colunas do jacobiano.
- **Lineares:** os pontos são os cantos e as colunas são as arestas que saem
  de cada canto. Por isso a fórmula não precisa das funções de forma:
  - triângulo: as duas arestas;
  - quadrilátero: as duas vizinhas;
  - tetraedro: as três;
  - hexaedro: as três vizinhas;
  - prisma: duas do triângulo e a vertical;
  - pirâmide: nos cantos da base, as duas da base e a do ápice. No ápice,
    as quatro trincas de arestas consecutivas.
- **Ordem 2 com funções de forma da 006** (`Tri6`, `Quad8`, `Quad9`,
  `Tet10`, `Hex20`, `Hex27`, `Wedge15`, `Wedge18`): o jacobiano de
  `core::shape_functions` em todos os nós, nas coordenadas naturais de cada
  nó.
- **Os demais de ordem alta:** só os cantos, como no linear.

O valor do elemento é o menor entre os pontos, multiplicado pela
**normalização da família**: o inverso do valor no canto do elemento
regular (1 no triângulo e no tetraedro regulares, no quadrado e no cubo).
Os valores são 2/√3 no triângulo e no prisma, √2 no tetraedro e na base da
pirâmide; o do ápice da pirâmide sai do mesmo cálculo. O resultado é
limitado a ≤ 1.

Um elemento é degenerado quando uma aresta tem comprimento ≤ 1e-12 vezes a
maior aresta dele. Nesse caso o valor é 0, e −1 se o determinante for
negativo.

**Razão de aspecto.**
- **Triângulo:** `R/(2r) = abc / (8(s−a)(s−b)(s−c))`.
- **Tetraedro:** `R/(3r)`, com `r = 3V/ΣA_faces` e `R` o raio da esfera
  circunscrita, pela fórmula fechada.
- **Quadrilátero e hexaedro:** pelos eixos principais `X_k`, as somas das
  arestas opostas na direção k:
  - quadrilátero: `X₁ = (p₁−p₀)+(p₂−p₃)` e `X₂ = (p₃−p₀)+(p₂−p₁)`;
  - hexaedro: as quatro arestas de cada direção;
  - o resultado é `max |X_i| / min |X_j|`.
- **Prisma:** o maior entre:
  - a razão dos dois triângulos;
  - `L/H` e `H/L`, com `L` a aresta média dos triângulos e `H` a média das
    verticais.
- **Pirâmide:** o maior entre:
  - a razão da base;
  - `L/B` e `B/L`, com `B` a aresta média da base e `L` a média das
    laterais (a pirâmide de arestas iguais dá 1).
- **Degenerado** (`r`, volume, área ou `min |X|` ≤ 0): o valor é +∞.

Todos os casos são medidos pelos cantos.

**Ângulos.**
- **Área:** os ângulos internos nos cantos são
  `atan2(|a × b|, a·b)`, com o sinal do determinante. Num quadrilátero
  côncavo, o ângulo do canto reflexo é `360° − θ`, o que dá um máximo
  acima de 180°.
- **Volume:** os ângulos diedros nas arestas são
  `180° − ∠(n_f, n_g)` entre as normais para fora das duas faces que
  partilham a aresta. Uma face quadrilátera usa a normal média dela. São 6
  no tetraedro, 12 no hexaedro, 9 no prisma e 8 na pirâmide.

**Ideais:**

| Elemento | Ângulo ideal |
|----------|--------------|
| Triângulo | 60° |
| Quadrilátero | 90° |
| Tetraedro | 70,53° |
| Cubo | 90° |
| Prisma | 60° e 90° |
| Pirâmide regular | 54,7° na base, 109,5° entre faces laterais |

### 5.2 Cálculo da malha (REQ-023-05)

O `computeQuality` dá a cada thread uma faixa de elementos, em blocos de
16 384, com `std::jthread`, como o `drawing_mesher`.
- Cada elemento é independente, então o resultado é o mesmo com qualquer
  número de threads.
- A cada bloco, o cálculo confere o cancelamento e soma o progresso num
  atômico.

Custo esperado:
- `Quad4`: ~60 ns por elemento.
- `Tet4`: ~150 ns por elemento.
- Com 1 milhão de elementos e 8 threads: < 0,1 s. Mesmo numa thread fica
  dentro do NFR-023-01.

As estatísticas e o histograma correm numa passada só, na thread da
interface: ~5 ms por milhão. A média é a média dos valores finitos.

### 5.3 Cores e destaque (REQ-023-09 a 11)

O `QualityController` monta o `QualityDisplay` quando muda a malha, a
métrica, um limite ou o destaque:
- `values` é a métrica escolhida em `float`, e `marks` sai do `isPoor` e
  do `isInverted`;
- a faixa vai de `worst` a `best`: o pior e o melhor valor finito da
  malha;
- se a faixa for nula (todos iguais), ela é alargada em ±0,5, como na
  legenda da 012.

O `qualityColors`:
- no modo `ByQuality`, usa
  `colormapColor(1 − (v − best)/(worst − best))`, com o pior em vermelho;
- nos outros modos, usa a cor base de `elementColors`;
- elementos sem valor ficam em `kNoGroupColor`;
- com o destaque ligado, a marca `Poor` troca a cor por `kPoorColor` e a
  `Inverted` por `kInvertedColor`, em qualquer modo. Os invertidos são
  sempre destacados, mesmo sem o destaque (REQ-023-09).

O `mesh_gpu` aplica a seleção por cima, como hoje. A versão de cor sobe a
cada `setQualityDisplay`, e só as cores são reenviadas (NFR-023-02).

A legenda é um `ResultLegend` com o nome da métrica, `[worst, best]`, 6
marcas e `mark` no limite (se o limite estiver na faixa). A
`ResultOverlay` desenha a legenda da qualidade quando nenhum resultado
está na tela e o modo é `ByQuality`.

Nos resultados (012), a qualidade não aparece: o modo de cor deles é o do
resultado.

### 5.4 Painel (REQ-023-13 a 16)

O `QualityPanel` (dock à direita, oculto por padrão) tem:
- a métrica (combo);
- o limite (um `QLineEdit` com validação, um para área e outro para
  volume quando a malha tem os dois);
- o histograma;
- o mínimo, a média, o máximo, os ruins e os invertidos;
- os botões **Select Poor** e **Zoom to Worst**.

O `QualityHistogram` é um `QWidget` com 20 faixas sobre `[min, max]`
finitos, e o +∞ vai para a última faixa. Ele pinta:
- as barras pela altura relativa;
- as faixas além do limite em `kPoorColor`, as outras na cor da paleta;
- uma linha vertical no limite.

Um clique numa barra seleciona, na viewport, os elementos com `binOf` igual
àquela faixa.

**Zoom to Worst** seleciona `stats.worst` e chama `fitBounds` com a caixa
dele, aumentada 3× em torno do centro.

O painel de propriedades usa o `showElementQuality(element)` quando a
seleção é um só elemento e nada mais está escolhido. Ele mostra:
- o tipo;
- as quatro métricas, só para leitura, com "(poor)" nas que passam do
  limite.

Sem malha, ou sem elementos de área e de volume, o painel diz "No area or
volume elements" e desliga os botões.

### 5.5 Limites nas configurações (REQ-023-08)

Ficam no `QSettings` em `meshQuality/scaledJacobian`,
`meshQuality/aspectRatio`, `meshQuality/minAngle2d` e os demais, mais
`meshQuality/metric` e `meshQuality/highlight`. A leitura acontece ao
criar o controller e a escrita a cada mudança. Um valor inválido ou fora
da faixa volta ao padrão. As faixas válidas são:
- jacobiano em (−1, 1];
- razão > 1;
- ângulos em (0°, 180°).

### 5.6 Etapas e porcentagem (REQ-023-19)

O `MeshRunner` junta o progresso das etapas numa só fração, que só cresce
(o `progress()` guarda o maior valor visto):

| Etapa | Fração |
|-------|--------|
| `meshDrawing` | 0 → 0,80 (o `report` dela × 0,8) |
| `computeQuality` | 0,80 → 0,95 |
| `buildMeshScene` | 0,95 → 1 |

O `meshDrawing` informa:
- `Bars` antes da malha das linhas;
- `Regions` com k de n cada vez que uma região termina (um contador
  atômico entre as threads da 022);
- `report(0,25 + 0,6·k/n)` no lugar dos saltos de hoje entre 0,25 e 0,85.

Na barra de status, um `QTimer` de 100 ms lê o `progress()` (como o
`AnalysisJob`) e mostra:
- o texto (`Meshing bars…`, `Meshing regions 3 of 12…`,
  `Computing quality…`, `Building the view…`);
- um `QProgressBar` 0–100;
- um `QToolButton` **Cancel**, que chama o mesmo `cancel()` do Esc (o Esc
  já cancela, 021).

O `drawingMeshed` da `DraftingController` passa a levar a qualidade.

### 5.7 Relatório (REQ-023-17)

O `qualityReportLines(mesh, quality, limits)` dá uma linha de cabeçalho e
uma por métrica. Por exemplo:

```
Mesh quality (4 210 area, 0 volume elements):
  Scaled Jacobian: worst 0.41, 0 poor (< 0.3).
  Aspect ratio: worst 3.2, 0 poor (> 5).
  Minimum angle: worst 21.4°, 0 poor (< 20°).
  Maximum angle: worst 128.0°, 0 poor (> 150°).
```

Com invertidos, entra antes a linha
`Warning: 3 inverted elements; the first is element 1207.`, com o id
externo do elemento.

Sem elementos de área nem de volume, não há linhas. O MESH escreve essas
linhas depois das do relatório da malha. A importação de `.msh` as
escreve quando a qualidade termina de ser calculada (`reportReady`).

## 6. Fluxo

```
MESH (DraftingController::startMesh)
  └─ MeshRunner::start ── worker QThread:
       meshDrawing(progress{report, stop, stage})   0–80%
       computeQuality(mesh, progress)               80–95%  (stop → Cancelled)
       buildMeshScene(mesh)                         95–100% (stop conferido antes)
     finished(scene, report, map, quality, revision) ── thread da interface:
       DraftingController: relatório da malha no console; emit drawingMeshed(..., quality)
       MainWindow: m_quality->setMesh(scene, quality, report=true); viewport->setScene
       QualityController: QualityDisplay, legenda, changed(), reportReady → console

Importar .msh (MainWindow, ao terminar a MeshImport)
  viewport->setScene(scene); m_quality->setMesh(scene, nullptr, report=true)
    └─ worker: computeQuality → de volta: display, changed(), reportReady

Abrir projeto (showProject)
  viewport->setScene(scene); m_quality->setMesh(scene, nullptr, report=false)

Mudar métrica / limite / destaque / modo de cor (menu ou painel)
  QualityController → setQualityDisplay / setQualityLegend → changed() → painel
```

Uma nova `setMesh` faz `request_stop` no cálculo anterior. O resultado de
um cálculo que chega para uma cena que não é mais a atual é descartado.
Não existe desfazer da importação (o `QUndoStack` é só do desenho), então
as três trocas acima cobrem o REQ-023-12.

## 7. Tratamento de erros

| Situação | Comportamento | Requisito |
|----------|---------------|-----------|
| Elemento degenerado (aresta ou área nula) | Jacobiano 0 (−1 se o sinal for negativo), razão +∞, ângulos calculados; conta como invertido | REQ-023-02, 03, 07 |
| Malha sem elementos de área ou volume | Sem relatório, painel "No area or volume elements", botões desligados, cinza no modo | REQ-023-16 |
| Cancelamento durante a qualidade ou a cena | `failed(Cancelled)`, "Mesh generation cancelled." no console, malha anterior mantida | REQ-023-20 |
| Limite digitado inválido | O campo recusa (validador), o valor anterior fica | REQ-023-07 |
| Configuração corrompida | Volta ao padrão, sem aviso | REQ-023-08 |
| Malha trocada durante o cálculo de uma importada | O cálculo antigo é parado e descartado | REQ-023-12 |
| Valor +∞ na legenda e no histograma | A faixa usa o maior finito; +∞ é pintado como o pior e conta na última faixa | REQ-023-10, 13 |

## 8. Estratégia de testes

| Teste | Tipo | Requisito | Referência/tolerância |
|-------|------|-----------|-----------------------|
| Ideais de cada família, lineares e de ordem 2, de ordem alta pelos cantos | unitário | REQ-023-01 a 04 | 1 ± 1e-12; ângulos ideais ± 1e-9° |
| Valores à mão: triângulo 30-60-90 (SJ = sin 30°·2/√3 = 0,577; AR = 1,366; 30°/90°), losango de 60°, trapézio, retângulo 2:1, tetraedro achatado, hexaedro torcido, `Quad8` com o meio de uma aresta deslocado | unitário | REQ-023-02 a 04 | 1e-9 (fechadas à mão no teste) |
| Invertido e degenerado | unitário | REQ-023-02, 03, 07 | SJ ≤ 0, AR = +∞, `isPoor` |
| Invariância: translação de 1e6, rotação qualquer, escala 1e-3 e 1e3 | unitário | REQ-023-01 | 1e-9 relativo |
| Malha no plano XZ e superfície em 3D (`n̂` pela normal média) | unitário | REQ-023-02 | — |
| 1, 2 e 8 threads iguais bit a bit; cancelamento devolve nada | unitário | REQ-023-05 | — |
| Menor ângulo da 022 igual ao `qualityStats(MinAngle).min` da região | unitário | REQ-023-06 | 1e-6° |
| `isPoor`, `qualityStats`, `qualityHistogram`, `binOf` (bordas, +∞, faixa nula) | unitário | REQ-023-07, 13 | exato |
| `qualityColors`: modo, destaque, invertidos sempre, cinza sem valor | unitário (render) | REQ-023-09, 10 | exato |
| Legenda com a marca, oculta com resultados | unitário (render/app) | REQ-023-11 | — |
| `QualityController`: setMesh com e sem qualidade, descartar cálculo velho, `QSettings` (gravar, ler, valor inválido) | `app` offscreen | REQ-023-08, 12 | — |
| Painel: contagens, estatísticas, Select Poor, Zoom to Worst, clique numa barra, sem malha | `app` offscreen | REQ-023-13, 14, 16 | — |
| Propriedades de um elemento | `app` offscreen | REQ-023-15 | — |
| Relatório do MESH e da importação, com e sem invertidos | `app` | REQ-023-17 | texto exato |
| `MeshRunner`: etapas na ordem, fração que só cresce, ≥ 4 leituras/s num MESH de > 1 s, Cancel e Esc mantendo a malha | `app` | REQ-023-18 a 20, NFR-023-04 | ≤ 0,5 s até o `failed` |
| Traduções dos textos novos | `app` | REQ-023-21 | — |
| `bench_quality`: 1 M `Quad4` e 1 M `Tet4`; troca de métrica numa cena de 1 M | benchmark | NFR-023-01, 02 | 0,5 s / 1 s / 0,2 s |
| `sizeof(ElementQuality) == 16` | `static_assert` + teste | NFR-023-03 | — |
| Roteiro manual (AC-9) | manual | REQ-023-09 a 15, NFR-023-02 | 30 FPS |

## 9. Alternativas consideradas

| Alternativa | Por que foi descartada |
|-------------|------------------------|
| Biblioteca Verdict (BSD) como dependência | Dependência nova para quatro fórmulas; as definições são curtas e ficam testadas aqui (ADR 0022). |
| Qt Charts para o histograma | Licença GPLv3 na versão aberta (proibido, constituição §8); um `QWidget` de barras basta. |
| Métricas em `core` | A arquitetura as põe no `mesher` (`QualityMetrics`); o `core` não precisa delas para a análise. |
| `render` dependendo de `mesher` para colorir | Quebraria o grafo de camadas; o `render` recebe valores e marcas prontos. |
| Qualidade guardada no projeto | Recalcular custa < 0,1 s por milhão; guardar aumentaria o arquivo e criaria versão nova sem ganho. |
| Faixa fixa da legenda por métrica | Tipos misturados têm ideais diferentes (60° e 90°); a faixa pelos valores da malha, com a marca do limite, mostra melhor onde está o pior. |
| Progresso por eventos (sinal a cada mudança) | Muitos sinais entre threads com milhares de regiões; a leitura a cada 100 ms, como o `AnalysisJob`, é mais simples. |

## 10. Riscos e mitigação

- **Normalização e degenerados da pirâmide e do prisma** são pouco
  conhecidos. → Normalização calculada do elemento regular no próprio
  teste. A pirâmide de arestas iguais tem de dar 1 nas três métricas.
- **O `buildMeshScene` de 1 milhão de elementos** não confere o
  cancelamento e pode passar de 0,5 s. → Conferir o stop antes e medir no
  benchmark. Se passar, conferir a cada bloco dentro do `buildMeshScene`.
- **Contador de regiões entre threads** pode deixar o progresso fora de
  ordem. → Atômico, e o `MeshRunner` guarda o maior valor visto.
- **A malha 2D fora do plano XY** não tem sinal definido (sem `n̂`
  global). → A normal média só pega laços invertidos dentro do elemento.
  Fica documentado no teste e no `mesh_quality.hpp`.
- **Renomear `LineMeshJob`** toca testes da 009, 021 e 022. → Uma tarefa
  só para a troca, com os testes deles verdes antes de seguir.

## 11. Novas dependências

Nenhuma.
