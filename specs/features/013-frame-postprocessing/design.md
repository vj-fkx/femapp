# Design — 013 frame-postprocessing

Status: aprovado · Data: 2026-11-27
Requisitos: [requirements.md](requirements.md)

## 1. Resumo da abordagem

A 013 reaproveita a cadeia da 012:

```
core (amostras) → render (cena + camada de GPU) → app (ResultView, textos)
```

e acrescenta duas camadas de GPU.

**1. `core`: a geometria do modelo e os extremos.**
- `geometryOf(model)` dá, sem análise, um `BeamResult` "vazio" por barra (posição e eixos, deslocamentos zero). Com ele, a mesma `sampleShape` da 012 dá as estações do modelo para a seção extrudada.
- A amostragem guarda, quando pedido, os eixos locais e a rotação global de cada amostra.
- `barExtremes` acha o extremo de um esforço dentro de cada barra, na posição exata.

**2. `render`: duas cenas e duas camadas.**
- **Diagrama.** A `DiagramScene` e a `DiagramLayer` desenham cada barra como uma faixa entre o eixo e as ordenadas, no plano local. A escala é um uniforme.
- **Seção extrudada.** A `SectionScene` e a `SectionLayer` extrudam o contorno de cada seção pelas estações. A deformada (deslocamento e rotação) e a cor são aplicadas no vertex shader. Trocar a escala ou a grandeza não refaz a geometria.

**3. `app`: as opções e a exibição.**
- **Barra de opções.** Ganha o diagrama (o esforço, a escala, os rótulos).
- **Menu View.** Ganha "Show Sections".
- **`ResultView`.** Prepara o diagrama e a seção extrudada do resultado.
- **`ModelSectionView`.** Novo; prepara a seção extrudada do modelo. (O nome `SectionView` já é o desenho da seção do painel de propriedades, da 010.)
- **Contornos.** Vêm do `outlineOf` da 010, levados aos eixos principais.

## 2. Verificação da constituição

| Princípio | Atende? | Observação |
|-----------|---------|------------|
| Multiplataforma (§2) | Sim | Nada de plataforma. |
| GPU somente via QRhi (§3) | Sim | Duas camadas novas no `render`; shaders GLSL 440 pelo `qsb`. |
| Camadas / `core` sem Qt (§4) | Sim | Geometria do modelo e extremos no `core`; contornos e textos no `app`; preparação fora da thread da interface. |
| Correção numérica (§5) | Sim | Diagrama com os valores do `core`; extremos achados no `core` e conferidos com soluções analíticas (qL²/8, 9qL²/128 em 5L/8). Unidades nos rótulos. |
| Simplicidade / dependências (§7) | Sim | Nenhuma dependência nova. As tampas da seção usam ear clipping simples, só em contornos sem furo (§9). |

## 3. Módulos e arquivos afetados

| Módulo | Arquivo | Novo/Alterado | Responsabilidade |
|--------|---------|---------------|------------------|
| core | `include/fem/core/result_sampling.hpp`, `result_sampling.cpp` | alterado | `SampleOptions::frames` (eixos e rotações por amostra); `barExtremes`; `diagramAxis` |
| core | `include/fem/core/bar_geometry.hpp`, `bar_geometry.cpp` | novo | `ModelGeometry`, `geometryOf(model)`: as barras do modelo sem análise |
| render | `include/fem/render/diagram_scene.hpp`, `.cpp` | novo | `DiagramScene`: faixas e contornos por barra, a partir das amostras |
| render | `diagram_layer.hpp/.cpp`, `shaders/diagram.vert/.frag` | novo | O passe do diagrama (translúcido, duas cores, contorno) |
| render | `include/fem/render/section_scene.hpp`, `.cpp` | novo | `SectionScene`: contornos extrudados, tampas, orçamento e simplificação |
| render | `section_layer.hpp/.cpp`, `shaders/section.vert/.frag` | novo | O passe da seção (sombreado, deformada e cores no shader) |
| render | `result_display.hpp`, `result_overlay.*`, `scene_renderer.*`, `viewport.*` | alterado | `DiagramDisplay`; rótulos do diagrama com a escala dele; os passes novos; a API do viewport |
| app | `section_outlines.hpp/.cpp` | novo | O contorno de cada barra nos eixos principais (`outlineOf` + centróide + ângulo) |
| app | `result_display_settings.*`, `result_display_bar.*` | alterado | O esforço do diagrama, a escala, os rótulos; `diagramAnnotations` |
| app | `result_view.*` | alterado | Diagrama e seção extrudada do resultado no trabalho da thread |
| app | `model_section_view.hpp/.cpp` | novo | A seção extrudada do modelo, fora da thread da interface |
| app | `main_window.*` | alterado | View ▸ Show Sections; ligações |
| tests | `unit/core/test_bar_extremes.cpp`, `unit/core/test_bar_geometry.cpp`, `unit/render/test_diagram_scene.cpp`, `unit/render/test_section_scene.cpp`, `unit/app/test_section_outlines.cpp`, `perf/bench_diagrams.cpp` | novo | §8 |

## 4. Interfaces públicas

```cpp
// ---- core/result_sampling.hpp (alterado) ---------------------------------
struct SampleOptions
{
    int perBeam = 0;
    int threads = 0;
    bool frames = false; // REQ-013-02, 09: the axes and rotation of every sample
};
struct ShapeSamples
{
    // ... as in 012 ...
    std::vector<Eigen::Matrix3d> axes;      // per sample, principal local, global (frames)
    std::vector<Eigen::Vector3d> rotations; // per sample, global (frames)
};

// REQ-013-02: the local axis an internal force is drawn along, and its
// sign: Vy, N, T: +y; Vz: +z; Mz: -y (the tension side, as sigma = -Mz y/Iz);
// My: +z.
struct DiagramAxis { int axis = 1; double sign = 1.0; };
[[nodiscard]] DiagramAxis diagramAxis(ResultQuantity force);

// REQ-013-05: the extremes of a force inside a bar, where it turns, found
// between its stations to `tolerance` x its length (golden section on each
// interval whose interior beats its ends), not at the ends.
struct BarExtreme { ElementIndex element; Station at; double value; };
[[nodiscard]] std::vector<BarExtreme> barExtremes(const ResultFields& fields,
                                                  const ShapeSamples& shape,
                                                  const FieldSamples& field, // the force sampled
                                                  double tolerance = 1e-9, int threads = 0);
// (Alterado na T03: a partir da melhor amostra de `field`, refinado pelo
// método de Brent entre as amostras vizinhas, em vez de 8 pontos por
// intervalo e da seção áurea.)

// ---- core/bar_geometry.hpp (novo) ----------------------------------------
// REQ-013-08: the bars of a model without an analysis: a BeamResult per
// beam with its placement (origin, axes, arc, isoparametric nodes) and no
// displacements; NaN-free axialForce marking the trusses.
struct ModelGeometry
{
    std::shared_ptr<const Mesh> mesh;
    std::vector<std::optional<BeamResult>> beams;
    std::vector<double> axialForce;          // 0 for trusses, NaN otherwise
    std::vector<Eigen::Vector3d> zeros;      // per node
    std::vector<std::string> sections;       // per element, the section's name ("" for none)
    [[nodiscard]] ResultFields fields() const;
};
[[nodiscard]] Expected<ModelGeometry> geometryOf(const Model& model);

// ---- render/diagram_scene.hpp (novo) -------------------------------------
// Per sample of a bar: the point on the axis (from the origin), the
// direction of the ordinate (global, unit) and the value; a strip of two
// triangles between consecutive samples, the outline along the tips.
class DiagramScene { /* origin, vertices, strips, extremes */ };
[[nodiscard]] std::shared_ptr<const DiagramScene>
buildDiagramScene(const core::ShapeSamples& shape, const core::FieldSamples& field);
[[nodiscard]] double diagramAutoScale(const core::ShapeSamples& shape,
                                      const core::FieldSamples& field); // 8%

// ---- render/section_scene.hpp (novo) -------------------------------------
// The outline of a section in its principal axes (y', z') from the centroid:
// rings, holes flagged (app::sectionOutlines gives them).
struct SectionOutline { std::vector<std::vector<Eigen::Vector2d>> rings; std::vector<bool> holes; bool generic = false; };
inline constexpr std::size_t kSectionTriangleBudget = 4'000'000;
enum class SectionDetail : std::uint8_t { Full, Simplified, Lines };
class SectionScene { /* vertices, triangles, detail, gpuBytes */ };
[[nodiscard]] std::shared_ptr<const SectionScene>
buildSectionScene(const core::ShapeSamples& shape,                 // with frames
                  std::span<const SectionOutline> outlines,       // per bar of shape.bars
                  std::size_t budget = kSectionTriangleBudget);
[[nodiscard]] std::shared_ptr<const std::vector<float>>
sectionValues(const SectionScene& scene, const core::FieldSamples& field); // per vertex

// ---- render/result_display.hpp (alterado) --------------------------------
struct DiagramDisplay { double scale = 1.0; bool labels = true; };
// ResultLabel::Kind gains Diagram (after Reaction in priority); its
// displacement is the ordinate, scaled by the diagram's factor.
// ResultLabel gains std::optional<std::pair<Vector3d, Vector3d>> bar: the
// ends of the bar of a Diagram label (original, global); placeLabels omits
// the label when the bar is shorter than kMinDiagramBarPx = 40 on screen.

// ---- render/viewport.hpp (alterado) --------------------------------------
void setDiagramScene(std::shared_ptr<const DiagramScene> scene); // nullptr: none
void setDiagramDisplay(const DiagramDisplay& display);
void setSectionScene(std::shared_ptr<const SectionScene> scene,
                     std::shared_ptr<const std::vector<float>> values); // model or result
void setSectionValues(std::shared_ptr<const std::vector<float>> values);
void setSectionsShown(bool shown);

// ---- app/section_outlines.hpp (novo) -------------------------------------
// REQ-013-08: the outline of a section in its principal axes: outlineOf
// moved to the centroid and turned by the principal angle; a generic
// section, the square of its area.
[[nodiscard]] render::SectionOutline sectionOutline(const core::Section& section);

// ---- app/result_display_settings.hpp (alterado) --------------------------
struct ResultDisplaySettings
{
    // ... as in 012 ...
    std::optional<core::ResultQuantity> diagram; // REQ-013-01: a force, or none
    ScaleMode diagramScaleMode = ScaleMode::Automatic;
    double diagramUserScale = 1.0;
    bool diagramLabels = true;
};

// ---- app/model_section_view.hpp (novo) -----------------------------------
// REQ-013-07: the extruded sections of the model, prepared on a worker
// thread after each change of the model while shown; the ResultView takes
// over while a result is shown.
class ModelSectionView : public QObject { /* setShown, ready() */ };
```

## 5. Dados e algoritmos

### 5.1 Eixos e rotações por amostra

Com `frames`, a `sampleShape` guarda `placementAt(x).axes` e a rotação global `axes · at(x).rotation`. Para as estações de nó e das treliças, guarda os eixos da barra e a rotação nodal. São 96 bytes a mais por amostra, só quando pedidos: o diagrama e a seção pedem; as cores da 012 não.

### 5.2 Extremos dentro da barra

Para cada barra e esforço:
1. Os intervalos entre estações consecutivas são separados nas cargas concentradas, onde o esforço salta.
2. Em cada intervalo, avalio o esforço em 8 pontos internos. Se algum deles passa os das pontas, o intervalo tem um extremo interno.
3. A seção áurea em torno do melhor ponto refina x até `tolerance · L`.
4. O máximo e o mínimo internos da barra (no máximo um de cada) entram em `barExtremes`.

Um esforço polinomial (Mz quadrático sob carga uniforme) tem um extremo por intervalo, e a seção áurea converge para ele: valor em 1e−12 relativo, posição em 1e−9·L. A fundação elástica e as barras exatas da segunda ordem também funcionam, por serem suaves em cada intervalo. O laço é paralelo por barra (oneTBB).

### 5.3 O diagrama

Por amostra:
- `base = position`;
- `direction = sign · axes.col(axis)`, por `diagramAxis`.

Cada vértice leva a base, a direção, o valor e uma marca de ponta (0 no eixo, 1 na ordenada). O vertex shader faz:

```
p = base + ponta · escala · valor · direção
```

As faixas usam os mesmos segmentos da `ResultScene`, sem o par de comprimento zero numa carga. A ordenada dos dois lados de uma carga, por ser outro valor no mesmo ponto, vira um traço vertical no contorno.

São 32 bytes por vértice e 4 vértices por segmento. Trocar o esforço refaz a cena na thread, porque a direção muda. Trocar a escala só muda o uniforme.

**Escala automática:** `0,08 · maior lado da caixa / max |valor|`, ou 1 sem valores.

**Cores:** positivo azul e negativo laranja, com alfa 0,35. O contorno é opaco. A camada desenha sem escrever profundidade, depois das barras.

### 5.4 Contorno da seção nos eixos principais

`sectionOutline(section)`:
1. Toma os anéis de `outlineOf(shape)` no desenho (y, z), um por parte. Os círculos e tubos são polígonos de 64 lados.
2. Leva cada ponto para os eixos principais: `p' = R(−θ) (p − centróide)`, com θ o `principalAngle` das `SectionProperties`.
3. Na seção genérica, que não tem forma, usa o quadrado de lado √A, com a marca `generic`.

### 5.5 Extrusão

Para cada barra, cada anel e cada par de estações consecutivas, um quadrilátero por aresta do anel (2 triângulos). Cada vértice leva:

| Campo | Bytes |
|-------|-------|
| centro da estação (relativo à origem) | 12 |
| desvio global `r = axes · (0, y', z')` | 12 |
| deslocamento | 12 |
| rotação | 12 |
| normal | 12 |
| valor (buffer à parte) | 4 |

São 64 bytes por vértice. O vertex shader faz:

```
p = centro + r + escala · (deslocamento + rotação × r)
```

**Tampas.** Nas pontas de cada barra, os anéis sem furo ganham tampa (ear clipping). Seções com furo ficam sem tampa (§9).

**Orçamento** (REQ-013-10):
- se os triângulos passam de 4·10⁶, os anéis com mais de 16 pontos caem para 16, e as barras retas usam só as estações das pontas;
- se ainda passam, a cena é vazia com `detail = Lines`, o viewport mostra as barras como linhas da 012 ou da malha, e a barra de status avisa.

O pórtico de 10⁵ barras em I (3 anéis de 4 pontos) já precisa de 10⁵ × 2 × 12 × 2 = 4,8·10⁶ triângulos nas pontas: cai em `Lines`. A meta de 30 FPS do NFR-013-02 é com 10⁴ barras, cerca de 2·10⁶ triângulos com 9 estações.

**Sombreamento:** como as faces da 004, os dois lados iluminados. A cor sai do valor (a textura da 012) ou é a cor 1D sem cor.

### 5.6 Rótulos do diagrama

`diagramAnnotations` (app) dá rótulos de tipo `Diagram`:
- nas duas pontas de cada barra;
- nos extremos internos de `barExtremes`, com "x = …" e a unidade.

A posição é a ponta da ordenada. O `ResultLabel` leva a base em `at` e a ordenada sem escala em `displacement`, e a sobreposição a escala pelo fator do diagrama.

Um rótulo de barra com menos de 40 px na tela é omitido, junto com os que se sobrepõem (a regra da 012). Como o tamanho na tela muda com a câmera, a regra fica no `placeLabels` (render), a cada quadro: o `ResultLabel` leva as pontas da barra em `bar`, e o rótulo sai quando a projeção delas tem menos de `kMinDiagramBarPx` ou uma delas está atrás da câmera. A prioridade fica abaixo das reações.

### 5.7 Fluxo e escolhas da interface

**Diagrama.** Na barra de opções: "Diagram" (None, N, Vy, Vz, T, My, Mz), a escala (Auto, User) e "Values".

**Trabalho do `ResultView`.** Quando há diagrama ou seções ligadas, o trabalho:
- pede a amostragem com `frames`;
- faz a `DiagramScene`, os `barExtremes` e os rótulos do diagrama (`diagramAnnotations`, na unidade do documento; uma troca de unidade refaz o diagrama). São duas pontas por barra mais os extremos, centenas de milhares no pórtico do NFR-013-01: feitos na thread da interface, a travavam por 0,5 s (medido na T15);
- faz a `SectionScene`, com os contornos das barras pelo documento atual. Isso só vale se a malha do resultado é a do modelo; senão, as seções do resultado não aparecem.

**Exibição de resultados desligada.** O `ModelSectionView` prepara a seção extrudada do modelo a partir do `setup::build` do caso ativo (`geometryOf`), depois de cada mudança do modelo, no mesmo esquema de gerações da 012.

## 6. Fluxo

```
Barra (diagrama, escala) ──► ResultView ──► QThread: sampleShape(frames), barExtremes,
                                                   buildDiagramScene, diagramAnnotations,
                                                   buildSectionScene
                                         └─► Viewport: setDiagramScene / setSectionScene
Escala do diagrama ─► setDiagramDisplay (uniforme)
View ▸ Show Sections ─► ModelSectionView (modelo) ou ResultView (resultado)
Mudança do modelo ─► ModelSectionView: QThread: build → geometryOf → sampleShape → buildSectionScene
```

## 7. Tratamento de erros

| Situação | Comportamento | Requisito |
|----------|---------------|-----------|
| Diagrama pedido num modo de flambagem | Opção desabilitada; nenhum diagrama | REQ-013-01 |
| Esforço nulo em todo o modelo | Escala 1, sem faixa; rótulos "0" nas pontas | REQ-013-04 |
| Modelo que não monta (`setup::build` com erros) | Seções do modelo indisponíveis; a malha como antes | REQ-013-07 |
| Barra sem seção (treliça sem forma, seção genérica) | Quadrado de mesma área, cor própria | REQ-013-08 |
| Malha do resultado diferente da do modelo | Seções do resultado não aparecem; a linha da 012 fica | REQ-013-09 |
| Orçamento estourado | Simplificado, ou linhas com aviso na barra de status | REQ-013-10 |

## 8. Estratégia de testes

| Teste | Tipo | Requisito | Referência/tolerância |
|-------|------|-----------|-----------------------|
| `geometryOf`: as posições e eixos das barras retas, curvas e `Line3` iguais às de uma análise do mesmo modelo | unitário (core) | REQ-013-08 | 1e−12 |
| `frames`: eixos e rotações por amostra iguais a `placementAt`/`at` | unitário (core) | REQ-013-02, 09 | 1e−12 |
| `barExtremes`: biapoiada (qL²/8 em L/2), carga concentrada (extremo na carga), engastada-apoiada (9qL²/128 em 5L/8) | verificação (core) | REQ-013-05, AC-1..3 | 1e−9 valor, 1e−6·L posição |
| `diagramAxis` e o lado tracionado | unitário (core) | REQ-013-02 | exato |
| `buildDiagramScene`: ordenadas = valores × direção; salto na carga; plano girado com o ângulo de rotação; barra curva | unitário (render) | REQ-013-02, 03, AC-1, AC-2, AC-4 | 1e−6 (float) |
| `sectionOutline`: retângulo girado 30°, I, tubo, polígono com furo, genérica | unitário (app) | REQ-013-08, AC-5 | 1e−12 |
| `buildSectionScene`: vértices de um retângulo extrudado; arco; tampas; orçamento → simplificado → linhas | unitário (render) | REQ-013-08, 10, AC-5, AC-7 | 1e−6 (float) |
| Quadros com as duas camadas no backend `Null`; escala, grandeza e faixas sem reenviar a geometria | fumaça (render) | REQ-013-04, 09, NFR-013-03, AC-6 | contadores |
| `diagramAnnotations`: pontas e extremos com unidade e as pontas da barra | unitário (app) | REQ-013-05 | texto |
| `placeLabels`: rótulo de diagrama de barra curta na tela omitido, de barra longa mantido | unitário (render) | REQ-013-05 | exato |
| `bench_diagrams`: diagrama do pórtico de 10⁵ barras, tempo e maior intervalo do laço | benchmark | NFR-013-01, AC-9 | ≤ 2 s, ≤ 100 ms |
| Roteiro manual | manual | AC-8, NFR-013-01, 02 | 30 FPS |

## 9. Alternativas consideradas

| Alternativa | Por que foi descartada |
|-------------|------------------------|
| Extremo pela raiz da derivada (onde V = 0 para M) | Só serve aos momentos e exige o par certo de esforços; a seção áurea serve a todos e às barras exatas e com fundação. |
| Guardar eixos e rotações sempre na amostragem | 96 B a mais por amostra nas cores da 012, que não os usam; vira opção (`frames`). |
| Seção extrudada como instâncias de um molde por seção | Menos memória, mas cada estação de uma barra curva ou deformada tem o seu giro; o vértice por estação é mais simples e cabe no orçamento. |
| Tampas com furos (triangulação restrita) | A triangulação do `core` (ADR 0005) é interna e pesada para isso; tubos e seções vazadas sem tampa mostram o perfil igualmente. Fica para depois, se o mantenedor quiser. |
| Diagrama sobre a deformada | Fora de escopo; mistura duas escalas e confunde a leitura. |

## 10. Riscos e mitigação

- **Custo de `at()` com `frames` e dos extremos** (8 avaliações por intervalo, mais a seção áurea) → o benchmark mede; se passar de 2 s, os extremos ficam só nas barras visíveis, ou numa segunda etapa assíncrona depois do diagrama.
- **Memória da seção extrudada** (64 B por vértice, até cerca de 12·10⁶ vértices no orçamento: 770 MB) → o orçamento é em triângulos; se for demais na GPU de referência, ele baixa para 2·10⁶ (decisão no roteiro manual).
- **Rótulos demais** (duas pontas por barra) → a omissão das barras pequenas na tela e a regra de não sobrepor da 012.
- **Contornos nos eixos errados** (ângulo principal, ângulo de rotação) → os testes do retângulo girado e do pórtico 3D, e o roteiro manual com perfis I e cantoneiras.

## 11. Novas dependências

Nenhuma.
