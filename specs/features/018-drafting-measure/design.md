# Design — 018 drafting-measure

Status: aprovado · Data: 2026-12-11
Requisitos: [requirements.md](requirements.md)
ADR: [0016 — As cotas como entidades associativas, com geometria derivada](../../decisions/0016-cotas-associativas.md)

## 1. Resumo da abordagem

- **A cota é uma entidade.** A `DimensionEntity` entra no `EntityShape` da
  016, ao lado das curvas, e herda o que toda entidade tem: ID estável,
  camada, cor, seleção, `DrawingEdit` e o desfazer. Ela guarda os seus
  dados de definição (como o DXF DIMENSION) e uma **geometria derivada**: os
  trechos das linhas e do texto e os triângulos das setas, refeitos pelo
  `geom` a partir do estilo. Com isso o `render`, a seleção e (na 020) o DXF
  só leem trechos e triângulos, sem conhecer cotas.
- **O texto é traçado por uma fonte de traços própria** (`stroke_font`, em
  `geom`, sem Qt): cada caractere é uma lista de polilinhas numa grade. O
  texto vira trechos no plano da cota, com a altura em unidades do desenho,
  desenhado pela linha do `DrawingGpu` e escolhido pelo `DrawingPicker` como
  qualquer linha. A largura do texto é exata em `geom`, o que decide se ele
  cabe (REQ-018-14).
- **As setas cheias** são triângulos, num pipeline de triângulos novo do
  `DrawingGpu`, com os mesmos shaders das linhas.
- **Os estilos** são uma tabela do `Drawing`, feita como a das camadas: IDs
  estáveis, o "Standard" com ID 0, o estilo atual e as mudanças pelo
  `DrawingEdit`.
- **A associação** é guardada por origem: a entidade e o ponto dela (o grip
  da 017: ponta, meio, vértice, centro, quadrante, ponto de spline, ponto;
  ou a interseção de duas entidades; ou o ponto radial de um círculo ou
  arco). Uma função pura, `followDimensions`, recebe o desenho depois de uma
  edição e a edição, e devolve a edição das cotas que precisam mudar:
  origens recalculadas, linhagem seguida, cópias associadas às cópias,
  origens desassociadas, e a geometria derivada refeita. A
  `CommandSession` a aplica depois de cada `apply` de um comando, então
  tudo cai no mesmo passo do desfazer.
- **As medições** (DIST, MEASUREGEOM, AREA) são comandos da sessão que só
  emitem mensagens com valores; o `app` os formata com as casas do estilo
  atual e a unidade do modelo.
- **O formato do projeto vai à versão 3**, com as cotas (sem a geometria
  derivada, que é refeita na leitura), os estilos e o estilo atual; a
  migração da versão 2 põe o "Standard".

## 2. Verificação da constituição

| Princípio | Atende? | Observação |
|-----------|---------|------------|
| Multiplataforma (§2) | Sim | Nada específico de plataforma. A fonte de traços é dados em C++, igual nas três; nenhuma fonte do sistema é usada para o texto das cotas. |
| GPU somente via QRhi (§3) | Sim | Os triângulos das setas usam um pipeline novo do `DrawingGpu`, com os shaders `.vert/.frag` das linhas já compilados pelo `qsb`. |
| Camadas / `core` sem Qt (§4) | Sim | Cotas, estilos, associação, fonte de traços, medições e comandos em `geom`, sem Qt. `render` só desenha trechos e triângulos; `app` tem os painéis. `io` grava; `setup` e `mesher` só ignoram as cotas. |
| Correção numérica (§5) | Sim | Medidas e medições contra fórmulas fechadas (NFR-018-01), com tolerâncias explícitas; áreas de curvas pela fórmula de Green na curva exata (§5.6). |
| Simplicidade / dependências (§7) | Sim | Nenhuma dependência nova. A fonte de traços é própria (MIT) para não trazer uma fonte com licença incerta (§9). |

## 3. Módulos e arquivos afetados

| Módulo | Arquivo | Novo/Alterado | Responsabilidade |
|--------|---------|---------------|------------------|
| geom | `include/fem/geom/drawing.hpp`, `drawing.cpp` | alterado | `DimensionEntity` no `EntityShape`; o `Grip` (vindo de `modify.hpp`); `DimStyle` e a tabela; `DrawingEdit` com os estilos e as cópias; o índice das cotas por entidade; `geometryRevision` |
| geom | `include/fem/geom/dimension.hpp`, `dimension.cpp` | novo | Medida, texto, plano, geometria derivada (`dimensionGraphics`) e os grips das cotas |
| geom | `include/fem/geom/dim_style.hpp`, `dim_style.cpp` | novo | `DimStyle`, as mudanças da tabela e as recusas |
| geom | `include/fem/geom/stroke_font.hpp`, `stroke_font.cpp` | novo | A fonte de traços: glifos, largura, trechos de um texto |
| geom | `include/fem/geom/associate.hpp`, `associate.cpp` | novo | `Anchor`, `anchorAt`, `evaluate` e `followDimensions` |
| geom | `include/fem/geom/measure.hpp`, `measure.cpp` | novo | Distância, ângulos, área e perímetro de pontos e de entidades |
| geom | `dimension_commands.cpp`, `measure_commands.cpp` | novo | DIMLINEAR, DIMALIGNED, DIMANGULAR, DIMRADIUS, DIMDIAMETER, DIMREASSOCIATE, DIMDISASSOCIATE; DIST, MEASUREGEOM, AREA |
| geom | `commands.hpp`, `commands.cpp`, `command_input.cpp` | alterado | Nomes, prompts, opções e mensagens novos; `Message::values`; `feedPoint` com a âncora; o plano de trabalho da vista; o `followDimensions` no `SessionContext::apply`; DIMSTYLE como pedido ao `app` |
| geom | `point_resolver.*` | alterado | Ignora as cotas; o `ResolvedPoint` traz a âncora do snap |
| geom | `curve.cpp`, `grips.cpp`, `transform.cpp`, `trim_extend.cpp`, `offset*.cpp`, `fillet_chamfer.cpp`, `array_join.cpp`, `entity_piece.cpp`, `modify_commands.cpp`, `draw_commands.cpp` | alterado | O caso da cota em cada visita: sem curva; grips próprios; transformação dos pontos e do plano; fora dos cortes, offsets, cantos, JOIN e EXPLODE (com a contagem); as cópias registradas |
| mesher | `line_mesher.cpp` | alterado | Ignora as cotas |
| setup | `build.cpp`, `editing.cpp` | alterado | As cotas nunca são alvos nem geometria do modelo |
| io | `project_model.cpp`, `project_migration.*`, `include/fem/io/project.hpp` | alterado | Versão 3: cotas, estilos, estilo atual; a migração da 2 |
| render | `drawing_gpu.*`, `drawing_detail.cpp`, `drawing_picker.cpp` | alterado | Os triângulos das setas; as cotas pelos trechos derivados; a seleção pela caixa do texto |
| render | `include/fem/render/camera.hpp`, `camera.cpp` | alterado | `standardView()`: a vista padrão atual, ou nenhuma depois de uma órbita |
| app | `drafting_controller.*` | alterado | Textos novos; a âncora do cursor; o plano pela vista; a unidade de comprimento; DIMSTYLE |
| app | `dim_style_model.*`, `dim_style_panel.*` | novo | A tabela de estilos (`QAbstractTableModel`) e o dock DIMSTYLE |
| app | `property_panel.*`, `fields.cpp`, `main_window.cpp`, `model_controller.cpp`, `i18n/femapp_pt_BR.ts` | alterado | As propriedades das cotas; os menus Dimension e Tools ▸ Inquiry; a revisão da geometria para a malha e os resultados; os textos dos menus |
| tests | `unit/geom/test_dimension*.cpp`, `test_dim_style.cpp`, `test_stroke_font.cpp`, `test_associate.cpp`, `test_measure*.cpp`; `unit/io/…`; `unit/render/…`; `unit/app_widgets/test_dimensions.cpp`; `perf/bench_dimensions.cpp`; `data/project/frame_v2.*` | novo/alterado | §8 |

## 4. Interfaces públicas

### 4.1 A entidade cota (`drawing.hpp`, `dimension.hpp`)

```cpp
// REQ-018-06, 25: the stable identity of a dimension style; 0 is "Standard".
enum class DimStyleId : std::uint32_t {};

// REQ-018-19 (design §5.3): where an origin of a dimension is held.
struct Anchor
{
    enum class Kind : std::uint8_t {
        Grip,         // a grip of `entity` (017): its kind and index
        Intersection, // the intersection of `entity` and `other` nearest the origin
        Radial,       // the point of the circle or arc `entity` at `angle` from its center
    };
    Kind kind = Kind::Grip;
    EntityId entity{};
    Grip::Kind grip = Grip::Kind::End; // Grip
    std::size_t index = 0;             // Grip
    EntityId other{};                  // Intersection
    double angle = 0.0;                // Radial, radians in the plane of the curve
    friend bool operator==(const Anchor&, const Anchor&) = default;
};

enum class DimensionKind : std::uint8_t { Linear, Aligned, Angular, Radius, Diameter };

// What the geom draws for a dimension (design §5.4): lines and text strokes,
// the filled arrows, and the box of the text for the picking.
struct DimensionGraphics
{
    std::vector<std::pair<Vec3, Vec3>> lines{};
    std::vector<std::array<Vec3, 3>> triangles{};
    std::array<Vec3, 4> textBox{};
};

// REQ-018-06 to 12: as the DXF DIMENSION.
struct DimensionEntity
{
    DimensionKind kind = DimensionKind::Linear;
    // The plane (REQ-018-12): its normal points to the viewer it was made
    // for, `xAxis` is "horizontal" in it; both unit and orthogonal.
    Vec3 normal = Vec3::UnitZ();
    Vec3 xAxis = Vec3::UnitX();
    // Linear, Aligned: the two origins. Angular: the vertex and a point on
    // each arm. Radius, Diameter: the center and the point on the curve.
    std::vector<Vec3> origins{};
    // A point of the dimension line (Linear, Aligned), of the dimension arc
    // (Angular), or where the text goes (Radius, Diameter).
    Vec3 line = Vec3::Zero();
    double rotation = 0.0;                    // Linear: direction of the dimension line in the plane
    std::optional<Vec3> textAt = std::nullopt; // the text moved by the user
    std::optional<double> textAngle = std::nullopt; // option Angle
    std::string text{};                       // empty: the measure; "<>" stands for it
    DimStyleId style{};
    std::vector<std::optional<Anchor>> anchors{}; // one per origin
    DimensionGraphics graphics{};             // derived, not saved (design §5.4)
};

using EntityShape = std::variant<PointEntity, LineEntity, PolylineEntity, CircleEntity, ArcEntity,
                                 EllipseEntity, SplineEntity, DimensionEntity>;

// dimension.hpp
[[nodiscard]] double measureOf(const DimensionEntity& d, const DimStyle& style); // REQ-018-11
[[nodiscard]] std::string textOf(const DimensionEntity& d, const DimStyle& style); // prefix, R, Ø, °, override
[[nodiscard]] DimensionGraphics dimensionGraphics(const DimensionEntity& d, const DimStyle& style);
// The plane of a dimension made in this view (REQ-018-12); std::nullopt: XY.
[[nodiscard]] std::pair<Vec3, Vec3> dimensionPlane(std::optional<StandardPlane> view);
```

`StandardPlane` (`Top`, `Bottom`, `Front`, `Back`, `Left`, `Right`) é um
enum de `geom` que o `app` preenche a partir do `render::StandardView`.

O `Grip` da 017 (o tipo e o índice) desce de `modify.hpp` para
`drawing.hpp`, porque a `Anchor` o usa e `modify.hpp` já inclui
`drawing.hpp`; `gripsOf` e `stretchGrip` continuam em `modify.hpp`.

### 4.2 Os estilos (`dim_style.hpp`, `drawing.hpp`)

```cpp
struct DimStyle // REQ-018-25
{
    DimStyleId id{};
    std::string name = "Standard";
    double textHeight = 2.5;
    double arrowSize = 2.5;
    double extensionOffset = 0.625;
    double extensionBeyond = 1.25;
    double textGap = 0.625;
    int decimals = 2;      // 0 to 8
    int angleDecimals = 0; // 0 to 8
    double scale = 1.0;    // linear factor (> 0)
    std::string prefix{};
    std::string suffix{};
    bool textAbove = true; // over the dimension line, or in a gap in its middle
    friend bool operator==(const DimStyle&, const DimStyle&) = default;
};

// Drawing: the table and the current style, like the layers.
std::span<const DimStyle> dimStyles() const noexcept;
const DimStyle* findDimStyle(DimStyleId id) const;
DimStyleId currentDimStyle() const noexcept;
DimStyleId nextDimStyleId() noexcept;
// REQ-018-20, NFR-018-02: the dimensions with an anchor on `entity`.
std::span<const EntityId> dimensionsOn(EntityId entity) const;
// REQ-018-33: changes only with entities that are not dimensions, and with
// the layers; the mesh and the results look at this one (§5.8).
std::uint64_t geometryRevision() const noexcept;

// DrawingEdit
std::vector<DimStyle> stylesRemoved{}, stylesAdded{};
std::optional<std::pair<DimStyleId, DimStyleId>> currentStyle = std::nullopt;
// REQ-018-23: the copies the edit made, original and copy.
std::vector<std::pair<EntityId, EntityId>> copies{};

// dim_style.hpp — REQ-018-26 to 28; the dimensions of a changed style are
// rewritten in the same edit with their new graphics.
enum class DimStyleRefusal : std::uint8_t {
    EmptyName, NameTaken, Standard, Current, InUse, OutOfRange, UnknownStyle };
struct DimStyleProblem { DimStyleRefusal reason; std::size_t dimensions = 0; };
tl::expected<DrawingEdit, DimStyleProblem> addDimStyle(Drawing&, std::string_view name);   // copy of the current
tl::expected<DrawingEdit, DimStyleProblem> changeDimStyle(const Drawing&, const DimStyle&); // name and values
tl::expected<DrawingEdit, DimStyleProblem> deleteDimStyle(const Drawing&, DimStyleId);
tl::expected<DrawingEdit, DimStyleProblem> setCurrentDimStyle(const Drawing&, DimStyleId);
DrawingEdit assignDimStyle(const Drawing&, std::span<const EntityId>, DimStyleId);
DrawingEdit assignDimText(const Drawing&, std::span<const EntityId>, std::string_view text);
```

### 4.3 A associação (`associate.hpp`)

```cpp
// REQ-018-19: the anchor of a snapped point: the grip of `entity` at the
// point (within tol), or the intersection of the two entities.
[[nodiscard]] std::optional<Anchor> anchorAt(const Drawing& drawing, const SnapSource& snap,
                                             const Vec3& point);
// The point an anchor holds now; std::nullopt when it no longer exists.
[[nodiscard]] std::optional<Vec3> evaluate(const Drawing& drawing, const Anchor& anchor,
                                           const Vec3& near);
// REQ-018-20 to 23 (design §5.3): after `edit` was applied to `drawing`,
// the dimensions to change, as an edit to apply after it, and how many
// lost an anchor.
struct Followed { DrawingEdit edit; std::size_t disassociated = 0; };
[[nodiscard]] Followed followDimensions(const Drawing& drawing, const DrawingEdit& edit);
```

`SnapSource` é o que o `PointResolver` já sabe ao achar um snap: o modo e
uma ou duas entidades. O `ResolvedPoint` ganha `std::optional<SnapSource>
source`.

### 4.4 Medições (`measure.hpp`)

```cpp
struct DistanceReport { double distance, dx, dy, dz, angleInXY, angleFromXY; }; // REQ-018-01
struct AreaReport { double area = 0.0; double perimeter = 0.0; bool closedByChord = false; };
enum class MeasureError : std::uint8_t { NotPlanar, NoArea, NotACurve, Parallel };
[[nodiscard]] DistanceReport distanceBetween(const Vec3& a, const Vec3& b);
[[nodiscard]] tl::expected<AreaReport, MeasureError> areaOf(std::span<const Vec3> polygon);
[[nodiscard]] tl::expected<AreaReport, MeasureError> areaOf(const Entity& entity);
[[nodiscard]] tl::expected<double, MeasureError> angleBetween(const Entity& a, const Entity& b,
                                                              const Vec3& near); // REQ-018-02
```

### 4.5 A sessão e o `app`

- `Message` ganha `std::vector<double> values{}`: as medições (REQ-018-01 a
  03) e as cotas criadas levam os números; o `app` os formata
  (`DraftingController::messageText`) com as casas do estilo atual e o
  símbolo da unidade de comprimento (`setLengthUnit`, ligado ao
  `ModelController::documentChanged`).
- `CommandSession::feedPoint(const Vec3&, const std::optional<Anchor>& = {})`:
  o `DraftingController` passa a âncora do cursor (`anchorAt` do
  `ResolvedPoint::source`). Um ponto digitado não tem âncora.
- `CommandSession::setWorkPlane(std::optional<StandardPlane>)`: o
  controlador o chama quando a vista muda (`Camera::standardView()`).
- `DIMSTYLE` é um pedido ao `app` (`takeApplicationRequest`), como o LAYER,
  que mostra o dock `DimStylePanel` (`DimStyleModel`, como o `LayerModel`).
- `PropertyPanel`: para cotas, tipo, medida, estilo (combo), texto, camada,
  cor e uma linha "Associated" por origem (somente leitura).

## 5. Dados e algoritmos

### 5.1 Plano e medida

- **Plano** (REQ-018-12): `dimensionPlane` dá (normal, xAxis): Top (+Z, +X),
  Bottom (−Z, +X), Front (−Y, +X), Back (+Y, −X), Left (−X, −Y), Right (+X,
  +Y); sem vista padrão, Top. O plano passa pela primeira origem; as
  origens e o ponto da linha são projetados nele ao criar.
- **Linear**: a direção da cota é `u = cos(rotation)·x + sin(rotation)·y`
  (x = xAxis, y = normal × xAxis); a medida é |(p2 − p1)·u| × scale.
  Horizontal e vertical: rotation 0 ou π/2, escolhidas pelo cursor como o
  AutoCAD: se o ponto da linha sai do retângulo das origens pelos lados,
  vertical; por cima ou por baixo, horizontal.
- **Alinhada**: |p2 − p1| no plano × scale.
- **Angular**: o ângulo de (a − v) para (b − v) no plano, de 0 a 2π; o ponto
  do arco escolhe o setor: se ele cai fora do setor menor, a cota dá o
  replemento (360° − θ), como o REQ-018-09.
- **Raio e diâmetro**: r e 2r, do centro ao ponto da curva.
- **Texto** (`textOf`): a medida com `decimals` (ou `angleDecimals` e "°"),
  o prefixo "R" ou "Ø" nas radiais, depois prefixo e sufixo do estilo; o
  texto do usuário substitui tudo, com "<>" trocado pela medida formatada.
  A formatação é a de `std::to_chars` fixo, ponto decimal, sem
  separador de milhar, e "-0" vira "0".

### 5.2 Estilos e geometria derivada

- A tabela vive no `Drawing` como as camadas: `m_dimStyles` ordenado por ID,
  "Standard" (ID 0) sempre presente, `m_currentDimStyle`, IDs nunca
  reusados. `apply` e `revert` tratam `stylesRemoved/Added` e
  `currentStyle` como fazem com as camadas.
- `changeDimStyle` devolve a troca do estilo e, no mesmo `DrawingEdit`, cada
  cota do estilo removida e acrescentada com a `graphics` refeita: um passo
  do desfazer, e nenhum redesenho perde o estilo (REQ-018-26).
- As recusas do REQ-018-27 são checadas antes de montar a edição.

### 5.3 Associação e `followDimensions`

O `SessionContext::apply` de cada comando faz: `drawing.apply(edit)`, depois
`f = followDimensions(drawing, edit)`; se `f.edit` não estiver vazia,
`drawing.apply(f.edit)` e `edit.append(f.edit)`, e a mensagem
`Disassociated` com `f.disassociated`. `followDimensions`:

1. **As cotas a olhar.** As do edit (acrescentadas) e as que têm âncora numa
   entidade removida ou acrescentada pelo edit (`dimensionsOn`, um índice
   `EntityId → cotas` mantido no `insert`/`erase` do `Drawing`; custo
   proporcional às cotas tocadas, NFR-018-02).
2. **Cópias** (REQ-018-23). Uma cota que é a cópia de outra
   (`edit.copies`) troca a entidade de cada âncora pela cópia dela no mesmo
   edit; sem cópia, a âncora vai embora.
3. **Linhagem** (REQ-018-21). Se a entidade da âncora foi removida e não
   voltou, ou foi dividida (`Derivation::Piece`), ou absorvida (`Joined`),
   as candidatas são a entidade que ficou com o ID e as peças derivadas
   dela (ou a que absorveu). A âncora vai para a candidata cujo ponto do
   mesmo tipo (`gripsOf`, ou a interseção, ou o ponto radial) está mais
   perto da origem de antes; sem nenhuma, desassocia (REQ-018-22).
4. **Avaliação** (REQ-018-20). Cada âncora dá o ponto novo (`evaluate`); a
   interseção é a mais próxima da origem anterior. Se o ponto não existe
   mais, a âncora sai e a origem fica.
5. **Cota movida sozinha.** Uma cota acrescentada pelo edit cuja âncora, no
   desenho de agora, dá um ponto diferente da origem (a cota foi movida sem
   a entidade) perde essa âncora, como o AutoCAD.
6. **Arrasto.** Quando as origens mudam por âncora, o ponto da linha e o
   texto seguem: na linear e na alinhada, a distância com sinal da linha às
   origens fica a mesma; na angular, o raio do arco; nas radiais, a direção
   e a distância do texto ao centro.
7. **Geometria.** Toda cota acrescentada ou mudada sai com a `graphics`
   refeita pelo estilo dela.

Uma cota cujas origens e estilo não mudam não entra no edit (REQ-018-20).
O `Drawing::restore` (abrir um projeto) refaz a geometria de todas.

### 5.4 Geometria derivada (`dimensionGraphics`)

No sistema do plano (x = xAxis, y = normal × xAxis, origem na primeira
origem), em unidades do desenho:

- **Linhas de chamada**: de cada origem até a linha de cota, começando
  `extensionOffset` depois da origem e passando `extensionBeyond` da linha.
- **Linha de cota** entre os pés das chamadas, com uma seta em cada ponta
  (triângulo de comprimento `arrowSize` e base `arrowSize/3`). Angular: o
  arco de raio |line − vértice|, aproximado com flecha de 1e-3 ×
  `textHeight`; radiais: do centro (diâmetro: de lado a lado) até a curva e
  ao texto.
- **Cabe ou não** (REQ-018-14): se o comprimento da linha é menor que
  2·arrowSize + largura do texto + 2·textGap, as setas vão para fora (com um
  prolongamento de arrowSize) e o texto, sem `textAt`, vai para depois da
  segunda chamada.
- **Texto**: no meio da linha, `textGap` acima dela (`textAbove`) ou no meio
  com a linha interrompida; a direção de leitura é a da linha, trocada de
  sentido se apontaria para a esquerda (x < 0, ou x = 0 e y < 0) para nunca
  ficar de cabeça para baixo (REQ-018-13). `textAngle` gira a direção.
- **Espelho** (REQ-018-16): `transformed` reflete os pontos; o plano é
  refeito com a normal e o xAxis girados pela parte própria (a normal não é
  invertida), então o texto refeito continua legível.

### 5.5 Fonte de traços

- `strokeGlyph(char32_t)`: polilinhas numa grade de 6 × 10 (altura das
  maiúsculas 9, descendentes até −2) e o avanço; ASCII 32–126, mais °, ±, Ø,
  ², ³ e µ; um caractere fora disso vira "?".
- `strokeText(text, height) -> {segments, width}`: os glifos escalados por
  height/9, um após o outro, com espaçamento de 1/6 da altura.
- Os dados são escritos para este projeto, à mão, numa tabela em
  `stroke_font.cpp` (licença MIT do projeto).

### 5.6 Medições

- **Distância** (REQ-018-01): os incrementos; o ângulo no XY é
  `atan2(dy, dx)` em [0°, 360°); o ângulo com o XY é `atan2(dz, √(dx²+dy²))`.
- **Área de pontos**: o polígono precisa ser plano (distância ao plano
  médio, pela normal de Newell, ≤ 1e-9 × diagonal); a área é |normal de
  Newell|/2 e o perímetro soma os lados (fechado).
- **Área de entidade**: círculo πr², elipse πab, arco e arco de elipse pelo
  setor mais o triângulo da corda (fechado pela corda, com o aviso);
  polilinha pela área de Newell dos vértices mais os segmentos circulares
  dos bulges (r²(θ − sin θ)/2 com sinal); spline pela fórmula de Green na
  curva (`Curve`, quadratura de Gauss de 16 pontos por vão de nós, a
  1e-9 relativo). O perímetro é o comprimento da curva (015), mais a corda
  se aberta.
- **Totais** (REQ-018-03): Add e Subtract somam ou subtraem cada área ao
  total, mostrado depois de cada uma.

### 5.7 Os comandos de cota

Cada um é uma `DraftCommand` como as da 016:

- DIMLINEAR e DIMALIGNED: `FirstOrigin` (Enter: `SelectObject`, que aceita
  linha, trecho de polilinha ou arco pelas pontas), `SecondOrigin`,
  `DimensionLine` com as opções Text (`DimText`), Angle (`TextAngle`) e,
  na linear, Horizontal, Vertical e Rotated (`DimRotation`).
- DIMANGULAR: `SelectArcLineOrVertex` (Enter: vértice e dois pontos), a
  segunda linha se a primeira for linha, e `ArcLocation`.
- DIMRADIUS e DIMDIAMETER: `SelectArcOrCircle` (pick, InputKind Pick) e
  `DimensionLine`.
- A pré-visualização é a cota com a `graphics` (fantasma).
- DIMREASSOCIATE: escolher cotas e, para cada origem, um ponto com snap
  (Enter: pula); DIMDISASSOCIATE: escolher cotas, todas as âncoras saem.

As origens dadas por objeto ganham âncoras `Grip` (pontas) ou `Radial`.

### 5.8 Revisão da geometria (REQ-018-33)

O `Drawing` ganha uma segunda revisão, `geometryRevision`, dada e devolvida
como a `revision` (uma pilha), mas que só avança num `apply` que mexe em
entidades que não são cotas ou nas camadas. O aviso de malha desatualizada
(009) e o `AnalysedState` (011) passam a usá-la; nenhum outro usuário da
`revision` muda (a tela continua a redesenhar por ela).

### 5.9 Formato (versão 3)

- `drawing.entities[]` ganha o tipo `"dimension"`: `kind`, `normal`,
  `xAxis`, `origins`, `line`, `rotation`, `textAt` (ou null), `textAngle`
  (ou null), `text`, `style`, `anchors` (null ou {`kind`, `entity`, `grip`,
  `index`, `other`, `angle`}). A `graphics` não é gravada.
- `drawing.dimStyles[]` (os campos do `DimStyle`) e
  `drawing.currentDimStyle`.
- `migrate`: `fromVersion2` põe `dimStyles` só com o "Standard" e
  `currentDimStyle` 0. O binário usa a mesma árvore (ADR 0013), então muda
  só a versão.
- A leitura confere: estilo existente, número de âncoras = de origens,
  âncoras para entidades existentes e não cotas, e os mesmos limites do
  REQ-018-27; um erro dá o ponteiro, como na 014.

## 6. Fluxo

```
cursor ─► PointResolver.resolve ─► ResolvedPoint{point, snap, source}
clique ─► DraftingController ─► anchorAt(source) ─► CommandSession.feedPoint(point, anchor)
            └─► DimLinearCommand ─► Context.apply(cota nova, com graphics)

edição qualquer (MOVE, grip, TRIM…) ─► SessionContext.apply(edit)
     ├─► Drawing.apply(edit)
     └─► followDimensions(drawing, edit) ─► Drawing.apply(f.edit); edit.append(f.edit)
                                            └─► mensagem Disassociated (n)
fim do comando ─► takeFinishedEdits ─► DrawingUndoCommand (um passo, com as cotas)

DIMSTYLE ─► dock DimStylePanel ─► DimStyleModel ─► changeDimStyle ─► DrawingUndoCommand
```

## 7. Tratamento de erros

| Situação | Comportamento | Requisito |
|----------|---------------|-----------|
| Área de pontos ou entidade não plana; menos de três pontos | `NotPlanar` / `NoArea`, mensagem; o pedido se repete | REQ-018-04 |
| Área de entidade aberta | Calculada pela corda, com a mensagem `ClosedByChord` | REQ-018-04 |
| Ângulo entre linhas paralelas; objeto que não é linha, arco ou círculo | `Parallel` / `NotACurve`, mensagem; o pedido se repete | REQ-018-02, 09 |
| Origens iguais (medida nula) numa cota linear ou alinhada | `ZeroLength`, a segunda origem é pedida de novo | REQ-018-07, 08 |
| Entidade associada apagada; ponto que deixou de existir | Só a origem desassocia; a contagem em `Disassociated` | REQ-018-22 |
| Cotas na seleção de TRIM, EXTEND, OFFSET, FILLET, CHAMFER, JOIN, EXPLODE | Ficam de fora, com `DimensionsSkipped` e o número | REQ-018-16 |
| Estilo: nome vazio ou repetido, "Standard", atual, em uso, valor fora do intervalo | `DimStyleProblem`, mensagem na barra e no console; nada muda | REQ-018-27 |
| Cotas na seleção de uma atribuição | Deixadas de fora, como as entidades de camadas bloqueadas | REQ-018-18 |
| Projeto da versão 4 ou mais; cota com estilo, âncora ou valor inválido | Recusado com o ponteiro, como na 014 | REQ-018-29, 30 |
| Caractere fora da fonte no texto da cota | Desenhado como "?" | REQ-018-13 |

## 8. Estratégia de testes

| Teste | Tipo | Requisito | Referência/tolerância |
|-------|------|-----------|-----------------------|
| `test_measure.cpp`: distância e os dois ângulos; área e perímetro de polígonos (convexo, côncavo, em 3D), círculo, elipse, arco (corda), polilinha com bulges dos dois sinais, spline fechada; não plano; longe da origem | unitário | REQ-018-01 a 04, NFR-018-01 | 1e-12 relativo (fórmulas fechadas); spline e elipse 1e-9; 1e-9 × diagonal em 1e6 |
| `test_measure_commands.cpp`: DIST, MEASUREGEOM (as quatro opções e Exit) e AREA (pontos, Object, Add, Subtract) pela sessão; valores nas mensagens; nenhum edit | unitário | REQ-018-01 a 05 | como acima |
| `test_stroke_font.cpp`: todo caractere de 32 a 126 e os especiais tem glifo dentro da grade; largura somada; "?" para o desconhecido | unitário | REQ-018-13 | exato |
| `test_dimension.cpp`: medida e texto dos cinco tipos (decimais, escala, prefixo, sufixo, "<>", R e Ø, replemento); o plano de cada vista; a geometria derivada: chamadas com afastamento e prolongamento, setas, texto legível nas seis vistas e depois do espelho, setas para fora quando não cabe | unitário | REQ-018-06, 11 a 14, 16 | 1e-12 |
| `test_dimension_commands.cpp`: cada comando por pontos e por objeto, com as opções; a pré-visualização; `ZeroLength`; uma cota por passo do desfazer | unitário | REQ-018-07 a 10, 33 | 1e-12 |
| `test_dim_style.cpp`: criar (cópia do atual), renomear, mudar, apagar, tornar atual, as recusas; as cotas do estilo refeitas no mesmo edit; desfazer | unitário | REQ-018-25 a 28 | exato |
| `test_associate.cpp`: `anchorAt` de cada snap; uma cota nas pontas de uma linha segue MOVE, grip, ROTATE, SCALE e TRIM; a linhagem do TRIM no meio, EXPLODE e JOIN; o apagamento desassocia só a origem; a cota movida sozinha perde a âncora; as cópias (COPY, MIRROR, ARRAYRECT) se associam às cópias; a interseção; o raio segue o círculo escalado; cotas não tocadas ficam fora do edit | unitário | REQ-018-16, 19 a 24 | 1e-12 |
| `test_dimension_edit.cpp`: os comandos de corte, offset, cantos, JOIN e EXPLODE deixam as cotas de fora com a contagem; snaps, `EdgeSet` e `meshLines` ignoram as cotas; `geometryRevision` não muda numa edição só de cotas | unitário | REQ-018-16, 18, 33 | exato |
| `test_project_v3.cpp` (io): projeto com cotas, estilos e âncoras nos dois formatos, idêntico na volta; `frame_v2` convertido (só o "Standard"); versão 4 recusada; os erros de leitura com o ponteiro | unitário | REQ-018-29, 30 | bytes iguais |
| `test_drawing_detail.cpp`, `test_drawing_picker.cpp` (render): triângulos das setas no buffer; a seleção de uma cota pelo texto e pela linha, por janela e cruzamento | unitário | REQ-018-13, 15 | pixels |
| `test_dimensions.cpp` (app_widgets): os menus e os textos; o dock DIMSTYLE com as recusas e o desfazer; as propriedades de uma cota (estilo e texto editáveis); uma atribuição deixa as cotas de fora; uma cota nova não avisa malha desatualizada; as unidades nas medições | integração | REQ-018-05, 17, 18, 26, 32, 33 | exato |
| `bench_dimensions.cpp`: 100 mil trechos e 10 mil cotas associadas; a edição de uma entidade e o MOVE de todas, com e sem cotas; a geometria das 10 mil cotas | benchmark | NFR-018-02, 03 | Release, o melhor de três |
| Roteiro manual (AC-8) | manual | REQ-018-01 a 33, NFR-018-03 | 30 FPS |

## 9. Alternativas consideradas

| Alternativa | Por que foi descartada |
|-------------|------------------------|
| Texto pelo `QPainter` na sobreposição de tela | O texto não ficaria no plano da cota em 3D nem em perspectiva, a largura não seria conhecida em `geom` (o REQ-018-14 e a seleção precisam dela), e o `geom` não pode usar Qt. |
| Contornos de glifos de uma fonte do sistema (QRawFont) triangulados | Depende das fontes de cada plataforma (resultado diferente nas três), precisa de triangulação com buracos que só chega na 022, e também deixa a largura fora do `geom`. |
| Fonte Hershey | Os dados têm uma nota de distribuição própria, não a MIT; a fonte própria, só com os caracteres necessários, evita a dúvida e é pequena. |
| Guardar só os dados e calcular a geometria na hora de desenhar | `segmentsOf(entity)` e a seleção precisariam do estilo (do `Drawing`) em todas as chamadas; com a geometria derivada na entidade, todo o caminho existente das linhas serve, e a 020 exporta o "bloco" da cota direto. |
| Associação por referência viva (ponteiros ou callbacks no `Drawing`) | Quebraria o `Drawing` como valor e o desfazer por `DrawingEdit`; a função pura `followDimensions` cai no mesmo edit do comando. |
| Revisão única do desenho | Uma cota nova deixaria a malha e os resultados desatualizados, contra o REQ-018-33. |

## 10. Riscos e mitigação

- **Cada visita do `EntityShape` precisa do caso novo.** → O compilador
  aponta as `std::visit` sem o caso; a T01 da 018 acrescenta o tipo com os
  casos triviais (sem curva, fora dos cortes) e os testes de cada módulo
  conferem que a cota é ignorada onde deve.
- **A linhagem pode não deixar claro para qual peça vai uma âncora.** → A
  regra do mais perto do ponto de antes (§5.3) é determinística e testada
  em cada comando da 017; o pior caso desassocia, com o aviso.
- **A fonte própria pode sair feia ou incompleta.** → A grade é a das fontes
  de traço clássicas (simplex); os testes conferem a cobertura dos
  caracteres, e o roteiro manual confere a leitura.
- **NFR-018-02 com o MOVE de tudo** (10 mil cotas refeitas). → O índice
  `dimensionsOn` e o refazer só das cotas tocadas; o benchmark mede, e a
  geometria derivada é linear no número de traços.
- **Formato versão 3 e arquivos antigos.** → A migração em um passo
  (`fromVersion2`), com os `frame_v1` e `frame_v2` dos testes ainda abrindo.

## 11. Novas dependências

Nenhuma.
