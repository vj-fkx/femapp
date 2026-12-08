# Design — 016 drafting-entities

Status: aprovado · Data: 2026-12-05
Requisitos: [requirements.md](requirements.md)

## 1. Resumo da abordagem

A 015 deixou a base pronta: tudo o que lê o desenho passa pela `Curve`. Esta
feature acrescenta quatro coisas.

1. **Curvas e entidades novas em `geom`.**
   - `ArcCurve` (círculo e arco), `EllipseCurve` e `NurbsCurve`.
   - A `PolylineCurve` passa a ter pedaços em arco (*bulge*).
   - As entidades guardam os dados no formato do DXF, para a 020 ler e
     gravar sem conversão: centro, raio, normal e ângulos no sistema da
     entidade (o *arbitrary axis* do DXF), e a NURBS com nós e pesos.
   - Os arcos têm caminhos exatos: comprimento, parâmetro por comprimento,
     ponto mais próximo, interseção com retas e com outros arcos, e
     aproximação. A elipse e a spline usam o caminho geral da 015.
2. **Comandos, snaps, rastreamento polar e entrada dinâmica em `geom`.**
   - O `CommandSession` deixa de ser um bloco só: cada comando vira uma
     máquina de estados própria atrás de uma interface pequena.
   - As construções (arco por três pontos, spline por pontos de passagem,
     polígono…) são funções puras em `construction.hpp`.
   - O `PointResolver` ganha os snaps novos e o rastreamento polar.
   - Uma classe `DynamicInput` interpreta as caixas junto ao cursor e
     devolve o texto que a linha de comando entenderia.
3. **Camadas e cor no `Drawing`.**
   - Uma tabela de camadas com IDs estáveis e a camada atual.
   - Cada entidade aponta para uma camada e tem uma cor opcional.
   - As mudanças de camada viajam no mesmo `DrawingEdit`, então o desfazer
     do `app` não muda.
4. **Os usuários.**
   - O `meshLines` divide qualquer curva.
   - O arquivo de projeto passa à versão 2, com a migração da 1.
   - O `render` desenha as curvas com o nível de detalhe da tela e as cores
     das camadas.
   - O `app` ganha o painel de camadas, as propriedades das entidades, os
     botões POLAR e DYN e as caixas da entrada dinâmica.

## 2. Verificação da constituição

| Princípio | Atende? | Observação |
|-----------|---------|------------|
| Multiplataforma (§2) | Sim | C++20, Eigen e Qt Widgets, já no projeto. As teclas F10 e F12 passam por `QAction`; no macOS, a documentação lembra que elas podem pedir a tecla Fn. |
| GPU somente via QRhi (§3) | Sim | O `DrawingGpu` continua com os buffers de linhas atuais. As curvas viram trechos na CPU (§5.7), sem shader novo. |
| Camadas / `core` sem Qt (§4) | Sim | Entidades, curvas, camadas, comandos, snaps, polar e `DynamicInput` ficam em `geom`, sem Qt (REQ-016-37). O `mesher` continua dependendo só de `core` e `geom`. Os headers de `geom` seguem sem OCCT (`check_no_occt_in_public_headers`). |
| Correção numérica (§5) | Sim | Os caminhos exatos dos arcos são conferidos contra fórmulas fechadas, e a elipse e a spline contra referências independentes (§8), com as tolerâncias nos testes. Tudo é feito relativo a um ponto da entidade, como na 015, e verificado transladado para 1e6 (NFR-016-03). O AC-7 compara o arco malhado com a solução de referência da 008b. |
| Simplicidade / dependências (§7) | Sim | Nenhuma dependência nova. A NURBS é própria (de Boor e Piegl e Tiller), sem OCCT (ADR 0014). Rasterizar a curva na GPU foi descartado (§9). |

## 3. Módulos e arquivos afetados

| Módulo | Arquivo | Novo/Alterado | Responsabilidade |
|--------|---------|---------------|------------------|
| geom | `include/fem/geom/drawing.hpp`, `drawing.cpp` | alterado | As entidades novas, o *bulge* da polilinha, `layer` e `color` na `Entity`, a tabela de camadas, a camada atual e as mudanças de camada no `DrawingEdit` (REQ-016-01 a 04, 22, 23, 27) |
| geom | `include/fem/geom/plane_frame.hpp`, `plane_frame.cpp` | novo | O sistema de eixos de uma normal (o *arbitrary axis* do DXF) (§5.1) |
| geom | `include/fem/geom/curve.hpp`, `curve.cpp`, `arc_curve.cpp`, `ellipse_curve.cpp`, `nurbs_curve.cpp` | alterado / novo | `ArcCurve`, `EllipseCurve`, `NurbsCurve`; `PolylineCurve` com arcos; `curveOf` para todas (REQ-016-05) |
| geom | `curve_length.cpp`, `curve_closest.cpp`, `curve_intersection.cpp`, `curve_division.cpp` | alterado | Os caminhos exatos dos arcos (§5.3) |
| geom | `include/fem/geom/construction.hpp`, `construction.cpp` | novo | As construções puras dos comandos (§5.4), com as recusas do REQ-016-06 |
| geom | `include/fem/geom/commands.hpp`, `commands.cpp`, `draw_commands.cpp`, `edit_commands.cpp` | alterado / novo | `CommandSession` com uma `DraftCommand` por comando, e os comandos novos (REQ-016-07 a 14, 29) |
| geom | `include/fem/geom/command_input.hpp`, `command_input.cpp` | alterado | Os nomes novos (CIRCLE, ARC, ELLIPSE, SPLINE, RECTANG, POLYGON, LAYER) e o prefixo `#` (REQ-016-21) |
| geom | `include/fem/geom/point_resolver.hpp`, `point_resolver.cpp` | alterado | Os snaps de centro, perpendicular, tangente e mais próximo, o rastreamento polar, as camadas invisíveis e o pré-filtro das curvas (REQ-016-15 a 19, 25) |
| geom | `include/fem/geom/dynamic_input.hpp`, `dynamic_input.cpp` | novo | A interpretação das caixas junto ao cursor (REQ-016-20, 21) |
| mesher | `include/fem/mesher/line_mesher.hpp`, `line_mesher.cpp` | alterado | Os pedaços curvos, as interseções gerais, a divisão pelo comprimento, o mínimo de três elementos nas fechadas e o `segment` como pedaço da entidade (REQ-016-31 a 34) |
| io | `include/fem/io/project.hpp`, `project_model.cpp`, `project_migration.cpp`, `binary_format.hpp` | alterado | A versão 2: as entidades novas, as camadas, a cor e a migração da 1 (REQ-016-35, 36) |
| render | `drawing_gpu.cpp`, `drawing_picker.cpp`, `selection_overlay.cpp`, `viewport.cpp` | alterado | O nível de detalhe das curvas, as cores e o esmaecido, as camadas invisíveis e bloqueadas, os marcadores novos, a linha polar e as caixas da entrada dinâmica (REQ-016-17, 18, 20, 25, 28, 30) |
| app | `drafting_controller.*`, `main_window.cpp`, `drafting_settings_dialog.*` | alterado | Os comandos novos, F10 e F12, os modos de snap, o incremento polar e as teclas para a entrada dinâmica |
| app | `layer_panel.*`, `layer_model.*` | novo | O dock das camadas (REQ-016-24) |
| app | `property_panel.cpp`, `fields.*` | alterado | As propriedades das entidades (REQ-016-26) |
| app | `section_geometry.cpp` | alterado | As polilinhas com arcos aproximadas ao ler uma seção desenhada (§5.6) |
| tests | `unit/geom/test_arc_curve.cpp`, `test_ellipse_curve.cpp`, `test_nurbs_curve.cpp`, `test_construction.cpp`, `test_draw_commands.cpp`, `test_layers.cpp`, `test_dynamic_input.cpp`; `test_point_resolver.cpp`, `test_curve_algorithms.cpp` | novo / alterado | §8 |
| tests | `unit/mesher/test_line_mesher.cpp`, `unit/setup/test_curved_frame.cpp`, `unit/io/test_project_*.cpp`, `data/project/*_v2.*` | alterado / novo | §8 |
| tests | `perf/bench_drafting.cpp`, `perf/bench_line_mesh.cpp` | alterado | O desenho misto (NFR-016-01, 02) |
| specs | `architecture.md` | alterado | §3a (entidades, camadas, comandos), §5 (o painel de camadas e a entrada dinâmica) e §6 (a versão 2) |

## 4. Interfaces públicas

```cpp
// fem/geom/drawing.hpp — REQ-016-01 to 04, 22, 23
namespace fem::geom {

// REQ-016-01: the full circle. The plane is the one of `normal` through
// `center`; its axes come from planeFrame(normal) (§5.1).
struct CircleEntity { Vec3 center; double radius = 1.0; Vec3 normal = Vec3::UnitZ(); };
// REQ-016-01: from startAngle to endAngle, counterclockwise about `normal`,
// in radians from the x axis of planeFrame(normal); 0 < sweep <= 2 pi.
struct ArcEntity { Vec3 center; double radius = 1.0; Vec3 normal = Vec3::UnitZ();
                   double startAngle = 0.0; double endAngle = 0.0; };
// REQ-016-02: the DXF ELLIPSE: `majorAxis` from the center to the end of the
// major axis (perpendicular to `normal`), `ratio` in (0, 1], the eccentric
// anomaly from `startParameter` to `endParameter` (0 and 2 pi: closed).
struct EllipseEntity { Vec3 center; Vec3 majorAxis = Vec3::UnitX(); double ratio = 1.0;
                       Vec3 normal = Vec3::UnitZ(); double startParameter = 0.0;
                       double endParameter = 2.0 * std::numbers::pi; };
// REQ-016-03: a NURBS. Open: clamped knots (size = points + degree + 1).
// Closed: periodic, the first `degree` points repeated at the end, uniform
// knots. `weights` empty means all 1. `fitPoints` are the points the user
// gave when it was made by Fit (the curve passes through them).
struct SplineEntity { int degree = 3; std::vector<Vec3> controlPoints; std::vector<double> knots;
                      std::vector<double> weights; std::vector<Vec3> fitPoints; bool closed = false; };

// REQ-016-04: bulges[k] = tan(sweep / 4) of the piece k (0: straight; > 0:
// counterclockwise about `normal`); empty means all straight, as today.
struct PolylineEntity { std::vector<Vec3> vertices; bool closed = false;
                        std::vector<double> bulges; Vec3 normal = Vec3::UnitZ(); };

using EntityShape = std::variant<PointEntity, LineEntity, PolylineEntity, CircleEntity,
                                 ArcEntity, EllipseEntity, SplineEntity>;

// REQ-016-22, 23
enum class LayerId : std::uint32_t {}; // LayerId{0} is the layer "0"
struct Color { std::uint8_t r = 255; std::uint8_t g = 255; std::uint8_t b = 255; };
struct Layer { LayerId id{}; std::string name; Color color; bool visible = true; bool locked = false; };

struct Entity
{
    EntityId id{};
    EntityShape shape;
    LayerId layer{};            // REQ-016-23
    std::optional<Color> color; // nullopt: the color of the layer
};

// REQ-016-27: a layer change rides in the same edit as the entities.
struct DrawingEdit
{
    std::vector<Entity> removed;
    std::vector<Entity> added;
    std::vector<Layer> layersRemoved; // a layer renamed or recolored: out with
    std::vector<Layer> layersAdded;   // the old one, in with the new, same id
    std::optional<std::pair<LayerId, LayerId>> current; // before, after
    // empty(), append() as today, covering the new fields
};

class Drawing
{
public:
    // ... as today ...
    [[nodiscard]] std::span<const Layer> layers() const noexcept;    // in creation order
    [[nodiscard]] const Layer* findLayer(LayerId id) const;
    [[nodiscard]] const Layer* findLayer(std::string_view name) const; // case-insensitive
    [[nodiscard]] LayerId currentLayer() const noexcept;
    [[nodiscard]] LayerId nextLayerId() noexcept;
    [[nodiscard]] Color colorOf(const Entity& entity) const; // own or the layer's
    [[nodiscard]] bool visible(const Entity& entity) const;   // its layer is visible
    [[nodiscard]] bool editable(const Entity& entity) const;  // visible and not locked
    // REQ-014-03, 016-35: the whole drawing of a project.
    void restore(std::vector<Entity> entities, std::vector<Layer> layers, LayerId current,
                 std::uint64_t lastId);
};

// REQ-016-24: the edits of the layer panel, checked against the drawing;
// std::unexpected with the reason (and the count of entities for Delete).
enum class LayerRefusal : std::uint8_t { EmptyName, NameTaken, LayerZero, HasEntities,
                                         CurrentLayer, UnknownLayer };
struct LayerProblem { LayerRefusal reason; std::size_t entities = 0; };
[[nodiscard]] tl::expected<DrawingEdit, LayerProblem> addLayer(Drawing&, std::string_view name, Color);
[[nodiscard]] tl::expected<DrawingEdit, LayerProblem> renameLayer(const Drawing&, LayerId, std::string_view);
[[nodiscard]] tl::expected<DrawingEdit, LayerProblem> deleteLayer(const Drawing&, LayerId);
[[nodiscard]] tl::expected<DrawingEdit, LayerProblem> changeLayer(const Drawing&, const Layer& changed);
[[nodiscard]] tl::expected<DrawingEdit, LayerProblem> setCurrentLayer(const Drawing&, LayerId);
// REQ-016-26, 27: the entities moved to `layer` or given `color`.
[[nodiscard]] DrawingEdit assignLayer(const Drawing&, std::span<const EntityId>, LayerId);
[[nodiscard]] DrawingEdit assignColor(const Drawing&, std::span<const EntityId>, std::optional<Color>);

// REQ-016-30: the approximation of an entity for the screen and the picking,
// with chords within `sag` of the curve (segmentsOf keeps the relative sag
// of the 015).
[[nodiscard]] std::vector<Segment> segmentsOf(const Entity& entity, double sag);

} // namespace fem::geom
```

```cpp
// fem/geom/plane_frame.hpp — §5.1
namespace fem::geom {
struct PlaneFrame { Vec3 x; Vec3 y; Vec3 z; };
// The DXF arbitrary axis algorithm: z = normal / |normal|; x = Wy x z when
// |z.x| < 1/64 and |z.y| < 1/64, else Wz x z (normalized); y = z x x.
[[nodiscard]] PlaneFrame planeFrame(const Vec3& normal);
}
```

```cpp
// fem/geom/curve.hpp — REQ-016-05
namespace fem::geom {

enum class CurveKind : std::uint8_t { Line, Polyline, Arc, Ellipse, Spline, Other };

// Circle and arc. t is the angle (radians) in planeFrame(normal), on
// [start, start + sweep]; a circle is [0, 2 pi] and closed.
class ArcCurve final : public Curve
{
public:
    ArcCurve(const Vec3& center, double radius, const Vec3& normal, double start, double sweep);
    [[nodiscard]] const Vec3& center() const noexcept;
    [[nodiscard]] double radius() const noexcept;
    [[nodiscard]] const PlaneFrame& frame() const noexcept;
    [[nodiscard]] double sweep() const noexcept;
    // ... the Curve overrides ...
};

// Ellipse and elliptical arc: t is the eccentric anomaly.
class EllipseCurve final : public Curve { /* center(), majorAxis(), minorAxis(), frame() */ };

// NURBS by de Boor; breaks at the knots of multiplicity >= degree.
class NurbsCurve final : public Curve
{
public:
    NurbsCurve(int degree, std::vector<Vec3> points, std::vector<double> knots,
               std::vector<double> weights, bool closed);
    // ... the Curve overrides; derivatives of the rational curve ...
};

// A polyline whose piece k may be an arc (bulges); the vertex k at t = k.
class PolylineCurve final : public Curve
{
public:
    PolylineCurve(std::vector<Vec3> vertices, bool closed, std::vector<double> bulges = {},
                  const Vec3& normal = Vec3::UnitZ());
    [[nodiscard]] bool straight(std::size_t k) const noexcept;
    [[nodiscard]] LineCurve pieceAt(std::size_t k) const; // straight pieces only
    [[nodiscard]] ArcCurve arcAt(std::size_t k) const;    // arc pieces only
    // ... locate, vertices, pieceCount as in the 015 ...
};

// The center of a circle, arc, ellipse, or of each arc piece of a polyline
// (REQ-016-16): the snaps read it without knowing the kind.
[[nodiscard]] std::vector<Vec3> centersOf(const Entity& entity);

} // namespace fem::geom
```

```cpp
// fem/geom/construction.hpp — REQ-016-06 to 13: pure constructions, the
// tolerance being the drawing's. std::unexpected says why it was refused.
namespace fem::geom {

enum class ConstructionError : std::uint8_t { ZeroLength, Collinear, Coincident, BadRatio,
                                               TooFewPoints, OutOfPlane, BadSides, BadAngle };
template <typename T> using Constructed = tl::expected<T, ConstructionError>;

[[nodiscard]] Constructed<CircleEntity> circleCenterRadius(const Vec3& c, double r, const Vec3& normal, double tol);
[[nodiscard]] Constructed<CircleEntity> circleTwoPoints(const Vec3& a, const Vec3& b, double tol);
[[nodiscard]] Constructed<CircleEntity> circleThreePoints(const Vec3& a, const Vec3& b, const Vec3& c, double tol);

[[nodiscard]] Constructed<ArcEntity> arcThreePoints(const Vec3& start, const Vec3& through, const Vec3& end, double tol);
[[nodiscard]] Constructed<ArcEntity> arcStartCenterEnd(const Vec3& s, const Vec3& c, const Vec3& e, double tol);
[[nodiscard]] Constructed<ArcEntity> arcStartCenterAngle(const Vec3& s, const Vec3& c, double angle, double tol);
[[nodiscard]] Constructed<ArcEntity> arcStartCenterChord(const Vec3& s, const Vec3& c, double chord, double tol);
[[nodiscard]] Constructed<ArcEntity> arcStartEndRadius(const Vec3& s, const Vec3& e, double r, double tol);
[[nodiscard]] Constructed<ArcEntity> arcStartEndAngle(const Vec3& s, const Vec3& e, double angle, double tol);
[[nodiscard]] Constructed<ArcEntity> arcStartEndDirection(const Vec3& s, const Vec3& e, const Vec3& tangent, double tol);

[[nodiscard]] Constructed<EllipseEntity> ellipseAxisEnds(const Vec3& a, const Vec3& b, double otherHalf, double tol);
[[nodiscard]] Constructed<EllipseEntity> ellipseCenter(const Vec3& c, const Vec3& axisEnd, double otherHalf, double tol);
[[nodiscard]] Constructed<EllipseEntity> ellipseArc(EllipseEntity full, double startAngle, double endAngle);

[[nodiscard]] Constructed<SplineEntity> splineThroughPoints(std::span<const Vec3> fit, bool closed, double tol);
[[nodiscard]] Constructed<SplineEntity> splineControlPoints(std::span<const Vec3> cv, int degree, bool closed, double tol);

[[nodiscard]] Constructed<PolylineEntity> rectangle(const Vec3& corner, const Vec3& opposite, double tol);
enum class PolygonFit : std::uint8_t { Inscribed, Circumscribed };
[[nodiscard]] Constructed<PolylineEntity> polygonCenter(int sides, const Vec3& c, const Vec3& radiusPoint, PolygonFit, double tol);
[[nodiscard]] Constructed<PolylineEntity> polygonEdge(int sides, const Vec3& a, const Vec3& b, double tol);

// REQ-016-13: the bulge of the arc from `from` to `to` tangent to `tangent`
// at `from`, and of the arc through `through`, in the plane of `normal`.
[[nodiscard]] Constructed<double> tangentBulge(const Vec3& from, const Vec3& tangent, const Vec3& to, const Vec3& normal, double tol);
[[nodiscard]] Constructed<double> threePointBulge(const Vec3& from, const Vec3& through, const Vec3& to, const Vec3& normal, double tol);

} // namespace fem::geom
```

```cpp
// fem/geom/commands.hpp — REQ-016-07 to 14 (additions)
namespace fem::geom {

enum class CommandName : std::uint8_t { Point, Line, Pline, Move, Copy, Erase, Undo, Redo,
                                        Circle, Arc, Ellipse, Spline, Rectang, Polygon, Layer };

// New prompts and options; the letters are the AutoCAD ones (§5.5).
enum class PromptId : std::uint8_t { /* today's, then */ CenterPoint, Radius, Diameter,
    FirstDiameterPoint, SecondDiameterPoint, FirstCirclePoint, SecondCirclePoint, ThirdCirclePoint,
    ArcStart, ArcSecond, ArcEnd, ArcCenter, IncludedAngle, ChordLength, ArcRadius, TangentDirection,
    AxisEnd, OtherAxisEnd, OtherHalfAxis, StartAngle, EndAngle,
    FirstFitPoint, NextFitPoint, FirstControlPoint, NextControlPoint, SplineDegree,
    FirstCorner, OtherCorner, SideCount, PolygonCenter, PolygonRadius, EdgeStart, EdgeEnd,
    ArcSegmentEnd, ArcSegmentSecond, ArcSegmentThird };
enum class OptionId : std::uint8_t { Undo, Close, Diameter, TwoPoint, ThreePoint, Center, End,
    Angle, Length, Radius, Direction, Arc, Line, SecondPoint, Method, Fit, ControlVertices,
    Degree, Inscribed, Circumscribed, Edge };
// New messages: CirclesCreated, ArcCreated, EllipseCreated, SplineCreated,
// RectangleCreated, PolygonCreated, and one per ConstructionError; also
// LockedSkipped (REQ-016-25: n entities on locked layers left out).

// The state machine of one command (internal; declared in detail/).
class DraftCommand;

class CommandSession
{
public:
    // ... as today; plus:
    // LAYER, UNDO and REDO typed: the application acts (the panel, the
    // undo history). Replaces takeUndoRequest.
    [[nodiscard]] std::optional<CommandName> takeApplicationRequest();
    // The values the dynamic input shows at this prompt (REQ-016-20).
    [[nodiscard]] InputKind inputKind() const; // Point, PointFromPrevious, Number, Angle, Text
};
}
```

```cpp
// fem/geom/point_resolver.hpp — REQ-016-15 to 19, 25
namespace fem::geom {

enum class SnapMode : std::uint8_t { Endpoint, Midpoint, Intersection, Center,
                                     Perpendicular, Tangent, Nearest };
inline constexpr std::size_t kSnapModes = 7;

struct DraftingSettings
{
    bool objectSnap = true;
    std::array<bool, kSnapModes> modes = {true, true, true, true, false, false, false};
    bool gridSnap = false;
    double gridStep = 1.0;
    bool ortho = false;
    bool polar = false;                  // F10 (REQ-016-18)
    double polarIncrementDeg = 90.0;
    double aperturePx = 10.0;
    // REQ-016-19: one turns the other off.
    void setOrtho(bool on) noexcept;
    void setPolar(bool on) noexcept;
};

struct PolarTrack { double angleDeg = 0.0; double distance = 0.0; };
struct ResolvedPoint
{
    Vec3 point = Vec3::Zero();
    std::optional<SnapMode> snap;
    std::optional<PolarTrack> polar; // set when the polar tracking caught it
};
}
```

```cpp
// fem/geom/dynamic_input.hpp — REQ-016-20, 21
namespace fem::geom {

enum class InputKind : std::uint8_t { Point, PointFromPrevious, Number, Angle, Text };

class DynamicInput
{
public:
    void reset(InputKind kind);
    void type(char32_t c);   // into the active box (letters go to a single text box)
    void backspace();
    void tab();              // locks the active box and moves to the next one
    [[nodiscard]] InputKind kind() const noexcept;
    [[nodiscard]] std::span<const std::string> boxes() const noexcept;
    [[nodiscard]] std::size_t active() const noexcept;
    [[nodiscard]] std::optional<std::size_t> lockedMask() const noexcept;
    // The cursor point with the locked distance and angle applied.
    [[nodiscard]] Vec3 constrain(const Vec3& cursor, const std::optional<Vec3>& last) const;
    // Enter: the line the command line would have received ("@d<a", "x,y",
    // a number, an option), with the values not typed taken from the cursor;
    // std::nullopt when a box does not parse.
    [[nodiscard]] std::optional<std::string> accept(const Vec3& cursor, const std::optional<Vec3>& last) const;
};
}
```

```cpp
// fem/mesher/line_mesher.hpp — REQ-016-31 to 34
struct ElementOrigin
{
    geom::EntityId entity{};
    int segment = 0; // the piece of the entity: the polyline piece; 0 otherwise
};
struct LineMeshReport { /* ... */ std::vector<geom::EntityId> closedCurvesRaised; }; // REQ-016-33
```

## 5. Dados e algoritmos

### 5.1 Planos, ângulos e o DXF

- **O sistema de eixos.** Toda curva plana tem uma normal. O eixo x do seu
  plano vem do *arbitrary axis algorithm* do DXF (`planeFrame`). Com a
  normal +Z, x é +X e os ângulos são os de sempre. Assim o arco do DXF é o
  nosso arco, sem conversão (020).
- **Os comandos.** Os comandos desenham com a normal +Z, num plano na cota
  do primeiro ponto. Os outros pontos são projetados nesse plano. O círculo
  e o arco por três pontos ficam no plano dos três pontos; a normal é a de
  (b − a) × (c − a), com o sentido escolhido de modo que n · Z ≥ 0 (ou n · X
  ≥ 0, se o plano for vertical).
- **O arco** vai sempre no sentido anti-horário em torno da normal. Um arco
  feito no sentido horário (por exemplo, por três pontos) é guardado com as
  pontas trocadas e a normal mantida, como faz o AutoCAD. O REQ-016-01 é
  atendido do mesmo jeito.
- **O bulge** é tan(sweep/4), com o sinal do sentido em torno da normal da
  polilinha. O pedaço k vai do vértice k ao k + 1, e os dois vértices
  precisam estar no plano da normal (|(b − a) · n| ≤ tol); caso contrário, a
  PLINE recusa com `OutOfPlane`. Uma polilinha sem arcos tem `bulges` vazio
  e é a mesma de hoje, bit a bit, no arquivo e na malha.

### 5.2 As curvas

| Curva | Parâmetro | `breaks` | Caixa |
|-------|-----------|----------|-------|
| `ArcCurve` | ângulo, [a, a + sweep] | as pontas | as pontas, mais os extremos do círculo nos eixos x, y e z que caem no arco (fechada) |
| `EllipseCurve` | anomalia excêntrica | as pontas | a caixa exata da elipse inteira, limitada às pontas e aos extremos dentro do arco |
| `NurbsCurve` | o vetor de nós | as pontas e os nós de multiplicidade ≥ grau | a dos pontos de controle (propriedade do casco convexo) |
| `PolylineCurve` | o vértice k em t = k | os vértices | a dos vértices e a de cada arco |

- **A NURBS** é avaliada por de Boor nas coordenadas homogêneas (x·w, w). As
  derivadas da curva racional vêm da fórmula de Piegl e Tiller (A4.2), até a
  segunda ordem. Uma spline fechada (periódica) tem o domínio [u_p,
  u_{m−p}] e é fechada (`closed() == true`); seus pontos repetidos dão a
  continuidade C^{p−1} na emenda.
- **A elipse** usa C(t) = c + a·cos t·x̂ + b·sin t·ŷ, com x̂ ao longo de
  `majorAxis`, a = |majorAxis| e b = ratio·a. Os ângulos dos comandos
  (REQ-016-09) são convertidos em anomalia excêntrica: t = atan2(a·sin θ,
  b·cos θ), como no AutoCAD.
- **A polilinha com arcos.** Um pedaço em arco é um `ArcCurve` com o
  parâmetro local levado ao intervalo [k, k + 1] de forma linear no ângulo.
  O comprimento, a divisão e os demais algoritmos já tratam a polilinha por
  pedaços (015 §5.2): eles passam a chamar, em cada pedaço, o caminho do
  arco ou o da reta.

### 5.3 Os caminhos exatos dos arcos

Todas as contas são relativas ao centro, como as das retas são relativas ao
primeiro ponto (REQ-015-15).

- **Comprimento:** r·|Δt|. **Parâmetro por comprimento:** a + s/r.
- **Ponto mais próximo:** projetar p − c no plano. O ângulo é atan2, limitado
  ao arco. Fora dele, vence a ponta mais próxima. Com p sobre o eixo (a
  projeção a menos de `tol` do centro), todos os pontos empatam e vence o
  início (o menor t, REQ-015-03).
- **Reta × arco.** A reta corta o plano num ponto, que é testado contra o
  círculo. Se a reta estiver no plano (|d · n| ≤ tol·|d|), o resultado é a
  equação do segundo grau de |a + s·d − c|² = r². A tangência é o
  discriminante dentro da tolerância: um ponto só. Os pontos fora do
  segmento ou fora do arco caem fora, com a folga `tol` nas pontas, que dá
  o `…AtEnd` (REQ-015-04).
- **Arco × arco.**
  - Coplanares (normais paralelas e mesmo plano, dentro de `tol`):
    círculo × círculo pela fórmula da corda comum. Se os centros e os raios
    coincidirem dentro de `tol`, é a sobreposição dos intervalos angulares,
    no círculo, com o cuidado da volta em 2π. Ela vira `CurveOverlap` quando
    o pedaço comum é maior que `tol`.
  - Não coplanares: a reta de interseção dos dois planos, cortada por cada
    círculo (reta × arco no plano), e os pontos que estão nos dois.
- **Divisão:** as frações do comprimento são frações do ângulo.
- **Aproximação:** o passo angular Δ = 2·acos(1 − sag/r), limitado a π/4,
  com o número de passos ⌈sweep/Δ⌉, todos iguais.
- **Elipse e spline:** o caminho geral da 015 (Gauss-Kronrod, Newton,
  Gauss-Newton). A interseção delas com retas e arcos também é a geral.

### 5.4 As construções

- **Círculo por três pontos:** o circuncentro em 3D. Com u = b − a,
  v = c − a e w = u × v, o centro é a + (|u|²·(v × w) + |v|²·(w × u)) /
  (2·|w|²). A construção é recusada quando |w| ≤ tol·max(|u|, |v|)
  (colineares). O arco por três pontos usa o mesmo centro, com o sentido de
  start para end passando por `through`.
- **Arco por dois pontos (pedido do mantenedor):**
  - **Raio:** o centro fica na mediatriz da corda. Com raio positivo, o arco
    é o menor e é anti-horário. Com raio negativo, é o maior, como no
    AutoCAD. Ele é recusado se |r| < corda/2 − tol.
  - **Ângulo incluído:** r = (corda/2)/sin(|α|/2), com o sentido pelo sinal
    de α. É recusado com |α| ≥ 360°.
  - **Direção:** o centro fica na interseção da mediatriz com a normal à
    tangente no início. É recusado se a tangente for paralela à corda.
- **Arco por início, centro e ângulo ou corda:** o fim é o início girado em
  torno do centro. A corda c dá α = 2·asin(c/2r), recusada com c > 2r + tol.
- **Elipse:** pelas pontas do eixo, o centro é o meio e `majorAxis` é o
  maior dos dois semieixos. Se o outro semieixo dado for maior, os papéis se
  trocam e o `ratio` fica ≤ 1, como no DXF.
- **Spline por pontos de passagem** (Piegl e Tiller, 9.2.1):
  - o grau é min(3, n − 1), e com dois pontos ela é uma reta de grau 1;
  - os parâmetros vêm do comprimento das cordas;
  - os nós internos são as médias dos parâmetros;
  - o sistema em faixa é resolvido com o Eigen (`SparseLU`, ou densa até
    alguns poucos pontos).

  A fechada é a interpolação periódica de grau 3: os parâmetros das cordas
  com a volta, nós uniformes estendidos e o sistema cíclico. Pontos
  consecutivos coincidentes são recusados (`Coincident`).
- **Spline por pontos de controle:** os nós são uniformes presos nas pontas
  (aberta) ou periódicos (fechada). É recusada com menos de grau + 1 pontos
  (aberta) ou menos de grau + 1 pontos distintos (fechada).
- **Retângulo e polígono:**
  - O retângulo tem os vértices na ordem anti-horária a partir do primeiro
    canto. Ele é recusado se um lado for ≤ tol.
  - O polígono pelo centro tem o primeiro vértice no ponto do raio
    (inscrito) ou no meio do primeiro lado (circunscrito, raio/cos(π/n)).
  - O polígono por lado constrói o polígono à esquerda de a → b, visto de +Z.

### 5.5 Os comandos

- **A interface.** Cada comando é uma `DraftCommand` (em `geom/detail`), com
  esta interface:

  ```cpp
  struct DraftCommand {
      virtual Prompt prompt() const = 0;
      virtual InputKind inputKind() const = 0;
      virtual std::optional<Vec3> referencePoint() const = 0;
      virtual Step feed(const ParsedInput&, const Vec3& cursorDir, Context&) = 0;
      virtual Step feedPoint(const Vec3&, Context&) = 0;
      virtual Step enter(Context&) = 0;
      virtual void cancel(Context&) = 0;
      virtual Preview preview(const std::optional<Vec3>& cursor) const = 0;
  };
  ```

  O `Context` dá acesso ao desenho, à tolerância, à camada atual e às
  mensagens, e faz o `apply` que vira um passo de desfazer (`foldApplies`
  como hoje). O `CommandSession` fica com a parte comum: o comando ativo, a
  repetição com Enter, a seleção dos comandos de edição e o último ponto
  para o `@`. POINT, LINE, PLINE, MOVE, COPY e ERASE passam para essa forma
  sem mudar o comportamento: os testes da 005 continuam valendo.
- **Os comandos novos.** As opções seguem as letras do AutoCAD:

  | Comando | Pedidos e opções |
  |---------|------------------|
  | CIRCLE (C) | centro ou [3P/2P] → raio ou [Diameter] |
  | ARC (A) | início ou [Center] → segundo ponto ou [Center/End] → fim; depois de Center: fim ou [Angle/chord Length]; depois de End: centro ou [Angle/Direction/Radius] |
  | ELLIPSE (EL) | ponta do eixo ou [Arc/Center] → outra ponta → metade do outro eixo; com Arc, depois o ângulo inicial e o final |
  | SPLINE (SPL) | primeiro ponto ou [Method/Degree] → próximo ponto ou [Undo/Close], com Enter para encerrar |
  | RECTANG (REC) | primeiro canto → outro canto |
  | POLYGON (POL) | número de lados → centro ou [Edge] → [Inscribed/Circumscribed] → raio |
  | PLINE (PL) | o de hoje mais [Arc]; no modo arco: fim do arco ou [Line/Second pt/Undo/Close] |

- **Números e pontos.** Nos pedidos de número (raio, ângulo, lados), um
  número digitado é o valor. Um ponto também é aceito: dá a distância ao
  ponto base, ou o ângulo dele no plano. Os ângulos digitados são graus,
  anti-horários a partir de +X, como os polares do REQ-005-12.
- **A pré-visualização** (REQ-016-14) monta a entidade com o cursor no lugar
  do próximo ponto e a devolve em `Preview::ghosts`. Uma construção que o
  cursor ainda não completa, como três pontos colineares, não mostra nada.
  O trecho elástico vai do ponto base ao cursor.
- **As camadas bloqueadas.** Um comando de edição deixa de fora as entidades
  de camadas bloqueadas ou invisíveis, com a mensagem `LockedSkipped`
  (REQ-016-25). As entidades novas vão para a camada atual. MOVE mantém a
  camada e a cor, e COPY copia as duas (REQ-016-29). O `translated` move
  todos os pontos da forma (centro, pontos de controle e de passagem); as
  normais e os ângulos não mudam.

### 5.6 Snaps, rastreamento polar e entrada dinâmica

- **O cache do `PointResolver`** guarda, por revisão do desenho e só para as
  entidades visíveis (REQ-016-25):
  - a aproximação de cada curva com a flecha relativa da 015;
  - as extremidades, os meios e os centros (`centersOf`);
  - por curva não reta, uma esfera envolvente (centro e raio da caixa).
- **O pré-filtro (NFR-016-01).** A cada movimento, só as retas são
  projetadas por inteiro, como hoje. Das outras curvas, primeiro é
  projetada a esfera envolvente. Só as curvas cuja esfera, na tela, chega a
  menos da abertura do cursor têm os pontos da aproximação projetados.
- **Os modos novos**, para as curvas sob o cursor (trechos a menos da
  abertura):
  - **Centro:** o centro de cada curva sob o cursor, e também os centros
    projetados dentro da abertura.
  - **Perpendicular:** com `last`, Newton em f(t) = C′(t) · (C(t) − last), a
    partir do t do ponto do trecho mais próximo do cursor e limitado ao
    trecho. Fica a raiz que converge (|f| pequeno) dentro do trecho.
  - **Tangente:** com `last`, nos arcos e nos pedaços em arco, a solução
    exata: os dois pontos de tangência do círculo vistos de `last`
    projetado no plano. O que fica é o que está mais perto do cursor e sobre
    o arco. Na elipse, Newton em g(t) = ((C(t) − last) × C′(t)) · n.
  - **Mais próximo:** o ponto do trecho sob o cursor mais próximo do cursor
    na tela, levado à curva por `closestPoint` do ponto correspondente no
    trecho.
- **A escolha.** A regra de hoje vale: o ponto mais próximo do cursor, com
  os empates na ordem do enum. A exceção é o **mais próximo**, que só é
  oferecido quando nenhum outro modo achou ponto: senão ele ganharia
  sempre.
- **O rastreamento polar (REQ-016-18, 19).** Ele só age quando não há snap a
  objetos e o pedido tem ponto anterior.
  1. O cursor é levado ao plano horizontal de `last`, como no ortogonal.
  2. Acha-se o múltiplo k·Δ do incremento mais próximo da direção.
  3. Se a distância, na tela, do cursor ao raio last + s·(cos kΔ, sin kΔ, 0)
     for ≤ a abertura, o ponto é a projeção do cursor nesse raio, sem a
     grade.

  O `ResolvedPoint::polar` leva o ângulo e a distância à tela. A
  `DraftingSettings` desliga o ortogonal ao ligar o polar, e vice-versa.
- **A entrada dinâmica (REQ-016-20, 21).**
  - **As caixas** dependem do `InputKind` do pedido: x e y (Point),
    distância e ângulo (PointFromPrevious), uma caixa (Number, Angle) ou
    texto (Text).
  - **Uma letra** como primeiro caractere vira texto, para as opções e os
    comandos.
  - **Tab** trava a caixa ativa e passa à próxima. A trava é aplicada ao
    cursor por `constrain`: a distância travada fixa o raio, e o ângulo
    travado fixa a direção.
  - **O `accept`** monta a linha da sintaxe da 005:
    - "@d<a" com ponto anterior, e "x,y" sem ele;
    - "#x,y" é absoluto: o `#` é tirado, e a linha fica "x,y" mesmo com
      ponto anterior;
    - caixas vazias tomam o valor do cursor.

    O `app` manda essa linha ao `CommandSession::feedText` e a escreve no
    histórico da linha de comando.
  - **A linha de comando** passa a aceitar `#` como absoluto também
    (REQ-016-21), sem mudar o resto da sintaxe.

### 5.7 A tela e a seleção

- **O nível de detalhe (REQ-016-30).** O `DrawingGpu` separa as retas e
  polilinhas retas (um buffer, montado por revisão, como hoje) das outras
  curvas (um segundo buffer). Para cada curva:
  - o nível é L = ⌈log₂(flecha relativa da 015 / (0,5·pixel no mundo))⌉,
    com o pixel no mundo medido no ponto da caixa da curva mais próximo do
    olho (ortográfica: a escala da vista), limitado a [0, 20];
  - a aproximação usa a flecha (flecha relativa)·2^−L, com
    `segmentsOf(entity, sag)`;
  - o buffer das curvas é refeito quando o nível de alguma curva visível
    muda. As fora da tela ficam com o nível que tinham.

  Como o nível só muda a cada fator 2 de zoom, girar e deslocar não
  refazem o buffer. O NFR-016-04 mede o custo no roteiro manual.
- **As cores.** Cada linha leva a cor de `colorOf`. As de camadas bloqueadas
  saem esmaecidas (a cor misturada a 50% com o fundo), e as de camadas
  invisíveis ficam de fora. A seleção continua com a cor de realce. A cor
  branca do AutoCAD (255, 255, 255), padrão da camada "0", é desenhada na
  cor de hoje das entidades, para o fundo escuro não mudar de aparência.
- **O `DrawingPicker`** ignora as camadas invisíveis e bloqueadas
  (REQ-016-25). Ele testa as curvas com `segmentsOf(entity, sag)`, onde a
  flecha é ¼ da tolerância do clique no mundo, e só nas curvas cuja caixa
  cai na janela ou perto do clique.
- **Os marcadores da seleção** (REQ-016-28) ficam no centro e nas pontas,
  nos pontos de passagem (ou de controle) da spline e nos vértices.
- **Os marcadores dos snaps novos e a linha polar** são pintados pelo
  `SelectionOverlay`, como os de hoje. As caixas da entrada dinâmica também.
- **A seção desenhada (010)** lia os vértices das polilinhas fechadas. Com
  arcos, ela passa a usar a aproximação com flecha de 1e-5 × a diagonal: o
  erro relativo da área de um polígono inscrito é cerca de 4/3 × flecha /
  raio, e a diagonal da caixa de um círculo é 2√2 × o raio, então a área
  fica a cerca de 4e-5 da exata, abaixo de 1e-4. *(Alterado em 2026-12-07,
  na T37: com 1e-4 × a diagonal o erro medido foi 3,6e-4.)*

### 5.8 A malha das curvas

O `meshLines` da 015 tem quatro passos. A mudança é no `Piece`:

```cpp
struct Piece {
    std::size_t entity; int segment;     // segment: the piece of the entity (§4)
    geom::LineCurve line;                // straight pieces: the fast path, as today
    std::int32_t curve = -1;             // otherwise: index in a vector<unique_ptr<Curve>>
    std::int32_t startCandidate, endCandidate; bool ignored;
};
```

- **Os pedaços.** Uma polilinha dá um `Piece` por trecho: os retos como hoje
  e os em arco com o `arcAt(k)`. Um círculo, um arco, uma elipse e uma
  spline dão um `Piece` cada; nas fechadas, o início e o fim usam o mesmo
  candidato (o ponto em t0). Os vértices são os `verticesOf`, que nas
  curvas são as extremidades (015 §5.5).
- **Os pares.** Para cada par do `BoxTree`: reta × reta usa o
  `intersectLines` de hoje; os outros usam o `intersect` da 015, que tem os
  caminhos exatos de §5.3 para arcos. Um par pode dar vários pontos e
  pedaços sobrepostos, que entram como os eventos de hoje: T, cruzamento e
  sobreposição (recusa). Os pontos sobre curvas usam o `closestPoint` geral,
  com a mesma regra de interior.
- **A divisão.**
  - Um estirão de reta entre dois nós segue igual, com os mesmos bits.
  - Um estirão de curva entre os parâmetros ta e tb usa `divide(curve, ta,
    tb, fractions)`, e os nós internos são `curve.point(t)`.
  - O nó do meio de um `Line3` fica em `parameterAtLength` no meio do
    elemento (REQ-016-32).
  - O número de divisões usa o comprimento do estirão ao longo da curva
    (REQ-009-06).
- **As fechadas (REQ-016-33).** Se a soma dos elementos dos estirões de uma
  curva fechada der menos de 3, os estirões mais longos ganham uma divisão
  a mais cada um até somar 3, e a entidade entra em
  `report.closedCurvesRaised`. Isso também cobre um círculo com um só nó em
  T, que daria dois elementos `Line2` sobre a mesma corda. Este é o
  detalhamento do REQ-016-33 que o design propõe: o requisito fala só da
  curva sem nós obrigatórios.
- **`ElementOrigin::segment`** passa a ser o índice do pedaço da entidade (o
  trecho da polilinha, ou 0), e não o índice em `segmentsOf`. Nas retas e
  polilinhas retas, os dois são iguais, então nada muda nos projetos nem
  nas impressões digitais da malha.

### 5.9 O arquivo de projeto, versão 2

- **O desenho** ganha os campos:
  - `layers`, uma lista de `{id, name, color: [r, g, b], visible, locked}`;
  - `currentLayer`;
  - em cada entidade, `layer` e, só quando houver, `color`.
- **As formas novas** são `circle`, `arc`, `ellipse` e `spline`, com os
  campos do §4. A polilinha só grava `bulges` e `normal` quando tem algum
  arco, para continuar a mesma sem eles.
- **As versões.** O `kProjectFormatVersion` e o `kBinaryFormatVersion`
  passam a 2.
- **A migração** `fromVersion1` acontece na árvore, antes da leitura:
  - cria a camada "0" (id 0, branca, visível, desbloqueada);
  - põe `currentLayer` = 0;
  - põe `layer: 0` em cada entidade.
- **Os exemplos.** Os da versão 1 em `tests/data/project` continuam e
  passam a testar a migração (REQ-016-36). Os da versão 2 (`*_v2.femapp` e
  `.femapp.json`, com todas as entidades e camadas) assumem o teste de
  "salvar de novo dá os mesmos bytes" (REQ-016-35). O teste do REQ-015-10
  (v1 regravado igual) muda: a v1 regravada é uma v2.
- **A leitura** recusa, com o ponto da árvore (`ProjectError`):
  - uma entidade numa camada que não existe;
  - camadas com ids ou nomes repetidos;
  - uma camada atual inexistente;
  - uma NURBS inconsistente (nós, pesos e pontos que não batem com o grau).

### 5.10 O `app`

- **O painel de camadas** é um dock `LayerPanel` com uma `QTableView` sobre
  o `LayerModel` (`QAbstractTableModel`):
  - as colunas são atual, nome, visível, bloqueada e cor (`QColorDialog`);
  - os botões são New, Delete e Set Current.
  - Cada ação chama a função de `geom` (§4). Uma recusa vai para a barra de
    status e o console, com o número de entidades. O sucesso é um
    `DrawingEdit` empurrado na pilha compartilhada, como as edições do
    desenho.
  - O comando LAYER mostra e foca o dock.
- **As propriedades.** Com entidades do desenho selecionadas e sem item do
  modelo, o `PropertyPanel` mostra descritores novos de `fields.hpp`:
  - o tipo;
  - a camada (uma lista) e a cor ("ByLayer" ou uma cor), que são editáveis
    e viram `assignLayer` ou `assignColor`;
  - os dados da forma e o comprimento, somente leitura.

  Com várias entidades, os campos que diferem ficam vazios.
- **As teclas.** F10 (POLAR) e F12 (DYN) ganham `QAction`s e botões na barra
  de status. O diálogo das configurações de desenho ganha os sete modos e o
  incremento polar.
- **A entrada dinâmica.** Com DYN ligado e o foco no viewport, o
  `DraftingController` manda as teclas à `DynamicInput`, e não mais à linha
  de comando: Enter faz `accept`, Tab trava, e Esc limpa as caixas e depois
  cancela. Com DYN desligado, nada muda.
- **A malha** (`LineMeshJob`) ganha a linha do relatório para
  `closedCurvesRaised`. As atribuições da 010 já apontam para os IDs das
  entidades e não mudam.

## 6. Fluxo

```
mouse move ─► DraftingController ─► PointResolver.resolve(drawing, view, settings, last)
                     │                    (cache by revision; lines all; curves past the sphere filter)
                     │◄── ResolvedPoint {point, snap, polar}
                     ├─► DynamicInput.constrain (DYN on, a box locked)
                     ├─► CommandSession.preview(cursor) ─► Viewport (ghosts, rubber band)
                     └─► SelectionOverlay (marker, polar line, dynamic boxes)

click / Enter ─► CommandSession.feedPoint | feedText(DynamicInput.accept or command line)
                     └─► DraftCommand ─► construction.hpp ─► Context.apply(DrawingEdit)
                                                   └─► finished edit ─► QUndoStack

layer panel ─► geom::addLayer/… ─► DrawingEdit ─► QUndoStack ─► Drawing.apply ─► revision
                                                                    └─► DrawingGpu / picker / resolver refresh

MESH ─► LineMeshJob (QThread) ─► meshLines (curves, BoxTree pairs, intersect, divide) ─► mesh + report
```

## 7. Tratamento de erros

| Situação | Comportamento | Requisito |
|----------|---------------|-----------|
| Raio, eixo ou lado nulo; pontos coincidentes ou colineares; razão fora de (0, 1]; raio menor que meia corda; corda maior que o diâmetro; ângulo de 0 ou 360° | A construção devolve `ConstructionError`. O comando escreve a mensagem e fica no mesmo passo | REQ-016-06 |
| Spline com pontos de menos para o grau; grau fora de 1 a 5; lados fora de 3 a 1024 | Mensagem; o pedido se repete | REQ-016-06, 10, 12 |
| Ponto de um arco da PLINE fora do plano da polilinha | `OutOfPlane`; o ponto é recusado | REQ-016-13 |
| Nome de camada vazio ou repetido; apagar a "0", a atual ou uma com entidades; esconder ou bloquear a atual | `LayerProblem` com o motivo e o número de entidades; nada muda | REQ-016-22, 24 |
| Seleção para editar com entidades em camadas bloqueadas ou invisíveis | Elas ficam de fora, com a mensagem `LockedSkipped` e o número | REQ-016-25 |
| Curvas sobrepostas (arcos concêntricos de mesmo raio com pedaço comum; curva sobre reta) | A malha é recusada, listando os pares e os pedaços, como na 009 | REQ-016-31 |
| Curva fechada com menos de 3 elementos | Sobe para 3, com a linha no relatório | REQ-016-33 |
| Projeto com camada inexistente, ids repetidos ou NURBS inconsistente | `ProjectError` com o ponto da árvore; o projeto atual fica | REQ-016-35 |
| Projeto de versão mais nova que 2 | Recusado, como hoje (REQ-014-09) | REQ-016-35 |

## 8. Estratégia de testes

| Teste | Tipo | Requisito | Referência/tolerância |
|-------|------|-----------|-----------------------|
| `test_arc_curve.cpp`: ponto, derivadas, caixa, comprimento, parâmetro por comprimento, ponto mais próximo (dentro, fora, no eixo), aproximação e pedaço, com normais +Z e inclinadas | unitário | REQ-016-01, 05 | Fórmulas fechadas; 1e-12 relativo; transladado para 1e6 e escalado: 1e-9 × a diagonal |
| `test_ellipse_curve.cpp`: comprimento contra a série de Gauss-Kummer, ponto mais próximo contra uma busca densa, a conversão de ângulos | unitário | REQ-016-02, 05 | 1e-10 relativo (REQ-015-02) |
| `test_nurbs_curve.cpp`: de Boor contra a soma das bases de Cox-de Boor; derivadas contra diferenças finitas; um círculo racional (pesos √2/2) contra o círculo; a periódica fechada com continuidade C² na emenda | unitário | REQ-016-03, 05 | 1e-12; derivadas, 1e-6 |
| `test_curve_algorithms.cpp`: reta × arco (2 pontos, tangente, nenhum, no plano e fora dele), arco × arco (coplanares, concêntricos sobrepostos, em planos diferentes), e o caminho exato contra o geral em 2000 pares aleatórios | unitário | REQ-016-05, NFR-016-03 | Pontos a 1e-9 × diagonal; o exato e o geral concordam dentro da tolerância |
| `test_polyline_bulge.cpp`: comprimento, divisão e ponto mais próximo com arcos; o bulge da PLINE tangente e por três pontos; a polilinha sem arcos igual à de hoje | unitário | REQ-016-04, 13 | Exato a 1e-12 |
| `test_construction.cpp`: cada construção contra a geometria esperada e cada recusa | unitário | REQ-016-06 a 13 | 1e-12 relativo |
| `test_draw_commands.cpp`: sequências de entrada de cada forma de cada comando, os números e pontos nos pedidos de número, Undo, Close, Enter e Esc, um passo de desfazer, os IDs, a camada atual e as mensagens; os testes de comandos da 005 inalterados | unitário | REQ-016-07 a 14, 29 | Igualdade exata das entidades onde as contas são exatas, senão 1e-12 |
| `test_point_resolver.cpp`: os modos novos contra os pontos exatos, a abertura, o mais próximo só sem outro snap, o polar (captura, abertura, distância digitada), polar × ortogonal, a grade ignorada no polar, as camadas invisíveis sem snap | unitário | REQ-016-15 a 19, 25 | 1e-9 × diagonal |
| `test_dynamic_input.cpp`: as caixas de cada `InputKind`, o relativo por padrão, `#`, Tab e as travas, `constrain`, e a mesma entidade que a linha de comando dá | unitário | REQ-016-20, 21 | Igualdade das linhas e das entidades |
| `test_layers.cpp`: criar, renomear, apagar, cor, visibilidade, bloqueio, atual e as recusas; `assignLayer` e `assignColor`; o `apply` e o `revert` de cada um com os IDs | unitário | REQ-016-22 a 27 | Igualdade |
| `test_line_mesher.cpp`: arco, círculo, elipse e spline com `Line2` e `Line3` (nós sobre a curva e meio por comprimento), um anel cortado por retas, uma polilinha com arcos, a fechada que sobe para 3, as sobreposições recusadas, o determinismo com 1 e várias threads, e as impressões digitais da 009 e da 015 iguais | unitário | REQ-016-31 a 34 | Nós a 1e-9 × diagonal da curva; o meio a 1e-10 do comprimento |
| `test_curved_frame.cpp` (setup): o arco de 180° desenhado, malhado com `Line3`, com a seção, os apoios e a carga da 010, montado e resolvido; o empuxo e o momento contra a referência do "two-hinged half circle arch" da 008b | verificação | REQ-016-34 (AC-7) | As tolerâncias daquele teste |
| `test_project_*.cpp`: os exemplos v2 dão os mesmos bytes nos dois formatos; os v1 abrem migrados (camada "0") com o mesmo conteúdo; as recusas da §5.9 | unitário | REQ-016-35, 36 | Bytes iguais; igualdade dos objetos |
| `bench_drafting` e `bench_line_mesh` com o desenho misto (75 mil retas e 25 mil círculos e arcos) | desempenho | NFR-016-01, 02 | 5 ms por movimento; 2 s nas retas e 4 s no misto, em Release |
| Roteiro manual da AC-9: desenho, snaps, polar, DYN, camadas, propriedades, zoom liso e FPS do misto | manual | REQ-016-07 a 30, NFR-016-04 | 30 FPS |
| `check_no_qt_includes`, `check_no_occt_in_public_headers`; cobertura de `geom` e `mesher` | CI | REQ-016-37, NFR-016-05 | ≥ 80% |

## 9. Alternativas consideradas

| Alternativa | Por que foi descartada |
|-------------|------------------------|
| Desenhar as curvas na GPU (avaliar arco e NURBS no shader, ou tesselação por hardware) | Precisaria de shaders e caminhos por backend (a tesselação não existe em todos os do RHI) para um ganho que o nível de detalhe na CPU já dá. Pode voltar se o NFR-016-04 falhar. |
| Retângulo e polígono como entidades próprias | O AutoCAD e o DXF os gravam como polilinhas, e a 017 (explodir, offset) os trata como tal. Uma entidade a mais em todo lugar sem ganho. |
| Ângulos e parâmetros num plano próprio, sem o *arbitrary axis* do DXF | Exigiria converter na 020 e daria arcos diferentes ao importar e exportar. |
| A camada como texto na entidade, sem tabela com IDs | Renomear tocaria todas as entidades, e o desfazer de uma renomeação ficaria caro. |
| Manter o `CommandSession` como uma máquina só e acrescentar estados | Ela já tem sete passos para seis comandos. Com sete comandos novos e as opções, ficaria impossível de manter. A interface por comando custa uma refatoração que os testes da 005 protegem. |
| Usar o OCCT (`Geom_BSplineCurve`, `GeomAPI_Interpolate`) para a spline | Contra o ADR 0014. Traria o OCCT para os headers de curva ou exigiria pimpl em laço quente. |
| Entidades de camadas invisíveis fora da malha | Decidido na spec: a malha cobre todo o desenho. |

## 10. Riscos e mitigação

- **O snap com 25 mil curvas** (NFR-016-01): a aproximação de um círculo
  tem perto de 50 trechos, então projetar tudo seria 2,5 vezes o trabalho de
  hoje. → O pré-filtro pela esfera envolvente (§5.6), medido no
  `bench_drafting` com o desenho misto. Se não bastar, a busca das curvas
  passa a ser pelo `BoxTree` ao longo do raio do cursor.
- **A malha mista** (NFR-016-02): o caminho geral custa 80 µs por par de
  curvas. → Os caminhos exatos dos arcos (§5.3) cobrem círculos e arcos, que
  são o grosso. A elipse e a spline são raras num pórtico. O benchmark mede
  as duas coisas.
- **Os pontos de tangência** na elipse por Newton podem não convergir. → O
  ponto de partida é o do trecho sob o cursor, com o passo limitado ao
  trecho. Sem convergência, não há snap; é um modo desligado por padrão.
- **O nível de detalhe** pode refazer o buffer com frequência num zoom
  contínuo. → Ele só muda a cada fator 2 de escala, e cada nível de cada
  curva é calculado em O(1). O roteiro mede os FPS; se for preciso, o
  buffer passa a ser refeito por partes.
- **A refatoração do `CommandSession`** pode mudar o comportamento da 005.
  → Os testes da 005 rodam antes e depois sem alteração, numa tarefa só
  de refatoração.
- **A spline fechada por pontos** (o sistema cíclico) pode ficar mal
  condicionada com pontos muito desiguais. → Os parâmetros vêm das cordas,
  e o resultado é conferido no teste: a curva passa pelos pontos a 1e-10
  relativo.
- **A cor e o fundo:** o branco da camada "0" num fundo claro. → O branco é
  desenhado na cor de hoje das entidades (§5.7). Os temas ficam para depois.

## 11. Novas dependências

Nenhuma. A spline usa o Eigen, que já está no projeto, para o sistema de
interpolação.

## 12. Decisões aprovadas pelo mantenedor (2026-12-05)

- **A malha das fechadas (§5.8).** O design estende o REQ-016-33: a curva
  fechada inteira tem pelo menos 3 elementos, também quando os nós em T a
  dividem. Isso evita dois `Line2` sobre a mesma corda. O REQ-016-33 foi
  reescrito assim.
- **`ElementOrigin::segment` (§5.8)** passa a ser o pedaço da entidade e não
  o trecho da aproximação. Nas retas e polilinhas retas é o mesmo número.
- **O teste do REQ-015-10** (v1 regravado dá os mesmos bytes) passa aos
  exemplos v2 (§5.9), porque a v1 regravada é uma v2.

## 13. Histórico

- 2026-12-05: criado.
- 2026-12-05: aprovado pelo mantenedor, com as três decisões da §12.
- 2026-12-07: §5.7, a flecha da seção desenhada passa de 1e-4 a 1e-5 × a
  diagonal (T37). Aprovado pelo mantenedor.
