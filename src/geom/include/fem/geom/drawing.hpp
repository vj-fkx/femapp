#pragma once

#include <tl/expected.hpp>

#include <Eigen/Core>
#include <array>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <numbers>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <unordered_map>
#include <utility>
#include <variant>
#include <vector>

namespace fem::geom {

using Vec3 = Eigen::Vector3d;

// REQ-005-02: stable identity of an entity; 0 is never used.
enum class EntityId : std::uint64_t {};

struct PointEntity
{
    Vec3 position = Vec3::Zero();
};

struct LineEntity
{
    Vec3 start = Vec3::Zero();
    Vec3 end = Vec3::Zero();
};

// At least two vertices. REQ-016-04: bulges[k] = tan(sweep / 4) of the
// piece k, from the vertex k to the next one (0: straight; > 0:
// counterclockwise about `normal`); empty means all straight, as before 016.
// The arc pieces lie in the plane of `normal` (design 016 §5.1).
struct PolylineEntity
{
    std::vector<Vec3> vertices;
    bool closed = false;
    // The {} lets designated initializers leave it out without the
    // -Wmissing-field-initializers of g++ (the same below).
    std::vector<double> bulges{}; // NOLINT(readability-redundant-member-init)
    Vec3 normal = Vec3::UnitZ();
};

// REQ-016-01: the full circle, in the plane of `normal` through `center`,
// whose axes come from planeFrame(normal).
struct CircleEntity
{
    Vec3 center = Vec3::Zero();
    double radius = 1.0;
    Vec3 normal = Vec3::UnitZ();
};

// REQ-016-01: from startAngle to endAngle, counterclockwise about `normal`,
// in radians from the x axis of planeFrame(normal), as the DXF ARC.
struct ArcEntity
{
    Vec3 center = Vec3::Zero();
    double radius = 1.0;
    Vec3 normal = Vec3::UnitZ();
    double startAngle = 0.0;
    double endAngle = 0.0;
};

// REQ-016-02: the DXF ELLIPSE. `majorAxis` goes from the center to the end
// of the major axis (perpendicular to `normal`), `ratio` (minor / major) is
// in (0, 1], and the eccentric anomaly runs from `startParameter` to
// `endParameter` (0 and 2 pi: the full ellipse).
struct EllipseEntity
{
    Vec3 center = Vec3::Zero();
    Vec3 majorAxis = Vec3::UnitX();
    double ratio = 1.0;
    Vec3 normal = Vec3::UnitZ();
    double startParameter = 0.0;
    double endParameter = 2.0 * std::numbers::pi;
};

// REQ-016-03: a NURBS. Open: clamped knots (as many as the points plus the
// degree plus one). Closed: periodic, the first `degree` points repeated at
// the end. `weights` empty means all 1. `fitPoints` are the points the user
// gave when it was made through points (the curve passes through them).
struct SplineEntity
{
    int degree = 3;
    // NOLINTBEGIN(readability-redundant-member-init): see PolylineEntity::bulges.
    std::vector<Vec3> controlPoints{};
    std::vector<double> knots{};
    std::vector<double> weights{};
    std::vector<Vec3> fitPoints{};
    // NOLINTEND(readability-redundant-member-init)
    bool closed = false;
};

// REQ-017-34 (design §5.7): the grips of an entity, the points that can be
// dragged:
//  - a point: the point; a line: its ends (End 0, 1) and its middle (Mid);
//  - a polyline: its vertices (Vertex i);
//  - a circle: its center and quadrants (Quadrant 0 to 3, on the axes x,
//    y, -x, -y of planeFrame(normal));
//  - an arc: its center and ends (End 0 at the start, 1 at the end);
//  - an ellipse (also an arc of one): its center and the ends of its axes
//    (AxisEnd 0 to 3: +major, +minor, -major, -minor);
//  - a spline: its fit points when it has them, else its control points
//    (a closed one without the `degree` repeated at the end);
//  - a dimension (018): its origins (Origin i), the point of its dimension
//    line (DimensionLine) and the middle of its text (DimensionText).
struct Grip
{
    enum class Kind : std::uint8_t {
        End,
        Mid,
        Vertex,
        Center,
        Quadrant,
        AxisEnd,
        FitPoint,
        ControlPoint,
        Point,
        // REQ-018-15: of a dimension, its origins (by index), the point of
        // its dimension line, and its text.
        Origin,
        DimensionLine,
        DimensionText,
        // REQ-019-24: of a region, its centroid, which only moves it.
        Centroid
    };
    Kind kind = Kind::End;
    std::size_t index = 0; // which end, vertex, quadrant, axis end or spline point
    Vec3 point = Vec3::Zero();
};

// REQ-018-25 (design 018 §4.2): the stable identity of a dimension style;
// DimStyleId{0} is "Standard".
enum class DimStyleId : std::uint32_t {};

// REQ-018-19 (design 018 §5.3): where an origin of a dimension is held.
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
    double angle = 0.0;                // Radial: radians in the plane of the curve

    friend bool operator==(const Anchor&, const Anchor&) = default;
};

enum class DimensionKind : std::uint8_t { Linear, Aligned, Angular, Radius, Diameter };

// Design 018 §5.4: what a dimension draws, made from its data and its
// style: the lines (also the strokes of the text), the filled arrows, and
// the box of the text for the picking.
struct DimensionGraphics
{
    // NOLINTBEGIN(readability-redundant-member-init): see PolylineEntity::bulges.
    std::vector<std::pair<Vec3, Vec3>> lines{};
    std::vector<std::array<Vec3, 3>> triangles{};
    std::array<Vec3, 4> textBox{};
    // NOLINTEND(readability-redundant-member-init)

    friend bool operator==(const DimensionGraphics&, const DimensionGraphics&) = default;
};

// REQ-018-06 to 12 (design 018 §4.1): a dimension, as the DXF DIMENSION.
struct DimensionEntity
{
    DimensionKind kind = DimensionKind::Linear;
    // The plane (REQ-018-12): its normal points to the viewer it was made
    // for, and `xAxis` is "horizontal" in it; both unit and orthogonal.
    Vec3 normal = Vec3::UnitZ();
    Vec3 xAxis = Vec3::UnitX();
    // NOLINTBEGIN(readability-redundant-member-init): see PolylineEntity::bulges.
    // Linear, Aligned: the two origins. Angular: the vertex and a point on
    // each arm. Radius, Diameter: the center and the point on the curve.
    std::vector<Vec3> origins{};
    // A point of the dimension line (Linear, Aligned), of the dimension arc
    // (Angular), or where the text goes (Radius, Diameter).
    Vec3 line = Vec3::Zero();
    double rotation = 0.0; // Linear: direction of the dimension line in the plane, radians
    std::optional<Vec3> textAt = std::nullopt;      // the text moved by the user
    std::optional<double> textAngle = std::nullopt; // option Angle, radians
    std::string text{};                             // empty: the measure; "<>" stands for it
    DimStyleId style{};
    std::vector<std::optional<Anchor>> anchors{}; // one per origin
    DimensionGraphics graphics{};                 // derived, not saved (design 018 §5.4)
    // NOLINTEND(readability-redundant-member-init)

    friend bool operator==(const DimensionEntity&, const DimensionEntity&) = default;
};

// REQ-019-12 (ADR 0017): a piece of the boundary of a region.
using EdgeShape = std::variant<LineEntity, ArcEntity, CircleEntity, EllipseEntity, SplineEntity>;

struct RegionEdge
{
    EdgeShape shape;
    bool reversed = false; // walked from the end to the start of the curve

    friend bool operator==(const RegionEdge&, const RegionEdge&) = default;
};

// Closed: each edge ends where the next starts.
using RegionLoop = std::vector<RegionEdge>;

// REQ-021-14: the elements of the structured mesh of a region; REQ-022-07,
// 08: of the free mesh (Quad: all Quad4, by recombination and splitting).
enum class RegionElement : std::uint8_t { Quad, Tri };

// REQ-022-01 (ADR 0021): the free (Delaunay) mesh is the default; the
// structured mesh of 021 is chosen per region.
enum class RegionMethod : std::uint8_t { Free, Structured };

// Feature 026 (ADR 0025): how a section is swept into a volume.
enum class SweepKind : std::uint8_t { Extrusion, Revolution };

// REQ-026-08: the layers of a sweep. Without a number, from the size.
struct LayerOptions
{
    // Where the layers get thin.
    enum class Grading : std::uint8_t { None, Start, End, Both };
    std::optional<int> count = std::nullopt; // >= 1
    Grading grading = Grading::None;
    double ratio = 1.0; // the largest layer over the smallest, >= 1

    friend bool operator==(const LayerOptions&, const LayerOptions&) = default;
};

// REQ-026-05: the sweep of a region (WCS), followed by its transformations.
struct RegionSweep
{
    SweepKind kind = SweepKind::Extrusion;
    Vec3 vector = Vec3::Zero(); // Extrusion, not in the plane of the region
    // Revolution: about an axis in the plane that does not cross the region,
    // counterclockwise about the unit direction, 0 < angle <= 2 pi.
    Vec3 axisPoint = Vec3::Zero();
    Vec3 axisDirection = Vec3::UnitX();
    double angle = 0.0;
    LayerOptions layers{}; // NOLINT(readability-redundant-member-init)

    friend bool operator==(const RegionSweep&, const RegionSweep&) = default;
};

// REQ-021-03, 07, 14 (ADR 0020): how a region is meshed. Data of the
// region, followed by its transformations; the mesher reads it.
struct RegionMeshOptions
{
    // NOLINTBEGIN(readability-redundant-member-init): designated initializers.
    // Empty: the automatic corners (REQ-021-02); else 3 or 4 points on the
    // outer loop, in the order picked.
    std::vector<Vec3> corners{};
    // Per direction (>= 1); empty: from the MESH size (REQ-021-06).
    std::optional<std::array<int, 2>> divisions = std::nullopt;
    // NOLINTEND(readability-redundant-member-init)
    RegionElement element = RegionElement::Quad;
    RegionMethod method = RegionMethod::Free; // REQ-022-01
    // REQ-022-02: the element size of the region (> 0); empty: the MESH
    // size, else 1/20 of the diagonal of its box (free).
    std::optional<double> size = std::nullopt;
    // REQ-026-05: with one, MESH gives the 3D elements of the sweep (Quad:
    // hexahedra, Tri: prisms) in place of the 2D ones.
    std::optional<RegionSweep> sweep = std::nullopt;

    friend bool operator==(const RegionMeshOptions&, const RegionMeshOptions&) = default;
};

// REQ-019-12: a planar face bounded by loops, as the DXF REGION.
struct RegionEntity
{
    Vec3 normal = Vec3::UnitZ();
    // loops[0]: the outer one, counterclockwise about the normal; the rest
    // holes, clockwise (design 019 §5.4).
    std::vector<RegionLoop> loops{}; // NOLINT(readability-redundant-member-init)
    RegionMeshOptions mesh{};        // NOLINT(readability-redundant-member-init): ADR 0020

    friend bool operator==(const RegionEntity&, const RegionEntity&) = default;
};

// REQ-027-13: a solid is meshed by sweep (026, the default) or by the
// Tri3/Quad4 mesh of its faces (Surface, 027). REQ-037-01, 02: or by
// tetrahedra, also when Sweep, without a mode chosen, cannot sweep it.
enum class SolidMeshKind : std::uint8_t { Sweep, Surface, Tetrahedra };

// REQ-026-17 (ADR 0025): how a solid is meshed. Data of the solid, followed by
// its copies and transformations.
struct SolidMeshOptions
{
    std::optional<double> size = std::nullopt;   // > 0; empty: the MESH size, else 1/20 of the box
    RegionElement element = RegionElement::Quad; // Quad: hexahedra; Tri: prisms
    RegionMethod method = RegionMethod::Free;    // of the mesh of the start face
    LayerOptions layers{};                       // NOLINT(readability-redundant-member-init)
    // Empty: automatic (REQ-026-03). The direction: of the extrusion or of
    // the axis, either way round, a unit vector (WCS).
    std::optional<SweepKind> mode = std::nullopt;
    std::optional<Vec3> direction = std::nullopt;
    SolidMeshKind kind = SolidMeshKind::Sweep; // REQ-027-13

    friend bool operator==(const SolidMeshOptions&, const SolidMeshOptions&) = default;
};

// REQ-027-12 (ADR 0026): how a surface (or a solid of kind Surface) is
// meshed. Data of the surface, followed by its copies and transformations.
struct SurfaceMeshOptions
{
    std::optional<double> size = std::nullopt; // > 0; empty: the MESH size, else 1/20 of the box
    RegionElement element = RegionElement::Tri;
    RegionMethod method = RegionMethod::Free;

    friend bool operator==(const SurfaceMeshOptions&, const SurfaceMeshOptions&) = default;
};

class SolidShape; // detail/solid_shape.hpp (OpenCASCADE inside, ADR 0018)

// REQ-019b-01 (ADR 0018): a closed, valid volume. Immutable: copies share
// the shape; the operations of solid.hpp make new ones.
struct SolidEntity
{
    std::shared_ptr<const SolidShape> shape;
    SolidMeshOptions mesh{}; // NOLINT(readability-redundant-member-init): ADR 0025

    // Feature 019b: the same description (solidRecord), or the same shape;
    // and the same mesh options (026).
    friend bool operator==(const SolidEntity&, const SolidEntity&) noexcept;
};

// REQ-027-01 (ADR 0026): an open shell of faces of any shape, one connected
// piece, valid. Immutable, as a solid: copies share the shape.
struct SurfaceEntity
{
    std::shared_ptr<const SolidShape> shape;
    SurfaceMeshOptions mesh{}; // NOLINT(readability-redundant-member-init)

    // The same description (surfaceRecord), or the same shape; and the same
    // mesh options.
    friend bool operator==(const SurfaceEntity&, const SurfaceEntity&) noexcept;
};

using EntityShape =
    std::variant<PointEntity, LineEntity, PolylineEntity, CircleEntity, ArcEntity, EllipseEntity,
                 SplineEntity, DimensionEntity, RegionEntity, SolidEntity, SurfaceEntity>;

// Every point of a dimension (origins, line, text, graphics) through `map`;
// the plane is left to the caller.
template <typename Map>
void mapPoints(DimensionEntity& dimension, const Map& map)
{
    for (Vec3& p : dimension.origins) {
        p = map(p);
    }
    dimension.line = map(dimension.line);
    if (dimension.textAt) {
        dimension.textAt = map(*dimension.textAt);
    }
    for (auto& [a, b] : dimension.graphics.lines) {
        a = map(a);
        b = map(b);
    }
    for (auto& triangle : dimension.graphics.triangles) {
        for (Vec3& p : triangle) {
            p = map(p);
        }
    }
    for (Vec3& p : dimension.graphics.textBox) {
        p = map(p);
    }
}

// REQ-016-22: the stable identity of a layer; LayerId{0} is the layer "0".
enum class LayerId : std::uint32_t {};

// REQ-016-23: an RGB color; white is the color of the layer "0".
struct Color
{
    std::uint8_t r = 255;
    std::uint8_t g = 255;
    std::uint8_t b = 255;

    friend bool operator==(const Color&, const Color&) = default;
};

// REQ-016-22: a layer of the drawing. Layer{} is the layer "0" of a new
// drawing: white, visible and unlocked.
struct Layer
{
    LayerId id{};
    std::string name = "0";
    Color color = Color{};
    bool visible = true;
    bool locked = false;

    friend bool operator==(const Layer&, const Layer&) = default;
};

// REQ-018-25 (design 018 §4.2): a dimension style. DimStyle{} is the
// "Standard" of a new drawing; the lengths are in drawing units.
struct DimStyle
{
    DimStyleId id{};
    std::string name = "Standard";
    double textHeight = 2.5;
    double arrowSize = 2.5;
    double extensionOffset = 0.625; // from the origin to the start of an extension line
    double extensionBeyond = 1.25;  // how far an extension line passes the dimension line
    double textGap = 0.625;         // between the text and the dimension line
    int decimals = 2;               // 0 to 8
    int angleDecimals = 0;          // 0 to 8
    double scale = 1.0;             // the linear measure times this (> 0)
    // NOLINTBEGIN(readability-redundant-member-init): see PolylineEntity::bulges.
    std::string prefix{};
    std::string suffix{};
    // NOLINTEND(readability-redundant-member-init)
    bool textAbove = true; // over the dimension line, or in a gap in its middle

    friend bool operator==(const DimStyle&, const DimStyle&) = default;
};

// REQ-019-01 (design 019 §4.1): a user coordinate system, an origin and
// right-handed orthonormal axes given in the WCS. Ucs{} is the World.
struct Ucs
{
    Vec3 origin = Vec3::Zero();
    Vec3 x = Vec3::UnitX();
    Vec3 y = Vec3::UnitY();

    [[nodiscard]] Vec3 z() const; // x cross y
    // The origin and the axes of the WCS, within `tol` (a length; the axes
    // are compared as unit vectors).
    [[nodiscard]] bool isWorld(double tol) const;
    // A point given in this system, in the WCS, and the other way round.
    [[nodiscard]] Vec3 toWorld(const Vec3& local) const;
    [[nodiscard]] Vec3 toLocal(const Vec3& world) const;
    // A vector given in this system, in the WCS.
    [[nodiscard]] Vec3 directionToWorld(const Vec3& local) const;

    friend bool operator==(const Ucs&, const Ucs&) = default;
};

// REQ-019-05: the stable identity of a named UCS; ids are never reused.
enum class UcsId : std::uint32_t {};

// REQ-019-05: a saved UCS.
struct NamedUcs
{
    UcsId id{};
    std::string name;
    Ucs ucs;

    friend bool operator==(const NamedUcs&, const NamedUcs&) = default;
};

// REQ-019-01, 05, 15 (design 019 §5.9): what a project keeps of the UCS and
// of REGION besides the entities.
struct UcsTable
{
    Ucs current;
    std::vector<NamedUcs> named{}; // NOLINT(readability-redundant-member-init)
    std::uint32_t lastId = 0;      // the last named UCS id reserved
};

// REQ-005-01, 016-23
struct Entity
{
    EntityId id{};
    EntityShape shape;
    LayerId layer{};                           // REQ-016-23
    std::optional<Color> color = std::nullopt; // nullopt: the color of the layer
};

// REQ-018-18: a dimension, which snaps, cuts, meshes and the model leave out.
[[nodiscard]] inline bool isDimension(const Entity& entity) noexcept
{
    return std::holds_alternative<DimensionEntity>(entity.shape);
}

// REQ-019-12: a region, which the mesh and the model leave out.
[[nodiscard]] inline bool isRegion(const Entity& entity) noexcept
{
    return std::holds_alternative<RegionEntity>(entity.shape);
}

// REQ-019b-01: a solid, which the mesh and the model leave out.
[[nodiscard]] inline bool isSolid(const Entity& entity) noexcept
{
    return std::holds_alternative<SolidEntity>(entity.shape);
}

// REQ-027-01: a surface, which the cuts and the model leave out.
[[nodiscard]] inline bool isSurface(const Entity& entity) noexcept
{
    return std::holds_alternative<SurfaceEntity>(entity.shape);
}

// REQ-019-26, REQ-019b-22, REQ-027-10: what OFFSET, TRIM, EXTEND, FILLET,
// CHAMFER, JOIN and BREAK leave out.
[[nodiscard]] inline bool isLeftOutByCuts(const Entity& entity) noexcept
{
    return isDimension(entity) || isRegion(entity) || isSolid(entity) || isSurface(entity);
}

// REQ-027-08, 09 (ADR 0026): the shape of a solid or of a surface (what is
// drawn, picked and snapped to as faces and edges); null for the others or
// without a shape.
[[nodiscard]] inline const SolidShape* bodyOf(const EntityShape& shape) noexcept
{
    if (const auto* solid = std::get_if<SolidEntity>(&shape)) {
        return solid->shape.get();
    }
    if (const auto* surface = std::get_if<SurfaceEntity>(&shape)) {
        return surface->shape.get();
    }
    return nullptr;
}

// A straight piece of an entity.
struct Segment
{
    Vec3 a = Vec3::Zero();
    Vec3 b = Vec3::Zero();
    EntityId entity{};
};

struct Box
{
    Vec3 min = Vec3::Zero();
    Vec3 max = Vec3::Zero();
};

// REQ-017-29 to 31 (ADR 0015): where an entity added by an edit came from,
// so that the model's targets can follow it. Copies have none.
struct Derivation
{
    enum class Kind : std::uint8_t {
        Piece,  // `entity` is a new piece of `from[0]`, which was split (and keeps its id)
        Joined, // `from` were absorbed into `entity` (JOIN) and are gone
        Bridge, // `entity` joins `from[0]` and `from[1]` (FILLET, CHAMFER)
        // REQ-024-10: the loops of the region `entity` were reversed (MIRROR):
        // edge i of a loop of n edges is now edge n - 1 - i.
        Reversed,
        // REQ-026-23 (ADR 0025): `entity`, a solid whose shape was made anew,
        // has the faces `faces` of the solid `from[0]` (itself or one that
        // went into it) as it was before the edit. A solid with none of
        // these keeps the numbers of its faces.
        Faces,
    };
    Kind kind = Kind::Piece;
    EntityId entity{};
    std::vector<EntityId> from;
    // Faces: (face of from[0] before the edit, face of `entity` after it).
    std::vector<std::pair<int, int>> faces{}; // NOLINT(readability-redundant-member-init)

    friend bool operator==(const Derivation&, const Derivation&) = default;
};

// REQ-028-13: the order of the elements the MESH makes of the regions,
// solids and surfaces (the bars stay Line2).
enum class ElementOrder : std::uint8_t { Linear, Quadratic };

// REQ-029-10: the family of the quadratic elements (ignored when Linear).
enum class ElementFamily : std::uint8_t { Serendipity, Lagrange };

// REQ-028-13: kept in the drawing and the project, changed as an edit (one
// undo step, DrawingEdit::meshSettings).
struct MeshSettings
{
    ElementOrder order = ElementOrder::Linear;
    ElementFamily family = ElementFamily::Serendipity;

    friend bool operator==(const MeshSettings&, const MeshSettings&) = default;
};

// One reversible change of a drawing (REQ-005-31, 32): the entities taken
// out and the entities put in. An entity moved is taken out with its old
// shape and put in with the new one, under the same id. REQ-016-27: the
// layers likewise (a layer renamed or recolored is taken out as it was and
// put in as it is, under the same id), and the current layer before and
// after, so that a layer change is an undo step as well.
struct DrawingEdit
{
    std::vector<Entity> removed;
    std::vector<Entity> added;
    // NOLINTBEGIN(readability-redundant-member-init): see PolylineEntity::bulges.
    std::vector<Layer> layersRemoved{};
    std::vector<Layer> layersAdded{};
    // NOLINTEND(readability-redundant-member-init)
    std::optional<std::pair<LayerId, LayerId>> current = std::nullopt; // before, after
    // REQ-017-29 to 31: the lineage of entities among `added`, in the order
    // it happened; apply() and revert() ignore it.
    std::vector<Derivation> derived{}; // NOLINT(readability-redundant-member-init)
    // REQ-018-25: the dimension styles, as the layers, and the current one
    // before and after.
    // NOLINTBEGIN(readability-redundant-member-init): see PolylineEntity::bulges.
    std::vector<DimStyle> stylesRemoved{};
    std::vector<DimStyle> stylesAdded{};
    std::optional<std::pair<DimStyleId, DimStyleId>> currentStyle = std::nullopt;
    // REQ-018-23 (design 018 §5.3): the copies the edit made among `added`,
    // as (original, copy); apply() and revert() ignore them.
    std::vector<std::pair<EntityId, EntityId>> copies{};
    // REQ-019-34: the named UCS, as the layers. The current UCS is not here
    // (REQ-019-11).
    std::vector<NamedUcs> ucsRemoved{};
    std::vector<NamedUcs> ucsAdded{};
    // NOLINTEND(readability-redundant-member-init)
    // REQ-028-13: the mesh settings before and after.
    std::optional<std::pair<MeshSettings, MeshSettings>> meshSettings = std::nullopt;

    // A lineage and the copies always come with entities added, so they are
    // not looked at.
    [[nodiscard]] bool empty() const noexcept
    {
        return removed.empty() && added.empty() && layersRemoved.empty() && layersAdded.empty() &&
               !current.has_value() && stylesRemoved.empty() && stylesAdded.empty() &&
               !currentStyle.has_value() && ucsRemoved.empty() && ucsAdded.empty() &&
               !meshSettings.has_value();
    }
    // Folds `next` (applied after this edit) into this one, so that a whole
    // command is a single undo step. The lineages and the copies are
    // concatenated; one whose entity `next` takes out again goes with it.
    void append(const DrawingEdit& next);
};

// The drawing document (REQ-005-01, 02). Entities keep their id for ever;
// ids are never reused, also after undoing.
// REQ-019b-18: how the viewport shows the solids.
enum class VisualStyle : std::uint8_t { ShadedWithEdges, Wireframe };

// REQ-019b-14, 15, 18, 25: kept in the drawing and the project, outside the
// undo, like keepRegionSources.
struct SolidSettings
{
    VisualStyle style = VisualStyle::ShadedWithEdges;
    double filletRadius = 1.0;
    double chamferFirst = 1.0;
    double chamferSecond = 1.0;
    int isolines = 4; // REQ-019b-30: per direction of each curved face, 0 to 2047

    friend bool operator==(const SolidSettings&, const SolidSettings&) = default;
};

// NOLINTNEXTLINE(bugprone-exception-escape): moving the index can only fail to allocate.
class Drawing
{
public:
    // Reserves a fresh id.
    [[nodiscard]] EntityId nextId() noexcept;
    // REQ-014-03: the last id reserved, which the project file keeps.
    [[nodiscard]] std::uint64_t lastId() const noexcept { return m_lastId; }

    [[nodiscard]] const Entity* find(EntityId id) const;
    [[nodiscard]] std::span<const Entity> entities() const noexcept { return m_entities; }
    [[nodiscard]] std::size_t size() const noexcept { return m_entities.size(); }
    [[nodiscard]] bool empty() const noexcept { return m_entities.empty(); }
    // REQ-011-12 (design 011 §5.3): one per state. apply() gives a revision
    // never seen before; revert() brings back the one before the edit it
    // reverts (the undo is LIFO).
    [[nodiscard]] std::uint64_t revision() const noexcept { return m_revision; }
    // REQ-018-33 (design 018 §5.8): as the revision, but it only moves on
    // with an apply that changes entities that are not dimensions, or the
    // layers: what the mesh and the results depend on.
    [[nodiscard]] std::uint64_t geometryRevision() const noexcept { return m_geometryRevision; }
    [[nodiscard]] std::optional<Box> bounds() const;
    // Distance under which two points are the same: 1e-9 x max(1, diagonal).
    [[nodiscard]] double tolerance() const;

    // REQ-016-22: the layers, in the order of their ids (the order they
    // were made in); the layer "0" always comes first.
    [[nodiscard]] std::span<const Layer> layers() const noexcept { return m_layers; }
    [[nodiscard]] const Layer* findLayer(LayerId id) const;
    // Without telling capitals from small letters (ASCII).
    [[nodiscard]] const Layer* findLayer(std::string_view name) const;
    // The layer of the new entities; always visible and unlocked.
    [[nodiscard]] LayerId currentLayer() const noexcept { return m_currentLayer; }
    // Reserves a fresh layer id; ids are never reused, as the entity ids.
    [[nodiscard]] LayerId nextLayerId() noexcept;
    // REQ-018-25: the dimension styles, in the order of their ids; the
    // "Standard" (id 0) always comes first.
    [[nodiscard]] std::span<const DimStyle> dimStyles() const noexcept { return m_dimStyles; }
    [[nodiscard]] const DimStyle* findDimStyle(DimStyleId id) const;
    // Without telling capitals from small letters (ASCII).
    [[nodiscard]] const DimStyle* findDimStyle(std::string_view name) const;
    // The style of the new dimensions.
    [[nodiscard]] DimStyleId currentDimStyle() const noexcept { return m_currentDimStyle; }
    // Reserves a fresh style id; ids are never reused.
    [[nodiscard]] DimStyleId nextDimStyleId() noexcept;
    // REQ-019-01, 11: the current UCS; a new drawing has the World. Setting
    // it is not an edit: no revision, nothing to undo.
    [[nodiscard]] const Ucs& currentUcs() const noexcept { return m_currentUcs; }
    void setCurrentUcs(const Ucs& ucs) noexcept { m_currentUcs = ucs; }
    // REQ-019-05: the named UCS, in the order of their ids.
    [[nodiscard]] std::span<const NamedUcs> namedUcs() const noexcept { return m_namedUcs; }
    [[nodiscard]] const NamedUcs* findUcs(UcsId id) const;
    // Without telling capitals from small letters (ASCII).
    [[nodiscard]] const NamedUcs* findUcs(std::string_view name) const;
    // Reserves a fresh named UCS id; ids are never reused.
    [[nodiscard]] UcsId nextUcsId() noexcept;
    // REQ-019-29: the last named UCS id reserved, which the project keeps.
    [[nodiscard]] std::uint32_t lastUcsId() const noexcept { return m_lastUcsId; }
    // REQ-019-15: REGION keeps the curves it used (DELOBJ); saved, not undone.
    [[nodiscard]] bool keepRegionSources() const noexcept { return m_keepRegionSources; }
    void setKeepRegionSources(bool keep) noexcept { m_keepRegionSources = keep; }
    // REQ-019b-14, 15, 18: the visual style and the measures of FILLETEDGE
    // and CHAMFEREDGE; saved, not undone.
    [[nodiscard]] const SolidSettings& solidSettings() const noexcept { return m_solidSettings; }
    void setSolidSettings(const SolidSettings& settings) noexcept { m_solidSettings = settings; }
    // REQ-028-13: the order of the elements of the MESH. The commands change
    // it with an edit (changeMeshSettings); setting it here is not an edit
    // (no revision, nothing to undo): for loading a project, after restore(),
    // which gives the default settings.
    [[nodiscard]] const MeshSettings& meshSettings() const noexcept { return m_meshSettings; }
    void setMeshSettings(const MeshSettings& settings) noexcept { m_meshSettings = settings; }
    // REQ-018-20, NFR-018-02 (design 018 §5.3): the dimensions with an
    // anchor on `entity`, in no particular order.
    [[nodiscard]] std::span<const EntityId> dimensionsOn(EntityId entity) const;

    // REQ-016-23: its own color, or else the color of its layer.
    [[nodiscard]] Color colorOf(const Entity& entity) const;
    // REQ-016-25: its layer is visible.
    [[nodiscard]] bool visible(const Entity& entity) const;
    // REQ-016-25: its layer is visible and not locked.
    [[nodiscard]] bool editable(const Entity& entity) const;

    // Removes `edit.removed`, then inserts `edit.added`; the same with the
    // layers, the dimension styles and the named UCS; then makes `edit.current->second` the
    // current layer and `edit.currentStyle->second` the current style.
    void apply(const DrawingEdit& edit);
    // The inverse of apply.
    void revert(const DrawingEdit& edit);
    // The last `applies` applies of a drafting command become one undo
    // step: the next revert() brings back the revision from before the
    // first. With `empty` (they cancelled out, and there is no undo step),
    // that revision comes back now.
    void foldApplies(std::size_t applies, bool empty);
    // REQ-014-03, 016-35: the entities and the layers of a project, in
    // place of these. The entities keep their order and their ids; the next
    // id comes after the larger of `lastId` and the ids, the next layer id
    // after the largest layer id. The revision is one never seen, and
    // nothing is left to undo. The ids and the layer names must be distinct,
    // the layer "0" (id 0) and `current` must be among `layers`, and every
    // entity on one of them.
    void restore(std::vector<Entity> entities, std::vector<Layer> layers, LayerId current,
                 std::uint64_t lastId);
    // The same, with only the layer "0" (a project of version 1).
    void restore(std::vector<Entity> entities, std::uint64_t lastId);
    // REQ-018-29: and the dimension styles, with `currentStyle` among them
    // and the "Standard" (id 0) as well; every dimension of one of them.
    // The layers, entities and styles are as the other restore checks.
    void restore(std::vector<Entity> entities, std::vector<Layer> layers, LayerId current,
                 std::vector<DimStyle> styles, DimStyleId currentStyle, std::uint64_t lastId);
    // REQ-019-29: and the UCS (the current one, the named ones with distinct
    // ids and names, none called "World") and the option of REGION. The
    // other restores give the World, no named UCS and the option off.
    void restore(std::vector<Entity> entities, std::vector<Layer> layers, LayerId current,
                 std::vector<DimStyle> styles, DimStyleId currentStyle, std::uint64_t lastId,
                 UcsTable ucs, bool keepRegionSources);
    // REQ-019b-25: and the settings of the solids. The other restores give
    // the default ones.
    void restore(std::vector<Entity> entities, std::vector<Layer> layers, LayerId current,
                 std::vector<DimStyle> styles, DimStyleId currentStyle, std::uint64_t lastId,
                 UcsTable ucs, bool keepRegionSources, const SolidSettings& solids);

private:
    void insert(const Entity& entity);
    void erase(EntityId id);

    void insertLayer(const Layer& layer);
    void eraseLayer(LayerId id);
    void insertStyle(const DimStyle& style);
    void eraseStyle(DimStyleId id);
    void insertUcs(const NamedUcs& ucs);
    void eraseUcs(UcsId id);
    // The index of the dimensions by the entities of their anchors.
    void indexAnchors(const Entity& entity);
    void unindexAnchors(const Entity& entity);

    std::vector<Entity> m_entities;
    std::unordered_map<std::uint64_t, std::size_t> m_index;
    std::vector<Layer> m_layers{Layer{}}; // sorted by id
    LayerId m_currentLayer{};
    std::uint32_t m_lastLayerId = 0;
    std::vector<DimStyle> m_dimStyles{DimStyle{}}; // sorted by id
    DimStyleId m_currentDimStyle{};
    std::uint32_t m_lastDimStyleId = 0;
    Ucs m_currentUcs;
    std::vector<NamedUcs> m_namedUcs; // sorted by id
    std::uint32_t m_lastUcsId = 0;
    bool m_keepRegionSources = false;
    SolidSettings m_solidSettings;
    MeshSettings m_meshSettings;
    std::unordered_map<std::uint64_t, std::vector<EntityId>> m_dimensionsOn;
    std::uint64_t m_lastId = 0;
    std::uint64_t m_revision = 0;
    std::uint64_t m_lastRevision = 0;     // the revisions handed out so far
    std::vector<std::uint64_t> m_earlier; // the revision before each apply
    std::uint64_t m_geometryRevision = 0;
    std::uint64_t m_lastGeometryRevision = 0;
    std::vector<std::uint64_t> m_earlierGeometry; // the geometry revision before each apply
};

// REQ-028-13: the edit that makes `settings` the mesh settings of `drawing`
// (one undo step); empty when they already are.
[[nodiscard]] DrawingEdit changeMeshSettings(const Drawing& drawing, const MeshSettings& settings);

// REQ-016-24: why a change of the layers was refused; nothing changes.
enum class LayerRefusal : std::uint8_t {
    EmptyName,    // the name is empty (or only blanks)
    NameTaken,    // another layer has the name (capitals aside)
    LayerZero,    // the layer "0" cannot be renamed nor deleted
    HasEntities,  // a layer with entities cannot be deleted
    CurrentLayer, // the current layer cannot be deleted, hidden nor locked
    UnknownLayer, // no layer has the id
};

struct LayerProblem
{
    LayerRefusal reason = LayerRefusal::UnknownLayer;
    std::size_t entities = 0; // HasEntities: how many
};

// REQ-016-22, 24, 27: the changes of the layer panel, checked against the
// drawing, as edits to apply (one undo step each). The names lose their
// leading and trailing blanks.
//
// A new visible, unlocked layer with a fresh id.
[[nodiscard]] tl::expected<DrawingEdit, LayerProblem> addLayer(Drawing& drawing,
                                                               std::string_view name, Color color);
[[nodiscard]] tl::expected<DrawingEdit, LayerProblem>
renameLayer(const Drawing& drawing, LayerId id, std::string_view name);
[[nodiscard]] tl::expected<DrawingEdit, LayerProblem> deleteLayer(const Drawing& drawing,
                                                                  LayerId id);
// The layer of id `changed.id` becomes `changed`: name, color, visibility
// and lock. An empty edit when nothing changes.
[[nodiscard]] tl::expected<DrawingEdit, LayerProblem> changeLayer(const Drawing& drawing,
                                                                  const Layer& changed);
// A hidden or locked layer made current is shown and unlocked in the same
// edit, since the current layer is always visible and unlocked.
[[nodiscard]] tl::expected<DrawingEdit, LayerProblem> setCurrentLayer(const Drawing& drawing,
                                                                      LayerId id);
// REQ-016-26, 27: the entities of `ids` moved to `layer` (which must exist)
// or given `color` (nullopt: the color of their layer). Unknown ids and the
// entities already so are left out; nothing left gives an empty edit.
[[nodiscard]] DrawingEdit assignLayer(const Drawing& drawing, std::span<const EntityId> ids,
                                      LayerId layer);
[[nodiscard]] DrawingEdit assignColor(const Drawing& drawing, std::span<const EntityId> ids,
                                      std::optional<Color> color);

// Straight pieces: none for a point, one for a line, n - 1 (open) or n
// (closed) for a straight polyline; the other curves approximated with
// chords within 1e-3 of the diagonal of their box (015).
[[nodiscard]] std::vector<Segment> segmentsOf(const Entity& entity);
// REQ-016-30: the approximation of an entity for the screen and the
// picking, with chords within `sag` of the curve (finite and positive;
// throws std::invalid_argument otherwise). Lines and straight polylines
// keep their vertices, whatever the sag.
[[nodiscard]] std::vector<Segment> segmentsOf(const Entity& entity, double sag);
// Vertices of an entity: the point, both ends of a line, the vertices of a
// polyline; the ends of the other curves, only the start when closed
// (REQ-016-28).
[[nodiscard]] std::vector<Vec3> verticesOf(const Entity& entity);
// A copy of `entity` moved by `by`, with id `id`.
[[nodiscard]] Entity translated(const Entity& entity, const Vec3& by, EntityId id);

} // namespace fem::geom
