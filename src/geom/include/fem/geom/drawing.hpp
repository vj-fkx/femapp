#pragma once

#include <Eigen/Core>
#include <cstddef>
#include <cstdint>
#include <numbers>
#include <optional>
#include <span>
#include <unordered_map>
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

using EntityShape = std::variant<PointEntity, LineEntity, PolylineEntity, CircleEntity, ArcEntity,
                                 EllipseEntity, SplineEntity>;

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

// REQ-005-01, 016-23
struct Entity
{
    EntityId id{};
    EntityShape shape;
    LayerId layer{};                           // REQ-016-23
    std::optional<Color> color = std::nullopt; // nullopt: the color of the layer
};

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

// One reversible change of a drawing (REQ-005-31, 32): the entities taken
// out and the entities put in. An entity moved is taken out with its old
// shape and put in with the new one, under the same id.
struct DrawingEdit
{
    std::vector<Entity> removed;
    std::vector<Entity> added;

    [[nodiscard]] bool empty() const noexcept { return removed.empty() && added.empty(); }
    // Folds `next` (applied after this edit) into this one, so that a whole
    // command is a single undo step.
    void append(const DrawingEdit& next);
};

// The drawing document (REQ-005-01, 02). Entities keep their id for ever;
// ids are never reused, also after undoing.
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
    [[nodiscard]] std::optional<Box> bounds() const;
    // Distance under which two points are the same: 1e-9 x max(1, diagonal).
    [[nodiscard]] double tolerance() const;

    // Removes `edit.removed`, then inserts `edit.added`.
    void apply(const DrawingEdit& edit);
    // The inverse of apply.
    void revert(const DrawingEdit& edit);
    // The last `applies` applies of a drafting command become one undo
    // step: the next revert() brings back the revision from before the
    // first. With `empty` (they cancelled out, and there is no undo step),
    // that revision comes back now.
    void foldApplies(std::size_t applies, bool empty);
    // REQ-014-03: the entities of a project, in their order and with their
    // ids, in place of these. The next id comes after the larger of
    // `lastId` and the ids; the revision is one never seen, and nothing is
    // left to undo. The ids must be distinct.
    void restore(std::vector<Entity> entities, std::uint64_t lastId);

private:
    void insert(const Entity& entity);
    void erase(EntityId id);

    std::vector<Entity> m_entities;
    std::unordered_map<std::uint64_t, std::size_t> m_index;
    std::uint64_t m_lastId = 0;
    std::uint64_t m_revision = 0;
    std::uint64_t m_lastRevision = 0;     // the revisions handed out so far
    std::vector<std::uint64_t> m_earlier; // the revision before each apply
};

// Straight pieces: none for a point, one for a line, n - 1 (open) or n
// (closed) for a polyline.
[[nodiscard]] std::vector<Segment> segmentsOf(const Entity& entity);
// Vertices of an entity (the point, both ends, the polyline vertices).
[[nodiscard]] std::vector<Vec3> verticesOf(const Entity& entity);
// A copy of `entity` moved by `by`, with id `id`.
[[nodiscard]] Entity translated(const Entity& entity, const Vec3& by, EntityId id);

} // namespace fem::geom
