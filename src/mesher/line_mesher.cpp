#include <fem/core/mesh_builder.hpp>
#include <fem/geom/box_tree.hpp>
#include <fem/geom/curve.hpp>
#include <fem/geom/curve_algorithms.hpp>
#include <fem/mesher/line_mesher.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <span>
#include <stdexcept>
#include <unordered_map>
#include <variant>

namespace fem::mesher {

namespace {

using geom::Vec3;

// The box of the segment a-b grown by `margin` on every side.
geom::Box segmentBox(const Vec3& a, const Vec3& b, double margin)
{
    return geom::grown({.min = a.cwiseMin(b), .max = a.cwiseMax(b)}, margin);
}

// A piece of an entity (design §5.1, §5.5, 016 §5.8): a straight one as a
// line over [0, 1] (the fast path of 009), or a curve over its domain: an
// arc piece of a polyline, a circle, an arc, an ellipse or a spline.
struct Piece
{
    std::size_t entity = 0; // index in the list of entities meshed
    int segment = 0;        // the piece of the entity: 0, or the piece of a polyline
    geom::LineCurve line{Vec3::Zero(), Vec3::UnitX()};
    std::int32_t curve = -1; // index in the curves of meshLines; -1 when straight
    std::int32_t startCandidate = 0;
    std::int32_t endCandidate = 0;
    bool ignored = false;

    [[nodiscard]] bool straight() const { return curve < 0; }
    [[nodiscard]] const Vec3& a() const { return line.start(); }
    [[nodiscard]] const Vec3& b() const { return line.end(); }
    // The point at t in [0, 1] of a straight piece, the end exact.
    [[nodiscard]] Vec3 at(double t) const { return t >= 1.0 ? b() : line.point(t); }
};

// The shape of a piece: a line, or a curve (then `line` is not used).
struct PieceShape
{
    geom::LineCurve line{Vec3::Zero(), Vec3::UnitX()};
    std::unique_ptr<geom::Curve> curve;
};

// The pieces of an entity, in order (016 §5.8): none for a point or a
// polyline of fewer than two vertices.
std::vector<PieceShape> shapesOf(const geom::Entity& entity)
{
    std::vector<PieceShape> shapes;
    // A line needs no curve to build (design §14, NFR-015-02).
    if (const auto* line = std::get_if<geom::LineEntity>(&entity.shape)) {
        shapes.push_back({.line = geom::LineCurve(line->start, line->end), .curve = nullptr});
        return shapes;
    }
    const auto* polyline = std::get_if<geom::PolylineEntity>(&entity.shape);
    if (polyline != nullptr && polyline->vertices.size() < 2) {
        return shapes;
    }
    std::unique_ptr<geom::Curve> curve = geom::curveOf(entity);
    if (curve == nullptr) {
        return shapes;
    }
    if (curve->kind() == geom::CurveKind::Line) {
        const auto& line = static_cast<const geom::LineCurve&>(*curve);
        shapes.push_back({.line = geom::LineCurve(line.start(), line.end()), .curve = nullptr});
        return shapes;
    }
    if (curve->kind() != geom::CurveKind::Polyline) {
        shapes.push_back(
            {.line = geom::LineCurve(Vec3::Zero(), Vec3::UnitX()), .curve = std::move(curve)});
        return shapes;
    }
    const auto& pieces = static_cast<const geom::PolylineCurve&>(*curve);
    shapes.reserve(pieces.pieceCount());
    for (std::size_t k = 0; k < pieces.pieceCount(); ++k) {
        if (pieces.straight(k)) {
            shapes.push_back({.line = pieces.pieceAt(k), .curve = nullptr});
        } else {
            shapes.push_back({.line = pieces.pieceAt(k),
                              .curve = std::make_unique<geom::ArcCurve>(pieces.arcAt(k))});
        }
    }
    return shapes;
}

// REQ-009-03 (design 009 §5.3): the parameter of a point on the interior of
// a piece, farther than the tolerance from both ends along it, through
// closestPoint (design §5.5; on curves 016 §5.8).
std::optional<double> interiorParameter(const Vec3& p, const geom::Curve& curve, double tolerance)
{
    const geom::CurveProjection found = geom::closestPoint(curve, p, tolerance);
    if (found.distance > tolerance) {
        return std::nullopt;
    }
    bool interior = false;
    if (curve.kind() == geom::CurveKind::Line) {
        // As in 009, over [0, 1].
        const double total = geom::length(curve);
        interior = found.t * total > tolerance && (1.0 - found.t) * total > tolerance;
    } else {
        const geom::Interval d = curve.domain();
        interior = geom::length(curve, d.t0, found.t) > tolerance &&
                   geom::length(curve, found.t, d.t1) > tolerance;
    }
    if (!interior) {
        return std::nullopt;
    }
    return found.t;
}

// A node candidate (design §5.4): an end, a vertex, a point or a split.
struct Candidate
{
    Vec3 position = Vec3::Zero();
    std::size_t entity = 0;
    int vertex = -1; // geom::verticesOf index; -1 for a split
};

// A split found by the contacts (REQ-009-11), by entity index; joined per
// node and kind in the report.
struct SplitEvent
{
    SplitKind kind = SplitKind::Crossing;
    std::int32_t candidate = 0;
    std::vector<std::size_t> split; // the entities split
    std::vector<std::size_t> cause; // the entity whose end or point splits them
};

// Union-find whose root is the smallest index: the first candidate in order
// gives the node its position (design §5.4).
class Merge
{
public:
    explicit Merge(std::size_t count)
        : m_parent(count)
    {
        for (std::size_t i = 0; i < count; ++i) {
            m_parent[i] = static_cast<std::int32_t>(i);
        }
    }

    std::int32_t root(std::int32_t i)
    {
        while (m_parent[static_cast<std::size_t>(i)] != i) {
            auto& p = m_parent[static_cast<std::size_t>(i)];
            p = m_parent[static_cast<std::size_t>(p)];
            i = p;
        }
        return i;
    }

    void join(std::int32_t a, std::int32_t b)
    {
        a = root(a);
        b = root(b);
        if (a != b) {
            m_parent[static_cast<std::size_t>(std::max(a, b))] = std::min(a, b);
        }
    }

private:
    std::vector<std::int32_t> m_parent;
};

struct CellHash
{
    std::size_t operator()(const std::array<std::int64_t, 3>& c) const noexcept
    {
        auto h = static_cast<std::uint64_t>(c[0]) * 0x9E3779B97F4A7C15ULL;
        h ^= static_cast<std::uint64_t>(c[1]) * 0xC2B2AE3D27D4EB4FULL + (h << 6U) + (h >> 2U);
        h ^= static_cast<std::uint64_t>(c[2]) * 0x165667B19E3779F9ULL + (h << 6U) + (h >> 2U);
        return static_cast<std::size_t>(h);
    }
};

// Joins the candidates closer than `tolerance`, through a hash grid of
// cells of that size (design §5.4).
void mergeCandidates(const std::vector<Candidate>& candidates, double tolerance, Merge& merge)
{
    if (candidates.empty()) {
        return;
    }
    Vec3 origin = candidates.front().position;
    for (const Candidate& c : candidates) {
        origin = origin.cwiseMin(c.position);
    }
    const auto cellOf = [&](const Vec3& p) {
        const Vec3 q = (p - origin) / tolerance;
        return std::array<std::int64_t, 3>{static_cast<std::int64_t>(std::floor(q.x())),
                                           static_cast<std::int64_t>(std::floor(q.y())),
                                           static_cast<std::int64_t>(std::floor(q.z()))};
    };
    std::unordered_map<std::array<std::int64_t, 3>, std::vector<std::int32_t>, CellHash> grid;
    grid.reserve(candidates.size());
    for (std::size_t i = 0; i < candidates.size(); ++i) {
        const Vec3& p = candidates[i].position;
        const auto cell = cellOf(p);
        for (std::int64_t dx = -1; dx <= 1; ++dx) {
            for (std::int64_t dy = -1; dy <= 1; ++dy) {
                for (std::int64_t dz = -1; dz <= 1; ++dz) {
                    const auto found = grid.find({cell[0] + dx, cell[1] + dy, cell[2] + dz});
                    if (found == grid.end()) {
                        continue;
                    }
                    for (const std::int32_t j : found->second) {
                        if ((candidates[static_cast<std::size_t>(j)].position - p).norm() <=
                            tolerance) {
                            merge.join(static_cast<std::int32_t>(i), j);
                        }
                    }
                }
            }
        }
        grid[cell].push_back(static_cast<std::int32_t>(i));
    }
}

bool isPoint(const geom::Entity& entity)
{
    return std::holds_alternative<geom::PointEntity>(entity.shape);
}

// REQ-009-01: the entities meshed, in drawing order.
tl::expected<std::vector<const geom::Entity*>, LineMeshError>
entitiesOf(const geom::Drawing& drawing, const LineMeshOptions& options)
{
    std::vector<const geom::Entity*> out;
    if (options.entities.empty()) {
        for (const geom::Entity& e : drawing.entities()) {
            // REQ-018-18, REQ-019-28, REQ-019b-24: the dimensions, the
            // regions and the solids are not meshed.
            if (!geom::isLeftOutByCuts(e)) {
                out.push_back(&e);
            }
        }
        return out;
    }
    LineMeshError unknown{.kind = LineMeshError::Kind::UnknownEntity, .overlaps = {}, .items = {}};
    std::vector<std::uint64_t> wanted;
    for (const geom::EntityId id : options.entities) {
        if (drawing.find(id) == nullptr) {
            unknown.items.push_back(id);
        }
        wanted.push_back(static_cast<std::uint64_t>(id));
    }
    if (!unknown.items.empty()) {
        return tl::unexpected(std::move(unknown));
    }
    std::ranges::sort(wanted);
    for (const geom::Entity& e : drawing.entities()) {
        if (std::ranges::binary_search(wanted, static_cast<std::uint64_t>(e.id)) &&
            !geom::isLeftOutByCuts(e)) {
            out.push_back(&e);
        }
    }
    return out;
}

// Builds the mesh in the order of design §5.6.
class Numbering
{
public:
    explicit Numbering(std::size_t candidates)
        : m_nodeOfRoot(candidates, -1)
    {}

    // The node of a candidate root; numbered on first use.
    std::int32_t node(std::int32_t root, const Vec3& position)
    {
        auto& n = m_nodeOfRoot[static_cast<std::size_t>(root)];
        if (n < 0) {
            n = addNode(position);
            m_rootOfNode.push_back(root);
        }
        return n;
    }

    std::int32_t interiorNode(const Vec3& position)
    {
        const std::int32_t n = addNode(position);
        m_rootOfNode.push_back(-1);
        return n;
    }

    // An element of `entity` through the nodes, with its id.
    void element(core::ElementType type, std::span<const std::int32_t> nodes, std::size_t entity,
                 int segment)
    {
        Element e{.type = type, .entity = entity, .segment = segment, .nodes = {}};
        for (const std::int32_t n : nodes) {
            e.nodes.push_back(n);
            auto& through = m_entitiesOfNode[static_cast<std::size_t>(n)];
            if (through.empty() || through.back() != entity) {
                through.push_back(entity);
            }
        }
        m_elements.push_back(std::move(e));
    }

    struct Element
    {
        core::ElementType type = core::ElementType::Line2;
        std::size_t entity = 0;
        int segment = 0;
        std::vector<std::int32_t> nodes;
    };

    [[nodiscard]] const std::vector<Vec3>& positions() const { return m_positions; }
    [[nodiscard]] const std::vector<Element>& elements() const { return m_elements; }
    [[nodiscard]] const std::vector<std::vector<std::size_t>>& entitiesOfNode() const
    {
        return m_entitiesOfNode;
    }
    [[nodiscard]] const std::vector<std::int32_t>& rootOfNode() const { return m_rootOfNode; }

private:
    std::int32_t addNode(const Vec3& position)
    {
        m_positions.push_back(position);
        m_entitiesOfNode.emplace_back();
        return static_cast<std::int32_t>(m_positions.size() - 1);
    }

    std::vector<std::int32_t> m_nodeOfRoot;
    std::vector<std::int32_t> m_rootOfNode;
    std::vector<Vec3> m_positions;
    std::vector<std::vector<std::size_t>> m_entitiesOfNode;
    std::vector<Element> m_elements;
};

core::ExternalId externalId(std::size_t index)
{
    return static_cast<core::ExternalId>(index) + 1;
}

// REQ-009-06: what a sizing may hold.
bool valid(const LineSizing& sizing)
{
    return (!sizing.divisions || *sizing.divisions >= 1) &&
           (!sizing.length || (std::isfinite(*sizing.length) && *sizing.length > 0.0)) &&
           std::isfinite(sizing.ratio) && sizing.ratio > 0.0;
}

// The number of elements of a piece of length `length` (design §5.5).
int divisionsOf(const LineSizing& sizing, double length)
{
    if (sizing.divisions) {
        return *sizing.divisions;
    }
    if (sizing.length) {
        // The 1e-9 keeps L / h = 3 + 1e-12 at 3.
        return std::max(1, static_cast<int>(std::ceil(length / *sizing.length - 1e-9)));
    }
    return 1;
}

template <typename T>
T check(core::Expected<T> value)
{
    // The data come from the generator: a refusal is a programming error
    // (design §7).
    if (!value) {
        throw std::logic_error("line mesher: " + value.error().message);
    }
    if constexpr (!std::is_void_v<T>) {
        return std::move(*value);
    }
}

} // namespace

std::string entityGroupName(geom::EntityId id)
{
    return "entity " + std::to_string(static_cast<std::uint64_t>(id));
}

tl::expected<LineMeshResult, LineMeshError> meshLines(const geom::Drawing& drawing,
                                                      const LineMeshOptions& options)
{
    auto entities = entitiesOf(drawing, options);
    if (!entities) {
        return tl::unexpected(std::move(entities.error()));
    }
    // REQ-009-06: the sizing of every entity meshed, checked first.
    if (!valid(options.defaults)) {
        return tl::unexpected(
            LineMeshError{.kind = LineMeshError::Kind::InvalidSizing, .overlaps = {}, .items = {}});
    }
    std::vector<const LineSizing*> sizingOf(entities->size(), &options.defaults);
    LineMeshError invalid{.kind = LineMeshError::Kind::InvalidSizing, .overlaps = {}, .items = {}};
    for (std::size_t e = 0; e < entities->size(); ++e) {
        const auto own = options.sizing.find(static_cast<std::uint64_t>((*entities)[e]->id));
        if (own != options.sizing.end()) {
            sizingOf[e] = &own->second;
            if (!valid(own->second)) {
                invalid.items.push_back((*entities)[e]->id);
            }
        }
    }
    if (!invalid.items.empty()) {
        return tl::unexpected(std::move(invalid));
    }
    const double tolerance = drawing.tolerance();
    LineMeshResult result;

    // 1. Pieces and node candidates (design §5.1, §5.4, 016 §5.8). The
    // pieces of a closed curve start and end at its one vertex.
    std::vector<Candidate> candidates;
    std::vector<Piece> pieces;
    std::vector<std::unique_ptr<geom::Curve>> curves;
    std::vector<std::int32_t> pointCandidate(entities->size(), -1);
    bool anyPiece = false;
    for (std::size_t e = 0; e < entities->size(); ++e) {
        const geom::Entity& entity = *(*entities)[e];
        const auto first = static_cast<std::int32_t>(candidates.size());
        const std::vector<Vec3> vertices = geom::verticesOf(entity);
        for (std::size_t v = 0; v < vertices.size(); ++v) {
            candidates.push_back(
                {.position = vertices[v], .entity = e, .vertex = static_cast<int>(v)});
        }
        if (isPoint(entity)) {
            pointCandidate[e] = first;
            continue;
        }
        const auto count = static_cast<std::int32_t>(vertices.size());
        std::vector<PieceShape> shapes = shapesOf(entity);
        for (std::size_t s = 0; s < shapes.size(); ++s) {
            const auto k = static_cast<std::int32_t>(s);
            PieceShape& shape = shapes[s];
            Piece piece{.entity = e,
                        .segment = k,
                        .line = shape.line,
                        .curve = -1,
                        .startCandidate = first + k,
                        .endCandidate = first + (k + 1) % count,
                        .ignored = false};
            if (shape.curve == nullptr) {
                piece.ignored = (shape.line.end() - shape.line.start()).norm() <= tolerance;
            } else {
                piece.ignored = geom::length(*shape.curve) <= tolerance;
                piece.curve = static_cast<std::int32_t>(curves.size());
                curves.push_back(std::move(shape.curve));
            }
            if (piece.ignored) {
                result.report.ignored.emplace_back(entity.id, k);
            } else {
                anyPiece = true;
            }
            pieces.push_back(piece);
        }
    }
    if (!anyPiece) {
        return tl::unexpected(
            LineMeshError{.kind = LineMeshError::Kind::NoLines, .overlaps = {}, .items = {}});
    }
    // The curve of a piece, its line when straight.
    const auto shapeOf = [&](const Piece& piece) -> const geom::Curve& {
        return piece.straight() ? static_cast<const geom::Curve&>(piece.line)
                                : *curves[static_cast<std::size_t>(piece.curve)];
    };
    const auto pointOf = [&](const Piece& piece, double t) {
        return piece.straight() ? piece.at(t) : shapeOf(piece).point(t);
    };

    // 2. Contacts (design §5.2, §5.3, 016 §5.8): where the pieces are
    // split, and by which node candidate.
    std::vector<std::vector<std::pair<double, std::int32_t>>> splitsOf(pieces.size());
    std::vector<SplitEvent> events;
    LineMeshError overlaps{.kind = LineMeshError::Kind::Overlaps, .overlaps = {}, .items = {}};
    // A point where the pieces pi and pj meet.
    const auto addCrossing = [&](std::size_t pi, std::size_t pj,
                                 const geom::CurveCrossing& crossing) {
        const Piece& first = pieces[pi];
        const Piece& second = pieces[pj];
        if (!crossing.firstAtEnd && !crossing.secondAtEnd) {
            // Interior to interior: a new node.
            const auto c = static_cast<std::int32_t>(candidates.size());
            candidates.push_back(
                {.position = crossing.point, .entity = first.entity, .vertex = -1});
            splitsOf[pi].emplace_back(crossing.first, c);
            splitsOf[pj].emplace_back(crossing.second, c);
            events.push_back({.kind = SplitKind::Crossing,
                              .candidate = c,
                              .split = {first.entity, second.entity},
                              .cause = {}});
        } else if (crossing.firstAtEnd != crossing.secondAtEnd) {
            // A T joint: the node is the end of the piece that lands on
            // the other.
            const bool firstSplit = crossing.secondAtEnd;
            const Piece& hit = firstSplit ? first : second;
            const Piece& end = firstSplit ? second : first;
            const double at = firstSplit ? crossing.second : crossing.first;
            const geom::Interval d = shapeOf(end).domain();
            const std::int32_t c = at < 0.5 * (d.t0 + d.t1) ? end.startCandidate : end.endCandidate;
            splitsOf[firstSplit ? pi : pj].emplace_back(
                firstSplit ? crossing.first : crossing.second, c);
            events.push_back({.kind = SplitKind::TJoint,
                              .candidate = c,
                              .split = {hit.entity},
                              .cause = {end.entity}});
        }
        // End to end: the merge of the nodes joins them.
    };
    {
        std::vector<std::size_t> live; // the pieces that are not ignored
        std::vector<geom::Box> boxes;
        for (std::size_t p = 0; p < pieces.size(); ++p) {
            if (!pieces[p].ignored) {
                live.push_back(p);
                boxes.push_back(pieces[p].straight()
                                    ? segmentBox(pieces[p].a(), pieces[p].b(), tolerance)
                                    : geom::grown(shapeOf(pieces[p]).box(), tolerance));
            }
        }
        const geom::BoxTree bvh(boxes);
        for (const auto& [i, j] : bvh.pairs(options.threads)) {
            const std::size_t pi = live[static_cast<std::size_t>(i)];
            const std::size_t pj = live[static_cast<std::size_t>(j)];
            const Piece& first = pieces[pi];
            const Piece& second = pieces[pj];
            if (first.straight() && second.straight()) {
                // Design §5.5, §14: the contact of 009 from the intersection
                // of the two pieces, without allocating.
                const geom::LineIntersection meet =
                    geom::intersectLines(first.line, second.line, tolerance);
                if (meet.overlap) {
                    const geom::Interval& on = meet.overlap->first;
                    overlaps.overlaps.push_back({.first = (*entities)[first.entity]->id,
                                                 .second = (*entities)[second.entity]->id,
                                                 .from = first.at(on.t0),
                                                 .to = first.at(on.t1)});
                    continue;
                }
                if (meet.crossing) {
                    addCrossing(pi, pj, *meet.crossing);
                }
                continue;
            }
            // 016 §5.8: a curve meets a piece at several points, or shares
            // stretches with it.
            const geom::CurveIntersection meet =
                geom::intersect(shapeOf(first), shapeOf(second), tolerance);
            for (const geom::CurveOverlap& overlap : meet.overlaps) {
                overlaps.overlaps.push_back({.first = (*entities)[first.entity]->id,
                                             .second = (*entities)[second.entity]->id,
                                             .from = pointOf(first, overlap.first.t0),
                                             .to = pointOf(first, overlap.first.t1)});
            }
            if (!meet.overlaps.empty()) {
                continue;
            }
            for (const geom::CurveCrossing& crossing : meet.crossings) {
                addCrossing(pi, pj, crossing);
            }
        }
        // REQ-009-03: points on the interior of a piece.
        std::vector<std::int32_t> found;
        for (std::size_t e = 0; e < entities->size(); ++e) {
            const std::int32_t c = pointCandidate[e];
            if (c < 0) {
                continue;
            }
            const Vec3& p = candidates[static_cast<std::size_t>(c)].position;
            bvh.query(segmentBox(p, p, tolerance), found);
            for (const std::int32_t k : found) {
                const std::size_t pk = live[static_cast<std::size_t>(k)];
                if (const auto s = interiorParameter(p, shapeOf(pieces[pk]), tolerance)) {
                    splitsOf[pk].emplace_back(*s, c);
                    events.push_back({.kind = SplitKind::PointOnLine,
                                      .candidate = c,
                                      .split = {pieces[pk].entity},
                                      .cause = {e}});
                }
            }
        }
    }
    if (!overlaps.overlaps.empty()) {
        return tl::unexpected(std::move(overlaps));
    }

    // 3. Merge (design §5.4).
    Merge merge(candidates.size());
    mergeCandidates(candidates, tolerance, merge);

    // 4. Numbering along the entities (design §5.5, §5.6, 016 §5.8): each
    // stretch between consecutive required nodes divided by the sizing of
    // its entity, along the direction of the entity.
    Numbering numbering(candidates.size());
    const auto nodeOf = [&](std::int32_t candidate) {
        const std::int32_t root = merge.root(candidate);
        return numbering.node(root, candidates[static_cast<std::size_t>(root)].position);
    };
    // A stretch of a piece between two required nodes (candidate roots).
    struct Stretch
    {
        std::size_t piece = 0;
        double from = 0.0; // the parameters on the piece
        double to = 0.0;
        std::int32_t start = 0;
        std::int32_t end = 0;
        double length = 0.0;
        int count = 0;
    };
    std::vector<Stretch> stretches;
    std::size_t next = 0;
    for (std::size_t e = 0; e < entities->size(); ++e) {
        if (pointCandidate[e] >= 0) {
            const std::array<std::int32_t, 1> node{nodeOf(pointCandidate[e])};
            numbering.element(core::ElementType::Point1, node, e, 0);
            continue;
        }
        const LineSizing& sizing = *sizingOf[e];
        stretches.clear();
        for (; next < pieces.size() && pieces[next].entity == e; ++next) {
            const Piece& piece = pieces[next];
            if (piece.ignored) {
                continue;
            }
            // The required nodes along the piece, in order; splits whose
            // nodes merged count once, but a curve that comes back to its
            // node (a whole circle) is a stretch.
            const geom::Interval d = piece.straight() ? geom::Interval{} : shapeOf(piece).domain();
            auto& splits = splitsOf[next];
            splits.emplace_back(piece.straight() ? 0.0 : d.t0, piece.startCandidate);
            splits.emplace_back(piece.straight() ? 1.0 : d.t1, piece.endCandidate);
            std::ranges::sort(splits);
            std::int32_t previous = -1;
            double previousT = 0.0;
            for (const auto& [s, candidate] : splits) {
                const std::int32_t root = merge.root(candidate);
                double length = 0.0;
                if (previous >= 0) {
                    if (piece.straight()) {
                        if (root == previous) {
                            continue;
                        }
                        length = (candidates[static_cast<std::size_t>(root)].position -
                                  candidates[static_cast<std::size_t>(previous)].position)
                                     .norm();
                    } else {
                        length = geom::length(shapeOf(piece), previousT, s);
                        if (root == previous && length <= tolerance) {
                            continue;
                        }
                    }
                    stretches.push_back({.piece = next,
                                         .from = previousT,
                                         .to = s,
                                         .start = previous,
                                         .end = root,
                                         .length = length,
                                         .count = divisionsOf(sizing, length)});
                }
                previous = root;
                previousT = s;
            }
        }
        // REQ-016-33: a closed entity (its stretches end where they start)
        // of fewer than three elements gets more on its longest stretches.
        if (!stretches.empty() && stretches.front().start == stretches.back().end) {
            int total = 0;
            for (const Stretch& stretch : stretches) {
                total += stretch.count;
            }
            if (total < 3) {
                result.report.closedCurvesRaised.push_back((*entities)[e]->id);
            }
            for (; total < 3; ++total) {
                std::size_t longest = 0;
                for (std::size_t k = 1; k < stretches.size(); ++k) {
                    if (stretches[k].length * stretches[longest].count >
                        stretches[longest].length * stretches[k].count) {
                        longest = k;
                    }
                }
                ++stretches[longest].count;
            }
        }
        const auto type = sizing.quadratic ? core::ElementType::Line3 : core::ElementType::Line2;
        const auto addElement = [&](std::int32_t start, std::int32_t end, std::int32_t middle,
                                    int segment) {
            if (sizing.quadratic) {
                const std::array<std::int32_t, 3> nodes{start, end, middle};
                numbering.element(type, nodes, e, segment);
            } else {
                const std::array<std::int32_t, 2> nodes{start, end};
                numbering.element(type, nodes, e, segment);
            }
        };
        for (const Stretch& stretch : stretches) {
            const Piece& piece = pieces[stretch.piece];
            const std::vector<double> f =
                geom::gradedFractions(stretch.count, sizing.ratio, sizing.grading);
            std::int32_t start = nodeOf(stretch.start);
            if (piece.straight()) {
                const Vec3& from = candidates[static_cast<std::size_t>(stretch.start)].position;
                const Vec3& to = candidates[static_cast<std::size_t>(stretch.end)].position;
                for (std::size_t k = 1; k < f.size(); ++k) {
                    // Numbered from start to end: the middle node before
                    // the end, but last in the element (Gmsh order).
                    std::int32_t middle = -1;
                    if (sizing.quadratic) {
                        middle =
                            numbering.interiorNode(from + 0.5 * (f[k - 1] + f[k]) * (to - from));
                    }
                    const std::int32_t end =
                        k + 1 == f.size() ? nodeOf(stretch.end)
                                          : numbering.interiorNode(from + f[k] * (to - from));
                    addElement(start, end, middle, piece.segment);
                    start = end;
                }
                continue;
            }
            // REQ-016-32: the nodes on the curve, at the fractions of the
            // length of the stretch; the middle one half way along its
            // element.
            const geom::Curve& curve = shapeOf(piece);
            const std::vector<double> t = geom::divide(curve, stretch.from, stretch.to, f);
            for (std::size_t k = 1; k < t.size(); ++k) {
                std::int32_t middle = -1;
                if (sizing.quadratic) {
                    const double half = 0.5 * geom::length(curve, t[k - 1], t[k]);
                    middle = numbering.interiorNode(
                        curve.point(geom::parameterAtLength(curve, t[k - 1], half)));
                }
                const std::int32_t end = k + 1 == t.size()
                                             ? nodeOf(stretch.end)
                                             : numbering.interiorNode(curve.point(t[k]));
                addElement(start, end, middle, piece.segment);
                start = end;
            }
        }
    }

    // 5. The mesh, its groups and the map (design §5.6).
    core::MeshBuilder builder;
    const auto& positions = numbering.positions();
    builder.reserveNodes(positions.size());
    for (std::size_t n = 0; n < positions.size(); ++n) {
        check(builder.addNode(externalId(n), positions[n]));
    }
    std::vector<std::vector<core::ElementHandle>> groups(entities->size());
    std::vector<core::ExternalId> nodeIds;
    const auto& elements = numbering.elements();
    for (std::size_t i = 0; i < elements.size(); ++i) {
        const auto& element = elements[i];
        nodeIds.clear();
        for (const std::int32_t n : element.nodes) {
            nodeIds.push_back(externalId(static_cast<std::size_t>(n)));
        }
        groups[element.entity].push_back(
            check(builder.addElement(element.type, externalId(i), nodeIds)));
    }
    for (std::size_t e = 0; e < entities->size(); ++e) {
        if (!groups[e].empty()) {
            check(builder.addGroup(entityGroupName((*entities)[e]->id),
                                   pointCandidate[e] >= 0 ? 0 : 1, std::move(groups[e])));
        }
    }
    result.mesh = check(builder.build());

    result.map.elements.resize(elements.size());
    for (std::size_t i = 0; i < elements.size(); ++i) {
        const auto index = result.mesh.findElement(externalId(i));
        if (!index) {
            throw std::logic_error("line mesher: an element was lost");
        }
        result.map.elements[static_cast<std::size_t>(*index)] = {
            .entity = (*entities)[elements[i].entity]->id, .segment = elements[i].segment};
    }
    result.map.nodes.resize(positions.size());
    for (std::size_t n = 0; n < positions.size(); ++n) {
        const auto index = result.mesh.findNode(externalId(n));
        if (!index) {
            throw std::logic_error("line mesher: a node was lost");
        }
        NodeOrigin& origin = result.map.nodes[static_cast<std::size_t>(*index)];
        // In drawing order, once each: the elements are made entity by
        // entity, in that order.
        for (const std::size_t e : numbering.entitiesOfNode()[n]) {
            origin.entities.push_back((*entities)[e]->id);
        }
        if (const std::int32_t root = numbering.rootOfNode()[n]; root >= 0) {
            const Candidate& c = candidates[static_cast<std::size_t>(root)];
            if (c.vertex >= 0) {
                origin.vertex = std::pair{(*entities)[c.entity]->id, c.vertex};
            }
        }
    }

    // The report (REQ-009-11).
    result.report.nodes = result.mesh.nodeCount();
    result.report.elements = result.mesh.elementCount();
    for (std::size_t i = 0; i < candidates.size(); ++i) {
        // Crossings are new nodes, not merged ends.
        if (candidates[i].vertex >= 0 &&
            merge.root(static_cast<std::int32_t>(i)) != static_cast<std::int32_t>(i)) {
            ++result.report.mergedNodes;
        }
    }
    // One split per node and kind: the entities split, then the ones that
    // split them, each once, in the order found.
    struct Joined
    {
        std::int32_t root = 0;
        SplitKind kind = SplitKind::Crossing;
        std::vector<std::size_t> split;
        std::vector<std::size_t> cause;
    };
    std::vector<Joined> joined;
    const auto addOnce = [](std::vector<std::size_t>& list, std::size_t e) {
        if (std::ranges::find(list, e) == list.end()) {
            list.push_back(e);
        }
    };
    // NFR-009-01: found by node and kind through a map, not a search.
    std::unordered_map<std::int64_t, std::size_t> joinedAt;
    joinedAt.reserve(events.size());
    for (const SplitEvent& event : events) {
        const std::int32_t root = merge.root(event.candidate);
        const std::int64_t key =
            (static_cast<std::int64_t>(root) << 2U) | static_cast<std::int64_t>(event.kind);
        const auto [where, added] = joinedAt.try_emplace(key, joined.size());
        if (added) {
            joined.push_back({.root = root, .kind = event.kind, .split = {}, .cause = {}});
        }
        Joined* it = &joined[where->second];
        for (const std::size_t e : event.split) {
            addOnce(it->split, e);
        }
        for (const std::size_t e : event.cause) {
            addOnce(it->cause, e);
        }
    }
    for (const Joined& j : joined) {
        Split split{.kind = j.kind,
                    .position = candidates[static_cast<std::size_t>(j.root)].position,
                    .entities = {}};
        for (const std::size_t e : j.split) {
            split.entities.push_back((*entities)[e]->id);
        }
        for (const std::size_t e : j.cause) {
            if (std::ranges::find(j.split, e) == j.split.end()) {
                split.entities.push_back((*entities)[e]->id);
            }
        }
        result.report.splits.push_back(std::move(split));
    }
    return result;
}

} // namespace fem::mesher
