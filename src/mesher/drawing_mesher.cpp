#include "detail/line_anchors.hpp"
#include "detail/node_merge.hpp"

#include <fem/core/element_type.hpp>
#include <fem/core/mesh_builder.hpp>
#include <fem/geom/box_tree.hpp>
#include <fem/geom/curve.hpp>
#include <fem/geom/curve_algorithms.hpp>
#include <fem/geom/plane_frame.hpp>
#include <fem/geom/region.hpp>
#include <fem/mesher/drawing_mesher.hpp>

#include <Eigen/Core>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <memory>
#include <optional>
#include <span>
#include <stdexcept>
#include <thread>
#include <unordered_map>
#include <utility>
#include <variant>
#include <vector>

namespace fem::mesher {

namespace {

using geom::EntityId;
using geom::Vec3;

template <typename T>
T check(core::Expected<T> value)
{
    // The data come from the generators: a refusal is a programming error.
    if (!value) {
        throw std::logic_error("drawing mesher: " + value.error().message);
    }
    if constexpr (!std::is_void_v<T>) {
        return std::move(*value);
    }
}

core::ExternalId externalId(std::size_t index)
{
    return static_cast<core::ExternalId>(index) + 1;
}

geom::Box segmentBox(const Vec3& a, const Vec3& b, double margin)
{
    return geom::grown({.min = a.cwiseMin(b), .max = a.cwiseMax(b)}, margin);
}

geom::Box joined(const geom::Box& a, const geom::Box& b)
{
    return {.min = a.min.cwiseMin(b.min), .max = a.max.cwiseMax(b.max)};
}

// The curves of a side, each trimmed to the stretch the side runs over.
std::vector<std::unique_ptr<geom::Curve>> sideCurves(const geom::RegionSide& side)
{
    std::vector<std::unique_ptr<geom::Curve>> out;
    for (const geom::RegionSide::Piece& piece : side.pieces) {
        geom::EntityShape shape =
            std::visit([](const auto& s) -> geom::EntityShape { return s; }, piece.shape);
        std::unique_ptr<geom::Curve> curve =
            geom::curveOf(geom::Entity{.id = {}, .shape = std::move(shape)});
        if (curve == nullptr) {
            continue;
        }
        const double a = std::min(piece.from, piece.to);
        const double b = std::max(piece.from, piece.to);
        const geom::Interval d = curve->domain();
        if (b > a && (a > d.t0 || b < d.t1)) {
            curve = curve->piece(a, b);
        }
        out.push_back(std::move(curve));
    }
    return out;
}

// A side with its curves and box, for the bars (design §5.5, §5.7).
struct SideGeometry
{
    std::vector<std::unique_ptr<geom::Curve>> curves;
    geom::Box box;
    EntityId region{}; // the first region that runs over it
};

double distanceToSide(const SideGeometry& side, const Vec3& p, double tolerance)
{
    double best = std::numeric_limits<double>::infinity();
    for (const auto& curve : side.curves) {
        best = std::min(best, geom::closestPoint(*curve, p, tolerance).distance);
    }
    return best;
}

// A meshed region seen from the bars: its plane, its outer loop in the
// plane and its sides (REQ-021-12).
struct RegionShape
{
    EntityId id{};
    geom::PlaneFrame frame;
    Vec3 origin = Vec3::Zero();
    std::vector<Eigen::Vector2d> polygon;
    geom::Box box;
    std::vector<std::size_t> sides;
};

bool insidePolygon(const std::vector<Eigen::Vector2d>& polygon, const Eigen::Vector2d& p)
{
    bool inside = false;
    const std::size_t n = polygon.size();
    for (std::size_t i = 0, j = n - 1; i < n; j = i++) {
        const Eigen::Vector2d& a = polygon[i];
        const Eigen::Vector2d& b = polygon[j];
        if ((a.y() > p.y()) != (b.y() > p.y()) &&
            p.x() < (b.x() - a.x()) * (p.y() - a.y()) / (b.y() - a.y()) + a.x()) {
            inside = !inside;
        }
    }
    return inside;
}

// REQ-021-12: `p` strictly inside the region, off its border.
bool inRegion(const RegionShape& region, const std::vector<SideGeometry>& sides, const Vec3& p,
              double tolerance)
{
    const Vec3 d = p - region.origin;
    if (std::abs(d.dot(region.frame.z)) > tolerance) {
        return false;
    }
    if (!insidePolygon(region.polygon, {d.dot(region.frame.x), d.dot(region.frame.y)})) {
        return false;
    }
    return std::ranges::all_of(region.sides, [&](std::size_t s) {
        return distanceToSide(sides[s], p, tolerance) > tolerance;
    });
}

int threadCount(int threads)
{
    if (threads > 0) {
        return threads;
    }
    return std::max(1, static_cast<int>(std::thread::hardware_concurrency()));
}

bool stopped(const MeshProgress& progress)
{
    return progress.stop.stop_requested();
}

void report(const MeshProgress& progress, double fraction)
{
    if (progress.report) {
        progress.report(fraction);
    }
}

DrawingMeshError errorOf(DrawingMeshError::Kind kind)
{
    DrawingMeshError e;
    e.kind = kind;
    return e;
}

// The sides of a grid node (design §5.6 numbering), for the map of borders.
void sidesOfGridNode(int i, int j, int n1, int n2, int sideCount, std::vector<int>& out)
{
    out.clear();
    if (j == 0) {
        out.push_back(0);
    }
    if (i == n1) {
        out.push_back(1);
    }
    if (j == n2) {
        out.push_back(2);
    }
    if (i == 0) {
        if (sideCount == 4) {
            out.push_back(3);
        } else {
            // The apex of three sides: the corner of the sides 0 and 2.
            for (const int s : {0, 2}) {
                if (std::ranges::find(out, s) == out.end()) {
                    out.push_back(s);
                }
            }
        }
    }
    std::ranges::sort(out);
}

} // namespace

tl::expected<DrawingMeshResult, DrawingMeshError> meshDrawing(const geom::Drawing& drawing,
                                                              const DrawingMeshOptions& options,
                                                              const MeshProgress& progress)
{
    const double tolerance = drawing.tolerance();

    // The entities: the regions and the bars (lines, curves, points), in
    // drawing order (REQ-021-19).
    std::vector<const geom::Entity*> chosen;
    if (options.entities.empty()) {
        for (const geom::Entity& e : drawing.entities()) {
            chosen.push_back(&e);
        }
    } else {
        std::vector<std::uint64_t> wanted;
        DrawingMeshError unknown = errorOf(DrawingMeshError::Kind::Lines);
        unknown.lines.kind = LineMeshError::Kind::UnknownEntity;
        for (const EntityId id : options.entities) {
            if (drawing.find(id) == nullptr) {
                unknown.lines.items.push_back(id);
            }
            wanted.push_back(static_cast<std::uint64_t>(id));
        }
        if (!unknown.lines.items.empty()) {
            return tl::unexpected(std::move(unknown));
        }
        std::ranges::sort(wanted);
        for (const geom::Entity& e : drawing.entities()) {
            if (std::ranges::binary_search(wanted, static_cast<std::uint64_t>(e.id))) {
                chosen.push_back(&e);
            }
        }
    }
    std::vector<EntityId> regionIds;
    std::vector<EntityId> barIds;
    for (const geom::Entity* e : chosen) {
        if (geom::isRegion(*e)) {
            regionIds.push_back(e->id);
        } else if (!geom::isLeftOutByCuts(*e)) {
            barIds.push_back(e->id);
        }
    }
    std::unordered_map<std::uint64_t, std::size_t> drawingOrder;
    drawingOrder.reserve(drawing.entities().size());
    for (std::size_t k = 0; k < drawing.entities().size(); ++k) {
        drawingOrder.emplace(static_cast<std::uint64_t>(drawing.entities()[k].id), k);
    }
    const auto orderOf = [&](EntityId id) {
        return drawingOrder.at(static_cast<std::uint64_t>(id));
    };

    // 1. The plan of the regions (design §5.1 to §5.5).
    TransfinitePlan plan;
    if (!regionIds.empty()) {
        auto planned = planRegions(drawing, regionIds,
                                   {.size = options.lines.defaults.length,
                                    .tolerance = tolerance,
                                    .threads = options.threads});
        if (!planned) {
            DrawingMeshError e = errorOf(DrawingMeshError::Kind::DivisionConflict);
            e.conflicts = std::move(planned.error());
            return tl::unexpected(std::move(e));
        }
        plan = std::move(*planned);
    }
    if (stopped(progress)) {
        return tl::unexpected(errorOf(DrawingMeshError::Kind::Cancelled));
    }
    report(progress, 0.1);

    // The sides with their curves, and the regions seen from the bars.
    std::vector<SideGeometry> sides(plan.sides.size());
    for (std::size_t s = 0; s < plan.sides.size(); ++s) {
        SideGeometry& g = sides[s];
        g.curves = sideCurves(plan.sides[s].side);
        g.box = segmentBox(plan.sides[s].side.start, plan.sides[s].side.end, tolerance);
        for (const auto& curve : g.curves) {
            g.box = joined(g.box, geom::grown(curve->box(), tolerance));
        }
    }
    std::vector<RegionShape> shapes;
    shapes.reserve(plan.regions.size());
    for (const PlannedRegion& r : plan.regions) {
        RegionShape shape;
        shape.id = r.id;
        shape.frame = geom::planeFrame(r.region->normal);
        const std::vector<Vec3> loop = geom::loopPoints(r.region->loops.front());
        shape.origin = loop.empty() ? Vec3::Zero() : loop.front();
        shape.box = {.min = shape.origin, .max = shape.origin};
        for (const Vec3& p : loop) {
            const Vec3 d = p - shape.origin;
            shape.polygon.emplace_back(d.dot(shape.frame.x), d.dot(shape.frame.y));
        }
        for (const auto& [side, reversed] : r.sides) {
            shape.sides.push_back(side);
            shape.box = joined(shape.box, sides[side].box);
            if (sides[side].region == EntityId{}) {
                sides[side].region = r.id;
            }
        }
        shapes.push_back(std::move(shape));
    }
    std::vector<geom::Box> sideBoxes;
    sideBoxes.reserve(sides.size());
    for (const SideGeometry& g : sides) {
        sideBoxes.push_back(g.box);
    }
    const geom::BoxTree sideTree(sideBoxes);

    // 2. The bars pull the nodes of the sides (design §5.5, REQ-021-11),
    // then are meshed with the nodes of the sides as anchors (§5.7).
    DrawingMeshResult result;
    RegionMeshReport& regionReport = result.report.regions;
    std::vector<std::int32_t> found;
    for (const EntityId id : barIds) {
        if (sides.empty()) {
            break;
        }
        const geom::Entity& entity = *drawing.find(id);
        std::vector<Vec3> points = geom::verticesOf(entity);
        if (!std::holds_alternative<geom::PointEntity>(entity.shape)) {
            if (const std::unique_ptr<geom::Curve> bar = geom::curveOf(entity)) {
                const geom::Box barBox = geom::grown(bar->box(), tolerance);
                std::vector<std::pair<double, Vec3>> meets;
                sideTree.query(barBox, found);
                for (const std::int32_t s : found) {
                    for (const auto& curve : sides[static_cast<std::size_t>(s)].curves) {
                        const geom::CurveIntersection meet =
                            geom::intersect(*bar, *curve, tolerance);
                        for (const geom::CurveCrossing& c : meet.crossings) {
                            meets.emplace_back(c.first, c.point);
                        }
                        for (const geom::CurveOverlap& o : meet.overlaps) {
                            meets.emplace_back(o.first.t0, bar->point(o.first.t0));
                            meets.emplace_back(o.first.t1, bar->point(o.first.t1));
                        }
                    }
                }
                std::ranges::stable_sort(meets, {}, &std::pair<double, Vec3>::first);
                for (const auto& [t, p] : meets) {
                    points.push_back(p);
                }
            }
        }
        for (const Vec3& p : points) {
            sideTree.near(p, tolerance, found);
            bool moved = false;
            for (const std::int32_t s : found) {
                CanonicalSide& side = plan.sides[static_cast<std::size_t>(s)];
                switch (pullSideNode(side, p, tolerance)) {
                case Pull::Moved:
                    moved = true;
                    break;
                case Pull::NoNode: {
                    DrawingMeshError e = errorOf(DrawingMeshError::Kind::BarOffNode);
                    e.conflicts.push_back({.first = id,
                                           .second = sides[static_cast<std::size_t>(s)].region,
                                           .at = p});
                    return tl::unexpected(std::move(e));
                }
                case Pull::OnNode:
                case Pull::OffSide:
                    break;
                }
            }
            if (moved) {
                regionReport.snapped.emplace_back(id, p);
            }
        }
    }

    LineMeshResult lines;
    bool haveLines = false;
    if (!barIds.empty()) {
        detail::LineAnchors anchors;
        anchors.allowNoPieces = !plan.regions.empty();
        for (const CanonicalSide& side : plan.sides) {
            const auto first = static_cast<std::int32_t>(anchors.nodes.size());
            for (const Vec3& p : side.nodes) {
                anchors.nodes.push_back(p);
            }
            for (std::size_t k = 1; k < side.nodes.size(); ++k) {
                anchors.whole.emplace_back(first + static_cast<std::int32_t>(k - 1),
                                           first + static_cast<std::int32_t>(k));
            }
        }
        LineMeshOptions lineOptions = options.lines;
        lineOptions.entities = barIds;
        lineOptions.threads = options.threads;
        auto meshed = detail::meshLinesAnchored(drawing, lineOptions, anchors);
        if (!meshed) {
            if (meshed.error().kind != LineMeshError::Kind::NoLines || !plan.regions.empty()) {
                DrawingMeshError e = errorOf(DrawingMeshError::Kind::Lines);
                e.lines = std::move(meshed.error());
                return tl::unexpected(std::move(e));
            }
        } else {
            lines = std::move(*meshed);
            haveLines = true;
        }
    }
    if (stopped(progress)) {
        return tl::unexpected(errorOf(DrawingMeshError::Kind::Cancelled));
    }
    report(progress, 0.3);

    // 3. The grids of the regions, in parallel by blocks, joined in order
    // (design §5.6, REQ-021-16).
    std::vector<std::optional<tl::expected<RegionGrid, RegionLeftOut>>> grids(plan.regions.size());
    {
        const auto count = static_cast<std::size_t>(threadCount(options.threads));
        const std::size_t blocks = std::min(count, plan.regions.size());
        std::vector<std::jthread> workers;
        workers.reserve(blocks);
        for (std::size_t b = 0; b < blocks; ++b) {
            const std::size_t from = plan.regions.size() * b / blocks;
            const std::size_t to = plan.regions.size() * (b + 1) / blocks;
            workers.emplace_back([&, from, to] {
                for (std::size_t r = from; r < to && !stopped(progress); ++r) {
                    grids[r] = regionGrid(plan, plan.regions[r]);
                }
            });
        }
    }
    if (stopped(progress)) {
        return tl::unexpected(errorOf(DrawingMeshError::Kind::Cancelled));
    }
    regionReport.leftOut = plan.leftOut;
    std::vector<std::size_t> meshedRegions;
    for (std::size_t r = 0; r < plan.regions.size(); ++r) {
        if (!grids[r]) {
            throw std::logic_error("drawing mesher: a region was not meshed");
        }
        if (!*grids[r]) {
            regionReport.leftOut.emplace_back(plan.regions[r].id, grids[r]->error());
        } else {
            meshedRegions.push_back(r);
            regionReport.meshed.push_back(plan.regions[r].summary);
        }
    }
    std::ranges::stable_sort(regionReport.leftOut, {},
                             [&](const auto& item) { return orderOf(item.first); });
    const int lineNodes = haveLines ? lines.mesh.nodeCount() : 0;
    const int lineElements = haveLines ? lines.mesh.elementCount() : 0;
    if (meshedRegions.empty() && lineElements == 0) {
        DrawingMeshError e = errorOf(DrawingMeshError::Kind::Nothing);
        e.leftOut = regionReport.leftOut;
        return tl::unexpected(std::move(e));
    }
    report(progress, 0.6);

    // 4. One numbering (design §5.8): the nodes of the bars, then the
    // border nodes of the regions, merged within the tolerance (the first
    // gives the position); the interior nodes of the regions are their own.
    std::vector<Vec3> candidates;
    candidates.reserve(static_cast<std::size_t>(lineNodes));
    for (int n = 0; n < lineNodes; ++n) {
        candidates.push_back(lines.mesh.nodeCoordinates(n));
    }
    // Per meshed region: the candidate of each local border node, -1 inside.
    std::vector<std::vector<std::int32_t>> candidateOf(meshedRegions.size());
    for (std::size_t m = 0; m < meshedRegions.size(); ++m) {
        const RegionGrid& grid = **grids[meshedRegions[m]];
        auto& local = candidateOf[m];
        local.assign(grid.nodes.size(), -1);
        for (int j = 0; j <= grid.n2; ++j) {
            for (int i = 0; i <= grid.n1; ++i) {
                if (i != 0 && i != grid.n1 && j != 0 && j != grid.n2) {
                    continue;
                }
                const auto l = static_cast<std::size_t>(i) +
                               static_cast<std::size_t>(j) * static_cast<std::size_t>(grid.n1 + 1);
                local[l] = static_cast<std::int32_t>(candidates.size());
                candidates.push_back(grid.nodes[l]);
            }
        }
    }
    detail::Merge merge(candidates.size());
    detail::mergeClose(
        candidates.size(), [&](std::size_t i) { return candidates[i]; }, tolerance, merge);
    if (stopped(progress)) {
        return tl::unexpected(errorOf(DrawingMeshError::Kind::Cancelled));
    }
    std::vector<Vec3> positions;
    std::vector<std::int32_t> nodeOfCandidate(candidates.size(), -1);
    for (std::size_t c = 0; c < candidates.size(); ++c) {
        const auto root = static_cast<std::size_t>(merge.root(static_cast<std::int32_t>(c)));
        if (root == c) {
            nodeOfCandidate[c] = static_cast<std::int32_t>(positions.size());
            positions.push_back(candidates[c]);
        }
    }
    for (std::size_t c = 0; c < candidates.size(); ++c) {
        nodeOfCandidate[c] =
            nodeOfCandidate[static_cast<std::size_t>(merge.root(static_cast<std::int32_t>(c)))];
    }
    // The global node of each local node of the meshed regions.
    std::vector<std::vector<std::int32_t>> nodeOf(meshedRegions.size());
    for (std::size_t m = 0; m < meshedRegions.size(); ++m) {
        const RegionGrid& grid = **grids[meshedRegions[m]];
        auto& global = nodeOf[m];
        global.resize(grid.nodes.size());
        for (std::size_t l = 0; l < grid.nodes.size(); ++l) {
            const std::int32_t c = candidateOf[m][l];
            if (c >= 0) {
                global[l] = nodeOfCandidate[static_cast<std::size_t>(c)];
            } else {
                global[l] = static_cast<std::int32_t>(positions.size());
                positions.push_back(grid.nodes[l]);
            }
        }
    }
    report(progress, 0.9);

    // 5. The elements: the bars as the 009 made them, then the regions in
    // drawing order; the groups, the map and the report.
    struct Element
    {
        core::ElementType type = core::ElementType::Line2;
        std::vector<std::int32_t> nodes;
        ElementOrigin origin;
    };
    std::vector<Element> elements;
    for (int k = 0; k < lineElements; ++k) {
        const auto index = lines.mesh.findElement(externalId(static_cast<std::size_t>(k)));
        if (!index) {
            throw std::logic_error("drawing mesher: a bar element was lost");
        }
        Element e{.type = lines.mesh.elementType(*index),
                  .nodes = {},
                  .origin = lines.map.elements[static_cast<std::size_t>(*index)]};
        for (const core::NodeIndex n : lines.mesh.elementNodes(*index)) {
            e.nodes.push_back(nodeOfCandidate[static_cast<std::size_t>(n)]);
        }
        elements.push_back(std::move(e));
    }
    const auto firstRegionElement = elements.size();
    std::size_t total = elements.size();
    for (const std::size_t r : meshedRegions) {
        total += (*grids[r])->elements.size();
    }
    elements.reserve(total);
    for (std::size_t m = 0; m < meshedRegions.size(); ++m) {
        const RegionGrid& grid = **grids[meshedRegions[m]];
        const EntityId id = plan.regions[meshedRegions[m]].id;
        for (std::size_t k = 0; k < grid.elements.size(); ++k) {
            Element e{.type = grid.types[k], .nodes = {}, .origin = {.entity = id, .segment = 0}};
            for (const std::int32_t l : grid.elements[k]) {
                e.nodes.push_back(nodeOf[m][static_cast<std::size_t>(l)]);
            }
            elements.push_back(std::move(e));
        }
    }

    // REQ-021-10 (design §5.8): a border edge of a region whose middle lies
    // inside a border edge of another region: the two touch in part of a
    // side.
    {
        struct Edge
        {
            std::int32_t a = 0;
            std::int32_t b = 0;
            std::size_t region = 0; // index in meshedRegions
            int count = 0;
        };
        std::unordered_map<std::uint64_t, Edge> edges;
        const auto key = [](std::int32_t a, std::int32_t b) {
            return (static_cast<std::uint64_t>(static_cast<std::uint32_t>(std::min(a, b))) << 32U) |
                   static_cast<std::uint32_t>(std::max(a, b));
        };
        // The edges of the outline of each grid (NFR-021-01: not those of
        // every element); an edge shared by two regions counts twice.
        for (std::size_t m = 0; m < meshedRegions.size(); ++m) {
            const RegionGrid& grid = **grids[meshedRegions[m]];
            const auto global = [&](int i, int j) {
                return nodeOf[m]
                             [static_cast<std::size_t>(i) +
                              static_cast<std::size_t>(j) * static_cast<std::size_t>(grid.n1 + 1)];
            };
            const auto add = [&](std::int32_t a, std::int32_t b) {
                if (a == b) {
                    return;
                }
                Edge& edge = edges[key(a, b)];
                if (edge.count == 0) {
                    edge = {.a = a, .b = b, .region = m, .count = 0};
                }
                ++edge.count;
            };
            for (int i = 0; i < grid.n1; ++i) {
                add(global(i, 0), global(i + 1, 0));
                add(global(i, grid.n2), global(i + 1, grid.n2));
            }
            for (int j = 0; j < grid.n2; ++j) {
                add(global(0, j), global(0, j + 1));
                add(global(grid.n1, j), global(grid.n1, j + 1));
            }
        }
        std::vector<Edge> border;
        for (const auto& [k, edge] : edges) {
            if (edge.count == 1) {
                border.push_back(edge);
            }
        }
        std::ranges::sort(border, {}, [&](const Edge& e) { return std::pair{e.a, e.b}; });
        std::vector<geom::Box> boxes;
        boxes.reserve(border.size());
        for (const Edge& e : border) {
            boxes.push_back(segmentBox(positions[static_cast<std::size_t>(e.a)],
                                       positions[static_cast<std::size_t>(e.b)], tolerance));
        }
        const geom::BoxTree tree(boxes);
        DrawingMeshError partial = errorOf(DrawingMeshError::Kind::PartialContact);
        for (const Edge& e : border) {
            const Vec3 middle = 0.5 * (positions[static_cast<std::size_t>(e.a)] +
                                       positions[static_cast<std::size_t>(e.b)]);
            tree.near(middle, tolerance, found);
            for (const std::int32_t f : found) {
                const Edge& other = border[static_cast<std::size_t>(f)];
                if (other.region == e.region) {
                    continue;
                }
                const Vec3& a = positions[static_cast<std::size_t>(other.a)];
                const Vec3& b = positions[static_cast<std::size_t>(other.b)];
                const Vec3 ab = b - a;
                const double t = std::clamp((middle - a).dot(ab) / ab.squaredNorm(), 0.0, 1.0);
                const double length = ab.norm();
                if ((a + t * ab - middle).norm() > tolerance || t * length <= tolerance ||
                    (1.0 - t) * length <= tolerance) {
                    continue;
                }
                const EntityId first = plan.regions[meshedRegions[e.region]].id;
                const EntityId second = plan.regions[meshedRegions[other.region]].id;
                const auto [low, high] = std::minmax(
                    first, second, [&](EntityId x, EntityId y) { return orderOf(x) < orderOf(y); });
                const bool known = std::ranges::any_of(partial.conflicts, [&](const auto& c) {
                    return c.first == low && c.second == high;
                });
                if (!known) {
                    partial.conflicts.push_back({.first = low, .second = high, .at = middle});
                }
            }
        }
        if (!partial.conflicts.empty()) {
            return tl::unexpected(std::move(partial));
        }
    }

    // REQ-021-12: the bars and the points inside a meshed region, off its
    // border, are not tied to it.
    if (haveLines && !meshedRegions.empty()) {
        std::vector<geom::Box> boxes;
        boxes.reserve(meshedRegions.size());
        for (const std::size_t r : meshedRegions) {
            boxes.push_back(geom::grown(shapes[r].box, tolerance));
        }
        const geom::BoxTree tree(boxes);
        std::vector<EntityId> unlinked;
        std::unordered_map<std::uint64_t, std::unique_ptr<geom::Curve>> curves;
        for (std::size_t k = 0; k < firstRegionElement; ++k) {
            const Element& e = elements[k];
            if (std::ranges::find(unlinked, e.origin.entity) != unlinked.end()) {
                continue;
            }
            // A point of the element on the bar: the node of a point, the
            // middle node of a Line3, else the middle projected on the bar.
            Vec3 p = positions[static_cast<std::size_t>(e.nodes.front())];
            if (e.type == core::ElementType::Line3) {
                p = positions[static_cast<std::size_t>(e.nodes[2])];
            } else if (e.nodes.size() >= 2) {
                p = 0.5 * (p + positions[static_cast<std::size_t>(e.nodes[1])]);
                auto [where, added] =
                    curves.try_emplace(static_cast<std::uint64_t>(e.origin.entity));
                if (added) {
                    where->second = geom::curveOf(*drawing.find(e.origin.entity));
                }
                if (where->second != nullptr) {
                    p = geom::closestPoint(*where->second, p, tolerance).point;
                }
            }
            tree.near(p, tolerance, found);
            for (const std::int32_t f : found) {
                if (inRegion(shapes[meshedRegions[static_cast<std::size_t>(f)]], sides, p,
                             tolerance)) {
                    unlinked.push_back(e.origin.entity);
                    break;
                }
            }
        }
        std::ranges::sort(unlinked, {}, orderOf);
        regionReport.unlinked = std::move(unlinked);
    }

    // The mesh, its groups (one per entity, in drawing order) and the map.
    core::MeshBuilder builder;
    builder.reserveNodes(positions.size());
    for (std::size_t n = 0; n < positions.size(); ++n) {
        check(builder.addNode(externalId(n), positions[n]));
    }
    struct GroupOf
    {
        std::size_t order = 0;
        EntityId id{};
        int dimension = 0;
        std::vector<core::ElementHandle> handles;
    };
    std::vector<GroupOf> groups;
    std::unordered_map<std::uint64_t, std::size_t> groupAt;
    std::vector<core::ExternalId> nodeIds;
    for (std::size_t k = 0; k < elements.size(); ++k) {
        const Element& e = elements[k];
        nodeIds.clear();
        for (const std::int32_t n : e.nodes) {
            nodeIds.push_back(externalId(static_cast<std::size_t>(n)));
        }
        const core::ElementHandle handle =
            check(builder.addElement(e.type, externalId(k), nodeIds));
        const auto [where, added] =
            groupAt.try_emplace(static_cast<std::uint64_t>(e.origin.entity), groups.size());
        if (added) {
            groups.push_back({.order = orderOf(e.origin.entity),
                              .id = e.origin.entity,
                              .dimension = core::elementTypeInfo(e.type).dimension,
                              .handles = {}});
        }
        groups[where->second].handles.push_back(handle);
    }
    std::ranges::stable_sort(groups, {}, &GroupOf::order);
    for (GroupOf& g : groups) {
        check(builder.addGroup(entityGroupName(g.id), g.dimension, std::move(g.handles)));
    }
    result.mesh = check(builder.build());

    DrawingMeshMap& map = result.map;
    map.elements.resize(elements.size());
    for (std::size_t k = 0; k < elements.size(); ++k) {
        const auto index = result.mesh.findElement(externalId(k));
        if (!index) {
            throw std::logic_error("drawing mesher: an element was lost");
        }
        map.elements[static_cast<std::size_t>(*index)] = elements[k].origin;
    }
    // The nodes: the entities through each, in drawing order; the vertex of
    // the bars; the region borders (REQ-021-16).
    std::vector<NodeOrigin> origins(positions.size());
    std::vector<std::vector<BorderOrigin>> borders(positions.size());
    for (int n = 0; n < lineNodes; ++n) {
        const std::int32_t node = nodeOfCandidate[static_cast<std::size_t>(n)];
        NodeOrigin& origin = origins[static_cast<std::size_t>(node)];
        const NodeOrigin& from = lines.map.nodes[static_cast<std::size_t>(n)];
        for (const EntityId id : from.entities) {
            origin.entities.push_back(id);
        }
        if (!origin.vertex) {
            origin.vertex = from.vertex;
        }
    }
    std::vector<int> sideList;
    for (std::size_t m = 0; m < meshedRegions.size(); ++m) {
        const RegionGrid& grid = **grids[meshedRegions[m]];
        const PlannedRegion& region = plan.regions[meshedRegions[m]];
        const int sideCount = static_cast<int>(region.sides.size());
        for (int j = 0; j <= grid.n2; ++j) {
            for (int i = 0; i <= grid.n1; ++i) {
                const auto l = static_cast<std::size_t>(i) +
                               static_cast<std::size_t>(j) * static_cast<std::size_t>(grid.n1 + 1);
                const auto node = static_cast<std::size_t>(nodeOf[m][l]);
                origins[node].entities.push_back(region.id);
                sidesOfGridNode(i, j, grid.n1, grid.n2, sideCount, sideList);
                for (const int s : sideList) {
                    auto& list = borders[node];
                    const BorderOrigin b{.region = region.id, .side = s};
                    if (std::ranges::none_of(list, [&](const BorderOrigin& x) {
                            return x.region == b.region && x.side == b.side;
                        })) {
                        list.push_back(b);
                    }
                }
            }
        }
    }
    map.nodes.resize(positions.size());
    map.borders.resize(positions.size());
    for (std::size_t n = 0; n < positions.size(); ++n) {
        const auto index = result.mesh.findNode(externalId(n));
        if (!index) {
            throw std::logic_error("drawing mesher: a node was lost");
        }
        NodeOrigin& origin = origins[n];
        std::ranges::stable_sort(origin.entities, {}, orderOf);
        const auto [first, last] = std::ranges::unique(origin.entities);
        origin.entities.erase(first, last);
        map.nodes[static_cast<std::size_t>(*index)] = std::move(origin);
        map.borders[static_cast<std::size_t>(*index)] = std::move(borders[n]);
    }

    if (haveLines) {
        result.report.lines = std::move(lines.report);
    }
    result.report.nodes = result.mesh.nodeCount();
    result.report.elements = result.mesh.elementCount();
    for (int t = 0; t < core::kElementTypeCount; ++t) {
        result.report.elementsByType[static_cast<std::size_t>(t)] =
            result.mesh.elementCount(static_cast<core::ElementType>(t));
    }
    report(progress, 1.0);
    return result;
}

} // namespace fem::mesher
