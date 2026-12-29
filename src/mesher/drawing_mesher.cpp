#include "detail/curving_fix.hpp"
#include "detail/line_anchors.hpp"
#include "detail/node_merge.hpp"
#include "detail/order_elevator.hpp"
#include "detail/region_border.hpp"
#include "detail/size_field.hpp"
#include "detail/sweep_check.hpp"
#include "detail/sweep_volume.hpp"
#include "detail/tetra_solids.hpp"

#include <fem/core/element_type.hpp>
#include <fem/core/mesh_builder.hpp>
#include <fem/core/mesh_surface.hpp>
#include <fem/geom/box_tree.hpp>
#include <fem/geom/curve.hpp>
#include <fem/geom/curve_algorithms.hpp>
#include <fem/geom/face_geometry.hpp>
#include <fem/geom/plane_frame.hpp>
#include <fem/geom/region.hpp>
#include <fem/geom/region_corners.hpp>
#include <fem/geom/solid.hpp>
#include <fem/geom/surface_contacts.hpp>
#include <fem/geom/sweep.hpp>
#include <fem/mesher/drawing_mesher.hpp>
#include <fem/mesher/free_mesher.hpp>
#include <fem/mesher/surface_mesher.hpp>
#include <fem/mesher/sweep_mesher.hpp>
#include <fem/mesher/tetra_mesher.hpp>

#include <Eigen/Core>
#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <span>
#include <stdexcept>
#include <string>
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

// REQ-023-19: the stage, for the status bar.
void stage(const MeshProgress& progress, MeshStage at, int done, int total)
{
    if (progress.stage) {
        progress.stage(at, done, total);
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

RegionLeftOut leftOutOf(geom::RegionCorners::Problem problem)
{
    switch (problem) {
    case geom::RegionCorners::Problem::Holes:
        return RegionLeftOut::Holes;
    case geom::RegionCorners::Problem::TooMany:
        return RegionLeftOut::TooManyCorners;
    case geom::RegionCorners::Problem::TooFew:
    case geom::RegionCorners::Problem::None:
        break;
    }
    return RegionLeftOut::TooFewCorners;
}

RegionLeftOut leftOutOf(FreeFailure failure)
{
    switch (failure) {
    case FreeFailure::Inverted:
        return RegionLeftOut::Inverted;
    case FreeFailure::TooManyPoints:
        return RegionLeftOut::TooManyPoints;
    case FreeFailure::Degenerate:
    case FreeFailure::Cancelled:
        break;
    }
    return RegionLeftOut::Degenerate;
}

// REQ-022-03: a planned structured region whose grid is inverted, meshed
// free inside the nodes of its sides (frozen: its neighbours have them).
FreeInput fallbackInput(const TransfinitePlan& plan, const PlannedRegion& region, double size,
                        double tolerance)
{
    FreeInput input;
    input.frame = geom::planeFrame(region.region->normal);
    input.tolerance = tolerance;
    input.size = std::make_shared<const detail::SizeField>(
        detail::regionSizeField(*region.region, size, {}, tolerance));
    input.element = region.element;
    input.loops.resize(1);
    std::optional<std::int32_t> first;
    for (std::size_t k = 0; k < region.sides.size(); ++k) {
        const auto& [index, reversed] = region.sides[k];
        const CanonicalSide& side = plan.sides[index];
        // A Quad region takes the odd nodes as the middles: every side even.
        if ((side.nodes.size() - 1) % 2 != 0) {
            input.element = geom::RegionElement::Tri;
        }
        const auto place = static_cast<std::int32_t>(input.places.size());
        input.places.push_back({.loop = 0,
                                .edge = -1,
                                .side = static_cast<int>(k),
                                .bar = false,
                                .run = static_cast<std::int32_t>(k)});
        BorderRun run;
        run.frozen = true;
        run.place = place;
        const std::size_t n = side.nodes.size();
        for (std::size_t i = 0; i < n; ++i) {
            const std::size_t from = reversed ? n - 1 - i : i;
            if (i == 0 && k > 0) {
                run.nodes.push_back(input.loops[0].back().nodes.back());
                continue;
            }
            if (i + 1 == n && k + 1 == region.sides.size() && first) {
                run.nodes.push_back(*first);
                continue;
            }
            input.nodes.push_back({.point = side.nodes[from], .place = place});
            run.nodes.push_back(static_cast<std::int32_t>(input.nodes.size() - 1));
            if (!first) {
                first = run.nodes.back();
            }
        }
        input.loops[0].push_back(std::move(run));
    }
    if (!input.nodes.empty()) {
        input.origin = input.nodes.front().point;
    }
    return input;
}

// A region meshed (design §5.9, step 7).
struct Meshed
{
    EntityId id{};
    RegionMesh mesh;
    RegionMeshSummary summary;
    std::size_t plan = std::numeric_limits<std::size_t>::max(); // the planned region, if any
    int loopRuns = 0; // the runs of the border (the others are bars)
};

// REQ-024-10: the curves of the edges of the outer loop of a region, to
// find the edges a border node of a structured mesh lies on.
struct OuterEdges
{
    std::vector<std::unique_ptr<geom::Curve>> curves; // per edge (null: none)
    double tolerance = 0.0;

    // The edges whose curves pass within the tolerance of `p` and run along
    // `side` next to it (an edge that only ends at `p`, on the next side, is
    // left out), in loop order.
    [[nodiscard]] std::vector<int> along(const Vec3& p, const SideGeometry& side) const
    {
        std::vector<int> out;
        for (std::size_t e = 0; e < curves.size(); ++e) {
            if (curves[e] == nullptr) {
                continue;
            }
            const geom::Curve& curve = *curves[e];
            const geom::CurveProjection at = geom::closestPoint(curve, p, tolerance);
            if (at.distance > tolerance) {
                continue;
            }
            const geom::Interval d = curve.domain();
            const double h = 1e-3 * (d.t1 - d.t0);
            for (const double t : {at.t - h, at.t + h}) {
                if (t >= d.t0 && t <= d.t1 &&
                    distanceToSide(side, curve.point(t), tolerance) <= tolerance) {
                    out.push_back(static_cast<int>(e));
                    break;
                }
            }
        }
        return out;
    }
};

// The outer edges of the region `id`, within 1e-9 of its size (and at
// least the tolerance of the drawing); none when it is not a region.
std::optional<OuterEdges> outerEdgesOf(const geom::Drawing& drawing, EntityId id, double tolerance)
{
    const geom::Entity* entity = drawing.find(id);
    const auto* region =
        entity != nullptr ? std::get_if<geom::RegionEntity>(&entity->shape) : nullptr;
    if (region == nullptr || region->loops.empty()) {
        return std::nullopt;
    }
    OuterEdges out;
    Vec3 low = Vec3::Constant(std::numeric_limits<double>::infinity());
    Vec3 high = -low;
    for (const Vec3& p : geom::loopPoints(region->loops.front())) {
        low = low.cwiseMin(p);
        high = high.cwiseMax(p);
    }
    const double size = (high - low).allFinite() ? (high - low).norm() : 0.0;
    out.tolerance = std::max(1e-9 * size, tolerance);
    for (const geom::RegionEdge& edge : region->loops.front()) {
        out.curves.push_back(geom::curveOf(geom::Entity{.id = {}, .shape = geom::edgeShape(edge)}));
    }
    return out;
}

// REQ-026-05: a region with a sweep has 3D elements in place of the 2D ones.
bool isSwept(const geom::Entity& entity)
{
    const auto* region = std::get_if<geom::RegionEntity>(&entity.shape);
    return region != nullptr && region->mesh.sweep.has_value();
}

// The bars and the regions without a sweep (021, 022).
tl::expected<DrawingMeshResult, DrawingMeshError> meshFlat(const geom::Drawing& drawing,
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
            if (!isSwept(*e)) {
                regionIds.push_back(e->id);
            }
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
    DrawingMeshResult result;
    RegionMeshReport& regionReport = result.report.regions;

    // 1. The method of each region (REQ-022-01 to 03): a structured region
    // without good corners falls back to the free mesh.
    std::vector<detail::BorderRegion> regions;
    regions.reserve(regionIds.size());
    for (const EntityId id : regionIds) {
        const auto& region = std::get<geom::RegionEntity>(drawing.find(id)->shape);
        bool free = region.mesh.method == geom::RegionMethod::Free;
        if (!free) {
            const geom::RegionCorners corners = geom::regionCorners(region, tolerance);
            if (corners.problem != geom::RegionCorners::Problem::None) {
                free = true;
                regionReport.fellBack.emplace_back(id, leftOutOf(corners.problem));
            }
        }
        // REQ-022-02: the size of the region, of the MESH, or 1/20 of its box.
        double size = 0.0;
        if (region.mesh.size && *region.mesh.size > 0.0) {
            size = *region.mesh.size;
        } else if (options.lines.defaults.length && *options.lines.defaults.length > 0.0) {
            size = *options.lines.defaults.length;
        } else {
            size = detail::defaultRegionSize(region);
        }
        regions.push_back({.id = id, .region = &region, .free = free, .size = size});
    }
    report(progress, 0.05);

    // 2. REQ-022-14: the regions that overlap.
    {
        std::vector<DivisionConflict> overlaps =
            detail::findOverlaps(regions, tolerance, options.threads);
        if (!overlaps.empty()) {
            DrawingMeshError e = errorOf(DrawingMeshError::Kind::Overlap);
            e.conflicts = std::move(overlaps);
            return tl::unexpected(std::move(e));
        }
    }
    if (stopped(progress)) {
        return tl::unexpected(errorOf(DrawingMeshError::Kind::Cancelled));
    }
    report(progress, 0.1);

    // 4. The plan of the structured regions (021 design §5.1 to §5.5), their
    // sides shared with a free Quad region even (design §5.7.4).
    TransfinitePlan plan;
    {
        std::vector<EntityId> structured;
        for (const detail::BorderRegion& r : regions) {
            if (!r.free) {
                structured.push_back(r.id);
            }
        }
        if (!structured.empty()) {
            auto planned = planRegions(drawing, structured,
                                       {.size = options.lines.defaults.length,
                                        .tolerance = tolerance,
                                        .threads = options.threads,
                                        .evenSides = detail::evenSidesOf(regions, tolerance)});
            if (!planned) {
                DrawingMeshError e = errorOf(DrawingMeshError::Kind::DivisionConflict);
                e.conflicts = std::move(planned.error());
                return tl::unexpected(std::move(e));
            }
            plan = std::move(*planned);
        }
        // A region the plan left out is meshed free.
        for (const auto& [id, why] : plan.leftOut) {
            for (detail::BorderRegion& r : regions) {
                if (r.id == id) {
                    r.free = true;
                    regionReport.fellBack.emplace_back(id, why);
                }
            }
        }
    }
    if (stopped(progress)) {
        return tl::unexpected(errorOf(DrawingMeshError::Kind::Cancelled));
    }
    report(progress, 0.15);

    // The sides with their curves, and the structured regions seen from the
    // bars.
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

    // 6. The bars pull the nodes of the structured sides (021 design §5.5,
    // REQ-021-11).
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

    // 5. The border runs of the free regions (design §5.4, §5.5).
    auto borders = detail::freeBorders(drawing, regions, barIds, plan, tolerance, options.threads,
                                       progress.stop);
    if (!borders) {
        DrawingMeshError e = errorOf(DrawingMeshError::Kind::PartialContact);
        e.conflicts = std::move(borders.error());
        return tl::unexpected(std::move(e));
    }
    if (stopped(progress)) {
        return tl::unexpected(errorOf(DrawingMeshError::Kind::Cancelled));
    }
    report(progress, 0.25);

    // 7. The meshes of the regions, in parallel by blocks, joined in drawing
    // order (design §5.9): the grids of the structured ones (free when
    // inverted), the free ones.
    struct Job
    {
        EntityId id{};
        std::size_t plan = std::numeric_limits<std::size_t>::max();
        std::size_t free = std::numeric_limits<std::size_t>::max(); // in borders->inputs
    };
    std::vector<Job> jobs;
    jobs.reserve(plan.regions.size() + borders->inputs.size());
    for (std::size_t r = 0; r < plan.regions.size(); ++r) {
        jobs.push_back({.id = plan.regions[r].id, .plan = r});
    }
    for (std::size_t f = 0; f < borders->inputs.size(); ++f) {
        jobs.push_back({.id = regions[borders->region[f]].id, .free = f});
    }
    std::ranges::stable_sort(jobs, {}, [&](const Job& j) { return orderOf(j.id); });
    std::unordered_map<std::uint64_t, double> sizeOf;
    for (const detail::BorderRegion& r : regions) {
        sizeOf.emplace(static_cast<std::uint64_t>(r.id), r.size);
    }
    struct Outcome
    {
        bool done = false;
        bool cancelled = false;
        std::optional<RegionMesh> mesh;
        RegionLeftOut why = RegionLeftOut::Degenerate;
        bool fellBack = false; // a structured grid inverted, meshed free
        std::optional<RegionGrid> grid;
    };
    std::vector<Outcome> outcomes(jobs.size());
    {
        const auto runJob = [&](std::size_t k) {
            const Job& job = jobs[k];
            Outcome& out = outcomes[k];
            out.done = true;
            if (job.plan != std::numeric_limits<std::size_t>::max()) {
                const PlannedRegion& region = plan.regions[job.plan];
                auto grid = regionGrid(plan, region);
                if (grid) {
                    out.mesh = meshOfGrid(region, *grid);
                    out.grid = std::move(*grid);
                    return;
                }
                out.fellBack = true;
                out.why = grid.error();
                auto free = freeRegionMesh(
                    fallbackInput(plan, region, sizeOf.at(static_cast<std::uint64_t>(job.id)),
                                  tolerance),
                    progress.stop);
                if (free) {
                    out.mesh = std::move(*free);
                } else {
                    out.cancelled = free.error() == FreeFailure::Cancelled;
                    out.why = leftOutOf(free.error());
                }
                return;
            }
            auto free = freeRegionMesh(borders->inputs[job.free], progress.stop);
            if (free) {
                out.mesh = std::move(*free);
            } else {
                out.cancelled = free.error() == FreeFailure::Cancelled;
                out.why = leftOutOf(free.error());
            }
        };
        // REQ-023-19: regions done of the total, and the fraction from 0.25
        // to 0.85 with them; under a lock, so that both only grow.
        const int total = static_cast<int>(jobs.size());
        int finished = 0;
        std::mutex reporting;
        if (total > 0) {
            stage(progress, MeshStage::Regions, 0, total);
        }
        const auto runAndCount = [&](std::size_t k) {
            runJob(k);
            const std::scoped_lock lock(reporting);
            ++finished;
            stage(progress, MeshStage::Regions, finished, total);
            report(progress, 0.25 + (0.6 * finished / total));
        };
        const auto count = static_cast<std::size_t>(threadCount(options.threads));
        const std::size_t blocks = std::min(count, jobs.size());
        std::vector<std::jthread> workers;
        workers.reserve(blocks);
        for (std::size_t b = 0; b < blocks; ++b) {
            const std::size_t from = jobs.size() * b / blocks;
            const std::size_t to = jobs.size() * (b + 1) / blocks;
            workers.emplace_back([&, from, to] {
                for (std::size_t k = from; k < to && !stopped(progress); ++k) {
                    runAndCount(k);
                }
            });
        }
    }
    if (stopped(progress) || std::ranges::any_of(outcomes, &Outcome::cancelled)) {
        return tl::unexpected(errorOf(DrawingMeshError::Kind::Cancelled));
    }
    std::vector<Meshed> meshed;
    std::vector<std::optional<RegionGrid>> gridOf; // per meshed: the structured grid
    for (std::size_t k = 0; k < jobs.size(); ++k) {
        Outcome& out = outcomes[k];
        const Job& job = jobs[k];
        if (!out.done) {
            throw std::logic_error("drawing mesher: a region was not meshed");
        }
        if (out.fellBack) {
            regionReport.fellBack.emplace_back(job.id, out.why);
        }
        if (!out.mesh) {
            regionReport.leftOut.emplace_back(job.id, out.why);
            continue;
        }
        Meshed m;
        m.id = job.id;
        m.plan = job.plan;
        if (job.plan != std::numeric_limits<std::size_t>::max()) {
            m.summary = plan.regions[job.plan].summary;
            m.loopRuns = static_cast<int>(out.mesh->places.size());
        } else {
            m.summary.region = job.id;
            m.summary.sides = 0;
            m.loopRuns = borders->loopRuns[job.free];
        }
        if (out.fellBack || job.plan == std::numeric_limits<std::size_t>::max()) {
            m.summary.method = geom::RegionMethod::Free;
            m.summary.divisions = {};
        }
        m.mesh = std::move(*out.mesh);
        m.summary.elements = static_cast<int>(m.mesh.elements.size());
        m.summary.minAngle = m.mesh.minAngle;
        regionReport.meshed.push_back(m.summary);
        meshed.push_back(std::move(m));
        gridOf.push_back(out.fellBack ? std::nullopt : std::move(out.grid));
    }
    outcomes.clear();
    std::ranges::stable_sort(regionReport.leftOut, {},
                             [&](const auto& item) { return orderOf(item.first); });
    std::ranges::stable_sort(regionReport.fellBack, {},
                             [&](const auto& item) { return orderOf(item.first); });
    report(progress, 0.85);

    // REQ-023-19: the bars are next.
    if (!barIds.empty()) {
        stage(progress, MeshStage::Bars, 0, 0);
    }

    // 8. The bars, with the nodes of the region borders and of the bars
    // inside the free regions as anchors (021 design §5.7, design §5.5).
    LineMeshResult lines;
    bool haveLines = false;
    if (!barIds.empty()) {
        detail::LineAnchors anchors;
        anchors.allowNoPieces = !meshed.empty();
        for (const Meshed& m : meshed) {
            for (const RegionMesh::RunEdge& edge : m.mesh.runEdges) {
                const auto first = static_cast<std::int32_t>(anchors.nodes.size());
                anchors.nodes.push_back(m.mesh.nodes[static_cast<std::size_t>(edge.a)]);
                anchors.nodes.push_back(m.mesh.nodes[static_cast<std::size_t>(edge.b)]);
                anchors.whole.emplace_back(first, first + 1);
            }
        }
        LineMeshOptions lineOptions = options.lines;
        lineOptions.entities = barIds;
        lineOptions.threads = options.threads;
        auto lineMesh = detail::meshLinesAnchored(drawing, lineOptions, anchors);
        if (!lineMesh) {
            // Points only, or nothing, with no region: the Nothing below.
            if (lineMesh.error().kind != LineMeshError::Kind::NoLines || !meshed.empty()) {
                DrawingMeshError e = errorOf(DrawingMeshError::Kind::Lines);
                e.lines = std::move(lineMesh.error());
                return tl::unexpected(std::move(e));
            }
        } else {
            lines = std::move(*lineMesh);
            haveLines = true;
        }
    }
    if (stopped(progress)) {
        return tl::unexpected(errorOf(DrawingMeshError::Kind::Cancelled));
    }
    const int lineNodes = haveLines ? lines.mesh.nodeCount() : 0;
    const int lineElements = haveLines ? lines.mesh.elementCount() : 0;
    if (meshed.empty() && lineElements == 0) {
        DrawingMeshError e = errorOf(DrawingMeshError::Kind::Nothing);
        e.leftOut = regionReport.leftOut;
        return tl::unexpected(std::move(e));
    }
    report(progress, 0.9);

    // 9. One numbering (021 design §5.8): the nodes of the bars, then the
    // border, bar and point nodes of the regions, merged within the
    // tolerance (the first gives the position); the other nodes of the
    // regions are their own.
    std::vector<Vec3> candidates;
    candidates.reserve(static_cast<std::size_t>(lineNodes));
    for (int n = 0; n < lineNodes; ++n) {
        candidates.push_back(lines.mesh.nodeCoordinates(n));
    }
    std::vector<std::vector<std::int32_t>> candidateOf(meshed.size());
    for (std::size_t m = 0; m < meshed.size(); ++m) {
        const RegionMesh& mesh = meshed[m].mesh;
        auto& local = candidateOf[m];
        local.assign(mesh.nodes.size(), -1);
        for (std::size_t l = 0; l < mesh.nodes.size(); ++l) {
            const bool shared = mesh.place[l] >= 0 || (!mesh.input.empty() && mesh.input[l] >= 0);
            if (shared) {
                local[l] = static_cast<std::int32_t>(candidates.size());
                candidates.push_back(mesh.nodes[l]);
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
    std::vector<std::vector<std::int32_t>> nodeOf(meshed.size());
    for (std::size_t m = 0; m < meshed.size(); ++m) {
        const RegionMesh& mesh = meshed[m].mesh;
        auto& global = nodeOf[m];
        global.resize(mesh.nodes.size());
        for (std::size_t l = 0; l < mesh.nodes.size(); ++l) {
            const std::int32_t c = candidateOf[m][l];
            if (c >= 0) {
                global[l] = nodeOfCandidate[static_cast<std::size_t>(c)];
            } else {
                global[l] = static_cast<std::int32_t>(positions.size());
                positions.push_back(mesh.nodes[l]);
            }
        }
    }
    report(progress, 0.95);

    // 10. The elements: the bars as the 009 made them, then the regions in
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
    for (const Meshed& m : meshed) {
        total += m.mesh.elements.size();
    }
    elements.reserve(total);
    for (std::size_t m = 0; m < meshed.size(); ++m) {
        const RegionMesh& mesh = meshed[m].mesh;
        for (std::size_t k = 0; k < mesh.elements.size(); ++k) {
            Element e{.type = mesh.types[k],
                      .nodes = {},
                      .origin = {.entity = meshed[m].id, .segment = 0}};
            e.nodes.reserve(mesh.elements[k].size());
            for (const std::int32_t l : mesh.elements[k]) {
                e.nodes.push_back(nodeOf[m][static_cast<std::size_t>(l)]);
            }
            elements.push_back(std::move(e));
        }
    }
    // Is run `run` of meshed region m a border (not a bar inside)?
    const auto borderRun = [&](std::size_t m, std::int32_t run) {
        return run >= 0 && run < meshed[m].loopRuns;
    };

    // REQ-021-10 (021 design §5.8): a border edge of a region whose middle
    // lies inside a border edge of another region: the two touch in part
    // of a side.
    {
        struct Edge
        {
            std::int32_t a = 0;
            std::int32_t b = 0;
            std::size_t region = 0; // index in meshed
            int count = 0;
        };
        std::unordered_map<std::uint64_t, Edge> edges;
        const auto key = [](std::int32_t a, std::int32_t b) {
            return (static_cast<std::uint64_t>(static_cast<std::uint32_t>(std::min(a, b))) << 32U) |
                   static_cast<std::uint32_t>(std::max(a, b));
        };
        // The edges of the outline of each region (NFR-021-01: not those
        // of every element); an edge shared by two regions counts twice.
        for (std::size_t m = 0; m < meshed.size(); ++m) {
            for (const RegionMesh::RunEdge& run : meshed[m].mesh.runEdges) {
                if (!borderRun(m, run.run)) {
                    continue;
                }
                const std::int32_t a = nodeOf[m][static_cast<std::size_t>(run.a)];
                const std::int32_t b = nodeOf[m][static_cast<std::size_t>(run.b)];
                if (a == b) {
                    continue;
                }
                Edge& edge = edges[key(a, b)];
                if (edge.count == 0) {
                    edge = {.a = a, .b = b, .region = m, .count = 0};
                }
                ++edge.count;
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
                const EntityId first = meshed[e.region].id;
                const EntityId second = meshed[other.region].id;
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

    // REQ-021-12: the bars and the points inside a structured region, off
    // its border, are not tied to it (inside a free one they are, REQ-022-13).
    if (haveLines) {
        std::vector<std::size_t> planned;
        std::vector<geom::Box> boxes;
        for (const Meshed& m : meshed) {
            if (m.plan != std::numeric_limits<std::size_t>::max()) {
                planned.push_back(m.plan);
                boxes.push_back(geom::grown(shapes[m.plan].box, tolerance));
            }
        }
        if (!planned.empty()) {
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
                    if (inRegion(shapes[planned[static_cast<std::size_t>(f)]], sides, p,
                                 tolerance)) {
                        unlinked.push_back(e.origin.entity);
                        break;
                    }
                }
            }
            std::ranges::sort(unlinked, {}, orderOf);
            regionReport.unlinked = std::move(unlinked);
        }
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
    // the bars; the region borders (REQ-021-16, REQ-022-19).
    std::vector<NodeOrigin> origins(positions.size());
    std::vector<std::vector<BorderOrigin>> nodeBorders(positions.size());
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
    const auto addBorder = [&](std::size_t node, const BorderOrigin& b) {
        auto& list = nodeBorders[node];
        if (std::ranges::none_of(list, [&](const BorderOrigin& x) {
                return x.region == b.region && x.side == b.side && x.loop == b.loop &&
                       x.edge == b.edge;
            })) {
            list.push_back(b);
        }
    };
    // REQ-024-10 (design §5.4): a border node of a structured side also
    // takes the edges of the outer loop that run along that side through it
    // (both at a vertex of the loop), so that region edge targets resolve on
    // any mesh; the side alone (edge -1) when none is found.
    std::vector<std::optional<OuterEdges>> outerOf(meshed.size());
    std::vector<bool> outerDone(meshed.size(), false);
    const auto addSide = [&](std::size_t node, std::size_t m, int k) {
        const Meshed& region = meshed[m];
        BorderOrigin b{.region = region.id, .side = k, .loop = 0, .edge = -1};
        bool any = false;
        if (region.plan < plan.regions.size() && k >= 0 &&
            static_cast<std::size_t>(k) < plan.regions[region.plan].sides.size()) {
            if (!outerDone[m]) {
                outerOf[m] = outerEdgesOf(drawing, region.id, tolerance);
                outerDone[m] = true;
            }
            if (outerOf[m]) {
                const std::size_t side =
                    plan.regions[region.plan].sides[static_cast<std::size_t>(k)].first;
                for (const int e : outerOf[m]->along(positions[node], sides[side])) {
                    b.edge = e;
                    addBorder(node, b);
                    any = true;
                }
            }
        }
        if (!any) {
            b.edge = -1;
            addBorder(node, b);
        }
    };
    std::vector<int> sideList;
    for (std::size_t m = 0; m < meshed.size(); ++m) {
        const Meshed& region = meshed[m];
        for (const std::int32_t node : nodeOf[m]) {
            origins[static_cast<std::size_t>(node)].entities.push_back(region.id);
        }
        if (gridOf[m]) {
            // A structured grid: the sides of each border node (021).
            const RegionGrid& grid = *gridOf[m];
            const int sideCount = static_cast<int>(plan.regions[region.plan].sides.size());
            for (int j = 0; j <= grid.n2; ++j) {
                for (int i = 0; i <= grid.n1; ++i) {
                    sidesOfGridNode(i, j, grid.n1, grid.n2, sideCount, sideList);
                    const auto l =
                        static_cast<std::size_t>(i) +
                        (static_cast<std::size_t>(j) * static_cast<std::size_t>(grid.n1 + 1));
                    for (const int s : sideList) {
                        addSide(static_cast<std::size_t>(nodeOf[m][l]), m, s);
                    }
                }
            }
            continue;
        }
        // A free mesh: the places of the ends of the border edges.
        for (const RegionMesh::RunEdge& run : region.mesh.runEdges) {
            if (!borderRun(m, run.run)) {
                continue;
            }
            const BorderPlace& place = region.mesh.places[static_cast<std::size_t>(run.run)];
            if (place.edge < 0 && place.side >= 0) {
                // A structured region meshed free on its sides (REQ-022-03).
                addSide(static_cast<std::size_t>(nodeOf[m][static_cast<std::size_t>(run.a)]), m,
                        place.side);
                addSide(static_cast<std::size_t>(nodeOf[m][static_cast<std::size_t>(run.b)]), m,
                        place.side);
                continue;
            }
            const BorderOrigin b{
                .region = region.id, .side = place.side, .loop = place.loop, .edge = place.edge};
            addBorder(static_cast<std::size_t>(nodeOf[m][static_cast<std::size_t>(run.a)]), b);
            addBorder(static_cast<std::size_t>(nodeOf[m][static_cast<std::size_t>(run.b)]), b);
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
        map.borders[static_cast<std::size_t>(*index)] = std::move(nodeBorders[n]);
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

// --- Feature 026 (design §5.2, §5.8) -----------------------------------------

using SweepsLeftOut = std::vector<std::pair<EntityId, SweepLeftOut>>;

// The entities of `options` in drawing order; the unknown ones are refused by
// meshFlat, before.
std::vector<const geom::Entity*> chosenEntities(const geom::Drawing& drawing,
                                                const DrawingMeshOptions& options)
{
    std::vector<EntityId> wanted = options.entities;
    std::ranges::sort(wanted);
    std::vector<const geom::Entity*> out;
    for (const geom::Entity& e : drawing.entities()) {
        if (wanted.empty() || std::ranges::binary_search(wanted, e.id)) {
            out.push_back(&e);
        }
    }
    return out;
}

// REQ-026-01 to 05, 17: the item of a solid or of a swept region.
tl::expected<SweepItem, geom::SweepRefusal>
sweepItem(const geom::Entity& entity, const std::optional<double>& meshSize, double tolerance)
{
    SweepItem item;
    item.id = entity.id;
    std::optional<double> own;
    geom::Box box;
    if (const auto* solid = std::get_if<geom::SolidEntity>(&entity.shape)) {
        auto modes = geom::allowedSweeps(*solid);
        if (!modes) {
            return tl::unexpected(modes.error());
        }
        item.modes = std::move(*modes);
        item.layers = solid->mesh.layers;
        own = solid->mesh.size;
        box = geom::solidBox(*solid);
    } else {
        const auto& region = std::get<geom::RegionEntity>(entity.shape);
        auto mode = geom::regionSweep(region, tolerance);
        if (!mode) {
            return tl::unexpected(mode.error());
        }
        item.modes.push_back(std::move(*mode));
        // NOLINTNEXTLINE(bugprone-unchecked-optional-access): only regions with one
        item.layers = region.mesh.sweep->layers;
        own = region.mesh.size;
        if (!own && !meshSize) {
            box = detail::SweepVolume(item.modes.front(), tolerance).box();
        }
    }
    if (own && *own > 0.0) {
        item.size = *own;
    } else if (meshSize && *meshSize > 0.0) {
        item.size = *meshSize;
    } else {
        item.size = (box.max - box.min).norm() / 20.0;
    }
    return item;
}

// The items of `entities`, in parallel, and the ones that cannot be swept
// (REQ-026-04), both in the order given. Unfinished when stopped.
std::pair<std::vector<SweepItem>, SweepsLeftOut>
sweepItems(const std::vector<const geom::Entity*>& entities, const DrawingMeshOptions& options,
           double tolerance, const MeshProgress& progress)
{
    std::vector<tl::expected<SweepItem, geom::SweepRefusal>> all(entities.size());
    std::atomic<std::size_t> next{0};
    const auto run = [&] {
        for (std::size_t k = next++; k < entities.size() && !stopped(progress); k = next++) {
            all[k] = sweepItem(*entities[k], options.lines.defaults.length, tolerance);
        }
    };
    {
        const std::size_t count =
            std::min(static_cast<std::size_t>(threadCount(options.threads)), entities.size());
        std::vector<std::jthread> workers;
        for (std::size_t w = 1; w < count; ++w) {
            workers.emplace_back(run);
        }
        run();
    }
    std::pair<std::vector<SweepItem>, SweepsLeftOut> out;
    for (std::size_t k = 0; k < entities.size(); ++k) {
        if (all[k]) {
            out.first.push_back(std::move(*all[k]));
        } else {
            out.second.emplace_back(entities[k]->id, mesher::leftOutOf(all[k].error()));
        }
    }
    return out;
}

// The part of `whole` from `from` to `to`.
MeshProgress partOf(const MeshProgress& whole, double from, double to)
{
    MeshProgress out = whole;
    if (whole.report) {
        out.report = [report = whole.report, from, to](double f) {
            report(from + (f * (to - from)));
        };
    }
    return out;
}

// REQ-026-16, 22, 27: the elements of `sweeps` after the ones of `flat`, the
// nodes apart; one group per entity (`items`, by item), in drawing order; the
// map. REQ-037-04: when `shared`, the connectivity has the nodes of `flat`,
// then the new ones.
void join(DrawingMeshResult& flat, SweepMesh sweeps, const std::vector<EntityId>& items,
          const geom::Drawing& drawing, bool shared)
{
    using LocalCounts = std::array<core::ElementIndex, core::kElementTypeCount>;
    const auto typeIndex = [](core::ElementType t) { return static_cast<std::size_t>(t); };
    const auto flatNodes = static_cast<std::size_t>(flat.mesh.nodeCount());
    const auto flatElements = static_cast<std::size_t>(flat.mesh.elementCount());
    const std::size_t nodeCount = flatNodes + sweeps.nodes.size();
    const std::size_t offset = shared ? 0 : flatNodes;

    core::MeshBuilder builder;
    builder.reserveNodes(nodeCount);
    for (std::size_t n = 0; n < flatNodes; ++n) {
        check(builder.addNode(externalId(n),
                              flat.mesh.nodeCoordinates(static_cast<core::NodeIndex>(n))));
    }
    for (std::size_t n = 0; n < sweeps.nodes.size(); ++n) {
        check(builder.addNode(externalId(flatNodes + n), sweeps.nodes[n]));
    }

    struct Group
    {
        EntityId id{};
        int dimension = 0;
        std::vector<core::ElementHandle> handles;
    };
    std::unordered_map<std::uint64_t, Group> groups;
    std::vector<core::ExternalId> nodeIds;
    // The elements of each type keep their order, the flat ones first.
    std::vector<core::ElementHandle> flatHandles;
    flatHandles.reserve(flatElements);
    LocalCounts counts{};
    for (const core::ElementBlock& block : flat.mesh.blocks()) {
        for (int e = 0; e < block.elementCount(); ++e) {
            const core::ElementIndex index = block.firstElement + e;
            nodeIds.clear();
            for (const core::NodeIndex n : flat.mesh.elementNodes(index)) {
                nodeIds.push_back(externalId(static_cast<std::size_t>(n)));
            }
            flatHandles.push_back(
                check(builder.addElement(block.type, flat.mesh.elementId(index), nodeIds)));
        }
        counts[typeIndex(block.type)] = block.elementCount();
    }
    for (const core::Group& g : flat.mesh.groups()) {
        const EntityId id = flat.map.elements[static_cast<std::size_t>(g.elements.front())].entity;
        Group& group = groups[static_cast<std::uint64_t>(id)];
        group = {.id = id, .dimension = g.dimension, .handles = {}};
        group.handles.reserve(g.elements.size());
        for (const core::ElementIndex e : g.elements) {
            group.handles.push_back(flatHandles[static_cast<std::size_t>(e)]);
        }
    }
    LocalCounts all = counts;
    for (const core::ElementType t : sweeps.types) {
        ++all[typeIndex(t)];
    }
    for (std::size_t t = 0; t < all.size(); ++t) {
        if (all[t] > counts[t]) {
            builder.reserveElements(static_cast<core::ElementType>(t),
                                    static_cast<std::size_t>(all[t]));
        }
    }
    std::vector<core::ElementHandle> handles;
    handles.reserve(sweeps.types.size());
    for (std::size_t e = 0; e < sweeps.types.size(); ++e) {
        nodeIds.clear();
        for (std::size_t k = sweeps.offsets[e]; k < sweeps.offsets[e + 1]; ++k) {
            nodeIds.push_back(
                externalId(offset + static_cast<std::size_t>(sweeps.connectivity[k])));
        }
        handles.push_back(
            check(builder.addElement(sweeps.types[e], externalId(flatElements + e), nodeIds)));
    }
    for (std::size_t i = 0; i < items.size(); ++i) {
        const auto from = handles.begin() + sweeps.firstElement[i];
        const auto to = handles.begin() + sweeps.firstElement[i + 1];
        if (from != to) {
            groups[static_cast<std::uint64_t>(items[i])] = {
                .id = items[i], .dimension = 3, .handles = std::vector(from, to)};
        }
    }
    for (const geom::Entity& entity : drawing.entities()) {
        const auto found = groups.find(static_cast<std::uint64_t>(entity.id));
        if (found != groups.end()) {
            Group& g = found->second;
            check(builder.addGroup(entityGroupName(g.id), g.dimension, std::move(g.handles)));
        }
    }
    flat.mesh = check(builder.build());

    // The map, by the internal numbers: the types one after the other.
    LocalCounts first{};
    for (const core::ElementBlock& block : flat.mesh.blocks()) {
        first[typeIndex(block.type)] = block.firstElement;
    }
    const auto indexOf = [&](const core::ElementHandle& h) {
        return first[typeIndex(h.type)] + h.local;
    };
    std::vector<ElementOrigin> origins(flatElements + handles.size());
    for (std::size_t e = 0; e < flatElements; ++e) {
        origins[static_cast<std::size_t>(indexOf(flatHandles[e]))] = flat.map.elements[e];
    }
    for (SolidFaceOrigin& origin : flat.map.solidFaces) {
        for (core::FaceRef& ref : origin.faces) {
            ref.element = indexOf(flatHandles[static_cast<std::size_t>(ref.element)]);
        }
    }
    for (SurfaceFaceOrigin& origin : flat.map.surfaceFaces) {
        for (core::ElementIndex& e : origin.elements) {
            e = indexOf(flatHandles[static_cast<std::size_t>(e)]);
        }
    }
    std::unordered_map<std::uint64_t, std::size_t> drawingOrder;
    if (shared) {
        for (std::size_t k = 0; k < drawing.entities().size(); ++k) {
            drawingOrder.emplace(static_cast<std::uint64_t>(drawing.entities()[k].id), k);
        }
    }
    const auto orderOf = [&](EntityId id) {
        const auto found = drawingOrder.find(static_cast<std::uint64_t>(id));
        return found == drawingOrder.end() ? drawingOrder.size() : found->second;
    };
    flat.map.nodes.resize(nodeCount);
    flat.map.borders.resize(nodeCount);
    std::vector<std::int32_t> last(nodeCount, -1); // the last item on each node
    // ADR 0028: the sweep each item was meshed by, its index in
    // SweepItem::modes (geom::allowedSweeps of a solid; 0 for a region).
    std::unordered_map<std::uint64_t, int> modeOf;
    for (const SweepSummary& summary : flat.report.sweeps.meshed) {
        modeOf.emplace(static_cast<std::uint64_t>(summary.id), static_cast<int>(summary.mode));
    }
    for (std::size_t i = 0; i < items.size(); ++i) {
        const auto mode = modeOf.find(static_cast<std::uint64_t>(items[i]));
        const int segment = shared ? kTetrahedraSegment : mode == modeOf.end() ? 0 : mode->second;
        for (auto e = static_cast<std::size_t>(sweeps.firstElement[i]);
             e < static_cast<std::size_t>(sweeps.firstElement[i + 1]); ++e) {
            origins[static_cast<std::size_t>(indexOf(handles[e]))] = {.entity = items[i],
                                                                      .segment = segment};
            for (std::size_t k = sweeps.offsets[e]; k < sweeps.offsets[e + 1]; ++k) {
                const std::size_t n = offset + static_cast<std::size_t>(sweeps.connectivity[k]);
                if (last[n] != static_cast<std::int32_t>(i)) {
                    last[n] = static_cast<std::int32_t>(i);
                    std::vector<EntityId>& through = flat.map.nodes[n].entities;
                    through.insert(
                        shared ? std::ranges::upper_bound(through, orderOf(items[i]), {}, orderOf)
                               : through.end(),
                        items[i]);
                }
            }
        }
    }
    flat.map.elements = std::move(origins);
    flat.map.solidFaces.reserve(sweeps.faces.size());
    for (const SweepFace& face : sweeps.faces) {
        SolidFaceOrigin origin{.solid = items[face.item], .face = face.face};
        origin.faces.reserve(face.elements.size());
        for (const auto& [element, local] : face.elements) {
            origin.faces.push_back(
                {.element = indexOf(handles[static_cast<std::size_t>(element)]), .face = local});
        }
        flat.map.solidFaces.push_back(std::move(origin));
    }
    if (shared) {
        std::ranges::stable_sort(flat.map.solidFaces, {}, [&](const SolidFaceOrigin& origin) {
            return orderOf(origin.solid);
        });
    }
}

// REQ-026-16: the bars, points and regions of `flat` that touch an item.
std::vector<EntityId> touchingOf(const geom::Drawing& drawing,
                                 const std::vector<const geom::Entity*>& chosen,
                                 const RegionMeshReport& regions,
                                 const std::vector<SweepItem>& items,
                                 const std::vector<SweepSummary>& meshed)
{
    std::vector<EntityId> meshedRegions;
    meshedRegions.reserve(regions.meshed.size());
    for (const RegionMeshSummary& r : regions.meshed) {
        meshedRegions.push_back(r.region);
    }
    std::ranges::sort(meshedRegions);
    std::vector<EntityId> others;
    for (const geom::Entity* e : chosen) {
        if (geom::isRegion(*e) ? std::ranges::binary_search(meshedRegions, e->id)
                               : !geom::isLeftOutByCuts(*e)) {
            others.push_back(e->id);
        }
    }
    if (others.empty()) {
        return {};
    }
    std::vector<detail::SweepVolume> volumes;
    volumes.reserve(meshed.size());
    std::size_t next = 0;
    for (const SweepItem& item : items) {
        if (next < meshed.size() && meshed[next].id == item.id) {
            volumes.emplace_back(item.modes[meshed[next].mode], drawing.tolerance());
            ++next;
        }
    }
    return detail::touchingSweeps(drawing, others, volumes, drawing.tolerance());
}

// --- Feature 027 (design §5.7, §5.8) -----------------------------------------

// REQ-027-13: a surface, or a solid of kind Surface (its skin).
bool isSurfaceItem(const geom::Entity& entity)
{
    if (geom::isSurface(entity)) {
        return true;
    }
    const auto* solid = std::get_if<geom::SolidEntity>(&entity.shape);
    return solid != nullptr && solid->mesh.kind == geom::SolidMeshKind::Surface;
}

// The item of a surface or of the skin of a solid; the size of the entity,
// else of the MESH, else (0) 1/20 of its box (meshSurfaces).
SurfaceItem surfaceItem(const geom::Entity& entity, const std::optional<double>& meshSize)
{
    SurfaceItem item;
    item.id = entity.id;
    std::optional<double> own;
    if (const auto* surface = std::get_if<geom::SurfaceEntity>(&entity.shape)) {
        item.shell = surface->shape ? &geom::shellTopology(*surface) : nullptr;
        item.element = surface->mesh.element;
        item.method = surface->mesh.method;
        own = surface->mesh.size;
    } else {
        const auto& solid = std::get<geom::SolidEntity>(entity.shape);
        item.shell = solid.shape ? &geom::shellTopology(solid) : nullptr;
        item.element = solid.mesh.element;
        item.method = solid.mesh.method;
        own = solid.mesh.size;
    }
    if (own && *own > 0.0) {
        item.size = *own;
    } else if (meshSize && *meshSize > 0.0) {
        item.size = *meshSize;
    }
    return item;
}

// --- Feature 037 (design §4.5) ------------------------------------------------

constexpr int kFinerSkins = 2; // REQ-037-09

// A solid to fill with tetrahedra.
struct TetraItem
{
    const geom::Entity* entity = nullptr;
    bool automatic = false; // REQ-037-02
    double size = 1.0;
    int finer = 0;
};

TetraItem tetraItem(const geom::Entity& entity, bool automatic,
                    const std::optional<double>& meshSize)
{
    TetraItem item{.entity = &entity, .automatic = automatic};
    const auto& solid = std::get<geom::SolidEntity>(entity.shape);
    if (solid.mesh.size && *solid.mesh.size > 0.0) {
        item.size = *solid.mesh.size;
    } else if (meshSize && *meshSize > 0.0) {
        item.size = *meshSize;
    } else if (solid.shape) {
        const geom::Box box = geom::solidBox(solid);
        item.size = (box.max - box.min).norm() / 20.0;
    }
    return item;
}

// REQ-037-06: the bars, points and regions with a node on or in one of the
// solids that is not a node of it.
std::vector<EntityId> touchingTetrahedra(const DrawingMeshResult& result,
                                         const geom::Drawing& drawing,
                                         const std::vector<EntityId>& solids)
{
    const core::Mesh& mesh = result.mesh;
    const double tolerance = drawing.tolerance();
    const auto at = [&](core::NodeIndex n) { return Vec3(mesh.nodeCoordinates(n)); };
    std::vector<EntityId> out;
    for (const EntityId id : solids) {
        std::vector<core::ElementIndex> elements;
        std::vector<bool> own(static_cast<std::size_t>(mesh.nodeCount()), false);
        geom::Box whole{.min = Vec3::Constant(std::numeric_limits<double>::infinity()),
                        .max = Vec3::Constant(-std::numeric_limits<double>::infinity())};
        for (const core::ElementType type :
             {core::ElementType::Tet4, core::ElementType::Pyramid5}) {
            for (const core::ElementBlock& block : mesh.blocks()) {
                for (int e = 0; block.type == type && e < block.elementCount(); ++e) {
                    const core::ElementIndex index = block.firstElement + e;
                    if (result.map.elements[static_cast<std::size_t>(index)].entity != id) {
                        continue;
                    }
                    elements.push_back(index);
                    for (const core::NodeIndex n : mesh.elementNodes(index)) {
                        own[static_cast<std::size_t>(n)] = true;
                        whole = joined(whole, {.min = at(n), .max = at(n)});
                    }
                }
            }
        }
        whole = geom::grown(whole, tolerance);
        const auto isIn = [](const geom::Box& box, const Vec3& p) {
            return (p.array() >= box.min.array()).all() && (p.array() <= box.max.array()).all();
        };
        // The nodes of the others in its box.
        std::vector<std::pair<core::NodeIndex, EntityId>> near;
        for (core::NodeIndex n = 0; n < mesh.nodeCount(); ++n) {
            if (own[static_cast<std::size_t>(n)] || !isIn(whole, at(n))) {
                continue;
            }
            for (const EntityId other : result.map.nodes[static_cast<std::size_t>(n)].entities) {
                const geom::Entity* e = drawing.find(other);
                if (e != nullptr && !geom::isSolid(*e) && !geom::isSurface(*e) && !isSwept(*e)) {
                    near.emplace_back(n, other);
                }
            }
        }
        if (near.empty()) {
            continue;
        }
        std::vector<geom::Box> boxes;
        boxes.reserve(elements.size());
        for (const core::ElementIndex e : elements) {
            geom::Box box{.min = at(mesh.elementNodes(e)[0]), .max = at(mesh.elementNodes(e)[0])};
            for (const core::NodeIndex n : mesh.elementNodes(e)) {
                box = joined(box, {.min = at(n), .max = at(n)});
            }
            boxes.push_back(geom::grown(box, tolerance));
        }
        const geom::BoxTree tree(boxes);
        std::vector<std::int32_t> found;
        for (const auto& [n, other] : near) {
            if (std::ranges::find(out, other) != out.end()) {
                continue;
            }
            const Vec3 p = at(n);
            tree.query({.min = p, .max = p}, found);
            const bool inside = std::ranges::any_of(found, [&](std::int32_t k) {
                const core::ElementIndex e = elements[static_cast<std::size_t>(k)];
                const auto nodes = mesh.elementNodes(e);
                return std::ranges::all_of(
                    core::elementFaces(core::elementTypeInfo(mesh.elementType(e)).family),
                    [&](const core::LocalFace& face) {
                        // The normals of core::elementFaces point outwards.
                        const Vec3 a = at(nodes[face.vertices[0]]);
                        const Vec3 b = at(nodes[face.vertices[1]]);
                        const Vec3 c = at(nodes[face.vertices[2]]);
                        return (b - a).cross(c - a).normalized().dot(p - a) <= tolerance;
                    });
            });
            if (inside) {
                out.push_back(other);
            }
        }
    }
    return out;
}

// Design §5.7: the nodes of the mesh so far, the node chains of its bars and
// the element faces on the faces of its swept solids.
SurfaceFixed fixedOf(const DrawingMeshResult& result, const geom::Drawing& drawing)
{
    SurfaceFixed fixed;
    const core::Mesh& mesh = result.mesh;
    const auto nodeCount = static_cast<std::size_t>(mesh.nodeCount());
    fixed.nodes.reserve(nodeCount);
    for (std::size_t n = 0; n < nodeCount; ++n) {
        fixed.nodes.push_back(mesh.nodeCoordinates(static_cast<core::NodeIndex>(n)));
    }
    // The bars: per entity, the chains of its Line2/Line3 elements.
    std::unordered_map<std::uint64_t, std::size_t> chainOf; // entity -> its last chain
    for (const core::ElementBlock& block : mesh.blocks()) {
        if (core::elementTypeInfo(block.type).family != core::ElementFamily::Line) {
            continue;
        }
        for (int e = 0; e < block.elementCount(); ++e) {
            const core::ElementIndex index = block.firstElement + e;
            const std::span<const core::NodeIndex> nodes = mesh.elementNodes(index);
            if (nodes.size() < 2) {
                continue;
            }
            std::vector<std::int32_t> piece{nodes[0]};
            if (nodes.size() >= 3) {
                piece.push_back(nodes[2]); // Line3: the middle node is the third
            }
            piece.push_back(nodes[1]);
            const EntityId id = static_cast<std::size_t>(index) < result.map.elements.size()
                                    ? result.map.elements[static_cast<std::size_t>(index)].entity
                                    : EntityId{};
            const auto found = chainOf.find(static_cast<std::uint64_t>(id));
            if (found != chainOf.end()) {
                std::vector<std::int32_t>& chain = fixed.bars[found->second];
                if (chain.back() == piece.front()) {
                    chain.insert(chain.end(), piece.begin() + 1, piece.end());
                    continue;
                }
                if (chain.back() == piece.back()) {
                    chain.insert(chain.end(), piece.rbegin() + 1, piece.rend());
                    continue;
                }
            }
            chainOf[static_cast<std::uint64_t>(id)] = fixed.bars.size();
            fixed.bars.push_back(std::move(piece));
            fixed.barEntities.push_back(id);
        }
    }
    // The swept solids: the faces of solids (the swept regions have no
    // shell to compare with).
    for (const SolidFaceOrigin& origin : result.map.solidFaces) {
        const geom::Entity* entity = drawing.find(origin.solid);
        const auto* solid =
            entity != nullptr ? std::get_if<geom::SolidEntity>(&entity->shape) : nullptr;
        if (solid == nullptr || !solid->shape) {
            continue;
        }
        const geom::ShellTopology& shell = geom::shellTopology(*solid);
        if (origin.face < 0 || static_cast<std::size_t>(origin.face) >= shell.faces.size()) {
            continue;
        }
        SweptFace face{.solid = origin.solid,
                       .index = origin.face,
                       .face = &shell.faces[static_cast<std::size_t>(origin.face)],
                       .edges = shell.edges,
                       .elements = {}};
        face.elements.reserve(origin.faces.size());
        for (const core::FaceRef& ref : origin.faces) {
            const core::ElementType type = mesh.elementType(ref.element);
            const auto locals = core::elementFaces(core::elementTypeInfo(type).family);
            if (ref.face >= locals.size()) {
                continue;
            }
            const core::LocalFace& local = locals[ref.face];
            const std::span<const core::NodeIndex> nodes = mesh.elementNodes(ref.element);
            std::array<std::int32_t, 4> element{-1, -1, -1, -1};
            for (std::size_t k = 0; k < local.vertexCount; ++k) {
                element[k] = nodes[local.vertices[k]];
            }
            face.elements.push_back(element);
        }
        fixed.sweptFaces.push_back(std::move(face));
    }
    return fixed;
}

// REQ-027-21, 22, 30: the Tri3 and Quad4 of `surfaces` after the elements of
// `result`, their new nodes after its nodes; one group per item, all the
// groups in drawing order; the map.
void joinSurfaces(DrawingMeshResult& result, const SurfaceMesh& surfaces,
                  const std::vector<SurfaceItem>& items, const geom::Drawing& drawing)
{
    using LocalCounts = std::array<core::ElementIndex, core::kElementTypeCount>;
    const auto typeIndex = [](core::ElementType t) { return static_cast<std::size_t>(t); };
    const core::Mesh& old = result.mesh;
    const auto oldNodes = static_cast<std::size_t>(old.nodeCount());
    const auto oldElements = static_cast<std::size_t>(old.elementCount());
    const std::size_t nodeCount = oldNodes + surfaces.nodes.size();

    core::MeshBuilder builder;
    builder.reserveNodes(nodeCount);
    for (std::size_t n = 0; n < oldNodes; ++n) {
        check(builder.addNode(externalId(n), old.nodeCoordinates(static_cast<core::NodeIndex>(n))));
    }
    for (std::size_t n = 0; n < surfaces.nodes.size(); ++n) {
        check(builder.addNode(externalId(oldNodes + n), surfaces.nodes[n]));
    }

    LocalCounts all{};
    for (const core::ElementBlock& block : old.blocks()) {
        all[typeIndex(block.type)] += block.elementCount();
    }
    for (const core::ElementType t : surfaces.types) {
        ++all[typeIndex(t)];
    }
    for (std::size_t t = 0; t < all.size(); ++t) {
        if (all[t] > 0) {
            builder.reserveElements(static_cast<core::ElementType>(t),
                                    static_cast<std::size_t>(all[t]));
        }
    }
    std::vector<core::ElementHandle> oldHandles;
    oldHandles.reserve(oldElements);
    std::vector<core::ExternalId> nodeIds;
    core::ExternalId nextElementId = 0;
    for (const core::ElementBlock& block : old.blocks()) {
        for (int e = 0; e < block.elementCount(); ++e) {
            const core::ElementIndex index = block.firstElement + e;
            nodeIds.clear();
            for (const core::NodeIndex n : old.elementNodes(index)) {
                nodeIds.push_back(externalId(static_cast<std::size_t>(n)));
            }
            const core::ExternalId id = old.elementId(index);
            nextElementId = std::max(nextElementId, id + 1);
            oldHandles.push_back(check(builder.addElement(block.type, id, nodeIds)));
        }
    }
    nextElementId =
        std::max<core::ExternalId>(nextElementId, static_cast<core::ExternalId>(oldElements + 1));
    std::vector<core::ElementHandle> handles;
    handles.reserve(surfaces.types.size());
    for (std::size_t e = 0; e < surfaces.types.size(); ++e) {
        nodeIds.clear();
        for (std::size_t k = surfaces.offsets[e]; k < surfaces.offsets[e + 1]; ++k) {
            nodeIds.push_back(externalId(static_cast<std::size_t>(surfaces.connectivity[k])));
        }
        handles.push_back(check(builder.addElement(
            surfaces.types[e], nextElementId + static_cast<core::ExternalId>(e), nodeIds)));
    }

    struct Group
    {
        std::string name;
        int dimension = 0;
        std::vector<core::ElementHandle> handles;
    };
    std::unordered_map<std::uint64_t, std::vector<Group>> groups;
    std::vector<Group> others; // not named after an entity of the drawing
    for (const core::Group& g : old.groups()) {
        Group group{.name = g.name, .dimension = g.dimension, .handles = {}};
        group.handles.reserve(g.elements.size());
        for (const core::ElementIndex e : g.elements) {
            group.handles.push_back(oldHandles[static_cast<std::size_t>(e)]);
        }
        const EntityId id =
            g.elements.empty()
                ? EntityId{}
                : result.map.elements[static_cast<std::size_t>(g.elements.front())].entity;
        if (g.elements.empty() || g.name != entityGroupName(id)) {
            others.push_back(std::move(group));
        } else {
            groups[static_cast<std::uint64_t>(id)].push_back(std::move(group));
        }
    }
    for (std::size_t i = 0; i < items.size(); ++i) {
        const auto from = handles.begin() + surfaces.firstElement[i];
        const auto to = handles.begin() + surfaces.firstElement[i + 1];
        if (from != to) {
            groups[static_cast<std::uint64_t>(items[i].id)].push_back(
                {.name = entityGroupName(items[i].id),
                 .dimension = 2,
                 .handles = std::vector(from, to)});
        }
    }
    for (const geom::Entity& entity : drawing.entities()) {
        const auto found = groups.find(static_cast<std::uint64_t>(entity.id));
        if (found != groups.end()) {
            for (Group& g : found->second) {
                check(builder.addGroup(g.name, g.dimension, std::move(g.handles)));
            }
        }
    }
    for (Group& g : others) {
        check(builder.addGroup(g.name, g.dimension, std::move(g.handles)));
    }
    std::vector<ElementOrigin> oldOrigins = std::move(result.map.elements);
    result.mesh = check(builder.build());

    // The map, by the internal numbers.
    LocalCounts first{};
    for (const core::ElementBlock& block : result.mesh.blocks()) {
        first[typeIndex(block.type)] = block.firstElement;
    }
    const auto indexOf = [&](const core::ElementHandle& h) {
        return first[typeIndex(h.type)] + h.local;
    };
    std::vector<core::ElementIndex> moved(oldElements);
    for (std::size_t e = 0; e < oldElements; ++e) {
        moved[e] = indexOf(oldHandles[e]);
    }
    std::vector<ElementOrigin> origins(oldElements + handles.size());
    for (std::size_t e = 0; e < oldElements && e < oldOrigins.size(); ++e) {
        origins[static_cast<std::size_t>(moved[e])] = oldOrigins[e];
    }
    for (SolidFaceOrigin& origin : result.map.solidFaces) {
        for (core::FaceRef& ref : origin.faces) {
            ref.element = moved[static_cast<std::size_t>(ref.element)];
        }
    }
    for (SurfaceFaceOrigin& origin : result.map.surfaceFaces) {
        for (core::ElementIndex& e : origin.elements) {
            e = moved[static_cast<std::size_t>(e)];
        }
    }
    std::unordered_map<std::uint64_t, std::size_t> drawingOrder;
    for (std::size_t k = 0; k < drawing.entities().size(); ++k) {
        drawingOrder.emplace(static_cast<std::uint64_t>(drawing.entities()[k].id), k);
    }
    const auto orderOf = [&](EntityId id) {
        const auto found = drawingOrder.find(static_cast<std::uint64_t>(id));
        return found == drawingOrder.end() ? drawingOrder.size() : found->second;
    };
    result.map.nodes.resize(nodeCount);
    result.map.borders.resize(nodeCount);
    std::vector<std::int32_t> last(nodeCount, -1); // the last item on each node
    for (std::size_t i = 0; i < items.size(); ++i) {
        for (auto e = static_cast<std::size_t>(surfaces.firstElement[i]);
             e < static_cast<std::size_t>(surfaces.firstElement[i + 1]); ++e) {
            origins[static_cast<std::size_t>(indexOf(handles[e]))] = {.entity = items[i].id,
                                                                      .segment = 0};
            for (std::size_t k = surfaces.offsets[e]; k < surfaces.offsets[e + 1]; ++k) {
                const auto n = static_cast<std::size_t>(surfaces.connectivity[k]);
                if (last[n] == static_cast<std::int32_t>(i)) {
                    continue;
                }
                last[n] = static_cast<std::int32_t>(i);
                std::vector<EntityId>& through = result.map.nodes[n].entities;
                if (std::ranges::find(through, items[i].id) == through.end()) {
                    const auto at =
                        std::ranges::upper_bound(through, orderOf(items[i].id), {}, orderOf);
                    through.insert(at, items[i].id);
                }
            }
        }
    }
    result.map.elements = std::move(origins);
    for (const SurfaceFaceElements& face : surfaces.faces) {
        SurfaceFaceOrigin origin{.entity = items[face.item].id, .face = face.face, .elements = {}};
        origin.elements.reserve(face.elements.size());
        for (const std::int32_t e : face.elements) {
            origin.elements.push_back(indexOf(handles[static_cast<std::size_t>(e)]));
        }
        result.map.surfaceFaces.push_back(std::move(origin));
    }
    // REQ-035-06: the global nodes are those of the mesh, in the same order.
    for (const SurfaceEdgeNodes& edge : surfaces.edges) {
        result.map.surfaceEdges.push_back(
            {.entity = items[edge.item].id,
             .edge = edge.edge,
             .nodes = std::vector<core::NodeIndex>(edge.nodes.begin(), edge.nodes.end())});
    }
}

// REQ-027-24, 25: the contacts of geom (crossings, overlaps, partial
// contacts with swept solids) as warnings.
std::vector<SurfaceWarning> contactWarnings(const geom::Drawing& drawing,
                                            const std::vector<SurfaceItem>& items,
                                            const std::vector<SweepSummary>& swept)
{
    std::vector<EntityId> surfaces;
    surfaces.reserve(items.size());
    for (const SurfaceItem& item : items) {
        surfaces.push_back(item.id);
    }
    std::vector<EntityId> solids;
    for (const SweepSummary& s : swept) {
        const geom::Entity* e = drawing.find(s.id);
        if (e != nullptr && geom::isSolid(*e)) {
            solids.push_back(s.id);
        }
    }
    std::vector<SurfaceWarning> out;
    for (const geom::SurfaceContact& c :
         geom::surfaceContacts(drawing, surfaces, solids, drawing.tolerance())) {
        SurfaceWarning w{.kind = SurfaceWarning::Kind::Crossing,
                         .first = c.first,
                         .second = c.second,
                         .point = c.point};
        switch (c.kind) {
        case geom::SurfaceContact::Kind::Crossing:
            w.kind = SurfaceWarning::Kind::Crossing;
            break;
        case geom::SurfaceContact::Kind::Overlap:
            w.kind = SurfaceWarning::Kind::Overlap;
            break;
        case geom::SurfaceContact::Kind::PartialSolid:
            w.kind = SurfaceWarning::Kind::PartialSolid;
            break;
        }
        out.push_back(w);
    }
    return out;
}

// The mesh of linear elements: the bars, the regions, the sweeps, the surfaces
// and the tetrahedra, joined.
tl::expected<DrawingMeshResult, DrawingMeshError> meshLinear(const geom::Drawing& drawing,
                                                             const DrawingMeshOptions& options,
                                                             const MeshProgress& progress)
{
    const double tolerance = drawing.tolerance();
    const std::vector<const geom::Entity*> chosen = chosenEntities(drawing, options);
    std::vector<const geom::Entity*> swept;
    std::vector<const geom::Entity*> surfaced; // 027: surfaces and solids of kind Surface
    std::vector<TetraItem> filled;             // 037
    bool anyFlat = false;
    for (const geom::Entity* e : chosen) {
        const auto* solid = std::get_if<geom::SolidEntity>(&e->shape);
        if (isSurfaceItem(*e)) {
            surfaced.push_back(e);
        } else if (solid != nullptr && solid->mesh.kind == geom::SolidMeshKind::Tetrahedra) {
            filled.push_back(tetraItem(*e, false, options.lines.defaults.length));
        } else if (geom::isSolid(*e) || isSwept(*e)) {
            swept.push_back(e);
        } else {
            anyFlat = anyFlat || !geom::isDimension(*e);
        }
    }
    if (swept.empty() && surfaced.empty() && filled.empty()) {
        return meshFlat(drawing, options, progress);
    }

    // 1. The bars and the regions. Nothing there is no error yet.
    const double flatEnd = anyFlat ? 0.3 : 0.02;
    auto flat = meshFlat(drawing, options, partOf(progress, 0.0, flatEnd));
    if (!flat && flat.error().kind != DrawingMeshError::Kind::Nothing) {
        return flat;
    }
    const bool haveFlat = flat.has_value();
    DrawingMeshResult result;
    if (haveFlat) {
        result = std::move(*flat);
    } else {
        result.report.regions.leftOut = std::move(flat.error().leftOut);
    }

    // 2. The solids and the swept regions, in drawing order.
    auto [items, leftOut] = sweepItems(swept, options, tolerance, progress);
    if (stopped(progress)) {
        return tl::unexpected(errorOf(DrawingMeshError::Kind::Cancelled));
    }
    const double sweepsStart = flatEnd + 0.03;
    const bool more = !surfaced.empty() || !filled.empty() || !leftOut.empty();
    const double sweepsEnd = !more ? 0.9 : (items.empty() ? sweepsStart : 0.6);
    report(progress, sweepsStart);
    SweepMesh sweeps;
    if (!items.empty()) {
        auto mesh = meshSweeps(items, {.tolerance = tolerance, .threads = options.threads},
                               partOf(progress, sweepsStart, sweepsEnd));
        if (!mesh) {
            DrawingMeshError e = errorOf(mesh.error().cancelled ? DrawingMeshError::Kind::Cancelled
                                                                : DrawingMeshError::Kind::Sweeps);
            e.sweepConflicts = std::move(mesh.error().conflicts);
            return tl::unexpected(std::move(e));
        }
        sweeps = std::move(*mesh);
    }
    if (stopped(progress)) {
        return tl::unexpected(errorOf(DrawingMeshError::Kind::Cancelled));
    }
    leftOut.insert(leftOut.end(), sweeps.leftOut.begin(), sweeps.leftOut.end());
    // REQ-037-02: the solids that no sweep makes, unless one was asked for.
    std::erase_if(leftOut, [&](const std::pair<EntityId, SweepLeftOut>& left) {
        const geom::Entity* e = drawing.find(left.first);
        const auto* solid = e != nullptr ? std::get_if<geom::SolidEntity>(&e->shape) : nullptr;
        if (solid == nullptr || !solid->shape || solid->mesh.mode) {
            return false;
        }
        filled.push_back(tetraItem(*e, true, options.lines.defaults.length));
        return true;
    });
    std::unordered_map<std::uint64_t, std::size_t> orderOf;
    for (std::size_t k = 0; k < chosen.size(); ++k) {
        orderOf.emplace(static_cast<std::uint64_t>(chosen[k]->id), k);
    }
    const auto placeOf = [&](EntityId id) { return orderOf.at(static_cast<std::uint64_t>(id)); };
    const auto byOrder = [&](const auto& item) { return placeOf(item.first); };
    std::ranges::sort(leftOut, {}, byOrder);
    std::ranges::sort(filled, {}, [&](const TetraItem& item) { return placeOf(item.entity->id); });
    if (!haveFlat && sweeps.types.empty() && surfaced.empty() && filled.empty()) {
        DrawingMeshError e = errorOf(DrawingMeshError::Kind::Nothing);
        e.leftOut = std::move(result.report.regions.leftOut);
        e.sweepsLeftOut = std::move(leftOut);
        return tl::unexpected(std::move(e));
    }

    // 3. One mesh, one map, one report.
    SweepReport& sweepReport = result.report.sweeps;
    const bool haveSweeps = !sweeps.types.empty();
    if (haveSweeps) {
        sweepReport.meshed = std::move(sweeps.summaries);
        if (haveFlat) {
            sweepReport.touching =
                touchingOf(drawing, chosen, result.report.regions, items, sweepReport.meshed);
        }
        report(progress, more ? sweepsEnd : 0.93);
        std::vector<EntityId> ids;
        ids.reserve(items.size());
        for (const SweepItem& item : items) {
            ids.push_back(item.id);
        }
        join(result, std::move(sweeps), ids, drawing, false);
    }
    if (stopped(progress)) {
        return tl::unexpected(errorOf(DrawingMeshError::Kind::Cancelled));
    }

    // 4. The surfaces and the skins (027), on the nodes so far, and the solids
    // filled from theirs (037).
    bool haveSurfaces = false;
    bool haveFilled = false;
    if (!surfaced.empty() || !filled.empty()) {
        std::vector<SurfaceItem> surfaceItems;
        surfaceItems.reserve(surfaced.size() + filled.size());
        for (const geom::Entity* e : surfaced) {
            surfaceItems.push_back(surfaceItem(*e, options.lines.defaults.length));
        }
        const std::size_t firstVolume = surfaceItems.size();
        for (const TetraItem& item : filled) {
            const auto& solid = std::get<geom::SolidEntity>(item.entity->shape);
            surfaceItems.push_back({.id = item.entity->id,
                                    .shell = solid.shape ? &geom::shellTopology(solid) : nullptr,
                                    .size = item.size,
                                    .element = geom::RegionElement::Tri,
                                    .method = geom::RegionMethod::Free,
                                    .volume = true});
        }
        const SurfaceFixed fixed = fixedOf(result, drawing);
        const double skinsEnd = filled.empty() ? 0.97 : sweepsEnd + (0.3 * (0.93 - sweepsEnd));
        SurfaceMesh surfaces;
        detail::TetraSolids solids;
        for (int attempt = 0;; ++attempt) {
            std::vector<double> sizes;
            for (std::size_t k = 0; k < filled.size(); ++k) {
                surfaceItems[firstVolume + k].size = filled[k].size;
                sizes.push_back(filled[k].size);
            }
            auto mesh = meshSurfaces(surfaceItems, fixed,
                                     {.tolerance = tolerance, .threads = options.threads},
                                     partOf(progress, sweepsEnd, skinsEnd));
            if (!mesh || stopped(progress)) {
                return tl::unexpected(errorOf(DrawingMeshError::Kind::Cancelled));
            }
            surfaces = std::move(*mesh);
            if (filled.empty()) {
                break;
            }
            solids = detail::fillSolids(surfaceItems, firstVolume, surfaces, fixed.nodes, sizes,
                                        options.threads, partOf(progress, skinsEnd, 0.93));
            if (solids.cancelled) {
                return tl::unexpected(errorOf(DrawingMeshError::Kind::Cancelled));
            }
            if (solids.refused.empty() || attempt == kFinerSkins) {
                break;
            }
            // REQ-037-09: again, finer.
            for (const std::size_t k : solids.refused) {
                filled[k].size *= 0.5;
                ++filled[k].finer;
            }
        }
        std::vector<EntityId> volumeIds;
        volumeIds.reserve(filled.size());
        for (const TetraItem& item : filled) {
            volumeIds.push_back(item.entity->id);
        }
        const auto isVolume = [&](EntityId id) {
            return std::ranges::find(volumeIds, id) != volumeIds.end();
        };
        if (!filled.empty()) {
            detail::dropSkins(surfaces, firstVolume, fixed.nodes.size(), solids);
        }
        leftOut.insert(leftOut.end(), solids.mesh.leftOut.begin(), solids.mesh.leftOut.end());
        std::ranges::sort(leftOut, {}, byOrder);
        std::erase_if(surfaces.summaries, [&](const auto& s) { return isVolume(s.id); });
        std::erase_if(surfaces.leftOut, [&](const auto& s) { return isVolume(s.id); });
        SurfaceReport& surfaceReport = result.report.surfaces;
        surfaceReport.meshed = surfaces.summaries;
        surfaceReport.leftOut = surfaces.leftOut;
        for (const SurfaceSummary& s : surfaces.summaries) {
            for (const auto& [face, reason] : s.fellBack) {
                surfaceReport.fellBack.push_back({.id = s.id, .face = face, .reason = reason});
            }
        }
        surfaceReport.warnings =
            contactWarnings(drawing, surfaceItems, result.report.sweeps.meshed);
        std::vector<EntityId> touching = sweepReport.touching;
        for (const SurfaceWarning& w : surfaces.warnings) {
            if (isVolume(w.first) && w.kind == SurfaceWarning::Kind::BarCrossing) {
                touching.push_back(w.second); // REQ-037-06
            } else {
                surfaceReport.warnings.push_back(w);
            }
        }
        haveSurfaces = !surfaces.types.empty();
        haveFilled = !solids.mesh.types.empty();
        if (!haveFlat && !haveSweeps && !haveSurfaces && !haveFilled) {
            DrawingMeshError e = errorOf(DrawingMeshError::Kind::Nothing);
            e.leftOut = std::move(result.report.regions.leftOut);
            e.sweepsLeftOut = std::move(leftOut);
            e.surfacesLeftOut = std::move(surfaces.leftOut);
            return tl::unexpected(std::move(e));
        }
        if (haveSurfaces || haveFilled) {
            report(progress, filled.empty() ? 0.97 : 0.94);
            surfaceItems.resize(firstVolume);
            joinSurfaces(result, surfaces, surfaceItems, drawing);
        }
        if (haveFilled) {
            for (TetraSummary& summary : solids.summaries) {
                const auto item = std::ranges::find(volumeIds, summary.id) - volumeIds.begin();
                summary.automatic = filled[static_cast<std::size_t>(item)].automatic;
                summary.finer = filled[static_cast<std::size_t>(item)].finer;
            }
            sweepReport.tetrahedra = std::move(solids.summaries);
            join(result, std::move(solids.mesh), volumeIds, drawing, true);
            if (haveFlat) {
                const auto found = touchingTetrahedra(result, drawing, volumeIds);
                touching.insert(touching.end(), found.begin(), found.end());
            }
        }
        std::ranges::sort(touching, {}, placeOf);
        const auto rest = std::ranges::unique(touching);
        touching.erase(rest.begin(), rest.end());
        sweepReport.touching = std::move(touching);
    }
    // REQ-027-13, 28: the solids of kind Surface have no 3D mesh.
    SweepsLeftOut solidsLeftOut = leftOut;
    for (const geom::Entity* e : surfaced) {
        if (geom::isSolid(*e)) {
            solidsLeftOut.emplace_back(e->id, SweepLeftOut::SurfaceOnly);
        }
    }
    std::ranges::stable_sort(solidsLeftOut, {}, byOrder);
    sweepReport.leftOut = std::move(leftOut);
    result.map.solidsLeftOut = std::move(solidsLeftOut);
    if (haveSweeps || haveSurfaces || haveFilled) {
        result.report.nodes = result.mesh.nodeCount();
        result.report.elements = result.mesh.elementCount();
        for (int t = 0; t < core::kElementTypeCount; ++t) {
            result.report.elementsByType[static_cast<std::size_t>(t)] =
                result.mesh.elementCount(static_cast<core::ElementType>(t));
        }
    }
    if (stopped(progress)) {
        return tl::unexpected(errorOf(DrawingMeshError::Kind::Cancelled));
    }
    report(progress, 1.0);
    return result;
}

} // namespace

tl::expected<DrawingMeshResult, DrawingMeshError> meshDrawing(const geom::Drawing& drawing,
                                                              const DrawingMeshOptions& options,
                                                              const MeshProgress& progress)
{
    const bool quadratic = options.order == geom::ElementOrder::Quadratic;
    // NFR-028-04: the elevation costs a fraction of the linear mesh.
    constexpr double kLinearEnd = 0.9;
    auto result =
        meshLinear(drawing, options, quadratic ? partOf(progress, 0.0, kLinearEnd) : progress);
    if (!result || !quadratic) {
        return result;
    }

    // REQ-028-14 to 16: the mid-edge nodes, after the nodes were joined, so
    // that every item with an edge shares its node.
    stage(progress, MeshStage::Elevation, 0, 0);
    const detail::ElevationReport elevation = detail::elevateToQuadratic(
        result->mesh, result->map, options.family, progress.stop, options.threads);
    if (elevation.cancelled || stopped(progress)) {
        return tl::unexpected(errorOf(DrawingMeshError::Kind::Cancelled));
    }

    // REQ-029-01 to 09 (ADR 0028): the higher-order nodes onto the geometry,
    // on the joined mesh (one node per edge, so one position); the quality
    // that follows sees the curved mesh.
    stage(progress, MeshStage::Curving, 0, 0);
    detail::CurvingReport curving =
        detail::curveToGeometry(drawing, result->mesh, result->map, progress.stop, options.threads);
    if (curving.cancelled || stopped(progress)) {
        return tl::unexpected(errorOf(DrawingMeshError::Kind::Cancelled));
    }
    DrawingMeshReport& out = result->report;
    out.order = geom::ElementOrder::Quadratic;
    out.family = options.family;
    out.midNodes = elevation.midNodes;
    out.centreNodes = elevation.centreNodes;
    out.onGeometry = curving.onGeometry;
    out.straightened = curving.straightened;
    out.straightItems = std::move(curving.straightItems);
    out.nodes = result->mesh.nodeCount();
    out.elements = result->mesh.elementCount();
    for (int t = 0; t < core::kElementTypeCount; ++t) {
        out.elementsByType[static_cast<std::size_t>(t)] =
            result->mesh.elementCount(static_cast<core::ElementType>(t));
    }
    report(progress, 1.0);
    return result;
}

} // namespace fem::mesher
