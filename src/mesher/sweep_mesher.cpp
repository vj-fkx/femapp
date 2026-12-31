// Feature 026 (design §5.5 to §5.7; ADR 0025): the plan of the sweeps turned
// into the mesh: the sections, the layers, one numbering and the checks.

#include "detail/node_merge.hpp"
#include "detail/quality_kernels.hpp"
#include "detail/size_field.hpp"
#include "detail/sweep_build.hpp"
#include "detail/sweep_check.hpp"
#include "detail/sweep_plan.hpp"

#include <fem/core/mesh_surface.hpp>
#include <fem/geom/box_tree.hpp>
#include <fem/geom/plane_frame.hpp>
#include <fem/geom/region_corners.hpp>
#include <fem/mesher/free_mesher.hpp>
#include <fem/mesher/sweep_mesher.hpp>
#include <fem/mesher/transfinite_mesher.hpp>

#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <exception>
#include <functional>
#include <iterator>
#include <limits>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <thread>
#include <utility>
#include <vector>

namespace fem::mesher {

namespace {

using core::ElementType;
using detail::FaceId;
using detail::PlannedItem;
using detail::SweepContact;
using detail::SweepPlan;
using detail::SweepVolume;
using geom::Vec3;

// REQ-026-11: a scaled Jacobian up to this is rounding, not a volume.
constexpr double kMinJacobian = 1e-9;
// The section elements or nodes of one unit of the parallel work: some
// milliseconds, so that a cancellation is seen soon (REQ-026-12).
constexpr std::size_t kUnit = 8192;
constexpr std::size_t kNone = std::numeric_limits<std::size_t>::max();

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

void stage(const MeshProgress& progress, std::size_t done, std::size_t total)
{
    if (progress.stage) {
        progress.stage(MeshStage::Solids, static_cast<int>(done), static_cast<int>(total));
    }
}

// run(k) for each k of `count`, on `threads` threads (0: all cores), each
// taking the next one free; none is started after `stop`. What run(k) writes
// must depend on k alone. The first exception goes out.
template <typename Run>
void parallelFor(std::size_t count, int threads, const std::stop_token& stop, const Run& run)
{
    const std::size_t wanted = threads > 0
                                   ? static_cast<std::size_t>(threads)
                                   : std::max<std::size_t>(1, std::thread::hardware_concurrency());
    const std::size_t workerCount = std::min(wanted, count);
    std::atomic<std::size_t> next{0};
    std::exception_ptr failure;
    std::mutex failing;
    const auto work = [&] {
        try {
            for (std::size_t k = next++; k < count && !stop.stop_requested(); k = next++) {
                run(k);
            }
        } catch (...) {
            const std::scoped_lock lock(failing);
            if (!failure) {
                failure = std::current_exception();
            }
            next = count;
        }
    };
    if (workerCount <= 1) {
        work();
    } else {
        std::vector<std::jthread> workers;
        workers.reserve(workerCount);
        for (std::size_t w = 0; w < workerCount; ++w) {
            workers.emplace_back(work);
        }
    }
    if (failure) {
        std::rethrow_exception(failure);
    }
}

// The distance up to which two nodes are the same, for elements whose
// shortest edge is `shortest`. The common faces are the same point set within
// the tolerance and their nodes come from equal fractions of them, so two
// copies differ by the tolerance once on each side and by rounding: four
// tolerances cover it; a millionth of the edge covers a tolerance set under
// the rounding of the coordinates. Never over a twentieth of the edge, so
// that two nodes of one element cannot meet.
double reach(double tolerance, double shortest)
{
    return std::min(std::max(4.0 * tolerance, 1e-6 * shortest), 0.05 * shortest);
}

// Points sorted along a skew direction, on which the nodes of a grid parallel
// to the axes do not pile up.
struct Keyed
{
    double key = 0.0;
    std::int32_t index = 0;
    Vec3 point = Vec3::Zero();
};

Keyed keyed(std::int32_t index, const Vec3& p)
{
    static const Vec3 kDirection = Vec3(0.531, 0.6271, 0.5703).normalized();
    return {.key = p.dot(kDirection), .index = index, .point = p};
}

void sortKeyed(std::vector<Keyed>& points)
{
    std::ranges::sort(points, [](const Keyed& a, const Keyed& b) {
        return a.key != b.key ? a.key < b.key : a.index < b.index;
    });
}

// found(i, j) for each point i of `a` and j of `b` (both sorted) at most
// `distance` apart.
template <typename Found>
void closePairs(const std::vector<Keyed>& a, const std::vector<Keyed>& b, double distance,
                const Found& found)
{
    std::size_t from = 0;
    for (const Keyed& p : a) {
        while (from < b.size() && b[from].key < p.key - distance) {
            ++from;
        }
        for (std::size_t k = from; k < b.size() && b[k].key <= p.key + distance; ++k) {
            if ((b[k].point - p.point).norm() <= distance) {
                found(p.index, b[k].index);
            }
        }
    }
}

// The sections.

// A triangle ends in -1.
using Cell = std::array<std::int32_t, 4>;

int sidesOf(const Cell& cell)
{
    return cell[3] < 0 ? 3 : 4;
}

struct SectionMesh
{
    std::vector<Vec3> nodes;
    std::vector<Cell> cells;
};

// The nodes of the border of a section as planned, loop by loop.
struct PlannedBorder
{
    std::vector<Vec3> points;
    std::vector<int> loop;
    std::vector<int> edge;           // from the node to the next one
    std::vector<double> from;        // the fractions of the edge at the two
    std::vector<double> to;          //
    std::vector<std::int32_t> next;  // around the loop
    std::vector<std::int32_t> first; // the first node of each loop
    double shortest = std::numeric_limits<double>::infinity();

    [[nodiscard]] double spacing(std::size_t k) const
    {
        return (points[static_cast<std::size_t>(next[k])] - points[k]).norm();
    }
};

PlannedBorder plannedBorder(const SweepVolume& volume, const PlannedItem& planned)
{
    PlannedBorder border;
    for (std::size_t l = 0; l < planned.edges.size(); ++l) {
        const auto first = static_cast<std::int32_t>(border.points.size());
        border.first.push_back(first);
        for (std::size_t e = 0; e < planned.edges[l].size(); ++e) {
            const std::vector<double>& at = planned.edges[l][e];
            for (std::size_t k = 0; k + 1 < at.size(); ++k) {
                border.points.push_back(
                    volume.edgePoint(static_cast<int>(l), static_cast<int>(e), at[k]));
                border.loop.push_back(static_cast<int>(l));
                border.edge.push_back(static_cast<int>(e));
                border.from.push_back(at[k]);
                border.to.push_back(at[k + 1]);
                border.next.push_back(static_cast<std::int32_t>(border.points.size()));
            }
        }
        if (static_cast<std::int32_t>(border.points.size()) == first) {
            throw std::invalid_argument("meshPlan: a loop without nodes");
        }
        border.next.back() = first;
    }
    for (std::size_t k = 0; k < border.points.size(); ++k) {
        border.shortest = std::min(border.shortest, border.spacing(k));
    }
    return border;
}

// Drops the nodes in no cell.
void compact(SectionMesh& mesh)
{
    std::vector<std::int32_t> renumbered(mesh.nodes.size(), -1);
    for (const Cell& cell : mesh.cells) {
        for (const std::int32_t n : cell) {
            if (n >= 0) {
                renumbered[static_cast<std::size_t>(n)] = 0;
            }
        }
    }
    std::size_t kept = 0;
    for (std::size_t n = 0; n < mesh.nodes.size(); ++n) {
        if (renumbered[n] == 0) {
            renumbered[n] = static_cast<std::int32_t>(kept);
            mesh.nodes[kept++] = mesh.nodes[n];
        }
    }
    mesh.nodes.resize(kept);
    for (Cell& cell : mesh.cells) {
        for (std::int32_t& n : cell) {
            n = n < 0 ? n : renumbered[static_cast<std::size_t>(n)];
        }
    }
}

SectionMesh sectionOf(std::vector<Vec3> nodes,
                      const std::vector<std::vector<std::int32_t>>& elements)
{
    SectionMesh mesh{.nodes = std::move(nodes), .cells = {}};
    mesh.cells.reserve(elements.size());
    for (const auto& element : elements) {
        mesh.cells.push_back(
            {element[0], element[1], element[2], element.size() > 3 ? element[3] : -1});
    }
    compact(mesh);
    return mesh;
}

// REQ-026-06: the free mesh (022) inside the planned border, which gets no
// other node. Empty when it fails.
std::optional<SectionMesh> freeSection(const SweepVolume& volume, const PlannedItem& planned,
                                       const PlannedBorder& border, double size,
                                       const std::stop_token& stop)
{
    FreeInput input;
    input.frame = geom::planeFrame(volume.shape().section.normal);
    input.origin = border.points.front();
    input.tolerance = volume.tolerance();
    input.element = planned.element;
    // The size of the inside grows from the real spacing of the border
    // (design §5.5), which has the curvature already.
    std::vector<detail::SizeSample> samples;
    for (std::size_t k = 0; k < border.points.size(); ++k) {
        input.nodes.push_back({.point = border.points[k], .place = 0});
        const double spacing = border.spacing(k);
        if (spacing < size) {
            samples.push_back({.point = border.points[k], .size = spacing});
            samples.push_back({.point = border.points[static_cast<std::size_t>(border.next[k])],
                               .size = spacing});
        }
    }
    input.size = std::make_shared<const detail::SizeField>(size, samples);
    std::int32_t node = 0;
    for (std::size_t l = 0; l < planned.edges.size(); ++l) {
        auto& loop = input.loops.emplace_back();
        for (std::size_t e = 0; e < planned.edges[l].size(); ++e) {
            const auto place = static_cast<std::int32_t>(input.places.size());
            input.places.push_back({.loop = static_cast<int>(l),
                                    .edge = static_cast<int>(e),
                                    .side = -1,
                                    .bar = false,
                                    .run = place});
            // No node is added to a frozen run, so its curve does not matter.
            BorderRun run;
            run.frozen = true;
            run.place = place;
            const std::size_t segments = planned.edges[l][e].size() - 1;
            for (std::size_t k = 0; k < segments; ++k) {
                input.nodes[static_cast<std::size_t>(node)].place = place;
                run.nodes.push_back(node++);
            }
            run.nodes.push_back(border.next[static_cast<std::size_t>(node) - 1]);
            // The free quadrilaterals need an even border (design §5.4); the
            // one that a structured section falls back with may be odd.
            if (segments % 2 != 0) {
                input.element = geom::RegionElement::Tri;
            }
            loop.push_back(std::move(run));
        }
    }
    auto mesh = freeRegionMesh(input, stop);
    if (!mesh || mesh->elements.empty()) {
        return std::nullopt;
    }
    return sectionOf(std::move(mesh->nodes), mesh->elements);
}

// The structured mesh (021) with the planned nodes on its sides. Empty when
// the section has none: the caller falls back to the free one (REQ-022-03).
std::optional<SectionMesh> structuredSection(const SweepVolume& volume, const PlannedItem& planned,
                                             const PlannedBorder& border)
{
    const geom::RegionEntity& section = volume.shape().section;
    const geom::RegionCorners corners = geom::regionCorners(section, volume.tolerance());
    if (corners.problem != geom::RegionCorners::Problem::None || border.first.size() != 1) {
        return std::nullopt;
    }
    // The length of the border up to each node, and the nodes at the corners.
    const std::size_t count = border.points.size();
    std::vector<double> along(count + 1, 0.0);
    for (std::size_t k = 0; k < count; ++k) {
        along[k + 1] = along[k] + ((border.to[k] - border.from[k]) *
                                   volume.edgeLength(border.loop[k], border.edge[k]));
    }
    const double close = reach(volume.tolerance(), border.shortest);
    std::vector<std::size_t> at;
    for (const geom::LoopPlace& corner : corners.corners) {
        const auto nearest = std::ranges::min_element(
            border.points, {}, [&](const Vec3& p) { return (p - corner.point).squaredNorm(); });
        if ((*nearest - corner.point).norm() > close) {
            return std::nullopt;
        }
        at.push_back(static_cast<std::size_t>(nearest - border.points.begin()));
    }
    TransfinitePlan plan;
    PlannedRegion region;
    region.region = &section;
    region.element = planned.element;
    for (std::size_t c = 0; c < at.size(); ++c) {
        const std::size_t from = at[c];
        const std::size_t to = at[(c + 1) % at.size()];
        const std::size_t segments = (to + count - from) % count;
        if (segments == 0) {
            return std::nullopt;
        }
        CanonicalSide side;
        for (std::size_t k = from; k <= from + segments; ++k) {
            side.nodes.push_back(border.points[k % count]);
            side.at.push_back(along[k % count] + (k >= count ? along[count] : 0.0) - along[from]);
        }
        side.side.length = side.at.back();
        side.side.start = side.nodes.front();
        side.side.end = side.nodes.back();
        region.sides.emplace_back(plan.sides.size(), false);
        plan.sides.push_back(std::move(side));
    }
    const auto divisions = [&](std::size_t side) { return plan.sides[side].nodes.size(); };
    if (divisions(0) != divisions(2) || (at.size() == 4 && divisions(1) != divisions(3))) {
        return std::nullopt;
    }
    auto grid = regionGrid(plan, region);
    if (!grid) {
        return std::nullopt;
    }
    return sectionOf(std::move(grid->nodes), grid->elements);
}

double axisDistance(const geom::SweepShape& shape, const Vec3& p)
{
    return (p - shape.axisPoint).cross(shape.axisDirection).norm();
}

// A section node this near the axis is on it.
bool onAxis(const SweepVolume& volume, const Vec3& p)
{
    const geom::SweepShape& shape = volume.shape();
    return shape.kind == geom::SweepKind::Revolution &&
           axisDistance(shape, p) <= 2.0 * volume.tolerance();
}

// The grid of a wall: its edge by the levels, exactly the element faces that
// the item puts on it (design §5.5).
SectionMesh wallSection(const SweepVolume& volume, const PlannedItem& planned, const FaceId& wall)
{
    const std::vector<double>& at = planned.edges.at(static_cast<std::size_t>(wall.loop))
                                        .at(static_cast<std::size_t>(wall.edge));
    const std::size_t width = at.size();
    const std::size_t height = planned.levels.size();
    SectionMesh mesh;
    mesh.nodes.reserve(width * height);
    std::vector<Vec3> start;
    std::vector<bool> fixed;
    for (const double s : at) {
        start.push_back(volume.edgePoint(wall.loop, wall.edge, s));
        fixed.push_back(onAxis(volume, start.back()));
    }
    for (const double level : planned.levels) {
        for (const Vec3& p : start) {
            mesh.nodes.push_back(geom::sweepPoint(volume.shape(), p, level));
        }
    }
    const bool closedEdge = (start.front() - start.back()).norm() <= volume.tolerance();
    const bool closedTurn = volume.shape().fullTurn();
    const auto node = [&](std::size_t i, std::size_t j) {
        const std::size_t column = closedEdge && i + 1 == width ? 0 : i;
        const std::size_t row = fixed[column] || (closedTurn && j + 1 == height) ? 0 : j;
        return static_cast<std::int32_t>(column + (row * width));
    };
    for (std::size_t j = 0; j + 1 < height; ++j) {
        for (std::size_t i = 0; i + 1 < width; ++i) {
            // Around the element, each repeated node (on the axis) once.
            const Cell around{node(i, j), node(i + 1, j), node(i + 1, j + 1), node(i, j + 1)};
            Cell cell{-1, -1, -1, -1};
            std::size_t count = 0;
            for (std::size_t k = 0; k < 4; ++k) {
                if (around.at(k) != around.at((k + 1) % 4)) {
                    cell.at(count++) = around.at(k);
                }
            }
            if (count >= 3) {
                mesh.cells.push_back(cell);
            }
        }
    }
    compact(mesh);
    return mesh;
}

// The points brought from the end of the sweep back to its start.
void bringBack(const geom::SweepShape& shape, std::vector<Vec3>& points)
{
    geom::SweepShape back = shape;
    back.vector = -shape.vector;
    back.angle = -shape.angle;
    for (Vec3& p : points) {
        p = geom::sweepPoint(back, p, 1.0);
    }
}

// The elements.

// What a cell of the section becomes in a layer (design §5.6), its nodes on
// the axis first.
enum class Swept : std::uint8_t { Hexahedron, Prism, Pyramid, Tetrahedron, AxisPrism };

// The type, and the faces (as core::elementFaces) at the start, at the end
// and on the side k of the cell (from its node k to the next; -1 on the axis).
struct SweptInfo
{
    ElementType type = ElementType::Hex8;
    std::size_t nodeCount = 8;
    int start = 0;
    int end = 1;
    std::array<int, 4> side{};
};
constexpr std::array<SweptInfo, 5> kSwept = {{
    {.type = ElementType::Hex8, .nodeCount = 8, .start = 0, .end = 1, .side = {2, 3, 4, 5}},
    {.type = ElementType::Wedge6, .nodeCount = 6, .start = 0, .end = 1, .side = {2, 3, 4, -1}},
    {.type = ElementType::Pyramid5, .nodeCount = 5, .start = 4, .end = 2, .side = {1, 0, 3, -1}},
    {.type = ElementType::Tet4, .nodeCount = 4, .start = 0, .end = 1, .side = {-1, 3, 2, -1}},
    {.type = ElementType::Wedge6, .nodeCount = 6, .start = 2, .end = 4, .side = {-1, 1, 3, 0}},
}};

const SweptInfo& infoOf(Swept swept)
{
    return kSwept.at(static_cast<std::size_t>(swept));
}

struct SweptCell
{
    Cell nodes{};
    Swept swept = Swept::Hexahedron;
    std::int32_t offset = 0; // of its nodes in the connectivity of a layer
};

// A side of a cell on the border of the section.
struct BorderSide
{
    std::int32_t cell = 0;
    std::int32_t side = 0;
    int loop = 0;
    int edge = 0;
    double middle = 0.0; // the fraction of the edge
};

// An item with its section, before the common numbering. Its nodes: the ones
// on the axis, then the others level by level.
struct Built
{
    std::vector<Vec3> nodes; // of the section
    std::vector<SweptCell> cells;
    std::vector<BorderSide> border;
    std::vector<std::int32_t> borderNodes;
    std::vector<std::uint8_t> fixed; // on the axis
    std::vector<std::int32_t> slot;  // among the ones on the axis, or the others
    std::size_t fixedCount = 0;
    std::size_t ring = 0;   // the others
    std::size_t levels = 0; // with their own nodes
    std::size_t layers = 0;
    std::size_t layerNodes = 0; // the connectivity of a layer
    double shortest = std::numeric_limits<double>::infinity();
    geom::RegionMethod method = geom::RegionMethod::Free;
    std::optional<SweepLeftOut> leftOut;
    std::optional<Vec3> mismatch; // a node of the border off the plan

    [[nodiscard]] std::size_t nodeCount() const { return fixedCount + (ring * levels); }
    [[nodiscard]] std::size_t elementCount() const { return cells.size() * layers; }
    [[nodiscard]] std::size_t node(std::int32_t n, std::size_t level) const
    {
        const auto k = static_cast<std::size_t>(n);
        const auto s = static_cast<std::size_t>(slot[k]);
        // REQ-026-09: past the last level of a full turn, the first again.
        return fixed[k] != 0 ? s : fixedCount + ((level == levels ? 0 : level) * ring) + s;
    }
};

// The nodes of a cell in a layer, in the order of core with a positive
// Jacobian: the cell is counterclockwise about the motion.
std::size_t elementNodes(const Built& item, const SweptCell& cell, std::size_t layer,
                         std::array<std::size_t, 8>& out)
{
    const auto low = [&](std::size_t k) { return item.node(cell.nodes[k], layer); };
    const auto high = [&](std::size_t k) { return item.node(cell.nodes[k], layer + 1); };
    switch (cell.swept) {
    case Swept::Hexahedron:
        out = {low(0), low(1), low(2), low(3), high(0), high(1), high(2), high(3)};
        break;
    case Swept::Prism:
        out = {low(0), low(1), low(2), high(0), high(1), high(2)};
        break;
    case Swept::Pyramid:
        out = {low(1), high(1), high(2), low(2), low(0)};
        break;
    case Swept::Tetrahedron:
        out = {low(0), low(1), low(2), high(2)};
        break;
    case Swept::AxisPrism:
        out = {low(0), low(3), high(3), low(1), low(2), high(2)};
        break;
    }
    return infoOf(cell.swept).nodeCount;
}

// REQ-026-10: a quadrilateral with a single node on the axis of the item is
// cut from it into two triangles.
void splitAtAxis(const SweepVolume& volume, const std::vector<Vec3>& nodes,
                 std::vector<Cell>& cells)
{
    if (volume.shape().kind != geom::SweepKind::Revolution) {
        return;
    }
    std::vector<bool> fixed(nodes.size());
    for (std::size_t n = 0; n < nodes.size(); ++n) {
        fixed[n] = onAxis(volume, nodes[n]);
    }
    std::vector<Cell> out;
    out.reserve(cells.size());
    for (const Cell& cell : cells) {
        std::size_t count = 0;
        std::size_t at = 0;
        for (std::size_t k = 0; k < 4 && cell[3] >= 0; ++k) {
            if (fixed[static_cast<std::size_t>(cell.at(k))]) {
                ++count;
                at = k;
            }
        }
        if (count != 1) {
            out.push_back(cell);
            continue;
        }
        const auto corner = [&](std::size_t k) { return cell.at((at + k) % 4); };
        out.push_back({corner(0), corner(1), corner(2), -1});
        out.push_back({corner(0), corner(2), corner(3), -1});
    }
    cells = std::move(out);
}

// A side of a cell, from its node a to b.
struct CellSide
{
    std::int32_t a = 0;
    std::int32_t b = 0;
    std::int32_t cell = 0;
    std::int32_t side = 0;
};

// The cells of the item counterclockwise about the motion, the ones on the
// axis turned to start at it. The sides of a single cell: the border.
std::vector<CellSide> orientCells(const SweepVolume& volume, const std::vector<Cell>& cells,
                                  Built& item)
{
    const auto point = [&](std::int32_t n) -> const Vec3& {
        return item.nodes[static_cast<std::size_t>(n)];
    };
    double area = 0.0;
    for (const Cell& c : cells) {
        const Vec3& last = c[3] < 0 ? point(c[0]) : point(c[3]);
        area += (point(c[2]) - point(c[0]))
                    .cross(last - point(c[1]))
                    .dot(volume.shape().section.normal);
    }
    const bool turned = area < 0.0;
    item.fixed.resize(item.nodes.size());
    for (std::size_t n = 0; n < item.nodes.size(); ++n) {
        item.fixed[n] = onAxis(volume, item.nodes[n]) ? 1 : 0;
    }
    std::vector<CellSide> sides;
    sides.reserve(cells.size() * 4);
    item.cells.reserve(cells.size());
    for (Cell cell : cells) {
        const int count = sidesOf(cell);
        if (turned) {
            std::reverse(cell.begin(), cell.begin() + count);
        }
        const auto onIt = [&](int k) {
            const std::int32_t n = cell.at(static_cast<std::size_t>(k % count));
            return item.fixed[static_cast<std::size_t>(n)] != 0;
        };
        int fixedCount = 0;
        int first = 0;
        for (int k = 0; k < count; ++k) {
            if (onIt(k)) {
                ++fixedCount;
                first = onIt(k + count - 1) ? first : k;
            }
        }
        std::rotate(cell.begin(), cell.begin() + first, cell.begin() + count);
        SweptCell swept{.nodes = cell,
                        .swept = count == 4 ? Swept::Hexahedron : Swept::Prism,
                        .offset = static_cast<std::int32_t>(item.layerNodes)};
        if (count == 4 && fixedCount == 2) {
            swept.swept = Swept::AxisPrism;
        } else if (count == 3 && fixedCount == 1) {
            swept.swept = Swept::Pyramid;
        } else if (count == 3 && fixedCount == 2) {
            swept.swept = Swept::Tetrahedron;
        } else if (fixedCount != 0) {
            item.leftOut = SweepLeftOut::Inverted; // flat on the axis
            return {};
        }
        item.layerNodes += infoOf(swept.swept).nodeCount;
        for (int k = 0; k < count; ++k) {
            const std::int32_t a = cell.at(static_cast<std::size_t>(k));
            const std::int32_t b = cell.at(static_cast<std::size_t>((k + 1) % count));
            item.shortest = std::min(item.shortest, (point(b) - point(a)).norm());
            sides.push_back(
                {.a = a, .b = b, .cell = static_cast<std::int32_t>(item.cells.size()), .side = k});
        }
        item.cells.push_back(swept);
    }
    const auto ends = [](const CellSide& s) {
        return std::pair{std::min(s.a, s.b), std::max(s.a, s.b)};
    };
    std::ranges::sort(sides, [&](const CellSide& x, const CellSide& y) {
        return std::pair{ends(x), x.cell} < std::pair{ends(y), y.cell};
    });
    std::vector<CellSide> outer;
    for (std::size_t k = 0; k < sides.size();) {
        std::size_t to = k + 1;
        while (to < sides.size() && ends(sides[to]) == ends(sides[k])) {
            ++to;
        }
        if (to == k + 1) {
            outer.push_back(sides[k]);
        }
        k = to;
    }
    return outer;
}

// REQ-026-07: each node of the border is one of the planned ones, all of them
// taken, and goes exactly there. The sides get their places on the section.
void placeBorder(const SweepVolume& volume, const PlannedBorder& border,
                 const std::vector<CellSide>& outer, Built& item)
{
    std::vector<std::int32_t> plannedOf(item.nodes.size(), -1);
    std::vector<Keyed> found;
    for (const CellSide& side : outer) {
        for (const std::int32_t n : {side.a, side.b}) {
            const auto k = static_cast<std::size_t>(n);
            if (plannedOf[k] == -1) {
                plannedOf[k] = -2;
                item.borderNodes.push_back(n);
                found.push_back(keyed(n, item.nodes[k]));
            }
        }
    }
    std::vector<Keyed> wanted;
    wanted.reserve(border.points.size());
    for (std::size_t k = 0; k < border.points.size(); ++k) {
        wanted.push_back(keyed(static_cast<std::int32_t>(k), border.points[k]));
    }
    sortKeyed(found);
    sortKeyed(wanted);
    std::vector<std::int32_t> nodeOf(border.points.size(), -1);
    closePairs(found, wanted, reach(volume.tolerance(), std::min(border.shortest, item.shortest)),
               [&](std::int32_t n, std::int32_t k) {
                   plannedOf[static_cast<std::size_t>(n)] = k;
                   nodeOf[static_cast<std::size_t>(k)] = n;
               });
    for (const std::int32_t n : item.borderNodes) {
        const std::int32_t k = plannedOf[static_cast<std::size_t>(n)];
        if (k < 0 || nodeOf[static_cast<std::size_t>(k)] != n) {
            item.mismatch = item.nodes[static_cast<std::size_t>(n)];
            return;
        }
    }
    for (std::size_t k = 0; k < border.points.size(); ++k) {
        if (nodeOf[k] < 0) {
            item.mismatch = border.points[k];
            return;
        }
        item.nodes[static_cast<std::size_t>(nodeOf[k])] = border.points[k];
    }
    item.border.reserve(outer.size());
    for (const CellSide& side : outer) {
        const std::int32_t a = plannedOf[static_cast<std::size_t>(side.a)];
        const std::int32_t b = plannedOf[static_cast<std::size_t>(side.b)];
        const bool along = border.next[static_cast<std::size_t>(a)] == b;
        if (!along && border.next[static_cast<std::size_t>(b)] != a) {
            item.mismatch = border.points[static_cast<std::size_t>(a)];
            return;
        }
        const auto at = static_cast<std::size_t>(along ? a : b);
        item.border.push_back({.cell = side.cell,
                               .side = side.side,
                               .loop = border.loop[at],
                               .edge = border.edge[at],
                               .middle = 0.5 * (border.from[at] + border.to[at])});
    }
}

void buildItem(const SweepVolume& volume, const PlannedItem& planned, const PlannedBorder& border,
               const std::vector<Cell>& cells, Built& item)
{
    const std::vector<CellSide> outer = orientCells(volume, cells, item);
    if (item.leftOut) {
        return;
    }
    placeBorder(volume, border, outer, item);
    // The numbers of the nodes, and the shortest edge along the motion.
    const geom::SweepShape& shape = volume.shape();
    const bool turns = shape.kind == geom::SweepKind::Revolution;
    item.slot.resize(item.nodes.size());
    double radius = std::numeric_limits<double>::infinity();
    for (std::size_t n = 0; n < item.nodes.size(); ++n) {
        std::size_t& count = item.fixed[n] != 0 ? item.fixedCount : item.ring;
        item.slot[n] = static_cast<std::int32_t>(count++);
        if (turns && item.fixed[n] == 0) {
            radius = std::min(radius, axisDistance(shape, item.nodes[n]));
        }
    }
    item.layers = planned.levels.size() - 1;
    item.levels = shape.fullTurn() ? item.layers : item.layers + 1;
    for (std::size_t j = 0; j < item.layers; ++j) {
        const double step = planned.levels[j + 1] - planned.levels[j];
        item.shortest = std::min(item.shortest,
                                 turns ? 2.0 * radius * std::abs(std::sin(step * shape.angle / 2))
                                       : step * shape.vector.norm());
    }
}

// Every section, the sources of the caps first (design §5.5), then the items.
std::vector<Built> buildItems(std::span<const SweepItem> items, const SweepPlan& plan,
                              const SweepOptions& options, const MeshProgress& progress)
{
    const std::size_t count = items.size();
    std::vector<Built> built(count);
    std::vector<PlannedBorder> borders(count);
    std::vector<std::vector<Cell>> cells(count); // of the ones that are not a Cap
    std::vector<std::size_t> root(count);
    std::vector<double> size(count);
    std::vector<std::vector<std::size_t>> rounds(1); // by the steps from the root
    std::vector<std::size_t> round(count, 0);
    for (const std::size_t i : plan.order) {
        const PlannedItem& planned = plan.items[i];
        const bool cap = planned.section == PlannedItem::Section::Cap;
        root[i] = cap ? root[planned.source] : i;
        size[i] = items[i].size;
        size[root[i]] = std::min(size[root[i]], size[i]);
        round[i] = cap ? round[planned.source] + 1 : 0;
        rounds.resize(std::max(rounds.size(), round[i] + 1));
        rounds[round[i]].push_back(i);
    }
    const auto makeSection = [&](std::size_t i) {
        const PlannedItem& planned = plan.items[i];
        const SweepVolume& volume = plan.volumes[i];
        Built& item = built[i];
        borders[i] = plannedBorder(volume, planned);
        std::optional<SectionMesh> mesh;
        switch (planned.section) {
        case PlannedItem::Section::Cap: {
            const Built& source = built[planned.source];
            item.leftOut = source.leftOut;
            item.method = source.method;
            item.nodes = source.nodes;
            if (planned.sourceFace.kind == FaceId::Kind::End) {
                for (Vec3& p : item.nodes) {
                    p = geom::sweepPoint(plan.volumes[planned.source].shape(), p, 1.0);
                }
            }
            break;
        }
        case PlannedItem::Section::Wall:
            mesh = wallSection(plan.volumes[planned.source], plan.items[planned.source],
                               planned.sourceFace);
            item.method = geom::RegionMethod::Structured;
            break;
        case PlannedItem::Section::Own:
            if (volume.shape().section.mesh.method == geom::RegionMethod::Structured) {
                mesh = structuredSection(volume, planned, borders[i]);
                item.method = geom::RegionMethod::Structured;
            }
            if (!mesh) {
                mesh = freeSection(volume, planned, borders[i], size[i], progress.stop);
                item.method = geom::RegionMethod::Free;
            }
            break;
        }
        if (planned.section != PlannedItem::Section::Cap) {
            if (!mesh) {
                item.leftOut = SweepLeftOut::SectionFailed;
                return;
            }
            item.nodes = std::move(mesh->nodes);
            cells[i] = std::move(mesh->cells);
        }
        if (planned.ownEnd && planned.section != PlannedItem::Section::Own) {
            bringBack(volume.shape(), item.nodes);
        }
    };
    for (const auto& now : rounds) {
        parallelFor(now.size(), options.threads, progress.stop,
                    [&](std::size_t k) { makeSection(now[k]); });
    }
    if (stopped(progress)) {
        return built;
    }
    // The cells of a class are cut where any of its members needs it.
    for (const std::size_t i : plan.order) {
        if (!built[i].leftOut) {
            splitAtAxis(plan.volumes[i], built[i].nodes, cells[root[i]]);
        }
    }
    parallelFor(count, options.threads, progress.stop, [&](std::size_t i) {
        if (!built[i].leftOut) {
            buildItem(plan.volumes[i], plan.items[i], borders[i], cells[root[i]], built[i]);
        }
    });
    return built;
}

// The layers.

// A part of a layer (or level) of an item.
struct Unit
{
    std::size_t item = 0;
    std::size_t layer = 0;
    std::size_t from = 0; // of its cells (or section nodes)
    std::size_t to = 0;
};

template <typename CountOf, typename LayersOf>
std::vector<Unit> unitsOf(const std::vector<Built>& built, const CountOf& countOf,
                          const LayersOf& layersOf)
{
    std::vector<Unit> units;
    for (std::size_t i = 0; i < built.size(); ++i) {
        if (built[i].leftOut) {
            continue;
        }
        const std::size_t count = countOf(built[i]);
        for (std::size_t layer = 0; layer < layersOf(built[i]); ++layer) {
            for (std::size_t from = 0; from < count; from += kUnit) {
                units.push_back(
                    {.item = i, .layer = layer, .from = from, .to = std::min(count, from + kUnit)});
            }
        }
    }
    return units;
}

std::vector<Unit> elementUnits(const std::vector<Built>& built)
{
    return unitsOf(
        built, [](const Built& item) { return item.cells.size(); },
        [](const Built& item) { return item.layers; });
}

// REQ-026-07, 09: every node at the exact image of the section, the ones of
// item i from start[i] on.
std::vector<Vec3> positionsOf(const std::vector<Built>& built,
                              const std::vector<std::size_t>& start, const SweepPlan& plan,
                              const SweepOptions& options, const std::stop_token& stop)
{
    std::vector<Vec3> points(start.back());
    const std::vector<Unit> units = unitsOf(
        built, [](const Built& item) { return item.nodes.size(); },
        [](const Built& item) { return item.levels; });
    parallelFor(units.size(), options.threads, stop, [&](std::size_t u) {
        const Unit& unit = units[u];
        const Built& item = built[unit.item];
        const geom::SweepShape& shape = plan.volumes[unit.item].shape();
        const double level = plan.items[unit.item].levels[unit.layer];
        for (std::size_t n = unit.from; n < unit.to; ++n) {
            if (item.fixed[n] != 0 && unit.layer != 0) {
                continue; // on the axis: once
            }
            points[start[unit.item] + item.node(static_cast<std::int32_t>(n), unit.layer)] =
                geom::sweepPoint(shape, item.nodes[n], level);
        }
    });
    return points;
}

// REQ-026-11: the least scaled Jacobian of each item.
std::vector<double> qualitiesOf(const std::vector<Built>& built,
                                const std::vector<std::size_t>& start,
                                const std::vector<Vec3>& points, const SweepOptions& options,
                                const MeshProgress& progress)
{
    const std::vector<Unit> units = elementUnits(built);
    std::vector<double> least(units.size(), 1.0);
    std::vector<std::size_t> left(built.size(), 0);
    for (const Unit& unit : units) {
        ++left[unit.item];
    }
    std::mutex reporting;
    std::size_t finished = 0;
    std::size_t reported = 0;
    auto done = static_cast<std::size_t>(
        std::ranges::count_if(built, [](const Built& item) { return item.leftOut.has_value(); }));
    parallelFor(units.size(), options.threads, progress.stop, [&](std::size_t u) {
        const Unit& unit = units[u];
        const Built& item = built[unit.item];
        std::array<std::size_t, 8> nodes{};
        std::array<detail::QVec3, 8> corners{};
        double worst = 1.0;
        for (std::size_t c = unit.from; c < unit.to; ++c) {
            const std::size_t count = elementNodes(item, item.cells[c], unit.layer, nodes);
            for (std::size_t k = 0; k < count; ++k) {
                corners.at(k) = points[start[unit.item] + nodes.at(k)];
            }
            const auto family = core::elementTypeInfo(infoOf(item.cells[c].swept).type).family;
            const double q = detail::cornerQuality(family, std::span(corners).first(count), nullptr)
                                 .scaledJacobian;
            worst = q >= worst ? worst : q; // a NaN stays
        }
        least[u] = worst;
        const std::scoped_lock lock(reporting);
        ++finished;
        if (--left[unit.item] == 0) {
            stage(progress, ++done, built.size());
        }
        if (const std::size_t percent = 50 * finished / units.size(); percent > reported) {
            reported = percent;
            report(progress, 0.3 + (0.01 * static_cast<double>(percent)));
        }
    });
    std::vector<double> quality(built.size(), 1.0);
    for (std::size_t u = 0; u < units.size(); ++u) {
        double& q = quality[units[u].item];
        q = least[u] >= q ? q : least[u];
    }
    return quality;
}

// The numbering.

// The nodes of an item on its surface (and, in a full turn, on its axis): the
// only ones that another item can have.
std::vector<Keyed> surfaceNodes(const Built& item, std::size_t start,
                                const std::vector<Vec3>& points)
{
    std::vector<Keyed> out;
    const auto add = [&](std::int32_t n, std::size_t level) {
        if (level == 0 || item.fixed[static_cast<std::size_t>(n)] == 0) {
            const std::size_t k = start + item.node(n, level);
            out.push_back(keyed(static_cast<std::int32_t>(k), points[k]));
        }
    };
    const bool caps = item.levels > item.layers;
    for (std::size_t level = 0; level < item.levels; ++level) {
        if (caps && (level == 0 || level == item.layers)) {
            for (std::size_t n = 0; n < item.nodes.size(); ++n) {
                add(static_cast<std::int32_t>(n), level);
            }
        } else {
            for (const std::int32_t n : item.borderNodes) {
                add(n, level);
            }
        }
    }
    sortKeyed(out);
    return out;
}

using Neighbours = std::vector<std::pair<std::size_t, std::size_t>>;

// The nodes that are one, joined to the first (design §5.7). Only pairs of
// two items whose boxes touch are compared: a node never meets another of its
// own item, and items that touch along a line or at a point are tied there.
detail::Merge joinedNodes(const std::vector<Built>& built, const std::vector<std::size_t>& start,
                          const std::vector<Vec3>& points, const SweepPlan& plan,
                          const Neighbours& neighbours, const SweepOptions& options,
                          const std::stop_token& stop)
{
    std::vector<std::vector<Keyed>> surface(neighbours.empty() ? 0 : built.size());
    parallelFor(surface.size(), options.threads, stop, [&](std::size_t i) {
        if (!built[i].leftOut) {
            surface[i] = surfaceNodes(built[i], start[i], points);
        }
    });
    std::vector<std::vector<std::pair<std::int32_t, std::int32_t>>> same(neighbours.size());
    parallelFor(neighbours.size(), options.threads, stop, [&](std::size_t p) {
        const auto [i, j] = neighbours[p];
        const double close =
            reach(options.tolerance, std::min(built[i].shortest, built[j].shortest));
        const auto within = [&](std::size_t of, std::size_t other) {
            const geom::Box box = geom::grown(plan.volumes[other].box(), close);
            std::vector<Keyed> out;
            std::ranges::copy_if(surface[of], std::back_inserter(out), [&](const Keyed& k) {
                return (k.point.array() >= box.min.array()).all() &&
                       (k.point.array() <= box.max.array()).all();
            });
            return out;
        };
        closePairs(within(i, j), within(j, i), close,
                   [&](std::int32_t a, std::int32_t b) { same[p].emplace_back(a, b); });
    });
    detail::Merge merge(points.size());
    for (const auto& pairs : same) {
        for (const auto& [a, b] : pairs) {
            merge.join(a, b);
        }
    }
    return merge;
}

// The node of the mesh of each node of the items; mesh.nodes. The first item
// with a node gives its place.
std::vector<std::int32_t> numberNodes(const std::vector<Built>& built,
                                      const std::vector<std::size_t>& start,
                                      const std::vector<Vec3>& points, detail::Merge& merge,
                                      SweepMesh& mesh)
{
    mesh.nodes.reserve(points.size());
    std::vector<std::int32_t> globalOf(points.size(), -1);
    std::vector<std::size_t> lastItem(points.size(), kNone);
    for (std::size_t i = 0; i < built.size(); ++i) {
        if (built[i].leftOut) {
            continue;
        }
        for (std::size_t n = start[i]; n < start[i + 1]; ++n) {
            const auto root = static_cast<std::size_t>(merge.root(static_cast<std::int32_t>(n)));
            // Two nodes of one item can only meet through a chain of others:
            // the second stays apart, so that no element repeats a node.
            if (root != n && lastItem[root] != i) {
                globalOf[n] = globalOf[root];
            } else {
                globalOf[n] = static_cast<std::int32_t>(mesh.nodes.size());
                mesh.nodes.push_back(points[n]);
            }
            lastItem[root] = i;
        }
    }
    return globalOf;
}

// visit(cell, layer, local face) for each element face of the item on `face`.
template <typename Visit>
void visitFaces(const Built& item, const FaceId& face, const Visit& visit)
{
    if (face.kind != FaceId::Kind::Wall) {
        const bool start = face.kind == FaceId::Kind::Start;
        for (std::size_t c = 0; c < item.cells.size(); ++c) {
            const SweptInfo& info = infoOf(item.cells[c].swept);
            visit(c, start ? 0 : item.layers - 1, start ? info.start : info.end);
        }
        return;
    }
    for (const BorderSide& side : item.border) {
        if (side.loop != face.loop || side.edge != face.edge) {
            continue;
        }
        const auto c = static_cast<std::size_t>(side.cell);
        const int local = infoOf(item.cells[c].swept).side.at(static_cast<std::size_t>(side.side));
        for (std::size_t layer = 0; layer < item.layers && local >= 0; ++layer) {
            visit(c, layer, local);
        }
    }
}

using FaceNodes = std::array<std::int32_t, 4>; // sorted; a triangle starts with -1

std::vector<FaceNodes> facesOf(const Built& item, const FaceId& face, std::size_t start,
                               const std::vector<std::int32_t>& globalOf)
{
    std::vector<FaceNodes> out;
    visitFaces(item, face, [&](std::size_t c, std::size_t layer, int local) {
        std::array<std::size_t, 8> nodes{};
        static_cast<void>(elementNodes(item, item.cells[c], layer, nodes));
        const auto family = core::elementTypeInfo(infoOf(item.cells[c].swept).type).family;
        const core::LocalFace& of = core::elementFaces(family)[static_cast<std::size_t>(local)];
        FaceNodes key{-1, -1, -1, -1};
        for (std::size_t k = 0; k < of.vertexCount; ++k) {
            key.at(k) = globalOf[start + nodes.at(of.vertices.at(k))];
        }
        std::ranges::sort(key);
        out.push_back(key);
    });
    std::ranges::sort(out);
    return out;
}

// REQ-026-13: a node of the common face that only one of the two has, or a
// node of an element face that only one has; none when they agree.
std::optional<std::int32_t> disagreement(const std::vector<FaceNodes>& a,
                                         const std::vector<FaceNodes>& b)
{
    if (a == b) {
        return std::nullopt;
    }
    const auto nodesOf = [](const std::vector<FaceNodes>& faces) {
        std::vector<std::int32_t> nodes;
        for (const FaceNodes& face : faces) {
            std::ranges::copy_if(face, std::back_inserter(nodes),
                                 [](std::int32_t n) { return n >= 0; });
        }
        std::ranges::sort(nodes);
        const auto repeated = std::ranges::unique(nodes);
        nodes.erase(repeated.begin(), repeated.end());
        return nodes;
    };
    std::vector<std::int32_t> odd;
    std::ranges::set_symmetric_difference(nodesOf(a), nodesOf(b), std::back_inserter(odd));
    if (!odd.empty()) {
        return odd.front();
    }
    std::vector<FaceNodes> faces;
    std::ranges::set_symmetric_difference(a, b, std::back_inserter(faces));
    return faces.front().back();
}

// The Modes conflicts, each pair once, in the order of the items.
class ModeConflicts
{
public:
    explicit ModeConflicts(std::span<const SweepItem> items)
        : m_items(items)
    {}
    void add(std::size_t a, std::size_t b, const Vec3& at)
    {
        m_found.try_emplace({std::min(a, b), std::max(a, b)}, at);
    }
    [[nodiscard]] bool empty() const { return m_found.empty(); }
    [[nodiscard]] SweepError error() const
    {
        SweepError error;
        for (const auto& [pair, at] : m_found) {
            error.conflicts.push_back({.kind = SweepConflict::Kind::Modes,
                                       .first = m_items[pair.first].id,
                                       .second = m_items[pair.second].id,
                                       .at = at});
        }
        return error;
    }

private:
    std::span<const SweepItem> m_items;
    std::map<std::pair<std::size_t, std::size_t>, Vec3> m_found;
};

// The element faces on each face of the item, whose elements start at `first`.
std::vector<SweepFace> itemFaces(const Built& item, const SweepVolume& volume,
                                 const PlannedItem& planned, std::size_t index, std::size_t first)
{
    std::map<int, SweepFace> byFace;
    const geom::SweepShape& shape = volume.shape();
    std::vector<int> faceOf(item.layers, -1); // per layer
    for (const FaceId& id : volume.faces()) {
        if (id.kind == FaceId::Kind::Wall) {
            // The levels are cut where a part ends: a layer is in one part.
            const auto& wall = shape.walls.at(static_cast<std::size_t>(id.loop))
                                   .at(static_cast<std::size_t>(id.edge));
            for (std::size_t j = 0; j < item.layers; ++j) {
                const double middle = 0.5 * (planned.levels[j] + planned.levels[j + 1]);
                const auto part = std::ranges::find_if(
                    wall.parts, [&](const auto& p) { return p.from <= middle && middle <= p.to; });
                faceOf[j] = part == wall.parts.end() ? -1 : part->face;
            }
        } else {
            std::ranges::fill(faceOf,
                              id.kind == FaceId::Kind::Start ? shape.startFace : shape.endFace);
        }
        visitFaces(item, id, [&](std::size_t c, std::size_t layer, int local) {
            if (faceOf[layer] >= 0) {
                byFace[faceOf[layer]].elements.emplace_back(
                    static_cast<std::int32_t>(first + (layer * item.cells.size()) + c),
                    static_cast<std::uint8_t>(local));
            }
        });
    }
    std::vector<SweepFace> out;
    for (auto& [face, list] : byFace) {
        std::ranges::sort(list.elements);
        out.push_back({.item = index, .face = face, .elements = std::move(list.elements)});
    }
    return out;
}

Vec3 cellCentre(const Built& item, const SweptCell& cell)
{
    Vec3 sum = Vec3::Zero();
    for (const std::int32_t n : cell.nodes) {
        if (n >= 0) {
            sum += item.nodes[static_cast<std::size_t>(n)];
        }
    }
    return sum / sidesOf(cell.nodes);
}

// Design §5.7: the exact point at the middle of each element face of `face`.
template <typename Visit>
void visitMiddles(const Built& item, const SweepVolume& volume, const PlannedItem& planned,
                  const FaceId& face, const Visit& visit)
{
    const geom::SweepShape& shape = volume.shape();
    if (face.kind != FaceId::Kind::Wall) {
        const double level = face.kind == FaceId::Kind::Start ? 0.0 : 1.0;
        for (const SweptCell& cell : item.cells) {
            visit(geom::sweepPoint(shape, cellCentre(item, cell), level));
        }
        return;
    }
    for (const BorderSide& side : item.border) {
        if (side.loop != face.loop || side.edge != face.edge) {
            continue;
        }
        const Vec3 middle = volume.edgePoint(side.loop, side.edge, side.middle);
        for (std::size_t j = 0; j < item.layers; ++j) {
            visit(
                geom::sweepPoint(shape, middle, 0.5 * (planned.levels[j] + planned.levels[j + 1])));
        }
    }
}

// REQ-026-15: the overlaps and partial contacts of the items meshed, by the
// element faces that are not on a face of `shared` (per item). Only the
// middles in the box of a neighbour can touch it.
std::vector<SweepConflict> conflictsOf(std::span<const SweepItem> items,
                                       const std::vector<Built>& built, const SweepPlan& plan,
                                       const Neighbours& neighbours,
                                       const std::vector<std::vector<FaceId>>& shared,
                                       const SweepOptions& options, const std::stop_token& stop)
{
    std::vector<std::vector<std::size_t>> near(items.size());
    for (const auto& [i, j] : neighbours) {
        near[i].push_back(j);
        near[j].push_back(i);
    }
    std::vector<std::size_t> kept;
    for (std::size_t i = 0; i < items.size(); ++i) {
        if (!built[i].leftOut) {
            kept.push_back(i);
        }
    }
    std::vector<std::vector<detail::SurfaceProbe>> probesOf(kept.size());
    std::vector<Vec3> inside(kept.size());
    parallelFor(kept.size(), options.threads, stop, [&](std::size_t k) {
        const std::size_t i = kept[k];
        const Built& item = built[i];
        const SweepVolume& volume = plan.volumes[i];
        const PlannedItem& planned = plan.items[i];
        inside[k] = geom::sweepPoint(volume.shape(), cellCentre(item, item.cells.front()),
                                     0.5 * (planned.levels[0] + planned.levels[1]));
        for (const FaceId& face : volume.faces()) {
            if (std::ranges::find(shared[i], face) != shared[i].end()) {
                continue;
            }
            visitMiddles(item, volume, planned, face, [&](const Vec3& p) {
                if (std::ranges::any_of(near[i], [&](std::size_t other) {
                        return geom::overlaps({.min = p, .max = p}, plan.volumes[other].box());
                    })) {
                    probesOf[k].push_back({.point = p, .item = k});
                }
            });
        }
    });
    std::vector<SweepVolume> volumes;
    std::vector<geom::EntityId> ids;
    std::vector<detail::SurfaceProbe> probes;
    for (std::size_t k = 0; k < kept.size(); ++k) {
        volumes.push_back(plan.volumes[kept[k]]);
        ids.push_back(items[kept[k]].id);
        probes.insert(probes.end(), probesOf[k].begin(), probesOf[k].end());
    }
    return detail::checkSweeps(volumes, ids, probes, inside, options.threads, stop);
}

// The elements, layer by layer, each written in its place, and the faces.
void writeElements(const std::vector<Built>& built, const std::vector<std::size_t>& start,
                   const std::vector<std::int32_t>& globalOf, const SweepPlan& plan,
                   const SweepOptions& options, const std::stop_token& stop, SweepMesh& mesh)
{
    const std::size_t count = built.size();
    std::vector<std::size_t> firstNode(count + 1, 0); // into the connectivity
    mesh.firstElement.assign(count + 1, 0);
    for (std::size_t i = 0; i < count; ++i) {
        const bool out = built[i].leftOut.has_value();
        firstNode[i + 1] = firstNode[i] + (out ? 0 : built[i].layerNodes * built[i].layers);
        mesh.firstElement[i + 1] =
            mesh.firstElement[i] + static_cast<std::int32_t>(out ? 0 : built[i].elementCount());
    }
    const auto total = static_cast<std::size_t>(mesh.firstElement.back());
    mesh.types.resize(total);
    mesh.offsets.assign(total + 1, 0);
    mesh.offsets.back() = firstNode.back();
    mesh.connectivity.resize(firstNode.back());
    const std::vector<Unit> units = elementUnits(built);
    parallelFor(units.size(), options.threads, stop, [&](std::size_t u) {
        const Unit& unit = units[u];
        const Built& item = built[unit.item];
        std::array<std::size_t, 8> nodes{};
        for (std::size_t c = unit.from; c < unit.to; ++c) {
            const SweptCell& cell = item.cells[c];
            const std::size_t element = static_cast<std::size_t>(mesh.firstElement[unit.item]) +
                                        (unit.layer * item.cells.size()) + c;
            const std::size_t offset = firstNode[unit.item] + (unit.layer * item.layerNodes) +
                                       static_cast<std::size_t>(cell.offset);
            mesh.types[element] = infoOf(cell.swept).type;
            mesh.offsets[element] = offset;
            const std::size_t used = elementNodes(item, cell, unit.layer, nodes);
            for (std::size_t k = 0; k < used; ++k) {
                mesh.connectivity[offset + k] = globalOf[start[unit.item] + nodes.at(k)];
            }
        }
    });
    std::vector<std::vector<SweepFace>> faces(count);
    parallelFor(count, options.threads, stop, [&](std::size_t i) {
        if (!built[i].leftOut) {
            faces[i] = itemFaces(built[i], plan.volumes[i], plan.items[i], i,
                                 static_cast<std::size_t>(mesh.firstElement[i]));
        }
    });
    for (auto& list : faces) {
        std::ranges::move(list, std::back_inserter(mesh.faces));
    }
}

tl::unexpected<SweepError> cancelled()
{
    return tl::unexpected(SweepError{.cancelled = true, .conflicts = {}});
}

} // namespace

SweepLeftOut leftOutOf(geom::SweepRefusal refusal) noexcept
{
    return static_cast<SweepLeftOut>(refusal);
}

tl::expected<SweepMesh, SweepError> detail::meshPlan(std::span<const SweepItem> items,
                                                     const SweepPlan& plan,
                                                     const SweepOptions& options,
                                                     const MeshProgress& progress)
{
    const std::size_t count = items.size();
    if (plan.items.size() != count || plan.volumes.size() != count || plan.order.size() != count) {
        throw std::invalid_argument("meshPlan: not the plan of the items");
    }
    const std::stop_token& stop = progress.stop;
    std::vector<Built> built = buildItems(items, plan, options, progress);
    if (stopped(progress)) {
        return cancelled();
    }
    report(progress, 0.3);
    ModeConflicts conflicts(items);
    for (std::size_t i = 0; i < count; ++i) {
        const auto& mismatch = built[i].mismatch;
        if (!mismatch) {
            continue;
        }
        if (plan.items[i].section == PlannedItem::Section::Own) {
            built[i].leftOut = SweepLeftOut::SectionFailed;
        } else {
            conflicts.add(plan.items[i].source, i, *mismatch);
        }
    }
    if (!conflicts.empty()) {
        return tl::unexpected(conflicts.error());
    }

    // Where the nodes of each item start. A mesh past the 32 bit numbers of
    // core::Mesh cannot be: the items that do not fit stay out.
    constexpr auto kMost = static_cast<std::size_t>(std::numeric_limits<std::int32_t>::max());
    std::vector<std::size_t> start(count + 1, 0);
    std::size_t elementCount = 0;
    for (std::size_t i = 0; i < count; ++i) {
        start[i + 1] = start[i];
        if (built[i].leftOut) {
            continue;
        }
        if (start[i] + built[i].nodeCount() > kMost ||
            elementCount + built[i].elementCount() > kMost) {
            built[i].leftOut = SweepLeftOut::Failed;
            continue;
        }
        start[i + 1] += built[i].nodeCount();
        elementCount += built[i].elementCount();
    }
    const std::vector<Vec3> points = positionsOf(built, start, plan, options, stop);
    if (stopped(progress)) {
        return cancelled();
    }
    const std::vector<double> quality = qualitiesOf(built, start, points, options, progress);
    if (stopped(progress)) {
        return cancelled();
    }
    for (std::size_t i = 0; i < count; ++i) {
        if (!built[i].leftOut && !(quality[i] > kMinJacobian)) { // nor a NaN
            built[i].leftOut = SweepLeftOut::Inverted;
        }
    }

    // One numbering for all.
    Neighbours neighbours;
    if (count > 1) {
        std::vector<geom::Box> boxes;
        boxes.reserve(count);
        for (std::size_t i = 0; i < count; ++i) {
            boxes.push_back(
                geom::grown(plan.volumes[i].box(),
                            built[i].leftOut ? 0.0 : reach(options.tolerance, built[i].shortest)));
        }
        for (const auto& [i, j] : geom::BoxTree(boxes).pairs(options.threads)) {
            const auto a = static_cast<std::size_t>(i);
            const auto b = static_cast<std::size_t>(j);
            if (!built[a].leftOut && !built[b].leftOut) {
                neighbours.emplace_back(a, b);
            }
        }
    }
    detail::Merge merge = joinedNodes(built, start, points, plan, neighbours, options, stop);
    if (stopped(progress)) {
        return cancelled();
    }
    SweepMesh mesh;
    const std::vector<std::int32_t> globalOf = numberNodes(built, start, points, merge, mesh);
    report(progress, 0.85);

    // REQ-026-13: the faces in contact agree, node by node and face by face.
    const auto both = [&](const SweepContact& contact) {
        return !built[contact.first].leftOut && !built[contact.second].leftOut;
    };
    std::vector<std::optional<std::int32_t>> odd(plan.contacts.size());
    parallelFor(plan.contacts.size(), options.threads, stop, [&](std::size_t c) {
        const SweepContact& contact = plan.contacts[c];
        if (both(contact)) {
            odd[c] = disagreement(
                facesOf(built[contact.first], contact.firstFace, start[contact.first], globalOf),
                facesOf(built[contact.second], contact.secondFace, start[contact.second],
                        globalOf));
        }
    });
    if (stopped(progress)) {
        return cancelled();
    }
    std::vector<std::vector<FaceId>> shared(count);
    for (std::size_t c = 0; c < plan.contacts.size(); ++c) {
        const SweepContact& contact = plan.contacts[c];
        if (!both(contact)) {
            continue;
        }
        shared[contact.first].push_back(contact.firstFace);
        shared[contact.second].push_back(contact.secondFace);
        if (const auto& node = odd[c]) {
            conflicts.add(contact.first, contact.second,
                          mesh.nodes[static_cast<std::size_t>(*node)]);
        }
    }
    if (!conflicts.empty()) {
        return tl::unexpected(conflicts.error());
    }
    if (!neighbours.empty()) {
        std::vector<SweepConflict> found =
            conflictsOf(items, built, plan, neighbours, shared, options, stop);
        if (stopped(progress)) {
            return cancelled();
        }
        if (!found.empty()) {
            return tl::unexpected(SweepError{.cancelled = false, .conflicts = std::move(found)});
        }
    }
    report(progress, 0.95);

    writeElements(built, start, globalOf, plan, options, stop, mesh);
    if (stopped(progress)) {
        return cancelled();
    }
    for (std::size_t i = 0; i < count; ++i) {
        const Built& item = built[i];
        if (item.leftOut) {
            mesh.leftOut.emplace_back(items[i].id, *item.leftOut);
            continue;
        }
        SweepSummary summary{.id = items[i].id,
                             .kind = plan.volumes[i].shape().kind,
                             .mode = plan.items[i].mode,
                             .layers = static_cast<int>(item.layers),
                             .section = item.method,
                             .propagated = plan.items[i].propagated,
                             .elementsByType = {},
                             .minQuality = quality[i]};
        for (const SweptCell& cell : item.cells) {
            summary.elementsByType.at(static_cast<std::size_t>(infoOf(cell.swept).type)) +=
                static_cast<int>(item.layers);
        }
        mesh.summaries.push_back(summary);
    }
    report(progress, 1.0);
    return mesh;
}

tl::expected<SweepMesh, SweepError> meshSweeps(std::span<const SweepItem> items,
                                               const SweepOptions& options,
                                               const MeshProgress& progress)
{
    if (stopped(progress)) {
        return cancelled();
    }
    if (items.empty()) {
        return SweepMesh{};
    }
    stage(progress, 0, items.size());
    report(progress, 0.0);
    const auto plan = detail::planSweeps(items, options, progress.stop);
    if (!plan) {
        return tl::unexpected(plan.error());
    }
    if (stopped(progress)) {
        return cancelled();
    }
    report(progress, 0.1);
    return detail::meshPlan(items, *plan, options, progress);
}

} // namespace fem::mesher
