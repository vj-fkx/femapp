#include <fem/geom/box_tree.hpp>
#include <fem/geom/curve.hpp>
#include <fem/geom/curve_algorithms.hpp>
#include <fem/mesher/transfinite_mesher.hpp>

#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <memory>
#include <numbers>
#include <numeric>
#include <optional>
#include <stdexcept>
#include <utility>
#include <variant>
#include <vector>

namespace fem::mesher {

namespace {

using geom::EntityId;
using geom::RegionCorners;
using geom::RegionSide;
using geom::Vec3;

// REQ-009-06 (REQ-021-06): the divisions of a length for a target size.
[[nodiscard]] int divisionsFor(double length, const std::optional<double>& size)
{
    if (!size || !(*size > 0.0) || !std::isfinite(*size)) {
        return 1;
    }
    const double n = std::ceil((length / *size) - 1e-9);
    if (!(n >= 1.0)) {
        return 1;
    }
    if (n > static_cast<double>(std::numeric_limits<int>::max()) / 4.0) {
        throw std::invalid_argument("planRegions: too many divisions");
    }
    return static_cast<int>(n);
}

// The direction (0 or 1) of side k of a region with `count` sides
// (REQ-021-05, design §5.4): opposite sides together; with three, the two
// sides at the apex (0 and 2) and the base (1).
[[nodiscard]] int directionOf(std::size_t k, std::size_t count)
{
    if (count == 3) {
        return k == 1 ? 1 : 0;
    }
    return static_cast<int>(k % 2);
}

[[nodiscard]] RegionLeftOut leftOutOf(RegionCorners::Problem problem)
{
    switch (problem) {
    case RegionCorners::Problem::Holes:
        return RegionLeftOut::Holes;
    case RegionCorners::Problem::TooMany:
        return RegionLeftOut::TooManyCorners;
    case RegionCorners::Problem::TooFew:
    case RegionCorners::Problem::None:
        break;
    }
    return RegionLeftOut::TooFewCorners;
}

class UnionFind
{
public:
    explicit UnionFind(std::size_t n)
        : m_parent(n)
    {
        std::iota(m_parent.begin(), m_parent.end(), std::size_t{0});
    }

    [[nodiscard]] std::size_t find(std::size_t i)
    {
        while (m_parent[i] != i) {
            m_parent[i] = m_parent[m_parent[i]];
            i = m_parent[i];
        }
        return i;
    }

    // The smaller root wins, so that the result does not depend on the
    // order of the unions.
    std::size_t unite(std::size_t a, std::size_t b)
    {
        a = find(a);
        b = find(b);
        if (a == b) {
            return a;
        }
        if (b < a) {
            std::swap(a, b);
        }
        m_parent[b] = a;
        return a;
    }

private:
    std::vector<std::size_t> m_parent;
};

// A side of a planned region, before the shared sides are found.
struct SideRef
{
    std::size_t region = 0; // index in plan.regions
    std::size_t k = 0;      // side of the region
    RegionSide side;
};

[[nodiscard]] geom::Box boxOf(const RegionSide& side, double margin)
{
    geom::Box box{.min = side.start, .max = side.start};
    constexpr int kSamples = 16;
    for (int i = 1; i <= kSamples; ++i) {
        const Vec3 p = geom::sidePoint(side, side.length * i / kSamples);
        box.min = box.min.cwiseMin(p);
        box.max = box.max.cwiseMax(p);
    }
    box.min = box.min.cwiseMin(side.end);
    box.max = box.max.cwiseMax(side.end);
    return geom::grown(box, margin);
}

// Design §5.3: the same side, walked the same way (+1) or the other way
// (-1); 0 when they differ.
[[nodiscard]] int sameSide(const RegionSide& a, const RegionSide& b, double tol)
{
    if (std::abs(a.length - b.length) > tol) {
        return 0;
    }
    const auto quarters = [&](bool reversed) {
        for (const double f : {0.25, 0.5, 0.75}) {
            const Vec3 pa = geom::sidePoint(a, f * a.length);
            const Vec3 pb = geom::sidePoint(b, (reversed ? 1.0 - f : f) * b.length);
            if ((pa - pb).norm() > tol) {
                return false;
            }
        }
        return true;
    };
    if ((a.start - b.start).norm() <= tol && (a.end - b.end).norm() <= tol && quarters(false)) {
        return 1;
    }
    if ((a.start - b.end).norm() <= tol && (a.end - b.start).norm() <= tol && quarters(true)) {
        return -1;
    }
    return 0;
}

[[nodiscard]] geom::EntityShape entityShapeOf(const geom::EdgeShape& shape)
{
    return std::visit([](const auto& s) -> geom::EntityShape { return s; }, shape);
}

// The arc length along `side` of the point of it closest to `p`, and the
// distance (design §5.5).
struct SideProjection
{
    double at = 0.0;
    double distance = std::numeric_limits<double>::infinity();
};

[[nodiscard]] SideProjection projectOnSide(const RegionSide& side, const Vec3& p, double tol)
{
    SideProjection best;
    double before = 0.0;
    for (const RegionSide::Piece& piece : side.pieces) {
        const auto curve =
            geom::curveOf(geom::Entity{.id = {}, .shape = entityShapeOf(piece.shape)});
        if (!curve) {
            continue;
        }
        const double lo = std::min(piece.from, piece.to);
        const double hi = std::max(piece.from, piece.to);
        const double pieceLength = geom::length(*curve, lo, hi);
        const geom::CurveProjection projection = geom::closestPoint(*curve, p, tol);
        const double t = std::clamp(projection.t, lo, hi);
        const Vec3 q = curve->point(t);
        const double distance = (q - p).norm();
        if (distance < best.distance) {
            best.distance = distance;
            best.at = before + geom::length(*curve, piece.from, t);
        }
        before += pieceLength;
    }
    best.at = std::clamp(best.at, 0.0, side.length);
    return best;
}

// The nodes of side k of `region` in the sense the region walks it, with
// their fractions of the length (0 at the start of the walk).
struct WalkedSide
{
    std::vector<Vec3> nodes;
    std::vector<double> fractions;
};

[[nodiscard]] WalkedSide walked(const TransfinitePlan& plan, const PlannedRegion& region,
                                std::size_t k)
{
    const auto& [index, reversed] = region.sides.at(k);
    const CanonicalSide& c = plan.sides.at(index);
    WalkedSide out;
    const std::size_t n = c.nodes.size();
    out.nodes.resize(n);
    out.fractions.resize(n);
    const double length = c.side.length;
    for (std::size_t i = 0; i < n; ++i) {
        const std::size_t from = reversed ? n - 1 - i : i;
        out.nodes[i] = c.nodes[from];
        const double f = length > 0.0 ? c.at[from] / length
                                      : static_cast<double>(from) / static_cast<double>(n - 1);
        out.fractions[i] = reversed ? 1.0 - f : f;
    }
    out.fractions.front() = 0.0;
    out.fractions.back() = 1.0;
    return out;
}

[[nodiscard]] double signedArea(const Vec3& a, const Vec3& b, const Vec3& c, const Vec3& n)
{
    return 0.5 * (b - a).cross(c - a).dot(n);
}

} // namespace

tl::expected<TransfinitePlan, std::vector<DivisionConflict>>
planRegions(const geom::Drawing& drawing, std::span<const geom::EntityId> regions,
            const TransfiniteOptions& options)
{
    const double tol = drawing.tolerance();
    TransfinitePlan plan;
    std::vector<SideRef> refs;
    std::vector<int> selfDivisions; // per region and direction: its own size count
    // REQ-021-01 to 04: corners and sides of each region.
    for (const EntityId id : regions) {
        const geom::Entity* entity = drawing.find(id);
        if (entity == nullptr) {
            continue;
        }
        const auto* region = std::get_if<geom::RegionEntity>(&entity->shape);
        if (region == nullptr) {
            continue;
        }
        const RegionCorners corners = geom::regionCorners(*region, tol);
        if (corners.problem != RegionCorners::Problem::None) {
            plan.leftOut.emplace_back(id, leftOutOf(corners.problem));
            continue;
        }
        std::vector<RegionSide> sides = geom::regionSides(*region, corners);
        if (sides.size() != 3 && sides.size() != 4) {
            plan.leftOut.emplace_back(id, RegionLeftOut::TooFewCorners);
            continue;
        }
        PlannedRegion planned{
            .id = id,
            .region = region,
            .sides = {},
            .summary = {.region = id,
                        .divisions = {},
                        .sides = static_cast<int>(sides.size()),
                        .pickedCorners = corners.source == RegionCorners::Source::Picked,
                        .cornersDropped = corners.pickedOffLoop,
                        .propagated = false},
            .element = region->mesh.element};
        const std::size_t index = plan.regions.size();
        // REQ-022-02: the size of the region wins over the size of the MESH.
        const std::optional<double> size = region->mesh.size ? region->mesh.size : options.size;
        std::array<int, 2> self{1, 1};
        for (std::size_t k = 0; k < sides.size(); ++k) {
            const int d = directionOf(k, sides.size());
            self.at(d) = std::max(self.at(d), divisionsFor(sides[k].length, size));
            refs.push_back(SideRef{.region = index, .k = k, .side = std::move(sides[k])});
        }
        planned.sides.assign(static_cast<std::size_t>(planned.summary.sides), {0, false});
        selfDivisions.push_back(self[0]);
        selfDivisions.push_back(self[1]);
        plan.regions.push_back(std::move(planned));
    }

    // REQ-021-09 (design §5.3): the sides shared by two regions.
    UnionFind same(refs.size());
    if (refs.size() > 1) {
        std::vector<geom::Box> boxes;
        boxes.reserve(refs.size());
        for (const SideRef& ref : refs) {
            boxes.push_back(boxOf(ref.side, tol));
        }
        const geom::BoxTree tree(boxes);
        for (const auto& [i, j] : tree.pairs(options.threads)) {
            const SideRef& a = refs[static_cast<std::size_t>(i)];
            const SideRef& b = refs[static_cast<std::size_t>(j)];
            if (a.region != b.region && sameSide(a.side, b.side, tol) != 0) {
                same.unite(static_cast<std::size_t>(i), static_cast<std::size_t>(j));
            }
        }
    }
    std::vector<std::size_t> canonicalOf(refs.size(), 0);
    std::vector<std::size_t> canonicalIndex(refs.size(), std::numeric_limits<std::size_t>::max());
    for (std::size_t r = 0; r < refs.size(); ++r) {
        const std::size_t root = same.find(r); // the first side of the group
        if (canonicalIndex[root] == std::numeric_limits<std::size_t>::max()) {
            canonicalIndex[root] = plan.sides.size();
            plan.sides.push_back(CanonicalSide{.side = refs[root].side});
        }
        canonicalOf[r] = canonicalIndex[root];
        const RegionSide& rep = refs[root].side;
        const bool reversed = r != root && sameSide(rep, refs[r].side, tol) < 0;
        plan.regions[refs[r].region].sides[refs[r].k] = {canonicalOf[r], reversed};
    }

    // REQ-021-05 to 10 (design §5.4): the classes of directions.
    const std::size_t classes = 2 * plan.regions.size();
    UnionFind dirs(classes);
    std::vector<std::optional<int>> own(classes);
    std::vector<EntityId> ownRegion(classes);
    for (std::size_t r = 0; r < plan.regions.size(); ++r) {
        const auto& divisions = plan.regions[r].region->mesh.divisions;
        if (divisions) {
            for (std::size_t d = 0; d < 2; ++d) {
                own[2 * r + d] = std::max(1, (*divisions).at(d));
                ownRegion[2 * r + d] = plan.regions[r].id;
            }
        }
    }
    const auto classOf = [&](std::size_t r) {
        return 2 * refs[r].region + static_cast<std::size_t>(directionOf(
                                        refs[r].k, plan.regions[refs[r].region].sides.size()));
    };
    std::vector<DivisionConflict> conflicts;
    std::vector<std::size_t> firstRef(plan.sides.size(), std::numeric_limits<std::size_t>::max());
    for (std::size_t r = 0; r < refs.size(); ++r) {
        const std::size_t c = canonicalOf[r];
        const std::size_t cls = classOf(r);
        if (firstRef[c] == std::numeric_limits<std::size_t>::max()) {
            firstRef[c] = cls;
            continue;
        }
        const std::size_t a = dirs.find(firstRef[c]);
        const std::size_t b = dirs.find(cls);
        if (a == b) {
            continue;
        }
        if (own[a] && own[b] && *own[a] != *own[b]) {
            const RegionSide& side = plan.sides[c].side;
            conflicts.push_back(DivisionConflict{.first = ownRegion[a],
                                                 .second = ownRegion[b],
                                                 .at = geom::sidePoint(side, side.length / 2.0)});
        }
        const std::size_t root = dirs.unite(a, b);
        const std::size_t other = root == a ? b : a;
        if (!own[root] && own[other]) {
            own[root] = own[other];
            ownRegion[root] = ownRegion[other];
        }
    }
    // 022 (design §5.7.4): the classes of the sides a free Quad region
    // shares get an even number of divisions.
    std::vector<bool> evenClass(classes, false);
    if (!options.evenSides.empty()) {
        std::vector<bool> evenSide(plan.sides.size(), false);
        for (std::size_t c = 0; c < plan.sides.size(); ++c) {
            const RegionSide& side = plan.sides[c].side;
            const Vec3 middle = geom::sidePoint(side, side.length / 2.0);
            evenSide[c] = std::ranges::any_of(options.evenSides, [&](const auto& even) {
                const bool ends =
                    ((even[0] - side.start).norm() <= tol && (even[1] - side.end).norm() <= tol) ||
                    ((even[0] - side.end).norm() <= tol && (even[1] - side.start).norm() <= tol);
                return ends && (even[2] - middle).norm() <= tol;
            });
        }
        for (std::size_t r = 0; r < refs.size(); ++r) {
            const std::size_t c = canonicalOf[r];
            if (!evenSide[c]) {
                continue;
            }
            const std::size_t root = dirs.find(classOf(r));
            if (!evenClass[root] && own[root] && *own[root] % 2 != 0) {
                const RegionSide& side = plan.sides[c].side;
                conflicts.push_back(
                    DivisionConflict{.first = ownRegion[root],
                                     .second = ownRegion[root],
                                     .at = geom::sidePoint(side, side.length / 2.0)});
            }
            evenClass[root] = true;
        }
    }
    if (!conflicts.empty()) {
        return tl::unexpected(std::move(conflicts));
    }
    std::vector<int> automatic(classes, 1);
    for (std::size_t cls = 0; cls < classes; ++cls) {
        const std::size_t root = dirs.find(cls);
        automatic[root] = std::max(automatic[root], selfDivisions[cls]);
    }
    for (std::size_t r = 0; r < plan.regions.size(); ++r) {
        PlannedRegion& region = plan.regions[r];
        for (std::size_t d = 0; d < 2; ++d) {
            const std::size_t cls = 2 * r + d;
            const std::size_t root = dirs.find(cls);
            int n = own[root] ? *own[root] : automatic[root];
            if (evenClass[root] && n % 2 != 0) {
                ++n;
            }
            region.summary.divisions.at(d) = n;
            const bool ownHere = own[cls].has_value();
            if (!ownHere && n != selfDivisions[cls]) {
                region.summary.propagated = true;
            }
        }
    }

    // REQ-021-08 (design §5.5): the nodes of each side by arc length.
    std::vector<int> sideDivisions(plan.sides.size(), 0);
    for (const PlannedRegion& region : plan.regions) {
        for (std::size_t k = 0; k < region.sides.size(); ++k) {
            sideDivisions[region.sides[k].first] = region.summary.divisions.at(
                static_cast<std::size_t>(directionOf(k, region.sides.size())));
        }
    }
    for (std::size_t c = 0; c < plan.sides.size(); ++c) {
        CanonicalSide& side = plan.sides[c];
        const int n = std::max(1, sideDivisions[c]);
        side.nodes.resize(static_cast<std::size_t>(n) + 1);
        side.at.resize(static_cast<std::size_t>(n) + 1);
        side.pulled.assign(static_cast<std::size_t>(n) + 1, false);
        for (int i = 0; i <= n; ++i) {
            const double s = side.side.length * i / n;
            side.at[static_cast<std::size_t>(i)] = s;
            side.nodes[static_cast<std::size_t>(i)] = geom::sidePoint(side.side, s);
        }
        side.at.back() = side.side.length;
        side.nodes.front() = side.side.start;
        side.nodes.back() = side.side.end;
    }
    return plan;
}

Pull pullSideNode(CanonicalSide& side, const geom::Vec3& target, double tolerance)
{
    const SideProjection projection = projectOnSide(side.side, target, tolerance);
    if (!(projection.distance <= tolerance)) {
        return Pull::OffSide;
    }
    for (const Vec3& node : side.nodes) {
        if ((node - target).norm() <= tolerance) {
            return Pull::OnNode;
        }
    }
    const double s = projection.at;
    std::optional<std::size_t> best;
    double bestDistance = std::numeric_limits<double>::infinity();
    for (std::size_t i = 1; i + 1 < side.nodes.size(); ++i) {
        if (side.pulled[i]) {
            continue;
        }
        const double before = side.at[i] - side.at[i - 1];
        const double after = side.at[i + 1] - side.at[i];
        const double distance = std::abs(side.at[i] - s);
        // Half the smaller element, and the order kept.
        if (distance > 0.5 * std::min(before, after) || s <= side.at[i - 1] ||
            s >= side.at[i + 1]) {
            continue;
        }
        if (distance < bestDistance) {
            bestDistance = distance;
            best = i;
        }
    }
    if (!best) {
        return Pull::NoNode;
    }
    side.at[*best] = s;
    side.nodes[*best] = target;
    side.pulled[*best] = true;
    return Pull::Moved;
}

tl::expected<RegionGrid, RegionLeftOut> regionGrid(const TransfinitePlan& plan,
                                                   const PlannedRegion& region)
{
    if (region.region == nullptr || (region.sides.size() != 3 && region.sides.size() != 4)) {
        throw std::invalid_argument("regionGrid: not a planned region");
    }
    const bool three = region.sides.size() == 3;
    const WalkedSide s0 = walked(plan, region, 0);
    const WalkedSide s1 = walked(plan, region, 1);
    const WalkedSide s2 = walked(plan, region, 2);
    const int n1 = static_cast<int>(s0.nodes.size()) - 1;
    const int n2 = static_cast<int>(s1.nodes.size()) - 1;
    if (n1 < 1 || n2 < 1 || static_cast<int>(s2.nodes.size()) != n1 + 1) {
        throw std::logic_error("regionGrid: the sides do not match");
    }
    // The four sides of the grid (design §5.6): B (j = 0), R (i = n1),
    // T (j = n2) and L (i = 0), each with i or j growing.
    std::vector<Vec3> bottom(s0.nodes);
    std::vector<double> sB(s0.fractions);
    std::vector<Vec3> right(s1.nodes);
    std::vector<double> sR(s1.fractions);
    std::vector<Vec3> top(static_cast<std::size_t>(n1) + 1);
    std::vector<double> sT(static_cast<std::size_t>(n1) + 1);
    for (int i = 0; i <= n1; ++i) {
        const auto from = static_cast<std::size_t>(n1 - i);
        top[static_cast<std::size_t>(i)] = s2.nodes[from];
        sT[static_cast<std::size_t>(i)] = 1.0 - s2.fractions[from];
    }
    std::vector<Vec3> left(static_cast<std::size_t>(n2) + 1);
    std::vector<double> sL(static_cast<std::size_t>(n2) + 1);
    if (three) {
        // The apex: a side of length zero.
        for (int j = 0; j <= n2; ++j) {
            left[static_cast<std::size_t>(j)] = bottom.front();
            sL[static_cast<std::size_t>(j)] = static_cast<double>(j) / n2;
        }
    } else {
        const WalkedSide s3 = walked(plan, region, 3);
        if (static_cast<int>(s3.nodes.size()) != n2 + 1) {
            throw std::logic_error("regionGrid: the sides do not match");
        }
        for (int j = 0; j <= n2; ++j) {
            const auto from = static_cast<std::size_t>(n2 - j);
            left[static_cast<std::size_t>(j)] = s3.nodes[from];
            sL[static_cast<std::size_t>(j)] = 1.0 - s3.fractions[from];
        }
    }
    const Vec3 c00 = bottom.front();
    const Vec3 c10 = bottom.back();
    const Vec3 c01 = top.front();
    const Vec3 c11 = top.back();
    const Vec3 normal = region.region->normal.normalized();

    RegionGrid grid;
    grid.n1 = n1;
    grid.n2 = n2;
    const auto width = static_cast<std::size_t>(n1) + 1;
    grid.nodes.resize(width * (static_cast<std::size_t>(n2) + 1));
    const auto at = [&](int i, int j) -> Vec3& {
        return grid.nodes[static_cast<std::size_t>(i) + static_cast<std::size_t>(j) * width];
    };
    for (int i = 0; i <= n1; ++i) {
        at(i, 0) = bottom[static_cast<std::size_t>(i)];
        at(i, n2) = top[static_cast<std::size_t>(i)];
    }
    for (int j = 0; j <= n2; ++j) {
        at(0, j) = left[static_cast<std::size_t>(j)];
        at(n1, j) = right[static_cast<std::size_t>(j)];
    }
    // REQ-021-13: the discrete transfinite interpolation (Thompson, Handbook
    // of Grid Generation, ch. 3), then back to the plane of the region.
    for (int j = 1; j < n2; ++j) {
        const auto jj = static_cast<std::size_t>(j);
        for (int i = 1; i < n1; ++i) {
            const auto ii = static_cast<std::size_t>(i);
            const double denominator = 1.0 - ((sT[ii] - sB[ii]) * (sR[jj] - sL[jj]));
            const double u = (((1.0 - sL[jj]) * sB[ii]) + (sL[jj] * sT[ii])) / denominator;
            const double v = (((1.0 - sB[ii]) * sL[jj]) + (sB[ii] * sR[jj])) / denominator;
            Vec3 p = ((1.0 - u) * left[jj]) + (u * right[jj]) + ((1.0 - v) * bottom[ii]) +
                     (v * top[ii]) -
                     (((1.0 - u) * (1.0 - v) * c00) + (u * (1.0 - v) * c10) +
                      ((1.0 - u) * v * c01) + (u * v * c11));
            p -= normal * (p - c00).dot(normal);
            at(i, j) = p;
        }
    }

    // REQ-021-14: the elements.
    const auto index = [&](int i, int j) -> std::int32_t {
        if (three && i == 0) {
            return 0; // the apex, once
        }
        return static_cast<std::int32_t>(static_cast<std::size_t>(i) +
                                         static_cast<std::size_t>(j) * width);
    };
    const bool tri = region.element == geom::RegionElement::Tri;
    for (int j = 0; j < n2; ++j) {
        for (int i = 0; i < n1; ++i) {
            const std::int32_t a = index(i, j);
            const std::int32_t b = index(i + 1, j);
            const std::int32_t c = index(i + 1, j + 1);
            const std::int32_t d = index(i, j + 1);
            if (a == d) {
                grid.types.push_back(core::ElementType::Tri3);
                grid.elements.push_back({a, b, c});
                continue;
            }
            if (!tri) {
                grid.types.push_back(core::ElementType::Quad4);
                grid.elements.push_back({a, b, c, d});
                continue;
            }
            const auto node = [&](std::int32_t k) -> const Vec3& {
                return grid.nodes[static_cast<std::size_t>(k)];
            };
            const double ac = (node(c) - node(a)).norm();
            const double bd = (node(d) - node(b)).norm();
            grid.types.push_back(core::ElementType::Tri3);
            grid.types.push_back(core::ElementType::Tri3);
            if (ac <= bd * (1.0 + 1e-12)) {
                grid.elements.push_back({a, b, c});
                grid.elements.push_back({a, c, d});
            } else {
                grid.elements.push_back({a, b, d});
                grid.elements.push_back({b, c, d});
            }
        }
    }

    // REQ-021-15: no element inverted or of almost no area.
    std::vector<std::vector<std::array<Vec3, 3>>> corners;
    corners.reserve(grid.elements.size());
    double total = 0.0;
    for (const auto& element : grid.elements) {
        const auto p = [&](std::size_t k) -> const Vec3& {
            return grid.nodes[static_cast<std::size_t>(element[k])];
        };
        std::vector<std::array<Vec3, 3>> triangles;
        if (element.size() == 3) {
            triangles.push_back({p(0), p(1), p(2)});
            total += std::abs(signedArea(p(0), p(1), p(2), normal));
        } else {
            triangles = {
                {p(0), p(1), p(2)}, {p(1), p(2), p(3)}, {p(2), p(3), p(0)}, {p(3), p(0), p(1)}};
            total += std::abs(signedArea(p(0), p(1), p(2), normal)) +
                     std::abs(signedArea(p(0), p(2), p(3), normal));
        }
        corners.push_back(std::move(triangles));
    }
    const double minimum =
        1e-12 * total / static_cast<double>(std::max<std::size_t>(1, grid.elements.size()));
    for (const auto& triangles : corners) {
        for (const auto& t : triangles) {
            if (!(signedArea(t[0], t[1], t[2], normal) > minimum)) {
                return tl::unexpected(RegionLeftOut::Inverted);
            }
        }
    }
    return grid;
}

RegionMesh meshOfGrid(const PlannedRegion& region, const RegionGrid& grid)
{
    RegionMesh mesh;
    mesh.nodes = grid.nodes;
    mesh.types = grid.types;
    mesh.elements = grid.elements;
    const int sideCount = static_cast<int>(region.sides.size());
    const int n1 = grid.n1;
    const int n2 = grid.n2;
    for (int k = 0; k < sideCount; ++k) {
        mesh.places.push_back({.loop = 0, .edge = -1, .side = k, .bar = false, .run = k});
    }
    const auto local = [&](int i, int j) { return static_cast<std::int32_t>(i + (j * (n1 + 1))); };
    // The side of a border node; a corner on the side that starts there.
    mesh.place.assign(grid.nodes.size(), -1);
    mesh.input.assign(grid.nodes.size(), -1);
    for (int j = 0; j <= n2; ++j) {
        for (int i = 0; i <= n1; ++i) {
            int side = -1;
            if (j == 0 && i < n1) {
                side = 0;
            } else if (i == n1 && j < n2) {
                side = 1;
            } else if (j == n2 && i > 0) {
                side = 2;
            } else if (i == 0) {
                side = sideCount == 4 ? 3 : 0; // three sides: the apex
            }
            mesh.place[static_cast<std::size_t>(local(i, j))] = side;
        }
    }
    // The edges along each side, in the sense the region walks it.
    for (int i = 0; i < n1; ++i) {
        mesh.runEdges.push_back({.a = local(i, 0), .b = local(i + 1, 0), .run = 0});
    }
    for (int j = 0; j < n2; ++j) {
        mesh.runEdges.push_back({.a = local(n1, j), .b = local(n1, j + 1), .run = 1});
    }
    for (int i = n1; i > 0; --i) {
        mesh.runEdges.push_back({.a = local(i, n2), .b = local(i - 1, n2), .run = 2});
    }
    if (sideCount == 4) {
        for (int j = n2; j > 0; --j) {
            mesh.runEdges.push_back({.a = local(0, j), .b = local(0, j - 1), .run = 3});
        }
    }
    // REQ-022-17: the least angle of the elements.
    double least = 180.0;
    for (const auto& element : mesh.elements) {
        const std::size_t count = element.size() >= 4 ? 4 : element.size();
        for (std::size_t k = 0; k < count; ++k) {
            const Vec3& p = mesh.nodes[static_cast<std::size_t>(element[k])];
            const Vec3& prev =
                mesh.nodes[static_cast<std::size_t>(element[(k + count - 1) % count])];
            const Vec3& next = mesh.nodes[static_cast<std::size_t>(element[(k + 1) % count])];
            const Vec3 u = prev - p;
            const Vec3 v = next - p;
            if (u.norm() == 0.0 || v.norm() == 0.0) {
                continue; // a repeated apex node
            }
            const double angle = std::atan2(u.cross(v).norm(), u.dot(v)) * 180.0 / std::numbers::pi;
            least = std::min(least, angle);
        }
    }
    mesh.minAngle = mesh.elements.empty() ? 0.0 : least;
    return mesh;
}

} // namespace fem::mesher
