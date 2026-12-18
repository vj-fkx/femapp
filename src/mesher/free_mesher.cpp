#include "detail/cdt.hpp"
#include "detail/quad_split.hpp"
#include "detail/size_field.hpp"

#include <fem/mesher/free_mesher.hpp>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <map>
#include <utility>
#include <vector>

namespace fem::mesher {

namespace {

using detail::Vec2;

FreeFailure failureOf(detail::CdtError error)
{
    switch (error) {
    case detail::CdtError::TooManyPoints:
        return FreeFailure::TooManyPoints;
    case detail::CdtError::Cancelled:
        return FreeFailure::Cancelled;
    case detail::CdtError::Degenerate:
    case detail::CdtError::CrossingConstraints:
        break;
    }
    return FreeFailure::Degenerate;
}

// A run of the input as the triangulation takes it: the nodes used (all,
// or the even ones of a Quad region, design §5.7.1) and their parameters.
struct UsedRun
{
    const BorderRun* run = nullptr;
    bool loop = true;
    std::vector<std::int32_t> nodes; // FreeInput nodes
    std::vector<double> at;
    // Quad: the odd node between used nodes k and k + 1, or -1.
    std::vector<std::int32_t> odd;
};

// The parameters of a run: its own, or for a straight run the fraction of
// its length up to each node.
std::vector<double> parametersOf(const BorderRun& run, const FreeInput& input)
{
    if (run.curve >= 0 && run.at.size() == run.nodes.size()) {
        return run.at;
    }
    std::vector<double> at(run.nodes.size(), 0.0);
    double total = 0.0;
    for (std::size_t k = 1; k < run.nodes.size(); ++k) {
        const auto& a = input.nodes[static_cast<std::size_t>(run.nodes[k - 1])].point;
        const auto& b = input.nodes[static_cast<std::size_t>(run.nodes[k])].point;
        total += (b - a).norm();
        at[k] = total;
    }
    if (total > 0.0) {
        for (double& t : at) {
            t /= total;
        }
    }
    return at;
}

UsedRun usedRun(const BorderRun& run, bool loop, bool quad, const FreeInput& input)
{
    UsedRun used{.run = &run, .loop = loop, .nodes = {}, .at = {}, .odd = {}};
    const std::vector<double> at = parametersOf(run, input);
    const std::size_t segments = run.nodes.empty() ? 0 : run.nodes.size() - 1;
    // REQ-022-08: a Quad region takes the even nodes; the odd ones are the
    // fixed middles. An odd count (not from meshDrawing) keeps every node.
    const bool even = quad && segments >= 2 && segments % 2 == 0;
    const std::size_t step = even ? 2 : 1;
    for (std::size_t k = 0; k < run.nodes.size(); k += step) {
        used.nodes.push_back(run.nodes[k]);
        used.at.push_back(at[k]);
        if (even && k + 1 < run.nodes.size()) {
            used.odd.push_back(run.nodes[k + 1]);
        }
    }
    if (!even) {
        used.odd.assign(used.nodes.empty() ? 0 : used.nodes.size() - 1, -1);
    }
    return used;
}

} // namespace

tl::expected<RegionMesh, FreeFailure> freeRegionMesh(const FreeInput& input,
                                                     const std::stop_token& stop)
{
    if (stop.stop_requested()) {
        return tl::unexpected(FreeFailure::Cancelled);
    }
    // REQ-022-04: the plane of the region.
    const auto to2d = [&](const geom::Vec3& p) {
        const geom::Vec3 d = p - input.origin;
        return Vec2(d.dot(input.frame.x), d.dot(input.frame.y));
    };
    const auto to3d = [&](const Vec2& p) -> geom::Vec3 {
        return input.origin + (p.x() * input.frame.x) + (p.y() * input.frame.y);
    };
    const bool quad = input.element == geom::RegionElement::Quad;

    // The runs, loops in order then bars (RegionMesh run numbering).
    std::vector<UsedRun> runs;
    for (const auto& loop : input.loops) {
        for (const BorderRun& run : loop) {
            runs.push_back(usedRun(run, true, quad, input));
        }
    }
    for (const BorderRun& run : input.bars) {
        runs.push_back(usedRun(run, false, quad, input));
    }

    // The points of the triangulation: the nodes used, once each.
    detail::CdtInput cdt;
    cdt.tolerance = input.tolerance;
    std::vector<std::int32_t> cdtOf(input.nodes.size(), -1);
    std::vector<std::int32_t> nodeOf;
    const auto use = [&](std::int32_t node) {
        auto& index = cdtOf[static_cast<std::size_t>(node)];
        if (index < 0) {
            index = static_cast<std::int32_t>(cdt.points.size());
            cdt.points.push_back(to2d(input.nodes[static_cast<std::size_t>(node)].point));
            nodeOf.push_back(node);
        }
        return index;
    };
    for (const UsedRun& used : runs) {
        detail::CdtRun run;
        run.closed = false;
        run.loop = used.loop;
        run.frozen = used.run->frozen;
        run.at = used.at;
        for (const std::int32_t node : used.nodes) {
            run.points.push_back(use(node));
        }
        if (used.run->curve >= 0) {
            const auto& curve = input.curves[static_cast<std::size_t>(used.run->curve)];
            run.curve = [curve, to2d](double t) { return to2d(curve->point(t)); };
        }
        cdt.runs.push_back(std::move(run));
    }
    // REQ-022-13: the points inside.
    for (const std::int32_t node : input.points) {
        static_cast<void>(use(node));
    }

    // REQ-022-05, 06: the refinement by the size field (twice it for the
    // coarse triangulation of a Quad region, design §5.7.1).
    detail::RefineOptions refine;
    refine.stop = stop;
    refine.minSize = input.tolerance * 100.0;
    std::shared_ptr<const detail::SizeField> field = input.size;
    if (field && quad) {
        field = std::make_shared<const detail::SizeField>(field->scaled(2.0));
    }
    if (field) {
        refine.size = [field, to3d](const Vec2& p) { return field->at(to3d(p)); };
    }
    auto triangulated = detail::triangulate(cdt, &refine);
    if (!triangulated) {
        return tl::unexpected(failureOf(triangulated.error()));
    }
    detail::PlanarMesh mesh = std::move(*triangulated);
    // The input points as FreeInput nodes.
    for (std::int32_t& p : mesh.inputPoint) {
        if (p >= 0) {
            p = nodeOf[static_cast<std::size_t>(p)];
        }
    }

    if (quad) {
        // REQ-022-08: the fixed middles of the unsplit coarse segments.
        std::map<std::pair<std::int32_t, std::int32_t>, std::int32_t> fixedMiddle;
        for (const auto& used : runs) {
            for (std::size_t k = 0; k + 1 < used.nodes.size(); ++k) {
                if (used.odd[k] >= 0) {
                    fixedMiddle.emplace(std::pair{used.nodes[k], used.nodes[k + 1]}, used.odd[k]);
                }
            }
        }
        const detail::EdgeMiddle middle = [&](const detail::RunEdge& edge,
                                              std::int32_t& inputPoint) -> Vec2 {
            const std::int32_t a = mesh.inputPoint[static_cast<std::size_t>(edge.a)];
            const std::int32_t b = mesh.inputPoint[static_cast<std::size_t>(edge.b)];
            if (a >= 0 && b >= 0) {
                auto found = fixedMiddle.find({a, b});
                if (found == fixedMiddle.end()) {
                    found = fixedMiddle.find({b, a});
                }
                if (found != fixedMiddle.end()) {
                    inputPoint = found->second;
                    return to2d(input.nodes[static_cast<std::size_t>(found->second)].point);
                }
            }
            inputPoint = -1;
            const detail::CdtRun& run = cdt.runs[static_cast<std::size_t>(edge.run)];
            if (run.curve) {
                return run.curve(0.5 * (edge.atA + edge.atB));
            }
            return 0.5 * (mesh.points[static_cast<std::size_t>(edge.a)] +
                          mesh.points[static_cast<std::size_t>(edge.b)]);
        };
        mesh = detail::recombineAndSplit(mesh, middle);
    }
    if (stop.stop_requested()) {
        return tl::unexpected(FreeFailure::Cancelled);
    }

    // REQ-022-09: the points on runs and the input nodes stay.
    std::vector<bool> fixed(mesh.points.size(), false);
    for (std::size_t p = 0; p < mesh.points.size(); ++p) {
        fixed[p] = mesh.place[p].run >= 0 || mesh.inputPoint[p] >= 0;
    }
    detail::smooth(mesh, fixed);
    // REQ-022-10
    if (detail::hasInverted(mesh)) {
        return tl::unexpected(FreeFailure::Inverted);
    }

    // Back to 3D: the input nodes first, in input order, then the new ones.
    std::vector<std::size_t> order(mesh.points.size());
    for (std::size_t p = 0; p < order.size(); ++p) {
        order[p] = p;
    }
    std::ranges::stable_sort(order, [&](std::size_t x, std::size_t y) {
        const std::int32_t a = mesh.inputPoint[x];
        const std::int32_t b = mesh.inputPoint[y];
        if ((a >= 0) != (b >= 0)) {
            return a >= 0;
        }
        return a >= 0 && a < b;
    });
    std::vector<std::int32_t> outOf(mesh.points.size(), -1);
    RegionMesh result;
    result.places = input.places;
    result.nodes.reserve(order.size());
    result.place.reserve(order.size());
    result.input.reserve(order.size());
    for (const std::size_t p : order) {
        outOf[p] = static_cast<std::int32_t>(result.nodes.size());
        const std::int32_t node = mesh.inputPoint[p];
        const detail::RunPlace& place = mesh.place[p];
        if (node >= 0) {
            const BorderNode& border = input.nodes[static_cast<std::size_t>(node)];
            result.nodes.push_back(border.point);
            result.place.push_back(border.place);
        } else if (place.run >= 0) {
            const BorderRun& run = *runs[static_cast<std::size_t>(place.run)].run;
            if (run.curve >= 0) {
                result.nodes.push_back(
                    input.curves[static_cast<std::size_t>(run.curve)]->point(place.at));
            } else {
                result.nodes.push_back(to3d(mesh.points[p]));
            }
            result.place.push_back(run.place);
        } else {
            result.nodes.push_back(to3d(mesh.points[p]));
            result.place.push_back(-1);
        }
        result.input.push_back(node);
    }
    result.types.reserve(mesh.elements.size());
    result.elements.reserve(mesh.elements.size());
    for (const auto& element : mesh.elements) {
        const bool tri = element[3] < 0;
        result.types.push_back(tri ? core::ElementType::Tri3 : core::ElementType::Quad4);
        std::vector<std::int32_t> nodes;
        nodes.reserve(tri ? 3 : 4);
        for (std::size_t k = 0; k < (tri ? 3U : 4U); ++k) {
            nodes.push_back(outOf[static_cast<std::size_t>(element[k])]);
        }
        result.elements.push_back(std::move(nodes));
    }
    result.runEdges.reserve(mesh.constrained.size());
    for (const detail::RunEdge& edge : mesh.constrained) {
        result.runEdges.push_back({.a = outOf[static_cast<std::size_t>(edge.a)],
                                   .b = outOf[static_cast<std::size_t>(edge.b)],
                                   .run = edge.run});
    }
    result.minAngle = detail::minAngle(mesh);
    return result;
}

} // namespace fem::mesher
