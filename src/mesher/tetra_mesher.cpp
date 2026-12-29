#include "detail/tetra_complex.hpp"
#include "detail/tetra_recovery.hpp"
#include "detail/tetra_refine.hpp"

#include <fem/mesher/tetra_mesher.hpp>

#include <algorithm>
#include <cstddef>
#include <utility>

namespace fem::mesher {

namespace {

std::size_t ix(std::int64_t i)
{
    return static_cast<std::size_t>(i);
}

TetraFailure failureOf(const detail::RecoveryFailure& f)
{
    using From = detail::RecoveryFailure::Kind;
    using To = TetraFailure::Kind;
    switch (f.kind) {
    case From::Crosses:
        return {.kind = To::Crosses, .where = f.where};
    case From::Open:
        return {.kind = To::Open, .where = f.where};
    case From::Cancelled:
        return {.kind = To::Cancelled, .where = f.where};
    case From::Failed:
        break;
    }
    return {.kind = To::Failed, .where = f.where};
}

} // namespace

tl::expected<TetraMesh, TetraFailure> meshTetrahedra(const TetraInput& input,
                                                     const MeshProgress& progress)
{
    const auto cancelled = [&] { return progress.stop.stop_requested(); };
    const auto fail = [](TetraFailure::Kind kind) {
        return tl::unexpected(TetraFailure{.kind = kind, .where = geom::Vec3::Zero()});
    };
    // The quads as two triangles, along their shorter diagonal.
    std::vector<std::array<std::int32_t, 3>> triangles = input.triangles;
    std::vector<std::array<std::int32_t, 4>> quads = input.quads;
    for (auto& q : quads) {
        const auto diagonal = [&](std::size_t i) {
            return (input.nodes[ix(q[i])] - input.nodes[ix(q[i + 2])]).squaredNorm();
        };
        if (diagonal(1) < diagonal(0)) {
            std::ranges::rotate(q, q.begin() + 1);
        }
        triangles.push_back({q[0], q[1], q[2]});
        triangles.push_back({q[0], q[2], q[3]});
    }
    if (triangles.size() < 4) {
        return fail(TetraFailure::Kind::Open);
    }
    detail::TetraComplex complex;
    complex.points = input.nodes;
    if (!complex.triangulate(progress.stop)) {
        return fail(cancelled() ? TetraFailure::Kind::Cancelled : TetraFailure::Kind::Failed);
    }
    const auto first = static_cast<std::int32_t>(complex.points.size());
    detail::RecoveryCounts counts;
    if (const auto failure = detail::recoverSkin(complex, triangles, progress.stop, &counts)) {
        return tl::unexpected(failureOf(*failure));
    }
    const auto part = [&](double from, double to) {
        return [&progress, from, to](double f) {
            if (progress.report) {
                progress.report(from + (f * (to - from)));
            }
        };
    };
    detail::TetraRefiner refiner{.complex = complex,
                                 .firstFree = first,
                                 .size = input.size,
                                 .stop = progress.stop,
                                 .report = part(0.1, 0.5)};
    refiner.sizeSkin(triangles);
    if (!refiner.placePyramids(quads)) {
        return fail(TetraFailure::Kind::Failed);
    }
    if (!refiner.refine()) {
        return fail(TetraFailure::Kind::Cancelled);
    }
    refiner.report = part(0.5, 1.0);
    if (!refiner.improve() || cancelled()) {
        return fail(TetraFailure::Kind::Cancelled);
    }
    TetraMesh out;
    out.minQuality = refiner.worst();
    out.recovered = counts.edges + counts.faces;
    out.steiner = counts.steiner;
    // The nodes inside that are used, in order.
    const auto skin = static_cast<std::int32_t>(input.nodes.size());
    std::vector<std::int32_t> number(complex.points.size(), -1);
    const auto use = [&](std::int32_t node) {
        if (node >= skin) {
            number[ix(node)] = 0;
        }
    };
    for (const detail::Tetra& t : complex.tets()) {
        if (t.v[0] >= 0) {
            std::ranges::for_each(t.v, use);
        }
    }
    for (const auto& p : refiner.pyramids) {
        use(p[4]);
    }
    for (std::int32_t k = 0; ix(k) < number.size(); ++k) {
        if (k < skin) {
            number[ix(k)] = k;
        } else if (number[ix(k)] == 0) {
            number[ix(k)] = skin + static_cast<std::int32_t>(out.nodes.size());
            out.nodes.push_back(complex.points[ix(k)]);
        }
    }
    out.tets.reserve(complex.count());
    for (const detail::Tetra& t : complex.tets()) {
        if (t.v[0] >= 0) {
            out.tets.push_back(
                {number[ix(t.v[0])], number[ix(t.v[1])], number[ix(t.v[2])], number[ix(t.v[3])]});
        }
    }
    for (const auto& p : refiner.pyramids) {
        out.pyramids.push_back({number[ix(p[0])], number[ix(p[1])], number[ix(p[2])],
                                number[ix(p[3])], number[ix(p[4])]});
    }
    return out;
}

} // namespace fem::mesher
