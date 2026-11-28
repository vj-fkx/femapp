// Feature 013 (design §5.2; REQ-013-05): the extremes of an internal force
// inside each bar, where it turns, found to the core's accuracy between the
// samples.

#include "bar_meshes.hpp"
#include "beam_models.hpp"

#include <fem/core/result_sampling.hpp>
#include <fem/core/stability_analysis.hpp>
#include <fem/core/static_analysis.hpp>

#include <catch2/catch_test_macros.hpp>

#include <Eigen/Core>
#include <algorithm>
#include <cmath>
#include <optional>
#include <vector>

using fem::core::BarExtreme;
using fem::core::ElementKind;
using fem::core::ResultQuantity;
using Vec = Eigen::Vector3d;

namespace {

constexpr double kSpan = 6.0;
constexpr double kQ = 1.0e4;

// A 2D beam of span kSpan along x under the uniform load kQ (downward),
// pinned at both ends or fixed at the start, with a concentrated force at
// the fraction `at` when given.
fem::core::Model beam(bool fixedStart, std::optional<double> at = std::nullopt)
{
    using namespace fem::core::test;
    const TrussSpec spec{.nodes = {Vec(0, 0, 0), Vec(kSpan, 0, 0)},
                         .bars = {{0, 1}},
                         .lineGroups = {},
                         .pointGroups = {}};
    fem::core::Model model = beamModel(spec, ElementKind::Beam2D);
    if (fixedStart) {
        fixAll(model, {1}, ElementKind::Beam2D);
    } else {
        restrain(model, {1}, {fem::core::DofType::U, fem::core::DofType::V});
    }
    restrain(model, {2}, {fem::core::DofType::V});
    model.distributedLoads.push_back({.elements = fem::core::ElementIds{{1}},
                                      .startValue = Vec(0, -kQ, 0),
                                      .endValue = Vec(0, -kQ, 0)});
    if (at) {
        model.concentratedLoads.push_back({.elements = fem::core::ElementIds{{1}},
                                           .force = Vec(0, -2e4, 0),
                                           .at = {.value = *at, .fraction = true}});
    }
    return model;
}

struct Found
{
    fem::core::StaticResult result;
    std::vector<BarExtreme> extremes;
};

Found extremesOf(const fem::core::Model& model, ResultQuantity force, int perBeam, int threads = 0)
{
    Found out{.result = fem::core::test::solve(model), .extremes = {}};
    const fem::core::ResultFields fields = fem::core::fieldsOf(out.result);
    const fem::core::ShapeSamples shape =
        fem::core::sampleShape(fields, {.perBeam = perBeam, .threads = threads});
    const fem::core::FieldSamples field = fem::core::sampleField(fields, shape, force, threads);
    out.extremes = fem::core::barExtremes(fields, shape, field, 1e-9, threads);
    return out;
}

bool relativelyNear(double value, double reference, double tolerance)
{
    return std::abs(value - reference) <= tolerance * std::abs(reference);
}

} // namespace

// AC-1: the simply supported beam: Mz turns in the middle at qL^2/8; Vy,
// linear, does not turn inside.
TEST_CASE("the extremes of a simply supported beam", "[core][result][extremes]")
{
    const Found mz = extremesOf(beam(false), ResultQuantity::Mz, 9);
    REQUIRE(mz.extremes.size() == 1);
    const BarExtreme& top = mz.extremes.front();
    CHECK(top.element == 0);
    CHECK(relativelyNear(top.value, kQ * kSpan * kSpan / 8, 1e-9));
    CHECK(std::abs(top.at.x - kSpan / 2) <= 1e-6 * kSpan);
    // Also between the samples (an even count has no sample in the middle).
    const Found off = extremesOf(beam(false), ResultQuantity::Mz, 6);
    REQUIRE(off.extremes.size() == 1);
    CHECK(relativelyNear(off.extremes.front().value, kQ * kSpan * kSpan / 8, 1e-9));
    CHECK(std::abs(off.extremes.front().at.x - kSpan / 2) <= 1e-6 * kSpan);
    CHECK(extremesOf(beam(false), ResultQuantity::Vy, 9).extremes.empty());
}

// AC-2: with a concentrated load, Mz has its corner at the load.
TEST_CASE("the extreme at a concentrated load", "[core][result][extremes]")
{
    // A load large enough for the corner to be the largest moment.
    fem::core::Model model = beam(false, 0.3);
    model.distributedLoads.clear();
    const Found mz = extremesOf(model, ResultQuantity::Mz, 9);
    REQUIRE(mz.extremes.size() == 1);
    const BarExtreme& top = mz.extremes.front();
    CHECK(std::abs(top.at.x - 0.3 * kSpan) <= 1e-12 * kSpan);
    const double expected = 2e4 * 0.3 * kSpan * 0.7 * kSpan / kSpan; // P a b / L
    CHECK(relativelyNear(top.value, expected, 1e-9));
}

// AC-3: the propped cantilever: the largest positive moment is 9qL^2/128 at
// 5L/8 from the fixed end, between the samples.
TEST_CASE("the extremes of a propped cantilever", "[core][result][extremes]")
{
    const Found mz = extremesOf(beam(true), ResultQuantity::Mz, 7); // samples at L/6
    // The positive span moment; the fixed end (negative) is an end, not
    // inside.
    const auto positive =
        std::ranges::find_if(mz.extremes, [](const BarExtreme& e) { return e.value > 0.0; });
    REQUIRE(positive != mz.extremes.end());
    CHECK(relativelyNear(positive->value, 9 * kQ * kSpan * kSpan / 128, 1e-9));
    CHECK(std::abs(positive->at.x - 5 * kSpan / 8) <= 1e-6 * kSpan);
    for (const BarExtreme& e : mz.extremes) {
        CHECK(e.at.x > 0.0);
        CHECK(e.at.x < kSpan);
    }
}

// The extremes of beams that are not polynomial: on an elastic foundation
// and in a second-order analysis, against a fine scan of the core.
TEST_CASE("the extremes of smooth forces that are not polynomials", "[core][result][extremes]")
{
    using namespace fem::core::test;
    // The largest value by a scan in three rounds of 100 steps, each
    // around the best point of the one before (a last step of L x 4e-6:
    // an error below 1e-10 relative).
    const auto scan = [](const fem::core::BeamResult& b, ResultQuantity force) {
        const auto valueAt = [&](double x) {
            const auto f = b.at(x).forces;
            return force == ResultQuantity::Mz ? f.mz : f.my;
        };
        constexpr int kSteps = 100;
        const double length = b.length();
        double from = 0.0;
        double to = length;
        double best = -1e300;
        double bestX = 0.0;
        for (int round = 0; round < 3; ++round) {
            for (int i = 0; i <= kSteps; ++i) {
                const double x = from + (to - from) * i / kSteps;
                if (const double v = valueAt(x); v > best) {
                    best = v;
                    bestX = x;
                }
            }
            const double step = (to - from) / kSteps;
            from = std::max(0.0, bestX - step);
            to = std::min(length, bestX + step);
        }
        return best;
    };
    SECTION("on an elastic foundation")
    {
        fem::core::Model model = beam(false);
        model.foundations.push_back(
            {.elements = fem::core::ElementIds{{1}}, .translational = Vec(0, 5e5, 0)});
        const Found mz = extremesOf(model, ResultQuantity::Mz, 9);
        REQUIRE(mz.extremes.size() == 1);
        CHECK(relativelyNear(mz.extremes.front().value,
                             scan(beamOf(mz.result, 0), ResultQuantity::Mz), 1e-9));
    }
    SECTION("in a second-order analysis")
    {
        fem::core::Model model = beam(false);
        model.nodalForces.push_back({.nodes = fem::core::NodeIds{{2}}, .force = Vec(-1e5, 0, 0)});
        auto second = fem::core::runSecondOrderStatic(model);
        REQUIRE(second.has_value());
        const fem::core::StaticResult& result = second->result;
        const fem::core::ResultFields fields = fem::core::fieldsOf(result);
        const fem::core::ShapeSamples shape = fem::core::sampleShape(fields, {.perBeam = 9});
        const fem::core::FieldSamples field =
            fem::core::sampleField(fields, shape, ResultQuantity::Mz);
        const auto extremes = fem::core::barExtremes(fields, shape, field);
        REQUIRE(extremes.size() == 1);
        CHECK(relativelyNear(extremes.front().value, scan(beamOf(result, 0), ResultQuantity::Mz),
                             1e-9));
    }
}

// The same with one thread and with all; nothing for a truss or a mode.
TEST_CASE("the extremes do not depend on the threads", "[core][result][extremes]")
{
    using namespace fem::core::test;
    TrussSpec spec{.nodes = {}, .bars = {}, .lineGroups = {}, .pointGroups = {}};
    for (int i = 0; i <= 20; ++i) {
        spec.nodes.emplace_back(3.0 * i, 0.0, 0.0);
    }
    for (int i = 0; i < 20; ++i) {
        spec.bars.push_back({i, i + 1});
    }
    fem::core::Model model = beamModel(spec, ElementKind::Beam2D);
    fixAll(model, {1}, ElementKind::Beam2D);
    for (int i = 2; i <= 21; i += 4) {
        restrain(model, {static_cast<fem::core::ExternalId>(i)}, {fem::core::DofType::V});
    }
    fem::core::ElementIds all;
    for (int j = 1; j <= 20; ++j) {
        all.ids.push_back(j);
    }
    model.distributedLoads.push_back(
        {.elements = all, .startValue = Vec(0, -kQ, 0), .endValue = Vec(0, -2 * kQ, 0)});
    const Found one = extremesOf(model, ResultQuantity::Mz, 9, 1);
    const Found every = extremesOf(model, ResultQuantity::Mz, 9, 0);
    REQUIRE(one.extremes.size() == every.extremes.size());
    CHECK_FALSE(one.extremes.empty());
    for (std::size_t i = 0; i < one.extremes.size(); ++i) {
        CHECK(one.extremes[i].element == every.extremes[i].element);
        CHECK(one.extremes[i].at.x == every.extremes[i].at.x);
        CHECK(one.extremes[i].value == every.extremes[i].value);
    }

    // A truss: N is constant along each bar.
    const TrussSpec truss{.nodes = {Vec(0, 0, 0), Vec(3, 4, 0), Vec(6, 0, 0)},
                          .bars = {{0, 1}, {1, 2}, {0, 2}},
                          .lineGroups = {},
                          .pointGroups = {}};
    fem::core::Model t = beamModel(truss, ElementKind::Truss2D);
    restrain(t, {1}, {fem::core::DofType::U, fem::core::DofType::V});
    restrain(t, {3}, {fem::core::DofType::V});
    t.nodalForces.push_back({.nodes = fem::core::NodeIds{{2}}, .force = Vec(1e3, -2e3, 0)});
    CHECK(extremesOf(t, ResultQuantity::N, 0).extremes.empty());
}
