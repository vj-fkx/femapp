// Feature 034, T02 (NFR-034-01): the transient analysis of beams against the
// series of their exact modes.

#include "beam_models.hpp"

#include <fem/core/transient_analysis.hpp>

#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>

#include <Eigen/Core>
#include <algorithm>
#include <cmath>
#include <functional>
#include <numbers>
#include <utility>
#include <vector>

using fem::core::DofType;
using fem::core::ElementIds;
using fem::core::ElementKind;
using fem::core::ExternalId;
using fem::core::GroundMotion;
using fem::core::LoadPart;
using fem::core::Model;
using fem::core::NodeIds;
using fem::core::runTransient;
using fem::core::TimeFunction;
using fem::core::TimeIntegration;
using fem::core::TransientOptions;
using fem::core::TransientResult;
using fem::core::test::beamModel;
using fem::core::test::kArea;
using fem::core::test::kE;
using fem::core::test::kIz;
using fem::core::test::restrain;
using Vec = Eigen::Vector3d;

namespace {

constexpr double kPi = std::numbers::pi;
constexpr double kLength = 10.0;
constexpr int kParts = 20;
constexpr double kMassPerLength = 7850.0 * kArea;

// omega of the mode n of the beam on two supports.
double omegaOf(int n)
{
    const double k = n * kPi / kLength;
    return k * k * std::sqrt(kE * kIz / kMassPerLength);
}

Model beam()
{
    fem::core::test::TrussSpec spec;
    for (int i = 0; i <= kParts; ++i) {
        spec.nodes.emplace_back(kLength * i / kParts, 0.0, 0.0);
    }
    for (int i = 0; i < kParts; ++i) {
        spec.bars.push_back({i, i + 1});
    }
    Model model = beamModel(spec, ElementKind::Beam2D);
    restrain(model, {1}, {DofType::U, DofType::V});
    restrain(model, {kParts + 1}, {DofType::V});
    return model;
}

LoadPart uniform(const Model& model, double q, TimeFunction function)
{
    LoadPart part{.loads = model, .function = std::move(function)};
    ElementIds all;
    for (int i = 1; i <= kParts; ++i) {
        all.ids.push_back(i);
    }
    part.loads.distributedLoads.push_back(
        {.elements = all, .startValue = Vec(0, q, 0), .endValue = Vec(0, q, 0)});
    return part;
}

TransientResult solved(const Model& model, const std::vector<LoadPart>& parts,
                       const TransientOptions& options)
{
    auto result = runTransient(model, parts, options);
    if (!result) {
        INFO(result.error().message);
        REQUIRE(result.has_value());
    }
    return std::move(*result);
}

// The largest difference and the largest value over the instants.
std::pair<double, double>
compare(const TransientResult& r,
        const std::function<double(const fem::core::TransientFrame&)>& got,
        const std::function<double(double)>& exact)
{
    double error = 0.0;
    double top = 0.0;
    for (const auto& frame : r.frames) {
        const double reference = exact(frame.time);
        error = std::max(error, std::abs(got(frame) - reference));
        top = std::max(top, std::abs(reference));
    }
    return {error, top};
}

double middle(const fem::core::TransientFrame& frame)
{
    return frame.state.displacements[kParts / 2].y();
}

} // namespace

TEST_CASE("NFR-034-01: a beam on two supports under a sudden uniform load", "[core][transient]")
{
    // w(x, t) = sum over odd n of 4 q L^4 / (pi^5 n^5 E I) sin(n pi x / L)
    // (1 - cos w_n t); the moment, E I w'' with the sign of the analysis.
    const Model model = beam();
    const double q = -1e4;
    const double period = 2.0 * kPi / omegaOf(1);
    const auto method = GENERATE(TimeIntegration::Newmark, TimeIntegration::Modal);
    const auto r = solved(model, {uniform(model, q, {.kind = TimeFunction::Kind::Step})},
                          {.method = method,
                           .duration = 2.0 * period,
                           // Mode 5, 1/125 of the moment, is 25 times as fast
                           // as the first: a coarse step gets it out of phase.
                           .step = period / 2000.0,
                           .outputEvery = 20,
                           .modes = 6});
    const auto series = [q](double t, int power, double scale) {
        double sum = 0.0;
        for (int n = 1; n < 200; n += 2) {
            const double sign = n % 4 == 1 ? 1.0 : -1.0;
            sum += sign * scale * q / std::pow(n, power) * (1.0 - std::cos(omegaOf(n) * t));
        }
        return sum;
    };
    const auto [error, top] = compare(r, middle, [&](double t) {
        return series(t, 5, 4.0 * std::pow(kLength, 4) / (std::pow(kPi, 5) * kE * kIz));
    });
    INFO("deflection: " << error / top);
    CHECK(error <= 0.01 * top);
    const auto [momentError, moment] = compare(
        r,
        [](const auto& f) {
            return f.time == 0.0 ? 0.0 : f.state.beams[(kParts / 2) - 1]->end().mz;
        },
        [&](double t) {
            return t == 0.0 ? 0.0 : -series(t, 3, 4.0 * kLength * kLength / std::pow(kPi, 3));
        });
    INFO("moment: " << momentError / moment);
    CHECK(momentError <= 0.01 * moment);
    CHECK(std::abs(r.peak.value + top) <= 0.01 * top);
    CHECK(r.peak.node == kParts / 2);
}

TEST_CASE("NFR-034-01: a beam on two supports shaken by an earthquake of one wave",
          "[core][transient]")
{
    // Relative to the base: a uniform load -m a_g(t). Each mode of the series
    // under a = sin(p t) from rest.
    const Model model = beam();
    const double p = 0.6 * omegaOf(1);
    const double top = 2.0;
    for (const auto method : {TimeIntegration::Newmark, TimeIntegration::Modal}) {
        const auto r =
            solved(model, {},
                   {.method = method,
                    .duration = 2.0 * kPi / p,
                    .step = 2.0 * kPi / p / 500.0,
                    .outputEvery = 5,
                    .modes = 5,
                    .ground = GroundMotion{.acceleration = Vec(0, top, 0),
                                           .function = {.kind = TimeFunction::Kind::Harmonic,
                                                        .frequency = p / (2.0 * kPi)}}});
        const auto [error, scale] = compare(r, middle, [&](double t) {
            double sum = 0.0;
            for (int n = 1; n < 100; n += 2) {
                const double w = omegaOf(n);
                const double sign = n % 4 == 1 ? 1.0 : -1.0;
                sum -= sign * 4.0 * top / (n * kPi) / (w * w - p * p) *
                       (std::sin(p * t) - p / w * std::sin(w * t));
            }
            return sum;
        });
        INFO("error " << error / scale);
        CHECK(error <= 0.01 * scale);
    }
}

TEST_CASE("NFR-034-01: the order of Newmark on a beam, against its own modes", "[core][transient]")
{
    // The same mesh by the exact integration of every mode, so that only the
    // error of the time is left.
    const Model model = beam();
    const double period = 2.0 * kPi / omegaOf(1);
    const auto part =
        uniform(model, -1e4, {.kind = TimeFunction::Kind::HalfSine, .duration = period});
    const auto reference = solved(model, {part},
                                  {.method = TimeIntegration::Modal,
                                   .duration = period,
                                   .step = period / 3200.0,
                                   .outputEvery = 32,
                                   .modes = 200});
    std::vector<double> errors;
    for (const int every : {1, 2, 4}) {
        const auto r =
            solved(model, {part},
                   {.duration = period, .step = period / (100.0 * every), .outputEvery = every});
        REQUIRE(r.frames.size() == reference.frames.size());
        double error = 0.0;
        for (std::size_t i = 0; i < r.frames.size(); ++i) {
            error = std::max(error, std::abs(middle(r.frames[i]) - middle(reference.frames[i])));
        }
        errors.push_back(error);
    }
    for (std::size_t i = 1; i < errors.size(); ++i) {
        const double order = std::log2(errors[i - 1] / errors[i]);
        INFO("order " << order);
        CHECK(order >= 1.9);
    }
}
