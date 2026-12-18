// Feature 023, T12 (NFR-023-01, 02, 03): the quality of the elements of a
// mesh. Not part of ctest: run it on a Release build.
//
// Usage: bench_quality
// Measured, the best of three:
//   - computeQuality of 1 million Quad4 (limit 0.5 s), on all cores and on one;
//   - computeQuality of about 1 million Tet4 (limit 1 s), likewise;
//   - a change of metric on 1 million elements: the values and the marks
//     from the quality, then the colors (render::qualityColors) (limit 0.2 s);
//   - the memory of the quality per element (limit 16 bytes).

#include <fem/core/element_type.hpp>
#include <fem/core/mesh.hpp>
#include <fem/core/mesh_builder.hpp>
#include <fem/core/mesh_surface.hpp>
#include <fem/mesher/mesh_quality.hpp>
#include <fem/render/mesh_scene.hpp>
#include <fem/render/quality_display.hpp>

#include <Eigen/Core>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <exception>
#include <functional>
#include <limits>
#include <memory>
#include <stdexcept>
#include <utility>
#include <vector>

namespace {

using Clock = std::chrono::steady_clock;
using fem::core::ElementType;
using fem::core::ExternalId;

double millisSince(Clock::time_point start)
{
    return std::chrono::duration<double, std::milli>(Clock::now() - start).count();
}

double bestOfThree(const std::function<double()>& once)
{
    double best = std::numeric_limits<double>::infinity();
    for (int run = 0; run < 3; ++run) {
        best = std::min(best, once());
    }
    return best;
}

void check(bool ok, const char* what)
{
    if (!ok) {
        throw std::runtime_error(what);
    }
}

// A jittered grid of n x n Quad4 in z = 0.
fem::core::Mesh quadGrid(int n)
{
    fem::core::MeshBuilder builder;
    const auto side = static_cast<std::size_t>(n) + 1;
    builder.reserveNodes(side * side);
    builder.reserveElements(ElementType::Quad4,
                            static_cast<std::size_t>(n) * static_cast<std::size_t>(n));
    for (int j = 0; j <= n; ++j) {
        for (int i = 0; i <= n; ++i) {
            const double jitter = 0.2 * std::sin((13.0 * i) + (7.0 * j));
            check(builder
                      .addNode((static_cast<ExternalId>(j) * (n + 1)) + i + 1,
                               Eigen::Vector3d(i + jitter, j - (0.5 * jitter), 0.0))
                      .has_value(),
                  "addNode");
        }
    }
    ExternalId id = 1;
    for (int j = 0; j < n; ++j) {
        for (int i = 0; i < n; ++i) {
            const ExternalId a = (static_cast<ExternalId>(j) * (n + 1)) + i + 1;
            const std::array<ExternalId, 4> nodes = {a, a + 1, a + n + 2, a + n + 1};
            check(builder.addElement(ElementType::Quad4, id++, nodes).has_value(), "addElement");
        }
    }
    auto mesh = builder.build();
    check(mesh.has_value(), "build");
    return std::move(*mesh);
}

// n^3 cubes, six Tet4 each, sharing the diagonal 0-6 of the cube.
fem::core::Mesh tetGrid(int n)
{
    fem::core::MeshBuilder builder;
    const auto side = static_cast<std::size_t>(n) + 1;
    builder.reserveNodes(side * side * side);
    builder.reserveElements(ElementType::Tet4, 6 * static_cast<std::size_t>(n) *
                                                   static_cast<std::size_t>(n) *
                                                   static_cast<std::size_t>(n));
    const auto nodeId = [&](int i, int j, int k) {
        return (((static_cast<ExternalId>(k) * (n + 1)) + j) * (n + 1)) + i + 1;
    };
    for (int k = 0; k <= n; ++k) {
        for (int j = 0; j <= n; ++j) {
            for (int i = 0; i <= n; ++i) {
                const double jitter = 0.1 * std::sin((13.0 * i) + (7.0 * j) + (3.0 * k));
                check(builder
                          .addNode(nodeId(i, j, k),
                                   Eigen::Vector3d(i + jitter, j - jitter, k + (0.5 * jitter)))
                          .has_value(),
                      "addNode");
            }
        }
    }
    constexpr std::array<std::array<int, 4>, 6> kTets = {
        {{0, 1, 2, 6}, {0, 2, 3, 6}, {0, 3, 7, 6}, {0, 7, 4, 6}, {0, 4, 5, 6}, {0, 5, 1, 6}}};
    constexpr std::array<std::array<int, 3>, 8> kCorner = {
        {{0, 0, 0}, {1, 0, 0}, {1, 1, 0}, {0, 1, 0}, {0, 0, 1}, {1, 0, 1}, {1, 1, 1}, {0, 1, 1}}};
    ExternalId id = 1;
    for (int k = 0; k < n; ++k) {
        for (int j = 0; j < n; ++j) {
            for (int i = 0; i < n; ++i) {
                std::array<ExternalId, 8> cube{};
                for (std::size_t c = 0; c < 8; ++c) {
                    cube.at(c) =
                        nodeId(i + kCorner.at(c)[0], j + kCorner.at(c)[1], k + kCorner.at(c)[2]);
                }
                for (const auto& t : kTets) {
                    const std::array<ExternalId, 4> nodes = {
                        cube.at(static_cast<std::size_t>(t[0])),
                        cube.at(static_cast<std::size_t>(t[1])),
                        cube.at(static_cast<std::size_t>(t[2])),
                        cube.at(static_cast<std::size_t>(t[3]))};
                    check(builder.addElement(ElementType::Tet4, id++, nodes).has_value(),
                          "addElement");
                }
            }
        }
    }
    auto mesh = builder.build();
    check(mesh.has_value(), "build");
    return std::move(*mesh);
}

void timeQuality(const fem::core::Mesh& mesh, const char* what, double limit)
{
    const auto once = [&](int threads) {
        const auto start = Clock::now();
        const auto quality = fem::mesher::computeQuality(mesh, {}, threads);
        const double ms = millisSince(start);
        check(quality.has_value(), "computeQuality");
        return ms;
    };
    const double all = bestOfThree([&] { return once(0); });
    const double single = bestOfThree([&] { return once(1); });
    std::printf("computeQuality, %d %s: %.0f ms on all cores, %.0f ms on one (limit %.0f)\n",
                mesh.elementCount(), what, all, single, limit);
}

// NFR-023-02: what the app does when the metric changes.
void timeMetricChange(const fem::core::Mesh& mesh)
{
    const auto computed = fem::mesher::computeQuality(mesh);
    check(computed.has_value(), "computeQuality");
    // NOLINTNEXTLINE(bugprone-unchecked-optional-access): checked just above.
    const fem::mesher::MeshQuality& quality = computed.value();
    const std::vector<fem::render::Rgba> base(quality.elements.size(), 0x00C8C8C8U);
    const fem::mesher::QualityLimits limits;
    const double ms = bestOfThree([&] {
        const auto start = Clock::now();
        const auto metric = fem::mesher::QualityMetric::MinAngle;
        auto values = std::make_shared<std::vector<float>>();
        auto marks = std::make_shared<std::vector<fem::render::QualityMark>>();
        values->reserve(quality.elements.size());
        marks->reserve(quality.elements.size());
        double worst = std::numeric_limits<double>::infinity();
        double best = -std::numeric_limits<double>::infinity();
        for (const fem::mesher::ElementQuality& q : quality.elements) {
            const float v = q.value(metric);
            values->push_back(v);
            marks->push_back(fem::mesher::isInverted(q) ? fem::render::QualityMark::Inverted
                             : fem::mesher::isPoor(q, 2, metric, limits)
                                 ? fem::render::QualityMark::Poor
                                 : fem::render::QualityMark::None);
            if (std::isfinite(v)) {
                worst = std::min(worst, static_cast<double>(v));
                best = std::max(best, static_cast<double>(v));
            }
        }
        const fem::render::QualityDisplay display{
            .values = values, .marks = marks, .worst = worst, .best = best, .highlight = true};
        const auto colors =
            fem::render::qualityColors(display, fem::render::ColorMode::ByQuality, base);
        const double elapsed = millisSince(start);
        check(colors.size() == quality.elements.size(), "qualityColors");
        return elapsed;
    });
    std::printf("metric change on %d elements: %.0f ms (limit 200)\n", mesh.elementCount(), ms);
}

// REQ-023-20 (design §10): the view of a mesh checks the stop between its
// steps, so a cancel during it waits at most for the longest step.
void timeScene(const fem::core::Mesh& mesh)
{
    const auto shared = std::make_shared<const fem::core::Mesh>(mesh);
    const double ms = bestOfThree([&] {
        const auto start = Clock::now();
        const auto scene = fem::render::buildMeshScene(shared);
        const double elapsed = millisSince(start);
        check(scene != nullptr, "buildMeshScene");
        return elapsed;
    });
    const double surface = bestOfThree([&] {
        const auto start = Clock::now();
        const auto extracted = fem::core::extractSurface(mesh, nullptr);
        const double elapsed = millisSince(start);
        check(!extracted.faces2d.empty(), "extractSurface");
        return elapsed;
    });
    std::printf("its longest step, extractSurface: %.0f ms (a cancel waits up to it; limit 500)\n",
                surface);
    std::printf("buildMeshScene of %d elements: %.0f ms, stopped between its steps\n",
                mesh.elementCount(), ms);
}

} // namespace

int main()
{
    try {
        std::printf("quality per element: %zu bytes (limit 16)\n",
                    sizeof(fem::mesher::ElementQuality));
        const fem::core::Mesh quads = quadGrid(1000);
        timeQuality(quads, "Quad4", 500.0);
        timeMetricChange(quads);
        timeScene(quads);
        const fem::core::Mesh tets = tetGrid(55); // 998 250 Tet4
        timeQuality(tets, "Tet4", 1000.0);
        return 0;
    } catch (const std::exception& error) {
        std::fprintf(stderr, "bench_quality: %s\n", error.what());
        return 1;
    }
}
