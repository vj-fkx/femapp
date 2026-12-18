// Measures the 2D elasticity analysis (NFR-024-01). Not part of ctest: run it
// on a Release build.
//
// Usage: bench_elasticity_2d [cells per side (default 316: ~100 000 Quad4)]
//   - a square plane stress plate of Quad4 (QM6), held on the left edge and
//     pulled and sheared on the right one; runLinearStatic with all threads
//     (validation, assembly, factorization, solution and stresses);
//   - the nodal and per-element von Mises fields of the result.

#include <fem/core/mesh_builder.hpp>
#include <fem/core/model.hpp>
#include <fem/core/plane_fields.hpp>
#include <fem/core/static_analysis.hpp>

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <memory>
#include <string>
#include <vector>

namespace {

using Clock = std::chrono::steady_clock;

double secondsSince(Clock::time_point start)
{
    return std::chrono::duration<double>(Clock::now() - start).count();
}

int fail(const std::string& message)
{
    std::fprintf(stderr, "%s\n", message.c_str());
    return EXIT_FAILURE;
}

int run(int argc, char** argv)
{
    using namespace fem::core;
    const int n = argc > 1 ? std::atoi(argv[1]) : 316;
    if (n < 1) {
        return fail("cells per side must be positive");
    }
    const auto start = Clock::now();
    MeshBuilder builder;
    const auto nodeId = [n](int i, int j) { return ExternalId{i} + (ExternalId{j} * (n + 1)) + 1; };
    for (int j = 0; j <= n; ++j) {
        for (int i = 0; i <= n; ++i) {
            if (!builder.addNode(nodeId(i, j), Eigen::Vector3d(1.0 * i / n, 1.0 * j / n, 0.0))) {
                return fail("node");
            }
        }
    }
    std::vector<ElementHandle> plate;
    plate.reserve(static_cast<std::size_t>(n) * static_cast<std::size_t>(n));
    std::vector<ElementSide> right;
    ExternalId id = 1;
    for (int j = 0; j < n; ++j) {
        for (int i = 0; i < n; ++i) {
            const std::vector<ExternalId> nodes = {nodeId(i, j), nodeId(i + 1, j),
                                                   nodeId(i + 1, j + 1), nodeId(i, j + 1)};
            auto handle = builder.addElement(ElementType::Quad4, id, nodes);
            if (!handle) {
                return fail(handle.error().message);
            }
            plate.push_back(*handle);
            if (i == n - 1) {
                right.push_back({.element = id, .side = 1});
            }
            ++id;
        }
    }
    if (!builder.addGroup("plate", 2, plate)) {
        return fail("group");
    }
    auto mesh = builder.build();
    if (!mesh) {
        return fail(mesh.error().message);
    }
    Model model;
    model.mesh = std::make_shared<const Mesh>(std::move(*mesh));
    model.materials.push_back({.name = "Steel",
                               .youngsModulus = 210e3,
                               .poissonsRatio = 0.3,
                               .density = {},
                               .thermalExpansion = {},
                               .conductivity = {},
                               .specificHeat = {}});
    model.planeAssignments.push_back({.elements = GroupRef{"plate"},
                                      .state = PlaneState::PlaneStress,
                                      .material = "Steel",
                                      .thickness = 0.01,
                                      .quad = QuadFormulation::IncompatibleModes});
    std::vector<ExternalId> left;
    for (int j = 0; j <= n; ++j) {
        left.push_back(nodeId(0, j));
    }
    model.restraints.push_back({.nodes = NodeIds{left}, .dof = DofType::U, .value = 0.0});
    model.restraints.push_back({.nodes = NodeIds{left}, .dof = DofType::V, .value = 0.0});
    model.edgeLoads.push_back(
        {.sides = right,
         .axes = EdgeAxes::Global,
         .start = std::vector<Eigen::Vector2d>(right.size(), Eigen::Vector2d(100.0, -10.0)),
         .end = std::vector<Eigen::Vector2d>(right.size(), Eigen::Vector2d(100.0, -10.0))});
    const double built = secondsSince(start);

    const auto analysis = Clock::now();
    auto result = runLinearStatic(model);
    const double solved = secondsSince(analysis);
    if (!result) {
        return fail(result.error().message);
    }
    const auto fields = Clock::now();
    const PlaneCorners corners = planeCorners(*result);
    const double cornersTime = secondsSince(fields);
    const auto nodal = Clock::now();
    const PlaneField averaged =
        planeField(*result, corners, ResultQuantity::VonMises, Averaging::Nodal);
    const double nodalTime = secondsSince(nodal);
    const auto element = Clock::now();
    const PlaneField raw =
        planeField(*result, corners, ResultQuantity::VonMises, Averaging::Element);
    const double elementTime = secondsSince(element);

    std::printf("Quad4 plane stress plate: %d x %d = %d elements, %d nodes\n", n, n,
                model.mesh->elementCount(), model.mesh->nodeCount());
    std::printf("mesh and model:                            %.3f s\n", built);
    std::printf("runLinearStatic (all threads):             %.3f s (NFR-024-01: <= 10 s)\n",
                solved);
    std::printf("planeCorners:                              %.3f s\n", cornersTime);
    std::printf("planeField von Mises, nodal average:       %.3f s (max %.4g)\n", nodalTime,
                averaged.max.value);
    std::printf("planeField von Mises, per element:         %.3f s (max %.4g)\n", elementTime,
                raw.max.value);
    std::printf("switch nodal <-> element:                  <= %.3f s (NFR-024-01: <= 0.5 s)\n",
                nodalTime > elementTime ? nodalTime : elementTime);
    return EXIT_SUCCESS;
}

} // namespace

int main(int argc, char** argv)
{
    try {
        return run(argc, argv);
    } catch (const std::exception& error) {
        std::fprintf(stderr, "bench_elasticity_2d: %s\n", error.what());
        return EXIT_FAILURE;
    }
}
