// Measures the 3D elasticity analysis (NFR-025-01, NFR-028-03). Not part of
// ctest: run it on a Release build.
//
// Usage: bench_elasticity_3d [cells per side (default 68: ~1 million dofs)]
//                            [auto | direct | iterative | both (default auto)]
//                            [hex8 | hex20 | tet4 | tet10 (default hex8)]
//                            [threads (default 0: all cores)] [gpu]
//                            [cancel=<seconds>]
//   - a unit cube of n^3 cells (Hex8 with incompatible modes, Hex20 with the
//     full rule, or 6 Tet4 / Tet10 per cell), held on its bottom face and
//     loaded by a pressure on its top face; runLinearStatic with the threads
//     and the solver asked for (both: the direct and then the iterative
//     solver, to find where the iterative one becomes faster,
//     kIterativeThreshold);
//   - the time of each stage from the solver report, the assembly time per
//     dof, and the peak memory of the process (Windows).
//   Comparable dof counts (~0.5 million): hex8 55, tet4 55, hex20 35, tet10 28.

#include "gpu_option.hpp"

#include <fem/core/element_type.hpp>
#include <fem/core/mesh_builder.hpp>
#include <fem/core/mesh_surface.hpp>
#include <fem/core/model.hpp>
#include <fem/core/solid_fields.hpp>
#include <fem/core/static_analysis.hpp>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <exception>
#include <memory>
#include <span>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#ifdef _WIN32
#define WIN32_LEAN_AND_MEAN
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
// windows.h must come before psapi.h.
#include <psapi.h>
#endif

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

double peakMemoryGb()
{
#ifdef _WIN32
    PROCESS_MEMORY_COUNTERS counters{};
    if (GetProcessMemoryInfo(GetCurrentProcess(), &counters, sizeof(counters)) != 0) {
        return static_cast<double>(counters.PeakWorkingSetSize) / (1024.0 * 1024.0 * 1024.0);
    }
#endif
    return -1.0;
}

void printReport(const char* name, const fem::core::StaticResult::SolverReport& report,
                 double total)
{
    std::printf("%s: %s, %lld dofs, %d iterations, residual %.2e\n", name,
                report.iterative ? "iterative" : "direct", static_cast<long long>(report.dofs),
                report.iterations, report.residual);
    std::printf("  device: %s %s\n", report.device.empty() ? "processor" : report.device.c_str(),
                report.fallback.c_str());
    std::printf("  assembly %.2f s (%.3f us per dof), factorization %.2f s, solution %.2f s, "
                "recovery %.2f s, total %.2f s\n",
                report.assembly,
                report.dofs > 0 ? 1e6 * report.assembly / static_cast<double>(report.dofs) : 0.0,
                report.factorization, report.solution, report.recovery, total);
}

using Grid = std::array<int, 3>;

// The cube's elements as grid points (spacing 1 / (s n), s = 2 for the
// quadratic types): the vertices from the cell, the mid nodes at the middle
// of the vertex pair that has their reference coordinates as its middle.
class CubeMesh
{
public:
    CubeMesh(fem::core::ElementType type, int n)
        : m_type(type)
        , m_info(fem::core::elementTypeInfo(type))
        , m_n(n)
        , m_step(m_info.order == 2 ? 2 : 1)
        , m_side((m_step * n) + 1)
    {
        const auto reference = fem::core::referenceNodeCoordinates(type);
        for (int k = m_info.vertexCount; k < m_info.nodeCount; ++k) {
            const auto& r = reference[static_cast<std::size_t>(k)];
            for (int a = 0; a < m_info.vertexCount; ++a) {
                for (int b = a + 1; b < m_info.vertexCount; ++b) {
                    const auto& ra = reference[static_cast<std::size_t>(a)];
                    const auto& rb = reference[static_cast<std::size_t>(b)];
                    double gap = 0.0;
                    for (std::size_t c = 0; c < 3; ++c) {
                        gap = std::max(gap, std::abs((0.5 * (ra[c] + rb[c])) - r[c]));
                    }
                    if (gap < 1e-9) {
                        m_mids.emplace_back(a, b);
                    }
                }
            }
        }
    }

    [[nodiscard]] bool valid() const
    {
        return static_cast<int>(m_mids.size()) == m_info.nodeCount - m_info.vertexCount;
    }
    [[nodiscard]] int side() const { return m_side; }
    [[nodiscard]] fem::core::ExternalId id(const Grid& g) const
    {
        return fem::core::ExternalId{g[0]} + (fem::core::ExternalId{g[1]} * m_side) +
               (fem::core::ExternalId{g[2]} * m_side * m_side) + 1;
    }

    // Calls visit(nodes) for every element, nodes as grid points.
    template <class Visit>
    void forEach(Visit&& visit) const
    {
        std::vector<Grid> nodes(static_cast<std::size_t>(m_info.nodeCount));
        const auto reference = fem::core::referenceNodeCoordinates(m_type);
        const bool tet = m_info.family == fem::core::ElementFamily::Tetrahedron;
        static constexpr std::array<std::array<int, 3>, 6> kOrders = {
            {{0, 1, 2}, {0, 2, 1}, {1, 0, 2}, {1, 2, 0}, {2, 0, 1}, {2, 1, 0}}};
        for (int k = 0; k < m_n; ++k) {
            for (int j = 0; j < m_n; ++j) {
                for (int i = 0; i < m_n; ++i) {
                    const Grid cell = {i, j, k};
                    if (!tet) {
                        for (int v = 0; v < m_info.vertexCount; ++v) {
                            const auto& r = reference[static_cast<std::size_t>(v)];
                            for (std::size_t c = 0; c < 3; ++c) {
                                nodes[static_cast<std::size_t>(v)][c] =
                                    m_step * (cell[c] + (r[c] > 0.0 ? 1 : 0));
                            }
                        }
                        finish(nodes);
                        visit(std::span<const Grid>(nodes));
                        continue;
                    }
                    // Six tetrahedra around the cell's diagonal (Kuhn).
                    for (const auto& order : kOrders) {
                        Grid corner = cell;
                        nodes[0] = scaled(corner);
                        for (std::size_t v = 0; v < 3; ++v) {
                            ++corner[static_cast<std::size_t>(order[v])];
                            nodes[v + 1] = scaled(corner);
                        }
                        if (signedVolume(nodes) < 0) {
                            std::swap(nodes[1], nodes[2]);
                        }
                        finish(nodes);
                        visit(std::span<const Grid>(nodes));
                    }
                }
            }
        }
    }

private:
    [[nodiscard]] Grid scaled(const Grid& g) const
    {
        return {m_step * g[0], m_step * g[1], m_step * g[2]};
    }

    static long long signedVolume(const std::vector<Grid>& v)
    {
        const auto d = [&](std::size_t a, std::size_t c) {
            return static_cast<long long>(v[a][c] - v[0][c]);
        };
        return (d(1, 0) * ((d(2, 1) * d(3, 2)) - (d(2, 2) * d(3, 1)))) -
               (d(1, 1) * ((d(2, 0) * d(3, 2)) - (d(2, 2) * d(3, 0)))) +
               (d(1, 2) * ((d(2, 0) * d(3, 1)) - (d(2, 1) * d(3, 0))));
    }

    void finish(std::vector<Grid>& nodes) const
    {
        for (std::size_t m = 0; m < m_mids.size(); ++m) {
            const auto [a, b] = m_mids[m];
            Grid& g = nodes[static_cast<std::size_t>(m_info.vertexCount) + m];
            for (std::size_t c = 0; c < 3; ++c) {
                g[c] = (nodes[static_cast<std::size_t>(a)][c] +
                        nodes[static_cast<std::size_t>(b)][c]) /
                       2;
            }
        }
    }

    fem::core::ElementType m_type;
    const fem::core::ElementTypeInfo& m_info;
    int m_n;
    int m_step;
    int m_side;
    std::vector<std::pair<int, int>> m_mids;
};

int run(int argc, char** argv)
{
    using namespace fem::core;
    StaticOptions common;
    fem::perf::takeGpu(argc, argv, common);
    // REQ-038-12: "cancel=<seconds>", last: cancels then and prints the delay.
    double cancelAt = 0.0;
    if (argc > 1 && std::strncmp(argv[argc - 1], "cancel=", 7) == 0) {
        cancelAt = std::atof(argv[argc - 1] + 7);
        --argc;
    }
    const int n = argc > 1 ? std::atoi(argv[1]) : 68;
    if (n < 1) {
        return fail("cells per side must be positive");
    }
    const char* mode = argc > 2 ? argv[2] : "auto";
    const std::string typeName = argc > 3 ? argv[3] : "hex8";
    const int threads = argc > 4 ? std::atoi(argv[4]) : 0;
    ElementType type = ElementType::Hex8;
    if (typeName == "hex20") {
        type = ElementType::Hex20;
    } else if (typeName == "tet4") {
        type = ElementType::Tet4;
    } else if (typeName == "tet10") {
        type = ElementType::Tet10;
    } else if (typeName != "hex8") {
        return fail("element type must be hex8, hex20, tet4 or tet10");
    }
    const auto start = Clock::now();
    const CubeMesh cube(type, n);
    if (!cube.valid()) {
        return fail("mid nodes");
    }
    const int side = cube.side();
    const int top = side - 1;
    std::vector<std::uint8_t> used(static_cast<std::size_t>(side) * side * side, 0);
    std::size_t elements = 0;
    cube.forEach([&](std::span<const Grid> nodes) {
        for (const Grid& g : nodes) {
            used[static_cast<std::size_t>(cube.id(g) - 1)] = 1;
        }
        ++elements;
    });
    MeshBuilder builder;
    std::vector<ExternalId> bottom;
    for (int k = 0; k < side; ++k) {
        for (int j = 0; j < side; ++j) {
            for (int i = 0; i < side; ++i) {
                const Grid g = {i, j, k};
                if (used[static_cast<std::size_t>(cube.id(g) - 1)] == 0) {
                    continue;
                }
                const double h = 1.0 / (side - 1);
                if (!builder.addNode(cube.id(g), Eigen::Vector3d(h * i, h * j, h * k))) {
                    return fail("node");
                }
                if (k == 0) {
                    bottom.push_back(cube.id(g));
                }
            }
        }
    }
    used = {};
    const ElementTypeInfo& info = elementTypeInfo(type);
    const std::span<const LocalFace> faces = elementFaces(info.family);
    std::vector<ElementHandle> body;
    body.reserve(elements);
    std::vector<ElementFace> loaded;
    ExternalId id = 1;
    std::vector<ExternalId> ids(static_cast<std::size_t>(info.nodeCount));
    std::string error;
    cube.forEach([&](std::span<const Grid> nodes) {
        if (!error.empty()) {
            return;
        }
        for (std::size_t k = 0; k < nodes.size(); ++k) {
            ids[k] = cube.id(nodes[k]);
        }
        auto handle = builder.addElement(type, id, ids);
        if (!handle) {
            error = handle.error().message;
            return;
        }
        body.push_back(*handle);
        for (std::size_t f = 0; f < faces.size(); ++f) {
            bool onTop = true;
            for (std::uint8_t v = 0; v < faces[f].vertexCount; ++v) {
                onTop = onTop && nodes[faces[f].vertices[v]][2] == top;
            }
            if (onTop) {
                loaded.push_back({.element = id, .face = static_cast<int>(f)});
            }
        }
        ++id;
    });
    if (!error.empty()) {
        return fail(error);
    }
    if (!builder.addGroup("body", 3, body)) {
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
    model.solidAssignments.push_back({.elements = GroupRef{"body"},
                                      .material = "Steel",
                                      .hex = HexFormulation::IncompatibleModes,
                                      .integration = Integration::Full});
    for (const DofType dof : {DofType::U, DofType::V, DofType::W}) {
        model.restraints.push_back({.nodes = NodeIds{bottom}, .dof = dof, .value = 0.0});
    }
    const std::size_t loadedFaces = loaded.size();
    FaceLoad load;
    load.faces = std::move(loaded);
    load.kind = FaceLoad::Kind::Pressure;
    load.value = Eigen::Vector3d(10.0, 0.0, 0.0);
    model.faceLoads.push_back(std::move(load));
    std::printf("model: %d^3 cells of %s (%zu elements, %d nodes, %zu loaded faces), built in "
                "%.2f s, %d threads\n",
                n, std::string(info.name).c_str(), body.size(), model.mesh->nodeCount(),
                loadedFaces, secondsSince(start), threads);

    const auto analyse = [&](const char* name, SolverKind kind) -> int {
        StaticOptions options = common;
        options.solver = kind;
        options.threads = threads;
        const auto analysis = Clock::now();
        std::atomic<bool> cancel = false;
        std::thread canceller;
        if (cancelAt > 0.0) {
            options.control.cancel = &cancel;
            canceller = std::thread([&] {
                std::this_thread::sleep_for(std::chrono::duration<double>(cancelAt));
                cancel = true;
            });
        }
        auto result = runLinearStatic(model, options);
        const double total = secondsSince(analysis);
        if (canceller.joinable()) {
            canceller.join();
            std::printf("%s: %s, %.2f s after the cancel at %.2f s\n", name,
                        !result && result.error().cancelled ? "cancelled" : "NOT cancelled",
                        total - cancelAt, cancelAt);
            return EXIT_SUCCESS;
        }
        if (!result) {
            return fail(result.error().message);
        }
        printReport(name, result->solver, total);
        const auto fields = Clock::now();
        const SolidCorners corners = solidCorners(*result);
        const SolidField field =
            solidField(*result, corners, ResultQuantity::VonMises, Averaging::Nodal);
        std::printf("  von Mises (nodal) %.2f s, range %.4g to %.4g\n", secondsSince(fields),
                    field.min.value, field.max.value);
        return EXIT_SUCCESS;
    };
    int status = EXIT_SUCCESS;
    if (std::strcmp(mode, "both") == 0) {
        status = analyse("direct", SolverKind::Direct);
        if (status == EXIT_SUCCESS) {
            status = analyse("iterative", SolverKind::Iterative);
        }
    } else if (std::strcmp(mode, "direct") == 0) {
        status = analyse("direct", SolverKind::Direct);
    } else if (std::strcmp(mode, "iterative") == 0) {
        status = analyse("iterative", SolverKind::Iterative);
    } else {
        status = analyse("auto", SolverKind::Auto);
    }
    std::printf("peak memory: %.2f GB\n", peakMemoryGb());
    return status;
}

} // namespace

int main(int argc, char** argv)
{
    try {
        return run(argc, argv);
    } catch (const std::exception& error) {
        return fail(error.what());
    }
}
