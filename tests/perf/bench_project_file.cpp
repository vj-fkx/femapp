// Measures the project file (NFR-014-01, 02): the io module alone, without
// the interface (the 10 ms timer comes with the job). The limits are for the
// binary format; the text one is measured for information only. Not part of
// ctest: run it on a Release build.
//
// Usage: bench_project_file [file.femapp] [bays] [storeys]
//   N01: a drawing of 100 000 lines and a structured mesh of more than
//        1 million Tet4 (the case of NFR-005-02), written in binary to
//        `file.femapp` when given.
//   N02: the frame of bench_line_mesh with the document of bench_setup,
//        meshed, and the linear result of its combination.

#include "analysis_building.hpp"

#include <fem/core/mesh_builder.hpp>
#include <fem/io/project.hpp>
#include <fem/mesher/line_mesher.hpp>
#include <fem/setup/analysis.hpp>

#include <algorithm>
#include <array>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <fstream>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace {

using Clock = std::chrono::steady_clock;

double secondsSince(Clock::time_point start)
{
    return std::chrono::duration<double>(Clock::now() - start).count();
}

// `count` lines on a square grid of the work plane.
fem::geom::Drawing lines(int count)
{
    fem::geom::Drawing drawing;
    fem::geom::DrawingEdit edit;
    const int side = 317; // 317^2 > 100 000
    for (int n = 0; n < count; ++n) {
        const double x = n % side;
        const int row = n / side;
        const auto y = static_cast<double>(row);
        edit.added.push_back(
            {.id = drawing.nextId(),
             .shape = fem::geom::LineEntity{.start = fem::geom::Vec3(x, y, 0),
                                            .end = fem::geom::Vec3(x + 0.8, y + 0.3, 0)}});
    }
    drawing.apply(edit);
    return drawing;
}

// A cube of n^3 cells, each split into 6 Tet4 along its main diagonal.
std::shared_ptr<const fem::core::Mesh> tetCube(int n)
{
    fem::core::MeshBuilder builder;
    const int side = n + 1;
    const auto id = [side](int i, int j, int k) {
        return 1 + i + fem::core::ExternalId{side} * (j + fem::core::ExternalId{side} * k);
    };
    builder.reserveNodes(static_cast<std::size_t>(side) * side * side);
    for (int k = 0; k < side; ++k) {
        for (int j = 0; j < side; ++j) {
            for (int i = 0; i < side; ++i) {
                if (!builder.addNode(id(i, j, k), Eigen::Vector3d(i, j, k))) {
                    throw std::runtime_error("node");
                }
            }
        }
    }
    builder.reserveElements(fem::core::ElementType::Tet4, std::size_t{6} * n * n * n);
    constexpr std::array<std::array<int, 3>, 6> kOrders{
        {{0, 1, 2}, {0, 2, 1}, {1, 0, 2}, {1, 2, 0}, {2, 0, 1}, {2, 1, 0}}};
    fem::core::ExternalId element = 1;
    for (int k = 0; k < n; ++k) {
        for (int j = 0; j < n; ++j) {
            for (int i = 0; i < n; ++i) {
                for (const auto& order : kOrders) {
                    std::array<int, 3> at{i, j, k};
                    std::array<fem::core::ExternalId, 4> nodes{};
                    nodes[0] = id(at[0], at[1], at[2]);
                    for (int step = 0; step < 3; ++step) {
                        ++at[static_cast<std::size_t>(order[static_cast<std::size_t>(step)])];
                        nodes[static_cast<std::size_t>(step) + 1] = id(at[0], at[1], at[2]);
                    }
                    if (!builder.addElement(fem::core::ElementType::Tet4, element++, nodes)) {
                        throw std::runtime_error("element");
                    }
                }
            }
        }
    }
    auto built = builder.build();
    if (!built) {
        throw std::runtime_error(built.error().message);
    }
    return std::make_shared<const fem::core::Mesh>(std::move(*built));
}

// Writes and reads `project` in `format`, best of `runs`; returns the file.
// A limit of 0 is for information only.
std::string measure(const char* name, const fem::io::Project& project,
                    fem::io::ProjectFormat format, double limit, int runs)
{
    const bool binary = format == fem::io::ProjectFormat::Binary;
    double bestWrite = 1e300;
    double bestRead = 1e300;
    std::string text;
    for (int run = 0; run < runs; ++run) {
        auto start = Clock::now();
        text = fem::io::writeProject(project, "bench", format);
        bestWrite = std::min(bestWrite, secondsSince(start));
        start = Clock::now();
        const auto read = fem::io::readProject(text);
        bestRead = std::min(bestRead, secondsSince(start));
        if (!read) {
            std::fprintf(stderr, "%s: read failed at %s: %s\n", name, read.error().where.c_str(),
                         read.error().detail.c_str());
            std::exit(1);
        }
    }
    std::printf("%s %s: %.1f MB; write %.3f s, read %.3f s (best of %d)\n", name,
                binary ? "binary" : "text", static_cast<double>(text.size()) / 1e6, bestWrite,
                bestRead, runs);
    if (limit > 0) {
        std::printf("  target <= %.0f s each: %s\n", limit,
                    bestWrite <= limit && bestRead <= limit ? "met" : "NOT met");
    }
    return text;
}

int run(int argc, char** argv)
{
    const char* output = argc > 1 ? argv[1] : nullptr;
    const int bays = argc > 2 ? std::atoi(argv[2]) : 26;
    const int storeys = argc > 3 ? std::atoi(argv[3]) : 24;

    // N01
    {
        auto start = Clock::now();
        fem::io::Project project;
        project.drawing = lines(100'000);
        const auto mesh = tetCube(56);
        project.meshes.push_back({.mesh = mesh, .map = nullptr});
        project.mesh = 0;
        project.meshGeneration = 1;
        std::printf("N01: %zu lines, %d nodes, %d Tet4; built in %.2f s\n", project.drawing.size(),
                    mesh->nodeCount(), mesh->elementCount(), secondsSince(start));
        const std::string text = measure("N01", project, fem::io::ProjectFormat::Binary, 5.0, 3);
        (void)measure("N01", project, fem::io::ProjectFormat::Text, 0.0, 1);
        if (output != nullptr) {
            std::ofstream file(output, std::ios::binary);
            file.write(text.data(), static_cast<std::streamsize>(text.size()));
            std::printf("  written to %s\n", output);
        }
    }

    // N02
    {
        auto start = Clock::now();
        fem::perf::Building building;
        fem::perf::build(building, bays, storeys);
        fem::setup::Document document;
        const fem::setup::ItemId uls = fem::perf::prepare(document, building);
        auto meshed = fem::mesher::meshLines(building.drawing);
        if (!meshed) {
            std::fprintf(stderr, "meshing failed\n");
            return 1;
        }
        fem::setup::MeshContext context;
        context.mesh = std::make_shared<const fem::core::Mesh>(std::move(meshed->mesh));
        context.map = std::make_shared<const fem::mesher::LineMeshMap>(std::move(meshed->map));
        context.generation = 1;
        context.drawingRevision = building.drawing.revision();
        const fem::setup::CaseOutcome outcome =
            fem::setup::runCase(document, building.drawing, context, uls, {});
        if (!outcome.result) {
            std::fprintf(stderr, "the analysis failed\n");
            return 1;
        }
        fem::io::Project project;
        project.drawing = std::move(building.drawing);
        project.document = std::move(document);
        project.meshes.push_back({.mesh = context.mesh, .map = context.map});
        project.mesh = 0;
        project.meshGeneration = 1;
        project.meshCurrent = true;
        project.results.push_back({.result = *outcome.result, .current = true});
        std::printf("N02: %zu pieces, %d elements; meshed and analysed in %.1f s\n",
                    project.drawing.size(), context.mesh->elementCount(), secondsSince(start));
        (void)measure("N02", project, fem::io::ProjectFormat::Binary, 2.0, 3);
        (void)measure("N02", project, fem::io::ProjectFormat::Text, 0.0, 1);
    }
    return 0;
}

} // namespace

int main(int argc, char** argv)
{
    try {
        return run(argc, argv);
    } catch (const std::exception& error) {
        std::fprintf(stderr, "%s\n", error.what());
        return 1;
    }
}
