// REQ-028-23 (design §5.6): the time to build the scenes of a quadratic
// result (the outer faces subdivided at levels 2 and 4, their values, the cut
// and the mesh view) for a block of Tet10. Not part of ctest: run it on a
// Release build. No GPU needed.
//
// Usage: bench_quadratic_scene [nx ny nz]   (default 24 24 72: ~250k Tet10)

#include <fem/core/mesh_builder.hpp>
#include <fem/core/mesh_surface.hpp>
#include <fem/core/solid_fields.hpp>
#include <fem/core/static_analysis.hpp>
#include <fem/render/cut_scene.hpp>
#include <fem/render/mesh_scene.hpp>
#include <fem/render/solid_scene.hpp>

#include <Eigen/Core>
#include <algorithm>
#include <array>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <map>
#include <memory>
#include <span>
#include <string>
#include <utility>
#include <vector>

namespace {

using Clock = std::chrono::steady_clock;
using fem::core::ExternalId;

double secondsSince(Clock::time_point start)
{
    return std::chrono::duration<double>(Clock::now() - start).count();
}

// nx x ny x nz unit cubes, each split into six Tet10 around its diagonal
// (Kuhn), the middle nodes shared.
std::shared_ptr<const fem::core::Mesh> tet10Block(int nx, int ny, int nz)
{
    fem::core::MeshBuilder builder;
    const auto vertex = [&](int i, int j, int k) -> ExternalId {
        return i + (nx + 1) * (j + (ny + 1) * k);
    };
    ExternalId next = 0;
    for (int k = 0; k <= nz; ++k) {
        for (int j = 0; j <= ny; ++j) {
            for (int i = 0; i <= nx; ++i) {
                static_cast<void>(builder.addNode(next++, Eigen::Vector3d(i, j, k)));
            }
        }
    }
    std::vector<Eigen::Vector3d> points(static_cast<std::size_t>(next));
    for (int k = 0; k <= nz; ++k) {
        for (int j = 0; j <= ny; ++j) {
            for (int i = 0; i <= nx; ++i) {
                points[static_cast<std::size_t>(vertex(i, j, k))] = Eigen::Vector3d(i, j, k);
            }
        }
    }
    std::map<std::pair<ExternalId, ExternalId>, ExternalId> middles;
    const auto middle = [&](ExternalId a, ExternalId b) {
        const auto key = std::minmax(a, b);
        const auto found = middles.find(key);
        if (found != middles.end()) {
            return found->second;
        }
        const ExternalId id = next++;
        static_cast<void>(builder.addNode(
            id, 0.5 * (points[static_cast<std::size_t>(a)] + points[static_cast<std::size_t>(b)])));
        middles.emplace(key, id);
        return id;
    };
    // Kuhn: the six tetrahedra of Hex8 corners around 0-6.
    constexpr std::array<std::array<int, 4>, 6> kTets = {{
        {0, 1, 2, 6},
        {0, 5, 1, 6},
        {0, 2, 3, 6},
        {0, 3, 7, 6},
        {0, 4, 5, 6},
        {0, 7, 4, 6},
    }};
    // Gmsh Tet10 middles: 0-1, 1-2, 2-0, 3-0, 3-2, 3-1.
    constexpr std::array<std::array<int, 2>, 6> kEdges = {
        {{0, 1}, {1, 2}, {2, 0}, {3, 0}, {3, 2}, {3, 1}}};
    // Every node before the elements (MeshBuilder).
    std::vector<std::array<ExternalId, 10>> elements;
    elements.reserve(std::size_t{6} * static_cast<std::size_t>(nx * ny * nz));
    for (int k = 0; k < nz; ++k) {
        for (int j = 0; j < ny; ++j) {
            for (int i = 0; i < nx; ++i) {
                const std::array<ExternalId, 8> c = {vertex(i, j, k),
                                                     vertex(i + 1, j, k),
                                                     vertex(i + 1, j + 1, k),
                                                     vertex(i, j + 1, k),
                                                     vertex(i, j, k + 1),
                                                     vertex(i + 1, j, k + 1),
                                                     vertex(i + 1, j + 1, k + 1),
                                                     vertex(i, j + 1, k + 1)};
                for (const auto& tet : kTets) {
                    std::array<ExternalId, 10> nodes{};
                    for (std::size_t v = 0; v < 4; ++v) {
                        nodes.at(v) = c.at(static_cast<std::size_t>(tet.at(v)));
                    }
                    for (std::size_t m = 0; m < kEdges.size(); ++m) {
                        nodes.at(4 + m) =
                            middle(nodes.at(static_cast<std::size_t>(kEdges.at(m)[0])),
                                   nodes.at(static_cast<std::size_t>(kEdges.at(m)[1])));
                    }
                    elements.push_back(nodes);
                }
            }
        }
    }
    middles.clear();
    ExternalId element = 1;
    for (const auto& nodes : elements) {
        if (!builder.addElement(fem::core::ElementType::Tet10, element++, nodes)) {
            std::fputs("an element was refused\n", stderr);
            std::exit(EXIT_FAILURE);
        }
    }
    auto mesh = builder.build();
    if (!mesh) {
        std::fprintf(stderr, "%s\n", mesh.error().message.c_str());
        std::exit(EXIT_FAILURE);
    }
    return std::make_shared<const fem::core::Mesh>(std::move(mesh).value());
}

int run(int argc, char** argv)
{
    const std::span<char* const> args(argv, static_cast<std::size_t>(argc));
    const int nx = args.size() > 3 ? std::atoi(args[1]) : 24;
    const int ny = args.size() > 3 ? std::atoi(args[2]) : 24;
    const int nz = args.size() > 3 ? std::atoi(args[3]) : 72;

    auto start = Clock::now();
    fem::core::StaticResult result;
    result.mesh = tet10Block(nx, ny, nz);
    const fem::core::Mesh& mesh = *result.mesh;
    std::printf("mesh            %.3f s: %d Tet10, %d nodes\n", secondsSince(start),
                mesh.elementCount(), mesh.nodeCount());
    result.displacements.resize(static_cast<std::size_t>(mesh.nodeCount()));
    for (std::size_t n = 0; n < result.displacements.size(); ++n) {
        const Eigen::Vector3d p = mesh.nodeCoordinates(static_cast<fem::core::NodeIndex>(n));
        result.displacements[n] = Eigen::Vector3d(0.0, 0.0, 1e-3 * p.x() * p.x());
    }
    fem::core::SolidCorners corners;
    corners.offsets.push_back(0U);
    for (fem::core::ElementIndex e = 0; e < mesh.elementCount(); ++e) {
        corners.elements.push_back(e);
        const auto nodes = mesh.elementNodes(e);
        corners.nodes.insert(corners.nodes.end(), nodes.begin(), nodes.end());
        corners.offsets.push_back(static_cast<std::uint32_t>(corners.nodes.size()));
    }
    fem::core::SolidField field;
    field.values.resize(corners.nodes.size());
    for (std::size_t c = 0; c < field.values.size(); ++c) {
        field.values[c] = static_cast<float>(mesh.nodeCoordinates(corners.nodes[c]).z());
    }

    start = Clock::now();
    const fem::core::MeshSurface surface = fem::core::extractSurface(mesh);
    std::printf("extractSurface  %.3f s: %zu outer faces\n", secondsSince(start),
                surface.faces3d.size());

    for (const int level : {2, 4}) {
        start = Clock::now();
        const auto scene = fem::render::buildSolidScene(result, corners, level);
        const double build = secondsSince(start);
        start = Clock::now();
        const auto values = fem::render::solidValues(*scene, field);
        std::printf("level %d         buildSolidScene %.3f s, solidValues %.3f s: %zu triangles, "
                    "%zu vertices\n",
                    level, build, secondsSince(start), scene->surface().triangleElements().size(),
                    values->size());
    }

    start = Clock::now();
    const fem::render::CutPlane plane{.point = Eigen::Vector3d(0.5 * nx + 0.1, 0.5 * ny, 0.5 * nz),
                                      .normal = Eigen::Vector3d(1.0, 0.2, 0.1).normalized()};
    const auto cut = fem::render::buildCutScene(result, corners, plane);
    const double cutBuild = secondsSince(start);
    start = Clock::now();
    const auto cutValues = fem::render::cutValues(*cut, field);
    std::printf("cut             buildCutScene %.3f s, cutValues %.3f s: %zu triangles\n", cutBuild,
                secondsSince(start), cut->section().triangleElements().size());

    start = Clock::now();
    const auto meshScene = fem::render::buildMeshScene(result.mesh);
    std::printf("mesh view       buildMeshScene %.3f s (level %d): %u triangles, %zu segments\n",
                secondsSince(start), meshScene->subdivisionLevel(), meshScene->triangles(3).count,
                meshScene->lineElements().size());
    return cutValues->empty() ? EXIT_FAILURE : EXIT_SUCCESS;
}

} // namespace

int main(int argc, char* argv[])
{
    try {
        return run(argc, argv);
    } catch (const std::exception& error) {
        std::fprintf(stderr, "error: %s\n", error.what());
        return EXIT_FAILURE;
    }
}
