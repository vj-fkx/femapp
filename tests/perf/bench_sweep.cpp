// NFR-026-01: the swept meshes: one block of 1 million Hex8, and 1000 linked
// blocks of 1000 Hex8 each (structured sections, so that the count is
// exact), from the drawing to the mesh; the best of three. Run by hand on a
// Release build. NFR-028-04: with "--order quadratic", each case is also
// meshed in Hex20 and the time the elevation adds is printed (limit: 20% of
// the linear time or 0.3 s per million elements, whichever is larger), with
// the time of the elevation alone (on a copy of the linear mesh, the best of
// three).

#include "detail/order_elevator.hpp"

#include <fem/geom/drawing.hpp>
#include <fem/geom/solid.hpp>
#include <fem/mesher/drawing_mesher.hpp>

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <exception>
#include <limits>
#include <utility>

namespace {

using fem::geom::Drawing;
using fem::geom::DrawingEdit;
using fem::geom::Vec3;

void addBlock(Drawing& drawing, DrawingEdit& edit, const Vec3& corner, const Vec3& size)
{
    auto solid = fem::geom::makeBox(fem::geom::WorkPlane{}, corner, size, 1e-9);
    if (!solid) {
        std::puts("a block could not be made");
        return;
    }
    solid->mesh.method = fem::geom::RegionMethod::Structured;
    edit.added.push_back({.id = drawing.nextId(), .shape = std::move(*solid), .layer = {}});
}

struct Best
{
    double seconds = std::numeric_limits<double>::infinity();
    int elements = 0;
    int nodes = 0;
    bool ok = false;
};

Best bestOfThree(const char* name, const Drawing& drawing, double size,
                 fem::geom::ElementOrder order)
{
    fem::mesher::DrawingMeshOptions options;
    options.lines.defaults.length = size;
    options.order = order;
    Best best;
    for (int k = 0; k < 3; ++k) {
        const auto start = std::chrono::steady_clock::now();
        const auto mesh = fem::mesher::meshDrawing(drawing, options);
        const std::chrono::duration<double> seconds = std::chrono::steady_clock::now() - start;
        if (!mesh) {
            std::printf("%s: refused (kind %d)\n", name, static_cast<int>(mesh.error().kind));
            return best;
        }
        best.elements = mesh->mesh.elementCount();
        best.nodes = mesh->mesh.nodeCount();
        best.seconds = std::min(best.seconds, seconds.count());
    }
    best.ok = true;
    return best;
}

// NFR-028-04: the elevation adds at most 20% to the linear MESH or 0.3 s per
// million elements, whichever is larger.
bool runQuadratic(const char* name, const Drawing& drawing, double size, int expected)
{
    const Best linear = bestOfThree(name, drawing, size, fem::geom::ElementOrder::Linear);
    const Best quadratic = bestOfThree(name, drawing, size, fem::geom::ElementOrder::Quadratic);
    if (!linear.ok || !quadratic.ok) {
        return false;
    }
    const double added = quadratic.seconds - linear.seconds;
    const double limit = std::max(0.2 * linear.seconds, 0.3 * expected / 1e6);
    const bool ok = quadratic.elements == expected && added <= limit;
    std::printf("%s: linear %d nodes %.2f s; quadratic %d nodes %.2f s; elevation +%.3f s "
                "(+%.1f%%, limit %.3f s) %s\n",
                name, linear.nodes, linear.seconds, quadratic.nodes, quadratic.seconds, added,
                100.0 * added / linear.seconds, limit, ok ? "ok" : "FAILED");

    // The elevation alone, on a copy of the linear mesh.
    fem::mesher::DrawingMeshOptions options;
    options.lines.defaults.length = size;
    const auto mesh = fem::mesher::meshDrawing(drawing, options);
    if (mesh) {
        double alone = std::numeric_limits<double>::infinity();
        for (int k = 0; k < 3; ++k) {
            fem::core::Mesh copy = mesh->mesh;
            fem::mesher::LineMeshMap map = mesh->map;
            const auto start = std::chrono::steady_clock::now();
            (void)fem::mesher::detail::elevateToQuadratic(
                copy, map, fem::geom::ElementFamily::Serendipity, {}, 0);
            const std::chrono::duration<double> seconds = std::chrono::steady_clock::now() - start;
            alone = std::min(alone, seconds.count());
        }
        std::printf("%s: the elevation alone %.3f s (+%.1f%% of the linear time)\n", name, alone,
                    100.0 * alone / linear.seconds);
    }
    return ok;
}

bool run(const char* name, const Drawing& drawing, double size, int expected, double limit)
{
    fem::mesher::DrawingMeshOptions options;
    options.lines.defaults.length = size;
    double best = std::numeric_limits<double>::infinity();
    int elements = 0;
    int nodes = 0;
    for (int k = 0; k < 3; ++k) {
        const auto start = std::chrono::steady_clock::now();
        const auto mesh = fem::mesher::meshDrawing(drawing, options);
        const std::chrono::duration<double> seconds = std::chrono::steady_clock::now() - start;
        if (!mesh) {
            std::printf("%s: refused (kind %d)\n", name, static_cast<int>(mesh.error().kind));
            return false;
        }
        elements = mesh->mesh.elementCount();
        nodes = mesh->mesh.nodeCount();
        best = std::min(best, seconds.count());
    }
    const bool ok = elements == expected && best <= limit;
    std::printf("%s: %d elements, %d nodes, %.2f s (limit %.0f s) %s\n", name, elements, nodes,
                best, limit, ok ? "ok" : "FAILED");
    return ok;
}

} // namespace

int main(int argc, char** argv)
{
    const bool quadratic =
        argc >= 3 && std::strcmp(argv[1], "--order") == 0 && std::strcmp(argv[2], "quadratic") == 0;
    try {
        Drawing one;
        DrawingEdit edit;
        addBlock(one, edit, Vec3::Zero(), Vec3::Constant(100.0));
        one.apply(edit);
        bool ok = quadratic ? runQuadratic("one block", one, 1.0, 1'000'000)
                            : run("one block", one, 1.0, 1'000'000, 10.0);

        Drawing many;
        DrawingEdit blocks;
        for (int k = 0; k < 10; ++k) {
            for (int j = 0; j < 10; ++j) {
                for (int i = 0; i < 10; ++i) {
                    addBlock(many, blocks, Vec3(10.0 * i, 10.0 * j, 10.0 * k),
                             Vec3::Constant(10.0));
                }
            }
        }
        many.apply(blocks);
        ok = (quadratic ? runQuadratic("1000 linked blocks", many, 1.0, 1'000'000)
                        : run("1000 linked blocks", many, 1.0, 1'000'000, 15.0)) &&
             ok;
        return ok ? 0 : 1;
    } catch (const std::exception& error) {
        std::printf("%s\n", error.what());
        return 1;
    }
}
