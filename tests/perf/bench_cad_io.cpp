// Feature 020, T28 (NFR-020-01): reading and writing CAD files. Not part of
// ctest: run it on a Release build.
//
// Usage: bench_cad_io [parts]   (default 1000)
// Measured, the best of three:
// writing `parts` bushings (a cylinder with a hole) to STEP, and reading
// them back (NFR-020-01: at most 5 s each for 1 thousand).

#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC diagnostic ignored "-Wmaybe-uninitialized"
#endif

#include <fem/geom/cad_exchange.hpp>
#include <fem/geom/drawing.hpp>
#include <fem/geom/region.hpp>
#include <fem/geom/solid.hpp>

#include <Eigen/Geometry>
#include <chrono>
#include <cstddef>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <filesystem>
#include <functional>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

namespace {

using Clock = std::chrono::steady_clock;
namespace geom = fem::geom;
using geom::Vec3;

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

geom::SolidEntity bushing()
{
    const auto outer = geom::makeCylinder(Vec3::Zero(), Vec3(0, 0, 20), 10.0, Vec3::UnitX(), 1e-9);
    const auto inner = geom::makeCylinder(Vec3(0, 0, -1), Vec3(0, 0, 21), 4.0, Vec3::UnitX(), 1e-9);
    if (!outer || !inner) {
        throw std::runtime_error("bushing: the cylinders");
    }
    const std::vector<geom::SolidEntity> first{*outer};
    const std::vector<geom::SolidEntity> second{*inner};
    auto cut = geom::solidBoolean(geom::RegionBoolean::Subtract, first, second, 1e-9);
    if (!cut || cut->size() != 1) {
        throw std::runtime_error("bushing: the hole");
    }
    return cut->front();
}

} // namespace

int main(int argc, char** argv)
{
    try {
        const int parts = argc > 1 ? std::atoi(argv[1]) : 1000;
        const std::filesystem::path folder =
            std::filesystem::temp_directory_path() / "femapp_bench_cad_io";
        std::filesystem::create_directories(folder);

        geom::Drawing solids;
        const geom::SolidEntity one = bushing();
        geom::DrawingEdit edit;
        for (int k = 0; k < parts; ++k) {
            const int row = k / 40; // the parts on a grid of 40 columns
            const Eigen::Affine3d move(Eigen::Translation3d(30.0 * (k % 40), 30.0 * row, 0.0));
            edit.added.push_back(
                geom::Entity{.id = solids.nextId(), .shape = geom::transformed(one, move)});
        }
        solids.apply(edit);
        const auto allSolids = geom::exportedEntities(solids, {});
        const std::filesystem::path step = folder / "parts.step";
        const double writeStep = bestOfThree([&] {
            const auto start = Clock::now();
            const auto written = geom::writeStep(solids, allSolids, step, 1e-3, {});
            if (!written) {
                throw std::runtime_error("writeStep: " + written.error().detail);
            }
            return millisSince(start);
        });
        std::size_t read = 0;
        const double readStep = bestOfThree([&] {
            const auto start = Clock::now();
            const auto in = geom::readStepIges(step, 1e-3, {});
            if (!in) {
                throw std::runtime_error("readStepIges: " + in.error().detail);
            }
            read = in->entities.size();
            return millisSince(start);
        });
        std::printf("STEP, %d bushings: write %.0f ms (limit 5000), read %.0f ms (limit 5000), "
                    "%zu solids back\n",
                    parts, writeStep, readStep, read);

        std::filesystem::remove_all(folder);
        return 0;
    } catch (const std::exception& error) {
        std::fprintf(stderr, "bench_cad_io: %s\n", error.what());
        return 1;
    }
}
