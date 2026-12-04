// Measures the generic curve algorithms on the test circles (feature 015,
// T16), for reference only. Not part of ctest: run it on a Release build.
//
// Usage: bench_curves [pairs]   (default 10000)

#include "test_curves.hpp"

#include <fem/geom/curve_algorithms.hpp>

#include <chrono>
#include <cstddef>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <random>
#include <span>
#include <string>
#include <vector>

namespace {

using Clock = std::chrono::steady_clock;
using fem::geom::Vec3;
using fem::geom::test::Circle;

constexpr double kTolerance = 1e-9;

double secondsSince(Clock::time_point start)
{
    return std::chrono::duration<double>(Clock::now() - start).count();
}

int run(int argc, char** argv)
{
    const std::span<char* const> args(argv, static_cast<std::size_t>(argc));
    const int pairs = args.size() > 1 ? std::stoi(args[1]) : 10000;

    // Pairs of circles near each other, most of them crossing twice.
    std::mt19937 random(42);
    std::uniform_real_distribution<double> position(-100.0, 100.0);
    std::uniform_real_distribution<double> radius(1.0, 10.0);
    std::uniform_real_distribution<double> offset(-8.0, 8.0);
    std::vector<Circle> first;
    std::vector<Circle> second;
    std::vector<Vec3> probes;
    first.reserve(static_cast<std::size_t>(pairs));
    second.reserve(static_cast<std::size_t>(pairs));
    probes.reserve(static_cast<std::size_t>(pairs));
    for (int i = 0; i < pairs; ++i) {
        const Vec3 c(position(random), position(random), 0.0);
        first.emplace_back(c, radius(random));
        second.emplace_back(c + Vec3(offset(random), offset(random), 0.0), radius(random));
        probes.emplace_back(c + Vec3(offset(random), offset(random), offset(random)));
    }

    double sum = 0.0; // keeps the results alive
    auto start = Clock::now();
    for (const Circle& circle : first) {
        sum += fem::geom::length(circle);
    }
    const double lengths = secondsSince(start);

    start = Clock::now();
    for (std::size_t i = 0; i < first.size(); ++i) {
        sum += fem::geom::closestPoint(first[i], probes[i], kTolerance).distance;
    }
    const double closest = secondsSince(start);

    std::size_t crossings = 0;
    start = Clock::now();
    for (std::size_t i = 0; i < first.size(); ++i) {
        crossings += fem::geom::intersect(first[i], second[i], kTolerance).crossings.size();
    }
    const double intersections = secondsSince(start);

    const double n = pairs;
    std::printf("%d pairs of circles (checksum %.6g)\n"
                "  length         %8.2f ms in all, %6.2f us each\n"
                "  closest point  %8.2f ms in all, %6.2f us each\n"
                "  intersection   %8.2f ms in all, %6.2f us each (%zu crossings)\n",
                pairs, sum, lengths * 1e3, lengths / n * 1e6, closest * 1e3, closest / n * 1e6,
                intersections * 1e3, intersections / n * 1e6, crossings);
    return EXIT_SUCCESS;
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
