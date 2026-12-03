#include <fem/geom/box_tree.hpp>

#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <array>
#include <cstdint>
#include <random>
#include <utility>
#include <vector>

// Feature 009, T04 (design §5.2, NFR-009-01, REQ-009-08), moved from the
// mesher by 015 T03 (REQ-015-11): the pairs of the hierarchy are those of an
// independent sweep along x, for any number of threads, with pieces of mixed
// sizes; the boxes near a point are those of a brute-force search.

namespace {

using fem::geom::Box;
using fem::geom::BoxTree;
using fem::geom::grown;
using fem::geom::overlaps;
using fem::geom::Vec3;
using Pair = std::pair<std::int32_t, std::int32_t>;

// The box of the segment a-b grown by `margin` on every side.
Box segmentBox(const Vec3& a, const Vec3& b, double margin)
{
    return grown({.min = a.cwiseMin(b), .max = a.cwiseMax(b)}, margin);
}

// Pieces in a cube of side 100: most short (0.1 to 2), some long (up to
// 60), a few tiny (1e-6), from a fixed seed.
std::vector<Box> randomBoxes(int count, unsigned seed)
{
    std::mt19937 random(seed);
    std::uniform_real_distribution<double> place(0.0, 100.0);
    std::uniform_real_distribution<double> unit(-1.0, 1.0);
    std::uniform_real_distribution<double> kind(0.0, 1.0);
    std::vector<Box> boxes;
    boxes.reserve(static_cast<std::size_t>(count));
    for (int i = 0; i < count; ++i) {
        const Vec3 a(place(random), place(random), place(random));
        Vec3 d(unit(random), unit(random), unit(random));
        d.normalize();
        const double k = kind(random);
        const double length =
            k < 0.05 ? 1e-6 : (k < 0.15 ? 60.0 * kind(random) : 0.1 + 2.0 * kind(random));
        boxes.push_back(segmentBox(a, a + length * d, 1e-7));
    }
    return boxes;
}

// The reference: sorted by min.x, each box against the ones that start
// before it ends along x.
std::vector<Pair> sweepPairs(const std::vector<Box>& boxes)
{
    std::vector<std::int32_t> order(boxes.size());
    for (std::size_t i = 0; i < order.size(); ++i) {
        order[i] = static_cast<std::int32_t>(i);
    }
    std::ranges::sort(order, [&](std::int32_t a, std::int32_t b) {
        return boxes[static_cast<std::size_t>(a)].min.x() <
               boxes[static_cast<std::size_t>(b)].min.x();
    });
    std::vector<Pair> pairs;
    for (std::size_t p = 0; p < order.size(); ++p) {
        const Box& first = boxes[static_cast<std::size_t>(order[p])];
        for (std::size_t q = p + 1; q < order.size(); ++q) {
            const Box& second = boxes[static_cast<std::size_t>(order[q])];
            if (second.min.x() > first.max.x()) {
                break;
            }
            if (overlaps(first, second)) {
                pairs.emplace_back(std::min(order[p], order[q]), std::max(order[p], order[q]));
            }
        }
    }
    std::ranges::sort(pairs);
    return pairs;
}

} // namespace

TEST_CASE("the box of a segment", "[geom][box_tree]")
{
    const Box box = segmentBox(Vec3(1, 5, -2), Vec3(3, 4, -2), 0.5);
    CHECK(box.min == Vec3(0.5, 3.5, -2.5));
    CHECK(box.max == Vec3(3.5, 5.5, -1.5));
    // Closed boxes: touching faces overlap.
    const Box next = segmentBox(Vec3(4, 5, -2), Vec3(5, 5, -2), 0.5);
    CHECK(overlaps(box, next));
    CHECK_FALSE(overlaps(box, segmentBox(Vec3(4.1, 5, -2), Vec3(5, 5, -2), 0.5)));
}

TEST_CASE("the pairs of the hierarchy are all the overlapping pairs", "[geom][box_tree]")
{
    for (const int count : {0, 1, 10, 1000, 20000}) {
        const std::vector<Box> boxes = randomBoxes(count, 2026U + static_cast<unsigned>(count));
        const std::vector<Pair> expected = sweepPairs(boxes);
        const BoxTree bvh(boxes);
        CHECK(bvh.size() == boxes.size());
        for (const int threads : {1, 2, 0}) {
            INFO(count << " boxes, " << threads << " threads");
            CHECK(bvh.pairs(threads) == expected);
        }
    }
}

TEST_CASE("a query returns the overlapping boxes in order", "[geom][box_tree]")
{
    const std::vector<Box> boxes = randomBoxes(3000, 7U);
    const BoxTree bvh(boxes);
    std::mt19937 random(11U);
    std::uniform_real_distribution<double> place(0.0, 100.0);
    std::vector<std::int32_t> found;
    for (int q = 0; q < 200; ++q) {
        const Vec3 p(place(random), place(random), place(random));
        const Box box = segmentBox(p, p, q % 2 == 0 ? 1e-7 : 3.0);
        bvh.query(box, found);
        std::vector<std::int32_t> expected;
        for (std::size_t i = 0; i < boxes.size(); ++i) {
            if (overlaps(boxes[i], box)) {
                expected.push_back(static_cast<std::int32_t>(i));
            }
        }
        CHECK(found == expected);
    }
}

// REQ-015-11: near(p, r) against the distance from p to every box, with
// radii from none to large, and points inside and outside the cube.
TEST_CASE("the boxes near a point are those within the radius", "[geom][box_tree]")
{
    const std::vector<Box> boxes = randomBoxes(10000, 13U);
    const BoxTree tree(boxes);
    std::mt19937 random(17U);
    std::uniform_real_distribution<double> place(-10.0, 110.0);
    std::vector<std::int32_t> found;
    std::size_t total = 0;
    for (int q = 0; q < 300; ++q) {
        const Vec3 p(place(random), place(random), place(random));
        const double radius = std::array{0.0, 1e-7, 0.5, 2.0, 8.0}[static_cast<std::size_t>(q % 5)];
        tree.near(p, radius, found);
        std::vector<std::int32_t> expected;
        for (std::size_t i = 0; i < boxes.size(); ++i) {
            const Vec3 closest = p.cwiseMax(boxes[i].min).cwiseMin(boxes[i].max);
            if ((closest - p).norm() <= radius) {
                expected.push_back(static_cast<std::int32_t>(i));
            }
        }
        INFO("query " << q << ", radius " << radius);
        CHECK(found == expected);
        total += expected.size();
    }
    // The search finds something often enough to mean anything.
    CHECK(total > 1000);
}
