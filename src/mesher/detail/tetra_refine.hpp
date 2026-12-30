#pragma once

// Feature 037 (design §4.1, §4.4, §4.5; ADR 0035): the inside of a volume
// whose skin is in place: pyramids on the quadrilaterals of the skin, nodes
// up to the size asked for, and the shapes made better.

#include "detail/tetra_complex.hpp"

#include <array>
#include <cstdint>
#include <functional>
#include <span>
#include <stop_token>
#include <vector>

namespace fem::mesher::detail {

// base[0..3] counterclockwise seen from the apex, base[4] the apex.
using PyramidNodes = std::array<std::int32_t, 5>;

struct TetraRefiner
{
    TetraComplex& complex;
    std::int32_t firstFree = 0; // the nodes from here on may move
    double size = 1.0;          // of the solid
    std::stop_token stop;
    std::function<void(double)> report; // 0 .. 1; may be empty

    // NOLINTBEGIN(readability-redundant-member-init): GCC warns without the {}
    std::vector<double> sizes{};           // per node
    std::vector<PyramidNodes> pyramids{};  // made by placePyramids
    std::vector<std::int32_t> pyramidOf{}; // per node: the pyramid it is the apex of, or -1
    // NOLINTEND(readability-redundant-member-init)

    // Design §4.1: at the nodes of the skin, the mean of its edges.
    void sizeSkin(std::span<const std::array<std::int32_t, 3>> triangles);
    // The quads {a, b, c, d}, counterclockwise from outside, are in the skin as
    // a, b, c and a, c, d. False: one could not be made.
    [[nodiscard]] bool placePyramids(std::span<const std::array<std::int32_t, 4>> quads);
    // Both false when stopped.
    [[nodiscard]] bool refine();
    [[nodiscard]] bool improve();

    [[nodiscard]] double worst() const; // the least quality, with the pyramids
};

// The least scaled Jacobian (023) at the corners of the base.
[[nodiscard]] double pyramidQuality(const std::array<Vec3, 5>& x) noexcept;

} // namespace fem::mesher::detail
