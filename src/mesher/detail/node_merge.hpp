#pragma once

// Feature 009 (design §5.4), shared with 021 (design §5.8): nodes closer
// than the tolerance joined through a hash grid and a union-find whose root
// is the smallest index (the first node in order gives the position).

#include <fem/geom/drawing.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <span>
#include <unordered_map>
#include <vector>

namespace fem::mesher::detail {

class Merge
{
public:
    explicit Merge(std::size_t count)
        : m_parent(count)
    {
        for (std::size_t i = 0; i < count; ++i) {
            m_parent[i] = static_cast<std::int32_t>(i);
        }
    }

    std::int32_t root(std::int32_t i)
    {
        while (m_parent[static_cast<std::size_t>(i)] != i) {
            auto& p = m_parent[static_cast<std::size_t>(i)];
            p = m_parent[static_cast<std::size_t>(p)];
            i = p;
        }
        return i;
    }

    void join(std::int32_t a, std::int32_t b)
    {
        a = root(a);
        b = root(b);
        if (a != b) {
            m_parent[static_cast<std::size_t>(std::max(a, b))] = std::min(a, b);
        }
    }

private:
    std::vector<std::int32_t> m_parent;
};

struct CellHash
{
    std::size_t operator()(const std::array<std::int64_t, 3>& c) const noexcept
    {
        auto h = static_cast<std::uint64_t>(c[0]) * 0x9E3779B97F4A7C15ULL;
        h ^= static_cast<std::uint64_t>(c[1]) * 0xC2B2AE3D27D4EB4FULL + (h << 6U) + (h >> 2U);
        h ^= static_cast<std::uint64_t>(c[2]) * 0x165667B19E3779F9ULL + (h << 6U) + (h >> 2U);
        return static_cast<std::size_t>(h);
    }
};

// Joins in `merge` the positions closer than `tolerance`; `positionOf(i)`
// gives the position of the item i of `count`.
template <typename PositionOf>
void mergeClose(std::size_t count, const PositionOf& positionOf, double tolerance, Merge& merge)
{
    if (count == 0) {
        return;
    }
    geom::Vec3 origin = positionOf(0);
    for (std::size_t i = 1; i < count; ++i) {
        origin = origin.cwiseMin(positionOf(i));
    }
    const auto cellOf = [&](const geom::Vec3& p) {
        const geom::Vec3 q = (p - origin) / tolerance;
        return std::array<std::int64_t, 3>{static_cast<std::int64_t>(std::floor(q.x())),
                                           static_cast<std::int64_t>(std::floor(q.y())),
                                           static_cast<std::int64_t>(std::floor(q.z()))};
    };
    std::unordered_map<std::array<std::int64_t, 3>, std::vector<std::int32_t>, CellHash> grid;
    grid.reserve(count);
    for (std::size_t i = 0; i < count; ++i) {
        const geom::Vec3 p = positionOf(i);
        const auto cell = cellOf(p);
        for (std::int64_t dx = -1; dx <= 1; ++dx) {
            for (std::int64_t dy = -1; dy <= 1; ++dy) {
                for (std::int64_t dz = -1; dz <= 1; ++dz) {
                    const auto found = grid.find({cell[0] + dx, cell[1] + dy, cell[2] + dz});
                    if (found == grid.end()) {
                        continue;
                    }
                    for (const std::int32_t j : found->second) {
                        if ((positionOf(static_cast<std::size_t>(j)) - p).norm() <= tolerance) {
                            merge.join(static_cast<std::int32_t>(i), j);
                        }
                    }
                }
            }
        }
        grid[cell].push_back(static_cast<std::int32_t>(i));
    }
}

} // namespace fem::mesher::detail
