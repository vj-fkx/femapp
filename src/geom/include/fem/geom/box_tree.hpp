#pragma once

// Feature 015 (design §5.4, REQ-015-11): a static bounding volume hierarchy
// of axis-aligned boxes, to find the pieces of a drawing that may touch, or
// that lie near a point, without testing every one. Moved from the mesher
// (feature 009, design §5.2, NFR-009-01), where it was the SegmentBvh.

#include <fem/geom/drawing.hpp>

#include <cstdint>
#include <span>
#include <utility>
#include <vector>

namespace fem::geom {

// `box` grown by `margin` on every side.
[[nodiscard]] Box grown(const Box& box, double margin);

// Closed boxes: touching faces overlap.
[[nodiscard]] bool overlaps(const Box& a, const Box& b);

class BoxTree
{
public:
    // Built once from the boxes, which it copies; indices refer to them.
    explicit BoxTree(std::span<const Box> boxes);

    [[nodiscard]] std::size_t size() const noexcept { return m_boxes.size(); }

    // The indices of the boxes that overlap `box`, in increasing order,
    // appended to `out` after clearing it.
    void query(const Box& box, std::vector<std::int32_t>& out) const;

    // The indices of the boxes at a distance of at most `radius` from `p`
    // (0 inside a box), in increasing order, appended to `out` after
    // clearing it.
    void near(const Vec3& p, double radius, std::vector<std::int32_t>& out) const;

    // Every pair (i, j), i < j, of overlapping boxes, sorted; the same for
    // any number of threads (0: all cores).
    [[nodiscard]] std::vector<std::pair<std::int32_t, std::int32_t>> pairs(int threads = 0) const;

private:
    struct Node
    {
        Box box;
        std::int32_t first = 0; // leaf: the first index in m_order; inner: the left child
        std::int32_t count = 0; // leaf: the number of boxes; inner: 0
        std::int32_t right = -1;
    };

    std::int32_t build(std::int32_t first, std::int32_t count);

    std::vector<Box> m_boxes;
    std::vector<std::int32_t> m_order;
    std::vector<Node> m_nodes;
};

} // namespace fem::geom
