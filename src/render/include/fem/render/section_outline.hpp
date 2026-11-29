#pragma once

// Feature 013 (design §4, §5.4; REQ-013-08): the outline of a section to
// extrude along a bar, in its principal axes (y', z') from the centroid:
// closed rings, each the material or a hole in it.

#include <Eigen/Core>
#include <vector>

namespace fem::render {

struct SectionOutline
{
    std::vector<std::vector<Eigen::Vector2d>> rings;
    std::vector<bool> holes; // per ring
    bool generic = false;    // a section without a shape: the square of its area
};

} // namespace fem::render
