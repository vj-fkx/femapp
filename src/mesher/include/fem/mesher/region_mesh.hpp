#pragma once

// Feature 022 (design §4, §5.9): the mesh of one region, structured (021)
// or free (022), as meshDrawing joins them.

#include <fem/core/element_type.hpp>
#include <fem/geom/drawing.hpp>

#include <cstdint>
#include <vector>

namespace fem::mesher {

// Where a node of a region lies (REQ-022-19).
struct BorderPlace
{
    int loop = 0;          // the loop of the region
    int edge = -1;         // the edge of the loop (free); -1 unknown
    int side = -1;         // the side 0..3 (structured); -1 free
    bool bar = false;      // on a bar inside the region (not a border)
    std::int32_t run = -1; // the input run (free: FreeInput loops then bars); -1 none
};

struct RegionMesh
{
    // NOLINTBEGIN(readability-redundant-member-init): designated initializers.
    std::vector<geom::Vec3> nodes{};
    std::vector<core::ElementType> types{};
    std::vector<std::vector<std::int32_t>> elements{};
    // Per node: an index into `places`, or -1 inside (not shared).
    std::vector<std::int32_t> place{};
    std::vector<BorderPlace> places{};
    // Per node: the input node it is (free: FreeInput::nodes), or -1.
    std::vector<std::int32_t> input{};
    // The edges along each run (border and bars), in run order: the
    // anchors of the bars (design §5.5).
    struct RunEdge
    {
        std::int32_t a = 0;
        std::int32_t b = 0;
        std::int32_t run = 0;
    };
    std::vector<RunEdge> runEdges{};
    // NOLINTEND(readability-redundant-member-init)
    double minAngle = 0.0; // degrees, over the elements (REQ-022-17)
};

} // namespace fem::mesher
