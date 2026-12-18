#pragma once

// Feature 022 (design §4, §5.2 to §5.8): the free (Delaunay) mesh of one
// region from its divided border.

#include <fem/geom/curve.hpp>
#include <fem/geom/drawing.hpp>
#include <fem/geom/plane_frame.hpp>
#include <fem/mesher/region_mesh.hpp>

#include <tl/expected.hpp>

#include <cstdint>
#include <memory>
#include <stop_token>
#include <vector>

namespace fem::mesher {

namespace detail {
class SizeField;
}

struct BorderNode
{
    geom::Vec3 point = geom::Vec3::Zero();
    std::int32_t place = -1; // an index into FreeInput::places; -1 for a point inside
};

// A run of the border or of a bar: a piece of one curve, divided.
struct BorderRun
{
    // NOLINTBEGIN(readability-redundant-member-init): designated initializers.
    std::vector<std::int32_t> nodes{}; // into FreeInput::nodes, in order
    std::int32_t curve = -1;           // into FreeInput::curves; -1 straight
    std::vector<double> at{};          // the curve parameter of each node
    // NOLINTEND(readability-redundant-member-init)
    bool frozen = false;    // shared or carrying a bar (ADR 0021): no Steiner point
    std::int32_t place = 0; // into FreeInput::places: the place of its new nodes
};

struct FreeInput
{
    geom::PlaneFrame frame{};               // the plane of the region
    geom::Vec3 origin = geom::Vec3::Zero(); // a point of the plane
    // NOLINTBEGIN(readability-redundant-member-init): designated initializers.
    std::vector<BorderNode> nodes{};
    std::vector<std::shared_ptr<const geom::Curve>> curves{};
    std::vector<BorderPlace> places{};
    // The border, loop by loop: each loop a closed chain of runs (the last
    // node of a run is the first of the next; of the last, the first of the
    // first). loops[0] is the outer one.
    std::vector<std::vector<BorderRun>> loops{};
    std::vector<BorderRun> bars{};      // the bars inside (constraints)
    std::vector<std::int32_t> points{}; // the points inside (nodes)
    // NOLINTEND(readability-redundant-member-init)
    // The final size field (design §5.3); a Quad region triangulates at twice it.
    std::shared_ptr<const detail::SizeField> size{}; // NOLINT(readability-redundant-member-init)
    geom::RegionElement element = geom::RegionElement::Tri;
    double tolerance = 1e-9;
};

enum class FreeFailure : std::uint8_t { Inverted, Degenerate, TooManyPoints, Cancelled };

// REQ-022-04 to 10. For a Quad region every border run has an even number
// of segments (design §5.7.1): the odd nodes are the fixed middles. The
// nodes of the result: the input nodes first (FreeInput::nodes order,
// RegionMesh::input), then the new ones. RegionMesh::places is
// FreeInput::places; runs are numbered loops (in order) then bars.
[[nodiscard]] tl::expected<RegionMesh, FreeFailure>
freeRegionMesh(const FreeInput& input, const std::stop_token& stop = {});

} // namespace fem::mesher
