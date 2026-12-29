#pragma once

// Feature 037 (design §4, ADR 0035): a volume given by its closed skin filled
// with Tet4, and with a Pyramid5 on every quadrilateral of the skin.
// meshDrawing (drawing_mesher.hpp) makes the skin with meshSurfaces.

#include <fem/core/element_type.hpp>
#include <fem/geom/drawing.hpp>
#include <fem/mesher/mesh_progress.hpp>

#include <tl/expected.hpp>

#include <array>
#include <cstdint>
#include <vector>

namespace fem::mesher {

struct TetraInput
{
    // NOLINTBEGIN(readability-redundant-member-init): designated initializers.
    std::vector<geom::Vec3> nodes{}; // of the skin, all used
    // Counterclockwise seen from outside; together a closed skin, with one
    // more, turned inwards, for each void.
    std::vector<std::array<std::int32_t, 3>> triangles{};
    std::vector<std::array<std::int32_t, 4>> quads{};
    // NOLINTEND(readability-redundant-member-init)
    double size = 1.0; // the target inside (> 0); the skin sets it near itself
};

struct TetraMesh
{
    // NOLINTBEGIN(readability-redundant-member-init): designated initializers.
    // Node k is input.nodes[k], then nodes[k - input.nodes.size()].
    std::vector<geom::Vec3> nodes{};
    std::vector<std::array<std::int32_t, 4>> tets{};
    std::vector<std::array<std::int32_t, 5>> pyramids{};
    // NOLINTEND(readability-redundant-member-init)
    double minQuality = 0.0; // the least scaled Jacobian (023)
    int recovered = 0;       // edges and triangles of the skin that were missing
    int steiner = 0;         // the points that took, now inside
};

struct TetraFailure
{
    enum class Kind : std::uint8_t {
        Open,    // the skin does not enclose a volume
        Crosses, // it cuts or touches itself at `where`
        Failed,
        Cancelled,
    };
    Kind kind = Kind::Failed;
    geom::Vec3 where = geom::Vec3::Zero();
};

// REQ-037-13: a solid of the drawing that was filled.
struct TetraSummary
{
    geom::EntityId id{};
    // REQ-037-02: it could not be swept, and no mode was chosen.
    bool automatic = false;
    int finer = 0; // REQ-037-09: the times its size was halved
    std::array<int, core::kElementTypeCount> elementsByType{};
    double minQuality = 0.0; // the least scaled Jacobian (023)

    friend bool operator==(const TetraSummary&, const TetraSummary&) = default;
};

// REQ-037-03, 05, 07, 08: on one thread; the same for the same input.
[[nodiscard]] tl::expected<TetraMesh, TetraFailure>
meshTetrahedra(const TetraInput& input, const MeshProgress& progress = {});

} // namespace fem::mesher
