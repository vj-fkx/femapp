#pragma once

// Feature 037 (design §4.2, §4.3, ADR 0035): the triangles of a closed skin
// brought into the Delaunay triangulation of its nodes, without a node more
// on them.

#include "detail/tetra_complex.hpp"

#include <array>
#include <cstdint>
#include <optional>
#include <span>
#include <stop_token>

namespace fem::mesher::detail {

struct RecoveryFailure
{
    enum class Kind : std::uint8_t {
        Crosses, // the skin cuts or touches itself at `where`
        Open,    // it does not enclose a volume
        Failed,  // the arithmetic did not let it
        Cancelled,
    };
    Kind kind = Kind::Failed;
    Vec3 where = Vec3::Zero();
};

struct RecoveryCounts
{
    int edges = 0;   // the edges of the skin that were missing
    int faces = 0;   // and the triangles
    int steiner = 0; // the points put on the skin, all moved inside
};

// `complex` holds the triangulation (TetraComplex::triangulate) of the nodes
// of `triangles`, each counterclockwise seen from outside the volume. After
// it, only the tetrahedra inside, their border exactly the triangles.
[[nodiscard]] std::optional<RecoveryFailure>
recoverSkin(TetraComplex& complex, std::span<const std::array<std::int32_t, 3>> triangles,
            const std::stop_token& stop, RecoveryCounts* counts = nullptr);

} // namespace fem::mesher::detail
