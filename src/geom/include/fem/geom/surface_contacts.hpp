#pragma once

// Feature 027 (design §4, §5.7): where surfaces cross each other or the
// swept solids away from their edges, for the warnings of the mesh.

#include <fem/geom/drawing.hpp>

#include <cstdint>
#include <span>
#include <vector>

namespace fem::geom {

// REQ-027-24, 25: a contact the mesh cannot make conforming.
struct SurfaceContact
{
    enum class Kind : std::uint8_t {
        Crossing,     // two surfaces cross away from their edges
        Overlap,      // two surfaces share a part of a face, not a whole one
        PartialSolid, // a surface touches a swept solid in part of a face
    };
    EntityId first{};
    EntityId second{};
    Kind kind = Kind::Crossing;
    Vec3 point = Vec3::Zero(); // one point of the contact

    friend bool operator==(const SurfaceContact&, const SurfaceContact&) = default;
};

// The contacts among the surfaces `surfaces` (SurfaceEntity, or solids of
// kind Surface) and between them and the solids `sweptSolids` of
// `drawing`, within `tol`; the pairs are found by their boxes.
[[nodiscard]] std::vector<SurfaceContact> surfaceContacts(const Drawing& drawing,
                                                          std::span<const EntityId> surfaces,
                                                          std::span<const EntityId> sweptSolids,
                                                          double tol);

} // namespace fem::geom
