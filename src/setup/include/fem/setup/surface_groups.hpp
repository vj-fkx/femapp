#pragma once

// Feature 026 (REQ-026-27; design §5.9): the faces of solids that have
// something assigned, as named surface groups of the mesh.

#include <fem/core/mesh_surface.hpp>
#include <fem/mesher/line_mesher.hpp>
#include <fem/setup/document.hpp>

#include <string>
#include <vector>

namespace fem::setup {

struct SurfaceGroup
{
    std::string name; // "entity <id> face <face + 1>"
    std::vector<core::FaceRef> faces;
};

// One per face named by some item of `document` and in `map`, by entity and
// face.
[[nodiscard]] std::vector<SurfaceGroup> assignedSurfaces(const Document& document,
                                                         const mesher::LineMeshMap& map);

} // namespace fem::setup
