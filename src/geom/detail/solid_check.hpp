#pragma once

// Feature 019b, T05: what the tests ask of a solid that only OpenCASCADE
// knows. No OpenCASCADE type here, so that the tests can reach it.

#include <fem/geom/drawing.hpp>

namespace fem::geom::detail {

// Whether a face of the solid carries a triangulation (solidMesh meshes a
// copy, so the shared shape never does).
[[nodiscard]] bool hasTriangulation(const SolidEntity& solid);

} // namespace fem::geom::detail
