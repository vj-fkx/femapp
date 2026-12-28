#pragma once
// Feature 026 (design §5.10; REQ-026-21): the face of a solid of the drawing
// under the cursor, and the triangles that highlight faces of solids.

#include <fem/geom/drawing.hpp>
#include <fem/render/camera.hpp>

#include <Eigen/Core>
#include <optional>
#include <vector>

namespace fem::render {

struct SolidFacePick
{
    geom::EntityId solid{};
    int face = -1; // in the order of geom::solidMesh

    friend bool operator==(const SolidFacePick&, const SolidFacePick&) = default;
};

// The face nearest to the viewer under `pixel` among the solids of `drawing`
// on visible layers.
[[nodiscard]] std::optional<SolidFacePick> pickSolidFace(const geom::Drawing& drawing,
                                                         const Camera& camera, const Vec2& pixel);

// Three points per triangle covering face `face` of `solid`; empty when it
// has no such face.
[[nodiscard]] std::vector<Eigen::Vector3d> solidFaceTriangles(const geom::SolidEntity& solid,
                                                              int face);
// REQ-035-04: of the shape of a solid or of a surface (geom::bodyOf).
[[nodiscard]] std::vector<Eigen::Vector3d> solidFaceTriangles(const geom::SolidShape& shape,
                                                              int face);

} // namespace fem::render
