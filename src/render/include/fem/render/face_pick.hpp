#pragma once
// Feature 025 (design §5.3; REQ-025-09): the outer face of a 3D element under
// the cursor, to put face loads, face springs and face supports on, and the
// triangles that highlight the faces chosen.

#include <fem/core/mesh.hpp>
#include <fem/core/mesh_surface.hpp>
#include <fem/render/camera.hpp>

#include <Eigen/Core>
#include <optional>
#include <span>
#include <vector>

namespace fem::render {

// The outer face of `surface` (faces3d) nearest to the viewer under `pixel`.
[[nodiscard]] std::optional<core::FaceRef> pickFace(const core::Mesh& mesh,
                                                    const core::MeshSurface& surface,
                                                    const Camera& camera, const Vec2& pixel);

// Three points per triangle (model coordinates) covering `faces`.
[[nodiscard]] std::vector<Eigen::Vector3d> faceTriangles(const core::Mesh& mesh,
                                                         std::span<const core::FaceRef> faces);

} // namespace fem::render
