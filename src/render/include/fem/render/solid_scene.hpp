#pragma once
// Feature 025 (design §5.4; REQ-025-22, 24): the outer faces of the 3D
// elements of a result, drawn by the PlaneLayer of 024: one vertex per face
// corner, each showing the value of an element corner (core::SolidCorners
// order), so that both the nodal averages and the element values show.
// Feature 028 (design §5.6; REQ-028-20): the faces of quadratic elements
// subdivided (PlaneScene::quadraticFaces()).

#include <fem/core/solid_fields.hpp>
#include <fem/core/static_analysis.hpp>
#include <fem/render/camera.hpp>
#include <fem/render/plane_scene.hpp>

#include <Eigen/Core>
#include <cstdint>
#include <memory>
#include <optional>
#include <span>
#include <vector>

namespace fem::render {

// REQ-025-23: a cut plane: the points p with (p - point) . normal > 0 are
// removed (the side towards the viewer when the normal points to it).
struct CutPlane
{
    Eigen::Vector3d point = Eigen::Vector3d::Zero();
    Eigen::Vector3d normal = Eigen::Vector3d::UnitX(); // unit

    friend bool operator==(const CutPlane&, const CutPlane&) = default;
};

class SolidScene
{
public:
    // The faces, with the displacements of their nodes; triangleElements()
    // gives the position of the element in corners().elements.
    [[nodiscard]] const PlaneScene& surface() const noexcept { return *m_surface; }
    [[nodiscard]] const std::shared_ptr<const PlaneScene>& surfacePtr() const noexcept
    {
        return m_surface;
    }
    [[nodiscard]] const core::SolidCorners& corners() const noexcept { return m_corners; }
    // Per vertex of surface(): its corner in corners() order; kNoCorner for
    // a sub-vertex of a quadratic face away from its nodes.
    [[nodiscard]] std::span<const std::uint32_t> vertexCorners() const noexcept
    {
        return m_surface ? m_surface->vertexCorners() : std::span<const std::uint32_t>();
    }
    [[nodiscard]] bool empty() const noexcept { return !m_surface || m_surface->empty(); }

private:
    friend std::shared_ptr<const SolidScene>
    buildSolidScene(const core::StaticResult& result, const core::SolidCorners& corners, int level);
    friend std::shared_ptr<const SolidScene>
    withDisplacements(const SolidScene& scene, std::span<const Eigen::Vector3d> displacements);

    std::shared_ptr<const PlaneScene> m_surface;
    core::SolidCorners m_corners;
};

// The outer faces of the elements with values in result.solids; an empty scene
// without any. `level`: the subdivision of the faces of quadratic elements,
// 1 to 8 for all; 0 chooses it per face by its curvature, undeformed and
// deformed (REQ-029-14, 15; at least 2, so that every node shows its value).
// In parallel.
[[nodiscard]] std::shared_ptr<const SolidScene>
buildSolidScene(const core::StaticResult& result, const core::SolidCorners& corners, int level = 0);

// Feature 034: the same faces moved by other `displacements` (per node);
// nullptr with quadratic faces (see the PlaneScene one).
[[nodiscard]] std::shared_ptr<const SolidScene>
withDisplacements(const SolidScene& scene, std::span<const Eigen::Vector3d> displacements);

// REQ-025-22: the values of a field (core::solidField) per vertex of the
// surface, as the GPU takes them.
[[nodiscard]] std::shared_ptr<const std::vector<float>> solidValues(const SolidScene& scene,
                                                                    const core::SolidField& field);

// REQ-025-24: the 3D element under `pixel` on the surface drawn (deformed by
// `scale`), the nearest of its nodes on the surface (REQ-028-21: middle
// nodes too) and the point hit; with `clip`, the removed side is skipped.
struct SolidPick
{
    core::ElementIndex element = -1;
    int corner = 0;            // local corner
    core::NodeIndex node = -1; // the node of that corner
    Eigen::Vector3d point = Eigen::Vector3d::Zero();
};
[[nodiscard]] std::optional<SolidPick> pickSolid(const SolidScene& scene, double scale,
                                                 const Camera& camera, const Vec2& pixel,
                                                 const std::optional<CutPlane>& clip = {});

} // namespace fem::render
