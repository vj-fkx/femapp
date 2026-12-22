#pragma once
// Feature 025 (design §5.4; REQ-025-22, 24): the outer faces of the 3D
// elements of a result, drawn by the PlaneLayer of 024: one vertex per face
// corner, each showing the value of an element corner (core::SolidCorners
// order), so that both the nodal averages and the element values show.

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
    // Per vertex of surface(): its corner in corners() order.
    [[nodiscard]] std::span<const std::uint32_t> vertexCorners() const noexcept
    {
        return m_vertexCorners;
    }
    [[nodiscard]] bool empty() const noexcept { return !m_surface || m_surface->empty(); }

private:
    friend std::shared_ptr<const SolidScene> buildSolidScene(const core::StaticResult& result,
                                                             const core::SolidCorners& corners);

    std::shared_ptr<const PlaneScene> m_surface;
    core::SolidCorners m_corners;
    std::vector<std::uint32_t> m_vertexCorners;
};

// The outer faces of the elements with values in result.solids; an empty scene
// without any.
[[nodiscard]] std::shared_ptr<const SolidScene> buildSolidScene(const core::StaticResult& result,
                                                                const core::SolidCorners& corners);

// REQ-025-22: the values of a field (core::solidField) per vertex of the
// surface, as the GPU takes them.
[[nodiscard]] std::shared_ptr<const std::vector<float>> solidValues(const SolidScene& scene,
                                                                    const core::SolidField& field);

// REQ-025-24: the 3D element under `pixel` on the surface drawn (deformed by
// `scale`), the nearest of its corners and the point hit; with `clip`, the
// removed side is skipped.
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
