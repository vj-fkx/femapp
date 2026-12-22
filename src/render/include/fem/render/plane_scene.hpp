#pragma once
// Feature 024 (design §5.5; REQ-024-17, 19, 20): the 2D elements of a result
// drawn as faces: one vertex per element corner (not shared, so that a
// value per element corner shows both the nodal averages and the values of
// each element), two triangles per Quad4 (diagonal 0-2), and the outline of
// each element. Each vertex keeps its node's displacement, so that the
// shader draws the deformed shape (position + scale x displacement) without
// a new scene. The corners are in core::PlaneCorners order.

#include <fem/core/plane_fields.hpp>
#include <fem/core/static_analysis.hpp>
#include <fem/render/camera.hpp>

#include <Eigen/Core>
#include <array>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <span>
#include <vector>

namespace fem::render {

struct PlaneVertex
{
    std::array<float, 3> position{};     // from the origin of the scene
    std::array<float, 3> displacement{}; // of its node (global)
};

class PlaneScene
{
public:
    [[nodiscard]] const Eigen::Vector3d& origin() const noexcept { return m_origin; }
    [[nodiscard]] const core::PlaneCorners& corners() const noexcept { return m_corners; }
    // Per corner.
    [[nodiscard]] std::span<const PlaneVertex> vertices() const noexcept { return m_vertices; }
    // Three corner indices per triangle.
    [[nodiscard]] std::span<const std::uint32_t> triangles() const noexcept { return m_triangles; }
    // Two corner indices per outline segment (each side of each element).
    [[nodiscard]] std::span<const std::uint32_t> edges() const noexcept { return m_edges; }
    // Per triangle: the position of its element in corners().elements.
    [[nodiscard]] std::span<const std::uint32_t> triangleElements() const noexcept
    {
        return m_triangleElements;
    }
    [[nodiscard]] bool empty() const noexcept { return m_vertices.empty(); }
    [[nodiscard]] std::size_t gpuBytes() const noexcept
    {
        return m_vertices.size() * (sizeof(PlaneVertex) + sizeof(float)) +
               (m_triangles.size() + m_edges.size()) * sizeof(std::uint32_t);
    }

    // Feature 025: a scene of other faces (the outer faces of 3D elements,
    // a cut) in the same format; corners() stays empty.
    [[nodiscard]] static std::shared_ptr<const PlaneScene>
    fromParts(const Eigen::Vector3d& origin, std::vector<PlaneVertex> vertices,
              std::vector<std::uint32_t> triangles, std::vector<std::uint32_t> edges,
              std::vector<std::uint32_t> triangleElements);

private:
    friend std::shared_ptr<const PlaneScene> buildPlaneScene(const core::StaticResult& result);

    Eigen::Vector3d m_origin = Eigen::Vector3d::Zero();
    core::PlaneCorners m_corners;
    std::vector<PlaneVertex> m_vertices;
    std::vector<std::uint32_t> m_triangles;
    std::vector<std::uint32_t> m_edges;
    std::vector<std::uint32_t> m_triangleElements;
};

// The 2D elements of `result` (those with values in result.planes); an empty scene
// without any.
[[nodiscard]] std::shared_ptr<const PlaneScene> buildPlaneScene(const core::StaticResult& result);

// REQ-024-17: the values of a field (core::planeField, same corner order)
// as the GPU takes them.
[[nodiscard]] std::shared_ptr<const std::vector<float>> planeValues(const core::PlaneField& field);

// REQ-024-19: a click on a face of the shape drawn with `scale`: the element,
// its local coordinates (Tri3: u, v; Quad4: xi, eta in [-1, 1]) and its
// corner nearest to the point.
struct PlanePick
{
    core::ElementIndex element = -1;
    Eigen::Vector2d xi = Eigen::Vector2d::Zero();
    int corner = 0;            // local corner
    core::NodeIndex node = -1; // the node of that corner
};
[[nodiscard]] std::optional<PlanePick> pickPlane(const PlaneScene& scene, double scale,
                                                 const Camera& camera, const Vec2& pixel);

} // namespace fem::render
