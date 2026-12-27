#pragma once
// Feature 024 (design §5.5; REQ-024-17, 19, 20): the 2D elements of a result
// drawn as faces: one vertex per element corner (not shared, so that a
// value per element corner shows both the nodal averages and the values of
// each element), two triangles per Quad4 (diagonal 0-2), and the outline of
// each element. Each vertex keeps its node's displacement, so that the
// shader draws the deformed shape (position + scale x displacement) without
// a new scene. The corners are in core::PlaneCorners order.
// Feature 028 (design §5.6; REQ-028-20): a quadratic element (Tri6, Quad8,
// Quad9) is drawn subdivided, its sub-vertices interpolating the positions,
// displacements and values of its nodes by its shape functions.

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

// A vertex that shows no single corner (vertexCorners()).
inline constexpr std::uint32_t kNoCorner = 0xFFFFFFFFU;

// Feature 028: a face of a quadratic element drawn subdivided: its
// sub-vertices (detail::faceSubdivision(type, level) order) are the vertices
// from firstVertex on, and their values interpolate those of the corners of
// the face's nodes (local order of `type`). Feature 029 (REQ-029-14, 16):
// the level follows the face's curvature, and the sub-vertices inside side s
// lie on the polyline of its edge, of sideLevels[s] segments, counted from
// the side's end of lower node index (bit s of reversedSides set when that
// is vertex s + 1).
struct QuadraticFace
{
    std::uint32_t firstVertex = 0;
    core::ElementType type = core::ElementType::Tri6; // Tri6, Quad8 or Quad9
    std::uint8_t level = 2;                           // 1 to 8
    std::array<std::uint32_t, 9> corners{};
    std::array<std::uint8_t, 4> sideLevels{}; // <= level
    std::uint8_t reversedSides = 0;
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
    // Per vertex: the corner whose value it shows, or kNoCorner (a
    // sub-vertex of a quadratic face away from the nodes); empty when vertex
    // v is corner v.
    [[nodiscard]] std::span<const std::uint32_t> vertexCorners() const noexcept
    {
        return m_vertexCorners;
    }
    // Per corner: its vertex; empty when corner c is vertex c (buildPlaneScene
    // only).
    [[nodiscard]] std::span<const std::uint32_t> cornerVertices() const noexcept
    {
        return m_cornerVertices;
    }
    // Feature 028: the subdivided faces, by ascending firstVertex.
    [[nodiscard]] std::span<const QuadraticFace> quadraticFaces() const noexcept
    {
        return m_quadraticFaces;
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
              std::vector<std::uint32_t> triangleElements,
              std::vector<std::uint32_t> vertexCorners = {},
              std::vector<QuadraticFace> quadraticFaces = {});

private:
    friend std::shared_ptr<const PlaneScene> buildPlaneScene(const core::StaticResult& result,
                                                             int level);
    friend std::shared_ptr<const PlaneScene>
    withDisplacements(const PlaneScene& scene, std::span<const core::NodeIndex> cornerNodes,
                      std::span<const Eigen::Vector3d> displacements);

    Eigen::Vector3d m_origin = Eigen::Vector3d::Zero();
    core::PlaneCorners m_corners;
    std::vector<PlaneVertex> m_vertices;
    std::vector<std::uint32_t> m_triangles;
    std::vector<std::uint32_t> m_edges;
    std::vector<std::uint32_t> m_triangleElements;
    std::vector<std::uint32_t> m_vertexCorners;
    std::vector<std::uint32_t> m_cornerVertices;
    std::vector<QuadraticFace> m_quadraticFaces;
};

// The 2D elements of `result` (those with values in result.planes); an empty scene
// without any. `level`: the subdivision of the quadratic elements, 1 to 8 for
// all; 0 chooses it per element by its curvature, undeformed and deformed
// (REQ-029-14, 15; at least 2, so that every node shows its value).
[[nodiscard]] std::shared_ptr<const PlaneScene> buildPlaneScene(const core::StaticResult& result,
                                                                int level = 0);

// Feature 034: the same faces moved by other `displacements` (per node), as
// those of another instant: nothing else of the scene depends on them. The
// nodes are per corner. nullptr with quadratic faces, whose subdivision
// follows the deformed shape: build the scene again.
[[nodiscard]] std::shared_ptr<const PlaneScene>
withDisplacements(const PlaneScene& scene, std::span<const core::NodeIndex> cornerNodes,
                  std::span<const Eigen::Vector3d> displacements);

// REQ-024-17: the values of a field (core::planeField, same corner order)
// per vertex of `scene`, as the GPU takes them (REQ-028-20: interpolated on
// the subdivided quadratic faces).
[[nodiscard]] std::shared_ptr<const std::vector<float>> planeValues(const PlaneScene& scene,
                                                                    const core::PlaneField& field);

// The same for a scene of linear elements only (a vertex per corner): the
// field's values as they are.
[[nodiscard]] std::shared_ptr<const std::vector<float>> planeValues(const core::PlaneField& field);

// Feature 028: the values per vertex of any plane scene from values per
// corner (vertexCorners() and quadraticFaces()); NaN where there is none.
[[nodiscard]] std::shared_ptr<const std::vector<float>>
vertexValues(const PlaneScene& scene, std::span<const float> cornerValues);

// REQ-024-19: a click on a face of the shape drawn with `scale`: the element,
// its local coordinates (Tri3, Tri6: u, v; Quad4, Quad8, Quad9: xi, eta in
// [-1, 1]) and its node nearest to the point (REQ-028-21: middle nodes too).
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
