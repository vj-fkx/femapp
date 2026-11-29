#pragma once

// Feature 013 (design §5.5; REQ-013-08, 09, 10): the bars drawn with their
// sections: each ring of a bar's outline extruded along its samples, a quad
// per edge of the ring between consecutive samples, and caps at the ends of
// the bar for the outlines without holes. Each vertex keeps its sample's
// centre, displacement and rotation and its offset from the axis, so that
// the shader moves it with the deformed shape without a new scene
// (centre + r + scale (displacement + rotation x r)).

#include <fem/core/result_sampling.hpp>
#include <fem/render/section_outline.hpp>

#include <Eigen/Core>
#include <array>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <span>
#include <vector>

namespace fem::render {

struct SectionVertex
{
    std::array<float, 3> centre{};       // of its sample, from the origin of the scene
    std::array<float, 3> offset{};       // from the axis (global): axes (0, y', z')
    std::array<float, 3> displacement{}; // of its sample (global)
    std::array<float, 3> rotation{};     // of its sample (global)
    std::array<float, 3> normal{};       // of its face (global)
};

// REQ-013-10: what the scene could keep within its budget.
enum class SectionDetail : std::uint8_t { Full, Simplified, Lines };

inline constexpr std::size_t kSectionTriangleBudget = 4'000'000;
inline constexpr std::size_t kSimplifiedRingPoints = 16;

class SectionScene
{
public:
    [[nodiscard]] const Eigen::Vector3d& origin() const noexcept { return m_origin; }
    [[nodiscard]] std::span<const SectionVertex> vertices() const noexcept { return m_vertices; }
    // Per vertex: the sample of `shape` it belongs to.
    [[nodiscard]] std::span<const std::uint32_t> vertexSamples() const noexcept
    {
        return m_vertexSamples;
    }
    // Three indices per triangle.
    [[nodiscard]] std::span<const std::uint32_t> triangles() const noexcept { return m_triangles; }
    [[nodiscard]] SectionDetail detail() const noexcept { return m_detail; }
    // The vertices, their values and the indices on the GPU.
    [[nodiscard]] std::size_t gpuBytes() const noexcept
    {
        return m_vertices.size() * (sizeof(SectionVertex) + sizeof(float)) +
               m_triangles.size() * sizeof(std::uint32_t);
    }

private:
    friend std::shared_ptr<const SectionScene>
    buildSectionScene(const core::ShapeSamples& shape, std::span<const SectionOutline> outlines,
                      std::size_t budget);

    Eigen::Vector3d m_origin = Eigen::Vector3d::Zero();
    std::vector<SectionVertex> m_vertices;
    std::vector<std::uint32_t> m_vertexSamples;
    std::vector<std::uint32_t> m_triangles;
    SectionDetail m_detail = SectionDetail::Full;
};

// The sections of the bars of `shape` (which must have its frames), the
// outline of bar i of shape.bars in outlines[i] (an empty one: the bar is
// left out). Only the flexible samples are extruded (a truss, without them,
// uses its ends); the two sides of a concentrated load make no quad. Over
// `budget` triangles: rings of at most kSimplifiedRingPoints points and
// straight bars from end to end (Simplified); still over it: an empty
// scene (Lines).
[[nodiscard]] std::shared_ptr<const SectionScene>
buildSectionScene(const core::ShapeSamples& shape, std::span<const SectionOutline> outlines,
                  std::size_t budget = kSectionTriangleBudget);

// REQ-013-09: the value of `field` at the sample of every vertex.
[[nodiscard]] std::shared_ptr<const std::vector<float>>
sectionValues(const SectionScene& scene, const core::FieldSamples& field);

// The triangles (three indices into `polygon` each) of a simple polygon,
// by ear clipping; empty for fewer than 3 points.
[[nodiscard]] std::vector<std::uint32_t> triangulate(std::span<const Eigen::Vector2d> polygon);

} // namespace fem::render
