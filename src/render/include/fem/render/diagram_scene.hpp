#pragma once

// Feature 013 (design §5.3; REQ-013-02, 03, 04): the diagram of an internal
// force on the bars, ready for the GPU: per sample, a vertex on the axis
// and one at the tip of its ordinate (the shader moves the tip by
// scale x value x direction); a strip of two triangles between consecutive
// samples of a bar and the outline along the tips, closed at the ends of
// the bar. The two sides of a concentrated load make a vertical step of the
// outline at the load.

#include <fem/core/mesh.hpp>
#include <fem/core/result_sampling.hpp>

#include <Eigen/Core>
#include <array>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <span>
#include <vector>

namespace fem::render {

struct DiagramVertex
{
    std::array<float, 3> base{};      // on the axis, from the origin of the scene
    std::array<float, 3> direction{}; // of the ordinate (global, unit)
    float value = 0.0F;               // of the force (0 without one)
    float tip = 0.0F;                 // 0 on the axis, 1 at the tip
};

class DiagramScene
{
public:
    [[nodiscard]] const Eigen::Vector3d& origin() const noexcept { return m_origin; }
    // Two per sample of `shape`: 2k on the axis, 2k + 1 at the tip.
    [[nodiscard]] std::span<const DiagramVertex> vertices() const noexcept { return m_vertices; }
    // Triangles (3 indices each) and outline segments (2 each).
    [[nodiscard]] std::span<const std::uint32_t> triangles() const noexcept { return m_triangles; }
    [[nodiscard]] std::span<const std::uint32_t> lines() const noexcept { return m_lines; }
    [[nodiscard]] core::ResultQuantity quantity() const noexcept { return m_quantity; }
    [[nodiscard]] std::size_t gpuBytes() const noexcept
    {
        return m_vertices.size() * sizeof(DiagramVertex) +
               (m_triangles.size() + m_lines.size()) * sizeof(std::uint32_t);
    }

private:
    friend std::shared_ptr<const DiagramScene> buildDiagramScene(const core::ShapeSamples& shape,
                                                                 const core::FieldSamples& field);

    Eigen::Vector3d m_origin = Eigen::Vector3d::Zero();
    std::vector<DiagramVertex> m_vertices;
    std::vector<std::uint32_t> m_triangles;
    std::vector<std::uint32_t> m_lines;
    core::ResultQuantity m_quantity = core::ResultQuantity::Mz;
};

// The diagram of `field` (a force) on the samples of `shape`, which must
// have their frames (SampleOptions::frames); an empty scene without them.
// The direction of each ordinate is diagramAxis(force) of the sample's axes.
[[nodiscard]] std::shared_ptr<const DiagramScene>
buildDiagramScene(const core::ShapeSamples& shape, const core::FieldSamples& field);

// REQ-013-04: the factor that makes the largest |value| 8% of the largest
// side of the bars; 1 without a value.
inline constexpr double kDiagramScaleFraction = 0.08;
[[nodiscard]] double diagramAutoScale(const core::ShapeSamples& shape,
                                      const core::FieldSamples& field) noexcept;

} // namespace fem::render
