#pragma once
// Feature 025 (design §5.4, ADR 0024; REQ-025-23): the section of the 3D
// elements of a result by a cut plane, computed on the CPU: each cut element
// is split into tetrahedra by its corners, and each vertex of the section
// lies on an edge between two element corners, with a weight. The values of
// any field follow by interpolation, without cutting again.

#include <fem/core/solid_fields.hpp>
#include <fem/core/static_analysis.hpp>
#include <fem/render/camera.hpp>
#include <fem/render/plane_scene.hpp>
#include <fem/render/solid_scene.hpp>

#include <array>
#include <atomic>
#include <cstdint>
#include <memory>
#include <optional>
#include <span>
#include <vector>

namespace fem::render {

class CutScene
{
public:
    // The section triangles (outline edges: those of the cut polygons);
    // displacements interpolated; triangleElements() gives the position of
    // the element in the SolidCorners elements.
    [[nodiscard]] const PlaneScene& section() const noexcept { return *m_section; }
    [[nodiscard]] const std::shared_ptr<const PlaneScene>& sectionPtr() const noexcept
    {
        return m_section;
    }
    // Per vertex: the two corners (SolidCorners order) and the weight of the
    // second (value = (1 - w) a + w b).
    [[nodiscard]] std::span<const std::array<std::uint32_t, 2>> corners() const noexcept
    {
        return m_corners;
    }
    [[nodiscard]] std::span<const float> weights() const noexcept { return m_weights; }
    [[nodiscard]] const CutPlane& plane() const noexcept { return m_plane; }
    [[nodiscard]] bool empty() const noexcept { return !m_section || m_section->empty(); }

private:
    friend std::shared_ptr<const CutScene> buildCutScene(const core::StaticResult& result,
                                                         const core::SolidCorners& corners,
                                                         const CutPlane& plane,
                                                         const std::atomic<bool>* cancel);

    std::shared_ptr<const PlaneScene> m_section;
    std::vector<std::array<std::uint32_t, 2>> m_corners;
    std::vector<float> m_weights;
    CutPlane m_plane;
    // For pickCut: per cut element (ascending position in the SolidCorners
    // elements), its element, first corner and its corners' nodes and
    // positions (from the origin of the section, with the displacements).
    std::vector<std::uint32_t> m_cutPositions;
    std::vector<core::ElementIndex> m_cutElements;
    std::vector<std::uint32_t> m_cutFirstCorners;  // in SolidCorners order
    std::vector<std::uint32_t> m_cutCornerOffsets; // into the two below; one more at the end
    std::vector<core::NodeIndex> m_cutNodes;
    std::vector<PlaneVertex> m_cutPoints;

    friend std::optional<SolidPick> pickCut(const CutScene& scene, double scale,
                                            const Camera& camera, const Vec2& pixel);
};

// The section by `plane` (undeformed positions); nullptr when cancelled.
// In parallel over the elements.
[[nodiscard]] std::shared_ptr<const CutScene>
buildCutScene(const core::StaticResult& result, const core::SolidCorners& corners,
              const CutPlane& plane, const std::atomic<bool>* cancel = nullptr);

// The values of a field per vertex of the section.
[[nodiscard]] std::shared_ptr<const std::vector<float>> cutValues(const CutScene& scene,
                                                                  const core::SolidField& field);

// REQ-025-24: the element of the section under `pixel`.
[[nodiscard]] std::optional<SolidPick> pickCut(const CutScene& scene, double scale,
                                               const Camera& camera, const Vec2& pixel);

} // namespace fem::render
