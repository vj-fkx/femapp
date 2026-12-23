#pragma once
// Feature 025 (design §5.4, ADR 0024; REQ-025-23): the section of the 3D
// elements of a result by a cut plane, computed on the CPU: each cut element
// is split into tetrahedra by its corners, and each vertex of the section
// lies on an edge between two element corners, with a weight. The values of
// any field follow by interpolation, without cutting again.
// Feature 028 (design §5.6; REQ-028-20): a quadratic element is first split
// into linear sub-elements (Tet10: 8 Tet4; Hex20, Hex27: 8 Hex8; Wedge15,
// Wedge18: 8 Wedge6; Pyramid13, Pyramid14: 6 Pyramid5 and 4 Tet4) over its
// nodes and a few points evaluated by its shape functions, each cut as above.
// Feature 029 (design §5.6; REQ-029-13): the Pyramid14 uses its base centre
// node where the Pyramid13 evaluates that point.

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

// A section vertex's end that is an evaluated point (CutScene::corners()):
// the flag and the index in evaluatedPoints().
inline constexpr std::uint32_t kEvaluatedCorner = 0x80000000U;

// Feature 028: a point inside a quadratic element (not a node), whose value
// is sum N_i(point) v_i over the element's corners from firstCorner on.
struct CutPoint
{
    std::uint32_t firstCorner = 0;
    core::ElementType type = core::ElementType::Tet10;
    std::uint8_t point = 0; // the evaluated sub-node of the type
};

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
    // Per vertex: the two corners (SolidCorners order, or kEvaluatedCorner |
    // index in evaluatedPoints()) and the weight of the second (value =
    // (1 - w) a + w b).
    [[nodiscard]] std::span<const std::array<std::uint32_t, 2>> corners() const noexcept
    {
        return m_corners;
    }
    [[nodiscard]] std::span<const CutPoint> evaluatedPoints() const noexcept { return m_points; }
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
    std::vector<CutPoint> m_points;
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

// REQ-025-24: the element of the section under `pixel` and its nearest node
// (REQ-028-21: middle nodes too).
[[nodiscard]] std::optional<SolidPick> pickCut(const CutScene& scene, double scale,
                                               const Camera& camera, const Vec2& pixel);

} // namespace fem::render
