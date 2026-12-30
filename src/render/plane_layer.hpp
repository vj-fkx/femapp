#pragma once

// Feature 024 (design §5.4, §5.5; REQ-024-10, 17, 20): the GPU pass of the
// 2D elements of a result: faces colored by a value per corner and moved
// with the deformed shape, the outline of every element (and of the
// original shape on request); and the highlighted region edges. Private to
// the render module.

#include <fem/render/camera.hpp>
#include <fem/render/plane_scene.hpp>
#include <fem/render/result_display.hpp>
#include <fem/render/solid_scene.hpp>

#include <QSize>
#include <QString>

#include <array>
#include <cstdint>
#include <memory>
#include <optional>
#include <vector>

class QRhi;
class QRhiCommandBuffer;
class QRhiRenderPassDescriptor;
class QRhiResourceUpdateBatch;
class QRhiViewport;

namespace fem::render {

// What the renderer needs to know about the 2D elements for one frame.
struct PlaneFrame
{
    const PlaneScene* scene = nullptr;          // none: no faces
    std::uint64_t sceneVersion = 0;             // a new scene at the same address
    bool shown = true;                          // hidden: no faces, the buffers kept
    const std::vector<float>* values = nullptr; // per corner; none: plain
    std::uint64_t valueVersion = 0;
    ResultDisplay display;
    double scale = 0.0; // of the deformed shape this frame (0: the model)
    // REQ-024-10: polylines (model coordinates) drawn thick, on top, in any
    // mode.
    const std::vector<std::vector<Eigen::Vector3d>>* highlight = nullptr;
    std::uint64_t highlightVersion = 0;
    // Feature 025 (REQ-025-22, 23): the faces and outlines on the positive
    // side of `clip` (undeformed, model coordinates) are discarded.
    // NOLINTBEGIN(readability-redundant-member-init): GCC warns without the {}
    std::optional<CutPlane> clip{};
    bool shaded = false; // 3D faces: lit by a headlight
    // REQ-025-09: drawn over coincident faces (no depth bias) and without
    // outlines, in `plainColor`.
    bool overlay = false;
    std::optional<std::array<float, 4>> plainColor{}; // none: the default
    // NOLINTEND(readability-redundant-member-init)
};

class PlaneLayer
{
public:
    PlaneLayer();
    ~PlaneLayer();
    PlaneLayer(const PlaneLayer&) = delete;
    PlaneLayer& operator=(const PlaneLayer&) = delete;
    PlaneLayer(PlaneLayer&&) = delete;
    PlaneLayer& operator=(PlaneLayer&&) = delete;

    [[nodiscard]] bool create(QRhi* rhi, QRhiRenderPassDescriptor* renderPass, int sampleCount,
                              QString* error);
    void release();
    [[nodiscard]] bool prepare(QRhiResourceUpdateBatch* updates, const PlaneFrame& frame,
                               const Camera& camera, QSize pixelSize, double devicePixelRatio,
                               QString* error);
    // The faces and outlines, depth tested.
    void draw(QRhiCommandBuffer* commandBuffer, const QRhiViewport& viewport) const;
    // The highlighted edges, over everything.
    void drawHighlight(QRhiCommandBuffer* commandBuffer, const QRhiViewport& viewport) const;

    // For the tests: the buffers sent so far.
    struct Uploads
    {
        int geometry = 0;
        int values = 0;
        int highlight = 0;
    };
    [[nodiscard]] Uploads uploads() const noexcept;

private:
    struct Impl;
    std::unique_ptr<Impl> m_impl;
};

} // namespace fem::render
