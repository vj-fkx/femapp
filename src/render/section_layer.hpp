#pragma once

// Feature 013 (design §5.5; REQ-013-08, 09): the GPU pass of the extruded
// sections: lit faces, moved with the deformed shape and colored by the
// result in the shader. The scale, the range and the bands are uniforms;
// another quantity sends only the values. Private to the render module.

#include <fem/render/camera.hpp>
#include <fem/render/result_display.hpp>
#include <fem/render/section_scene.hpp>

#include <QString>

#include <cstdint>
#include <memory>
#include <vector>

class QRhi;
class QRhiCommandBuffer;
class QRhiRenderPassDescriptor;
class QRhiResourceUpdateBatch;
class QRhiViewport;

namespace fem::render {

// What the renderer needs to know about the sections for one frame.
struct SectionFrame
{
    const SectionScene* scene = nullptr;        // none: no sections
    std::uint64_t version = 0;                  // changes with the scene
    const std::vector<float>* values = nullptr; // per vertex; none: plain
    std::uint64_t valueVersion = 0;
    ResultDisplay display; // colored, the range and the bands
    double scale = 0.0;    // of the deformed shape this frame (0: the model)
    bool shown = true;     // hidden: nothing drawn, the buffers kept
};

class SectionLayer
{
public:
    SectionLayer();
    ~SectionLayer();
    SectionLayer(const SectionLayer&) = delete;
    SectionLayer& operator=(const SectionLayer&) = delete;
    SectionLayer(SectionLayer&&) = delete;
    SectionLayer& operator=(SectionLayer&&) = delete;

    [[nodiscard]] bool create(QRhi* rhi, QRhiRenderPassDescriptor* renderPass, int sampleCount,
                              QString* error);
    void release();
    [[nodiscard]] bool prepare(QRhiResourceUpdateBatch* updates, const SectionFrame& frame,
                               const Camera& camera, QString* error);
    void draw(QRhiCommandBuffer* commandBuffer, const QRhiViewport& viewport) const;

    // For the tests (REQ-013-09): the buffers sent so far.
    struct Uploads
    {
        int geometry = 0;
        int values = 0;
    };
    [[nodiscard]] Uploads uploads() const noexcept;

private:
    struct Impl;
    std::unique_ptr<Impl> m_impl;
};

} // namespace fem::render
