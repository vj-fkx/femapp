#pragma once

// Feature 013 (design §5.3; REQ-013-04, 06): the GPU pass of a force
// diagram: the fill, translucent, without writing depth, then the outline.
// The scale is a uniform: changing it sends nothing. Private to the render
// module.

#include <fem/render/camera.hpp>
#include <fem/render/diagram_scene.hpp>
#include <fem/render/result_display.hpp>

#include <QSize>
#include <QString>

#include <cstdint>
#include <memory>

class QRhi;
class QRhiCommandBuffer;
class QRhiRenderPassDescriptor;
class QRhiResourceUpdateBatch;
class QRhiViewport;

namespace fem::render {

// What the renderer needs to know about the diagram for one frame.
struct DiagramFrame
{
    const DiagramScene* scene = nullptr; // none: no diagram
    std::uint64_t version = 0;           // changes with the scene
    DiagramDisplay display;
};

class DiagramLayer
{
public:
    DiagramLayer();
    ~DiagramLayer();
    DiagramLayer(const DiagramLayer&) = delete;
    DiagramLayer& operator=(const DiagramLayer&) = delete;
    DiagramLayer(DiagramLayer&&) = delete;
    DiagramLayer& operator=(DiagramLayer&&) = delete;

    [[nodiscard]] bool create(QRhi* rhi, QRhiRenderPassDescriptor* renderPass, int sampleCount,
                              QString* error);
    void release();
    [[nodiscard]] bool prepare(QRhiResourceUpdateBatch* updates, const DiagramFrame& frame,
                               const Camera& camera, QString* error);
    void draw(QRhiCommandBuffer* commandBuffer, const QRhiViewport& viewport) const;

    // For the tests (REQ-013-04): the scenes sent so far.
    [[nodiscard]] int uploads() const noexcept;

private:
    struct Impl;
    std::unique_ptr<Impl> m_impl;
};

} // namespace fem::render
