#pragma once

#include "diagram_layer.hpp"
#include "drawing_gpu.hpp"
#include "mesh_gpu.hpp"
#include "plane_layer.hpp"
#include "result_layer.hpp"
#include "section_layer.hpp"
#include "symbol_layer.hpp"

#include <fem/render/camera.hpp>

#include <QSize>
#include <QString>

#include <memory>

class QRhi;
class QRhiBuffer;
class QRhiCommandBuffer;
class QRhiGraphicsPipeline;
class QRhiRenderPassDescriptor;
class QRhiRenderTarget;
class QRhiResourceUpdateBatch;
class QRhiSampler;
class QRhiShaderResourceBindings;
class QRhiTexture;

namespace fem::render {

struct FrameParams
{
    const Camera* camera = nullptr;
    QSize pixelSize;               // size of the render target, in physical pixels
    double devicePixelRatio = 1.0; // physical pixels per logical pixel
    bool showGrid = true;
    bool showAxes = true;
    MeshFrame mesh;       // REQ-004-09: the mesh, if any
    DrawingFrame drawing; // REQ-005-33: the drawing, if any
    SymbolFrame symbols;  // REQ-010-22: supports, loads and local axes
    // REQ-012-01: with `resultsShown` and a result scene, the result is
    // drawn instead of the mesh.
    ResultFrame results;
    bool resultsShown = false;
    // REQ-013-01: the diagram of a force over the bars, if any.
    DiagramFrame diagram{};
    // REQ-013-07: the bars with their sections, if any.
    SectionFrame sections{};
    // REQ-024-10, 17, 20: the 2D elements of the result and the highlighted
    // region edges.
    PlaneFrame plane{};
    // REQ-025-22, 23: the outer faces of the 3D elements (with the clip
    // plane) and the cut section, drawn with the result.
    PlaneFrame solid{};
    PlaneFrame cut{};
    // REQ-025-09: the chosen faces, flat colored over the model in any mode.
    PlaneFrame faces{};
};

// Owns the GPU resources of the viewport and draws a frame into any render
// target. It knows nothing about widgets, so it also runs against an
// offscreen target with the Null backend (REQ-002-29).
class SceneRenderer
{
public:
    SceneRenderer();
    ~SceneRenderer();
    SceneRenderer(const SceneRenderer&) = delete;
    SceneRenderer& operator=(const SceneRenderer&) = delete;
    SceneRenderer(SceneRenderer&&) = delete;
    SceneRenderer& operator=(SceneRenderer&&) = delete;

    // Creates pipelines and buffers for render targets compatible with
    // `renderPass` and `sampleCount`. Returns false, with errorString() set,
    // when a shader or a GPU resource cannot be created.
    [[nodiscard]] bool initialize(QRhi* rhi, QRhiRenderPassDescriptor* renderPass, int sampleCount);
    [[nodiscard]] bool isInitialized() const noexcept { return m_rhi != nullptr; }
    [[nodiscard]] const QString& errorString() const noexcept { return m_error; }

    // Records one frame: mesh, grid, selected nodes, then the axis indicator.
    // Returns false, with errorString() set, if the mesh cannot be sent to
    // the GPU.
    [[nodiscard]] bool render(QRhiCommandBuffer* commandBuffer, QRhiRenderTarget* target,
                              const FrameParams& params);

    void release();

    // For the tests (REQ-012-08, 13): the result buffers sent so far.
    [[nodiscard]] ResultLayer::Uploads resultUploads() const noexcept
    {
        return m_results.uploads();
    }
    // REQ-013-04: the diagram scenes sent so far.
    [[nodiscard]] int diagramUploads() const noexcept { return m_diagram.uploads(); }
    // REQ-013-09: the section buffers sent so far.
    [[nodiscard]] SectionLayer::Uploads sectionUploads() const noexcept
    {
        return m_sections.uploads();
    }
    // REQ-024-17: the plane buffers sent so far.
    [[nodiscard]] PlaneLayer::Uploads planeUploads() const noexcept { return m_plane.uploads(); }
    // REQ-025-22, 23: the solid surface and cut buffers sent so far.
    [[nodiscard]] PlaneLayer::Uploads solidUploads() const noexcept { return m_solid.uploads(); }
    [[nodiscard]] PlaneLayer::Uploads cutUploads() const noexcept { return m_cut.uploads(); }

private:
    [[nodiscard]] bool createGrid(QRhiRenderPassDescriptor* renderPass, int sampleCount,
                                  QRhiResourceUpdateBatch* updates);
    [[nodiscard]] bool createGizmo(QRhiRenderPassDescriptor* renderPass, int sampleCount,
                                   QRhiResourceUpdateBatch* updates);
    [[nodiscard]] bool createLabels(QRhiRenderPassDescriptor* renderPass, int sampleCount,
                                    QRhiResourceUpdateBatch* updates);
    [[nodiscard]] bool updateLabelAtlas(double devicePixelRatio, QRhiResourceUpdateBatch* updates);
    void updateGridUniforms(const FrameParams& params, QRhiResourceUpdateBatch* updates);
    void updateGizmoUniforms(const FrameParams& params, QRhiResourceUpdateBatch* updates);

    QRhi* m_rhi = nullptr;
    MeshGpu m_mesh;
    DrawingGpu m_drawing;
    SymbolLayer m_symbols;
    ResultLayer m_results;
    DiagramLayer m_diagram;
    SectionLayer m_sections;
    PlaneLayer m_plane;
    PlaneLayer m_solid;
    PlaneLayer m_cut;
    PlaneLayer m_faces;
    QString m_error;
    // Uploads of static data recorded by initialize(), submitted with the
    // first frame. Owned by the QRhi until then.
    QRhiResourceUpdateBatch* m_pendingUpdates = nullptr;

    std::unique_ptr<QRhiBuffer> m_gridVertices;
    std::unique_ptr<QRhiBuffer> m_gridUniforms;
    std::unique_ptr<QRhiShaderResourceBindings> m_gridBindings;
    std::unique_ptr<QRhiGraphicsPipeline> m_gridPipeline;

    std::unique_ptr<QRhiBuffer> m_gizmoVertices;
    std::unique_ptr<QRhiBuffer> m_gizmoUniforms;
    std::unique_ptr<QRhiShaderResourceBindings> m_gizmoBindings;
    std::unique_ptr<QRhiGraphicsPipeline> m_gizmoPipeline;
    int m_gizmoVertexCount = 0;

    std::unique_ptr<QRhiBuffer> m_labelVertices;
    std::unique_ptr<QRhiBuffer> m_labelUniforms;
    std::unique_ptr<QRhiTexture> m_labelAtlas;
    std::unique_ptr<QRhiSampler> m_labelSampler;
    std::unique_ptr<QRhiShaderResourceBindings> m_labelBindings;
    std::unique_ptr<QRhiGraphicsPipeline> m_labelPipeline;
    int m_labelVertexCount = 0;
    int m_labelAtlasCellSize = 0;
};

} // namespace fem::render
