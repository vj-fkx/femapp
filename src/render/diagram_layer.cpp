#include "diagram_layer.hpp"

#include "rhi_util.hpp"

#include <rhi/qrhi.h>

#include <array>
#include <cstddef>
#include <initializer_list>

namespace fem::render {

namespace {

using detail::copyMatrix;
using detail::kMatrixFloats;
using detail::kVectorFloats;
using detail::loadShader;
using detail::toOpenGlDepth;
using detail::toQt;

constexpr int kUniformFloats = kMatrixFloats + 5 * kVectorFloats;
constexpr float kFillAlpha = 0.35F;
constexpr std::array<float, 3> kPositiveColor = {0.25F, 0.55F, 1.0F};
constexpr std::array<float, 3> kNegativeColor = {1.0F, 0.55F, 0.15F};
constexpr std::array<float, 3> kOutlineColor = {0.92F, 0.93F, 0.95F};

} // namespace

struct DiagramLayer::Impl
{
    QRhi* rhi = nullptr;
    // One uniform block per draw: the fill and the outline.
    std::array<std::unique_ptr<QRhiBuffer>, 2> uniforms;
    std::array<std::unique_ptr<QRhiShaderResourceBindings>, 2> bindings;
    std::unique_ptr<QRhiGraphicsPipeline> fillPipeline;
    std::unique_ptr<QRhiGraphicsPipeline> linePipeline;
    std::unique_ptr<QRhiBuffer> vertices;
    std::unique_ptr<QRhiBuffer> triangles;
    std::unique_ptr<QRhiBuffer> lines;
    quint32 triangleCount = 0; // indices
    quint32 lineCount = 0;
    const DiagramScene* scene = nullptr;
    std::uint64_t version = 0;
    int uploads = 0;

    [[nodiscard]] std::unique_ptr<QRhiBuffer> staticBuffer(QRhiBuffer::UsageFlags usage,
                                                           quint32 size, const void* data,
                                                           QRhiResourceUpdateBatch* updates,
                                                           QString* error) const
    {
        if (size == 0) {
            return {};
        }
        std::unique_ptr<QRhiBuffer> buffer(rhi->newBuffer(QRhiBuffer::Static, usage, size));
        if (!buffer->create()) {
            *error = QStringLiteral("could not create a diagram buffer of %1 bytes").arg(size);
            return {};
        }
        updates->uploadStaticBuffer(buffer.get(), data);
        return buffer;
    }
};

DiagramLayer::DiagramLayer()
    : m_impl(std::make_unique<Impl>())
{}

DiagramLayer::~DiagramLayer() = default;

bool DiagramLayer::create(QRhi* rhi, QRhiRenderPassDescriptor* renderPass, int sampleCount,
                          QString* error)
{
    release();
    Impl& d = *m_impl;
    d.rhi = rhi;
    const QShader vert = loadShader(QStringLiteral("diagram.vert"), error);
    const QShader frag = loadShader(QStringLiteral("diagram.frag"), error);
    if (!vert.isValid() || !frag.isValid()) {
        return false;
    }
    for (std::size_t i = 0; i < 2; ++i) {
        d.uniforms.at(i).reset(rhi->newBuffer(QRhiBuffer::Dynamic, QRhiBuffer::UniformBuffer,
                                              kUniformFloats * sizeof(float)));
        if (!d.uniforms.at(i)->create()) {
            *error = QStringLiteral("could not create the diagram uniform buffers");
            return false;
        }
        d.bindings.at(i).reset(rhi->newShaderResourceBindings());
        d.bindings.at(i)->setBindings({QRhiShaderResourceBinding::uniformBuffer(
            0, QRhiShaderResourceBinding::VertexStage | QRhiShaderResourceBinding::FragmentStage,
            d.uniforms.at(i).get())});
        if (!d.bindings.at(i)->create()) {
            *error = QStringLiteral("could not create the diagram resource bindings");
            return false;
        }
    }
    QRhiVertexInputLayout layout;
    layout.setBindings({{sizeof(DiagramVertex)}});
    layout.setAttributes({{0, 0, QRhiVertexInputAttribute::Float3,
                           static_cast<quint32>(offsetof(DiagramVertex, base))},
                          {0, 1, QRhiVertexInputAttribute::Float3,
                           static_cast<quint32>(offsetof(DiagramVertex, direction))},
                          {0, 2, QRhiVertexInputAttribute::Float,
                           static_cast<quint32>(offsetof(DiagramVertex, value))},
                          {0, 3, QRhiVertexInputAttribute::Float,
                           static_cast<quint32>(offsetof(DiagramVertex, tip))}});
    const auto make = [&](QRhiGraphicsPipeline::Topology topology, bool blend) {
        QRhiGraphicsPipeline* pipeline = rhi->newGraphicsPipeline();
        pipeline->setShaderStages(
            {{QRhiShaderStage::Vertex, vert}, {QRhiShaderStage::Fragment, frag}});
        pipeline->setVertexInputLayout(layout);
        pipeline->setTopology(topology);
        pipeline->setCullMode(QRhiGraphicsPipeline::None);
        if (blend) {
            pipeline->setTargetBlends({detail::alphaBlend()});
        }
        // Tested against the bars, but never hiding anything.
        pipeline->setDepthTest(true);
        pipeline->setDepthWrite(false);
        pipeline->setDepthOp(QRhiGraphicsPipeline::LessOrEqual);
        pipeline->setSampleCount(sampleCount);
        pipeline->setShaderResourceBindings(d.bindings[0].get());
        pipeline->setRenderPassDescriptor(renderPass);
        return pipeline;
    };
    d.fillPipeline.reset(make(QRhiGraphicsPipeline::Triangles, true));
    d.linePipeline.reset(make(QRhiGraphicsPipeline::Lines, false));
    if (!d.fillPipeline->create() || !d.linePipeline->create()) {
        *error = QStringLiteral("could not create the diagram pipelines");
        return false;
    }
    return true;
}

void DiagramLayer::release()
{
    *m_impl = Impl{};
}

bool DiagramLayer::prepare(QRhiResourceUpdateBatch* updates, const DiagramFrame& frame,
                           const Camera& camera, QString* error)
{
    Impl& d = *m_impl;
    if (d.rhi == nullptr) {
        return false;
    }
    const DiagramScene* scene = frame.scene;
    if (scene == nullptr) {
        d.scene = nullptr;
        return true;
    }
    // The geometry: once per scene (REQ-013-04).
    if (d.scene != scene || d.version != frame.version) {
        const auto vertices = scene->vertices();
        const auto triangles = scene->triangles();
        const auto lines = scene->lines();
        d.vertices =
            d.staticBuffer(QRhiBuffer::VertexBuffer, static_cast<quint32>(vertices.size_bytes()),
                           vertices.data(), updates, error);
        d.triangles =
            d.staticBuffer(QRhiBuffer::IndexBuffer, static_cast<quint32>(triangles.size_bytes()),
                           triangles.data(), updates, error);
        d.lines = d.staticBuffer(QRhiBuffer::IndexBuffer, static_cast<quint32>(lines.size_bytes()),
                                 lines.data(), updates, error);
        if (!error->isEmpty()) {
            return false;
        }
        d.triangleCount = static_cast<quint32>(triangles.size());
        d.lineCount = static_cast<quint32>(lines.size());
        d.scene = scene;
        d.version = frame.version;
        ++d.uploads;
    }
    const Mat4 view = camera.viewMatrixRelativeToTarget();
    const QMatrix4x4 viewProjection =
        d.rhi->clipSpaceCorrMatrix() * toQt(toOpenGlDepth(camera.projectionMatrix()) * view);
    const Eigen::Vector3d offset = scene->origin() - camera.target();
    for (std::size_t pass = 0; pass < 2; ++pass) {
        std::array<float, kUniformFloats> data{};
        copyMatrix(viewProjection, data.data());
        std::size_t i = kMatrixFloats;
        const auto put = [&](std::initializer_list<float> values) {
            for (const float v : values) {
                data.at(i++) = v;
            }
        };
        put({static_cast<float>(offset.x()), static_cast<float>(offset.y()),
             static_cast<float>(offset.z()), 0.0F});
        put({static_cast<float>(frame.display.scale), pass == 1 ? 1.0F : 0.0F, 0.0F, 0.0F});
        put({kPositiveColor[0], kPositiveColor[1], kPositiveColor[2], kFillAlpha});
        put({kNegativeColor[0], kNegativeColor[1], kNegativeColor[2], kFillAlpha});
        put({kOutlineColor[0], kOutlineColor[1], kOutlineColor[2], 1.0F});
        updates->updateDynamicBuffer(d.uniforms.at(pass).get(), 0,
                                     static_cast<quint32>(sizeof(data)), data.data());
    }
    return true;
}

void DiagramLayer::draw(QRhiCommandBuffer* commandBuffer, const QRhiViewport& viewport) const
{
    const Impl& d = *m_impl;
    if (d.scene == nullptr || !d.vertices) {
        return;
    }
    const QRhiCommandBuffer::VertexInput input(d.vertices.get(), 0);
    if (d.triangles && d.triangleCount > 0) {
        commandBuffer->setGraphicsPipeline(d.fillPipeline.get());
        commandBuffer->setViewport(viewport);
        commandBuffer->setShaderResources(d.bindings[0].get());
        commandBuffer->setVertexInput(0, 1, &input, d.triangles.get(), 0,
                                      QRhiCommandBuffer::IndexUInt32);
        commandBuffer->drawIndexed(d.triangleCount);
    }
    if (d.lines && d.lineCount > 0) {
        commandBuffer->setGraphicsPipeline(d.linePipeline.get());
        commandBuffer->setViewport(viewport);
        commandBuffer->setShaderResources(d.bindings[1].get());
        commandBuffer->setVertexInput(0, 1, &input, d.lines.get(), 0,
                                      QRhiCommandBuffer::IndexUInt32);
        commandBuffer->drawIndexed(d.lineCount);
    }
}

int DiagramLayer::uploads() const noexcept
{
    return m_impl->uploads;
}

} // namespace fem::render
