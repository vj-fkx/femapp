#include "section_layer.hpp"

#include "rhi_util.hpp"

#include <fem/render/colormap.hpp>

#include <rhi/qrhi.h>

#include <algorithm>
#include <array>
#include <cstddef>
#include <initializer_list>
#include <limits>

namespace fem::render {

namespace {

using detail::copyMatrix;
using detail::kMatrixFloats;
using detail::kVectorFloats;
using detail::loadShader;
using detail::toOpenGlDepth;
using detail::toQt;

constexpr int kUniformFloats = 2 * kMatrixFloats + 4 * kVectorFloats;
constexpr std::array<float, 3> kPlainColor = {0.62F, 0.66F, 0.74F};

} // namespace

struct SectionLayer::Impl
{
    QRhi* rhi = nullptr;
    std::unique_ptr<QRhiBuffer> uniforms;
    std::unique_ptr<QRhiShaderResourceBindings> bindings;
    std::unique_ptr<QRhiTexture> colormap;
    std::unique_ptr<QRhiSampler> sampler;
    std::unique_ptr<QRhiGraphicsPipeline> pipeline;
    std::unique_ptr<QRhiBuffer> vertices;
    std::unique_ptr<QRhiBuffer> values;
    std::unique_ptr<QRhiBuffer> indices;
    quint32 indexCount = 0;
    const SectionScene* scene = nullptr;
    std::uint64_t version = 0;
    std::uint64_t valueVersion = 0;
    const std::vector<float>* valuesSent = nullptr;
    bool textureUploaded = false;
    bool hidden = false;
    Uploads uploads;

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
            *error = QStringLiteral("could not create a section buffer of %1 bytes").arg(size);
            return {};
        }
        updates->uploadStaticBuffer(buffer.get(), data);
        return buffer;
    }
};

SectionLayer::SectionLayer()
    : m_impl(std::make_unique<Impl>())
{}

SectionLayer::~SectionLayer() = default;

bool SectionLayer::create(QRhi* rhi, QRhiRenderPassDescriptor* renderPass, int sampleCount,
                          QString* error)
{
    release();
    Impl& d = *m_impl;
    d.rhi = rhi;
    const QShader vert = loadShader(QStringLiteral("section.vert"), error);
    const QShader frag = loadShader(QStringLiteral("section.frag"), error);
    if (!vert.isValid() || !frag.isValid()) {
        return false;
    }
    const QImage scale = colormapImage();
    d.colormap.reset(rhi->newTexture(QRhiTexture::RGBA8, scale.size()));
    d.sampler.reset(rhi->newSampler(QRhiSampler::Linear, QRhiSampler::Linear, QRhiSampler::None,
                                    QRhiSampler::ClampToEdge, QRhiSampler::ClampToEdge));
    d.uniforms.reset(rhi->newBuffer(QRhiBuffer::Dynamic, QRhiBuffer::UniformBuffer,
                                    kUniformFloats * sizeof(float)));
    if (!d.colormap->create() || !d.sampler->create() || !d.uniforms->create()) {
        *error = QStringLiteral("could not create the section resources");
        return false;
    }
    d.bindings.reset(rhi->newShaderResourceBindings());
    d.bindings->setBindings({
        QRhiShaderResourceBinding::uniformBuffer(
            0, QRhiShaderResourceBinding::VertexStage | QRhiShaderResourceBinding::FragmentStage,
            d.uniforms.get()),
        QRhiShaderResourceBinding::sampledTexture(1, QRhiShaderResourceBinding::FragmentStage,
                                                  d.colormap.get(), d.sampler.get()),
    });
    if (!d.bindings->create()) {
        *error = QStringLiteral("could not create the section resource bindings");
        return false;
    }
    QRhiVertexInputLayout layout;
    layout.setBindings({{sizeof(SectionVertex)}, {sizeof(float)}});
    layout.setAttributes({{0, 0, QRhiVertexInputAttribute::Float3,
                           static_cast<quint32>(offsetof(SectionVertex, centre))},
                          {0, 1, QRhiVertexInputAttribute::Float3,
                           static_cast<quint32>(offsetof(SectionVertex, offset))},
                          {0, 2, QRhiVertexInputAttribute::Float3,
                           static_cast<quint32>(offsetof(SectionVertex, displacement))},
                          {0, 3, QRhiVertexInputAttribute::Float3,
                           static_cast<quint32>(offsetof(SectionVertex, rotation))},
                          {0, 4, QRhiVertexInputAttribute::Float3,
                           static_cast<quint32>(offsetof(SectionVertex, normal))},
                          {1, 5, QRhiVertexInputAttribute::Float, 0}});
    d.pipeline.reset(rhi->newGraphicsPipeline());
    d.pipeline->setShaderStages(
        {{QRhiShaderStage::Vertex, vert}, {QRhiShaderStage::Fragment, frag}});
    d.pipeline->setVertexInputLayout(layout);
    d.pipeline->setTopology(QRhiGraphicsPipeline::Triangles);
    d.pipeline->setCullMode(QRhiGraphicsPipeline::None);
    d.pipeline->setDepthTest(true);
    d.pipeline->setDepthWrite(true);
    d.pipeline->setDepthOp(QRhiGraphicsPipeline::LessOrEqual);
    d.pipeline->setSampleCount(sampleCount);
    d.pipeline->setShaderResourceBindings(d.bindings.get());
    d.pipeline->setRenderPassDescriptor(renderPass);
    if (!d.pipeline->create()) {
        *error = QStringLiteral("could not create the section pipeline");
        return false;
    }
    return true;
}

void SectionLayer::release()
{
    *m_impl = Impl{};
}

bool SectionLayer::prepare(QRhiResourceUpdateBatch* updates, const SectionFrame& frame,
                           const Camera& camera, QString* error)
{
    Impl& d = *m_impl;
    if (d.rhi == nullptr) {
        return false;
    }
    if (!d.textureUploaded) {
        updates->uploadTexture(d.colormap.get(), colormapImage());
        d.textureUploaded = true;
    }
    const SectionScene* scene = frame.scene;
    if (scene == nullptr) {
        d.scene = nullptr;
        return true;
    }
    d.hidden = !frame.shown;
    if (d.hidden) {
        return true;
    }
    const bool newScene = d.scene != scene || d.version != frame.version;
    if (newScene) {
        const auto vertices = scene->vertices();
        const auto triangles = scene->triangles();
        d.vertices =
            d.staticBuffer(QRhiBuffer::VertexBuffer, static_cast<quint32>(vertices.size_bytes()),
                           vertices.data(), updates, error);
        d.indices =
            d.staticBuffer(QRhiBuffer::IndexBuffer, static_cast<quint32>(triangles.size_bytes()),
                           triangles.data(), updates, error);
        if (!error->isEmpty()) {
            return false;
        }
        d.indexCount = static_cast<quint32>(triangles.size());
        d.scene = scene;
        d.version = frame.version;
        ++d.uploads.geometry;
    }
    // The values: with the quantity; NaN (plain) without them.
    if (newScene || d.valueVersion != frame.valueVersion || d.valuesSent != frame.values) {
        std::vector<float> values(scene->vertices().size(),
                                  std::numeric_limits<float>::quiet_NaN());
        if (frame.values != nullptr && frame.values->size() == values.size()) {
            values = *frame.values;
        }
        d.values = d.staticBuffer(QRhiBuffer::VertexBuffer,
                                  static_cast<quint32>(values.size() * sizeof(float)),
                                  values.data(), updates, error);
        if (!error->isEmpty()) {
            return false;
        }
        d.valueVersion = frame.valueVersion;
        d.valuesSent = frame.values;
        ++d.uploads.values;
    }
    const Mat4 view = camera.viewMatrixRelativeToTarget();
    const QMatrix4x4 viewProjection =
        d.rhi->clipSpaceCorrMatrix() * toQt(toOpenGlDepth(camera.projectionMatrix()) * view);
    const Eigen::Vector3d origin = scene->origin() - camera.target();
    const ResultDisplay& display = frame.display;
    std::array<float, kUniformFloats> data{};
    copyMatrix(viewProjection, data.data());
    copyMatrix(toQt(view), data.data() + kMatrixFloats);
    std::size_t i = static_cast<std::size_t>(kMatrixFloats) * 2;
    const auto put = [&](std::initializer_list<float> values) {
        for (const float v : values) {
            data.at(i++) = v;
        }
    };
    put({static_cast<float>(origin.x()), static_cast<float>(origin.y()),
         static_cast<float>(origin.z()), 0.0F});
    put({static_cast<float>(frame.scale), display.colored && frame.values != nullptr ? 1.0F : 0.0F,
         static_cast<float>(std::max(display.bands, 0)), 0.0F});
    put({static_cast<float>(display.min), static_cast<float>(display.max), 0.0F, 0.0F});
    put({kPlainColor[0], kPlainColor[1], kPlainColor[2], 1.0F});
    updates->updateDynamicBuffer(d.uniforms.get(), 0, static_cast<quint32>(sizeof(data)),
                                 data.data());
    return true;
}

void SectionLayer::draw(QRhiCommandBuffer* commandBuffer, const QRhiViewport& viewport) const
{
    const Impl& d = *m_impl;
    if (d.hidden || d.scene == nullptr || !d.vertices || !d.values || !d.indices ||
        d.indexCount == 0) {
        return;
    }
    commandBuffer->setGraphicsPipeline(d.pipeline.get());
    commandBuffer->setViewport(viewport);
    commandBuffer->setShaderResources();
    const std::array<QRhiCommandBuffer::VertexInput, 2> inputs = {{
        {d.vertices.get(), 0},
        {d.values.get(), 0},
    }};
    commandBuffer->setVertexInput(0, 2, inputs.data(), d.indices.get(), 0,
                                  QRhiCommandBuffer::IndexUInt32);
    commandBuffer->drawIndexed(d.indexCount);
}

SectionLayer::Uploads SectionLayer::uploads() const noexcept
{
    return m_impl->uploads;
}

} // namespace fem::render
