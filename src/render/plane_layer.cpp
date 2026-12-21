#include "plane_layer.hpp"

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

// The uniforms of plane.vert/.frag.
constexpr int kFaceUniformFloats = kMatrixFloats + 7 * kVectorFloats;
// The uniforms of plane_line.vert/.frag (those of result_line and the clip).
constexpr int kLineUniformFloats = kMatrixFloats + 9 * kVectorFloats;
constexpr float kOutlineWidthPx = 1.0F;
constexpr float kOriginalWidthPx = 1.0F;
constexpr float kHighlightWidthPx = 4.0F;
constexpr std::array<float, 4> kPlainFaceColor = {0.62F, 0.66F, 0.74F, 1.0F};
constexpr std::array<float, 4> kOutlineColor = {0.12F, 0.12F, 0.14F, 1.0F};
constexpr std::array<float, 4> kNeutralColor = {0.55F, 0.57F, 0.62F, 1.0F};
constexpr std::array<float, 4> kHighlightColor = {1.0F, 0.55F, 0.0F, 1.0F};

// Two triangles covering the square [-1, 1]^2.
constexpr std::array<float, 12> kCorners = {-1, -1, 1, -1, 1, 1, -1, -1, 1, 1, -1, 1};

// The clip plane as the shaders take it: the normal (w: 1 on) and the point
// from the origin of the scene.
std::array<std::array<float, 4>, 2> clipVectors(const std::optional<CutPlane>& clip,
                                                const Eigen::Vector3d& origin)
{
    if (!clip) {
        return {};
    }
    const Eigen::Vector3d point = clip->point - origin;
    return {{{static_cast<float>(clip->normal.x()), static_cast<float>(clip->normal.y()),
              static_cast<float>(clip->normal.z()), 1.0F},
             {static_cast<float>(point.x()), static_cast<float>(point.y()),
              static_cast<float>(point.z()), 0.0F}}};
}

// Per segment, as plane_line.vert takes it.
struct SegmentGeometry
{
    std::array<float, 3> fromPosition;
    std::array<float, 3> fromDisplacement;
    std::array<float, 3> toPosition;
    std::array<float, 3> toDisplacement;
};

enum LinePass : std::uint8_t { kOriginal, kOutline, kHighlight, kLinePasses };

} // namespace

struct PlaneLayer::Impl
{
    QRhi* rhi = nullptr;
    std::unique_ptr<QRhiTexture> colormap;
    std::unique_ptr<QRhiSampler> sampler;
    std::unique_ptr<QRhiBuffer> corners;
    std::unique_ptr<QRhiBuffer> faceUniforms;
    std::unique_ptr<QRhiShaderResourceBindings> faceBindings;
    std::array<std::unique_ptr<QRhiBuffer>, kLinePasses> lineUniforms;
    std::array<std::unique_ptr<QRhiShaderResourceBindings>, kLinePasses> lineBindings;
    std::unique_ptr<QRhiGraphicsPipeline> facePipeline;
    std::unique_ptr<QRhiGraphicsPipeline> overlayPipeline; // no depth bias
    std::unique_ptr<QRhiGraphicsPipeline> linePipeline;
    std::unique_ptr<QRhiGraphicsPipeline> highlightPipeline;

    // The scene.
    std::unique_ptr<QRhiBuffer> vertices;
    std::unique_ptr<QRhiBuffer> values;
    std::unique_ptr<QRhiBuffer> triangles;
    std::unique_ptr<QRhiBuffer> outline;       // SegmentGeometry per edge
    std::unique_ptr<QRhiBuffer> outlineValues; // NaN, 2 per edge
    std::unique_ptr<QRhiBuffer> outlineFlags;  // 0 per edge
    quint32 indexCount = 0;
    quint32 edgeCount = 0;
    const PlaneScene* scene = nullptr;
    std::uint64_t sceneVersion = 0;
    std::uint64_t valueVersion = 0;
    const std::vector<float>* valuesSent = nullptr;
    bool drawFaces = false;
    bool drawOriginal = false;
    bool overlay = false;

    // The highlight.
    std::unique_ptr<QRhiBuffer> highlight;
    std::unique_ptr<QRhiBuffer> highlightValues;
    std::unique_ptr<QRhiBuffer> highlightFlags;
    quint32 highlightCount = 0;
    Eigen::Vector3d highlightOrigin = Eigen::Vector3d::Zero();
    const std::vector<std::vector<Eigen::Vector3d>>* highlightSent = nullptr;
    std::uint64_t highlightVersion = 0;
    bool highlightUploaded = false;

    bool staticUploaded = false;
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
            *error = QStringLiteral("could not create a plane buffer of %1 bytes").arg(size);
            return {};
        }
        updates->uploadStaticBuffer(buffer.get(), data);
        return buffer;
    }

    // Segments as result_line.vert takes them, with NaN values and no flags.
    bool uploadSegments(const std::vector<SegmentGeometry>& segments,
                        std::unique_ptr<QRhiBuffer>& geometry, std::unique_ptr<QRhiBuffer>& nan,
                        std::unique_ptr<QRhiBuffer>& flags, QRhiResourceUpdateBatch* updates,
                        QString* error) const
    {
        const std::vector<float> noValues(2 * segments.size(),
                                          std::numeric_limits<float>::quiet_NaN());
        const std::vector<std::uint32_t> noFlags(segments.size(), 0U);
        geometry = staticBuffer(QRhiBuffer::VertexBuffer,
                                static_cast<quint32>(segments.size() * sizeof(SegmentGeometry)),
                                segments.data(), updates, error);
        nan = staticBuffer(QRhiBuffer::VertexBuffer,
                           static_cast<quint32>(noValues.size() * sizeof(float)), noValues.data(),
                           updates, error);
        flags = staticBuffer(QRhiBuffer::VertexBuffer,
                             static_cast<quint32>(noFlags.size() * sizeof(std::uint32_t)),
                             noFlags.data(), updates, error);
        return error->isEmpty();
    }

    void drawLines(QRhiCommandBuffer* commandBuffer, const QRhiViewport& viewport,
                   QRhiGraphicsPipeline* pipeline, LinePass pass, QRhiBuffer* geometry,
                   QRhiBuffer* nan, QRhiBuffer* flags, quint32 count) const
    {
        const std::array<QRhiCommandBuffer::VertexInput, 4> inputs = {{
            {corners.get(), 0},
            {geometry, 0},
            {nan, 0},
            {flags, 0},
        }};
        commandBuffer->setGraphicsPipeline(pipeline);
        commandBuffer->setViewport(viewport);
        commandBuffer->setShaderResources(lineBindings.at(pass).get());
        commandBuffer->setVertexInput(0, 4, inputs.data());
        commandBuffer->draw(6, count);
    }
};

PlaneLayer::PlaneLayer()
    : m_impl(std::make_unique<Impl>())
{}

PlaneLayer::~PlaneLayer() = default;

bool PlaneLayer::create(QRhi* rhi, QRhiRenderPassDescriptor* renderPass, int sampleCount,
                        QString* error)
{
    release();
    Impl& d = *m_impl;
    d.rhi = rhi;
    const QShader faceVert = loadShader(QStringLiteral("plane.vert"), error);
    const QShader faceFrag = loadShader(QStringLiteral("plane.frag"), error);
    const QShader lineVert = loadShader(QStringLiteral("plane_line.vert"), error);
    const QShader lineFrag = loadShader(QStringLiteral("plane_line.frag"), error);
    if (!faceVert.isValid() || !faceFrag.isValid() || !lineVert.isValid() || !lineFrag.isValid()) {
        return false;
    }
    const QImage scale = colormapImage();
    d.colormap.reset(rhi->newTexture(QRhiTexture::RGBA8, scale.size()));
    d.sampler.reset(rhi->newSampler(QRhiSampler::Linear, QRhiSampler::Linear, QRhiSampler::None,
                                    QRhiSampler::ClampToEdge, QRhiSampler::ClampToEdge));
    d.corners.reset(rhi->newBuffer(QRhiBuffer::Immutable, QRhiBuffer::VertexBuffer,
                                   static_cast<quint32>(sizeof(kCorners))));
    d.faceUniforms.reset(rhi->newBuffer(QRhiBuffer::Dynamic, QRhiBuffer::UniformBuffer,
                                        kFaceUniformFloats * sizeof(float)));
    if (!d.colormap->create() || !d.sampler->create() || !d.corners->create() ||
        !d.faceUniforms->create()) {
        *error = QStringLiteral("could not create the plane resources");
        return false;
    }
    const auto makeBindings = [&](QRhiBuffer* uniforms) {
        std::unique_ptr<QRhiShaderResourceBindings> bindings(rhi->newShaderResourceBindings());
        bindings->setBindings({
            QRhiShaderResourceBinding::uniformBuffer(0,
                                                     QRhiShaderResourceBinding::VertexStage |
                                                         QRhiShaderResourceBinding::FragmentStage,
                                                     uniforms),
            QRhiShaderResourceBinding::sampledTexture(1, QRhiShaderResourceBinding::FragmentStage,
                                                      d.colormap.get(), d.sampler.get()),
        });
        return bindings;
    };
    d.faceBindings = makeBindings(d.faceUniforms.get());
    if (!d.faceBindings->create()) {
        *error = QStringLiteral("could not create the plane resource bindings");
        return false;
    }
    for (std::size_t i = 0; i < kLinePasses; ++i) {
        d.lineUniforms.at(i).reset(rhi->newBuffer(QRhiBuffer::Dynamic, QRhiBuffer::UniformBuffer,
                                                  kLineUniformFloats * sizeof(float)));
        if (!d.lineUniforms.at(i)->create()) {
            *error = QStringLiteral("could not create the plane uniform buffers");
            return false;
        }
        d.lineBindings.at(i) = makeBindings(d.lineUniforms.at(i).get());
        if (!d.lineBindings.at(i)->create()) {
            *error = QStringLiteral("could not create the plane resource bindings");
            return false;
        }
    }

    QRhiVertexInputLayout faces;
    faces.setBindings({{sizeof(PlaneVertex)}, {sizeof(float)}});
    faces.setAttributes({{0, 0, QRhiVertexInputAttribute::Float3,
                          static_cast<quint32>(offsetof(PlaneVertex, position))},
                         {0, 1, QRhiVertexInputAttribute::Float3,
                          static_cast<quint32>(offsetof(PlaneVertex, displacement))},
                         {1, 2, QRhiVertexInputAttribute::Float, 0}});
    QRhiVertexInputLayout lines;
    lines.setBindings({{2 * sizeof(float)},
                       {sizeof(SegmentGeometry), QRhiVertexInputBinding::PerInstance},
                       {2 * sizeof(float), QRhiVertexInputBinding::PerInstance},
                       {sizeof(std::uint32_t), QRhiVertexInputBinding::PerInstance}});
    lines.setAttributes({{0, 0, QRhiVertexInputAttribute::Float2, 0},
                         {1, 1, QRhiVertexInputAttribute::Float3,
                          static_cast<quint32>(offsetof(SegmentGeometry, fromPosition))},
                         {1, 2, QRhiVertexInputAttribute::Float3,
                          static_cast<quint32>(offsetof(SegmentGeometry, fromDisplacement))},
                         {1, 3, QRhiVertexInputAttribute::Float3,
                          static_cast<quint32>(offsetof(SegmentGeometry, toPosition))},
                         {1, 4, QRhiVertexInputAttribute::Float3,
                          static_cast<quint32>(offsetof(SegmentGeometry, toDisplacement))},
                         {2, 5, QRhiVertexInputAttribute::Float2, 0},
                         {3, 6, QRhiVertexInputAttribute::UNormByte4, 0}});

    const auto makePipeline = [&](const QShader& vert, const QShader& frag,
                                  const QRhiVertexInputLayout& layout,
                                  QRhiShaderResourceBindings* b, bool depthTest) {
        std::unique_ptr<QRhiGraphicsPipeline> pipeline(rhi->newGraphicsPipeline());
        pipeline->setShaderStages(
            {{QRhiShaderStage::Vertex, vert}, {QRhiShaderStage::Fragment, frag}});
        pipeline->setVertexInputLayout(layout);
        pipeline->setTopology(QRhiGraphicsPipeline::Triangles);
        pipeline->setCullMode(QRhiGraphicsPipeline::None);
        pipeline->setDepthTest(depthTest);
        pipeline->setDepthWrite(depthTest);
        pipeline->setDepthOp(QRhiGraphicsPipeline::LessOrEqual);
        pipeline->setSampleCount(sampleCount);
        pipeline->setShaderResourceBindings(b);
        pipeline->setRenderPassDescriptor(renderPass);
        return pipeline;
    };
    d.facePipeline = makePipeline(faceVert, faceFrag, faces, d.faceBindings.get(), true);
    // The faces pushed back, so that their outlines stay in front.
    d.facePipeline->setDepthBias(1);
    d.facePipeline->setSlopeScaledDepthBias(1.0F);
    d.overlayPipeline = makePipeline(faceVert, faceFrag, faces, d.faceBindings.get(), true);
    d.linePipeline =
        makePipeline(lineVert, lineFrag, lines, d.lineBindings.at(kOutline).get(), true);
    d.highlightPipeline =
        makePipeline(lineVert, lineFrag, lines, d.lineBindings.at(kHighlight).get(), false);
    if (!d.facePipeline->create() || !d.overlayPipeline->create() || !d.linePipeline->create() ||
        !d.highlightPipeline->create()) {
        *error = QStringLiteral("could not create the plane pipelines");
        return false;
    }
    return true;
}

void PlaneLayer::release()
{
    *m_impl = Impl{};
}

bool PlaneLayer::prepare(QRhiResourceUpdateBatch* updates, const PlaneFrame& frame,
                         const Camera& camera, QSize pixelSize, double devicePixelRatio,
                         QString* error)
{
    Impl& d = *m_impl;
    if (d.rhi == nullptr) {
        return false;
    }
    if (!d.staticUploaded) {
        updates->uploadStaticBuffer(d.corners.get(), kCorners.data());
        updates->uploadTexture(d.colormap.get(), colormapImage());
        d.staticUploaded = true;
    }
    const Mat4 view = camera.viewMatrixRelativeToTarget();
    const QMatrix4x4 viewProjection =
        d.rhi->clipSpaceCorrMatrix() * toQt(toOpenGlDepth(camera.projectionMatrix()) * view);
    const auto lineUniforms = [&](LinePass pass, const Eigen::Vector3d& offset, float scale,
                                  float width, const std::array<float, 4>& plain,
                                  const std::array<std::array<float, 4>, 2>& clip) {
        std::array<float, kLineUniformFloats> data{};
        copyMatrix(viewProjection, data.data());
        std::size_t i = kMatrixFloats;
        const auto put = [&](std::initializer_list<float> values) {
            for (const float v : values) {
                data.at(i++) = v;
            }
        };
        put({static_cast<float>(offset.x()), static_cast<float>(offset.y()),
             static_cast<float>(offset.z()), 0.0F});
        put({static_cast<float>(pixelSize.width()), static_cast<float>(pixelSize.height()),
             static_cast<float>(devicePixelRatio), 0.0F});
        put({scale, width, pass == kOriginal ? 1.0F : 0.0F, 0.0F});
        put({0.0F, 1.0F, 0.0F, 0.0F}); // never colored: the plain color
        for (const auto& color : {kNeutralColor, plain, kHighlightColor, clip[0], clip[1]}) {
            put({color[0], color[1], color[2], color[3]});
        }
        updates->updateDynamicBuffer(d.lineUniforms.at(pass).get(), 0,
                                     static_cast<quint32>(sizeof(data)), data.data());
    };

    // REQ-024-10: the highlighted edges, from the first point of the first.
    if (!d.highlightUploaded || d.highlightSent != frame.highlight ||
        d.highlightVersion != frame.highlightVersion) {
        std::vector<SegmentGeometry> segments;
        d.highlightOrigin = Eigen::Vector3d::Zero();
        if (frame.highlight != nullptr) {
            for (const auto& line : *frame.highlight) {
                if (!line.empty() && segments.empty()) {
                    d.highlightOrigin = line.front();
                }
                for (std::size_t k = 0; k + 1 < line.size(); ++k) {
                    const Eigen::Vector3f a = (line[k] - d.highlightOrigin).cast<float>();
                    const Eigen::Vector3f b = (line[k + 1] - d.highlightOrigin).cast<float>();
                    segments.push_back({.fromPosition = {a.x(), a.y(), a.z()},
                                        .fromDisplacement = {},
                                        .toPosition = {b.x(), b.y(), b.z()},
                                        .toDisplacement = {}});
                }
            }
        }
        if (!d.uploadSegments(segments, d.highlight, d.highlightValues, d.highlightFlags, updates,
                              error)) {
            return false;
        }
        d.highlightCount = static_cast<quint32>(segments.size());
        d.highlightSent = frame.highlight;
        d.highlightVersion = frame.highlightVersion;
        d.highlightUploaded = true;
        ++d.uploads.highlight;
    }
    if (d.highlightCount > 0) {
        lineUniforms(kHighlight, d.highlightOrigin - camera.target(), 0.0F, kHighlightWidthPx,
                     kHighlightColor, {});
    }

    const PlaneScene* scene = frame.scene;
    if (scene == nullptr) {
        d.scene = nullptr;
    }
    d.drawFaces = scene != nullptr && frame.shown && !scene->empty();
    if (!d.drawFaces) {
        return true;
    }
    if (d.scene != scene || d.sceneVersion != frame.sceneVersion) {
        const auto vertices = scene->vertices();
        const auto triangles = scene->triangles();
        d.vertices =
            d.staticBuffer(QRhiBuffer::VertexBuffer, static_cast<quint32>(vertices.size_bytes()),
                           vertices.data(), updates, error);
        d.triangles =
            d.staticBuffer(QRhiBuffer::IndexBuffer, static_cast<quint32>(triangles.size_bytes()),
                           triangles.data(), updates, error);
        const auto edges = scene->edges();
        std::vector<SegmentGeometry> segments;
        segments.reserve(edges.size() / 2);
        for (std::size_t k = 0; k + 1 < edges.size(); k += 2) {
            const PlaneVertex& a = vertices[edges[k]];
            const PlaneVertex& b = vertices[edges[k + 1]];
            segments.push_back({.fromPosition = a.position,
                                .fromDisplacement = a.displacement,
                                .toPosition = b.position,
                                .toDisplacement = b.displacement});
        }
        if (!error->isEmpty() || !d.uploadSegments(segments, d.outline, d.outlineValues,
                                                   d.outlineFlags, updates, error)) {
            return false;
        }
        d.indexCount = static_cast<quint32>(triangles.size());
        d.edgeCount = static_cast<quint32>(segments.size());
        d.scene = scene;
        d.sceneVersion = frame.sceneVersion;
        d.valuesSent = nullptr;
        ++d.uploads.geometry;
        // The values follow the new scene.
        d.valueVersion = frame.valueVersion - 1;
    }
    // REQ-024-17: the values, alone when only they change.
    if (d.valueVersion != frame.valueVersion || d.valuesSent != frame.values) {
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

    const ResultDisplay& display = frame.display;
    const Eigen::Vector3d offset = scene->origin() - camera.target();
    const auto scale = static_cast<float>(display.deformed ? frame.scale : 0.0);
    std::array<float, kFaceUniformFloats> data{};
    copyMatrix(viewProjection, data.data());
    std::size_t i = kMatrixFloats;
    const auto put = [&](std::initializer_list<float> values) {
        for (const float v : values) {
            data.at(i++) = v;
        }
    };
    put({static_cast<float>(offset.x()), static_cast<float>(offset.y()),
         static_cast<float>(offset.z()), 0.0F});
    put({scale, display.colored && frame.values != nullptr ? 1.0F : 0.0F,
         static_cast<float>(std::max(display.bands, 0)), 0.0F});
    put({static_cast<float>(display.min), static_cast<float>(display.max), 0.0F, 0.0F});
    const std::array<float, 4> plain = frame.plainColor.value_or(kPlainFaceColor);
    put({plain[0], plain[1], plain[2], 1.0F});
    const auto clip = clipVectors(frame.clip, scene->origin());
    put({clip[0][0], clip[0][1], clip[0][2], clip[0][3]});
    put({clip[1][0], clip[1][1], clip[1][2], clip[1][3]});
    const Vec3 forward = camera.forward();
    put({static_cast<float>(forward.x()), static_cast<float>(forward.y()),
         static_cast<float>(forward.z()), frame.shaded ? 1.0F : 0.0F});
    updates->updateDynamicBuffer(d.faceUniforms.get(), 0, static_cast<quint32>(sizeof(data)),
                                 data.data());
    lineUniforms(kOutline, offset, scale, kOutlineWidthPx, kOutlineColor, clip);
    // REQ-012-07: the original outline under the deformed shape.
    d.overlay = frame.overlay;
    d.drawOriginal = !frame.overlay && display.original && display.deformed && scale != 0.0F;
    lineUniforms(kOriginal, offset, 0.0F, kOriginalWidthPx, kNeutralColor, clip);
    return true;
}

void PlaneLayer::draw(QRhiCommandBuffer* commandBuffer, const QRhiViewport& viewport) const
{
    const Impl& d = *m_impl;
    if (!d.drawFaces || d.scene == nullptr || !d.vertices || !d.values || !d.triangles) {
        return;
    }
    commandBuffer->setGraphicsPipeline(d.overlay ? d.overlayPipeline.get() : d.facePipeline.get());
    commandBuffer->setViewport(viewport);
    commandBuffer->setShaderResources(d.faceBindings.get());
    const std::array<QRhiCommandBuffer::VertexInput, 2> inputs = {{
        {d.vertices.get(), 0},
        {d.values.get(), 0},
    }};
    commandBuffer->setVertexInput(0, 2, inputs.data(), d.triangles.get(), 0,
                                  QRhiCommandBuffer::IndexUInt32);
    commandBuffer->drawIndexed(d.indexCount);
    if (d.overlay || d.edgeCount == 0 || !d.outline) {
        return;
    }
    d.drawLines(commandBuffer, viewport, d.linePipeline.get(), kOutline, d.outline.get(),
                d.outlineValues.get(), d.outlineFlags.get(), d.edgeCount);
    if (d.drawOriginal) {
        d.drawLines(commandBuffer, viewport, d.linePipeline.get(), kOriginal, d.outline.get(),
                    d.outlineValues.get(), d.outlineFlags.get(), d.edgeCount);
    }
}

void PlaneLayer::drawHighlight(QRhiCommandBuffer* commandBuffer, const QRhiViewport& viewport) const
{
    const Impl& d = *m_impl;
    if (d.highlightCount == 0 || !d.highlight) {
        return;
    }
    d.drawLines(commandBuffer, viewport, d.highlightPipeline.get(), kHighlight, d.highlight.get(),
                d.highlightValues.get(), d.highlightFlags.get(), d.highlightCount);
}

PlaneLayer::Uploads PlaneLayer::uploads() const noexcept
{
    return m_impl->uploads;
}

} // namespace fem::render
