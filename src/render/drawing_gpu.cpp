#include "drawing_gpu.hpp"

#include "drawing_detail.hpp"
#include "rhi_util.hpp"

#include <fem/geom/curve.hpp>
#include <fem/geom/solid.hpp>
#include <fem/render/viewport.hpp>

#include <rhi/qrhi.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <optional>
#include <utility>
#include <variant>
#include <vector>

namespace fem::render {

namespace {

using detail::copyMatrix;
using detail::kMatrixFloats;
using detail::kVectorFloats;
using detail::loadShader;
using detail::toOpenGlDepth;
using detail::toQt;

using Rgba = std::uint32_t; // 0xAABBGGRR

constexpr int kUniformFloats = 2 * kMatrixFloats + 4 * kVectorFloats;
constexpr double kPointSizePx = 6.0;

// Flags in the alpha channel, as in the mesh shaders: bit 0 selected, bit 1
// "a line in its own color".
constexpr Rgba kSelectedFlag = 1U << 24U;
constexpr Rgba kOwnColorFlag = 2U << 24U;

constexpr Rgba rgb(std::uint32_t r, std::uint32_t g, std::uint32_t b) noexcept
{
    return r | (g << 8U) | (b << 16U);
}

constexpr Rgba rgb(const geom::Color& c) noexcept
{
    return rgb(c.r, c.g, c.b);
}

// Design 005 §5.5: off-white entities, a dimmer preview. 016 §5.7: the
// white of the layer "0" keeps that color.
constexpr geom::Color kEntityWhite{.r = 232, .g = 236, .b = 240};
constexpr Rgba kEntityColor = rgb(kEntityWhite);
constexpr Rgba kPreviewColor = rgb(150, 160, 175);
// REQ-017-33: the hot grip, red like AutoCAD's.
constexpr Rgba kHotGripColor = rgb(230, 40, 40);

constexpr std::array<float, 4> kEdgeColor = {0.12F, 0.13F, 0.15F, 1.0F};
constexpr std::array<float, 4> kHighlightColor = {1.0F, 0.55F, 0.0F, 1.0F};
constexpr std::array<float, 12> kCorners = {-1, -1, 1, -1, 1, 1, -1, -1, 1, 1, -1, 1};

struct LineVertex
{
    std::array<float, 3> position;
};

struct PointInstance
{
    std::array<float, 3> position;
    Rgba color;
};

// Lines (positions and colors, two vertices each) and points of a set of
// entities, relative to `origin`.
struct Geometry
{
    std::vector<LineVertex> lines;
    std::vector<Rgba> lineColors;
    std::vector<PointInstance> points;
    // REQ-018-13: the filled arrows of the dimensions.
    std::vector<LineVertex> triangles;
    std::vector<Rgba> triangleColors;
    // REQ-019-21: the see-through fill of the regions.
    std::vector<LineVertex> fills;
    std::vector<Rgba> fillColors;

    // The fill of a region (none for the other entities).
    void addFill(const geom::Entity& entity, const Eigen::Vector3d& origin, Rgba color)
    {
        for (const auto& triangle : detail::fillOf(entity)) {
            for (const geom::Vec3& p : triangle) {
                const Eigen::Vector3f r = (p - origin).cast<float>();
                fills.push_back({{r.x(), r.y(), r.z()}});
            }
            fillColors.insert(fillColors.end(), 3, color);
        }
    }

    // A curve with the chords of `sag`; the others from their vertices. A
    // solid with its `isolines` per direction (REQ-019b-30).
    void add(const geom::Entity& entity, const Eigen::Vector3d& origin, Rgba color,
             std::optional<double> sag = std::nullopt, int isolines = 0)
    {
        const auto relative = [&](const geom::Vec3& p) {
            const Eigen::Vector3f r = (p - origin).cast<float>();
            return std::array<float, 3>{r.x(), r.y(), r.z()};
        };
        for (const auto& triangle : detail::trianglesOf(entity)) {
            for (const geom::Vec3& p : triangle) {
                triangles.push_back({relative(p)});
            }
            triangleColors.insert(triangleColors.end(), 3, color | kOwnColorFlag);
        }
        const auto segments = detail::drawnSegments(entity, sag, isolines);
        if (segments.empty()) {
            for (const auto& p : geom::verticesOf(entity)) {
                points.push_back({.position = relative(p), .color = color});
            }
            return;
        }
        for (const geom::Segment& segment : segments) {
            lines.push_back({relative(segment.a)});
            lines.push_back({relative(segment.b)});
            lineColors.insert(lineColors.end(), 2, color | kOwnColorFlag);
        }
    }
};

template <typename T>
quint32 bytes(const std::vector<T>& data)
{
    return static_cast<quint32>(data.size() * sizeof(T));
}

} // namespace

// The members in the order that leaves the least padding (clang-tidy's
// optin.performance.Padding).
struct DrawingGpu::Impl
{
    struct Buffers
    {
        std::unique_ptr<QRhiBuffer> lines;
        std::unique_ptr<QRhiBuffer> lineColors;
        std::unique_ptr<QRhiBuffer> points;
        std::unique_ptr<QRhiBuffer> triangles;
        std::unique_ptr<QRhiBuffer> triangleColors;
        quint32 lineVertices = 0;
        quint32 pointCount = 0;
        quint32 triangleVertices = 0;
    };

    // A curve drawn in `curves`: its entity (index in the drawing), box,
    // sag without a level, color and level.
    struct DrawnCurve
    {
        std::size_t entity = 0;
        geom::Box box;
        double relativeSag = 0.0;
        Rgba color = 0;
        int level = 0;
    };

    // REQ-019-09: the view of the UCS icon.
    Mat4 iconView = Mat4::Zero();
    Mat4 iconProjection = Mat4::Zero();

    QRhi* rhi = nullptr;
    std::unique_ptr<QRhiBuffer> uniforms;
    std::unique_ptr<QRhiShaderResourceBindings> bindings;
    std::unique_ptr<QRhiBuffer> corners;
    std::unique_ptr<QRhiGraphicsPipeline> linePipeline;
    std::unique_ptr<QRhiGraphicsPipeline> pointPipeline;
    std::unique_ptr<QRhiGraphicsPipeline> previewLinePipeline;
    std::unique_ptr<QRhiGraphicsPipeline> previewPointPipeline;
    std::unique_ptr<QRhiGraphicsPipeline> trianglePipeline; // REQ-018-13
    std::unique_ptr<QRhiGraphicsPipeline> previewTrianglePipeline;
    std::unique_ptr<QRhiGraphicsPipeline> fillPipeline; // REQ-019-21
    std::unique_ptr<QRhiGraphicsPipeline> facePipeline; // REQ-019b-18

    const geom::Drawing* drawing = nullptr;
    std::uint64_t revision = 0;
    std::uint64_t selectionVersion = 0;
    std::uint64_t previewVersion = 0;
    std::vector<DrawnCurve> drawnCurves;
    Eigen::Vector3d origin = Eigen::Vector3d::Zero();

    Buffers entities; // points, lines and straight polylines
    Buffers curves;   // REQ-016-30: the other curves, by their level of detail
    Buffers preview;
    // REQ-019-21: the fill of the regions (in its triangles).
    Buffers fills;
    // REQ-019b-18: the faces of the solids, indexed, in the style they
    // were made for (the style is not in the revision of the drawing).
    std::unique_ptr<QRhiBuffer> faceVertices;
    std::unique_ptr<QRhiBuffer> faceIndices;
    quint32 faceIndexCount = 0;
    geom::VisualStyle style = geom::VisualStyle::ShadedWithEdges;
    int isolines = 0; // REQ-019b-30: per direction, as the curves were made
    // REQ-019-09: the UCS icon, made again when the view or the UCS moves.
    Buffers icon;
    std::array<double, 9> iconUcs{};

    bool uploaded = false;
    bool iconWorld = false;
    bool hasEntities = false;

    [[nodiscard]] QRhiGraphicsPipeline* makePipeline(const QShader& vertex, const QShader& fragment,
                                                     const QRhiVertexInputLayout& layout,
                                                     QRhiGraphicsPipeline::Topology topology,
                                                     QRhiRenderPassDescriptor* renderPass,
                                                     int sampleCount, bool depthTest) const
    {
        QRhiGraphicsPipeline* pipeline = rhi->newGraphicsPipeline();
        pipeline->setShaderStages(
            {{QRhiShaderStage::Vertex, vertex}, {QRhiShaderStage::Fragment, fragment}});
        pipeline->setVertexInputLayout(layout);
        pipeline->setTopology(topology);
        pipeline->setCullMode(QRhiGraphicsPipeline::None);
        pipeline->setDepthTest(depthTest);
        pipeline->setDepthWrite(depthTest);
        pipeline->setDepthOp(QRhiGraphicsPipeline::LessOrEqual);
        pipeline->setSampleCount(sampleCount);
        pipeline->setShaderResourceBindings(bindings.get());
        pipeline->setRenderPassDescriptor(renderPass);
        return pipeline;
    }

    [[nodiscard]] std::unique_ptr<QRhiBuffer>
    staticBuffer(quint32 size, const void* data, QRhiResourceUpdateBatch* updates, QString* error,
                 QRhiBuffer::UsageFlags usage = QRhiBuffer::VertexBuffer) const
    {
        if (size == 0) {
            return {};
        }
        std::unique_ptr<QRhiBuffer> buffer(rhi->newBuffer(QRhiBuffer::Static, usage, size));
        if (!buffer->create()) {
            *error = QStringLiteral("could not create a drawing buffer of %1 bytes").arg(size);
            return {};
        }
        updates->uploadStaticBuffer(buffer.get(), data);
        return buffer;
    }

    [[nodiscard]] bool upload(Buffers& into, const Geometry& geometry,
                              QRhiResourceUpdateBatch* updates, QString* error) const
    {
        into.lines = staticBuffer(bytes(geometry.lines), geometry.lines.data(), updates, error);
        into.lineColors =
            staticBuffer(bytes(geometry.lineColors), geometry.lineColors.data(), updates, error);
        into.points = staticBuffer(bytes(geometry.points), geometry.points.data(), updates, error);
        into.triangles =
            staticBuffer(bytes(geometry.triangles), geometry.triangles.data(), updates, error);
        into.triangleColors = staticBuffer(bytes(geometry.triangleColors),
                                           geometry.triangleColors.data(), updates, error);
        into.lineVertices = static_cast<quint32>(geometry.lines.size());
        into.pointCount = static_cast<quint32>(geometry.points.size());
        into.triangleVertices = static_cast<quint32>(geometry.triangles.size());
        return error->isEmpty();
    }

    // REQ-019b-18 (design §5.7): the faces of the solids.
    void drawFaces(QRhiCommandBuffer* commandBuffer, const QRhiViewport& viewport) const
    {
        if (!faceVertices || !faceIndices || faceIndexCount == 0) {
            return;
        }
        commandBuffer->setGraphicsPipeline(facePipeline.get());
        commandBuffer->setViewport(viewport);
        commandBuffer->setShaderResources();
        const QRhiCommandBuffer::VertexInput input(faceVertices.get(), 0);
        commandBuffer->setVertexInput(0, 1, &input, faceIndices.get(), 0,
                                      QRhiCommandBuffer::IndexUInt32);
        commandBuffer->drawIndexed(faceIndexCount);
    }

    void drawBuffers(QRhiCommandBuffer* commandBuffer, const QRhiViewport& viewport,
                     const Buffers& buffers, QRhiGraphicsPipeline* lines,
                     QRhiGraphicsPipeline* points, QRhiGraphicsPipeline* triangles) const
    {
        if (buffers.triangles && buffers.triangleColors && buffers.triangleVertices > 0) {
            commandBuffer->setGraphicsPipeline(triangles);
            commandBuffer->setViewport(viewport);
            commandBuffer->setShaderResources();
            const std::array<QRhiCommandBuffer::VertexInput, 2> inputs = {{
                {buffers.triangles.get(), 0},
                {buffers.triangleColors.get(), 0},
            }};
            commandBuffer->setVertexInput(0, 2, inputs.data());
            commandBuffer->draw(buffers.triangleVertices);
        }
        if (buffers.lines && buffers.lineColors && buffers.lineVertices > 0) {
            commandBuffer->setGraphicsPipeline(lines);
            commandBuffer->setViewport(viewport);
            commandBuffer->setShaderResources();
            const std::array<QRhiCommandBuffer::VertexInput, 2> inputs = {{
                {buffers.lines.get(), 0},
                {buffers.lineColors.get(), 0},
            }};
            commandBuffer->setVertexInput(0, 2, inputs.data());
            commandBuffer->draw(buffers.lineVertices);
        }
        if (buffers.points && buffers.pointCount > 0) {
            commandBuffer->setGraphicsPipeline(points);
            commandBuffer->setViewport(viewport);
            commandBuffer->setShaderResources();
            const std::array<QRhiCommandBuffer::VertexInput, 2> inputs = {{
                {corners.get(), 0},
                {buffers.points.get(), 0},
            }};
            commandBuffer->setVertexInput(0, 2, inputs.data());
            commandBuffer->draw(6, buffers.pointCount);
        }
    }
};

DrawingGpu::DrawingGpu()
    : m_impl(std::make_unique<Impl>())
{}

DrawingGpu::~DrawingGpu() = default;

bool DrawingGpu::create(QRhi* rhi, QRhiRenderPassDescriptor* renderPass, int sampleCount,
                        QString* error)
{
    release();
    Impl& d = *m_impl;
    d.rhi = rhi;

    const QShader lineVert = loadShader(QStringLiteral("mesh_line.vert"), error);
    const QShader lineFrag = loadShader(QStringLiteral("mesh_line.frag"), error);
    const QShader pointVert = loadShader(QStringLiteral("mesh_point.vert"), error);
    const QShader pointFrag = loadShader(QStringLiteral("mesh_point.frag"), error);
    const QShader fillVert = loadShader(QStringLiteral("region_fill.vert"), error);
    const QShader fillFrag = loadShader(QStringLiteral("region_fill.frag"), error);
    const QShader faceVert = loadShader(QStringLiteral("solid_face.vert"), error);
    const QShader faceFrag = loadShader(QStringLiteral("solid_face.frag"), error);
    if (!lineVert.isValid() || !lineFrag.isValid() || !pointVert.isValid() ||
        !pointFrag.isValid() || !fillVert.isValid() || !fillFrag.isValid() || !faceVert.isValid() ||
        !faceFrag.isValid()) {
        return false;
    }

    d.uniforms.reset(rhi->newBuffer(QRhiBuffer::Dynamic, QRhiBuffer::UniformBuffer,
                                    kUniformFloats * sizeof(float)));
    d.corners.reset(rhi->newBuffer(QRhiBuffer::Immutable, QRhiBuffer::VertexBuffer,
                                   static_cast<quint32>(sizeof(kCorners))));
    if (!d.uniforms->create() || !d.corners->create()) {
        *error = QStringLiteral("could not create the drawing uniform buffers");
        return false;
    }
    d.bindings.reset(rhi->newShaderResourceBindings());
    d.bindings->setBindings({QRhiShaderResourceBinding::uniformBuffer(
        0, QRhiShaderResourceBinding::VertexStage | QRhiShaderResourceBinding::FragmentStage,
        d.uniforms.get())});
    if (!d.bindings->create()) {
        *error = QStringLiteral("could not create the drawing resource bindings");
        return false;
    }

    QRhiVertexInputLayout lines;
    lines.setBindings({{sizeof(LineVertex)}, {sizeof(Rgba)}});
    lines.setAttributes({{0, 0, QRhiVertexInputAttribute::Float3, 0},
                         {1, 1, QRhiVertexInputAttribute::UNormByte4, 0}});
    QRhiVertexInputLayout points;
    points.setBindings(
        {{2 * sizeof(float)}, {sizeof(PointInstance), QRhiVertexInputBinding::PerInstance}});
    points.setAttributes({{0, 0, QRhiVertexInputAttribute::Float2, 0},
                          {1, 1, QRhiVertexInputAttribute::Float3,
                           static_cast<quint32>(offsetof(PointInstance, position))},
                          {1, 2, QRhiVertexInputAttribute::UNormByte4,
                           static_cast<quint32>(offsetof(PointInstance, color))}});

    d.linePipeline.reset(d.makePipeline(lineVert, lineFrag, lines, QRhiGraphicsPipeline::Lines,
                                        renderPass, sampleCount, true));
    d.pointPipeline.reset(d.makePipeline(pointVert, pointFrag, points,
                                         QRhiGraphicsPipeline::Triangles, renderPass, sampleCount,
                                         true));
    // The preview stays visible through the model.
    d.previewLinePipeline.reset(d.makePipeline(
        lineVert, lineFrag, lines, QRhiGraphicsPipeline::Lines, renderPass, sampleCount, false));
    d.previewPointPipeline.reset(d.makePipeline(pointVert, pointFrag, points,
                                                QRhiGraphicsPipeline::Triangles, renderPass,
                                                sampleCount, false));
    // REQ-018-13: the arrows, filled in the color of their dimension.
    d.trianglePipeline.reset(d.makePipeline(
        lineVert, lineFrag, lines, QRhiGraphicsPipeline::Triangles, renderPass, sampleCount, true));
    d.previewTrianglePipeline.reset(d.makePipeline(lineVert, lineFrag, lines,
                                                   QRhiGraphicsPipeline::Triangles, renderPass,
                                                   sampleCount, false));
    // REQ-019-21 (design §5.6): the fill blends over what is drawn, is
    // tested but writes no depth, and is pushed a little back, so that the
    // lines in its plane stay in front.
    d.fillPipeline.reset(d.makePipeline(fillVert, fillFrag, lines, QRhiGraphicsPipeline::Triangles,
                                        renderPass, sampleCount, true));
    d.fillPipeline->setDepthWrite(false);
    d.fillPipeline->setTargetBlends({detail::alphaBlend()});
    d.fillPipeline->setDepthBias(1);
    d.fillPipeline->setSlopeScaledDepthBias(1.0F);
    // REQ-019b-18 (design §5.7): the faces hide what is behind them, and
    // are pushed a little back, so that the edges and the lines on them stay
    // in front.
    QRhiVertexInputLayout faces;
    faces.setBindings({{sizeof(detail::FaceVertex)}});
    faces.setAttributes({{0, 0, QRhiVertexInputAttribute::Float3,
                          static_cast<quint32>(offsetof(detail::FaceVertex, position))},
                         {0, 1, QRhiVertexInputAttribute::Float3,
                          static_cast<quint32>(offsetof(detail::FaceVertex, normal))},
                         {0, 2, QRhiVertexInputAttribute::UNormByte4,
                          static_cast<quint32>(offsetof(detail::FaceVertex, color))}});
    d.facePipeline.reset(d.makePipeline(faceVert, faceFrag, faces, QRhiGraphicsPipeline::Triangles,
                                        renderPass, sampleCount, true));
    d.facePipeline->setDepthBias(1);
    d.facePipeline->setSlopeScaledDepthBias(1.0F);
    if (!d.linePipeline->create() || !d.pointPipeline->create() ||
        !d.previewLinePipeline->create() || !d.previewPointPipeline->create() ||
        !d.trianglePipeline->create() || !d.previewTrianglePipeline->create() ||
        !d.fillPipeline->create() || !d.facePipeline->create()) {
        *error = QStringLiteral("could not create the drawing pipelines");
        return false;
    }
    d.uploaded = false;
    return true;
}

void DrawingGpu::release()
{
    *m_impl = Impl{};
}

bool DrawingGpu::prepare(QRhiResourceUpdateBatch* updates, const DrawingFrame& frame,
                         const Camera& camera, QSize pixelSize, double devicePixelRatio,
                         QString* error)
{
    Impl& d = *m_impl;
    if (d.rhi == nullptr) {
        return false;
    }
    if (!d.uploaded) {
        updates->uploadStaticBuffer(d.corners.get(), kCorners.data());
        d.uploaded = true;
    }

    const geom::Drawing* drawing = frame.drawing;
    const geom::VisualStyle style =
        drawing != nullptr ? drawing->solidSettings().style : geom::VisualStyle::ShadedWithEdges;
    const int isolines = drawing != nullptr ? drawing->solidSettings().isolines : 0;
    const bool changed =
        drawing != d.drawing || (drawing != nullptr && drawing->revision() != d.revision) ||
        frame.selectionVersion != d.selectionVersion || style != d.style || isolines != d.isolines;
    if (changed) {
        Geometry geometry;
        detail::FaceBatch faces;
        d.drawnCurves.clear();
        if (drawing != nullptr) {
            const auto box = drawing->bounds();
            d.origin = box ? Eigen::Vector3d(0.5 * (box->min + box->max)) : Eigen::Vector3d::Zero();
            const geom::Color background{
                .r = static_cast<std::uint8_t>(kViewportBackground.red()),
                .g = static_cast<std::uint8_t>(kViewportBackground.green()),
                .b = static_cast<std::uint8_t>(kViewportBackground.blue())};
            const auto& selected = frame.selection;
            const auto entities = drawing->entities();
            // NFR-019b-04 (T38): the meshes, edges and isolines of the solids
            // shown, made in parallel before the loop uses them.
            // REQ-027-08: and of the surfaces.
            std::vector<const geom::SolidShape*> solids;
            for (const geom::Entity& entity : entities) {
                if (const geom::SolidShape* solid = geom::bodyOf(entity.shape);
                    solid != nullptr && drawing->visible(entity)) {
                    solids.push_back(solid);
                }
            }
            geom::prepareSolids(solids, isolines);
            for (std::size_t e = 0; e < entities.size(); ++e) {
                const geom::Entity& entity = entities[e];
                // 016 §5.7: the hidden layers are not drawn, the locked ones
                // dimmed.
                if (!drawing->visible(entity)) {
                    continue;
                }
                const bool isSelected = selected != nullptr &&
                                        std::ranges::find(*selected, entity.id) != selected->end();
                const Rgba color =
                    rgb(detail::displayColor(drawing->colorOf(entity), !drawing->editable(entity),
                                             kEntityWhite, background)) |
                    (isSelected ? kSelectedFlag : 0U);
                geometry.addFill(entity, d.origin, color);
                faces.add(entity, d.origin, color, style);
                // REQ-019-21, REQ-019b-18: the edges of a region or a solid
                // are curves, by level.
                std::optional<geom::Box> curveBoxOf = detail::edgesBox(entity);
                if (!curveBoxOf && !detail::straightEntity(entity)) {
                    if (const auto curve = geom::curveOf(entity)) {
                        curveBoxOf = curve->box();
                    }
                }
                if (detail::straightEntity(entity)) {
                    geometry.add(entity, d.origin, color);
                } else if (curveBoxOf) {
                    const geom::Box curveBox = *curveBoxOf;
                    const double relativeSag =
                        detail::kRelativeSag * (curveBox.max - curveBox.min).norm();
                    if (relativeSag > 0.0 && std::isfinite(relativeSag)) {
                        d.drawnCurves.push_back(
                            {.entity = e,
                             .box = curveBox,
                             .relativeSag = relativeSag,
                             .color = color,
                             .level = detail::curveLevel(relativeSag,
                                                         detail::pixelSizeAt(camera, curveBox))});
                    }
                }
                // REQ-005-25, REQ-016-28: the points that define a selected
                // entity.
                if (isSelected) {
                    for (const auto& vertex : detail::markersOf(entity)) {
                        const bool hot = frame.hotGrip &&
                                         (vertex - *frame.hotGrip).norm() <= drawing->tolerance();
                        geometry.add(
                            {.id = entity.id, .shape = geom::PointEntity{.position = vertex}},
                            d.origin, hot ? kHotGripColor : kEntityColor | kSelectedFlag);
                    }
                }
            }
        }
        Geometry fills;
        fills.triangles = std::move(geometry.fills);
        fills.triangleColors = std::move(geometry.fillColors);
        if (!d.upload(d.entities, geometry, updates, error) ||
            !d.upload(d.fills, fills, updates, error)) {
            return false;
        }
        d.faceVertices =
            d.staticBuffer(bytes(faces.vertices), faces.vertices.data(), updates, error);
        d.faceIndices = d.staticBuffer(bytes(faces.indices), faces.indices.data(), updates, error,
                                       QRhiBuffer::IndexBuffer);
        if (!error->isEmpty()) {
            return false;
        }
        d.faceIndexCount = static_cast<quint32>(faces.indices.size());
        d.style = style;
        d.isolines = isolines;
        d.drawing = drawing;
        d.revision = drawing != nullptr ? drawing->revision() : 0;
        d.selectionVersion = frame.selectionVersion;
        d.previewVersion = frame.previewVersion + 1; // origin may have moved
    }
    // REQ-016-30: the curves again when the level of one on the screen
    // changes; those off the screen keep theirs.
    bool levelChanged = changed;
    for (Impl::DrawnCurve& curve : d.drawnCurves) {
        if (!detail::boxMayBeOnScreen(camera, curve.box)) {
            continue;
        }
        const int level =
            detail::curveLevel(curve.relativeSag, detail::pixelSizeAt(camera, curve.box));
        levelChanged = levelChanged || level != curve.level;
        curve.level = level;
    }
    if (levelChanged) {
        Geometry geometry;
        if (drawing != nullptr) {
            const auto entities = drawing->entities();
            for (const Impl::DrawnCurve& curve : d.drawnCurves) {
                geometry.add(entities[curve.entity], d.origin, curve.color,
                             detail::levelSag(curve.relativeSag, curve.level), isolines);
            }
        }
        if (!d.upload(d.curves, geometry, updates, error)) {
            return false;
        }
    }
    if (d.previewVersion != frame.previewVersion) {
        Geometry geometry;
        if (frame.preview != nullptr) {
            for (const geom::Entity& ghost : frame.preview->ghosts) {
                geometry.add(ghost, d.origin, kPreviewColor);
            }
            if (frame.preview->rubberBand) {
                const auto& [from, to] = *frame.preview->rubberBand;
                geometry.add(
                    {.id = geom::EntityId{}, .shape = geom::LineEntity{.start = from, .end = to}},
                    d.origin, kPreviewColor);
            }
        }
        if (!d.upload(d.preview, geometry, updates, error)) {
            return false;
        }
        d.previewVersion = frame.previewVersion;
    }
    d.hasEntities = drawing != nullptr;
    // REQ-019-09: the UCS icon.
    if (drawing != nullptr) {
        const geom::Ucs& ucs = drawing->currentUcs();
        const std::array<double, 9> key{ucs.origin.x(), ucs.origin.y(), ucs.origin.z(),
                                        ucs.x.x(),      ucs.x.y(),      ucs.x.z(),
                                        ucs.y.x(),      ucs.y.y(),      ucs.y.z()};
        const bool world = ucs.isWorld(0.0);
        if (changed || key != d.iconUcs || world != d.iconWorld ||
            camera.viewMatrix() != d.iconView || camera.projectionMatrix() != d.iconProjection) {
            Geometry geometry;
            for (const detail::IconLine& line : detail::ucsIcon(camera, ucs, world).lines) {
                geometry.add({.id = geom::EntityId{},
                              .shape = geom::LineEntity{.start = line.a, .end = line.b}},
                             d.origin, rgb(line.color));
            }
            if (!d.upload(d.icon, geometry, updates, error)) {
                return false;
            }
            d.iconUcs = key;
            d.iconWorld = world;
            d.iconView = camera.viewMatrix();
            d.iconProjection = camera.projectionMatrix();
        }
    }

    // Uniforms, every frame: positions are relative to the drawing origin, and
    // the offset to the camera target is computed in double (REQ-005-33).
    const Mat4 view = camera.viewMatrixRelativeToTarget();
    const QMatrix4x4 viewProjection =
        d.rhi->clipSpaceCorrMatrix() * toQt(toOpenGlDepth(camera.projectionMatrix()) * view);
    const Eigen::Vector3d offset = d.origin - camera.target();

    std::array<float, kUniformFloats> data{};
    copyMatrix(viewProjection, data.data());
    copyMatrix(toQt(view), data.data() + kMatrixFloats);
    std::size_t i = static_cast<std::size_t>(kMatrixFloats) * 2;
    data.at(i++) = static_cast<float>(offset.x());
    data.at(i++) = static_cast<float>(offset.y());
    data.at(i++) = static_cast<float>(offset.z());
    data.at(i++) = 0.0F;
    data.at(i++) = static_cast<float>(pixelSize.width());
    data.at(i++) = static_cast<float>(pixelSize.height());
    data.at(i++) = static_cast<float>(kPointSizePx * devicePixelRatio);
    data.at(i++) = 1.0F; // lines in their own color
    for (const float c : kEdgeColor) {
        data.at(i++) = c;
    }
    for (const float c : kHighlightColor) {
        data.at(i++) = c;
    }
    updates->updateDynamicBuffer(d.uniforms.get(), 0, static_cast<quint32>(sizeof(data)),
                                 data.data());
    return true;
}

void DrawingGpu::draw(QRhiCommandBuffer* commandBuffer, const QRhiViewport& viewport) const
{
    const Impl& d = *m_impl;
    if (d.rhi == nullptr) {
        return;
    }
    // REQ-019b-18: the faces of the solids before the lines.
    d.drawFaces(commandBuffer, viewport);
    d.drawBuffers(commandBuffer, viewport, d.entities, d.linePipeline.get(), d.pointPipeline.get(),
                  d.trianglePipeline.get());
    d.drawBuffers(commandBuffer, viewport, d.curves, d.linePipeline.get(), d.pointPipeline.get(),
                  d.trianglePipeline.get());
    // REQ-019-21: the fill after the lines, before the preview.
    d.drawBuffers(commandBuffer, viewport, d.fills, d.linePipeline.get(), d.pointPipeline.get(),
                  d.fillPipeline.get());
    d.drawBuffers(commandBuffer, viewport, d.preview, d.previewLinePipeline.get(),
                  d.previewPointPipeline.get(), d.previewTrianglePipeline.get());
    // REQ-019-09: the UCS icon over everything.
    if (d.hasEntities) {
        d.drawBuffers(commandBuffer, viewport, d.icon, d.previewLinePipeline.get(),
                      d.previewPointPipeline.get(), d.previewTrianglePipeline.get());
    }
}

} // namespace fem::render
