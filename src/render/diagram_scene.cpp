#include <fem/render/diagram_scene.hpp>

#include <algorithm>
#include <cmath>
#include <utility>

namespace fem::render {

namespace {

std::array<float, 3> toFloat(const Eigen::Vector3d& v)
{
    return {static_cast<float>(v.x()), static_cast<float>(v.y()), static_cast<float>(v.z())};
}

} // namespace

std::shared_ptr<const DiagramScene> buildDiagramScene(const core::ShapeSamples& shape,
                                                      const core::FieldSamples& field)
{
    auto scene = std::make_shared<DiagramScene>();
    scene->m_quantity = field.quantity;
    const std::size_t count = shape.positions.size();
    if (shape.axes.size() != count || field.values.size() != count) {
        return scene;
    }
    if (!shape.bounds.empty) {
        scene->m_origin = (shape.bounds.min + shape.bounds.max) / 2;
    }
    const core::DiagramAxis axis = core::diagramAxis(field.quantity);
    scene->m_vertices.reserve(2 * count);
    for (std::size_t k = 0; k < count; ++k) {
        const double value = std::isfinite(field.values[k]) ? field.values[k] : 0.0;
        const Eigen::Vector3d direction = axis.sign * shape.axes[k].col(axis.axis);
        const auto base = toFloat(shape.positions[k] - scene->m_origin);
        const auto dir = toFloat(direction);
        scene->m_vertices.push_back(
            {.base = base, .direction = dir, .value = static_cast<float>(value), .tip = 0.0F});
        scene->m_vertices.push_back(
            {.base = base, .direction = dir, .value = static_cast<float>(value), .tip = 1.0F});
    }
    for (const core::SampledBar& bar : shape.bars) {
        if (bar.count < 2) {
            continue;
        }
        const auto first = static_cast<std::uint32_t>(bar.first);
        const std::uint32_t last = first + bar.count - 1;
        for (std::uint32_t a = first; a < last; ++a) {
            const std::uint32_t b = a + 1;
            // The strip between the axis and the tips (flat, so not drawn,
            // between the two sides of a load: they are at the same point).
            scene->m_triangles.insert(scene->m_triangles.end(),
                                      {2 * a, 2 * b, 2 * a + 1, 2 * a + 1, 2 * b, 2 * b + 1});
            // The outline along the tips, the step at a load included.
            scene->m_lines.insert(scene->m_lines.end(), {2 * a + 1, 2 * b + 1});
        }
        // Closed at the ends of the bar.
        scene->m_lines.insert(scene->m_lines.end(),
                              {2 * first, 2 * first + 1, 2 * last, 2 * last + 1});
    }
    return scene;
}

double diagramAutoScale(const core::ShapeSamples& shape, const core::FieldSamples& field) noexcept
{
    double largest = 0.0;
    for (const double v : field.values) {
        if (std::isfinite(v)) {
            largest = std::max(largest, std::abs(v));
        }
    }
    const double side = shape.bounds.empty ? 0.0 : (shape.bounds.max - shape.bounds.min).maxCoeff();
    if (!(largest > 0.0) || !(side > 0.0)) {
        return 1.0;
    }
    return kDiagramScaleFraction * side / largest;
}

} // namespace fem::render
