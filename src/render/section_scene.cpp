#include <fem/render/section_scene.hpp>

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

namespace fem::render {

namespace {

std::array<float, 3> toFloat(const Eigen::Vector3d& v)
{
    return {static_cast<float>(v.x()), static_cast<float>(v.y()), static_cast<float>(v.z())};
}

double signedArea(std::span<const Eigen::Vector2d> polygon)
{
    double area = 0.0;
    for (std::size_t i = 0; i < polygon.size(); ++i) {
        const Eigen::Vector2d& p = polygon[i];
        const Eigen::Vector2d& q = polygon[(i + 1) % polygon.size()];
        area += p.x() * q.y() - q.x() * p.y();
    }
    return area / 2;
}

double cross(const Eigen::Vector2d& a, const Eigen::Vector2d& b, const Eigen::Vector2d& c)
{
    return (b - a).x() * (c - a).y() - (b - a).y() * (c - a).x();
}

// The samples of a bar that are extruded: its flexible ones (a truss, which
// has none, its ends).
std::vector<std::uint32_t> extrudedSamples(const core::ShapeSamples& shape,
                                           const core::SampledBar& bar)
{
    std::vector<std::uint32_t> out;
    for (std::uint32_t k = 0; k < bar.count; ++k) {
        if (shape.stations[bar.first + k].node < 0) {
            out.push_back(bar.first + k);
        }
    }
    if (out.size() < 2) {
        out = {bar.first, bar.first + bar.count - 1};
    }
    return out;
}

// A bar is straight when its axes do not turn along it.
bool straight(const core::ShapeSamples& shape, const std::vector<std::uint32_t>& samples)
{
    const Eigen::Matrix3d& first = shape.axes[samples.front()];
    return std::ranges::all_of(
        samples, [&](std::uint32_t k) { return (shape.axes[k] - first).norm() <= 1e-9; });
}

// At most `points` of the ring, evenly picked.
std::vector<Eigen::Vector2d> simplified(const std::vector<Eigen::Vector2d>& ring,
                                        std::size_t points)
{
    if (ring.size() <= points) {
        return ring;
    }
    std::vector<Eigen::Vector2d> out;
    out.reserve(points);
    for (std::size_t i = 0; i < points; ++i) {
        out.push_back(ring[i * ring.size() / points]);
    }
    return out;
}

// What one bar contributes: the samples to extrude and its rings.
struct BarPlan
{
    std::vector<std::uint32_t> samples;
    std::vector<std::vector<Eigen::Vector2d>> rings;
    bool caps = false;
};

std::size_t trianglesOf(const BarPlan& plan, const core::ShapeSamples& shape)
{
    std::size_t segments = 0;
    for (std::size_t i = 0; i + 1 < plan.samples.size(); ++i) {
        const auto& a = shape.stations[plan.samples[i]];
        const auto& b = shape.stations[plan.samples[i + 1]];
        segments += a.x == b.x && a.node == b.node ? 0 : 1;
    }
    std::size_t count = 0;
    for (const auto& ring : plan.rings) {
        count += 2 * ring.size() * segments;
        if (plan.caps && ring.size() >= 3) {
            count += 2 * (ring.size() - 2);
        }
    }
    return count;
}

std::vector<BarPlan> plansOf(const core::ShapeSamples& shape,
                             std::span<const SectionOutline> outlines, bool simplify)
{
    std::vector<BarPlan> plans(shape.bars.size());
    for (std::size_t i = 0; i < shape.bars.size() && i < outlines.size(); ++i) {
        const SectionOutline& outline = outlines[i];
        if (outline.rings.empty() || shape.bars[i].count < 2) {
            continue;
        }
        BarPlan& plan = plans[i];
        plan.samples = extrudedSamples(shape, shape.bars[i]);
        if (simplify && straight(shape, plan.samples)) {
            plan.samples = {plan.samples.front(), plan.samples.back()};
        }
        for (const auto& ring : outline.rings) {
            plan.rings.push_back(simplify ? simplified(ring, kSimplifiedRingPoints) : ring);
        }
        plan.caps = std::ranges::none_of(outline.holes, [](bool hole) { return hole; });
    }
    return plans;
}

} // namespace

std::vector<std::uint32_t> triangulate(std::span<const Eigen::Vector2d> polygon)
{
    std::vector<std::uint32_t> out;
    const std::size_t n = polygon.size();
    if (n < 3) {
        return out;
    }
    std::vector<std::uint32_t> left(n);
    for (std::size_t i = 0; i < n; ++i) {
        left[i] = static_cast<std::uint32_t>(i);
    }
    // Ears are taken in counter-clockwise order.
    if (signedArea(polygon) < 0.0) {
        std::ranges::reverse(left);
    }
    const auto at = [&](std::uint32_t i) -> const Eigen::Vector2d& { return polygon[i]; };
    std::size_t guard = 0;
    while (left.size() > 3 && guard < 2 * n * n) {
        ++guard;
        bool cut = false;
        for (std::size_t i = 0; i < left.size(); ++i) {
            const std::uint32_t a = left[(i + left.size() - 1) % left.size()];
            const std::uint32_t b = left[i];
            const std::uint32_t c = left[(i + 1) % left.size()];
            if (cross(at(a), at(b), at(c)) <= 0.0) {
                continue; // a reflex or flat corner
            }
            const bool empty = std::ranges::none_of(left, [&](std::uint32_t p) {
                return p != a && p != b && p != c && cross(at(a), at(b), at(p)) >= 0.0 &&
                       cross(at(b), at(c), at(p)) >= 0.0 && cross(at(c), at(a), at(p)) >= 0.0;
            });
            if (empty) {
                out.insert(out.end(), {a, b, c});
                left.erase(left.begin() + static_cast<std::ptrdiff_t>(i));
                cut = true;
                break;
            }
        }
        if (!cut) {
            break; // degenerate: what is left stays open
        }
    }
    if (left.size() == 3) {
        out.insert(out.end(), {left[0], left[1], left[2]});
    }
    return out;
}

std::shared_ptr<const SectionScene> buildSectionScene(const core::ShapeSamples& shape,
                                                      std::span<const SectionOutline> outlines,
                                                      std::size_t budget)
{
    auto scene = std::make_shared<SectionScene>();
    const std::size_t count = shape.positions.size();
    if (shape.axes.size() != count || shape.rotations.size() != count) {
        scene->m_detail = SectionDetail::Lines;
        return scene;
    }
    if (!shape.bounds.empty) {
        scene->m_origin = (shape.bounds.min + shape.bounds.max) / 2;
    }
    const auto total = [&](const std::vector<BarPlan>& plans) {
        std::size_t triangles = 0;
        for (const BarPlan& plan : plans) {
            triangles += trianglesOf(plan, shape);
        }
        return triangles;
    };
    std::vector<BarPlan> plans = plansOf(shape, outlines, false);
    if (total(plans) > budget) {
        plans = plansOf(shape, outlines, true);
        scene->m_detail = SectionDetail::Simplified;
        if (total(plans) > budget) {
            scene->m_detail = SectionDetail::Lines;
            return scene;
        }
    }

    // The vertex of ring point (y, z) at sample k, with a normal.
    const auto vertex = [&](std::uint32_t k, const Eigen::Vector2d& p,
                            const Eigen::Vector3d& normal) {
        const Eigen::Matrix3d& axes = shape.axes[k];
        const Eigen::Vector3d offset = axes * Eigen::Vector3d(0.0, p.x(), p.y());
        scene->m_vertices.push_back({.centre = toFloat(shape.positions[k] - scene->m_origin),
                                     .offset = toFloat(offset),
                                     .displacement = toFloat(shape.displacements[k]),
                                     .rotation = toFloat(shape.rotations[k]),
                                     .normal = toFloat(normal)});
        scene->m_vertexSamples.push_back(k);
        return static_cast<std::uint32_t>(scene->m_vertices.size() - 1);
    };
    for (const BarPlan& plan : plans) {
        for (const auto& ring : plan.rings) {
            const std::size_t points = ring.size();
            if (points < 2) {
                continue;
            }
            // The sides: per edge of the ring, two vertices per sample with
            // the edge's normal (flat faces), and a quad per segment.
            for (std::size_t j = 0; j < points; ++j) {
                const Eigen::Vector2d& p = ring[j];
                const Eigen::Vector2d& q = ring[(j + 1) % points];
                const Eigen::Vector2d d = q - p;
                const Eigen::Vector2d n2 = d.norm() > 0.0
                                               ? Eigen::Vector2d(d.y(), -d.x()).normalized()
                                               : Eigen::Vector2d::Zero();
                std::uint32_t previousP = 0;
                std::uint32_t previousQ = 0;
                for (std::size_t s = 0; s < plan.samples.size(); ++s) {
                    const std::uint32_t k = plan.samples[s];
                    const Eigen::Vector3d normal =
                        shape.axes[k] * Eigen::Vector3d(0.0, n2.x(), n2.y());
                    const std::uint32_t vp = vertex(k, p, normal);
                    const std::uint32_t vq = vertex(k, q, normal);
                    if (s > 0) {
                        const auto& a = shape.stations[plan.samples[s - 1]];
                        const auto& b = shape.stations[k];
                        if (a.x != b.x || a.node != b.node) {
                            scene->m_triangles.insert(
                                scene->m_triangles.end(),
                                {previousP, vp, previousQ, previousQ, vp, vq});
                        }
                    }
                    previousP = vp;
                    previousQ = vq;
                }
            }
            // The caps at both ends of the bar.
            if (plan.caps && points >= 3) {
                const std::vector<std::uint32_t> cap = triangulate(ring);
                for (const std::uint32_t k : {plan.samples.front(), plan.samples.back()}) {
                    const double side = k == plan.samples.front() ? -1.0 : 1.0;
                    const Eigen::Vector3d normal = side * shape.axes[k].col(0);
                    const auto first = static_cast<std::uint32_t>(scene->m_vertices.size());
                    for (const Eigen::Vector2d& p : ring) {
                        vertex(k, p, normal);
                    }
                    for (const std::uint32_t i : cap) {
                        scene->m_triangles.push_back(first + i);
                    }
                }
            }
        }
    }
    return scene;
}

std::shared_ptr<const std::vector<float>> sectionValues(const SectionScene& scene,
                                                        const core::FieldSamples& field)
{
    auto values = std::make_shared<std::vector<float>>();
    values->reserve(scene.vertexSamples().size());
    for (const std::uint32_t k : scene.vertexSamples()) {
        values->push_back(k < field.values.size() ? static_cast<float>(field.values[k])
                                                  : std::numeric_limits<float>::quiet_NaN());
    }
    return values;
}

} // namespace fem::render
