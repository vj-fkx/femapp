#include "section_outlines.hpp"

#include "section_geometry.hpp"

#include <cmath>
#include <utility>
#include <vector>

namespace fem::app {

Eigen::Vector2d toPrincipal(const core::SectionProperties& properties,
                            const Eigen::Vector2d& drawing)
{
    // The rotation of toDrawing, backwards.
    const double c = std::cos(properties.principalAngle);
    const double s = std::sin(properties.principalAngle);
    const Eigen::Vector2d d = drawing - properties.centroid;
    return {c * d.x() + s * d.y(), -s * d.x() + c * d.y()};
}

render::SectionOutline sectionOutline(const core::Section& section)
{
    render::SectionOutline out;
    const auto properties = core::sectionProperties(section);
    if (section.shape && properties) {
        for (const Ring& ring : outlineOf(*section.shape)) {
            std::vector<Eigen::Vector2d> points;
            points.reserve(ring.points.size());
            for (const Eigen::Vector2d& p : ring.points) {
                points.push_back(toPrincipal(*properties, p));
            }
            out.rings.push_back(std::move(points));
            out.holes.push_back(ring.hole);
        }
        return out;
    }
    // Generic: a square of the same area, about the centroid.
    const double area = properties ? properties->area : section.area.value_or(0.0);
    if (!(area > 0.0)) {
        return out;
    }
    const double h = std::sqrt(area) / 2;
    out.rings.push_back({{-h, -h}, {h, -h}, {h, h}, {-h, h}});
    out.holes.push_back(false);
    out.generic = true;
    return out;
}

} // namespace fem::app
