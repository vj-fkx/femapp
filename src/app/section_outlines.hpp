#pragma once

// Feature 013 (design §5.4; REQ-013-08): the outline of a section as the
// extruded bars draw it, in the principal axes in which the core places a
// bar. No widgets.

#include <fem/core/result_sampling.hpp>
#include <fem/core/section.hpp>
#include <fem/render/section_outline.hpp>

#include <Eigen/Core>
#include <span>
#include <string>
#include <vector>

namespace fem::app {

// The drawing (y, z) of a point in the principal axes from the centroid:
// the inverse of toDrawing (section_geometry.hpp).
[[nodiscard]] Eigen::Vector2d toPrincipal(const core::SectionProperties& properties,
                                          const Eigen::Vector2d& drawing);

// The rings of outlineOf moved to the centroid and turned by the principal
// angle; a section without a shape (or whose properties fail), the square
// of its area, flagged generic (nothing without an area).
[[nodiscard]] render::SectionOutline sectionOutline(const core::Section& section);

// The outline of each bar of `shape` (in the order of shape.bars): that of
// the section named for its element in `elementSections`, among `sections`;
// empty for an element without one.
[[nodiscard]] std::vector<render::SectionOutline>
barOutlines(std::span<const core::Section> sections, std::span<const std::string> elementSections,
            const core::ShapeSamples& shape);

} // namespace fem::app
