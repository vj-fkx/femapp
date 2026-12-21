#pragma once

// Feature 026 (REQ-026-17, 18): the edits of the mesh options of solids and
// regions, one undo step each, for the commands and the properties panel.

#include <fem/geom/drawing.hpp>

#include <functional>
#include <span>

namespace fem::geom {

// The entities of `ids` of the right kind with their options through
// `change`; the ones it leaves equal are not in the edit (empty: nothing
// changed).
[[nodiscard]] DrawingEdit changeSolidMesh(const Drawing& drawing, std::span<const EntityId> ids,
                                          const std::function<void(SolidMeshOptions&)>& change);
[[nodiscard]] DrawingEdit changeRegionMesh(const Drawing& drawing, std::span<const EntityId> ids,
                                           const std::function<void(RegionMeshOptions&)>& change);

} // namespace fem::geom
