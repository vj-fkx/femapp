#pragma once

// Feature 019b (design §5.1, §5.2): the bridge between the curves and
// regions of the drawing and OpenCASCADE, shared by the regions (019) and
// the solids. Only the .cpp files that use OpenCASCADE include it.

#include <fem/geom/drawing.hpp>

#include <TopoDS_Edge.hxx>
#include <TopoDS_Face.hxx>

#include <optional>

namespace fem::geom::detail {

// The curve of an edge as a shape of the drawing, as it runs (the
// orientation of the edge is left out): a line, a circle or an arc, an
// ellipse (or an arc of one), or else a spline (GeomConvert).
[[nodiscard]] std::optional<EdgeShape> edgeShapeOf(const TopoDS_Edge& edge);

// Feature 020 (design §5.3): the edge of a curve of the drawing, as the
// regions make theirs.
[[nodiscard]] TopoDS_Edge occtEdgeOf(const EdgeShape& shape);

// The planar face of a region; std::nullopt when OpenCASCADE refuses it.
[[nodiscard]] std::optional<TopoDS_Face> regionFace(const RegionEntity& region);

} // namespace fem::geom::detail
