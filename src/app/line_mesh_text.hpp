#pragma once

// Feature 009 (REQ-009-12 to 16): the words of the MESH command, apart from
// the controller so that they can be tested without widgets.

#include <fem/geom/drawing.hpp>
#include <fem/mesher/drawing_mesher.hpp>
#include <fem/mesher/line_mesher.hpp>

#include <QString>
#include <QStringList>

#include <optional>

namespace fem::app {

// REQ-009-12: MESH or ME, in any case.
[[nodiscard]] bool isMeshCommand(const QString& text);
// Tab: "MESH" when `prefix` (not empty) starts it, in any case.
[[nodiscard]] std::optional<QString> completeMeshCommand(const QString& prefix);

// REQ-009-12: what was typed at the size prompt.
struct MeshSize
{
    enum class Kind : std::uint8_t { Default, Length, Invalid };
    Kind kind = Kind::Default;
    double length = 0.0;
};
// Enter: the default; a number > 0: the target length; anything else is
// invalid. The decimal separator is the point, as in the 005 commands.
[[nodiscard]] MeshSize parseMeshSize(const QString& text);

[[nodiscard]] QString meshCommandName();
[[nodiscard]] QString meshPrompt();
[[nodiscard]] QString meshInvalidSize();
[[nodiscard]] QString meshAlreadyRunning();
[[nodiscard]] QString meshStarted();
[[nodiscard]] QString meshOutOfDate();
// REQ-019-28, REQ-021-19: `count` regions left out of an assignment (the
// MESH meshes them since 021).
[[nodiscard]] QString regionsIgnored(int count);
// REQ-G-05: Esc while the drawing is being meshed.
[[nodiscard]] QString meshCancelling();
// REQ-026-20: `count` solids left out of an assignment that they do not take.
[[nodiscard]] QString solidsIgnored(int count);
// REQ-027-28, REQ-035-13: `count` surfaces left out of an assignment: they
// take only the shells, with their loads and springs.
[[nodiscard]] QString surfacesIgnored(int count);

// REQ-009-11, 13: the report, its first line the counts, then one line per
// split up to `maxSplits` and a line with how many more; REQ-016-33: a
// line with the closed curves raised to three elements, if any.
[[nodiscard]] QStringList meshReportLines(const mesher::LineMeshReport& report, int maxSplits = 20);
// REQ-009-14: why the drawing could not be meshed, one line per overlap.
[[nodiscard]] QStringList meshErrorLines(const mesher::LineMeshError& error);

// REQ-021-17: the report of the regions and the bars: the counts, the
// elements by type, the bars' lines (as above, without their counts), one
// line per region meshed up to `maxRegions`, the regions left out, the bars
// and points not linked, the bar ends a node was moved to. REQ-026-04, 16,
// 19: then the solids and the swept regions: how many and the worst quality,
// one line each meshed and each left out, up to `maxRegions` of each, and
// what touches one without being tied to it. `drawing` tells a solid from a
// region ("Entity" without it). REQ-028-17: after the elements by type, the
// order and the mid-edge nodes added when the order is quadratic; REQ-029-07,
// 10: with the family (and the centre nodes of Lagrange), the mid-edge nodes
// on the geometry and the curved edges kept straight, naming their items.
[[nodiscard]] QStringList meshReportLines(const mesher::DrawingMeshReport& report,
                                          int maxRegions = 20,
                                          const geom::Drawing* drawing = nullptr);
// REQ-021-10, 11, 18: why the drawing could not be meshed. REQ-026-15: the
// conflicts of the solids, up to `maxItems`, with where and what to do.
[[nodiscard]] QStringList meshErrorLines(const mesher::DrawingMeshError& error,
                                         const geom::Drawing* drawing = nullptr, int maxItems = 20);

} // namespace fem::app
