#pragma once

// Feature 035 (REQ-035-16): the texts of the shells shown in the app: the
// labels of the new items, the axes of the edge loads, the side of the
// stresses, and the edges chosen as targets. All through tr(), context
// fem::app::ShellText.

#include <fem/core/model.hpp>
#include <fem/core/result_sampling.hpp>
#include <fem/core/shell.hpp>
#include <fem/geom/drawing.hpp>

#include <QString>
#include <QStringList>

namespace fem::app {

// The labels of the items and actions in the tree, the menus and the dialogs.
[[nodiscard]] QString shellAssignmentText(); // "Shell elements"
[[nodiscard]] QString shellsGroupText();     // "Shells"
[[nodiscard]] QString shellEdgeLoadText();   // "Shell edge load"
[[nodiscard]] QString shellGradientText();   // "Temperature gradient through the thickness"

// Feature 036: the connections of bars and shells to solids.
[[nodiscard]] QString solidConnectionText();                         // "Connection to solids"
[[nodiscard]] QString solidConnectionsGroupText();                   // "Connections to solids"
[[nodiscard]] QString connectionKindName(core::ConnectionKind kind); // "Rigid", "Hinge"
[[nodiscard]] QStringList connectionKindNames();                     // in the order of the enum

// "Global (x, y, z)", "Local (outward, along the edge, normal)"; in the order
// of core::ShellEdgeAxes.
[[nodiscard]] QString shellEdgeAxesName(core::ShellEdgeAxes axes);
[[nodiscard]] QStringList shellEdgeAxesNames();

// REQ-035-10: "Top", "Middle", "Bottom"; in the order of core::ShellSide.
[[nodiscard]] QString shellSideName(core::ShellSide side);
// REQ-035-10: `name` of a stress or strain at `side`: "σx, top".
[[nodiscard]] QString atSideText(const QString& name, core::ShellSide side);
// Whether a quantity of shells depends on the side: the stresses and strains,
// not the forces nor the displacements.
[[nodiscard]] bool dependsOnSide(core::ResultQuantity quantity) noexcept;

// REQ-024-10, REQ-035-06: the edges chosen as targets: "%n region edge(s)",
// "%n surface edge(s)", or both, by commas.
[[nodiscard]] QString edgesText(int ofRegions, int ofSurfaces);
// The prompt of the status bar while edges of regions and of surfaces are
// picked.
[[nodiscard]] QString pickEdgesPrompt();

// REQ-035-03: whether MESH gives surface elements that a shell can be assigned
// to for `entity`: a region without a sweep, a surface, or a solid whose mesh
// type is Surface.
[[nodiscard]] bool takesShells(const geom::Entity& entity);

} // namespace fem::app
