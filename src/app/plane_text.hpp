#pragma once

// Feature 024 (REQ-024-23): the texts of 2D elasticity shown in the app:
// the names of the states and of the Quad4 formulations, of the 2D
// quantities (with their axisymmetric names), of the springs and of the
// edge loads. All through tr(), context fem::app::PlaneText.

#include <fem/core/element_integration.hpp>
#include <fem/core/plane.hpp>
#include <fem/core/plane_element.hpp>
#include <fem/core/result_sampling.hpp>
#include <fem/setup/document.hpp>

#include <QString>
#include <QStringList>

namespace fem::app {

// "Plane stress", "Plane strain", "Axisymmetric".
[[nodiscard]] QString planeStateName(core::PlaneState state);
// In the order of core::PlaneState.
[[nodiscard]] QStringList planeStateNames();

// "Incompatible modes", "Standard".
[[nodiscard]] QString quadFormulationName(core::QuadFormulation formulation);
// In the order of core::QuadFormulation.
[[nodiscard]] QStringList quadFormulationNames();
// REQ-028-10: the integration of the 2D and 3D assignments, "Full" and
// "Reduced (may show spurious modes)", in the order of core::Integration.
[[nodiscard]] QString integrationName(core::Integration integration);
[[nodiscard]] QStringList integrationNames();
// The note shown with Reduced: the 2D (or 3D) types it applies to, the
// others being integrated in full.
[[nodiscard]] QString reducedIntegrationNote(bool solids);
// The words of the model tree after an assignment with Reduced.
[[nodiscard]] QString reducedIntegrationText(); // "reduced integration"

// "Global (x, y)", "Normal and tangent".
[[nodiscard]] QString edgeAxesName(core::EdgeAxes axes);
[[nodiscard]] QStringList edgeAxesNames();

// "Pressure", "Traction".
[[nodiscard]] QString edgeLoadKindName(setup::EdgeLoad::Kind kind);
[[nodiscard]] QStringList edgeLoadKindNames();

// REQ-024-17, 18: the name of a 2D quantity (Sxx to Ezz) in `state`:
// axisymmetric x is r, y is z and the out-of-plane one is theta. Empty for
// a quantity that is not a 2D one.
[[nodiscard]] QString planeQuantityName(core::ResultQuantity quantity, core::PlaneState state);

// The labels of the items and actions of feature 024 in the tree, the
// menus and the dialogs.
[[nodiscard]] QString planeAssignmentText();    // "2D elements"
[[nodiscard]] QString planeRegionsGroupText();  // "Plane regions"
[[nodiscard]] QString springsGroupText();       // "Springs"
[[nodiscard]] QString nodalSpringText();        // "Nodal spring"
[[nodiscard]] QString edgeSpringText();         // "Edge spring"
[[nodiscard]] QString edgePressureText();       // "Edge pressure"
[[nodiscard]] QString edgeTractionText();       // "Edge traction"
[[nodiscard]] QString planeInitialStrainText(); // "Plane initial strain"

// REQ-024-10: "%n region edge(s)".
[[nodiscard]] QString regionEdgesText(int count);
// The prompt of the status bar while region edges are picked.
[[nodiscard]] QString pickRegionEdgesPrompt();
// The message of IssueKind::UnknownEdge, with the edge as its detail.
[[nodiscard]] QString unknownEdgeText(const QString& detail);

} // namespace fem::app
