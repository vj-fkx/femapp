#pragma once

// Feature 025 (REQ-025-27): the texts of 3D elasticity shown in the app: the
// names of the Hex8 formulations, of the face axes and loads, of the solver
// choices, of the 3D quantities, the labels of the new items and the
// messages of the face pick. All through tr(), context fem::app::SolidText.

#include <fem/core/result_sampling.hpp>
#include <fem/core/solid.hpp>
#include <fem/core/solid_element.hpp>
#include <fem/setup/analysis_settings.hpp>
#include <fem/setup/document.hpp>

#include <QString>
#include <QStringList>

namespace fem::app {

// "Incompatible modes", "Standard"; in the order of core::HexFormulation.
[[nodiscard]] QString hexFormulationName(core::HexFormulation formulation);
[[nodiscard]] QStringList hexFormulationNames();

// "Global (x, y, z)", "Normal and tangent"; in the order of core::FaceAxes.
[[nodiscard]] QString faceAxesName(core::FaceAxes axes);
[[nodiscard]] QStringList faceAxesNames();

// "Pressure", "Traction"; in the order of core::FaceLoad::Kind.
[[nodiscard]] QString faceLoadKindName(core::FaceLoad::Kind kind);
[[nodiscard]] QStringList faceLoadKindNames();

// REQ-025-17: "Automatic", "Direct", "Iterative"; in the order of
// setup::SolverChoice.
[[nodiscard]] QString solverChoiceName(setup::SolverChoice choice);
[[nodiscard]] QStringList solverChoiceNames();

// REQ-025-21: the name of a quantity of 3D elements (Sxx to Gzx): σx, τyz,
// γzx...; empty for the others.
[[nodiscard]] QString solidQuantityName(core::ResultQuantity quantity);

// The labels of the items and actions of feature 025 in the tree, the
// menus and the dialogs.
[[nodiscard]] QString solidAssignmentText();    // "3D elements"
[[nodiscard]] QString solidsGroupText();        // "Solids"
[[nodiscard]] QString faceSpringText();         // "Face spring"
[[nodiscard]] QString facePressureText();       // "Face pressure"
[[nodiscard]] QString faceTractionText();       // "Face traction"
[[nodiscard]] QString solidInitialStrainText(); // "Solid initial strain"

// REQ-025-09: "%n mesh face(s)".
[[nodiscard]] QString meshFacesText(int count);
// REQ-026-21: the faces chosen as targets: "%n face(s)" of solids and swept
// regions, "%n mesh face(s)", or both, by commas.
[[nodiscard]] QString facesText(int ofSolids, int ofMesh);
// The prompt of the status bar while faces are picked.
[[nodiscard]] QString pickFacesPrompt();
// The messages of the issues of faces: the faces of a surface group that
// match no face of a 3D element (detail: the group, maybe with a count),
// and faces picked on another mesh.
[[nodiscard]] QString unmatchedFacesText(const QString& detail);
[[nodiscard]] QString staleFacesText();

} // namespace fem::app
