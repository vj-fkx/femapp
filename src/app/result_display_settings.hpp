#pragma once

// Feature 012 (design §4, §5.7): what the user chose for the display of a
// result, the quantities a result offers, their names and units, and the
// frame options that follow from them. No widgets: tested without a
// window.

#include <fem/core/plane_fields.hpp>
#include <fem/core/result_sampling.hpp>
#include <fem/core/shell.hpp>
#include <fem/core/solid_fields.hpp>
#include <fem/render/plane_scene.hpp>
#include <fem/render/result_display.hpp>
#include <fem/render/result_picker.hpp>
#include <fem/render/solid_scene.hpp>
#include <fem/setup/analysis.hpp>
#include <fem/setup/units.hpp>

#include <QString>
#include <QVariant>

#include <cstdint>
#include <optional>
#include <span>
#include <utility>
#include <vector>

namespace fem::app {

// REQ-012-06: the factor of the deformed shape.
enum class ScaleMode : std::uint8_t { Automatic, User, Real };

// REQ-025-23: the normal of the cut plane of the 3D elements: off, a global
// axis or an axis of the current UCS.
enum class CutAxis : std::uint8_t { Off, X, Y, Z, UcsX, UcsY, UcsZ };

struct ResultDisplaySettings
{
    core::ResultQuantity quantity = core::ResultQuantity::UMagnitude;
    bool colored = true; // REQ-012-09: false, "None"
    ScaleMode scaleMode = ScaleMode::Automatic;
    double userScale = 1.0;
    bool deformed = true;    // REQ-012-07
    bool original = false;   // REQ-012-07
    bool rangeFixed = false; // REQ-012-11
    double rangeMin = 0.0;
    double rangeMax = 1.0;
    int bands = 0;         // REQ-012-12: 0, continuous
    bool reactions = true; // REQ-012-16
    bool extremes = true;  // REQ-012-17
    bool playing = false;  // REQ-012-15
    double period = 2.0;   // seconds per cycle
    // Feature 013: the force whose diagram is drawn (REQ-013-01), the factor
    // of its ordinates (REQ-013-04: Automatic or User) and its values
    // (REQ-013-05).
    std::optional<core::ResultQuantity> diagram;
    ScaleMode diagramScaleMode = ScaleMode::Automatic;
    double diagramUserScale = 1.0;
    bool diagramLabels = true;
    // REQ-024-18: the stresses and strains of the 2D elements averaged at
    // the nodes or per element.
    core::Averaging averaging = core::Averaging::Nodal;
    // REQ-035-10: where in the thickness of the shells their stresses and
    // strains are taken; the top is the side of the normal.
    core::ShellSide side = core::ShellSide::Top;
    // REQ-025-23: the cut plane of the 3D elements: its axis, its position
    // as a fraction of the extent of the model along it, and whether its
    // normal is reversed (the side removed is the one the normal points to).
    CutAxis cutAxis = CutAxis::Off;
    double cutPosition = 0.5;
    bool cutFlipped = false;
};

// REQ-012-09: the quantities a result offers (a mode shape: the
// displacements and rotations only; REQ-024-17: the stresses and strains
// of the 2D elements only with 2D elements), and the one shown when
// `wanted` is not among them (|u|).
// REQ-012-09, 033-12: the result is a set of mode shapes (buckling or
// modal): normalized, without units, forces, stresses nor diagrams.
[[nodiscard]] bool isModeShape(const setup::AnalysisResult& result);
// REQ-024-17: a static result with 2D elements, and whether they are
// axisymmetric (the names of their quantities: r, z, theta).
[[nodiscard]] bool hasPlanes(const setup::AnalysisResult& result);
[[nodiscard]] bool isAxisymmetric(const setup::AnalysisResult& result);
// REQ-025-21: a static result with 3D elements (they add Syz..Gzx).
[[nodiscard]] bool hasSolids(const setup::AnalysisResult& result);
// REQ-035-09, 10: a static result with shells: their forces (Nxx..Vyz) and
// the stresses and strains at a side of them.
[[nodiscard]] bool hasShells(const setup::AnalysisResult& result);
[[nodiscard]] std::vector<core::ResultQuantity> quantitiesOf(const setup::AnalysisResult& result);
[[nodiscard]] core::ResultQuantity shownQuantity(const setup::AnalysisResult& result,
                                                 core::ResultQuantity wanted);

// REQ-012-11, 19 (design §5.7): "u", "|u|", "θz", "Mz"...; the quantity of
// its unit (rotations: none, in rad; REQ-024-23: stresses force/length²,
// strains none and no unit); "Mz [kN·m]", "θz [rad]", "εx", or
// "u (normalized)" in a mode shape. REQ-024-17: `axisymmetric`, the
// names σr, σz, τrz, σθ, εr, εz, γrz, εθ. REQ-035-12: the forces of the
// shells say so, "My (shell)", for the bars have an My of their own.
[[nodiscard]] QString quantityName(core::ResultQuantity quantity, bool axisymmetric = false);
[[nodiscard]] setup::Quantity quantityUnit(core::ResultQuantity quantity);
// REQ-035-10: `side`, of a result with shells: "σx, top [kN/m²]".
[[nodiscard]] QString quantityTitle(core::ResultQuantity quantity, setup::UnitSystem units,
                                    bool modeShape, bool axisymmetric = false,
                                    std::optional<core::ShellSide> side = std::nullopt);
// REQ-035-09: the unit of a moment per length, "kN·m/m".
[[nodiscard]] QString shellMomentUnit(setup::UnitSystem units);

// REQ-012-19: one number format for the tables and the viewport.
[[nodiscard]] QString formatResult(double value);
// The text of a cell of the result tables: numbers by formatResult.
[[nodiscard]] QString cellText(const QVariant& value);

// REQ-012-06, 07, 09, 11, 12, 15: the options of the frames: the factor
// (automatic, the user's or 1), the range (the extremes of `field`, or the
// user's; an empty one widened), the bands and the animation (Mode for a
// mode shape, Static otherwise). REQ-024-17: with the field of the 2D
// elements, the range spans the finite values of both; REQ-025-22: and of
// the field of the 3D elements. REQ-034-15: `overall`, the automatic range
// of a transient result, over all its instants.
[[nodiscard]] render::ResultDisplay
displayFor(const ResultDisplaySettings& settings, const core::FieldSamples& field, double autoScale,
           bool modeShape, const core::PlaneField* plane = nullptr,
           const core::SolidField* solid = nullptr,
           std::optional<std::pair<double, double>> overall = std::nullopt);

// REQ-012-02, 11, 14, 16, 17, 18 (design §5.6): what the texts are made
// from.
struct AnnotationInput
{
    const setup::AnalysisResult* result = nullptr;
    int mode = 0; // of a buckling or modal result; the instant of a transient one
    // REQ-033-12: the mode as a result with 2D or 3D elements, for their
    // query and extremes (PreparedResult::modeShape).
    const core::StaticResult* modeShape = nullptr;
    const core::ResultFields* fields = nullptr;
    const core::ShapeSamples* shape = nullptr;
    const core::FieldSamples* field = nullptr;
    ResultDisplaySettings settings;
    render::ResultDisplay display; // the range and the factor shown
    setup::UnitSystem units = setup::UnitSystem::NewtonMetre;
    QString caseName;
    bool current = true; // REQ-012-02
    std::optional<render::ResultPick> query;
    // Feature 024 (REQ-024-17, 19, 20): the 2D elements: their corners, the
    // field shown on them, and the point clicked on one of them.
    const core::PlaneCorners* planeCorners = nullptr;
    const core::PlaneField* planeField = nullptr;
    std::optional<render::PlanePick> planeQuery;
    // Feature 025 (REQ-025-22, 24): the 3D elements: their corners, the
    // field shown on them, and the element clicked.
    const core::SolidCorners* solidCorners = nullptr;
    const core::SolidField* solidField = nullptr;
    std::optional<render::SolidPick> solidQuery;
};

// The legend (with colors), the headline (the case, the factor, the mode
// and its factor or frequency, the instant and its time, the warning), and the labels: the query,
// the extremes and the reactions of the supported nodes, each as the user chose; REQ-024-19, 20:
// the query of a 2D element, the extremes among the bars and the corners of the 2D elements, and
// the forces of the springs (with the reactions). REQ-025-24: the query of a 3D element (its
// centroid stresses and the values of the quantity at its corners) and the extremes among its
// corners too.
[[nodiscard]] render::ResultAnnotations annotationsFor(const AnnotationInput& in);

// REQ-013-01: the force whose diagram is drawn: the one chosen, if it is a
// force and the result is not a mode shape.
[[nodiscard]] std::optional<core::ResultQuantity>
shownDiagram(const setup::AnalysisResult& result, const ResultDisplaySettings& settings);

// REQ-013-04, 05: the factor (automatic or the user's) and the labels.
[[nodiscard]] render::DiagramDisplay diagramDisplayFor(const ResultDisplaySettings& settings,
                                                       double autoScale);

// REQ-013-05 (design §5.6): what the labels of a diagram are made from:
// `shape` with its frames, `field` the force of the diagram and `extremes`
// its barExtremes.
struct DiagramLabelInput
{
    const setup::AnalysisResult* result = nullptr;
    const core::ResultFields* fields = nullptr;
    const core::ShapeSamples* shape = nullptr;
    const core::FieldSamples* field = nullptr;
    std::span<const core::BarExtreme> extremes;
    ResultDisplaySettings settings;
    setup::UnitSystem units = setup::UnitSystem::NewtonMetre;
};

// Diagram labels at the tips of the ordinates: the values at the two ends
// of each bar, and the extremes inside them with "x = ..."; each with the
// ends of its bar. None in a mode shape, without a diagram or with its
// labels off.
[[nodiscard]] std::vector<render::ResultLabel> diagramAnnotations(const DiagramLabelInput& in);

} // namespace fem::app
