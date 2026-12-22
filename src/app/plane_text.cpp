#include "plane_text.hpp"

#include <QCoreApplication>

namespace fem::app {

namespace {

// The translation context of these texts.
class PlaneText
{
    Q_DECLARE_TR_FUNCTIONS(fem::app::PlaneText)
};

} // namespace

QString planeStateName(core::PlaneState state)
{
    switch (state) {
    case core::PlaneState::PlaneStress:
        return PlaneText::tr("Plane stress");
    case core::PlaneState::PlaneStrain:
        return PlaneText::tr("Plane strain");
    case core::PlaneState::Axisymmetric:
        return PlaneText::tr("Axisymmetric");
    }
    return {};
}

QStringList planeStateNames()
{
    return {planeStateName(core::PlaneState::PlaneStress),
            planeStateName(core::PlaneState::PlaneStrain),
            planeStateName(core::PlaneState::Axisymmetric)};
}

QString quadFormulationName(core::QuadFormulation formulation)
{
    switch (formulation) {
    case core::QuadFormulation::IncompatibleModes:
        return PlaneText::tr("Incompatible modes");
    case core::QuadFormulation::Standard:
        return PlaneText::tr("Standard");
    }
    return {};
}

QStringList quadFormulationNames()
{
    return {quadFormulationName(core::QuadFormulation::IncompatibleModes),
            quadFormulationName(core::QuadFormulation::Standard)};
}

QString integrationName(core::Integration integration)
{
    switch (integration) {
    case core::Integration::Full:
        return PlaneText::tr("Full");
    case core::Integration::Reduced:
        return PlaneText::tr("Reduced (may show spurious modes)");
    }
    return {};
}

QStringList integrationNames()
{
    return {integrationName(core::Integration::Full), integrationName(core::Integration::Reduced)};
}

QString reducedIntegrationNote(bool solids)
{
    return solids ? PlaneText::tr("Reduced applies to Hex20, Hex27, Wedge15 and Wedge18; the "
                                  "other 3D elements are integrated in full.")
                  : PlaneText::tr("Reduced applies to Quad8 and Quad9; the other 2D elements "
                                  "are integrated in full.");
}

QString reducedIntegrationText()
{
    return PlaneText::tr("reduced integration");
}

QString edgeAxesName(core::EdgeAxes axes)
{
    switch (axes) {
    case core::EdgeAxes::Global:
        return PlaneText::tr("Global (x, y)");
    case core::EdgeAxes::NormalTangent:
        return PlaneText::tr("Normal and tangent");
    }
    return {};
}

QStringList edgeAxesNames()
{
    return {edgeAxesName(core::EdgeAxes::Global), edgeAxesName(core::EdgeAxes::NormalTangent)};
}

QString edgeLoadKindName(setup::EdgeLoad::Kind kind)
{
    switch (kind) {
    case setup::EdgeLoad::Kind::Pressure:
        return PlaneText::tr("Pressure");
    case setup::EdgeLoad::Kind::Traction:
        return PlaneText::tr("Traction");
    }
    return {};
}

QStringList edgeLoadKindNames()
{
    return {edgeLoadKindName(setup::EdgeLoad::Kind::Pressure),
            edgeLoadKindName(setup::EdgeLoad::Kind::Traction)};
}

QString planeQuantityName(core::ResultQuantity quantity, core::PlaneState state)
{
    // REQ-024-17: axisymmetric x = r, y = z (the axis), zz = theta.
    const bool axi = state == core::PlaneState::Axisymmetric;
    using Q = core::ResultQuantity;
    switch (quantity) {
    case Q::Sxx:
        return axi ? PlaneText::tr("σr") : PlaneText::tr("σx");
    case Q::Syy:
        return axi ? PlaneText::tr("σz") : PlaneText::tr("σy");
    case Q::Sxy:
        return axi ? PlaneText::tr("τrz") : PlaneText::tr("τxy");
    case Q::Szz:
        return axi ? PlaneText::tr("σθ") : PlaneText::tr("σz");
    case Q::S1:
        return PlaneText::tr("σ1");
    case Q::S2:
        return PlaneText::tr("σ2");
    case Q::S3:
        return PlaneText::tr("σ3");
    case Q::VonMises:
        return PlaneText::tr("von Mises");
    case Q::Tresca:
        return PlaneText::tr("Tresca");
    case Q::Exx:
        return axi ? PlaneText::tr("εr") : PlaneText::tr("εx");
    case Q::Eyy:
        return axi ? PlaneText::tr("εz") : PlaneText::tr("εy");
    case Q::Gxy:
        return axi ? PlaneText::tr("γrz") : PlaneText::tr("γxy");
    case Q::Ezz:
        return axi ? PlaneText::tr("εθ") : PlaneText::tr("εz");
    default:
        return {};
    }
}

QString planeAssignmentText()
{
    return PlaneText::tr("2D elements");
}

QString planeRegionsGroupText()
{
    return PlaneText::tr("Plane regions");
}

QString springsGroupText()
{
    return PlaneText::tr("Springs");
}

QString nodalSpringText()
{
    return PlaneText::tr("Nodal spring");
}

QString edgeSpringText()
{
    return PlaneText::tr("Edge spring");
}

QString edgePressureText()
{
    return PlaneText::tr("Edge pressure");
}

QString edgeTractionText()
{
    return PlaneText::tr("Edge traction");
}

QString planeInitialStrainText()
{
    return PlaneText::tr("Plane initial strain");
}

QString regionEdgesText(int count)
{
    return PlaneText::tr("%n region edge(s)", nullptr, count);
}

QString pickRegionEdgesPrompt()
{
    return PlaneText::tr("Click region edges (Shift or Ctrl adds to them); Enter to confirm, "
                         "Esc to cancel.");
}

QString unknownEdgeText(const QString& detail)
{
    return PlaneText::tr("The region edge %1 is not in its region any more: choose it again.")
        .arg(detail);
}

} // namespace fem::app
