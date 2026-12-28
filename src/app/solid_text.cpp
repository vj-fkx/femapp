#include "solid_text.hpp"

#include <QCoreApplication>

namespace fem::app {

namespace {

// The translation context of these texts.
class SolidText
{
    Q_DECLARE_TR_FUNCTIONS(fem::app::SolidText)
};

} // namespace

QString hexFormulationName(core::HexFormulation formulation)
{
    switch (formulation) {
    case core::HexFormulation::IncompatibleModes:
        return SolidText::tr("Incompatible modes");
    case core::HexFormulation::Standard:
        return SolidText::tr("Standard");
    }
    return {};
}

QStringList hexFormulationNames()
{
    return {hexFormulationName(core::HexFormulation::IncompatibleModes),
            hexFormulationName(core::HexFormulation::Standard)};
}

QString faceAxesName(core::FaceAxes axes)
{
    switch (axes) {
    case core::FaceAxes::Global:
        return SolidText::tr("Global (x, y, z)");
    case core::FaceAxes::NormalTangent:
        return SolidText::tr("Normal and tangent");
    }
    return {};
}

QStringList faceAxesNames()
{
    return {faceAxesName(core::FaceAxes::Global), faceAxesName(core::FaceAxes::NormalTangent)};
}

QString faceLoadKindName(core::FaceLoad::Kind kind)
{
    switch (kind) {
    case core::FaceLoad::Kind::Pressure:
        return SolidText::tr("Pressure");
    case core::FaceLoad::Kind::Traction:
        return SolidText::tr("Traction");
    }
    return {};
}

QStringList faceLoadKindNames()
{
    return {faceLoadKindName(core::FaceLoad::Kind::Pressure),
            faceLoadKindName(core::FaceLoad::Kind::Traction)};
}

QString solverChoiceName(setup::SolverChoice choice)
{
    switch (choice) {
    case setup::SolverChoice::Auto:
        return SolidText::tr("Automatic");
    case setup::SolverChoice::Direct:
        return SolidText::tr("Direct");
    case setup::SolverChoice::Iterative:
        return SolidText::tr("Iterative");
    }
    return {};
}

QStringList solverChoiceNames()
{
    return {solverChoiceName(setup::SolverChoice::Auto),
            solverChoiceName(setup::SolverChoice::Direct),
            solverChoiceName(setup::SolverChoice::Iterative)};
}

QString solidQuantityName(core::ResultQuantity quantity)
{
    using Q = core::ResultQuantity;
    switch (quantity) {
    case Q::Sxx:
        return SolidText::tr("σx");
    case Q::Syy:
        return SolidText::tr("σy");
    case Q::Szz:
        return SolidText::tr("σz");
    case Q::Sxy:
        return SolidText::tr("τxy");
    case Q::Syz:
        return SolidText::tr("τyz");
    case Q::Szx:
        return SolidText::tr("τzx");
    case Q::S1:
        return SolidText::tr("σ1");
    case Q::S2:
        return SolidText::tr("σ2");
    case Q::S3:
        return SolidText::tr("σ3");
    case Q::VonMises:
        return SolidText::tr("von Mises");
    case Q::Tresca:
        return SolidText::tr("Tresca");
    case Q::Exx:
        return SolidText::tr("εx");
    case Q::Eyy:
        return SolidText::tr("εy");
    case Q::Ezz:
        return SolidText::tr("εz");
    case Q::Gxy:
        return SolidText::tr("γxy");
    case Q::Gyz:
        return SolidText::tr("γyz");
    case Q::Gzx:
        return SolidText::tr("γzx");
    default:
        return {};
    }
}

QString solidAssignmentText()
{
    return SolidText::tr("3D elements");
}

QString solidsGroupText()
{
    return SolidText::tr("Solids");
}

QString faceSpringText()
{
    return SolidText::tr("Face spring");
}

QString facePressureText()
{
    return SolidText::tr("Face pressure");
}

QString faceTractionText()
{
    return SolidText::tr("Face traction");
}

QString solidInitialStrainText()
{
    return SolidText::tr("Solid initial strain");
}

QString meshFacesText(int count)
{
    return SolidText::tr("%n mesh face(s)", nullptr, count);
}

QString facesText(int ofSolids, int ofMesh)
{
    if (ofSolids == 0) {
        return meshFacesText(ofMesh);
    }
    const QString solids = SolidText::tr("%n face(s)", nullptr, ofSolids);
    return ofMesh == 0 ? solids : solids + QStringLiteral(", ") + meshFacesText(ofMesh);
}

QString pickFacesPrompt()
{
    return SolidText::tr("Click faces of the solids, of the surfaces or of the mesh (Shift or Ctrl "
                         "adds to them); Enter to confirm, Esc to cancel.");
}

QString unmatchedFacesText(const QString& detail)
{
    return SolidText::tr("Faces of the surface group %1 are not faces of any 3D element: they "
                         "are left out.")
        .arg(detail);
}

QString staleFacesText()
{
    return SolidText::tr("The faces were picked on another mesh: pick them again.");
}

} // namespace fem::app
