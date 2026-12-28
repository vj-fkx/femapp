#include "shell_text.hpp"

#include "plane_text.hpp"

#include <fem/geom/drawing.hpp>

#include <QCoreApplication>

#include <variant>

namespace fem::app {

namespace {

// The translation context of these texts.
class ShellText
{
    Q_DECLARE_TR_FUNCTIONS(fem::app::ShellText)
};

} // namespace

QString shellAssignmentText()
{
    return ShellText::tr("Shell elements");
}

QString shellsGroupText()
{
    return ShellText::tr("Shells");
}

QString shellEdgeLoadText()
{
    return ShellText::tr("Shell edge load");
}

QString shellGradientText()
{
    return ShellText::tr("Temperature gradient through the thickness");
}

QString solidConnectionText()
{
    return ShellText::tr("Connection to solids");
}

QString solidConnectionsGroupText()
{
    return ShellText::tr("Connections to solids");
}

QString connectionKindName(core::ConnectionKind kind)
{
    switch (kind) {
    case core::ConnectionKind::Rigid:
        return ShellText::tr("Rigid (forces and moments)");
    case core::ConnectionKind::Hinge:
        return ShellText::tr("Hinge (forces only)");
    }
    return {};
}

QStringList connectionKindNames()
{
    return {connectionKindName(core::ConnectionKind::Rigid),
            connectionKindName(core::ConnectionKind::Hinge)};
}

QString shellEdgeAxesName(core::ShellEdgeAxes axes)
{
    switch (axes) {
    case core::ShellEdgeAxes::Global:
        return ShellText::tr("Global (x, y, z)");
    case core::ShellEdgeAxes::Local:
        return ShellText::tr("Local (outward, along the edge, normal)");
    }
    return {};
}

QStringList shellEdgeAxesNames()
{
    return {shellEdgeAxesName(core::ShellEdgeAxes::Global),
            shellEdgeAxesName(core::ShellEdgeAxes::Local)};
}

QString shellSideName(core::ShellSide side)
{
    switch (side) {
    case core::ShellSide::Top:
        return ShellText::tr("Top");
    case core::ShellSide::Middle:
        return ShellText::tr("Middle");
    case core::ShellSide::Bottom:
        return ShellText::tr("Bottom");
    }
    return {};
}

QString atSideText(const QString& name, core::ShellSide side)
{
    switch (side) {
    case core::ShellSide::Top:
        return ShellText::tr("%1, top").arg(name);
    case core::ShellSide::Middle:
        return ShellText::tr("%1, middle").arg(name);
    case core::ShellSide::Bottom:
        return ShellText::tr("%1, bottom").arg(name);
    }
    return name;
}

bool dependsOnSide(core::ResultQuantity quantity) noexcept
{
    return core::isPlaneQuantity(quantity) && !core::isShellQuantity(quantity);
}

QString edgesText(int ofRegions, int ofSurfaces)
{
    if (ofSurfaces == 0) {
        return regionEdgesText(ofRegions);
    }
    const QString surfaces = ShellText::tr("%n surface edge(s)", nullptr, ofSurfaces);
    return ofRegions == 0 ? surfaces : regionEdgesText(ofRegions) + QStringLiteral(", ") + surfaces;
}

QString pickEdgesPrompt()
{
    return ShellText::tr("Click edges of regions or of surfaces (Shift or Ctrl adds to them); "
                         "Enter to confirm, Esc to cancel.");
}

bool takesShells(const geom::Entity& entity)
{
    if (const auto* region = std::get_if<geom::RegionEntity>(&entity.shape)) {
        return !region->mesh.sweep;
    }
    if (const auto* solid = std::get_if<geom::SolidEntity>(&entity.shape)) {
        return solid->mesh.kind == geom::SolidMeshKind::Surface;
    }
    return geom::isSurface(entity);
}

} // namespace fem::app
