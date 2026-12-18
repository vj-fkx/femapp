#include "line_mesh_text.hpp"

#include <fem/geom/command_input.hpp>

#include <QCoreApplication>

#include <cmath>
#include <cstdint>
#include <variant>
#include <vector>

namespace fem::app {

namespace {

// The translation context of these texts (REQ-009-16).
class LineMeshText
{
    Q_DECLARE_TR_FUNCTIONS(fem::app::LineMeshText)
};

QString number(double value)
{
    return QString::number(value, 'g', 6);
}

QString point(const geom::Vec3& p)
{
    return QStringLiteral("(%1, %2, %3)").arg(number(p.x()), number(p.y()), number(p.z()));
}

QString ids(const std::vector<geom::EntityId>& entities)
{
    QStringList list;
    for (const geom::EntityId id : entities) {
        list.append(QString::number(static_cast<std::uint64_t>(id)));
    }
    return list.join(QStringLiteral(", "));
}

} // namespace

bool isMeshCommand(const QString& text)
{
    const QString word = text.trimmed().toUpper();
    return word == QStringLiteral("MESH") || word == QStringLiteral("ME");
}

std::optional<QString> completeMeshCommand(const QString& prefix)
{
    const QString word = prefix.trimmed().toUpper();
    if (!word.isEmpty() && QStringLiteral("MESH").startsWith(word)) {
        return QStringLiteral("MESH");
    }
    return std::nullopt;
}

MeshSize parseMeshSize(const QString& text)
{
    const auto input = geom::parseInput(text.trimmed().toStdString());
    if (!input) {
        return {.kind = MeshSize::Kind::Invalid, .length = 0.0};
    }
    if (std::holds_alternative<geom::Empty>(*input)) {
        return {.kind = MeshSize::Kind::Default, .length = 0.0};
    }
    if (const auto* distance = std::get_if<geom::Distance>(&*input);
        distance != nullptr && std::isfinite(distance->value) && distance->value > 0.0) {
        return {.kind = MeshSize::Kind::Length, .length = distance->value};
    }
    return {.kind = MeshSize::Kind::Invalid, .length = 0.0};
}

QString meshCommandName()
{
    return QStringLiteral("MESH");
}

QString meshPrompt()
{
    return LineMeshText::tr("Element size or <one per piece>:");
}

QString meshInvalidSize()
{
    return LineMeshText::tr("Invalid size.");
}

QString meshAlreadyRunning()
{
    return LineMeshText::tr("Meshing is already running.");
}

QString meshStarted()
{
    return LineMeshText::tr("Meshing the drawing...");
}

QString meshOutOfDate()
{
    return LineMeshText::tr("The mesh shown is out of date: run MESH again.");
}

QString regionsIgnored(int count)
{
    return LineMeshText::tr("%n region(s) ignored: regions are not assigned yet.", nullptr, count);
}

QString meshCancelling()
{
    return LineMeshText::tr("Cancelling the mesh...");
}

QString solidsIgnored(int count)
{
    return LineMeshText::tr("%n solid(s) ignored: solids are not meshed nor assigned yet.", nullptr,
                            count);
}

QStringList meshReportLines(const mesher::LineMeshReport& report, int maxSplits)
{
    QStringList lines;
    lines.append(
        LineMeshText::tr("Mesh: %1 nodes, %2 elements.").arg(report.nodes).arg(report.elements));
    const auto splits = static_cast<int>(report.splits.size());
    QStringList details;
    details.append(LineMeshText::tr("%n split(s)", nullptr, splits));
    details.append(LineMeshText::tr("%n node(s) merged", nullptr, report.mergedNodes));
    details.append(
        LineMeshText::tr("%n piece(s) ignored", nullptr, static_cast<int>(report.ignored.size())));
    lines.append(details.join(QStringLiteral("; ")) + QLatin1Char('.'));
    for (int i = 0; i < splits && i < maxSplits; ++i) {
        const mesher::Split& split = report.splits[static_cast<std::size_t>(i)];
        QString kind;
        switch (split.kind) {
        case mesher::SplitKind::TJoint:
            kind = LineMeshText::tr("T joint");
            break;
        case mesher::SplitKind::Crossing:
            kind = LineMeshText::tr("Crossing");
            break;
        case mesher::SplitKind::PointOnLine:
            kind = LineMeshText::tr("Point on a line");
            break;
        }
        lines.append(LineMeshText::tr("  %1 at %2: entities %3")
                         .arg(kind, point(split.position), ids(split.entities)));
    }
    if (splits > maxSplits) {
        lines.append(LineMeshText::tr("  ... and %n more.", nullptr, splits - maxSplits));
    }
    // REQ-016-33: the closed curves that had fewer than three elements.
    if (!report.closedCurvesRaised.empty()) {
        lines.append(LineMeshText::tr("Closed curves raised to three elements: entities %1.")
                         .arg(ids(report.closedCurvesRaised)));
    }
    return lines;
}

QStringList meshErrorLines(const mesher::LineMeshError& error)
{
    QStringList lines;
    switch (error.kind) {
    case mesher::LineMeshError::Kind::NoLines:
        lines.append(LineMeshText::tr("Could not mesh the drawing: the drawing has no lines."));
        break;
    case mesher::LineMeshError::Kind::Overlaps:
        lines.append(LineMeshText::tr("Could not mesh the drawing: %n pair(s) of lines overlap.",
                                      nullptr, static_cast<int>(error.overlaps.size())));
        for (const mesher::Overlap& overlap : error.overlaps) {
            lines.append(LineMeshText::tr("  Entities %1 and %2 overlap from %3 to %4.")
                             .arg(QString::number(static_cast<std::uint64_t>(overlap.first)),
                                  QString::number(static_cast<std::uint64_t>(overlap.second)),
                                  point(overlap.from), point(overlap.to)));
        }
        break;
    case mesher::LineMeshError::Kind::InvalidSizing:
        lines.append(
            LineMeshText::tr("Could not mesh the drawing: invalid element sizes (entities %1).")
                .arg(ids(error.items)));
        break;
    case mesher::LineMeshError::Kind::UnknownEntity:
        lines.append(LineMeshText::tr("Could not mesh the drawing: unknown entities %1.")
                         .arg(ids(error.items)));
        break;
    }
    return lines;
}

namespace {

QString id(geom::EntityId entity)
{
    return QString::number(static_cast<std::uint64_t>(entity));
}

QString leftOutText(mesher::RegionLeftOut reason)
{
    switch (reason) {
    case mesher::RegionLeftOut::Holes:
        return LineMeshText::tr("it has holes (a structured mesh needs one loop)");
    case mesher::RegionLeftOut::TooFewCorners:
        return LineMeshText::tr("fewer than three corners: pick them with MESHREGION");
    case mesher::RegionLeftOut::TooManyCorners:
        return LineMeshText::tr("more than four corners: pick them with MESHREGION");
    case mesher::RegionLeftOut::Inverted:
        return LineMeshText::tr("elements would be inverted: pick other corners");
    case mesher::RegionLeftOut::Degenerate:
        return LineMeshText::tr("its border has no area or crosses itself");
    case mesher::RegionLeftOut::TooManyPoints:
        return LineMeshText::tr("too many elements: raise the mesh size");
    }
    return {};
}

} // namespace

QStringList meshReportLines(const mesher::DrawingMeshReport& report, int maxRegions)
{
    QStringList lines;
    lines.append(
        LineMeshText::tr("Mesh: %1 nodes, %2 elements.").arg(report.nodes).arg(report.elements));
    QStringList types;
    for (int t = 0; t < core::kElementTypeCount; ++t) {
        const int count = report.elementsByType[static_cast<std::size_t>(t)];
        if (count > 0) {
            const std::string_view name =
                core::elementTypeInfo(static_cast<core::ElementType>(t)).name;
            types.append(QStringLiteral("%1 %2").arg(count).arg(
                QString::fromUtf8(name.data(), static_cast<qsizetype>(name.size()))));
        }
    }
    if (!types.isEmpty()) {
        lines.append(LineMeshText::tr("Elements: %1.").arg(types.join(QStringLiteral(", "))));
    }
    // The bars' lines, without their counts (the first line).
    QStringList bars = meshReportLines(report.lines, 20);
    bars.removeFirst();
    lines.append(bars);

    const auto& r = report.regions;
    const auto meshed = static_cast<int>(r.meshed.size());
    for (int i = 0; i < meshed && i < maxRegions; ++i) {
        const mesher::RegionMeshSummary& m = r.meshed[static_cast<std::size_t>(i)];
        // REQ-022-17: a free region, its elements and least angle.
        if (m.method == geom::RegionMethod::Free) {
            lines.append(LineMeshText::tr("  Region %1: free, %2 elements, least angle %3°.")
                             .arg(id(m.region))
                             .arg(m.elements)
                             .arg(m.minAngle, 0, 'f', 1));
            continue;
        }
        QString line =
            (m.pickedCorners ? LineMeshText::tr("  Region %1: %2 x %3, picked corners.")
                             : LineMeshText::tr("  Region %1: %2 x %3, automatic corners."))
                .arg(id(m.region))
                .arg(m.divisions[0])
                .arg(m.divisions[1]);
        if (m.propagated) {
            line += QLatin1Char(' ') + LineMeshText::tr("Divisions raised to match a neighbour.");
        }
        lines.append(line);
        if (m.cornersDropped) {
            lines.append(LineMeshText::tr("  Region %1: its picked corners are off its boundary; "
                                          "the automatic ones were used.")
                             .arg(id(m.region)));
        }
    }
    if (meshed > maxRegions) {
        lines.append(LineMeshText::tr("  ... and %n more.", nullptr, meshed - maxRegions));
    }
    // REQ-022-03: structured regions meshed free instead.
    for (const auto& [region, reason] : r.fellBack) {
        lines.append(
            LineMeshText::tr("Region %1 meshed free: %2.").arg(id(region), leftOutText(reason)));
    }
    for (const auto& [region, reason] : r.leftOut) {
        lines.append(
            LineMeshText::tr("Region %1 not meshed: %2.").arg(id(region), leftOutText(reason)));
    }
    if (!r.unlinked.empty()) {
        lines.append(LineMeshText::tr("Not linked to the region around them: entities %1.")
                         .arg(ids(r.unlinked)));
    }
    if (!r.snapped.empty()) {
        lines.append(LineMeshText::tr("%n region node(s) moved to the end of a bar.", nullptr,
                                      static_cast<int>(r.snapped.size())));
    }
    return lines;
}

QStringList meshErrorLines(const mesher::DrawingMeshError& error)
{
    using Kind = mesher::DrawingMeshError::Kind;
    QStringList lines;
    switch (error.kind) {
    case Kind::Nothing:
        lines.append(LineMeshText::tr("Could not mesh the drawing: there is nothing to mesh."));
        for (const auto& [region, reason] : error.leftOut) {
            lines.append(LineMeshText::tr("  Region %1 not meshed: %2.")
                             .arg(id(region), leftOutText(reason)));
        }
        break;
    case Kind::Lines:
        return meshErrorLines(error.lines);
    case Kind::DivisionConflict:
        for (const mesher::DivisionConflict& c : error.conflicts) {
            lines.append(LineMeshText::tr("Could not mesh the drawing: regions %1 and %2 have "
                                          "different divisions on a shared side at %3.")
                             .arg(id(c.first), id(c.second), point(c.at)));
        }
        break;
    case Kind::PartialContact:
        for (const mesher::DivisionConflict& c : error.conflicts) {
            lines.append(LineMeshText::tr("Could not mesh the drawing: regions %1 and %2 touch "
                                          "along part of a side at %3.")
                             .arg(id(c.first), id(c.second), point(c.at)));
        }
        break;
    case Kind::BarOffNode:
        for (const mesher::DivisionConflict& c : error.conflicts) {
            lines.append(LineMeshText::tr("Could not mesh the drawing: entity %1 meets the border "
                                          "of region %2 at %3, far from its nodes; raise the "
                                          "divisions of the region.")
                             .arg(id(c.first), id(c.second), point(c.at)));
        }
        break;
    case Kind::Cancelled:
        lines.append(LineMeshText::tr("The mesh was cancelled; the mesh shown is unchanged."));
        break;
    case Kind::Overlap:
        for (const mesher::DivisionConflict& c : error.conflicts) {
            lines.append(LineMeshText::tr("Could not mesh the drawing: regions %1 and %2 overlap "
                                          "at %3.")
                             .arg(id(c.first), id(c.second), point(c.at)));
        }
        break;
    }
    return lines;
}

} // namespace fem::app
