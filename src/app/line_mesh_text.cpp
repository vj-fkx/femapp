#include "line_mesh_text.hpp"

#include "check_issues.hpp"

#include <fem/geom/command_input.hpp>
#include <fem/geom/region.hpp>
#include <fem/geom/solid.hpp>

#include <QCoreApplication>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <optional>
#include <span>
#include <string_view>
#include <utility>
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
    return LineMeshText::tr("%n solid(s) ignored: this is not assigned to solids.", nullptr, count);
}

QString surfacesIgnored(int count)
{
    return LineMeshText::tr("%n surface(s) ignored: surfaces take only shells and what acts on "
                            "shells.",
                            nullptr, count);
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

// "4 Line2, 8 Quad4"; empty without elements.
QString typesText(const std::array<int, core::kElementTypeCount>& counts)
{
    QStringList types;
    for (int t = 0; t < core::kElementTypeCount; ++t) {
        const int count = counts[static_cast<std::size_t>(t)];
        if (count > 0) {
            const std::string_view name =
                core::elementTypeInfo(static_cast<core::ElementType>(t)).name;
            types.append(QStringLiteral("%1 %2").arg(count).arg(
                QString::fromUtf8(name.data(), static_cast<qsizetype>(name.size()))));
        }
    }
    return types.join(QStringLiteral(", "));
}

// "Solid 5", "Region 7": what the entity is in `drawing`.
QString named(geom::EntityId entity, const geom::Drawing* drawing)
{
    const geom::Entity* found = drawing != nullptr ? drawing->find(entity) : nullptr;
    if (found != nullptr && geom::isSolid(*found)) {
        return LineMeshText::tr("Solid %1").arg(id(entity));
    }
    if (found != nullptr && geom::isRegion(*found)) {
        return LineMeshText::tr("Region %1").arg(id(entity));
    }
    if (found != nullptr && geom::isSurface(*found)) {
        return LineMeshText::tr("Surface %1").arg(id(entity));
    }
    return LineMeshText::tr("Entity %1").arg(id(entity));
}

// "  ... and n more." when a list was cut at `max`.
void appendMore(QStringList& lines, std::size_t count, int max)
{
    if (const int more = static_cast<int>(count) - max; more > 0) {
        lines.append(LineMeshText::tr("  ... and %n more.", nullptr, more));
    }
}

// The first `max` of `list`.
template <typename T>
std::span<const T> firstOf(const std::vector<T>& list, int max)
{
    return std::span(list).first(std::min(list.size(), static_cast<std::size_t>(max)));
}

// REQ-026-04: the solids and swept regions without a mesh, and why.
void appendLeftOut(QStringList& lines,
                   const std::vector<std::pair<geom::EntityId, mesher::SweepLeftOut>>& leftOut,
                   int max, const geom::Drawing* drawing)
{
    for (const auto& [entity, reason] : firstOf(leftOut, max)) {
        lines.append(LineMeshText::tr("  %1 not meshed: %2.")
                         .arg(named(entity, drawing), sweepLeftOutText(reason)));
    }
    appendMore(lines, leftOut.size(), max);
}

// REQ-026-04, 16, 19
void appendSweeps(QStringList& lines, const mesher::SweepReport& report, int max,
                  const geom::Drawing* drawing)
{
    const auto quality = [](double value) { return QString::number(value, 'g', 3); };
    if (!report.meshed.empty() || !report.tetrahedra.empty() || !report.leftOut.empty()) {
        lines.append(LineMeshText::tr("Solids and swept regions: %1 meshed, %2 not meshed.")
                         .arg(report.meshed.size() + report.tetrahedra.size())
                         .arg(report.leftOut.size()));
    }
    // The worst one may be past the lines below.
    std::optional<std::pair<double, geom::EntityId>> worst;
    const auto consider = [&](const auto& summaries) {
        for (const auto& s : summaries) {
            if (!worst || s.minQuality < worst->first) {
                worst = {s.minQuality, s.id};
            }
        }
    };
    consider(report.meshed);
    consider(report.tetrahedra);
    if (worst) {
        lines.append(LineMeshText::tr("Worst scaled Jacobian of them: %1, in %2.")
                         .arg(quality(worst->first), named(worst->second, drawing)));
    }
    for (const mesher::SweepSummary& s : firstOf(report.meshed, max)) {
        QString line =
            LineMeshText::tr("  %1: %2, %3, %4, worst scaled Jacobian %5.")
                .arg(named(s.id, drawing),
                     s.kind == geom::SweepKind::Extrusion ? LineMeshText::tr("extrusion")
                                                          : LineMeshText::tr("revolution"),
                     LineMeshText::tr("%n layer(s)", nullptr, s.layers),
                     typesText(s.elementsByType), quality(s.minQuality));
        if (s.propagated) {
            line += QLatin1Char(' ') + LineMeshText::tr("Its mesh was set by a neighbour.");
        }
        lines.append(line);
    }
    appendMore(lines, report.meshed.size(), max);
    // REQ-037-02, 09, 13
    for (const mesher::TetraSummary& s : firstOf(report.tetrahedra, max)) {
        QString line =
            LineMeshText::tr("  %1: tetrahedra, %2, worst scaled Jacobian %3.")
                .arg(named(s.id, drawing), typesText(s.elementsByType), quality(s.minQuality));
        if (s.automatic) {
            line += QLatin1Char(' ') + LineMeshText::tr("No sweep makes it.");
        }
        if (s.finer > 0) {
            line += QLatin1Char(' ') +
                    LineMeshText::tr("Its mesh size was reduced: a wall is thin for it.");
        }
        lines.append(line);
    }
    appendMore(lines, report.tetrahedra.size(), max);
    appendLeftOut(lines, report.leftOut, max, drawing);
    if (!report.touching.empty()) {
        const auto shown = firstOf(report.touching, max);
        lines.append(
            LineMeshText::tr("Touching a solid without sharing nodes: entities %1. Join them with "
                             "Model > Connect to Solids.")
                .arg(ids({shown.begin(), shown.end()})));
        appendMore(lines, report.touching.size(), max);
    }
}

// REQ-027-19: why a Structured face was meshed Free.
QString fallbackText(mesher::SurfaceFallback reason)
{
    switch (reason) {
    case mesher::SurfaceFallback::Holes:
        return LineMeshText::tr("it has holes");
    case mesher::SurfaceFallback::TooFewCorners:
        return LineMeshText::tr("it has fewer than three corners");
    case mesher::SurfaceFallback::TooManyCorners:
        return LineMeshText::tr("it has more than four corners");
    case mesher::SurfaceFallback::UnequalSides:
        return LineMeshText::tr("its opposite sides cannot have the same divisions");
    case mesher::SurfaceFallback::Poles:
        return LineMeshText::tr("it has a pole");
    case mesher::SurfaceFallback::Inverted:
        return LineMeshText::tr("elements would be inverted");
    }
    return {};
}

// REQ-027-20: why a surface has no mesh.
QString failureText(mesher::SurfaceFailure reason)
{
    switch (reason) {
    case mesher::SurfaceFailure::Inverted:
        return LineMeshText::tr("elements would be inverted; change the mesh size");
    case mesher::SurfaceFailure::Degenerate:
        return LineMeshText::tr("its edges do not bound an area in its parameters");
    case mesher::SurfaceFailure::TooManyPoints:
        return LineMeshText::tr("too many elements: raise the mesh size");
    case mesher::SurfaceFailure::Empty:
        return LineMeshText::tr("it has no faces");
    }
    return {};
}

// REQ-027-20: an item without a mesh, the face that failed if one did.
QString surfaceLeftOutText(const mesher::SurfaceLeftOut& out, const geom::Drawing* drawing)
{
    if (out.face < 0) {
        return LineMeshText::tr("  %1 not meshed: %2.")
            .arg(named(out.id, drawing), failureText(out.reason));
    }
    return LineMeshText::tr("  %1 not meshed: its face %2 failed, %3.")
        .arg(named(out.id, drawing))
        .arg(out.face)
        .arg(failureText(out.reason));
}

// REQ-027-23 to 25: what the mesh does not tie, and where.
QString surfaceWarningText(const mesher::SurfaceWarning& w, const geom::Drawing* drawing)
{
    QString text;
    switch (w.kind) {
    case mesher::SurfaceWarning::Kind::BarCrossing:
        text = LineMeshText::tr("  %2 crosses %1, or lies on it only in part, at %3: not tied "
                                "there.");
        break;
    case mesher::SurfaceWarning::Kind::Crossing:
        text = LineMeshText::tr("  %1 and %2 cross away from their edges at %3: not tied there.");
        break;
    case mesher::SurfaceWarning::Kind::Overlap:
        text = LineMeshText::tr("  %1 and %2 share part of a face at %3: not tied there.");
        break;
    case mesher::SurfaceWarning::Kind::PartialSolid:
        text = LineMeshText::tr("  %1 touches %2 in only part of a face at %3: not tied there.");
        break;
    }
    return text.arg(named(w.first, drawing), named(w.second, drawing), point(w.point));
}

// REQ-027-26: the surfaces and the solids of kind Surface.
void appendSurfaces(QStringList& lines, const mesher::SurfaceReport& report, int max,
                    const geom::Drawing* drawing)
{
    if (report.meshed.empty() && report.leftOut.empty() && report.warnings.empty()) {
        return;
    }
    lines.append(LineMeshText::tr("Surfaces: %1 meshed, %2 not meshed.")
                     .arg(report.meshed.size())
                     .arg(report.leftOut.size()));
    const auto angle = [](double degrees) { return QString::number(degrees, 'f', 1); };
    const auto quality = [](double value) { return QString::number(value, 'g', 3); };
    if (!report.meshed.empty()) {
        const auto worst =
            std::ranges::min_element(report.meshed, {}, &mesher::SurfaceSummary::minAngle);
        lines.append(LineMeshText::tr("Least angle of them: %1°, in %2.")
                         .arg(angle(worst->minAngle), named(worst->id, drawing)));
    }
    for (const mesher::SurfaceSummary& s : firstOf(report.meshed, max)) {
        QString line =
            LineMeshText::tr("  %1: %2, %3, least angle %4°, worst scaled Jacobian %5.")
                .arg(named(s.id, drawing),
                     s.method == geom::RegionMethod::Free ? LineMeshText::tr("free")
                                                          : LineMeshText::tr("structured"),
                     typesText(s.elementsByType), angle(s.minAngle), quality(s.minQuality));
        if (s.sweptFaces > 0) {
            line +=
                QLatin1Char(' ') + LineMeshText::tr("%n face(s) on a swept solid, its mesh kept.",
                                                    nullptr, s.sweptFaces);
        }
        lines.append(line);
    }
    appendMore(lines, report.meshed.size(), max);
    for (const mesher::SurfaceFellBack& f : firstOf(report.fellBack, max)) {
        lines.append(LineMeshText::tr("  %1, face %2, meshed free: %3.")
                         .arg(named(f.id, drawing))
                         .arg(f.face)
                         .arg(fallbackText(f.reason)));
    }
    appendMore(lines, report.fellBack.size(), max);
    for (const mesher::SurfaceLeftOut& out : firstOf(report.leftOut, max)) {
        lines.append(surfaceLeftOutText(out, drawing));
    }
    appendMore(lines, report.leftOut.size(), max);
    if (!report.warnings.empty()) {
        lines.append(LineMeshText::tr("%n place(s) where surfaces are not tied:", nullptr,
                                      static_cast<int>(report.warnings.size())));
        for (const mesher::SurfaceWarning& w : firstOf(report.warnings, max)) {
            lines.append(surfaceWarningText(w, drawing));
        }
        appendMore(lines, report.warnings.size(), max);
    }
}

// REQ-026-15: the two of a conflict, where, and what to do.
QString conflictText(const mesher::SweepConflict& c, const geom::Drawing* drawing)
{
    QString text;
    switch (c.kind) {
    case mesher::SweepConflict::Kind::Overlap:
        text = LineMeshText::tr("  %1 and %2 overlap at %3: join them with UNION, or cut one with "
                                "the other with SUBTRACT.");
        break;
    case mesher::SweepConflict::Kind::PartialContact:
        text = LineMeshText::tr("  %1 and %2 touch in only part of a face at %3: cut the larger "
                                "one with SLICE along the contact, or join them with UNION.");
        break;
    case mesher::SweepConflict::Kind::Divisions:
        text = LineMeshText::tr("  %1 and %2 have different divisions on a common edge at %3: "
                                "give them the same number of layers or divisions, or set one "
                                "back to Auto.");
        break;
    case mesher::SweepConflict::Kind::Modes:
        text = LineMeshText::tr("  %1 and %2 have no sweeps that give the same mesh on their "
                                "common face at %3: change their sweep modes with MESHSOLID, cut "
                                "them with SLICE, or join them with UNION.");
        break;
    }
    return text.arg(named(c.first, drawing), named(c.second, drawing), point(c.at));
}

} // namespace

QStringList meshReportLines(const mesher::DrawingMeshReport& report, int maxRegions,
                            const geom::Drawing* drawing)
{
    QStringList lines;
    lines.append(
        LineMeshText::tr("Mesh: %1 nodes, %2 elements.").arg(report.nodes).arg(report.elements));
    if (const QString types = typesText(report.elementsByType); !types.isEmpty()) {
        lines.append(LineMeshText::tr("Elements: %1.").arg(types));
    }
    // REQ-028-17: the order of the elements, when quadratic; REQ-029-10, 11:
    // the family, with the centre nodes of Lagrange.
    if (report.order == geom::ElementOrder::Quadratic) {
        if (report.family == geom::ElementFamily::Lagrange) {
            lines.append(LineMeshText::tr("Element order: quadratic, Lagrange (%n mid-edge node(s) "
                                          "and %1 centre node(s) added).",
                                          nullptr, report.midNodes)
                             .arg(report.centreNodes));
        } else {
            lines.append(
                LineMeshText::tr("Element order: quadratic, Serendipity (%n mid-edge node(s) "
                                 "added).",
                                 nullptr, report.midNodes));
        }
        // REQ-029-07: the nodes placed on the curves and the faces, and the
        // curved edges sent back to the chord, with the items they lie on.
        if (report.onGeometry > 0) {
            lines.append(LineMeshText::tr("%n mid-edge node(s) on the geometry.", nullptr,
                                          report.onGeometry));
        }
        if (report.straightened > 0) {
            QStringList items;
            for (const geom::EntityId item : firstOf(report.straightItems, maxRegions)) {
                items.append(named(item, drawing));
            }
            if (const auto more = static_cast<int>(report.straightItems.size()) - maxRegions;
                more > 0) {
                items.append(LineMeshText::tr("%n more", nullptr, more));
            }
            lines.append(
                items.isEmpty()
                    ? LineMeshText::tr("%n curved edge(s) kept straight to keep the elements "
                                       "valid.",
                                       nullptr, report.straightened)
                    : LineMeshText::tr("%n curved edge(s) kept straight to keep the elements "
                                       "valid: %1.",
                                       nullptr, report.straightened)
                          .arg(items.join(QStringLiteral(", "))));
        }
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
    appendSweeps(lines, report.sweeps, maxRegions, drawing);
    appendSurfaces(lines, report.surfaces, maxRegions, drawing); // REQ-027-26
    return lines;
}

QStringList meshErrorLines(const mesher::DrawingMeshError& error, const geom::Drawing* drawing,
                           int maxItems)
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
        appendLeftOut(lines, error.sweepsLeftOut, maxItems, drawing); // REQ-026-04
        // REQ-027-20: the surfaces that could not be meshed.
        for (const mesher::SurfaceLeftOut& out : firstOf(error.surfacesLeftOut, maxItems)) {
            lines.append(surfaceLeftOutText(out, drawing));
        }
        appendMore(lines, error.surfacesLeftOut.size(), maxItems);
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
    case Kind::Sweeps: // REQ-026-15
        lines.append(LineMeshText::tr("Could not mesh the drawing: %n conflict(s) between solids "
                                      "or swept regions.",
                                      nullptr, static_cast<int>(error.sweepConflicts.size())));
        for (const mesher::SweepConflict& c : firstOf(error.sweepConflicts, maxItems)) {
            lines.append(conflictText(c, drawing));
        }
        appendMore(lines, error.sweepConflicts.size(), maxItems);
        break;
    }
    return lines;
}

} // namespace fem::app
