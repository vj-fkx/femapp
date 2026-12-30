#include "check_issues.hpp"

#include "engine_text.hpp"
#include "plane_text.hpp"
#include "solid_text.hpp"

#include <QCoreApplication>

#include <algorithm>
#include <cctype>
#include <string>

namespace fem::app {

namespace {

struct CheckText
{
    Q_DECLARE_TR_FUNCTIONS(CheckIssues)
};

// The words of a message, without the punctuation around them.
std::vector<std::string> wordsOf(std::string_view message)
{
    std::vector<std::string> words;
    std::string word;
    const auto flush = [&] {
        if (!word.empty()) {
            words.push_back(word);
            word.clear();
        }
    };
    for (const char c : message) {
        if (std::isalnum(static_cast<unsigned char>(c)) != 0 || c == '-') {
            word += static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
        } else {
            flush();
        }
    }
    flush();
    return words;
}

bool isNumber(const std::string& word)
{
    const auto digits = word.front() == '-' ? word.substr(1) : word;
    return !digits.empty() && std::ranges::all_of(digits, [](char c) {
        return std::isdigit(static_cast<unsigned char>(c)) != 0;
    });
}

// REQ-026-24: detail "<id>" or "<id>:<mesher::SweepLeftOut as a number>".
QString solidNotMeshedText(const QString& detail)
{
    const QString id = detail.section(QLatin1Char(':'), 0, 0);
    if (detail.section(QLatin1Char(':'), 1) == QLatin1String("surface")) {
        // REQ-027-28: a solid meshed as a surface.
        // REQ-035-13: or with a shell.
        return CheckText::tr("The solid %1 has no 3D mesh: its mesh type is Surface; set it to "
                             "Sweep, or assign shells to it (Model > Assign Shells).")
            .arg(id);
    }
    bool ok = false;
    const int reason = detail.section(QLatin1Char(':'), 1).toInt(&ok);
    if (ok && reason >= 0 && reason <= static_cast<int>(mesher::SweepLeftOut::TetrahedraFailed)) {
        return CheckText::tr("The solid or swept region %1 has no mesh: %2.")
            .arg(id, sweepLeftOutText(static_cast<mesher::SweepLeftOut>(reason)));
    }
    return CheckText::tr("The solid or swept region %1 has no mesh.").arg(id);
}

// REQ-026-23: detail "<id>" (a face lost in an edit) or "<id>:<face>".
QString unknownSolidFaceText(const QString& detail)
{
    const QString id = detail.section(QLatin1Char(':'), 0, 0);
    const QString face = detail.section(QLatin1Char(':'), 1);
    if (face.isEmpty()) {
        return CheckText::tr("A face of the solid or swept region %1 was lost when it was edited: "
                             "pick the faces again.")
            .arg(id);
    }
    return CheckText::tr("The solid or swept region %1 has no face %2: pick the faces again.")
        .arg(id, face);
}

// REQ-035-04, 05: an edge or an element as the build names it:
// "<region>/<loop>/<edge>", "<surface>:<edge>", "element:<id>" or "<id>" of
// an entity.
QString shellPlaceText(const QString& detail)
{
    const QStringList region = detail.split(QLatin1Char('/'));
    if (region.size() == 3) {
        return CheckText::tr("the edge %1 of the loop %2 of the region %3")
            .arg(region[2], region[1], region[0]);
    }
    const QString first = detail.section(QLatin1Char(':'), 0, 0);
    const QString second = detail.section(QLatin1Char(':'), 1);
    if (first == QLatin1String("element")) {
        return CheckText::tr("the element %1").arg(second);
    }
    return second.isEmpty() ? CheckText::tr("the entity %1").arg(first)
                            : CheckText::tr("the edge %1 of the surface %2").arg(second, first);
}

// REQ-035-06: detail "<id>" (an edge lost in an edit) or "<id>:<edge>".
QString unknownSurfaceEdgeText(const QString& detail)
{
    const QString id = detail.section(QLatin1Char(':'), 0, 0);
    const QString edge = detail.section(QLatin1Char(':'), 1);
    if (edge.isEmpty()) {
        return CheckText::tr("An edge of the surface %1 was lost when it was edited: pick the "
                             "edges again.")
            .arg(id);
    }
    return CheckText::tr("The surface %1 has no edge %2: pick the edges again.").arg(id, edge);
}

} // namespace

QString sweepLeftOutText(mesher::SweepLeftOut reason)
{
    switch (reason) {
    case mesher::SweepLeftOut::NotSweepable:
        // REQ-037-02: only told when a sweep was asked for.
        return CheckText::tr("it is neither a straight extrusion nor a revolution; set its sweep "
                             "mode to Auto to fill it with tetrahedra, or cut it with SLICE");
    case mesher::SweepLeftOut::ModeNotAvailable:
        return CheckText::tr("it cannot be swept in the mode or direction chosen; set them "
                             "back to Auto, or cut it with SLICE");
    case mesher::SweepLeftOut::ZeroSize:
        return CheckText::tr("its sweep has no height or no angle");
    case mesher::SweepLeftOut::DirectionInPlane:
        return CheckText::tr("its sweep direction is in its own plane");
    case mesher::SweepLeftOut::AxisOutOfPlane:
        return CheckText::tr("the axis of its sweep is not in its plane");
    case mesher::SweepLeftOut::AxisCrosses:
        return CheckText::tr("the axis of its sweep crosses it");
    case mesher::SweepLeftOut::Failed:
        return CheckText::tr("its geometry could not be read; cut it with SLICE into simpler "
                             "parts");
    case mesher::SweepLeftOut::SectionFailed:
        return CheckText::tr("its start face could not be meshed; change the mesh size");
    case mesher::SweepLeftOut::Inverted:
        return CheckText::tr("elements would be inverted; change the mesh size, or cut it "
                             "with SLICE");
    case mesher::SweepLeftOut::SurfaceOnly: // REQ-027-28
        return CheckText::tr("its mesh type is Surface, which gives only the elements of its "
                             "faces; set it to Sweep for 3D elements");
    case mesher::SweepLeftOut::SkinFailed: // REQ-037-09
        return CheckText::tr("one of its faces could not be meshed; change the mesh size");
    case mesher::SweepLeftOut::SkinCrosses:
        return CheckText::tr("the mesh of its faces crosses itself, at a wall too thin for the "
                             "mesh size; use a smaller size");
    case mesher::SweepLeftOut::TetrahedraFailed:
        return CheckText::tr("it could not be filled with tetrahedra; change the mesh size, or "
                             "cut it with SLICE");
    }
    return {};
}

QString issueText(const setup::BuildIssue& issue)
{
    QString detail = QString::fromStdString(issue.detail);
    using K = setup::IssueKind;
    switch (issue.kind) {
    case K::NoMesh:
        return CheckText::tr("There is no mesh: run MESH or import one.");
    case K::MeshOutOfDate:
        return CheckText::tr("The drawing changed after MESH: mesh it again.");
    case K::MissingEntity:
        return CheckText::tr("The entity %1 is not in the drawing.").arg(detail);
    case K::EntityNotMeshed:
        return CheckText::tr("The entity %1 has nothing in the mesh.").arg(detail);
    case K::MissingGroup:
        return CheckText::tr("The group \"%1\" is not in the mesh.").arg(detail);
    case K::StaleSelection:
        return CheckText::tr("The elements or nodes were picked on another mesh: pick them again.");
    case K::MissingElement:
        return CheckText::tr("The element %1 is not in the mesh.").arg(detail);
    case K::MissingNode:
        return CheckText::tr("The node %1 is not in the mesh.").arg(detail);
    case K::UnknownMaterial:
        return CheckText::tr("The material \"%1\" is not in the model.").arg(detail);
    case K::UnknownSection:
        return CheckText::tr("The section \"%1\" is not in the model.").arg(detail);
    case K::UnknownLoad:
        return CheckText::tr("No load case or combination is active.");
    case K::SettlementNotHeld:
        return CheckText::tr("A settlement on a dof that no support holds (%1).").arg(detail);
    case K::TrussBuckling:
        return CheckText::tr("Truss bars do not buckle between their nodes in the second order "
                             "or the buckling analysis: model them as beams for that.");
    case K::UnknownEdge:
        return unknownEdgeText(detail); // REQ-024-10
    case K::Core:
        return engineText(issue.detail);
    case K::UnmatchedFaces: {
        // REQ-025-10: "<count>:<group>".
        const auto colon = detail.indexOf(QLatin1Char(':'));
        if (colon > 0) {
            bool ok = false;
            const int count = detail.left(colon).toInt(&ok);
            if (ok) {
                return unmatchedFacesText(
                    QStringLiteral("\"%1\" (%2)").arg(detail.mid(colon + 1), meshFacesText(count)));
            }
        }
        return unmatchedFacesText(QStringLiteral("\"%1\"").arg(detail));
    }
    case K::StaleFaces:
        return staleFacesText(); // REQ-025-14
    case K::SolidNotMeshed:
        return solidNotMeshedText(detail);
    case K::UnknownSolidFace:
        return unknownSolidFaceText(detail);
    case K::IgnoredBySweep: // REQ-026-25
        return CheckText::tr("The region %1 is swept: its 2D assignments have no effect.")
            .arg(detail);
    case K::IgnoredSurfaces: // REQ-027-28, REQ-035-13
        return CheckText::tr("%1 elements of surfaces have no shell and take no part in the "
                             "analysis: assign shells to them (Model > Assign Shells).")
            .arg(detail);
    case K::SurfaceTarget: // REQ-027-28, REQ-035-13
        return CheckText::tr("The surface %1 has no shell, or this acts only on other elements: "
                             "it is left out. Assign shells with Model > Assign Shells.")
            .arg(detail);
    case K::UnknownSurfaceEdge: // REQ-035-06
        return unknownSurfaceEdgeText(detail);
    case K::NoShell: // REQ-035-04
        return CheckText::tr("A load of shells acts where there is no shell: %1. Assign shells "
                             "there (Model > Assign Shells).")
            .arg(shellPlaceText(detail));
    case K::ShellEdgeTraction: // REQ-035-04
        return CheckText::tr("An edge pressure or traction acts only on 2D elements, and there "
                             "are shells at %1: use a shell edge load.")
            .arg(shellPlaceText(detail));
    case K::ShellEdgeSpringAxes: // REQ-035-05
        return CheckText::tr("A spring on an edge of shells takes only global axes: %1.")
            .arg(shellPlaceText(detail));
    }
    return detail;
}

NamedIds idsInMessage(std::string_view message)
{
    NamedIds ids;
    const std::vector<std::string> words = wordsOf(message);
    // The ids follow "element(s)" or "node(s)", maybe after "without an
    // assignment", and run until another word; "and N more" is a count.
    std::vector<core::ExternalId>* into = nullptr;
    for (std::size_t i = 0; i < words.size(); ++i) {
        const std::string& w = words[i];
        if (w == "element" || w == "elements") {
            into = &ids.elements;
        } else if (w == "node" || w == "nodes") {
            into = &ids.nodes;
        } else if (isNumber(w)) {
            const bool count = i + 1 < words.size() && words[i + 1] == "more";
            if (into != nullptr && !count) {
                into->push_back(std::stoll(w));
            }
        } else if (w != "without" && w != "an" && w != "assignment" && w != "and") {
            into = nullptr;
        }
    }
    for (auto* list : {&ids.elements, &ids.nodes}) {
        std::ranges::sort(*list);
        const auto [first, last] = std::ranges::unique(*list);
        list->erase(first, last);
    }
    return ids;
}

} // namespace fem::app
