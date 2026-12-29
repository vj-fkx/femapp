#include "check_issues.hpp"

#include <catch2/catch_test_macros.hpp>

#include <set>
#include <string>
#include <utility>
#include <vector>

// Feature 010, T22: REQ-010-21. The texts of the check and the elements
// and nodes a problem of the core names.

namespace {

using Ids = std::vector<fem::core::ExternalId>;

} // namespace

TEST_CASE("the elements and nodes a problem of the core names", "[app][check]")
{
    const auto one = fem::app::idsInMessage("The element 12 has zero length.");
    CHECK(one.elements == Ids{12});
    CHECK(one.nodes.empty());

    const auto list = fem::app::idsInMessage("Elements without an assignment: 3, 4, 7 and 2 more.");
    CHECK(list.elements == Ids{3, 4, 7});

    const auto both = fem::app::idsInMessage(
        "Assignment 2: the element 40 is not a beam; node 9 has no rotation.");
    CHECK(both.elements == Ids{40});
    CHECK(both.nodes == Ids{9});

    // Other numbers are not ids: an item number, a count, a type.
    const auto none = fem::app::idsInMessage("Assignment 2: no material named \"S355\".");
    CHECK(none.elements.empty());
    CHECK(none.nodes.empty());
    const auto typed = fem::app::idsInMessage("The element 5 is a Tri3, not a 2-node line.");
    CHECK(typed.elements == Ids{5});
}

// REQ-011-18: the instability messages of the core name the node and the
// elements involved; a count, an iteration and a dof are not ids.
TEST_CASE("the elements and nodes an instability message names", "[app][check]")
{
    const auto mechanism = fem::app::idsInMessage(
        "The structure is a mechanism: the node 12 in v can move without resistance, with "
        "the elements 3, 4, 7 and 2 more (a support may be missing).");
    CHECK(mechanism.nodes == Ids{12});
    CHECK(mechanism.elements == Ids{3, 4, 7});

    const auto diagonal = fem::app::idsInMessage(
        "The structure is unstable: no bar gives stiffness to\n"
        "- the node 3 in w (elements 2, 5)\n"
        "- the node 8 in rz (element 6)\n"
        "(A rotation without stiffness: restrain it, or keep one beam at the node connected.)");
    CHECK(diagonal.nodes == Ids{3, 8});
    CHECK(diagonal.elements == Ids{2, 5, 6});

    const auto secondOrder = fem::app::idsInMessage(
        "The structure is unstable under these loads: the second-order stiffness lost its "
        "stability at iteration 4: the node 7 in u moves the most, and the elements 2, 3 "
        "drive it.");
    CHECK(secondOrder.nodes == Ids{7});
    CHECK(secondOrder.elements == Ids{2, 3});

    const auto inside = fem::app::idsInMessage(
        "The structure is unstable under these loads: the second-order stiffness lost its "
        "stability at iteration 2 (inside the element 5, buckling in its local y direction).");
    CHECK(inside.nodes.empty());
    CHECK(inside.elements == Ids{5});
}

TEST_CASE("the text of each problem of the build", "[app][check]")
{
    using K = fem::setup::IssueKind;
    for (const K kind :
         {K::NoMesh, K::MeshOutOfDate, K::MissingEntity, K::EntityNotMeshed, K::MissingGroup,
          K::StaleSelection, K::MissingElement, K::MissingNode, K::UnknownMaterial,
          K::UnknownSection, K::UnknownLoad, K::SettlementNotHeld, K::TrussBuckling}) {
        const fem::setup::BuildIssue issue{
            .severity = fem::setup::Severity::Error, .kind = kind, .item = {}, .detail = "X1"};
        CHECK_FALSE(fem::app::issueText(issue).isEmpty());
    }
    const fem::setup::BuildIssue missing{.severity = fem::setup::Severity::Error,
                                         .kind = K::UnknownMaterial,
                                         .item = {},
                                         .detail = "S355"};
    CHECK(fem::app::issueText(missing).contains(QStringLiteral("S355")));
    // A problem of the core: its own text.
    const fem::setup::BuildIssue core{.severity = fem::setup::Severity::Error,
                                      .kind = K::Core,
                                      .item = {},
                                      .detail = "The element 3 has zero length."};
    CHECK(fem::app::issueText(core) == QStringLiteral("The element 3 has zero length."));
}

// Feature 026, T17 (REQ-026-04, 23 to 25): the problems of the solids.
TEST_CASE("the texts of the problems of the solids", "[app][check][sweep]")
{
    using K = fem::setup::IssueKind;
    const auto text = [](K kind, std::string detail) {
        return fem::app::issueText({.severity = fem::setup::Severity::Error,
                                    .kind = kind,
                                    .item = {},
                                    .detail = std::move(detail)})
            .toStdString();
    };
    CHECK(text(K::SolidNotMeshed, "12") == "The solid or swept region 12 has no mesh.");
    // 5: AxisCrosses.
    CHECK(text(K::SolidNotMeshed, "12:5") ==
          "The solid or swept region 12 has no mesh: the axis of its sweep crosses it.");
    // A number this version does not know: without the reason.
    CHECK(text(K::SolidNotMeshed, "12:77") == "The solid or swept region 12 has no mesh.");
    CHECK(text(K::UnknownSolidFace, "12") ==
          "A face of the solid or swept region 12 was lost when it was edited: pick the faces "
          "again.");
    CHECK(text(K::UnknownSolidFace, "12:9") ==
          "The solid or swept region 12 has no face 9: pick the faces again.");
    CHECK(text(K::IgnoredBySweep, "3") ==
          "The region 3 is swept: its 2D assignments have no effect.");
    // REQ-027-28, REQ-035-13: the surfaces without shells, out of the analysis.
    CHECK(text(K::SolidNotMeshed, "12:surface") ==
          "The solid 12 has no 3D mesh: its mesh type is Surface; set it to Sweep, or assign "
          "shells to it (Model > Assign Shells).");
    CHECK(
        text(K::IgnoredSurfaces, "40") ==
        "40 elements of surfaces have no shell and take no part in the analysis: assign shells to "
        "them (Model > Assign Shells).");
    CHECK(text(K::SurfaceTarget, "7") ==
          "The surface 7 has no shell, or this acts only on other elements: it is left out. Assign "
          "shells with Model > Assign Shells.");
    // REQ-035-04 to 06.
    CHECK(text(K::UnknownSurfaceEdge, "7") ==
          "An edge of the surface 7 was lost when it was edited: pick the edges again.");
    CHECK(text(K::UnknownSurfaceEdge, "7:3") ==
          "The surface 7 has no edge 3: pick the edges again.");
    CHECK(text(K::NoShell, "7").find("the entity 7.") != std::string::npos);
    CHECK(text(K::NoShell, "element:12").find("the element 12.") != std::string::npos);
    CHECK(text(K::NoShell, "7/0/2").find("the edge 2 of the loop 0 of the region 7") !=
          std::string::npos);
    CHECK(text(K::ShellEdgeTraction, "7:3").find("the edge 3 of the surface 7: use a shell") !=
          std::string::npos);
    CHECK(text(K::ShellEdgeSpringAxes, "7:3") ==
          "A spring on an edge of shells takes only global axes: the edge 3 of the surface 7.");
}

TEST_CASE("each reason a solid is left out has its text", "[app][check][sweep]")
{
    using R = fem::mesher::SweepLeftOut;
    std::set<QString> texts;
    for (const R reason :
         {R::NotSweepable, R::ModeNotAvailable, R::ZeroSize, R::DirectionInPlane, R::AxisOutOfPlane,
          R::AxisCrosses, R::Failed, R::SectionFailed, R::Inverted, R::SurfaceOnly, R::SkinFailed,
          R::SkinCrosses, R::TetrahedraFailed}) {
        texts.insert(fem::app::sweepLeftOutText(reason));
    }
    CHECK(texts.size() == 13);
    CHECK_FALSE(texts.contains(QString()));
    // REQ-026-04: the hint to cut it; REQ-037-02: or to fill it.
    CHECK(fem::app::sweepLeftOutText(R::NotSweepable).contains(QStringLiteral("SLICE")));
    CHECK(fem::app::sweepLeftOutText(R::NotSweepable).contains(QStringLiteral("tetrahedra")));
}
