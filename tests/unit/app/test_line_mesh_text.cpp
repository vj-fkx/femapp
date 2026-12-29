#include "line_mesh_text.hpp"

#include <fem/geom/solid.hpp>
#include <fem/geom/surface.hpp>
#include <fem/geom/ucs.hpp>
#include <fem/mesher/drawing_mesher.hpp>

#include <catch2/catch_test_macros.hpp>

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

// Feature 009, T12 (REQ-009-11 to 14): the input and the words of the MESH
// command (source texts, without a translator).

namespace {

using fem::app::MeshSize;
using fem::geom::EntityId;
using fem::geom::Vec3;

std::string text(const QString& s)
{
    return s.toStdString();
}

} // namespace

TEST_CASE("the MESH command and its shortcut", "[app][mesh]")
{
    CHECK(fem::app::isMeshCommand(QStringLiteral("MESH")));
    CHECK(fem::app::isMeshCommand(QStringLiteral("mesh")));
    CHECK(fem::app::isMeshCommand(QStringLiteral(" Me ")));
    CHECK_FALSE(fem::app::isMeshCommand(QStringLiteral("M")));
    CHECK_FALSE(fem::app::isMeshCommand(QStringLiteral("MESHES")));
    CHECK(fem::app::completeMeshCommand(QStringLiteral("me")) == QStringLiteral("MESH"));
    CHECK(fem::app::completeMeshCommand(QStringLiteral("MES")) == QStringLiteral("MESH"));
    CHECK_FALSE(fem::app::completeMeshCommand(QStringLiteral("")).has_value());
    CHECK_FALSE(fem::app::completeMeshCommand(QStringLiteral("MO")).has_value());
}

TEST_CASE("the size typed at the MESH prompt", "[app][mesh]")
{
    CHECK(fem::app::parseMeshSize(QString()).kind == MeshSize::Kind::Default);
    CHECK(fem::app::parseMeshSize(QStringLiteral("  ")).kind == MeshSize::Kind::Default);
    const MeshSize half = fem::app::parseMeshSize(QStringLiteral("0.5"));
    CHECK(half.kind == MeshSize::Kind::Length);
    CHECK(half.length == 0.5);
    CHECK(fem::app::parseMeshSize(QStringLiteral("2")).length == 2.0);
    for (const char* invalid : {"abc", "-1", "0", "1,2", "@1,1", "0,5"}) {
        INFO(invalid);
        CHECK(fem::app::parseMeshSize(QString::fromUtf8(invalid)).kind == MeshSize::Kind::Invalid);
    }
}

TEST_CASE("the report of a mesh", "[app][mesh]")
{
    fem::mesher::LineMeshReport report;
    report.nodes = 5;
    report.elements = 4;
    report.mergedNodes = 2;
    for (int i = 0; i < 23; ++i) {
        report.splits.push_back({.kind = fem::mesher::SplitKind::Crossing,
                                 .position = Vec3(2.0, 2.5, 0.0),
                                 .entities = {EntityId{3}, EntityId{7}}});
    }
    report.splits.front().kind = fem::mesher::SplitKind::TJoint;
    const QStringList lines = fem::app::meshReportLines(report, 20);
    // Counts, details, 20 splits and the rest.
    REQUIRE(lines.size() == 2 + 20 + 1);
    CHECK(text(lines[0]) == "Mesh: 5 nodes, 4 elements.");
    CHECK(text(lines[1]).find("23 split") != std::string::npos);
    CHECK(text(lines[1]).find("2 node") != std::string::npos);
    CHECK(text(lines[1]).find("0 piece") != std::string::npos);
    CHECK(text(lines[2]) == "  T joint at (2, 2.5, 0): entities 3, 7");
    CHECK(text(lines[3]) == "  Crossing at (2, 2.5, 0): entities 3, 7");
    CHECK(text(lines.back()).find("3 more") != std::string::npos);
    // Without splits: only the counts.
    CHECK(fem::app::meshReportLines({.nodes = 2,
                                     .elements = 1,
                                     .splits = {},
                                     .mergedNodes = 0,
                                     .ignored = {},
                                     .closedCurvesRaised = {}})
              .size() == 2);
    // REQ-016-33: the closed curves raised to three elements, last.
    report.closedCurvesRaised = {EntityId{9}, EntityId{12}};
    const QStringList raised = fem::app::meshReportLines(report, 20);
    REQUIRE(raised.size() == lines.size() + 1);
    CHECK(text(raised.back()) == "Closed curves raised to three elements: entities 9, 12.");
}

TEST_CASE("why a drawing could not be meshed", "[app][mesh]")
{
    const QStringList none = fem::app::meshErrorLines(
        {.kind = fem::mesher::LineMeshError::Kind::NoLines, .overlaps = {}, .items = {}});
    REQUIRE(none.size() == 1);
    CHECK(text(none[0]) == "Could not mesh the drawing: the drawing has no lines.");

    fem::mesher::LineMeshError overlaps{
        .kind = fem::mesher::LineMeshError::Kind::Overlaps, .overlaps = {}, .items = {}};
    overlaps.overlaps.push_back({.first = EntityId{12},
                                 .second = EntityId{15},
                                 .from = Vec3(2, 0, 0),
                                 .to = Vec3(3, 0, 0)});
    const QStringList lines = fem::app::meshErrorLines(overlaps);
    REQUIRE(lines.size() == 2);
    CHECK(text(lines[0]).find("1 pair") != std::string::npos);
    CHECK(text(lines[1]) == "  Entities 12 and 15 overlap from (2, 0, 0) to (3, 0, 0).");
}

// Feature 026, T17 (REQ-026-04, 15, 16, 19): the solids and the swept regions
// in the report and in the errors of MESH.

namespace {

using fem::mesher::SweepConflict;
using fem::mesher::SweepLeftOut;
using fem::mesher::SweepSummary;

SweepSummary summary(EntityId id, int hexahedra, double quality)
{
    SweepSummary s{.id = id, .layers = 4, .minQuality = quality};
    s.elementsByType[static_cast<std::size_t>(fem::core::ElementType::Hex8)] = hexahedra;
    return s;
}

// A drawing with a box and a square region.
struct SolidAndRegion
{
    fem::geom::Drawing drawing;
    EntityId solid{};
    EntityId region{};

    SolidAndRegion()
    {
        namespace g = fem::geom;
        auto box = g::makeBox(g::WorkPlane{}, Vec3::Zero(), Vec3(1, 1, 1), 1e-9);
        REQUIRE(box.has_value());
        solid = add(*box);
        const auto side = [](const Vec3& a, const Vec3& b) {
            return g::RegionEdge{.shape = g::LineEntity{.start = a, .end = b}};
        };
        region = add(g::RegionEntity{
            .loops = {{side(Vec3(5, 0, 0), Vec3(6, 0, 0)), side(Vec3(6, 0, 0), Vec3(6, 1, 0)),
                       side(Vec3(6, 1, 0), Vec3(5, 1, 0)), side(Vec3(5, 1, 0), Vec3(5, 0, 0))}}});
    }

    [[nodiscard]] std::string solidName() const { return "Solid " + number(solid); }
    [[nodiscard]] std::string regionName() const { return "Region " + number(region); }

private:
    static std::string number(EntityId id)
    {
        return std::to_string(static_cast<std::uint64_t>(id));
    }

    EntityId add(fem::geom::EntityShape shape)
    {
        const EntityId id = drawing.nextId();
        fem::geom::DrawingEdit edit;
        edit.added.push_back({.id = id, .shape = std::move(shape)});
        drawing.apply(edit);
        return id;
    }
};

} // namespace

TEST_CASE("the report of the solids and swept regions", "[app][mesh][sweep]")
{
    const SolidAndRegion d;
    fem::mesher::DrawingMeshReport report;
    // Without solids nothing is added.
    const auto before = fem::app::meshReportLines(report, 20, &d.drawing).size();

    const SweepSummary first = summary(d.solid, 24, 0.98765);
    SweepSummary second = summary(d.region, 2, 0.5);
    second.kind = fem::geom::SweepKind::Revolution;
    second.layers = 12;
    second.elementsByType[static_cast<std::size_t>(fem::core::ElementType::Wedge6)] = 6;
    second.propagated = true;
    report.sweeps.meshed = {first, second};
    report.sweeps.leftOut = {{EntityId{99}, SweepLeftOut::NotSweepable}};
    report.sweeps.touching = {EntityId{7}, EntityId{8}};
    const QStringList lines = fem::app::meshReportLines(report, 20, &d.drawing).mid(before);
    REQUIRE(lines.size() == 6);
    CHECK(text(lines[0]) == "Solids and swept regions: 2 meshed, 1 not meshed.");
    CHECK(text(lines[1]) == "Worst scaled Jacobian of them: 0.5, in " + d.regionName() + ".");
    CHECK(text(lines[2]) ==
          "  " + d.solidName() + ": extrusion, 4 layer(s), 24 Hex8, worst scaled Jacobian 0.988.");
    CHECK(text(lines[3]).starts_with("  " + d.regionName() + ": revolution, 12 layer(s), "));
    CHECK(text(lines[3]).find("2 Hex8") != std::string::npos);
    CHECK(text(lines[3]).find("6 Wedge6") != std::string::npos);
    CHECK(text(lines[3]).ends_with("worst scaled Jacobian 0.5. Its mesh was set by a neighbour."));
    CHECK(text(lines[4]) ==
          "  Entity 99 not meshed: it is neither a straight extrusion nor a "
          "revolution; set its sweep mode to Auto to fill it with tetrahedra, or cut it "
          "with SLICE.");
    CHECK(text(lines[5]) ==
          "Touching a solid without sharing nodes: entities 7, 8. Join them with Model > "
          "Connect to Solids.");

    // Without the drawing the names are neutral.
    CHECK(text(fem::app::meshReportLines(report).at(before + 2)).starts_with("  Entity "));
}

TEST_CASE("REQ-037-02, 09, 13: the report of the solids of tetrahedra", "[app][mesh][tetra]")
{
    const SolidAndRegion d;
    fem::mesher::DrawingMeshReport report;
    const auto before = fem::app::meshReportLines(report, 20, &d.drawing).size();
    fem::mesher::TetraSummary asked{.id = d.solid, .minQuality = 0.31};
    asked.elementsByType[static_cast<std::size_t>(fem::core::ElementType::Tet4)] = 50;
    fem::mesher::TetraSummary automatic = asked;
    automatic.id = EntityId{99};
    automatic.automatic = true;
    automatic.finer = 1;
    automatic.minQuality = 0.25;
    automatic.elementsByType[static_cast<std::size_t>(fem::core::ElementType::Pyramid5)] = 4;
    report.sweeps.tetrahedra = {asked, automatic};
    const QStringList lines = fem::app::meshReportLines(report, 20, &d.drawing).mid(before);
    REQUIRE(lines.size() == 4);
    CHECK(text(lines[0]) == "Solids and swept regions: 2 meshed, 0 not meshed.");
    CHECK(text(lines[1]) == "Worst scaled Jacobian of them: 0.25, in Entity 99.");
    CHECK(text(lines[2]) ==
          "  " + d.solidName() + ": tetrahedra, 50 Tet4, worst scaled Jacobian 0.31.");
    CHECK(text(lines[3]).starts_with("  Entity 99: tetrahedra, "));
    CHECK(text(lines[3]).find("50 Tet4") != std::string::npos);
    CHECK(text(lines[3]).find("4 Pyramid5") != std::string::npos);
    CHECK(text(lines[3]).ends_with("worst scaled Jacobian 0.25. No sweep makes it. Its mesh size "
                                   "was reduced: a wall is thin for it."));
}

TEST_CASE("the report of many solids is summarized", "[app][mesh][sweep]")
{
    fem::mesher::DrawingMeshReport report;
    const auto before = fem::app::meshReportLines(report).size();
    for (std::uint64_t k = 1; k <= 1000; ++k) {
        report.sweeps.meshed.push_back(summary(EntityId{k}, 8, k == 700 ? 0.25 : 1.0));
        report.sweeps.leftOut.emplace_back(EntityId{5000 + k}, SweepLeftOut::Failed);
        report.sweeps.touching.push_back(EntityId{9000 + k});
    }
    const QStringList lines = fem::app::meshReportLines(report).mid(before);
    // Two of counts, 20 and the rest of the meshed and of the left out, and
    // those that touch with the rest.
    REQUIRE(lines.size() == 2 + 21 + 21 + 2);
    CHECK(text(lines[0]) == "Solids and swept regions: 1000 meshed, 1000 not meshed.");
    // The worst one, past the lines shown.
    CHECK(text(lines[1]) == "Worst scaled Jacobian of them: 0.25, in Entity 700.");
    CHECK(text(lines[22]) == "  ... and 980 more.");
    CHECK(text(lines[43]) == "  ... and 980 more.");
    CHECK(lines[44].count(QLatin1Char(',')) == 19);
    CHECK(text(lines[45]) == "  ... and 980 more.");
}

TEST_CASE("why solids cannot be meshed together", "[app][mesh][sweep]")
{
    const SolidAndRegion d;
    fem::mesher::DrawingMeshError error{.kind = fem::mesher::DrawingMeshError::Kind::Sweeps};
    using K = SweepConflict::Kind;
    for (const K kind : {K::Overlap, K::PartialContact, K::Divisions, K::Modes}) {
        error.sweepConflicts.push_back(
            {.kind = kind, .first = d.solid, .second = d.region, .at = Vec3(1.0, 0.5, 2.0)});
    }
    const QStringList lines = fem::app::meshErrorLines(error, &d.drawing);
    REQUIRE(lines.size() == 5);
    CHECK(text(lines[0]) ==
          "Could not mesh the drawing: 4 conflict(s) between solids or swept regions.");
    // Which two, where and what to do.
    for (int k = 1; k < 5; ++k) {
        INFO(text(lines[k]));
        CHECK(text(lines[k]).starts_with("  " + d.solidName() + " and " + d.regionName() + " "));
        CHECK(lines[k].contains(QStringLiteral(" at (1, 0.5, 2): ")));
    }
    CHECK(lines[1].contains(QStringLiteral("overlap")));
    CHECK(lines[1].contains(QStringLiteral("UNION")));
    CHECK(lines[2].contains(QStringLiteral("SLICE")));
    CHECK(lines[2].contains(QStringLiteral("UNION")));
    CHECK(lines[3].contains(QStringLiteral("same number of layers or divisions")));
    CHECK(lines[4].contains(QStringLiteral("MESHSOLID")));
    CHECK(lines[4].contains(QStringLiteral("SLICE")));

    // Many: the first 20.
    error.sweepConflicts.resize(1);
    error.sweepConflicts.resize(50);
    const QStringList many = fem::app::meshErrorLines(error);
    REQUIRE(many.size() == 1 + 20 + 1);
    CHECK(text(many.back()) == "  ... and 30 more.");
}

TEST_CASE("nothing to mesh tells why each solid was left out", "[app][mesh][sweep]")
{
    const SolidAndRegion d;
    fem::mesher::DrawingMeshError error{.kind = fem::mesher::DrawingMeshError::Kind::Nothing};
    error.sweepsLeftOut = {{d.solid, SweepLeftOut::ModeNotAvailable}};
    const QStringList lines = fem::app::meshErrorLines(error, &d.drawing);
    REQUIRE(lines.size() == 2);
    CHECK(text(lines[0]) == "Could not mesh the drawing: there is nothing to mesh.");
    CHECK(text(lines[1]) == "  " + d.solidName() +
                                " not meshed: it cannot be swept in the mode or direction chosen; "
                                "set them back to Auto, or cut it with SLICE.");
    error.sweepsLeftOut.assign(1000, {d.solid, SweepLeftOut::NotSweepable});
    CHECK(fem::app::meshErrorLines(error, &d.drawing).size() == 1 + 20 + 1);
}

namespace {

// Feature 027: a plate (EDGESURF of four lines) and a box of kind Surface.
struct SurfaceAndSolid
{
    fem::geom::Drawing drawing;
    EntityId surface{};
    EntityId solid{};

    SurfaceAndSolid()
    {
        namespace g = fem::geom;
        const auto line = [](const Vec3& a, const Vec3& b) {
            return g::EntityShape(g::LineEntity{.start = a, .end = b});
        };
        const std::vector<g::EntityShape> sides{
            line(Vec3(0, 0, 0), Vec3(4, 0, 0)), line(Vec3(4, 0, 0), Vec3(4, 3, 0)),
            line(Vec3(4, 3, 0), Vec3(0, 3, 0)), line(Vec3(0, 3, 0), Vec3(0, 0, 0))};
        auto plate = g::edgeSurface(sides, 1e-9);
        REQUIRE(plate.has_value());
        surface = add(*plate);
        auto box = g::makeBox(g::WorkPlane{}, Vec3(0, 0, 5), Vec3(1, 1, 1), 1e-9);
        REQUIRE(box.has_value());
        box->mesh.kind = g::SolidMeshKind::Surface;
        solid = add(*box);
    }

    [[nodiscard]] std::string surfaceName() const
    {
        return "Surface " + std::to_string(static_cast<std::uint64_t>(surface));
    }
    [[nodiscard]] std::string solidName() const
    {
        return "Solid " + std::to_string(static_cast<std::uint64_t>(solid));
    }

private:
    EntityId add(fem::geom::EntityShape shape)
    {
        const EntityId id = drawing.nextId();
        fem::geom::DrawingEdit edit;
        edit.added.push_back({.id = id, .shape = std::move(shape)});
        drawing.apply(edit);
        return id;
    }
};

fem::mesher::SurfaceSummary surfaceSummary(EntityId id, int tri, int quad, double angle)
{
    fem::mesher::SurfaceSummary s{.id = id, .minAngle = angle};
    s.elementsByType[static_cast<std::size_t>(fem::core::ElementType::Tri3)] = tri;
    s.elementsByType[static_cast<std::size_t>(fem::core::ElementType::Quad4)] = quad;
    return s;
}

} // namespace

TEST_CASE("REQ-027-26: the report of the surfaces", "[app][mesh][surface]")
{
    const SurfaceAndSolid d;
    namespace m = fem::mesher;
    m::DrawingMeshReport report;
    // Without surfaces nothing is added.
    const auto before = fem::app::meshReportLines(report, 20, &d.drawing).size();

    m::SurfaceSummary structured = surfaceSummary(d.solid, 0, 24, 90.0);
    structured.method = fem::geom::RegionMethod::Structured;
    structured.minQuality = 1.0;
    m::SurfaceSummary free = surfaceSummary(d.surface, 40, 0, 31.24);
    free.sweptFaces = 2;
    free.minQuality = 0.812;
    report.surfaces.meshed = {free, structured};
    report.surfaces.fellBack = {
        {.id = d.surface, .face = 0, .reason = m::SurfaceFallback::TooManyCorners}};
    report.surfaces.leftOut = {
        {.id = EntityId{99}, .face = 3, .reason = m::SurfaceFailure::Degenerate},
        {.id = EntityId{98}, .face = -1, .reason = m::SurfaceFailure::Empty}};
    using W = m::SurfaceWarning::Kind;
    for (const W kind : {W::BarCrossing, W::Crossing, W::Overlap, W::PartialSolid}) {
        report.surfaces.warnings.push_back(
            {.kind = kind, .first = d.surface, .second = d.solid, .point = Vec3(1, 0.5, 2)});
    }
    const QStringList lines = fem::app::meshReportLines(report, 20, &d.drawing).mid(before);
    REQUIRE(lines.size() == 12);
    CHECK(text(lines[0]) == "Surfaces: 2 meshed, 2 not meshed.");
    CHECK(text(lines[1]) == "Least angle of them: 31.2°, in " + d.surfaceName() + ".");
    CHECK(text(lines[2]) ==
          "  " + d.surfaceName() +
              ": free, 40 Tri3, least angle 31.2°, worst scaled Jacobian 0.812. 2 "
              "face(s) on a swept "
              "solid, its mesh kept.");
    CHECK(text(lines[3]) == "  " + d.solidName() +
                                ": structured, 24 Quad4, least angle 90.0°, worst "
                                "scaled Jacobian 1.");
    CHECK(text(lines[4]) ==
          "  " + d.surfaceName() + ", face 0, meshed free: it has more than four corners.");
    CHECK(text(lines[5]) == "  Entity 99 not meshed: its face 3 failed, its edges do not bound "
                            "an area in its parameters.");
    CHECK(text(lines[6]) == "  Entity 98 not meshed: it has no faces.");
    CHECK(text(lines[7]) == "4 place(s) where surfaces are not tied:");
    CHECK(text(lines[8]) == "  " + d.solidName() + " crosses " + d.surfaceName() +
                                ", or lies on it only in part, at (1, 0.5, 2): not tied there.");
    CHECK(text(lines[9]) == "  " + d.surfaceName() + " and " + d.solidName() +
                                " cross away from their edges at (1, 0.5, 2): not tied there.");
    CHECK(lines[10].contains(QStringLiteral("share part of a face")));
    CHECK(text(lines[11]) == "  " + d.surfaceName() + " touches " + d.solidName() +
                                 " in only part of a face at (1, 0.5, 2): not tied there.");
}

TEST_CASE("REQ-027-26: many surfaces are summarized", "[app][mesh][surface]")
{
    fem::mesher::DrawingMeshReport report;
    const auto before = fem::app::meshReportLines(report).size();
    for (std::uint64_t k = 1; k <= 100; ++k) {
        report.surfaces.meshed.push_back(surfaceSummary(EntityId{k}, 8, 0, k == 70 ? 12.0 : 30.0));
    }
    const QStringList lines = fem::app::meshReportLines(report).mid(before);
    REQUIRE(lines.size() == 2 + 21);
    CHECK(text(lines[1]) == "Least angle of them: 12.0°, in Entity 70.");
    CHECK(text(lines[22]) == "  ... and 80 more.");
}

TEST_CASE("REQ-027-20: nothing to mesh tells why each surface was left out", "[app][mesh][surface]")
{
    const SurfaceAndSolid d;
    fem::mesher::DrawingMeshError error{.kind = fem::mesher::DrawingMeshError::Kind::Nothing};
    error.surfacesLeftOut = {
        {.id = d.surface, .face = -1, .reason = fem::mesher::SurfaceFailure::TooManyPoints}};
    const QStringList lines = fem::app::meshErrorLines(error, &d.drawing);
    REQUIRE(lines.size() == 2);
    CHECK(text(lines[1]) ==
          "  " + d.surfaceName() + " not meshed: too many elements: raise the mesh size.");
}

TEST_CASE("REQ-027-28: surfaces left out of an assignment", "[app][mesh][surface]")
{
    CHECK(text(fem::app::surfacesIgnored(2)) == "2 surface(s) ignored: surfaces take only "
                                                "shells and what acts on shells.");
}

TEST_CASE("REQ-028-17: the report says when the elements are quadratic", "[app][mesh][quadratic]")
{
    fem::mesher::DrawingMeshReport report;
    report.nodes = 37;
    report.elements = 8;
    report.elementsByType[static_cast<std::size_t>(fem::core::ElementType::Quad8)] = 8;
    // Linear: nothing about the order.
    const QStringList linear = fem::app::meshReportLines(report);
    CHECK_FALSE(linear.join(QLatin1Char('\n')).contains(QStringLiteral("Element order")));

    report.order = fem::geom::ElementOrder::Quadratic;
    report.midNodes = 22;
    const QStringList quadratic = fem::app::meshReportLines(report);
    REQUIRE(quadratic.size() == linear.size() + 1);
    CHECK(text(quadratic[1]) == "Elements: 8 Quad8.");
    CHECK(text(quadratic[2]) ==
          "Element order: quadratic, Serendipity (22 mid-edge node(s) added).");
}
