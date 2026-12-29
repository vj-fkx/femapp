// T13 (REQ-025-27) and T18 (REQ-026-28): the texts of 3D elasticity and of the
// swept mesh have their pt_BR translation; T13 of 028 (REQ-028-25): of the
// quadratic elements; T12 of 029 (REQ-029-18): of the quadratic family and
// of the nodes on the geometry.

#include <QFile>
#include <QString>

#include <catch2/catch_test_macros.hpp>

#include <utility>
#include <vector>

namespace {
using Expected = std::vector<std::pair<const char*, std::vector<const char*>>>;

void checkTranslated(const Expected& expected)
{
    QFile file(QStringLiteral(FEMAPP_SOURCE_DIR "/src/app/i18n/femapp_pt_BR.ts"));
    REQUIRE(file.open(QIODevice::ReadOnly));
    const QString ts = QString::fromUtf8(file.readAll());
    const auto body = [&](const QString& context) {
        const qsizetype start =
            ts.indexOf(QStringLiteral("<name>") + context + QStringLiteral("</name>"));
        REQUIRE(start >= 0);
        return ts.mid(start, ts.indexOf(QStringLiteral("</context>"), start) - start);
    };
    for (const auto& [context, sources] : expected) {
        INFO(context);
        const QString text = body(QString::fromUtf8(context));
        CHECK_FALSE(text.contains(QStringLiteral("<translation></translation>")));
        CHECK_FALSE(text.contains(QStringLiteral("type=\"unfinished\"")));
        for (const char* source : sources) {
            INFO(source);
            CHECK(text.contains(QStringLiteral("<source>") + QString::fromUtf8(source) +
                                QStringLiteral("</source>")));
        }
    }
}
} // namespace

TEST_CASE("the texts of 3D elasticity are translated", "[solid][solid_ui][i18n]")
{
    checkTranslated({
        {"fem::app::SolidText",
         {"Incompatible modes", "Normal and tangent", "Iterative", "Solids", "Face spring",
          "Face pressure", "Face traction", "Solid initial strain", "%n mesh face(s)",
          "The faces were picked on another mesh: pick them again."}},
        {"fem::app::FieldText", {"Hex8 formulation", "kn", "kt"}},
        {"fem::app::MainWindow",
         {"Assign Sol&amp;ids...", "Pick Mesh &amp;Faces", "E&amp;xtend Face Pick by Angle",
          "&amp;Face Spring...", "&amp;Face Pressure...", "Face Tr&amp;action...",
          "S&amp;olid Initial Strain..."}},
        {"fem::app::AnalysisSettingsDialog",
         {"&amp;Solver:", "Solver t&amp;olerance (iterative):",
          "Maximum solver ite&amp;rations (iterative):"}},
        {"AnalysisText",
         {"solution: iteration %1, residual %2", "Solver: iterative, %1 iterations, residual %2",
          "Solver: direct", "Degrees of freedom: %1"}},
        {"fem::app::ResultDisplay", {"τyz", "γzx", "%1 at the corners: %2%3"}},
        {"fem::app::ResultDisplayBar",
         {"Cut", "Flip", "UCS X", "Remove the other side of the cut plane"}},
        {"fem::app::ResultsPanel", {"Solid stresses"}},
    });
}

TEST_CASE("the texts of the swept mesh are translated", "[sweep_ui][i18n]")
{
    // A long source, apart so that its two literals are not taken for a
    // missing comma in the list.
    constexpr const char* kLostFaces =
        "Assigned faces or edges of %n solid(s) or surface(s) no longer exist: assign them "
        "again: %1";
    checkTranslated({
        {"fem::app::DraftingController",
         {"Select solids", "Grading (G)", "sWeep (W)", "Choose the sweep &lt;exit&gt;",
          "Mesh options of %n solid(s) set.", "Sweep of %n region(s) set.", kLostFaces}},
        {"fem::app::MainWindow",
         {"Solid &amp;Mesh Options", "Region S&amp;weep",
          "There are no solids, surfaces nor 3D elements to pick faces of."}},
        {"fem::app::FieldText", {"Layers", "Layer grading", "Sweep mode", "Sweep angle"}},
        {"fem::app::LineMeshText",
         {"Solids and swept regions: %1 meshed, %2 not meshed.", "  %1 not meshed: %2.",
          "%n solid(s) ignored: this is not assigned to solids."}},
        {"fem::app::ModelTree",
         {"A face or an edge of its targets is not in its solid or surface any more."}},
        {"fem::app::QualityText", {"Meshing solids %1 of %2…"}},
        {"fem::app::SolidText", {"%n face(s)"}},
        {"CheckIssues",
         {"The solid or swept region %1 has no mesh.",
          "it is neither a straight extrusion nor a revolution; set its sweep mode to Auto to fill "
          "it with tetrahedra, or cut it with SLICE"}},
    });
}

TEST_CASE("REQ-037-13: the texts of the tetrahedra are translated", "[tetra][i18n]")
{
    // Long sources, apart so that their two literals are not taken for a
    // missing comma in the list.
    constexpr const char* kCrosses =
        "the mesh of its faces crosses itself, at a wall too thin for the mesh size; use a "
        "smaller size";
    constexpr const char* kFailed =
        "it could not be filled with tetrahedra; change the mesh size, or cut it with SLICE";
    checkTranslated({
        {"fem::app::DraftingController", {"Tetrahedra (T)"}},
        {"fem::app::FieldText", {"Tetrahedra"}},
        {"fem::app::LineMeshText",
         {"  %1: tetrahedra, %2, worst scaled Jacobian %3.", "No sweep makes it.",
          "Its mesh size was reduced: a wall is thin for it."}},
        {"fem::app::QualityText", {"Filling solids with tetrahedra %1 of %2…"}},
        {"CheckIssues",
         {"one of its faces could not be meshed; change the mesh size", kCrosses, kFailed}},
    });
}

TEST_CASE("REQ-027-32: the texts of the surfaces are translated", "[surface][i18n]")
{
    // A long source, apart so that its two literals are not taken for a
    // missing comma in the list.
    constexpr const char* kSolidSurface =
        "The solid %1 has no 3D mesh: its mesh type is Surface; set it to Sweep, or assign shells "
        "to it (Model &gt; Assign Shells).";
    constexpr const char* kElementsIgnored =
        "%1 elements of surfaces have no shell and take no part in the analysis: assign shells to "
        "them (Model &gt; Assign Shells).";
    constexpr const char* kSurfaceTarget =
        "The surface %1 has no shell, or this acts only on other elements: it is left out. Assign "
        "shells with Model &gt; Assign Shells.";
    constexpr const char* kSurfacesIgnored =
        "%n surface(s) ignored: surfaces take only shells and what acts on "
        "shells.";
    checkTranslated({
        {"fem::app::MainWindow",
         {"Sur&amp;faces", "&amp;Planar Surface", "&amp;Edge Surface", "E&amp;xtract Faces",
          "Sur&amp;face Mesh Options",
          "Make a planar surface from two corners or from regions (PLANESURF)",
          "Make a surface between four curves that meet end to end (EDGESURF)",
          "Copy faces of solids as surfaces (EXTRACTFACES)",
          "Set the size, the element and the method of the mesh of surfaces (MESHSURFACE)"}},
        {"fem::app::DraftingController",
         {"Specify the first corner",
          "Specify the other corner",
          "Choose what to make (Enter keeps it)",
          "Select curve 1 of the surface edges",
          "Select curve 2 of the surface edges",
          "Select curve 3 of the surface edges",
          "Select curve 4 of the surface edges",
          "Select faces of solids",
          "Select surfaces",
          "Choose an option &lt;exit&gt;",
          "Choose the mesh type (Enter keeps it)",
          "%n surface(s) created.",
          "%n surface(s) left out.",
          "%n object(s) that are not surfaces left out.",
          "Mesh options of %n surface(s) set.",
          "Requires four curves.",
          "The curves do not meet end to end: the end at %1, %2, %3 meets no other.",
          "A curve has no length, or two curves are the same.",
          "The surface could not be made.",
          "%n face(s) extracted.",
          "Mode (MO)",
          "Solid (SO)",
          "Surface (SU)",
          "mesh Type (T)",
          "Sweep (SW)",
          "Surface mesh (SU)"}},
        {"fem::app::FieldText", {"Surface", "Mesh type", "Area", "Faces", "Centroid"}},
        {"fem::app::CadText", {"%n surface(s)", "surface"}},
        {"fem::app::LineMeshText",
         {kSurfacesIgnored,
          "Surface %1",
          "it has holes",
          "it has fewer than three corners",
          "it has more than four corners",
          "its opposite sides cannot have the same divisions",
          "it has a pole",
          "elements would be inverted",
          "elements would be inverted; change the mesh size",
          "its edges do not bound an area in its parameters",
          "it has no faces",
          "  %1 not meshed: its face %2 failed, %3.",
          "  %2 crosses %1, or lies on it only in part, at %3: not tied there.",
          "  %1 and %2 cross away from their edges at %3: not tied there.",
          "  %1 and %2 share part of a face at %3: not tied there.",
          "  %1 touches %2 in only part of a face at %3: not tied there.",
          "Surfaces: %1 meshed, %2 not meshed.",
          "Least angle of them: %1°, in %2.",
          "  %1: %2, %3, least angle %4°, worst scaled Jacobian %5.",
          "free",
          "structured",
          "%n face(s) on a swept solid, its mesh kept.",
          "  %1, face %2, meshed free: %3.",
          "%n place(s) where surfaces are not tied:"}},
        {"fem::app::QualityText", {"Meshing surface faces %1 of %2…"}},
        {"CheckIssues",
         {kSolidSurface, kElementsIgnored, kSurfaceTarget,
          "its mesh type is Surface, which gives only the elements of its faces; set it to Sweep "
          "for 3D elements"}},
    });
}

TEST_CASE("REQ-028-25: the texts of the quadratic elements are translated", "[quadratic][i18n]")
{
    // Long sources, apart so that their two literals are not taken for a
    // missing comma in the lists.
    constexpr const char* kReduced3d =
        "Reduced applies to Hex20, Hex27, Wedge15 and Wedge18; the other 3D elements are "
        "integrated in full.";
    constexpr const char* kSetOrder =
        "Set the order of the elements made by MESH: linear, or quadratic with mid-edge nodes "
        "(MESHORDER)";
    checkTranslated({
        {"fem::app::PlaneText",
         {"Full", "Reduced (may show spurious modes)", kReduced3d,
          "Reduced applies to Quad8 and Quad9; the other 2D elements are integrated in full.",
          "reduced integration"}},
        {"fem::app::FieldText", {"Integration", "Note"}},
        {"fem::app::MainWindow",
         {"Mesh &amp;Order", "&amp;Linear", "&amp;Quadratic", kSetOrder,
          "Mesh with linear elements (MESHORDER)",
          "Mesh with quadratic elements, with a node in the middle of each edge (MESHORDER)"}},
        {"fem::app::LineMeshText",
         {"Element order: quadratic, Serendipity (%n mid-edge node(s) added)."}},
        {"fem::app::ResultsModel", {"centroid", "node %1", "Point"}},
        {"fem::app::ResultDisplay", {"node %1: %2%3", "Centroid: %1%2", "%1 at the nodes: %2%3"}},
        {"fem::app::DraftingController",
         {"Choose the element order (Enter keeps it)", "Element order: linear.",
          "Element order: quadratic.", "Linear (L)", "Quadratic (Q)"}},
        {"fem::app::QualityText", {"Adding mid-edge nodes…"}},
    });
}

TEST_CASE("REQ-029-18: the texts of the quadratic family and the curved edges are translated",
          "[quadratic][i18n]")
{
    // Long sources, apart so that their two literals are not taken for a
    // missing comma in the lists.
    constexpr const char* kSerendipityTip =
        "Quadratic elements with nodes on the edges only: Quad8, Hex20, Wedge15, Pyramid13 "
        "(MESHORDER)";
    constexpr const char* kLagrangeTip =
        "Quadratic elements with nodes also at the centres of the quadrilaterals, of the "
        "quadrilateral faces and of the hexahedra: Quad9, Hex27, Wedge18, Pyramid14 (MESHORDER)";
    constexpr const char* kLagrangeOrder =
        "Element order: quadratic, Lagrange (%n mid-edge node(s) and %1 centre node(s) added).";
    constexpr const char* kStraight =
        "%n curved edge(s) kept straight to keep the elements valid: %1.";
    constexpr const char* kStraightNoItems =
        "%n curved edge(s) kept straight to keep the elements valid.";
    checkTranslated({
        {"fem::app::MainWindow",
         {"&amp;Serendipity", "L&amp;agrange", kSerendipityTip, kLagrangeTip}},
        {"fem::app::DraftingController",
         {"Choose the quadratic family (Enter keeps it)", "Quadratic family: Serendipity.",
          "Quadratic family: Lagrange.", "Family (F)", "Serendipity (S)", "Lagrange (L)"}},
        {"fem::app::LineMeshText",
         {"Element order: quadratic, Serendipity (%n mid-edge node(s) added).", kLagrangeOrder,
          "%n mid-edge node(s) on the geometry.", "%n more", kStraight, kStraightNoItems}},
        {"fem::app::QualityText", {"Placing nodes on the geometry…"}},
    });
}
