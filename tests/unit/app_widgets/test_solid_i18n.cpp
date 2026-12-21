// T13 (REQ-025-27) and T18 (REQ-026-28): the texts of 3D elasticity and of the
// swept mesh have their pt_BR translation.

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
    checkTranslated({
        {"fem::app::DraftingController",
         {"Select solids", "Grading (G)", "sWeep (W)", "Choose the sweep &lt;exit&gt;",
          "Mesh options of %n solid(s) set.", "Sweep of %n region(s) set.",
          "Assigned faces of %n solid(s) no longer exist: assign them again: %1"}},
        {"fem::app::MainWindow",
         {"Solid &amp;Mesh Options", "Region S&amp;weep",
          "There are no solids nor 3D elements to pick faces of."}},
        {"fem::app::FieldText", {"Layers", "Layer grading", "Sweep mode", "Sweep angle"}},
        {"fem::app::LineMeshText",
         {"Solids and swept regions: %1 meshed, %2 not meshed.", "  %1 not meshed: %2.",
          "%n solid(s) ignored: this is not assigned to solids."}},
        {"fem::app::ModelTree", {"A face of its targets is not in its solid any more."}},
        {"fem::app::QualityText", {"Meshing solids %1 of %2…"}},
        {"fem::app::SolidText", {"%n face(s)"}},
        {"CheckIssues",
         {"The solid or swept region %1 has no mesh.",
          "it is neither a straight extrusion nor a revolution; cut it with SLICE into parts that "
          "are"}},
    });
}
