// T13 (REQ-025-27): the texts of 3D elasticity have their pt_BR translation.

#include <QFile>
#include <QString>

#include <catch2/catch_test_macros.hpp>

#include <array>
#include <utility>
#include <vector>

TEST_CASE("the texts of 3D elasticity are translated", "[solid][solid_ui][i18n]")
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
    const std::array<std::pair<const char*, std::vector<const char*>>, 8> expected{{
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
    }};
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
