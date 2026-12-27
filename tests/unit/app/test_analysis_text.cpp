#include "analysis_text.hpp"
#include "frame_document.hpp"

#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <cstddef>
#include <limits>
#include <optional>
#include <stdexcept>
#include <utility>

// Feature 011, T13: REQ-011-07, 10, 13. The words of the analysis.

namespace {

namespace s = fem::setup;
namespace c = fem::core;
using fem::geom::Vec3;

const s::AnalysisResult& got(const std::optional<s::AnalysisResult>& value)
{
    REQUIRE(value.has_value());
    if (!value) {
        throw std::logic_error("no result");
    }
    return *value;
}

bool hasLine(const QStringList& lines, const QString& text)
{
    return lines.contains(text);
}

} // namespace

TEST_CASE("the progress of an analysis", "[app][analysis][text]")
{
    using fem::app::progressText;
    const QString uls = QStringLiteral("ULS");
    CHECK(progressText(uls, 1, 5, {.stage = c::RunStage::Assembly, .fraction = 0.4, .iteration = 3},
                       false) ==
          QStringLiteral("Analysing ULS (2 of 5): iteration 3, assembly 40%"));
    CHECK(progressText(uls, 0, 1,
                       {.stage = c::RunStage::Factorization, .fraction = -1.0, .iteration = 0},
                       false) == QStringLiteral("Analysing ULS: factorization"));
    CHECK(progressText(uls, 0, 1,
                       {.stage = c::RunStage::Iteration, .fraction = 0.1, .iteration = 7},
                       false) == QStringLiteral("Analysing ULS: iteration 7"));
    // REQ-034-13: the iterations of a transient analysis are its steps.
    const auto transient = s::AnalysisType::Transient;
    CHECK(progressText(uls, 0, 1,
                       {.stage = c::RunStage::Iteration, .fraction = 0.12, .iteration = 120}, false,
                       transient) == QStringLiteral("Analysing ULS: step 120 (12%)"));
    CHECK(progressText(uls, 0, 1,
                       {.stage = c::RunStage::Iteration, .fraction = -1.0, .iteration = 7}, false,
                       transient) == QStringLiteral("Analysing ULS: step 7"));
    CHECK(progressText(uls, 0, 1,
                       {.stage = c::RunStage::Solution, .fraction = 0.5, .iteration = 50}, false,
                       transient) == QStringLiteral("Analysing ULS: step 50, solution 50%"));
    CHECK(progressText(uls, 0, 1, {.stage = c::RunStage::Assembly, .fraction = 0.5, .iteration = 0},
                       false, transient) == QStringLiteral("Analysing ULS: assembly 50%"));
    CHECK(progressText(uls, 2, 3, {}, true) ==
          QStringLiteral("Analysing ULS (3 of 3): building the model"));
    CHECK(progressText(uls, 0, 1, {.stage = c::RunStage::Recovery, .fraction = 1.0, .iteration = 0},
                       false) == QStringLiteral("Analysing ULS: bar forces 100%"));
    CHECK_FALSE(fem::app::analysisAlreadyRunning().isEmpty());
}

TEST_CASE("the names of the cases and of the analyses", "[app][analysis][text]")
{
    fem::setup::test::Frame frame;
    fem::setup::test::drawFrame(frame);
    fem::setup::test::Setup setup;
    fem::setup::test::prepare(setup, frame);
    CHECK(fem::app::caseName(setup.document, setup.loadCase) == QStringLiteral("lateral"));
    CHECK(fem::app::caseName(setup.document, s::ItemId{999}) == QStringLiteral("#999"));
    CHECK(fem::app::analysisTypeName(s::AnalysisType::Linear) == QStringLiteral("linear"));
    CHECK(fem::app::analysisTypeName(s::AnalysisType::SecondOrder) ==
          QStringLiteral("second order"));
    CHECK(fem::app::analysisTypeName(s::AnalysisType::Buckling) == QStringLiteral("buckling"));
    CHECK(fem::app::analysisTypeName(s::AnalysisType::Modal) == QStringLiteral("modal"));
    CHECK(fem::app::analysisTypeName(s::AnalysisType::Transient) == QStringLiteral("transient"));
}

TEST_CASE("the summary in the units of the document", "[app][analysis][text]")
{
    // A cantilever of 3 m along x with (10, -20) kN at its tip.
    fem::setup::test::Frame cantilever;
    cantilever.bars = {fem::setup::test::addLine(cantilever.drawing, Vec3(0, 0, 0), Vec3(3, 0, 0))};
    cantilever.bases = {fem::setup::test::addPoint(cantilever.drawing, Vec3(0, 0, 0))};
    cantilever.top = fem::setup::test::addPoint(cantilever.drawing, Vec3(3, 0, 0));
    fem::setup::test::Setup setup;
    fem::setup::test::prepare(setup, cantilever);
    s::Document& d = setup.document;
    const s::MeshContext mesh = fem::setup::test::meshOf(cantilever.drawing);
    const auto run = [&] {
        return got(s::runCase(d, cantilever.drawing, mesh, setup.loadCase, {}).result);
    };

    SECTION("linear, in kN and m")
    {
        const s::AnalysisResult result = run();
        const s::Summary summary = s::summarize(result);
        const QStringList lines = fem::app::summaryLines(QStringLiteral("lateral"), result,
                                                         s::UnitSystem::KilonewtonMetre);
        CHECK(lines.front() == QStringLiteral("lateral: linear analysis"));
        REQUIRE(summary.displacement.has_value());
        const s::Extreme& u = summary.displacement.value_or(s::Extreme{});
        CHECK(hasLine(lines, QStringLiteral("Largest displacement: %1 m at the node %2 in y")
                                 .arg(QString::number(u.value, 'g', 4))
                                 .arg(u.id)));
        CHECK(hasLine(lines, QStringLiteral("Sum of the reactions: (-10, 20, 0) kN; of the "
                                            "loads: (10, -20, 0) kN")));
        CHECK(hasLine(lines, QStringLiteral("Largest N: 10 kN in the element %1")
                                 .arg(summary.barForces[0].value_or(s::Extreme{}).id)));
        // The moment at the base, in kN·m.
        const s::Extreme& mz = summary.barForces[5].value_or(s::Extreme{});
        CHECK(hasLine(lines, QStringLiteral("Largest Mz: %1 kN·m in the element %2")
                                 .arg(QString::number(mz.value, 'g', 4))
                                 .arg(mz.id)));
        CHECK(std::abs(std::abs(mz.value) - 60.0) < 1e-6);
        CHECK(lines.filter(QStringLiteral("Converged")).isEmpty());
    }
    SECTION("second order: its iterations")
    {
        d.apply(s::changeAnalysis(d, {.type = s::AnalysisType::SecondOrder}));
        const s::AnalysisResult result = run();
        const s::Summary summary = s::summarize(result);
        const QStringList lines = fem::app::summaryLines(QStringLiteral("lateral"), result,
                                                         s::UnitSystem::KilonewtonMetre);
        CHECK(lines.front() == QStringLiteral("lateral: second order analysis"));
        CHECK(hasLine(lines, QStringLiteral("Converged in %1 iterations (last change %2)")
                                 .arg(summary.iterations)
                                 .arg(QString::number(summary.change, 'g', 4))));
    }
    SECTION("buckling: the factors and the note")
    {
        s::AnalysisResult result = run();
        c::BucklingResult buckling;
        buckling.modes.push_back(
            {.factor = 12.5, .displacements = {}, .rotations = {}, .warping = {}, .beams = {}});
        buckling.note = "Only 1 factor was found.";
        result.data = std::move(buckling);
        result.settings.type = s::AnalysisType::Buckling;
        const QStringList lines = fem::app::summaryLines(QStringLiteral("lateral"), result,
                                                         s::UnitSystem::KilonewtonMetre);
        CHECK(lines == QStringList{QStringLiteral("lateral: buckling analysis"),
                                   QStringLiteral("Buckling factor 1: 12.5"),
                                   QStringLiteral("Only 1 factor was found.")});
    }
    SECTION("REQ-033-05, 06: modal: the modes, the masses and the note")
    {
        const double none = std::numeric_limits<double>::quiet_NaN();
        c::ModalResult modal;
        modal.modes.resize(2);
        modal.modes[0].effectiveMass = Vec3(1.0, 0.0, none);
        modal.modes[1].frequency = 12.5;
        modal.modes[1].effectiveMass = Vec3(1.0, 0.5, none);
        modal.rigidModes = 1;
        modal.mass = 4.0;
        modal.centre = Vec3(1.5, 0.0, 0.0);
        modal.note = "Only 2 frequencies were found.";
        s::AnalysisResult result = run();
        result.data = std::move(modal);
        result.settings.type = s::AnalysisType::Modal;
        const QString name = QStringLiteral("lateral");
        CHECK(fem::app::summaryLines(name, result, s::UnitSystem::KilonewtonMetre) ==
              QStringList{
                  QStringLiteral("lateral: modal analysis"), QStringLiteral("Modes: 2"),
                  QStringLiteral("Mode 1: 0 Hz (rigid motion), effective mass x 25%, y 0%, z -"),
                  QStringLiteral(
                      "Mode 2: 12.5 Hz, period 0.08 s, effective mass x 25%, y 12.5%, z -"),
                  QStringLiteral("Sum of the effective masses: x 50%, y 12.5%, z -"),
                  QStringLiteral("Rigid motions (0 Hz): 1"), QStringLiteral("Total mass: 4 t"),
                  QStringLiteral("Centre of mass: (1.5, 0, 0) m"),
                  QStringLiteral("Only 2 frequencies were found.")});
        // The mass in the unit of each system.
        CHECK(hasLine(fem::app::summaryLines(name, result, s::UnitSystem::NewtonMetre),
                      QStringLiteral("Total mass: 4 kg")));
        CHECK(hasLine(fem::app::summaryLines(name, result, s::UnitSystem::PoundInch),
                      QString::fromUtf8("Total mass: 4 lbf·s²/in")));
    }
    SECTION("REQ-034-06, 09, 10: transient: the method, the steps, the peak and the note")
    {
        s::AnalysisResult result = run();
        c::TransientResult response;
        response.frames.resize(11);
        response.peak = {.value = -0.0125, .node = 1, .direction = 1, .time = 0.25};
        response.step = 0.01;
        response.steps = 100;
        response.groundMotion = true;
        response.note = "The modes used have 95% of the mass in x.";
        response.modes = 8;
        response.damping.ratio = 0.05;
        result.settings.type = s::AnalysisType::Transient;
        const c::ExternalId node = result.mesh->nodeId(1);
        const QString name = QStringLiteral("lateral");
        const auto linesOf = [&](const c::TransientResult& r, s::UnitSystem units) {
            result.data = r;
            return fem::app::summaryLines(name, result, units);
        };
        const auto units = s::UnitSystem::KilonewtonMetre;
        CHECK(linesOf(response, units) ==
              QStringList{
                  QStringLiteral("lateral: transient analysis"),
                  QStringLiteral("Method: modal superposition, with 8 modes"),
                  QStringLiteral("Time: 1 s in 100 steps of 0.01 s"),
                  QStringLiteral("Instants kept: 11"), QStringLiteral("Damping: 5% in every mode"),
                  QStringLiteral("Largest displacement: -0.0125 m at the node %1 in y, at 0.25 s")
                      .arg(node),
                  QStringLiteral("Displacements, velocities and accelerations are relative to the "
                                 "base, which moves."),
                  QStringLiteral("The modes used have 95% of the mass in x.")});
        // Newmark, the other dampings, without motion of the base nor a note.
        response.modes = 0;
        response.groundMotion = false;
        response.note.clear();
        response.damping = {.alpha = 0.5, .beta = 0.001, .ratio = std::nullopt};
        const QStringList newmark = linesOf(response, units);
        CHECK(newmark.size() == 6);
        CHECK(hasLine(newmark, QStringLiteral("Method: direct integration (Newmark)")));
        CHECK(hasLine(newmark, QString::fromUtf8("Damping: Rayleigh, α = 0.5 1/s, β = 0.001 s")));
        response.damping = {};
        CHECK(hasLine(linesOf(response, units), QStringLiteral("Damping: none")));
        CHECK(hasLine(linesOf(response, s::UnitSystem::NewtonMillimetre),
                      QStringLiteral("Largest displacement: -0.0125 mm at the node %1 in y, at "
                                     "0.25 s")
                          .arg(node)));
    }
}

TEST_CASE("refusals, failures and cancellations", "[app][analysis][text]")
{
    const QString uls = QStringLiteral("ULS");
    CHECK(fem::app::refusedText(uls, 1) ==
          QStringLiteral("ULS was not analysed: the check found a problem."));
    CHECK(fem::app::refusedText(uls, 3) ==
          QStringLiteral("ULS was not analysed: the check found 3 problems."));
    // The message of the core as it is: it names the nodes and elements
    // that the check panel picks (REQ-011-10, 18).
    const c::Error mechanism{.message = "The structure is a mechanism: the node 12 in v can move "
                                        "without resistance, with the element 3 (a support may "
                                        "be missing).",
                             .cancelled = false};
    CHECK(fem::app::failureText(uls, mechanism) ==
          QStringLiteral("ULS: ") + QString::fromStdString(mechanism.message));
    CHECK(
        fem::app::failureText(uls, {.message = "The analysis was cancelled.", .cancelled = true}) ==
        QStringLiteral("The analysis of ULS was cancelled."));
    CHECK(fem::app::runAllText(3, {QStringLiteral("W")}, false) ==
          QStringLiteral("Run all: 3 analysed, not analysed: W."));
    CHECK(fem::app::runAllText(1, {}, true) == QStringLiteral("Run all: 1 analysed (cancelled)."));
}
