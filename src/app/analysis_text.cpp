#include "analysis_text.hpp"

#include <QCoreApplication>

#include <array>
#include <cmath>
#include <cstddef>
#include <optional>
#include <string>
#include <variant>

namespace fem::app {

namespace {

// The translation context of these texts (REQ-011-13).
class AnalysisText
{
    Q_DECLARE_TR_FUNCTIONS(AnalysisText)
};

// Four significant digits, as the rest of the console.
QString number(double value)
{
    return QString::number(value, 'g', 4);
}

QString unit(setup::UnitSystem units, setup::Quantity quantity)
{
    return QString::fromStdString(setup::unitLabel(units, quantity));
}

QString axis(int direction)
{
    static constexpr std::array<const char*, 3> kAxes{"x", "y", "z"};
    return QString::fromLatin1(kAxes.at(static_cast<std::size_t>(direction)));
}

QString vector(const Eigen::Vector3d& v)
{
    return QStringLiteral("(%1, %2, %3)").arg(number(v.x()), number(v.y()), number(v.z()));
}

void staticLines(QStringList& lines, const setup::Summary& s, setup::UnitSystem units)
{
    const QString force = unit(units, setup::quantity::kForce);
    const QString moment = unit(units, setup::quantity::kMoment);
    if (s.displacement) {
        lines << AnalysisText::tr("Largest displacement: %1 %2 at the node %3 in %4")
                     .arg(number(s.displacement->value), unit(units, setup::quantity::kLength))
                     .arg(s.displacement->id)
                     .arg(axis(s.displacement->direction));
    }
    if (s.rotation) {
        lines << AnalysisText::tr("Largest rotation: %1 rad at the node %2 about %3")
                     .arg(number(s.rotation->value))
                     .arg(s.rotation->id)
                     .arg(axis(s.rotation->direction));
    }
    lines << AnalysisText::tr("Sum of the reactions: %1 %2; of the loads: %3 %2")
                 .arg(vector(s.reactions), force, vector(s.applied));
    static constexpr std::array<const char*, 6> kForces{"N", "Vy", "Vz", "T", "My", "Mz"};
    for (std::size_t k = 0; k < s.barForces.size(); ++k) {
        if (const auto& f = s.barForces[k]) {
            lines << AnalysisText::tr("Largest %1: %2 %3 in the element %4")
                         .arg(QString::fromLatin1(kForces.at(k)), number(f->value),
                              k < 3 ? force : moment)
                         .arg(f->id);
        }
    }
}

// "80%"; "-" in a direction the model does not have.
QString percent(double fraction)
{
    return std::isfinite(fraction) ? number(100.0 * fraction) + QLatin1Char('%')
                                   : QStringLiteral("-");
}

// REQ-033-05, 06, 12: a line per mode, then the sums.
void modalLines(QStringList& lines, const setup::Summary& s, setup::UnitSystem units)
{
    lines << AnalysisText::tr("Modes: %1").arg(s.modal.size());
    const auto masses = [](const Eigen::Vector3d& m) {
        return QStringLiteral("x %1, y %2, z %3")
            .arg(percent(m.x()), percent(m.y()), percent(m.z()));
    };
    for (std::size_t m = 0; m < s.modal.size(); ++m) {
        const setup::ModalLine& mode = s.modal[m];
        lines << (std::isfinite(mode.period)
                      ? AnalysisText::tr("Mode %1: %2 Hz, period %3 s, effective mass %4")
                            .arg(m + 1)
                            .arg(number(mode.frequency), number(mode.period),
                                 masses(mode.massFraction))
                      : AnalysisText::tr("Mode %1: 0 Hz (rigid motion), effective mass %2")
                            .arg(m + 1)
                            .arg(masses(mode.massFraction)));
    }
    if (!s.modal.empty()) {
        lines << AnalysisText::tr("Sum of the effective masses: %1")
                     .arg(masses(s.modal.back().accumulated));
    }
    lines << modalTotalLines(s, units);
}

// REQ-034-06, 09, 10: what was integrated and how, and the largest
// displacement of all the steps.
void transientLines(QStringList& lines, const setup::Summary& s, setup::UnitSystem units)
{
    if (!s.transient) {
        return;
    }
    const setup::TransientSummary& t = *s.transient;
    lines << (t.modes > 0
                  ? AnalysisText::tr("Method: modal superposition, with %1 modes").arg(t.modes)
                  : AnalysisText::tr("Method: direct integration (Newmark)"));
    lines << AnalysisText::tr("Time: %1 s in %2 steps of %3 s")
                 .arg(number(t.duration))
                 .arg(static_cast<qlonglong>(t.steps))
                 .arg(number(t.step));
    lines << AnalysisText::tr("Instants kept: %1").arg(t.instants);
    if (t.damping.ratio) {
        lines << AnalysisText::tr("Damping: %1 in every mode").arg(percent(*t.damping.ratio));
    } else if (t.damping.alpha != 0.0 || t.damping.beta != 0.0) {
        lines << AnalysisText::tr("Damping: Rayleigh, α = %1 1/s, β = %2 s")
                     .arg(number(t.damping.alpha), number(t.damping.beta));
    } else {
        lines << AnalysisText::tr("Damping: none");
    }
    if (t.peak.id > 0) {
        lines << AnalysisText::tr("Largest displacement: %1 %2 at the node %3 in %4, at %5 s")
                     .arg(number(t.peak.value), unit(units, setup::quantity::kLength))
                     .arg(t.peak.id)
                     .arg(axis(t.peak.direction), number(t.peakTime));
    }
    if (t.groundMotion) {
        lines << AnalysisText::tr("Displacements, velocities and accelerations are relative to "
                                  "the base, which moves.");
    }
    if (!s.note.empty()) {
        lines << QString::fromStdString(s.note);
    }
}

} // namespace

QStringList modalTotalLines(const setup::Summary& summary, setup::UnitSystem units)
{
    // Mass is F T^2 / L.
    constexpr setup::Quantity kMass{.force = 1, .length = -1, .time = 2};
    QStringList lines;
    if (summary.rigidModes > 0) {
        lines << AnalysisText::tr("Rigid motions (0 Hz): %1").arg(summary.rigidModes);
    }
    lines << AnalysisText::tr("Total mass: %1 %2").arg(number(summary.mass), unit(units, kMass));
    lines << AnalysisText::tr("Centre of mass: %1 %2")
                 .arg(vector(summary.centre), unit(units, setup::quantity::kLength));
    if (!summary.note.empty()) {
        lines << QString::fromStdString(summary.note);
    }
    return lines;
}

QString caseName(const setup::Document& document, setup::ItemId item)
{
    if (const setup::Item* found = document.find(item)) {
        if (const auto* c = std::get_if<setup::LoadCase>(found)) {
            return QString::fromStdString(c->name);
        }
        if (const auto* c = std::get_if<setup::Combination>(found)) {
            return QString::fromStdString(c->name);
        }
    }
    return QStringLiteral("#%1").arg(static_cast<qulonglong>(item));
}

QString analysisTypeName(setup::AnalysisType type)
{
    switch (type) {
    case setup::AnalysisType::SecondOrder:
        return AnalysisText::tr("second order");
    case setup::AnalysisType::Buckling:
        return AnalysisText::tr("buckling");
    case setup::AnalysisType::Modal:
        return AnalysisText::tr("modal");
    case setup::AnalysisType::Transient:
        return AnalysisText::tr("transient");
    case setup::AnalysisType::Linear:
        break;
    }
    return AnalysisText::tr("linear");
}

QString progressText(const QString& name, int index, int count, const core::RunProgress& progress,
                     bool building, setup::AnalysisType type)
{
    const QString text =
        count > 1 ? AnalysisText::tr("Analysing %1 (%2 of %3)").arg(name).arg(index + 1).arg(count)
                  : AnalysisText::tr("Analysing %1").arg(name);
    if (building) {
        return text + AnalysisText::tr(": building the model");
    }
    QString stage;
    switch (progress.stage) {
    case core::RunStage::Assembly:
        stage = AnalysisText::tr("assembly");
        break;
    case core::RunStage::Factorization:
        stage = AnalysisText::tr("factorization");
        break;
    case core::RunStage::Solution:
        stage = AnalysisText::tr("solution");
        break;
    case core::RunStage::Recovery:
        stage = AnalysisText::tr("bar forces");
        break;
    case core::RunStage::Iteration:
        stage = AnalysisText::tr("iterating");
        break;
    }
    // REQ-025-18: the iterative solver, with its iteration and residual.
    if (progress.stage == core::RunStage::Solution && progress.residual >= 0.0) {
        return text + QStringLiteral(": ") +
               AnalysisText::tr("solution: iteration %1, residual %2")
                   .arg(progress.iteration)
                   .arg(QString::number(progress.residual, 'e', 2));
    }
    if (progress.fraction >= 0.0) {
        stage += QStringLiteral(" %1%").arg(std::lround(100.0 * progress.fraction));
    }
    if (progress.iteration > 0 && type == setup::AnalysisType::Transient) {
        // The time steps, with the fraction of the whole when it is known.
        if (progress.stage != core::RunStage::Iteration) {
            stage = AnalysisText::tr("step %1, %2").arg(progress.iteration).arg(stage);
        } else if (progress.fraction >= 0.0) {
            stage = AnalysisText::tr("step %1 (%2%)")
                        .arg(progress.iteration)
                        .arg(std::lround(100.0 * progress.fraction));
        } else {
            stage = AnalysisText::tr("step %1").arg(progress.iteration);
        }
    } else if (progress.iteration > 0 && progress.stage != core::RunStage::Iteration) {
        stage = AnalysisText::tr("iteration %1, %2").arg(progress.iteration).arg(stage);
    } else if (progress.iteration > 0) {
        stage = AnalysisText::tr("iteration %1").arg(progress.iteration);
    }
    return text + QStringLiteral(": ") + stage;
}

QString analysisAlreadyRunning()
{
    return AnalysisText::tr("An analysis is running: cancel it, or wait until it ends.");
}

QStringList solverReportLines(const core::StaticResult::SolverReport& report)
{
    QStringList lines;
    if (report.dofs <= 0) {
        return lines;
    }
    if (report.iterative) {
        lines << AnalysisText::tr("Solver: iterative, %1 iterations, residual %2")
                     .arg(report.iterations)
                     .arg(QString::number(report.residual, 'e', 2));
    } else {
        lines << AnalysisText::tr("Solver: direct");
    }
    // REQ-038-11: where, and with what.
    if (!report.device.empty()) {
        lines << AnalysisText::tr("Device: %1").arg(QString::fromStdString(report.device));
    } else if (report.threads > 0) {
        lines << AnalysisText::tr("Device: processor, %1 threads").arg(report.threads);
    }
    if (!report.fallback.empty()) {
        lines << AnalysisText::tr("The graphics card was not used: %1")
                     .arg(QString::fromStdString(report.fallback));
    }
    if (report.factorBytes > 0) {
        lines << AnalysisText::tr("Memory of the factor: %1 MB")
                     .arg(std::max<std::int64_t>(1, report.factorBytes / (std::int64_t{1} << 20U)));
    }
    lines << AnalysisText::tr("Degrees of freedom: %1").arg(report.dofs);
    lines << AnalysisText::tr("Times: assembly %1 s, factorization %2 s, solution %3 s, "
                              "recovery %4 s")
                 .arg(number(report.assembly), number(report.factorization),
                      number(report.solution), number(report.recovery));
    return lines;
}

QStringList summaryLines(const QString& name, const setup::AnalysisResult& result,
                         setup::UnitSystem units)
{
    const setup::Summary s = setup::summarize(result);
    QStringList lines;
    lines << AnalysisText::tr("%1: %2 analysis").arg(name, analysisTypeName(result.settings.type));
    if (std::holds_alternative<core::BucklingResult>(result.data)) {
        for (std::size_t m = 0; m < s.factors.size(); ++m) {
            lines
                << AnalysisText::tr("Buckling factor %1: %2").arg(m + 1).arg(number(s.factors[m]));
        }
        if (!s.note.empty()) {
            lines << QString::fromStdString(s.note);
        }
        return lines;
    }
    if (std::holds_alternative<core::ModalResult>(result.data)) {
        modalLines(lines, s, units);
        return lines;
    }
    if (std::holds_alternative<core::TransientResult>(result.data)) {
        transientLines(lines, s, units);
        return lines;
    }
    staticLines(lines, s, units);
    if (const auto* linear = std::get_if<core::StaticResult>(&result.data)) {
        lines << solverReportLines(linear->solver);
    }
    if (std::holds_alternative<core::SecondOrderResult>(result.data)) {
        lines << AnalysisText::tr("Converged in %1 iterations (last change %2)")
                     .arg(s.iterations)
                     .arg(number(s.change));
    }
    return lines;
}

QString refusedText(const QString& name, int errors)
{
    return errors == 1
               ? AnalysisText::tr("%1 was not analysed: the check found a problem.").arg(name)
               : AnalysisText::tr("%1 was not analysed: the check found %2 problems.")
                     .arg(name)
                     .arg(errors);
}

QString failureText(const QString& name, const core::Error& error)
{
    if (error.cancelled) {
        return AnalysisText::tr("The analysis of %1 was cancelled.").arg(name);
    }
    return AnalysisText::tr("%1: %2").arg(name, QString::fromStdString(error.message));
}

QString runAllText(int analysed, const QStringList& notAnalysed, bool cancelled)
{
    QString text = AnalysisText::tr("Run all: %1 analysed").arg(analysed);
    if (!notAnalysed.isEmpty()) {
        text += AnalysisText::tr(", not analysed: %1").arg(notAnalysed.join(QStringLiteral(", ")));
    }
    if (cancelled) {
        text += AnalysisText::tr(" (cancelled)");
    }
    return text + QLatin1Char('.');
}

} // namespace fem::app
