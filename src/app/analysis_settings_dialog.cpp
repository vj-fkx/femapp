#include "analysis_settings_dialog.hpp"

#include "solid_text.hpp"

#include <fem/core/modal_analysis.hpp>

#include <QComboBox>
#include <QDialogButtonBox>
#include <QDoubleValidator>
#include <QFormLayout>
#include <QLineEdit>
#include <QLocale>
#include <QPushButton>
#include <QSpinBox>

#include <algorithm>

namespace fem::app {

namespace {

constexpr double kMinTolerance = 1e-15;
constexpr double kMaxTolerance = 1e-1;
constexpr int kToleranceDecimals = 20;
constexpr int kMaxIterations = 10000;
constexpr int kMaxModes = 100;
constexpr int kMaxSolverIterations = 100000000;

// A tolerance field: the point as the decimal separator, as everywhere in
// the application.
void setToleranceField(QLineEdit* field, double value)
{
    // NOLINTNEXTLINE(cppcoreguidelines-owning-memory): owned by the field.
    auto* validator = new QDoubleValidator(kMinTolerance, kMaxTolerance, kToleranceDecimals, field);
    validator->setNotation(QDoubleValidator::ScientificNotation);
    validator->setLocale(QLocale::c());
    field->setValidator(validator);
    field->setText(QString::number(value, 'g', 6));
}

} // namespace

AnalysisSettingsDialog::AnalysisSettingsDialog(const setup::AnalysisSettings& settings,
                                               QWidget* parent)
    : QDialog(parent)
    , m_settings(settings)
    // NOLINTBEGIN(cppcoreguidelines-owning-memory): owned by their Qt parent.
    , m_type(new QComboBox(this))
    , m_tolerance(new QLineEdit(this))
    , m_iterations(new QSpinBox(this))
    , m_modes(new QSpinBox(this))
    , m_frequencies(new QSpinBox(this))
    , m_mass(new QComboBox(this))
    , m_solver(new QComboBox(this))
    , m_solverTolerance(new QLineEdit(this))
    , m_solverIterations(new QSpinBox(this))
    , m_buttons(new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, this))
// NOLINTEND(cppcoreguidelines-owning-memory)
{
    setWindowTitle(tr("Analysis Settings"));

    m_type->addItem(tr("Linear static"), static_cast<int>(setup::AnalysisType::Linear));
    m_type->addItem(tr("Second-order static"), static_cast<int>(setup::AnalysisType::SecondOrder));
    m_type->addItem(tr("Linear buckling"), static_cast<int>(setup::AnalysisType::Buckling));
    m_type->addItem(tr("Modal"), static_cast<int>(setup::AnalysisType::Modal));
    m_type->setCurrentIndex(m_type->findData(static_cast<int>(settings.type)));

    setToleranceField(m_tolerance, settings.tolerance);
    m_iterations->setRange(1, kMaxIterations);
    m_iterations->setValue(settings.maxIterations);
    m_modes->setRange(1, kMaxModes);
    m_modes->setValue(settings.modes);
    // REQ-033-01, 02: the modal analysis; the mass in the order of
    // setup::MassChoice.
    m_frequencies->setRange(1, core::kMaxFrequencies);
    m_frequencies->setValue(settings.frequencies);
    m_mass->addItems({tr("Consistent"), tr("Lumped")});
    m_mass->setCurrentIndex(static_cast<int>(settings.mass));
    // REQ-025-17: the linear solver, in the order of setup::SolverChoice.
    m_solver->addItems(solverChoiceNames());
    m_solver->setCurrentIndex(static_cast<int>(settings.solver));
    setToleranceField(m_solverTolerance, settings.solverTolerance);
    m_solverIterations->setRange(0, kMaxSolverIterations);
    m_solverIterations->setSpecialValueText(tr("Automatic"));
    m_solverIterations->setValue(settings.solverIterations);

    // NOLINTNEXTLINE(cppcoreguidelines-owning-memory): owned by this dialog.
    auto* form = new QFormLayout(this);
    form->addRow(tr("&Analysis:"), m_type);
    form->addRow(tr("&Tolerance (second order):"), m_tolerance);
    form->addRow(tr("Maximum &iterations (second order):"), m_iterations);
    form->addRow(tr("&Modes (buckling):"), m_modes);
    form->addRow(tr("&Frequencies (modal):"), m_frequencies);
    form->addRow(tr("Mass (mo&dal):"), m_mass);
    form->addRow(tr("&Solver:"), m_solver);
    form->addRow(tr("Solver t&olerance (iterative):"), m_solverTolerance);
    form->addRow(tr("Maximum solver ite&rations (iterative):"), m_solverIterations);
    form->addRow(m_buttons);
    connect(m_buttons, &QDialogButtonBox::accepted, this, &QDialog::accept);
    connect(m_buttons, &QDialogButtonBox::rejected, this, &QDialog::reject);
    connect(m_type, &QComboBox::currentIndexChanged, this, &AnalysisSettingsDialog::typeChanged);
    // OK only with a tolerance in range.
    const auto checkTolerances = [this] {
        m_buttons->button(QDialogButtonBox::Ok)
            ->setEnabled(m_tolerance->hasAcceptableInput() &&
                         m_solverTolerance->hasAcceptableInput());
    };
    connect(m_tolerance, &QLineEdit::textChanged, this, checkTolerances);
    connect(m_solverTolerance, &QLineEdit::textChanged, this, checkTolerances);
    connect(m_solver, &QComboBox::currentIndexChanged, this, &AnalysisSettingsDialog::typeChanged);
    typeChanged();
}

void AnalysisSettingsDialog::typeChanged()
{
    const auto type = static_cast<setup::AnalysisType>(m_type->currentData().toInt());
    const bool second = type == setup::AnalysisType::SecondOrder;
    m_tolerance->setEnabled(second);
    m_iterations->setEnabled(second);
    m_modes->setEnabled(type == setup::AnalysisType::Buckling);
    m_frequencies->setEnabled(type == setup::AnalysisType::Modal);
    m_mass->setEnabled(type == setup::AnalysisType::Modal);
    const bool direct =
        static_cast<setup::SolverChoice>(m_solver->currentIndex()) == setup::SolverChoice::Direct;
    m_solverTolerance->setEnabled(!direct);
    m_solverIterations->setEnabled(!direct);
}

setup::AnalysisSettings AnalysisSettingsDialog::settings() const
{
    setup::AnalysisSettings s = m_settings;
    s.type = static_cast<setup::AnalysisType>(m_type->currentData().toInt());
    bool ok = false;
    const double tolerance = QLocale::c().toDouble(m_tolerance->text(), &ok);
    if (ok && m_tolerance->hasAcceptableInput()) {
        s.tolerance = tolerance;
    }
    s.maxIterations = m_iterations->value();
    s.modes = m_modes->value();
    s.frequencies = m_frequencies->value();
    s.mass = static_cast<setup::MassChoice>(std::max(0, m_mass->currentIndex()));
    s.solver = static_cast<setup::SolverChoice>(std::max(0, m_solver->currentIndex()));
    const double solverTolerance = QLocale::c().toDouble(m_solverTolerance->text(), &ok);
    if (ok && m_solverTolerance->hasAcceptableInput()) {
        s.solverTolerance = solverTolerance;
    }
    s.solverIterations = m_solverIterations->value();
    return s;
}

} // namespace fem::app
