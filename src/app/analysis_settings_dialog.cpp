#include "analysis_settings_dialog.hpp"

#include "fields.hpp"
#include "solid_text.hpp"
#include "time_function_editor.hpp"
#include "time_function_text.hpp"

#include <fem/core/modal_analysis.hpp>
#include <fem/core/transient_analysis.hpp>

#include <QCheckBox>
#include <QComboBox>
#include <QDialogButtonBox>
#include <QDoubleValidator>
#include <QFormLayout>
#include <QHBoxLayout>
#include <QLabel>
#include <QLineEdit>
#include <QLocale>
#include <QPushButton>
#include <QSpinBox>
#include <QStandardItemModel>
#include <QStringList>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <initializer_list>
#include <numbers>
#include <optional>
#include <utility>

namespace fem::app {

namespace {

constexpr double kMinTolerance = 1e-15;
constexpr double kMaxTolerance = 1e-1;
constexpr int kToleranceDecimals = 20;
constexpr int kMaxIterations = 10000;
constexpr int kMaxModes = 100;
constexpr int kMaxSolverIterations = 100000000;
constexpr int kWidth = 480;

using setup::AnalysisType;
using setup::DampingChoice;
using setup::InitialChoice;
using setup::IntegrationChoice;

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

std::optional<double> numberOf(const QLineEdit* line)
{
    return exactNumber(line->text());
}

template <typename E>
E dataOf(const QComboBox* box)
{
    return static_cast<E>(std::max(0, box->currentIndex()));
}

// REQ-034-02: unconditionally stable.
bool stable(std::optional<double> beta, std::optional<double> gamma)
{
    return beta && gamma && *gamma >= 0.5 && 2.0 * *beta >= *gamma;
}

bool isRatio(std::optional<double> ratio)
{
    return ratio && *ratio >= 0.0 && *ratio < 1.0;
}

// The steps that cover `duration`, as many as the core takes; a rounding of
// the division makes no step more.
double stepsOf(double duration, double step)
{
    return std::ceil(duration / step * (1.0 - 1e-12));
}

// alpha and beta of the ratios z1 and z2 at the frequencies f1 and f2, which
// are different (core::rayleighFrom, for the text of the dialog).
std::pair<double, double> rayleigh(double f1, double z1, double f2, double z2)
{
    const double below = f2 * f2 - f1 * f1;
    return {4.0 * std::numbers::pi * f1 * f2 * (z1 * f2 - z2 * f1) / below,
            (z2 * f2 - z1 * f1) / (std::numbers::pi * below)};
}

} // namespace

AnalysisSettingsDialog::AnalysisSettingsDialog(const setup::AnalysisSettings& settings,
                                               QWidget* parent, setup::UnitSystem units)
    : QDialog(parent)
    , m_settings(settings)
    , m_units(units)
    // NOLINTBEGIN(cppcoreguidelines-owning-memory): owned by their Qt parent.
    , m_type(new QComboBox(this))
    , m_tolerance(new QLineEdit(this))
    , m_iterations(new QSpinBox(this))
    , m_modes(new QSpinBox(this))
    , m_method(new QComboBox(this))
    , m_duration(new QLineEdit(this))
    , m_step(new QLineEdit(this))
    , m_outputEvery(new QSpinBox(this))
    , m_initial(new QComboBox(this))
    , m_newmarkBeta(new QLineEdit(this))
    , m_newmarkGamma(new QLineEdit(this))
    , m_transientModes(new QSpinBox(this))
    , m_damping(new QComboBox(this))
    , m_alpha(new QLineEdit(this))
    , m_beta(new QLineEdit(this))
    , m_frequency1(new QLineEdit(this))
    , m_ratio1(new QLineEdit(this))
    , m_frequency2(new QLineEdit(this))
    , m_ratio2(new QLineEdit(this))
    , m_ratio(new QLineEdit(this))
    , m_ground(new QCheckBox(this))
    , m_groundFunction(new QPushButton(this))
    , m_function(settings.transient.groundFunction)
    , m_frequencies(new QSpinBox(this))
    , m_mass(new QComboBox(this))
    , m_solver(new QComboBox(this))
    , m_solverTolerance(new QLineEdit(this))
    , m_solverIterations(new QSpinBox(this))
    , m_gpu(new QComboBox(this))
    , m_status(new QLabel(this))
    , m_buttons(new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, this))
// NOLINTEND(cppcoreguidelines-owning-memory)
{
    setWindowTitle(tr("Analysis Settings"));

    m_type->addItem(tr("Linear static"), static_cast<int>(AnalysisType::Linear));
    m_type->addItem(tr("Second-order static"), static_cast<int>(AnalysisType::SecondOrder));
    m_type->addItem(tr("Linear buckling"), static_cast<int>(AnalysisType::Buckling));
    m_type->addItem(tr("Modal"), static_cast<int>(AnalysisType::Modal));
    m_type->addItem(tr("Transient"), static_cast<int>(AnalysisType::Transient));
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
    m_solver->setObjectName(QStringLiteral("solver"));
    m_solver->addItems(solverChoiceNames());
    m_solver->setCurrentIndex(static_cast<int>(settings.solver));
    setToleranceField(m_solverTolerance, settings.solverTolerance);
    m_solverIterations->setRange(0, kMaxSolverIterations);
    m_solverIterations->setSpecialValueText(tr("Automatic"));
    m_solverIterations->setValue(settings.solverIterations);
    // REQ-038-10: in the order of setup::GpuChoice.
    m_gpu->setObjectName(QStringLiteral("gpu"));
    m_gpu->addItems({tr("Automatic"), tr("Off")});
    m_gpu->setCurrentIndex(static_cast<int>(settings.gpu));
    m_gpu->setToolTip(tr("The graphics card for the iterative solver, when it has enough "
                         "memory. The results are checked by the processor."));
    m_status->setWordWrap(true);

    // NOLINTNEXTLINE(cppcoreguidelines-owning-memory): owned by this dialog.
    m_form = new QFormLayout(this);
    m_form->setFieldGrowthPolicy(QFormLayout::AllNonFixedFieldsGrow);
    m_form->addRow(tr("&Analysis:"), m_type);
    m_form->addRow(tr("&Tolerance (second order):"), m_tolerance);
    m_form->addRow(tr("Maximum &iterations (second order):"), m_iterations);
    m_form->addRow(tr("&Modes (buckling):"), m_modes);
    m_form->addRow(tr("&Frequencies (modal):"), m_frequencies);
    m_form->addRow(tr("Mass (mo&dal):"), m_mass);
    addTransientRows();
    m_form->addRow(tr("&Solver:"), m_solver);
    m_form->addRow(tr("Solver t&olerance (iterative):"), m_solverTolerance);
    m_form->addRow(tr("Maximum solver ite&rations (iterative):"), m_solverIterations);
    m_form->addRow(tr("Graphics &card (iterative):"), m_gpu);
    m_form->addRow(m_status);
    m_form->addRow(m_buttons);
    connect(m_buttons, &QDialogButtonBox::accepted, this, &QDialog::accept);
    connect(m_buttons, &QDialogButtonBox::rejected, this, &QDialog::reject);
    for (const QComboBox* box : {m_type, m_solver, m_method, m_damping}) {
        connect(box, &QComboBox::currentIndexChanged, this, &AnalysisSettingsDialog::typeChanged);
    }
    connect(m_ground, &QCheckBox::toggled, this, &AnalysisSettingsDialog::typeChanged);
    connect(m_outputEvery, &QSpinBox::valueChanged, this, &AnalysisSettingsDialog::check);
    for (const QLineEdit* line : findChildren<QLineEdit*>()) {
        connect(line, &QLineEdit::textChanged, this, &AnalysisSettingsDialog::check);
    }
    // The rows from top to bottom, whatever the order they were made in.
    QWidget* before = m_type;
    for (QWidget* field : std::initializer_list<QWidget*>{m_tolerance,
                                                          m_iterations,
                                                          m_modes,
                                                          m_frequencies,
                                                          m_mass,
                                                          m_method,
                                                          m_duration,
                                                          m_step,
                                                          m_outputEvery,
                                                          m_initial,
                                                          m_newmarkBeta,
                                                          m_newmarkGamma,
                                                          m_transientModes,
                                                          m_damping,
                                                          m_alpha,
                                                          m_beta,
                                                          m_frequency1,
                                                          m_ratio1,
                                                          m_frequency2,
                                                          m_ratio2,
                                                          m_ratio,
                                                          m_ground,
                                                          m_acceleration[0],
                                                          m_acceleration[1],
                                                          m_acceleration[2],
                                                          m_groundFunction,
                                                          m_solver,
                                                          m_solverTolerance,
                                                          m_solverIterations,
                                                          m_gpu,
                                                          m_buttons}) {
        setTabOrder(before, field);
        before = field;
    }
    typeChanged();
}

void AnalysisSettingsDialog::addTransientRows()
{
    const setup::TransientSettings& s = m_settings.transient;
    // The choices in the order of the enums of setup.
    m_method->addItems({tr("Direct integration (Newmark)"), tr("Modal superposition")});
    m_method->setCurrentIndex(static_cast<int>(s.method));
    m_initial->addItems({tr("At rest"), tr("In static equilibrium")});
    m_initial->setItemData(1,
                           tr("With the loads of before the time zero, as the constant ones and "
                              "the first value of a table."),
                           Qt::ToolTipRole);
    m_initial->setCurrentIndex(static_cast<int>(s.initial));
    m_damping->addItems({tr("None"), tr("Rayleigh, by its coefficients"),
                         tr("Rayleigh, by two damping ratios"),
                         tr("The same ratio in every mode")});
    m_damping->setCurrentIndex(static_cast<int>(s.damping));
    m_outputEvery->setRange(1, static_cast<int>(core::kMaxTimeSteps));
    m_outputEvery->setValue(s.outputEvery);
    m_transientModes->setRange(1, core::kMaxFrequencies);
    m_transientModes->setValue(s.modes);
    for (const auto& [line, value] :
         std::initializer_list<std::pair<QLineEdit*, double>>{{m_duration, s.duration},
                                                              {m_step, s.step},
                                                              {m_newmarkBeta, s.newmarkBeta},
                                                              {m_newmarkGamma, s.newmarkGamma},
                                                              {m_alpha, s.alpha},
                                                              {m_beta, s.beta},
                                                              {m_frequency1, s.frequency1},
                                                              {m_ratio1, s.ratio1},
                                                              {m_frequency2, s.frequency2},
                                                              {m_ratio2, s.ratio2},
                                                              {m_ratio, s.ratio}}) {
        line->setText(exactText(value));
    }
    m_ground->setText(tr("The base moves with an acceleration"));
    m_ground->setChecked(s.groundMotion);
    m_groundFunction->setText(timeFunctionText(m_function));
    m_groundFunction->setToolTip(tr("Edit how the acceleration varies in time"));

    // NOLINTBEGIN(cppcoreguidelines-owning-memory): owned by this dialog.
    // Fields side by side, each with a small label.
    const auto pair = [this](QLineEdit* a, const QString& between, QLineEdit* b) {
        auto* row = new QWidget(this);
        auto* box = new QHBoxLayout(row);
        box->setContentsMargins(0, 0, 0, 0);
        box->addWidget(a, 1);
        box->addWidget(new QLabel(between, row));
        box->addWidget(b, 1);
        return row;
    };
    m_firstRatio = pair(m_frequency1, tr("Hz, ratio"), m_ratio1);
    m_secondRatio = pair(m_frequency2, tr("Hz, ratio"), m_ratio2);
    // REQ-034-06: kept in m/s^2, shown in the units of the document.
    m_accelerationRow = new QWidget(this);
    auto* acceleration = new QHBoxLayout(m_accelerationRow);
    acceleration->setContentsMargins(0, 0, 0, 0);
    const double factor = setup::conversionFactor(setup::UnitSystem::NewtonMetre, m_units,
                                                  setup::quantity::kAcceleration);
    for (int k = 0; k < 3; ++k) {
        auto* line =
            new QLineEdit(formatNumber(s.groundAcceleration[k] * factor), m_accelerationRow);
        m_acceleration.at(static_cast<std::size_t>(k)) = line;
        acceleration->addWidget(line);
    }
    acceleration->addWidget(new QLabel(
        QString::fromStdString(setup::unitLabel(m_units, setup::quantity::kAcceleration)),
        m_accelerationRow));
    // NOLINTEND(cppcoreguidelines-owning-memory)

    m_form->addRow(tr("Met&hod:"), m_method);
    m_form->addRow(tr("D&uration (s):"), m_duration);
    m_form->addRow(tr("Time ste&p (s):"), m_step);
    m_form->addRow(tr("&Keep an instant every (steps):"), m_outputEvery);
    m_form->addRow(tr("I&nitial state:"), m_initial);
    m_form->addRow(tr("Newmark β:"), m_newmarkBeta);
    m_form->addRow(tr("Newmark γ:"), m_newmarkGamma);
    m_form->addRow(tr("Modes used:"), m_transientModes);
    m_form->addRow(tr("Dampin&g:"), m_damping);
    m_form->addRow(tr("α, times the mass (1/s):"), m_alpha);
    m_form->addRow(tr("β, times the stiffness (s):"), m_beta);
    m_form->addRow(tr("First frequency:"), m_firstRatio);
    m_form->addRow(tr("Second frequency:"), m_secondRatio);
    m_form->addRow(tr("Damping ratio:"), m_ratio);
    m_form->addRow(tr("Ground motion:"), m_ground);
    m_form->addRow(tr("Acceleration (x, y, z):"), m_accelerationRow);
    m_form->addRow(tr("Times the function:"), m_groundFunction);
    connect(m_groundFunction, &QPushButton::clicked, this, [this] {
        if (const auto chosen = chooseTimeFunction(this, tr("Ground Motion"), m_function)) {
            m_function = *chosen;
            m_groundFunction->setText(timeFunctionText(m_function));
            check();
        }
    });
}

setup::AnalysisType AnalysisSettingsDialog::chosenType() const
{
    return static_cast<AnalysisType>(m_type->currentData().toInt());
}

void AnalysisSettingsDialog::typeChanged()
{
    const AnalysisType type = chosenType();
    // Only the options that count are shown.
    const auto show = [this](QWidget* field, bool shown) {
        field->setEnabled(shown);
        m_form->setRowVisible(field, shown);
    };
    const bool second = type == AnalysisType::SecondOrder;
    show(m_tolerance, second);
    show(m_iterations, second);
    show(m_modes, type == AnalysisType::Buckling);
    show(m_frequencies, type == AnalysisType::Modal);
    const bool transient = type == AnalysisType::Transient;
    show(m_mass, type == AnalysisType::Modal || transient);
    if (auto* label = qobject_cast<QLabel*>(m_form->labelForField(m_mass))) {
        label->setText(transient ? tr("&Mass:") : tr("Mass (mo&dal):"));
    }

    const bool modal = dataOf<IntegrationChoice>(m_method) == IntegrationChoice::Modal;
    for (QWidget* field : std::initializer_list<QWidget*>{
             m_method, m_duration, m_step, m_outputEvery, m_initial, m_damping, m_ground}) {
        show(field, transient);
    }
    show(m_newmarkBeta, transient && !modal);
    show(m_newmarkGamma, transient && !modal);
    show(m_transientModes, transient && modal);
    // REQ-034-04: a ratio of the modes only with the modal superposition.
    if (auto* choices = qobject_cast<QStandardItemModel*>(m_damping->model())) {
        choices->item(static_cast<int>(DampingChoice::ModalRatio))->setEnabled(modal);
    }
    const auto damping = dataOf<DampingChoice>(m_damping);
    show(m_alpha, transient && damping == DampingChoice::Coefficients);
    show(m_beta, transient && damping == DampingChoice::Coefficients);
    show(m_firstRatio, transient && damping == DampingChoice::TwoRatios);
    show(m_secondRatio, transient && damping == DampingChoice::TwoRatios);
    show(m_ratio, transient && damping == DampingChoice::ModalRatio);
    show(m_accelerationRow, transient && m_ground->isChecked());
    show(m_groundFunction, transient && m_ground->isChecked());

    const bool direct = dataOf<setup::SolverChoice>(m_solver) == setup::SolverChoice::Direct;
    show(m_solverTolerance, !direct);
    show(m_solverIterations, !direct);
    show(m_gpu, !direct);
    check();
}

void AnalysisSettingsDialog::check()
{
    const QString wrong = problem();
    m_buttons->button(QDialogButtonBox::Ok)->setEnabled(wrong.isEmpty());
    const QString text =
        wrong.isEmpty() && chosenType() == AnalysisType::Transient ? transientInfo() : wrong;
    m_status->setStyleSheet(wrong.isEmpty() ? QString() : QStringLiteral("color: #d04040;"));
    m_status->setText(text);
    m_form->setRowVisible(m_status, !text.isEmpty());
    fitHeight();
}

// The height follows the rows shown.
void AnalysisSettingsDialog::fitHeight()
{
    m_form->activate();
    const int width = std::max({kWidth, this->width(), m_form->minimumSize().width()});
    const int height =
        m_form->hasHeightForWidth() ? m_form->totalHeightForWidth(width) : sizeHint().height();
    resize(width, height);
}

QString AnalysisSettingsDialog::problem() const
{
    const AnalysisType type = chosenType();
    if ((type == AnalysisType::SecondOrder && !m_tolerance->hasAcceptableInput()) ||
        (dataOf<setup::SolverChoice>(m_solver) != setup::SolverChoice::Direct &&
         !m_solverTolerance->hasAcceptableInput())) {
        return tr("The tolerance must be from %1 to %2.")
            .arg(QString::number(kMinTolerance), QString::number(kMaxTolerance));
    }
    return type == AnalysisType::Transient ? transientProblem() : QString();
}

QString AnalysisSettingsDialog::transientProblem() const
{
    const auto duration = numberOf(m_duration);
    const auto step = numberOf(m_step);
    if (!step || *step <= 0.0) {
        return tr("The time step must be a number above zero, with a point for the decimals.");
    }
    if (!duration || *duration < *step) {
        return tr("The duration must be a number, at least a time step.");
    }
    if (stepsOf(*duration, *step) > static_cast<double>(core::kMaxTimeSteps)) {
        return tr("More than %1 steps: make the time step longer or the duration shorter.")
            .arg(static_cast<qlonglong>(core::kMaxTimeSteps));
    }
    const bool modal = dataOf<IntegrationChoice>(m_method) == IntegrationChoice::Modal;
    if (!modal && !stable(numberOf(m_newmarkBeta), numberOf(m_newmarkGamma))) {
        return tr("Newmark needs 2β ≥ γ ≥ 1/2 to be stable with any time step.");
    }
    switch (dataOf<DampingChoice>(m_damping)) {
    case DampingChoice::None:
        break;
    case DampingChoice::Coefficients:
        if (numberOf(m_alpha).value_or(-1.0) < 0.0 || numberOf(m_beta).value_or(-1.0) < 0.0) {
            return tr("The coefficients α and β of the damping must be numbers, zero or above.");
        }
        break;
    case DampingChoice::TwoRatios: {
        const double f1 = numberOf(m_frequency1).value_or(0.0);
        const double f2 = numberOf(m_frequency2).value_or(0.0);
        if (f1 <= 0.0 || f2 <= 0.0 || f1 == f2) {
            return tr("The two frequencies of the damping must be above zero and different.");
        }
        const auto z1 = numberOf(m_ratio1);
        const auto z2 = numberOf(m_ratio2);
        if (!isRatio(z1) || !isRatio(z2)) {
            return tr("A damping ratio must be a number from 0 to less than 1 (0.05 is 5%).");
        }
        const auto [alpha, beta] = rayleigh(f1, *z1, f2, *z2);
        if (alpha < 0.0 || beta < 0.0) {
            return tr("These two damping ratios are too different for these frequencies: they "
                      "need a negative coefficient (α = %1, β = %2).")
                .arg(QString::number(alpha, 'g', 4), QString::number(beta, 'g', 4));
        }
        break;
    }
    case DampingChoice::ModalRatio:
        if (!modal) {
            return tr("The same damping ratio in every mode needs the modal superposition.");
        }
        if (!isRatio(numberOf(m_ratio))) {
            return tr("A damping ratio must be a number from 0 to less than 1 (0.05 is 5%).");
        }
        break;
    }
    if (m_ground->isChecked()) {
        const auto numbers = [this](const auto& test) {
            return std::ranges::count_if(m_acceleration, [&](const QLineEdit* line) {
                const auto value = numberOf(line);
                return value && test(*value);
            });
        };
        if (numbers([](double) { return true; }) != 3) {
            return tr("The three components of the acceleration of the base must be numbers.");
        }
        if (numbers([](double value) { return value != 0.0; }) == 0) {
            return tr("The acceleration of the base is zero: give its direction and value.");
        }
        if (const QString wrong = timeFunctionProblem(m_function); !wrong.isEmpty()) {
            return tr("The function of the ground motion: %1").arg(wrong);
        }
    }
    return {};
}

// What the options, which are valid, give.
QString AnalysisSettingsDialog::transientInfo() const
{
    const setup::TransientSettings s = transient();
    const auto steps = static_cast<std::int64_t>(stepsOf(s.duration, s.step));
    const std::int64_t kept = (steps + s.outputEvery - 1) / s.outputEvery + 1;
    QStringList lines{tr("%1 steps, %2 instants kept.")
                          .arg(static_cast<qlonglong>(steps))
                          .arg(static_cast<qlonglong>(kept))};
    if (s.damping == DampingChoice::TwoRatios) {
        const auto [alpha, beta] = rayleigh(s.frequency1, s.ratio1, s.frequency2, s.ratio2);
        lines << tr("Damping: α = %1 1/s, β = %2 s.")
                     .arg(QString::number(alpha, 'g', 4), QString::number(beta, 'g', 4));
    }
    if (s.groundMotion) {
        lines << tr("The results are relative to the base.");
    }
    return lines.join(QLatin1Char(' '));
}

setup::TransientSettings AnalysisSettingsDialog::transient() const
{
    setup::TransientSettings s = m_settings.transient;
    s.method = dataOf<IntegrationChoice>(m_method);
    s.initial = dataOf<InitialChoice>(m_initial);
    s.damping = dataOf<DampingChoice>(m_damping);
    s.outputEvery = m_outputEvery->value();
    s.modes = m_transientModes->value();
    // Each group only when it is valid: an invalid one is hidden, or OK is
    // disabled. A project never gets one, even of an option not chosen: it
    // could not be opened again.
    const auto duration = numberOf(m_duration);
    const auto step = numberOf(m_step);
    if (duration && step && *step > 0.0 && *duration >= *step &&
        stepsOf(*duration, *step) <= static_cast<double>(core::kMaxTimeSteps)) {
        s.duration = *duration;
        s.step = *step;
    }
    const auto newmarkBeta = numberOf(m_newmarkBeta);
    const auto newmarkGamma = numberOf(m_newmarkGamma);
    if (stable(newmarkBeta, newmarkGamma)) {
        s.newmarkBeta = newmarkBeta.value_or(s.newmarkBeta);
        s.newmarkGamma = newmarkGamma.value_or(s.newmarkGamma);
    }
    const auto positive = [](const QLineEdit* line, bool zero, double& value) {
        const auto typed = numberOf(line);
        if (typed && (*typed > 0.0 || (zero && *typed == 0.0))) {
            value = *typed;
        }
    };
    positive(m_alpha, true, s.alpha);
    positive(m_beta, true, s.beta);
    positive(m_frequency1, false, s.frequency1);
    positive(m_frequency2, false, s.frequency2);
    for (const auto& [line, value] : std::initializer_list<std::pair<QLineEdit*, double*>>{
             {m_ratio1, &s.ratio1}, {m_ratio2, &s.ratio2}, {m_ratio, &s.ratio}}) {
        const auto typed = numberOf(line);
        if (isRatio(typed)) {
            *value = typed.value_or(*value);
        }
    }
    s.groundMotion = m_ground->isChecked();
    const double factor = setup::conversionFactor(setup::UnitSystem::NewtonMetre, m_units,
                                                  setup::quantity::kAcceleration);
    for (int k = 0; k < 3; ++k) {
        const QLineEdit* line = m_acceleration.at(static_cast<std::size_t>(k));
        const auto typed = numberOf(line);
        // The value that was not touched stays as it is, without rounding.
        if (typed && line->text() != formatNumber(s.groundAcceleration[k] * factor)) {
            s.groundAcceleration[k] = *typed / factor;
        }
    }
    s.groundFunction =
        core::checkTimeFunction(m_function).empty() ? m_function : core::TimeFunction{};
    return s;
}

setup::AnalysisSettings AnalysisSettingsDialog::settings() const
{
    setup::AnalysisSettings s = m_settings;
    s.type = chosenType();
    bool ok = false;
    const double tolerance = QLocale::c().toDouble(m_tolerance->text(), &ok);
    if (ok && m_tolerance->hasAcceptableInput()) {
        s.tolerance = tolerance;
    }
    s.maxIterations = m_iterations->value();
    s.modes = m_modes->value();
    s.frequencies = m_frequencies->value();
    s.mass = dataOf<setup::MassChoice>(m_mass);
    s.solver = dataOf<setup::SolverChoice>(m_solver);
    const double solverTolerance = QLocale::c().toDouble(m_solverTolerance->text(), &ok);
    if (ok && m_solverTolerance->hasAcceptableInput()) {
        s.solverTolerance = solverTolerance;
    }
    s.solverIterations = m_solverIterations->value();
    s.gpu = dataOf<setup::GpuChoice>(m_gpu);
    s.transient = transient();
    return s;
}

} // namespace fem::app
