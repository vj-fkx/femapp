#include "drafting_settings_dialog.hpp"

#include <QCheckBox>
#include <QComboBox>
#include <QDialogButtonBox>
#include <QDoubleSpinBox>
#include <QFormLayout>
#include <QGridLayout>
#include <QGroupBox>
#include <QLocale>
#include <QVBoxLayout>

#include <cmath>

namespace fem::app {

namespace {

constexpr double kMinStep = 1e-6;
constexpr double kMaxStep = 1e9;
constexpr int kStepDecimals = 6;
constexpr double kMinAperture = 2.0;
constexpr double kMaxAperture = 50.0;
constexpr double kFullTurn = 360.0;
// REQ-016-18: the increments offered.
constexpr std::array kIncrements = {90.0, 45.0, 30.0, 22.5, 18.0, 15.0, 10.0, 5.0};
constexpr int kModeColumns = 2;

} // namespace

DraftingSettingsDialog::DraftingSettingsDialog(const geom::DraftingSettings& settings,
                                               QWidget* parent)
    : QDialog(parent)
    // NOLINTBEGIN(cppcoreguidelines-owning-memory): owned by their Qt parent.
    , m_gridStep(new QDoubleSpinBox(this))
    , m_aperture(new QDoubleSpinBox(this))
    , m_increment(new QComboBox(this))
    // NOLINTEND(cppcoreguidelines-owning-memory)
    , m_givenIncrement(settings.polarIncrementDeg)
{
    setWindowTitle(tr("Drafting Settings"));

    m_gridStep->setRange(kMinStep, kMaxStep);
    m_gridStep->setDecimals(kStepDecimals);
    m_gridStep->setValue(settings.gridStep);
    m_aperture->setRange(kMinAperture, kMaxAperture);
    m_aperture->setDecimals(0);
    m_aperture->setSuffix(tr(" px"));
    m_aperture->setValue(settings.aperturePx);

    // REQ-016-18: a listed increment or a typed one.
    const QLocale locale;
    m_increment->setEditable(true);
    m_increment->setInsertPolicy(QComboBox::NoInsert);
    for (const double increment : kIncrements) {
        m_increment->addItem(locale.toString(increment, 'g', 6));
    }
    m_increment->setCurrentText(locale.toString(settings.polarIncrementDeg, 'g', 10));

    // NOLINTBEGIN(cppcoreguidelines-owning-memory): owned by their Qt parent.
    auto* layout = new QVBoxLayout(this);
    auto* form = new QFormLayout;
    auto* modesBox = new QGroupBox(tr("Object snap modes"), this);
    auto* modesGrid = new QGridLayout(modesBox);
    auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, this);
    // NOLINTEND(cppcoreguidelines-owning-memory)
    form->addRow(tr("Grid snap &step:"), m_gridStep);
    form->addRow(tr("Object snap &aperture:"), m_aperture);
    form->addRow(tr("&Polar increment (degrees):"), m_increment);

    // REQ-016-17: in the order of SnapMode.
    const std::array<QString, geom::kSnapModes> texts = {
        tr("&Endpoint"),      tr("&Midpoint"), tr("&Intersection"), tr("&Center"),
        tr("Pe&rpendicular"), tr("&Tangent"),  tr("&Nearest"),
    };
    for (std::size_t i = 0; i < geom::kSnapModes; ++i) {
        // NOLINTNEXTLINE(cppcoreguidelines-owning-memory): owned by the group.
        auto* box = new QCheckBox(texts.at(i), modesBox);
        box->setChecked(settings.modes.at(i));
        const auto index = static_cast<int>(i);
        modesGrid->addWidget(box, index / kModeColumns, index % kModeColumns);
        m_modes.at(i) = box;
    }

    layout->addLayout(form);
    layout->addWidget(modesBox);
    layout->addWidget(buttons);
    connect(buttons, &QDialogButtonBox::accepted, this, &QDialog::accept);
    connect(buttons, &QDialogButtonBox::rejected, this, &QDialog::reject);
}

double DraftingSettingsDialog::gridStep() const
{
    return m_gridStep->value();
}

double DraftingSettingsDialog::aperturePx() const
{
    return m_aperture->value();
}

std::array<bool, geom::kSnapModes> DraftingSettingsDialog::modes() const
{
    std::array<bool, geom::kSnapModes> on{};
    for (std::size_t i = 0; i < geom::kSnapModes; ++i) {
        on.at(i) = m_modes.at(i)->isChecked();
    }
    return on;
}

double DraftingSettingsDialog::polarIncrementDeg() const
{
    return parseIncrement(m_increment->currentText()).value_or(m_givenIncrement);
}

std::optional<double> DraftingSettingsDialog::parseIncrement(const QString& text)
{
    const QString trimmed = text.trimmed();
    bool ok = false;
    double value = QLocale().toDouble(trimmed, &ok);
    if (!ok) {
        value = QLocale::c().toDouble(trimmed, &ok);
    }
    if (!ok || !std::isfinite(value) || value <= 0.0 || value > kFullTurn) {
        return std::nullopt;
    }
    return value;
}

} // namespace fem::app
