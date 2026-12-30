#pragma once

#include <fem/setup/analysis_settings.hpp>
#include <fem/setup/units.hpp>

#include <QDialog>

#include <array>

class QCheckBox;
class QComboBox;
class QDialogButtonBox;
class QFormLayout;
class QLabel;
class QLineEdit;
class QPushButton;
class QSpinBox;

namespace fem::app {

// REQ-011-01: Analysis > Settings: the type of the analysis and the options
// of each type (the tolerance and iterations of the second order, the modes
// of the buckling). REQ-025-17: the linear solver (automatic, direct or
// iterative) with the tolerance and maximum iterations of the iterative one.
// REQ-033-11: the number of frequencies and the mass of the modal analysis.
// REQ-034-14: the options of the transient analysis. Only the options of the
// type chosen are shown, and OK waits for valid ones, saying what is wrong.
class AnalysisSettingsDialog : public QDialog
{
    Q_OBJECT

public:
    // The acceleration of the base is shown in `units` (kept in m/s^2).
    explicit AnalysisSettingsDialog(const setup::AnalysisSettings& settings,
                                    QWidget* parent = nullptr,
                                    setup::UnitSystem units = setup::UnitSystem::NewtonMetre);

    // An option that is not valid, which can only be one of another type or
    // method, is the one given.
    [[nodiscard]] setup::AnalysisSettings settings() const;
    // What is wrong with the options shown; empty when OK is enabled.
    [[nodiscard]] QString problem() const;

private:
    [[nodiscard]] setup::AnalysisType chosenType() const;
    void addTransientRows();
    [[nodiscard]] setup::TransientSettings transient() const;
    [[nodiscard]] QString transientProblem() const;
    [[nodiscard]] QString transientInfo() const;
    void typeChanged();
    void check();
    void fitHeight();

    setup::AnalysisSettings m_settings;
    setup::UnitSystem m_units;
    QFormLayout* m_form = nullptr;
    QComboBox* m_type = nullptr;
    QLineEdit* m_tolerance = nullptr;
    QSpinBox* m_iterations = nullptr;
    QSpinBox* m_modes = nullptr;
    // Feature 034, the transient analysis.
    QComboBox* m_method = nullptr;
    QLineEdit* m_duration = nullptr;
    QLineEdit* m_step = nullptr;
    QSpinBox* m_outputEvery = nullptr;
    QComboBox* m_initial = nullptr;
    QLineEdit* m_newmarkBeta = nullptr;
    QLineEdit* m_newmarkGamma = nullptr;
    QSpinBox* m_transientModes = nullptr;
    QComboBox* m_damping = nullptr;
    QLineEdit* m_alpha = nullptr;
    QLineEdit* m_beta = nullptr;
    QWidget* m_firstRatio = nullptr; // the row of a frequency and its ratio
    QLineEdit* m_frequency1 = nullptr;
    QLineEdit* m_ratio1 = nullptr;
    QWidget* m_secondRatio = nullptr;
    QLineEdit* m_frequency2 = nullptr;
    QLineEdit* m_ratio2 = nullptr;
    QLineEdit* m_ratio = nullptr;
    QCheckBox* m_ground = nullptr;
    QWidget* m_accelerationRow = nullptr;
    std::array<QLineEdit*, 3> m_acceleration{};
    QPushButton* m_groundFunction = nullptr;
    core::TimeFunction m_function; // of the motion of the base
    QSpinBox* m_frequencies = nullptr;
    QComboBox* m_mass = nullptr;
    QComboBox* m_solver = nullptr;
    QLineEdit* m_solverTolerance = nullptr;
    QSpinBox* m_solverIterations = nullptr;
    QComboBox* m_gpu = nullptr; // REQ-038-10
    QLabel* m_status = nullptr;
    QDialogButtonBox* m_buttons = nullptr;
};

} // namespace fem::app
