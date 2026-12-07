#pragma once

#include <fem/geom/point_resolver.hpp>

#include <QDialog>

#include <array>
#include <optional>

class QCheckBox;
class QComboBox;
class QDoubleSpinBox;

namespace fem::app {

// REQ-005-19, 22: Tools > Drafting Settings: the grid snap step and the
// object snap aperture. REQ-016-17, 18: the seven snap modes and the polar
// increment.
class DraftingSettingsDialog : public QDialog
{
    Q_OBJECT

public:
    explicit DraftingSettingsDialog(const geom::DraftingSettings& settings,
                                    QWidget* parent = nullptr);

    [[nodiscard]] double gridStep() const;
    [[nodiscard]] double aperturePx() const;
    [[nodiscard]] std::array<bool, geom::kSnapModes> modes() const;
    // The increment chosen or typed; the one given when the text is not a
    // number in (0, 360].
    [[nodiscard]] double polarIncrementDeg() const;

    // The value of a typed increment, in the locale or with a dot.
    [[nodiscard]] static std::optional<double> parseIncrement(const QString& text);

private:
    QDoubleSpinBox* m_gridStep = nullptr;
    QDoubleSpinBox* m_aperture = nullptr;
    QComboBox* m_increment = nullptr;
    std::array<QCheckBox*, geom::kSnapModes> m_modes{};
    double m_givenIncrement = 90.0;
};

} // namespace fem::app
