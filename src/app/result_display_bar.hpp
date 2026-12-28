#pragma once

// Feature 012 (design §3, §4; REQ-012-01, 06, 07, 09, 11, 12, 15, 16, 17):
// the options of the display of a result, at the top of the Results dock:
// shown in the viewport, the quantity (or none), the factor, the deformed
// and the original shape, the bands, a fixed range, the reactions, the
// extremes and the animation. Feature 013 (REQ-013-01, 04, 05): the force
// diagram, its factor and its values.

#include "result_display_settings.hpp"

#include <fem/core/result_sampling.hpp>

#include <QWidget>

#include <vector>

class QCheckBox;
class QComboBox;
class QDoubleSpinBox;
class QLabel;
class QSlider;
class QSpinBox;
class QToolButton;

namespace fem::app {

class ResultDisplayBar : public QWidget
{
    Q_OBJECT

public:
    explicit ResultDisplayBar(QWidget* parent = nullptr);

    // The settings shown (no signal).
    void setSettings(const ResultDisplaySettings& settings);
    [[nodiscard]] const ResultDisplaySettings& settings() const noexcept { return m_settings; }
    // REQ-012-09: the quantities of the result shown; the one chosen stays
    // chosen when it is among them. REQ-024-17: named as axisymmetric ones
    // (σr, σz...) when `axisymmetric`.
    void setQuantities(const std::vector<core::ResultQuantity>& quantities,
                       bool axisymmetric = false);
    // REQ-035-10: the side of the shells is offered for a result with them.
    void setSidesAvailable(bool available);
    // REQ-012-01: whether the display is on, and whether there is a result.
    void setShownState(bool shown);
    void setAvailable(bool available);
    // REQ-013-01: no diagram in a buckling mode.
    void setDiagramAvailable(bool available);
    // REQ-034-15: the swing of the deformed shape, not offered for the
    // instants of a transient result, which have their own playback.
    void setSwingAvailable(bool available);
    // REQ-025-23: whether the result shown has 3D elements to cut, and their
    // extent along the axis of the cut, which the position spans.
    void setCutRange(bool available, double min, double max);

signals:
    void settingsChanged(const fem::app::ResultDisplaySettings& settings);
    void shownRequested(bool shown);

private:
    void edited();
    void showSettings();
    void cutSlid(int value);
    void cutValueEdited();

    ResultDisplaySettings m_settings;
    QCheckBox* m_shown = nullptr;
    QComboBox* m_quantity = nullptr;
    QComboBox* m_scaleMode = nullptr;
    QDoubleSpinBox* m_userScale = nullptr;
    QCheckBox* m_deformed = nullptr;
    QCheckBox* m_original = nullptr;
    QSpinBox* m_bands = nullptr;
    QCheckBox* m_fixed = nullptr;
    QDoubleSpinBox* m_min = nullptr;
    QDoubleSpinBox* m_max = nullptr;
    QCheckBox* m_reactions = nullptr;
    QCheckBox* m_extremes = nullptr;
    QToolButton* m_play = nullptr;
    QDoubleSpinBox* m_period = nullptr;
    QComboBox* m_diagram = nullptr;
    QComboBox* m_diagramScaleMode = nullptr;
    QDoubleSpinBox* m_diagramUserScale = nullptr;
    QCheckBox* m_diagramLabels = nullptr;
    // REQ-024-18: nodal averages or per element, for the 2D quantities.
    QComboBox* m_averaging = nullptr;
    // REQ-035-10: the top, the middle or the bottom of the shells.
    QLabel* m_sideLabel = nullptr;
    QComboBox* m_side = nullptr;
    bool m_sidesAvailable = false;
    bool m_diagramAvailable = true;
    bool m_swingAvailable = true;
    // REQ-025-23: the cut plane: its axis, its position (by dragging or by
    // value) and its side.
    QComboBox* m_cutAxis = nullptr;
    QSlider* m_cutSlider = nullptr;
    QDoubleSpinBox* m_cutValue = nullptr;
    QToolButton* m_cutFlip = nullptr;
    bool m_cutAvailable = false;
    double m_cutMin = 0.0;
    double m_cutMax = 1.0;
};

} // namespace fem::app
