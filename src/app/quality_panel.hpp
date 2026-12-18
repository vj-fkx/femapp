#pragma once

// Feature 023 (design §5.4; REQ-023-13, 14, 16): the contents of the Mesh
// Quality dock: the metric, its limit, the histogram, the statistics and the
// Select Poor and Zoom to Worst buttons.

#include <QWidget>

class QComboBox;
class QLabel;
class QLineEdit;
class QPushButton;

namespace fem::app {

class QualityController;
class QualityHistogram;

class QualityPanel : public QWidget
{
    Q_OBJECT

public:
    explicit QualityPanel(QualityController* controller, QWidget* parent = nullptr);

    // The bins of the histogram (REQ-023-13).
    static constexpr int kBins = 20;

    // For tests.
    [[nodiscard]] QComboBox* metricBox() const noexcept { return m_metric; }
    // The limit of the area elements (of the volume ones when the mesh has
    // none); the second, of the volume elements, shown for the angles when
    // the mesh has both.
    [[nodiscard]] QLineEdit* limitEdit() const noexcept { return m_limit; }
    [[nodiscard]] QLineEdit* volumeLimitEdit() const noexcept { return m_volumeLimit; }
    [[nodiscard]] QualityHistogram* histogram() const noexcept { return m_histogram; }
    [[nodiscard]] QPushButton* selectPoorButton() const noexcept { return m_selectPoor; }
    [[nodiscard]] QPushButton* zoomToWorstButton() const noexcept { return m_zoomToWorst; }
    // The statistics, or the message without area or volume elements.
    [[nodiscard]] QLabel* statsLabel() const noexcept { return m_stats; }

private:
    void refresh();
    // A limit typed: kept, or the field shows the current one again.
    void editLimit(QLineEdit* edit, int dimension);

    QualityController* m_controller = nullptr;
    QComboBox* m_metric = nullptr;
    QLabel* m_limitLabel = nullptr;
    QLineEdit* m_limit = nullptr;
    QLabel* m_volumeLimitLabel = nullptr;
    QLineEdit* m_volumeLimit = nullptr;
    QualityHistogram* m_histogram = nullptr;
    QLabel* m_stats = nullptr;
    QPushButton* m_selectPoor = nullptr;
    QPushButton* m_zoomToWorst = nullptr;
};

} // namespace fem::app
