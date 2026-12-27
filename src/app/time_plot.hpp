#pragma once

// Feature 034 (REQ-034-16; design 034 §2): a curve in time drawn with
// QPainter: axes with round ticks, the largest value marked, a cursor at the
// instant shown, and a click or a drag that chooses the instant.

#include <QPointF>
#include <QRectF>
#include <QString>
#include <QWidget>

#include <optional>
#include <vector>

namespace fem::app {

// Multiples of 1, 2 or 5 times a power of ten, about `wanted` of them, that
// enclose [min, max] (min < max); an empty or invalid range is widened.
[[nodiscard]] std::vector<double> roundTicks(double min, double max, int wanted);

class TimePlot : public QWidget
{
    Q_OBJECT

public:
    explicit TimePlot(QWidget* parent = nullptr);

    // The times increase, one value for each; `title` names the values with
    // their unit, `unit` follows the largest one.
    void setCurve(std::vector<double> times, std::vector<double> values, const QString& title,
                  const QString& unit);
    void clear();
    // The instant shown: the vertical line.
    void setCursorAt(int instant);
    [[nodiscard]] int cursorAt() const noexcept { return m_cursor; }

    // The instant nearest to a place of the widget (-1 without a curve), and
    // the place of an instant.
    [[nodiscard]] int instantAt(const QPointF& place) const;
    [[nodiscard]] QPointF placeOf(int instant) const;

    [[nodiscard]] QSize sizeHint() const override;
    [[nodiscard]] QSize minimumSizeHint() const override;

signals:
    void instantClicked(int instant);

protected:
    void paintEvent(QPaintEvent* event) override;
    void mousePressEvent(QMouseEvent* event) override;
    void mouseMoveEvent(QMouseEvent* event) override;

private:
    // The axes for the size of the widget: where the curve goes, and what
    // the axes span.
    struct Axes
    {
        QRectF area;
        std::vector<double> xTicks;
        std::vector<double> yTicks;
        double xMin = 0.0;
        double xMax = 1.0;
        double yMin = 0.0;
        double yMax = 1.0;

        [[nodiscard]] QPointF place(double x, double y) const;
    };
    [[nodiscard]] Axes axes() const;
    void choose(const QPointF& place);

    std::vector<double> m_times;
    std::vector<double> m_values;
    QString m_title;
    QString m_unit;
    double m_min = 0.0; // of the finite values
    double m_max = 0.0;
    std::optional<std::size_t> m_largest;
    int m_cursor = 0;
};

} // namespace fem::app
