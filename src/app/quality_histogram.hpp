#pragma once

// Feature 023 (design §5.4; REQ-023-13, 14; ADR 0022): the histogram of a
// quality metric, painted by hand (no Qt Charts): one bar per bin, the bins
// past the limit in the highlight color, a vertical line at the limit; a
// click on a bar reports its bin.

#include <QWidget>

#include <optional>
#include <vector>

namespace fem::app {

class QualityHistogram : public QWidget
{
    Q_OBJECT

public:
    explicit QualityHistogram(QWidget* parent = nullptr);

    // `counts` of equal bins over [lower, upper]; `limit` drawn as a line
    // when inside; bins past it (below it when `lowerIsWorse`, above it
    // otherwise, by their centre) are painted as poor.
    void setData(std::vector<int> counts, double lower, double upper, std::optional<double> limit,
                 bool lowerIsWorse);
    void clear();

    [[nodiscard]] const std::vector<int>& counts() const noexcept { return m_counts; }
    [[nodiscard]] double lower() const noexcept { return m_lower; }
    [[nodiscard]] double upper() const noexcept { return m_upper; }
    // Whether bin `bin` is painted as poor.
    [[nodiscard]] bool isPoorBin(int bin) const noexcept;
    // The bin under `x` (widget coordinates), or -1.
    [[nodiscard]] int binAt(int x) const noexcept;

    [[nodiscard]] QSize sizeHint() const override;
    [[nodiscard]] QSize minimumSizeHint() const override;

signals:
    // REQ-023-14: a click on a bar.
    void binClicked(int bin);

protected:
    void paintEvent(QPaintEvent* event) override;
    void mousePressEvent(QMouseEvent* event) override;

private:
    [[nodiscard]] QRect plotRect() const;

    std::vector<int> m_counts;
    double m_lower = 0.0;
    double m_upper = 1.0;
    std::optional<double> m_limit;
    bool m_lowerIsWorse = true;
};

} // namespace fem::app
