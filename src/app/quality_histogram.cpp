#include "quality_histogram.hpp"

#include <fem/render/quality_display.hpp>

#include <QMouseEvent>
#include <QPainter>

#include <algorithm>
#include <cmath>
#include <utility>

namespace fem::app {

namespace {

constexpr int kMargin = 4;

QColor colorOf(render::Rgba rgba)
{
    return {static_cast<int>(rgba & 0xFFU), static_cast<int>((rgba >> 8U) & 0xFFU),
            static_cast<int>((rgba >> 16U) & 0xFFU)};
}

} // namespace

QualityHistogram::QualityHistogram(QWidget* parent)
    : QWidget(parent)
{
    setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Preferred);
}

void QualityHistogram::setData(std::vector<int> counts, double lower, double upper,
                               std::optional<double> limit, bool lowerIsWorse)
{
    m_counts = std::move(counts);
    m_lower = lower;
    m_upper = upper;
    m_limit = limit;
    m_lowerIsWorse = lowerIsWorse;
    update();
}

void QualityHistogram::clear()
{
    m_counts.clear();
    m_limit.reset();
    update();
}

bool QualityHistogram::isPoorBin(int bin) const noexcept
{
    const int bins = static_cast<int>(m_counts.size());
    if (!m_limit || bin < 0 || bin >= bins) {
        return false;
    }
    const double width = bins > 0 ? (m_upper - m_lower) / bins : 0.0;
    const double centre = m_lower + (bin + 0.5) * width;
    return m_lowerIsWorse ? centre < *m_limit : centre > *m_limit;
}

QRect QualityHistogram::plotRect() const
{
    return rect().adjusted(kMargin, kMargin, -kMargin, -kMargin);
}

int QualityHistogram::binAt(int x) const noexcept
{
    const QRect plot = plotRect();
    const int bins = static_cast<int>(m_counts.size());
    if (bins == 0 || plot.width() <= 0 || x < plot.left() || x > plot.right()) {
        return -1;
    }
    const int bin = (x - plot.left()) * bins / plot.width();
    return std::clamp(bin, 0, bins - 1);
}

QSize QualityHistogram::sizeHint() const
{
    return {240, 120};
}

QSize QualityHistogram::minimumSizeHint() const
{
    return {120, 60};
}

void QualityHistogram::paintEvent(QPaintEvent* /*event*/)
{
    QPainter painter(this);
    painter.fillRect(rect(), palette().base());
    const QRect plot = plotRect();
    const int bins = static_cast<int>(m_counts.size());
    if (bins == 0 || plot.width() <= 0 || plot.height() <= 0) {
        return;
    }
    const int highest = std::max(1, *std::ranges::max_element(m_counts));
    const QColor poor = colorOf(render::kPoorColor);
    const QColor normal = palette().highlight().color();
    for (int b = 0; b < bins; ++b) {
        const int count = m_counts.at(static_cast<std::size_t>(b));
        if (count == 0) {
            continue;
        }
        const int left = plot.left() + b * plot.width() / bins;
        const int right = plot.left() + (b + 1) * plot.width() / bins;
        // A bin with any element is at least one pixel high.
        const int height = std::max(
            1, static_cast<int>(std::lround(static_cast<double>(count) / highest * plot.height())));
        painter.fillRect(
            QRect(left, plot.bottom() - height + 1, std::max(1, right - left - 1), height),
            isPoorBin(b) ? poor : normal);
    }
    painter.setPen(palette().text().color());
    painter.drawLine(plot.bottomLeft(), plot.bottomRight());
    if (m_limit && m_upper > m_lower && *m_limit >= m_lower && *m_limit <= m_upper) {
        const int x = plot.left() + static_cast<int>(std::lround(
                                        (*m_limit - m_lower) / (m_upper - m_lower) * plot.width()));
        painter.setPen(QPen(poor, 2));
        painter.drawLine(x, plot.top(), x, plot.bottom());
    }
}

void QualityHistogram::mousePressEvent(QMouseEvent* event)
{
    if (event->button() == Qt::LeftButton) {
        const int bin = binAt(static_cast<int>(event->position().x()));
        if (bin >= 0) {
            emit binClicked(bin);
        }
    }
    QWidget::mousePressEvent(event);
}

} // namespace fem::app
