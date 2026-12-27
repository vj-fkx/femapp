#include "time_plot.hpp"

#include "result_display_settings.hpp"
#include "time_history.hpp"

#include <QFontMetricsF>
#include <QMouseEvent>
#include <QPainter>
#include <QPainterPath>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <iterator>
#include <limits>
#include <utility>

namespace fem::app {

namespace {

constexpr double kGap = 6.0; // between the texts and the axes
constexpr double kDot = 4.0; // the radius of the marks

QColor blend(const QColor& a, const QColor& b, double part)
{
    const auto mix = [part](int x, int y) {
        return static_cast<int>(std::lround(x + part * (y - x)));
    };
    return {mix(a.red(), b.red()), mix(a.green(), b.green()), mix(a.blue(), b.blue())};
}

} // namespace

std::vector<double> roundTicks(double min, double max, int wanted)
{
    if (!std::isfinite(min) || !std::isfinite(max)) {
        min = 0.0;
        max = 1.0;
    }
    if (!(max > min) || max - min < 1e-12 * std::max(std::abs(min), std::abs(max))) {
        const double around = min != 0.0 ? 0.5 * std::abs(min) : 1.0;
        max = min + around;
        min -= around;
    }
    const double rough = (max - min) / std::max(wanted, 1);
    const double power = std::pow(10.0, std::floor(std::log10(rough)));
    double step = 10.0 * power;
    for (const double factor : {1.0, 2.0, 5.0}) {
        if (factor * power >= rough * (1.0 - 1e-9)) {
            step = factor * power;
            break;
        }
    }
    const double first = std::floor(min / step + 1e-9);
    const double last = std::ceil(max / step - 1e-9);
    std::vector<double> ticks;
    const auto count = static_cast<int>(last - first) + 1;
    ticks.reserve(static_cast<std::size_t>(std::max(count, 0)));
    for (int k = 0; k < count; ++k) {
        ticks.push_back((first + k) * step);
    }
    return ticks;
}

TimePlot::TimePlot(QWidget* parent)
    : QWidget(parent)
{
    setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
}

void TimePlot::setCurve(std::vector<double> times, std::vector<double> values, const QString& title,
                        const QString& unit)
{
    m_times = std::move(times);
    m_values = std::move(values);
    m_values.resize(m_times.size(), std::numeric_limits<double>::quiet_NaN());
    m_title = title;
    m_unit = unit;
    m_largest = largestAt(m_values);
    m_min = std::numeric_limits<double>::infinity();
    m_max = -m_min;
    for (const double v : m_values) {
        if (std::isfinite(v)) {
            m_min = std::min(m_min, v);
            m_max = std::max(m_max, v);
        }
    }
    setCursorAt(m_cursor);
    update();
}

void TimePlot::clear()
{
    setCurve({}, {}, {}, {});
}

void TimePlot::setCursorAt(int instant)
{
    m_cursor = std::clamp(instant, 0, std::max(0, static_cast<int>(m_times.size()) - 1));
    update();
}

QSize TimePlot::sizeHint() const
{
    return {480, 220};
}

QSize TimePlot::minimumSizeHint() const
{
    return {200, 120};
}

QPointF TimePlot::Axes::place(double x, double y) const
{
    return {area.left() + area.width() * (x - xMin) / (xMax - xMin),
            area.bottom() - area.height() * (y - yMin) / (yMax - yMin)};
}

TimePlot::Axes TimePlot::axes() const
{
    Axes out;
    const QFontMetricsF metrics(font());
    const double line = metrics.height();
    // The title above, the times and their title below.
    const double top = 1.5 * line + 2.0 * kGap;
    const double bottom = height() - 2.0 * line - 2.5 * kGap;
    const double tall = std::max(bottom - top, 1.0);
    out.yTicks = roundTicks(m_min, m_max, std::clamp(static_cast<int>(tall / (2.2 * line)), 2, 8));
    out.yMin = out.yTicks.front();
    out.yMax = out.yTicks.back();
    double widest = 0.0;
    for (const double tick : out.yTicks) {
        widest = std::max(widest, metrics.horizontalAdvance(formatResult(tick)));
    }
    const double left = widest + 2.0 * kGap;
    const double right = width() - 3.0 * kGap;
    out.area = QRectF(QPointF(left, top), QPointF(std::max(right, left + 1.0), top + tall));
    // The curve fills the width: the ticks inside its times only.
    out.xMin = m_times.empty() ? 0.0 : m_times.front();
    out.xMax = m_times.empty() ? 1.0 : m_times.back();
    if (!(out.xMax > out.xMin)) {
        out.xMax = out.xMin + 1.0;
    }
    const double label = metrics.horizontalAdvance(QStringLiteral("0.0000")) + 4.0 * kGap;
    out.xTicks = roundTicks(out.xMin, out.xMax,
                            std::clamp(static_cast<int>(out.area.width() / label), 1, 10));
    const double slack = 1e-9 * (out.xMax - out.xMin);
    std::erase_if(out.xTicks,
                  [&](double t) { return t < out.xMin - slack || t > out.xMax + slack; });
    return out;
}

int TimePlot::instantAt(const QPointF& place) const
{
    if (m_times.empty()) {
        return -1;
    }
    const Axes a = axes();
    const double time = a.xMin + (a.xMax - a.xMin) * (place.x() - a.area.left()) / a.area.width();
    const auto after = std::ranges::lower_bound(m_times, time);
    auto at = static_cast<int>(std::distance(m_times.begin(), after));
    const int last = static_cast<int>(m_times.size()) - 1;
    at = std::min(at, last);
    if (at > 0 && time - m_times[static_cast<std::size_t>(at - 1)] <
                      m_times[static_cast<std::size_t>(at)] - time) {
        --at;
    }
    return at;
}

QPointF TimePlot::placeOf(int instant) const
{
    const auto at = static_cast<std::size_t>(instant);
    if (instant < 0 || at >= m_times.size()) {
        return {};
    }
    return axes().place(m_times[at], m_values[at]);
}

void TimePlot::choose(const QPointF& place)
{
    if (const int instant = instantAt(place); instant >= 0 && instant != m_cursor) {
        setCursorAt(instant);
        emit instantClicked(instant);
    }
}

void TimePlot::mousePressEvent(QMouseEvent* event)
{
    if (event->button() == Qt::LeftButton) {
        choose(event->position());
    }
}

void TimePlot::mouseMoveEvent(QMouseEvent* event)
{
    if ((event->buttons() & Qt::LeftButton) != 0) {
        choose(event->position());
    }
}

void TimePlot::paintEvent(QPaintEvent* /*event*/)
{
    QPainter painter(this);
    const QColor base = palette().color(QPalette::Base);
    const QColor text = palette().color(QPalette::Text);
    painter.fillRect(rect(), base);
    if (m_times.empty()) {
        return;
    }
    painter.setRenderHint(QPainter::Antialiasing);
    const bool dark = base.lightness() < 128;
    const QColor curve = dark ? QColor(0x5a, 0xa2, 0xf0) : QColor(0x1f, 0x6f, 0xc8);
    const QColor muted = blend(base, text, 0.65);
    const QColor grid = blend(base, text, 0.14);
    const Axes a = axes();
    const QFontMetricsF metrics(font());
    const double line = metrics.height();

    // The grid and the ticks.
    for (const double tick : a.yTicks) {
        const double y = a.place(a.xMin, tick).y();
        painter.setPen(QPen(tick == 0.0 ? blend(base, text, 0.4) : grid, 1.0));
        painter.drawLine(QPointF(a.area.left(), y), QPointF(a.area.right(), y));
        painter.setPen(muted);
        painter.drawText(QRectF(0.0, y - line, a.area.left() - kGap, 2.0 * line),
                         Qt::AlignRight | Qt::AlignVCenter, formatResult(tick));
    }
    for (const double tick : a.xTicks) {
        const double x = a.place(tick, a.yMin).x();
        painter.setPen(QPen(grid, 1.0));
        painter.drawLine(QPointF(x, a.area.top()), QPointF(x, a.area.bottom()));
        painter.setPen(muted);
        const QString label = formatResult(tick);
        const double wide = metrics.horizontalAdvance(label);
        // The last one stays inside the widget.
        const double left = std::min(x - 0.5 * wide, width() - wide - 1.0);
        painter.drawText(QPointF(left, a.area.bottom() + kGap + metrics.ascent()), label);
    }
    painter.setPen(text);
    painter.drawText(QRectF(kGap, 0.5 * kGap, width() - 2.0 * kGap, line + kGap),
                     Qt::AlignLeft | Qt::AlignVCenter, m_title);
    painter.setPen(muted);
    painter.drawText(
        QRectF(a.area.left(), a.area.bottom() + line + 1.5 * kGap, a.area.width(), line),
        Qt::AlignCenter, QStringLiteral("t [s]"));

    // The curve: the values are joined by straight lines, none across a
    // value that is not finite. With more instants than pixels, those of a
    // column of pixels by its first, least, largest and last.
    QPainterPath path;
    bool open = false;
    const auto join = [&](const QPointF& at) {
        if (open) {
            path.lineTo(at);
        } else {
            path.moveTo(at);
        }
        open = true;
    };
    const std::size_t count = m_times.size();
    const bool dense = static_cast<double>(count) > 3.0 * a.area.width();
    std::size_t k = 0;
    while (k < count) {
        if (!std::isfinite(m_values[k])) {
            open = false;
            ++k;
            continue;
        }
        const QPointF first = a.place(m_times[k], m_values[k]);
        join(first);
        if (!dense) {
            ++k;
            continue;
        }
        double low = first.y();
        double high = first.y();
        QPointF end = first;
        for (++k; k < count && std::isfinite(m_values[k]); ++k) {
            const QPointF at = a.place(m_times[k], m_values[k]);
            if (at.x() - first.x() >= 1.0) {
                break;
            }
            low = std::min(low, at.y());
            high = std::max(high, at.y());
            end = at;
        }
        join(QPointF(first.x(), low));
        join(QPointF(first.x(), high));
        join(end);
    }
    painter.setBrush(Qt::NoBrush);
    painter.setPen(QPen(curve, dense ? 1.0 : 1.8, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
    painter.drawPath(path);

    // The instant shown.
    const auto cursor = static_cast<std::size_t>(m_cursor);
    const double x = a.place(m_times[cursor], a.yMin).x();
    painter.setPen(QPen(text, 1.0));
    painter.drawLine(QPointF(x, a.area.top()), QPointF(x, a.area.bottom()));
    painter.setPen(QPen(base, 1.5));
    if (std::isfinite(m_values[cursor])) {
        painter.setBrush(text);
        painter.drawEllipse(a.place(m_times[cursor], m_values[cursor]), kDot, kDot);
    }

    // The largest value, with its text on the side with room.
    if (!m_largest) {
        return;
    }
    const QPointF peak = a.place(m_times[*m_largest], m_values[*m_largest]);
    painter.setPen(QPen(curve, 1.8));
    painter.setBrush(base);
    painter.drawEllipse(peak, kDot, kDot);
    const QString label =
        tr("max %1 %2 at %3 s")
            .arg(formatResult(m_values[*m_largest]), m_unit, formatResult(m_times[*m_largest]));
    const QSizeF size(metrics.horizontalAdvance(label) + kGap, line);
    QPointF corner(peak.x() + kDot + kGap, peak.y() - 0.5 * line);
    if (corner.x() + size.width() > a.area.right()) {
        corner.setX(peak.x() - kDot - kGap - size.width());
    }
    corner.setX(std::max(corner.x(), a.area.left() + 1.0));
    corner.setY(std::clamp(corner.y(), a.area.top(), a.area.bottom() - line));
    const QRectF box(corner, size);
    QColor behind = base;
    behind.setAlphaF(0.85F);
    painter.fillRect(box, behind);
    painter.setPen(text);
    painter.drawText(box, Qt::AlignCenter, label);
}

} // namespace fem::app
