#include "selection_overlay.hpp"

#include <QColor>
#include <QPainter>
#include <QPainterPath>
#include <QPen>
#include <QPolygonF>

#include <algorithm>
#include <cmath>

namespace fem::render {

namespace {

const QColor kWindowColor(70, 140, 255);
const QColor kCrossingColor(80, 200, 110);
const QColor kSnapColor(255, 220, 60);
const QColor kPolarColor(120, 200, 255);
const QColor kBoxColor(40, 44, 52, 230);
const QColor kBoxBorder(110, 120, 135);
const QColor kActiveBorder(120, 200, 255);
const QColor kTypedText(240, 240, 240);
const QColor kCursorText(150, 155, 165);
const QColor kLockColor(255, 220, 60);
constexpr double kBoxPaddingPx = 4.0;
constexpr double kBoxGapPx = 4.0;
constexpr double kMinBoxWidthPx = 48.0;
constexpr double kDynamicOffsetPx = 18.0;
constexpr int kFillAlpha = 40;
constexpr double kSnapHalfSizePx = 5.0;
constexpr double kMarkerLabelOffsetPx = 10.0;

} // namespace

SelectionOverlay::SelectionOverlay(QWidget* parent)
    : QWidget(parent)
{
    setAttribute(Qt::WA_TransparentForMouseEvents);
    setAttribute(Qt::WA_NoSystemBackground);
    setAttribute(Qt::WA_TranslucentBackground);
    hide();
}

void SelectionOverlay::showRect(const QRect& rect, bool crossing)
{
    m_rect = rect.normalized();
    m_crossing = crossing;
    refresh();
}

void SelectionOverlay::hideRect()
{
    m_rect.reset();
    refresh();
}

void SelectionOverlay::showSnap(const QPointF& pixel, geom::SnapMode mode, const QString& label)
{
    m_snap = Snap{.pixel = pixel, .mode = mode, .label = label};
    refresh();
}

void SelectionOverlay::hideSnap()
{
    if (m_snap) {
        m_snap.reset();
        refresh();
    }
}

void SelectionOverlay::showPolar(const QPointF& from, const QPointF& to, const QString& label)
{
    m_polar = Polar{.from = from, .to = to, .label = label};
    refresh();
}

void SelectionOverlay::hidePolar()
{
    if (m_polar) {
        m_polar.reset();
        refresh();
    }
}

void SelectionOverlay::showDynamic(const QPointF& cursor, const QString& prompt,
                                   const std::vector<DynamicBox>& boxes)
{
    m_dynamic = Dynamic{.cursor = cursor, .prompt = prompt, .boxes = boxes};
    refresh();
}

void SelectionOverlay::hideDynamic()
{
    if (m_dynamic) {
        m_dynamic.reset();
        refresh();
    }
}

void SelectionOverlay::refresh()
{
    if (!m_rect && !m_snap && !m_polar && !m_dynamic) {
        hide();
        return;
    }
    if (parentWidget() != nullptr) {
        setGeometry(parentWidget()->rect());
    }
    show();
    raise();
    update();
}

void SelectionOverlay::paintEvent(QPaintEvent* /*event*/)
{
    QPainter painter(this);
    if (m_rect) {
        const QColor color = m_crossing ? kCrossingColor : kWindowColor;
        QColor fill = color;
        fill.setAlpha(kFillAlpha);
        QPen pen(color);
        pen.setWidth(1);
        pen.setStyle(m_crossing ? Qt::DashLine : Qt::SolidLine);
        painter.setPen(pen);
        painter.setBrush(fill);
        painter.drawRect(m_rect->adjusted(0, 0, -1, -1));
    }
    if (m_polar) {
        painter.setRenderHint(QPainter::Antialiasing);
        QPen pen(kPolarColor);
        pen.setWidthF(1.0);
        pen.setStyle(Qt::DashLine);
        painter.setPen(pen);
        // Through the cursor to the edge of the view.
        const QPointF direction = m_polar->to - m_polar->from;
        const double length = std::hypot(direction.x(), direction.y());
        const double reach = std::hypot(width(), height());
        const QPointF end = length > 0.0 ? m_polar->to + direction * (reach / length) : m_polar->to;
        painter.drawLine(m_polar->from, end);
        painter.setPen(kPolarColor);
        painter.drawText(m_polar->to + QPointF(kMarkerLabelOffsetPx, kMarkerLabelOffsetPx + 10.0),
                         m_polar->label);
    }
    if (m_snap) {
        painter.setRenderHint(QPainter::Antialiasing);
        QPen pen(kSnapColor);
        pen.setWidthF(2.0);
        painter.setPen(pen);
        painter.setBrush(Qt::NoBrush);
        const QPointF c = m_snap->pixel;
        painter.drawPath(snapMarkerPath(m_snap->mode, c, kSnapHalfSizePx));
        painter.drawText(c + QPointF(kMarkerLabelOffsetPx, -kMarkerLabelOffsetPx), m_snap->label);
    }
    if (m_dynamic) {
        painter.setRenderHint(QPainter::Antialiasing, false);
        const DynamicInputLayout layout = dynamicInputLayout(
            m_dynamic->cursor, QFontMetricsF(font()), m_dynamic->prompt, m_dynamic->boxes);
        const auto drawBox = [&](const QRectF& rect, const QColor& border) {
            painter.setPen(border);
            painter.setBrush(kBoxColor);
            painter.drawRect(rect.adjusted(0.0, 0.0, -1.0, -1.0));
        };
        if (!m_dynamic->prompt.isEmpty()) {
            drawBox(layout.prompt, kBoxBorder);
            painter.setPen(kTypedText);
            painter.drawText(layout.prompt.adjusted(kBoxPaddingPx, 0.0, -kBoxPaddingPx, 0.0),
                             Qt::AlignVCenter | Qt::AlignLeft, m_dynamic->prompt);
        }
        for (std::size_t i = 0; i < m_dynamic->boxes.size(); ++i) {
            const DynamicBox& box = m_dynamic->boxes.at(i);
            const QRectF& rect = layout.boxes.at(i);
            drawBox(rect, box.active ? kActiveBorder : kBoxBorder);
            painter.setPen(box.typed ? kTypedText : kCursorText);
            painter.drawText(rect.adjusted(kBoxPaddingPx, 0.0, -kBoxPaddingPx, 0.0),
                             Qt::AlignVCenter | Qt::AlignLeft, box.text);
            if (box.locked) {
                // A small mark in the corner of a locked box.
                painter.fillRect(QRectF(rect.right() - 5.0, rect.top() + 1.0, 4.0, 4.0),
                                 kLockColor);
            }
        }
    }
}

DynamicInputLayout dynamicInputLayout(const QPointF& cursor, const QFontMetricsF& metrics,
                                      const QString& prompt, const std::vector<DynamicBox>& boxes)
{
    const double height = metrics.height() + 2.0 * kBoxPaddingPx;
    DynamicInputLayout layout;
    double x = cursor.x() + kDynamicOffsetPx;
    const double y = cursor.y() + kDynamicOffsetPx;
    if (!prompt.isEmpty()) {
        const double width = metrics.horizontalAdvance(prompt) + 2.0 * kBoxPaddingPx;
        layout.prompt = QRectF(x, y, width, height);
        x += width + kBoxGapPx;
    }
    layout.boxes.reserve(boxes.size());
    for (const DynamicBox& box : boxes) {
        const double width =
            std::max(kMinBoxWidthPx, metrics.horizontalAdvance(box.text) + 2.0 * kBoxPaddingPx);
        layout.boxes.emplace_back(x, y, width, height);
        x += width + kBoxGapPx;
    }
    return layout;
}

QPainterPath snapMarkerPath(geom::SnapMode mode, const QPointF& center, double half)
{
    const double x = center.x();
    const double y = center.y();
    const double h = half;
    QPainterPath path;
    switch (mode) {
    case geom::SnapMode::Endpoint:
        path.addRect(QRectF(x - h, y - h, 2 * h, 2 * h));
        break;
    case geom::SnapMode::Midpoint:
        path.addPolygon(QPolygonF(
            {QPointF(x, y - h), QPointF(x + h, y + h), QPointF(x - h, y + h), QPointF(x, y - h)}));
        break;
    case geom::SnapMode::Intersection:
        path.moveTo(x - h, y - h);
        path.lineTo(x + h, y + h);
        path.moveTo(x - h, y + h);
        path.lineTo(x + h, y - h);
        break;
    case geom::SnapMode::Center:
        path.addEllipse(center, h, h);
        break;
    case geom::SnapMode::Perpendicular:
        // An L, with the small square of a right angle in its corner.
        path.moveTo(x - h, y - h);
        path.lineTo(x - h, y + h);
        path.lineTo(x + h, y + h);
        path.moveTo(x - h, y);
        path.lineTo(x, y);
        path.lineTo(x, y + h);
        break;
    case geom::SnapMode::Tangent:
        // A circle under a line that touches it.
        path.addEllipse(QPointF(x, y + 0.25 * h), 0.75 * h, 0.75 * h);
        path.moveTo(x - h, y - 0.5 * h);
        path.lineTo(x + h, y - 0.5 * h);
        break;
    case geom::SnapMode::Nearest:
        // An hourglass: two triangles meeting at the point.
        path.addPolygon(
            QPolygonF({QPointF(x - h, y - h), QPointF(x + h, y - h), QPointF(x - h, y + h),
                       QPointF(x + h, y + h), QPointF(x - h, y - h)}));
        break;
    }
    return path;
}

} // namespace fem::render
