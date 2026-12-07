#pragma once

#include <fem/geom/point_resolver.hpp>
#include <fem/render/viewport.hpp>

#include <QFontMetricsF>
#include <QPainterPath>
#include <QPointF>
#include <QRect>
#include <QString>
#include <QWidget>

#include <optional>
#include <vector>

namespace fem::render {

// Transparent child widget drawn on top of the viewport, in pixels. It never
// takes mouse events. It shows:
// - the window/crossing rectangle (REQ-004-23): solid blue for a window,
//   dashed green for a crossing;
// - the object snap marker and its name (REQ-005-20, REQ-016-17): see
//   snapMarkerPath;
// - the polar tracking line and its distance and angle (REQ-016-18);
// - the prompt and the boxes of the dynamic input (REQ-016-20).
class SelectionOverlay : public QWidget
{
public:
    explicit SelectionOverlay(QWidget* parent);

    // `crossing` selects the dashed green style.
    void showRect(const QRect& rect, bool crossing);
    void hideRect();

    void showSnap(const QPointF& pixel, geom::SnapMode mode, const QString& label);
    void hideSnap();

    // REQ-016-18: a dashed line from `from` through `to` (pixels) to the
    // edge of the view, and `label` near `to`.
    void showPolar(const QPointF& from, const QPointF& to, const QString& label);
    void hidePolar();

    // REQ-016-20: next to `cursor` (pixels); see dynamicInputLayout.
    void showDynamic(const QPointF& cursor, const QString& prompt,
                     const std::vector<DynamicBox>& boxes);
    void hideDynamic();

protected:
    void paintEvent(QPaintEvent* event) override;

private:
    void refresh();

    std::optional<QRect> m_rect;
    bool m_crossing = false;
    struct Snap
    {
        QPointF pixel;
        geom::SnapMode mode = geom::SnapMode::Endpoint;
        QString label;
    };
    std::optional<Snap> m_snap;
    struct Polar
    {
        QPointF from;
        QPointF to;
        QString label;
    };
    std::optional<Polar> m_polar;
    struct Dynamic
    {
        QPointF cursor;
        QString prompt;
        std::vector<DynamicBox> boxes;
    };
    std::optional<Dynamic> m_dynamic;
};

// REQ-016-20: where the prompt and the boxes of the dynamic input go: in a
// row below and to the right of `cursor`, the prompt first, each box wide
// enough for its text, none overlapping.
struct DynamicInputLayout
{
    QRectF prompt;
    std::vector<QRectF> boxes;
};
[[nodiscard]] DynamicInputLayout dynamicInputLayout(const QPointF& cursor,
                                                    const QFontMetricsF& metrics,
                                                    const QString& prompt,
                                                    const std::vector<DynamicBox>& boxes);

// REQ-005-20, REQ-016-17: the outline of the marker of a snap at `center`,
// `half` pixels from it to its sides: a square for an endpoint, a triangle
// for a midpoint, an X for an intersection, a circle for a center, a right
// angle for a perpendicular, a circle on a tangent line for a tangent, an
// hourglass for the nearest point.
[[nodiscard]] QPainterPath snapMarkerPath(geom::SnapMode mode, const QPointF& center, double half);

} // namespace fem::render
