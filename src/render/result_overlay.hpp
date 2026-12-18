#pragma once

// Feature 012 (design §5.6; REQ-012-02, 11, 14, 16, 17, 18): the texts of a
// result over the viewport: the legend, the headline and the labels. A
// transparent child widget that never takes mouse events, as the
// SelectionOverlay; repainted after every frame, with the camera and the
// factor of that frame. Private to the render module.

#include <fem/render/camera.hpp>
#include <fem/render/result_display.hpp>

#include <QWidget>

#include <optional>

class QPainter;

namespace fem::render {

class ResultOverlay : public QWidget
{
public:
    explicit ResultOverlay(QWidget* parent);

    void setAnnotations(ResultAnnotations annotations);
    // After a frame: what it showed (nothing when `shown` is false); the
    // factor of the deformed shape and that of the diagram (REQ-013-05).
    // REQ-023-11: `qualityShown`, the legend of the quality while no result
    // is shown.
    void setFrame(const Camera& camera, double scale, double diagramScale, bool shown,
                  bool qualityShown = false);
    // REQ-023-11: min is the worst value (bottom, red), max the best (top,
    // blue); min > max is allowed.
    void setQualityLegend(std::optional<ResultLegend> legend);

protected:
    void paintEvent(QPaintEvent* event) override;

private:
    // `quality`: red at min (bottom) to blue at max (top), with the mark.
    void paintLegend(QPainter& painter, const ResultLegend& legend, bool quality = false) const;
    void paintHeadline(QPainter& painter) const;
    void paintLabels(QPainter& painter) const;

    ResultAnnotations m_annotations;
    Camera m_camera;
    double m_scale = 1.0;
    double m_diagramScale = 1.0;
    bool m_shown = false;
    std::optional<ResultLegend> m_qualityLegend;
    bool m_qualityShown = false;
};

} // namespace fem::render
