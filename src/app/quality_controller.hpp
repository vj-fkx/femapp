#pragma once

// Feature 023 (design §4, §5.3 to §5.5, §6; REQ-023-07, 08, 09 to 14, 17):
// the quality of the mesh shown, the metric chosen, the limits (kept in the
// settings of the program), the highlight; it feeds the viewport (colors,
// highlight, legend), the quality panel and the report.

#include <fem/core/mesh.hpp>
#include <fem/mesher/mesh_quality.hpp>
#include <fem/render/display_options.hpp>
#include <fem/render/mesh_scene.hpp>

#include <QObject>
#include <QPointer>
#include <QStringList>

#include <array>
#include <cstdint>
#include <memory>
#include <optional>
#include <stop_token>
#include <vector>

class QSettings;

namespace fem::render {
class Viewport;
}

namespace fem::app {

class QualityController : public QObject
{
    Q_OBJECT

public:
    // `settings` may be null (nothing kept); `viewport` may be null (tests).
    QualityController(render::Viewport* viewport, QSettings* settings, QObject* parent = nullptr);
    ~QualityController() override;
    QualityController(const QualityController&) = delete;
    QualityController& operator=(const QualityController&) = delete;
    QualityController(QualityController&&) = delete;
    QualityController& operator=(QualityController&&) = delete;

    // REQ-023-12: the mesh shown changed; call it after Viewport::setScene
    // (which clears the quality display). `quality` null: computed here on a
    // worker thread; a computation still running for an older mesh is
    // stopped and its result dropped. `report`: emit reportReady with the
    // REQ-023-17 lines once the quality is known (MESH, import; not open).
    // A null scene: no mesh.
    void setMesh(std::shared_ptr<const render::MeshScene> scene,
                 std::shared_ptr<const mesher::MeshQuality> quality, bool report);

    // REQ-023-10, 13
    void setMetric(mesher::QualityMetric metric);
    [[nodiscard]] mesher::QualityMetric metric() const noexcept { return m_metric; }
    // REQ-023-07: `dimension` 2 or 3 (only the angles differ). False (and
    // nothing changes) for a value out of its range (design §5.5).
    bool setLimit(mesher::QualityMetric metric, int dimension, double value);
    [[nodiscard]] const mesher::QualityLimits& limits() const noexcept { return m_limits; }
    [[nodiscard]] static bool validLimit(mesher::QualityMetric metric, double value) noexcept;
    // REQ-023-09
    void setHighlight(bool on);
    [[nodiscard]] bool highlight() const noexcept { return m_highlight; }
    // REQ-023-10: ColorMode::ByQuality on the viewport, or back to the mode
    // it had before.
    void setColorByQuality(bool on);

    [[nodiscard]] const std::shared_ptr<const render::MeshScene>& scene() const noexcept
    {
        return m_scene;
    }
    // Null while computing or without a mesh.
    [[nodiscard]] const mesher::MeshQuality* quality() const noexcept { return m_quality.get(); }
    [[nodiscard]] bool isComputing() const noexcept { return m_computing; }

    // REQ-023-13: the statistics and the histogram of the metric chosen
    // (empty stats and histogram without quality). The histogram covers the
    // finite range [stats.min, stats.max].
    [[nodiscard]] mesher::QualityStats stats() const;
    [[nodiscard]] mesher::QualityHistogram histogram(int bins) const;
    // The limit of the metric chosen for elements of `dimension`.
    [[nodiscard]] double limit(int dimension) const noexcept;

    // REQ-023-14
    [[nodiscard]] std::vector<core::ElementIndex> poorElements() const;
    [[nodiscard]] std::vector<core::ElementIndex> elementsInBin(int bin, int bins) const;
    // Selects them in the viewport (replacing the selection).
    void selectPoor();
    void selectBin(int bin, int bins);
    // Selects the worst element and frames it, 3 times its box.
    void zoomToWorst();

    // REQ-023-15: the quality of one element and its marks per metric
    // (ScaledJacobian, AspectRatio, MinAngle, MaxAngle order). Nothing
    // without quality or for an element without it.
    struct ElementView
    {
        mesher::ElementQuality quality;
        std::array<bool, mesher::kQualityMetricCount> poor{};
    };
    [[nodiscard]] std::optional<ElementView> elementView(core::ElementIndex element) const;

signals:
    // The quality, the metric, a limit or the highlight changed.
    void changed();
    // REQ-023-17: the lines for the console.
    void reportReady(const QStringList& lines);

private:
    void readSettings();
    void writeSettings() const;
    void startComputing();
    void accept(std::shared_ptr<const mesher::MeshQuality> quality);
    // Pushes the display and the legend to the viewport (nothing without
    // quality).
    void applyToViewport();
    [[nodiscard]] int elementDimension(core::ElementIndex element) const;

    QPointer<render::Viewport> m_viewport;
    QSettings* m_settings = nullptr;
    std::shared_ptr<const render::MeshScene> m_scene;
    std::shared_ptr<const mesher::MeshQuality> m_quality;
    mesher::QualityMetric m_metric = mesher::QualityMetric::ScaledJacobian;
    mesher::QualityLimits m_limits;
    bool m_highlight = false;
    bool m_computing = false;
    bool m_report = false;
    std::optional<render::ColorMode> m_previousColorMode;
    std::uint64_t m_generation = 0;
    std::stop_source m_stop;
};

} // namespace fem::app
