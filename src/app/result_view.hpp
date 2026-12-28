#pragma once

// Feature 012 (design §6; REQ-012-01, 02, 04, 08, 13): the display of a
// result: which result is shown (the one chosen in the Results dock), its
// samples prepared on a worker thread, and what the viewport gets: the
// scene, the values, the frame options, the texts and the symbols. It talks
// to the viewport through ResultSink, so that it is tested without a
// window.

#include "result_display_settings.hpp"
#include "transient_ranges.hpp"

#include <fem/core/plane_fields.hpp>
#include <fem/core/result_sampling.hpp>
#include <fem/geom/drawing.hpp>
#include <fem/render/cut_scene.hpp>
#include <fem/render/diagram_scene.hpp>
#include <fem/render/plane_scene.hpp>
#include <fem/render/result_display.hpp>
#include <fem/render/result_picker.hpp>
#include <fem/render/result_scene.hpp>
#include <fem/render/section_scene.hpp>
#include <fem/render/solid_scene.hpp>
#include <fem/setup/analysis.hpp>
#include <fem/setup/build.hpp>
#include <fem/setup/document.hpp>

#include <QObject>

#include <Eigen/Core>
#include <atomic>
#include <cstdint>
#include <memory>
#include <optional>
#include <tuple>
#include <utility>
#include <vector>

namespace fem::app {

class ModelController;

// What the viewport offers to the result display (render::Viewport, through
// an adapter of the main window).
class ResultSink
{
public:
    ResultSink() = default;
    virtual ~ResultSink() = default;
    ResultSink(const ResultSink&) = delete;
    ResultSink& operator=(const ResultSink&) = delete;
    ResultSink(ResultSink&&) = delete;
    ResultSink& operator=(ResultSink&&) = delete;

    virtual void setResultScene(std::shared_ptr<const render::ResultScene> scene,
                                std::shared_ptr<const std::vector<float>> values) = 0;
    virtual void setResultValues(std::shared_ptr<const std::vector<float>> values) = 0;
    virtual void setResultDisplay(const render::ResultDisplay& display) = 0;
    virtual void setResultAnnotations(render::ResultAnnotations annotations) = 0;
    virtual void setResultsShown(bool shown) = 0;
    // Feature 013: the diagram (REQ-013-01, 04) and the sections of the
    // result (REQ-013-07, 09).
    virtual void setDiagramScene(std::shared_ptr<const render::DiagramScene> scene) = 0;
    virtual void setDiagramDisplay(const render::DiagramDisplay& display) = 0;
    virtual void setSectionScene(std::shared_ptr<const render::SectionScene> scene,
                                 std::shared_ptr<const std::vector<float>> values) = 0;
    virtual void setSectionValues(std::shared_ptr<const std::vector<float>> values) = 0;
    // Feature 024 (REQ-024-17, 18): the 2D elements of the result (nullptr:
    // none) and their values per corner.
    virtual void setPlaneScene(std::shared_ptr<const render::PlaneScene> scene,
                               std::shared_ptr<const std::vector<float>> values) = 0;
    virtual void setPlaneValues(std::shared_ptr<const std::vector<float>> values) = 0;
    // Feature 025 (REQ-025-22, 23): the outer faces of the 3D elements
    // (nullptr: none) and their values; the section of the cut plane
    // (nullptr: none) and its values; the plane that clips the faces (none:
    // off). Empty by default: sinks without 3D elements need not care. By
    // value like the other scene setters: the sinks take ownership (they move
    // the pointers into the viewport or keep them).
    // NOLINTBEGIN(performance-unnecessary-value-param): ownership-transfer sink API
    virtual void setSolidScene(std::shared_ptr<const render::SolidScene> /*scene*/,
                               std::shared_ptr<const std::vector<float>> /*values*/)
    {}
    virtual void setSolidValues(std::shared_ptr<const std::vector<float>> /*values*/) {}
    virtual void setCutScene(std::shared_ptr<const render::CutScene> /*scene*/,
                             std::shared_ptr<const std::vector<float>> /*values*/)
    {}
    virtual void setCutValues(std::shared_ptr<const std::vector<float>> /*values*/) {}
    // NOLINTEND(performance-unnecessary-value-param)
    virtual void setClipPlane(std::optional<render::CutPlane> /*plane*/) {}
};

// Feature 013 (design §5.7): where the outlines of the bars come from: the
// model as it is now (its sections by name, per element).
struct SectionSource
{
    setup::Document document;
    geom::Drawing drawing;
    setup::MeshContext mesh;
};

// A result made ready to draw: a copy of the result (the analysis may
// replace it meanwhile), its fields, samples, scene and values.
struct PreparedResult
{
    std::shared_ptr<const setup::AnalysisResult> result;
    int mode = 0;              // or the instant of a transient result
    core::ResultFields fields; // views into *result (or *modeShape)
    // REQ-033-12: a mode of a modal analysis as the scenes of the 2D and 3D
    // elements take it: the displacements, and which elements are of each
    // kind (no stresses). nullptr otherwise.
    std::shared_ptr<const core::StaticResult> modeShape;
    std::shared_ptr<const core::ShapeSamples> shape;
    core::FieldSamples field;
    std::shared_ptr<const render::ResultScene> scene;
    std::shared_ptr<const std::vector<float>> values;
    double autoScale = 1.0;
    // REQ-035-10: the side of the shells that planeField is of.
    core::ShellSide side = core::ShellSide::Top;
    // The largest side of what is drawn (undeformed).
    double extent = 0.0;
    // REQ-034-15: of a transient result: what is the same in every instant,
    // and the range of the quantity over all of them (none: no value).
    std::shared_ptr<TransientRanges> ranges;
    std::optional<std::pair<double, double>> range;
    // Feature 013: the diagram of a force (REQ-013-01, 04, 05) and the
    // sections (REQ-013-07, 09), when asked for; the samples then have their
    // frames.
    std::shared_ptr<const render::DiagramScene> diagram;
    core::FieldSamples diagramField;
    std::vector<core::BarExtreme> extremes;
    double diagramAutoScale = 1.0;
    // NFR-013-01: its labels, made with the diagram (in these units).
    std::vector<render::ResultLabel> diagramLabels;
    setup::UnitSystem diagramUnits = setup::UnitSystem::NewtonMetre;
    std::shared_ptr<const render::SectionScene> sections;
    std::shared_ptr<const std::vector<float>> sectionValues;
    // The outline of each bar of `sections`, for another instant.
    std::shared_ptr<const std::vector<render::SectionOutline>> outlines;
    // Feature 024 (REQ-024-17, 18): the 2D elements (a static result with
    // them; nullptr otherwise) and the field of the quantity on them, with
    // the averaging chosen; the scene made only with the whole result.
    std::shared_ptr<const render::PlaneScene> planeScene;
    core::PlaneField planeField;
    std::shared_ptr<const std::vector<float>> planeValues;
    // Feature 025 (REQ-025-21, 22): the outer faces of the 3D elements (a
    // static result with them; nullptr otherwise), the field of the
    // quantity on their corners and its values per vertex; the box of their
    // nodes (undeformed), for the cut plane.
    std::shared_ptr<const render::SolidScene> solidScene;
    core::SolidField solidField;
    std::shared_ptr<const std::vector<float>> solidValues;
    Eigen::Vector3d solidMin = Eigen::Vector3d::Zero();
    Eigen::Vector3d solidMax = Eigen::Vector3d::Zero();
};

// Feature 034 (REQ-034-15): what a new instant of a transient result takes
// from the one before, and how the work is given up.
struct PrepareContext
{
    // Of the result; made when missing.
    std::shared_ptr<TransientRanges> ranges = nullptr;
    // Another instant of the same result: its faces are moved rather than
    // made again, and with `sections` its outlines drawn again.
    std::shared_ptr<const PreparedResult> previous = nullptr;
    bool sections = false;
    const std::atomic<bool>* cancel = nullptr;
};

// The work of the worker thread, without Qt: the whole result (with the
// diagram of `diagram`, its labels in `units`, and the sections of
// `sections`, if given), the values of another quantity (or averaging, on
// the 2D elements) on the samples and the 2D elements already made,
// another diagram, or the sections. The last two need the frames of the
// samples (hasFrames). REQ-034-15: for a transient result the scales and the
// range are those of all its instants; cancelled while it looks for them,
// nullptr.
[[nodiscard]] std::shared_ptr<const PreparedResult>
prepareResult(std::shared_ptr<const setup::AnalysisResult> result, int mode,
              core::ResultQuantity quantity, std::optional<core::ResultQuantity> diagram = {},
              const SectionSource* sections = nullptr,
              setup::UnitSystem units = setup::UnitSystem::NewtonMetre,
              core::Averaging averaging = core::Averaging::Nodal,
              const PrepareContext& context = {}, core::ShellSide side = core::ShellSide::Top);
[[nodiscard]] std::shared_ptr<const PreparedResult>
revalueResult(const PreparedResult& prepared, core::ResultQuantity quantity,
              core::Averaging averaging = core::Averaging::Nodal,
              const std::atomic<bool>* cancel = nullptr,
              core::ShellSide side = core::ShellSide::Top);
[[nodiscard]] std::shared_ptr<const PreparedResult>
rediagramResult(const PreparedResult& prepared, std::optional<core::ResultQuantity> diagram,
                setup::UnitSystem units = setup::UnitSystem::NewtonMetre,
                const std::atomic<bool>* cancel = nullptr);
[[nodiscard]] std::shared_ptr<const PreparedResult> resectionResult(const PreparedResult& prepared,
                                                                    const SectionSource& sections);
[[nodiscard]] bool hasFrames(const PreparedResult& prepared) noexcept;

class ResultView : public QObject
{
    Q_OBJECT

public:
    ResultView(ModelController* controller, ResultSink* sink, QObject* parent = nullptr);
    ~ResultView() override;
    ResultView(const ResultView&) = delete;
    ResultView& operator=(const ResultView&) = delete;
    ResultView(ResultView&&) = delete;
    ResultView& operator=(ResultView&&) = delete;

    // REQ-012-01: the result drawn in place of the mesh, or not; refused
    // while no result is chosen.
    void setShown(bool shown);
    [[nodiscard]] bool isShown() const noexcept { return m_shown; }
    [[nodiscard]] bool isAvailable() const noexcept { return m_available; }

    // REQ-012-04: the result chosen in the Results dock (and its mode, or
    // the instant of a transient result).
    void showResult(setup::ItemId item, int mode);
    // REQ-014-12: the result chosen and its mode, for the view saved.
    [[nodiscard]] std::optional<setup::ItemId> chosenItem() const noexcept { return m_item; }
    [[nodiscard]] int chosenMode() const noexcept { return m_mode; }
    // REQ-034-15: what was chosen last is with the viewport, the section of
    // the cut plane too: the next instant may be asked for.
    [[nodiscard]] bool isSettled() const noexcept
    {
        return m_shown && !m_running && !m_cutPending && m_prepared && m_prepared->mode == m_mode;
    }

    void setSettings(const ResultDisplaySettings& settings);
    [[nodiscard]] const ResultDisplaySettings& settings() const noexcept { return m_settings; }

    // REQ-012-18: the point clicked, or none.
    void setQuery(std::optional<render::ResultPick> query);
    // REQ-024-19: the point clicked on a 2D element (clears the query of a
    // bar, as that one clears this).
    void setPlaneQuery(std::optional<render::PlanePick> query);
    // REQ-025-24: the 3D element clicked (clears the other queries, as they
    // clear this).
    void setSolidQuery(std::optional<render::SolidPick> query);

    // REQ-025-23: the cut plane of the settings for the result prepared
    // (none: off, or no 3D elements), and the extent of the 3D elements
    // along its axis (in the UCS for a UCS axis), which the position spans.
    [[nodiscard]] std::optional<render::CutPlane> cutPlane() const;
    [[nodiscard]] std::optional<std::pair<double, double>> cutRange() const;
    // For the tests: the sections started so far, and the one with the sink.
    [[nodiscard]] int cutBuilds() const noexcept { return m_cutBuilds; }
    [[nodiscard]] const std::shared_ptr<const render::CutScene>& cutScene() const noexcept
    {
        return m_cutScene;
    }

    // REQ-013-07, 09: the sections drawn with the result (View > Show
    // Sections); made only while asked for, and only when the result is on
    // the mesh of the model.
    void setSectionsShown(bool shown);
    [[nodiscard]] bool sectionsShown() const noexcept { return m_sectionsShown; }

    // For the tests (REQ-012-08, 13): the jobs started so far.
    [[nodiscard]] int sceneBuilds() const noexcept { return m_sceneBuilds; }
    [[nodiscard]] int valueBuilds() const noexcept { return m_valueBuilds; }
    // REQ-013-04, 09: the diagrams and the sections made apart from a whole
    // result.
    [[nodiscard]] int diagramBuilds() const noexcept { return m_diagramBuilds; }
    [[nodiscard]] int sectionBuilds() const noexcept { return m_sectionBuilds; }
    [[nodiscard]] const std::shared_ptr<const PreparedResult>& prepared() const noexcept
    {
        return m_prepared;
    }

signals:
    void availabilityChanged(bool available);
    void shownChanged(bool shown);
    // The scene or the values of the last request are with the viewport.
    void ready();
    // REQ-025-23: the section of the latest cut plane is with the viewport,
    // or the cut was turned off.
    void cutReady();
    // REQ-025-23: whether a cut is possible (the result shown has 3D
    // elements) and the extent its position spans.
    void cutRangeChanged(bool available, double min, double max);

private:
    // What a job makes: flags, merged while one runs.
    using Job = std::uint8_t;
    static constexpr Job kNone = 0;
    static constexpr Job kValues = 1;
    static constexpr Job kDiagram = 2;
    static constexpr Job kSections = 4;
    static constexpr Job kWhole = 8;

    void resultsChanged();
    void modelChanged();
    void updateAvailability();
    void request(Job job);
    void start(Job job);
    void finished(std::uint64_t id, Job job, std::shared_ptr<const PreparedResult> prepared);
    void apply();
    void updateSymbols();
    [[nodiscard]] const setup::AnalysisResult* chosen() const;
    [[nodiscard]] core::ResultQuantity quantityFor(const setup::AnalysisResult& result) const;
    // Feature 013: the diagram wanted, the sections wanted (the result on
    // the mesh of the model) and what of them the prepared result lacks.
    [[nodiscard]] std::optional<core::ResultQuantity>
    diagramFor(const setup::AnalysisResult& result) const;
    [[nodiscard]] bool wantsSections(const setup::AnalysisResult& result) const;
    [[nodiscard]] Job missing() const;
    void sendDiagram();
    void sendSections();
    // REQ-025-23: the cut plane wanted, asked of a worker thread when it is
    // not the one the sink has (the latest request wins; the one before is
    // cancelled).
    void updateCut();
    void startCut(const render::CutPlane& plane);
    void cancelCut();
    void cutFinished(std::uint64_t id, const std::shared_ptr<const PreparedResult>& prepared,
                     std::shared_ptr<const render::CutScene> scene,
                     std::shared_ptr<const std::vector<float>> values);
    void clearCut();
    // The prepared result is of this one, as it is now.
    [[nodiscard]] bool isPrepared(const setup::AnalysisResult& result) const;
    // REQ-034-15: gives up the ranges of all the instants, if being found.
    void cancelRanges();
    [[nodiscard]] std::optional<std::pair<Eigen::Vector3d, double>> cutAxis() const;

    ModelController* m_controller = nullptr;
    ResultSink* m_sink = nullptr;
    ResultDisplaySettings m_settings;
    std::optional<setup::ItemId> m_item;
    int m_mode = 0;
    std::shared_ptr<const PreparedResult> m_prepared;
    std::optional<render::ResultPick> m_query;
    std::optional<render::PlanePick> m_planeQuery;
    std::optional<render::SolidPick> m_solidQuery;
    // REQ-025-23: the section with the sink, the plane it clips with, the
    // plane being cut and its flag of cancellation, the last cut request.
    std::shared_ptr<const render::CutScene> m_cutScene;
    std::optional<render::CutPlane> m_clipSent;
    std::optional<render::CutPlane> m_cutPending;
    std::shared_ptr<std::atomic<bool>> m_cutCancel;
    std::uint64_t m_cutId = 0;
    int m_cutBuilds = 0;
    std::optional<std::tuple<bool, double, double>> m_rangeSent;
    // The extent along a UCS axis, kept for the scene and the axis.
    mutable const render::SolidScene* m_rangeScene = nullptr;
    mutable Eigen::Vector3d m_rangeAxis = Eigen::Vector3d::Zero();
    mutable std::pair<double, double> m_range{0.0, 0.0};
    // The section with the sink is of the instant before.
    bool m_cutStale = false;
    // REQ-034-15: the ranges of the transient result shown, kept over its
    // jobs, also those dropped; what the job running looks for, and its flag
    // of cancellation.
    std::shared_ptr<TransientRanges> m_ranges;
    struct Wanted
    {
        std::shared_ptr<const setup::AnalysisResult> result;
        core::ResultQuantity quantity = core::ResultQuantity::UMagnitude;
        core::Averaging averaging = core::Averaging::Nodal;
        core::ShellSide side = core::ShellSide::Top;
        std::optional<core::ResultQuantity> diagram;
    };
    Wanted m_wanted;
    std::shared_ptr<std::atomic<bool>> m_rangesCancel;
    Job m_runningJob = kNone;
    std::uint64_t m_requestId = 0; // the last request: older jobs are dropped
    Job m_pending = kNone;
    int m_sceneBuilds = 0;
    int m_valueBuilds = 0;
    int m_diagramBuilds = 0;
    int m_sectionBuilds = 0;
    bool m_shown = false;
    bool m_sectionsShown = false;
    // What the sink has: the diagram and the sections of m_prepared.
    const render::DiagramScene* m_diagramSent = nullptr;
    const render::SectionScene* m_sectionsSent = nullptr;
    bool m_available = false;
    bool m_running = false;
};

} // namespace fem::app
