// Measures the force diagrams and the extruded sections against the
// interface (NFR-013-01, 02). Not part of ctest: run it on a Release build.
//
// Usage: bench_diagrams [bays] [storeys] [section bays] [section storeys]
//   The space frame of bench_line_mesh (default 26 x 26 x 24, about 100 000
//   pieces), meshed, with the document of bench_analysis_job, in a model
//   controller; the linear analysis of its combination and the symbols of
//   the model (not timed). Then,
//   with a timer of 10 ms on the thread of the interface:
//   - the result shown by ResultView with the diagram of Mz, from
//     setShown(true) to ready(): the samples with their frames, the scene,
//     the values, the diagram and the extremes of every bar on a worker
//     thread; at most 2 s, and the largest gap between two ticks at most
//     100 ms (NFR-013-01);
//   - another factor of the diagram: no job, the texts again on the
//     thread of the interface, at most 100 ms;
//   - another force (Vy), the diagram, its extremes and its labels only:
//     the same limits as the first;
//   - the extruded sections of a smaller frame (default 12 x 12 x 11, about
//     10 000 pieces) by ModelSectionView: the time, the gap, the triangles
//     and the memory on the GPU (NFR-013-02; the frame rate is checked by
//     hand).
//   The viewport is a sink that keeps what it gets.

#include "analysis_building.hpp"
#include "model_controller.hpp"
#include "model_section_view.hpp"
#include "result_view.hpp"

#include <fem/mesher/line_mesher.hpp>
#include <fem/render/mesh_scene.hpp>
#include <fem/setup/analysis.hpp>

#include <QCoreApplication>
#include <QElapsedTimer>
#include <QEventLoop>
#include <QTimer>
#include <QUndoStack>

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <functional>
#include <memory>
#include <utility>
#include <vector>

namespace {

namespace s = fem::setup;
namespace c = fem::core;

struct Sink : fem::app::ResultSink, fem::app::SectionSink
{
    std::shared_ptr<const fem::render::DiagramScene> diagram;
    std::shared_ptr<const fem::render::SectionScene> sections;
    void setResultScene(std::shared_ptr<const fem::render::ResultScene> /*scene*/,
                        std::shared_ptr<const std::vector<float>> /*values*/) override
    {}
    void setResultValues(std::shared_ptr<const std::vector<float>> /*values*/) override {}
    void setResultDisplay(const fem::render::ResultDisplay& /*display*/) override {}
    void setResultAnnotations(fem::render::ResultAnnotations /*annotations*/) override {}
    void setResultsShown(bool /*shown*/) override {}
    void setDiagramScene(std::shared_ptr<const fem::render::DiagramScene> scene) override
    {
        diagram = std::move(scene);
    }
    void setDiagramDisplay(const fem::render::DiagramDisplay& /*display*/) override {}
    void setSectionScene(std::shared_ptr<const fem::render::SectionScene> scene,
                         std::shared_ptr<const std::vector<float>> /*values*/) override
    {
        sections = std::move(scene);
    }
    void setSectionValues(std::shared_ptr<const std::vector<float>> /*values*/) override {}
    void setPlaneScene(std::shared_ptr<const fem::render::PlaneScene> /*scene*/,
                       std::shared_ptr<const std::vector<float>> /*values*/) override
    {}
    void setPlaneValues(std::shared_ptr<const std::vector<float>> /*values*/) override {}
};

struct Timed
{
    double seconds = 0.0;
    double largestGap = 0.0;
    [[nodiscard]] bool met() const { return seconds <= 2.0 && largestGap <= 0.1; }
};

// From `act` (on this thread) to the `ready` signal of `view`, timed.
template <typename View>
Timed timed(View& view, void (View::*ready)(), const std::function<void()>& act)
{
    Timed out;
    QEventLoop loop;
    QElapsedTimer clock;
    qint64 lastTick = 0;
    QTimer tick;
    tick.setTimerType(Qt::PreciseTimer);
    QObject::connect(&tick, &QTimer::timeout, &loop, [&] {
        const qint64 now = clock.nsecsElapsed();
        out.largestGap = std::max(out.largestGap, 1e-9 * static_cast<double>(now - lastTick));
        lastTick = now;
    });
    QObject::connect(&view, ready, &loop, [&] {
        out.seconds = 1e-9 * static_cast<double>(clock.nsecsElapsed());
        loop.quit();
    });
    tick.start(10);
    clock.start();
    act(); // what the thread of the interface does first counts
    lastTick = 0;
    loop.exec();
    // The gap from the last tick to the end.
    out.largestGap = std::max(out.largestGap,
                              1e-9 * static_cast<double>(clock.nsecsElapsed() - lastTick) - 0.01);
    return out;
}

// The frame in a model controller, meshed.
struct Frame
{
    fem::perf::Building building;
    s::ItemId combination{};
};

bool load(Frame& f, fem::app::ModelController& controller)
{
    s::Document document;
    f.combination = fem::perf::prepare(document, f.building);
    s::DocumentEdit edit;
    for (const s::Item& item : document.items()) {
        edit.added.push_back(item);
    }
    controller.push(std::move(edit), QStringLiteral("frame"));
    auto meshed = fem::mesher::meshLines(f.building.drawing);
    if (!meshed) {
        std::fputs("meshing failed\n", stderr);
        return false;
    }
    controller.meshGenerated(
        fem::render::buildMeshScene(std::make_shared<const c::Mesh>(std::move(meshed->mesh))),
        std::make_shared<const fem::mesher::LineMeshMap>(std::move(meshed->map)),
        f.building.drawing.revision());
    std::printf("%zu entities; %d nodes, %d elements\n", f.building.drawing.size(),
                controller.mesh().mesh->nodeCount(), controller.mesh().mesh->elementCount());
    std::fflush(stdout);
    return true;
}

bool diagrams(int bays, int storeys)
{
    Frame f;
    fem::perf::build(f.building, bays, storeys);
    QUndoStack undo;
    fem::app::ModelController controller(&undo, f.building.drawing);
    if (!load(f, controller)) {
        return false;
    }
    const s::CaseOutcome outcome =
        s::runCase(controller.document(), f.building.drawing, controller.mesh(), f.combination, {});
    if (!outcome.result) {
        std::fputs("the analysis failed\n", stderr);
        return false;
    }
    controller.caseFinished(outcome);
    // The symbols of the model, as the viewport has them before a result is
    // shown (as bench_result_view does).
    controller.rebuildSymbols();

    Sink sink;
    fem::app::ResultView view(&controller, &sink);
    fem::app::ResultDisplaySettings settings = view.settings();
    settings.diagram = c::ResultQuantity::Mz;
    view.setSettings(settings);
    view.showResult(f.combination, 0);
    const Timed whole = timed(view, &fem::app::ResultView::ready, [&] { view.setShown(true); });
    if (!view.prepared() || !sink.diagram) {
        std::fputs("the diagram was not shown\n", stderr);
        return false;
    }
    const fem::app::PreparedResult& prepared = *view.prepared();
    std::printf("samples %zu, %zu extremes inside the bars, the diagram %.1f MB on the GPU\n",
                prepared.shape->positions.size(), prepared.extremes.size(),
                1e-6 * static_cast<double>(sink.diagram->gpuBytes()));
    std::printf("the result with the diagram of Mz: %.3f s (at most 2 s); largest gap of the "
                "10 ms timer: %.1f ms (at most 100 ms) -> %s\n",
                whole.seconds, 1e3 * whole.largestGap, whole.met() ? "ok" : "ABOVE");

    // What the thread of the interface does with it: a change of the factor
    // of the diagram (the frame options and the texts again, no job).
    bool factorMet = false;
    {
        settings.diagramScaleMode = fem::app::ScaleMode::User;
        settings.diagramUserScale = 2.0 * prepared.diagramAutoScale;
        QElapsedTimer clock;
        clock.start();
        view.setSettings(settings);
        const double applied = 1e-6 * static_cast<double>(clock.nsecsElapsed());
        std::printf("another factor of the diagram: %.1f ms on the thread of the interface "
                    "(%zu labels of the diagram) -> %s\n",
                    applied, prepared.diagramLabels.size(), applied <= 100.0 ? "ok" : "ABOVE");
        settings.diagramScaleMode = fem::app::ScaleMode::Automatic;
        factorMet = applied <= 100.0;
    }

    settings.diagram = c::ResultQuantity::Vy;
    const Timed other =
        timed(view, &fem::app::ResultView::ready, [&] { view.setSettings(settings); });
    std::printf("another force (Vy): %.3f s; largest gap %.1f ms -> %s (diagrams made apart: %d)\n",
                other.seconds, 1e3 * other.largestGap, other.met() ? "ok" : "ABOVE",
                view.diagramBuilds());
    std::fflush(stdout);
    return whole.met() && factorMet && other.met();
}

void sections(int bays, int storeys)
{
    Frame f;
    fem::perf::build(f.building, bays, storeys);
    QUndoStack undo;
    fem::app::ModelController controller(&undo, f.building.drawing);
    if (!load(f, controller)) {
        return;
    }
    Sink sink;
    fem::app::ModelSectionView view(&controller, &sink);
    const Timed made =
        timed(view, &fem::app::ModelSectionView::ready, [&] { view.setShown(true); });
    if (!sink.sections) {
        std::fputs("no sections\n", stderr);
        return;
    }
    const fem::render::SectionScene& scene = *sink.sections;
    const char* detail = scene.detail() == fem::render::SectionDetail::Full         ? "full"
                         : scene.detail() == fem::render::SectionDetail::Simplified ? "simplified"
                                                                                    : "lines";
    std::printf("the extruded sections: %.3f s, largest gap %.1f ms; %zu triangles, %zu "
                "vertices, %.1f MB on the GPU, %s\n",
                made.seconds, 1e3 * made.largestGap, scene.triangles().size() / 3,
                scene.vertices().size(), 1e-6 * static_cast<double>(scene.gpuBytes()), detail);
    std::fflush(stdout);
}

int run(int argc, char** argv)
{
    const auto arg = [&](int i, int fallback) { return argc > i ? std::atoi(argv[i]) : fallback; };
    const int bays = arg(1, 26);
    const int storeys = arg(2, 24);
    const int sectionBays = arg(3, 12);
    const int sectionStoreys = arg(4, 11);
    if (bays < 1 || storeys < 1 || sectionBays < 1 || sectionStoreys < 1) {
        std::fputs("usage: bench_diagrams [bays] [storeys] [section bays] [section storeys], "
                   "each at least 1\n",
                   stderr);
        return EXIT_FAILURE;
    }
    const bool met = diagrams(bays, storeys);
    sections(sectionBays, sectionStoreys);
    return met ? EXIT_SUCCESS : EXIT_FAILURE;
}

} // namespace

int main(int argc, char* argv[])
{
    const QCoreApplication application(argc, argv);
    try {
        return run(argc, argv);
    } catch (const std::exception& error) {
        std::fprintf(stderr, "error: %s\n", error.what());
        return EXIT_FAILURE;
    }
}
