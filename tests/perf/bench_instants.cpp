// Measures the display of the instants of a transient result (feature 034,
// REQ-034-15). Not part of ctest: run it on a Release build.
//
// Usage: bench_instants [bays (default 5)] [storeys (default 10)]
//                       [cells per side (default 27)]
//   - the space frame of bench_analysis_job (default about 2000 bars), 200
//     instants, each the linear analysis of its loads times a factor, with
//     the diagram and the values of Mz;
//   - a cube of Hex8 (default about 20 000), 30 instants of made up stresses,
//     von Mises, with and without a cut plane.
//   For each: the first instant shown (with the ranges of all the instants),
//   another quantity, and then every instant one after the other, as the
//   playback does: from asking for it to ResultView settled, and the largest
//   gap of a timer of 5 ms on the thread of the interface.

#include "analysis_building.hpp"
#include "model_controller.hpp"
#include "result_view.hpp"

#include <fem/core/mesh_builder.hpp>
#include <fem/mesher/line_mesher.hpp>
#include <fem/render/mesh_scene.hpp>
#include <fem/setup/analysis.hpp>

#include <QCoreApplication>
#include <QElapsedTimer>
#include <QEventLoop>
#include <QTimer>
#include <QUndoStack>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <functional>
#include <memory>
#include <stdexcept>
#include <utility>
#include <vector>

namespace {

namespace s = fem::setup;
namespace c = fem::core;

struct Sink : fem::app::ResultSink
{
    void setResultScene(std::shared_ptr<const fem::render::ResultScene> /*scene*/,
                        std::shared_ptr<const std::vector<float>> /*values*/) override
    {}
    void setResultValues(std::shared_ptr<const std::vector<float>> /*values*/) override {}
    void setResultDisplay(const fem::render::ResultDisplay& /*display*/) override {}
    void setResultAnnotations(fem::render::ResultAnnotations /*annotations*/) override {}
    void setResultsShown(bool /*shown*/) override {}
    void setDiagramScene(std::shared_ptr<const fem::render::DiagramScene> /*scene*/) override {}
    void setDiagramDisplay(const fem::render::DiagramDisplay& /*display*/) override {}
    void setSectionScene(std::shared_ptr<const fem::render::SectionScene> /*scene*/,
                         std::shared_ptr<const std::vector<float>> /*values*/) override
    {}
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
};

// From `act` (on this thread) until the view is settled.
Timed timed(fem::app::ResultView& view, const std::function<void()>& act)
{
    Timed out;
    QEventLoop loop;
    QElapsedTimer clock;
    qint64 lastTick = 0;
    QTimer tick;
    tick.setTimerType(Qt::PreciseTimer);
    const auto gap = [&] {
        const qint64 now = clock.nsecsElapsed();
        out.largestGap = std::max(out.largestGap, 1e-9 * static_cast<double>(now - lastTick));
        lastTick = now;
    };
    QObject::connect(&tick, &QTimer::timeout, &loop, gap);
    const auto done = [&] {
        if (view.isSettled()) {
            out.seconds = 1e-9 * static_cast<double>(clock.nsecsElapsed());
            loop.quit();
        }
    };
    QObject::connect(&view, &fem::app::ResultView::ready, &loop, done);
    QObject::connect(&view, &fem::app::ResultView::cutReady, &loop, done);
    tick.start(5);
    clock.start();
    act();
    loop.exec();
    gap();
    return out;
}

void say(const char* what, const Timed& t)
{
    std::printf("  %-34s %8.1f ms (largest gap %.1f ms)\n", what, 1e3 * t.seconds,
                1e3 * t.largestGap);
    std::fflush(stdout);
}

// Every instant after the other: the mean and the largest.
void play(const char* what, fem::app::ResultView& view, s::ItemId item, int instants)
{
    std::vector<double> times;
    double gap = 0.0;
    for (int k = 0; k < instants; ++k) {
        if (view.chosenMode() == k) {
            continue;
        }
        const Timed t = timed(view, [&] { view.showResult(item, k); });
        times.push_back(t.seconds);
        gap = std::max(gap, t.largestGap);
    }
    double sum = 0.0;
    for (const double t : times) {
        sum += t;
    }
    std::printf("  %-34s %8.1f ms each, at most %.1f ms (largest gap %.1f ms)\n", what,
                1e3 * sum / static_cast<double>(times.size()), 1e3 * std::ranges::max(times),
                1e3 * gap);
    std::fflush(stdout);
}

double factorAt(int instant)
{
    return std::sin(0.15 * instant);
}

void give(fem::app::ModelController& controller, s::ItemId item, c::TransientResult transient,
          std::shared_ptr<const c::Mesh> mesh, std::vector<c::NodeIndex> supported)
{
    s::CaseOutcome outcome;
    s::AnalysisResult& result = outcome.result.emplace();
    result.item = item;
    result.settings.type = s::AnalysisType::Transient;
    result.state = controller.state();
    result.mesh = std::move(mesh);
    result.supported = std::move(supported);
    result.data = std::move(transient);
    controller.caseFinished(outcome);
}

void frame(int bays, int storeys)
{
    constexpr int kInstants = 200;
    fem::perf::Building b;
    fem::perf::build(b, bays, storeys);
    QUndoStack undo;
    fem::app::ModelController controller(&undo, b.drawing);
    s::Document document;
    const s::ItemId item = fem::perf::prepare(document, b);
    s::DocumentEdit edit;
    for (const s::Item& each : document.items()) {
        edit.added.push_back(each);
    }
    controller.push(std::move(edit), QStringLiteral("frame"));
    auto meshed = fem::mesher::meshLines(b.drawing);
    if (!meshed) {
        throw std::runtime_error("meshing failed");
    }
    controller.meshGenerated(
        fem::render::buildMeshScene(std::make_shared<const c::Mesh>(std::move(meshed->mesh))),
        std::make_shared<const fem::mesher::LineMeshMap>(std::move(meshed->map)),
        b.drawing.revision());
    const s::CaseOutcome linear =
        s::runCase(controller.document(), b.drawing, controller.mesh(), item, {});
    if (!linear.result) {
        throw std::runtime_error("the analysis failed");
    }
    const c::Model model =
        s::buildModel(controller.document(), b.drawing, controller.mesh(), {.item = item}).model;
    c::TransientResult transient;
    for (int k = 0; k < kInstants; ++k) {
        c::Model scaled = model;
        const double factor = factorAt(k);
        if (scaled.gravity) {
            *scaled.gravity *= factor;
        }
        for (c::NodalForce& load : scaled.nodalForces) {
            load.force *= factor;
            load.moment *= factor;
        }
        for (c::DistributedLoad& load : scaled.distributedLoads) {
            load.startValue *= factor;
            load.endValue *= factor;
        }
        auto state = c::runLinearStatic(scaled);
        if (!state) {
            throw std::runtime_error(state.error().message);
        }
        c::TransientFrame at;
        at.time = 0.01 * k;
        at.state = std::move(*state);
        transient.frames.push_back(std::move(at));
    }
    std::printf("frame: %d nodes, %d elements, %d instants\n", controller.mesh().mesh->nodeCount(),
                controller.mesh().mesh->elementCount(), kInstants);
    give(controller, item, std::move(transient), controller.mesh().mesh, linear.result->supported);
    Sink sink;
    fem::app::ResultView view(&controller, &sink);
    view.showResult(item, 0);
    say("the first instant, |u|", timed(view, [&] { view.setShown(true); }));
    play("|u|", view, item, kInstants);
    fem::app::ResultDisplaySettings settings = view.settings();
    settings.quantity = c::ResultQuantity::Mz;
    say("another quantity (Mz)", timed(view, [&] { view.setSettings(settings); }));
    settings.diagram = c::ResultQuantity::Mz;
    say("the diagram of Mz", timed(view, [&] { view.setSettings(settings); }));
    play("Mz with its diagram", view, item, kInstants);
    settings.diagram.reset();
    view.setSettings(settings);
    say("the sections", timed(view, [&] { view.setSectionsShown(true); }));
    play("Mz with the sections", view, item, kInstants);
}

void cube(int cells)
{
    constexpr int kInstants = 30;
    c::MeshBuilder builder;
    const int side = cells + 1;
    const auto id = [side](int i, int j, int k) {
        return c::ExternalId{1} + i + c::ExternalId{side} * (j + c::ExternalId{side} * k);
    };
    for (int k = 0; k < side; ++k) {
        for (int j = 0; j < side; ++j) {
            for (int i = 0; i < side; ++i) {
                (void)builder.addNode(id(i, j, k), Eigen::Vector3d(i, j, k) / cells);
            }
        }
    }
    c::ExternalId element = 0;
    for (int k = 0; k < cells; ++k) {
        for (int j = 0; j < cells; ++j) {
            for (int i = 0; i < cells; ++i) {
                const std::array<c::ExternalId, 8> nodes{id(i, j, k),
                                                         id(i + 1, j, k),
                                                         id(i + 1, j + 1, k),
                                                         id(i, j + 1, k),
                                                         id(i, j, k + 1),
                                                         id(i + 1, j, k + 1),
                                                         id(i + 1, j + 1, k + 1),
                                                         id(i, j + 1, k + 1)};
                (void)builder.addElement(c::ElementType::Hex8, ++element, nodes);
            }
        }
    }
    auto built = builder.build();
    if (!built) {
        throw std::runtime_error(built.error().message);
    }
    const auto mesh = std::make_shared<const c::Mesh>(std::move(*built));
    c::TransientResult transient;
    const auto nodes = static_cast<std::size_t>(mesh->nodeCount());
    for (int t = 0; t < kInstants; ++t) {
        const double factor = factorAt(5 * t);
        c::TransientFrame at;
        at.time = 0.05 * t;
        c::StaticResult& r = at.state;
        r.mesh = mesh;
        for (std::size_t n = 0; n < nodes; ++n) {
            const Eigen::Vector3d p = mesh->nodeCoordinates(static_cast<c::NodeIndex>(n));
            r.displacements.emplace_back(1e-3 * factor * p.z() * p.z(), 0.0, 0.0);
        }
        r.rotations.assign(nodes, Eigen::Vector3d::Zero());
        r.reactions.assign(nodes, Eigen::Vector3d::Zero());
        r.reactionMoments.assign(nodes, Eigen::Vector3d::Zero());
        r.solidGroup.assign(static_cast<std::size_t>(mesh->elementCount()), 0);
        for (c::ElementIndex e = 0; e < mesh->elementCount(); ++e) {
            const std::uint32_t first = r.solids.appendElement(8);
            const auto of = mesh->elementNodes(e);
            for (std::size_t n = 0; n < of.size(); ++n) {
                const Eigen::Vector3d p = mesh->nodeCoordinates(of[n]);
                r.solids.stress[first + n] = {.zz = 100.0 * factor * (1.0 - p.z()) * p.x()};
            }
        }
        transient.frames.push_back(std::move(at));
    }
    fem::geom::Drawing const drawing;
    QUndoStack undo;
    fem::app::ModelController controller(&undo, drawing);
    s::Document document = controller.document();
    s::EditResult added =
        s::addItem(document, s::LoadCase{.id = {}, .name = "case", .standard = {}, .category = {}});
    if (!added) {
        throw std::runtime_error("no case");
    }
    const s::ItemId item = s::idOf(added->added.back());
    controller.push(std::move(added).value(), QStringLiteral("case"));
    std::printf("cube: %d nodes, %d Hex8, %d instants\n", mesh->nodeCount(), mesh->elementCount(),
                kInstants);
    give(controller, item, std::move(transient), mesh, {});
    Sink sink;
    fem::app::ResultView view(&controller, &sink);
    view.showResult(item, 0);
    say("the first instant, |u|", timed(view, [&] { view.setShown(true); }));
    play("|u|", view, item, kInstants);
    fem::app::ResultDisplaySettings settings = view.settings();
    settings.quantity = c::ResultQuantity::VonMises;
    say("another quantity (von Mises)", timed(view, [&] { view.setSettings(settings); }));
    play("von Mises", view, item, kInstants);
    settings.cutAxis = fem::app::CutAxis::X;
    say("a cut plane", timed(view, [&] { view.setSettings(settings); }));
    play("von Mises with the cut plane", view, item, kInstants);
}

} // namespace

int main(int argc, char* argv[])
{
    const QCoreApplication application(argc, argv);
    const int bays = argc > 1 ? std::atoi(argv[1]) : 5;
    const int storeys = argc > 2 ? std::atoi(argv[2]) : 10;
    const int cells = argc > 3 ? std::atoi(argv[3]) : 27;
    if (bays < 1 || storeys < 1 || cells < 1) {
        std::fputs("usage: bench_instants [bays] [storeys] [cells], each at least 1\n", stderr);
        return EXIT_FAILURE;
    }
    try {
        frame(bays, storeys);
        cube(cells);
        return EXIT_SUCCESS;
    } catch (const std::exception& error) {
        std::fprintf(stderr, "error: %s\n", error.what());
        return EXIT_FAILURE;
    }
}
