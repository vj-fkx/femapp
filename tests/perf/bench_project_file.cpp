// Measures the project file (NFR-014-01, 02; REQ-014-18) as the window
// does it: saving and opening through the ProjectJob, on its worker, while a
// 10 ms timer on the interface thread measures the longest gap between its
// ticks. Then, on the interface thread, the restore of the model opened
// (ModelController::restore), which blocks the interface. The limits are for
// the binary format; the text one is measured for information only. The peak
// memory of the process is printed after each step. Not part of ctest: run it
// on a Release build.
//
// Usage: bench_project_file [file.femapp] [bays] [storeys]
//   N01: a drawing of 100 000 lines and a structured mesh of more than
//        1 million Tet4 (the case of NFR-005-02), saved in binary to
//        `file.femapp` (default nfr_005_02.femapp), for the manual script.
//   N02: the frame of bench_line_mesh with the document of bench_setup,
//        meshed, and the linear result of its combination.

#include "analysis_building.hpp"
#include "model_controller.hpp"
#include "project_job.hpp"

#include <fem/core/mesh_builder.hpp>
#include <fem/io/project.hpp>
#include <fem/mesher/line_mesher.hpp>
#include <fem/setup/analysis.hpp>

#include <QCoreApplication>
#include <QDir>
#include <QElapsedTimer>
#include <QEventLoop>
#include <QFile>
#include <QFileInfo>
#include <QString>
#include <QTemporaryDir>
#include <QTimer>
#include <QUndoStack>

#include <algorithm>
#include <array>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <functional>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#if defined(_WIN32)
#ifndef NOMINMAX
#define NOMINMAX
#endif
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
// windows.h first.
#include <psapi.h>
#else
#include <sys/resource.h>
#endif

namespace {

using Clock = std::chrono::steady_clock;

double secondsSince(Clock::time_point start)
{
    return std::chrono::duration<double>(Clock::now() - start).count();
}

// `count` lines on a square grid of the work plane.
fem::geom::Drawing lines(int count)
{
    fem::geom::Drawing drawing;
    fem::geom::DrawingEdit edit;
    const int side = 317; // 317^2 > 100 000
    for (int n = 0; n < count; ++n) {
        const double x = n % side;
        const int row = n / side;
        const auto y = static_cast<double>(row);
        edit.added.push_back(
            {.id = drawing.nextId(),
             .shape = fem::geom::LineEntity{.start = fem::geom::Vec3(x, y, 0),
                                            .end = fem::geom::Vec3(x + 0.8, y + 0.3, 0)}});
    }
    drawing.apply(edit);
    return drawing;
}

// A cube of n^3 cells, each split into 6 Tet4 along its main diagonal.
std::shared_ptr<const fem::core::Mesh> tetCube(int n)
{
    fem::core::MeshBuilder builder;
    const int side = n + 1;
    const auto id = [side](int i, int j, int k) {
        return 1 + i + fem::core::ExternalId{side} * (j + fem::core::ExternalId{side} * k);
    };
    builder.reserveNodes(static_cast<std::size_t>(side) * side * side);
    for (int k = 0; k < side; ++k) {
        for (int j = 0; j < side; ++j) {
            for (int i = 0; i < side; ++i) {
                if (!builder.addNode(id(i, j, k), Eigen::Vector3d(i, j, k))) {
                    throw std::runtime_error("node");
                }
            }
        }
    }
    builder.reserveElements(fem::core::ElementType::Tet4, std::size_t{6} * n * n * n);
    constexpr std::array<std::array<int, 3>, 6> kOrders{
        {{0, 1, 2}, {0, 2, 1}, {1, 0, 2}, {1, 2, 0}, {2, 0, 1}, {2, 1, 0}}};
    fem::core::ExternalId element = 1;
    for (int k = 0; k < n; ++k) {
        for (int j = 0; j < n; ++j) {
            for (int i = 0; i < n; ++i) {
                for (const auto& order : kOrders) {
                    std::array<int, 3> at{i, j, k};
                    std::array<fem::core::ExternalId, 4> nodes{};
                    nodes[0] = id(at[0], at[1], at[2]);
                    for (int step = 0; step < 3; ++step) {
                        ++at[static_cast<std::size_t>(order[static_cast<std::size_t>(step)])];
                        nodes[static_cast<std::size_t>(step) + 1] = id(at[0], at[1], at[2]);
                    }
                    if (!builder.addElement(fem::core::ElementType::Tet4, element++, nodes)) {
                        throw std::runtime_error("element");
                    }
                }
            }
        }
    }
    auto built = builder.build();
    if (!built) {
        throw std::runtime_error(built.error().message);
    }
    return std::make_shared<const fem::core::Mesh>(std::move(*built));
}

// The peak memory of the process so far, in MB.
double peakMegabytes()
{
#if defined(_WIN32)
    PROCESS_MEMORY_COUNTERS counters{};
    if (GetProcessMemoryInfo(GetCurrentProcess(), &counters, sizeof(counters)) == 0) {
        return 0;
    }
    return static_cast<double>(counters.PeakWorkingSetSize) / 1e6;
#else
    rusage usage{};
    getrusage(RUSAGE_SELF, &usage);
#if defined(__APPLE__)
    return static_cast<double>(usage.ru_maxrss) / 1e6; // bytes
#else
    return static_cast<double>(usage.ru_maxrss) / 1e3; // KB
#endif
#endif
}

// One job, waited for with the 10 ms timer of the interface ticking.
struct Timed
{
    double seconds = 0;
    double longestGap = 0; // ms between two ticks, or since the start
    std::shared_ptr<fem::io::Project> project;
    std::shared_ptr<const fem::render::MeshScene> scene;
};

Timed timed(fem::app::ProjectJob& job, const std::function<bool()>& start)
{
    Timed out;
    QEventLoop loop;
    bool failed = false;
    QString message;
    const auto c1 = QObject::connect(&job, &fem::app::ProjectJob::saved, &loop, &QEventLoop::quit);
    const auto c2 = QObject::connect(&job, &fem::app::ProjectJob::opened, &loop,
                                     [&](const QString& /*path*/, fem::io::ProjectFormat /*format*/,
                                         std::shared_ptr<fem::io::Project> project,
                                         std::shared_ptr<const fem::render::MeshScene> scene) {
                                         out.project = std::move(project);
                                         out.scene = std::move(scene);
                                         loop.quit();
                                     });
    const auto c3 = QObject::connect(&job, &fem::app::ProjectJob::failed, &loop,
                                     [&](const QString& /*path*/, const QString& why) {
                                         failed = true;
                                         message = why;
                                         loop.quit();
                                     });
    QElapsedTimer sinceTick;
    QTimer ticks;
    ticks.setInterval(10);
    QObject::connect(&ticks, &QTimer::timeout, &loop, [&] {
        out.longestGap =
            std::max(out.longestGap, static_cast<double>(sinceTick.nsecsElapsed()) / 1e6);
        sinceTick.restart();
    });

    const auto begin = Clock::now();
    sinceTick.start();
    ticks.start();
    if (!start()) {
        throw std::runtime_error("the job did not start");
    }
    loop.exec();
    ticks.stop();
    out.seconds = secondsSince(begin);
    // Up to the end, as a tick would have seen it.
    out.longestGap = std::max(out.longestGap, static_cast<double>(sinceTick.nsecsElapsed()) / 1e6);
    QObject::disconnect(c1);
    QObject::disconnect(c2);
    QObject::disconnect(c3);
    if (failed) {
        throw std::runtime_error(message.toStdString());
    }
    return out;
}

// Saves `project` to `path` in `format` and opens it, through the job, best
// of `runs`; then restores it in a model, on this thread. A limit of 0 is for
// information only.
void measure(const char* name, const fem::io::Project& project, const QString& path,
             fem::io::ProjectFormat format, double limit, int runs)
{
    const bool binary = format == fem::io::ProjectFormat::Binary;
    fem::app::ProjectJob job;
    double bestSave = 1e300;
    double bestOpen = 1e300;
    double bestRestore = 1e300;
    double longestGap = 0;
    double saveGap = 0;
    double openGap = 0;
    // What the window does before the job starts: the snapshot, a copy of
    // the drawing and the document that shares the meshes and the results.
    double copy = 1e300;
    for (int run = 0; run < runs; ++run) {
        const auto copyStart = Clock::now();
        // NOLINTNEXTLINE(performance-unnecessary-copy-initialization): measured.
        const fem::io::Project copied = project;
        copy = std::min(copy, secondsSince(copyStart));
    }
    for (int run = 0; run < runs; ++run) {
        const Timed saved = timed(job, [&] { return job.save(project, path, format); });
        bestSave = std::min(bestSave, saved.seconds);
        longestGap = std::max(longestGap, saved.longestGap);
        saveGap = std::max(saveGap, saved.longestGap);

        const Timed opened = timed(job, [&] { return job.open(path); });
        bestOpen = std::min(bestOpen, opened.seconds);
        longestGap = std::max(longestGap, opened.longestGap);
        openGap = std::max(openGap, opened.longestGap);

        // The window's next step, on the interface thread: the drawing (as
        // DraftingController::restore puts it back), then the model on it.
        QUndoStack undo;
        fem::geom::Drawing drawing;
        fem::app::ModelController model(&undo, drawing);
        const auto start = Clock::now();
        drawing.restore(
            {opened.project->drawing.entities().begin(), opened.project->drawing.entities().end()},
            opened.project->drawing.lastId());
        model.restore(*opened.project, opened.scene);
        bestRestore = std::min(bestRestore, secondsSince(start));
    }
    std::printf("%s %s: %.1f MB; save %.3f s, open %.3f s (best of %d); longest gap of the "
                "interface %.0f ms; peak memory %.0f MB\n",
                name, binary ? "binary" : "text", static_cast<double>(QFileInfo(path).size()) / 1e6,
                bestSave, bestOpen, runs, longestGap, peakMegabytes());
    std::printf("  then the restore of the drawing and the model on the interface thread: %.3f s\n",
                bestRestore);
    std::printf("  longest gap: %.0f ms saving (the copy of the snapshot alone %.0f ms), %.0f ms "
                "opening%c",
                saveGap, copy * 1e3, openGap, 10);
    if (limit > 0) {
        std::printf("  target <= %.0f s each and gaps <= 100 ms: %s\n", limit,
                    bestSave <= limit && bestOpen <= limit && longestGap <= 100 ? "met"
                                                                                : "NOT met");
    }
}

int run(int argc, char** argv)
{
    const QCoreApplication app(argc, argv);
    const QString output =
        QFileInfo(argc > 1 ? QString::fromLocal8Bit(argv[1]) : QStringLiteral("nfr_005_02.femapp"))
            .absoluteFilePath();
    const int bays = argc > 2 ? std::atoi(argv[2]) : 26;
    const int storeys = argc > 3 ? std::atoi(argv[3]) : 24;
    const QTemporaryDir dir;
    if (!dir.isValid()) {
        throw std::runtime_error("no temporary folder");
    }
    std::printf("peak memory at the start: %.0f MB\n", peakMegabytes());

    // N01
    {
        auto start = Clock::now();
        fem::io::Project project;
        project.drawing = lines(100'000);
        const auto mesh = tetCube(56);
        project.meshes.push_back({.mesh = mesh, .map = nullptr});
        project.mesh = 0;
        project.meshGeneration = 1;
        std::printf("N01: %zu lines, %d nodes, %d Tet4; built in %.2f s; peak memory %.0f MB\n",
                    project.drawing.size(), mesh->nodeCount(), mesh->elementCount(),
                    secondsSince(start), peakMegabytes());
        measure("N01", project, dir.filePath(QStringLiteral("n01.femapp.json")),
                fem::io::ProjectFormat::Text, 0.0, 1);
        // Last, so that the file kept is the binary one.
        measure("N01", project, output, fem::io::ProjectFormat::Binary, 5.0, 3);
        std::printf("  written to %s\n",
                    QDir::toNativeSeparators(output).toLocal8Bit().constData());
    }

    // N02
    {
        auto start = Clock::now();
        fem::perf::Building building;
        fem::perf::build(building, bays, storeys);
        fem::setup::Document document;
        const fem::setup::ItemId uls = fem::perf::prepare(document, building);
        auto meshed = fem::mesher::meshLines(building.drawing);
        if (!meshed) {
            std::fprintf(stderr, "meshing failed\n");
            return 1;
        }
        fem::setup::MeshContext context;
        context.mesh = std::make_shared<const fem::core::Mesh>(std::move(meshed->mesh));
        context.map = std::make_shared<const fem::mesher::LineMeshMap>(std::move(meshed->map));
        context.generation = 1;
        context.drawingRevision = building.drawing.revision();
        const fem::setup::CaseOutcome outcome =
            fem::setup::runCase(document, building.drawing, context, uls, {});
        if (!outcome.result) {
            std::fprintf(stderr, "the analysis failed\n");
            return 1;
        }
        fem::io::Project project;
        project.drawing = std::move(building.drawing);
        project.document = std::move(document);
        project.meshes.push_back({.mesh = context.mesh, .map = context.map});
        project.mesh = 0;
        project.meshGeneration = 1;
        project.meshCurrent = true;
        project.results.push_back(
            {.result = std::make_shared<fem::setup::AnalysisResult>(*outcome.result),
             .current = true});
        std::printf("N02: %zu pieces, %d elements; meshed and analysed in %.1f s\n",
                    project.drawing.size(), context.mesh->elementCount(), secondsSince(start));
        measure("N02", project, dir.filePath(QStringLiteral("n02.femapp")),
                fem::io::ProjectFormat::Binary, 2.0, 3);
        measure("N02", project, dir.filePath(QStringLiteral("n02.femapp.json")),
                fem::io::ProjectFormat::Text, 0.0, 1);
    }
    return 0;
}

} // namespace

int main(int argc, char** argv)
{
    try {
        return run(argc, argv);
    } catch (const std::exception& error) {
        std::fprintf(stderr, "%s\n", error.what());
        return 1;
    }
}
