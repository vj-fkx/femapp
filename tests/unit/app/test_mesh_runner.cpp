#include "mesh_runner.hpp"
#include "test_application.hpp"

#include <fem/geom/solid.hpp>
#include <fem/geom/ucs.hpp>
#include <fem/mesher/mesh_quality.hpp>

#include <QCoreApplication>
#include <QElapsedTimer>
#include <QEventLoop>
#include <QTimer>

#include <catch2/catch_test_macros.hpp>

#include <bit>
#include <cmath>
#include <cstdint>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

// Feature 009, T11 (REQ-009-13, 14): the mesh of a drawing made on a worker
// thread and handed back on the thread of the job. Feature 023, T05
// (REQ-023-18, 19, 20, NFR-023-04): the MeshRunner, with the quality, the
// stages, the fraction and the cancellation.

namespace {

// The value of an optional a test has just required: clang-tidy's
// bugprone-unchecked-optional-access does not see through Catch2's REQUIRE.
template <typename T>
const T& checked(const std::optional<T>& value)
{
    if (!value.has_value()) {
        throw std::logic_error("the optional is empty");
    }
    return *value;
}

using fem::geom::Drawing;
using fem::geom::DrawingEdit;
using fem::geom::Entity;
using fem::geom::LineEntity;
using fem::geom::RegionEdge;
using fem::geom::RegionEntity;
using fem::geom::RegionLoop;
using fem::geom::Vec3;
using fem::mesher::MeshStage;

using fem::app::test::application;

void addLine(Drawing& drawing, const Vec3& a, const Vec3& b)
{
    DrawingEdit edit;
    edit.added.push_back(Entity{.id = drawing.nextId(), .shape = LineEntity{.start = a, .end = b}});
    drawing.apply(edit);
}

// A free square region (022: free is the default) [x, x + size]^2 in z = 0.
void addSquare(Drawing& drawing, double x, double y, double size)
{
    const std::vector<Vec3> points = {Vec3(x, y, 0), Vec3(x + size, y, 0),
                                      Vec3(x + size, y + size, 0), Vec3(x, y + size, 0)};
    RegionLoop loop;
    for (std::size_t k = 0; k < points.size(); ++k) {
        loop.push_back(RegionEdge{
            .shape = LineEntity{.start = points[k], .end = points[(k + 1) % points.size()]},
            .reversed = false});
    }
    RegionEntity region;
    region.loops.push_back(std::move(loop));
    region.mesh.method = fem::geom::RegionMethod::Free;
    DrawingEdit edit;
    edit.added.push_back(Entity{.id = drawing.nextId(), .shape = std::move(region)});
    drawing.apply(edit);
}

// `rows` x `rows` squares of side 10, apart from each other.
Drawing manySquares(int rows)
{
    Drawing drawing;
    for (int i = 0; i < rows; ++i) {
        for (int j = 0; j < rows; ++j) {
            addSquare(drawing, 12.0 * i, 12.0 * j, 10.0);
        }
    }
    return drawing;
}

fem::mesher::DrawingMeshOptions sized(double h)
{
    fem::mesher::DrawingMeshOptions options;
    options.lines.defaults.length = h;
    return options;
}

struct Outcome
{
    std::shared_ptr<const fem::render::MeshScene> scene;
    std::shared_ptr<const fem::mesher::LineMeshMap> map;
    std::shared_ptr<const fem::mesher::MeshQuality> quality;
    bool finished = false;
    fem::mesher::DrawingMeshReport report;
    std::uint64_t revision = 0;
    bool failed = false;
    fem::mesher::DrawingMeshError error;
};

// Connects the outcome to the runner and quits `loop` when it ends.
void watch(fem::app::MeshRunner& runner, Outcome& outcome, QEventLoop& loop)
{
    QObject::connect(&runner, &fem::app::MeshRunner::finished, &loop,
                     [&](std::shared_ptr<const fem::render::MeshScene> scene,
                         const fem::mesher::DrawingMeshReport& report,
                         std::shared_ptr<const fem::mesher::LineMeshMap> map,
                         std::shared_ptr<const fem::mesher::MeshQuality> quality,
                         std::uint64_t revision) {
                         outcome.scene = std::move(scene);
                         outcome.map = std::move(map);
                         outcome.quality = std::move(quality);
                         outcome.finished = true;
                         outcome.report = report;
                         outcome.revision = revision;
                         loop.quit();
                     });
    QObject::connect(&runner, &fem::app::MeshRunner::failed, &loop,
                     [&](const fem::mesher::DrawingMeshError& error) {
                         outcome.failed = true;
                         outcome.error = error;
                         loop.quit();
                     });
}

// Waits for the runner to finish or fail (at most 60 s).
void waitFor(fem::app::MeshRunner& runner, Outcome& outcome)
{
    QEventLoop loop;
    watch(runner, outcome, loop);
    QTimer::singleShot(60000, &loop, &QEventLoop::quit);
    loop.exec();
}

bool sameBits(const fem::mesher::ElementQuality& a, const fem::mesher::ElementQuality& b)
{
    // Bitwise, member by member: NaN equals NaN, and one thread count gives
    // the same bits.
    const auto bits = [](float v) { return std::bit_cast<std::uint32_t>(v); };
    return bits(a.scaledJacobian) == bits(b.scaledJacobian) &&
           bits(a.aspectRatio) == bits(b.aspectRatio) && bits(a.minAngle) == bits(b.minAngle) &&
           bits(a.maxAngle) == bits(b.maxAngle);
}

} // namespace

TEST_CASE("a drawing is meshed on a worker thread", "[app][mesh]")
{
    application();
    Drawing drawing;
    addLine(drawing, Vec3(0, 0, 0), Vec3(0, 6, 0));
    addLine(drawing, Vec3(0, 3, 0), Vec3(4, 3, 0));
    fem::app::MeshRunner job;
    int started = 0;
    QObject::connect(&job, &fem::app::MeshRunner::started, [&started] { ++started; });
    REQUIRE(job.start(drawing, {}));
    CHECK(started == 1);
    CHECK(job.isRunning());
    // A second start while the first runs is ignored.
    CHECK_FALSE(job.start(drawing, {}));
    CHECK(started == 1);
    Outcome outcome;
    waitFor(job, outcome);
    CHECK_FALSE(job.isRunning());
    REQUIRE(outcome.scene != nullptr);
    CHECK(outcome.scene->mesh().nodeCount() == 4);
    REQUIRE(outcome.finished);
    CHECK(outcome.report.elements == 3);
    CHECK(outcome.report.lines.splits.size() == 1);
    CHECK(outcome.revision == drawing.revision());
    // Feature 010: the map of the mesh to the drawing comes with it.
    REQUIRE(outcome.map != nullptr);
    CHECK(outcome.map->elements.size() == 3);
    CHECK(outcome.map->nodes.size() == 4);
    // REQ-023-18: the quality too; bars have none.
    REQUIRE(outcome.quality != nullptr);
    CHECK(outcome.quality->elements.size() == 3);
    CHECK(std::isnan(outcome.quality->elements.front().scaledJacobian));
    CHECK(job.progress().fraction == 1.0);
    // Free again.
    CHECK(job.start(drawing, {}));
    Outcome again;
    waitFor(job, again);
    CHECK(again.scene != nullptr);
}

TEST_CASE("a drawing without lines fails", "[app][mesh]")
{
    application();
    const Drawing drawing;
    fem::app::MeshRunner job;
    REQUIRE(job.start(drawing, {}));
    Outcome outcome;
    waitFor(job, outcome);
    CHECK(outcome.scene == nullptr);
    REQUIRE(outcome.failed);
    // 021: nothing to mesh (no bars, no regions).
    CHECK(outcome.error.kind == fem::mesher::DrawingMeshError::Kind::Nothing);
}

TEST_CASE("the runner delivers the quality of the mesh", "[app][mesh][quality]")
{
    // REQ-023-18: the quality of every element, as computeQuality gives it.
    application();
    Drawing drawing;
    addSquare(drawing, 0, 0, 4);
    addLine(drawing, Vec3(-3, 0, 0), Vec3(0, 0, 0));
    fem::app::MeshRunner job;
    REQUIRE(job.start(drawing, sized(0.5)));
    Outcome outcome;
    waitFor(job, outcome);
    REQUIRE(outcome.finished);
    REQUIRE(outcome.quality != nullptr);
    const fem::core::Mesh& mesh = outcome.scene->mesh();
    const auto expected = fem::mesher::computeQuality(mesh);
    REQUIRE(expected.has_value());
    REQUIRE(outcome.quality->elements.size() == static_cast<std::size_t>(mesh.elementCount()));
    REQUIRE(checked(expected).elements.size() == outcome.quality->elements.size());
    int measured = 0;
    for (std::size_t e = 0; e < checked(expected).elements.size(); ++e) {
        CHECK(sameBits(outcome.quality->elements[e], checked(expected).elements[e]));
        measured += std::isnan(checked(expected).elements[e].scaledJacobian) ? 0 : 1;
    }
    CHECK(measured > 0);
}

TEST_CASE("the runner tells its stages and a growing fraction", "[app][mesh][progress]")
{
    // REQ-023-19, NFR-023-04: read as the status bar does, every 100 ms.
    application();
    const Drawing drawing = manySquares(6);
    fem::app::MeshRunner job;
    REQUIRE(job.start(drawing, sized(0.4)));

    std::vector<fem::app::MeshRunner::Progress> reads;
    QElapsedTimer clock;
    clock.start();
    QTimer poll;
    QObject::connect(&poll, &QTimer::timeout, [&] { reads.push_back(job.progress()); });
    poll.start(100);
    Outcome outcome;
    waitFor(job, outcome);
    poll.stop();
    const double seconds = static_cast<double>(clock.elapsed()) / 1000.0;
    reads.push_back(job.progress());
    REQUIRE(outcome.finished);

    // At least 4 reads a second (the timer fires about 10).
    CHECK(static_cast<double>(reads.size()) >= std::floor(4.0 * seconds));
    // The fraction never goes back. meshDrawing tells the regions and the
    // bars in its own order; then come the quality and the scene, for good.
    const auto late = [](MeshStage stage) {
        return stage == MeshStage::Quality || stage == MeshStage::Scene;
    };
    for (std::size_t k = 1; k < reads.size(); ++k) {
        CHECK(reads[k].fraction >= reads[k - 1].fraction);
        if (late(reads[k - 1].stage)) {
            CHECK(static_cast<int>(reads[k].stage) >= static_cast<int>(reads[k - 1].stage));
        }
        if (reads[k].stage == MeshStage::Regions && reads[k - 1].stage == MeshStage::Regions) {
            CHECK(reads[k].done >= reads[k - 1].done);
        }
    }
    for (const auto& read : reads) {
        CHECK(read.fraction >= 0.0);
        CHECK(read.fraction <= 1.0);
        if (read.stage == MeshStage::Regions && read.total > 0) {
            CHECK(read.total == 36);
            CHECK(read.done <= read.total);
        }
        if (late(read.stage)) {
            CHECK(read.fraction >= 0.80);
        }
    }
    CHECK(reads.back().fraction == 1.0);
    CHECK(reads.back().stage == MeshStage::Scene);
}

TEST_CASE("a cancelled run keeps nothing", "[app][mesh][cancel]")
{
    // REQ-023-20: failed(Cancelled) within 0.5 s, never finished.
    application();
    const Drawing drawing = manySquares(8);
    fem::app::MeshRunner job;
    REQUIRE(job.start(drawing, sized(0.2)));

    Outcome outcome;
    QEventLoop loop;
    watch(job, outcome, loop);
    QElapsedTimer sinceCancel;
    QTimer::singleShot(300, [&] {
        sinceCancel.start();
        job.cancel();
    });
    QTimer::singleShot(60000, &loop, &QEventLoop::quit);
    loop.exec();

    if (outcome.finished) {
        // Too fast a machine: done before the cancel; nothing to check.
        SUCCEED("finished before the cancel");
        return;
    }
    REQUIRE(outcome.failed);
    CHECK(outcome.error.kind == fem::mesher::DrawingMeshError::Kind::Cancelled);
    // The limit is of an optimized build; without it (the coverage job) the
    // work between two checks takes several times longer.
#ifdef NDEBUG
    CHECK(sinceCancel.elapsed() <= 500);
#else
    CHECK(sinceCancel.elapsed() <= 5000);
#endif
    CHECK(outcome.scene == nullptr);
    CHECK_FALSE(job.isRunning());
    // Free again after a cancel.
    Drawing small;
    addLine(small, Vec3(0, 0, 0), Vec3(1, 0, 0));
    REQUIRE(job.start(small, {}));
    Outcome again;
    waitFor(job, again);
    CHECK(again.finished);
}

TEST_CASE("the runner meshes solids and tells their stage", "[app][mesh][progress][sweep]")
{
    // REQ-026-12, 19: a hundred blocks apart, polled all the time.
    application();
    Drawing drawing;
    for (int i = 0; i < 100; ++i) {
        auto box =
            fem::geom::makeBox(fem::geom::WorkPlane{}, Vec3(3.0 * i, 0, 0), Vec3(1, 1, 1), 1e-9);
        REQUIRE(box.has_value());
        box->mesh.method = fem::geom::RegionMethod::Structured;
        DrawingEdit edit;
        edit.added.push_back(Entity{.id = drawing.nextId(), .shape = *box});
        drawing.apply(edit);
    }
    fem::app::MeshRunner job;
    REQUIRE(job.start(drawing, sized(0.1)));
    std::vector<fem::app::MeshRunner::Progress> reads;
    QTimer poll;
    QObject::connect(&poll, &QTimer::timeout, [&] { reads.push_back(job.progress()); });
    poll.start(1);
    Outcome outcome;
    waitFor(job, outcome);
    poll.stop();
    REQUIRE(outcome.finished);
    // 100 blocks of 10 x 10 x 10.
    CHECK(outcome.report.elements == 100000);
    CHECK(outcome.report.sweeps.meshed.size() == 100);
    bool solids = false;
    for (std::size_t k = 0; k < reads.size(); ++k) {
        CHECK((k == 0 || reads[k].fraction >= reads[k - 1].fraction));
        if (reads[k].stage == MeshStage::Solids && reads[k].total > 0) {
            solids = true;
            CHECK(reads[k].total == 100);
            CHECK(reads[k].done <= 100);
            CHECK(reads[k].fraction <= 0.80);
        }
    }
    CHECK(solids);
    CHECK(job.progress().fraction == 1.0);
}
