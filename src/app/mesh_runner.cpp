#include "mesh_runner.hpp"

#include <QThread>

#include <memory>
#include <optional>
#include <utility>

namespace fem::app {

namespace {

// REQ-023-19 (design §5.6): the share of each part of a run.
constexpr double kMeshEnd = 0.80;
constexpr double kQualityEnd = 0.95;

} // namespace

void MeshRunner::Shared::raise(double value) noexcept
{
    double current = fraction.load();
    while (value > current && !fraction.compare_exchange_weak(current, value)) {
    }
}

MeshRunner::MeshRunner(QObject* parent)
    : QObject(parent)
    , m_shared(std::make_shared<Shared>())
{}

MeshRunner::~MeshRunner()
{
    // The worker keeps its own data; it stops early and its result is lost.
    m_stop.request_stop();
}

bool MeshRunner::start(const geom::Drawing& drawing, const mesher::DrawingMeshOptions& options)
{
    if (m_running) {
        return false;
    }
    m_running = true;
    m_stop = std::stop_source{};
    m_shared = std::make_shared<Shared>();

    // Filled on the worker thread, read back on the thread of this object
    // once the worker has finished.
    struct Result
    {
        geom::Drawing drawing;
        std::uint64_t revision = 0;
        mesher::DrawingMeshOptions options;
        std::stop_token stop;
        std::shared_ptr<Shared> shared;
        std::shared_ptr<const render::MeshScene> scene;
        mesher::DrawingMeshReport report;
        std::shared_ptr<const mesher::LineMeshMap> map;
        std::shared_ptr<const mesher::MeshQuality> quality;
        std::optional<mesher::DrawingMeshError> error;
    };
    auto result = std::make_shared<Result>();
    result->drawing = drawing;
    // REQ-018-33: a dimension does not make the mesh out of date.
    result->revision = drawing.geometryRevision();
    result->options = options;
    result->stop = m_stop.get_token();
    result->shared = m_shared;

    // NOLINTNEXTLINE(bugprone-exception-escape): only allocation failures can escape.
    QThread* thread = QThread::create([result] {
        Shared& shared = *result->shared;
        const auto setStage = [&shared](mesher::MeshStage stage, int done, int total) {
            shared.stage.store(static_cast<int>(stage));
            shared.done.store(done);
            shared.total.store(total);
        };
        const auto cancelled = [&result] {
            result->error =
                mesher::DrawingMeshError{.kind = mesher::DrawingMeshError::Kind::Cancelled};
        };

        // REQ-023-19: the mesh, 0 to 0.80.
        setStage(mesher::MeshStage::Bars, 0, 0);
        auto meshed = mesher::meshDrawing(
            result->drawing, result->options,
            mesher::MeshProgress{.report = [&shared](double f) { shared.raise(f * kMeshEnd); },
                                 .stop = result->stop,
                                 .stage = setStage});
        if (!meshed) {
            result->error = std::move(meshed.error());
            return;
        }
        shared.raise(kMeshEnd);
        if (result->stop.stop_requested()) {
            cancelled();
            return;
        }

        // REQ-023-18: the quality, 0.80 to 0.95.
        auto mesh = std::make_shared<const core::Mesh>(std::move(meshed->mesh));
        setStage(mesher::MeshStage::Quality, 0, 0);
        auto quality = mesher::computeQuality(
            *mesh,
            mesher::MeshProgress{
                .report =
                    [&shared](double f) { shared.raise(kMeshEnd + f * (kQualityEnd - kMeshEnd)); },
                .stop = result->stop});
        if (!quality || result->stop.stop_requested()) {
            cancelled();
            return;
        }
        shared.raise(kQualityEnd);

        // The scene, 0.95 to 1.
        setStage(mesher::MeshStage::Scene, 0, 0);
        auto scene = render::buildMeshScene(std::move(mesh), nullptr, result->stop);
        if (!scene || result->stop.stop_requested()) {
            cancelled();
            return;
        }
        shared.raise(1.0);
        result->report = std::move(meshed->report);
        result->map = std::make_shared<const mesher::DrawingMeshMap>(std::move(meshed->map));
        result->quality = std::make_shared<const mesher::MeshQuality>(std::move(*quality));
        result->scene = std::move(scene);
    });
    // Queued: QThread::finished is emitted on the worker thread.
    connect(thread, &QThread::finished, this, [this, result] {
        m_running = false;
        if (result->scene) {
            emit finished(result->scene, result->report, result->map, result->quality,
                          result->revision);
        } else {
            emit failed(result->error.value_or(mesher::DrawingMeshError{}));
        }
    });
    connect(thread, &QThread::finished, thread, &QObject::deleteLater);
    thread->start();
    emit started();
    return true;
}

void MeshRunner::cancel()
{
    if (m_running) {
        m_stop.request_stop();
    }
}

MeshRunner::Progress MeshRunner::progress() const
{
    const Shared& shared = *m_shared;
    return Progress{.stage = static_cast<mesher::MeshStage>(shared.stage.load()),
                    .done = shared.done.load(),
                    .total = shared.total.load(),
                    .fraction = shared.fraction.load()};
}

} // namespace fem::app
