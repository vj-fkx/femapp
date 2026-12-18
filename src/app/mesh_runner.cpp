#include "line_mesh_job.hpp"

#include <QThread>

#include <exception>
#include <memory>
#include <optional>
#include <utility>

namespace fem::app {

LineMeshJob::LineMeshJob(QObject* parent)
    : QObject(parent)
{}

bool LineMeshJob::start(const geom::Drawing& drawing, const mesher::DrawingMeshOptions& options)
{
    if (m_running) {
        return false;
    }
    m_running = true;
    m_stop = std::stop_source{};

    // Filled on the worker thread, read back on the thread of this object
    // once the worker has finished.
    struct Result
    {
        geom::Drawing drawing;
        std::uint64_t revision = 0;
        mesher::DrawingMeshOptions options;
        std::stop_token stop;
        std::shared_ptr<const render::MeshScene> scene;
        mesher::DrawingMeshReport report;
        std::shared_ptr<const mesher::LineMeshMap> map;
        std::optional<mesher::DrawingMeshError> error;
    };
    auto result = std::make_shared<Result>();
    result->drawing = drawing;
    // REQ-018-33: a dimension does not make the mesh out of date.
    result->revision = drawing.geometryRevision();
    result->options = options;
    result->stop = m_stop.get_token();

    // NOLINTNEXTLINE(bugprone-exception-escape): only allocation failures can escape.
    QThread* thread = QThread::create([result] {
        auto meshed = mesher::meshDrawing(result->drawing, result->options,
                                          mesher::MeshProgress{.report = {}, .stop = result->stop});
        if (!meshed) {
            result->error = std::move(meshed.error());
            return;
        }
        result->report = std::move(meshed->report);
        result->map = std::make_shared<const mesher::DrawingMeshMap>(std::move(meshed->map));
        result->scene =
            render::buildMeshScene(std::make_shared<const core::Mesh>(std::move(meshed->mesh)));
    });
    // Queued: QThread::finished is emitted on the worker thread.
    connect(thread, &QThread::finished, this, [this, result] {
        m_running = false;
        if (result->scene) {
            emit finished(result->scene, result->report, result->map, result->revision);
        } else {
            emit failed(result->error.value_or(mesher::DrawingMeshError{}));
        }
    });
    connect(thread, &QThread::finished, thread, &QObject::deleteLater);
    thread->start();
    return true;
}

void LineMeshJob::cancel()
{
    if (m_running) {
        m_stop.request_stop();
    }
}

} // namespace fem::app
