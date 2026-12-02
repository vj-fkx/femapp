#include "project_job.hpp"

#include <fem/core/version.hpp>

#include <QThread>

#include <filesystem>
#include <optional>
#include <string>
#include <utility>

namespace fem::app {

namespace {

std::filesystem::path pathOf(const QString& path)
{
    return {path.toStdU16String()};
}

// What a job that threw (out of memory, mostly) tells.
io::ProjectError thrownError(io::ProjectError::Kind kind)
{
    return {.kind = kind, .where = {}, .detail = "out of memory or an internal error"};
}

} // namespace

ProjectJob::ProjectJob(QObject* parent)
    : QObject(parent)
{}

bool ProjectJob::run(std::function<void()> work, std::function<void(bool thrown)> done)
{
    if (m_running) {
        return false;
    }
    m_running = true;
    struct Worker
    {
        std::thread::id id;
        bool thrown = false;
    };
    auto state = std::make_shared<Worker>();
    // What the work throws is told to `done`, not let out of the thread.
    QThread* worker = QThread::create([work = std::move(work), state]() noexcept {
        state->id = std::this_thread::get_id();
        try {
            work();
        } catch (...) {
            state->thrown = true;
        }
    });
    // Queued: QThread::finished is emitted on the worker thread.
    connect(worker, &QThread::finished, this, [this, done = std::move(done), state] {
        m_running = false;
        m_lastThread = state->id;
        done(state->thrown);
    });
    connect(worker, &QThread::finished, worker, &QObject::deleteLater);
    worker->start();
    return true;
}

bool ProjectJob::open(const QString& path)
{
    struct Result
    {
        std::optional<io::LoadedProject> loaded;
        std::shared_ptr<const render::MeshScene> scene;
        io::ProjectError error;
    };
    auto result = std::make_shared<Result>();
    const std::filesystem::path file = pathOf(path);
    return run(
        // NOLINTNEXTLINE(bugprone-exception-escape): run() catches what it throws.
        [result, file] {
            auto loaded = io::loadProject(file);
            if (!loaded) {
                result->error = std::move(loaded.error());
                return;
            }
            const io::Project& project = loaded->project;
            if (project.mesh && *project.mesh < project.meshes.size()) {
                result->scene = render::buildMeshScene(project.meshes.at(*project.mesh).mesh);
            }
            result->loaded = std::move(*loaded);
        },
        [this, result, path](bool thrown) {
            if (thrown) {
                result->loaded.reset();
                result->error = thrownError(io::ProjectError::Kind::CannotOpen);
            }
            if (!result->loaded) {
                emit failed(path, projectErrorMessage(result->error, path));
                return;
            }
            emit opened(path, result->loaded->format,
                        std::make_shared<io::Project>(std::move(result->loaded->project)),
                        result->scene);
        });
}

bool ProjectJob::save(io::Project snapshot, const QString& path, io::ProjectFormat format)
{
    struct Result
    {
        io::Project project;
        std::optional<io::ProjectError> error;
    };
    auto result = std::make_shared<Result>();
    result->project = std::move(snapshot);
    const std::filesystem::path file = pathOf(path);
    return run(
        // NOLINTNEXTLINE(bugprone-exception-escape): run() catches what it throws.
        [result, file, format] {
            auto written = io::saveProject(result->project, file, core::versionString(), format);
            if (!written) {
                result->error = std::move(written.error());
            }
            // The copies go on the worker too.
            result->project = io::Project{};
        },
        [this, result, path](bool thrown) {
            if (thrown) {
                result->error = thrownError(io::ProjectError::Kind::CannotWrite);
            }
            if (result->error) {
                emit failed(path, projectErrorMessage(*result->error, path));
            } else {
                emit saved(path);
            }
        });
}

bool ProjectJob::autosave(io::Project snapshot, const QString& path)
{
    return save(std::move(snapshot), path, io::ProjectFormat::Binary);
}

bool ProjectJob::exportVtu(io::VtuExport what, std::vector<std::shared_ptr<const void>> keepAlive,
                           const QString& path)
{
    struct Result
    {
        io::VtuExport what;
        std::vector<std::shared_ptr<const void>> keepAlive;
        QStringList warnings;
        std::optional<io::ProjectError> error;
    };
    auto result = std::make_shared<Result>();
    result->what = std::move(what);
    result->keepAlive = std::move(keepAlive);
    const std::filesystem::path file = pathOf(path);
    return run(
        // NOLINTNEXTLINE(bugprone-exception-escape): run() catches what it throws.
        [result, file] {
            auto exported = io::exportVtu(result->what, file);
            if (!exported) {
                result->error = std::move(exported.error());
                return;
            }
            for (const io::VtuWarning& warning : *exported) {
                result->warnings.append(QString::fromStdString(warning.detail));
            }
        },
        [this, result, path](bool thrown) {
            result->keepAlive.clear();
            if (thrown) {
                result->error = thrownError(io::ProjectError::Kind::CannotWrite);
            }
            if (result->error) {
                emit failed(path, projectErrorMessage(*result->error, path));
            } else {
                emit exported(path, result->warnings);
            }
        });
}

} // namespace fem::app
