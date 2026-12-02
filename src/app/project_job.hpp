#pragma once

// Feature 014 (design §5, §6; REQ-014-07, 18, 20): opening, saving,
// autosaving and exporting the project on a worker thread, one job at a
// time, as LineMeshJob and MeshImport do. Saving and exporting work on a
// snapshot taken on the interface thread; the outcomes come back on the
// thread of this object.

#include <fem/io/project.hpp>
#include <fem/io/vtu_export.hpp>
#include <fem/render/mesh_scene.hpp>

#include <QObject>
#include <QString>
#include <QStringList>

#include <functional>
#include <memory>
#include <thread>
#include <vector>

namespace fem::app {

// REQ-014-07: why a file could not be read or written, for the user.
[[nodiscard]] QString projectErrorMessage(const io::ProjectError& error, const QString& path);

class ProjectJob : public QObject
{
    Q_OBJECT

public:
    explicit ProjectJob(QObject* parent = nullptr);

    [[nodiscard]] bool isRunning() const noexcept { return m_running; }
    // The thread the last job ran on, for the tests.
    [[nodiscard]] std::thread::id lastThread() const noexcept { return m_lastThread; }

    // Each is refused (returns false) while another job runs.
    // The file and the scene of its current mesh; opened() or failed().
    bool open(const QString& path);
    // In `format`, through a .tmp file (REQ-014-08); saved() or failed().
    bool save(io::Project snapshot, const QString& path, io::ProjectFormat format);
    // The recovery copy, always binary (REQ-014-13, 20); saved() or failed()
    // with the recovery path, by which the window tells it from a save.
    bool autosave(io::Project snapshot, const QString& path);
    // REQ-014-15 to 17: `keepAlive` holds what `what` points to (the meshes
    // and the results) until the export is done; exported() or failed().
    bool exportVtu(io::VtuExport what, std::vector<std::shared_ptr<const void>> keepAlive,
                   const QString& path);

signals:
    void opened(const QString& path, fem::io::ProjectFormat format,
                std::shared_ptr<fem::io::Project> project,
                std::shared_ptr<const fem::render::MeshScene> scene);
    void saved(const QString& path);
    void exported(const QString& path, const QStringList& warnings);
    // The message is the user's (projectErrorMessage).
    void failed(const QString& path, const QString& message);

private:
    // Runs `work` on a worker thread, then `done` on this object's thread,
    // telling whether `work` threw (out of memory, mostly).
    bool run(std::function<void()> work, std::function<void(bool thrown)> done);

    bool m_running = false;
    std::thread::id m_lastThread;
};

} // namespace fem::app
