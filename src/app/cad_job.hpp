#pragma once

// Feature 020 (design §4, §6; REQ-020-01, 02, 04, 06, 21, 25): the CAD
// import and export on a worker thread, one at a time, with the progress
// and the cancel.

#include <fem/geom/cad_exchange.hpp>
#include <fem/geom/drawing.hpp>

#include <QObject>
#include <QPointer>
#include <QString>
#include <QThread>

#include <atomic>
#include <memory>
#include <stop_token>
#include <vector>

namespace fem::app {

class CadJob : public QObject
{
    Q_OBJECT

public:
    explicit CadJob(QObject* parent = nullptr);
    ~CadJob() override;
    CadJob(const CadJob&) = delete;
    CadJob& operator=(const CadJob&) = delete;
    CadJob(CadJob&&) = delete;
    CadJob& operator=(CadJob&&) = delete;

    [[nodiscard]] bool isRunning() const noexcept { return m_running; }

    // Refused (false) while another runs. `unit`: the size of a drawing
    // unit in metres.
    bool import(const QString& path, double unit);
    // `snapshot`: a copy of the drawing; `selection` empty for all of it.
    bool exportTo(std::shared_ptr<const geom::Drawing> snapshot,
                  std::vector<geom::EntityId> selection, const QString& path, double unit);
    // The work stops at its next check; `failed` comes with the cancel.
    void cancel();

signals:
    void progress(double fraction);
    void imported(const QString& path, std::shared_ptr<const fem::geom::CadImport> result);
    void exported(const QString& path, const fem::geom::CadReport& report);
    void failed(const QString& path, const QString& message);

private:
    // Runs `work` on a thread; `done` back on the thread of this object.
    template <typename Work, typename Done>
    void run(Work work, Done done);

    bool m_running = false;
    std::stop_source m_stop;
    QPointer<QThread> m_thread; // gone once finished
    // The last fraction sent, in thousandths, so that the queue is not
    // flooded.
    std::shared_ptr<std::atomic<int>> m_sent;
};

} // namespace fem::app
