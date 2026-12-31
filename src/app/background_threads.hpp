#pragma once

// The worker threads of the app. A worker keeps its own data and may outlive
// the object that started it, but never main(): the tables it reads are freed
// there, and a file it writes would be cut short. Used from the thread of the
// interface only. Header only: the tests build some of the jobs by themselves.

#include <QObject>
#include <QPointer>
#include <QThread>

#include <vector>

namespace fem::app {

namespace detail {

inline std::vector<QPointer<QThread>>& workers()
{
    static std::vector<QPointer<QThread>> list;
    return list;
}

} // namespace detail

// Starts a thread made by QThread::create; it deletes itself once finished.
inline void startWorker(QThread* thread)
{
    auto& list = detail::workers();
    std::erase_if(list, [](const QPointer<QThread>& worker) { return worker.isNull(); });
    list.emplace_back(thread);
    QObject::connect(thread, &QThread::finished, thread, &QObject::deleteLater);
    thread->start();
}

// Waits for all of them: at the end of the app, after the objects that ask
// their own to stop are gone.
inline void waitForWorkers()
{
    for (const QPointer<QThread>& worker : detail::workers()) {
        if (worker) {
            worker->wait();
        }
    }
    detail::workers().clear();
}

} // namespace fem::app
