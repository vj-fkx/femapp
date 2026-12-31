// The end of the app waits for its worker threads: they read tables and write
// files that must not go before them.

#include "background_threads.hpp"
#include "test_application.hpp"

#include <QEventLoop>
#include <QObject>
#include <QPointer>
#include <QThread>
#include <QTimer>

#include <catch2/catch_test_macros.hpp>

#include <atomic>
#include <chrono>
#include <thread>

TEST_CASE("the end of the app waits for the workers", "[app][threads]")
{
    fem::app::test::application();
    std::atomic<int> ended = 0;
    const auto work = [&ended](int milliseconds) {
        return [&ended, milliseconds] {
            std::this_thread::sleep_for(std::chrono::milliseconds(milliseconds));
            ++ended;
        };
    };
    fem::app::waitForWorkers(); // none

    // One already gone, by its own deleteLater, and two still at work.
    const QPointer<QThread> first = QThread::create(work(0));
    fem::app::startWorker(first);
    QEventLoop loop;
    QObject::connect(first, &QObject::destroyed, &loop, &QEventLoop::quit);
    QTimer::singleShot(10000, &loop, &QEventLoop::quit);
    loop.exec();
    CHECK(first.isNull());
    fem::app::startWorker(QThread::create(work(200)));
    fem::app::startWorker(QThread::create(work(50)));
    fem::app::waitForWorkers();
    CHECK(ended == 3);
}
