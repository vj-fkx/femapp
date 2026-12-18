#include "cad_job.hpp"

#include "cad_text.hpp"

#include <fem/io/dxf.hpp>

#include <QMetaObject>
#include <QThread>

#include <algorithm>
#include <array>
#include <cmath>
#include <exception>
#include <filesystem>
#include <fstream>
#include <memory>
#include <new>
#include <optional>
#include <string>
#include <utility>

namespace fem::app {

namespace {

constexpr int kSteps = 1000;
constexpr std::size_t kHead = 4096;

[[nodiscard]] std::filesystem::path pathOf(const QString& path)
{
    return {path.toStdU16String()};
}

// The first bytes, for cadFormatOf.
[[nodiscard]] std::string headOf(const std::filesystem::path& file)
{
    std::ifstream in(file, std::ios::binary);
    std::array<char, kHead> buffer{};
    in.read(buffer.data(), buffer.size());
    return {buffer.data(), static_cast<std::size_t>(std::max<std::streamsize>(in.gcount(), 0))};
}

[[nodiscard]] bool isDxfPath(const QString& path)
{
    return path.endsWith(QStringLiteral(".dxf"), Qt::CaseInsensitive);
}

} // namespace

CadJob::CadJob(QObject* parent)
    : QObject(parent)
    , m_sent(std::make_shared<std::atomic<int>>(0))
{}

template <typename Work, typename Done>
void CadJob::run(Work work, Done done)
{
    m_running = true;
    m_stop = std::stop_source{};
    m_sent->store(-1);
    const std::stop_token token = m_stop.get_token();
    // The progress goes back queued, at most a thousand times.
    const std::shared_ptr<std::atomic<int>> sent = m_sent;
    const geom::CadProgress reporter{
        .report =
            [this, sent](double fraction) {
                const int step =
                    static_cast<int>(std::lround(std::clamp(fraction, 0.0, 1.0) * kSteps));
                if (sent->exchange(step) != step) {
                    // From the worker thread: the receivers in the interface
                    // thread get it queued (Qt::AutoConnection).
                    emit this->progress(static_cast<double>(step) / kSteps);
                }
            },
        .stop = token};
    auto shared = std::make_shared<decltype(work(reporter))>();
    auto failure = std::make_shared<std::optional<QString>>();
    QThread* thread =
        // NOLINTNEXTLINE(bugprone-exception-escape): what escapes is caught here.
        QThread::create([work = std::move(work), reporter, shared, failure]() mutable {
            try {
                *shared = work(reporter);
            } catch (const std::bad_alloc&) {
                *failure = tr("There is not enough memory.");
            } catch (const std::exception& error) {
                *failure = QString::fromUtf8(error.what());
            }
        });
    connect(thread, &QThread::finished, this,
            [this, shared, failure, done = std::move(done)]() mutable {
                m_running = false;
                done(std::move(*shared), *failure);
            });
    connect(thread, &QThread::finished, thread, &QObject::deleteLater);
    thread->start();
}

bool CadJob::import(const QString& path, double unit)
{
    if (m_running) {
        return false;
    }
    const std::filesystem::path file = pathOf(path);
    using Result = tl::expected<geom::CadImport, geom::CadReadError>;
    run(
        // NOLINTNEXTLINE(bugprone-exception-escape): run() catches what it throws.
        [file, unit](const geom::CadProgress& progress) -> Result {
            const auto format = geom::cadFormatOf(headOf(file));
            if (!format) {
                std::error_code error;
                if (!std::filesystem::is_regular_file(file, error)) {
                    return tl::unexpected(
                        geom::CadReadError{.reason = geom::CadReadReason::CannotOpen});
                }
                return tl::unexpected(format.error());
            }
            if (*format == geom::CadFormat::Dxf) {
                return io::readDxf(file, unit, progress);
            }
            return geom::readStepIges(file, unit, progress);
        },
        [this, path](Result result, const std::optional<QString>& failure) {
            if (failure) {
                emit failed(path, *failure);
            } else if (!result) {
                emit failed(path, cadReadErrorText(result.error()));
            } else {
                emit imported(path, std::make_shared<const geom::CadImport>(std::move(*result)));
            }
        });
    return true;
}

bool CadJob::exportTo(std::shared_ptr<const geom::Drawing> snapshot,
                      std::vector<geom::EntityId> selection, const QString& path, double unit)
{
    if (m_running || !snapshot) {
        return false;
    }
    const std::filesystem::path file = pathOf(path);
    const bool dxf = isDxfPath(path);
    using Result = tl::expected<geom::CadReport, geom::CadWriteError>;
    run(
        // NOLINTNEXTLINE(bugprone-exception-escape): run() catches what it throws.
        [snapshot = std::move(snapshot), selection = std::move(selection), file, unit,
         dxf](const geom::CadProgress& progress) -> Result {
            const auto entities = geom::exportedEntities(*snapshot, selection);
            if (dxf) {
                return io::writeDxf(*snapshot, entities, file, unit, progress);
            }
            return geom::writeStep(*snapshot, entities, file, unit, progress);
        },
        [this, path](Result result, const std::optional<QString>& failure) {
            if (failure) {
                emit failed(path, *failure);
            } else if (!result) {
                emit failed(path, cadWriteErrorText(result.error()));
            } else {
                emit exported(path, *result);
            }
        });
    return true;
}

void CadJob::cancel()
{
    if (m_running) {
        m_stop.request_stop();
    }
}

} // namespace fem::app
