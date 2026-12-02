// Feature 014 (T19; design §6, §7): opening, saving, autosaving and
// exporting on a worker thread, one job at a time, and the messages of a
// failure (REQ-014-07, 18, 20).

#include "project_job.hpp"
#include "test_application.hpp"

#include <QDir>
#include <QEventLoop>
#include <QFile>
#include <QTemporaryDir>
#include <QTimer>

#include <catch2/catch_test_macros.hpp>

#include <filesystem>
#include <fstream>
#include <functional>
#include <iterator>
#include <memory>
#include <optional>
#include <string>
#include <thread>

namespace {

using fem::app::ProjectJob;
using fem::app::test::application;
using fem::io::ProjectError;
using fem::io::ProjectFormat;

QString dataFile(const char* name)
{
    return QStringLiteral(FEMAPP_TEST_DATA_DIR "/project/") + QString::fromLatin1(name);
}

std::string bytesOf(const QString& path)
{
    std::ifstream in(std::filesystem::path(path.toStdU16String()), std::ios::binary);
    return {std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>()};
}

// What a job told.
struct Told
{
    bool opened = false;
    bool saved = false;
    bool exported = false;
    bool failed = false;
    QString path;
    QString message;
    ProjectFormat format = ProjectFormat::Binary;
    std::shared_ptr<fem::io::Project> project;
    std::shared_ptr<const fem::render::MeshScene> scene;
    QStringList warnings;
};

// Waits (at most 60 s) for the job started by `start`, which must accept it.
Told waitFor(ProjectJob& job, const std::function<bool()>& start)
{
    Told told;
    QEventLoop loop;
    QObject::connect(&job, &ProjectJob::opened, &loop,
                     [&](const QString& path, ProjectFormat format,
                         std::shared_ptr<fem::io::Project> project,
                         std::shared_ptr<const fem::render::MeshScene> scene) {
                         told.opened = true;
                         told.path = path;
                         told.format = format;
                         told.project = std::move(project);
                         told.scene = std::move(scene);
                         loop.quit();
                     });
    QObject::connect(&job, &ProjectJob::saved, &loop, [&](const QString& path) {
        told.saved = true;
        told.path = path;
        loop.quit();
    });
    QObject::connect(&job, &ProjectJob::exported, &loop,
                     [&](const QString& path, const QStringList& warnings) {
                         told.exported = true;
                         told.path = path;
                         told.warnings = warnings;
                         loop.quit();
                     });
    QObject::connect(&job, &ProjectJob::failed, &loop,
                     [&](const QString& path, const QString& message) {
                         told.failed = true;
                         told.path = path;
                         told.message = message;
                         loop.quit();
                     });
    REQUIRE(start());
    CHECK(job.isRunning());
    QTimer::singleShot(60000, &loop, &QEventLoop::quit);
    loop.exec();
    CHECK_FALSE(job.isRunning());
    return told;
}

Told openFile(ProjectJob& job, const QString& path)
{
    return waitFor(job, [&] { return job.open(path); });
}

} // namespace

TEST_CASE("a project is opened and saved on a worker thread", "[app][project][job]")
{
    application();
    ProjectJob job;
    const QTemporaryDir dir;
    REQUIRE(dir.isValid());

    const Told binary = openFile(job, dataFile("frame_v1.femapp"));
    REQUIRE(binary.opened);
    CHECK(job.lastThread() != std::this_thread::get_id());
    CHECK(binary.format == ProjectFormat::Binary);
    REQUIRE(binary.project != nullptr);
    // The scene of the current mesh, built on the worker.
    REQUIRE(binary.project->mesh.has_value());
    REQUIRE(binary.scene != nullptr);
    CHECK(binary.scene->sharedMesh() ==
          binary.project->meshes.at(binary.project->mesh.value_or(0)).mesh);

    const Told text = openFile(job, dataFile("frame_v1.femapp.json"));
    REQUIRE(text.opened);
    CHECK(text.format == ProjectFormat::Text);

    // Saved as text: text, read back as text.
    const QString asText = dir.filePath(QStringLiteral("frame.femapp.json"));
    const Told savedText =
        waitFor(job, [&] { return job.save(*binary.project, asText, ProjectFormat::Text); });
    REQUIRE(savedText.saved);
    CHECK(savedText.path == asText);
    CHECK(job.lastThread() != std::this_thread::get_id());
    CHECK(fem::io::projectFormatOf(bytesOf(asText)) == ProjectFormat::Text);
    CHECK(openFile(job, asText).format == ProjectFormat::Text);

    // Saved as binary, with a name of text: the content decides.
    const QString asBinary = dir.filePath(QStringLiteral("other.femapp.json"));
    REQUIRE(waitFor(job, [&] {
                return job.save(*text.project, asBinary, ProjectFormat::Binary);
            }).saved);
    CHECK(fem::io::projectFormatOf(bytesOf(asBinary)) == ProjectFormat::Binary);
    CHECK(openFile(job, asBinary).format == ProjectFormat::Binary);

    // The recovery copy is always binary.
    const QString recovery = dir.filePath(QStringLiteral("recovery.femapp"));
    const Told autosaved = waitFor(job, [&] { return job.autosave(*text.project, recovery); });
    REQUIRE(autosaved.saved);
    CHECK(autosaved.path == recovery);
    CHECK(fem::io::projectFormatOf(bytesOf(recovery)) == ProjectFormat::Binary);
}

TEST_CASE("a failure comes back with the message of the app", "[app][project][job]")
{
    application();
    ProjectJob job;
    const QTemporaryDir dir;
    REQUIRE(dir.isValid());

    const auto fails = [&job](const QString& path) {
        const Told told = openFile(job, path);
        CHECK(told.failed);
        CHECK_FALSE(told.opened);
        CHECK(told.path == path);
        CHECK(told.message.contains(QDir::toNativeSeparators(path)));
        return told.message;
    };

    CHECK(fails(dir.filePath(QStringLiteral("none.femapp")))
              .startsWith(QStringLiteral("Cannot open")));
    CHECK(fails(dataFile("bad_truncated.femapp")).contains(QStringLiteral("is damaged")));
    CHECK(fails(dataFile("bad_syntax.femapp.json")).contains(QStringLiteral("line 332, column 5")));
    CHECK(fails(dataFile("bad_missing_field.femapp"))
              .contains(QStringLiteral("/meshes/0/nodes/xyz")));
    const QString newer = fails(dataFile("bad_version_99.femapp"));
    CHECK(newer.contains(QStringLiteral("requires a newer femapp")));
    CHECK(newer.contains(QStringLiteral("99")));

    // Neither binary nor text.
    const QString other = dir.filePath(QStringLiteral("notes.femapp"));
    {
        QFile file(other);
        REQUIRE(file.open(QIODevice::WriteOnly));
        file.write("hello");
    }
    CHECK(fails(other).endsWith(QStringLiteral("is not a femapp project.")));

    // Saving where the .tmp cannot be written: the file before stays.
    const Told opened = openFile(job, dataFile("frame_v1.femapp"));
    REQUIRE(opened.opened);
    const QString target = dir.filePath(QStringLiteral("blocked.femapp"));
    REQUIRE(QDir(dir.path()).mkdir(QStringLiteral("blocked.femapp.tmp")));
    const Told unsaved =
        waitFor(job, [&] { return job.save(*opened.project, target, ProjectFormat::Binary); });
    CHECK(unsaved.failed);
    CHECK(unsaved.message.startsWith(QStringLiteral("Cannot write")));
    CHECK(unsaved.message.endsWith(QStringLiteral("The file before is unchanged.")));
    CHECK_FALSE(QFile::exists(target));
}

TEST_CASE("a second request is refused while one runs", "[app][project][job]")
{
    application();
    ProjectJob job;
    const QTemporaryDir dir;
    REQUIRE(dir.isValid());
    const Told opened = openFile(job, dataFile("frame_v1.femapp"));
    REQUIRE(opened.opened);

    const QString path = dir.filePath(QStringLiteral("frame.femapp"));
    const Told saved = waitFor(job, [&] {
        const bool started = job.save(*opened.project, path, ProjectFormat::Binary);
        // Every other request, while it runs.
        CHECK_FALSE(job.open(dataFile("frame_v1.femapp")));
        CHECK_FALSE(job.save(*opened.project, path, ProjectFormat::Text));
        CHECK_FALSE(job.autosave(*opened.project, path));
        CHECK_FALSE(job.exportVtu(fem::io::VtuExport{}, {}, dir.filePath(QStringLiteral("x.vtu"))));
        return started;
    });
    CHECK(saved.saved);
    // Done: the next one runs.
    CHECK(openFile(job, path).opened);
}

TEST_CASE("the mesh is exported on a worker thread", "[app][project][job]")
{
    application();
    ProjectJob job;
    const QTemporaryDir dir;
    REQUIRE(dir.isValid());
    const Told opened = openFile(job, dataFile("frame_v1.femapp"));
    REQUIRE(opened.opened);
    const auto mesh = opened.project->meshes.at(opened.project->mesh.value_or(0)).mesh;

    fem::io::VtuExport what;
    what.mesh = mesh.get();
    const QString path = dir.filePath(QStringLiteral("frame.vtu"));
    // The job keeps the mesh alive, not the caller.
    const Told exported = waitFor(job, [&] { return job.exportVtu(what, {mesh}, path); });
    REQUIRE(exported.exported);
    CHECK(exported.path == path);
    CHECK(exported.warnings.isEmpty());
    CHECK(job.lastThread() != std::this_thread::get_id());
    CHECK_FALSE(QDir(dir.path()).entryList({QStringLiteral("*.vtu")}).isEmpty());
}

TEST_CASE("every kind of error has its message", "[app][project][job]")
{
    application();
    using Kind = ProjectError::Kind;
    const QString path = QStringLiteral("C:/work/frame.femapp");
    const QString file = QDir::toNativeSeparators(path);
    for (const Kind kind : {Kind::CannotOpen, Kind::CannotWrite, Kind::UnknownFormat,
                            Kind::Corrupted, Kind::InvalidJson, Kind::MissingField, Kind::WrongType,
                            Kind::InvalidBlob, Kind::Inconsistent, Kind::NewerFormat}) {
        const QString message = fem::app::projectErrorMessage(
            ProjectError{.kind = kind, .where = {}, .detail = {}}, path);
        CHECK(message.contains(file));
        CHECK(message.endsWith(QLatin1Char('.')));
        CHECK_FALSE(message.contains(QStringLiteral("..")));
    }
    // The place and the detail, without a second period.
    CHECK(fem::app::projectErrorMessage(ProjectError{.kind = Kind::WrongType,
                                                     .where = "/mesh/generation",
                                                     .detail = "not a number."},
                                        path) ==
          QStringLiteral("%1 has a field of the wrong type (/mesh/generation): not a number.")
              .arg(file));
    CHECK(
        fem::app::projectErrorMessage(
            ProjectError{.kind = Kind::CannotOpen, .where = {}, .detail = "Access is denied.\r\n"},
            path) == QStringLiteral("Cannot open %1: Access is denied.").arg(file));
    CHECK(
        fem::app::projectErrorMessage(
            ProjectError{.kind = Kind::NewerFormat, .where = {}, .detail = {}, .version = 7}, path)
            .contains(QStringLiteral("project format 7")));
}
