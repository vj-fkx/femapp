// Feature 014 (design §7; REQ-014-07): the messages of the project file, in
// the app's words; the io gives the kind, the place and an English detail.

#include "project_job.hpp"

#include <QCoreApplication>
#include <QDir>

namespace fem::app {

namespace {

class ProjectMessages
{
    Q_DECLARE_TR_FUNCTIONS(ProjectMessages)
};

} // namespace

QString projectErrorMessage(const io::ProjectError& error, const QString& path)
{
    using Kind = io::ProjectError::Kind;
    const QString file = QDir::toNativeSeparators(path);
    const QString where = QString::fromStdString(error.where);
    // A system message may end in a period or a line break: the sentence
    // ends here.
    QString detail = QString::fromStdString(error.detail).trimmed();
    while (detail.endsWith(QLatin1Char('.'))) {
        detail.chop(1);
    }
    // " (where)" when the io gave a place.
    const QString at = where.isEmpty() ? QString() : QStringLiteral(" (%1)").arg(where);
    // ": detail" when the io gave one.
    const QString why = detail.isEmpty() ? QString() : QStringLiteral(": %1").arg(detail);

    switch (error.kind) {
    case Kind::CannotOpen:
        return ProjectMessages::tr("Cannot open %1%2.").arg(file, why);
    case Kind::CannotWrite:
        return ProjectMessages::tr("Cannot write %1%2. The file before is unchanged.")
            .arg(file, why);
    case Kind::UnknownFormat:
        return ProjectMessages::tr("%1 is not a femapp project.").arg(file);
    case Kind::Corrupted:
        return ProjectMessages::tr("%1 is damaged%2%3.").arg(file, at, why);
    case Kind::InvalidJson:
        return ProjectMessages::tr("%1 is not valid JSON%2%3.").arg(file, at, why);
    case Kind::MissingField:
        return ProjectMessages::tr("%1 has a field missing%2%3.").arg(file, at, why);
    case Kind::WrongType:
        return ProjectMessages::tr("%1 has a field of the wrong type%2%3.").arg(file, at, why);
    case Kind::InvalidBlob:
        return ProjectMessages::tr("%1 has invalid data%2%3.").arg(file, at, why);
    case Kind::Inconsistent:
        return ProjectMessages::tr("%1 has inconsistent data%2%3.").arg(file, at, why);
    case Kind::NewerFormat:
        return ProjectMessages::tr(
                   "%1 requires a newer femapp: it is of project format %2, and this version "
                   "reads up to %3.")
            .arg(file)
            .arg(error.version)
            .arg(io::kProjectFormatVersion);
    }
    return ProjectMessages::tr("Cannot read %1%2.").arg(file, why);
}

} // namespace fem::app
