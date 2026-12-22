#include "cad_text.hpp"

#include <QCoreApplication>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <string>
#include <string_view>

namespace fem::app {

namespace {

class CadText
{
    Q_DECLARE_TR_FUNCTIONS(fem::app::CadText)

public:
    static QString kind(std::size_t index, std::size_t count)
    {
        const int n = static_cast<int>(count);
        switch (index) {
        case 0:
            return tr("%n point(s)", nullptr, n);
        case 1:
            return tr("%n line(s)", nullptr, n);
        case 2:
            return tr("%n polyline(s)", nullptr, n);
        case 3:
            return tr("%n circle(s)", nullptr, n);
        case 4:
            return tr("%n arc(s)", nullptr, n);
        case 5:
            return tr("%n ellipse(s)", nullptr, n);
        case 6:
            return tr("%n spline(s)", nullptr, n);
        case 7:
            return tr("%n dimension(s)", nullptr, n);
        case 8:
            return tr("%n region(s)", nullptr, n);
        case 9:
            return tr("%n solid(s)", nullptr, n);
        default:
            return tr("%n surface(s)", nullptr, n);
        }
    }

    static QString type(std::string_view name)
    {
        if (name == "solid") {
            return tr("solid");
        }
        if (name == "face") {
            return tr("face");
        }
        if (name == "vertex") {
            return tr("vertex");
        }
        if (name == "dimension") {
            return tr("dimension");
        }
        if (name == "region") {
            return tr("region");
        }
        if (name == "surface") {
            return tr("surface");
        }
        return QString::fromUtf8(name.data(), static_cast<qsizetype>(name.size()));
    }

    static QString skip(geom::CadSkip reason)
    {
        switch (reason) {
        case geom::CadSkip::Unsupported:
            return tr("not supported");
        case geom::CadSkip::Invalid:
            return tr("invalid");
        case geom::CadSkip::PaperSpace:
            return tr("in the paper space");
        case geom::CadSkip::OpenShell:
            return tr("faces that close no solid");
        case geom::CadSkip::Degenerate:
            return tr("degenerate");
        }
        return {};
    }

    static QString readError(const geom::CadReadError& error)
    {
        const QString detail = QString::fromStdString(error.detail);
        QString text;
        switch (error.reason) {
        case geom::CadReadReason::CannotOpen:
            text = tr("The file could not be opened.");
            break;
        case geom::CadReadReason::WrongFormat:
            text = detail.isEmpty()
                       ? tr("The file is not STEP, IGES or DXF.")
                       : tr("The file is %1, which cannot be imported: save it as STEP, IGES "
                            "or ASCII DXF.")
                             .arg(detail);
            return text;
        case geom::CadReadReason::Corrupt:
            text = tr("The file is damaged.");
            break;
        case geom::CadReadReason::Truncated:
            text = tr("The file ends too soon.");
            break;
        case geom::CadReadReason::UnsupportedVersion:
            return tr("The version %1 is not supported (DXF R12 to 2018).").arg(detail);
        case geom::CadReadReason::TooLarge:
            text = tr("The file has too many entities once its blocks are exploded.");
            break;
        case geom::CadReadReason::Cancelled:
            return tr("The import was cancelled.");
        }
        if (error.line > 0) {
            text += QLatin1Char(' ') + tr("Line %1.").arg(error.line);
        }
        if (!detail.isEmpty() && error.reason != geom::CadReadReason::TooLarge) {
            text += QLatin1Char(' ') + detail;
        }
        return text;
    }

    static QString writeError(const geom::CadWriteError& error)
    {
        switch (error.reason) {
        case geom::CadWriteReason::Nothing:
            return tr("There is nothing to export.");
        case geom::CadWriteReason::CannotWrite:
            return tr("The file could not be written: %1")
                .arg(QString::fromStdString(error.detail));
        case geom::CadWriteReason::Failed:
            return tr("The export failed: %1").arg(QString::fromStdString(error.detail));
        case geom::CadWriteReason::Cancelled:
            return tr("The export was cancelled.");
        }
        return {};
    }

    static QString unitName(double metres)
    {
        struct Known
        {
            double metres;
            const char* name;
        };
        static constexpr std::array kKnown{
            Known{.metres = 1e-3, .name = "mm"},    Known{.metres = 1e-2, .name = "cm"},
            Known{.metres = 1e-1, .name = "dm"},    Known{.metres = 1.0, .name = "m"},
            Known{.metres = 1e3, .name = "km"},     Known{.metres = 0.0254, .name = "in"},
            Known{.metres = 0.3048, .name = "ft"},  Known{.metres = 1e-6, .name = "\xC2\xB5m"},
            Known{.metres = 2.54e-5, .name = "mil"}};
        for (const Known& k : kKnown) {
            if (std::abs(metres - k.metres) <= 1e-9 * k.metres) {
                return QString::fromUtf8(k.name);
            }
        }
        return tr("%1 m").arg(metres);
    }

    static QStringList report(const geom::CadReport& r, bool imported)
    {
        QStringList lines;
        QStringList kinds;
        for (std::size_t i = 0; i < r.entities.size(); ++i) {
            if (r.entities[i] > 0) {
                kinds << kind(i, r.entities[i]);
            }
        }
        const QString list = kinds.isEmpty() ? tr("nothing") : kinds.join(QStringLiteral(", "));
        lines << (imported ? tr("Imported: %1.").arg(list) : tr("Exported: %1.").arg(list));
        const auto count = [](std::size_t n) { return static_cast<int>(n); };
        if (r.repaired > 0) {
            lines << tr("%n solid(s) repaired.", nullptr, count(r.repaired));
        }
        if (r.sewn > 0) {
            lines << tr("%n solid(s) sewn from loose faces.", nullptr, count(r.sewn));
        }
        if (r.approximated > 0) {
            lines << tr("%n curve(s) approximated by splines.", nullptr, count(r.approximated));
        }
        if (r.exploded > 0) {
            lines << tr("%n block insert(s) exploded.", nullptr, count(r.exploded));
        }
        if (r.asEdges > 0) {
            lines << tr("%n region(s) and solid(s) written as their edges.", nullptr,
                        count(r.asEdges));
        }
        for (const geom::CadSkipped& s : r.skipped) {
            QString line =
                tr("Left out: %1 %2 (%3).").arg(s.count).arg(type(s.type), skip(s.reason));
            if (!s.names.empty()) {
                QStringList names;
                for (const std::string& name : s.names) {
                    names << QString::fromStdString(name);
                }
                line += QLatin1Char(' ') + names.join(QStringLiteral(", "));
            }
            lines << line;
        }
        if (imported) {
            if (r.unitAssumed) {
                lines << tr("The file gives no unit: the unit of the project was taken.");
            } else if (r.fileUnit) {
                lines << tr("Unit of the file: %1.").arg(unitName(*r.fileUnit));
            }
            if (r.textLossy) {
                lines << tr("Some text is in a code page that could not be read.");
            }
        }
        return lines;
    }

    static QString nothing() { return tr("The file has nothing that the drawing can take."); }
    static QString running() { return tr("A CAD import or export is already running."); }
    static QString stepFilter() { return tr("STEP (*.step *.stp)"); }
    static QString dxfFilter() { return tr("DXF (*.dxf)"); }
    static QString importFilter()
    {
        return tr("CAD files (*.step *.stp *.iges *.igs *.dxf);;STEP (*.step *.stp);;IGES "
                  "(*.iges *.igs);;DXF (*.dxf);;All files (*)");
    }
};

[[nodiscard]] bool isWord(const QString& text, QLatin1StringView word)
{
    const QString t = text.trimmed();
    return t.compare(word, Qt::CaseInsensitive) == 0;
}

} // namespace

QString cadKindText(std::size_t index, std::size_t count)
{
    return CadText::kind(index, count);
}

QString cadTypeText(std::string_view type)
{
    return CadText::type(type);
}

QString cadSkipText(geom::CadSkip reason)
{
    return CadText::skip(reason);
}

QString cadReadErrorText(const geom::CadReadError& error)
{
    return CadText::readError(error);
}

QString cadWriteErrorText(const geom::CadWriteError& error)
{
    return CadText::writeError(error);
}

QStringList cadReportLines(const geom::CadReport& report, bool imported)
{
    return CadText::report(report, imported);
}

QString cadNothingImported()
{
    return CadText::nothing();
}

QString cadAlreadyRunning()
{
    return CadText::running();
}

QString cadImportFilter()
{
    return CadText::importFilter();
}

QString cadExportFilter()
{
    return CadText::stepFilter() + QStringLiteral(";;") + CadText::dxfFilter();
}

QString cadStepFilter()
{
    return CadText::stepFilter();
}

QString cadDxfFilter()
{
    return CadText::dxfFilter();
}

bool isCadImportCommand(const QString& text)
{
    return isWord(text, QLatin1StringView("IMPORT")) || isWord(text, QLatin1StringView("IMP"));
}

bool isCadExportCommand(const QString& text)
{
    return isWord(text, QLatin1StringView("EXPORT")) || isWord(text, QLatin1StringView("EXP"));
}

} // namespace fem::app
