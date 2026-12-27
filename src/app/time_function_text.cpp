#include "time_function_text.hpp"

#include <QCoreApplication>
#include <QLocale>
#include <QStringView>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>

namespace fem::app {

namespace {

using Kind = core::TimeFunction::Kind;
using Point = core::TimeFunction::Point;

// The translation context of these texts.
class TimeFunctionText
{
    Q_DECLARE_TR_FUNCTIONS(TimeFunctionText)
};

QString shortNumber(double value)
{
    return QString::number(value, 'g', 6);
}

// The columns of a line, by the separator found in it.
QStringList columnsOf(const QString& line)
{
    QStringList columns;
    if (line.contains(QLatin1Char('\t'))) {
        columns = line.split(QLatin1Char('\t'));
    } else if (line.contains(QLatin1Char(';'))) {
        columns = line.split(QLatin1Char(';'));
    } else {
        columns = line.simplified().split(QLatin1Char(' '));
        // "0,5 1,2" has decimal commas; "0.5, 1.2" and "0.5,1.2" do not.
        const bool separates =
            columns.size() != 2 || std::ranges::any_of(columns, [](const QString& column) {
                return column.startsWith(QLatin1Char(',')) || column.endsWith(QLatin1Char(','));
            });
        if (separates && line.contains(QLatin1Char(','))) {
            columns = line.split(QLatin1Char(','));
            for (QString& column : columns) {
                column = column.trimmed();
            }
            // A comma here is never a decimal one: exactNumber refuses it.
            while (columns.size() > 2 && columns.last().isEmpty()) {
                columns.removeLast();
            }
            return columns;
        }
    }
    for (QString& column : columns) {
        column = column.trimmed();
        if (!column.contains(QLatin1Char('.'))) {
            column.replace(QLatin1Char(','), QLatin1Char('.'));
        }
    }
    while (columns.size() > 2 && columns.last().isEmpty()) {
        columns.removeLast();
    }
    return columns;
}

} // namespace

QStringList timeFunctionNames()
{
    return {TimeFunctionText::tr("Constant"),
            TimeFunctionText::tr("Step"),
            TimeFunctionText::tr("Ramp"),
            TimeFunctionText::tr("Rectangular pulse"),
            TimeFunctionText::tr("Triangular pulse"),
            TimeFunctionText::tr("Half-sine pulse"),
            TimeFunctionText::tr("Harmonic"),
            TimeFunctionText::tr("Table")};
}

QString timeFunctionText(const core::TimeFunction& function)
{
    const QString name = timeFunctionNames().at(static_cast<qsizetype>(function.kind));
    switch (function.kind) {
    case Kind::Constant:
        break;
    case Kind::Step:
        return TimeFunctionText::tr("%1 at %2 s").arg(name, shortNumber(function.start));
    case Kind::Ramp:
    case Kind::Rectangle:
    case Kind::Triangle:
    case Kind::HalfSine:
        return TimeFunctionText::tr("%1 from %2 s to %3 s")
            .arg(name, shortNumber(function.start),
                 shortNumber(function.start + function.duration));
    case Kind::Harmonic:
        return TimeFunctionText::tr("%1 of %2 Hz").arg(name, shortNumber(function.frequency));
    case Kind::Table:
        return TimeFunctionText::tr("%1 of %2 points").arg(name).arg(function.points.size());
    }
    return name;
}

QString timeFunctionProblem(const core::TimeFunction& function)
{
    const std::string problem = core::checkTimeFunction(function);
    if (problem.empty()) {
        return {};
    }
    if (function.kind == Kind::Table) {
        if (function.points.empty()) {
            return TimeFunctionText::tr("The table has no points.");
        }
        return QString::fromStdString(problem);
    }
    if (!std::isfinite(function.start) || function.start < 0.0) {
        return TimeFunctionText::tr("The start must be zero or later.");
    }
    if (function.kind == Kind::Harmonic) {
        return std::isfinite(function.phase)
                   ? TimeFunctionText::tr("The frequency must be above zero.")
                   : TimeFunctionText::tr("The phase must be a finite number.");
    }
    return TimeFunctionText::tr("The duration must be above zero.");
}

bool usesStart(Kind kind)
{
    return kind != Kind::Constant && kind != Kind::Table;
}

bool usesDuration(Kind kind)
{
    return kind == Kind::Ramp || kind == Kind::Rectangle || kind == Kind::Triangle ||
           kind == Kind::HalfSine;
}

std::optional<double> exactNumber(const QString& text)
{
    // The C locale, without group separators.
    bool ok = false;
    const double value = text.trimmed().toDouble(&ok);
    return ok && std::isfinite(value) ? std::optional(value) : std::nullopt;
}

QString exactText(double value)
{
    return QString::number(value, 'g', QLocale::FloatingPointShortest);
}

TimeTable parseTimeTable(const QString& text)
{
    TimeTable table;
    bool first = true; // the line that may be a header
    int number = 0;
    for (const QStringView view : QStringView(text).split(QLatin1Char('\n'))) {
        ++number;
        const QString line = view.toString();
        if (line.trimmed().isEmpty() || line.trimmed().startsWith(QLatin1Char('#'))) {
            continue;
        }
        const QStringList columns = columnsOf(line);
        const bool header = first && std::ranges::none_of(columns, [](const QString& column) {
                                return exactNumber(column).has_value();
                            });
        first = false;
        if (header) {
            continue;
        }
        if (columns.size() != 2) {
            table.problem =
                TimeFunctionText::tr("Line %1: two columns were expected, the time and the value.")
                    .arg(number);
            return table;
        }
        const auto time = exactNumber(columns[0]);
        const auto value = exactNumber(columns[1]);
        if (!time || !value) {
            table.problem = TimeFunctionText::tr("Line %1: \"%2\" is not a number.")
                                .arg(number)
                                .arg(columns[time ? 1 : 0]);
            return table;
        }
        if (!table.points.empty() && *time < table.points.back().time) {
            table.problem =
                TimeFunctionText::tr("Line %1: the time is before the one of the line above.")
                    .arg(number);
            return table;
        }
        table.points.push_back({.time = *time, .value = *value});
    }
    return table;
}

QString timeTableText(const std::vector<Point>& points)
{
    QString text;
    for (const Point& point : points) {
        text +=
            exactText(point.time) + QLatin1Char('\t') + exactText(point.value) + QLatin1Char('\n');
    }
    return text;
}

std::vector<Point> previewCurve(const core::TimeFunction& function)
{
    constexpr int kSamples = 64; // of a period of a harmonic, and of a pulse
    constexpr int kPeriods = 4;
    std::vector<Point> curve;
    const auto add = [&curve](double time, double value) {
        curve.push_back({.time = time, .value = value});
    };
    // Samples of the function itself, from its start on.
    const auto sample = [&](double length, int count) {
        for (int k = 0; k <= count; ++k) {
            const double time = function.start + length * k / count;
            add(time, function.valueAt(time));
        }
    };
    const double start = function.start;
    const double end = start + function.duration;
    const double after = end + 0.25 * function.duration;
    if (function.kind != Kind::Constant && function.kind != Kind::Table) {
        add(0.0, 0.0);
        add(start, 0.0);
    }
    switch (function.kind) {
    case Kind::Constant:
        add(0.0, 1.0);
        add(1.0, 1.0);
        break;
    case Kind::Step:
        add(start, 1.0);
        add(start > 0.0 ? 2.0 * start : 1.0, 1.0);
        break;
    case Kind::Ramp:
        add(end, 1.0);
        add(after, 1.0);
        break;
    case Kind::Rectangle:
        add(start, 1.0);
        add(end, 1.0);
        add(end, 0.0);
        add(after, 0.0);
        break;
    case Kind::Triangle:
        add(0.5 * (start + end), 1.0);
        add(end, 0.0);
        add(after, 0.0);
        break;
    case Kind::HalfSine:
        sample(function.duration, kSamples);
        add(after, 0.0);
        break;
    case Kind::Harmonic:
        sample(kPeriods / function.frequency, kPeriods * kSamples);
        break;
    case Kind::Table:
        if (!function.points.empty()) {
            const double first = function.points.front().time;
            const double last = function.points.back().time;
            if (first > 0.0) {
                add(0.0, 0.0);
                add(first, 0.0);
            }
            curve.insert(curve.end(), function.points.begin(), function.points.end());
            add(last > first ? last + 0.05 * (last - first) : last + 1.0,
                function.points.back().value);
        }
        break;
    }
    return curve;
}

} // namespace fem::app
