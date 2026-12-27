#pragma once

// Feature 034 (REQ-034-05, 14): the words and the numbers of a time function
// (the factor of a load case or of the motion of the base), apart from the
// widgets so that they can be tested without them.

#include <fem/core/time_function.hpp>

#include <QString>
#include <QStringList>

#include <optional>
#include <vector>

namespace fem::app {

// The kinds, in the order of core::TimeFunction::Kind.
[[nodiscard]] QStringList timeFunctionNames();
// "Constant", "Step from 0.1 s", "Harmonic of 2 Hz", "Table of 120 points".
[[nodiscard]] QString timeFunctionText(const core::TimeFunction& function);
// Why core::checkTimeFunction refuses it, translated; empty when it is valid.
[[nodiscard]] QString timeFunctionProblem(const core::TimeFunction& function);

// Which of its parameters a kind uses.
[[nodiscard]] bool usesStart(core::TimeFunction::Kind kind);
[[nodiscard]] bool usesDuration(core::TimeFunction::Kind kind);

// A finite number typed with the decimal point; the shortest text that reads
// back as the same number.
[[nodiscard]] std::optional<double> exactNumber(const QString& text);
[[nodiscard]] QString exactText(double value);

// REQ-034-14: a table typed or pasted, two columns (the time and the value)
// separated by a tab, a semicolon, a comma or spaces. A comma is the decimal
// separator only where it does not separate the columns. Empty lines, lines
// that start with "#" and a header are left out.
struct TimeTable
{
    std::vector<core::TimeFunction::Point> points;
    QString problem; // of the first line refused, with its number; else empty
};

[[nodiscard]] TimeTable parseTimeTable(const QString& text);
// The points as text, a line each, separated by a tab.
[[nodiscard]] QString timeTableText(const std::vector<core::TimeFunction::Point>& points);

// The corners of the line that draws the function, from the time zero to a
// little after its last change (a few periods of a harmonic).
[[nodiscard]] std::vector<core::TimeFunction::Point>
previewCurve(const core::TimeFunction& function);

} // namespace fem::app
