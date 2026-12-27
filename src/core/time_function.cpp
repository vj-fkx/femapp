#include <fem/core/time_function.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <iterator>
#include <numbers>

namespace fem::core {

namespace {

double tableAt(const std::vector<TimeFunction::Point>& points, double time)
{
    // The first point after `time`.
    const auto next = std::ranges::upper_bound(points, time, {}, &TimeFunction::Point::time);
    if (next == points.begin()) {
        return 0.0;
    }
    const auto last = std::prev(next);
    if (next == points.end()) {
        return last->value;
    }
    const double part = (time - last->time) / (next->time - last->time);
    return last->value + part * (next->value - last->value);
}

} // namespace

double TimeFunction::valueAt(double time) const
{
    if (kind == Kind::Constant) {
        return 1.0;
    }
    if (kind == Kind::Table) {
        return tableAt(points, time);
    }
    const double t = time - start;
    if (t < 0.0) {
        return 0.0;
    }
    switch (kind) {
    case Kind::Ramp:
        return std::min(1.0, t / duration);
    case Kind::Rectangle:
        return t < duration ? 1.0 : 0.0;
    case Kind::Triangle:
        return std::max(0.0, 1.0 - std::abs(2.0 * t / duration - 1.0));
    case Kind::HalfSine:
        return t < duration ? std::sin(std::numbers::pi * t / duration) : 0.0;
    case Kind::Harmonic:
        return std::sin(2.0 * std::numbers::pi * frequency * t + phase);
    case Kind::Constant:
    case Kind::Step:
    case Kind::Table:
        break;
    }
    return 1.0;
}

double TimeFunction::before() const
{
    if (kind == Kind::Constant) {
        return 1.0;
    }
    if (kind == Kind::Table) {
        return !points.empty() && points.front().time <= 0.0 ? points.front().value : 0.0;
    }
    return 0.0;
}

std::string checkTimeFunction(const TimeFunction& function)
{
    using Kind = TimeFunction::Kind;
    if (function.kind == Kind::Constant) {
        return {};
    }
    if (function.kind == Kind::Table) {
        if (function.points.empty()) {
            return "The table of the time function has no points.";
        }
        for (std::size_t i = 0; i < function.points.size(); ++i) {
            const TimeFunction::Point& point = function.points[i];
            if (!std::isfinite(point.time) || !std::isfinite(point.value)) {
                return "The point " + std::to_string(i + 1) +
                       " of the time function is not a pair of finite numbers.";
            }
            if (i > 0 && point.time < function.points[i - 1].time) {
                return "The times of the time function decrease at the point " +
                       std::to_string(i + 1) + ".";
            }
        }
        return {};
    }
    if (!std::isfinite(function.start) || function.start < 0.0) {
        return "The start of the time function must be zero or later.";
    }
    if (function.kind == Kind::Harmonic) {
        if (!std::isfinite(function.frequency) || function.frequency <= 0.0) {
            return "The frequency of the time function must be above zero.";
        }
        return std::isfinite(function.phase)
                   ? std::string()
                   : std::string("The phase of the time function must be a finite number.");
    }
    if (function.kind != Kind::Step &&
        (!std::isfinite(function.duration) || function.duration <= 0.0)) {
        return "The duration of the time function must be above zero.";
    }
    return {};
}

} // namespace fem::core
