#pragma once

// Feature 034 (design 034 §4.1): how the loads of a case vary in time.

#include <cstdint>
#include <string>
#include <vector>

namespace fem::core {

// REQ-034-05: a factor that depends on the time, in seconds. Zero before
// `start`, except for Constant and Table, which do not use it.
struct TimeFunction
{
    enum class Kind : std::uint8_t {
        Constant,  // 1, from before the start of the analysis
        Step,      // 1 from `start` on
        Ramp,      // from 0 at `start` to 1 after `duration`, then 1
        Rectangle, // 1 during `duration`
        Triangle,  // up to 1 at half of `duration`, and back to 0
        HalfSine,  // half a sine wave of amplitude 1 during `duration`
        Harmonic,  // sin(2 pi frequency (t - start) + phase)
        Table      // linear between `points`; 0 before the first, the last value after
    };
    struct Point
    {
        double time = 0.0;
        double value = 0.0;
        // Not an aggregate, so that a table reads {{0.0, 1.0}, {0.5, 0.0}}.
        Point() = default;
        constexpr Point(double when, double factor) noexcept
            : time(when)
            , value(factor)
        {}
        friend bool operator==(const Point&, const Point&) = default;
    };

    Kind kind = Kind::Constant;
    double start = 0.0;
    double duration = 1.0;  // Ramp and the pulses: above zero
    double frequency = 1.0; // Hz, Harmonic: above zero
    double phase = 0.0;     // radians, Harmonic
    // Times that do not decrease; two equal ones are a jump, to the second.
    // NOLINTNEXTLINE(readability-redundant-member-init): GCC warns without it
    std::vector<Point> points{};

    // Continuous from the right: at a jump, the value after it.
    [[nodiscard]] double valueAt(double time) const;
    // The value before the analysis starts, at t = 0 from the left: the loads
    // of the initial equilibrium (REQ-034-07).
    [[nodiscard]] double before() const;

    friend bool operator==(const TimeFunction&, const TimeFunction&) = default;
};

// REQ-034-11: why a function is not valid, a full sentence, or empty.
[[nodiscard]] std::string checkTimeFunction(const TimeFunction& function);

} // namespace fem::core
