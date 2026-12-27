// Feature 034 (design 034 §4.1): the time functions of the loads.

#include <fem/core/time_function.hpp>

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include <limits>
#include <numbers>

using Catch::Matchers::WithinAbs;
using fem::core::checkTimeFunction;
using fem::core::TimeFunction;
using Kind = fem::core::TimeFunction::Kind;

TEST_CASE("REQ-034-05: the values of the time functions", "[core][transient]")
{
    const TimeFunction constant;
    CHECK(constant.valueAt(0.0) == 1.0);
    CHECK(constant.valueAt(7.0) == 1.0);
    CHECK(constant.before() == 1.0);

    const TimeFunction atOnce{.kind = Kind::Step};
    CHECK(atOnce.before() == 0.0);
    CHECK(atOnce.valueAt(0.0) == 1.0);
    const TimeFunction late{.kind = Kind::Step, .start = 2.0};
    CHECK(late.valueAt(1.999) == 0.0);
    CHECK(late.valueAt(2.0) == 1.0);

    const TimeFunction ramp{.kind = Kind::Ramp, .start = 1.0, .duration = 2.0};
    CHECK(ramp.valueAt(0.5) == 0.0);
    CHECK_THAT(ramp.valueAt(2.0), WithinAbs(0.5, 1e-15));
    CHECK(ramp.valueAt(9.0) == 1.0);

    const TimeFunction rectangle{.kind = Kind::Rectangle, .duration = 0.5};
    CHECK(rectangle.valueAt(0.0) == 1.0);
    CHECK(rectangle.valueAt(0.5) == 0.0);

    const TimeFunction triangle{.kind = Kind::Triangle, .duration = 4.0};
    CHECK(triangle.valueAt(0.0) == 0.0);
    CHECK_THAT(triangle.valueAt(1.0), WithinAbs(0.5, 1e-15));
    CHECK_THAT(triangle.valueAt(2.0), WithinAbs(1.0, 1e-15));
    CHECK_THAT(triangle.valueAt(3.0), WithinAbs(0.5, 1e-15));
    CHECK(triangle.valueAt(5.0) == 0.0);

    const TimeFunction half{.kind = Kind::HalfSine, .duration = 2.0};
    CHECK_THAT(half.valueAt(1.0), WithinAbs(1.0, 1e-15));
    CHECK(half.valueAt(2.0) == 0.0);

    const TimeFunction wave{.kind = Kind::Harmonic, .frequency = 2.0};
    CHECK_THAT(wave.valueAt(0.125), WithinAbs(1.0, 1e-12));
    const TimeFunction cosine{
        .kind = Kind::Harmonic, .frequency = 2.0, .phase = std::numbers::pi / 2.0};
    CHECK_THAT(cosine.valueAt(0.0), WithinAbs(1.0, 1e-15));
    CHECK(cosine.before() == 0.0);
}

TEST_CASE("REQ-034-05: a table is linear, with jumps and held at its end", "[core][transient]")
{
    const TimeFunction table{.kind = Kind::Table,
                             .points = {{0.0, 2.0}, {1.0, 4.0}, {1.0, -1.0}, {3.0, 0.0}}};
    CHECK(table.before() == 2.0);
    CHECK(table.valueAt(0.0) == 2.0);
    CHECK_THAT(table.valueAt(0.5), WithinAbs(3.0, 1e-15));
    CHECK(table.valueAt(1.0) == -1.0);
    CHECK_THAT(table.valueAt(2.0), WithinAbs(-0.5, 1e-15));
    CHECK(table.valueAt(10.0) == 0.0);
    CHECK(checkTimeFunction(table).empty());

    const TimeFunction late{.kind = Kind::Table, .points = {{1.0, 5.0}}};
    CHECK(late.before() == 0.0);
    CHECK(late.valueAt(0.5) == 0.0);
    CHECK(late.valueAt(1.5) == 5.0);
}

TEST_CASE("REQ-034-11: an invalid time function says what is wrong", "[core][transient]")
{
    CHECK(checkTimeFunction({}).empty());
    CHECK(checkTimeFunction({.kind = Kind::Step, .duration = 0.0}).empty()); // not used
    CHECK(checkTimeFunction({.kind = Kind::Step, .start = -1.0}).find("start") !=
          std::string::npos);
    CHECK(checkTimeFunction({.kind = Kind::Ramp, .duration = 0.0}).find("duration") !=
          std::string::npos);
    CHECK(checkTimeFunction({.kind = Kind::Harmonic, .frequency = 0.0}).find("frequency") !=
          std::string::npos);
    CHECK(checkTimeFunction(
              {.kind = Kind::Harmonic, .phase = std::numeric_limits<double>::quiet_NaN()})
              .find("phase") != std::string::npos);
    CHECK_FALSE(checkTimeFunction({.kind = Kind::Table}).empty());
    CHECK(checkTimeFunction({.kind = Kind::Table, .points = {{1.0, 0.0}, {0.5, 0.0}}})
              .find("point 2") != std::string::npos);
}
