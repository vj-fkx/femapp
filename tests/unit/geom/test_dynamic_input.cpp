#include <fem/geom/commands.hpp>
#include <fem/geom/dynamic_input.hpp>

#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>

#include <algorithm>
#include <cmath>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <variant>
#include <vector>

// Feature 016, T27 (design §5.6; REQ-016-20, 21): the boxes of the dynamic
// input, Tab and the locks, constrain, the line of accept, and the same
// entities as the command line.

namespace {

using fem::geom::CommandName;
using fem::geom::CommandSession;
using fem::geom::Drawing;
using fem::geom::DynamicInput;
using fem::geom::InputKind;
using fem::geom::Vec3;

constexpr double kTolerance = 1e-12;

void typeText(DynamicInput& input, std::string_view text)
{
    for (const char c : text) {
        if (c == '\t') {
            input.tab();
        } else {
            input.type(static_cast<char32_t>(c));
        }
    }
}

DynamicInput boxes(InputKind kind, std::string_view text)
{
    DynamicInput input;
    input.reset(kind);
    typeText(input, text);
    return input;
}

bool near(const Vec3& a, const Vec3& b)
{
    return (a - b).norm() <= kTolerance * std::max(1.0, b.norm());
}

// The point the command line makes of a line.
Vec3 pointOf(const std::string& line, const std::optional<Vec3>& last)
{
    const auto input = fem::geom::parseInput(line);
    REQUIRE(input.has_value());
    const auto point =
        fem::geom::resolvePoint(input.value_or(fem::geom::ParsedInput{}), last, Vec3::UnitX());
    REQUIRE(point.has_value());
    return point.value_or(Vec3::Zero());
}

} // namespace

TEST_CASE("the boxes of each kind of prompt", "[geom][dynamic]")
{
    DynamicInput input;
    CHECK(input.kind() == InputKind::Text);
    CHECK(input.boxes().size() == 1);
    for (const auto& [kind, count] :
         {std::pair{InputKind::Point, 2U}, std::pair{InputKind::PointFromPrevious, 2U},
          std::pair{InputKind::Number, 1U}, std::pair{InputKind::Angle, 1U},
          std::pair{InputKind::Text, 1U}}) {
        input.reset(kind);
        CHECK(input.kind() == kind);
        CHECK(input.boxes().size() == count);
        CHECK(input.active() == 0);
        CHECK(input.empty());
    }
    // Only printable characters go in; a space does not.
    input.reset(InputKind::Number);
    input.type(U' ');
    input.type(U'\n');
    input.type(U'é');
    CHECK(input.empty());
}

TEST_CASE("a letter typed first turns the boxes into text", "[geom][dynamic]")
{
    DynamicInput input = boxes(InputKind::PointFromPrevious, "c");
    CHECK(input.kind() == InputKind::Text);
    REQUIRE(input.boxes().size() == 1);
    CHECK(input.boxes().front() == "c");
    CHECK(input.accept(Vec3::Zero(), Vec3::Zero()) == "c");
    input.tab(); // nothing to lock in text
    CHECK(input.kind() == InputKind::Text);

    // Emptied, the boxes of the prompt come back.
    input.backspace();
    CHECK(input.kind() == InputKind::PointFromPrevious);
    CHECK(input.boxes().size() == 2);

    // After digits a letter stays in the box: "3P" is still an option, a
    // number with a letter is not a number.
    CHECK(boxes(InputKind::Point, "3P").accept(Vec3::Zero(), std::nullopt) == "3P");
    CHECK_FALSE(boxes(InputKind::Point, "3\t4x").accept(Vec3::Zero(), std::nullopt).has_value());
}

TEST_CASE("Tab locks the active box and moves on", "[geom][dynamic]")
{
    DynamicInput input = boxes(InputKind::PointFromPrevious, "5\t");
    CHECK(input.locked(0));
    CHECK(input.active() == 1);
    input.tab(); // an empty box is not locked
    CHECK_FALSE(input.locked(1));
    CHECK(input.active() == 0);
    // Typing into a locked box starts it over.
    input.type(U'7');
    CHECK(input.boxes()[0] == "7");
    CHECK_FALSE(input.locked(0));
    input.backspace();
    CHECK(input.boxes()[0].empty());

    const DynamicInput one = boxes(InputKind::Number, "2\t");
    CHECK(one.locked(0));
    CHECK(one.active() == 0);
}

TEST_CASE("constrain applies the locked values to the cursor", "[geom][dynamic]")
{
    const Vec3 last(1, 1, 0);
    const Vec3 cursor(4, 5, 0.5); // 5 from last, at atan2(4, 3)

    CHECK(boxes(InputKind::Point, "3\t").constrain(Vec3(1, 2, 0), std::nullopt) == Vec3(3, 2, 0));
    CHECK(boxes(InputKind::Point, "\t-2\t").constrain(Vec3(1, 2, 0), std::nullopt) ==
          Vec3(1, -2, 0));

    // The distance fixes the radius, the angle the direction.
    CHECK(near(boxes(InputKind::PointFromPrevious, "2\t").constrain(cursor, last),
               Vec3(1 + 1.2, 1 + 1.6, 0.5)));
    CHECK(near(boxes(InputKind::PointFromPrevious, "\t90\t").constrain(cursor, last),
               Vec3(1, 6, 0.5)));
    CHECK(near(boxes(InputKind::PointFromPrevious, "2\t0\t").constrain(cursor, last),
               Vec3(3, 1, 0.5)));
    // Typed but not locked: the cursor stays.
    CHECK(boxes(InputKind::PointFromPrevious, "2").constrain(cursor, last) == cursor);
    // A locked box that is not a number, and no previous point.
    CHECK(boxes(InputKind::PointFromPrevious, "#3,4\t").constrain(cursor, last) == cursor);
    CHECK(boxes(InputKind::PointFromPrevious, "2\t").constrain(cursor, std::nullopt) == cursor);

    // A number prompt: a distance; an angle prompt: a direction.
    CHECK(near(boxes(InputKind::Number, "10\t").constrain(cursor, last), Vec3(1 + 6, 1 + 8, 0.5)));
    CHECK(near(boxes(InputKind::Angle, "180\t").constrain(cursor, last), Vec3(-4, 1, 0.5)));
    // Text is never constrained.
    CHECK(boxes(InputKind::Text, "abc\t").constrain(cursor, last) == cursor);
}

TEST_CASE("accept writes the line of the command line", "[geom][dynamic]")
{
    const Vec3 last(1, 1, 0);
    const Vec3 cursor(4, 5, 0);

    SECTION("a first point: x and y, empty ones from the cursor")
    {
        CHECK(boxes(InputKind::Point, "3\t4").accept(cursor, std::nullopt) == "3,4");
        CHECK(boxes(InputKind::Point, "3").accept(cursor, std::nullopt) == "3,5");
        CHECK(boxes(InputKind::Point, "").accept(cursor, std::nullopt) == "4,5");
        CHECK(boxes(InputKind::Point, "0.1\t-2.5").accept(cursor, std::nullopt) == "0.1,-2.5");
        // A whole point in the box; "#" changes nothing without a previous one.
        CHECK(boxes(InputKind::Point, "3,4,5").accept(cursor, std::nullopt) == "3,4,5");
        CHECK(boxes(InputKind::Point, "#3,4").accept(cursor, std::nullopt) == "3,4");
    }
    SECTION("the next points: relative by default")
    {
        CHECK(boxes(InputKind::PointFromPrevious, "5\t30").accept(cursor, last) == "@5<30");
        CHECK(boxes(InputKind::PointFromPrevious, "3,4").accept(cursor, last) == "@3,4");
        CHECK(boxes(InputKind::PointFromPrevious, "2<45").accept(cursor, last) == "@2<45");
        CHECK(boxes(InputKind::PointFromPrevious, "@3,4").accept(cursor, last) == "@3,4");
        // "#": absolute, even with a previous point.
        CHECK(boxes(InputKind::PointFromPrevious, "#3,4").accept(cursor, last) == "3,4");
        CHECK(boxes(InputKind::PointFromPrevious, "#2<45").accept(cursor, last) == "2<45");

        // The empty boxes from the cursor give the cursor back.
        const auto line = boxes(InputKind::PointFromPrevious, "").accept(cursor, last);
        REQUIRE(line.has_value());
        CHECK(line.value_or("").starts_with("@5<"));
        CHECK(near(pointOf(line.value_or(""), last), cursor));
        const auto angle = boxes(InputKind::PointFromPrevious, "10").accept(cursor, last);
        CHECK(near(pointOf(angle.value_or(""), last), Vec3(1 + 6, 1 + 8, 0)));
    }
    SECTION("numbers")
    {
        CHECK(boxes(InputKind::Number, "2.5").accept(cursor, last) == "2.5");
        CHECK(boxes(InputKind::Angle, "-45").accept(cursor, last) == "-45");
        CHECK(boxes(InputKind::Number, "1e2").accept(cursor, last) == "100");
        // Empty: the cursor point, as a click.
        CHECK(boxes(InputKind::Number, "").accept(Vec3(4, 5, 0.5), last) == "4,5,0.5");
        // A whole point at a number prompt, as a point.
        CHECK(boxes(InputKind::Number, "3,4").accept(cursor, last) == "@3,4");
    }
    SECTION("text, and what does not parse")
    {
        CHECK(boxes(InputKind::Text, "").accept(cursor, last) == "");
        CHECK(boxes(InputKind::Text, "LINE").accept(cursor, last) == "LINE");
        for (const std::string_view bad : {"3,", "#", "#5", "1..2", "3,4\t5", "@"}) {
            INFO("boxes: " << bad);
            CHECK_FALSE(boxes(InputKind::PointFromPrevious, bad).accept(cursor, last));
        }
        CHECK_FALSE(boxes(InputKind::Number, "1-").accept(cursor, last));
    }
}

TEST_CASE("the dynamic input makes the same entities as the command line", "[geom][dynamic]")
{
    // The same drawing twice: by the lines typed, and by the boxes.
    struct Step
    {
        std::string boxes; // typed into the dynamic input
        std::string line;  // typed on the command line
    };
    const std::vector<std::pair<CommandName, std::vector<Step>>> commands = {
        {CommandName::Line,
         {{.boxes = "1\t2", .line = "1,2"},
          {.boxes = "5\t30", .line = "@5<30"},
          {.boxes = "#4,4", .line = "4,4"},
          {.boxes = "-1,3", .line = "@-1,3"},
          {.boxes = "", .line = ""}}},
        {CommandName::Circle, {{.boxes = "0\t0", .line = "0,0"}, {.boxes = "2.5", .line = "2.5"}}},
        {CommandName::Circle,
         {{.boxes = "3p", .line = "3P"},
          {.boxes = "#0,0", .line = "0,0"},
          {.boxes = "4,0", .line = "@4,0"},
          {.boxes = "#1,3", .line = "1,3"}}},
        {CommandName::Polygon,
         {{.boxes = "6", .line = "6"},
          {.boxes = "1\t1", .line = "1,1"},
          {.boxes = "i", .line = "I"},
          {.boxes = "2", .line = "2"}}},
    };

    Drawing typed;
    Drawing dynamic;
    CommandSession byLine(typed);
    CommandSession byBoxes(dynamic);
    const Vec3 cursor(7, 7, 0); // never used: every step is typed
    for (const auto& [name, steps] : commands) {
        byLine.start(name);
        byBoxes.start(name);
        for (const Step& step : steps) {
            INFO("boxes: " << step.boxes);
            DynamicInput input;
            input.reset(byBoxes.inputKind());
            typeText(input, step.boxes);
            const auto line = step.boxes.empty() ? std::optional<std::string>("")
                                                 : input.accept(cursor, byBoxes.referencePoint());
            REQUIRE(line.has_value());
            byBoxes.feedText(line.value_or(""));
            byLine.feedText(step.line);
        }
        CHECK(byBoxes.isActive() == byLine.isActive());
        if (byBoxes.isActive()) {
            byBoxes.enter();
            byLine.enter();
        }
    }
    REQUIRE(typed.entities().size() == 6); // 3 lines, 2 circles and a polygon
    REQUIRE(dynamic.entities().size() == typed.entities().size());
    for (std::size_t k = 0; k < typed.entities().size(); ++k) {
        const auto& a = typed.entities()[k];
        const auto& b = dynamic.entities()[k];
        INFO("entity " << k);
        CHECK(a.shape.index() == b.shape.index());
        CHECK(fem::geom::verticesOf(a) == fem::geom::verticesOf(b));
    }
}

// Feature 017, T02: a pick or a fence point has no boxes; what is typed
// there is an option, as at a text prompt.
TEST_CASE("a pick or a ray prompt has the boxes of a text prompt", "[geom][dynamic]")
{
    const InputKind kind = GENERATE(InputKind::Pick, InputKind::Ray);
    const DynamicInput input = boxes(kind, "F");
    CHECK(input.kind() == InputKind::Text);
    CHECK(input.boxes().size() == 1);
    CHECK(input.accept(Vec3::Zero(), std::nullopt) == std::optional<std::string>("F"));
}

// Feature 019, T04 (REQ-019-06): the boxes hold coordinates of the UCS.
TEST_CASE("the boxes read and write coordinates of the UCS", "[geom][dynamic][ucs]")
{
    const fem::geom::Ucs ucs{
        .origin = Vec3(10.0, 0.0, 0.0), .x = Vec3::UnitY(), .y = -Vec3::UnitX()};
    // x and y typed: a point of the UCS.
    DynamicInput point = boxes(InputKind::Point, "3");
    point.tab();
    typeText(point, "4");
    const auto line = point.accept(Vec3(10.0, 0.0, 0.0), std::nullopt, ucs);
    REQUIRE(line.has_value());
    const auto input = fem::geom::parseInput(line.value_or(std::string{}));
    REQUIRE(input.has_value());
    const auto placed = fem::geom::resolvePoint(input.value_or(fem::geom::ParsedInput{}),
                                                std::nullopt, Vec3::UnitX(), ucs);
    REQUIRE(placed.has_value());
    CHECK(near(placed.value_or(Vec3::Zero()), Vec3(6.0, 3.0, 0.0)));

    // A distance locked from the previous point, along the cursor, in the
    // plane of the UCS.
    DynamicInput polar = boxes(InputKind::PointFromPrevious, "5");
    polar.tab();
    const Vec3 last(10.0, 0.0, 0.0);
    const Vec3 held = polar.constrain(Vec3(10.0, 1.0, 0.0), last, ucs);
    CHECK(near(held, Vec3(10.0, 5.0, 0.0)));

    // A box with "*" is a point of the WCS.
    const DynamicInput world = boxes(InputKind::Point, "*1,2");
    CHECK(world.accept(Vec3::Zero(), std::nullopt, ucs) == std::optional<std::string>("*1,2"));
}
