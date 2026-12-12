#include <fem/geom/command_input.hpp>

#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <variant>

using fem::geom::AbsolutePoint;
using fem::geom::CommandName;
using fem::geom::Distance;
using fem::geom::Empty;
using fem::geom::Keyword;
using fem::geom::ParsedInput;
using fem::geom::PolarPoint;
using fem::geom::RelativePoint;
using fem::geom::Vec3;

namespace {

// The value of an optional a test has just required: clang-tidy's
// bugprone-unchecked-optional-access does not see through Catch2's REQUIRE.
template <typename T>
const T& checked(const std::optional<T>& value)
{
    if (!value.has_value()) {
        throw std::logic_error("the optional is empty");
    }
    return *value;
}

constexpr double kTolerance = 1e-12;

ParsedInput parsed(std::string_view text)
{
    const auto input = fem::geom::parseInput(text);
    INFO("input: " << text);
    REQUIRE(input.has_value());
    return input.value_or(ParsedInput{});
}

bool near(const Vec3& a, const Vec3& b)
{
    return (a - b).norm() < kTolerance;
}

Vec3 point(std::string_view text, const std::optional<Vec3>& last = std::nullopt,
           const Vec3& direction = Vec3::UnitX())
{
    const auto p = fem::geom::resolvePoint(parsed(text), last, direction);
    INFO("input: " << text);
    REQUIRE(p.has_value());
    return p.value_or(Vec3::Zero());
}

} // namespace

// REQ-005-10, 11: absolute and relative coordinates, 2D and 3D.
TEST_CASE("cartesian coordinates", "[geom][input]")
{
    CHECK(std::holds_alternative<AbsolutePoint>(parsed("3,4")));
    CHECK(near(point("3,4"), Vec3(3, 4, 0)));
    CHECK(near(point(" 1.5 , -2e1 , 0.25 "), Vec3(1.5, -20, 0.25)));
    CHECK(std::holds_alternative<RelativePoint>(parsed("@1,2")));
    CHECK(near(point("@1,2", Vec3(10, 10, 5)), Vec3(11, 12, 5)));
    CHECK(near(point("@ 0,0,-5", Vec3(1, 1, 5)), Vec3(1, 1, 0)));
    // A relative point needs a previous point.
    CHECK_FALSE(fem::geom::resolvePoint(parsed("@1,2"), std::nullopt, Vec3::UnitX()).has_value());
}

// REQ-005-12: polar coordinates, absolute and relative, in degrees.
TEST_CASE("polar coordinates", "[geom][input]")
{
    const auto polar = std::get<PolarPoint>(parsed("@5<90"));
    CHECK(polar.relative);
    CHECK(polar.distance == 5.0);
    CHECK(near(point("@5<90", Vec3(1, 1, 2)), Vec3(1, 6, 2)));
    CHECK(near(point("2<0"), Vec3(2, 0, 0)));
    CHECK(near(point("@2<225", Vec3::Zero()), Vec3(-std::sqrt(2.0), -std::sqrt(2.0), 0)));
    CHECK(near(point("@1<-90", Vec3(0, 0, 0)), Vec3(0, -1, 0)));
    CHECK_FALSE(fem::geom::resolvePoint(parsed("@1<0"), std::nullopt, Vec3::UnitX()).has_value());
}

// REQ-005-13: a single number is a distance along the cursor direction.
TEST_CASE("direct distance entry", "[geom][input]")
{
    CHECK(std::holds_alternative<Distance>(parsed("2.5")));
    CHECK(near(point("2.5", Vec3(1, 1, 1), Vec3(0, 3, 0)), Vec3(1, 3.5, 1)));
    CHECK_FALSE(fem::geom::resolvePoint(parsed("2"), std::nullopt, Vec3::UnitX()).has_value());
    CHECK_FALSE(fem::geom::resolvePoint(parsed("2"), Vec3::Zero(), Vec3::Zero()).has_value());
}

// REQ-005-05, REQ-005-08: keywords, empty input and malformed text.
TEST_CASE("keywords, empty and invalid input", "[geom][input]")
{
    CHECK(std::holds_alternative<Empty>(parsed("")));
    CHECK(std::holds_alternative<Empty>(parsed("   ")));
    CHECK(std::get<Keyword>(parsed(" line ")).text == "LINE");
    CHECK(std::get<Keyword>(parsed("c")).text == "C");
    for (const std::string_view bad :
         {"1,", "@", "3<", "<4", "a,b", "1,2,3,4", "1..2", "@x", "l1", "1 2"}) {
        INFO("input: " << bad);
        CHECK_FALSE(fem::geom::parseInput(bad).has_value());
    }
    // Keywords and Enter are not points.
    CHECK_FALSE(fem::geom::resolvePoint(parsed("LINE"), Vec3::Zero(), Vec3::UnitX()).has_value());
    CHECK_FALSE(fem::geom::resolvePoint(Empty{}, Vec3::Zero(), Vec3::UnitX()).has_value());
}

// REQ-005-05: names, aliases, any case; completion.
TEST_CASE("command names, aliases and completion", "[geom][input]")
{
    CHECK(fem::geom::findCommand("line") == CommandName::Line);
    CHECK(fem::geom::findCommand("L") == CommandName::Line);
    CHECK(fem::geom::findCommand("Pl") == CommandName::Pline);
    CHECK(fem::geom::findCommand("po") == CommandName::Point);
    CHECK(fem::geom::findCommand("m") == CommandName::Move);
    CHECK(fem::geom::findCommand("CO") == CommandName::Copy);
    CHECK(fem::geom::findCommand("cp") == CommandName::Copy);
    CHECK(fem::geom::findCommand("E") == CommandName::Erase);
    CHECK(fem::geom::findCommand("u") == CommandName::Undo);
    CHECK(fem::geom::findCommand("redo") == CommandName::Redo);
    CHECK_FALSE(fem::geom::findCommand("hatch").has_value());
    CHECK_FALSE(fem::geom::findCommand("").has_value());

    CHECK(fem::geom::commandText(CommandName::Pline) == "PLINE");
    CHECK(fem::geom::completeCommand("pl") == std::optional<std::string_view>("PLINE"));
    CHECK(fem::geom::completeCommand("er") == std::optional<std::string_view>("ERASE"));
    CHECK(fem::geom::completeCommand("re") == std::optional<std::string_view>("REDO"));
    CHECK_FALSE(fem::geom::completeCommand("x").has_value());
}

// REQ-017-06 to 08, 10, 14, 15, 19, 20, 24 to 27, 40: the names and aliases of ROTATE,
// MIRROR, SCALE, OFFSET, TRIM, EXTEND, FILLET, CHAMFER, ARRAYRECT,
// ARRAYPOLAR, EXPLODE and JOIN.
TEST_CASE("the names of the transform commands", "[geom][input]")
{
    CHECK(fem::geom::findCommand("rotate") == CommandName::Rotate);
    CHECK(fem::geom::findCommand("RO") == CommandName::Rotate);
    CHECK(fem::geom::findCommand("Mirror") == CommandName::Mirror);
    CHECK(fem::geom::findCommand("mi") == CommandName::Mirror);
    CHECK(fem::geom::findCommand("SCALE") == CommandName::Scale);
    CHECK(fem::geom::findCommand("sc") == CommandName::Scale);
    CHECK(fem::geom::findCommand("o") == CommandName::Offset);
    CHECK(fem::geom::findCommand("offset") == CommandName::Offset);
    CHECK(fem::geom::findCommand("tr") == CommandName::Trim);
    CHECK(fem::geom::findCommand("EX") == CommandName::Extend);
    CHECK(fem::geom::findCommand("f") == CommandName::Fillet);
    CHECK(fem::geom::findCommand("FILLET") == CommandName::Fillet);
    CHECK(fem::geom::findCommand("cha") == CommandName::Chamfer);
    CHECK(fem::geom::completeCommand("ch") == std::optional<std::string_view>("CHAMFER"));
    CHECK(fem::geom::completeCommand("fi") == std::optional<std::string_view>("FILLET"));
    CHECK(fem::geom::findCommand("ar") == CommandName::ArrayRect);
    CHECK(fem::geom::findCommand("AP") == CommandName::ArrayPolar);
    CHECK(fem::geom::findCommand("arraypolar") == CommandName::ArrayPolar);
    CHECK(fem::geom::completeCommand("arr") == std::optional<std::string_view>("ARRAYRECT"));
    CHECK(fem::geom::findCommand("x") == CommandName::Explode);
    CHECK(fem::geom::findCommand("J") == CommandName::Join);
    CHECK(fem::geom::completeCommand("exp") == std::optional<std::string_view>("EXPLODE"));
    CHECK(fem::geom::completeCommand("j") == std::optional<std::string_view>("JOIN"));
    // ARC still completes from "a".
    CHECK(fem::geom::completeCommand("a") == std::optional<std::string_view>("ARC"));
    CHECK(fem::geom::completeCommand("ex") == std::optional<std::string_view>("EXTEND"));
    CHECK(fem::geom::completeCommand("e") == std::optional<std::string_view>("ERASE"));
    CHECK(fem::geom::commandText(CommandName::Mirror) == "MIRROR");
    CHECK(fem::geom::completeCommand("ro") == std::optional<std::string_view>("ROTATE"));
    CHECK(fem::geom::completeCommand("mi") == std::optional<std::string_view>("MIRROR"));
    CHECK(fem::geom::completeCommand("sc") == std::optional<std::string_view>("SCALE"));
    // Those of 005 and 016 still come first.
    CHECK(fem::geom::completeCommand("m") == std::optional<std::string_view>("MOVE"));
    CHECK(fem::geom::completeCommand("s") == std::optional<std::string_view>("SPLINE"));
}

// Feature 016, T22 (REQ-016-07 to 12, 24): the new names, their aliases
// and the Tab completion.
TEST_CASE("the commands of feature 016 by name, alias and Tab", "[geom][input]")
{
    struct Name
    {
        std::string_view text;
        std::string_view alias;
        CommandName name;
    };
    for (const Name& n : {Name{.text = "CIRCLE", .alias = "C", .name = CommandName::Circle},
                          Name{.text = "ARC", .alias = "A", .name = CommandName::Arc},
                          Name{.text = "ELLIPSE", .alias = "EL", .name = CommandName::Ellipse},
                          Name{.text = "SPLINE", .alias = "SPL", .name = CommandName::Spline},
                          Name{.text = "RECTANG", .alias = "REC", .name = CommandName::Rectang},
                          Name{.text = "POLYGON", .alias = "POL", .name = CommandName::Polygon},
                          Name{.text = "LAYER", .alias = "LA", .name = CommandName::Layer}}) {
        INFO("command: " << n.text);
        CHECK(fem::geom::findCommand(n.text) == n.name);
        CHECK(fem::geom::findCommand(n.alias) == n.name);
        std::string lower(n.text);
        std::ranges::transform(lower, lower.begin(), [](char c) {
            return static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
        });
        CHECK(fem::geom::findCommand(lower) == n.name);
        CHECK(fem::geom::commandText(n.name) == n.text);
    }
    // The aliases of 005 stay: "CO" is COPY, "PO" is POINT, "PL" is PLINE.
    CHECK(fem::geom::findCommand("co") == CommandName::Copy);
    CHECK(fem::geom::findCommand("po") == CommandName::Point);
    CHECK(fem::geom::findCommand("pl") == CommandName::Pline);
    CHECK_FALSE(fem::geom::findCommand("rect").has_value());

    // Tab: the first name in order, the commands of 005 first.
    const auto complete = [](std::string_view prefix) {
        return fem::geom::completeCommand(prefix).value_or("");
    };
    CHECK(complete("ci") == "CIRCLE");
    CHECK(complete("a") == "ARC");
    CHECK(complete("el") == "ELLIPSE");
    CHECK(complete("e") == "ERASE");
    CHECK(complete("s") == "SPLINE");
    CHECK(complete("rec") == "RECTANG");
    CHECK(complete("re") == "REDO");
    CHECK(complete("pol") == "POLYGON");
    CHECK(complete("po") == "POINT");
    CHECK(complete("la") == "LAYER");
    CHECK(complete("c") == "COPY");
}

// T22 (REQ-016-21): "#" makes a point absolute, even with a previous one.
TEST_CASE("a point with # is absolute", "[geom][input]")
{
    const Vec3 last(10.0, 10.0, 0.0);
    const auto cartesian = parsed("#3,4");
    REQUIRE(std::holds_alternative<AbsolutePoint>(cartesian));
    CHECK(fem::geom::resolvePoint(cartesian, last, Vec3::UnitX()) == Vec3(3.0, 4.0, 0.0));
    CHECK(std::get<AbsolutePoint>(parsed(" # 1, 2, 3 ")).point == Vec3(1.0, 2.0, 3.0));

    const auto polar = parsed("#2<90");
    REQUIRE(std::holds_alternative<PolarPoint>(polar));
    CHECK_FALSE(std::get<PolarPoint>(polar).relative);
    const auto point = fem::geom::resolvePoint(polar, last, Vec3::UnitX());
    REQUIRE(point.has_value());
    CHECK(near(checked(point), Vec3(0.0, 2.0, 0.0)));

    // Only points take it.
    for (const std::string_view bad : {"#", "#5", "#line", "#@1,2", "@#1,2", "##1,2", "#1,"}) {
        INFO("input: " << bad);
        CHECK_FALSE(fem::geom::parseInput(bad).has_value());
    }
}

// Feature 018, T16 (REQ-018-01 to 03, 07 to 10, 24, 26, 32): the names and
// the aliases of the measurements and the dimensions.
TEST_CASE("the commands of 018 by name and alias", "[geom][command_input]")
{
    struct Name
    {
        std::string_view text;
        std::string_view alias;
        CommandName name;
    };
    for (const Name& n :
         {Name{.text = "DIST", .alias = "DI", .name = CommandName::Dist},
          Name{.text = "MEASUREGEOM", .alias = "MEA", .name = CommandName::MeasureGeom},
          Name{.text = "AREA", .alias = "AA", .name = CommandName::Area},
          Name{.text = "DIMLINEAR", .alias = "DLI", .name = CommandName::DimLinear},
          Name{.text = "DIMALIGNED", .alias = "DAL", .name = CommandName::DimAligned},
          Name{.text = "DIMANGULAR", .alias = "DAN", .name = CommandName::DimAngular},
          Name{.text = "DIMRADIUS", .alias = "DRA", .name = CommandName::DimRadius},
          Name{.text = "DIMDIAMETER", .alias = "DDI", .name = CommandName::DimDiameter},
          Name{.text = "DIMREASSOCIATE", .alias = "DRE", .name = CommandName::DimReassociate},
          Name{.text = "DIMDISASSOCIATE", .alias = "DDA", .name = CommandName::DimDisassociate},
          Name{.text = "DIMSTYLE", .alias = "D", .name = CommandName::DimStyle}}) {
        INFO("command: " << n.text);
        CHECK(fem::geom::findCommand(n.text) == n.name);
        CHECK(fem::geom::findCommand(n.alias) == n.name);
        CHECK(fem::geom::commandText(n.name) == n.text);
    }
    CHECK(fem::geom::findCommand("dst") == CommandName::DimStyle);
    // The older ones still complete first.
    CHECK(fem::geom::completeCommand("a") == std::optional<std::string_view>("ARC"));
    CHECK(fem::geom::completeCommand("di") == std::optional<std::string_view>("DIST"));
    CHECK(fem::geom::completeCommand("dima") == std::optional<std::string_view>("DIMALIGNED"));
}

// Feature 019, T04 (design §5.1; REQ-019-06, NFR-019-01): the points typed
// in a UCS, against the exact transformation.
TEST_CASE("points typed in a turned UCS", "[geom][input][ucs]")
{
    using fem::geom::Ucs;
    // X along (0,1,0), Y along (0,0,1): Z along (1,0,0); far from the origin.
    for (const Vec3& origin : {Vec3(2.0, 3.0, 4.0), Vec3(1e6, -1e6, 2e6)}) {
        const Ucs ucs{.origin = origin, .x = Vec3::UnitY(), .y = Vec3::UnitZ()};
        const auto at = [&](std::string_view text, const std::optional<Vec3>& last) {
            const auto p = fem::geom::resolvePoint(parsed(text), last, Vec3::UnitX(), ucs);
            INFO("input: " << text);
            REQUIRE(p.has_value());
            return p.value_or(Vec3::Zero());
        };
        const auto close = [&](const Vec3& a, const Vec3& b) {
            return (a - b).norm() <= 1e-12 * std::max(1.0, origin.norm());
        };
        const Vec3 last = origin + Vec3(7.0, 8.0, 9.0);
        // Absolute, 2D and 3D: in the UCS.
        CHECK(close(at("3,4", std::nullopt), origin + Vec3(0.0, 3.0, 4.0)));
        CHECK(close(at("#3,4,5", std::nullopt), origin + Vec3(5.0, 3.0, 4.0)));
        // Relative: the delta in the axes of the UCS.
        CHECK(close(at("@1,2,3", last), last + Vec3(3.0, 1.0, 2.0)));
        // Polar: the angle in the XY of the UCS, from its +X.
        CHECK(close(at("2<90", std::nullopt), origin + Vec3(0.0, 0.0, 2.0)));
        CHECK(close(at("@2<0", last), last + Vec3(0.0, 2.0, 0.0)));
        // "*": in the WCS, whatever the UCS.
        CHECK(std::get<AbsolutePoint>(parsed("*3,4,5")).world);
        CHECK(at("*3,4,5", last) == Vec3(3.0, 4.0, 5.0));
        CHECK(near(at("*2<90", last), Vec3(0.0, 2.0, 0.0)));
        // A distance follows the cursor, already in the WCS.
        const auto typed =
            fem::geom::resolvePoint(Distance{.value = 5.0}, last, Vec3::UnitZ(), ucs);
        REQUIRE(typed.has_value());
        CHECK(close(typed.value_or(Vec3::Zero()), last + Vec3(0.0, 0.0, 5.0)));
    }
    // "*" takes no relative point.
    CHECK_FALSE(fem::geom::parseInput("*@1,2").has_value());
    // In the World nothing changes.
    CHECK(point("3,4,5") == Vec3(3.0, 4.0, 5.0));
}
