// Feature 020 (T12 to T18): reading DXF (REQ-020-05, 15 to 20, NFR-020-02).

#include "dxf_colors.hpp"
#include "dxf_lexer.hpp"
#include "dxf_ocs.hpp"

#include <fem/geom/cad_exchange.hpp>
#include <fem/geom/curve.hpp>
#include <fem/geom/dim_style.hpp>
#include <fem/geom/drawing.hpp>
#include <fem/geom/plane_frame.hpp>
#include <fem/io/dxf.hpp>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>

#include <algorithm>
#include <array>
#include <charconv>
#include <cmath>
#include <cstddef>
#include <filesystem>
#include <numbers>
#include <optional>
#include <stop_token>
#include <string>
#include <string_view>
#include <utility>
#include <variant>
#include <vector>

namespace {

using Catch::Approx;
using fem::geom::ArcEntity;
using fem::geom::CadImport;
using fem::geom::CadReadReason;
using fem::geom::CadSkip;
using fem::geom::CircleEntity;
using fem::geom::Color;
using fem::geom::DimensionEntity;
using fem::geom::DimensionKind;
using fem::geom::EllipseEntity;
using fem::geom::LineEntity;
using fem::geom::PointEntity;
using fem::geom::PolylineEntity;
using fem::geom::SplineEntity;
using fem::geom::Vec3;
using fem::io::parseDxf;
using Pairs = std::vector<std::pair<int, std::string>>;

constexpr double kPi = std::numbers::pi;

std::string text(const Pairs& pairs)
{
    std::string out;
    for (const auto& [code, value] : pairs) {
        out += std::to_string(code) + "\n" + value + "\n";
    }
    return out;
}

// NOLINTBEGIN(readability-redundant-member-init): the designated
// initializers of the tests leave sections out.
struct Sections
{
    Pairs header{};
    Pairs tables{};
    Pairs blocks{};
    Pairs entities{};
};
// NOLINTEND(readability-redundant-member-init)

std::string dxf(const Sections& s)
{
    std::string out;
    const auto section = [&](std::string_view name, const Pairs& body) {
        out += text({{0, "SECTION"}, {2, std::string(name)}}) + text(body) + text({{0, "ENDSEC"}});
    };
    if (!s.header.empty()) {
        section("HEADER", s.header);
    }
    if (!s.tables.empty()) {
        section("TABLES", s.tables);
    }
    if (!s.blocks.empty()) {
        section("BLOCKS", s.blocks);
    }
    section("ENTITIES", s.entities);
    return out + text({{0, "EOF"}});
}

Pairs header(std::string_view version, std::optional<int> insUnits = 6)
{
    Pairs out{{9, "$ACADVER"}, {1, std::string(version)}};
    if (insUnits) {
        out.insert(out.end(), {{9, "$INSUNITS"}, {70, std::to_string(*insUnits)}});
    }
    return out;
}

Pairs operator+(Pairs a, const Pairs& b)
{
    a.insert(a.end(), b.begin(), b.end());
    return a;
}

std::string num(double v)
{
    std::array<char, 64> buffer{};
    const auto [end, error] = std::to_chars(buffer.data(), buffer.data() + buffer.size(), v);
    return {buffer.data(), end};
}

Pairs at(int code, const Vec3& p)
{
    return {{code, num(p.x())}, {code + 10, num(p.y())}, {code + 20, num(p.z())}};
}

CadImport parsed(const Sections& s, double unit = 1.0)
{
    auto result = parseDxf(dxf(s), unit);
    if (!result) {
        FAIL("parseDxf: " << result.error().detail << " at line " << result.error().line);
    }
    return std::move(*result);
}

template <typename T>
std::vector<T> shapes(const CadImport& in)
{
    std::vector<T> out;
    for (const auto& e : in.entities) {
        if (const auto* s = std::get_if<T>(&e.shape)) {
            out.push_back(*s);
        }
    }
    return out;
}

std::size_t skipped(const CadImport& in, std::string_view type, CadSkip reason)
{
    for (const auto& s : in.report.skipped) {
        if (s.type == type && s.reason == reason) {
            return s.count;
        }
    }
    return 0;
}

fem::geom::NurbsCurve curveOf(const SplineEntity& s)
{
    return {s.degree, s.controlPoints, s.knots, s.weights, s.closed};
}

bool near(const Vec3& a, const Vec3& b, double tol = 1e-12)
{
    return (a - b).norm() <= tol * std::max(1.0, b.norm());
}

Vec3 arcPoint(const ArcEntity& a, double angle)
{
    const auto f = fem::geom::planeFrame(a.normal);
    return a.center + (a.radius * ((std::cos(angle) * f.x) + (std::sin(angle) * f.y)));
}

Vec3 ellipsePoint(const EllipseEntity& e, double t)
{
    const Vec3 minor = e.normal.cross(e.majorAxis) * e.ratio;
    return e.center + (std::cos(t) * e.majorAxis) + (std::sin(t) * minor);
}

} // namespace

// --- T12: the lexer ---------------------------------------------------------

// NOLINTBEGIN(bugprone-unchecked-optional-access): clang-tidy does not see
// through Catch2's REQUIRE, nor that value() throws.
TEST_CASE("the DXF lexer reads pairs with their lines", "[dxf][lexer]")
{
    using fem::io::detail::DxfLexer;
    DxfLexer lexer("  0\r\nSECTION\r\n  2\r\nENTITIES\n 10\n  1.5\n70\n  6\n1\n  some text  \n");
    const auto first = lexer.next();
    REQUIRE(first.has_value());
    REQUIRE(first->has_value());
    CHECK(first->value().code == 0);
    CHECK(first->value().value == "SECTION");
    CHECK(first->value().line == 1);
    REQUIRE(lexer.next().value().has_value());
    const auto point = lexer.next().value();
    REQUIRE(point.has_value());
    CHECK(point.value().code == 10);
    CHECK(point.value().number() == 1.5);
    CHECK(point.value().line == 5);
    lexer.unread();
    CHECK(lexer.next().value().value().code == 10);
    CHECK(lexer.next().value().value().integer() == 6);
    const auto words = lexer.next().value();
    CHECK(words.value().value == "  some text  ");
    CHECK(words.value().trimmed() == "some text");
    CHECK_FALSE(lexer.next().value().has_value());
    CHECK(lexer.fraction() == 1.0);
}

TEST_CASE("the DXF lexer refuses what is not a pair", "[dxf][lexer]")
{
    using fem::io::detail::DxfLexer;
    const auto errorOf = [](std::string_view t) {
        DxfLexer lexer(t);
        while (true) {
            auto pair = lexer.next();
            if (!pair) {
                return pair.error();
            }
            if (!pair->has_value()) {
                FAIL("no error");
            }
        }
    };
    const auto code = errorOf("0\nSECTION\nX1\nvalue\n");
    CHECK(code.reason == CadReadReason::Corrupt);
    CHECK(code.line == 3);
    const auto number = errorOf("0\nSECTION\n10\n1.2.3\n");
    CHECK(number.reason == CadReadReason::Corrupt);
    CHECK(number.line == 4);
    const auto integer = errorOf("70\nabc\n");
    CHECK(integer.reason == CadReadReason::Corrupt);
    const auto cut = errorOf("0\nSECTION\n2\n");
    CHECK(cut.reason == CadReadReason::Truncated);
    CHECK(cut.line == 3);
    // An integer written with a decimal point is read.
    DxfLexer lexer("70\n1.0\n");
    CHECK(lexer.next().value().value().integer() == 1);
}
// NOLINTEND(bugprone-unchecked-optional-access)

TEST_CASE("the text of a DXF in its code page", "[dxf][lexer]")
{
    using fem::io::detail::decodeDxfText;
    using fem::io::detail::DxfEncoding;
    bool lossy = false;
    CHECK(decodeDxfText("Ca\xE7"
                        "a \x80",
                        DxfEncoding::Ansi1252, lossy) == "Ca\xC3\xA7"
                                                         "a \xE2\x82\xAC");
    CHECK_FALSE(lossy);
    CHECK(decodeDxfText("Ca\xC3\xA7"
                        "a",
                        DxfEncoding::Utf8, lossy) == "Ca\xC3\xA7"
                                                     "a");
    CHECK_FALSE(lossy);
    CHECK(decodeDxfText("\\U+00E9t\\U+00E9", DxfEncoding::Ansi1252, lossy) == "\xC3\xA9t\xC3\xA9");
    CHECK(decodeDxfText("\\U+4E2D", DxfEncoding::Utf8, lossy) == "\xE4\xB8\xAD");
    CHECK_FALSE(lossy);
    CHECK(decodeDxfText("a\xE9", DxfEncoding::Other, lossy) == "a\xEF\xBF\xBD");
    CHECK(lossy);
    lossy = false;
    CHECK(decodeDxfText("a\xE9", DxfEncoding::Utf8, lossy) == "a\xEF\xBF\xBD");
    CHECK(lossy);
}

// --- T13: the OCS and the colors --------------------------------------------

TEST_CASE("the OCS of DXF by the arbitrary axis", "[dxf][ocs]")
{
    using fem::io::detail::ocsToWcs;
    using fem::io::detail::wcsToOcs;
    const Vec3 p(1.0, 2.0, 3.0);
    CHECK(near(ocsToWcs(p, Vec3::UnitZ()), p));
    // -Z: x is -X (Wz x -Z is zero, so Wy x -Z = -X), y is +Y.
    CHECK(near(ocsToWcs(p, -Vec3::UnitZ()), Vec3(-1.0, 2.0, -3.0)));
    // +X: x = Wz x X = +Y, y = X x Y = +Z.
    CHECK(near(ocsToWcs(p, Vec3::UnitX()), Vec3(3.0, 1.0, 2.0)));
    // Near Z (within 1/64): x = Wy x n.
    const Vec3 nearZ = Vec3(0.01, 0.0, 1.0).normalized();
    const Vec3 x = Vec3::UnitY().cross(nearZ).normalized();
    CHECK(near(ocsToWcs(Vec3::UnitX(), nearZ), x));
    const Vec3 tilted = Vec3(1.0, 1.0, 1.0).normalized();
    const Vec3 xt = Vec3::UnitZ().cross(tilted).normalized();
    CHECK(near(ocsToWcs(Vec3::UnitX(), tilted), xt));
    for (const Vec3& n :
         std::array<Vec3, 5>{Vec3::UnitZ(), Vec3(-Vec3::UnitZ()), Vec3::UnitX(), nearZ, tilted}) {
        CHECK(near(wcsToOcs(ocsToWcs(p, n), n), p));
    }
}

TEST_CASE("the INSERT transform and its inverse", "[dxf][ocs]")
{
    using fem::io::detail::insertTransform;
    const auto t = insertTransform(Vec3(10.0, 20.0, 0.0), Vec3(2.0, 3.0, 1.0), kPi / 2.0,
                                   Vec3(1.0, 1.0, 0.0), Vec3::UnitZ());
    // The base point goes to the insertion point.
    CHECK(near(t.point(Vec3(1.0, 1.0, 0.0)), Vec3(10.0, 20.0, 0.0)));
    // (2, 1) is 1 along x of the block: scaled by 2, turned to +Y.
    CHECK(near(t.point(Vec3(2.0, 1.0, 0.0)), Vec3(10.0, 22.0, 0.0)));
    CHECK(near(t.point(Vec3(1.0, 2.0, 0.0)), Vec3(7.0, 20.0, 0.0)));
    const auto mirror =
        insertTransform(Vec3::Zero(), Vec3(-1.0, 1.0, 1.0), 0.0, Vec3::Zero(), Vec3::UnitZ());
    CHECK(mirror.mirrors());
    CHECK_FALSE(t.mirrors());
    // Composed with its inverse: the identity, to 1e-12.
    const fem::io::detail::DxfTransform inverse{.linear = t.linear.inverse(),
                                                .offset = -(t.linear.inverse() * t.offset)};
    const auto both = inverse.after(t);
    CHECK(both.linear.isIdentity(1e-12));
    CHECK(both.offset.norm() < 1e-12);
    const Vec3 p(3.0, -4.0, 5.0);
    CHECK(near(inverse.point(t.point(p)), p));
}

TEST_CASE("the colors of DXF", "[dxf][colors]")
{
    using fem::io::detail::aciColor;
    using fem::io::detail::aciOf;
    using fem::io::detail::trueColor;
    using fem::io::detail::trueColorValue;
    CHECK(aciColor(1) == Color{.r = 255, .g = 0, .b = 0});
    CHECK(aciColor(5) == Color{.r = 0, .g = 0, .b = 255});
    CHECK(aciColor(7) == Color{.r = 255, .g = 255, .b = 255});
    CHECK(aciColor(8) == Color{.r = 128, .g = 128, .b = 128});
    CHECK(aciColor(10) == Color{.r = 255, .g = 0, .b = 0});
    CHECK(aciColor(11) == Color{.r = 255, .g = 127, .b = 127});
    CHECK(aciColor(30) == Color{.r = 255, .g = 127, .b = 0});
    CHECK(aciColor(50) == Color{.r = 255, .g = 255, .b = 0});
    CHECK(aciColor(130) == Color{.r = 0, .g = 255, .b = 255});
    CHECK(aciColor(250) == Color{.r = 51, .g = 51, .b = 51});
    CHECK_FALSE(aciColor(0).has_value());
    CHECK_FALSE(aciColor(256).has_value());
    CHECK(aciOf(Color{.r = 255, .g = 0, .b = 0}) == 1);
    CHECK(aciOf(Color{.r = 128, .g = 128, .b = 128}) == 8);
    CHECK_FALSE(aciOf(Color{.r = 1, .g = 2, .b = 3}).has_value());
    CHECK(trueColor(0x123456) == Color{.r = 0x12, .g = 0x34, .b = 0x56});
    CHECK(trueColorValue(Color{.r = 0x12, .g = 0x34, .b = 0x56}) == 0x123456);
}

// --- T14: the reader, part 1 ------------------------------------------------

TEST_CASE("a minimal R12 DXF, with only the entities", "[dxf][read]")
{
    const CadImport in = parsed({.entities = {{0, "LINE"},
                                              {8, "0"},
                                              {10, "0"},
                                              {20, "0"},
                                              {30, "0"},
                                              {11, "10"},
                                              {21, "5"},
                                              {31, "0"}}});
    const auto lines = shapes<LineEntity>(in);
    REQUIRE(lines.size() == 1);
    CHECK(near(lines[0].end, Vec3(10.0, 5.0, 0.0)));
    CHECK(in.report.unitAssumed);
    CHECK_FALSE(in.report.fileUnit.has_value());
    REQUIRE(in.layers.size() == 1);
    CHECK(in.layers[0].name == "0");
}

TEST_CASE("the layers and the colors of a DXF", "[dxf][read]")
{
    const Pairs layers{{0, "TABLE"},  {2, "LAYER"},  {0, "LAYER"},     {2, "Walls"}, {62, "1"},
                       {70, "0"},     {0, "LAYER"},  {2, "Off"},       {62, "-3"},   {70, "0"},
                       {0, "LAYER"},  {2, "Frozen"}, {62, "5"},        {70, "1"},    {0, "LAYER"},
                       {2, "Locked"}, {62, "7"},     {420, "1193046"}, {70, "4"},    {0, "ENDTAB"}};
    const Pairs entities = Pairs{{0, "POINT"}, {8, "Walls"}} + at(10, Vec3(1, 2, 3)) +
                           Pairs{{0, "POINT"}, {8, "walls"}, {62, "3"}} + at(10, Vec3::Zero()) +
                           Pairs{{0, "POINT"}, {8, "Locked"}, {420, "65280"}} +
                           at(10, Vec3::Zero()) + Pairs{{0, "POINT"}, {8, "New"}, {62, "256"}} +
                           at(10, Vec3::Zero());
    const CadImport in =
        parsed({.header = header("AC1015"), .tables = layers, .entities = entities});
    REQUIRE(in.entities.size() == 4);
    const auto layerOf = [&](std::size_t k) { return in.layers[*in.entities[k].layer]; };
    CHECK(layerOf(0).name == "Walls");
    CHECK(layerOf(0).color == Color{.r = 255, .g = 0, .b = 0});
    CHECK_FALSE(in.entities[0].color.has_value());
    CHECK(layerOf(1).name == "Walls"); // names without case
    CHECK(in.entities[1].color == Color{.r = 0, .g = 255, .b = 0});
    CHECK(layerOf(2).locked);
    CHECK(layerOf(2).color == Color{.r = 0x12, .g = 0x34, .b = 0x56});
    CHECK(in.entities[2].color == Color{.r = 0, .g = 255, .b = 0});
    CHECK(layerOf(3).name == "New");
    CHECK_FALSE(in.entities[3].color.has_value());
    for (const auto& layer : in.layers) {
        if (layer.name == "Off" || layer.name == "Frozen") {
            CHECK_FALSE(layer.visible);
        } else {
            CHECK(layer.visible);
        }
    }
    CHECK(in.report.fileUnit == 1.0);
    CHECK_FALSE(in.report.unitAssumed);
}

TEST_CASE("circles and arcs in their OCS", "[dxf][read]")
{
    const Vec3 tilted = Vec3(1.0, 1.0, 1.0).normalized();
    const Pairs entities =
        Pairs{{0, "CIRCLE"}} + at(10, Vec3(1, 2, 3)) + Pairs{{40, "4"}} + Pairs{{0, "ARC"}} +
        at(10, Vec3(0, 0, 0)) + Pairs{{40, "2"}, {50, "90"}, {51, "180"}} + Pairs{{0, "ARC"}} +
        at(10, Vec3(1, 0, 5)) + Pairs{{40, "1"}, {50, "0"}, {51, "90"}} + at(210, tilted) +
        Pairs{{0, "CIRCLE"}} + at(10, Vec3(0, 0, 2)) + Pairs{{40, "1"}} + at(210, -Vec3::UnitZ());
    const CadImport in = parsed({.header = header("AC1015"), .entities = entities});
    const auto circles = shapes<CircleEntity>(in);
    const auto arcs = shapes<ArcEntity>(in);
    REQUIRE(circles.size() == 2);
    REQUIRE(arcs.size() == 2);
    CHECK(near(circles[0].center, Vec3(1, 2, 3)));
    CHECK(circles[0].radius == 4.0);
    CHECK(near(arcPoint(arcs[0], arcs[0].startAngle), Vec3(0, 2, 0)));
    CHECK(near(arcPoint(arcs[0], arcs[0].endAngle), Vec3(-2, 0, 0)));
    // The tilted arc: the points of the OCS taken to the WCS.
    const auto f = fem::geom::planeFrame(tilted);
    const Vec3 center = (1.0 * f.x) + (5.0 * f.z);
    CHECK(near(arcs[1].normal, tilted));
    CHECK(near(arcPoint(arcs[1], arcs[1].startAngle), center + f.x));
    CHECK(near(arcPoint(arcs[1], arcs[1].endAngle), center + f.y));
    // -Z: the center (0, 0, 2) of the OCS is (0, 0, -2) in the WCS.
    CHECK(near(circles[1].center, Vec3(0, 0, -2)));
}

TEST_CASE("what a DXF has outside the model or the drawing is counted", "[dxf][read]")
{
    Pairs entities = Pairs{{0, "LINE"}, {67, "1"}} + at(10, Vec3::Zero()) + at(11, Vec3(1, 0, 0));
    for (const char* type : {"TEXT", "MTEXT", "HATCH", "3DSOLID", "MTEXT", "SOLID", "VIEWPORT",
                             "ACAD_PROXY_ENTITY", "SOMETHING"}) {
        entities = entities + Pairs{{0, type}, {8, "0"}};
    }
    entities = entities + Pairs{{0, "POINT"}} + at(10, Vec3::Zero());
    const CadImport in = parsed({.header = header("AC1018"), .entities = entities});
    CHECK(in.entities.size() == 1);
    CHECK(skipped(in, "LINE", CadSkip::PaperSpace) == 1);
    CHECK(skipped(in, "MTEXT", CadSkip::Unsupported) == 2);
    CHECK(skipped(in, "TEXT", CadSkip::Unsupported) == 1);
    CHECK(skipped(in, "3DSOLID", CadSkip::Unsupported) == 1);
    CHECK(skipped(in, "SOMETHING", CadSkip::Unsupported) == 1);
}

TEST_CASE("the version of a DXF", "[dxf][read]")
{
    const std::string version = GENERATE("AC1006", "AC1033", "R14", "AC2000");
    const auto result = parseDxf(dxf({.header = header(version)}), 1.0);
    REQUIRE_FALSE(result.has_value());
    CHECK(result.error().reason == CadReadReason::UnsupportedVersion);
    CHECK(result.error().detail == version);
    CHECK(result.error().line == 7);
    for (const char* good : {"AC1009", "AC1012", "AC1014", "AC1015", "AC1018", "AC1021", "AC1024",
                             "AC1027", "AC1032"}) {
        CHECK(parseDxf(dxf({.header = header(good)}), 1.0).has_value());
    }
}

TEST_CASE("the unit of a DXF scales its lengths", "[dxf][read]")
{
    const Pairs circle = Pairs{{0, "CIRCLE"}} + at(10, Vec3(1, 2, 0)) + Pairs{{40, "3"}};
    struct Case
    {
        int insUnits;
        double unit;
        double scale;
    };
    for (const Case c : {Case{.insUnits = 6, .unit = 1e-3, .scale = 1000.0},
                         Case{.insUnits = 4, .unit = 1e-3, .scale = 1.0},
                         Case{.insUnits = 1, .unit = 1e-3, .scale = 25.4},
                         Case{.insUnits = 4, .unit = 1.0, .scale = 1e-3},
                         Case{.insUnits = 5, .unit = 1e-3, .scale = 10.0},
                         Case{.insUnits = 2, .unit = 0.0254, .scale = 12.0}}) {
        const CadImport in =
            parsed({.header = header("AC1015", c.insUnits), .entities = circle}, c.unit);
        const auto circles = shapes<CircleEntity>(in);
        REQUIRE(circles.size() == 1);
        CHECK(circles[0].radius == Approx(3.0 * c.scale).epsilon(1e-12));
        CHECK(near(circles[0].center, Vec3(1, 2, 0) * c.scale));
        CHECK_FALSE(in.report.unitAssumed);
    }
    const CadImport none = parsed({.header = header("AC1015", 0), .entities = circle}, 1e-3);
    CHECK(none.report.unitAssumed);
    CHECK(shapes<CircleEntity>(none)[0].radius == 3.0);
}

TEST_CASE("a DXF read is stopped and reports its progress", "[dxf][read]")
{
    Pairs entities;
    for (int i = 0; i < 5000; ++i) {
        entities = entities + Pairs{{0, "POINT"}} + at(10, Vec3(i, 0, 0));
    }
    const std::string file = dxf({.header = header("AC1015"), .entities = entities});
    std::vector<double> seen;
    const auto done =
        parseDxf(file, 1.0, fem::geom::CadProgress{.report = [&](double f) { seen.push_back(f); }});
    REQUIRE(done.has_value());
    REQUIRE_FALSE(seen.empty());
    CHECK(std::ranges::is_sorted(seen));
    CHECK(seen.back() == 1.0);
    std::stop_source stop;
    stop.request_stop();
    const auto stopped = parseDxf(file, 1.0, fem::geom::CadProgress{.stop = stop.get_token()});
    REQUIRE_FALSE(stopped.has_value());
    CHECK(stopped.error().reason == CadReadReason::Cancelled);
}

// --- T15: the polylines and the curves --------------------------------------

TEST_CASE("LWPOLYLINE with bulges, elevation and extrusion", "[dxf][read]")
{
    const Pairs flat{{0, "LWPOLYLINE"}, {90, "3"}, {70, "1"}, {38, "2"}, {10, "0"}, {20, "0"},
                     {42, "1"},         {10, "2"}, {20, "0"}, {10, "2"}, {20, "2"}};
    const Pairs tilted =
        Pairs{{0, "LWPOLYLINE"}, {90, "2"}, {70, "0"}, {10, "1"}, {20, "0"}, {10, "1"}, {20, "3"}} +
        at(210, Vec3::UnitX());
    const CadImport in = parsed({.header = header("AC1015"), .entities = flat + tilted});
    const auto polylines = shapes<PolylineEntity>(in);
    REQUIRE(polylines.size() == 2);
    const PolylineEntity& p = polylines[0];
    CHECK(p.closed);
    REQUIRE(p.vertices.size() == 3);
    CHECK(near(p.vertices[1], Vec3(2, 0, 2)));
    REQUIRE(p.bulges.size() == 3);
    CHECK(p.bulges[0] == 1.0);
    CHECK(p.bulges[1] == 0.0);
    CHECK(near(p.normal, Vec3::UnitZ()));
    // In the OCS of +X, (1, 3) is (0, 1, 3).
    CHECK(polylines[1].bulges.empty());
    CHECK(near(polylines[1].vertices[1], Vec3(0, 1, 3)));
    CHECK(near(polylines[1].normal, Vec3::UnitX()));
}

TEST_CASE("POLYLINE 2D and 3D, and the meshes left out", "[dxf][read]")
{
    const Pairs twoD = Pairs{{0, "POLYLINE"}, {66, "1"}, {70, "0"}} + at(10, Vec3(0, 0, 4)) +
                       Pairs{{0, "VERTEX"}} + at(10, Vec3(0, 0, 0)) + Pairs{{42, "-1"}} +
                       Pairs{{0, "VERTEX"}} + at(10, Vec3(2, 0, 0)) + Pairs{{0, "SEQEND"}};
    const Pairs threeD = Pairs{{0, "POLYLINE"}, {66, "1"}, {70, "9"}} + at(10, Vec3::Zero()) +
                         Pairs{{0, "VERTEX"}, {70, "32"}} + at(10, Vec3(0, 0, 0)) +
                         Pairs{{0, "VERTEX"}, {70, "32"}} + at(10, Vec3(1, 2, 3)) +
                         Pairs{{0, "VERTEX"}, {70, "32"}} + at(10, Vec3(4, 5, 6)) +
                         Pairs{{0, "SEQEND"}};
    const Pairs mesh = Pairs{{0, "POLYLINE"}, {66, "1"}, {70, "16"}} + at(10, Vec3::Zero()) +
                       Pairs{{0, "VERTEX"}} + at(10, Vec3::Zero()) + Pairs{{0, "SEQEND"}};
    const Pairs face =
        Pairs{{0, "POLYLINE"}, {66, "1"}, {70, "64"}} + at(10, Vec3::Zero()) + Pairs{{0, "SEQEND"}};
    const CadImport in =
        parsed({.header = header("AC1009"), .entities = twoD + threeD + mesh + face});
    const auto polylines = shapes<PolylineEntity>(in);
    REQUIRE(polylines.size() == 2);
    CHECK(near(polylines[0].vertices[0], Vec3(0, 0, 4)));
    CHECK(near(polylines[0].vertices[1], Vec3(2, 0, 4)));
    REQUIRE(polylines[0].bulges.size() == 1);
    CHECK(polylines[0].bulges[0] == -1.0);
    CHECK(polylines[1].closed);
    REQUIRE(polylines[1].vertices.size() == 3);
    CHECK(near(polylines[1].vertices[2], Vec3(4, 5, 6)));
    CHECK(skipped(in, "POLYLINE (mesh)", CadSkip::Unsupported) == 1);
    CHECK(skipped(in, "POLYLINE (polyface)", CadSkip::Unsupported) == 1);
}

TEST_CASE("ELLIPSE and SPLINE of a DXF", "[dxf][read]")
{
    const Pairs ellipse = Pairs{{0, "ELLIPSE"}} + at(10, Vec3(1, 1, 0)) + at(11, Vec3(0, 4, 0)) +
                          Pairs{{40, "0.5"}, {41, "0"}, {42, "3.14159265358979"}};
    const Pairs spline = Pairs{{0, "SPLINE"}, {70, "8"}, {71, "2"}, {72, "6"}, {73, "3"}, {40, "0"},
                               {40, "0"},     {40, "0"}, {40, "1"}, {40, "1"}, {40, "1"}} +
                         at(10, Vec3(0, 0, 0)) + at(10, Vec3(1, 2, 0)) + at(10, Vec3(2, 0, 0));
    const Pairs rational = Pairs{{0, "SPLINE"}, {70, "12"}, {71, "2"}, {40, "0"}, {40, "0"},
                                 {40, "0"},     {40, "1"},  {40, "1"}, {40, "1"}} +
                           at(10, Vec3(1, 0, 0)) + Pairs{{41, "1"}} + at(10, Vec3(1, 1, 0)) +
                           Pairs{{41, "0.7071067811865476"}} + at(10, Vec3(0, 1, 0)) +
                           Pairs{{41, "1"}};
    const Pairs periodic = Pairs{{0, "SPLINE"}, {70, "10"}, {71, "2"}, {40, "0"}, {40, "1"},
                                 {40, "2"},     {40, "3"},  {40, "4"}, {40, "5"}, {40, "6"}} +
                           at(10, Vec3(0, 0, 0)) + at(10, Vec3(2, 0, 0)) + at(10, Vec3(2, 2, 0)) +
                           at(10, Vec3(0, 2, 0));
    const Pairs fit = Pairs{{0, "SPLINE"}, {70, "8"}, {71, "3"}, {74, "4"}} +
                      at(11, Vec3(0, 0, 0)) + at(11, Vec3(1, 1, 0)) + at(11, Vec3(2, 0, 0)) +
                      at(11, Vec3(3, 1, 0));
    const CadImport in = parsed(
        {.header = header("AC1015"), .entities = ellipse + spline + rational + periodic + fit});
    const auto ellipses = shapes<EllipseEntity>(in);
    REQUIRE(ellipses.size() == 1);
    const EllipseEntity& e = ellipses[0];
    CHECK(near(ellipsePoint(e, e.startParameter), Vec3(1, 5, 0)));
    CHECK(near(ellipsePoint(e, e.endParameter), Vec3(1, -3, 0), 1e-9));
    CHECK(near(ellipsePoint(e, 0.5 * (e.startParameter + e.endParameter)), Vec3(-1, 1, 0), 1e-9));
    CHECK(e.ratio == Approx(0.5));

    const auto splines = shapes<SplineEntity>(in);
    REQUIRE(splines.size() == 4);
    CHECK(splines[0].degree == 2);
    CHECK(splines[0].weights.empty());
    CHECK(near(curveOf(splines[0]).point(0.5), Vec3(1, 1, 0)));
    // The quarter circle of the rational one.
    const auto quarter = curveOf(splines[1]);
    for (const double t : {0.1, 0.5, 0.9}) {
        CHECK(quarter.point(t).norm() == Approx(1.0).epsilon(1e-12));
    }
    // The uniform (unclamped) one, clamped to its domain [2, 4].
    const auto loop = curveOf(splines[2]);
    CHECK(near(loop.point(loop.domain().t0), Vec3(1, 0, 0)));
    CHECK(near(loop.point(loop.domain().t1), Vec3(1, 2, 0)));
    // Through the points.
    CHECK(splines[3].fitPoints.size() == 4);
    const auto through = curveOf(splines[3]);
    CHECK(near(through.point(through.domain().t1), Vec3(3, 1, 0)));
}

// --- T16: the blocks --------------------------------------------------------

namespace {

Pairs block(std::string_view name, const Vec3& base, const Pairs& body)
{
    return Pairs{{0, "BLOCK"}, {8, "0"}, {2, std::string(name)}, {70, "0"}} + at(10, base) +
           Pairs{{3, std::string(name)}} + body + Pairs{{0, "ENDBLK"}, {8, "0"}};
}

Pairs insert(std::string_view name, const Vec3& at10, const Vec3& scale = Vec3::Ones(),
             double rotation = 0.0, const Pairs& more = {})
{
    return Pairs{{0, "INSERT"}, {2, std::string(name)}} + at(10, at10) +
           Pairs{{41, num(scale.x())},
                 {42, num(scale.y())},
                 {43, num(scale.z())},
                 {50, num(rotation)}} +
           more;
}

const Pairs kSquareBlock =
    block("SQ", Vec3(1, 1, 0),
          Pairs{{0, "LINE"}, {8, "0"}, {62, "0"}} + at(10, Vec3(1, 1, 0)) + at(11, Vec3(2, 1, 0)) +
              Pairs{{0, "CIRCLE"}, {8, "Holes"}} + at(10, Vec3(1, 1, 0)) + Pairs{{40, "1"}});

} // namespace

TEST_CASE("an INSERT is exploded with its place, turn and scale", "[dxf][read][block]")
{
    const Pairs entities =
        insert("SQ", Vec3(10, 20, 0), Vec3(2, 2, 2), 90.0, Pairs{{8, "Parts"}, {62, "1"}});
    const CadImport in =
        parsed({.header = header("AC1015"), .blocks = kSquareBlock, .entities = entities});
    CHECK(in.report.exploded == 1);
    const auto lines = shapes<LineEntity>(in);
    REQUIRE(lines.size() == 1);
    CHECK(near(lines[0].start, Vec3(10, 20, 0)));
    CHECK(near(lines[0].end, Vec3(10, 22, 0)));
    // On "0" and ByBlock: the layer and the color of the insert.
    CHECK(in.layers[*in.entities[0].layer].name == "Parts");
    CHECK(in.entities[0].color == Color{.r = 255, .g = 0, .b = 0});
    const auto circles = shapes<CircleEntity>(in);
    REQUIRE(circles.size() == 1);
    CHECK(circles[0].radius == Approx(2.0));
    CHECK(near(circles[0].center, Vec3(10, 20, 0)));
    CHECK(in.layers[*in.entities[1].layer].name == "Holes");
    CHECK_FALSE(in.entities[1].color.has_value());
}

TEST_CASE("a MINSERT, nested blocks, a mirror and a scale not uniform", "[dxf][read][block]")
{
    const Pairs arcBlock =
        block("ARC", Vec3::Zero(),
              Pairs{{0, "ARC"}} + at(10, Vec3::Zero()) + Pairs{{40, "1"}, {50, "0"}, {51, "90"}});
    const Pairs outer = block("OUTER", Vec3::Zero(), insert("SQ", Vec3(5, 0, 0)));
    const Pairs minsert = Pairs{{0, "MINSERT"}, {2, "SQ"}} + at(10, Vec3(1, 1, 0)) +
                          Pairs{{70, "3"}, {71, "2"}, {44, "10"}, {45, "100"}};
    const Pairs entities = minsert + insert("OUTER", Vec3(0, 0, 7)) +
                           insert("ARC", Vec3::Zero(), Vec3(-1, 1, 1)) +
                           insert("ARC", Vec3::Zero(), Vec3(2, 1, 1));
    const CadImport in = parsed({.header = header("AC1015"),
                                 .blocks = kSquareBlock + arcBlock + outer,
                                 .entities = entities});
    CHECK(in.report.exploded == 5);
    const auto circles = shapes<CircleEntity>(in);
    REQUIRE(circles.size() == 7);
    // The MINSERT: 3 columns 10 apart, 2 rows 100 apart.
    CHECK(near(circles[0].center, Vec3(1, 1, 0)));
    CHECK(near(circles[2].center, Vec3(21, 1, 0)));
    CHECK(near(circles[5].center, Vec3(21, 101, 0)));
    // Nested: (5, 0, 0) moved by (0, 0, 7), less the base (1, 1).
    CHECK(near(circles[6].center, Vec3(5, 0, 7)));
    // The mirror: the arc from (-1, 0) to (0, 1), still counterclockwise
    // about its normal.
    const auto arcs = shapes<ArcEntity>(in);
    REQUIRE(arcs.size() == 1);
    const std::array ends{arcPoint(arcs[0], arcs[0].startAngle),
                          arcPoint(arcs[0], arcs[0].endAngle)};
    CHECK(((near(ends[0], Vec3(-1, 0, 0)) && near(ends[1], Vec3(0, 1, 0))) ||
           (near(ends[0], Vec3(0, 1, 0)) && near(ends[1], Vec3(-1, 0, 0)))));
    CHECK(arcs[0].endAngle - arcs[0].startAngle == Approx(kPi / 2.0));
    // Twice as wide: an ellipse from (2, 0) to (0, 1).
    const auto ellipses = shapes<EllipseEntity>(in);
    REQUIRE(ellipses.size() == 1);
    const EllipseEntity& e = ellipses[0];
    CHECK(near(ellipsePoint(e, e.startParameter), Vec3(2, 0, 0)));
    CHECK(near(ellipsePoint(e, e.endParameter), Vec3(0, 1, 0)));
    CHECK(e.ratio == Approx(0.5));
}

TEST_CASE("a polyline with bulges under a scale not uniform breaks up", "[dxf][read][block]")
{
    const Pairs body{{0, "LWPOLYLINE"}, {90, "3"}, {70, "0"}, {10, "0"}, {20, "0"},
                     {42, "1"},         {10, "2"}, {20, "0"}, {10, "2"}, {20, "2"}};
    const CadImport in = parsed({.header = header("AC1015"),
                                 .blocks = block("P", Vec3::Zero(), body),
                                 .entities = insert("P", Vec3::Zero(), Vec3(1, 3, 1))});
    const auto ellipses = shapes<EllipseEntity>(in);
    const auto lines = shapes<LineEntity>(in);
    REQUIRE(ellipses.size() == 1);
    REQUIRE(lines.size() == 1);
    // The half circle over (0,0)-(2,0), bulge 1 (counterclockwise: below),
    // three times as tall.
    const EllipseEntity& e = ellipses[0];
    CHECK(near(ellipsePoint(e, e.startParameter), Vec3(0, 0, 0), 1e-12));
    CHECK(near(ellipsePoint(e, e.endParameter), Vec3(2, 0, 0), 1e-12));
    CHECK(near(ellipsePoint(e, 0.5 * (e.startParameter + e.endParameter)), Vec3(1, -3, 0), 1e-12));
    CHECK(near(lines[0].end, Vec3(2, 6, 0)));
}

TEST_CASE("the limits of the blocks", "[dxf][read][block]")
{
    const Pairs self = block("SELF", Vec3::Zero(), insert("SELF", Vec3::Zero()));
    const auto recursive = parseDxf(
        dxf({.header = header("AC1015"), .blocks = self, .entities = insert("SELF", Vec3::Zero())}),
        1.0);
    REQUIRE_FALSE(recursive.has_value());
    CHECK(recursive.error().reason == CadReadReason::Corrupt);
    CHECK(recursive.error().detail.find("SELF") != std::string::npos);
    CHECK(recursive.error().line > 0);

    // 40 levels.
    Pairs deep;
    for (int level = 0; level < 40; ++level) {
        deep = deep + block("B" + std::to_string(level), Vec3::Zero(),
                            level == 39 ? Pairs{{0, "POINT"}} + at(10, Vec3::Zero())
                                        : insert("B" + std::to_string(level + 1), Vec3::Zero()));
    }
    const auto tooDeep = parseDxf(
        dxf({.header = header("AC1015"), .blocks = deep, .entities = insert("B0", Vec3::Zero())}),
        1.0);
    REQUIRE_FALSE(tooDeep.has_value());
    CHECK(tooDeep.error().reason == CadReadReason::Corrupt);

    // 10 inserts of 10 inserts, 8 levels deep: 10^8.
    Pairs wide;
    for (int level = 0; level < 8; ++level) {
        Pairs body;
        for (int k = 0; k < 10; ++k) {
            body = body + (level == 7 ? Pairs{{0, "POINT"}} + at(10, Vec3::Zero())
                                      : insert("W" + std::to_string(level + 1), Vec3::Zero()));
        }
        wide = wide + block("W" + std::to_string(level), Vec3::Zero(), body);
    }
    const auto large = parseDxf(
        dxf({.header = header("AC1015"), .blocks = wide, .entities = insert("W0", Vec3::Zero())}),
        1.0);
    REQUIRE_FALSE(large.has_value());
    CHECK(large.error().reason == CadReadReason::TooLarge);

    const CadImport zero = parsed(
        {.header = header("AC1015"),
         .blocks = kSquareBlock,
         .entities = insert("SQ", Vec3::Zero(), Vec3(0, 1, 1)) + insert("NONE", Vec3::Zero())});
    CHECK(zero.entities.empty());
    CHECK(skipped(zero, "INSERT", CadSkip::Degenerate) == 1);
    CHECK(skipped(zero, "INSERT", CadSkip::Invalid) == 1);
}

// --- T17: the dimensions ----------------------------------------------------

TEST_CASE("the dimensions of a DXF", "[dxf][read][dimension]")
{
    const auto dim = [](int type, const Pairs& points, const Pairs& more = {}) {
        return Pairs{{0, "DIMENSION"}, {2, "*D1"}, {3, "Arch"}, {70, std::to_string(type)}} +
               points + more;
    };
    const Pairs entities =
        dim(0, at(10, Vec3(0, 5, 0)) + at(13, Vec3(0, 0, 0)) + at(14, Vec3(10, 3, 0)),
            {{50, "0"}}) +
        dim(1, at(10, Vec3(0, 5, 0)) + at(13, Vec3(0, 0, 0)) + at(14, Vec3(10, 0, 0)),
            {{1, "<> mm"}}) +
        dim(2, at(13, Vec3(1, 0, 0)) + at(14, Vec3(5, 0, 0)) + at(10, Vec3(0, 1, 0)) +
                   at(15, Vec3(0, 5, 0)) + at(16, Vec3(3, 3, 0))) +
        dim(5, at(10, Vec3(3, 3, 0)) + at(13, Vec3(5, 0, 0)) + at(14, Vec3(0, 5, 0)) +
                   at(15, Vec3(0, 0, 0))) +
        dim(3 + 128, at(10, Vec3(-2, 0, 0)) + at(15, Vec3(2, 0, 0)) + at(11, Vec3(4, 4, 0)),
            {{1, ""}}) +
        dim(4, at(10, Vec3(1, 1, 0)) + at(15, Vec3(4, 5, 0)) + at(11, Vec3(6, 6, 0)), {{1, "<>"}}) +
        dim(6, at(10, Vec3::Zero())) + Pairs{{0, "ARC_DIMENSION"}};
    const CadImport in = parsed({.header = header("AC1015"), .entities = entities});
    const auto dims = shapes<DimensionEntity>(in);
    REQUIRE(dims.size() == 6);
    CHECK(dims[0].kind == DimensionKind::Linear);
    CHECK(dims[0].rotation == Approx(0.0).margin(1e-12));
    CHECK(near(dims[0].origins[1], Vec3(10, 3, 0)));
    CHECK(dims[1].kind == DimensionKind::Aligned);
    CHECK(dims[1].text == "<> mm");
    CHECK(dims[2].kind == DimensionKind::Angular);
    CHECK(near(dims[2].origins[0], Vec3::Zero()));
    CHECK(near(dims[2].origins[1], Vec3(5, 0, 0)));
    CHECK(near(dims[2].origins[2], Vec3(0, 5, 0)));
    CHECK(near(dims[2].line, Vec3(3, 3, 0)));
    CHECK(dims[3].kind == DimensionKind::Angular);
    CHECK(near(dims[3].origins[0], Vec3::Zero()));
    CHECK(dims[4].kind == DimensionKind::Diameter);
    CHECK(near(dims[4].origins[0], Vec3::Zero()));
    REQUIRE(dims[4].textAt.has_value());
    CHECK(near(*dims[4].textAt, Vec3(4, 4, 0)));
    CHECK(dims[4].text.empty());
    CHECK(dims[5].kind == DimensionKind::Radius);
    CHECK(near(dims[5].origins[1], Vec3(4, 5, 0)));
    CHECK_FALSE(dims[5].textAt.has_value());
    CHECK(dims[5].text.empty());
    for (const auto& entity : in.entities) {
        CHECK(entity.dimStyle == "Arch");
    }
    CHECK(skipped(in, "DIMENSION (ordinate)", CadSkip::Unsupported) == 1);
    CHECK(skipped(in, "ARC_DIMENSION", CadSkip::Unsupported) == 1);

    // Through importEdit: the style by its name, else the current one.
    fem::geom::Drawing drawing;
    auto styled = fem::geom::addDimStyle(drawing, "arch");
    REQUIRE(styled.has_value());
    drawing.apply(*styled);
    const auto edit = fem::geom::importEdit(drawing, in);
    REQUIRE(edit.added.size() == 6);
    const auto* archStyle = drawing.findDimStyle("Arch");
    REQUIRE(archStyle != nullptr);
    for (const auto& entity : edit.added) {
        const auto& d = std::get<DimensionEntity>(entity.shape);
        CHECK(d.style == archStyle->id);
        CHECK_FALSE(d.graphics.lines.empty());
    }
    CadImport other = in;
    for (auto& entity : other.entities) {
        entity.dimStyle = "Missing";
    }
    const auto current = fem::geom::importEdit(drawing, other);
    CHECK(std::get<DimensionEntity>(current.added[0].shape).style == drawing.currentDimStyle());
}

// --- T18: the versions and the bad files ------------------------------------

TEST_CASE("the DXF of each version read alike", "[dxf][read][files]")
{
    const std::string name = GENERATE("r12.dxf", "r2000.dxf", "r2004.dxf", "r2007.dxf", "r2010.dxf",
                                      "r2013.dxf", "r2018.dxf");
    const std::filesystem::path file = std::filesystem::path(FEMAPP_TEST_DATA_DIR) / "dxf" / name;
    const auto in = fem::io::readDxf(file, 1e-3, {});
    REQUIRE(in.has_value());
    CHECK(shapes<LineEntity>(*in).size() == 1);
    CHECK(shapes<CircleEntity>(*in).size() == 1);
    CHECK(shapes<ArcEntity>(*in).size() == 1);
    CHECK(shapes<PolylineEntity>(*in).size() == 1);
    CHECK(shapes<PointEntity>(*in).size() == 1);
    const auto arcs = shapes<ArcEntity>(*in);
    CHECK(arcs[0].radius == Approx(5.0));
    if (name == "r12.dxf") {
        CHECK(in->report.unitAssumed); // R12 has no $INSUNITS
    } else {
        CHECK(in->report.fileUnit == 1e-3);
    }
    CHECK(skipped(*in, "MTEXT", CadSkip::Unsupported) == 1);
    bool walls = false;
    for (const auto& layer : in->layers) {
        walls = walls || (layer.name == "Paredes \xC3\xA9" &&
                          layer.color == Color{.r = 255, .g = 0, .b = 0});
    }
    CHECK(walls);
}

TEST_CASE("bad DXF files give the reason and the line", "[dxf][read][files]")
{
    struct Case
    {
        const char* file;
        CadReadReason reason;
        std::size_t line;
    };
    const Case c = GENERATE(Case{"truncated.dxf", CadReadReason::Truncated, 0},
                            Case{"bad_code.dxf", CadReadReason::Corrupt, 9},
                            Case{"bad_number.dxf", CadReadReason::Corrupt, 14},
                            Case{"recursive.dxf", CadReadReason::Corrupt, 0},
                            Case{"version.dxf", CadReadReason::UnsupportedVersion, 7});
    const auto in =
        fem::io::readDxf(std::filesystem::path(FEMAPP_TEST_DATA_DIR) / "dxf" / c.file, 1.0, {});
    REQUIRE_FALSE(in.has_value());
    CHECK(in.error().reason == c.reason);
    if (c.line > 0) {
        CHECK(in.error().line == c.line);
    }
    const auto zero = fem::io::readDxf(
        std::filesystem::path(FEMAPP_TEST_DATA_DIR) / "dxf" / "zero_scale.dxf", 1.0, {});
    REQUIRE(zero.has_value());
    CHECK(skipped(*zero, "INSERT", CadSkip::Degenerate) == 1);
    const auto missing = fem::io::readDxf("no/such/file.dxf", 1.0, {});
    REQUIRE_FALSE(missing.has_value());
    CHECK(missing.error().reason == CadReadReason::CannotOpen);
}
