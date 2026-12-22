// Feature 018: the measure, the text, the plane and the drawn geometry of
// a dimension (T07 to T09; REQ-018-06, 09 to 14; design §5.1, §5.4).

#include <fem/geom/dimension.hpp>
#include <fem/geom/modify.hpp>
#include <fem/geom/stroke_font.hpp>

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <numbers>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

using Catch::Matchers::WithinAbs;
using Catch::Matchers::WithinRel;
using fem::geom::DimensionEntity;
using fem::geom::DimensionKind;
using fem::geom::DimStyle;
using fem::geom::StandardPlane;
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

constexpr double kPi = std::numbers::pi;
constexpr double kTol = 1e-12;

DimensionEntity linear(const Vec3& a, const Vec3& b, const Vec3& line, double rotation = 0.0)
{
    return {.kind = DimensionKind::Linear,
            .origins = {a, b},
            .line = line,
            .rotation = rotation,
            .anchors = {std::nullopt, std::nullopt}};
}

DimensionEntity aligned(const Vec3& a, const Vec3& b, const Vec3& line)
{
    DimensionEntity d = linear(a, b, line);
    d.kind = DimensionKind::Aligned;
    return d;
}

DimensionEntity angular(const Vec3& vertex, const Vec3& a, const Vec3& b, const Vec3& line)
{
    return {.kind = DimensionKind::Angular,
            .origins = {vertex, a, b},
            .line = line,
            .anchors = {std::nullopt, std::nullopt, std::nullopt}};
}

DimensionEntity radial(DimensionKind kind, const Vec3& center, const Vec3& onCurve,
                       const Vec3& text)
{
    return {.kind = kind,
            .origins = {center, onCurve},
            .line = text,
            .anchors = {std::nullopt, std::nullopt}};
}

bool near(const Vec3& a, const Vec3& b, double tol = 1e-9)
{
    return (a - b).norm() <= tol;
}

// Whether the graphics have the line from a to b (either way).
bool hasLine(const fem::geom::DimensionGraphics& g, const Vec3& a, const Vec3& b)
{
    return std::ranges::any_of(g.lines, [&](const auto& line) {
        return (near(line.first, a) && near(line.second, b)) ||
               (near(line.first, b) && near(line.second, a));
    });
}

bool hasArrowAt(const fem::geom::DimensionGraphics& g, const Vec3& tip)
{
    return std::ranges::any_of(g.triangles, [&](const auto& t) { return near(t[0], tip); });
}

// The arrow with its tip at `tip`: the direction it points to.
Vec3 arrowDirection(const fem::geom::DimensionGraphics& g, const Vec3& tip)
{
    const auto t =
        std::ranges::find_if(g.triangles, [&](const auto& c) { return near(c[0], tip); });
    INFO("no arrow there");
    REQUIRE(t != g.triangles.end());
    return ((*t)[0] - ((*t)[1] + (*t)[2]) / 2.0).normalized();
}

double textWidth(const DimensionEntity& d, const DimStyle& s)
{
    return fem::geom::strokeText(fem::geom::textOf(d, s), s.textHeight).width;
}

} // namespace

// --- T07: measure, text and plane --------------------------------------------

TEST_CASE("the plane of a dimension faces the viewer of each view", "[geom][dimension]")
{
    using P = std::pair<Vec3, Vec3>;
    CHECK(fem::geom::dimensionPlane(StandardPlane::Top) == P{Vec3::UnitZ(), Vec3::UnitX()});
    CHECK(fem::geom::dimensionPlane(StandardPlane::Bottom) == P{-Vec3::UnitZ(), Vec3::UnitX()});
    CHECK(fem::geom::dimensionPlane(StandardPlane::Front) == P{-Vec3::UnitY(), Vec3::UnitX()});
    CHECK(fem::geom::dimensionPlane(StandardPlane::Back) == P{Vec3::UnitY(), -Vec3::UnitX()});
    CHECK(fem::geom::dimensionPlane(StandardPlane::Left) == P{-Vec3::UnitX(), -Vec3::UnitY()});
    CHECK(fem::geom::dimensionPlane(StandardPlane::Right) == P{Vec3::UnitX(), Vec3::UnitY()});
    // No standard view: Top.
    CHECK(fem::geom::dimensionPlane(std::nullopt) == P{Vec3::UnitZ(), Vec3::UnitX()});
}

TEST_CASE("the measure and text of the linear and aligned dimensions", "[geom][dimension]")
{
    DimStyle s;
    const Vec3 a(1e6, 2e6, 0);
    const Vec3 b = a + Vec3(30, 40, 0);
    CHECK_THAT(fem::geom::measureOf(linear(a, b, a), s), WithinRel(30.0, kTol));
    CHECK_THAT(fem::geom::measureOf(linear(a, b, a, kPi / 2), s), WithinRel(40.0, 1e-9));
    CHECK_THAT(fem::geom::measureOf(aligned(a, b, a), s), WithinRel(50.0, 1e-9));
    CHECK(fem::geom::textOf(linear(a, b, a), s) == "30.00");
    s.decimals = 0;
    CHECK(fem::geom::textOf(linear(a, b, a), s) == "30");
    s.decimals = 3;
    s.scale = 2.0;
    s.prefix = "L=";
    s.suffix = " mm";
    CHECK(fem::geom::textOf(aligned(a, b, a), s) == "L=100.000 mm");
    // The text of the user, with "<>" for the measure.
    DimensionEntity d = aligned(a, b, a);
    d.text = "<> typ. (<>)";
    CHECK(fem::geom::textOf(d, s) == "L=100.000 mm typ. (L=100.000 mm)");
    d.text = "SEE NOTE";
    CHECK(fem::geom::textOf(d, s) == "SEE NOTE");
    // An origin out of the plane: measured in it.
    CHECK_THAT(
        fem::geom::measureOf(aligned(Vec3(0, 0, 0), Vec3(3, 4, 7), Vec3::Zero()), DimStyle{}),
        WithinRel(5.0, kTol));
}

TEST_CASE("the measure and text of the angular and radial dimensions", "[geom][dimension]")
{
    DimStyle s;
    const Vec3 v(0, 0, 0);
    const Vec3 x(10, 0, 0);
    const Vec3 y(0, 10, 0);
    CHECK_THAT(fem::geom::measureOf(angular(v, x, y, Vec3(5, 5, 0)), s), WithinRel(kPi / 2, kTol));
    CHECK(fem::geom::textOf(angular(v, x, y, Vec3(5, 5, 0)), s) == "90°");
    // The line point out of the smaller sector: the replement.
    CHECK_THAT(fem::geom::measureOf(angular(v, x, y, Vec3(-5, -5, 0)), s),
               WithinRel(1.5 * kPi, kTol));
    s.angleDecimals = 1;
    CHECK(fem::geom::textOf(angular(v, x, y, Vec3(-5, -5, 0)), s) == "270.0°");
    // The scale is for lengths only.
    s.scale = 3.0;
    CHECK(fem::geom::textOf(angular(v, x, y, Vec3(5, 5, 0)), s) == "90.0°");

    const DimStyle plain;
    const auto r = radial(DimensionKind::Radius, Vec3(1, 1, 1), Vec3(4, 5, 1), Vec3(9, 9, 1));
    CHECK_THAT(fem::geom::measureOf(r, plain), WithinRel(5.0, kTol));
    CHECK(fem::geom::textOf(r, plain) == "R5.00");
    const auto d = radial(DimensionKind::Diameter, Vec3(1, 1, 1), Vec3(4, 5, 1), Vec3(9, 9, 1));
    CHECK(fem::geom::textOf(d, plain) == "Ø10.00");
}

TEST_CASE("a measure is written with fixed places", "[geom][dimension]")
{
    CHECK(fem::geom::formatMeasure(1234567.891, 2) == "1234567.89");
    CHECK(fem::geom::formatMeasure(0.125, 0) == "0");
    CHECK(fem::geom::formatMeasure(-0.001, 2) == "0.00");
    CHECK(fem::geom::formatMeasure(-0.0, 0) == "0");
    CHECK(fem::geom::formatMeasure(-2.5, 1) == "-2.5");
    CHECK(fem::geom::formatMeasure(1.0, 8) == "1.00000000");
}

// --- T08: the linear and aligned graphics --------------------------------------

TEST_CASE("the graphics of a horizontal dimension, by hand", "[geom][dimension]")
{
    const DimStyle s;
    const auto d = linear(Vec3(0, 0, 0), Vec3(40, 0, 0), Vec3(20, 5, 0));
    const auto g = fem::geom::dimensionGraphics(d, s);
    // The extension lines start 0.625 past the origins and pass the
    // dimension line by 1.25.
    CHECK(hasLine(g, Vec3(0, 0.625, 0), Vec3(0, 6.25, 0)));
    CHECK(hasLine(g, Vec3(40, 0.625, 0), Vec3(40, 6.25, 0)));
    CHECK(hasLine(g, Vec3(0, 5, 0), Vec3(40, 5, 0)));
    // The arrows inside, 2.5 long and 2.5 / 3 wide.
    REQUIRE(g.triangles.size() == 2);
    CHECK(hasArrowAt(g, Vec3(0, 5, 0)));
    CHECK(near(arrowDirection(g, Vec3(0, 5, 0)), -Vec3::UnitX()));
    CHECK(near(arrowDirection(g, Vec3(40, 5, 0)), Vec3::UnitX()));
    const auto& t = g.triangles[0];
    CHECK_THAT((t[1] - t[2]).norm(), WithinAbs(2.5 / 3.0, kTol));
    CHECK_THAT(((t[1] + t[2]) / 2.0 - t[0]).norm(), WithinAbs(2.5, kTol));
    // The text over the middle of the line, by the gap, reading along +x.
    const double width = textWidth(d, s);
    const double low = 2.5 * fem::geom::kStrokeDescent / fem::geom::kStrokeCapHeight;
    CHECK(near(g.textBox[0], Vec3(20 - width / 2, 5.625 + low, 0)));
    CHECK(near(g.textBox[2], Vec3(20 + width / 2, 5.625 + 2.5, 0)));
}

TEST_CASE("the text of a dimension reads in each standard view", "[geom][dimension]")
{
    const DimStyle s;
    for (const StandardPlane view :
         {StandardPlane::Top, StandardPlane::Bottom, StandardPlane::Front, StandardPlane::Back,
          StandardPlane::Left, StandardPlane::Right}) {
        INFO("view " << static_cast<int>(view));
        const auto [n, x] = fem::geom::dimensionPlane(view);
        const Vec3 y = n.cross(x);
        const Vec3 o(3, -2, 7);
        // Made from right to left and from top to bottom: the text still
        // reads to the right and up, as the viewer sees it.
        for (const auto& [a, b] : {std::pair{o + 40 * x, o}, std::pair{o + 40 * y, o}}) {
            DimensionEntity d = aligned(a, b, (a + b) / 2 + 5 * (b - a).normalized().cross(n));
            d.normal = n;
            d.xAxis = x;
            const auto g = fem::geom::dimensionGraphics(d, s);
            const Vec3 reading = g.textBox[1] - g.textBox[0];
            const Vec3 up = g.textBox[3] - g.textBox[0];
            CHECK(std::abs(reading.dot(n)) < kTol);
            const bool alongX = std::abs(reading.normalized().dot(x)) > 0.5;
            CHECK((alongX ? reading.dot(x) : reading.dot(y)) > 0.0);
            CHECK(reading.cross(up).dot(n) > 0.0); // not mirrored
        }
    }
}

TEST_CASE("arrows and text go outside when they do not fit", "[geom][dimension]")
{
    const DimStyle s;
    const auto d = linear(Vec3(0, 0, 0), Vec3(5, 0, 0), Vec3(2, 5, 0));
    const auto g = fem::geom::dimensionGraphics(d, s);
    // Pointing in from outside, and the line carried past them.
    CHECK(near(arrowDirection(g, Vec3(0, 5, 0)), Vec3::UnitX()));
    CHECK(near(arrowDirection(g, Vec3(5, 5, 0)), -Vec3::UnitX()));
    CHECK(hasLine(g, Vec3(-5, 5, 0), Vec3(0, 5, 0)));
    CHECK(hasLine(g, Vec3(5, 5, 0), Vec3(10, 5, 0)));
    // The text after the second extension line.
    const double width = textWidth(d, s);
    CHECK_THAT(g.textBox[0].x(), WithinAbs(5 + 5 + 0.625, 1e-9));
    CHECK_THAT(g.textBox[1].x(), WithinAbs(5 + 5 + 0.625 + width, 1e-9));
}

TEST_CASE("the text in a gap of the line, moved, and turned", "[geom][dimension]")
{
    DimStyle s;
    s.textAbove = false;
    auto d = linear(Vec3(0, 0, 0), Vec3(40, 0, 0), Vec3(20, 5, 0));
    auto g = fem::geom::dimensionGraphics(d, s);
    const double half = textWidth(d, s) / 2 + 0.625;
    CHECK(hasLine(g, Vec3(0, 5, 0), Vec3(20 - half, 5, 0)));
    CHECK(hasLine(g, Vec3(20 + half, 5, 0), Vec3(40, 5, 0)));
    CHECK_THAT(g.textBox[0].y() + g.textBox[3].y(), WithinAbs(2 * 5 + 2.5 * -2.0 / 9.0, 1e-9));

    // Moved by the user: centred on its point, the line whole.
    d.textAt = Vec3(50, 20, 0);
    g = fem::geom::dimensionGraphics(d, s);
    CHECK(hasLine(g, Vec3(0, 5, 0), Vec3(40, 5, 0)));
    CHECK_THAT((g.textBox[0].x() + g.textBox[1].x()) / 2, WithinAbs(50, 1e-9));

    // Turned to 90 degrees: it reads upward.
    d.textAt.reset();
    d.textAngle = kPi / 2;
    g = fem::geom::dimensionGraphics(d, s);
    CHECK(near((g.textBox[1] - g.textBox[0]).normalized(), Vec3::UnitY()));
    // And to 180: still read to the right.
    d.textAngle = kPi;
    g = fem::geom::dimensionGraphics(d, s);
    CHECK(near((g.textBox[1] - g.textBox[0]).normalized(), Vec3::UnitX()));
}

TEST_CASE("a rotated linear dimension measures along its direction", "[geom][dimension]")
{
    const DimStyle s;
    // Vertical: the dimension line at x = -10.
    const auto d = linear(Vec3(0, 0, 0), Vec3(5, 30, 0), Vec3(-10, 15, 0), kPi / 2);
    const auto g = fem::geom::dimensionGraphics(d, s);
    CHECK(hasLine(g, Vec3(-10, 0, 0), Vec3(-10, 30, 0)));
    CHECK(hasLine(g, Vec3(-0.625, 0, 0), Vec3(-11.25, 0, 0)));
    CHECK(hasLine(g, Vec3(5 - 0.625, 30, 0), Vec3(-11.25, 30, 0)));
}

// --- T09: the angular and radial graphics ---------------------------------------

TEST_CASE("the graphics of an angular dimension in both sectors", "[geom][dimension]")
{
    const DimStyle s;
    const Vec3 v(0, 0, 0);
    const Vec3 a(10, 0, 0);
    const Vec3 b(0, 10, 0);
    // The arc at radius 20 in the quarter between the arms.
    auto d = angular(v, a, b, Vec3(20, 20, 0).normalized() * 20);
    auto g = fem::geom::dimensionGraphics(d, s);
    for (const auto& [p, q] : g.lines) {
        if (std::abs(p.norm() - 20) < 1e-9 && std::abs(q.norm() - 20) < 1e-9) {
            CHECK(p.x() >= -1e-9);
            CHECK(p.y() >= -1e-9);
        }
    }
    CHECK(hasArrowAt(g, Vec3(20, 0, 0)));
    CHECK(hasArrowAt(g, Vec3(0, 20, 0)));
    CHECK(near(arrowDirection(g, Vec3(20, 0, 0)), -Vec3::UnitY(), 1e-6));
    // The extension lines along the arms, to past the arc.
    CHECK(hasLine(g, Vec3(10.625, 0, 0), Vec3(21.25, 0, 0)));
    CHECK(hasLine(g, Vec3(0, 10.625, 0), Vec3(0, 21.25, 0)));

    // The other sector: the arc goes round through the third quadrant.
    d.line = Vec3(-1, -1, 0).normalized() * 20;
    g = fem::geom::dimensionGraphics(d, s);
    CHECK(hasArrowAt(g, Vec3(20, 0, 0)));
    CHECK(near(arrowDirection(g, Vec3(20, 0, 0)), Vec3::UnitY(), 1e-6));
    CHECK(std::ranges::any_of(
        g.lines, [](const auto& l) { return l.first.x() < -10 && l.first.y() < -10; }));
    // The arc within the sag of the text height.
    const double sag = 1e-3 * s.textHeight;
    for (const auto& [p, q] : g.lines) {
        if (std::abs(p.norm() - 20) < 1e-9 && std::abs(q.norm() - 20) < 1e-9) {
            CHECK(20 - ((p + q) / 2).norm() <= sag + 1e-12);
        }
    }
}

TEST_CASE("the radial dimensions inside and outside the curve", "[geom][dimension]")
{
    const DimStyle s;
    const Vec3 c(0, 0, 0);
    const Vec3 q(5, 0, 0);
    // The text outside: the leader from the curve, the arrow pointing in.
    auto g = fem::geom::dimensionGraphics(radial(DimensionKind::Radius, c, q, Vec3(10, 0, 0)), s);
    CHECK(hasLine(g, q, Vec3(10, 0, 0)));
    CHECK(near(arrowDirection(g, q), -Vec3::UnitX()));
    CHECK(g.textBox[0].x() > 10);
    // Inside: from the center to the curve, the arrow pointing out.
    g = fem::geom::dimensionGraphics(radial(DimensionKind::Radius, c, q, Vec3(2, 0, 0)), s);
    CHECK(hasLine(g, c, q));
    CHECK(near(arrowDirection(g, q), Vec3::UnitX()));
    // A diameter: across, with an arrow at each side.
    g = fem::geom::dimensionGraphics(radial(DimensionKind::Diameter, c, q, Vec3(2, 0, 0)), s);
    CHECK(hasLine(g, Vec3(-5, 0, 0), q));
    CHECK(near(arrowDirection(g, Vec3(-5, 0, 0)), -Vec3::UnitX()));
    CHECK(near(arrowDirection(g, q), Vec3::UnitX()));
    // Outside, to the left: the text ends before the leader does.
    g = fem::geom::dimensionGraphics(radial(DimensionKind::Diameter, c, -q, Vec3(-10, 0, 0)), s);
    CHECK(g.textBox[1].x() < -10);
}

// --- T11: grips and transformations ----------------------------------------------

namespace {

fem::geom::Entity asEntity(const DimensionEntity& d)
{
    return {.id = fem::geom::EntityId{5}, .shape = d};
}

const DimensionEntity& asDimension(const fem::geom::EntityShape& shape)
{
    return std::get<DimensionEntity>(shape);
}

} // namespace

TEST_CASE("the grips of the dimensions", "[geom][dimension]")
{
    using Kind = fem::geom::Grip::Kind;
    const DimStyle s;
    auto d = linear(Vec3(0, 0, 0), Vec3(40, 0, 0), Vec3(20, 5, 0));
    fem::geom::refreshGraphics(d, s);
    auto grips = fem::geom::gripsOf(asEntity(d));
    REQUIRE(grips.size() == 4);
    CHECK(grips[0].kind == Kind::Origin);
    CHECK(grips[1].index == 1);
    CHECK(grips[1].point == Vec3(40, 0, 0));
    CHECK(grips[2].kind == Kind::DimensionLine);
    CHECK(grips[2].point == Vec3(20, 5, 0));
    CHECK(grips[3].kind == Kind::DimensionText);
    CHECK_THAT(grips[3].point.x(), WithinAbs(20, 1e-9));
    CHECK(grips[3].point.y() > 5);
    // An angular one has three origins; the text grip of a moved text is
    // its point.
    auto a = angular(Vec3::Zero(), Vec3(10, 0, 0), Vec3(0, 10, 0), Vec3(5, 5, 0));
    a.textAt = Vec3(30, 30, 0);
    grips = fem::geom::gripsOf(asEntity(a));
    REQUIRE(grips.size() == 5);
    CHECK(grips[4].point == Vec3(30, 30, 0));
}

TEST_CASE("the grips of a dimension are dragged", "[geom][dimension]")
{
    using Kind = fem::geom::Grip::Kind;
    const DimStyle s;
    const auto d = linear(Vec3(0, 0, 0), Vec3(40, 0, 0), Vec3(20, 5, 0));
    const auto entity = asEntity(d);
    // An origin changes the measure.
    const auto origin = fem::geom::stretchGrip(
        entity, {.kind = Kind::Origin, .index = 1, .point = Vec3(40, 0, 0)}, Vec3(50, 3, 0), 1e-9);
    REQUIRE(origin.has_value());
    CHECK_THAT(fem::geom::measureOf(asDimension(*origin), s), WithinRel(50.0, kTol));
    // The line and the text only move.
    const auto line =
        fem::geom::stretchGrip(entity, {.kind = Kind::DimensionLine}, Vec3(10, -8, 0), 1e-9);
    REQUIRE(line.has_value());
    CHECK(asDimension(*line).line == Vec3(10, -8, 0));
    CHECK_THAT(fem::geom::measureOf(asDimension(*line), s), WithinRel(40.0, kTol));
    const auto text =
        fem::geom::stretchGrip(entity, {.kind = Kind::DimensionText}, Vec3(60, 9, 0), 1e-9);
    REQUIRE(text.has_value());
    CHECK(asDimension(*text).textAt == Vec3(60, 9, 0));
    CHECK(asDimension(*text).origins == d.origins);
}

TEST_CASE("a dimension rotated, scaled and mirrored stays readable", "[geom][dimension]")
{
    const DimStyle s;
    auto d = linear(Vec3(0, 0, 0), Vec3(40, 0, 0), Vec3(20, 5, 0));
    fem::geom::refreshGraphics(d, s);
    const auto entity = asEntity(d);
    const auto check = [&](const fem::geom::Similarity& similarity, double measure) {
        auto moved = asDimension(fem::geom::transformed(entity, similarity, entity.id).shape);
        fem::geom::refreshGraphics(moved, s);
        CHECK_THAT(fem::geom::measureOf(moved, s), WithinRel(measure, 1e-9));
        CHECK(std::abs(moved.normal.dot(moved.xAxis)) < kTol);
        CHECK_THAT(moved.normal.norm(), WithinAbs(1.0, kTol));
        const auto& box = moved.graphics.textBox;
        const Vec3 reading = box[1] - box[0];
        const Vec3 up = box[3] - box[0];
        // Seen from the front of its plane: to the right (or up), not
        // mirrored.
        CHECK(reading.cross(up).dot(moved.normal) > 0.0);
        CHECK(reading.dot(moved.xAxis) > -kTol);
        return moved;
    };
    const auto turned = check(fem::geom::Similarity::rotationZ(Vec3::Zero(), kPi / 3), 40.0);
    CHECK(near(turned.xAxis, Vec3(0.5, std::sqrt(3.0) / 2, 0)));
    check(fem::geom::Similarity::scaling(Vec3(1, 1, 0), 2.5), 100.0);
    // Mirrored in the plane x = 10: the normal stays +z, the x axis +x.
    const auto mirror = fem::geom::Similarity::mirror(Vec3(10, 0, 0), Vec3(10, 1, 0), 1e-9);
    REQUIRE(mirror.has_value());
    const auto mirrored = check(checked(mirror), 40.0);
    CHECK(near(mirrored.normal, Vec3::UnitZ()));
    CHECK(near(mirrored.xAxis, Vec3::UnitX()));
    CHECK(near(mirrored.origins[1], Vec3(-20, 0, 0)));
    // A rotated linear one keeps measuring along its turned direction.
    auto vertical = linear(Vec3(0, 0, 0), Vec3(5, 30, 0), Vec3(-10, 15, 0), kPi / 2);
    const auto flipped =
        asDimension(fem::geom::transformed(asEntity(vertical), checked(mirror), entity.id).shape);
    CHECK_THAT(fem::geom::measureOf(flipped, s), WithinRel(30.0, 1e-9));
}
