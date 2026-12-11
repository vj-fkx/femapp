#include <fem/geom/ucs.hpp>

#include <catch2/catch_test_macros.hpp>

#include <Eigen/Geometry>
#include <cmath>
#include <numbers>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

// Feature 019, T01 to T03 (design §4.1, §5.1, §5.2; REQ-019-01, 03, 05, 07,
// 11, 34; NFR-019-01): the UCS, their constructions, the named UCS in the
// drawing and the work plane.

namespace {

using fem::geom::deleteUcs;
using fem::geom::Drawing;
using fem::geom::DrawingEdit;
using fem::geom::NamedUcs;
using fem::geom::renameUcs;
using fem::geom::saveUcs;
using fem::geom::StandardPlane;
using fem::geom::Ucs;
using fem::geom::ucsFrom3Points;
using fem::geom::ucsFromView;
using fem::geom::ucsFromZAxis;
using fem::geom::UcsId;
using fem::geom::UcsRefusal;
using fem::geom::ucsRotated;
using fem::geom::UcsTable;
using fem::geom::Vec3;
using fem::geom::ViewOrientation;
using fem::geom::workPlaneOf;

constexpr double kTol = 1e-9;

template <typename T>
const T& checked(const std::optional<T>& value)
{
    if (!value) {
        throw std::logic_error("empty optional");
    }
    return *value;
}

bool near(const Vec3& a, const Vec3& b, double tol = 1e-12)
{
    return (a - b).norm() <= tol * std::max(1.0, b.norm());
}

// Orthonormal and right-handed.
bool proper(const Ucs& ucs)
{
    return std::abs(ucs.x.norm() - 1.0) < 1e-14 && std::abs(ucs.y.norm() - 1.0) < 1e-14 &&
           std::abs(ucs.x.dot(ucs.y)) < 1e-14 && near(ucs.z(), ucs.x.cross(ucs.y)) &&
           ucs.x.cross(ucs.y).dot(ucs.z()) > 0.0;
}

// A UCS turned about the three axes, at `origin`.
Ucs tilted(const Vec3& origin)
{
    const Eigen::Matrix3d r =
        (Eigen::AngleAxisd(0.3, Vec3::UnitX()) * Eigen::AngleAxisd(-0.7, Vec3::UnitY()) *
         Eigen::AngleAxisd(1.1, Vec3::UnitZ()))
            .toRotationMatrix();
    return Ucs{.origin = origin, .x = r.col(0), .y = r.col(1)};
}

} // namespace

TEST_CASE("The World converts to itself", "[ucs]")
{
    const Ucs world;
    CHECK(world.isWorld(kTol));
    const Vec3 p(1.5, -2.0, 3.25);
    CHECK(world.toWorld(p) == p);
    CHECK(world.toLocal(p) == p);
    CHECK(world.z() == Vec3::UnitZ());
}

TEST_CASE("Points go to the WCS and back in a turned UCS", "[ucs]")
{
    for (const Vec3& origin : {Vec3(0.0, 0.0, 0.0), Vec3(1e6, -2e6, 5e5)}) {
        const Ucs ucs = tilted(origin);
        REQUIRE(proper(ucs));
        CHECK_FALSE(ucs.isWorld(kTol));
        const Vec3 local(12.5, -3.75, 8.0);
        const Vec3 world = ucs.toWorld(local);
        const Vec3 expected = origin + local.x() * ucs.x + local.y() * ucs.y + local.z() * ucs.z();
        CHECK(near(world, expected));
        // NFR-019-01: 1e-12 relative to the local coordinates, also far away.
        CHECK((ucs.toLocal(world) - local).norm() <= 1e-12 * std::max(1.0, origin.norm()));
        CHECK(near(ucs.directionToWorld(Vec3::UnitX()), ucs.x));
        CHECK(near(ucs.directionToWorld(Vec3::UnitZ()), ucs.z()));
    }
}

TEST_CASE("3point builds the UCS and refuses coincident or collinear points", "[ucs]")
{
    const Vec3 o(1.0, 2.0, 3.0);
    const Ucs ucs =
        checked(ucsFrom3Points(o, o + Vec3(2.0, 0.0, 0.0), o + Vec3(5.0, 0.0, 4.0), kTol));
    CHECK(proper(ucs));
    CHECK(ucs.origin == o);
    CHECK(near(ucs.x, Vec3::UnitX()));
    CHECK(near(ucs.y, Vec3::UnitZ()));
    CHECK(near(ucs.z(), -Vec3::UnitY()));

    // The point on the -Y side flips the Y axis, not the handedness.
    const Ucs below = checked(ucsFrom3Points(o, o + Vec3::UnitX(), o - Vec3(0.0, 0.0, 1.0), kTol));
    CHECK(proper(below));
    CHECK(near(below.y, -Vec3::UnitZ()));

    CHECK_FALSE(ucsFrom3Points(o, o, o + Vec3::UnitY(), kTol));
    CHECK_FALSE(ucsFrom3Points(o, o + Vec3::UnitX(), o, kTol));
    CHECK_FALSE(ucsFrom3Points(o, o + Vec3::UnitX(), o + Vec3(-3.0, 0.0, 0.0), kTol));
}

TEST_CASE("ZAxis takes the axes of the arbitrary axis algorithm", "[ucs]")
{
    const Vec3 o(0.0, 0.0, 5.0);
    const Ucs up = checked(ucsFromZAxis(o, o + Vec3(0.0, 0.0, 2.0), kTol));
    CHECK(proper(up));
    CHECK(near(up.x, Vec3::UnitX()));
    CHECK(near(up.y, Vec3::UnitY()));

    const Ucs side = checked(ucsFromZAxis(o, o + Vec3(1.0, 1.0, 0.0), kTol));
    CHECK(proper(side));
    CHECK(near(side.z(), Vec3(1.0, 1.0, 0.0).normalized()));
    CHECK_FALSE(ucsFromZAxis(o, o, kTol));
}

TEST_CASE("View keeps the origin and takes the screen axes", "[ucs]")
{
    const Ucs current{.origin = Vec3(4.0, 5.0, 6.0)};
    const ViewOrientation view{
        .right = Vec3(0.0, 1.0, 0.0), .up = Vec3(0.0, 0.0, 1.0), .toward = Vec3(1.0, 0.0, 0.0)};
    const Ucs ucs = ucsFromView(current, view);
    CHECK(proper(ucs));
    CHECK(ucs.origin == current.origin);
    CHECK(near(ucs.z(), Vec3::UnitX()));
}

TEST_CASE("X, Y and Z turn the UCS about its own axes", "[ucs]")
{
    const Ucs world;
    const Ucs aboutZ = ucsRotated(world, 2, 90.0);
    CHECK(proper(aboutZ));
    CHECK(near(aboutZ.x, Vec3::UnitY()));
    CHECK(near(aboutZ.y, -Vec3::UnitX()));

    const Ucs aboutX = ucsRotated(world, 0, 90.0);
    CHECK(near(aboutX.y, Vec3::UnitZ()));
    CHECK(near(aboutX.z(), -Vec3::UnitY()));

    // About its own Y: the X of the UCS turned 90 degrees about Z, turned
    // about it.
    const Ucs both = ucsRotated(aboutZ, 1, 90.0);
    CHECK(proper(both));
    CHECK(near(both.y, aboutZ.y));
    CHECK(near(both.x, -Vec3::UnitZ()));

    const Ucs far = tilted(Vec3(1e6, 1e6, 1e6));
    const Ucs turned = ucsRotated(far, 0, 37.0);
    CHECK(proper(turned));
    CHECK(turned.origin == far.origin);
    CHECK(near(turned.x, far.x));
}

TEST_CASE("The current UCS is not an edit", "[ucs]")
{
    Drawing drawing;
    CHECK(drawing.currentUcs() == Ucs{});
    const auto revision = drawing.revision();
    drawing.setCurrentUcs(tilted(Vec3(1.0, 2.0, 3.0)));
    CHECK(drawing.currentUcs() == tilted(Vec3(1.0, 2.0, 3.0)));
    CHECK(drawing.revision() == revision);
    CHECK_FALSE(drawing.keepRegionSources());
    drawing.setKeepRegionSources(true);
    CHECK(drawing.keepRegionSources());
    CHECK(drawing.revision() == revision);
}

TEST_CASE("Named UCS are saved, replaced, renamed and deleted with undo", "[ucs]")
{
    Drawing drawing;
    const Ucs a = tilted(Vec3(1.0, 0.0, 0.0));
    const Ucs b = tilted(Vec3(0.0, 2.0, 0.0));

    const DrawingEdit save = saveUcs(drawing, "  Face A ", a).value();
    drawing.apply(save);
    REQUIRE(drawing.namedUcs().size() == 1);
    const NamedUcs first = drawing.namedUcs()[0];
    CHECK(first.name == "Face A");
    CHECK(first.ucs == a);
    CHECK(drawing.findUcs("face a") == drawing.findUcs(first.id));

    // Save under a taken name replaces it under the same id.
    const auto replace = saveUcs(drawing, "FACE A", b);
    REQUIRE(replace.has_value());
    drawing.apply(*replace);
    REQUIRE(drawing.namedUcs().size() == 1);
    CHECK(drawing.namedUcs()[0].id == first.id);
    CHECK(drawing.namedUcs()[0].ucs == b);
    drawing.revert(*replace);
    CHECK(drawing.namedUcs()[0].ucs == a);

    const auto second = saveUcs(drawing, "Face B", b);
    REQUIRE(second.has_value());
    drawing.apply(*second);
    REQUIRE(drawing.namedUcs().size() == 2);
    const UcsId secondId = drawing.namedUcs()[1].id;
    CHECK(secondId != first.id);

    const auto rename = renameUcs(drawing, secondId, "Roof");
    REQUIRE(rename.has_value());
    drawing.apply(*rename);
    CHECK(drawing.findUcs(secondId)->name == "Roof");
    const auto same = renameUcs(drawing, secondId, "Roof");
    REQUIRE(same.has_value());
    CHECK(same->empty());

    const auto remove = deleteUcs(drawing, first.id);
    REQUIRE(remove.has_value());
    drawing.apply(*remove);
    CHECK(drawing.findUcs(first.id) == nullptr);
    drawing.revert(*remove);
    CHECK(drawing.findUcs(first.id) != nullptr);
    drawing.revert(*rename);
    CHECK(drawing.findUcs(secondId)->name == "Face B");
    drawing.revert(*second);
    drawing.revert(save);
    CHECK(drawing.namedUcs().empty());

    // Ids are never reused, also after undoing.
    const auto again = saveUcs(drawing, "Again", a);
    REQUIRE(again.has_value());
    CHECK(again->ucsAdded[0].id != first.id);
    CHECK(again->ucsAdded[0].id != secondId);
}

TEST_CASE("The names of the named UCS are checked", "[ucs]")
{
    Drawing drawing;
    const Ucs a = tilted(Vec3::Zero());
    CHECK(saveUcs(drawing, "   ", a).error() == UcsRefusal::EmptyName);
    CHECK(saveUcs(drawing, "world", a).error() == UcsRefusal::Reserved);
    for (const char* bad : {"a<b", "a>b", "a/b", "a\\b", "a\"b", "a:b", "a;b", "a?b", "a*b", "a|b",
                            "a,b", "a=b", "a`b"}) {
        CHECK(saveUcs(drawing, bad, a).error() == UcsRefusal::BadName);
    }
    CHECK(saveUcs(drawing,
                  std::string("a\x01"
                              "b"),
                  a)
              .error() == UcsRefusal::BadName);

    drawing.apply(saveUcs(drawing, "One", a).value());
    drawing.apply(saveUcs(drawing, "Two", a).value());
    const UcsId two = drawing.findUcs("Two")->id;
    CHECK(renameUcs(drawing, two, "ONE").error() == UcsRefusal::NameTaken);
    CHECK(renameUcs(drawing, two, "World").error() == UcsRefusal::Reserved);
    CHECK(renameUcs(drawing, UcsId{99}, "X").error() == UcsRefusal::UnknownUcs);
    CHECK(deleteUcs(drawing, UcsId{99}).error() == UcsRefusal::UnknownUcs);
}

TEST_CASE("Edits fold the named UCS", "[ucs]")
{
    Drawing drawing;
    DrawingEdit edit = saveUcs(drawing, "Temp", Ucs{}).value();
    DrawingEdit undo;
    undo.ucsRemoved = edit.ucsAdded;
    edit.append(undo);
    CHECK(edit.empty());
}

TEST_CASE("Restore brings the UCS back, and the older restores give the World", "[ucs]")
{
    Drawing drawing;
    UcsTable table;
    table.current = tilted(Vec3(3.0, 0.0, 0.0));
    table.named = {NamedUcs{.id = UcsId{7}, .name = "B", .ucs = Ucs{}},
                   NamedUcs{.id = UcsId{2}, .name = "A", .ucs = table.current}};
    table.lastId = 9;
    drawing.restore({}, {fem::geom::Layer{}}, fem::geom::LayerId{}, {fem::geom::DimStyle{}},
                    fem::geom::DimStyleId{}, 0, table, true);
    CHECK(drawing.currentUcs() == table.current);
    REQUIRE(drawing.namedUcs().size() == 2);
    CHECK(drawing.namedUcs()[0].id == UcsId{2});
    CHECK(drawing.lastUcsId() == 9);
    CHECK(drawing.keepRegionSources());
    CHECK(drawing.nextUcsId() == UcsId{10});

    drawing.restore({}, 0);
    CHECK(drawing.currentUcs() == Ucs{});
    CHECK(drawing.namedUcs().empty());
    CHECK_FALSE(drawing.keepRegionSources());
}

TEST_CASE("The work plane follows the UCS, or the standard view in the World", "[ucs]")
{
    const Ucs ucs = tilted(Vec3(5.0, 6.0, 7.0));
    const auto inUcs = workPlaneOf(ucs, ViewOrientation{.standard = StandardPlane::Front}, kTol);
    CHECK(inUcs.origin == ucs.origin);
    CHECK(near(inUcs.axes.x, ucs.x));
    CHECK(near(inUcs.axes.y, ucs.y));
    CHECK(near(inUcs.axes.z, ucs.z()));

    const auto plain = workPlaneOf(Ucs{}, ViewOrientation{}, kTol);
    CHECK(plain.origin == Vec3::Zero());
    CHECK(plain.axes.z == Vec3::UnitZ());
    CHECK(plain.axes.x == Vec3::UnitX());

    for (const StandardPlane view :
         {StandardPlane::Top, StandardPlane::Bottom, StandardPlane::Front, StandardPlane::Back,
          StandardPlane::Left, StandardPlane::Right}) {
        const auto plane = workPlaneOf(Ucs{}, ViewOrientation{.standard = view}, kTol);
        const auto [normal, x] = fem::geom::dimensionPlane(view);
        CHECK(plane.origin == Vec3::Zero());
        CHECK(plane.axes.z == normal);
        CHECK(plane.axes.x == x);
        CHECK(near(plane.axes.y, normal.cross(x)));
        CHECK(near(plane.axes.x.cross(plane.axes.y), plane.axes.z));
    }
    const auto front = workPlaneOf(Ucs{}, ViewOrientation{.standard = StandardPlane::Front}, kTol);
    CHECK(near(front.axes.y, Vec3::UnitZ()));
}

// Feature 019, T08 (design §5.3; REQ-019-02, 03): UCS Object.
namespace {

fem::geom::Entity entityOf(fem::geom::EntityShape shape)
{
    return {.id = fem::geom::EntityId{1}, .shape = std::move(shape)};
}

std::optional<Ucs> objectUcs(fem::geom::EntityShape shape, const Ucs& current = Ucs{})
{
    return fem::geom::ucsFromObject(current, entityOf(std::move(shape)), kTol);
}

} // namespace

TEST_CASE("Object takes the plane of a circle, an arc and an ellipse", "[ucs]")
{
    const Vec3 normal = Vec3(1.0, 0.0, 1.0).normalized();
    const fem::geom::PlaneFrame frame = fem::geom::planeFrame(normal);
    const Vec3 c(1.0, 2.0, 3.0);

    const Ucs circle =
        checked(objectUcs(fem::geom::CircleEntity{.center = c, .radius = 2.0, .normal = normal}));
    CHECK(proper(circle));
    CHECK(circle.origin == c);
    CHECK(near(circle.z(), normal));
    CHECK(near(circle.x, frame.x));

    const double start = 0.7;
    const Ucs arc = checked(objectUcs(fem::geom::ArcEntity{
        .center = c, .radius = 2.0, .normal = normal, .startAngle = start, .endAngle = 2.0}));
    CHECK(near(arc.x, std::cos(start) * frame.x + std::sin(start) * frame.y));
    CHECK(near(arc.z(), normal));

    const Ucs ellipse = checked(objectUcs(fem::geom::EllipseEntity{
        .center = c, .majorAxis = 3.0 * frame.y, .ratio = 0.5, .normal = normal}));
    CHECK(near(ellipse.x, frame.y));
    CHECK(near(ellipse.z(), normal));
}

TEST_CASE("Object takes a line, a polyline, a spline and a dimension", "[ucs]")
{
    // A line: X along it, Z that of the current UCS, square to it.
    const Ucs line = checked(objectUcs(fem::geom::LineEntity{
        .start = Vec3(1.0, 1.0, 0.0), .end = Vec3(1.0, 1.0, 0.0) + Vec3(3.0, 0.0, 4.0)}));
    CHECK(proper(line));
    CHECK(line.origin == Vec3(1.0, 1.0, 0.0));
    CHECK(near(line.x, Vec3(0.6, 0.0, 0.8)));
    CHECK(line.z().dot(Vec3::UnitZ()) > 0.0);
    CHECK(std::abs(line.z().dot(line.x)) < 1e-14);
    // Along the Z of the current UCS: refused.
    CHECK_FALSE(
        objectUcs(fem::geom::LineEntity{.start = Vec3::Zero(), .end = Vec3(0.0, 0.0, 5.0)}));

    // A planar polyline in the plane x = 2: the side of the current Z, or
    // else whichever.
    const fem::geom::PolylineEntity square{
        .vertices = {Vec3(2, 0, 0), Vec3(2, 1, 0), Vec3(2, 1, 1), Vec3(2, 0, 1)}, .closed = true};
    const Ucs poly = checked(objectUcs(square));
    CHECK(proper(poly));
    CHECK(poly.origin == Vec3(2, 0, 0));
    CHECK(near(poly.x, Vec3::UnitY()));
    CHECK(std::abs(std::abs(poly.z().x()) - 1.0) < 1e-14);
    // Not planar: refused.
    fem::geom::PolylineEntity twisted = square;
    twisted.vertices[3] = Vec3(2.5, 0, 1);
    CHECK_FALSE(objectUcs(twisted));
    // With arcs: their normal.
    const fem::geom::PolylineEntity bulged{.vertices = {Vec3::Zero(), Vec3(2, 0, 0)},
                                           .closed = false,
                                           .bulges = {1.0},
                                           .normal = -Vec3::UnitY()};
    const Ucs arcs = checked(objectUcs(bulged));
    CHECK(near(arcs.z(), -Vec3::UnitY()));
    CHECK(near(arcs.x, Vec3::UnitX()));

    // A spline by its control points.
    fem::geom::SplineEntity spline;
    spline.degree = 2;
    spline.controlPoints = {Vec3(0, 0, 1), Vec3(1, 0, 1), Vec3(1, 1, 1)};
    const Ucs fromSpline = checked(objectUcs(spline));
    CHECK(near(fromSpline.z(), Vec3::UnitZ()));
    CHECK(fromSpline.origin == Vec3(0, 0, 1));
    spline.controlPoints.emplace_back(0, 1, 3);
    CHECK_FALSE(objectUcs(spline));

    // A dimension: its plane.
    fem::geom::DimensionEntity dimension;
    dimension.normal = -Vec3::UnitY();
    dimension.xAxis = Vec3::UnitX();
    dimension.origins = {Vec3(4, 0, 0), Vec3(8, 0, 0)};
    const Ucs fromDimension = checked(objectUcs(dimension));
    CHECK(fromDimension.origin == Vec3(4, 0, 0));
    CHECK(near(fromDimension.z(), -Vec3::UnitY()));
    CHECK(near(fromDimension.x, Vec3::UnitX()));

    // A point has no plane.
    CHECK_FALSE(objectUcs(fem::geom::PointEntity{.position = Vec3::Zero()}));
}
