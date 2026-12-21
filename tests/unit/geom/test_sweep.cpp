// Feature 026: the sweeps of solids and regions (REQ-026-01 to 03, 05).

#include "detail/solid_shape.hpp"

#include <fem/geom/cad_exchange.hpp>
#include <fem/geom/curve.hpp>
#include <fem/geom/drawing.hpp>
#include <fem/geom/region.hpp>
#include <fem/geom/solid.hpp>
#include <fem/geom/solid_record.hpp>
#include <fem/geom/sweep.hpp>
#include <fem/geom/ucs.hpp>

#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakePolygon.hxx>
#include <BRepBuilderAPI_MakeSolid.hxx>
#include <BRepBuilderAPI_MakeVertex.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <BRepBuilderAPI_NurbsConvert.hxx>
#include <BRepBuilderAPI_Sewing.hxx>
#include <BRepExtrema_DistShapeShape.hxx>
#include <BRepPrimAPI_MakePrism.hxx>
#include <Geom_BezierCurve.hxx>
#include <NCollection_Array1.hxx>
#include <ShapeUpgrade_ShapeDivideAngle.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <tbb/parallel_for.h>

#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <filesystem>
#include <numbers>
#include <random>
#include <span>
#include <string>
#include <utility>
#include <variant>
#include <vector>

// NOLINTBEGIN(bugprone-unchecked-optional-access): REQUIRE checks them.

namespace {

using Catch::Approx;
using namespace fem::geom;

constexpr double kPi = std::numbers::pi;
constexpr double kTol = 1e-6;

const WorkPlane kWorld{};

SolidEntity block(const Vec3& corner, const Vec3& size)
{
    return makeBox(kWorld, corner, size, kTol).value();
}

SolidEntity rod(const Vec3& base, const Vec3& top, double radius)
{
    return makeCylinder(base, top, radius, Vec3::UnitX(), kTol).value();
}

SolidEntity cut(const SolidEntity& from, const SolidEntity& tool)
{
    const auto parts =
        solidBoolean(RegionBoolean::Subtract, std::span(&from, 1), std::span(&tool, 1), kTol);
    REQUIRE(parts);
    REQUIRE(parts->size() == 1);
    return parts->front();
}

SolidEntity united(const SolidEntity& a, const SolidEntity& b)
{
    const auto parts = solidBoolean(RegionBoolean::Union, std::span(&a, 1), std::span(&b, 1), kTol);
    REQUIRE(parts);
    REQUIRE(parts->size() == 1);
    return parts->front();
}

RegionLoop polygon(const std::vector<Vec3>& points)
{
    RegionLoop loop;
    for (std::size_t i = 0; i < points.size(); ++i) {
        loop.push_back(
            {.shape = LineEntity{.start = points[i], .end = points[(i + 1) % points.size()]}});
    }
    return loop;
}

RegionLoop circle(const Vec3& center, double radius, const Vec3& normal, bool reversed)
{
    return {{.shape = CircleEntity{.center = center, .radius = radius, .normal = normal},
             .reversed = reversed}};
}

// The faces of the edges that show whose curve `keep` accepts.
template <typename Keep>
std::vector<int> edgesWhere(const SolidEntity& solid, const Keep& keep)
{
    std::vector<int> out;
    const auto edges = solidEdges(solid);
    for (std::size_t i = 0; i < edges.size(); ++i) {
        if (const auto* line = std::get_if<LineEntity>(&edges[i]); line != nullptr && keep(*line)) {
            out.push_back(static_cast<int>(i));
        }
    }
    return out;
}

double areaOf(const RegionEntity& section)
{
    double area = 0.0;
    for (const RegionLoop& loop : section.loops) {
        area += signedLoopArea(loop, section.normal);
    }
    return area;
}

const std::vector<SweepShape>& sweepsOf(const SolidEntity& solid)
{
    const auto& sweeps = solidSweeps(solid);
    REQUIRE(sweeps);
    return *sweeps;
}

std::vector<SweepShape> ofKind(const SolidEntity& solid, SweepKind kind)
{
    std::vector<SweepShape> out = sweepsOf(solid);
    std::erase_if(out, [&](const SweepShape& s) { return s.kind != kind; });
    return out;
}

double toFace(const SolidEntity& solid, int face, const Vec3& p)
{
    int k = 0;
    for (TopExp_Explorer it(solid.shape->solid(), TopAbs_FACE); it.More(); it.Next(), ++k) {
        if (k == face) {
            const BRepExtrema_DistShapeShape distance(
                BRepBuilderAPI_MakeVertex(gp_Pnt(p.x(), p.y(), p.z())).Vertex(), it.Current());
            return distance.IsDone() ? distance.Value() : 1e30;
        }
    }
    return 1e30;
}

// What every sweep must keep: a clean section that faces the motion, each
// face of the solid in its place, and the points of the walls on them.
// `once`: no face is made by two edges.
void checkSweep(const SolidEntity& solid, const SweepShape& sweep, bool once = true)
{
    const double size = (solidBox(solid).max - solidBox(solid).min).norm();
    const double close = 2e-6 * size;
    const RegionEntity& section = sweep.section;
    REQUIRE_FALSE(section.loops.empty());
    CHECK(section.normal.norm() == Approx(1.0));
    REQUIRE(sweep.walls.size() == section.loops.size());

    std::vector<int> count(static_cast<std::size_t>(solidFaceCount(solid)), 0);
    if (sweep.fullTurn()) {
        CHECK(sweep.startFace == -1);
        CHECK(sweep.endFace == -1);
    } else {
        REQUIRE(sweep.startFace >= 0);
        REQUIRE(sweep.endFace >= 0);
        ++count.at(static_cast<std::size_t>(sweep.startFace));
        ++count.at(static_cast<std::size_t>(sweep.endFace));
    }
    if (sweep.kind == SweepKind::Extrusion) {
        CHECK(sweep.vector.dot(section.normal) > 0.0);
    } else {
        CHECK(sweep.axisDirection.norm() == Approx(1.0));
        CHECK(std::abs(sweep.axisDirection.dot(section.normal)) < 1e-9);
    }
    for (std::size_t l = 0; l < section.loops.size(); ++l) {
        const RegionLoop& loop = section.loops[l];
        CHECK((signedLoopArea(loop, section.normal) > 0.0) == (l == 0));
        REQUIRE(sweep.walls[l].size() == loop.size());
        for (std::size_t k = 0; k < loop.size(); ++k) {
            const RegionEdge& edge = loop[k];
            CHECK((edgeEnd(edge) - edgeStart(loop[(k + 1) % loop.size()])).norm() <= close);
            const auto curve = curveOf(Entity{.id = {}, .shape = edgeShape(edge)});
            const Interval domain = curve->domain();
            const Vec3 middle = curve->point((domain.t0 + domain.t1) / 2.0);
            const auto& parts = sweep.walls[l][k].parts;
            if (sweep.kind == SweepKind::Revolution) {
                const Vec3 offset = middle - sweep.axisPoint;
                const double out = sweep.axisDirection.cross(offset).norm();
                CHECK(parts.empty() == (out <= close));
                if (out > close) {
                    // The section leaves its plane along the normal.
                    CHECK(sweep.axisDirection.cross(offset).normalized().dot(section.normal) ==
                          Approx(1.0).epsilon(1e-6));
                }
            } else {
                CHECK_FALSE(parts.empty());
            }
            double from = 0.0;
            for (const SweepWall::Part& part : parts) {
                CHECK(part.from == from);
                CHECK(part.to > part.from);
                from = part.to;
                REQUIRE(part.face >= 0);
                ++count.at(static_cast<std::size_t>(part.face));
                CHECK(toFace(solid, part.face,
                             sweepPoint(sweep, middle, (part.from + part.to) / 2.0)) <= close);
            }
            CHECK((parts.empty() || from == 1.0));
            if (!sweep.fullTurn()) {
                CHECK(toFace(solid, sweep.startFace, middle) <= close);
                CHECK(toFace(solid, sweep.endFace, sweepPoint(sweep, middle, 1.0)) <= close);
            }
        }
    }
    for (const int c : count) {
        CHECK((once ? c == 1 : c >= 1));
    }
}

void checkAll(const SolidEntity& solid, bool once = true)
{
    for (const SweepShape& sweep : sweepsOf(solid)) {
        checkSweep(solid, sweep, once);
    }
}

// The solid written to STEP and read back.
SolidEntity throughStep(const SolidEntity& solid)
{
    namespace fs = std::filesystem;
    std::random_device random;
    const fs::path folder =
        fs::temp_directory_path() / ("femapp_sweep_" + std::to_string(random()));
    fs::create_directories(folder);
    const Entity entity{.id = EntityId{1}, .shape = solid};
    const std::array<const Entity*, 1> entities{&entity};
    REQUIRE(writeStep(Drawing{}, entities, folder / "part.step", 1e-3, CadProgress{}));
    const auto read = readStepIges(folder / "part.step", 1e-3, CadProgress{});
    fs::remove_all(folder);
    REQUIRE(read);
    REQUIRE(read->entities.size() == 1);
    return std::get<SolidEntity>(read->entities.front().shape);
}

// The same solid with every surface and curve a B-spline.
SolidEntity asNurbs(const SolidEntity& solid)
{
    return detail::solidOf(BRepBuilderAPI_NurbsConvert(solid.shape->solid(), true).Shape()).value();
}

// The same curve in the same sense, leaving out how it is walked.
bool sameCurve(const RegionEdge& a, const RegionEdge& b)
{
    return a.shape.index() == b.shape.index() &&
           edgeStart({.shape = a.shape}) == edgeStart({.shape = b.shape}) &&
           edgeEnd({.shape = a.shape}) == edgeEnd({.shape = b.shape});
}

RegionEntity withSweep(RegionEntity region, const RegionSweep& sweep)
{
    region.mesh.sweep = sweep;
    return region;
}

} // namespace

TEST_CASE("a box has three extrusions, by growing height", "[sweep]")
{
    const SolidEntity solid = block({1.0, 2.0, 3.0}, {4.0, 2.0, 3.0});
    const auto& sweeps = sweepsOf(solid);
    REQUIRE(sweeps.size() == 3);
    CHECK((sweeps[0].vector - Vec3(0.0, 2.0, 0.0)).norm() < 1e-12);
    CHECK((sweeps[1].vector - Vec3(0.0, 0.0, 3.0)).norm() < 1e-12);
    CHECK((sweeps[2].vector - Vec3(4.0, 0.0, 0.0)).norm() < 1e-12);
    CHECK(areaOf(sweeps[0].section) == Approx(12.0));
    CHECK(areaOf(sweeps[1].section) == Approx(8.0));
    CHECK(areaOf(sweeps[2].section) == Approx(6.0));
    CHECK(sweeps[1].height() == Approx(3.0));
    CHECK(sweeps[1].maxRadius() == 0.0);
    CHECK(sweeps[0].section.loops.front().size() == 4);
    checkAll(solid);
    // Cached: the same object.
    CHECK(&solidSweeps(solid) == &solidSweeps(solid));

    // A cube: along z first, then y, then x.
    const auto cube = sweepsOf(block(Vec3::Zero(), Vec3::Ones()));
    REQUIRE(cube.size() == 3);
    CHECK(cube[0].vector.z() == Approx(1.0));
    CHECK(cube[1].vector.y() == Approx(1.0));
    CHECK(cube[2].vector.x() == Approx(1.0));
}

TEST_CASE("a cylinder is an extrusion and a revolution", "[sweep]")
{
    const SolidEntity solid = rod({1.0, 1.0, 0.0}, {1.0, 1.0, 5.0}, 2.0);
    const auto& sweeps = sweepsOf(solid);
    REQUIRE(sweeps.size() == 2);
    CHECK(sweeps[0].kind == SweepKind::Extrusion);
    CHECK((sweeps[0].vector - Vec3(0.0, 0.0, 5.0)).norm() < 1e-9);
    REQUIRE(sweeps[0].section.loops.size() == 1);
    REQUIRE(sweeps[0].section.loops[0].size() == 1);
    CHECK(std::holds_alternative<CircleEntity>(sweeps[0].section.loops[0][0].shape));
    CHECK(areaOf(sweeps[0].section) == Approx(4.0 * kPi));

    const SweepShape& turn = sweeps[1];
    CHECK(turn.kind == SweepKind::Revolution);
    CHECK(turn.fullTurn());
    CHECK(turn.angle == Approx(2.0 * kPi));
    CHECK(turn.maxRadius() == Approx(2.0));
    CHECK(turn.height() == Approx(4.0 * kPi));
    CHECK(turn.section.loops.at(0).size() == 4); // two disks, the wall, the axis
    CHECK(areaOf(turn.section) == Approx(10.0));
    checkAll(solid);
}

TEST_CASE("a tube, and a ring of four faces", "[sweep]")
{
    const SolidEntity solid = cut(rod({0.0, 0.0, 0.0}, {0.0, 0.0, 4.0}, 3.0),
                                  rod({0.0, 0.0, -1.0}, {0.0, 0.0, 5.0}, 2.0));
    const auto& sweeps = sweepsOf(solid);
    REQUIRE(sweeps.size() == 2);
    CHECK(sweeps[0].section.loops.size() == 2); // the hole
    CHECK(areaOf(sweeps[0].section) == Approx(5.0 * kPi));
    CHECK(sweeps[1].section.loops.size() == 1);
    CHECK(sweeps[1].section.loops[0].size() == 4);
    CHECK(areaOf(sweeps[1].section) == Approx(4.0));
    CHECK(sweeps[1].maxRadius() == Approx(3.0));
    checkAll(solid);
}

TEST_CASE("an oblique extrusion keeps its vector", "[sweep]")
{
    // A disk and an arc profile, moved off their normals.
    const RegionEntity disk{.loops = {circle({1.0, 0.0, 0.0}, 1.0, Vec3::UnitZ(), false)}};
    const Vec3 vector(1.0, 0.5, 3.0);
    const SolidEntity solid = extrude(disk, vector, kTol).value();
    const auto& sweeps = sweepsOf(solid);
    REQUIRE(sweeps.size() == 1);
    CHECK((sweeps[0].vector - vector).norm() < 1e-9);
    CHECK(sweeps[0].height() == Approx(vector.norm()));
    CHECK(solidSummary(solid).volume == Approx(3.0 * kPi));
    checkAll(solid);

    // A parallelepiped: the three pairs of faces, each along its edges.
    const RegionEntity square{
        .loops = {polygon({{0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, {1.0, 1.0, 0.0}, {0.0, 1.0, 0.0}})}};
    const SolidEntity slanted = extrude(square, vector, kTol).value();
    REQUIRE(sweepsOf(slanted).size() == 3);
    CHECK((sweepsOf(slanted)[2].vector - vector).norm() < 1e-12);
    checkAll(slanted);
}

TEST_CASE("a plate with holes sweeps through its thickness only", "[sweep]")
{
    SolidEntity solid = block(Vec3::Zero(), {10.0, 6.0, 1.0});
    solid = cut(solid, rod({2.0, 3.0, -1.0}, {2.0, 3.0, 2.0}, 1.0));
    solid = cut(solid, rod({5.0, 3.0, -1.0}, {5.0, 3.0, 2.0}, 0.5));
    solid = cut(solid, block({7.0, 2.0, -1.0}, {1.0, 2.0, 3.0}));
    const auto& sweeps = sweepsOf(solid);
    REQUIRE(sweeps.size() == 1);
    CHECK((sweeps[0].vector - Vec3::UnitZ()).norm() < 1e-9);
    CHECK(sweeps[0].section.loops.size() == 4);
    CHECK(areaOf(sweeps[0].section) == Approx(60.0 - 1.25 * kPi - 2.0));
    checkAll(solid);
}

TEST_CASE("a wedge and an L profile sweep along their width", "[sweep]")
{
    const SolidEntity wedge = makeWedge(kWorld, Vec3::Zero(), {4.0, 2.0, 3.0}, kTol).value();
    REQUIRE(sweepsOf(wedge).size() == 1);
    CHECK((sweepsOf(wedge)[0].vector - Vec3(0.0, 2.0, 0.0)).norm() < 1e-12);
    CHECK(areaOf(sweepsOf(wedge)[0].section) == Approx(6.0));
    checkAll(wedge);

    const SolidEntity angle =
        united(block(Vec3::Zero(), {4.0, 1.0, 2.0}), block(Vec3::Zero(), {1.0, 3.0, 2.0}));
    REQUIRE(sweepsOf(angle).size() == 1);
    CHECK((sweepsOf(angle)[0].vector - Vec3(0.0, 0.0, 2.0)).norm() < 1e-12);
    CHECK(sweepsOf(angle)[0].section.loops[0].size() == 6);
    CHECK(areaOf(sweepsOf(angle)[0].section) == Approx(6.0));
    checkAll(angle);
}

TEST_CASE("partial and whole revolutions of a profile", "[sweep]")
{
    // A rectangle 2..3 x 0..4 of the xz plane about z, and one that touches
    // the axis.
    const RegionEntity off{
        .normal = -Vec3::UnitY(),
        .loops = {polygon({{2.0, 0.0, 0.0}, {3.0, 0.0, 0.0}, {3.0, 0.0, 4.0}, {2.0, 0.0, 4.0}})}};
    const RegionEntity touching{
        .normal = -Vec3::UnitY(),
        .loops = {polygon({{0.0, 0.0, 0.0}, {3.0, 0.0, 0.0}, {2.0, 0.0, 4.0}, {0.0, 0.0, 4.0}})}};
    for (const double degrees : {30.0, 90.0, 180.0, 270.0, 350.0}) {
        const double angle = degrees * kPi / 180.0;
        const SolidEntity sector = revolve(off, Vec3::Zero(), Vec3::UnitZ(), angle, kTol).value();
        const auto turns = ofKind(sector, SweepKind::Revolution);
        REQUIRE(turns.size() == 1);
        CHECK(turns[0].angle == Approx(angle).epsilon(1e-12));
        CHECK_FALSE(turns[0].fullTurn());
        CHECK((turns[0].axisDirection - Vec3::UnitZ()).norm() < 1e-12);
        CHECK(turns[0].axisPoint.head<2>().norm() < 1e-9);
        CHECK(areaOf(turns[0].section) == Approx(4.0));
        CHECK(turns[0].maxRadius() == Approx(3.0));
        CHECK(turns[0].height() == Approx(3.0 * angle));
        // Its two flat faces across z also give an extrusion.
        CHECK(ofKind(sector, SweepKind::Extrusion).size() == 1);
        checkAll(sector);
    }
    const SolidEntity slice = revolve(touching, Vec3::Zero(), Vec3::UnitZ(), 1.0, kTol).value();
    REQUIRE(sweepsOf(slice).size() == 1);
    CHECK(sweepsOf(slice)[0].angle == Approx(1.0));
    CHECK(areaOf(sweepsOf(slice)[0].section) == Approx(10.0));
    checkAll(slice);

    const SolidEntity whole =
        revolve(touching, Vec3::Zero(), Vec3::UnitZ(), 2.0 * kPi, kTol).value();
    REQUIRE(sweepsOf(whole).size() == 1);
    CHECK(sweepsOf(whole)[0].fullTurn());
    CHECK(areaOf(sweepsOf(whole)[0].section) == Approx(10.0));
    checkAll(whole);
}

TEST_CASE("a sphere, a cone, a frustum, a torus and a ring turn", "[sweep]")
{
    const SolidEntity ball = makeSphere(kWorld, {1.0, 2.0, 3.0}, 2.0, kTol).value();
    REQUIRE(sweepsOf(ball).size() == 1);
    CHECK(areaOf(sweepsOf(ball)[0].section) == Approx(2.0 * kPi));
    CHECK(sweepsOf(ball)[0].section.loops[0].size() == 2);
    CHECK(sweepsOf(ball)[0].maxRadius() == Approx(2.0));
    checkAll(ball);

    const SolidEntity cone =
        makeCone(Vec3::Zero(), {0.0, 3.0, 0.0}, 2.0, 0.0, Vec3::UnitX(), kTol).value();
    REQUIRE(sweepsOf(cone).size() == 1);
    CHECK(areaOf(sweepsOf(cone)[0].section) == Approx(3.0));
    CHECK(sweepsOf(cone)[0].section.loops[0].size() == 3);
    checkAll(cone);

    const SolidEntity frustum =
        makeCone(Vec3::Zero(), {0.0, 0.0, 3.0}, 2.0, 1.0, Vec3::UnitX(), kTol).value();
    REQUIRE(sweepsOf(frustum).size() == 1);
    CHECK(sweepsOf(frustum)[0].kind == SweepKind::Revolution);
    CHECK(areaOf(sweepsOf(frustum)[0].section) == Approx(4.5));
    checkAll(frustum);

    const SolidEntity torus = makeTorus(kWorld, {5.0, 0.0, 0.0}, 4.0, 1.0, kTol).value();
    REQUIRE(sweepsOf(torus).size() == 1);
    CHECK(areaOf(sweepsOf(torus)[0].section) == Approx(kPi));
    CHECK(sweepsOf(torus)[0].maxRadius() == Approx(5.0));
    CHECK(std::holds_alternative<CircleEntity>(sweepsOf(torus)[0].section.loops[0][0].shape));
    checkAll(torus);

    // A ring of an oval profile with a hole in it, off the axis.
    const RegionEntity oval{.normal = -Vec3::UnitY(),
                            .loops = {{{.shape = EllipseEntity{.center = {5.0, 0.0, 0.0},
                                                               .majorAxis = {2.0, 0.0, 0.0},
                                                               .ratio = 0.5,
                                                               .normal = -Vec3::UnitY()}}},
                                      circle({5.0, 0.0, 0.0}, 0.5, -Vec3::UnitY(), true)}};
    const SolidEntity ring = revolve(oval, Vec3::Zero(), Vec3::UnitZ(), 2.0 * kPi, kTol).value();
    REQUIRE(sweepsOf(ring).size() == 1);
    CHECK(sweepsOf(ring)[0].section.loops.size() == 2);
    CHECK(areaOf(sweepsOf(ring)[0].section) == Approx(2.0 * kPi - 0.25 * kPi));
    CHECK(sweepsOf(ring)[0].maxRadius() == Approx(7.0));
    checkAll(ring);
}

TEST_CASE("pieces of a sphere turn about their own axis", "[sweep]")
{
    const SolidEntity ball = makeSphere(kWorld, Vec3::Zero(), 2.0, kTol).value();
    // Halves across x and z: not only the poles of the sphere.
    for (const Vec3& across : {Vec3(1.0, 0.0, 0.0), Vec3(0.0, 0.0, 1.0), Vec3(1.0, 2.0, -1.0)}) {
        const auto half = slice(ball, Vec3::Zero(), across, SliceKeep::Positive, kTol);
        REQUIRE(half);
        REQUIRE(half->has_value());
        const SolidEntity& solid = half->value().front();
        const auto& sweeps = sweepsOf(solid);
        REQUIRE(sweeps.size() == 1);
        CHECK(sweeps[0].fullTurn());
        CHECK(sweeps[0].axisDirection.cross(across.normalized()).norm() < 1e-9);
        CHECK(areaOf(sweeps[0].section) == Approx(kPi)); // a quarter of a disk of radius 2
        checkAll(solid);
    }
    // A zone between two planes.
    const auto low = slice(ball, {0.0, 0.5, 0.0}, Vec3::UnitY(), SliceKeep::Negative, kTol);
    const auto zone =
        slice(low->value().front(), {0.0, -1.0, 0.0}, Vec3::UnitY(), SliceKeep::Positive, kTol);
    REQUIRE(sweepsOf(zone->value().front()).size() == 1);
    CHECK(sweepsOf(zone->value().front())[0].section.loops[0].size() == 4);
    checkAll(zone->value().front());
    // An eighth of the ball: about each of its three edges.
    const auto quarter = slice(ball, Vec3::Zero(), Vec3::UnitX(), SliceKeep::Positive, kTol);
    const auto wedge =
        slice(quarter->value().front(), Vec3::Zero(), Vec3::UnitY(), SliceKeep::Positive, kTol);
    REQUIRE(sweepsOf(wedge->value().front()).size() == 1);
    CHECK(sweepsOf(wedge->value().front())[0].angle == Approx(kPi / 2.0));
    checkAll(wedge->value().front());
    const auto eighth =
        slice(wedge->value().front(), Vec3::Zero(), Vec3::UnitZ(), SliceKeep::Positive, kTol);
    CHECK(sweepsOf(eighth->value().front()).size() == 3);
    checkAll(eighth->value().front());
}

TEST_CASE("solids from a STEP file are recognized", "[sweep]")
{
    const std::vector<SolidEntity> solids{
        block({1.0, 2.0, 3.0}, {4.0, 2.0, 3.0}),
        rod({1.0, 1.0, 0.0}, {4.0, 1.0, 5.0}, 2.0),
        cut(block(Vec3::Zero(), {10.0, 6.0, 1.0}), rod({2.0, 3.0, -1.0}, {2.0, 3.0, 2.0}, 1.0)),
        makeSphere(kWorld, {1.0, 2.0, 3.0}, 2.0, kTol).value(),
        makeTorus(kWorld, {5.0, 0.0, 0.0}, 4.0, 1.0, kTol).value(),
        makeCone(Vec3::Zero(), {0.0, 3.0, 0.0}, 2.0, 1.0, Vec3::UnitX(), kTol).value()};
    for (const SolidEntity& solid : solids) {
        const SolidEntity read = throughStep(solid);
        const auto& before = sweepsOf(solid);
        const auto& after = sweepsOf(read);
        REQUIRE(after.size() == before.size());
        for (std::size_t i = 0; i < after.size(); ++i) {
            CHECK(after[i].kind == before[i].kind);
            CHECK((after[i].vector - before[i].vector).norm() < 1e-6);
            CHECK(after[i].angle == Approx(before[i].angle));
            CHECK(areaOf(after[i].section) == Approx(areaOf(before[i].section)));
        }
        checkAll(read);
    }
}

TEST_CASE("surfaces written as B-splines are recognized by their shape", "[sweep]")
{
    const SolidEntity plate = asNurbs(
        cut(block(Vec3::Zero(), {10.0, 6.0, 1.0}), rod({2.0, 3.0, -1.0}, {2.0, 3.0, 2.0}, 1.0)));
    REQUIRE(ofKind(plate, SweepKind::Extrusion).size() == 1);
    CHECK(areaOf(sweepsOf(plate)[0].section) == Approx(60.0 - kPi));
    checkAll(plate);

    const SolidEntity cylinder = asNurbs(rod(Vec3::Zero(), {0.0, 0.0, 5.0}, 2.0));
    REQUIRE(ofKind(cylinder, SweepKind::Extrusion).size() == 1);
    REQUIRE(ofKind(cylinder, SweepKind::Revolution).size() == 1);
    // The edges are of their own kinds again.
    CHECK(std::holds_alternative<CircleEntity>(sweepsOf(cylinder)[0].section.loops[0][0].shape));
    for (const RegionEdge& edge : sweepsOf(cylinder)[1].section.loops[0]) {
        CHECK(std::holds_alternative<LineEntity>(edge.shape));
    }
    checkAll(cylinder);
}

TEST_CASE("walls divided along the sweep give several parts", "[sweep]")
{
    // The halves of a cylinder of the same surface, sewn by a union that
    // keeps no seam between the materials: here made by a record of a split.
    const RegionEntity half{
        .loops = {{{.shape = ArcEntity{.radius = 2.0, .startAngle = 0.0, .endAngle = kPi}},
                   {.shape = ArcEntity{.radius = 2.0, .startAngle = kPi, .endAngle = 2.0 * kPi}}}}};
    const SolidEntity solid = extrude(half, {0.0, 0.0, 5.0}, kTol).value();
    CHECK(solidFaceCount(solid) == 4);
    const auto& sweeps = sweepsOf(solid);
    REQUIRE(sweeps.size() == 2);
    CHECK(sweeps[0].section.loops[0].size() == 2);
    const SweepShape& turn = sweeps[1];
    REQUIRE(turn.fullTurn());
    int divided = 0;
    for (const SweepWall& wall : turn.walls.at(0)) {
        if (wall.parts.size() == 2) {
            ++divided;
            CHECK(wall.parts[0].to == Approx(0.5));
            CHECK(wall.parts[0].face != wall.parts[1].face);
        }
    }
    CHECK(divided == 1);
    checkAll(solid);

    // A profile of two lines on end: turned, or moved, its walls are apart
    // across the sweep, and along x a block of it has them one after the
    // other.
    const RegionEntity bar{.loops = {polygon({{0.0, 0.0, 0.0},
                                              {1.0, 0.0, 0.0},
                                              {4.0, 0.0, 0.0},
                                              {4.0, 1.0, 0.0},
                                              {0.0, 1.0, 0.0}})}};
    const SolidEntity stepped = extrude(bar, {0.0, 0.0, 2.0}, kTol).value();
    REQUIRE(solidFaceCount(stepped) == 7);
    // y has two faces at y = 0, so only z and x are left.
    const auto& along = sweepsOf(stepped);
    REQUIRE(along.size() == 2);
    CHECK((along[0].vector - Vec3(0.0, 0.0, 2.0)).norm() < 1e-12);
    CHECK((along[1].vector - Vec3(4.0, 0.0, 0.0)).norm() < 1e-12);
    int split = 0;
    for (const SweepWall& wall : along[1].walls.at(0)) {
        if (wall.parts.size() == 2) {
            ++split;
            CHECK(wall.parts[0].to == Approx(0.25));
        }
    }
    CHECK(split == 1);
    checkAll(stepped);
}

TEST_CASE("solids whose faces a file divides along the turn", "[sweep]")
{
    const std::vector<SolidEntity> solids{
        rod({1.0, 0.0, 0.0}, {1.0, 0.0, 5.0}, 2.0),
        makeSphere(kWorld, {1.0, 2.0, 3.0}, 2.0, kTol).value(),
        makeTorus(kWorld, {5.0, 0.0, 0.0}, 4.0, 1.0, kTol).value(),
        makeCone(Vec3::Zero(), {0.0, 3.0, 0.0}, 2.0, 0.0, Vec3::UnitX(), kTol).value(),
        cut(rod({0.0, 0.0, 0.0}, {0.0, 0.0, 4.0}, 3.0),
            rod({0.0, 0.0, -1.0}, {0.0, 0.0, 5.0}, 2.0)),
    };
    for (const SolidEntity& solid : solids) {
        for (const double angle : {kPi, kPi / 2.0}) {
            ShapeUpgrade_ShapeDivideAngle divide(angle, solid.shape->solid());
            REQUIRE(divide.Perform());
            const SolidEntity divided = detail::solidOf(divide.Result()).value();
            REQUIRE(solidFaceCount(divided) > solidFaceCount(solid));
            const auto before = ofKind(solid, SweepKind::Revolution);
            const auto after = ofKind(divided, SweepKind::Revolution);
            REQUIRE(after.size() == 1);
            CHECK(after[0].fullTurn());
            CHECK(areaOf(after[0].section) == Approx(areaOf(before.at(0).section)));
            CHECK(sweepsOf(divided).size() == sweepsOf(solid).size());
            const auto parts = static_cast<std::size_t>(std::lround(2.0 * kPi / angle));
            std::size_t most = 0;
            for (const SweepWall& wall : after[0].walls.at(0)) {
                most = std::max(most, wall.parts.size());
            }
            CHECK(most == parts);
            checkAll(divided);
        }
    }
}

TEST_CASE("the section is cut where the walls change further on", "[sweep]")
{
    // The block 4 x 1 x 2 whose side y = 0 is one face below z = 1, and above
    // it two that meet at x = 1.
    const auto quad = [](const std::vector<Vec3>& points) {
        BRepBuilderAPI_MakePolygon wire;
        for (const Vec3& p : points) {
            wire.Add(gp_Pnt(p.x(), p.y(), p.z()));
        }
        wire.Close();
        return BRepBuilderAPI_MakeFace(wire.Wire(), true).Face();
    };
    BRepBuilderAPI_Sewing sewing(1e-6);
    sewing.Add(quad({{0, 0, 0}, {4, 0, 0}, {4, 1, 0}, {0, 1, 0}}));
    sewing.Add(quad({{0, 0, 2}, {1, 0, 2}, {4, 0, 2}, {4, 1, 2}, {0, 1, 2}}));
    sewing.Add(quad({{0, 1, 0}, {4, 1, 0}, {4, 1, 2}, {0, 1, 2}}));
    sewing.Add(quad({{0, 0, 0}, {0, 1, 0}, {0, 1, 2}, {0, 0, 2}, {0, 0, 1}}));
    sewing.Add(quad({{4, 0, 0}, {4, 1, 0}, {4, 1, 2}, {4, 0, 2}, {4, 0, 1}}));
    sewing.Add(quad({{0, 0, 0}, {4, 0, 0}, {4, 0, 1}, {1, 0, 1}, {0, 0, 1}}));
    sewing.Add(quad({{0, 0, 1}, {1, 0, 1}, {1, 0, 2}, {0, 0, 2}}));
    sewing.Add(quad({{1, 0, 1}, {4, 0, 1}, {4, 0, 2}, {1, 0, 2}}));
    sewing.Perform();
    REQUIRE(sewing.SewedShape().ShapeType() == TopAbs_SHELL);
    const SolidEntity solid =
        detail::solidOf(BRepBuilderAPI_MakeSolid(TopoDS::Shell(sewing.SewedShape())).Solid())
            .value();
    REQUIRE(solidFaceCount(solid) == 8);
    REQUIRE(solidSummary(solid).volume == Approx(8.0));
    // Not along y, whose end is in pieces.
    const auto& sweeps = sweepsOf(solid);
    REQUIRE(sweeps.size() == 2);
    // Along z the edge y = 0 of the start, one in the solid, is cut at x = 1.
    CHECK((sweeps[0].vector - Vec3(0.0, 0.0, 2.0)).norm() < 1e-12);
    CHECK(sweeps[0].section.loops.at(0).size() == 5);
    std::vector<double> lengths;
    for (std::size_t k = 0; k < sweeps[0].section.loops[0].size(); ++k) {
        const auto& parts = sweeps[0].walls[0][k].parts;
        if (parts.size() == 2) {
            CHECK(parts[0].to == Approx(0.5));
            const RegionEdge& edge = sweeps[0].section.loops[0][k];
            lengths.push_back((edgeEnd(edge) - edgeStart(edge)).norm());
        }
    }
    std::ranges::sort(lengths);
    REQUIRE(lengths.size() == 2);
    CHECK(lengths[0] == Approx(1.0));
    CHECK(lengths[1] == Approx(3.0));
    // The lower face is then the wall of two edges.
    checkSweep(solid, sweeps[0], false);
    // Along x the end x = 0 has its side in two, and the upper one changes
    // at a quarter of the way.
    CHECK((sweeps[1].vector - Vec3(4.0, 0.0, 0.0)).norm() < 1e-12);
    checkSweep(solid, sweeps[1]);
}

TEST_CASE("a fillet along the sweep is a wall; across it, no sweep that way", "[sweep]")
{
    const SolidEntity solid = block(Vec3::Zero(), {4.0, 3.0, 2.0});
    const auto edges = edgesWhere(solid, [](const LineEntity& l) {
        return (l.end - l.start).head<2>().norm() < 1e-9 && l.start.head<2>().norm() < 1e-9;
    });
    REQUIRE(edges.size() == 1);
    const SolidEntity one = filletEdges(solid, edges, 0.5).value();
    REQUIRE(sweepsOf(one).size() == 1); // no longer along x or y
    CHECK((sweepsOf(one)[0].vector - Vec3(0.0, 0.0, 2.0)).norm() < 1e-9);
    CHECK(areaOf(sweepsOf(one)[0].section) == Approx(12.0 - 0.25 * (1.0 - kPi / 4.0)));
    checkAll(one);

    // Three edges of a corner: every direction has one across it.
    const auto corner = edgesWhere(
        solid, [](const LineEntity& l) { return l.start.norm() < 1e-9 || l.end.norm() < 1e-9; });
    REQUIRE(corner.size() == 3);
    const SolidEntity all = filletEdges(solid, corner, 0.5).value();
    REQUIRE_FALSE(solidSweeps(all));
    CHECK(solidSweeps(all).error() == SweepRefusal::NotSweepable);
    CHECK(allowedSweeps(all).error() == SweepRefusal::NotSweepable);
}

TEST_CASE("a part with steps in two directions is refused", "[sweep]")
{
    const SolidEntity stepped =
        united(block(Vec3::Zero(), {4.0, 4.0, 1.0}), block({1.0, 1.0, 0.0}, {2.0, 2.0, 3.0}));
    REQUIRE_FALSE(solidSweeps(stepped));
    CHECK(solidSweeps(stepped).error() == SweepRefusal::NotSweepable);
    // A stepped shaft turns; with a square end it does not.
    const SolidEntity shaft =
        united(rod(Vec3::Zero(), {0.0, 0.0, 2.0}, 2.0), rod(Vec3::Zero(), {0.0, 0.0, 5.0}, 1.0));
    REQUIRE(sweepsOf(shaft).size() == 1);
    CHECK(areaOf(sweepsOf(shaft)[0].section) == Approx(7.0));
    CHECK(sweepsOf(shaft)[0].section.loops[0].size() == 6);
    checkAll(shaft);
    CHECK_FALSE(solidSweeps(united(shaft, block({-0.5, -0.5, 4.0}, {1.0, 1.0, 3.0}))));
    // A block with a ball inside: the cavity is of no motion.
    CHECK_FALSE(solidSweeps(cut(block(Vec3::Zero(), {4.0, 4.0, 4.0}),
                                makeSphere(kWorld, {2.0, 2.0, 2.0}, 1.0, kTol).value())));
    CHECK_FALSE(solidSweeps(SolidEntity{}));
}

TEST_CASE("a ball cavity in a ball and a spline profile turn", "[sweep]")
{
    const SolidEntity shell = cut(makeSphere(kWorld, Vec3::Zero(), 2.0, kTol).value(),
                                  makeSphere(kWorld, Vec3::Zero(), 1.0, kTol).value());
    REQUIRE(sweepsOf(shell).size() == 1);
    CHECK(areaOf(sweepsOf(shell)[0].section) == Approx(1.5 * kPi));
    checkAll(shell);

    // A cubic from (2, 0) to (1, 4) of the xz plane, closed by the axis.
    const SplineEntity side{
        .degree = 3,
        .controlPoints = {{2.0, 0.0, 0.0}, {4.0, 0.0, 1.0}, {0.5, 0.0, 3.0}, {1.0, 0.0, 4.0}},
        .knots = {0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0}};
    const Vec3 a(0.0, 0.0, 0.0);
    const Vec3 b(2.0, 0.0, 0.0);
    const Vec3 c(1.0, 0.0, 4.0);
    const Vec3 e(0.0, 0.0, 4.0);
    const RegionEntity vase{.normal = -Vec3::UnitY(),
                            .loops = {{{.shape = LineEntity{.start = a, .end = b}},
                                       {.shape = side},
                                       {.shape = LineEntity{.start = c, .end = e}},
                                       {.shape = LineEntity{.start = e, .end = a}}}}};
    // x of the cubic: 2 + 6 t - 16.5 t^2 + 9.5 t^3; its largest at the
    // smaller root of 6 - 33 t + 28.5 t^2.
    const double t = (33.0 - std::sqrt(33.0 * 33.0 - 4.0 * 28.5 * 6.0)) / (2.0 * 28.5);
    const double widest = 2.0 + 6.0 * t - 16.5 * t * t + 9.5 * t * t * t;
    for (const double angle : {2.0, 2.0 * kPi}) {
        const SolidEntity solid = revolve(vase, Vec3::Zero(), Vec3::UnitZ(), angle, kTol).value();
        REQUIRE(sweepsOf(solid).size() == 1);
        CHECK(sweepsOf(solid)[0].maxRadius() == Approx(widest).epsilon(1e-12));
        CHECK(areaOf(sweepsOf(solid)[0].section) == Approx(areaOf(vase)));
        checkAll(solid);
    }
    // Extruded, the wall of the spline is a B-spline.
    const SolidEntity moved = extrude(vase, {1.0, 2.0, 0.0}, kTol).value();
    REQUIRE(sweepsOf(moved).size() == 1);
    checkAll(moved);
}

TEST_CASE("a spline of a high degree is brought down to the drawing", "[sweep]")
{
    // y = x - x^2 + x^5 - x^7 over [0, 1], as a Bezier curve of degree 7,
    // closed by y = 0.
    const std::array<double, 8> power{0.0, 1.0, -1.0, 0.0, 0.0, 1.0, 0.0, -1.0};
    const auto choose = [](int n, int k) {
        double out = 1.0;
        for (int i = 1; i <= k; ++i) {
            out *= static_cast<double>(n - k + i) / i;
        }
        return out;
    };
    NCollection_Array1<gp_Pnt> poles(1, 8);
    for (int i = 0; i <= 7; ++i) {
        double y = 0.0;
        for (int k = 0; k <= i; ++k) {
            y += choose(i, k) / choose(7, k) * power.at(static_cast<std::size_t>(k));
        }
        poles.SetValue(i + 1, gp_Pnt(i / 7.0, y, 0.0));
    }
    const occ::handle<Geom_Curve> curve = new Geom_BezierCurve(poles);
    BRepBuilderAPI_MakeWire wire(
        BRepBuilderAPI_MakeEdge(curve).Edge(),
        BRepBuilderAPI_MakeEdge(gp_Pnt(1.0, 0.0, 0.0), gp_Pnt(0.0, 0.0, 0.0)).Edge());
    const SolidEntity solid =
        detail::solidOf(BRepPrimAPI_MakePrism(BRepBuilderAPI_MakeFace(wire.Wire(), true).Face(),
                                              gp_Vec(0.0, 0.0, 2.0))
                            .Shape())
            .value();
    REQUIRE(sweepsOf(solid).size() == 1);
    // The integral of x - x^2 + x^5 - x^7.
    CHECK(areaOf(sweepsOf(solid)[0].section) ==
          Approx(1.0 / 2.0 - 1.0 / 3.0 + 1.0 / 6.0 - 1.0 / 8.0).epsilon(1e-6));
    checkAll(solid);
}

TEST_CASE("small, large and distant solids are recognized", "[sweep]")
{
    for (const double scale : {1e-2, 1.0, 1e4}) {
        for (const double away : {0.0, 1e3}) {
            const Vec3 at = scale * away * Vec3(1.0, -2.0, 0.5);
            const SolidEntity plate = cut(
                block(at, scale * Vec3(10.0, 6.0, 1.0)),
                rod(at + scale * Vec3(2.0, 3.0, -1.0), at + scale * Vec3(2.0, 3.0, 2.0), scale));
            REQUIRE(sweepsOf(plate).size() == 1);
            CHECK(areaOf(sweepsOf(plate)[0].section) == Approx(scale * scale * (60.0 - kPi)));
            checkAll(plate);
            const SolidEntity bar = rod(at, at + scale * Vec3(1.0, 1.0, 1.0), scale);
            CHECK(sweepsOf(bar).size() == 2);
            checkAll(bar);
        }
    }
    // Turned out of every axis.
    const Eigen::Affine3d map = Eigen::Translation3d(100.0, 20.0, -5.0) *
                                Eigen::AngleAxisd(0.7, Vec3(1.0, 2.0, 3.0).normalized());
    const SolidEntity turned = transformed(
        cut(rod(Vec3::Zero(), {0.0, 0.0, 4.0}, 3.0), rod({0.0, 0.0, -1.0}, {0.0, 0.0, 5.0}, 2.0)),
        map);
    REQUIRE(sweepsOf(turned).size() == 2);
    checkAll(turned);
}

TEST_CASE("a record keeps the order of the faces and the sweeps", "[sweep][solid_record]")
{
    const std::vector<SolidEntity> solids{
        cut(cut(block(Vec3::Zero(), {10.0, 6.0, 1.0}), rod({2.0, 3.0, -1.0}, {2.0, 3.0, 2.0}, 1.0)),
            block({7.0, 2.0, -1.0}, {1.0, 2.0, 3.0})),
        makeTorus(kWorld, Vec3::Zero(), 4.0, 1.0, kTol).value(),
        united(rod(Vec3::Zero(), {0.0, 0.0, 2.0}, 2.0), rod(Vec3::Zero(), {0.0, 0.0, 5.0}, 1.0))};
    // Per face of the triangles: the area and the centroid.
    const auto faces = [](const SolidEntity& solid) {
        const SolidMesh& mesh = solidMesh(solid);
        std::vector<std::pair<double, Vec3>> out;
        for (std::size_t f = 0; f < mesh.faceStart.size(); ++f) {
            const std::size_t last =
                f + 1 < mesh.faceStart.size() ? mesh.faceStart[f + 1] : mesh.indices.size();
            double area = 0.0;
            Vec3 sum = Vec3::Zero();
            for (std::size_t i = mesh.faceStart[f]; i < last; i += 3) {
                const Vec3& a = mesh.positions[mesh.indices[i]];
                const Vec3& b = mesh.positions[mesh.indices[i + 1]];
                const Vec3& c = mesh.positions[mesh.indices[i + 2]];
                const double part = (b - a).cross(c - a).norm() / 2.0;
                area += part;
                sum += part * (a + b + c) / 3.0;
            }
            out.emplace_back(area, sum / area);
        }
        return out;
    };
    for (const SolidEntity& solid : solids) {
        const SolidEntity read = solidFromRecord(solidRecord(solid).value()).value();
        const auto before = faces(solid);
        const auto after = faces(read);
        REQUIRE(after.size() == before.size());
        CHECK(solidFaceCount(solid) == static_cast<int>(before.size()));
        for (std::size_t f = 0; f < before.size(); ++f) {
            CHECK(after[f].first == Approx(before[f].first));
            CHECK((after[f].second - before[f].second).norm() < 1e-6);
            // The triangles of the face k are on the face k of the shape.
            const SolidMesh& mesh = solidMesh(solid);
            CHECK(toFace(solid, static_cast<int>(f),
                         mesh.positions[mesh.indices[mesh.faceStart[f]]]) < 1e-9);
        }
        const auto& one = sweepsOf(solid);
        const auto& two = sweepsOf(read);
        REQUIRE(one.size() == two.size());
        for (std::size_t i = 0; i < one.size(); ++i) {
            CHECK(one[i].startFace == two[i].startFace);
            CHECK(one[i].endFace == two[i].endFace);
            CHECK((one[i].vector - two[i].vector).norm() < 1e-9);
        }
    }
}

TEST_CASE("the options of a solid choose among its sweeps", "[sweep]")
{
    SolidEntity solid = rod(Vec3::Zero(), {0.0, 0.0, 5.0}, 2.0);
    solid.mesh.size = 0.25;
    solid.mesh.element = RegionElement::Tri;
    solid.mesh.method = RegionMethod::Structured;
    const auto kinds = [&] {
        std::vector<SweepKind> out;
        const auto allowed = allowedSweeps(solid);
        if (allowed) {
            for (const SweepShape& s : *allowed) {
                out.push_back(s.kind);
                CHECK(s.section.mesh.size == 0.25);
                CHECK(s.section.mesh.element == RegionElement::Tri);
                CHECK(s.section.mesh.method == RegionMethod::Structured);
            }
        } else {
            CHECK(allowed.error() == SweepRefusal::ModeNotAvailable);
        }
        return out;
    };
    const auto both = std::vector{SweepKind::Extrusion, SweepKind::Revolution};
    CHECK(kinds() == both);
    solid.mesh.mode = SweepKind::Revolution;
    CHECK(kinds() == std::vector{SweepKind::Revolution});
    solid.mesh.direction = -Vec3::UnitZ();
    CHECK(kinds() == std::vector{SweepKind::Revolution});
    solid.mesh.mode = SweepKind::Extrusion;
    CHECK(kinds() == std::vector{SweepKind::Extrusion});
    solid.mesh.direction = Vec3::UnitX();
    CHECK(kinds().empty());
    solid.mesh.mode = std::nullopt;
    CHECK(kinds().empty());

    SolidEntity box = block(Vec3::Zero(), {4.0, 2.0, 3.0});
    box.mesh.direction = -Vec3::UnitX();
    REQUIRE(allowedSweeps(box));
    REQUIRE(allowedSweeps(box)->size() == 1);
    CHECK(allowedSweeps(box)->front().vector.x() == Approx(4.0));
    box.mesh.direction = std::nullopt;
    box.mesh.mode = SweepKind::Revolution;
    CHECK(allowedSweeps(box).error() == SweepRefusal::ModeNotAvailable);
}

TEST_CASE("the sweep of a region along a vector", "[sweep]")
{
    // A triangle with a round hole: the edges 0 to 2, and 3.
    RegionEntity region{.loops = {polygon({{0.0, 0.0, 1.0}, {6.0, 0.0, 1.0}, {0.0, 6.0, 1.0}}),
                                  circle({1.5, 1.5, 1.0}, 0.5, Vec3::UnitZ(), true)}};
    region.mesh.size = 0.5;
    const auto up = regionSweep(withSweep(region, {.vector = {1.0, 0.0, 2.0}}), kTol);
    REQUIRE(up);
    CHECK(up->startFace == 0);
    CHECK(up->endFace == 1);
    CHECK(up->section.normal == region.normal);
    for (std::size_t k = 0; k < 3; ++k) {
        CHECK(sameCurve(up->section.loops[0][k], region.loops[0][k]));
        CHECK_FALSE(up->section.loops[0][k].reversed);
    }
    CHECK(up->section.mesh.size == 0.5);
    REQUIRE(up->walls.size() == 2);
    for (std::size_t k = 0; k < 3; ++k) {
        REQUIRE(up->walls[0][k].parts.size() == 1);
        CHECK(up->walls[0][k].parts[0].face == static_cast<int>(k) + 2);
        CHECK(up->walls[0][k].parts[0].from == 0.0);
        CHECK(up->walls[0][k].parts[0].to == 1.0);
    }
    CHECK(up->walls[1][0].parts.at(0).face == 5);

    // Down: the section turned over, each wall with the number it had.
    const auto down = regionSweep(withSweep(region, {.vector = {0.0, 0.0, -2.0}}), kTol);
    REQUIRE(down);
    CHECK(down->section.normal.z() == -1.0);
    CHECK(signedLoopArea(down->section.loops[0], down->section.normal) == Approx(18.0));
    CHECK(signedLoopArea(down->section.loops[1], down->section.normal) == Approx(-0.25 * kPi));
    for (std::size_t k = 0; k < 3; ++k) {
        const int face = down->walls[0][k].parts.at(0).face;
        CHECK(sameCurve(down->section.loops[0][k],
                        region.loops[0][static_cast<std::size_t>(face - 2)]));
    }
    CHECK(down->walls[1][0].parts.at(0).face == 5);

    CHECK(regionSweep(region, kTol).error() == SweepRefusal::Failed);
    CHECK(regionSweep(withSweep(region, {}), kTol).error() == SweepRefusal::ZeroSize);
    CHECK(regionSweep(withSweep(region, {.vector = {3.0, 1.0, 0.0}}), kTol).error() ==
          SweepRefusal::DirectionInPlane);
}

TEST_CASE("the sweep of a region about an axis", "[sweep]")
{
    // A square 0..2 of the xy plane with an edge on the y axis (the edge 3).
    const RegionEntity region{
        .loops = {polygon({{0.0, 0.0, 0.0}, {2.0, 0.0, 0.0}, {2.0, 2.0, 0.0}, {0.0, 2.0, 0.0}})}};
    const auto about = [&](const Vec3& point, const Vec3& direction, double angle) {
        return regionSweep(withSweep(region, {.kind = SweepKind::Revolution,
                                              .axisPoint = point,
                                              .axisDirection = direction,
                                              .angle = angle}),
                           kTol);
    };
    // About +y the points of +x go to -z: against the normal.
    const auto quarter = about(Vec3::Zero(), {0.0, 3.0, 0.0}, kPi / 2.0);
    REQUIRE(quarter);
    CHECK(quarter->section.normal.z() == -1.0);
    CHECK((quarter->axisDirection - Vec3::UnitY()).norm() < 1e-15);
    CHECK(quarter->startFace == 0);
    CHECK(quarter->endFace == 1);
    CHECK((sweepPoint(*quarter, {2.0, 1.0, 0.0}, 1.0) - Vec3(0.0, 1.0, -2.0)).norm() < 1e-12);
    CHECK(quarter->maxRadius() == Approx(2.0));
    CHECK(quarter->height() == Approx(kPi));
    for (std::size_t k = 0; k < 4; ++k) {
        const auto& parts = quarter->walls[0][k].parts;
        const auto& shape = std::get<LineEntity>(quarter->section.loops[0][k].shape);
        if (shape.start.x() == 0.0 && shape.end.x() == 0.0) {
            CHECK(parts.empty());
        } else {
            CHECK(sameCurve(quarter->section.loops[0][k],
                            region.loops[0][static_cast<std::size_t>(parts.at(0).face - 2)]));
        }
    }
    // The other way about, and the axis on the other side.
    CHECK(about(Vec3::Zero(), -Vec3::UnitY(), 1.0)->section.normal.z() == 1.0);
    const auto other = about({5.0, 0.0, 0.0}, Vec3::UnitY(), 1.0);
    REQUIRE(other);
    CHECK(other->section.normal.z() == 1.0);
    CHECK(other->maxRadius() == Approx(5.0));
    // A negative angle is the other sense of the axis.
    CHECK(about(Vec3::Zero(), Vec3::UnitY(), -1.0)->angle == 1.0);
    CHECK(about(Vec3::Zero(), Vec3::UnitY(), -1.0)->axisDirection.y() == -1.0);

    const auto whole = about(Vec3::Zero(), -Vec3::UnitY(), 2.0 * kPi);
    REQUIRE(whole);
    CHECK(whole->fullTurn());
    CHECK(whole->startFace == -1);
    CHECK(whole->endFace == -1);
    CHECK(sweepPoint(*whole, {2.0, 1.0, 0.0}, 1.0) == Vec3(2.0, 1.0, 0.0));
    CHECK((sweepPoint(*whole, {2.0, 1.0, 0.0}, 0.5) - Vec3(-2.0, 1.0, 0.0)).norm() < 1e-12);
    // A point of the axis stays where it is.
    CHECK(sweepPoint(*whole, {0.0, 1.0, 0.0}, 0.3) == Vec3(0.0, 1.0, 0.0));

    CHECK(about(Vec3::Zero(), Vec3::UnitY(), 0.0).error() == SweepRefusal::ZeroSize);
    CHECK(about(Vec3::Zero(), Vec3::Zero(), 1.0).error() == SweepRefusal::ZeroSize);
    CHECK(about(Vec3::Zero(), Vec3::UnitZ(), 1.0).error() == SweepRefusal::AxisOutOfPlane);
    CHECK(about({0.0, 0.0, 1.0}, Vec3::UnitY(), 1.0).error() == SweepRefusal::AxisOutOfPlane);
    CHECK(about({1.0, 0.0, 0.0}, Vec3::UnitY(), 1.0).error() == SweepRefusal::AxisCrosses);
}

TEST_CASE("the greatest radius is found on the curves, not at their ends", "[sweep]")
{
    // A half disk that bulges away from the axis x = 0: centre (3, 0), radius 2.
    const RegionEntity region{
        .loops = {{{.shape = ArcEntity{.center = {3.0, 0.0, 0.0},
                                       .radius = 2.0,
                                       .startAngle = -kPi / 2.0,
                                       .endAngle = kPi / 2.0}},
                   {.shape = LineEntity{.start = {3.0, 2.0, 0.0}, .end = {3.0, -2.0, 0.0}}}}}};
    const auto sweep = regionSweep(
        withSweep(region,
                  {.kind = SweepKind::Revolution, .axisDirection = Vec3::UnitY(), .angle = 1.0}),
        kTol);
    REQUIRE(sweep);
    CHECK(sweep->maxRadius() == Approx(5.0).epsilon(1e-15));
    // The bulge past an axis is seen as well.
    CHECK(regionSweep(withSweep(region, {.kind = SweepKind::Revolution,
                                         .axisPoint = {4.5, 0.0, 0.0},
                                         .axisDirection = Vec3::UnitY(),
                                         .angle = 1.0}),
                      kTol)
              .error() == SweepRefusal::AxisCrosses);
}

TEST_CASE("threads that ask together get the same sweeps", "[sweep]")
{
    std::vector<SolidEntity> solids;
    solids.reserve(40);
    for (int i = 0; i < 40; ++i) {
        solids.push_back(cut(block({i * 5.0, 0.0, 0.0}, {4.0, 2.0, 3.0}),
                             rod({i * 5.0 + 2.0, 1.0, -1.0}, {i * 5.0 + 2.0, 1.0, 4.0}, 0.5)));
    }
    std::vector<std::size_t> found(400, 0);
    tbb::parallel_for(std::size_t{0}, found.size(), [&](std::size_t i) {
        const auto& sweeps = solidSweeps(solids[i % solids.size()]);
        found[i] = sweeps ? sweeps->size() : 0;
    });
    CHECK(std::ranges::all_of(found, [](std::size_t n) { return n == 1; }));
}

TEST_CASE("a thousand boxes", "[.][sweep][timing]")
{
    std::vector<SolidEntity> solids;
    solids.reserve(1000);
    for (int i = 0; i < 1000; ++i) {
        solids.push_back(block({i * 5.0, 0.0, 0.0}, {4.0, 2.0, 3.0}));
    }
    const auto from = std::chrono::steady_clock::now();
    for (const SolidEntity& solid : solids) {
        REQUIRE(sweepsOf(solid).size() == 3);
    }
    const std::chrono::duration<double> spent = std::chrono::steady_clock::now() - from;
    WARN("1000 boxes: " << spent.count() << " s");
}

// NOLINTEND(bugprone-unchecked-optional-access)
