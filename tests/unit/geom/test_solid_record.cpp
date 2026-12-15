#include "detail/solid_record_check.hpp"

#include <fem/geom/solid.hpp>
#include <fem/geom/solid_record.hpp>

#include <catch2/catch_test_macros.hpp>

#include <Eigen/Geometry>
#include <cmath>
#include <stdexcept>
#include <utility>
#include <vector>

// Feature 019b, T07 and T08 (design §4.3, §5.8, ADR 0018; REQ-019b-25): a
// solid as plain data and back.

namespace {

using fem::geom::CurveRecordKind;
using fem::geom::RecordProblem;
using fem::geom::SolidEntity;
using fem::geom::SolidRecord;
using fem::geom::SurfaceRecordKind;
using fem::geom::Vec3;
using fem::geom::WorkPlane;

template <typename T, typename E>
const T& checked(const tl::expected<T, E>& result)
{
    if (!result.has_value()) {
        throw std::logic_error("the result is a problem");
    }
    return *result;
}

// A work plane turned about the three axes, away from the origin.
WorkPlane turnedPlane(const Vec3& origin)
{
    const Eigen::Matrix3d turn =
        (Eigen::AngleAxisd(0.3, Vec3::UnitZ()) * Eigen::AngleAxisd(-0.7, Vec3::UnitY()) *
         Eigen::AngleAxisd(1.1, Vec3::UnitX()))
            .toRotationMatrix();
    WorkPlane plane;
    plane.origin = origin;
    plane.axes.x = turn.col(0);
    plane.axes.y = turn.col(1);
    plane.axes.z = turn.col(2);
    return plane;
}

// Each primitive, in a turned frame, and two moved and mirrored.
std::vector<std::pair<const char*, SolidEntity>> primitives()
{
    const WorkPlane frame = turnedPlane(Vec3(3.0, -2.0, 5.0));
    const Vec3 o = frame.origin;
    const Vec3 top = o + 4.0 * frame.axes.z;
    std::vector<std::pair<const char*, SolidEntity>> out;
    out.emplace_back("box", checked(fem::geom::makeBox(frame, o, Vec3(1.0, -2.0, 3.0), 1e-9)));
    out.emplace_back("wedge", checked(fem::geom::makeWedge(frame, o, Vec3(-2.0, 1.0, 1.5), 1e-9)));
    out.emplace_back("cylinder", checked(fem::geom::makeCylinder(o, top, 1.5, frame.axes.x, 1e-9)));
    out.emplace_back("cone", checked(fem::geom::makeCone(o, top, 1.5, 0.0, frame.axes.x, 1e-9)));
    out.emplace_back("frustum", checked(fem::geom::makeCone(o, top, 1.5, 0.5, frame.axes.x, 1e-9)));
    out.emplace_back("sphere", checked(fem::geom::makeSphere(frame, o, 2.0, 1e-9)));
    out.emplace_back("torus", checked(fem::geom::makeTorus(frame, o, 3.0, 0.5, 1e-9)));
    Eigen::Affine3d map = Eigen::Affine3d::Identity();
    map.linear() = Eigen::Vector3d(-1.0, 1.0, 1.0).asDiagonal();
    map.translation() = Vec3(10.0, 0.0, -4.0);
    out.emplace_back("moved cylinder", fem::geom::transformed(out[2].second, map));
    // A seam on a mirrored face (its pcurves swap with the face's side).
    out.emplace_back("mirrored sphere", fem::geom::transformed(out[5].second, map));
    return out;
}

void checkRoundTrip(const fem::geom::detail::RoundTrip& trip)
{
    CHECK(trip.known);
    CHECK(trip.sameLayout);
    // A direction read back is normalized again: a few units of the last
    // place. A solid read keeps its record, so its file is the same
    // (T08).
    CHECK(trip.drift <= 1e-15);
    CHECK(trip.deviation <= 1e-13);
}

} // namespace

TEST_CASE("each kind of curve goes to a record and back", "[solid_record]")
{
    // REQ-019b-25 (T07): every kind, 3D and 2D.
    for (const CurveRecordKind kind :
         {CurveRecordKind::Line, CurveRecordKind::Circle, CurveRecordKind::Ellipse,
          CurveRecordKind::Parabola, CurveRecordKind::Hyperbola, CurveRecordKind::Bezier,
          CurveRecordKind::BSpline, CurveRecordKind::Trimmed, CurveRecordKind::Offset}) {
        for (const bool planar : {false, true}) {
            INFO("kind " << static_cast<int>(kind) << (planar ? " 2D" : " 3D"));
            checkRoundTrip(fem::geom::detail::curveRoundTrip(kind, planar));
        }
    }
}

TEST_CASE("each kind of surface goes to a record and back", "[solid_record]")
{
    // REQ-019b-25 (T07).
    for (const SurfaceRecordKind kind :
         {SurfaceRecordKind::Plane, SurfaceRecordKind::Cylinder, SurfaceRecordKind::Cone,
          SurfaceRecordKind::Sphere, SurfaceRecordKind::Torus, SurfaceRecordKind::LinearExtrusion,
          SurfaceRecordKind::Revolution, SurfaceRecordKind::Bezier, SurfaceRecordKind::BSpline,
          SurfaceRecordKind::RectangularTrimmed, SurfaceRecordKind::Offset}) {
        INFO("kind " << static_cast<int>(kind));
        checkRoundTrip(fem::geom::detail::surfaceRoundTrip(kind));
    }
}

TEST_CASE("each primitive goes to a record and back", "[solid_record]")
{
    // REQ-019b-25 (T08): the same record, so the same file, and the same
    // solid.
    for (const auto& [name, solid] : primitives()) {
        INFO(name);
        const auto written = fem::geom::solidRecord(solid);
        INFO("written: " << (written ? -1 : static_cast<int>(written.error())));
        REQUIRE(written.has_value());
        const SolidRecord& record = checked(written);
        const auto read = fem::geom::solidFromRecord(record);
        INFO("read: " << (read ? -1 : static_cast<int>(read.error())));
        REQUIRE(read.has_value());
        const SolidEntity& back = checked(read);
        CHECK(checked(fem::geom::solidRecord(back)) == record);
        CHECK(back == solid);
        const auto& before = fem::geom::solidSummary(solid);
        const auto& after = fem::geom::solidSummary(back);
        CHECK(std::abs(after.volume - before.volume) <= 1e-9 * before.volume);
        CHECK(std::abs(after.area - before.area) <= 1e-9 * before.area);
        CHECK(after.faces == before.faces);
        CHECK(fem::geom::solidEdges(back).size() == fem::geom::solidEdges(solid).size());
    }
}

TEST_CASE("a bad record is refused", "[solid_record]")
{
    // REQ-019b-25 (T08).
    const SolidEntity box =
        checked(fem::geom::makeBox(WorkPlane{}, Vec3::Zero(), Vec3(1.0, 2.0, 3.0), 1e-9));
    const SolidRecord good = checked(fem::geom::solidRecord(box));
    const auto problem = [](const SolidRecord& record) {
        const auto read = fem::geom::solidFromRecord(record);
        REQUIRE_FALSE(read.has_value());
        return read.error();
    };

    SECTION("an index out of its table")
    {
        SolidRecord bad = good;
        bad.faces[0] = static_cast<std::int32_t>(bad.surfaces.size());
        CHECK(problem(bad) == RecordProblem::BadIndex);
        bad = good;
        bad.shells.back() = 1000;
        CHECK(problem(bad) == RecordProblem::BadIndex);
        bad = good;
        bad.edges.push_back(0);
        CHECK(problem(bad) == RecordProblem::BadIndex);
        bad = good;
        bad.vertices.pop_back();
        CHECK(problem(bad) == RecordProblem::BadIndex);
        bad = good;
        bad.curves[0].values.pop_back();
        CHECK(problem(bad) == RecordProblem::BadIndex);
        bad = good;
        bad.curves[0].values.push_back(1.0);
        CHECK(problem(bad) == RecordProblem::BadIndex);
    }
    SECTION("a kind not known")
    {
        SolidRecord bad = good;
        bad.surfaces[0].kind = 99;
        CHECK(problem(bad) == RecordProblem::UnknownKind);
        bad = good;
        bad.curves[0].kind = 99;
        CHECK(problem(bad) == RecordProblem::UnknownKind);
    }
    SECTION("a shape that is not a valid solid")
    {
        SolidRecord bad = good;
        bad.vertices[0] += 0.5; // a corner away from its edges
        CHECK(problem(bad) == RecordProblem::Invalid);
        bad = good;
        // The last face of the shell left out: the shell is open.
        bad.shells[3] -= 1;
        bad.shells.resize(bad.shells.size() - 2);
        CHECK(problem(bad) == RecordProblem::Invalid);
    }
}

TEST_CASE("solids made apart compare by their description", "[solid_record]")
{
    // REQ-019b-25 (T08): == by the record.
    const WorkPlane frame = turnedPlane(Vec3(1.0, 2.0, 3.0));
    const SolidEntity a =
        checked(fem::geom::makeBox(frame, frame.origin, Vec3(1.0, 2.0, 3.0), 1e-9));
    const SolidEntity b =
        checked(fem::geom::makeBox(frame, frame.origin, Vec3(1.0, 2.0, 3.0), 1e-9));
    CHECK(a.shape != b.shape);
    CHECK(a == b);
    const SolidEntity moved =
        fem::geom::transformed(a, Eigen::Affine3d(Eigen::Translation3d(Vec3(0.0, 0.0, 1e-6))));
    CHECK_FALSE(moved == a);
    const SolidEntity bigger =
        checked(fem::geom::makeBox(frame, frame.origin, Vec3(1.0, 2.0, 3.5), 1e-9));
    CHECK_FALSE(bigger == a);
    CHECK_FALSE(SolidEntity{} == a);
}

TEST_CASE("a solid with moved geometry reads back every time", "[solid][record]")
{
    // The faces of a revolution hold their curves through a location: the
    // record writes moved copies of them, and two copies must never be
    // taken for one (their addresses could be reused once freed).
    const auto line = [](const Vec3& a, const Vec3& b) {
        return fem::geom::RegionEdge{.shape = fem::geom::LineEntity{.start = a, .end = b},
                                     .reversed = false};
    };
    const fem::geom::RegionEntity profile{
        .normal = Vec3::UnitZ(),
        .loops = {
            {line(Vec3(1, 0, 0), Vec3(3, 0, 0)),
             fem::geom::RegionEdge{
                 .shape = fem::geom::SplineEntity{.degree = 2,
                                                  .controlPoints = {Vec3(3, 0, 0), Vec3(4, 1, 0),
                                                                    Vec3(3, 2, 0)},
                                                  .knots = {0, 0, 0, 1, 1, 1}},
                 .reversed = false},
             line(Vec3(3, 2, 0), Vec3(1, 2, 0)), line(Vec3(1, 2, 0), Vec3(1, 0, 0))}}};
    int failed = 0;
    for (int i = 0; i < 40; ++i) {
        const auto solid = fem::geom::revolve(profile, Vec3::Zero(), Vec3::UnitY(), 2.0, 1e-9);
        REQUIRE(solid.has_value());
        const auto record = fem::geom::solidRecord(*solid);
        REQUIRE(record.has_value());
        failed += fem::geom::solidFromRecord(*record).has_value() ? 0 : 1;
    }
    CHECK(failed == 0);
}
