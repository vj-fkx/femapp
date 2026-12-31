// Feature 027 (T03, design §5.3): the faces and edges of solids and surfaces
// for the mesher, without OpenCASCADE: points and derivatives, pcurves on
// their edges, seams, poles, loops, projection, and many threads
// (REQ-027-14, 17, 31).

#include "detail/solid_shape.hpp"

#include <fem/geom/curve.hpp>
#include <fem/geom/face_geometry.hpp>
#include <fem/geom/solid.hpp>
#include <fem/geom/surface.hpp>

#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakePolygon.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepPrimAPI_MakeCone.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRepPrimAPI_MakePrism.hxx>
#include <BRepPrimAPI_MakeSphere.hxx>
#include <BRepPrimAPI_MakeTorus.hxx>
#include <Geom_BSplineCurve.hxx>
#include <Geom_BSplineSurface.hxx>
#include <NCollection_Array1.hxx>
#include <NCollection_Array2.hxx>
#include <Precision.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Wire.hxx>
#include <catch2/catch_test_macros.hpp>
#include <gp_Ax2.hxx>
#include <gp_Circ.hxx>
#include <gp_Dir.hxx>
#include <gp_Pln.hxx>
#include <gp_Pnt.hxx>
#include <gp_Vec.hxx>
#include <tbb/parallel_for.h>

#include <Eigen/Core>
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <numbers>
#include <optional>
#include <set>
#include <vector>

using namespace fem::geom;

namespace {

constexpr double kPi = std::numbers::pi;

SolidEntity solidFrom(const TopoDS_Shape& shape)
{
    auto solid = detail::solidOf(shape);
    REQUIRE(solid.has_value());
    return *solid;
}

SurfaceEntity surfaceFrom(const TopoDS_Shape& shape)
{
    auto surface = detail::surfaceOf(shape);
    REQUIRE(surface.has_value());
    return *surface;
}

// The parameters at the start and the end of a use, in its direction.
std::pair<double, double> endsOf(const TopoEdge& e, const FaceEdgeUse& use)
{
    return use.reversed ? std::pair{e.last, e.first} : std::pair{e.first, e.last};
}

// Twice the signed area of a loop in (u, v), sampled along its uses.
double signedArea(const ShellTopology& shell, const std::vector<FaceEdgeUse>& loop)
{
    std::vector<Vec2> polygon;
    for (const FaceEdgeUse& use : loop) {
        const auto [a, b] = endsOf(shell.edges[static_cast<std::size_t>(use.edge)], use);
        constexpr int kSteps = 16;
        for (int i = 0; i < kSteps; ++i) {
            polygon.push_back(use.pcurve->uv(a + ((b - a) * i / kSteps)));
        }
    }
    double area = 0.0;
    for (std::size_t i = 0; i < polygon.size(); ++i) {
        const Vec2& p = polygon[i];
        const Vec2& q = polygon[(i + 1) % polygon.size()];
        area += (p.x() * q.y()) - (p.y() * q.x());
    }
    return area;
}

// What every topology must satisfy, whatever its shape.
void checkTopology(const ShellTopology& shell, double scale)
{
    REQUIRE_FALSE(shell.faces.empty());
    CHECK(shell.tolerance > 0.0);
    const double tol = 1e-6 * scale + shell.tolerance;
    std::vector<std::set<int>> users(shell.edges.size());
    for (std::size_t f = 0; f < shell.faces.size(); ++f) {
        const TopoFace& face = shell.faces[f];
        REQUIRE(face.surface != nullptr);
        REQUIRE_FALSE(face.loops.empty());
        const FaceSurface& s = *face.surface;
        for (std::size_t l = 0; l < face.loops.size(); ++l) {
            const std::vector<FaceEdgeUse>& loop = face.loops[l];
            REQUIRE_FALSE(loop.empty());
            for (std::size_t j = 0; j < loop.size(); ++j) {
                const FaceEdgeUse& use = loop[j];
                REQUIRE(use.edge >= 0);
                REQUIRE(static_cast<std::size_t>(use.edge) < shell.edges.size());
                REQUIRE(use.pcurve != nullptr);
                users[static_cast<std::size_t>(use.edge)].insert(static_cast<int>(f));
                const TopoEdge& e = shell.edges[static_cast<std::size_t>(use.edge)];
                // The pcurve on the surface is the edge's curve, at the same t.
                for (int i = 0; i <= 8; ++i) {
                    const double t = e.first + ((e.last - e.first) * i / 8.0);
                    const Vec3 on = s.point(use.pcurve->uv(t));
                    const Vec3 expected = e.degenerate ? e.point : e.curve->point(t);
                    CHECK((on - expected).norm() < tol);
                }
                // The loop is continuous in (u, v).
                const FaceEdgeUse& next = loop[(j + 1) % loop.size()];
                const double end = endsOf(e, use).second;
                const double start =
                    endsOf(shell.edges[static_cast<std::size_t>(next.edge)], next).first;
                CHECK((use.pcurve->uv(end) - next.pcurve->uv(start)).norm() < 1e-6);
            }
            // The outer loop counterclockwise for a face not reversed, the
            // holes clockwise; all turned around for a reversed face.
            const double area = signedArea(shell, loop);
            const bool ccw = (l == 0) != face.reversed;
            CHECK((ccw ? area > 0.0 : area < 0.0));
        }

        // The derivatives against finite differences, inside the domain.
        const std::array<double, 4> d = s.domain();
        CHECK(d[0] < d[1]);
        CHECK(d[2] < d[3]);
        for (const auto& [fu, fv] : {std::pair{0.37, 0.41}, std::pair{0.6, 0.25}}) {
            const Vec2 uv(d[0] + (fu * (d[1] - d[0])), d[2] + (fv * (d[3] - d[2])));
            const SurfacePoint sp = s.at(uv);
            CHECK((sp.point - s.point(uv)).norm() < 1e-12 * scale + 1e-12);
            const double h = 1e-5 * std::max(d[1] - d[0], d[3] - d[2]);
            const Vec2 hu(h, 0.0);
            const Vec2 hv(0.0, h);
            const auto near = [scale](const Vec3& a, const Vec3& b) {
                return (a - b).norm() <= 1e-5 * (scale + a.norm());
            };
            CHECK(near(sp.du, (s.point(uv + hu) - s.point(uv - hu)) / (2.0 * h)));
            CHECK(near(sp.dv, (s.point(uv + hv) - s.point(uv - hv)) / (2.0 * h)));
            CHECK(near(sp.duu, (s.at(uv + hu).du - s.at(uv - hu).du) / (2.0 * h)));
            CHECK(near(sp.duv, (s.at(uv + hv).du - s.at(uv - hv).du) / (2.0 * h)));
            CHECK(near(sp.dvv, (s.at(uv + hv).dv - s.at(uv - hv).dv) / (2.0 * h)));

            // The projection gives the point back, with and without a hint.
            const Vec2 hint = uv + Vec2(0.01 * (d[1] - d[0]), -0.01 * (d[3] - d[2]));
            for (const Vec2* start : {&hint, static_cast<const Vec2*>(nullptr)}) {
                const std::optional<Vec2> back = s.project(sp.point, start);
                REQUIRE(back.has_value());
                // NOLINTNEXTLINE(bugprone-unchecked-optional-access): checked by a REQUIRE.
                CHECK((s.point(*back) - sp.point).norm() < tol);
            }
        }
    }
    // Each edge lists the faces that use it, in order.
    for (std::size_t i = 0; i < shell.edges.size(); ++i) {
        const std::vector<int>& faces = shell.edges[i].faces;
        CHECK(std::ranges::is_sorted(faces));
        CHECK(std::set<int>(faces.begin(), faces.end()) == users[i]);
        CHECK(faces.size() == users[i].size());
        if (!shell.edges[i].degenerate) {
            REQUIRE(shell.edges[i].curve != nullptr);
            const Interval domain = shell.edges[i].curve->domain();
            CHECK(domain.t0 == shell.edges[i].first);
            CHECK(domain.t1 == shell.edges[i].last);
        }
    }
}

// The uses of each edge in the face: a seam is used twice.
std::vector<int> usesPerEdge(const ShellTopology& shell, const TopoFace& face)
{
    std::vector<int> count(shell.edges.size(), 0);
    for (const auto& loop : face.loops) {
        for (const FaceEdgeUse& use : loop) {
            ++count[static_cast<std::size_t>(use.edge)];
        }
    }
    return count;
}

int degenerateEdges(const ShellTopology& shell)
{
    return static_cast<int>(
        std::ranges::count_if(shell.edges, [](const TopoEdge& e) { return e.degenerate; }));
}

// The face of the topology whose surface holds the point of every vertex of
// face f of the solid's display mesh: the same order (ADR 0025).
void checkSameOrderAsMesh(const ShellTopology& shell, const SolidMesh& mesh)
{
    REQUIRE(mesh.faceStart.size() == shell.faces.size());
    for (std::size_t f = 0; f < shell.faces.size(); ++f) {
        const std::size_t begin = mesh.faceStart[f];
        const std::size_t end =
            f + 1 < mesh.faceStart.size() ? mesh.faceStart[f + 1] : mesh.indices.size();
        if (begin == end) {
            continue;
        }
        const Vec3& p = mesh.positions[mesh.indices[(begin + end) / 2]];
        const std::optional<Vec2> uv = shell.faces[f].surface->project(p);
        REQUIRE(uv.has_value());
        // NOLINTNEXTLINE(bugprone-unchecked-optional-access): checked by a REQUIRE.
        CHECK((shell.faces[f].surface->point(*uv) - p).norm() < 1e-6);
    }
}

// A face with a periodic u has a seam: an edge used twice in its loop with
// two pcurves a period apart.
void checkSeam(const ShellTopology& shell, const TopoFace& face)
{
    const std::vector<int> uses = usesPerEdge(shell, face);
    const auto seam = std::ranges::find(uses, 2);
    REQUIRE(seam != uses.end());
    const int edge = static_cast<int>(seam - uses.begin());
    std::vector<const FaceEdgeUse*> found;
    for (const auto& loop : face.loops) {
        for (const FaceEdgeUse& use : loop) {
            if (use.edge == edge) {
                found.push_back(&use);
            }
        }
    }
    REQUIRE(found.size() == 2);
    CHECK(found[0]->reversed != found[1]->reversed);
    const TopoEdge& e = shell.edges[static_cast<std::size_t>(edge)];
    const double t = 0.5 * (e.first + e.last);
    const Vec2 gap = found[0]->pcurve->uv(t) - found[1]->pcurve->uv(t);
    const std::array<std::optional<double>, 2> period = face.surface->period();
    REQUIRE(period[0].has_value());
    // NOLINTNEXTLINE(bugprone-unchecked-optional-access): checked by a REQUIRE.
    CHECK(std::abs(std::abs(gap.x()) - *period[0]) < 1e-9);
    CHECK(std::abs(gap.y()) < 1e-9);
}

} // namespace

TEST_CASE("REQ-027-14: the faces of a box are planes, each edge on two of them",
          "[geom][face_geometry]")
{
    const SolidEntity box = solidFrom(BRepPrimAPI_MakeBox(gp_Pnt(1, 2, 3), 4.0, 2.0, 3.0).Shape());
    const ShellTopology& shell = shellTopology(box);
    REQUIRE(shell.faces.size() == 6);
    REQUIRE(shell.edges.size() == 12);
    checkTopology(shell, 5.0);
    checkSameOrderAsMesh(shell, solidMesh(box));
    for (const TopoEdge& e : shell.edges) {
        CHECK(e.faces.size() == 2);
        CHECK_FALSE(e.degenerate);
        CHECK(e.curve->kind() == CurveKind::Other);
        CHECK_FALSE(e.curve->closed());
    }
    for (const TopoFace& f : shell.faces) {
        CHECK(f.loops.size() == 1);
        CHECK(f.loops[0].size() == 4);
        CHECK_FALSE(f.surface->period()[0].has_value());
        CHECK_FALSE(f.surface->period()[1].has_value());
        // A plane: no second derivatives, and du x dv (turned for a
        // reversed face) points out of the box.
        const std::array<double, 4> d = f.surface->domain();
        const SurfacePoint sp = f.surface->at(Vec2(0.5 * (d[0] + d[1]), 0.5 * (d[2] + d[3])));
        CHECK(sp.duu.norm() < 1e-12);
        const Vec3 normal = (f.reversed ? -1.0 : 1.0) * sp.du.cross(sp.dv);
        CHECK(normal.dot(sp.point - Vec3(3.0, 3.0, 4.5)) > 0.0);
    }
    // The cache: the same object every time.
    CHECK(&shellTopology(box) == &shell);
    // An edge's curve keeps OpenCASCADE's parameter, and its pieces too.
    const TopoEdge& e = shell.edges[0];
    const auto piece = e.curve->piece(e.first, 0.5 * (e.first + e.last));
    CHECK((piece->point(e.first) - e.curve->point(e.first)).norm() < 1e-12);
    const Box around = e.curve->box();
    CHECK((around.min - e.curve->point(e.first).cwiseMin(e.curve->point(e.last))).norm() < 1e-9);
}

TEST_CASE("REQ-027-17: a cylinder has a seam used twice, a period of 2 pi", "[geom][face_geometry]")
{
    const double r = 2.0;
    const SolidEntity cylinder = solidFrom(
        BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1)), r, 5.0).Shape());
    const ShellTopology& shell = shellTopology(cylinder);
    REQUIRE(shell.faces.size() == 3);
    checkTopology(shell, 5.0);
    checkSameOrderAsMesh(shell, solidMesh(cylinder));
    int lateral = 0;
    for (const TopoFace& f : shell.faces) {
        const auto period = f.surface->period();
        if (!period[0]) {
            continue;
        }
        ++lateral;
        // NOLINTNEXTLINE(bugprone-unchecked-optional-access): checked by a REQUIRE.
        CHECK(std::abs(*period[0] - (2.0 * kPi)) < 1e-12);
        CHECK_FALSE(period[1].has_value());
        checkSeam(shell, f);
        // On the cylinder: at the distance r of the axis, |du| = r, |dv| = 1.
        const SurfacePoint sp = f.surface->at(Vec2(1.0, 2.0));
        CHECK(std::abs(sp.point.head<2>().norm() - r) < 1e-12);
        CHECK(std::abs(sp.du.norm() - r) < 1e-12);
        CHECK(std::abs(sp.dv.norm() - 1.0) < 1e-12);
        CHECK(std::abs(sp.point.z() - 2.0) < 1e-12);
    }
    CHECK(lateral == 1);
    // The circles are closed edges on two faces; the seam on one.
    int circles = 0;
    for (const TopoEdge& e : shell.edges) {
        if (e.curve->closed()) {
            ++circles;
            CHECK(e.faces.size() == 2);
        } else {
            CHECK(e.faces.size() == 1);
        }
    }
    CHECK(circles == 2);
}

TEST_CASE("REQ-027-17: a sphere has two poles and a seam", "[geom][face_geometry]")
{
    const double r = 3.0;
    const Vec3 c(1.0, -1.0, 2.0);
    const SolidEntity sphere =
        solidFrom(BRepPrimAPI_MakeSphere(gp_Pnt(c.x(), c.y(), c.z()), r).Shape());
    const ShellTopology& shell = shellTopology(sphere);
    REQUIRE(shell.faces.size() == 1);
    checkTopology(shell, 6.0);
    checkSameOrderAsMesh(shell, solidMesh(sphere));
    CHECK(degenerateEdges(shell) == 2);
    std::vector<Vec3> poles;
    for (const TopoEdge& e : shell.edges) {
        if (e.degenerate) {
            CHECK(e.curve == nullptr);
            poles.push_back(e.point);
        }
    }
    REQUIRE(poles.size() == 2);
    CHECK((poles[0] - poles[1]).norm() > 2.0 * r - 1e-9);
    CHECK(std::abs((poles[0] - c).norm() - r) < 1e-9);
    const TopoFace& face = shell.faces[0];
    checkSeam(shell, face);
    CHECK_FALSE(face.surface->period()[1].has_value());
    for (const Vec2& uv : {Vec2(0.3, 0.2), Vec2(4.0, -1.0), Vec2(2.0, 1.2)}) {
        CHECK(std::abs((face.surface->point(uv) - c).norm() - r) < 1e-12);
    }
}

TEST_CASE("REQ-027-17: a cone has a pole at its apex", "[geom][face_geometry]")
{
    const SolidEntity cone = solidFrom(BRepPrimAPI_MakeCone(2.0, 0.0, 4.0).Shape());
    const ShellTopology& shell = shellTopology(cone);
    REQUIRE(shell.faces.size() == 2);
    checkTopology(shell, 4.0);
    checkSameOrderAsMesh(shell, solidMesh(cone));
    CHECK(degenerateEdges(shell) == 1);
    for (const TopoEdge& e : shell.edges) {
        if (e.degenerate) {
            CHECK((e.point - Vec3(0.0, 0.0, 4.0)).norm() < 1e-9);
            CHECK(e.faces.size() == 1);
        }
    }
}

TEST_CASE("REQ-027-17: a torus is periodic both ways", "[geom][face_geometry]")
{
    const SolidEntity torus = solidFrom(BRepPrimAPI_MakeTorus(5.0, 1.0).Shape());
    const ShellTopology& shell = shellTopology(torus);
    REQUIRE(shell.faces.size() == 1);
    checkTopology(shell, 12.0);
    checkSameOrderAsMesh(shell, solidMesh(torus));
    const TopoFace& face = shell.faces[0];
    const auto period = face.surface->period();
    REQUIRE(period[0].has_value());
    REQUIRE(period[1].has_value());
    // NOLINTNEXTLINE(bugprone-unchecked-optional-access): checked by a REQUIRE.
    CHECK(std::abs(*period[1] - (2.0 * kPi)) < 1e-12);
    const std::vector<int> uses = usesPerEdge(shell, face);
    CHECK(std::ranges::count(uses, 2) == 2); // two seams
    const Vec3 p = face.surface->point(Vec2(1.0, 2.0));
    CHECK(std::abs(Eigen::Vector2d(std::hypot(p.x(), p.y()) - 5.0, p.z()).norm() - 1.0) < 1e-12);
}

TEST_CASE("REQ-027-14: a B-spline face of a surface, and an extruded spline",
          "[geom][face_geometry]")
{
    // A bicubic patch over [0, 3] x [0, 2], bumped in z.
    NCollection_Array2<gp_Pnt> poles(1, 4, 1, 4);
    for (int i = 1; i <= 4; ++i) {
        for (int j = 1; j <= 4; ++j) {
            const double z = (i == 2 || i == 3) && (j == 2 || j == 3) ? 1.0 : 0.0;
            poles(i, j) = gp_Pnt(i - 1.0, (j - 1.0) * 2.0 / 3.0, z);
        }
    }
    NCollection_Array1<double> knots(1, 2);
    knots(1) = 0.0;
    knots(2) = 1.0;
    NCollection_Array1<int> mults(1, 2);
    mults(1) = 4;
    mults(2) = 4;
    const occ::handle<Geom_BSplineSurface> patch =
        new Geom_BSplineSurface(poles, knots, knots, mults, mults, 3, 3);
    const SurfaceEntity surface =
        surfaceFrom(BRepBuilderAPI_MakeFace(patch, Precision::Confusion()).Face());
    const ShellTopology& shell = shellTopology(surface);
    REQUIRE(shell.faces.size() == 1);
    REQUIRE(shell.edges.size() == 4);
    checkTopology(shell, 3.0);
    checkSameOrderAsMesh(shell, solidMesh(surface));
    for (const TopoEdge& e : shell.edges) {
        CHECK(e.faces == std::vector<int>{0});
    }
    // Curved: the second derivatives are not zero in the middle.
    const SurfacePoint sp = shell.faces[0].surface->at(Vec2(0.5, 0.5));
    CHECK(sp.duu.norm() + sp.dvv.norm() > 0.1);

    // A solid whose side is a spline extruded.
    NCollection_Array1<gp_Pnt> points(1, 4);
    points(1) = gp_Pnt(0, 0, 0);
    points(2) = gp_Pnt(1, 1, 0);
    points(3) = gp_Pnt(2, 2, 0);
    points(4) = gp_Pnt(3, 0, 0);
    NCollection_Array1<double> curveKnots(1, 2);
    curveKnots(1) = 0.0;
    curveKnots(2) = 1.0;
    NCollection_Array1<int> curveMults(1, 2);
    curveMults(1) = 4;
    curveMults(2) = 4;
    const occ::handle<Geom_BSplineCurve> spline =
        new Geom_BSplineCurve(points, curveKnots, curveMults, 3);
    const TopoDS_Wire wire =
        BRepBuilderAPI_MakeWire(BRepBuilderAPI_MakeEdge(spline).Edge(),
                                BRepBuilderAPI_MakeEdge(gp_Pnt(3, 0, 0), gp_Pnt(0, 0, 0)).Edge())
            .Wire();
    const TopoDS_Face base = BRepBuilderAPI_MakeFace(wire, true).Face();
    const SolidEntity prism = solidFrom(BRepPrimAPI_MakePrism(base, gp_Vec(0, 0, 2)).Shape());
    const ShellTopology& sides = shellTopology(prism);
    CHECK(sides.faces.size() == 4);
    checkTopology(sides, 3.0);
    checkSameOrderAsMesh(sides, solidMesh(prism));
}

TEST_CASE("REQ-027-14: a trimmed face with a hole has an outer loop first", "[geom][face_geometry]")
{
    const TopoDS_Wire outer = BRepBuilderAPI_MakePolygon(gp_Pnt(0, 0, 0), gp_Pnt(6, 0, 0),
                                                         gp_Pnt(6, 4, 0), gp_Pnt(0, 4, 0), true)
                                  .Wire();
    const TopoDS_Wire circle =
        BRepBuilderAPI_MakeWire(
            BRepBuilderAPI_MakeEdge(gp_Circ(gp_Ax2(gp_Pnt(3, 2, 0), gp_Dir(0, 0, 1)), 1.0)).Edge())
            .Wire();
    BRepBuilderAPI_MakeFace maker(gp_Pln(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1)), outer);
    maker.Add(TopoDS::Wire(circle.Reversed()));
    REQUIRE(maker.IsDone());
    const SurfaceEntity surface = surfaceFrom(maker.Face());
    const ShellTopology& shell = shellTopology(surface);
    REQUIRE(shell.faces.size() == 1);
    const TopoFace& face = shell.faces[0];
    REQUIRE(face.loops.size() == 2);
    CHECK(face.loops[0].size() == 4);
    CHECK(face.loops[1].size() == 1);
    checkTopology(shell, 6.0);
    // The trimmed domain: the bounds of the outer loop.
    const std::array<double, 4> d = face.surface->domain();
    CHECK(std::abs((d[1] - d[0]) - 6.0) < 1e-9);
    CHECK(std::abs((d[3] - d[2]) - 4.0) < 1e-9);
    // A point far from the face is not projected onto it.
    CHECK_FALSE(face.surface->project(Vec3(3.0, 2.0, 100.0)).has_value());
}

TEST_CASE("REQ-027-14: a surface of two faces shares its middle edge", "[geom][face_geometry]")
{
    const TopoDS_Wire path =
        BRepBuilderAPI_MakePolygon(gp_Pnt(0, 0, 0), gp_Pnt(2, 0, 0), gp_Pnt(2, 3, 0)).Wire();
    const SurfaceEntity surface = surfaceFrom(BRepPrimAPI_MakePrism(path, gp_Vec(0, 0, 1)).Shape());
    const ShellTopology& shell = shellTopology(surface);
    REQUIRE(shell.faces.size() == 2);
    checkTopology(shell, 3.0);
    checkSameOrderAsMesh(shell, solidMesh(surface));
    CHECK(std::ranges::count_if(shell.edges,
                                [](const TopoEdge& e) { return e.faces.size() == 2; }) == 1);
}

TEST_CASE("REQ-027-21: the faces evaluate the same from many threads", "[geom][face_geometry]")
{
    const SolidEntity sphere = solidFrom(BRepPrimAPI_MakeSphere(2.0).Shape());
    const SolidEntity torus = solidFrom(BRepPrimAPI_MakeTorus(5.0, 1.0).Shape());
    for (const ShellTopology* shell : {&shellTopology(sphere), &shellTopology(torus)}) {
        const TopoFace& face = shell->faces[0];
        const std::array<double, 4> d = face.surface->domain();
        constexpr std::size_t kCount = 4000;
        const auto uvOf = [&d](std::size_t i) {
            const double a = static_cast<double>(i % 63) / 62.0;
            const std::size_t row = i / 63;
            const double b = static_cast<double>(row) / 64.0;
            return Vec2(d[0] + (a * (d[1] - d[0])), d[2] + (b * (d[3] - d[2])));
        };
        struct Result
        {
            SurfacePoint at;
            std::optional<Vec2> back;
            Vec2 pcurve = Vec2::Zero();
            Vec3 edge = Vec3::Zero();
        };
        const FaceEdgeUse& use = face.loops[0].front();
        const TopoEdge& e = shell->edges[static_cast<std::size_t>(use.edge)];
        const auto evaluate = [&](std::size_t i) {
            Result r;
            const Vec2 uv = uvOf(i);
            r.at = face.surface->at(uv);
            const Vec2 hint = uv + Vec2(0.01, 0.01);
            r.back = face.surface->project(r.at.point, &hint);
            const double t = e.first + ((e.last - e.first) * static_cast<double>(i) / kCount);
            r.pcurve = use.pcurve->uv(t);
            r.edge = e.degenerate ? e.point : e.curve->point(t);
            return r;
        };
        std::vector<Result> one(kCount);
        for (std::size_t i = 0; i < kCount; ++i) {
            one[i] = evaluate(i);
        }
        std::vector<Result> many(kCount);
        tbb::parallel_for(std::size_t{0}, kCount, [&](std::size_t i) { many[i] = evaluate(i); });
        bool same = true;
        for (std::size_t i = 0; i < kCount; ++i) {
            same = same && one[i].at.point == many[i].at.point && one[i].at.du == many[i].at.du &&
                   one[i].at.dvv == many[i].at.dvv && one[i].back == many[i].back &&
                   one[i].pcurve == many[i].pcurve && one[i].edge == many[i].edge;
        }
        CHECK(same);
    }
}
