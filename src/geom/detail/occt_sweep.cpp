// Feature 026 (design §5.1; ADR 0025): the sweeps of a solid and the match of
// its faces, through OpenCASCADE.
//
// The recognition looks at the geometry, not at how the solid was made. A
// solid with two parallel planar faces, whose other faces are all tangent to
// one direction, is the extrusion of the first face: a line along that
// direction can only enter through one planar face and leave through the
// other. In the same way, a solid whose faces are all of revolution about an
// axis, but for none or two planar ones that contain it, is a revolution.

#include "detail/occt_bridge.hpp"
#include "detail/solid_shape.hpp"
#include "detail/sweep_measure.hpp"

#include <fem/geom/plane_frame.hpp>
#include <fem/geom/region.hpp>
#include <fem/geom/solid.hpp>
#include <fem/geom/sweep.hpp>

#include <BRepAdaptor_Surface.hxx>
#include <BRepBndLib.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_Transform.hxx>
#include <BRepGProp.hxx>
#include <BRepTools.hxx>
#include <BRepTopAdaptor_FClass2d.hxx>
#include <BRep_Tool.hxx>
#include <Bnd_Box.hxx>
#include <GProp_GProps.hxx>
#include <Geom2d_Curve.hxx>
#include <GeomAPI_ProjectPointOnCurve.hxx>
#include <GeomAbs_Shape.hxx>
#include <GeomAdaptor_Curve.hxx>
#include <GeomAdaptor_Surface.hxx>
#include <GeomConvert_ApproxCurve.hxx>
#include <GeomConvert_CurveToAnaCurve.hxx>
#include <GeomConvert_SurfToAnaSurf.hxx>
#include <GeomLib_IsPlanarSurface.hxx>
#include <Geom_BSplineCurve.hxx>
#include <Geom_Circle.hxx>
#include <Geom_Curve.hxx>
#include <Geom_Line.hxx>
#include <Geom_Surface.hxx>
#include <Geom_TrimmedCurve.hxx>
#include <Precision.hxx>
#include <ShapeAnalysis_Surface.hxx>
#include <Standard_Failure.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Face.hxx>
#include <gp_Ax1.hxx>
#include <gp_Ax2.hxx>
#include <gp_Cone.hxx>
#include <gp_Cylinder.hxx>
#include <gp_Pln.hxx>
#include <gp_Sphere.hxx>
#include <gp_Torus.hxx>
#include <gp_Trsf.hxx>

#include <Eigen/Eigenvalues>
#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <iterator>
#include <limits>
#include <memory>
#include <numbers>
#include <optional>
#include <utility>
#include <variant>
#include <vector>

namespace fem::geom {

namespace {

constexpr double kTurn = 2.0 * std::numbers::pi;
constexpr double kInfinity = std::numeric_limits<double>::infinity();

gp_Pnt pointOf(const Vec3& p)
{
    return {p.x(), p.y(), p.z()};
}

gp_Dir directionOf(const Vec3& v)
{
    const Vec3 u = v.normalized();
    return {u.x(), u.y(), u.z()};
}

Vec3 vecOf(const gp_Pnt& p)
{
    return {p.X(), p.Y(), p.Z()};
}

Vec3 vecOf(const gp_Vec& v)
{
    return {v.X(), v.Y(), v.Z()};
}

Vec3 vecOf(const gp_Dir& d)
{
    return {d.X(), d.Y(), d.Z()};
}

std::size_t at(int index)
{
    return static_cast<std::size_t>(index);
}

struct Axis
{
    Vec3 point = Vec3::Zero();
    Vec3 direction = Vec3::UnitZ();
};

// --- The solid as the recognition sees it --------------------------------------

struct EdgeOfFace
{
    int edge = -1;
    bool reversed = false; // against the surface of the face (taken forward)
};

struct FaceData
{
    enum class Kind : std::uint8_t { Plane, Sphere, Curved };

    TopoDS_Face face;
    BRepAdaptor_Surface surface;
    Kind kind = Kind::Curved;
    Vec3 point = Vec3::Zero();   // Plane: on it; Sphere: the centre
    Vec3 normal = Vec3::UnitZ(); // Plane: out of the solid
    double radius = 0.0;         // Sphere
    std::vector<Axis> tangents;  // Sphere, Curved: points, and the normals there
    std::vector<EdgeOfFace> edges;
};

struct EdgeData
{
    TopoDS_Edge edge;
    occ::handle<Geom_Curve> curve;
    double first = 0.0;
    double last = 0.0;
    std::vector<Vec3> samples; // the ends included
    std::vector<int> faces;    // only one: a seam of it

    [[nodiscard]] bool seam() const { return faces.size() == 1; }
};

struct SolidData
{
    std::vector<FaceData> faces; // in the order of solidMesh
    std::vector<EdgeData> edges; // without the degenerate ones
    std::vector<Axis> axes;      // of the surfaces: the candidates for a revolution
    Vec3 center = Vec3::Zero();
    double diagonal = 0.0;
    double tolerance = 0.0;               // for points that are the same
    double loose = 0.0;                   // for surfaces and edges that follow a motion
    mutable std::optional<double> volume; // made when first asked for
};

std::pair<Vec3, Vec3> pointAndNormal(const BRepAdaptor_Surface& surface, double u, double v)
{
    gp_Pnt p;
    gp_Vec du;
    gp_Vec dv;
    surface.D1(u, v, p, du, dv);
    const Vec3 n = vecOf(du).cross(vecOf(dv));
    // At a pole there is none.
    const double size = vecOf(du).norm() * vecOf(dv).norm();
    return {vecOf(p), n.norm() > 1e-12 * size ? Vec3(n.normalized()) : Vec3::Zero()};
}

void addAxis(std::vector<Axis>& axes, const gp_Ax1& axis)
{
    axes.push_back({.point = vecOf(axis.Location()), .direction = vecOf(axis.Direction())});
}

// The kind of an analytic surface, with its axis; false for the others.
bool classify(const GeomAdaptor_Surface& surface, FaceData& face, std::vector<Axis>& axes)
{
    switch (surface.GetType()) {
    case GeomAbs_Plane:
        face.kind = FaceData::Kind::Plane;
        return true;
    case GeomAbs_Sphere:
        face.kind = FaceData::Kind::Sphere;
        face.point = vecOf(surface.Sphere().Location());
        face.radius = surface.Sphere().Radius();
        addAxis(axes, surface.Sphere().Position().Axis());
        return true;
    case GeomAbs_Cylinder:
        addAxis(axes, surface.Cylinder().Axis());
        return true;
    case GeomAbs_Cone:
        addAxis(axes, surface.Cone().Axis());
        return true;
    case GeomAbs_Torus:
        addAxis(axes, surface.Torus().Axis());
        return true;
    case GeomAbs_SurfaceOfRevolution:
        addAxis(axes, surface.AxeOfRevolution());
        return true;
    default:
        return false;
    }
}

// The axis of a surface of revolution known by its normals n at the points
// p: a turn about the axis moves no point along its normal, d . (p x n) + m .
// n = 0, with m = a x d for the direction d of the axis and a point a of it.
// The solutions are the motions that keep the surface: one, or two for a
// cylinder, with the translation along it. nullopt for the others.
std::optional<Axis> axisOf(const std::vector<Axis>& tangents)
{
    Vec3 center = Vec3::Zero();
    for (const Axis& there : tangents) {
        center += there.point / static_cast<double>(tangents.size());
    }
    double size = 0.0;
    for (const Axis& there : tangents) {
        size = std::max(size, (there.point - center).norm());
    }
    using Vec6 = Eigen::Matrix<double, 6, 1>;
    Eigen::Matrix<double, 6, 6> sum = Eigen::Matrix<double, 6, 6>::Zero();
    for (const Axis& there : tangents) {
        Vec6 row;
        row << ((there.point - center) / size).cross(there.direction), there.direction;
        sum += row * row.transpose() / static_cast<double>(tangents.size());
    }
    const Eigen::SelfAdjointEigenSolver<Eigen::Matrix<double, 6, 6>> solver(sum);
    constexpr double kNone = 1e-10; // the square of a relative 1e-5
    int kept = 0;
    while (kept < 6 && solver.eigenvalues()(kept) <= kNone) {
        ++kept;
    }
    if (kept < 1 || kept > 2) {
        return std::nullopt;
    }
    // Of the two, the one that turns the most; its slide along d is left out.
    Vec6 motion = solver.eigenvectors().col(0);
    if (kept == 2) {
        const Vec6 other = solver.eigenvectors().col(1);
        const Eigen::Matrix<double, 3, 2> turns =
            (Eigen::Matrix<double, 3, 2>() << motion.head<3>(), other.head<3>()).finished();
        const Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> most(turns.transpose() * turns);
        const Eigen::Vector2d mix = most.eigenvectors().col(1);
        motion = mix.x() * motion + mix.y() * other;
    }
    const Vec3 d = motion.head<3>();
    if (!(d.norm() > 1e-3)) {
        return std::nullopt; // a translation only
    }
    return Axis{.point = center + size * d.cross(motion.tail<3>()) / d.squaredNorm(),
                .direction = d.normalized()};
}

FaceData faceData(const TopoDS_Face& face, double tolerance, std::vector<Axis>& axes)
{
    FaceData out;
    out.face = face;
    out.surface.Initialize(face, false);
    double u0 = 0.0;
    double u1 = 0.0;
    double v0 = 0.0;
    double v1 = 0.0;
    BRepTools::UVBounds(face, u0, u1, v0, v1);
    const occ::handle<Geom_Surface> surface = BRep_Tool::Surface(face);
    bool known = classify(GeomAdaptor_Surface(surface), out, axes);
    if (!known) {
        // A plane, a cylinder... written in another way.
        if (GeomLib_IsPlanarSurface(surface, tolerance).IsPlanar()) {
            out.kind = FaceData::Kind::Plane;
        } else {
            GeomConvert_SurfToAnaSurf converter(surface);
            const occ::handle<Geom_Surface> same =
                converter.ConvertToAnalytical(tolerance, u0, u1, v0, v1);
            known = !same.IsNull() && classify(GeomAdaptor_Surface(same), out, axes);
        }
    }
    if (out.kind == FaceData::Kind::Plane) {
        const auto [p, n] = pointAndNormal(out.surface, (u0 + u1) / 2.0, (v0 + v1) / 2.0);
        out.point = p;
        out.normal = face.Orientation() == TopAbs_REVERSED ? Vec3(-n) : n;
        return out;
    }
    const bool free = out.surface.GetType() == GeomAbs_BSplineSurface ||
                      out.surface.GetType() == GeomAbs_BezierSurface ||
                      out.surface.GetType() == GeomAbs_OtherSurface;
    const int grid = free ? 9 : 5;
    for (int i = 0; i < grid; ++i) {
        for (int j = 0; j < grid; ++j) {
            const auto [p, n] = pointAndNormal(out.surface, u0 + (u1 - u0) * (i + 0.5) / grid,
                                               v0 + (v1 - v0) * (j + 0.5) / grid);
            out.tangents.push_back({.point = p, .direction = n});
        }
    }
    if (!known) {
        if (const auto axis = axisOf(out.tangents)) {
            axes.push_back(*axis);
        }
    }
    return out;
}

// nullopt when some edge has no curve or more than two faces.
std::optional<SolidData> dataOf(const TopoDS_Solid& solid, const Box& box)
{
    SolidData out;
    out.center = (box.min + box.max) / 2.0;
    out.diagonal = (box.max - box.min).norm();
    detail::ShapeMap edges;
    TopExp::MapShapes(solid, TopAbs_EDGE, edges);
    double widest = 0.0; // of the tolerances that the shape gives itself
    for (int i = 1; i <= edges.Extent(); ++i) {
        widest = std::max(widest, BRep_Tool::Tolerance(TopoDS::Edge(edges(i))));
    }
    out.tolerance = std::max({1e-7 * out.diagonal, 2.0 * Precision::Confusion(),
                              std::min(2.0 * widest, 1e-5 * out.diagonal)});
    out.loose = std::max(1e-6 * out.diagonal, out.tolerance);

    std::vector<int> indexOf(at(edges.Extent()) + 1, -1);
    for (int i = 1; i <= edges.Extent(); ++i) {
        const TopoDS_Edge& edge = TopoDS::Edge(edges(i));
        if (BRep_Tool::Degenerated(edge)) {
            continue;
        }
        EdgeData data;
        data.edge = edge;
        data.curve = BRep_Tool::Curve(edge, data.first, data.last);
        if (data.curve.IsNull()) {
            return std::nullopt;
        }
        const bool straight =
            GeomAdaptor_Curve(data.curve, data.first, data.last).GetType() == GeomAbs_Line;
        const int count = straight ? 2 : 16;
        for (int k = 0; k <= count; ++k) {
            const double t =
                k == count ? data.last : data.first + (data.last - data.first) * k / count;
            data.samples.push_back(vecOf(data.curve->Value(t)));
        }
        indexOf[at(i)] = static_cast<int>(out.edges.size());
        out.edges.push_back(std::move(data));
    }
    // The order of solidMesh (SolidShape::mesh).
    for (TopExp_Explorer it(solid, TopAbs_FACE); it.More(); it.Next()) {
        const TopoDS_Face& face = TopoDS::Face(it.Current());
        const int index = static_cast<int>(out.faces.size());
        FaceData data = faceData(face, out.tolerance, out.axes);
        for (TopExp_Explorer e(face.Oriented(TopAbs_FORWARD), TopAbs_EDGE); e.More(); e.Next()) {
            const int edge = indexOf[at(edges.FindIndex(e.Current()))];
            if (edge < 0) {
                continue;
            }
            data.edges.push_back(
                {.edge = edge, .reversed = e.Current().Orientation() == TopAbs_REVERSED});
            std::vector<int>& beside = out.edges[at(edge)].faces;
            if (std::ranges::find(beside, index) == beside.end()) {
                beside.push_back(index);
            }
            if (beside.size() > 2) {
                return std::nullopt;
            }
        }
        out.faces.push_back(std::move(data));
    }
    return out;
}

// The volume alone, within 1e-8: solidSummary asks for much more (all the
// moments and the surface), and can take minutes on a surface of revolution.
double volumeOf(const TopoDS_Solid& shape, const SolidData& solid)
{
    if (std::ranges::all_of(
            solid.faces, [](const FaceData& face) { return face.kind == FaceData::Kind::Plane; })) {
        // A polyhedron: the pyramids from the centre to the faces, whose
        // vector areas come from their edges.
        double volume = 0.0;
        for (const FaceData& face : solid.faces) {
            Vec3 area = Vec3::Zero();
            for (const EdgeOfFace& entry : face.edges) {
                const std::vector<Vec3>& along = solid.edges[at(entry.edge)].samples;
                const Vec3 part =
                    (along.front() - solid.center).cross(along.back() - solid.center) / 2.0;
                area += entry.reversed ? Vec3(-part) : part;
            }
            const double sign = face.face.Orientation() == TopAbs_REVERSED ? -1.0 : 1.0;
            volume += sign * area.dot(face.point - solid.center) / 3.0;
        }
        return volume;
    }
    gp_Trsf toward; // about the origin, where the integrals keep their digits
    toward.SetTranslation(gp_Vec(-solid.center.x(), -solid.center.y(), -solid.center.z()));
    GProp_GProps properties;
    constexpr double kAccuracy = 1e-8;
    BRepGProp::VolumeProperties(BRepBuilderAPI_Transform(shape, toward, true).Shape(), properties,
                                kAccuracy, true);
    return properties.Mass();
}

// --- A motion --------------------------------------------------------------------

// The motion of a candidate: where a point is along it, and where it was at
// the start.
struct Motion
{
    SweepShape sweep;           // the kind, the vector or the axis, the angle, section.normal
    Vec3 origin = Vec3::Zero(); // on the plane of the section
    Vec3 out = Vec3::UnitX();   // Revolution: in that plane, away from the axis

    [[nodiscard]] bool turns() const { return sweep.kind == SweepKind::Revolution; }
    [[nodiscard]] double radius(const Vec3& p) const
    {
        const Vec3 offset = p - sweep.axisPoint;
        return (offset - offset.dot(sweep.axisDirection) * sweep.axisDirection).norm();
    }
    // About the axis from the plane of the section, from -gap on, where gap
    // is half of what the turn leaves out.
    [[nodiscard]] double angleOf(const Vec3& p) const
    {
        const Vec3 offset = p - sweep.axisPoint;
        const double angle = std::atan2(offset.dot(sweep.section.normal), offset.dot(out));
        const double gap = sweep.fullTurn() ? 0.0 : (kTurn - sweep.angle) / 2.0;
        return angle < -gap ? angle + kTurn : angle;
    }
    [[nodiscard]] double fraction(const Vec3& p) const
    {
        if (turns()) {
            return angleOf(p) / sweep.angle;
        }
        return (p - origin).dot(sweep.section.normal) / sweep.vector.dot(sweep.section.normal);
    }
    [[nodiscard]] Vec3 toStart(const Vec3& p) const
    {
        if (!turns()) {
            return p - fraction(p) * sweep.vector;
        }
        const Vec3 offset = p - sweep.axisPoint;
        return sweep.axisPoint + offset.dot(sweep.axisDirection) * sweep.axisDirection +
               radius(p) * out;
    }
    // How far a whole sweep takes p.
    [[nodiscard]] double travel(const Vec3& p) const
    {
        return turns() ? radius(p) * sweep.angle : sweep.vector.norm();
    }
    [[nodiscard]] Vec3 velocity(const Vec3& p) const
    {
        return turns() ? Vec3(sweep.axisDirection.cross(p - sweep.axisPoint)) : sweep.vector;
    }
};

// Whether the surface of a face follows the motion: it is a wall.
bool follows(const FaceData& face, const Motion& motion, const SolidData& solid)
{
    if (face.kind == FaceData::Kind::Plane) {
        const double off =
            motion.turns() ? face.normal.cross(motion.sweep.axisDirection).norm() * solid.diagonal
                           : std::abs(face.normal.dot(motion.sweep.vector));
        return off <= solid.loose;
    }
    return std::ranges::all_of(face.tangents, [&](const Axis& there) {
        return std::abs(there.direction.dot(motion.velocity(there.point))) <= solid.loose;
    });
}

// A piece of an edge that crosses the motion at one fraction: there one wall
// ends and the next one starts.
struct Cut
{
    int edge = -1;
    double first = 0.0;
    double last = 0.0;
    double fraction = 0.0;
    int before = -1;
    int after = -1;
};

// The edges of the walls under a motion.
struct WallEdges
{
    std::vector<Cut> cuts;
    std::vector<Vec3> ridges;   // the starts of the edges along the motion
    std::vector<Cut> meridians; // Revolution: the cuts, and the seams like them
};

// The parameters where the edge meets the axis inside it (a diameter of a
// disk, a circle through both poles).
std::vector<double> axisCrossings(const EdgeData& edge, const Motion& motion, double tolerance)
{
    std::vector<double> out;
    if (!motion.turns()) {
        return out;
    }
    const Vec3 farthest = *std::ranges::max_element(
        edge.samples, {}, [&](const Vec3& p) { return motion.radius(p); });
    const Vec3 offset = farthest - motion.sweep.axisPoint;
    const Vec3 d = motion.sweep.axisDirection;
    const Vec3 side = (offset - offset.dot(d) * d).normalized();
    const auto across = [&](double t) {
        return (vecOf(edge.curve->Value(t)) - motion.sweep.axisPoint).dot(side);
    };
    constexpr int kSteps = 16;
    const double step = (edge.last - edge.first) / kSteps;
    for (int k = 0; k < kSteps; ++k) {
        double lo = edge.first + k * step;
        double hi = lo + step;
        const double a = across(lo);
        const double b = across(hi);
        double crossing = lo;
        if (std::abs(a) <= tolerance) {
            if (k == 0) {
                continue; // an end on the axis
            }
        } else if (std::abs(b) > tolerance && (a > 0.0) != (b > 0.0)) {
            for (int i = 0; i < 60; ++i) {
                const double mid = (lo + hi) / 2.0;
                ((across(mid) > 0.0) == (a > 0.0) ? lo : hi) = mid;
            }
            crossing = (lo + hi) / 2.0;
        } else {
            continue;
        }
        if (motion.radius(vecOf(edge.curve->Value(crossing))) <= tolerance) {
            out.push_back(crossing);
        }
    }
    return out;
}

// Whether the inside of `face`, beside `edge` at `t`, is ahead in the motion.
bool ahead(const SolidData& solid, int face, int edge, double t, const Motion& motion)
{
    const FaceData& of = solid.faces[at(face)];
    const auto entry = std::ranges::find(of.edges, edge, &EdgeOfFace::edge);
    double first = 0.0;
    double last = 0.0;
    const occ::handle<Geom2d_Curve> curve = BRep_Tool::CurveOnSurface(
        solid.edges[at(edge)].edge, TopoDS::Face(of.face.Oriented(TopAbs_FORWARD)), first, last);
    if (curve.IsNull() || entry == of.edges.end()) {
        throw Standard_Failure("sweep: an edge without a curve on its face");
    }
    gp_Pnt2d uv;
    gp_Vec2d along;
    curve->D1(t, uv, along);
    gp_Pnt p;
    gp_Vec du;
    gp_Vec dv;
    of.surface.D1(uv.X(), uv.Y(), p, du, dv);
    // To the left of the edge walked in its sense, in the plane of u and v.
    const Vec3 inward = -along.Y() * vecOf(du) + along.X() * vecOf(dv);
    return (inward.dot(motion.velocity(vecOf(p))) > 0.0) != entry->reversed;
}

// The piece of an edge as a cut, but for its faces: nullopt when it does not
// stay at one fraction; `any` is false when it is too near the axis to tell.
std::optional<Cut> cutOf(const EdgeData& edge, double first, double last, const Motion& motion,
                         double tolerance, bool& any)
{
    constexpr int kCount = 8;
    double low = kInfinity;
    double high = -kInfinity;
    double reach = 0.0; // the largest travel
    std::optional<double> base;
    for (int i = 0; i <= kCount; ++i) {
        const Vec3 p = vecOf(edge.curve->Value(first + (last - first) * i / kCount));
        if (motion.turns() && motion.radius(p) <= 1e3 * tolerance) {
            continue; // the angle says nothing so near the axis
        }
        double fraction = motion.fraction(p);
        if (!base) {
            base = fraction;
        }
        if (motion.sweep.fullTurn()) {
            // Beside the first one, also across the start.
            fraction = *base + std::remainder(fraction - *base, 1.0);
        }
        low = std::min(low, fraction);
        high = std::max(high, fraction);
        reach = std::max(reach, motion.travel(p));
    }
    any = base.has_value();
    if (!any || (high - low) * reach > tolerance) {
        return std::nullopt;
    }
    Cut cut{.first = first, .last = last, .fraction = (low + high) / 2.0};
    if (std::abs(cut.fraction) * reach <= tolerance ||
        (motion.sweep.fullTurn() && std::abs(1.0 - cut.fraction) * reach <= tolerance)) {
        cut.fraction = 0.0;
    }
    return cut;
}

// Sorts the edges between the walls; false when one neither follows the
// motion nor crosses it at one fraction. `start` and `end`: the planar faces
// of the ends (-1: a whole turn).
bool sortEdges(const SolidData& solid, const Motion& motion, int start, int end, WallEdges& out)
{
    const double tol = solid.loose;
    for (std::size_t e = 0; e < solid.edges.size(); ++e) {
        const EdgeData& edge = solid.edges[e];
        if (std::ranges::any_of(edge.faces, [&](int f) { return f == start || f == end; }) ||
            (edge.seam() && !motion.turns())) {
            continue;
        }
        if (motion.turns() && std::ranges::all_of(edge.samples, [&](const Vec3& p) {
                return motion.radius(p) <= tol;
            })) {
            return false; // two walls that meet on the axis
        }
        const Vec3 first = motion.toStart(edge.samples.front());
        if (std::ranges::all_of(edge.samples, [&](const Vec3& p) {
                return (motion.toStart(p) - first).norm() <= tol;
            })) {
            // One that leaves the start is at a vertex of the section.
            const bool leaves = start >= 0 && std::ranges::any_of(edge.samples, [&](const Vec3& p) {
                                    return std::abs(motion.fraction(p)) * motion.travel(p) <= tol;
                                });
            if (!edge.seam() && !leaves) {
                out.ridges.push_back(first);
            }
            continue;
        }
        std::vector<double> ends = axisCrossings(edge, motion, tol);
        ends.insert(ends.begin(), edge.first);
        ends.push_back(edge.last);
        for (std::size_t k = 0; k + 1 < ends.size(); ++k) {
            bool any = false;
            auto cut = cutOf(edge, ends[k], ends[k + 1], motion, tol, any);
            if (!cut) {
                if (!any || edge.seam()) {
                    continue; // tiny; or the seam of a sphere about another axis
                }
                return false;
            }
            cut->edge = static_cast<int>(e);
            if (!edge.seam()) {
                const double middle = (cut->first + cut->last) / 2.0;
                const bool one = ahead(solid, edge.faces[0], cut->edge, middle, motion);
                const bool two = ahead(solid, edge.faces[1], cut->edge, middle, motion);
                if (one == two) {
                    return false;
                }
                cut->after = edge.faces[one ? 0 : 1];
                cut->before = edge.faces[one ? 1 : 0];
                out.cuts.push_back(*cut);
            }
            out.meridians.push_back(*cut);
        }
    }
    return true;
}

// --- The section -----------------------------------------------------------------

// A piece of the boundary of the section, before the loops are made.
struct Piece
{
    occ::handle<Geom_Curve> curve;
    double first = 0.0;
    double last = 0.0;
    int face = -1; // the wall it makes at the start of the motion; -1: the axis

    [[nodiscard]] Vec3 on(double t) const { return vecOf(curve->Value(t)); }
    [[nodiscard]] Vec3 begin() const { return on(first); }
    [[nodiscard]] Vec3 end() const { return on(last); }
    [[nodiscard]] Vec3 middle() const { return on((first + last) / 2.0); }
};

Piece pieceOf(const occ::handle<Geom_Curve>& curve, double first, double last, int face)
{
    Piece out;
    out.curve = curve;
    out.first = first;
    out.last = last;
    out.face = face;
    return out;
}

Piece linePiece(const Vec3& a, const Vec3& b, int face)
{
    const occ::handle<Geom_Curve> line = new Geom_Line(pointOf(a), directionOf(b - a));
    return pieceOf(line, 0.0, (b - a).norm(), face);
}

// The parameter of the point of the curve over [first, last] nearest to p,
// and its distance.
std::pair<double, double> nearestOn(const occ::handle<Geom_Curve>& curve, double first, double last,
                                    const Vec3& p)
{
    std::pair<double, double> best{first, (vecOf(curve->Value(first)) - p).norm()};
    const double atLast = (vecOf(curve->Value(last)) - p).norm();
    if (atLast < best.second) {
        best = {last, atLast};
    }
    const GeomAPI_ProjectPointOnCurve projection(pointOf(p), curve, first, last);
    if (projection.NbPoints() > 0 && projection.LowerDistance() < best.second) {
        best = {projection.LowerDistanceParameter(), projection.LowerDistance()};
    }
    return best;
}

// The pieces cut at the points that fall inside them.
std::vector<Piece> split(const std::vector<Piece>& pieces, const std::vector<Vec3>& points,
                         double tolerance)
{
    if (points.empty()) {
        return pieces;
    }
    std::vector<Piece> out;
    for (const Piece& piece : pieces) {
        std::vector<double> cuts;
        for (const Vec3& p : points) {
            if ((p - piece.begin()).norm() <= tolerance || (p - piece.end()).norm() <= tolerance) {
                continue;
            }
            const auto [t, distance] = nearestOn(piece.curve, piece.first, piece.last, p);
            if (distance <= tolerance) {
                cuts.push_back(t);
            }
        }
        std::ranges::sort(cuts);
        Piece rest = piece;
        for (const double t : cuts) {
            if (rest.first != piece.first && (rest.on(t) - rest.begin()).norm() <= tolerance) {
                continue; // the same point again
            }
            out.push_back(pieceOf(piece.curve, rest.first, t, piece.face));
            rest.first = t;
        }
        out.push_back(rest);
    }
    return out;
}

// The curve of a piece for the drawing, in its sense: a line, a circle or an
// ellipse written as a spline is one again, and a spline of a degree that the
// drawing does not have is brought down to 5.
std::optional<EdgeShape> shapeOf(const Piece& given, double tolerance)
{
    Piece piece = given;
    const auto kind = GeomAdaptor_Curve(piece.curve, piece.first, piece.last).GetType();
    if (kind != GeomAbs_Line && kind != GeomAbs_Circle && kind != GeomAbs_Ellipse) {
        occ::handle<Geom_Curve> same;
        double first = 0.0;
        double last = 0.0;
        GeomConvert_CurveToAnaCurve converter(piece.curve);
        if (converter.ConvertToAnalytical(tolerance, same, piece.first, piece.last, first, last) &&
            !same.IsNull() && first < last) {
            const Piece found = pieceOf(same, first, last, piece.face);
            if ((found.begin() - piece.begin()).norm() <= tolerance &&
                (found.end() - piece.end()).norm() <= tolerance) {
                piece = found;
            }
        }
    }
    // A whole period, but for the rounding of its ends, is taken as the curve
    // itself: the kernel could fold the range into nothing.
    const bool whole = piece.curve->IsPeriodic() &&
                       std::abs(piece.last - piece.first - piece.curve->Period()) <= 1e-9;
    auto shape = detail::edgeShapeOf(
        whole ? BRepBuilderAPI_MakeEdge(piece.curve).Edge()
              : BRepBuilderAPI_MakeEdge(piece.curve, piece.first, piece.last).Edge());
    constexpr int kDegree = 5; // the largest of NurbsCurve
    if (const auto* spline = shape ? std::get_if<SplineEntity>(&*shape) : nullptr;
        spline != nullptr && spline->degree > kDegree) {
        constexpr int kSegments = 1000;
        const GeomConvert_ApproxCurve lower(
            new Geom_TrimmedCurve(piece.curve, piece.first, piece.last), tolerance, GeomAbs_C1,
            kSegments, kDegree);
        if (!lower.IsDone() || !lower.HasResult()) {
            return std::nullopt;
        }
        shape = detail::edgeShapeOf(BRepBuilderAPI_MakeEdge(lower.Curve()).Edge());
    }
    return shape;
}

struct Section
{
    std::vector<RegionLoop> loops;
    std::vector<std::vector<Piece>> pieces; // of the edges
};

// Adds the loops of the pieces, joined where their ends coincide; false when
// an end is left alone or more than two meet.
bool chain(const std::vector<Piece>& pieces, double tolerance, Section& out)
{
    std::vector<Vec3> nodes;
    // Per node, the ends that meet there: 2 k the start of the piece k, 2 k +
    // 1 its end.
    std::vector<std::vector<std::size_t>> meeting;
    std::vector<std::size_t> nodeOf(2 * pieces.size());
    for (std::size_t end = 0; end < nodeOf.size(); ++end) {
        const Vec3 p = end % 2 == 0 ? pieces[end / 2].begin() : pieces[end / 2].end();
        const auto known = std::ranges::find_if(
            nodes, [&](const Vec3& node) { return (node - p).norm() <= tolerance; });
        nodeOf[end] = static_cast<std::size_t>(std::distance(nodes.begin(), known));
        if (known == nodes.end()) {
            nodes.push_back(p);
            meeting.emplace_back();
        }
        meeting[nodeOf[end]].push_back(end);
    }
    if (std::ranges::any_of(meeting, [](const auto& ends) { return ends.size() != 2; })) {
        return false;
    }
    std::vector<bool> used(pieces.size(), false);
    for (std::size_t k = 0; k < pieces.size(); ++k) {
        if (used[k]) {
            continue;
        }
        RegionLoop loop;
        std::vector<Piece> of;
        std::size_t entry = 2 * k;
        while (!used[entry / 2]) {
            const Piece& piece = pieces[entry / 2];
            used[entry / 2] = true;
            const bool reversed = entry % 2 == 1;
            const auto shape = shapeOf(piece, tolerance);
            if (!shape) {
                return false;
            }
            loop.push_back({.shape = *shape, .reversed = reversed});
            of.push_back(piece);
            const std::size_t exit = reversed ? entry - 1 : entry + 1;
            const auto& there = meeting[nodeOf[exit]];
            entry = there[0] == exit ? there[1] : there[0];
        }
        out.loops.push_back(std::move(loop));
        out.pieces.push_back(std::move(of));
    }
    return true;
}

// The outer loop first and counterclockwise about the normal, the holes
// clockwise.
void orient(Section& section, const Vec3& normal)
{
    const PlaneFrame axes = planeFrame(normal);
    const Vec3 origin = section.pieces.front().front().begin();
    std::vector<double> areas;
    for (const RegionLoop& loop : section.loops) {
        const RegionEntity alone{.normal = normal, .loops = {loop}};
        areas.push_back(detail::sectionMoments(alone, origin, axes).area);
    }
    std::size_t outer = 0;
    for (std::size_t i = 1; i < areas.size(); ++i) {
        if (std::abs(areas[i]) > std::abs(areas[outer])) {
            outer = i;
        }
    }
    for (std::size_t i = 0; i < areas.size(); ++i) {
        if ((areas[i] > 0.0) != (i == outer)) {
            reverseLoop(section.loops[i]);
            std::ranges::reverse(section.pieces[i]);
        }
    }
    if (outer != 0) {
        std::swap(section.loops[0], section.loops[outer]);
        std::swap(section.pieces[0], section.pieces[outer]);
    }
}

// The section on the planar face of the start: its loops, cut where walls
// that do not reach it change.
std::optional<Section> sectionOfFace(const SolidData& solid, int face,
                                     const std::vector<Vec3>& ridges)
{
    const FaceData& of = solid.faces[at(face)];
    Section out;
    for (TopExp_Explorer w(of.face, TopAbs_WIRE); w.More(); w.Next()) {
        std::vector<Piece> pieces;
        for (TopExp_Explorer e(w.Current(), TopAbs_EDGE); e.More(); e.Next()) {
            const auto entry = std::ranges::find_if(of.edges, [&](const EdgeOfFace& o) {
                return solid.edges[at(o.edge)].edge.IsSame(e.Current());
            });
            if (entry == of.edges.end()) {
                continue; // degenerate
            }
            const EdgeData& edge = solid.edges[at(entry->edge)];
            if (edge.seam()) {
                return std::nullopt;
            }
            pieces.push_back(pieceOf(edge.curve, edge.first, edge.last,
                                     edge.faces[edge.faces[0] == face ? 1 : 0]));
        }
        if (!chain(split(pieces, ridges, solid.loose), solid.tolerance, out)) {
            return std::nullopt;
        }
    }
    if (out.loops.empty()) {
        return std::nullopt;
    }
    return out;
}

// The profile that a face of a whole turn leaves on the half plane of the
// section. Every point of the profile of a curved face is on one of its
// meridian edges, taken there by the motion; that of a plane or a sphere
// runs between the extremes of its boundary, or to the axis.
void addProfile(const SolidData& solid, int index, const Motion& motion, const WallEdges& walls,
                std::vector<Piece>& out)
{
    const FaceData& face = solid.faces[at(index)];
    const Vec3 d = motion.sweep.axisDirection;
    if (face.kind == FaceData::Kind::Curved) {
        for (const Cut& cut : walls.meridians) {
            const EdgeData& edge = solid.edges[at(cut.edge)];
            if (std::ranges::find(edge.faces, index) == edge.faces.end()) {
                continue;
            }
            occ::handle<Geom_Curve> curve = edge.curve;
            if (cut.fraction != 0.0) {
                gp_Trsf turn;
                turn.SetRotation(gp_Ax1(pointOf(motion.sweep.axisPoint), directionOf(d)),
                                 -cut.fraction * motion.sweep.angle);
                curve = occ::handle<Geom_Curve>::DownCast(curve->Transformed(turn));
            }
            out.push_back(pieceOf(curve, cut.first, cut.last, index));
        }
        return;
    }
    // Along the distance to the axis on a plane; the angle from d on a sphere.
    const bool flat = face.kind == FaceData::Kind::Plane;
    const Vec3 foot =
        flat ? Vec3(motion.sweep.axisPoint + (face.point - motion.sweep.axisPoint).dot(d) * d)
             : face.point;
    double low = kInfinity;
    double high = -kInfinity;
    for (const EdgeOfFace& entry : face.edges) {
        for (const Vec3& p : solid.edges[at(entry.edge)].samples) {
            const double x =
                flat ? motion.radius(p) : std::atan2(motion.radius(p), (p - foot).dot(d));
            low = std::min(low, x);
            high = std::max(high, x);
        }
    }
    // The classifier of points (BRepClass) takes the nearest point of the
    // face for one that is off it, so the parameters are found first.
    ShapeAnalysis_Surface surface(BRep_Tool::Surface(face.face));
    const double inUv = std::max(face.surface.UResolution(solid.tolerance),
                                 face.surface.VResolution(solid.tolerance));
    const BRepTopAdaptor_FClass2d classifier(face.face, inUv);
    const auto holds = [&](const Vec3& p) {
        const gp_Pnt2d uv = surface.ValueOfUV(pointOf(p), solid.tolerance);
        return (vecOf(face.surface.Value(uv.X(), uv.Y())) - p).norm() <= solid.loose &&
               classifier.Perform(uv) != TopAbs_OUT;
    };
    if (flat) {
        if (holds(foot)) {
            low = 0.0;
        }
        out.push_back(linePiece(foot + low * motion.out, foot + high * motion.out, index));
        return;
    }
    if (holds(foot + face.radius * d)) {
        low = 0.0;
    }
    if (holds(foot - face.radius * d)) {
        high = std::numbers::pi;
    }
    if (!(low < high)) {
        return; // the loops will not close
    }
    const gp_Ax2 axes(pointOf(foot), directionOf(motion.sweep.section.normal), directionOf(d));
    const occ::handle<Geom_Curve> meridian = new Geom_Circle(axes, face.radius);
    out.push_back(pieceOf(meridian, low, high, index));
}

std::optional<Section> sectionOfTurn(const SolidData& solid, const Motion& motion,
                                     const WallEdges& walls)
{
    const double tol = solid.loose;
    std::vector<Piece> all;
    for (std::size_t f = 0; f < solid.faces.size(); ++f) {
        addProfile(solid, static_cast<int>(f), motion, walls, all);
    }
    std::vector<Vec3> points = walls.ridges;
    for (const Piece& piece : all) {
        points.push_back(piece.begin());
        points.push_back(piece.end());
    }
    // The faces beside a cut give the same piece again.
    std::vector<Piece> pieces;
    for (const Piece& piece : split(all, points, tol)) {
        const Vec3 a = piece.begin();
        const Vec3 b = piece.end();
        const Vec3 m = piece.middle();
        if ((a - b).norm() <= tol && (a - m).norm() <= tol) {
            continue;
        }
        const bool repeated = std::ranges::any_of(pieces, [&](const Piece& other) {
            const Vec3 c = other.begin();
            const Vec3 e = other.end();
            const bool ends = std::max((a - c).norm(), (b - e).norm()) <= 2.0 * tol ||
                              std::max((a - e).norm(), (b - c).norm()) <= 2.0 * tol;
            return ends && nearestOn(other.curve, other.first, other.last, m).second <= 2.0 * tol;
        });
        if (!repeated) {
            pieces.push_back(piece);
        }
    }
    // The profile is closed along the axis, between the points where it
    // reaches it, in pairs.
    std::vector<std::pair<double, Vec3>> onAxis;
    for (const Piece& piece : pieces) {
        for (const Vec3& p : {piece.begin(), piece.end()}) {
            if (motion.radius(p) <= tol) {
                onAxis.emplace_back((p - motion.sweep.axisPoint).dot(motion.sweep.axisDirection),
                                    p);
            }
        }
    }
    std::ranges::sort(onAxis, {}, [](const auto& p) { return p.first; });
    if (onAxis.size() % 2 != 0) {
        return std::nullopt;
    }
    for (std::size_t k = 0; k < onAxis.size(); k += 2) {
        if (onAxis[k + 1].first - onAxis[k].first <= 2.0 * tol) {
            return std::nullopt;
        }
        pieces.push_back(linePiece(onAxis[k].second, onAxis[k + 1].second, -1));
    }
    Section out;
    if (pieces.empty() || !chain(pieces, 2.0 * tol, out)) {
        return std::nullopt;
    }
    return out;
}

// --- The walls and the checks -----------------------------------------------------

// The faces that `piece` makes, one after the other; nullopt when they do
// not follow one another.
std::optional<SweepWall> wallOf(const SolidData& solid, const Motion& motion,
                                const WallEdges& walls, const Piece& piece)
{
    SweepWall out;
    const Vec3 middle = piece.middle();
    if (motion.turns() && motion.radius(middle) <= solid.loose &&
        motion.radius(piece.begin()) <= solid.loose && motion.radius(piece.end()) <= solid.loose) {
        return out;
    }
    std::vector<const Cut*> here;
    for (const Cut& cut : walls.cuts) {
        const Vec3 there = sweepPoint(motion.sweep, middle, cut.fraction);
        if (nearestOn(solid.edges[at(cut.edge)].curve, cut.first, cut.last, there).second <=
            2.0 * solid.loose) {
            here.push_back(&cut);
        }
    }
    std::ranges::stable_sort(here, {}, &Cut::fraction);
    int face = piece.face;
    if (motion.sweep.fullTurn() && !here.empty()) {
        // The one that comes round to the start.
        face = here.back()->after;
    }
    double from = 0.0;
    for (const Cut* cut : here) {
        if (cut->before != face || (cut->fraction <= from && cut != here.front())) {
            return std::nullopt;
        }
        if (cut->fraction > from) {
            out.parts.push_back({.face = face, .from = from, .to = cut->fraction});
        }
        from = cut->fraction;
        face = cut->after;
    }
    out.parts.push_back({.face = face, .from = from, .to = 1.0});
    return out;
}

// The box of the solid that the sweep makes: in each direction, the extremes
// of linear functions of the points of the section.
Box boxOf(const SweepShape& sweep, const Vec3& out)
{
    Box box;
    for (int axis = 0; axis < 3; ++axis) {
        const Vec3 e = Vec3::Unit(axis);
        if (sweep.kind == SweepKind::Extrusion) {
            const auto [low, high] = detail::sectionExtent(sweep.section, Vec3::Zero(), e);
            box.min[axis] = low + std::min(sweep.vector[axis], 0.0);
            box.max[axis] = high + std::max(sweep.vector[axis], 0.0);
            continue;
        }
        // e . (cos t out + sin t normal) over the turn, for a unit radius.
        const double c = e.dot(out);
        const double s = e.dot(sweep.section.normal);
        const auto value = [&](double t) { return c * std::cos(t) + s * std::sin(t); };
        double low = std::min(value(0.0), value(sweep.angle));
        double high = std::max(value(0.0), value(sweep.angle));
        const double top = std::atan2(s, c);
        for (const double t : {top, top + std::numbers::pi, top + kTurn}) {
            if (t >= 0.0 && t <= sweep.angle) {
                low = std::min(low, value(t));
                high = std::max(high, value(t));
            }
        }
        const Vec3 along = e.dot(sweep.axisDirection) * sweep.axisDirection;
        const auto extent = [&](double radial) {
            return detail::sectionExtent(sweep.section, sweep.axisPoint, along + radial * out);
        };
        box.min[axis] = sweep.axisPoint[axis] + extent(low).first;
        box.max[axis] = sweep.axisPoint[axis] + extent(high).second;
    }
    return box;
}

// REQ-026-02: the volume, made from the section alone, and the box.
bool sameSolid(const SolidShape& solid, const SolidData& data, const Motion& motion)
{
    constexpr double kRelative = 1e-6;
    const SweepShape& s = motion.sweep;
    const Vec3 n = s.section.normal;
    // For a turn the first coordinate is the distance to the axis (Pappus).
    const PlaneFrame axes{.x = motion.out, .y = n.cross(motion.out), .z = n};
    const detail::SectionMoments m =
        detail::sectionMoments(s.section, motion.turns() ? s.axisPoint : motion.origin, axes);
    const double volume = m.area * (motion.turns() ? s.angle * m.x : s.vector.dot(n));
    if (!data.volume) {
        data.volume = volumeOf(solid.solid(), data);
    }
    if (!(std::abs(volume - *data.volume) <= kRelative * *data.volume)) {
        return false;
    }
    const Box box = boxOf(s, motion.out);
    const Box& around = solid.box();
    const double gap = std::max(kRelative * data.diagonal, 2.0 * Precision::Confusion());
    if ((box.min - around.min).cwiseAbs().maxCoeff() <= gap &&
        (box.max - around.max).cwiseAbs().maxCoeff() <= gap) {
        return true;
    }
    // The box of the kernel holds the solid, but may be too large (that of a
    // zone of a sphere is the one of the sphere). Then the triangles tell,
    // whose vertices are on the solid: none may be out of the box of the
    // sweep, and some must come as near its sides as the chords allow.
    if ((around.min - box.min).maxCoeff() > gap || (box.max - around.max).maxCoeff() > gap) {
        return false;
    }
    Vec3 low = Vec3::Constant(kInfinity);
    Vec3 high = -low;
    for (const Vec3& p : solid.mesh().positions) {
        low = low.cwiseMin(p);
        high = high.cwiseMax(p);
    }
    const double chord = 1e-2 * data.diagonal;
    return (box.min - low).maxCoeff() <= gap && (high - box.max).maxCoeff() <= gap &&
           (low - box.min).maxCoeff() <= chord && (box.max - high).maxCoeff() <= chord;
}

// The sweep of a motion and its section, when every face of the solid is in
// it and it gives the solid back.
std::optional<SweepShape> finish(const SolidShape& shape, const SolidData& solid, Motion& motion,
                                 const WallEdges& walls, Section section)
{
    SweepShape& sweep = motion.sweep;
    orient(section, sweep.section.normal);
    std::vector<bool> seen(solid.faces.size(), false);
    for (const int cap : {sweep.startFace, sweep.endFace}) {
        if (cap >= 0) {
            seen[at(cap)] = true;
        }
    }
    for (const std::vector<Piece>& loop : section.pieces) {
        std::vector<SweepWall> of;
        for (const Piece& piece : loop) {
            auto wall = wallOf(solid, motion, walls, piece);
            if (!wall) {
                return std::nullopt;
            }
            for (const SweepWall::Part& part : wall->parts) {
                seen[at(part.face)] = true;
            }
            of.push_back(std::move(*wall));
        }
        sweep.walls.push_back(std::move(of));
    }
    sweep.section.loops = std::move(section.loops);
    if (std::ranges::find(seen, false) != seen.end() || !sameSolid(shape, solid, motion)) {
        return std::nullopt;
    }
    return std::move(sweep);
}

// --- The candidates ----------------------------------------------------------------

// The sense of a direction that stands for both: its last coordinate that is
// not zero is positive.
bool upward(const Vec3& v)
{
    const double none = 1e-9 * v.norm();
    for (const int axis : {2, 1, 0}) {
        if (std::abs(v[axis]) > none) {
            return v[axis] > 0.0;
        }
    }
    return true;
}

Vec3 centroidOf(const Section& section, const Vec3& normal, const Vec3& origin)
{
    const PlaneFrame axes = planeFrame(normal);
    const detail::SectionMoments m = detail::sectionMoments(
        RegionEntity{.normal = normal, .loops = section.loops}, origin, axes);
    return origin + m.x * axes.x + m.y * axes.y;
}

std::optional<SweepShape> extrusionBetween(const SolidShape& shape, const SolidData& solid,
                                           int start, int end)
{
    const FaceData& bottom = solid.faces[at(start)];
    const FaceData& top = solid.faces[at(end)];
    Motion motion;
    motion.sweep.kind = SweepKind::Extrusion;
    motion.sweep.startFace = start;
    motion.sweep.endFace = end;
    motion.sweep.section.normal = top.normal;
    motion.origin = bottom.point;
    motion.out = planeFrame(top.normal).x;
    auto first = sectionOfFace(solid, start, {});
    auto last = sectionOfFace(solid, end, {});
    if (!first || !last) {
        return std::nullopt;
    }
    orient(*first, top.normal);
    orient(*last, top.normal);
    Vec3 vector =
        centroidOf(*last, top.normal, top.point) - centroidOf(*first, top.normal, bottom.point);
    // A vertex and the one it goes to give the vector without rounding.
    const Vec3 vertex = first->pieces.front().front().begin();
    double nearest = solid.tolerance;
    const Vec3 mean = vector;
    for (const std::vector<Piece>& loop : last->pieces) {
        for (const Piece& piece : loop) {
            for (const Vec3& p : {piece.begin(), piece.end()}) {
                if ((p - vertex - mean).norm() < nearest) {
                    nearest = (p - vertex - mean).norm();
                    vector = p - vertex;
                }
            }
        }
    }
    motion.sweep.vector = vector;
    for (std::size_t f = 0; f < solid.faces.size(); ++f) {
        if (static_cast<int>(f) != start && static_cast<int>(f) != end &&
            !follows(solid.faces[f], motion, solid)) {
            return std::nullopt;
        }
    }
    WallEdges walls;
    if (!sortEdges(solid, motion, start, end, walls)) {
        return std::nullopt;
    }
    if (!walls.ridges.empty()) {
        first = sectionOfFace(solid, start, walls.ridges);
        if (!first) {
            return std::nullopt;
        }
    }
    return finish(shape, solid, motion, walls, std::move(*first));
}

// The whole turn about the axis of `motion`.
std::optional<SweepShape> wholeTurn(const SolidShape& shape, const SolidData& solid, Motion& motion)
{
    SweepShape& sweep = motion.sweep;
    const Vec3 d = sweep.axisDirection;
    motion.origin = sweep.axisPoint;
    motion.out = planeFrame(d).x;
    sweep.section.normal = d.cross(motion.out);
    WallEdges walls;
    if (!sortEdges(solid, motion, -1, -1, walls)) {
        return std::nullopt;
    }
    // From an edge between two walls, else from a seam: the walls start
    // there, and its curve stays as it is.
    const Cut* from = nullptr;
    if (!walls.meridians.empty()) {
        from = walls.cuts.empty() ? &walls.meridians.front() : &walls.cuts.front();
    }
    if (from != nullptr && from->fraction != 0.0) {
        const EdgeData& edge = solid.edges[at(from->edge)];
        Vec3 radial = Vec3::Zero();
        for (int i = 0; i <= 8; ++i) {
            const Vec3 offset =
                vecOf(edge.curve->Value(from->first + (from->last - from->first) * i / 8)) -
                sweep.axisPoint;
            const Vec3 across = offset - offset.dot(d) * d;
            if (across.norm() > radial.norm()) {
                radial = across;
            }
        }
        motion.out = radial.normalized();
        sweep.section.normal = d.cross(motion.out);
        walls = {};
        if (!sortEdges(solid, motion, -1, -1, walls)) {
            return std::nullopt;
        }
    }
    auto section = sectionOfTurn(solid, motion, walls);
    if (!section) {
        return std::nullopt;
    }
    return finish(shape, solid, motion, walls, std::move(*section));
}

std::optional<SweepShape> revolutionAbout(const SolidShape& shape, const SolidData& solid,
                                          const Axis& axis)
{
    Motion motion;
    SweepShape& sweep = motion.sweep;
    sweep.kind = SweepKind::Revolution;
    const Vec3 d = upward(axis.direction) ? axis.direction : Vec3(-axis.direction);
    sweep.axisDirection = d;
    // The point of the axis beside the solid.
    sweep.axisPoint = axis.point + (solid.center - axis.point).dot(d) * d;
    sweep.angle = kTurn;
    // The planes first: they are quick.
    std::vector<int> caps;
    for (std::size_t f = 0; f < solid.faces.size(); ++f) {
        const FaceData& face = solid.faces[f];
        if (face.kind != FaceData::Kind::Plane || follows(face, motion, solid)) {
            continue;
        }
        if (std::abs(face.normal.dot(d)) * solid.diagonal > solid.loose ||
            std::abs(face.normal.dot(face.point - sweep.axisPoint)) > solid.loose ||
            caps.size() == 2) {
            return std::nullopt;
        }
        caps.push_back(static_cast<int>(f));
    }
    if (caps.size() == 1) {
        return std::nullopt;
    }
    for (const FaceData& face : solid.faces) {
        if (face.kind != FaceData::Kind::Plane && !follows(face, motion, solid)) {
            return std::nullopt;
        }
    }
    if (caps.empty()) {
        return wholeTurn(shape, solid, motion);
    }
    // The half planes of the two ends, and which one the motion leaves.
    std::array<Vec3, 2> side{};
    std::array<bool, 2> starts{};
    for (std::size_t k = 0; k < 2; ++k) {
        const FaceData& cap = solid.faces[at(caps[k])];
        const Vec3 across = cap.normal.cross(d).normalized();
        double low = 0.0;
        double high = 0.0;
        for (const EdgeOfFace& entry : cap.edges) {
            for (const Vec3& p : solid.edges[at(entry.edge)].samples) {
                const double out = (p - sweep.axisPoint).dot(across);
                low = std::min(low, out);
                high = std::max(high, out);
            }
        }
        if (low < -solid.loose && high > solid.loose) {
            return std::nullopt; // on both sides of the axis
        }
        side[k] = high > -low ? across : Vec3(-across);
        starts[k] = cap.normal.dot(d.cross(side[k])) < 0.0;
    }
    if (starts[0] == starts[1]) {
        return std::nullopt;
    }
    const std::size_t s = starts[0] ? 0 : 1;
    motion.origin = sweep.axisPoint;
    motion.out = side[s];
    sweep.section.normal = d.cross(motion.out);
    sweep.angle = std::atan2(side[1 - s].dot(sweep.section.normal), side[1 - s].dot(motion.out));
    if (sweep.angle <= 0.0) {
        sweep.angle += kTurn;
    }
    sweep.startFace = caps[s];
    sweep.endFace = caps[1 - s];
    WallEdges walls;
    if (!sortEdges(solid, motion, sweep.startFace, sweep.endFace, walls)) {
        return std::nullopt;
    }
    auto section = sectionOfFace(solid, sweep.startFace, walls.ridges);
    if (!section) {
        return std::nullopt;
    }
    return finish(shape, solid, motion, walls, std::move(*section));
}

// The pairs of planar faces that no other one is parallel to: a third one
// would not follow the motion. The first of the pair is the start.
std::vector<std::pair<int, int>> planePairs(const SolidData& solid)
{
    std::vector<int> planes;
    for (std::size_t f = 0; f < solid.faces.size(); ++f) {
        if (solid.faces[f].kind == FaceData::Kind::Plane) {
            planes.push_back(static_cast<int>(f));
        }
    }
    std::vector<std::pair<int, int>> out;
    std::vector<bool> used(planes.size(), false);
    for (std::size_t i = 0; i < planes.size(); ++i) {
        if (used[i]) {
            continue;
        }
        const FaceData& a = solid.faces[at(planes[i])];
        std::vector<int> parallel;
        for (std::size_t j = i + 1; j < planes.size(); ++j) {
            const FaceData& b = solid.faces[at(planes[j])];
            if (!used[j] && a.normal.cross(b.normal).norm() <= 1e-6) {
                used[j] = true;
                parallel.push_back(planes[j]);
            }
        }
        if (parallel.size() != 1) {
            continue;
        }
        const FaceData& b = solid.faces[at(parallel.front())];
        // Back to back, with the solid between them.
        if (a.normal.dot(b.normal) > 0.0 || (b.point - a.point).dot(b.normal) <= solid.tolerance) {
            continue;
        }
        const bool up = upward(b.normal);
        out.emplace_back(up ? planes[i] : parallel.front(), up ? parallel.front() : planes[i]);
    }
    return out;
}

// The axes of the surfaces, each line once. A sphere turns about any line
// through its centre: the planar faces tell which ones the solid allows.
std::vector<Axis> axesOf(const SolidData& solid)
{
    std::vector<Axis> all = solid.axes;
    std::vector<Vec3> normals;
    for (const FaceData& face : solid.faces) {
        if (face.kind == FaceData::Kind::Plane) {
            normals.push_back(face.normal);
        }
    }
    constexpr std::size_t kPlanes = 8; // of more there is some other axis
    for (const FaceData& face : solid.faces) {
        if (face.kind != FaceData::Kind::Sphere || normals.size() > kPlanes) {
            continue;
        }
        for (std::size_t i = 0; i < normals.size(); ++i) {
            all.push_back({.point = face.point, .direction = normals[i]});
            for (std::size_t j = i + 1; j < normals.size(); ++j) {
                const Vec3 common = normals[i].cross(normals[j]);
                if (common.norm() > 1e-6) {
                    all.push_back({.point = face.point, .direction = common.normalized()});
                }
            }
        }
    }
    std::vector<Axis> out;
    for (const Axis& axis : all) {
        const bool known = std::ranges::any_of(out, [&](const Axis& other) {
            return axis.direction.cross(other.direction).norm() * solid.diagonal <= solid.loose &&
                   other.direction.cross(axis.point - other.point).norm() <= solid.loose;
        });
        if (!known) {
            out.push_back(axis);
        }
    }
    return out;
}

// By growing height; the same height (a cube): along z first, then y.
void sortExtrusions(std::vector<SweepShape>& sweeps, double diagonal)
{
    std::ranges::stable_sort(sweeps, {}, [](const SweepShape& s) { return s.vector.norm(); });
    const auto rank = [](const SweepShape& s) {
        const Vec3 u = s.vector.normalized().cwiseAbs();
        return std::array{-std::round(u.z() * 1e6), -std::round(u.y() * 1e6),
                          -std::round(u.x() * 1e6)};
    };
    for (auto from = sweeps.begin(); from != sweeps.end();) {
        auto to = from + 1;
        while (to != sweeps.end() &&
               to->vector.norm() - (to - 1)->vector.norm() <= 1e-9 * diagonal) {
            ++to;
        }
        std::stable_sort(
            from, to, [&](const SweepShape& a, const SweepShape& b) { return rank(a) < rank(b); });
        from = to;
    }
}

tl::expected<std::vector<SweepShape>, SweepRefusal> recognize(const SolidShape& shape)
{
    bool failed = false;
    // One candidate that the kernel cannot measure leaves the others.
    const auto guarded = [&](const auto& make) {
        try {
            make();
        } catch (const std::exception&) { // Standard_Failure is one
            failed = true;
        }
    };
    std::vector<SweepShape> extrusions;
    std::vector<SweepShape> revolutions;
    guarded([&] {
        const auto data = dataOf(shape.solid(), shape.box());
        if (!data) {
            return;
        }
        for (const auto& [start, end] : planePairs(*data)) {
            guarded([&, from = start, to = end] {
                if (auto sweep = extrusionBetween(shape, *data, from, to)) {
                    extrusions.push_back(std::move(*sweep));
                }
            });
        }
        sortExtrusions(extrusions, data->diagonal);
        for (const Axis& axis : axesOf(*data)) {
            guarded([&] {
                if (auto sweep = revolutionAbout(shape, *data, axis)) {
                    revolutions.push_back(std::move(*sweep));
                }
            });
        }
    });
    extrusions.insert(extrusions.end(), std::make_move_iterator(revolutions.begin()),
                      std::make_move_iterator(revolutions.end()));
    if (extrusions.empty()) {
        return tl::unexpected(failed ? SweepRefusal::Failed : SweepRefusal::NotSweepable);
    }
    return extrusions;
}

} // namespace

const tl::expected<std::vector<SweepShape>, SweepRefusal>& SolidShape::sweeps() const
{
    {
        const std::scoped_lock lock(m_mutex);
        if (m_sweeps) {
            return *m_sweeps;
        }
        if (m_open) { // REQ-027-01: a surface has no volume to sweep
            m_sweeps = tl::unexpected(SweepRefusal::NotSweepable);
            return *m_sweeps;
        }
    }
    // Outside the mutex, which the box and the volume take; two threads may
    // both do it, and find the same.
    auto found = recognize(*this);
    const std::scoped_lock lock(m_mutex);
    if (!m_sweeps) {
        m_sweeps = std::move(found);
    }
    return *m_sweeps;
}

const tl::expected<std::vector<SweepShape>, SweepRefusal>& solidSweeps(const SolidEntity& solid)
{
    static const tl::expected<std::vector<SweepShape>, SweepRefusal> none =
        tl::unexpected(SweepRefusal::NotSweepable);
    return solid.shape ? solid.shape->sweeps() : none;
}

// --- The face under a ray -----------------------------------------------------------

std::optional<SolidFaceHit> nearestFace(const SolidEntity& solid, const Ray& ray)
{
    if (!solid.shape) {
        return std::nullopt;
    }
    return nearestFace(*solid.shape, ray);
}

std::optional<SolidFaceHit> nearestFace(const SolidShape& shape, const Ray& ray)
{
    // The box first.
    const Box& box = shape.box();
    const double margin = 1e-6 * (box.max - box.min).norm();
    double enter = 0.0;
    double leave = kInfinity;
    for (int axis = 0; axis < 3; ++axis) {
        const double low = box.min[axis] - margin - ray.origin[axis];
        const double high = box.max[axis] + margin - ray.origin[axis];
        const double d = ray.direction[axis];
        if (d == 0.0) {
            if (low > 0.0 || high < 0.0) {
                return std::nullopt;
            }
            continue;
        }
        enter = std::max(enter, std::min(low / d, high / d));
        leave = std::min(leave, std::max(low / d, high / d));
    }
    if (enter > leave) {
        return std::nullopt;
    }
    const SolidMesh& mesh = shape.mesh();
    SolidFaceHit best;
    best.t = kInfinity;
    for (std::size_t f = 0; f < mesh.faceStart.size(); ++f) {
        const std::size_t last =
            f + 1 < mesh.faceStart.size() ? mesh.faceStart[f + 1] : mesh.indices.size();
        for (std::size_t i = mesh.faceStart[f]; i + 2 < last; i += 3) {
            const Vec3& a = mesh.positions[mesh.indices[i]];
            const Vec3 ab = mesh.positions[mesh.indices[i + 1]] - a;
            const Vec3 ac = mesh.positions[mesh.indices[i + 2]] - a;
            const Vec3 across = ray.direction.cross(ac);
            const double det = ab.dot(across);
            if (det == 0.0) {
                continue;
            }
            // Slightly past the sides, so that no ray slips between two.
            constexpr double kPast = 1e-9;
            const Vec3 from = ray.origin - a;
            const double u = from.dot(across) / det;
            const Vec3 q = from.cross(ab);
            const double v = ray.direction.dot(q) / det;
            const double t = ac.dot(q) / det;
            if (u >= -kPast && v >= -kPast && u + v <= 1.0 + kPast && t >= 0.0 && t < best.t) {
                best.face = static_cast<int>(f);
                best.t = t;
            }
        }
    }
    if (best.face < 0) {
        return std::nullopt;
    }
    best.point = ray.origin + best.t * ray.direction;
    return best;
}

int solidFaceCount(const SolidEntity& solid)
{
    int count = 0;
    if (solid.shape) {
        for (TopExp_Explorer it(solid.shape->root(), TopAbs_FACE); it.More(); it.Next()) {
            ++count;
        }
    }
    return count;
}

// --- The faces after an edit ----------------------------------------------------------

namespace {

// A face to compare: points inside it, and what tells whether a point is in
// it.
class MatchFace
{
public:
    MatchFace(const TopoDS_Face& face, double tolerance)
        : m_face(face)
        , m_tolerance(tolerance)
        , m_surface(face, false)
    {
        BRepBndLib::Add(face, m_box, false);
        m_box.Enlarge(tolerance);
    }

    [[nodiscard]] bool near(const MatchFace& other) const { return !m_box.IsOut(other.m_box); }

    // Whether some point of this face is in `other`, with the surfaces the
    // same around it.
    [[nodiscard]] bool reaches(MatchFace& other)
    {
        sample();
        return std::ranges::any_of(m_samples, [&](const Sample& s) {
            return other.on(s.around[0]) && other.on(s.around[1]) && other.on(s.around[2]) &&
                   other.holds(s.at);
        });
    }

private:
    struct Sample
    {
        Vec3 at;
        std::array<Vec3, 3> around; // on the surface, a part of a step away
    };

    void prepare()
    {
        if (!m_classifier) {
            const double inUv =
                std::max(m_surface.UResolution(m_tolerance), m_surface.VResolution(m_tolerance));
            m_classifier = std::make_unique<BRepTopAdaptor_FClass2d>(m_face, inUv);
        }
    }

    void sample()
    {
        if (m_sampled) {
            return;
        }
        m_sampled = true;
        prepare();
        double u0 = 0.0;
        double u1 = 0.0;
        double v0 = 0.0;
        double v1 = 0.0;
        BRepTools::UVBounds(m_face, u0, u1, v0, v1);
        const auto on = [&](double u, double v) { return vecOf(m_surface.Value(u, v)); };
        // A thin or curled face takes a finer grid.
        for (const int grid : {12, 48, 192}) {
            m_samples.clear();
            const double du = (u1 - u0) / grid;
            const double dv = (v1 - v0) / grid;
            for (int i = 0; i < grid; ++i) {
                for (int j = 0; j < grid; ++j) {
                    const double u = u0 + (i + 0.5) * du;
                    const double v = v0 + (j + 0.5) * dv;
                    if (m_classifier->Perform(gp_Pnt2d(u, v)) == TopAbs_IN) {
                        m_samples.push_back({.at = on(u, v),
                                             .around = {on(u + du / 3.0, v), on(u, v + dv / 3.0),
                                                        on(u - du / 3.0, v - dv / 3.0)}});
                    }
                }
            }
            constexpr std::size_t kEnough = 8;
            if (m_samples.size() >= kEnough) {
                break;
            }
        }
    }

    // The parameters of the point of the surface nearest to p, when it is
    // within the tolerance.
    [[nodiscard]] std::optional<gp_Pnt2d> parametersOf(const Vec3& p)
    {
        // Quick: most of the pairs to refuse are of planes.
        if (m_surface.GetType() == GeomAbs_Plane &&
            m_surface.Plane().Distance(pointOf(p)) > m_tolerance) {
            return std::nullopt;
        }
        if (!m_projector) {
            m_projector = std::make_unique<ShapeAnalysis_Surface>(BRep_Tool::Surface(m_face));
        }
        const gp_Pnt2d uv = m_projector->ValueOfUV(pointOf(p), m_tolerance);
        if (!((vecOf(m_surface.Value(uv.X(), uv.Y())) - p).norm() <= m_tolerance)) {
            return std::nullopt;
        }
        return uv;
    }
    [[nodiscard]] bool on(const Vec3& p) { return parametersOf(p).has_value(); }
    [[nodiscard]] bool holds(const Vec3& p)
    {
        const auto uv = parametersOf(p);
        if (!uv) {
            return false;
        }
        prepare();
        return m_classifier->Perform(*uv) == TopAbs_IN;
    }

    TopoDS_Face m_face;
    double m_tolerance;
    BRepAdaptor_Surface m_surface;
    Bnd_Box m_box;
    std::unique_ptr<BRepTopAdaptor_FClass2d> m_classifier;
    std::unique_ptr<ShapeAnalysis_Surface> m_projector;
    bool m_sampled = false;
    std::vector<Sample> m_samples;
};

std::vector<std::unique_ptr<MatchFace>> facesToMatch(const SolidEntity& solid, double tolerance)
{
    std::vector<std::unique_ptr<MatchFace>> out;
    if (solid.shape) {
        for (TopExp_Explorer it(solid.shape->root(), TopAbs_FACE); it.More(); it.Next()) {
            out.push_back(std::make_unique<MatchFace>(TopoDS::Face(it.Current()), tolerance));
        }
    }
    return out;
}

} // namespace

std::vector<std::pair<int, int>> matchFaces(const SolidEntity& before, const SolidEntity& after,
                                            double tolerance)
{
    std::vector<std::pair<int, int>> out;
    const double tol = std::max(tolerance, Precision::Confusion());
    try {
        const auto old = facesToMatch(before, tol);
        const auto now = facesToMatch(after, tol);
        for (std::size_t i = 0; i < old.size(); ++i) {
            for (std::size_t j = 0; j < now.size(); ++j) {
                if (!old[i]->near(*now[j])) {
                    continue;
                }
                try {
                    // Both ways: the smaller of the two may fall between the
                    // points of the other one.
                    if (now[j]->reaches(*old[i]) || old[i]->reaches(*now[j])) {
                        out.emplace_back(static_cast<int>(i), static_cast<int>(j));
                    }
                } catch (const Standard_Failure&) {
                    continue; // not known to be the same
                }
            }
        }
    } catch (const Standard_Failure&) {
        out.clear(); // nothing is known: every face counts as lost
    }
    return out;
}

} // namespace fem::geom
