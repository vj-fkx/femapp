// Feature 027 (design §5.1, §5.2, ADR 0026): the surfaces through
// OpenCASCADE: open shells in the SolidShape of the solids.

#include "detail/occt_bridge.hpp"
#include "detail/solid_shape.hpp"

#include <fem/geom/curve.hpp>
#include <fem/geom/curve_algorithms.hpp>
#include <fem/geom/modify.hpp>
#include <fem/geom/region.hpp>
#include <fem/geom/surface.hpp>

#include <BRepBuilderAPI_Copy.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <BRepBuilderAPI_Sewing.hxx>
#include <BRepBuilderAPI_Transform.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepGProp.hxx>
#include <BRepLib.hxx>
#include <BRepLib_FindSurface.hxx>
#include <BRepPrimAPI_MakePrism.hxx>
#include <BRepPrimAPI_MakeRevol.hxx>
#include <BRep_Builder.hxx>
#include <BRep_Tool.hxx>
#include <GProp_GProps.hxx>
#include <GeomAbs_Shape.hxx>
#include <GeomConvert.hxx>
#include <GeomConvert_ApproxCurve.hxx>
#include <GeomConvert_CompCurveToBSplineCurve.hxx>
#include <GeomFill_BSplineCurves.hxx>
#include <GeomFill_FillingStyle.hxx>
#include <Geom_BSplineCurve.hxx>
#include <Geom_BSplineSurface.hxx>
#include <Geom_Curve.hxx>
#include <Geom_Plane.hxx>
#include <Geom_TrimmedCurve.hxx>
#include <ShapeFix_Shape.hxx>
#include <ShapeFix_Wire.hxx>
#include <Standard_Failure.hxx>
#include <TopAbs_ShapeEnum.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Shape.hxx>
#include <TopoDS_Shell.hxx>
#include <TopoDS_Wire.hxx>
#include <gp_Ax1.hxx>
#include <gp_Dir.hxx>
#include <gp_Pnt.hxx>
#include <gp_Trsf.hxx>
#include <gp_Vec.hxx>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <exception>
#include <memory>
#include <numbers>
#include <optional>
#include <ranges>
#include <span>
#include <stdexcept>
#include <type_traits>
#include <utility>
#include <variant>
#include <vector>

namespace fem::geom {

namespace {

// The one shell of `shape` that holds all of its faces, if there is one.
std::optional<TopoDS_Shell> wholeShell(const TopoDS_Shape& shape, int faces)
{
    if (shape.ShapeType() == TopAbs_FACE) {
        TopoDS_Shell shell;
        const BRep_Builder builder;
        builder.MakeShell(shell);
        builder.Add(shell, shape);
        return shell;
    }
    std::optional<TopoDS_Shell> found;
    for (TopExp_Explorer it(shape, TopAbs_SHELL); it.More(); it.Next()) {
        if (found) {
            return std::nullopt;
        }
        found = TopoDS::Shell(it.Current());
    }
    if (!found) {
        return std::nullopt;
    }
    detail::ShapeMap inside;
    TopExp::MapShapes(*found, TopAbs_FACE, inside);
    if (inside.Extent() != faces) {
        return std::nullopt;
    }
    return found;
}

// Whether the faces of the shell are one piece through their common edges.
bool connected(const TopoDS_Shell& shell)
{
    detail::ShapeMap faces;
    TopExp::MapShapes(shell, TopAbs_FACE, faces);
    if (faces.Extent() <= 1) {
        return true;
    }
    detail::ShapeAncestors beside;
    TopExp::MapShapesAndAncestors(shell, TopAbs_EDGE, TopAbs_FACE, beside);
    std::vector<bool> reached(static_cast<std::size_t>(faces.Extent()), false);
    std::vector<int> pending{1};
    reached[0] = true;
    int count = 1;
    while (!pending.empty()) {
        const int face = pending.back();
        pending.pop_back();
        for (TopExp_Explorer it(faces(face), TopAbs_EDGE); it.More(); it.Next()) {
            const auto* around = beside.Seek(it.Current());
            if (around == nullptr) {
                continue;
            }
            for (const TopoDS_Shape& other : *around) {
                const int k = faces.FindIndex(other);
                if (k > 0 && !reached[static_cast<std::size_t>(k - 1)]) {
                    reached[static_cast<std::size_t>(k - 1)] = true;
                    ++count;
                    pending.push_back(k);
                }
            }
        }
    }
    return count == faces.Extent();
}

SolidEntity asSolid(const SurfaceEntity& surface)
{
    return SolidEntity{.shape = surface.shape};
}

} // namespace

namespace detail {

SolidResult<SurfaceEntity> surfaceOf(const TopoDS_Shape& shape)
{
    if (shape.IsNull()) {
        return tl::unexpected(SolidProblem::Invalid);
    }
    try {
        ShapeMap faces;
        TopExp::MapShapes(shape, TopAbs_FACE, faces);
        if (faces.Extent() == 0) {
            return tl::unexpected(SolidProblem::Invalid);
        }
        std::optional<TopoDS_Shell> shell = wholeShell(shape, faces.Extent());
        if (!shell) {
            // Loose faces, or more than one shell: sewn into one.
            BRepBuilderAPI_Sewing sewing;
            for (int i = 1; i <= faces.Extent(); ++i) {
                sewing.Add(faces(i));
            }
            sewing.Perform();
            const TopoDS_Shape sewn = sewing.SewedShape();
            if (sewn.IsNull()) {
                return tl::unexpected(SolidProblem::Invalid);
            }
            ShapeMap sewnFaces;
            TopExp::MapShapes(sewn, TopAbs_FACE, sewnFaces);
            shell = wholeShell(sewn, sewnFaces.Extent());
            if (!shell) {
                return tl::unexpected(SolidProblem::Invalid);
            }
        }
        // Open: an edge with a single face (BRep_Tool::IsClosed: none).
        if (BRep_Tool::IsClosed(*shell)) {
            return tl::unexpected(SolidProblem::Invalid);
        }
        shell->Closed(false);
        if (!connected(*shell) || !BRepCheck_Analyzer(*shell).IsValid()) {
            return tl::unexpected(SolidProblem::Invalid);
        }
        GProp_GProps area;
        BRepGProp::SurfaceProperties(*shell, area);
        if (!(area.Mass() > 0.0)) {
            return tl::unexpected(SolidProblem::Invalid);
        }
        return SurfaceEntity{
            .shape = std::make_shared<const SolidShape>(SolidShape::OpenShell{}, *shell)};
    } catch (const Standard_Failure&) {
        return tl::unexpected(SolidProblem::Invalid);
    }
}

} // namespace detail

bool operator==(const SurfaceEntity& a, const SurfaceEntity& b) noexcept
{
    if (!(a.mesh == b.mesh)) {
        return false;
    }
    // As the solids: the same description, through its hash first.
    if (a.shape == b.shape) {
        return true;
    }
    if (!a.shape || !b.shape) {
        return false;
    }
    try {
        const SolidShape::Described& first = a.shape->described();
        const SolidShape::Described& second = b.shape->described();
        return first.record && second.record && first.hash == second.hash &&
               *first.record == *second.record;
    } catch (...) {
        return false; // out of memory: not known to be the same
    }
}

SurfaceSummary surfaceSummary(const SurfaceEntity& surface)
{
    if (!surface.shape) {
        return {};
    }
    const SolidSummary& summary = surface.shape->summary();
    return SurfaceSummary{
        .area = summary.area, .faces = summary.faces, .centroid = summary.centroid};
}

SurfaceEntity transformed(const SurfaceEntity& surface, const Eigen::Affine3d& map)
{
    const Eigen::Matrix3d& m = map.linear();
    const Vec3& t = map.translation();
    gp_Trsf trsf;
    // As for the solids: a rotation (or a reflection) times a uniform scale.
    trsf.SetValues(m(0, 0), m(0, 1), m(0, 2), t.x(), m(1, 0), m(1, 1), m(1, 2), t.y(), m(2, 0),
                   m(2, 1), m(2, 2), t.z());
    BRepBuilderAPI_Transform maker(surface.shape->root(), trsf, true);
    auto result = detail::surfaceOf(maker.Shape());
    if (!result) {
        throw std::logic_error("transformed: the surface is no longer valid");
    }
    result->mesh = surface.mesh;
    return *std::move(result);
}

const SolidMesh& solidMesh(const SurfaceEntity& surface)
{
    return surface.shape->mesh();
}

std::span<const EdgeShape> solidEdges(const SurfaceEntity& surface)
{
    return surface.shape->edges();
}

std::span<const EdgeShape> solidIsolines(const SurfaceEntity& surface, int count)
{
    return solidIsolines(*surface.shape, count);
}

std::optional<int> nearestEdge(const SurfaceEntity& surface, const Ray& ray, double radius)
{
    return nearestEdge(*surface.shape, ray, radius);
}

std::optional<SolidFaceHit> nearestFace(const SurfaceEntity& surface, const Ray& ray)
{
    if (!surface.shape) {
        return std::nullopt;
    }
    return nearestFace(asSolid(surface), ray);
}

const Box& solidBox(const SurfaceEntity& surface)
{
    return surface.shape->box();
}

// --- Creation (T05) ---------------------------------------------------------------

namespace {

constexpr double kTwoPi = 2.0 * std::numbers::pi;
// The angle under which two directions are the same (as the solids).
constexpr double kAngleTolerance = 1e-9;

gp_Pnt pointOf(const Vec3& p)
{
    return {p.x(), p.y(), p.z()};
}

Vec3 vecOf(const gp_Pnt& p)
{
    return {p.X(), p.Y(), p.Z()};
}

// The curve of a piece, for its points and its length.
std::unique_ptr<Curve> curveOfPiece(const EdgeShape& piece)
{
    return curveOf(
        Entity{.id = EntityId{1},
               .shape = std::visit([](const auto& s) { return EntityShape(s); }, piece)});
}

// Whether an ellipse runs all the way round.
bool fullEllipse(const EllipseEntity& e)
{
    const double sweep = e.endParameter - e.startParameter;
    return std::abs(sweep) < 1e-12 || std::abs(std::abs(sweep) - kTwoPi) < 1e-12;
}

// The least and the largest of (C(t) - a) . m over the curve: at samples,
// and at the zeros of C'(t) . m between them (by bisection), so that an arc
// bulging past the axis is seen (as the revolve of the solids).
std::pair<double, double> extent(const Curve& curve, const Vec3& a, const Vec3& m)
{
    constexpr int kSamples = 32;
    constexpr int kBisections = 60;
    const auto along = [&](double t) { return (curve.point(t) - a).dot(m); };
    const auto slope = [&](double t) { return curve.derivatives(t).first.dot(m); };
    const std::vector<double> breaks = curve.breaks();
    double low = along(breaks.front());
    double high = low;
    for (std::size_t k = 0; k + 1 < breaks.size(); ++k) {
        double before = breaks[k];
        for (int i = 1; i <= kSamples; ++i) {
            const double t = breaks[k] + (breaks[k + 1] - breaks[k]) * i / kSamples;
            const double value = along(t);
            if ((slope(before) > 0.0) != (slope(t) > 0.0)) {
                double lo = before;
                double hi = t;
                const bool rising = slope(lo) > 0.0;
                for (int b = 0; b < kBisections; ++b) {
                    const double mid = (lo + hi) / 2.0;
                    ((slope(mid) > 0.0) == rising ? lo : hi) = mid;
                }
                const double turn = along((lo + hi) / 2.0);
                low = std::min(low, turn);
                high = std::max(high, turn);
            }
            low = std::min(low, value);
            high = std::max(high, value);
            before = t;
        }
    }
    return {low, high};
}

// The edges of `pieces`, end to end, as one wire; the ends that miss each
// other by up to `tol` are joined.
std::optional<TopoDS_Wire> wireOf(std::span<const TopoDS_Edge> edges, double tol)
{
    if (edges.empty()) {
        return std::nullopt;
    }
    BRepBuilderAPI_MakeWire maker;
    for (const TopoDS_Edge& edge : edges) {
        maker.Add(edge);
    }
    if (maker.IsDone()) {
        return maker.Wire();
    }
    TopoDS_Wire wire;
    const BRep_Builder builder;
    builder.MakeWire(wire);
    for (const TopoDS_Edge& edge : edges) {
        builder.Add(wire, edge);
    }
    ShapeFix_Wire fix;
    fix.Load(wire);
    fix.SetPrecision(tol);
    fix.SetMaxTolerance(tol);
    fix.FixConnected(tol);
    TopoDS_Wire fixed = fix.WireAPIMake();
    if (fixed.IsNull()) {
        return std::nullopt;
    }
    return fixed;
}

std::optional<TopoDS_Wire> wireOf(const SurfaceProfile& profile, double tol)
{
    std::vector<TopoDS_Edge> edges;
    edges.reserve(profile.pieces.size());
    for (const EdgeShape& piece : profile.pieces) {
        edges.push_back(detail::occtEdgeOf(piece));
    }
    return wireOf(edges, tol);
}

// The normal of the plane of a planar chain; none for a straight one or one
// out of a plane.
std::optional<Vec3> planeNormal(const TopoDS_Wire& wire, double tol)
{
    const BRepLib_FindSurface find(wire, tol, true);
    if (!find.Found()) {
        return std::nullopt;
    }
    const auto plane = occ::handle<Geom_Plane>::DownCast(find.Surface());
    if (plane.IsNull()) {
        return std::nullopt;
    }
    const gp_Dir n = plane->Position().Direction();
    return Vec3(n.X(), n.Y(), n.Z());
}

// The common direction of a chain of lines on one straight line; none else.
std::optional<Vec3> straightDirection(const SurfaceProfile& profile, double tol)
{
    std::optional<Vec3> direction;
    Vec3 origin = Vec3::Zero();
    for (const EdgeShape& piece : profile.pieces) {
        const auto* line = std::get_if<LineEntity>(&piece);
        if (line == nullptr) {
            return std::nullopt;
        }
        const Vec3 d = line->end - line->start;
        if (!(d.norm() > tol)) {
            continue;
        }
        if (!direction) {
            direction = d.normalized();
            origin = line->start;
            continue;
        }
        const auto off = [&](const Vec3& p) {
            const Vec3 r = p - origin;
            return (r - r.dot(*direction) * *direction).norm();
        };
        if (off(line->start) > tol || off(line->end) > tol) {
            return std::nullopt;
        }
    }
    return direction;
}

// The surface of a shape made by an operation; Failed when it throws.
template <typename Make>
SolidResult<SurfaceEntity> madeSurface(Make&& make)
{
    try {
        return detail::surfaceOf(std::forward<Make>(make)());
    } catch (const Standard_Failure&) {
        return tl::unexpected(SolidProblem::Failed);
    }
}

} // namespace

tl::expected<SurfaceProfile, ProfileRefusal> surfaceProfileOf(const EntityShape& shape, double tol)
{
    return std::visit(
        [tol, &shape](const auto& s) -> tl::expected<SurfaceProfile, ProfileRefusal> {
            using S = std::decay_t<decltype(s)>;
            if constexpr (std::is_same_v<S, LineEntity>) {
                if (!((s.end - s.start).norm() > tol)) {
                    return tl::unexpected(ProfileRefusal::NotProfile);
                }
                return SurfaceProfile{.pieces = {s}, .closed = false};
            } else if constexpr (std::is_same_v<S, ArcEntity>) {
                return SurfaceProfile{.pieces = {s}, .closed = false};
            } else if constexpr (std::is_same_v<S, CircleEntity>) {
                return SurfaceProfile{.pieces = {s}, .closed = true};
            } else if constexpr (std::is_same_v<S, EllipseEntity>) {
                return SurfaceProfile{.pieces = {s}, .closed = fullEllipse(s)};
            } else if constexpr (std::is_same_v<S, SplineEntity> ||
                                 std::is_same_v<S, PolylineEntity>) {
                const Entity entity{.id = EntityId{1}, .shape = shape};
                const auto curve = curveOf(entity);
                if (!curve || !selfIntersections(*curve, tol).crossings.empty()) {
                    return tl::unexpected(ProfileRefusal::SelfCrossing);
                }
                if constexpr (std::is_same_v<S, SplineEntity>) {
                    return SurfaceProfile{.pieces = {s}, .closed = s.closed};
                } else {
                    SurfaceProfile profile{.pieces = {}, .closed = s.closed};
                    for (const EntityShape& piece : exploded(s)) {
                        if (auto edge = asEdgeShape(piece)) {
                            profile.pieces.push_back(std::move(*edge));
                        }
                    }
                    if (profile.pieces.empty()) {
                        return tl::unexpected(ProfileRefusal::NotProfile);
                    }
                    return profile;
                }
            } else if constexpr (std::is_same_v<S, RegionEntity>) {
                if (s.loops.empty() || s.loops.front().empty()) {
                    return tl::unexpected(ProfileRefusal::NotProfile);
                }
                SurfaceProfile profile{.pieces = {}, .closed = true};
                for (const RegionEdge& edge : s.loops.front()) {
                    profile.pieces.push_back(edge.shape);
                }
                return profile;
            } else {
                return tl::unexpected(ProfileRefusal::NotProfile);
            }
        },
        shape);
}

SolidResult<SurfaceEntity> extrudeSurface(const SurfaceProfile& profile, const Vec3& vector,
                                          double tol)
{
    const double length = vector.norm();
    if (!(length > tol)) {
        return tl::unexpected(SolidProblem::ZeroSize);
    }
    if (profile.pieces.empty()) {
        return tl::unexpected(SolidProblem::Invalid);
    }
    try {
        const auto wire = wireOf(profile, tol);
        if (!wire) {
            return tl::unexpected(SolidProblem::Invalid);
        }
        if (const auto n = planeNormal(*wire, tol)) {
            if (!(std::abs(vector.dot(*n)) > tol * length)) {
                return tl::unexpected(SolidProblem::DirectionInPlane);
            }
        } else if (const auto d = straightDirection(profile, tol)) {
            if (!(d->cross(vector).norm() > tol * length)) {
                return tl::unexpected(SolidProblem::DirectionInPlane);
            }
        }
        return madeSurface([&] {
            BRepPrimAPI_MakePrism maker(*wire, gp_Vec(vector.x(), vector.y(), vector.z()));
            return maker.Shape();
        });
    } catch (const Standard_Failure&) {
        return tl::unexpected(SolidProblem::Failed);
    }
}

SolidResult<SurfaceEntity> revolveSurface(const SurfaceProfile& profile, const Vec3& axisPoint,
                                          const Vec3& axisDirection, double angle, double tol)
{
    if (!(axisDirection.norm() > tol) || !(std::abs(angle) > kAngleTolerance)) {
        return tl::unexpected(SolidProblem::ZeroSize);
    }
    if (profile.pieces.empty()) {
        return tl::unexpected(SolidProblem::Invalid);
    }
    const Vec3 d = axisDirection.normalized();
    try {
        const auto wire = wireOf(profile, tol);
        if (!wire) {
            return tl::unexpected(SolidProblem::Invalid);
        }
        std::vector<std::unique_ptr<Curve>> curves;
        for (const EdgeShape& piece : profile.pieces) {
            if (auto curve = curveOfPiece(piece)) {
                curves.push_back(std::move(curve));
            }
        }
        if (curves.empty()) {
            return tl::unexpected(SolidProblem::Invalid);
        }
        const Vec3 onProfile = curves.front()->point(curves.front()->domain().t0);
        // The plane of the chain with the axis in it, if there is one.
        std::optional<Vec3> plane;
        if (const auto n = planeNormal(*wire, tol)) {
            if (std::abs(d.dot(*n)) <= kAngleTolerance &&
                std::abs((axisPoint - onProfile).dot(*n)) <= tol) {
                plane = *n;
            }
        } else if (const auto straight = straightDirection(profile, tol)) {
            const Vec3 normal = straight->cross(d);
            if (normal.norm() > kAngleTolerance &&
                std::abs((axisPoint - onProfile).dot(normal.normalized())) <= tol) {
                plane = normal.normalized();
            }
        }
        if (!plane && profile.closed) {
            // A closed chain turns as the profile of a solid: in its plane.
            return tl::unexpected(SolidProblem::AxisOutOfPlane);
        }
        if (plane) {
            // Not on both sides of the axis (on it is accepted).
            const Vec3 across = plane->cross(d);
            double low = 0.0;
            double high = 0.0;
            for (const auto& curve : curves) {
                const auto [lo, hi] = extent(*curve, axisPoint, across);
                low = std::min(low, lo);
                high = std::max(high, hi);
            }
            if (low < -tol && high > tol) {
                return tl::unexpected(SolidProblem::AxisCrossesProfile);
            }
        }
        const gp_Ax1 axis(pointOf(axisPoint), gp_Dir(d.x(), d.y(), d.z()));
        return madeSurface([&] {
            if (std::abs(angle) >= kTwoPi - kAngleTolerance) {
                BRepPrimAPI_MakeRevol maker(*wire, axis);
                return maker.Shape();
            }
            BRepPrimAPI_MakeRevol maker(*wire, axis, angle);
            return maker.Shape();
        });
    } catch (const Standard_Failure&) {
        return tl::unexpected(SolidProblem::Failed);
    }
}

namespace {

// One of the four sides of EDGESURF: the edges of its curve, in order, and
// its ends.
struct Side
{
    std::vector<TopoDS_Edge> edges;
    Vec3 start = Vec3::Zero();
    Vec3 end = Vec3::Zero();
    Vec3 middle = Vec3::Zero();
    double length = 0.0;
    bool reversed = false; // walked from its end to its start in the loop
};

// The side of a curve; none for a closed curve or what is not a curve.
std::optional<Side> sideOf(const EntityShape& shape, double tol)
{
    std::vector<EdgeShape> pieces;
    const bool curve = std::visit(
        [&pieces](const auto& s) {
            using S = std::decay_t<decltype(s)>;
            if constexpr (std::is_same_v<S, LineEntity> || std::is_same_v<S, ArcEntity>) {
                pieces.emplace_back(s);
                return true;
            } else if constexpr (std::is_same_v<S, EllipseEntity>) {
                pieces.emplace_back(s);
                return !fullEllipse(s);
            } else if constexpr (std::is_same_v<S, SplineEntity>) {
                pieces.emplace_back(s);
                return !s.closed;
            } else if constexpr (std::is_same_v<S, PolylineEntity>) {
                if (s.closed) {
                    return false;
                }
                for (const EntityShape& piece : exploded(s)) {
                    if (auto edge = asEdgeShape(piece)) {
                        pieces.push_back(std::move(*edge));
                    }
                }
                return !pieces.empty();
            } else {
                return false;
            }
        },
        shape);
    if (!curve) {
        return std::nullopt;
    }
    const auto whole = curveOf(Entity{.id = EntityId{1}, .shape = shape});
    if (!whole) {
        return std::nullopt;
    }
    Side side;
    const Interval domain = whole->domain();
    side.start = whole->point(domain.t0);
    side.end = whole->point(domain.t1);
    side.middle = whole->point((domain.t0 + domain.t1) / 2.0);
    side.length = length(*whole);
    if ((side.end - side.start).norm() <= tol) {
        return std::nullopt; // closed
    }
    for (const EdgeShape& piece : pieces) {
        side.edges.push_back(detail::occtEdgeOf(piece));
    }
    return side;
}

// The B-spline of a side as it runs in the loop, not rational (Coons
// surfaces of rational curves may go wrong: those are approximated within
// a tenth of `tol`).
occ::handle<Geom_BSplineCurve> splineOf(const Side& side, double tol)
{
    GeomConvert_CompCurveToBSplineCurve joined;
    for (const TopoDS_Edge& edge : side.edges) {
        double first = 0.0;
        double last = 0.0;
        const occ::handle<Geom_Curve> curve = BRep_Tool::Curve(edge, first, last);
        if (curve.IsNull()) {
            return {};
        }
        const occ::handle<Geom_TrimmedCurve> trimmed = new Geom_TrimmedCurve(curve, first, last);
        occ::handle<Geom_BSplineCurve> piece = GeomConvert::CurveToBSplineCurve(trimmed);
        if (piece->IsRational()) {
            const GeomConvert_ApproxCurve approximation(piece, tol / 10.0, GeomAbs_C2, 200, 8);
            if (!approximation.HasResult()) {
                return {};
            }
            piece = approximation.Curve();
        }
        if (!joined.Add(piece, tol)) {
            return {};
        }
    }
    occ::handle<Geom_BSplineCurve> spline = joined.BSplineCurve();
    if (spline.IsNull()) {
        return {};
    }
    // As the loop walks it.
    const gp_Pnt start = spline->StartPoint();
    if ((vecOf(start) - side.start).norm() > (vecOf(start) - side.end).norm()) {
        spline->Reverse();
    }
    if (side.reversed) {
        spline->Reverse();
    }
    // The Coons style needs four poles a side at least.
    if (spline->Degree() < 3) {
        spline->IncreaseDegree(3);
    }
    return spline;
}

} // namespace

tl::expected<SurfaceEntity, EdgeSurfaceRefusal> edgeSurface(std::span<const EntityShape> curves,
                                                            double tol)
{
    using Reason = EdgeSurfaceRefusal::Reason;
    const auto refuse = [](Reason reason, const Vec3& point = Vec3::Zero()) {
        return tl::unexpected(EdgeSurfaceRefusal{.reason = reason, .point = point});
    };
    if (curves.size() != 4) {
        return refuse(Reason::Count);
    }
    std::array<Side, 4> sides;
    try {
        for (std::size_t i = 0; i < 4; ++i) {
            auto side = sideOf(curves[i], tol);
            if (!side) {
                return refuse(Reason::Degenerate);
            }
            if (!(side->length > tol)) {
                return refuse(Reason::Degenerate, side->start);
            }
            sides[i] = std::move(*side);
        }
    } catch (const Standard_Failure&) {
        return refuse(Reason::Degenerate);
    } catch (const std::exception&) {
        return refuse(Reason::Degenerate);
    }
    // Two the same: the same ends (either way) and the same middle.
    for (std::size_t i = 0; i < 4; ++i) {
        for (std::size_t j = i + 1; j < 4; ++j) {
            const Side& a = sides[i];
            const Side& b = sides[j];
            const bool ends =
                ((a.start - b.start).norm() <= tol && (a.end - b.end).norm() <= tol) ||
                ((a.start - b.end).norm() <= tol && (a.end - b.start).norm() <= tol);
            if (ends && (a.middle - b.middle).norm() <= tol) {
                return refuse(Reason::Degenerate, a.middle);
            }
        }
    }
    // The loop, from the first curve as it runs: each next curve the one
    // with an end nearest the end reached.
    std::array<std::size_t, 4> order{0, 0, 0, 0};
    std::array<bool, 4> used{true, false, false, false};
    Vec3 reached = sides[0].end;
    for (std::size_t k = 1; k < 4; ++k) {
        std::optional<std::size_t> best;
        bool reverse = false;
        double nearest = tol;
        for (std::size_t j = 0; j < 4; ++j) {
            if (used[j]) {
                continue;
            }
            const double toStart = (sides[j].start - reached).norm();
            const double toEnd = (sides[j].end - reached).norm();
            if (toStart <= nearest) {
                nearest = toStart;
                best = j;
                reverse = false;
            }
            if (toEnd <= nearest) {
                nearest = toEnd;
                best = j;
                reverse = true;
            }
        }
        if (!best) {
            return refuse(Reason::Gap, reached);
        }
        used[*best] = true;
        order[k] = *best;
        sides[*best].reversed = reverse;
        reached = reverse ? sides[*best].start : sides[*best].end;
    }
    if ((reached - sides[0].start).norm() > tol) {
        return refuse(Reason::Gap, reached);
    }
    try {
        std::array<occ::handle<Geom_BSplineCurve>, 4> splines;
        for (std::size_t k = 0; k < 4; ++k) {
            splines[k] = splineOf(sides[order[k]], tol);
            if (splines[k].IsNull()) {
                return refuse(Reason::Failed);
            }
        }
        // The corners made exact: the middle of the two ends that meet.
        for (std::size_t k = 0; k < 4; ++k) {
            const occ::handle<Geom_BSplineCurve>& before = splines[(k + 3) % 4];
            const occ::handle<Geom_BSplineCurve>& after = splines[k];
            const gp_Pnt corner((before->EndPoint().XYZ() + after->StartPoint().XYZ()) / 2.0);
            before->SetPole(before->NbPoles(), corner);
            after->SetPole(1, corner);
        }
        const GeomFill_BSplineCurves fill(splines[0], splines[1], splines[2], splines[3],
                                          GeomFill_CoonsStyle);
        const occ::handle<Geom_BSplineSurface>& surface = fill.Surface();
        if (surface.IsNull()) {
            return refuse(Reason::Failed);
        }
        // NFR-027-04: the face bounded by the curves themselves.
        std::vector<TopoDS_Edge> edges;
        for (std::size_t k = 0; k < 4; ++k) {
            const Side& side = sides[order[k]];
            if (side.reversed) {
                for (const TopoDS_Edge& edge : std::views::reverse(side.edges)) {
                    edges.push_back(TopoDS::Edge(edge.Reversed()));
                }
            } else {
                edges.insert(edges.end(), side.edges.begin(), side.edges.end());
            }
        }
        if (const auto wire = wireOf(edges, tol)) {
            const BRepBuilderAPI_MakeFace maker(surface, *wire, true);
            if (maker.IsDone()) {
                // The curves on the surface (pcurves), the wire closed and
                // oriented, the tolerances of the edges set.
                ShapeFix_Shape fix(maker.Face());
                fix.SetPrecision(tol);
                fix.SetMaxTolerance(tol);
                fix.Perform();
                const TopoDS_Shape fixedFace = fix.Shape();
                BRepLib::SameParameter(fixedFace, tol, true);
                if (auto made = detail::surfaceOf(fixedFace)) {
                    return *std::move(made);
                }
            }
        }
        // Else bounded by the surface itself: its sides are the splines,
        // on the curves within a tenth of the tolerance.
        auto natural = detail::surfaceOf(BRepBuilderAPI_MakeFace(surface, tol).Face());
        if (!natural) {
            return refuse(Reason::Failed);
        }
        return *std::move(natural);
    } catch (const Standard_Failure&) {
        return refuse(Reason::Failed);
    }
}

SolidResult<SurfaceEntity> planeSurface(const RegionEntity& region, double /*tol*/)
{
    try {
        const auto face = detail::regionFace(region);
        if (!face) {
            return tl::unexpected(SolidProblem::Invalid);
        }
        return detail::surfaceOf(*face);
    } catch (const Standard_Failure&) {
        return tl::unexpected(SolidProblem::Failed);
    }
}

std::vector<SurfaceEntity> extractFaces(const SolidEntity& solid, std::span<const int> faces)
{
    std::vector<SurfaceEntity> out;
    if (!solid.shape || faces.empty()) {
        return out;
    }
    try {
        // A copy, so that the surfaces share nothing with the solid.
        const TopoDS_Shape copy = BRepBuilderAPI_Copy(solid.shape->root(), true).Shape();
        std::vector<TopoDS_Face> all;
        for (TopExp_Explorer it(copy, TopAbs_FACE); it.More(); it.Next()) {
            all.push_back(TopoDS::Face(it.Current()));
        }
        std::vector<int> chosen;
        for (const int face : faces) {
            if (face >= 0 && static_cast<std::size_t>(face) < all.size() &&
                std::ranges::find(chosen, face) == chosen.end()) {
                chosen.push_back(face);
            }
        }
        std::ranges::sort(chosen);
        // The groups joined by common edges (union-find).
        std::vector<std::size_t> parent(chosen.size());
        for (std::size_t i = 0; i < parent.size(); ++i) {
            parent[i] = i;
        }
        const auto root = [&parent](std::size_t i) {
            while (parent[i] != i) {
                parent[i] = parent[parent[i]];
                i = parent[i];
            }
            return i;
        };
        detail::ShapeAncestors beside;
        TopExp::MapShapesAndAncestors(copy, TopAbs_EDGE, TopAbs_FACE, beside);
        for (int e = 1; e <= beside.Extent(); ++e) {
            std::optional<std::size_t> first;
            for (const TopoDS_Shape& face : beside(e)) {
                for (std::size_t i = 0; i < chosen.size(); ++i) {
                    if (!all[static_cast<std::size_t>(chosen[i])].IsSame(face)) {
                        continue;
                    }
                    if (!first) {
                        first = i;
                    } else {
                        parent[root(i)] = root(*first);
                    }
                }
            }
        }
        std::vector<std::vector<std::size_t>> groups;
        std::vector<std::optional<std::size_t>> groupOf(chosen.size());
        for (std::size_t i = 0; i < chosen.size(); ++i) {
            std::optional<std::size_t>& group = groupOf[root(i)];
            if (!group) {
                group = groups.size();
                groups.emplace_back();
            }
            groups[*group].push_back(i);
        }
        const BRep_Builder builder;
        for (const auto& group : groups) {
            TopoDS_Shell shell;
            builder.MakeShell(shell);
            for (const std::size_t i : group) {
                builder.Add(shell, all[static_cast<std::size_t>(chosen[i])]);
            }
            if (auto surface = detail::surfaceOf(shell)) {
                out.push_back(*std::move(surface));
            }
        }
    } catch (const Standard_Failure&) {
        return {};
    }
    return out;
}

} // namespace fem::geom
