// Feature 019, T17 and T18 (design §5.8, ADR 0017): a region as a
// TopoDS_Face and back, and the booleans of the faces.

#include "detail/occt_region.hpp"

#include "detail/occt_bridge.hpp"

#include <fem/geom/plane_frame.hpp>

#include <BRepAlgoAPI_BooleanOperation.hxx>
#include <BRepAlgoAPI_Common.hxx>
#include <BRepAlgoAPI_Cut.hxx>
#include <BRepAlgoAPI_Fuse.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <BRepTools.hxx>
#include <BRepTools_WireExplorer.hxx>
#include <BRep_Tool.hxx>
#include <GeomAdaptor_Curve.hxx>
#include <GeomConvert.hxx>
#include <Geom_BSplineCurve.hxx>
#include <Geom_Circle.hxx>
#include <Geom_Curve.hxx>
#include <Geom_Ellipse.hxx>
#include <Geom_Plane.hxx>
#include <Geom_TrimmedCurve.hxx>
#include <NCollection_Array1.hxx>
#include <NCollection_List.hxx>
#include <ShapeUpgrade_UnifySameDomain.hxx>
#include <Standard_Failure.hxx>
#include <TopAbs_Orientation.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Shape.hxx>
#include <TopoDS_Wire.hxx>
#include <gp_Ax2.hxx>
#include <gp_Ax3.hxx>
#include <gp_Circ.hxx>
#include <gp_Elips.hxx>
#include <gp_Pln.hxx>

#include <cmath>
#include <cstddef>
#include <numbers>
#include <optional>
#include <type_traits>
#include <variant>
#include <vector>

namespace fem::geom::detail {

namespace {

constexpr double kTwoPi = 2.0 * std::numbers::pi;

gp_Pnt pointOf(const Vec3& p)
{
    return {p.x(), p.y(), p.z()};
}

gp_Dir directionOf(const Vec3& v)
{
    const Vec3 u = v.normalized();
    return {u.x(), u.y(), u.z()};
}

Vec3 vecOf(const gp_XYZ& p)
{
    return {p.X(), p.Y(), p.Z()};
}

Vec3 vecOf(const gp_Pnt& p)
{
    return vecOf(p.XYZ());
}

Vec3 vecOf(const gp_Dir& d)
{
    return vecOf(d.XYZ());
}

// The counterclockwise sweep from `from` to `to`, in (0, 2 pi].
double sweepOf(double from, double to)
{
    double sweep = std::fmod(to - from, kTwoPi);
    if (sweep <= 0.0) {
        sweep += kTwoPi;
    }
    return sweep;
}

double angleIn(const PlaneFrame& f, const Vec3& v)
{
    return std::atan2(v.dot(f.y), v.dot(f.x));
}

// --- To OpenCASCADE (design §5.8, step 2) -------------------------------------

TopoDS_Edge edgeOf(const RegionEdge& edge)
{
    TopoDS_Edge made = std::visit(
        [](const auto& s) -> TopoDS_Edge {
            using S = std::decay_t<decltype(s)>;
            if constexpr (std::is_same_v<S, LineEntity>) {
                return BRepBuilderAPI_MakeEdge(pointOf(s.start), pointOf(s.end)).Edge();
            } else if constexpr (std::is_same_v<S, CircleEntity>) {
                const PlaneFrame f = planeFrame(s.normal);
                const gp_Ax2 axes(pointOf(s.center), directionOf(f.z), directionOf(f.x));
                return BRepBuilderAPI_MakeEdge(gp_Circ(axes, s.radius)).Edge();
            } else if constexpr (std::is_same_v<S, ArcEntity>) {
                const PlaneFrame f = planeFrame(s.normal);
                const gp_Ax2 axes(pointOf(s.center), directionOf(f.z), directionOf(f.x));
                const occ::handle<Geom_Circle> circle = new Geom_Circle(axes, s.radius);
                return BRepBuilderAPI_MakeEdge(circle, s.startAngle,
                                               s.startAngle + sweepOf(s.startAngle, s.endAngle))
                    .Edge();
            } else if constexpr (std::is_same_v<S, EllipseEntity>) {
                const double a = s.majorAxis.norm();
                const gp_Ax2 axes(pointOf(s.center), directionOf(s.normal),
                                  directionOf(s.majorAxis));
                const occ::handle<Geom_Ellipse> ellipse = new Geom_Ellipse(axes, a, a * s.ratio);
                return BRepBuilderAPI_MakeEdge(ellipse, s.startParameter,
                                               s.startParameter +
                                                   sweepOf(s.startParameter, s.endParameter))
                    .Edge();
            } else {
                static_assert(std::is_same_v<S, SplineEntity>);
                // The knots with their multiplicities.
                std::vector<double> knots;
                std::vector<int> mults;
                for (const double k : s.knots) {
                    if (!knots.empty() && k == knots.back()) {
                        ++mults.back();
                    } else {
                        knots.push_back(k);
                        mults.push_back(1);
                    }
                }
                const int n = static_cast<int>(s.controlPoints.size());
                NCollection_Array1<gp_Pnt> poles(1, n);
                NCollection_Array1<double> weights(1, n);
                for (int i = 0; i < n; ++i) {
                    const auto k = static_cast<std::size_t>(i);
                    poles.SetValue(i + 1, pointOf(s.controlPoints[k]));
                    weights.SetValue(i + 1, k < s.weights.size() ? s.weights[k] : 1.0);
                }
                const int m = static_cast<int>(knots.size());
                NCollection_Array1<double> k(1, m);
                NCollection_Array1<int> mult(1, m);
                for (int i = 0; i < m; ++i) {
                    k.SetValue(i + 1, knots[static_cast<std::size_t>(i)]);
                    mult.SetValue(i + 1, mults[static_cast<std::size_t>(i)]);
                }
                const occ::handle<Geom_BSplineCurve> curve =
                    new Geom_BSplineCurve(poles, weights, k, mult, s.degree);
                return BRepBuilderAPI_MakeEdge(curve).Edge();
            }
        },
        edge.shape);
    if (edge.reversed) {
        made.Reverse();
    }
    return made;
}

std::optional<TopoDS_Wire> wireOf(const RegionLoop& loop)
{
    BRepBuilderAPI_MakeWire wire;
    for (const RegionEdge& edge : loop) {
        wire.Add(edgeOf(edge));
    }
    if (!wire.IsDone()) {
        return std::nullopt;
    }
    return wire.Wire();
}

std::optional<TopoDS_Face> faceOf(const RegionEntity& region)
{
    if (region.loops.empty() || region.loops.front().empty()) {
        return std::nullopt;
    }
    const PlaneFrame f = planeFrame(region.normal);
    const Vec3 on = edgeStart(region.loops.front().front());
    const gp_Pln plane(gp_Ax3(pointOf(on), directionOf(f.z), directionOf(f.x)));
    const auto outer = wireOf(region.loops.front());
    if (!outer) {
        return std::nullopt;
    }
    BRepBuilderAPI_MakeFace face(plane, *outer, true);
    for (std::size_t i = 1; i < region.loops.size(); ++i) {
        const auto hole = wireOf(region.loops[i]);
        if (!hole) {
            return std::nullopt;
        }
        face.Add(*hole);
    }
    if (!face.IsDone()) {
        return std::nullopt;
    }
    return face.Face();
}

// --- Back (design §5.8, step 4) ------------------------------------------------

std::optional<RegionEdge> edgeBack(const TopoDS_Edge& edge, TopAbs_Orientation orientation)
{
    TopLoc_Location location;
    double first = 0.0;
    double last = 0.0;
    occ::handle<Geom_Curve> curve = BRep_Tool::Curve(edge, location, first, last);
    if (curve.IsNull()) {
        return std::nullopt;
    }
    if (!location.IsIdentity()) {
        curve = occ::handle<Geom_Curve>::DownCast(curve->Transformed(location.Transformation()));
    }
    const bool reversed = orientation == TopAbs_REVERSED;
    const GeomAdaptor_Curve adaptor(curve, first, last);
    const Vec3 a = vecOf(curve->Value(first));
    const Vec3 b = vecOf(curve->Value(last));
    switch (adaptor.GetType()) {
    case GeomAbs_Line:
        return RegionEdge{.shape = LineEntity{.start = a, .end = b}, .reversed = reversed};
    case GeomAbs_Circle: {
        const gp_Circ c = adaptor.Circle();
        const Vec3 center = vecOf(c.Location());
        const Vec3 normal = vecOf(c.Axis().Direction());
        if (last - first >= kTwoPi - 1e-12) {
            return RegionEdge{
                .shape = CircleEntity{.center = center, .radius = c.Radius(), .normal = normal},
                .reversed = reversed};
        }
        const PlaneFrame f = planeFrame(normal);
        return RegionEdge{.shape = ArcEntity{.center = center,
                                             .radius = c.Radius(),
                                             .normal = normal,
                                             .startAngle = angleIn(f, a - center),
                                             .endAngle = angleIn(f, b - center)},
                          .reversed = reversed};
    }
    case GeomAbs_Ellipse: {
        const gp_Elips e = adaptor.Ellipse();
        const bool whole = last - first >= kTwoPi - 1e-12;
        return RegionEdge{
            .shape = EllipseEntity{.center = vecOf(e.Location()),
                                   .majorAxis = vecOf(e.XAxis().Direction()) * e.MajorRadius(),
                                   .ratio = e.MinorRadius() / e.MajorRadius(),
                                   .normal = vecOf(e.Axis().Direction()),
                                   .startParameter = whole ? 0.0 : std::remainder(first, kTwoPi),
                                   .endParameter = whole ? 0.0 : std::remainder(last, kTwoPi)},
            .reversed = reversed};
    }
    default:
        break;
    }
    // A B-spline, or another curve made one.
    const occ::handle<Geom_Curve> trimmed = new Geom_TrimmedCurve(curve, first, last);
    const occ::handle<Geom_BSplineCurve> spline = GeomConvert::CurveToBSplineCurve(trimmed);
    SplineEntity s;
    s.degree = spline->Degree();
    const auto& poles = spline->Poles();
    for (int i = poles.Lower(); i <= poles.Upper(); ++i) {
        s.controlPoints.push_back(vecOf(poles.Value(i)));
    }
    const NCollection_Array1<double>* weights = spline->Weights();
    for (int i = poles.Lower(); i <= poles.Upper(); ++i) {
        s.weights.push_back(weights != nullptr ? weights->Value(i) : 1.0);
    }
    const auto& knots = spline->Knots();
    const auto& mults = spline->Multiplicities();
    for (int i = knots.Lower(); i <= knots.Upper(); ++i) {
        for (int k = 0; k < mults.Value(i); ++k) {
            s.knots.push_back(knots.Value(i));
        }
    }
    return RegionEdge{.shape = s, .reversed = reversed};
}

std::optional<RegionLoop> loopBack(const TopoDS_Wire& wire, const TopoDS_Face& face)
{
    RegionLoop loop;
    for (BRepTools_WireExplorer e(wire, face); e.More(); e.Next()) {
        const auto edge = edgeBack(e.Current(), e.Orientation());
        if (!edge) {
            return std::nullopt;
        }
        loop.push_back(*edge);
    }
    return loop;
}

std::optional<RegionEntity> regionBack(const TopoDS_Face& face, const Vec3& facing)
{
    // The faces are coplanar with `facing`: the loops are oriented about it.
    if (occ::handle<Geom_Plane>::DownCast(BRep_Tool::Surface(face)).IsNull()) {
        return std::nullopt;
    }
    RegionEntity region{.normal = facing, .loops = {}};
    const TopoDS_Wire outer = BRepTools::OuterWire(face);
    const auto first = loopBack(outer, face);
    if (!first) {
        return std::nullopt;
    }
    region.loops.push_back(*first);
    for (TopExp_Explorer w(face, TopAbs_WIRE); w.More(); w.Next()) {
        const TopoDS_Wire& wire = TopoDS::Wire(w.Current());
        if (wire.IsSame(outer)) {
            continue;
        }
        const auto hole = loopBack(wire, face);
        if (!hole) {
            return std::nullopt;
        }
        region.loops.push_back(*hole);
    }
    orientLoops(region);
    return region;
}

NCollection_List<TopoDS_Shape> facesOf(std::span<const RegionEntity> regions, bool& ok)
{
    NCollection_List<TopoDS_Shape> list;
    for (const RegionEntity& region : regions) {
        const auto face = faceOf(region);
        if (!face) {
            ok = false;
            return list;
        }
        list.Append(*face);
    }
    return list;
}

} // namespace

std::optional<EdgeShape> edgeShapeOf(const TopoDS_Edge& edge)
{
    const auto back = edgeBack(edge, TopAbs_FORWARD);
    if (!back) {
        return std::nullopt;
    }
    return back->shape;
}

TopoDS_Edge occtEdgeOf(const EdgeShape& shape)
{
    return edgeOf(RegionEdge{.shape = shape});
}

std::optional<TopoDS_Face> regionFace(const RegionEntity& region)
{
    return faceOf(region);
}

std::optional<RegionEntity> throughOcct(const RegionEntity& region, double /*tol*/)
{
    try {
        const auto face = faceOf(region);
        if (!face) {
            return std::nullopt;
        }
        return regionBack(*face, region.normal.normalized());
    } catch (const Standard_Failure&) {
        return std::nullopt;
    }
}

tl::expected<std::vector<RegionEntity>, BooleanProblem>
occtBoolean(RegionBoolean op, std::span<const RegionEntity> first,
            std::span<const RegionEntity> second, double tol)
{
    if (first.empty()) {
        return std::vector<RegionEntity>{};
    }
    const Vec3 facing = first.front().normal.normalized();
    try {
        bool ok = true;
        NCollection_List<TopoDS_Shape> arguments;
        NCollection_List<TopoDS_Shape> tools;
        if (op == RegionBoolean::Union && second.empty()) {
            if (first.size() == 1) {
                return std::vector<RegionEntity>{first.front()};
            }
            arguments = facesOf(first.first(1), ok);
            tools = facesOf(first.subspan(1), ok);
        } else {
            arguments = facesOf(first, ok);
            tools = facesOf(second, ok);
        }
        if (!ok) {
            return tl::unexpected(BooleanProblem::Failed);
        }
        const auto run =
            [&](BRepAlgoAPI_BooleanOperation& algorithm) -> std::optional<TopoDS_Shape> {
            algorithm.SetArguments(arguments);
            algorithm.SetTools(tools);
            algorithm.SetFuzzyValue(tol);
            algorithm.Build();
            if (!algorithm.IsDone() || algorithm.HasErrors()) {
                return std::nullopt;
            }
            return algorithm.Shape();
        };
        std::optional<TopoDS_Shape> shape;
        if (op == RegionBoolean::Union) {
            BRepAlgoAPI_Fuse fuse;
            shape = run(fuse);
        } else if (op == RegionBoolean::Subtract) {
            BRepAlgoAPI_Cut cut;
            shape = run(cut);
        } else {
            BRepAlgoAPI_Common common;
            shape = run(common);
        }
        if (!shape) {
            return tl::unexpected(BooleanProblem::Failed);
        }
        ShapeUpgrade_UnifySameDomain unify(*shape, true, true, false);
        unify.Build();
        std::vector<RegionEntity> out;
        for (TopExp_Explorer f(unify.Shape(), TopAbs_FACE); f.More(); f.Next()) {
            const auto region = regionBack(TopoDS::Face(f.Current()), facing);
            if (!region) {
                return tl::unexpected(BooleanProblem::Failed);
            }
            out.push_back(*region);
        }
        return out;
    } catch (const Standard_Failure&) {
        return tl::unexpected(BooleanProblem::Failed);
    }
}

} // namespace fem::geom::detail
