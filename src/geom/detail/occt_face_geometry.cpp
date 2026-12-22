// Feature 027 (design §5.3, ADR 0026): the faces and edges of a solid or of
// a surface for the mesher, over Geom_Surface and Geom2d_Curve.
//
// Thread safety: the objects made here hold only handles to geometries that
// nobody changes any more (copies placed by their location), and evaluate
// them through the const EvalD0 / EvalD2 of OpenCASCADE, which keep no
// state; a projection makes its own adaptor and extrema on the stack. No
// adaptor with a cache is shared.
//
// Orientation (checked by test_face_geometry.cpp): the loops are read from
// the face turned FORWARD, where OpenCASCADE keeps the material on the left
// of every edge use in (u, v): the outer wire runs counterclockwise and the
// holes clockwise. For a face that the shape uses REVERSED, every loop is
// then turned around (the uses in the opposite order, each reversed), as
// exploring the reversed face would give: its loops run clockwise, and
// TopoFace::reversed says so.

#include "detail/solid_shape.hpp"

#include <fem/geom/curve.hpp>
#include <fem/geom/face_geometry.hpp>

#include <BRepTools.hxx>
#include <BRepTools_WireExplorer.hxx>
#include <BRep_Tool.hxx>
#include <BndLib_Add3dCurve.hxx>
#include <Bnd_Box.hxx>
#include <Extrema_GenLocateExtPS.hxx>
#include <Extrema_POnSurf.hxx>
#include <Geom2d_Curve.hxx>
#include <GeomAPI_ProjectPointOnSurf.hxx>
#include <GeomAdaptor_Curve.hxx>
#include <GeomAdaptor_Surface.hxx>
#include <Geom_BSplineCurve.hxx>
#include <Geom_Curve.hxx>
#include <Geom_Surface.hxx>
#include <Geom_TrimmedCurve.hxx>
#include <Precision.hxx>
#include <Standard_Failure.hxx>
#include <TopAbs_Orientation.hxx>
#include <TopAbs_ShapeEnum.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Iterator.hxx>
#include <TopoDS_Vertex.hxx>
#include <TopoDS_Wire.hxx>
#include <gp_Pnt.hxx>
#include <gp_Pnt2d.hxx>
#include <gp_Vec.hxx>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <memory>
#include <optional>
#include <stdexcept>
#include <utility>
#include <vector>

namespace fem::geom {

namespace {

Vec3 vecOf(const gp_XYZ& p)
{
    return {p.X(), p.Y(), p.Z()};
}

// --- The curve of an edge -------------------------------------------------------

// REQ-027-14: the 3D curve of an edge with the parameter of OpenCASCADE, on
// [first, last].
class OcctCurve final : public Curve
{
public:
    OcctCurve(occ::handle<Geom_Curve> curve, double first, double last, bool closed)
        : m_curve(std::move(curve))
        , m_first(first)
        , m_last(last)
        , m_closed(closed)
    {
        Bnd_Box bounds;
        BndLib_Add3dCurve::Add(GeomAdaptor_Curve(m_curve, m_first, m_last), 0.0, bounds);
        double x0 = 0.0, y0 = 0.0, z0 = 0.0, x1 = 0.0, y1 = 0.0, z1 = 0.0;
        if (!bounds.IsVoid()) {
            bounds.Get(x0, y0, z0, x1, y1, z1);
        }
        const double gap = bounds.IsVoid() ? 0.0 : bounds.GetGap();
        m_box = Box{.min = Vec3(x0 + gap, y0 + gap, z0 + gap),
                    .max = Vec3(x1 - gap, y1 - gap, z1 - gap)};
        // The knots inside where the tangent may jump (C0 at most).
        occ::handle<Geom_Curve> basis = m_curve;
        while (const auto trimmed = occ::handle<Geom_TrimmedCurve>::DownCast(basis)) {
            basis = trimmed->BasisCurve();
        }
        m_breaks.push_back(m_first);
        if (const auto spline = occ::handle<Geom_BSplineCurve>::DownCast(basis)) {
            for (int i = 1; i <= spline->NbKnots(); ++i) {
                const double k = spline->Knot(i);
                if (k > m_first && k < m_last && spline->Multiplicity(i) >= spline->Degree()) {
                    m_breaks.push_back(k);
                }
            }
        }
        m_breaks.push_back(m_last);
    }

    [[nodiscard]] CurveKind kind() const noexcept override { return CurveKind::Other; }
    [[nodiscard]] Interval domain() const noexcept override
    {
        return {.t0 = m_first, .t1 = m_last};
    }
    [[nodiscard]] bool closed() const noexcept override { return m_closed; }
    [[nodiscard]] Vec3 point(double t) const override
    {
        return vecOf(m_curve->EvalD0(clamp(t)).XYZ());
    }
    [[nodiscard]] CurveDerivatives derivatives(double t) const override
    {
        const Geom_Curve::ResD2 r = m_curve->EvalD2(clamp(t));
        return {
            .point = vecOf(r.Point.XYZ()), .first = vecOf(r.D1.XYZ()), .second = vecOf(r.D2.XYZ())};
    }
    [[nodiscard]] Box box() const override { return m_box; }
    [[nodiscard]] std::vector<double> breaks() const override { return m_breaks; }
    [[nodiscard]] std::unique_ptr<Curve> piece(double a, double b) const override
    {
        if (m_first > a || a >= b || b > m_last) {
            throw std::invalid_argument("OcctCurve::piece: not inside the domain");
        }
        return std::make_unique<OcctCurve>(m_curve, a, b, false);
    }

private:
    [[nodiscard]] double clamp(double t) const { return std::clamp(t, m_first, m_last); }

    occ::handle<Geom_Curve> m_curve;
    double m_first;
    double m_last;
    bool m_closed;
    Box m_box;
    std::vector<double> m_breaks;
};

// --- The surface of a face ------------------------------------------------------

class OcctFaceSurface final : public FaceSurface
{
public:
    OcctFaceSurface(occ::handle<Geom_Surface> surface, std::array<double, 4> domain, double size)
        : m_surface(std::move(surface))
        , m_domain(domain)
        , m_size(size)
    {
        if (m_surface->IsUPeriodic()) {
            m_period[0] = m_surface->UPeriod();
        }
        if (m_surface->IsVPeriodic()) {
            m_period[1] = m_surface->VPeriod();
        }
    }

    [[nodiscard]] SurfacePoint at(const Vec2& uv) const override
    {
        const Geom_Surface::ResD2 r = m_surface->EvalD2(uv.x(), uv.y());
        return {.point = vecOf(r.Point.XYZ()),
                .du = vecOf(r.D1U.XYZ()),
                .dv = vecOf(r.D1V.XYZ()),
                .duu = vecOf(r.D2U.XYZ()),
                .duv = vecOf(r.D2UV.XYZ()),
                .dvv = vecOf(r.D2V.XYZ())};
    }

    [[nodiscard]] Vec3 point(const Vec2& uv) const override
    {
        return vecOf(m_surface->EvalD0(uv.x(), uv.y()).XYZ());
    }

    // Near the hint first (a local search); the whole face when there is no
    // hint, or the local search fails or lands farther than the face's
    // size from p. Nothing when both fail, or the nearest point is farther
    // from p than the face's size (a point not meant for this face).
    [[nodiscard]] std::optional<Vec2> project(const Vec3& p,
                                              const Vec2* hint = nullptr) const override
    {
        const gp_Pnt target(p.x(), p.y(), p.z());
        std::optional<Vec2> best;
        double bestDistance = 0.0;
        try {
            if (hint != nullptr && hint->allFinite()) {
                const GeomAdaptor_Surface adaptor(m_surface);
                Extrema_GenLocateExtPS local(adaptor);
                local.Perform(target, hint->x(), hint->y(), true);
                if (local.IsDone()) {
                    double u = 0.0;
                    double v = 0.0;
                    local.Point().Parameter(u, v);
                    best = Vec2(u, v);
                    bestDistance = std::sqrt(local.SquareDistance());
                }
            }
            if (!best || bestDistance > m_size * kNear) {
                const GeomAPI_ProjectPointOnSurf global(target, m_surface, m_domain[0], m_domain[1],
                                                        m_domain[2], m_domain[3]);
                if (global.IsDone() && global.NbPoints() > 0 &&
                    (!best || global.LowerDistance() < bestDistance)) {
                    double u = 0.0;
                    double v = 0.0;
                    global.LowerDistanceParameters(u, v);
                    best = Vec2(u, v);
                    bestDistance = global.LowerDistance();
                }
            }
        } catch (const Standard_Failure&) {
            return std::nullopt;
        }
        if (!best || !best->allFinite() || bestDistance > m_size) {
            return std::nullopt;
        }
        return best;
    }

    [[nodiscard]] std::array<double, 4> domain() const override { return m_domain; }
    [[nodiscard]] std::array<std::optional<double>, 2> period() const override { return m_period; }

private:
    // A local result farther than this part of the face's size is checked
    // against the global search.
    static constexpr double kNear = 1e-3;

    occ::handle<Geom_Surface> m_surface;
    std::array<double, 4> m_domain;
    std::array<std::optional<double>, 2> m_period;
    double m_size; // the diagonal of the face's box, at least the tolerance
};

class OcctFaceCurve final : public FaceCurve2d
{
public:
    explicit OcctFaceCurve(occ::handle<Geom2d_Curve> curve)
        : m_curve(std::move(curve))
    {}

    [[nodiscard]] Vec2 uv(double t) const override
    {
        const gp_Pnt2d p = m_curve->EvalD0(t);
        return {p.X(), p.Y()};
    }

private:
    occ::handle<Geom2d_Curve> m_curve;
};

// --- The topology ---------------------------------------------------------------

// The uses of the edges of `wire` in the forward face, in the order they
// connect (BRepTools_WireExplorer), or in the order of the wire when the
// explorer does not see them all.
std::vector<TopoDS_Edge> usesOf(const TopoDS_Wire& wire, const TopoDS_Face& face)
{
    std::vector<TopoDS_Edge> inWire;
    for (TopExp_Explorer it(wire, TopAbs_EDGE); it.More(); it.Next()) {
        inWire.push_back(TopoDS::Edge(it.Current()));
    }
    std::vector<TopoDS_Edge> ordered;
    try {
        for (BRepTools_WireExplorer it(wire, face); it.More(); it.Next()) {
            ordered.push_back(TopoDS::Edge(it.Current()));
        }
    } catch (const Standard_Failure&) {
        ordered.clear();
    }
    return ordered.size() == inWire.size() ? ordered : inWire;
}

double diagonalOf(const TopoDS_Shape& shape)
{
    Bnd_Box bounds;
    for (TopExp_Explorer it(shape, TopAbs_EDGE); it.More(); it.Next()) {
        const TopoDS_Edge& edge = TopoDS::Edge(it.Current());
        if (BRep_Tool::Degenerated(edge)) {
            continue;
        }
        double first = 0.0;
        double last = 0.0;
        const occ::handle<Geom_Curve> curve = BRep_Tool::Curve(edge, first, last);
        if (!curve.IsNull()) {
            BndLib_Add3dCurve::Add(GeomAdaptor_Curve(curve, first, last), 0.0, bounds);
        }
    }
    return bounds.IsVoid() ? 0.0 : std::sqrt(bounds.SquareExtent());
}

} // namespace

namespace detail {

ShellTopology makeShellTopology(const SolidShape& shape)
{
    ShellTopology out;
    const TopoDS_Shape& root = shape.root();
    if (root.IsNull()) {
        return out;
    }
    try {
        out.tolerance =
            std::max(BRep_Tool::MaxTolerance(root, TopAbs_VERTEX), Precision::Confusion());

        ShapeMap edges;
        TopExp::MapShapes(root, TopAbs_EDGE, edges);
        out.edges.resize(static_cast<std::size_t>(edges.Extent()));
        for (int i = 1; i <= edges.Extent(); ++i) {
            const TopoDS_Edge edge = TopoDS::Edge(edges(i).Oriented(TopAbs_FORWARD));
            TopoEdge& e = out.edges[static_cast<std::size_t>(i - 1)];
            BRep_Tool::Range(edge, e.first, e.last);
            TopoDS_Vertex start;
            TopoDS_Vertex end;
            TopExp::Vertices(edge, start, end);
            if (BRep_Tool::Degenerated(edge)) {
                e.degenerate = true;
                if (!start.IsNull()) {
                    e.point = vecOf(BRep_Tool::Pnt(start).XYZ());
                }
                continue;
            }
            double first = 0.0;
            double last = 0.0;
            // Placed by its location: a copy that only this topology holds.
            occ::handle<Geom_Curve> curve = BRep_Tool::Curve(edge, first, last);
            if (curve.IsNull()) {
                throw std::runtime_error("makeShellTopology: an edge without a 3D curve");
            }
            const bool closed = !start.IsNull() && start.IsSame(end);
            e.curve = std::make_shared<const OcctCurve>(std::move(curve), e.first, e.last, closed);
            e.point = e.curve->point(e.first);
        }

        for (TopExp_Explorer it(root, TopAbs_FACE); it.More(); it.Next()) {
            const TopoDS_Face& used = TopoDS::Face(it.Current());
            const TopoDS_Face face = TopoDS::Face(used.Oriented(TopAbs_FORWARD));
            const int index = static_cast<int>(out.faces.size());
            TopoFace f;
            f.reversed = used.Orientation() == TopAbs_REVERSED;

            occ::handle<Geom_Surface> surface = BRep_Tool::Surface(face); // placed
            if (surface.IsNull()) {
                throw std::runtime_error("makeShellTopology: a face without a surface");
            }
            std::array<double, 4> domain{};
            BRepTools::UVBounds(face, domain[0], domain[1], domain[2], domain[3]);
            const double size = std::max(diagonalOf(face), out.tolerance);
            f.surface = std::make_shared<const OcctFaceSurface>(std::move(surface), domain, size);

            // The outer wire first, then the holes in the order of the face.
            const TopoDS_Wire outer = BRepTools::OuterWire(face);
            std::vector<TopoDS_Wire> wires;
            if (!outer.IsNull()) {
                wires.push_back(outer);
            }
            for (TopoDS_Iterator w(face); w.More(); w.Next()) {
                if (w.Value().ShapeType() == TopAbs_WIRE && !w.Value().IsSame(outer)) {
                    wires.push_back(TopoDS::Wire(w.Value()));
                }
            }
            for (const TopoDS_Wire& wire : wires) {
                std::vector<FaceEdgeUse> loop;
                for (const TopoDS_Edge& use : usesOf(wire, face)) {
                    const int k = edges.FindIndex(use);
                    if (k < 1) {
                        throw std::runtime_error("makeShellTopology: an edge not in the map");
                    }
                    double from = 0.0;
                    double to = 0.0;
                    // With the use's orientation: the two pcurves of a seam.
                    occ::handle<Geom2d_Curve> pcurve =
                        BRep_Tool::CurveOnSurface(use, face, from, to);
                    if (pcurve.IsNull()) {
                        throw std::runtime_error("makeShellTopology: an edge without a pcurve");
                    }
                    loop.push_back(FaceEdgeUse{
                        .edge = k - 1,
                        .reversed = use.Orientation() == TopAbs_REVERSED,
                        .pcurve = std::make_shared<const OcctFaceCurve>(std::move(pcurve))});
                    std::vector<int>& faces = out.edges[static_cast<std::size_t>(k - 1)].faces;
                    if (std::ranges::find(faces, index) == faces.end()) {
                        faces.push_back(index);
                    }
                }
                if (f.reversed) {
                    std::ranges::reverse(loop);
                    for (FaceEdgeUse& use : loop) {
                        use.reversed = !use.reversed;
                    }
                }
                f.loops.push_back(std::move(loop));
            }
            out.faces.push_back(std::move(f));
        }
    } catch (const Standard_Failure&) {
        return {};
    } catch (const std::runtime_error&) {
        return {};
    }
    return out;
}

} // namespace detail

namespace {

const ShellTopology& topologyOf(const std::shared_ptr<const SolidShape>& shape)
{
    static const ShellTopology none;
    return shape ? shape->topology() : none;
}

} // namespace

const ShellTopology& shellTopology(const SolidEntity& solid)
{
    return topologyOf(solid.shape);
}

const ShellTopology& shellTopology(const SurfaceEntity& surface)
{
    return topologyOf(surface.shape);
}

} // namespace fem::geom
