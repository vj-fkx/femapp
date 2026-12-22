// Feature 019b (design §5.7, REQ-019b-30): the isolines of the curved faces
// of a solid, clipped by the boundary of each face with the hatcher of
// OpenCASCADE, as the isolines of its viewers are.

#include "detail/occt_bridge.hpp"
#include "detail/solid_shape.hpp"

#include <fem/geom/solid.hpp>

#include <BRepAdaptor_Surface.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepTools.hxx>
#include <BRep_Tool.hxx>
#include <Geom2dAdaptor_Curve.hxx>
#include <Geom2dHatch_Hatcher.hxx>
#include <Geom2dHatch_Intersector.hxx>
#include <Geom2d_Curve.hxx>
#include <Geom2d_Line.hxx>
#include <GeomAbs_SurfaceType.hxx>
#include <Geom_Curve.hxx>
#include <Geom_Surface.hxx>
#include <HatchGen_Domain.hxx>
#include <Precision.hxx>
#include <Standard_Failure.hxx>
#include <TopAbs_ShapeEnum.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Face.hxx>
#include <gp_Dir2d.hxx>
#include <gp_Pnt.hxx>
#include <gp_Pnt2d.hxx>

#include <algorithm>
#include <cstddef>
#include <mutex>
#include <span>
#include <vector>

namespace fem::geom {

namespace {

// The tolerances of the hatcher, as the isolines of the OCCT viewers.
constexpr double kIntersectorConfusion = 1e-10;
constexpr double kIntersectorTangency = 1e-10;
constexpr double kHatcherConfusion2d = 1e-8;
constexpr double kHatcherConfusion3d = 1e-8;

// The `count` values of one direction from `first` to `last`. Periodic: a
// step of (last - first) / count, from half a step, so that no isoline
// lies on the seam (a boundary of the face); else the inner values only.
std::vector<double> isoValues(double first, double last, bool periodic, int count)
{
    std::vector<double> values;
    values.reserve(static_cast<std::size_t>(count));
    for (int k = 0; k < count; ++k) {
        values.push_back(periodic ? first + (k + 0.5) * (last - first) / count
                                  : first + (k + 1) * (last - first) / (count + 1));
    }
    return values;
}

// The pieces of the isoline at `value` (u when `alongV`, the line running
// in v; else v) inside the face, as curves of the drawing.
void addIsoline(const occ::handle<Geom_Surface>& surface, Geom2dHatch_Hatcher& hatcher,
                double value, bool alongV, std::vector<EdgeShape>& out)
{
    const occ::handle<Geom2d_Line> line =
        alongV ? new Geom2d_Line(gp_Pnt2d(value, 0.0), gp_Dir2d(0.0, 1.0))
               : new Geom2d_Line(gp_Pnt2d(0.0, value), gp_Dir2d(1.0, 0.0));
    const int index = hatcher.AddHatching(Geom2dAdaptor_Curve(line));
    hatcher.Trim(index);
    hatcher.ComputeDomains(index);
    if (!hatcher.IsDone(index)) {
        hatcher.RemHatching(index);
        return;
    }
    const occ::handle<Geom_Curve> iso = alongV ? surface->UIso(value) : surface->VIso(value);
    for (int d = 1; d <= hatcher.NbDomains(index); ++d) {
        const HatchGen_Domain& domain = hatcher.Domain(index, d);
        if (!domain.HasFirstPoint() || !domain.HasSecondPoint()) {
            continue; // the face is bounded: an open piece is a failure
        }
        const double first = domain.FirstPoint().Parameter();
        const double last = domain.SecondPoint().Parameter();
        // A piece at a pole (all its points on one) is left out.
        const gp_Pnt a = iso->Value(first);
        const gp_Pnt m = iso->Value((first + last) / 2.0);
        const gp_Pnt b = iso->Value(last);
        if (last - first <= Precision::PConfusion() ||
            std::max({a.Distance(m), m.Distance(b), a.Distance(b)}) <= Precision::Confusion()) {
            continue;
        }
        BRepBuilderAPI_MakeEdge edge(iso, first, last);
        if (!edge.IsDone()) {
            continue;
        }
        if (auto shape = detail::edgeShapeOf(edge.Edge())) {
            out.push_back(std::move(*shape));
        }
    }
    hatcher.RemHatching(index);
}

void addFaceIsolines(const TopoDS_Face& face, int count, std::vector<EdgeShape>& out)
{
    const BRepAdaptor_Surface adaptor(face, false);
    if (adaptor.GetType() == GeomAbs_Plane) {
        return;
    }
    const occ::handle<Geom_Surface> surface = BRep_Tool::Surface(face);
    Geom2dHatch_Hatcher hatcher(
        Geom2dHatch_Intersector(kIntersectorConfusion, kIntersectorTangency), kHatcherConfusion2d,
        kHatcherConfusion3d, true, false);
    // The boundary as the face has it, forward: the pcurve of each edge, with
    // its orientation (a seam comes twice, once each way).
    const TopoDS_Face forward = TopoDS::Face(face.Oriented(TopAbs_FORWARD));
    for (TopExp_Explorer it(forward, TopAbs_EDGE); it.More(); it.Next()) {
        const TopoDS_Edge& edge = TopoDS::Edge(it.Current());
        double first = 0.0;
        double last = 0.0;
        const occ::handle<Geom2d_Curve> pcurve =
            BRep_Tool::CurveOnSurface(edge, forward, first, last);
        if (pcurve.IsNull()) {
            continue;
        }
        hatcher.AddElement(Geom2dAdaptor_Curve(pcurve, first, last), edge.Orientation());
    }
    double u0 = 0.0, u1 = 0.0, v0 = 0.0, v1 = 0.0;
    BRepTools::UVBounds(forward, u0, u1, v0, v1);
    for (const double u : isoValues(u0, u1, adaptor.IsUPeriodic(), count)) {
        addIsoline(surface, hatcher, u, true, out);
    }
    for (const double v : isoValues(v0, v1, adaptor.IsVPeriodic(), count)) {
        addIsoline(surface, hatcher, v, false, out);
    }
}

} // namespace

std::span<const EdgeShape> SolidShape::isolines(int count) const
{
    const std::scoped_lock lock(m_mutex);
    if (count != m_isolineCount) {
        m_isolines.clear();
        for (TopExp_Explorer it(m_root, TopAbs_FACE); it.More(); it.Next()) {
            const std::size_t before = m_isolines.size();
            try {
                addFaceIsolines(TopoDS::Face(it.Current()), count, m_isolines);
            } catch (const Standard_Failure&) {
                // A face the hatcher refuses shows its edges only.
                m_isolines.erase(m_isolines.begin() + static_cast<std::ptrdiff_t>(before),
                                 m_isolines.end());
            }
        }
        m_isolineCount = count;
    }
    return m_isolines;
}

std::span<const EdgeShape> solidIsolines(const SolidEntity& solid, int count)
{
    return solidIsolines(*solid.shape, count);
}

std::span<const EdgeShape> solidIsolines(const SolidShape& shape, int count)
{
    const int clamped = std::clamp(count, 0, kMaxIsolines);
    if (clamped == 0) {
        return {};
    }
    return shape.isolines(clamped);
}

} // namespace fem::geom
