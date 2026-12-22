// Feature 019b, T07 and T08 (design §4.3, §5.8, ADR 0018): a solid of
// OpenCASCADE as plain data and back.

#include "detail/solid_record_check.hpp"
#include "detail/solid_shape.hpp"

#include <fem/geom/solid_record.hpp>
#include <fem/geom/surface.hpp>

#include <BRep_Builder.hxx>
#include <BRep_Tool.hxx>
#include <Geom2d_BSplineCurve.hxx>
#include <Geom2d_BezierCurve.hxx>
#include <Geom2d_Circle.hxx>
#include <Geom2d_Conic.hxx>
#include <Geom2d_Curve.hxx>
#include <Geom2d_Ellipse.hxx>
#include <Geom2d_Hyperbola.hxx>
#include <Geom2d_Line.hxx>
#include <Geom2d_OffsetCurve.hxx>
#include <Geom2d_Parabola.hxx>
#include <Geom2d_TrimmedCurve.hxx>
#include <Geom_BSplineCurve.hxx>
#include <Geom_BSplineSurface.hxx>
#include <Geom_BezierCurve.hxx>
#include <Geom_BezierSurface.hxx>
#include <Geom_Circle.hxx>
#include <Geom_ConicalSurface.hxx>
#include <Geom_Curve.hxx>
#include <Geom_CylindricalSurface.hxx>
#include <Geom_ElementarySurface.hxx>
#include <Geom_Ellipse.hxx>
#include <Geom_Hyperbola.hxx>
#include <Geom_Line.hxx>
#include <Geom_OffsetCurve.hxx>
#include <Geom_OffsetSurface.hxx>
#include <Geom_Parabola.hxx>
#include <Geom_Plane.hxx>
#include <Geom_RectangularTrimmedSurface.hxx>
#include <Geom_SphericalSurface.hxx>
#include <Geom_Surface.hxx>
#include <Geom_SurfaceOfLinearExtrusion.hxx>
#include <Geom_SurfaceOfRevolution.hxx>
#include <Geom_ToroidalSurface.hxx>
#include <Geom_TrimmedCurve.hxx>
#include <NCollection_Array1.hxx>
#include <NCollection_Array2.hxx>
#include <Standard_Failure.hxx>
#include <Standard_Transient.hxx>
#include <TopAbs.hxx>
#include <TopAbs_Orientation.hxx>
#include <TopAbs_ShapeEnum.hxx>
#include <TopExp.hxx>
#include <TopLoc_Location.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Iterator.hxx>
#include <TopoDS_Shell.hxx>
#include <TopoDS_Solid.hxx>
#include <TopoDS_Vertex.hxx>
#include <TopoDS_Wire.hxx>
#include <gp_Ax1.hxx>
#include <gp_Ax2.hxx>
#include <gp_Ax22d.hxx>
#include <gp_Ax3.hxx>
#include <gp_Dir.hxx>
#include <gp_Dir2d.hxx>
#include <gp_Lin.hxx>
#include <gp_Lin2d.hxx>
#include <gp_Pnt.hxx>
#include <gp_Pnt2d.hxx>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <span>
#include <unordered_map>
#include <utility>
#include <vector>

namespace fem::geom {

namespace {

// A new geometry, owned by its handle from the start.
template <typename T, typename... Args>
occ::handle<T> handleOf(Args&&... args)
{
    // NOLINTNEXTLINE(cppcoreguidelines-owning-memory): the handle owns it.
    return occ::handle<T>(new T(std::forward<Args>(args)...));
}

// --- Errors -------------------------------------------------------------------

struct RecordError
{
    RecordProblem problem;
};

[[noreturn]] void fail(RecordProblem problem)
{
    throw RecordError{problem};
}

// --- Numbers in and out -------------------------------------------------------

// Reads the numbers of a record in order, refusing to read past the end.
class Cursor
{
public:
    explicit Cursor(const GeometryRecord& record)
        : m_values(record.values)
        , m_ints(record.ints)
    {}

    double value()
    {
        if (m_value >= m_values.size()) {
            fail(RecordProblem::BadIndex);
        }
        return m_values[m_value++];
    }
    std::int32_t integer()
    {
        if (m_int >= m_ints.size()) {
            fail(RecordProblem::BadIndex);
        }
        return m_ints[m_int++];
    }
    // A count from 1 up to `most`.
    int count(int most = 1 << 24)
    {
        const std::int32_t n = integer();
        if (n < 1 || n > most) {
            fail(RecordProblem::BadIndex);
        }
        return n;
    }
    bool flag() { return integer() != 0; }
    // Every number read, none left over.
    void end() const
    {
        if (m_value != m_values.size() || m_int != m_ints.size()) {
            fail(RecordProblem::BadIndex);
        }
    }

private:
    std::span<const double> m_values;
    std::span<const std::int32_t> m_ints;
    std::size_t m_value = 0;
    std::size_t m_int = 0;
};

void put(std::vector<double>& out, const gp_XYZ& p)
{
    out.insert(out.end(), {p.X(), p.Y(), p.Z()});
}

void put(std::vector<double>& out, const gp_XY& p)
{
    out.insert(out.end(), {p.X(), p.Y()});
}

gp_XYZ xyz(Cursor& in)
{
    const double x = in.value();
    const double y = in.value();
    const double z = in.value();
    return {x, y, z};
}

gp_XY xy(Cursor& in)
{
    const double x = in.value();
    const double y = in.value();
    return {x, y};
}

gp_Dir direction(Cursor& in)
{
    const gp_XYZ d = xyz(in);
    if (!(d.Modulus() > 0.0)) {
        fail(RecordProblem::BadIndex);
    }
    return {d};
}

gp_Dir2d direction2d(Cursor& in)
{
    const gp_XY d = xy(in);
    if (!(d.Modulus() > 0.0)) {
        fail(RecordProblem::BadIndex);
    }
    return {d};
}

// gp_Ax2: the location, the main (z) and the x directions.
void put(std::vector<double>& out, const gp_Ax2& a)
{
    put(out, a.Location().XYZ());
    put(out, a.Direction().XYZ());
    put(out, a.XDirection().XYZ());
}

gp_Ax2 ax2(Cursor& in)
{
    const gp_Pnt at(xyz(in));
    const gp_Dir z = direction(in);
    const gp_Dir x = direction(in);
    return {at, z, x};
}

// gp_Ax3 may be left handed: its y as well.
void put(std::vector<double>& out, const gp_Ax3& a)
{
    put(out, a.Location().XYZ());
    put(out, a.Direction().XYZ());
    put(out, a.XDirection().XYZ());
    put(out, a.YDirection().XYZ());
}

gp_Ax3 ax3(Cursor& in)
{
    const gp_Pnt at(xyz(in));
    const gp_Dir z = direction(in);
    const gp_Dir x = direction(in);
    const gp_Dir y = direction(in);
    gp_Ax3 a(at, z, x);
    if (a.YDirection().Dot(y) < 0.0) {
        a.YReverse();
    }
    return a;
}

// gp_Ax22d: the location and both directions (it may be indirect).
void put(std::vector<double>& out, const gp_Ax22d& a)
{
    put(out, a.Location().XY());
    put(out, a.XDirection().XY());
    put(out, a.YDirection().XY());
}

gp_Ax22d ax22d(Cursor& in)
{
    const gp_Pnt2d at(xy(in));
    const gp_Dir2d x = direction2d(in);
    const gp_Dir2d y = direction2d(in);
    return {at, x, y};
}

template <typename Kind>
GeometryRecord recordOf(Kind kind)
{
    return GeometryRecord{.kind = static_cast<std::uint8_t>(kind), .values = {}, .ints = {}};
}

// The poles, weights and knots of a B-spline or a Bézier, written in the
// same order for the 3D and 2D curves.
template <typename Curve>
void putPoles(GeometryRecord& r, const Curve& c, bool rational)
{
    for (int i = 1; i <= c.NbPoles(); ++i) {
        put(r.values, c.Pole(i).XYZ());
    }
    if (rational) {
        for (int i = 1; i <= c.NbPoles(); ++i) {
            r.values.push_back(c.Weight(i));
        }
    }
}

template <typename Curve>
void putPoles2d(GeometryRecord& r, const Curve& c, bool rational)
{
    for (int i = 1; i <= c.NbPoles(); ++i) {
        put(r.values, c.Pole(i).XY());
    }
    if (rational) {
        for (int i = 1; i <= c.NbPoles(); ++i) {
            r.values.push_back(c.Weight(i));
        }
    }
}

template <typename Spline>
void putSplineHead(GeometryRecord& r, const Spline& s)
{
    r.ints = {s.Degree(), s.IsPeriodic() ? 1 : 0, s.IsRational() ? 1 : 0, s.NbPoles(), s.NbKnots()};
    for (int i = 1; i <= s.NbKnots(); ++i) {
        r.ints.push_back(s.Multiplicity(i));
    }
}

template <typename Spline>
void putKnots(GeometryRecord& r, const Spline& s)
{
    for (int i = 1; i <= s.NbKnots(); ++i) {
        r.values.push_back(s.Knot(i));
    }
}

NCollection_Array1<double> doubles(Cursor& in, int n)
{
    NCollection_Array1<double> out(1, n);
    for (int i = 1; i <= n; ++i) {
        out.SetValue(i, in.value());
    }
    return out;
}

NCollection_Array1<int> counts(Cursor& in, int n)
{
    NCollection_Array1<int> out(1, n);
    for (int i = 1; i <= n; ++i) {
        out.SetValue(i, in.count());
    }
    return out;
}

// Each geometry gets an index the first time it is met (by its handle), its
// basis before it. The table holds the handles it has met: a geometry moved
// by a location is a copy no shape keeps, and its address, once freed,
// could come back as another geometry's.
template <typename Handle>
class Table
{
public:
    explicit Table(std::vector<GeometryRecord>& records)
        : m_records(records)
    {}

    // The index of `geometry`, or -1 if not met yet.
    [[nodiscard]] int find(const Handle& geometry) const
    {
        const auto it = m_index.find(geometry.get());
        return it == m_index.end() ? -1 : it->second;
    }
    int add(const Handle& geometry, GeometryRecord record)
    {
        const auto index = static_cast<int>(m_records.size());
        m_records.push_back(std::move(record));
        m_index.emplace(geometry.get(), index);
        m_kept.push_back(geometry);
        return index;
    }

private:
    std::vector<GeometryRecord>& m_records;
    std::unordered_map<const Standard_Transient*, int> m_index;
    std::vector<Handle> m_kept;
};

template <typename T>
const T& entryOf(const std::vector<T>& table, std::int32_t i)
{
    if (i < 0 || static_cast<std::size_t>(i) >= table.size()) {
        fail(RecordProblem::BadIndex);
    }
    return table[static_cast<std::size_t>(i)];
}

// --- Writing the geometry -----------------------------------------------------

// Writes the geometries of a solid into the tables of a record.
class GeometryWriter
{
public:
    explicit GeometryWriter(SolidRecord& record)
        : m_curves(record.curves)
        , m_curves2d(record.curves2d)
        , m_surfaces(record.surfaces)
    {}

    int curve(const occ::handle<Geom_Curve>& c)
    {
        if (const int i = m_curves.find(c); i >= 0) {
            return i;
        }
        GeometryRecord r;
        if (const auto line = occ::handle<Geom_Line>::DownCast(c); !line.IsNull()) {
            r = recordOf(CurveRecordKind::Line);
            put(r.values, line->Lin().Location().XYZ());
            put(r.values, line->Lin().Direction().XYZ());
        } else if (const auto circle = occ::handle<Geom_Circle>::DownCast(c); !circle.IsNull()) {
            r = recordOf(CurveRecordKind::Circle);
            put(r.values, circle->Position());
            r.values.push_back(circle->Radius());
        } else if (const auto ellipse = occ::handle<Geom_Ellipse>::DownCast(c); !ellipse.IsNull()) {
            r = recordOf(CurveRecordKind::Ellipse);
            put(r.values, ellipse->Position());
            r.values.insert(r.values.end(), {ellipse->MajorRadius(), ellipse->MinorRadius()});
        } else if (const auto parabola = occ::handle<Geom_Parabola>::DownCast(c);
                   !parabola.IsNull()) {
            r = recordOf(CurveRecordKind::Parabola);
            put(r.values, parabola->Position());
            r.values.push_back(parabola->Focal());
        } else if (const auto hyperbola = occ::handle<Geom_Hyperbola>::DownCast(c);
                   !hyperbola.IsNull()) {
            r = recordOf(CurveRecordKind::Hyperbola);
            put(r.values, hyperbola->Position());
            r.values.insert(r.values.end(), {hyperbola->MajorRadius(), hyperbola->MinorRadius()});
        } else if (const auto bezier = occ::handle<Geom_BezierCurve>::DownCast(c);
                   !bezier.IsNull()) {
            r = recordOf(CurveRecordKind::Bezier);
            r.ints = {bezier->NbPoles(), bezier->IsRational() ? 1 : 0};
            putPoles(r, *bezier, bezier->IsRational());
        } else if (const auto spline = occ::handle<Geom_BSplineCurve>::DownCast(c);
                   !spline.IsNull()) {
            r = recordOf(CurveRecordKind::BSpline);
            putSplineHead(r, *spline);
            putPoles(r, *spline, spline->IsRational());
            putKnots(r, *spline);
        } else if (const auto trimmed = occ::handle<Geom_TrimmedCurve>::DownCast(c);
                   !trimmed.IsNull()) {
            const int basis = curve(trimmed->BasisCurve());
            r = recordOf(CurveRecordKind::Trimmed);
            r.ints = {basis};
            r.values = {trimmed->FirstParameter(), trimmed->LastParameter()};
        } else if (const auto offset = occ::handle<Geom_OffsetCurve>::DownCast(c);
                   !offset.IsNull()) {
            const int basis = curve(offset->BasisCurve());
            r = recordOf(CurveRecordKind::Offset);
            r.ints = {basis};
            r.values = {offset->Offset()};
            put(r.values, offset->Direction().XYZ());
        } else {
            fail(RecordProblem::UnknownKind);
        }
        return m_curves.add(c, std::move(r));
    }

    int curve2d(const occ::handle<Geom2d_Curve>& c)
    {
        if (const int i = m_curves2d.find(c); i >= 0) {
            return i;
        }
        GeometryRecord r;
        if (const auto line = occ::handle<Geom2d_Line>::DownCast(c); !line.IsNull()) {
            r = recordOf(CurveRecordKind::Line);
            put(r.values, line->Lin2d().Location().XY());
            put(r.values, line->Lin2d().Direction().XY());
        } else if (const auto conic = occ::handle<Geom2d_Conic>::DownCast(c); !conic.IsNull()) {
            put(r.values, conic->Position());
            if (const auto circle = occ::handle<Geom2d_Circle>::DownCast(c); !circle.IsNull()) {
                r.kind = static_cast<std::uint8_t>(CurveRecordKind::Circle);
                r.values.push_back(circle->Radius());
            } else if (const auto ellipse = occ::handle<Geom2d_Ellipse>::DownCast(c);
                       !ellipse.IsNull()) {
                r.kind = static_cast<std::uint8_t>(CurveRecordKind::Ellipse);
                r.values.insert(r.values.end(), {ellipse->MajorRadius(), ellipse->MinorRadius()});
            } else if (const auto parabola = occ::handle<Geom2d_Parabola>::DownCast(c);
                       !parabola.IsNull()) {
                r.kind = static_cast<std::uint8_t>(CurveRecordKind::Parabola);
                r.values.push_back(parabola->Focal());
            } else if (const auto hyperbola = occ::handle<Geom2d_Hyperbola>::DownCast(c);
                       !hyperbola.IsNull()) {
                r.kind = static_cast<std::uint8_t>(CurveRecordKind::Hyperbola);
                r.values.insert(r.values.end(),
                                {hyperbola->MajorRadius(), hyperbola->MinorRadius()});
            } else {
                fail(RecordProblem::UnknownKind);
            }
        } else if (const auto bezier = occ::handle<Geom2d_BezierCurve>::DownCast(c);
                   !bezier.IsNull()) {
            r = recordOf(CurveRecordKind::Bezier);
            r.ints = {bezier->NbPoles(), bezier->IsRational() ? 1 : 0};
            putPoles2d(r, *bezier, bezier->IsRational());
        } else if (const auto spline = occ::handle<Geom2d_BSplineCurve>::DownCast(c);
                   !spline.IsNull()) {
            r = recordOf(CurveRecordKind::BSpline);
            putSplineHead(r, *spline);
            putPoles2d(r, *spline, spline->IsRational());
            putKnots(r, *spline);
        } else if (const auto trimmed = occ::handle<Geom2d_TrimmedCurve>::DownCast(c);
                   !trimmed.IsNull()) {
            const int basis = curve2d(trimmed->BasisCurve());
            r = recordOf(CurveRecordKind::Trimmed);
            r.ints = {basis};
            r.values = {trimmed->FirstParameter(), trimmed->LastParameter()};
        } else if (const auto offset = occ::handle<Geom2d_OffsetCurve>::DownCast(c);
                   !offset.IsNull()) {
            const int basis = curve2d(offset->BasisCurve());
            r = recordOf(CurveRecordKind::Offset);
            r.ints = {basis};
            r.values = {offset->Offset()};
        } else {
            fail(RecordProblem::UnknownKind);
        }
        return m_curves2d.add(c, std::move(r));
    }

    int surface(const occ::handle<Geom_Surface>& s)
    {
        if (const int i = m_surfaces.find(s); i >= 0) {
            return i;
        }
        GeometryRecord r;
        if (const auto elementary = occ::handle<Geom_ElementarySurface>::DownCast(s);
            !elementary.IsNull()) {
            put(r.values, elementary->Position());
            if (!occ::handle<Geom_Plane>::DownCast(s).IsNull()) {
                r.kind = static_cast<std::uint8_t>(SurfaceRecordKind::Plane);
            } else if (const auto cylinder = occ::handle<Geom_CylindricalSurface>::DownCast(s);
                       !cylinder.IsNull()) {
                r.kind = static_cast<std::uint8_t>(SurfaceRecordKind::Cylinder);
                r.values.push_back(cylinder->Radius());
            } else if (const auto cone = occ::handle<Geom_ConicalSurface>::DownCast(s);
                       !cone.IsNull()) {
                r.kind = static_cast<std::uint8_t>(SurfaceRecordKind::Cone);
                r.values.insert(r.values.end(), {cone->RefRadius(), cone->SemiAngle()});
            } else if (const auto sphere = occ::handle<Geom_SphericalSurface>::DownCast(s);
                       !sphere.IsNull()) {
                r.kind = static_cast<std::uint8_t>(SurfaceRecordKind::Sphere);
                r.values.push_back(sphere->Radius());
            } else if (const auto torus = occ::handle<Geom_ToroidalSurface>::DownCast(s);
                       !torus.IsNull()) {
                r.kind = static_cast<std::uint8_t>(SurfaceRecordKind::Torus);
                r.values.insert(r.values.end(), {torus->MajorRadius(), torus->MinorRadius()});
            } else {
                fail(RecordProblem::UnknownKind);
            }
        } else if (const auto extrusion = occ::handle<Geom_SurfaceOfLinearExtrusion>::DownCast(s);
                   !extrusion.IsNull()) {
            const int basis = curve(extrusion->BasisCurve());
            r = recordOf(SurfaceRecordKind::LinearExtrusion);
            r.ints = {basis};
            put(r.values, extrusion->Direction().XYZ());
        } else if (const auto revolution = occ::handle<Geom_SurfaceOfRevolution>::DownCast(s);
                   !revolution.IsNull()) {
            const int basis = curve(revolution->BasisCurve());
            r = recordOf(SurfaceRecordKind::Revolution);
            r.ints = {basis};
            put(r.values, revolution->Axis().Location().XYZ());
            put(r.values, revolution->Axis().Direction().XYZ());
        } else if (const auto bezier = occ::handle<Geom_BezierSurface>::DownCast(s);
                   !bezier.IsNull()) {
            const bool rational = bezier->IsURational() || bezier->IsVRational();
            r = recordOf(SurfaceRecordKind::Bezier);
            r.ints = {bezier->NbUPoles(), bezier->NbVPoles(), rational ? 1 : 0};
            putGrid(r, *bezier, rational);
        } else if (const auto spline = occ::handle<Geom_BSplineSurface>::DownCast(s);
                   !spline.IsNull()) {
            const bool rational = spline->IsURational() || spline->IsVRational();
            r = recordOf(SurfaceRecordKind::BSpline);
            r.ints = {spline->UDegree(),
                      spline->VDegree(),
                      spline->IsUPeriodic() ? 1 : 0,
                      spline->IsVPeriodic() ? 1 : 0,
                      rational ? 1 : 0,
                      spline->NbUPoles(),
                      spline->NbVPoles(),
                      spline->NbUKnots(),
                      spline->NbVKnots()};
            for (int i = 1; i <= spline->NbUKnots(); ++i) {
                r.ints.push_back(spline->UMultiplicity(i));
            }
            for (int i = 1; i <= spline->NbVKnots(); ++i) {
                r.ints.push_back(spline->VMultiplicity(i));
            }
            putGrid(r, *spline, rational);
            for (int i = 1; i <= spline->NbUKnots(); ++i) {
                r.values.push_back(spline->UKnot(i));
            }
            for (int i = 1; i <= spline->NbVKnots(); ++i) {
                r.values.push_back(spline->VKnot(i));
            }
        } else if (const auto trimmed = occ::handle<Geom_RectangularTrimmedSurface>::DownCast(s);
                   !trimmed.IsNull()) {
            const int basis = surface(trimmed->BasisSurface());
            r = recordOf(SurfaceRecordKind::RectangularTrimmed);
            r.ints = {basis};
            double u1 = 0.0, u2 = 0.0, v1 = 0.0, v2 = 0.0;
            trimmed->Bounds(u1, u2, v1, v2);
            r.values = {u1, u2, v1, v2};
        } else if (const auto offset = occ::handle<Geom_OffsetSurface>::DownCast(s);
                   !offset.IsNull()) {
            const int basis = surface(offset->BasisSurface());
            r = recordOf(SurfaceRecordKind::Offset);
            r.ints = {basis};
            r.values = {offset->Offset()};
        } else {
            fail(RecordProblem::UnknownKind);
        }
        return m_surfaces.add(s, std::move(r));
    }

private:
    template <typename Surface>
    static void putGrid(GeometryRecord& r, const Surface& s, bool rational)
    {
        for (int i = 1; i <= s.NbUPoles(); ++i) {
            for (int j = 1; j <= s.NbVPoles(); ++j) {
                put(r.values, s.Pole(i, j).XYZ());
            }
        }
        if (rational) {
            for (int i = 1; i <= s.NbUPoles(); ++i) {
                for (int j = 1; j <= s.NbVPoles(); ++j) {
                    r.values.push_back(s.Weight(i, j));
                }
            }
        }
    }

    Table<occ::handle<Geom_Curve>> m_curves;
    Table<occ::handle<Geom2d_Curve>> m_curves2d;
    Table<occ::handle<Geom_Surface>> m_surfaces;
};

// --- Reading the geometry -----------------------------------------------------

// Reads the geometries of a record, each table in order (a basis has a
// smaller index, so it is there when needed).
class GeometryReader
{
public:
    explicit GeometryReader(const SolidRecord& record)
    {
        for (const GeometryRecord& r : record.curves) {
            m_curves.push_back(curveOf(r));
        }
        for (const GeometryRecord& r : record.curves2d) {
            m_curves2d.push_back(curve2dOf(r));
        }
        for (const GeometryRecord& r : record.surfaces) {
            m_surfaces.push_back(surfaceOf(r));
        }
    }

    [[nodiscard]] const occ::handle<Geom_Curve>& curve(std::int32_t i) const
    {
        return entryOf(m_curves, i);
    }
    [[nodiscard]] const occ::handle<Geom2d_Curve>& curve2d(std::int32_t i) const
    {
        return entryOf(m_curves2d, i);
    }
    [[nodiscard]] const occ::handle<Geom_Surface>& surface(std::int32_t i) const
    {
        return entryOf(m_surfaces, i);
    }

private:
    [[nodiscard]] occ::handle<Geom_Curve> curveOf(const GeometryRecord& r) const
    {
        Cursor in(r);
        occ::handle<Geom_Curve> out;
        switch (static_cast<CurveRecordKind>(r.kind)) {
        case CurveRecordKind::Line: {
            const gp_Pnt at(xyz(in));
            out = handleOf<Geom_Line>(at, direction(in));
            break;
        }
        case CurveRecordKind::Circle: {
            const gp_Ax2 a = ax2(in);
            out = handleOf<Geom_Circle>(a, in.value());
            break;
        }
        case CurveRecordKind::Ellipse: {
            const gp_Ax2 a = ax2(in);
            const double major = in.value();
            out = handleOf<Geom_Ellipse>(a, major, in.value());
            break;
        }
        case CurveRecordKind::Parabola: {
            const gp_Ax2 a = ax2(in);
            out = handleOf<Geom_Parabola>(a, in.value());
            break;
        }
        case CurveRecordKind::Hyperbola: {
            const gp_Ax2 a = ax2(in);
            const double major = in.value();
            out = handleOf<Geom_Hyperbola>(a, major, in.value());
            break;
        }
        case CurveRecordKind::Bezier: {
            const int n = in.count();
            const bool rational = in.flag();
            NCollection_Array1<gp_Pnt> poles(1, n);
            for (int i = 1; i <= n; ++i) {
                poles.SetValue(i, gp_Pnt(xyz(in)));
            }
            out = rational ? handleOf<Geom_BezierCurve>(poles, doubles(in, n))
                           : handleOf<Geom_BezierCurve>(poles);
            break;
        }
        case CurveRecordKind::BSpline: {
            const int degree = in.count();
            const bool periodic = in.flag();
            const bool rational = in.flag();
            const int n = in.count();
            const int k = in.count();
            const NCollection_Array1<int> mults = counts(in, k);
            NCollection_Array1<gp_Pnt> poles(1, n);
            for (int i = 1; i <= n; ++i) {
                poles.SetValue(i, gp_Pnt(xyz(in)));
            }
            const NCollection_Array1<double> weights =
                rational ? doubles(in, n) : NCollection_Array1<double>(1, 1);
            const NCollection_Array1<double> knots = doubles(in, k);
            out = rational
                      ? handleOf<Geom_BSplineCurve>(poles, weights, knots, mults, degree, periodic)
                      : handleOf<Geom_BSplineCurve>(poles, knots, mults, degree, periodic);
            break;
        }
        case CurveRecordKind::Trimmed: {
            const occ::handle<Geom_Curve> basis = entryOf(m_curves, in.integer());
            const double first = in.value();
            out = handleOf<Geom_TrimmedCurve>(basis, first, in.value(), true, false);
            break;
        }
        case CurveRecordKind::Offset: {
            const occ::handle<Geom_Curve> basis = entryOf(m_curves, in.integer());
            const double offset = in.value();
            out = handleOf<Geom_OffsetCurve>(basis, offset, direction(in));
            break;
        }
        default:
            fail(RecordProblem::UnknownKind);
        }
        in.end();
        return out;
    }

    [[nodiscard]] occ::handle<Geom2d_Curve> curve2dOf(const GeometryRecord& r) const
    {
        Cursor in(r);
        occ::handle<Geom2d_Curve> out;
        switch (static_cast<CurveRecordKind>(r.kind)) {
        case CurveRecordKind::Line: {
            const gp_Pnt2d at(xy(in));
            out = handleOf<Geom2d_Line>(at, direction2d(in));
            break;
        }
        case CurveRecordKind::Circle: {
            const gp_Ax22d a = ax22d(in);
            out = handleOf<Geom2d_Circle>(a, in.value());
            break;
        }
        case CurveRecordKind::Ellipse: {
            const gp_Ax22d a = ax22d(in);
            const double major = in.value();
            out = handleOf<Geom2d_Ellipse>(a, major, in.value());
            break;
        }
        case CurveRecordKind::Parabola: {
            const gp_Ax22d a = ax22d(in);
            out = handleOf<Geom2d_Parabola>(a, in.value());
            break;
        }
        case CurveRecordKind::Hyperbola: {
            const gp_Ax22d a = ax22d(in);
            const double major = in.value();
            out = handleOf<Geom2d_Hyperbola>(a, major, in.value());
            break;
        }
        case CurveRecordKind::Bezier: {
            const int n = in.count();
            const bool rational = in.flag();
            NCollection_Array1<gp_Pnt2d> poles(1, n);
            for (int i = 1; i <= n; ++i) {
                poles.SetValue(i, gp_Pnt2d(xy(in)));
            }
            out = rational ? handleOf<Geom2d_BezierCurve>(poles, doubles(in, n))
                           : handleOf<Geom2d_BezierCurve>(poles);
            break;
        }
        case CurveRecordKind::BSpline: {
            const int degree = in.count();
            const bool periodic = in.flag();
            const bool rational = in.flag();
            const int n = in.count();
            const int k = in.count();
            const NCollection_Array1<int> mults = counts(in, k);
            NCollection_Array1<gp_Pnt2d> poles(1, n);
            for (int i = 1; i <= n; ++i) {
                poles.SetValue(i, gp_Pnt2d(xy(in)));
            }
            const NCollection_Array1<double> weights =
                rational ? doubles(in, n) : NCollection_Array1<double>(1, 1);
            const NCollection_Array1<double> knots = doubles(in, k);
            out = rational ? handleOf<Geom2d_BSplineCurve>(poles, weights, knots, mults, degree,
                                                           periodic)
                           : handleOf<Geom2d_BSplineCurve>(poles, knots, mults, degree, periodic);
            break;
        }
        case CurveRecordKind::Trimmed: {
            const occ::handle<Geom2d_Curve> basis = entryOf(m_curves2d, in.integer());
            const double first = in.value();
            out = handleOf<Geom2d_TrimmedCurve>(basis, first, in.value(), true, false);
            break;
        }
        case CurveRecordKind::Offset: {
            const occ::handle<Geom2d_Curve> basis = entryOf(m_curves2d, in.integer());
            out = handleOf<Geom2d_OffsetCurve>(basis, in.value());
            break;
        }
        default:
            fail(RecordProblem::UnknownKind);
        }
        in.end();
        return out;
    }

    [[nodiscard]] occ::handle<Geom_Surface> surfaceOf(const GeometryRecord& r) const
    {
        Cursor in(r);
        occ::handle<Geom_Surface> out;
        switch (static_cast<SurfaceRecordKind>(r.kind)) {
        case SurfaceRecordKind::Plane:
            out = handleOf<Geom_Plane>(ax3(in));
            break;
        case SurfaceRecordKind::Cylinder: {
            const gp_Ax3 a = ax3(in);
            out = handleOf<Geom_CylindricalSurface>(a, in.value());
            break;
        }
        case SurfaceRecordKind::Cone: {
            const gp_Ax3 a = ax3(in);
            const double radius = in.value();
            out = handleOf<Geom_ConicalSurface>(a, in.value(), radius);
            break;
        }
        case SurfaceRecordKind::Sphere: {
            const gp_Ax3 a = ax3(in);
            out = handleOf<Geom_SphericalSurface>(a, in.value());
            break;
        }
        case SurfaceRecordKind::Torus: {
            const gp_Ax3 a = ax3(in);
            const double major = in.value();
            out = handleOf<Geom_ToroidalSurface>(a, major, in.value());
            break;
        }
        case SurfaceRecordKind::LinearExtrusion: {
            const occ::handle<Geom_Curve> basis = curve(in.integer());
            out = handleOf<Geom_SurfaceOfLinearExtrusion>(basis, direction(in));
            break;
        }
        case SurfaceRecordKind::Revolution: {
            const occ::handle<Geom_Curve> basis = curve(in.integer());
            const gp_Pnt at(xyz(in));
            out = handleOf<Geom_SurfaceOfRevolution>(basis, gp_Ax1(at, direction(in)));
            break;
        }
        case SurfaceRecordKind::Bezier: {
            const int nu = in.count();
            const int nv = in.count();
            const bool rational = in.flag();
            const NCollection_Array2<gp_Pnt> poles = grid(in, nu, nv);
            out = rational ? handleOf<Geom_BezierSurface>(poles, weightGrid(in, nu, nv))
                           : handleOf<Geom_BezierSurface>(poles);
            break;
        }
        case SurfaceRecordKind::BSpline: {
            const int udegree = in.count();
            const int vdegree = in.count();
            const bool uperiodic = in.flag();
            const bool vperiodic = in.flag();
            const bool rational = in.flag();
            const int nu = in.count();
            const int nv = in.count();
            const int ku = in.count();
            const int kv = in.count();
            const NCollection_Array1<int> umults = counts(in, ku);
            const NCollection_Array1<int> vmults = counts(in, kv);
            const NCollection_Array2<gp_Pnt> poles = grid(in, nu, nv);
            const NCollection_Array2<double> weights =
                rational ? weightGrid(in, nu, nv) : NCollection_Array2<double>(1, 1, 1, 1);
            const NCollection_Array1<double> uknots = doubles(in, ku);
            const NCollection_Array1<double> vknots = doubles(in, kv);
            out = rational ? handleOf<Geom_BSplineSurface>(poles, weights, uknots, vknots, umults,
                                                           vmults, udegree, vdegree, uperiodic,
                                                           vperiodic)
                           : handleOf<Geom_BSplineSurface>(poles, uknots, vknots, umults, vmults,
                                                           udegree, vdegree, uperiodic, vperiodic);
            break;
        }
        case SurfaceRecordKind::RectangularTrimmed: {
            const occ::handle<Geom_Surface> basis = entryOf(m_surfaces, in.integer());
            const double u1 = in.value();
            const double u2 = in.value();
            const double v1 = in.value();
            out = handleOf<Geom_RectangularTrimmedSurface>(basis, u1, u2, v1, in.value());
            break;
        }
        case SurfaceRecordKind::Offset: {
            const occ::handle<Geom_Surface> basis = entryOf(m_surfaces, in.integer());
            out = handleOf<Geom_OffsetSurface>(basis, in.value());
            break;
        }
        default:
            fail(RecordProblem::UnknownKind);
        }
        in.end();
        return out;
    }

    static NCollection_Array2<gp_Pnt> grid(Cursor& in, int nu, int nv)
    {
        NCollection_Array2<gp_Pnt> poles(1, nu, 1, nv);
        for (int i = 1; i <= nu; ++i) {
            for (int j = 1; j <= nv; ++j) {
                poles.SetValue(i, j, gp_Pnt(xyz(in)));
            }
        }
        return poles;
    }

    static NCollection_Array2<double> weightGrid(Cursor& in, int nu, int nv)
    {
        NCollection_Array2<double> weights(1, nu, 1, nv);
        for (int i = 1; i <= nu; ++i) {
            for (int j = 1; j <= nv; ++j) {
                weights.SetValue(i, j, in.value());
            }
        }
        return weights;
    }

    std::vector<occ::handle<Geom_Curve>> m_curves;
    std::vector<occ::handle<Geom2d_Curve>> m_curves2d;
    std::vector<occ::handle<Geom_Surface>> m_surfaces;
};

// --- Samples for the tests (T07) ----------------------------------------------

// The samples return a handle of a derived geometry as one of its base: a
// braced return makes MSVC apply two conversions (C4927, an error in CI),
// so the return is plain, which modernize-return-braced-init-list flags.
// NOLINTBEGIN(modernize-return-braced-init-list)
occ::handle<Geom_BSplineCurve> sampleSpline(bool rational)
{
    NCollection_Array1<gp_Pnt> poles(1, 5);
    poles.SetValue(1, gp_Pnt(0.0, 0.0, 0.0));
    poles.SetValue(2, gp_Pnt(1.0, 2.0, 0.5));
    poles.SetValue(3, gp_Pnt(3.0, 2.5, -1.0));
    poles.SetValue(4, gp_Pnt(4.0, 0.5, 0.0));
    poles.SetValue(5, gp_Pnt(6.0, 1.0, 2.0));
    NCollection_Array1<double> knots(1, 3);
    knots.SetValue(1, 0.0);
    knots.SetValue(2, 0.4);
    knots.SetValue(3, 1.0);
    NCollection_Array1<int> mults(1, 3);
    mults.SetValue(1, 4);
    mults.SetValue(2, 1);
    mults.SetValue(3, 4);
    if (!rational) {
        return handleOf<Geom_BSplineCurve>(poles, knots, mults, 3);
    }
    NCollection_Array1<double> weights(1, 5);
    for (int i = 1; i <= 5; ++i) {
        weights.SetValue(i, 1.0 + 0.25 * i);
    }
    return handleOf<Geom_BSplineCurve>(poles, weights, knots, mults, 3);
}

const gp_Ax2 kSampleAxes(gp_Pnt(1.0, -2.0, 3.0), gp_Dir(0.2, 0.3, 1.0), gp_Dir(1.0, 0.0, -0.2));

occ::handle<Geom_Curve> sampleCurve(CurveRecordKind kind)
{
    switch (kind) {
    case CurveRecordKind::Line:
        return handleOf<Geom_Line>(gp_Pnt(1.0, 2.0, 3.0), gp_Dir(1.0, -1.0, 0.5));
    case CurveRecordKind::Circle:
        return handleOf<Geom_Circle>(kSampleAxes, 2.5);
    case CurveRecordKind::Ellipse:
        return handleOf<Geom_Ellipse>(kSampleAxes, 3.0, 1.25);
    case CurveRecordKind::Parabola:
        return handleOf<Geom_Parabola>(kSampleAxes, 0.75);
    case CurveRecordKind::Hyperbola:
        return handleOf<Geom_Hyperbola>(kSampleAxes, 2.0, 1.5);
    case CurveRecordKind::Bezier: {
        NCollection_Array1<gp_Pnt> poles(1, 4);
        poles.SetValue(1, gp_Pnt(0.0, 0.0, 0.0));
        poles.SetValue(2, gp_Pnt(1.0, 3.0, 0.0));
        poles.SetValue(3, gp_Pnt(3.0, 3.0, 1.0));
        poles.SetValue(4, gp_Pnt(4.0, 0.0, 1.0));
        NCollection_Array1<double> weights(1, 4);
        weights.SetValue(1, 1.0);
        weights.SetValue(2, 0.5);
        weights.SetValue(3, 2.0);
        weights.SetValue(4, 1.0);
        return handleOf<Geom_BezierCurve>(poles, weights);
    }
    case CurveRecordKind::BSpline:
        return sampleSpline(true);
    case CurveRecordKind::Trimmed:
        return handleOf<Geom_TrimmedCurve>(handleOf<Geom_Circle>(kSampleAxes, 2.0), 0.5, 2.0);
    case CurveRecordKind::Offset:
        return handleOf<Geom_OffsetCurve>(sampleSpline(false), 0.3, gp_Dir(0.0, 0.0, 1.0));
    }
    return {};
}

const gp_Ax22d kSampleAxes2d(gp_Pnt2d(1.0, -2.0), gp_Dir2d(1.0, 0.5), gp_Dir2d(0.5, -1.0));

occ::handle<Geom2d_Curve> sampleCurve2d(CurveRecordKind kind)
{
    switch (kind) {
    case CurveRecordKind::Line:
        return handleOf<Geom2d_Line>(gp_Pnt2d(1.0, 2.0), gp_Dir2d(1.0, -1.0));
    case CurveRecordKind::Circle:
        return handleOf<Geom2d_Circle>(kSampleAxes2d, 2.5);
    case CurveRecordKind::Ellipse:
        return handleOf<Geom2d_Ellipse>(kSampleAxes2d, 3.0, 1.25);
    case CurveRecordKind::Parabola:
        return handleOf<Geom2d_Parabola>(kSampleAxes2d, 0.75);
    case CurveRecordKind::Hyperbola:
        return handleOf<Geom2d_Hyperbola>(kSampleAxes2d, 2.0, 1.5);
    case CurveRecordKind::Bezier: {
        NCollection_Array1<gp_Pnt2d> poles(1, 3);
        poles.SetValue(1, gp_Pnt2d(0.0, 0.0));
        poles.SetValue(2, gp_Pnt2d(1.0, 3.0));
        poles.SetValue(3, gp_Pnt2d(3.0, 0.0));
        return handleOf<Geom2d_BezierCurve>(poles);
    }
    case CurveRecordKind::BSpline: {
        NCollection_Array1<gp_Pnt2d> poles(1, 4);
        poles.SetValue(1, gp_Pnt2d(0.0, 0.0));
        poles.SetValue(2, gp_Pnt2d(1.0, 2.0));
        poles.SetValue(3, gp_Pnt2d(3.0, 2.5));
        poles.SetValue(4, gp_Pnt2d(4.0, 0.5));
        NCollection_Array1<double> knots(1, 2);
        knots.SetValue(1, 0.0);
        knots.SetValue(2, 2.0);
        NCollection_Array1<int> mults(1, 2);
        mults.SetValue(1, 4);
        mults.SetValue(2, 4);
        return handleOf<Geom2d_BSplineCurve>(poles, knots, mults, 3);
    }
    case CurveRecordKind::Trimmed:
        return handleOf<Geom2d_TrimmedCurve>(handleOf<Geom2d_Circle>(kSampleAxes2d, 2.0), 0.5, 2.0);
    case CurveRecordKind::Offset:
        return handleOf<Geom2d_OffsetCurve>(handleOf<Geom2d_Circle>(kSampleAxes2d, 2.0), 0.3);
    }
    return {};
}

occ::handle<Geom_BSplineSurface> sampleSplineSurface()
{
    NCollection_Array2<gp_Pnt> poles(1, 4, 1, 3);
    NCollection_Array2<double> weights(1, 4, 1, 3);
    for (int i = 1; i <= 4; ++i) {
        for (int j = 1; j <= 3; ++j) {
            poles.SetValue(i, j, gp_Pnt(i, j, std::sin(i * j * 0.7)));
            weights.SetValue(i, j, 1.0 + 0.1 * i + 0.05 * j);
        }
    }
    NCollection_Array1<double> uknots(1, 2);
    uknots.SetValue(1, 0.0);
    uknots.SetValue(2, 1.0);
    NCollection_Array1<int> umults(1, 2);
    umults.SetValue(1, 4);
    umults.SetValue(2, 4);
    NCollection_Array1<double> vknots(1, 2);
    vknots.SetValue(1, 0.0);
    vknots.SetValue(2, 3.0);
    NCollection_Array1<int> vmults(1, 2);
    vmults.SetValue(1, 3);
    vmults.SetValue(2, 3);
    return handleOf<Geom_BSplineSurface>(poles, weights, uknots, vknots, umults, vmults, 3, 2);
}

occ::handle<Geom_Surface> sampleSurface(SurfaceRecordKind kind)
{
    const gp_Ax3 axes(kSampleAxes);
    gp_Ax3 left = axes;
    left.YReverse();
    switch (kind) {
    case SurfaceRecordKind::Plane:
        return handleOf<Geom_Plane>(left);
    case SurfaceRecordKind::Cylinder:
        return handleOf<Geom_CylindricalSurface>(axes, 1.5);
    case SurfaceRecordKind::Cone:
        return handleOf<Geom_ConicalSurface>(axes, 0.4, 2.0);
    case SurfaceRecordKind::Sphere:
        return handleOf<Geom_SphericalSurface>(left, 2.0);
    case SurfaceRecordKind::Torus:
        return handleOf<Geom_ToroidalSurface>(axes, 3.0, 0.5);
    case SurfaceRecordKind::LinearExtrusion:
        return handleOf<Geom_SurfaceOfLinearExtrusion>(sampleSpline(false), gp_Dir(0.1, 0.2, 1.0));
    case SurfaceRecordKind::Revolution:
        return handleOf<Geom_SurfaceOfRevolution>(
            sampleSpline(true), gp_Ax1(gp_Pnt(0.0, -1.0, 0.0), gp_Dir(1.0, 0.0, 0.0)));
    case SurfaceRecordKind::Bezier: {
        NCollection_Array2<gp_Pnt> poles(1, 3, 1, 3);
        for (int i = 1; i <= 3; ++i) {
            for (int j = 1; j <= 3; ++j) {
                poles.SetValue(i, j, gp_Pnt(i, j, (i - 2) * (j - 2)));
            }
        }
        return handleOf<Geom_BezierSurface>(poles);
    }
    case SurfaceRecordKind::BSpline:
        return sampleSplineSurface();
    case SurfaceRecordKind::RectangularTrimmed:
        return handleOf<Geom_RectangularTrimmedSurface>(
            handleOf<Geom_CylindricalSurface>(axes, 1.5), 0.2, 2.5, -1.0, 3.0);
    case SurfaceRecordKind::Offset:
        return handleOf<Geom_OffsetSurface>(sampleSplineSurface(), 0.25);
    }
    return {};
}
// NOLINTEND(modernize-return-braced-init-list)

// The parameters to sample over: the domain, or a window of an infinite one.
std::pair<double, double> window(double first, double last)
{
    constexpr double kReach = 5.0;
    return {std::max(first, -kReach), std::min(last, kReach)};
}

} // namespace

namespace {

// --- The topology (T08) -------------------------------------------------------
//
// Every shape is read with the locations of its parents applied, and its
// geometry is written in place (moved by that location): the record has
// no location, and the shape read back has none (design §5.8).
//
// vertices        x, y, z, tolerance per vertex
// edges           per edge: flags (kDegenerated, kSameParameter,
//                 kSameRange, kClosed), the curve (-1: none), the vertex
//                 count, then per vertex: index, orientation, has a
//                 parameter (0 or 1); the pcurve count, then per pcurve:
//                 face, curve, curve of the reversed edge (-1: none, a seam
//                 else)
// edgeValues      per edge: tolerance, first, last, the parameter of each
//                 vertex that has one, the first and last of each pcurve
// faces           per face: surface, flags (kNaturalRestriction), the wire
//                 count, then per wire: orientation, closed, the edge
//                 count, then per edge: index, orientation
// faceTolerances  per face
// shells          the orientation of the solid, then per shell:
//                 orientation, closed, the face count, then per face:
//                 index, orientation. REQ-027-29: for a surface (an open
//                 shell as the root), the orientation of the shell, then
//                 that one shell as above, FORWARD in itself, closed = 0.

constexpr std::int32_t kDegenerated = 1;
constexpr std::int32_t kSameParameter = 2;
constexpr std::int32_t kSameRange = 4;
constexpr std::int32_t kClosed = 8;
constexpr std::int32_t kNaturalRestriction = 1;

std::int32_t orientationOf(const TopoDS_Shape& shape)
{
    return static_cast<std::int32_t>(shape.Orientation());
}

// The children of `shape` with their own orientation and the location of
// their parents.
TopoDS_Iterator childrenOf(const TopoDS_Shape& shape)
{
    return {shape, false, true};
}

template <typename Geometry>
occ::handle<Geometry> placed(const occ::handle<Geometry>& geometry, const TopLoc_Location& at)
{
    if (geometry.IsNull() || at.IsIdentity()) {
        return geometry;
    }
    return occ::handle<Geometry>::DownCast(geometry->Transformed(at.Transformation()));
}

int indexIn(const detail::ShapeMap& map, const TopoDS_Shape& shape)
{
    const int index = map.FindIndex(shape);
    if (index < 1) {
        fail(RecordProblem::Invalid);
    }
    return index - 1;
}

// `root`: a solid, or (027) an open shell.
SolidRecord recordOf(const TopoDS_Shape& root)
{
    const TopoDS_Shape& solid = root;
    SolidRecord out;
    GeometryWriter geometry(out);
    detail::ShapeMap vertices;
    detail::ShapeMap edges;
    detail::ShapeMap faces;
    TopExp::MapShapes(solid, TopAbs_VERTEX, vertices);
    TopExp::MapShapes(solid, TopAbs_EDGE, edges);
    TopExp::MapShapes(solid, TopAbs_FACE, faces);
    detail::ShapeAncestors beside;
    TopExp::MapShapesAndAncestors(solid, TopAbs_EDGE, TopAbs_FACE, beside);

    for (int i = 1; i <= vertices.Extent(); ++i) {
        const TopoDS_Vertex& vertex = TopoDS::Vertex(vertices(i));
        put(out.vertices, BRep_Tool::Pnt(vertex).XYZ());
        out.vertices.push_back(BRep_Tool::Tolerance(vertex));
    }

    for (int i = 1; i <= edges.Extent(); ++i) {
        const TopoDS_Edge edge = TopoDS::Edge(edges(i).Oriented(TopAbs_FORWARD));
        TopLoc_Location at;
        double first = 0.0;
        double last = 0.0;
        const occ::handle<Geom_Curve> curve = placed(BRep_Tool::Curve(edge, at, first, last), at);
        BRep_Tool::Range(edge, first, last);
        std::int32_t flags = 0;
        flags |= BRep_Tool::Degenerated(edge) ? kDegenerated : 0;
        flags |= BRep_Tool::SameParameter(edge) ? kSameParameter : 0;
        flags |= BRep_Tool::SameRange(edge) ? kSameRange : 0;
        flags |= edge.Closed() ? kClosed : 0;
        out.edges.push_back(flags);
        out.edges.push_back(curve.IsNull() ? -1 : geometry.curve(curve));
        out.edgeValues.insert(out.edgeValues.end(), {BRep_Tool::Tolerance(edge), first, last});

        std::vector<TopoDS_Shape> ends;
        for (TopoDS_Iterator it = childrenOf(edge); it.More(); it.Next()) {
            ends.push_back(it.Value());
        }
        out.edges.push_back(static_cast<std::int32_t>(ends.size()));
        for (const TopoDS_Shape& end : ends) {
            double parameter = 0.0;
            const bool known = BRep_Tool::Parameter(TopoDS::Vertex(end), edge, parameter);
            out.edges.insert(out.edges.end(),
                             {indexIn(vertices, end), orientationOf(end), known ? 1 : 0});
            if (known) {
                out.edgeValues.push_back(parameter);
            }
        }

        // The pcurves stored (a plane makes its own when asked), once per
        // face; a seam has one for each orientation.
        std::vector<std::int32_t> pcurves;
        std::vector<double> ranges;
        detail::ShapeMap seen;
        if (const auto* around = beside.Seek(edges(i))) {
            for (const TopoDS_Shape& shape : *around) {
                if (seen.Contains(shape)) {
                    continue;
                }
                seen.Add(shape);
                // Forward, as read back: a reversed face swaps the pcurves of
                // a seam.
                const TopoDS_Face face = TopoDS::Face(shape.Oriented(TopAbs_FORWARD));
                bool stored = false;
                double from = 0.0;
                double to = 0.0;
                const occ::handle<Geom2d_Curve> pcurve =
                    BRep_Tool::CurveOnSurface(edge, face, from, to, &stored);
                if (pcurve.IsNull() || !stored) {
                    continue;
                }
                std::int32_t reversed = -1;
                if (BRep_Tool::IsClosed(edge, face)) {
                    double a = 0.0;
                    double b = 0.0;
                    const occ::handle<Geom2d_Curve> other =
                        BRep_Tool::CurveOnSurface(TopoDS::Edge(edge.Reversed()), face, a, b);
                    if (other.IsNull()) {
                        fail(RecordProblem::Invalid);
                    }
                    reversed = geometry.curve2d(other);
                }
                pcurves.insert(pcurves.end(),
                               {indexIn(faces, face), geometry.curve2d(pcurve), reversed});
                ranges.insert(ranges.end(), {from, to});
            }
        }
        out.edges.push_back(static_cast<std::int32_t>(pcurves.size() / 3));
        out.edges.insert(out.edges.end(), pcurves.begin(), pcurves.end());
        out.edgeValues.insert(out.edgeValues.end(), ranges.begin(), ranges.end());
    }

    for (int i = 1; i <= faces.Extent(); ++i) {
        const TopoDS_Face& face = TopoDS::Face(faces(i));
        TopLoc_Location at;
        const occ::handle<Geom_Surface> surface = placed(BRep_Tool::Surface(face, at), at);
        if (surface.IsNull()) {
            fail(RecordProblem::Invalid);
        }
        out.faces.push_back(geometry.surface(surface));
        out.faces.push_back(BRep_Tool::NaturalRestriction(face) ? kNaturalRestriction : 0);
        out.faceTolerances.push_back(BRep_Tool::Tolerance(face));
        std::vector<std::int32_t> wires;
        int count = 0;
        for (TopoDS_Iterator wire = childrenOf(face); wire.More(); wire.Next()) {
            if (wire.Value().ShapeType() != TopAbs_WIRE) {
                fail(RecordProblem::Invalid);
            }
            std::vector<std::int32_t> members;
            for (TopoDS_Iterator it = childrenOf(wire.Value()); it.More(); it.Next()) {
                members.insert(members.end(),
                               {indexIn(edges, it.Value()), orientationOf(it.Value())});
            }
            wires.insert(wires.end(), {orientationOf(wire.Value()), wire.Value().Closed() ? 1 : 0,
                                       static_cast<std::int32_t>(members.size() / 2)});
            wires.insert(wires.end(), members.begin(), members.end());
            ++count;
        }
        out.faces.push_back(count);
        out.faces.insert(out.faces.end(), wires.begin(), wires.end());
    }

    out.shells.push_back(orientationOf(root));
    const auto putShell = [&](const TopoDS_Shape& shell, std::int32_t orientation, bool closed) {
        std::vector<std::int32_t> members;
        for (TopoDS_Iterator it = childrenOf(shell); it.More(); it.Next()) {
            members.insert(members.end(), {indexIn(faces, it.Value()), orientationOf(it.Value())});
        }
        out.shells.insert(out.shells.end(), {orientation, closed ? 1 : 0,
                                             static_cast<std::int32_t>(members.size() / 2)});
        out.shells.insert(out.shells.end(), members.begin(), members.end());
    };
    if (root.ShapeType() == TopAbs_SHELL) {
        // REQ-027-29: the open shell is the root; its own orientation is
        // the first number.
        putShell(root, static_cast<std::int32_t>(TopAbs_FORWARD), false);
        return out;
    }
    if (root.ShapeType() != TopAbs_SOLID) {
        fail(RecordProblem::Invalid);
    }
    for (TopoDS_Iterator shell = childrenOf(solid); shell.More(); shell.Next()) {
        if (shell.Value().ShapeType() != TopAbs_SHELL) {
            fail(RecordProblem::Invalid);
        }
        putShell(shell.Value(), orientationOf(shell.Value()), shell.Value().Closed());
    }
    return out;
}

// Reads a table of numbers in order, refusing to read past the end.
template <typename T>
class Reader
{
public:
    explicit Reader(std::span<const T> items)
        : m_items(items)
    {}

    T next()
    {
        if (m_at >= m_items.size()) {
            fail(RecordProblem::BadIndex);
        }
        return m_items[m_at++];
    }
    // An index into a table of `size` entries (-1 too if `optional`).
    int index(std::size_t size, bool optional = false)
    {
        const auto i = static_cast<std::int64_t>(next());
        if ((optional && i == -1)) {
            return -1;
        }
        if (i < 0 || static_cast<std::size_t>(i) >= size) {
            fail(RecordProblem::BadIndex);
        }
        return static_cast<int>(i);
    }
    // A count that the rest of the table can still hold, `each` numbers
    // per item.
    int count(std::size_t each)
    {
        const auto n = static_cast<std::int64_t>(next());
        if (n < 0 || static_cast<std::size_t>(n) * each > m_items.size() - m_at) {
            fail(RecordProblem::BadIndex);
        }
        return static_cast<int>(n);
    }
    TopAbs_Orientation orientation()
    {
        const auto o = static_cast<std::int64_t>(next());
        if (o < TopAbs_FORWARD || o > TopAbs_EXTERNAL) {
            fail(RecordProblem::BadIndex);
        }
        return static_cast<TopAbs_Orientation>(o);
    }
    [[nodiscard]] bool done() const { return m_at == m_items.size(); }
    void end() const
    {
        if (!done()) {
            fail(RecordProblem::BadIndex);
        }
    }

private:
    std::span<const T> m_items;
    std::size_t m_at = 0;
};

// A solid, or (027, `open`) the one open shell of a surface.
TopoDS_Shape shapeFrom(const SolidRecord& record, bool open)
{
    const GeometryReader geometry(record);
    const BRep_Builder builder;

    if (record.vertices.size() % 4 != 0) {
        fail(RecordProblem::BadIndex);
    }
    std::vector<TopoDS_Vertex> vertices(record.vertices.size() / 4);
    for (std::size_t i = 0; i < vertices.size(); ++i) {
        const double* v = &record.vertices[4 * i];
        builder.MakeVertex(vertices[i], gp_Pnt(v[0], v[1], v[2]), v[3]);
    }

    // The faces first, empty: the pcurves of the edges lie on them.
    Reader<std::int32_t> faceInts(record.faces);
    std::vector<TopoDS_Face> faces(record.faceTolerances.size());
    for (std::size_t i = 0; i < faces.size(); ++i) {
        const occ::handle<Geom_Surface>& surface = geometry.surface(faceInts.next());
        builder.MakeFace(faces[i], surface, record.faceTolerances[i]);
        builder.NaturalRestriction(faces[i], (faceInts.next() & kNaturalRestriction) != 0);
        const int wires = faceInts.count(3);
        for (int w = 0; w < wires; ++w) {
            faceInts.orientation();
            faceInts.next();
            const int members = faceInts.count(2);
            for (int k = 0; k < 2 * members; ++k) {
                faceInts.next();
            }
        }
    }
    faceInts.end();

    Reader<std::int32_t> edgeInts(record.edges);
    Reader<double> edgeValues(record.edgeValues);
    std::vector<TopoDS_Edge> edges;
    while (!edgeInts.done()) {
        const std::int32_t flags = edgeInts.next();
        const int curve = edgeInts.index(record.curves.size(), true);
        const double tolerance = edgeValues.next();
        const double first = edgeValues.next();
        const double last = edgeValues.next();
        TopoDS_Edge edge;
        if (curve >= 0) {
            builder.MakeEdge(edge, geometry.curve(curve), tolerance);
            builder.Range(edge, first, last, true);
        } else {
            builder.MakeEdge(edge);
            builder.UpdateEdge(edge, occ::handle<Geom_Curve>(), TopLoc_Location(), tolerance);
        }
        builder.Degenerated(edge, (flags & kDegenerated) != 0);
        const int ends = edgeInts.count(3);
        for (int k = 0; k < ends; ++k) {
            const TopoDS_Vertex& vertex = vertices[edgeInts.index(vertices.size())];
            const TopoDS_Vertex end = TopoDS::Vertex(vertex.Oriented(edgeInts.orientation()));
            builder.Add(edge, end);
            if (edgeInts.next() != 0) {
                builder.UpdateVertex(end, edgeValues.next(), edge, BRep_Tool::Tolerance(vertex));
            }
        }
        const int pcurves = edgeInts.count(3);
        for (int k = 0; k < pcurves; ++k) {
            const TopoDS_Face& face = faces[edgeInts.index(faces.size())];
            const occ::handle<Geom2d_Curve>& pcurve = geometry.curve2d(edgeInts.next());
            const int reversed = edgeInts.index(record.curves2d.size(), true);
            if (reversed < 0) {
                builder.UpdateEdge(edge, pcurve, face, tolerance);
            } else {
                builder.UpdateEdge(edge, pcurve, geometry.curve2d(reversed), face, tolerance);
            }
            const double from = edgeValues.next();
            builder.Range(edge, face, from, edgeValues.next());
        }
        builder.SameParameter(edge, (flags & kSameParameter) != 0);
        builder.SameRange(edge, (flags & kSameRange) != 0);
        edge.Closed((flags & kClosed) != 0);
        edges.push_back(edge);
    }
    edgeValues.end();

    // The wires, into the faces made above.
    Reader<std::int32_t> faceAgain(record.faces);
    for (TopoDS_Face& face : faces) {
        faceAgain.next();
        faceAgain.next();
        const int wires = faceAgain.count(3);
        for (int w = 0; w < wires; ++w) {
            const TopAbs_Orientation orientation = faceAgain.orientation();
            const bool closed = faceAgain.next() != 0;
            TopoDS_Wire wire;
            builder.MakeWire(wire);
            const int members = faceAgain.count(2);
            for (int k = 0; k < members; ++k) {
                const TopoDS_Edge& edge = edges[faceAgain.index(edges.size())];
                builder.Add(wire, edge.Oriented(faceAgain.orientation()));
            }
            wire.Closed(closed);
            builder.Add(face, wire.Oriented(orientation));
        }
    }

    Reader<std::int32_t> shellInts(record.shells);
    const TopAbs_Orientation rootOrientation = shellInts.orientation();
    const auto nextShell = [&]() {
        const TopAbs_Orientation orientation = shellInts.orientation();
        const bool closed = shellInts.next() != 0;
        TopoDS_Shell shell;
        builder.MakeShell(shell);
        const int members = shellInts.count(2);
        for (int k = 0; k < members; ++k) {
            const TopoDS_Face& face = faces[shellInts.index(faces.size())];
            builder.Add(shell, face.Oriented(shellInts.orientation()));
        }
        shell.Closed(closed);
        shell.Orientation(orientation);
        return shell;
    };
    if (open) {
        // REQ-027-29: exactly one shell, the root.
        TopoDS_Shell shell = nextShell();
        shellInts.end();
        shell.Orientation(TopAbs::Compose(rootOrientation, shell.Orientation()));
        return shell;
    }
    TopoDS_Solid solid;
    builder.MakeSolid(solid);
    while (!shellInts.done()) {
        builder.Add(solid, nextShell());
    }
    solid.Orientation(rootOrientation);
    return solid;
}

// A hash of every number of a record, for ==.
std::size_t hashOf(const SolidRecord& record)
{
    std::size_t seed = 0;
    const auto mix = [&seed](std::size_t value) {
        seed ^= value + 0x9e3779b97f4a7c15ULL + (seed << 6U) + (seed >> 2U);
    };
    const auto mixDoubles = [&](const std::vector<double>& values) {
        mix(values.size());
        for (const double v : values) {
            mix(std::hash<double>{}(v));
        }
    };
    const auto mixInts = [&](const std::vector<std::int32_t>& values) {
        mix(values.size());
        for (const std::int32_t v : values) {
            mix(std::hash<std::int32_t>{}(v));
        }
    };
    for (const auto* table : {&record.curves, &record.curves2d, &record.surfaces}) {
        mix(table->size());
        for (const GeometryRecord& g : *table) {
            mix(g.kind);
            mixDoubles(g.values);
            mixInts(g.ints);
        }
    }
    mixDoubles(record.vertices);
    mixDoubles(record.edgeValues);
    mixInts(record.edges);
    mixDoubles(record.faceTolerances);
    mixInts(record.faces);
    mixInts(record.shells);
    return seed;
}

} // namespace

tl::expected<SolidRecord, RecordProblem> solidRecord(const SolidEntity& solid)
{
    if (!solid.shape) {
        return tl::unexpected(RecordProblem::Invalid);
    }
    const SolidShape::Described& described = solid.shape->described();
    if (!described.record) {
        return tl::unexpected(described.record.error());
    }
    return *described.record;
}

tl::expected<SolidEntity, RecordProblem> solidFromRecord(const SolidRecord& record)
{
    TopoDS_Shape shape;
    try {
        shape = shapeFrom(record, false);
    } catch (const RecordError& error) {
        return tl::unexpected(error.problem);
    } catch (const Standard_Failure&) {
        return tl::unexpected(RecordProblem::Invalid);
    }
    const auto solid = detail::solidOf(shape);
    if (!solid) {
        return tl::unexpected(RecordProblem::Invalid);
    }
    SolidShape::Described described{.record = record, .hash = hashOf(record)};
    return SolidEntity{
        .shape = std::make_shared<const SolidShape>(solid->shape->solid(), std::move(described))};
}

tl::expected<SolidRecord, RecordProblem> surfaceRecord(const SurfaceEntity& surface)
{
    if (!surface.shape) {
        return tl::unexpected(RecordProblem::Invalid);
    }
    const SolidShape::Described& described = surface.shape->described();
    if (!described.record) {
        return tl::unexpected(described.record.error());
    }
    return *described.record;
}

tl::expected<SurfaceEntity, RecordProblem> surfaceFromRecord(const SolidRecord& record)
{
    TopoDS_Shape shape;
    try {
        shape = shapeFrom(record, true);
    } catch (const RecordError& error) {
        return tl::unexpected(error.problem);
    } catch (const Standard_Failure&) {
        return tl::unexpected(RecordProblem::Invalid);
    }
    // REQ-027-02: valid, open and of one piece, as made; a shell keeps its
    // faces (and their order) through surfaceOf.
    const auto surface = detail::surfaceOf(shape);
    if (!surface) {
        return tl::unexpected(RecordProblem::Invalid);
    }
    SolidShape::Described described{.record = record, .hash = hashOf(record)};
    return SurfaceEntity{.shape = std::make_shared<const SolidShape>(SolidShape::OpenShell{},
                                                                     surface->shape->root(),
                                                                     std::move(described))};
}

const SolidShape::Described& SolidShape::described() const
{
    const std::scoped_lock lock(m_mutex);
    if (!m_described) {
        Described described{.record = tl::unexpected(RecordProblem::Invalid), .hash = 0};
        try {
            // REQ-027-29: the root, a solid or an open shell.
            described.record = recordOf(m_root);
            described.hash = hashOf(*described.record);
        } catch (const RecordError& error) {
            described.record = tl::unexpected(error.problem);
        } catch (const Standard_Failure&) {
            described.record = tl::unexpected(RecordProblem::Invalid);
        }
        m_described = std::move(described);
    }
    return *m_described;
}

namespace {

// The second record against the first: the same kinds and integers, and
// numbers apart by a few units of the last place at most (a direction read
// back is normalized again).
void compare(const SolidRecord& first, const SolidRecord& second, detail::RoundTrip& out)
{
    out.sameLayout = true;
    out.drift = 0.0;
    for (const auto table :
         {&SolidRecord::curves, &SolidRecord::curves2d, &SolidRecord::surfaces}) {
        const std::vector<GeometryRecord>& a = first.*table;
        const std::vector<GeometryRecord>& b = second.*table;
        if (a.size() != b.size()) {
            out.sameLayout = false;
            return;
        }
        for (std::size_t i = 0; i < a.size(); ++i) {
            if (a[i].kind != b[i].kind || a[i].ints != b[i].ints ||
                a[i].values.size() != b[i].values.size()) {
                out.sameLayout = false;
                return;
            }
            for (std::size_t k = 0; k < a[i].values.size(); ++k) {
                const double scale = std::max(1.0, std::abs(a[i].values[k]));
                out.drift = std::max(out.drift, std::abs(a[i].values[k] - b[i].values[k]) / scale);
            }
        }
    }
}

} // namespace

namespace detail {

RoundTrip curveRoundTrip(CurveRecordKind kind, bool planar)
{
    RoundTrip out;
    try {
        SolidRecord first;
        GeometryWriter writer(first);
        constexpr int kSamples = 17;
        if (planar) {
            const occ::handle<Geom2d_Curve> curve = sampleCurve2d(kind);
            writer.curve2d(curve);
            const GeometryReader reader(first);
            const occ::handle<Geom2d_Curve>& back =
                reader.curve2d(static_cast<std::int32_t>(first.curves2d.size()) - 1);
            SolidRecord second;
            GeometryWriter again(second);
            again.curve2d(back);
            compare(first, second, out);
            const auto [a, b] = window(curve->FirstParameter(), curve->LastParameter());
            for (int k = 0; k < kSamples; ++k) {
                const double t = a + (b - a) * k / (kSamples - 1);
                out.deviation = std::max(out.deviation, curve->Value(t).Distance(back->Value(t)));
            }
        } else {
            const occ::handle<Geom_Curve> curve = sampleCurve(kind);
            writer.curve(curve);
            const GeometryReader reader(first);
            const occ::handle<Geom_Curve>& back =
                reader.curve(static_cast<std::int32_t>(first.curves.size()) - 1);
            SolidRecord second;
            GeometryWriter again(second);
            again.curve(back);
            compare(first, second, out);
            const auto [a, b] = window(curve->FirstParameter(), curve->LastParameter());
            for (int k = 0; k < kSamples; ++k) {
                const double t = a + (b - a) * k / (kSamples - 1);
                out.deviation = std::max(out.deviation, curve->Value(t).Distance(back->Value(t)));
            }
        }
        out.known = true;
    } catch (const RecordError&) {
        out.known = false;
    }
    return out;
}

RoundTrip surfaceRoundTrip(SurfaceRecordKind kind)
{
    RoundTrip out;
    try {
        const occ::handle<Geom_Surface> surface = sampleSurface(kind);
        SolidRecord first;
        GeometryWriter(first).surface(surface);
        const GeometryReader reader(first);
        const occ::handle<Geom_Surface>& back =
            reader.surface(static_cast<std::int32_t>(first.surfaces.size()) - 1);
        SolidRecord second;
        GeometryWriter(second).surface(back);
        compare(first, second, out);
        double u1 = 0.0, u2 = 0.0, v1 = 0.0, v2 = 0.0;
        surface->Bounds(u1, u2, v1, v2);
        const auto [ua, ub] = window(u1, u2);
        const auto [va, vb] = window(v1, v2);
        constexpr int kSamples = 9;
        for (int i = 0; i < kSamples; ++i) {
            for (int j = 0; j < kSamples; ++j) {
                const double u = ua + (ub - ua) * i / (kSamples - 1);
                const double v = va + (vb - va) * j / (kSamples - 1);
                out.deviation =
                    std::max(out.deviation, surface->Value(u, v).Distance(back->Value(u, v)));
            }
        }
        out.known = true;
    } catch (const RecordError&) {
        out.known = false;
    }
    return out;
}

} // namespace detail

} // namespace fem::geom
