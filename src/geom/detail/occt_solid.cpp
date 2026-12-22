// Feature 019b (design §5, ADR 0018): the solids through OpenCASCADE.

#include "detail/occt_bridge.hpp"
#include "detail/solid_check.hpp"
#include "detail/solid_shape.hpp"

#include <fem/geom/curve.hpp>
#include <fem/geom/modify.hpp>
#include <fem/geom/plane_frame.hpp>
#include <fem/geom/region.hpp>

#include <BRepAdaptor_Curve.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRepAlgoAPI_BooleanOperation.hxx>
#include <BRepAlgoAPI_Common.hxx>
#include <BRepAlgoAPI_Cut.hxx>
#include <BRepAlgoAPI_Fuse.hxx>
#include <BRepAlgoAPI_Splitter.hxx>
#include <BRepBndLib.hxx>
#include <BRepBuilderAPI_Copy.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_Transform.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepClass3d_SolidClassifier.hxx>
#include <BRepExtrema_DistShapeShape.hxx>
#include <BRepFilletAPI_MakeChamfer.hxx>
#include <BRepFilletAPI_MakeFillet.hxx>
#include <BRepGProp.hxx>
#include <BRepLib_ToolTriangulatedShape.hxx>
#include <BRepMesh_IncrementalMesh.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepPrimAPI_MakeCone.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRepPrimAPI_MakePrism.hxx>
#include <BRepPrimAPI_MakeRevol.hxx>
#include <BRepPrimAPI_MakeSphere.hxx>
#include <BRepPrimAPI_MakeTorus.hxx>
#include <BRepPrimAPI_MakeWedge.hxx>
#include <BRep_Tool.hxx>
#include <Bnd_Box.hxx>
#include <GProp_GProps.hxx>
#include <GeomAbs_SurfaceType.hxx>
#include <NCollection_List.hxx>
#include <Poly_Triangulation.hxx>
#include <Precision.hxx>
#include <ShapeUpgrade_UnifySameDomain.hxx>
#include <Standard_Failure.hxx>
#include <TopAbs_ShapeEnum.hxx>
#include <TopAbs_State.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopLoc_Location.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Shape.hxx>
#include <TopoDS_Vertex.hxx>
#include <gp_Ax1.hxx>
#include <gp_Ax2.hxx>
#include <gp_Dir.hxx>
#include <gp_Mat.hxx>
#include <gp_Pln.hxx>
#include <gp_Pnt.hxx>
#include <gp_Trsf.hxx>
#include <gp_Vec.hxx>
#include <tbb/blocked_range.h>
#include <tbb/parallel_for.h>

#include <Eigen/Eigenvalues>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <numbers>
#include <optional>
#include <span>
#include <stdexcept>
#include <utility>
#include <vector>

namespace fem::geom {

namespace {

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

// The relative accuracy asked of the integration (design §5.6).
constexpr double kIntegration = 1e-10;

// The volume and the surface of a shape moved by -`about` (design §5.6:
// the moments stay small, and keep their digits far from the origin;
// neither the system location of GProp_GProps nor a location of the shape
// does, the geometry integrated is still far). The centre of mass is
// relative to `about`; the tensor about it is the same either way.
struct Integrals
{
    GProp_GProps volume;
    GProp_GProps surface;
};

// The faces on planes, cylinders, cones, spheres and tori integrate to the
// last digits with the plain adaptive Gauss, whose error bound is on the
// volume alone. On the others (extrusions, revolutions, B-splines) it may
// stop with the moments far off (an oblique cylinder: 1e-3 on the first
// moments of its side), so a solid with any of them goes to the
// Gauss-Kronrod one, bound on every moment, at a higher cost (a sphere
// takes ten times as long). Integrating the faces apart does not work: the
// Gauss-Kronrod one does not end on a plane through the reference point.
bool elementary(const TopoDS_Shape& shape)
{
    for (TopExp_Explorer it(shape, TopAbs_FACE); it.More(); it.Next()) {
        switch (BRepAdaptor_Surface(TopoDS::Face(it.Current()), false).GetType()) {
        case GeomAbs_Plane:
        case GeomAbs_Cylinder:
        case GeomAbs_Cone:
        case GeomAbs_Sphere:
        case GeomAbs_Torus:
            break;
        default:
            return false;
        }
    }
    return true;
}

Integrals integralsOf(const TopoDS_Shape& shape, const Vec3& about, bool volume = true)
{
    gp_Trsf toward;
    toward.SetTranslation(gp_Vec(-about.x(), -about.y(), -about.z()));
    // A copy of the geometry (a location alone leaves it far).
    const TopoDS_Shape moved = BRepBuilderAPI_Transform(shape, toward, true).Shape();
    Integrals out;
    if (!volume) {
        // REQ-027-01: an open shell has an area only.
    } else if (elementary(moved)) {
        BRepGProp::VolumeProperties(moved, out.volume, kIntegration, true);
    } else {
        BRepGProp::VolumePropertiesGK(moved, out.volume, kIntegration, true, true, true, true);
    }
    BRepGProp::SurfaceProperties(moved, out.surface, kIntegration);
    return out;
}

Eigen::Matrix3d matrixOf(const gp_Mat& m)
{
    Eigen::Matrix3d out;
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            out(i, j) = m.Value(i + 1, j + 1);
        }
    }
    return out;
}

// The tensor about a point at `d` from the centroid, from the one about the
// centroid (parallel axes).
Eigen::Matrix3d shifted(const Eigen::Matrix3d& central, double mass, const Vec3& d)
{
    return central + mass * (d.squaredNorm() * Eigen::Matrix3d::Identity() - d * d.transpose());
}

// A placement at `origin` with its z along `axis` and its x toward the part
// of `xHint` across the axis (the x of the plane of `axis` when there is
// none).
gp_Ax2 placementOf(const Vec3& origin, const Vec3& axis, const Vec3& xHint)
{
    const Vec3 z = axis.normalized();
    Vec3 x = xHint - xHint.dot(z) * z;
    if (!(x.norm() > 1e-9 * std::max(1.0, xHint.norm()))) {
        x = planeFrame(z).x;
    }
    return {pointOf(origin), directionOf(z), directionOf(x)};
}

// The shape of a maker of OpenCASCADE as a solid; Failed when it throws.
template <typename Make>
SolidResult<SolidEntity> made(Make&& make)
{
    try {
        return detail::solidOf(std::forward<Make>(make)());
    } catch (const Standard_Failure&) {
        return tl::unexpected(SolidProblem::Failed);
    }
}

// The angle under which two directions are the same, or an angle none.
constexpr double kAngleTolerance = 1e-9;

// The least and the largest of (C(t) - a) . m over the curve: at the
// samples, and at the zeros of C'(t) . m between them (by bisection), so
// that an arc bulging past the axis is seen.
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

// The angle under which two tangents are the same (design §5.3).
constexpr double kTangentAngle = 1e-6;

// Whether a measure of FILLETEDGE or CHAMFEREDGE does not fit (design §5.3):
// it is not below the distance from one of the edges to an edge of a face
// beside it that does not touch it.
bool tooLarge(const TopoDS_Solid& solid, const std::vector<TopoDS_Edge>& edges, double size)
{
    detail::ShapeAncestors faces;
    TopExp::MapShapesAndAncestors(solid, TopAbs_EDGE, TopAbs_FACE, faces);
    for (const TopoDS_Edge& edge : edges) {
        const auto* beside = faces.Seek(edge);
        if (beside == nullptr) {
            continue;
        }
        for (const TopoDS_Shape& face : *beside) {
            for (TopExp_Explorer it(face, TopAbs_EDGE); it.More(); it.Next()) {
                const TopoDS_Edge& other = TopoDS::Edge(it.Current());
                TopoDS_Vertex common;
                if (other.IsSame(edge) || BRep_Tool::Degenerated(other) ||
                    TopExp::CommonVertex(edge, other, common)) {
                    continue;
                }
                const BRepExtrema_DistShapeShape distance(edge, other);
                if (distance.IsDone() && size >= distance.Value()) {
                    return true;
                }
            }
        }
    }
    return false;
}

// The edges of OpenCASCADE of the indices into solidEdges; nullopt when
// one is out of range or there is none.
std::optional<std::vector<TopoDS_Edge>> edgesAt(const SolidEntity& solid, std::span<const int> at)
{
    const std::span<const TopoDS_Edge> all = solid.shape->occtEdges();
    std::vector<TopoDS_Edge> out;
    for (const int i : at) {
        if (i < 0 || static_cast<std::size_t>(i) >= all.size()) {
            return std::nullopt;
        }
        out.push_back(all[static_cast<std::size_t>(i)]);
    }
    if (out.empty()) {
        return std::nullopt;
    }
    return out;
}

// The unit tangent of an edge at one of its vertices.
Vec3 tangentAt(const TopoDS_Edge& edge, const TopoDS_Vertex& vertex)
{
    const BRepAdaptor_Curve curve(edge);
    gp_Pnt point;
    gp_Vec tangent;
    curve.D1(BRep_Tool::Parameter(vertex, edge), point, tangent);
    const Vec3 out(tangent.X(), tangent.Y(), tangent.Z());
    return out.norm() > 0.0 ? Vec3(out.normalized()) : out;
}

Vec3 centerOf(const Box& box)
{
    return (box.min + box.max) / 2.0;
}

} // namespace

const TopoDS_Solid& SolidShape::solid() const
{
    if (m_open) {
        throw std::logic_error("SolidShape::solid: the shape is an open shell");
    }
    return TopoDS::Solid(m_root);
}

const SolidSummary& SolidShape::summary() const
{
    const Box around = box();
    const std::scoped_lock lock(m_mutex);
    if (!m_summary) {
        const Integrals integrals = integralsOf(m_root, centerOf(around), !m_open);
        detail::ShapeMap faces;
        TopExp::MapShapes(m_root, TopAbs_FACE, faces);
        // REQ-027-02: a surface has no volume; its centroid is the one of
        // its area.
        const GProp_GProps& mass = m_open ? integrals.surface : integrals.volume;
        m_summary = SolidSummary{.volume = m_open ? 0.0 : integrals.volume.Mass(),
                                 .area = integrals.surface.Mass(),
                                 .faces = faces.Extent(),
                                 .centroid = centerOf(around) + vecOf(mass.CentreOfMass())};
    }
    return *m_summary;
}

const ShellTopology& SolidShape::topology() const
{
    {
        const std::scoped_lock lock(m_mutex);
        if (m_topology) {
            return *m_topology;
        }
    }
    // Outside the mutex, as sweeps(): the making may use the other caches;
    // two threads may both make it, and the first kept wins.
    auto made = std::make_shared<const ShellTopology>(detail::makeShellTopology(*this));
    const std::scoped_lock lock(m_mutex);
    if (!m_topology) {
        m_topology = std::move(made);
    }
    return *m_topology;
}

void SolidShape::makeEdges() const
{
    // Design §5.1: in the order of the indexed map; no degenerate edge (a
    // pole) and no seam (an edge closing a face on itself).
    detail::ShapeMap edges;
    TopExp::MapShapes(m_root, TopAbs_EDGE, edges);
    detail::ShapeAncestors faces;
    TopExp::MapShapesAndAncestors(m_root, TopAbs_EDGE, TopAbs_FACE, faces);
    for (int i = 1; i <= edges.Extent(); ++i) {
        const TopoDS_Edge& edge = TopoDS::Edge(edges(i));
        if (BRep_Tool::Degenerated(edge)) {
            continue;
        }
        bool seam = false;
        if (const auto* beside = faces.Seek(edge)) {
            for (const TopoDS_Shape& face : *beside) {
                seam = seam || BRep_Tool::IsClosed(edge, TopoDS::Face(face));
            }
        }
        if (seam) {
            continue;
        }
        auto shape = detail::edgeShapeOf(edge);
        if (!shape) {
            continue;
        }
        m_edges.push_back(std::move(*shape));
        m_occtEdges.push_back(edge);
    }
    m_hasEdges = true;
}

std::span<const EdgeShape> SolidShape::edges() const
{
    const std::scoped_lock lock(m_mutex);
    if (!m_hasEdges) {
        makeEdges();
    }
    return m_edges;
}

std::span<const TopoDS_Edge> SolidShape::occtEdges() const
{
    const std::scoped_lock lock(m_mutex);
    if (!m_hasEdges) {
        makeEdges();
    }
    return m_occtEdges;
}

const SolidMesh& SolidShape::mesh() const
{
    const std::scoped_lock lock(m_mutex);
    if (m_mesh) {
        return *m_mesh;
    }
    // Design §5.1: on a copy, so that the shape others share gets no
    // triangulation.
    const TopoDS_Shape copy = BRepBuilderAPI_Copy(m_root, true, false).Shape();
    // T38 (design §5.1): the deflection is 1e-3 of the diagonal of the
    // solid's box, as the sag of the curves on the screen; relative to each
    // face it made many more triangles on the small ones.
    constexpr double kRelativeDeflection = 1e-3;
    constexpr double kAngle = 0.2; // radians
    Bnd_Box bounds;
    BRepBndLib::Add(m_root, bounds, false);
    const double diagonal = bounds.IsVoid() ? 0.0 : std::sqrt(bounds.SquareExtent());
    if (!(diagonal > 0.0) || !std::isfinite(diagonal)) {
        m_mesh = SolidMesh{};
        return *m_mesh;
    }
    const BRepMesh_IncrementalMesh mesher(copy, kRelativeDeflection * diagonal, false, kAngle,
                                          false);
    SolidMesh out;
    for (TopExp_Explorer it(copy, TopAbs_FACE); it.More(); it.Next()) {
        const TopoDS_Face& face = TopoDS::Face(it.Current());
        TopLoc_Location location;
        const occ::handle<Poly_Triangulation> triangles = BRep_Tool::Triangulation(face, location);
        out.faceStart.push_back(static_cast<std::uint32_t>(out.indices.size()));
        if (triangles.IsNull()) {
            continue;
        }
        BRepLib_ToolTriangulatedShape::ComputeNormals(face, triangles);
        const bool reversed = face.Orientation() == TopAbs_REVERSED;
        const gp_Trsf& place = location.Transformation();
        const auto first = static_cast<std::uint32_t>(out.positions.size());
        for (int i = 1; i <= triangles->NbNodes(); ++i) {
            out.positions.push_back(vecOf(triangles->Node(i).Transformed(place)));
            gp_Dir normal = triangles->Normal(i).Transformed(place);
            if (reversed) {
                normal.Reverse();
            }
            out.normals.emplace_back(normal.X(), normal.Y(), normal.Z());
        }
        for (int t = 1; t <= triangles->NbTriangles(); ++t) {
            int a = 0, b = 0, c = 0;
            triangles->Triangle(t).Get(a, b, c);
            if (reversed) {
                std::swap(b, c);
            }
            for (const int k : {a, b, c}) {
                out.indices.push_back(first + static_cast<std::uint32_t>(k - 1));
            }
        }
    }
    m_mesh = std::move(out);
    return *m_mesh;
}

const Box& SolidShape::box() const
{
    const std::scoped_lock lock(m_mutex);
    if (!m_box) {
        Bnd_Box bounds;
        BRepBndLib::AddOptimal(m_root, bounds, false, false);
        double x0 = 0.0, y0 = 0.0, z0 = 0.0, x1 = 0.0, y1 = 0.0, z1 = 0.0;
        bounds.Get(x0, y0, z0, x1, y1, z1);
        // AddOptimal widens by the tolerances of the shape; take them back.
        const double gap = bounds.GetGap();
        m_box = Box{.min = Vec3(x0 + gap, y0 + gap, z0 + gap),
                    .max = Vec3(x1 - gap, y1 - gap, z1 - gap)};
    }
    return *m_box;
}

bool operator==(const SolidEntity& a, const SolidEntity& b) noexcept
{
    if (!(a.mesh == b.mesh)) { // 026
        return false;
    }
    // T08 (design §4.3): the same description, through its hash first.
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

namespace detail {

bool hasTriangulation(const SolidEntity& solid)
{
    if (!solid.shape) {
        return false;
    }
    for (TopExp_Explorer it(solid.shape->root(), TopAbs_FACE); it.More(); it.Next()) {
        TopLoc_Location at;
        if (!BRep_Tool::Triangulation(TopoDS::Face(it.Current()), at).IsNull()) {
            return true;
        }
    }
    return false;
}

SolidResult<SolidEntity> solidOf(const TopoDS_Shape& shape)
{
    if (shape.IsNull()) {
        return tl::unexpected(SolidProblem::Invalid);
    }
    TopoDS_Solid solid;
    if (shape.ShapeType() == TopAbs_SOLID) {
        solid = TopoDS::Solid(shape);
    } else {
        int count = 0;
        for (TopExp_Explorer it(shape, TopAbs_SOLID); it.More(); it.Next()) {
            solid = TopoDS::Solid(it.Current());
            ++count;
        }
        if (count != 1) {
            return tl::unexpected(SolidProblem::Invalid);
        }
    }
    if (!BRepCheck_Analyzer(solid).IsValid()) {
        return tl::unexpected(SolidProblem::Invalid);
    }
    // Outward: the point at infinity is outside.
    BRepClass3d_SolidClassifier classifier(solid);
    classifier.PerformInfinitePoint(Precision::Confusion());
    if (classifier.State() == TopAbs_IN) {
        solid.Reverse();
    }
    return SolidEntity{.shape = std::make_shared<const SolidShape>(std::move(solid))};
}

} // namespace detail

SolidResult<SolidEntity> makeBox(const WorkPlane& frame, const Vec3& corner, const Vec3& size,
                                 double tol)
{
    if (!(std::abs(size.x()) > tol) || !(std::abs(size.y()) > tol) || !(std::abs(size.z()) > tol)) {
        return tl::unexpected(SolidProblem::ZeroSize);
    }
    // The corner with the smallest coordinates in the frame, so that the
    // sides go along +x, +y and +z of the frame (design §5.2).
    const PlaneFrame& axes = frame.axes;
    const Vec3 origin = corner + std::min(size.x(), 0.0) * axes.x +
                        std::min(size.y(), 0.0) * axes.y + std::min(size.z(), 0.0) * axes.z;
    try {
        const gp_Ax2 placement(pointOf(origin), directionOf(axes.z), directionOf(axes.x));
        BRepPrimAPI_MakeBox maker(placement, std::abs(size.x()), std::abs(size.y()),
                                  std::abs(size.z()));
        return detail::solidOf(maker.Solid());
    } catch (const Standard_Failure&) {
        return tl::unexpected(SolidProblem::Failed);
    }
}

SolidResult<SolidEntity> extrude(const RegionEntity& profile, const Vec3& vector, double tol)
{
    const double length = vector.norm();
    if (!(length > tol)) {
        return tl::unexpected(SolidProblem::ZeroSize);
    }
    if (!(std::abs(vector.dot(profile.normal.normalized())) > tol * length)) {
        return tl::unexpected(SolidProblem::DirectionInPlane);
    }
    try {
        const auto face = detail::regionFace(profile);
        if (!face) {
            return tl::unexpected(SolidProblem::Invalid);
        }
        BRepPrimAPI_MakePrism maker(*face, gp_Vec(vector.x(), vector.y(), vector.z()));
        return detail::solidOf(maker.Shape());
    } catch (const Standard_Failure&) {
        return tl::unexpected(SolidProblem::Failed);
    }
}

SolidResult<SolidEntity> revolve(const RegionEntity& profile, const Vec3& axisPoint,
                                 const Vec3& axisDirection, double angle, double tol)
{
    constexpr double kTurn = 2.0 * std::numbers::pi;
    if (!(axisDirection.norm() > tol) || !(std::abs(angle) > kAngleTolerance)) {
        return tl::unexpected(SolidProblem::ZeroSize);
    }
    const Vec3 n = profile.normal.normalized();
    const Vec3 d = axisDirection.normalized();
    const auto curves = regionCurves(profile);
    if (curves.empty()) {
        return tl::unexpected(SolidProblem::Invalid);
    }
    const Vec3 onProfile = curves.front()->point(curves.front()->domain().t0);
    if (!(std::abs(d.dot(n)) <= kAngleTolerance) ||
        !(std::abs((axisPoint - onProfile).dot(n)) <= tol)) {
        return tl::unexpected(SolidProblem::AxisOutOfPlane);
    }
    // The signed distance to the axis, in the plane.
    const Vec3 across = n.cross(d);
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
    try {
        const auto face = detail::regionFace(profile);
        if (!face) {
            return tl::unexpected(SolidProblem::Invalid);
        }
        const gp_Ax1 axis(pointOf(axisPoint), directionOf(d));
        if (std::abs(angle) >= kTurn - kAngleTolerance) {
            BRepPrimAPI_MakeRevol maker(*face, axis);
            return detail::solidOf(maker.Shape());
        }
        BRepPrimAPI_MakeRevol maker(*face, axis, angle);
        return detail::solidOf(maker.Shape());
    } catch (const Standard_Failure&) {
        return tl::unexpected(SolidProblem::Failed);
    }
}

namespace {

// The shapes of the solids, for the arguments of a boolean.
NCollection_List<TopoDS_Shape> shapesOf(std::span<const SolidEntity> solids)
{
    NCollection_List<TopoDS_Shape> out;
    for (const SolidEntity& solid : solids) {
        if (solid.shape) {
            out.Append(solid.shape->solid());
        }
    }
    return out;
}

// One boolean of OpenCASCADE; nullopt when it fails.
std::optional<TopoDS_Shape> booleanOf(RegionBoolean op,
                                      const NCollection_List<TopoDS_Shape>& arguments,
                                      const NCollection_List<TopoDS_Shape>& tools, double tol)
{
    const auto run = [&](BRepAlgoAPI_BooleanOperation& algorithm) -> std::optional<TopoDS_Shape> {
        algorithm.SetArguments(arguments);
        algorithm.SetTools(tools);
        algorithm.SetFuzzyValue(tol);
        algorithm.Build();
        if (!algorithm.IsDone() || algorithm.HasErrors()) {
            return std::nullopt;
        }
        return algorithm.Shape();
    };
    if (op == RegionBoolean::Union) {
        BRepAlgoAPI_Fuse fuse;
        return run(fuse);
    }
    if (op == RegionBoolean::Subtract) {
        BRepAlgoAPI_Cut cut;
        return run(cut);
    }
    BRepAlgoAPI_Common common;
    return run(common);
}

// The solids of a result, one per connected part, with the faces on one
// surface joined.
SolidResult<std::vector<SolidEntity>> solidsOf(const TopoDS_Shape& shape)
{
    std::vector<SolidEntity> out;
    if (shape.IsNull()) {
        return out;
    }
    ShapeUpgrade_UnifySameDomain unify(shape, true, true, false);
    unify.Build();
    for (TopExp_Explorer it(unify.Shape(), TopAbs_SOLID); it.More(); it.Next()) {
        auto solid = detail::solidOf(it.Current());
        if (!solid) {
            return tl::unexpected(solid.error());
        }
        out.push_back(*std::move(solid));
    }
    return out;
}

} // namespace

SolidResult<std::vector<SolidEntity>> solidBoolean(RegionBoolean op,
                                                   std::span<const SolidEntity> first,
                                                   std::span<const SolidEntity> second, double tol)
{
    std::vector<SolidEntity> all(first.begin(), first.end());
    if (op != RegionBoolean::Subtract) {
        all.insert(all.end(), second.begin(), second.end());
    }
    if (all.empty()) {
        return std::vector<SolidEntity>{};
    }
    if (all.size() == 1 && (op != RegionBoolean::Subtract || second.empty())) {
        return all;
    }
    try {
        if (op == RegionBoolean::Subtract) {
            if (second.empty()) {
                return all;
            }
            const auto shape = booleanOf(op, shapesOf(first), shapesOf(second), tol);
            if (!shape) {
                return tl::unexpected(SolidProblem::Failed);
            }
            return solidsOf(*shape);
        }
        if (op == RegionBoolean::Union) {
            const auto shape = booleanOf(op, shapesOf(std::span(all).first(1)),
                                         shapesOf(std::span(all).subspan(1)), tol);
            if (!shape) {
                return tl::unexpected(SolidProblem::Failed);
            }
            return solidsOf(*shape);
        }
        // INTERSECT in a chain: the common part of the first two, then of
        // that with the next.
        NCollection_List<TopoDS_Shape> current = shapesOf(std::span(all).first(1));
        TopoDS_Shape shape;
        for (std::size_t k = 1; k < all.size(); ++k) {
            const auto step = booleanOf(op, current, shapesOf(std::span(all).subspan(k, 1)), tol);
            if (!step) {
                return tl::unexpected(SolidProblem::Failed);
            }
            shape = *step;
            if (!TopExp_Explorer(shape, TopAbs_SOLID).More()) {
                return std::vector<SolidEntity>{};
            }
            current.Clear();
            current.Append(shape);
        }
        return solidsOf(shape);
    } catch (const Standard_Failure&) {
        return tl::unexpected(SolidProblem::Failed);
    }
}

SolidResult<std::optional<std::vector<SolidEntity>>> slice(const SolidEntity& solid,
                                                           const Vec3& planePoint,
                                                           const Vec3& normal, SliceKeep keep,
                                                           double tol)
{
    if (!solid.shape || !(normal.norm() > 0.0)) {
        return std::nullopt;
    }
    const Vec3 n = normal.normalized();
    const auto side = [&](const Vec3& p) { return (p - planePoint).dot(n); };
    // Design §5.3: the solid all on one side (the points of its triangles
    // and the ends of its edges) is not cut.
    double low = 0.0;
    double high = 0.0;
    bool first = true;
    const auto take = [&](const Vec3& p) {
        const double d = side(p);
        low = first ? d : std::min(low, d);
        high = first ? d : std::max(high, d);
        first = false;
    };
    for (const Vec3& p : solidMesh(solid).positions) {
        take(p);
    }
    for (const EdgeShape& edge : solidEdges(solid)) {
        const auto curve = curveOf(Entity{.id = {}, .shape = edgeShape(RegionEdge{.shape = edge})});
        if (curve) {
            take(curve->point(curve->domain().t0));
            take(curve->point(curve->domain().t1));
        }
    }
    if (!(low < -tol) || !(high > tol)) {
        return std::nullopt;
    }
    try {
        // A square of the plane that covers the box of the solid, with room.
        const Box& box = solidBox(solid);
        const Vec3 centre = centerOf(box);
        const Vec3 middle = centre - side(centre) * n;
        const double half = (box.max - box.min).norm() + 1.0;
        const gp_Pln plane(pointOf(middle), directionOf(n));
        const TopoDS_Face cutter = BRepBuilderAPI_MakeFace(plane, -half, half, -half, half).Face();

        NCollection_List<TopoDS_Shape> arguments;
        arguments.Append(solid.shape->solid());
        NCollection_List<TopoDS_Shape> tools;
        tools.Append(cutter);
        BRepAlgoAPI_Splitter splitter;
        splitter.SetArguments(arguments);
        splitter.SetTools(tools);
        splitter.SetFuzzyValue(tol);
        splitter.Build();
        if (!splitter.IsDone() || splitter.HasErrors()) {
            return tl::unexpected(SolidProblem::Failed);
        }
        std::vector<SolidEntity> pieces;
        for (TopExp_Explorer it(splitter.Shape(), TopAbs_SOLID); it.More(); it.Next()) {
            auto piece = detail::solidOf(it.Current());
            if (!piece) {
                return tl::unexpected(piece.error());
            }
            pieces.push_back(*std::move(piece));
        }
        if (pieces.size() < 2) {
            return std::nullopt;
        }
        std::vector<SolidEntity> kept;
        for (SolidEntity& piece : pieces) {
            const bool positive = side(solidSummary(piece).centroid) > 0.0;
            if (keep == SliceKeep::Both || positive == (keep == SliceKeep::Positive)) {
                kept.push_back(std::move(piece));
            }
        }
        return kept;
    } catch (const Standard_Failure&) {
        return tl::unexpected(SolidProblem::Failed);
    }
}

SolidResult<SolidEntity> filletEdges(const SolidEntity& solid, std::span<const int> edges,
                                     double radius)
{
    if (!(radius > 0.0)) {
        return tl::unexpected(SolidProblem::ZeroSize);
    }
    if (!solid.shape) {
        return tl::unexpected(SolidProblem::Invalid);
    }
    const auto chosen = edgesAt(solid, edges);
    if (!chosen) {
        return tl::unexpected(SolidProblem::Invalid);
    }
    const TopoDS_Solid& shape = solid.shape->solid();
    const auto refused = [&](SolidProblem otherwise) {
        try {
            return tooLarge(shape, *chosen, radius) ? SolidProblem::TooLarge : otherwise;
        } catch (const Standard_Failure&) {
            return otherwise;
        }
    };
    try {
        BRepFilletAPI_MakeFillet maker(shape);
        for (const TopoDS_Edge& edge : *chosen) {
            maker.Add(radius, edge);
        }
        maker.Build();
        if (!maker.IsDone()) {
            return tl::unexpected(refused(SolidProblem::Failed));
        }
        auto out = detail::solidOf(maker.Shape());
        if (!out) {
            return tl::unexpected(refused(out.error()));
        }
        return out;
    } catch (const Standard_Failure&) {
        return tl::unexpected(refused(SolidProblem::Failed));
    }
}

SolidResult<SolidEntity> chamferEdges(const SolidEntity& solid, std::span<const int> edges,
                                      double first, double second)
{
    if (!(first > 0.0) || !(second > 0.0)) {
        return tl::unexpected(SolidProblem::ZeroSize);
    }
    if (!solid.shape) {
        return tl::unexpected(SolidProblem::Invalid);
    }
    const auto chosen = edgesAt(solid, edges);
    if (!chosen) {
        return tl::unexpected(SolidProblem::Invalid);
    }
    const TopoDS_Solid& shape = solid.shape->solid();
    const auto refused = [&](SolidProblem otherwise) {
        try {
            return tooLarge(shape, *chosen, std::max(first, second)) ? SolidProblem::TooLarge
                                                                     : otherwise;
        } catch (const Standard_Failure&) {
            return otherwise;
        }
    };
    try {
        detail::ShapeMap faces;
        TopExp::MapShapes(shape, TopAbs_FACE, faces);
        detail::ShapeAncestors beside;
        TopExp::MapShapesAndAncestors(shape, TopAbs_EDGE, TopAbs_FACE, beside);
        BRepFilletAPI_MakeChamfer maker(shape);
        for (const TopoDS_Edge& edge : *chosen) {
            // The face of lower index beside the edge takes `first`.
            const auto* around = beside.Seek(edge);
            int lowest = 0;
            if (around != nullptr) {
                for (const TopoDS_Shape& face : *around) {
                    const int k = faces.FindIndex(face);
                    lowest = lowest == 0 ? k : std::min(lowest, k);
                }
            }
            if (lowest == 0) {
                return tl::unexpected(SolidProblem::Invalid);
            }
            maker.Add(first, second, edge, TopoDS::Face(faces(lowest)));
        }
        maker.Build();
        if (!maker.IsDone()) {
            return tl::unexpected(refused(SolidProblem::Failed));
        }
        auto out = detail::solidOf(maker.Shape());
        if (!out) {
            return tl::unexpected(refused(out.error()));
        }
        return out;
    } catch (const Standard_Failure&) {
        return tl::unexpected(refused(SolidProblem::Failed));
    }
}

std::vector<int> tangentChain(const SolidEntity& solid, int edge)
{
    if (!solid.shape) {
        return {};
    }
    const std::span<const TopoDS_Edge> all = solid.shape->occtEdges();
    if (edge < 0 || static_cast<std::size_t>(edge) >= all.size()) {
        return {};
    }
    try {
        // The visible edges at each vertex.
        detail::ShapeMap visible;
        for (const TopoDS_Edge& e : all) {
            visible.Add(e);
        }
        detail::ShapeAncestors around;
        TopExp::MapShapesAndAncestors(solid.shape->solid(), TopAbs_VERTEX, TopAbs_EDGE, around);
        std::vector<bool> taken(all.size(), false);
        std::vector<int> pending{edge};
        taken[static_cast<std::size_t>(edge)] = true;
        while (!pending.empty()) {
            const TopoDS_Edge& current = all[static_cast<std::size_t>(pending.back())];
            pending.pop_back();
            for (TopExp_Explorer v(current, TopAbs_VERTEX); v.More(); v.Next()) {
                const TopoDS_Vertex& vertex = TopoDS::Vertex(v.Current());
                const auto* edges = around.Seek(vertex);
                if (edges == nullptr) {
                    continue;
                }
                const Vec3 here = tangentAt(current, vertex);
                int next = -1;
                int count = 0;
                for (const TopoDS_Shape& other : *edges) {
                    const int k = visible.FindIndex(other) - 1;
                    if (k < 0 || other.IsSame(current)) {
                        continue;
                    }
                    const Vec3 there = tangentAt(TopoDS::Edge(other), vertex);
                    if (here.cross(there).norm() <= kTangentAngle && k != next) {
                        next = k; // an edge may be there twice (both its ends)
                        ++count;
                    }
                }
                if (count == 1 && !taken[static_cast<std::size_t>(next)]) {
                    taken[static_cast<std::size_t>(next)] = true;
                    pending.push_back(next);
                }
            }
        }
        std::vector<int> out;
        for (std::size_t k = 0; k < taken.size(); ++k) {
            if (taken[k]) {
                out.push_back(static_cast<int>(k));
            }
        }
        return out;
    } catch (const Standard_Failure&) {
        return {edge};
    }
}

SolidEntity transformed(const SolidEntity& solid, const Eigen::Affine3d& map)
{
    const Eigen::Matrix3d& m = map.linear();
    const Vec3& t = map.translation();
    gp_Trsf trsf;
    // SetValues takes a rotation (or a reflection) times a uniform scale;
    // the caller gives only those (SCALE is uniform).
    trsf.SetValues(m(0, 0), m(0, 1), m(0, 2), t.x(), m(1, 0), m(1, 1), m(1, 2), t.y(), m(2, 0),
                   m(2, 1), m(2, 2), t.z());
    BRepBuilderAPI_Transform maker(solid.shape->solid(), trsf, true);
    const auto result = detail::solidOf(maker.Shape());
    if (!result) {
        throw std::logic_error("transformed: the solid is no longer valid");
    }
    return *result;
}

SolidResult<SolidEntity> makeWedge(const WorkPlane& frame, const Vec3& corner, const Vec3& size,
                                   double tol)
{
    if (!(std::abs(size.x()) > tol) || !(std::abs(size.y()) > tol) || !(std::abs(size.z()) > tol)) {
        return tl::unexpected(SolidProblem::ZeroSize);
    }
    // OpenCASCADE's wedge (ltx = 0) narrows along its Y to an edge at
    // X = 0: its Y is our z (the height), its X our x, and its Z = X x Y our
    // -y; so it is made at the origin of positive sides, then put in place,
    // each axis turned back where its side is negative.
    const double dx = std::abs(size.x()), dy = std::abs(size.y()), dz = std::abs(size.z());
    const gp_Ax2 canonical(gp_Pnt(0.0, dy, 0.0), gp_Dir(0.0, -1.0, 0.0), gp_Dir(1.0, 0.0, 0.0));
    SolidResult<SolidEntity> wedge =
        made([&] { return BRepPrimAPI_MakeWedge(canonical, dx, dz, dy, 0.0).Solid(); });
    if (!wedge) {
        return wedge;
    }
    Eigen::Matrix3d axes;
    axes << std::copysign(1.0, size.x()) * frame.axes.x,
        std::copysign(1.0, size.y()) * frame.axes.y, std::copysign(1.0, size.z()) * frame.axes.z;
    Eigen::Affine3d place = Eigen::Affine3d::Identity();
    place.linear() = axes;
    place.translation() = corner;
    return transformed(*wedge, place);
}

SolidResult<SolidEntity> makeCylinder(const Vec3& base, const Vec3& top, double radius,
                                      const Vec3& xHint, double tol)
{
    const Vec3 axis = top - base;
    if (!(axis.norm() > tol) || !(radius > tol)) {
        return tl::unexpected(SolidProblem::ZeroSize);
    }
    return made([&] {
        return BRepPrimAPI_MakeCylinder(placementOf(base, axis, xHint), radius, axis.norm())
            .Solid();
    });
}

SolidResult<SolidEntity> makeCone(const Vec3& base, const Vec3& top, double baseRadius,
                                  double topRadius, const Vec3& xHint, double tol)
{
    const Vec3 axis = top - base;
    if (!(axis.norm() > tol) || baseRadius < 0.0 || topRadius < 0.0 ||
        !(std::max(baseRadius, topRadius) > tol)) {
        return tl::unexpected(SolidProblem::ZeroSize);
    }
    if (std::abs(baseRadius - topRadius) <= tol) {
        return makeCylinder(base, top, baseRadius, xHint, tol);
    }
    // A radius within the tolerance is the apex.
    const double r1 = baseRadius > tol ? baseRadius : 0.0;
    const double r2 = topRadius > tol ? topRadius : 0.0;
    return made([&] {
        return BRepPrimAPI_MakeCone(placementOf(base, axis, xHint), r1, r2, axis.norm()).Solid();
    });
}

SolidResult<SolidEntity> makeSphere(const WorkPlane& frame, const Vec3& centre, double radius,
                                    double tol)
{
    if (!(radius > tol)) {
        return tl::unexpected(SolidProblem::ZeroSize);
    }
    return made([&] {
        return BRepPrimAPI_MakeSphere(placementOf(centre, frame.axes.z, frame.axes.x), radius)
            .Solid();
    });
}

SolidResult<SolidEntity> makeTorus(const WorkPlane& frame, const Vec3& centre, double radius,
                                   double tubeRadius, double tol)
{
    if (!(radius > tol) || !(tubeRadius > tol)) {
        return tl::unexpected(SolidProblem::ZeroSize);
    }
    if (!(tubeRadius < radius)) {
        return tl::unexpected(SolidProblem::TubeTooLarge);
    }
    return made([&] {
        return BRepPrimAPI_MakeTorus(placementOf(centre, frame.axes.z, frame.axes.x), radius,
                                     tubeRadius)
            .Solid();
    });
}

const Box& solidBox(const SolidEntity& solid)
{
    return solid.shape->box();
}

const Box& solidBox(const SolidShape& shape)
{
    return shape.box();
}

std::span<const EdgeShape> solidEdges(const SolidEntity& solid)
{
    return solid.shape->edges();
}

std::span<const EdgeShape> solidEdges(const SolidShape& shape)
{
    return shape.edges();
}

std::optional<int> nearestEdge(const SolidEntity& solid, const Ray& ray, double radius)
{
    return nearestEdge(*solid.shape, ray, radius);
}

std::optional<int> nearestEdge(const SolidShape& shape, const Ray& ray, double radius)
{
    const Vec3 direction = ray.direction.normalized();
    // Edges as near the line as the best (one behind the other, seen along
    // the ray) go to the one nearer the eye.
    const Box& box = shape.box();
    const double slack = 1e-9 * std::max(1.0, (box.max - box.min).norm());
    std::optional<int> best;
    double bestDistance = radius;
    double bestDepth = 0.0;
    const std::span<const EdgeShape> edges = shape.edges();
    for (std::size_t i = 0; i < edges.size(); ++i) {
        const std::unique_ptr<Curve> curve = curveOf(
            Entity{.id = {},
                   .shape = std::visit([](const auto& e) -> EntityShape { return e; }, edges[i])});
        if (curve == nullptr) {
            continue;
        }
        const Vec3 p = curve->point(pickParameter(*curve, ray, 1e-12 * std::max(1.0, radius)));
        const Vec3 off = p - ray.origin;
        const double depth = off.dot(direction);
        const double distance = (off - depth * direction).norm();
        if (distance > radius) {
            continue;
        }
        if (!best || distance < bestDistance - slack ||
            (distance <= bestDistance + slack && depth < bestDepth)) {
            best = static_cast<int>(i);
            bestDistance = distance;
            bestDepth = depth;
        }
    }
    return best;
}

const SolidMesh& solidMesh(const SolidEntity& solid)
{
    return solid.shape->mesh();
}

const SolidMesh& solidMesh(const SolidShape& shape)
{
    return shape.mesh();
}

void prepareSolids(std::span<const SolidShape* const> shapes, int isolines)
{
    // As below, one shape per task.
    tbb::parallel_for(tbb::blocked_range<std::size_t>(0, shapes.size(), 1),
                      [&](const tbb::blocked_range<std::size_t>& range) {
                          for (std::size_t i = range.begin(); i != range.end(); ++i) {
                              const SolidShape* shape = shapes[i];
                              if (shape == nullptr) {
                                  continue;
                              }
                              static_cast<void>(shape->mesh());
                              static_cast<void>(shape->edges());
                              if (isolines > 0) {
                                  static_cast<void>(solidIsolines(*shape, isolines));
                              }
                          }
                      });
}

void prepareSolids(std::span<const SolidEntity* const> solids, int isolines)
{
    // T38 (design §5.7): one solid per task; each has its own mutex and
    // meshes its own copy of the shape, so the tasks share nothing.
    tbb::parallel_for(tbb::blocked_range<std::size_t>(0, solids.size(), 1),
                      [&](const tbb::blocked_range<std::size_t>& range) {
                          for (std::size_t i = range.begin(); i != range.end(); ++i) {
                              const SolidEntity* solid = solids[i];
                              if (solid == nullptr || !solid->shape) {
                                  continue;
                              }
                              static_cast<void>(solidMesh(*solid));
                              static_cast<void>(solidEdges(*solid));
                              if (isolines > 0) {
                                  static_cast<void>(solidIsolines(*solid, isolines));
                              }
                          }
                      });
}

const SolidSummary& solidSummary(const SolidEntity& solid)
{
    return solid.shape->summary();
}

VolumeProperties volumeProperties(std::span<const SolidEntity> solids, const Ucs& frame)
{
    if (solids.empty()) {
        throw std::invalid_argument("volumeProperties: no solid");
    }
    // About the center of the box of them all (design §5.6).
    Box all = solidBox(solids.front());
    for (const SolidEntity& solid : solids) {
        all.min = all.min.cwiseMin(solidBox(solid).min);
        all.max = all.max.cwiseMax(solidBox(solid).max);
    }
    const Vec3 about = centerOf(all);
    GProp_GProps volume;
    GProp_GProps surface;
    for (const SolidEntity& solid : solids) {
        const Integrals part = integralsOf(solid.shape->solid(), about);
        volume.Add(part.volume);
        surface.Add(part.surface);
    }

    VolumeProperties out;
    out.volume = volume.Mass();
    out.mass = out.volume;
    out.area = surface.Mass();
    // The axes of the frame as the rows of R: local = R (world - origin).
    Eigen::Matrix3d rows;
    rows.row(0) = frame.x.transpose();
    rows.row(1) = frame.y.transpose();
    rows.row(2) = frame.z().transpose();
    const Vec3 centroid = about + vecOf(volume.CentreOfMass());
    out.centroid = rows * (centroid - frame.origin);
    // OpenCASCADE gives the tensor about the centroid, in the WCS axes.
    out.central = rows * matrixOf(volume.MatrixOfInertia()) * rows.transpose();
    out.inertia = shifted(out.central, out.mass, out.centroid);
    for (int i = 0; i < 3; ++i) {
        out.radii[i] = std::sqrt(std::max(out.central(i, i), 0.0) / out.mass);
    }
    const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eigen(out.central);
    // Ascending from Eigen; descending here, keeping a right-handed set.
    out.principal = eigen.eigenvalues().reverse();
    out.directions = eigen.eigenvectors().rowwise().reverse();
    if (out.directions.determinant() < 0.0) {
        out.directions.col(2) = -out.directions.col(2);
    }
    // The box in the frame: the solids brought into it.
    Eigen::Affine3d toLocal = Eigen::Affine3d::Identity();
    toLocal.linear() = rows;
    toLocal.translation() = -(rows * frame.origin);
    bool first = true;
    for (const SolidEntity& solid : solids) {
        const Box local = solidBox(transformed(solid, toLocal));
        out.box.min = first ? local.min : out.box.min.cwiseMin(local.min);
        out.box.max = first ? local.max : out.box.max.cwiseMax(local.max);
        first = false;
    }
    return out;
}

} // namespace fem::geom
