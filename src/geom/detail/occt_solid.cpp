// Feature 019b (design §5, ADR 0018): the solids through OpenCASCADE.

#include "detail/occt_bridge.hpp"
#include "detail/solid_check.hpp"
#include "detail/solid_shape.hpp"

#include <fem/geom/curve.hpp>
#include <fem/geom/modify.hpp>
#include <fem/geom/plane_frame.hpp>

#include <BRepBndLib.hxx>
#include <BRepBuilderAPI_Copy.hxx>
#include <BRepBuilderAPI_Transform.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepClass3d_SolidClassifier.hxx>
#include <BRepGProp.hxx>
#include <BRepLib_ToolTriangulatedShape.hxx>
#include <BRepMesh_IncrementalMesh.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepPrimAPI_MakeCone.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRepPrimAPI_MakeSphere.hxx>
#include <BRepPrimAPI_MakeTorus.hxx>
#include <BRepPrimAPI_MakeWedge.hxx>
#include <BRep_Tool.hxx>
#include <Bnd_Box.hxx>
#include <GProp_GProps.hxx>
#include <Poly_Triangulation.hxx>
#include <Precision.hxx>
#include <Standard_Failure.hxx>
#include <TopAbs_ShapeEnum.hxx>
#include <TopAbs_State.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopLoc_Location.hxx>
#include <TopoDS.hxx>
#include <gp_Ax2.hxx>
#include <gp_Dir.hxx>
#include <gp_Mat.hxx>
#include <gp_Pnt.hxx>
#include <gp_Trsf.hxx>
#include <gp_Vec.hxx>

#include <Eigen/Eigenvalues>
#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>
#include <utility>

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
// does, the geometry integrated is still far). The centre of mass is relative to `about`; the
// tensor about it is the same either way.
struct Integrals
{
    GProp_GProps volume;
    GProp_GProps surface;
};

Integrals integralsOf(const TopoDS_Shape& shape, const Vec3& about)
{
    gp_Trsf toward;
    toward.SetTranslation(gp_Vec(-about.x(), -about.y(), -about.z()));
    // A copy of the geometry (a location alone leaves it far).
    const TopoDS_Shape moved = BRepBuilderAPI_Transform(shape, toward, true).Shape();
    Integrals out;
    BRepGProp::VolumeProperties(moved, out.volume, kIntegration, true);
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

Vec3 centerOf(const Box& box)
{
    return (box.min + box.max) / 2.0;
}

} // namespace

const SolidSummary& SolidShape::summary() const
{
    const Box around = box();
    const std::scoped_lock lock(m_mutex);
    if (!m_summary) {
        const Integrals integrals = integralsOf(m_solid, centerOf(around));
        detail::ShapeMap faces;
        TopExp::MapShapes(m_solid, TopAbs_FACE, faces);
        m_summary =
            SolidSummary{.volume = integrals.volume.Mass(),
                         .area = integrals.surface.Mass(),
                         .faces = faces.Extent(),
                         .centroid = centerOf(around) + vecOf(integrals.volume.CentreOfMass())};
    }
    return *m_summary;
}

void SolidShape::makeEdges() const
{
    // Design §5.1: in the order of the indexed map; no degenerate edge (a
    // pole) and no seam (an edge closing a face on itself).
    detail::ShapeMap edges;
    TopExp::MapShapes(m_solid, TopAbs_EDGE, edges);
    detail::ShapeAncestors faces;
    TopExp::MapShapesAndAncestors(m_solid, TopAbs_EDGE, TopAbs_FACE, faces);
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
    const TopoDS_Shape copy = BRepBuilderAPI_Copy(m_solid, true, false).Shape();
    constexpr double kDeflection = 1e-3; // relative to the size of each face
    constexpr double kAngle = 0.2;       // radians
    const BRepMesh_IncrementalMesh mesher(copy, kDeflection, true, kAngle, false);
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
        BRepBndLib::AddOptimal(m_solid, bounds, false, false);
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
    for (TopExp_Explorer it(solid.shape->solid(), TopAbs_FACE); it.More(); it.Next()) {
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

std::span<const EdgeShape> solidEdges(const SolidEntity& solid)
{
    return solid.shape->edges();
}

std::optional<int> nearestEdge(const SolidEntity& solid, const Ray& ray, double radius)
{
    const Vec3 direction = ray.direction.normalized();
    std::optional<int> best;
    double bestDistance = radius;
    const std::span<const EdgeShape> edges = solidEdges(solid);
    for (std::size_t i = 0; i < edges.size(); ++i) {
        const std::unique_ptr<Curve> curve = curveOf(
            Entity{.id = {},
                   .shape = std::visit([](const auto& e) -> EntityShape { return e; }, edges[i])});
        if (curve == nullptr) {
            continue;
        }
        const Vec3 p = curve->point(pickParameter(*curve, ray, 1e-12 * std::max(1.0, radius)));
        const Vec3 off = p - ray.origin;
        const double distance = (off - off.dot(direction) * direction).norm();
        if (distance <= bestDistance) {
            bestDistance = distance;
            best = static_cast<int>(i);
        }
    }
    return best;
}

const SolidMesh& solidMesh(const SolidEntity& solid)
{
    return solid.shape->mesh();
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
