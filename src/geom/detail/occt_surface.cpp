// Feature 027 (design §5.1, §5.2, ADR 0026): the surfaces through
// OpenCASCADE: open shells in the SolidShape of the solids.

#include "detail/solid_shape.hpp"

#include <fem/geom/surface.hpp>

#include <BRepBuilderAPI_Sewing.hxx>
#include <BRepBuilderAPI_Transform.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepGProp.hxx>
#include <BRep_Builder.hxx>
#include <BRep_Tool.hxx>
#include <GProp_GProps.hxx>
#include <Standard_Failure.hxx>
#include <TopAbs_ShapeEnum.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Shape.hxx>
#include <TopoDS_Shell.hxx>
#include <gp_Trsf.hxx>

#include <cstddef>
#include <memory>
#include <optional>
#include <stdexcept>
#include <utility>
#include <vector>

namespace fem::geom {

namespace {

// The one shell of `shape` that holds all of its faces, if there is one.
std::optional<TopoDS_Shell> wholeShell(const TopoDS_Shape& shape, int faces)
{
    if (shape.ShapeType() == TopAbs_FACE) {
        TopoDS_Shell shell;
        BRep_Builder builder;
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

tl::expected<SurfaceProfile, ProfileRefusal> surfaceProfileOf(const EntityShape& /*shape*/,
                                                              double /*tol*/)
{
    return tl::unexpected(ProfileRefusal::NotProfile);
}

SolidResult<SurfaceEntity> extrudeSurface(const SurfaceProfile& /*profile*/, const Vec3& /*vector*/,
                                          double /*tol*/)
{
    return tl::unexpected(SolidProblem::Failed);
}

SolidResult<SurfaceEntity> revolveSurface(const SurfaceProfile& /*profile*/,
                                          const Vec3& /*axisPoint*/, const Vec3& /*axisDirection*/,
                                          double /*angle*/, double /*tol*/)
{
    return tl::unexpected(SolidProblem::Failed);
}

tl::expected<SurfaceEntity, EdgeSurfaceRefusal> edgeSurface(std::span<const EntityShape> curves,
                                                            double /*tol*/)
{
    if (curves.size() != 4) {
        return tl::unexpected(EdgeSurfaceRefusal{.reason = EdgeSurfaceRefusal::Reason::Count});
    }
    return tl::unexpected(EdgeSurfaceRefusal{.reason = EdgeSurfaceRefusal::Reason::Failed});
}

SolidResult<SurfaceEntity> planeSurface(const RegionEntity& /*region*/, double /*tol*/)
{
    return tl::unexpected(SolidProblem::Failed);
}

std::vector<SurfaceEntity> extractFaces(const SolidEntity& /*solid*/,
                                        std::span<const int> /*faces*/)
{
    return {};
}

} // namespace fem::geom
