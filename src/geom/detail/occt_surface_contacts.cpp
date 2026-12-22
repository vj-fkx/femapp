// Feature 027 (design §5.7): the contacts of the surfaces through
// OpenCASCADE (BRepAlgoAPI_Section on the pairs whose boxes touch).

#include "detail/solid_shape.hpp"

#include <fem/geom/box_tree.hpp>
#include <fem/geom/solid.hpp>
#include <fem/geom/surface_contacts.hpp>

#include <BRepAdaptor_Curve.hxx>
#include <BRepAlgoAPI_Common.hxx>
#include <BRepAlgoAPI_Section.hxx>
#include <BRepBuilderAPI_MakeVertex.hxx>
#include <BRepExtrema_DistShapeShape.hxx>
#include <BRepGProp.hxx>
#include <BRep_Builder.hxx>
#include <BRep_Tool.hxx>
#include <GProp_GProps.hxx>
#include <Standard_Failure.hxx>
#include <TopAbs_ShapeEnum.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Compound.hxx>
#include <TopoDS_Shape.hxx>
#include <gp_Pnt.hxx>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <utility>
#include <vector>

namespace fem::geom {

namespace {

// A body taken part in the contacts.
struct Body
{
    EntityId id{};
    const SolidShape* shape = nullptr;
    bool solid = false;    // a swept solid, else a surface
    TopoDS_Compound edges; // all its edges, to tell a contact on them
    std::vector<double> faceAreas;
};

Vec3 vecOf(const gp_Pnt& p)
{
    return {p.X(), p.Y(), p.Z()};
}

TopoDS_Compound edgesOf(const TopoDS_Shape& shape)
{
    TopoDS_Compound compound;
    const BRep_Builder builder;
    builder.MakeCompound(compound);
    for (TopExp_Explorer it(shape, TopAbs_EDGE); it.More(); it.Next()) {
        builder.Add(compound, it.Current());
    }
    return compound;
}

double areaOf(const TopoDS_Shape& shape)
{
    GProp_GProps props;
    BRepGProp::SurfaceProperties(shape, props);
    return props.Mass();
}

// The distance from `p` to the edges of a body.
bool onEdges(const Body& body, const Vec3& p, double tol)
{
    const TopoDS_Shape vertex = BRepBuilderAPI_MakeVertex(gp_Pnt(p.x(), p.y(), p.z())).Vertex();
    const BRepExtrema_DistShapeShape distance(vertex, body.edges);
    return distance.IsDone() && distance.Value() <= tol;
}

// Points of the section of two shapes off the edges of either: the
// middle and the quarters of each curve, and the loose points.
std::optional<Vec3> offEdges(const TopoDS_Shape& section, const Body& a, const Body& b, double tol)
{
    const auto off = [&](const Vec3& p) { return !onEdges(a, p, tol) || !onEdges(b, p, tol); };
    for (TopExp_Explorer it(section, TopAbs_EDGE); it.More(); it.Next()) {
        const TopoDS_Edge& edge = TopoDS::Edge(it.Current());
        if (BRep_Tool::Degenerated(edge)) {
            continue;
        }
        const BRepAdaptor_Curve curve(edge);
        const double first = curve.FirstParameter();
        const double last = curve.LastParameter();
        for (const double f : {0.5, 0.25, 0.75}) {
            const Vec3 p = vecOf(curve.Value(first + (last - first) * f));
            if (off(p)) {
                return p;
            }
        }
    }
    for (TopExp_Explorer it(section, TopAbs_VERTEX, TopAbs_EDGE); it.More(); it.Next()) {
        const Vec3 p = vecOf(BRep_Tool::Pnt(TopoDS::Vertex(it.Current())));
        if (off(p)) {
            return p;
        }
    }
    return std::nullopt;
}

// REQ-027-25: a part of a face shared by two surfaces that is not a whole
// face of both; its centroid.
std::optional<Vec3> overlap(const Body& a, const Body& b, double tol, double diagonal)
{
    BRepAlgoAPI_Common common(a.shape->root(), b.shape->root());
    common.SetFuzzyValue(tol);
    common.Build();
    if (!common.IsDone()) {
        return std::nullopt;
    }
    const auto whole = [](const Body& body, double area) {
        for (const double face : body.faceAreas) {
            if (std::abs(face - area) <= 1e-6 * std::max(face, area)) {
                return true;
            }
        }
        return false;
    };
    for (TopExp_Explorer it(common.Shape(), TopAbs_FACE); it.More(); it.Next()) {
        GProp_GProps props;
        BRepGProp::SurfaceProperties(it.Current(), props);
        const double area = props.Mass();
        if (!(area > tol * diagonal)) {
            continue;
        }
        if (whole(a, area) && whole(b, area)) {
            continue; // the same face, whole: the mesh shares it
        }
        return vecOf(props.CentreOfMass());
    }
    return std::nullopt;
}

} // namespace

std::vector<SurfaceContact> surfaceContacts(const Drawing& drawing,
                                            std::span<const EntityId> surfaces,
                                            std::span<const EntityId> sweptSolids, double tol)
{
    std::vector<Body> bodies;
    const auto take = [&](EntityId id, bool solid) {
        const Entity* entity = drawing.find(id);
        const SolidShape* shape = entity != nullptr ? bodyOf(entity->shape) : nullptr;
        if (shape == nullptr) {
            return;
        }
        Body body{.id = id, .shape = shape, .solid = solid, .edges = {}, .faceAreas = {}};
        body.edges = edgesOf(shape->root());
        for (TopExp_Explorer it(shape->root(), TopAbs_FACE); it.More(); it.Next()) {
            body.faceAreas.push_back(areaOf(it.Current()));
        }
        bodies.push_back(std::move(body));
    };
    std::vector<SurfaceContact> out;
    try {
        for (const EntityId id : surfaces) {
            take(id, false);
        }
        for (const EntityId id : sweptSolids) {
            take(id, true);
        }
        std::vector<Box> boxes;
        boxes.reserve(bodies.size());
        for (const Body& body : bodies) {
            boxes.push_back(grown(solidBox(*body.shape), tol));
        }
        const BoxTree tree(boxes);
        for (const auto& [i, j] : tree.pairs()) {
            const Body& a = bodies[static_cast<std::size_t>(i)];
            const Body& b = bodies[static_cast<std::size_t>(j)];
            if (a.solid && b.solid) {
                continue; // the sweeps are joined by 026
            }
            // The surface first.
            const Body& first = a.solid ? b : a;
            const Body& second = a.solid ? a : b;
            const double diagonal = std::max(
                (boxes[static_cast<std::size_t>(i)].max - boxes[static_cast<std::size_t>(i)].min)
                    .norm(),
                (boxes[static_cast<std::size_t>(j)].max - boxes[static_cast<std::size_t>(j)].min)
                    .norm());
            if (!second.solid) {
                if (const auto at = overlap(first, second, tol, diagonal)) {
                    out.push_back({.first = first.id,
                                   .second = second.id,
                                   .kind = SurfaceContact::Kind::Overlap,
                                   .point = *at});
                    continue;
                }
            }
            BRepAlgoAPI_Section section(first.shape->root(), second.shape->root(), false);
            section.SetFuzzyValue(tol);
            section.Approximation(true);
            section.Build();
            if (!section.IsDone()) {
                continue;
            }
            // On an edge: within the tolerance of the drawing, or of the
            // kernel (the section curves are approximations).
            const double near = std::max(tol, 1e-6 * diagonal);
            if (const auto at = offEdges(section.Shape(), first, second, near)) {
                out.push_back({.first = first.id,
                               .second = second.id,
                               .kind = second.solid ? SurfaceContact::Kind::PartialSolid
                                                    : SurfaceContact::Kind::Crossing,
                               .point = *at});
            }
        }
    } catch (const Standard_Failure&) {
        // What was found so far: a warning less is no wrong mesh.
        return out;
    }
    return out;
}

} // namespace fem::geom
