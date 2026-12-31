#include "detail/check.hpp"

#include <fem/core/element_type.hpp>
#include <fem/core/mesh_surface.hpp>
#include <fem/core/static_analysis.hpp>
#include <fem/geom/curve.hpp>
#include <fem/geom/curve_algorithms.hpp>
#include <fem/geom/face_geometry.hpp>
#include <fem/geom/region.hpp>
#include <fem/geom/sweep.hpp>
#include <fem/setup/build.hpp>

#include <algorithm>
#include <array>
#include <cstddef>
#include <iterator>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <tuple>
#include <type_traits>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <variant>

namespace fem::setup {

namespace {

std::string idText(geom::EntityId id)
{
    return std::to_string(static_cast<std::uint64_t>(id));
}

// REQ-024-10: "region/loop/edge", the detail of an issue on a region edge.
std::string edgeText(const RegionEdgeTarget& t)
{
    return idText(t.region) + '/' + std::to_string(t.loop) + '/' + std::to_string(t.edge);
}

using EdgeKey = std::tuple<std::uint64_t, int, int>;

EdgeKey keyOf(const RegionEdgeTarget& t)
{
    return {static_cast<std::uint64_t>(t.region), t.loop, t.edge};
}

// REQ-024-10: the edge `t` of its region in `drawing`; null when the region
// has no such loop or edge (or is not a region).
const geom::RegionEdge* regionEdgeOf(const geom::Drawing& drawing, const RegionEdgeTarget& t)
{
    const geom::Entity* entity = drawing.find(t.region);
    const auto* region =
        entity != nullptr ? std::get_if<geom::RegionEntity>(&entity->shape) : nullptr;
    if (region == nullptr || t.loop < 0 ||
        static_cast<std::size_t>(t.loop) >= region->loops.size()) {
        return nullptr;
    }
    const geom::RegionLoop& loop = region->loops[static_cast<std::size_t>(t.loop)];
    if (t.edge < 0 || static_cast<std::size_t>(t.edge) >= loop.size()) {
        return nullptr;
    }
    return &loop[static_cast<std::size_t>(t.edge)];
}

// REQ-026-05: the region with a sweep of `entity`, or null.
const geom::RegionEntity* sweptRegionOf(const geom::Entity& entity)
{
    const auto* region = std::get_if<geom::RegionEntity>(&entity.shape);
    return region != nullptr && region->mesh.sweep ? region : nullptr;
}

// REQ-026-20: whether MESH gives 3D elements for `entity`.
bool isVolume(const geom::Entity& entity)
{
    return std::holds_alternative<geom::SolidEntity>(entity.shape) ||
           sweptRegionOf(entity) != nullptr;
}

// REQ-027-28: whether MESH gives surface elements for `entity` (a surface,
// or a solid whose mesh type is Surface), which only shells use.
bool isSurfaceBody(const geom::Entity& entity)
{
    if (const auto* solid = std::get_if<geom::SolidEntity>(&entity.shape)) {
        return solid->mesh.kind == geom::SolidMeshKind::Surface;
    }
    return geom::isSurface(entity);
}

// REQ-026-22, REQ-035-04: whether a solid, a surface or a swept region has
// the face `face` (as geom::SweepShape numbers those of the last); no other
// entity has any.
bool hasSolidFace(const geom::Entity& entity, int face)
{
    if (face < 0) {
        return false;
    }
    if (const auto* solid = std::get_if<geom::SolidEntity>(&entity.shape)) {
        return face < geom::solidFaceCount(*solid);
    }
    if (const auto* surface = std::get_if<geom::SurfaceEntity>(&entity.shape)) {
        return static_cast<std::size_t>(face) < geom::shellTopology(*surface).faces.size();
    }
    const geom::RegionEntity* region = sweptRegionOf(entity);
    if (region == nullptr) {
        return false;
    }
    if (face < 2) {
        // The start and the end, which a full turn does not have.
        // NOLINTNEXTLINE(bugprone-unchecked-optional-access): a swept region has one.
        const geom::RegionSweep& sweep = *region->mesh.sweep;
        const geom::SweepShape shape{.kind = sweep.kind, .angle = sweep.angle};
        return !shape.fullTurn();
    }
    std::size_t edges = 0;
    for (const geom::RegionLoop& loop : region->loops) {
        edges += loop.size();
    }
    return static_cast<std::size_t>(face) - 2 < edges;
}

// REQ-035-06: whether a surface, or a solid meshed as one, has the edge
// `edge` of geom::shellTopology; a pole is none.
bool hasSurfaceEdge(const geom::Entity& entity, int edge)
{
    if (edge < 0 || !isSurfaceBody(entity)) {
        return false;
    }
    const auto* solid = std::get_if<geom::SolidEntity>(&entity.shape);
    const geom::ShellTopology& shell =
        solid != nullptr ? geom::shellTopology(*solid)
                         : geom::shellTopology(std::get<geom::SurfaceEntity>(entity.shape));
    const auto e = static_cast<std::size_t>(edge);
    return e < shell.edges.size() && !shell.edges[e].degenerate;
}

// "<id>" for a lost edge, else "<id>:<edge>".
std::string surfaceEdgeText(const SurfaceEdgeTarget& t)
{
    return t.edge < 0 ? idText(t.surface) : idText(t.surface) + ':' + std::to_string(t.edge);
}

// "<id>" for a lost face, else "<id>:<face>": the detail of UnknownSolidFace.
std::string solidFaceText(const SolidFaceTarget& t)
{
    return t.face < 0 ? idText(t.solid) : idText(t.solid) + ':' + std::to_string(t.face);
}

// A side of a 2D element on the border of its region: side `side` runs
// from the vertex a to b (design §5.4).
struct BorderSide
{
    core::ElementIndex element = 0;
    int side = 0;
    core::NodeIndex a = 0;
    core::NodeIndex b = 0;
};

// REQ-035-04, 05: a side of a shell on an edge; `along`: it runs, from a to
// b, in the direction of the edge.
struct ShellSide
{
    BorderSide side;
    bool along = true;
};

// REQ-024-10: a region edge resolved on the mesh: its nodes, and the sides
// of the region's 2D elements with both vertices on it.
struct ResolvedEdge
{
    const geom::RegionEdge* edge = nullptr;
    const std::vector<core::NodeIndex>* nodes = nullptr;
    std::vector<BorderSide> sides;
};

// REQ-024-11 (design §5.4): the fraction s in [0, 1] of the arc length of
// the edge at the projection of a point, from the start of the edge in loop
// order.
class EdgeFractions
{
public:
    EdgeFractions(const geom::RegionEdge& edge, double tolerance)
        : m_curve(geom::curveOf(geom::Entity{.id = {}, .shape = geom::edgeShape(edge)}))
        , m_reversed(edge.reversed)
        , m_tolerance(tolerance)
    {
        if (m_curve != nullptr) {
            m_length = geom::length(*m_curve);
        }
    }

    [[nodiscard]] double at(const geom::Vec3& p) const
    {
        if (m_curve == nullptr || !(m_length > 0.0)) {
            return 0.0;
        }
        const geom::CurveProjection on = geom::closestPoint(*m_curve, p, m_tolerance);
        const double s =
            std::clamp(geom::length(*m_curve, m_curve->domain().t0, on.t) / m_length, 0.0, 1.0);
        return m_reversed ? 1.0 - s : s;
    }

    // REQ-035-04: whether the chord from a to b runs in the direction of the
    // edge, in loop order.
    [[nodiscard]] bool along(const geom::Vec3& a, const geom::Vec3& b) const
    {
        if (m_curve == nullptr) {
            return true;
        }
        const geom::CurveProjection on = geom::closestPoint(*m_curve, 0.5 * (a + b), m_tolerance);
        const bool same = m_curve->derivatives(on.t).first.dot(b - a) >= 0.0;
        return same != m_reversed;
    }

private:
    std::unique_ptr<geom::Curve> m_curve;
    bool m_reversed = false;
    double m_tolerance = 0.0;
    double m_length = 0.0;
};

// The mesh read through the map of 009 (design §5.4, step 2): the
// elements and the nodes of each entity, by external id, made once.
class MeshIndex
{
public:
    explicit MeshIndex(const MeshContext& context)
        : m_context(context)
    {
        const core::Mesh& mesh = *context.mesh;
        if (context.map) {
            const auto& elements = context.map->elements;
            for (std::size_t e = 0; e < elements.size(); ++e) {
                m_elements[static_cast<std::uint64_t>(elements[e].entity)].push_back(
                    mesh.elementId(static_cast<core::ElementIndex>(e)));
            }
            const auto& nodes = context.map->nodes;
            for (std::size_t n = 0; n < nodes.size(); ++n) {
                for (const geom::EntityId entity : nodes[n].entities) {
                    m_nodes[static_cast<std::uint64_t>(entity)].push_back(
                        mesh.nodeId(static_cast<core::NodeIndex>(n)));
                }
            }
            // REQ-024-10: the nodes of each region edge.
            const auto& borders = context.map->borders;
            for (std::size_t n = 0; n < borders.size(); ++n) {
                for (const mesher::BorderOrigin& b : borders[n]) {
                    if (b.edge >= 0) {
                        auto& list =
                            m_edgeNodes[{static_cast<std::uint64_t>(b.region), b.loop, b.edge}];
                        if (list.empty() || list.back() != static_cast<core::NodeIndex>(n)) {
                            list.push_back(static_cast<core::NodeIndex>(n));
                        }
                    }
                }
            }
            // REQ-026-22: the element faces of each face of a solid.
            for (const mesher::SolidFaceOrigin& f : context.map->solidFaces) {
                if (!f.faces.empty()) {
                    m_solidFaces[{static_cast<std::uint64_t>(f.solid), f.face}] = &f.faces;
                }
            }
            // REQ-035-04, 06: the elements of the faces and the nodes of the
            // edges of surfaces.
            for (const mesher::SurfaceFaceOrigin& f : context.map->surfaceFaces) {
                m_surfaceFaces[{static_cast<std::uint64_t>(f.entity), f.face}] = &f.elements;
            }
            for (const mesher::SurfaceEdgeOrigin& e : context.map->surfaceEdges) {
                m_surfaceEdges[{static_cast<std::uint64_t>(e.entity), e.edge}] = &e.nodes;
                m_onSurfaceEdge.insert(e.nodes.begin(), e.nodes.end());
            }
        }
    }

    [[nodiscard]] const core::Mesh& mesh() const { return *m_context.mesh; }
    [[nodiscard]] bool hasMap() const { return m_context.map != nullptr; }
    [[nodiscard]] const mesher::LineMeshMap* map() const { return m_context.map.get(); }
    // REQ-025-07: whether the mesh has 3D elements.
    [[nodiscard]] bool hasSolids() const { return m_context.mesh->dimension() == 3; }

    // REQ-025-09, 10 (design §5.3): the faces of the 3D elements by their
    // vertices, made once, when first needed.
    [[nodiscard]] const core::FaceIndex& faceIndex() const
    {
        if (!m_faces) {
            m_faces = std::make_unique<core::FaceIndex>(*m_context.mesh);
        }
        return *m_faces;
    }
    [[nodiscard]] std::uint64_t generation() const { return m_context.generation; }

    [[nodiscard]] const std::vector<core::ExternalId>* elementsOf(geom::EntityId id) const
    {
        const auto it = m_elements.find(static_cast<std::uint64_t>(id));
        return it == m_elements.end() ? nullptr : &it->second;
    }

    [[nodiscard]] const std::vector<core::ExternalId>* nodesOf(geom::EntityId id) const
    {
        const auto it = m_nodes.find(static_cast<std::uint64_t>(id));
        return it == m_nodes.end() ? nullptr : &it->second;
    }

    // REQ-024-10: the nodes (indices, ascending) of a region edge, or null.
    [[nodiscard]] const std::vector<core::NodeIndex>* nodesOf(const RegionEdgeTarget& t) const
    {
        const auto it = m_edgeNodes.find(keyOf(t));
        return it == m_edgeNodes.end() ? nullptr : &it->second;
    }

    // REQ-026-22: the element faces on a face of a solid, or null.
    [[nodiscard]] const std::vector<core::FaceRef>* facesOf(const SolidFaceTarget& t) const
    {
        const auto it = m_solidFaces.find({static_cast<std::uint64_t>(t.solid), t.face});
        return it == m_solidFaces.end() ? nullptr : it->second;
    }

    // REQ-035-04: the elements on a face of a surface, or null.
    [[nodiscard]] const std::vector<core::ElementIndex>*
    elementsOfFace(const SolidFaceTarget& t) const
    {
        const auto it = m_surfaceFaces.find({static_cast<std::uint64_t>(t.solid), t.face});
        return it == m_surfaceFaces.end() ? nullptr : it->second;
    }

    // REQ-035-06: the nodes of an edge of a surface, in order, or null.
    [[nodiscard]] const std::vector<core::NodeIndex>* nodesOf(const SurfaceEdgeTarget& t) const
    {
        const auto it = m_surfaceEdges.find({static_cast<std::uint64_t>(t.surface), t.edge});
        return it == m_surfaceEdges.end() ? nullptr : it->second;
    }

    // Whether some face of the solid is in the mesh.
    [[nodiscard]] bool hasFacesOf(geom::EntityId solid) const
    {
        const auto key = static_cast<std::uint64_t>(solid);
        const auto it = m_solidFaces.lower_bound({key, 0});
        return it != m_solidFaces.end() && it->first.first == key;
    }

    // REQ-026-24: why the mesher left the solid out, if it did.
    [[nodiscard]] std::optional<mesher::SweepLeftOut> leftOut(geom::EntityId solid) const
    {
        if (m_context.map) {
            for (const auto& [id, reason] : m_context.map->solidsLeftOut) {
                if (id == solid) {
                    return reason;
                }
            }
        }
        return std::nullopt;
    }

    // Whether node n lies on a region border or on an edge of a surface.
    [[nodiscard]] bool onBorder(core::NodeIndex n) const
    {
        if (!m_context.map) {
            return false;
        }
        const auto& borders = m_context.map->borders;
        return (static_cast<std::size_t>(n) < borders.size() &&
                !borders[static_cast<std::size_t>(n)].empty()) ||
               m_onSurfaceEdge.contains(n);
    }

    // REQ-024-10: the sides of the 2D elements of `region` that no other of
    // its elements shares (its border), made once per region.
    [[nodiscard]] const std::vector<BorderSide>& borderSides(geom::EntityId region) const
    {
        const auto key = static_cast<std::uint64_t>(region);
        if (const auto it = m_borderSides.find(key); it != m_borderSides.end()) {
            return it->second;
        }
        std::vector<BorderSide> sides;
        std::map<std::pair<core::NodeIndex, core::NodeIndex>, int> uses;
        const core::Mesh& mesh = *m_context.mesh;
        if (const auto* ids = elementsOf(region)) {
            for (const core::ExternalId id : *ids) {
                const auto e = mesh.findElement(id);
                if (!e) {
                    continue;
                }
                const core::ElementTypeInfo& info = core::elementTypeInfo(mesh.elementType(*e));
                if (info.dimension != 2) {
                    continue;
                }
                const auto nodes = mesh.elementNodes(*e);
                const int n = info.vertexCount;
                for (int k = 0; k < n; ++k) {
                    const core::NodeIndex a = nodes[static_cast<std::size_t>(k)];
                    const core::NodeIndex b = nodes[static_cast<std::size_t>((k + 1) % n)];
                    sides.push_back({.element = *e, .side = k, .a = a, .b = b});
                    ++uses[std::minmax(a, b)];
                }
            }
        }
        std::erase_if(sides, [&](const BorderSide& s) { return uses[std::minmax(s.a, s.b)] != 1; });
        return m_borderSides.emplace(key, std::move(sides)).first->second;
    }

private:
    const MeshContext& m_context;
    mutable std::unique_ptr<core::FaceIndex> m_faces;
    std::map<EdgeKey, std::vector<core::NodeIndex>> m_edgeNodes;
    // By solid and face; the lists are those of the map.
    std::map<std::pair<std::uint64_t, int>, const std::vector<core::FaceRef>*> m_solidFaces;
    std::map<std::pair<std::uint64_t, int>, const std::vector<core::ElementIndex>*> m_surfaceFaces;
    std::map<std::pair<std::uint64_t, int>, const std::vector<core::NodeIndex>*> m_surfaceEdges;
    std::unordered_set<core::NodeIndex> m_onSurfaceEdge;
    mutable std::unordered_map<std::uint64_t, std::vector<BorderSide>> m_borderSides;
    std::unordered_map<std::uint64_t, std::vector<core::ExternalId>> m_elements;
    std::unordered_map<std::uint64_t, std::vector<core::ExternalId>> m_nodes;
};

// REQ-026-25: what the elements are for: the 2D items (a plane assignment, a
// plane initial strain) have no effect on a swept region. REQ-035-03, 04:
// what makes shells takes the elements of surfaces, and what acts on shells
// (a temperature) those that have one; the others take none of them.
enum class Use : std::uint8_t { Any, Plane, OnShells, MakesShells };

// REQ-025-09, REQ-035-04: the faces of an item: those of 3D elements, and
// shells, each once.
struct ResolvedFaces
{
    std::vector<core::ElementFace> faces;
    std::vector<core::ExternalId> shells;
};

// The targets of an item resolved on the mesh; invalid parts give issues.
class Resolver
{
public:
    Resolver(const geom::Drawing& drawing, const MeshIndex& index, std::vector<BuildIssue>& issues)
        : m_drawing(drawing)
        , m_index(index)
        , m_issues(issues)
    {
        // REQ-027-28: the elements of surfaces and of solids meshed as
        // surfaces, with their entity.
        if (const mesher::LineMeshMap* map = index.map()) {
            std::unordered_map<std::uint64_t, bool> surface;
            const core::Mesh& mesh = index.mesh();
            const std::size_t count =
                std::min(map->elements.size(), static_cast<std::size_t>(mesh.elementCount()));
            for (std::size_t e = 0; e < count; ++e) {
                const geom::EntityId id = map->elements[e].entity;
                auto [it, added] = surface.try_emplace(static_cast<std::uint64_t>(id), false);
                if (added) {
                    const geom::Entity* drawn = drawing.find(id);
                    it->second = drawn != nullptr && isSurfaceBody(*drawn);
                }
                if (it->second) {
                    m_surfaceElements.emplace(mesh.elementId(static_cast<core::ElementIndex>(e)),
                                              id);
                }
            }
        }
    }

    // REQ-027-28: the elements of surfaces (and of solids meshed as
    // surfaces), by external id, with their entity.
    [[nodiscard]] const std::unordered_map<core::ExternalId, geom::EntityId>&
    surfaceElements() const
    {
        return m_surfaceElements;
    }

    // REQ-035-03, 13: the elements with a shell assignment (those of
    // dimension 2), known before any other item is resolved.
    void setShells(const std::set<core::ExternalId>& elements)
    {
        const core::Mesh& mesh = m_index.mesh();
        for (const core::ExternalId id : elements) {
            const auto e = mesh.findElement(id);
            if (!e || core::elementTypeInfo(mesh.elementType(*e)).dimension != 2) {
                continue;
            }
            m_shells.insert(id);
            if (const auto it = m_surfaceElements.find(id); it != m_surfaceElements.end()) {
                m_shellSurfaces.insert(static_cast<std::uint64_t>(it->second));
            }
        }
    }

    [[nodiscard]] bool isShell(core::ExternalId element) const
    {
        return m_shells.contains(element);
    }

    // The external ids of the elements of `targets`; empty when nothing of
    // them could be found (issues given).
    [[nodiscard]] std::vector<core::ExternalId> elements(const Targets& targets, ItemId item,
                                                         Use use = Use::Any) const
    {
        std::set<core::ExternalId> out;
        for (const geom::EntityId e : targets.entities) {
            if ((use == Use::Plane || use == Use::MakesShells) && ignored(e, item)) {
                continue;
            }
            if (const geom::Entity* drawn = m_drawing.find(e);
                (use == Use::OnShells || use == Use::MakesShells) && drawn != nullptr &&
                isSurfaceBody(*drawn)) {
                const auto found = ofSurface(e, item, use == Use::MakesShells);
                out.insert(found.begin(), found.end());
                continue;
            }
            if (const auto* found = entity(e, item, false)) {
                out.insert(found->begin(), found->end());
            }
        }
        for (const GroupTarget& g : targets.groups) {
            if (const core::Group* group = this->group(g, item)) {
                for (const core::ElementIndex e : group->elements) {
                    out.insert(m_index.mesh().elementId(e));
                }
            }
        }
        if (!targets.elements.empty() && fresh(targets, item)) {
            for (const core::ExternalId id : targets.elements) {
                if (m_index.mesh().findElement(id)) {
                    out.insert(id);
                } else {
                    issue(IssueKind::MissingElement, item, std::to_string(id));
                }
            }
        }
        // REQ-027-28: the elements of surfaces (through groups or picked)
        // take nothing but shells and what acts on them.
        if (!m_surfaceElements.empty() && use != Use::MakesShells) {
            std::erase_if(out, [&](core::ExternalId id) {
                const auto it = m_surfaceElements.find(id);
                if (it == m_surfaceElements.end() || (use == Use::OnShells && isShell(id))) {
                    return false;
                }
                refuseSurface(it->second, item);
                return true;
            });
        }
        return {out.begin(), out.end()};
    }

    // The external ids of the nodes of `targets`: the nodes of entities
    // (a point's, or all of a line's; of a solid, those of its elements), of
    // groups, of picked elements, and the picked nodes.
    [[nodiscard]] std::vector<core::ExternalId> nodes(const Targets& targets, ItemId item) const
    {
        std::set<core::ExternalId> out;
        const core::Mesh& mesh = m_index.mesh();
        for (const geom::EntityId e : targets.entities) {
            const geom::Entity* drawn = m_drawing.find(e);
            // REQ-035-06: the nodes of the shells of a surface.
            if (drawn != nullptr && isSurfaceBody(*drawn) && hasShells(e)) {
                addNodes(ofSurface(e, item, false), out);
                continue;
            }
            // REQ-026-20
            if (drawn != nullptr && isVolume(*drawn)) {
                if (const auto* elements = entity(e, item, false)) {
                    for (const core::ExternalId id : *elements) {
                        // NOLINTNEXTLINE(bugprone-unchecked-optional-access): it is in the mesh.
                        for (const core::NodeIndex n : mesh.elementNodes(*mesh.findElement(id))) {
                            out.insert(mesh.nodeId(n));
                        }
                    }
                }
                continue;
            }
            if (const auto* found = entity(e, item, true)) {
                out.insert(found->begin(), found->end());
            }
        }
        for (const GroupTarget& g : targets.groups) {
            if (const core::Group* group = this->group(g, item)) {
                for (const core::NodeIndex n : mesh.groupNodes(*group)) {
                    out.insert(mesh.nodeId(n));
                }
            }
        }
        if ((!targets.elements.empty() || !targets.nodes.empty()) && fresh(targets, item)) {
            for (const core::ExternalId id : targets.elements) {
                if (const auto e = mesh.findElement(id)) {
                    for (const core::NodeIndex n : mesh.elementNodes(*e)) {
                        out.insert(mesh.nodeId(n));
                    }
                } else {
                    issue(IssueKind::MissingElement, item, std::to_string(id));
                }
            }
            for (const core::ExternalId id : targets.nodes) {
                if (mesh.findNode(id)) {
                    out.insert(id);
                } else {
                    issue(IssueKind::MissingNode, item, std::to_string(id));
                }
            }
        }
        // REQ-024-10: the nodes of region edges.
        for (const RegionEdgeTarget& t : targets.regionEdges) {
            if (const auto* nodes = edgeNodes(t, item)) {
                for (const core::NodeIndex n : *nodes) {
                    out.insert(mesh.nodeId(n));
                }
            }
        }
        // REQ-025-12 (design §5.3): the nodes of picked faces (the nodes of
        // surface groups are those of their 2D elements, above), and of the
        // faces of solids (REQ-026-22); REQ-028-06: with the middle nodes of
        // the quadratic faces.
        std::vector<core::ExternalId> shells;
        for (const core::FaceRef& face : chosenFaces(targets, item, shells)) {
            const auto nodes = mesh.elementNodes(face.element);
            for (const std::uint8_t k :
                 core::localFaceNodes(mesh.elementType(face.element), face.face)) {
                out.insert(mesh.nodeId(nodes[k]));
            }
        }
        // REQ-035-06: those of the faces and of the edges of surfaces.
        addNodes(shells, out);
        for (const SurfaceEdgeTarget& t : targets.surfaceEdges) {
            if (const auto* nodes = edgeNodes(t, item)) {
                for (const core::NodeIndex n : *nodes) {
                    if (onShell(n)) {
                        out.insert(mesh.nodeId(n));
                    }
                }
            }
        }
        return {out.begin(), out.end()};
    }

    // REQ-025-09, 10 (design §5.3): the faces of 3D elements of `targets`,
    // each once: the picked faces, those on the faces of solids (REQ-026-22)
    // and those matched by the 2D elements of surface groups (groups of
    // dimension 2); the elements of a group that
    // match no face give an UnmatchedFaces warning with their count.
    // REQ-035-04, 05: and the shells among the elements of the groups and on
    // the faces of surfaces and, when `whole`, those of the entities (regions,
    // surfaces) and the picked ones.
    [[nodiscard]] ResolvedFaces faces(const Targets& targets, ItemId item, bool whole) const
    {
        const core::Mesh& mesh = m_index.mesh();
        ResolvedFaces resolved;
        std::vector<core::ElementFace>& out = resolved.faces;
        std::set<core::ExternalId> shells;
        std::set<std::pair<core::ExternalId, int>> seen;
        const auto add = [&](const core::FaceRef& face) {
            const core::ElementFace f{.element = mesh.elementId(face.element), .face = face.face};
            if (seen.insert({f.element, f.face}).second) {
                out.push_back(f);
            }
        };
        for (const GroupTarget& g : targets.groups) {
            if (g.dimension != 2) {
                continue;
            }
            const core::Group* group = this->group(g, item);
            if (group == nullptr) {
                continue;
            }
            std::size_t unmatched = 0;
            for (const core::ElementIndex e : group->elements) {
                const core::ElementTypeInfo& info = core::elementTypeInfo(mesh.elementType(e));
                if (info.dimension != 2) {
                    continue;
                }
                if (isShell(mesh.elementId(e))) {
                    shells.insert(mesh.elementId(e));
                    continue;
                }
                const auto vertices =
                    mesh.elementNodes(e).first(static_cast<std::size_t>(info.vertexCount));
                if (const auto face = m_index.faceIndex().find(vertices)) {
                    add(*face);
                } else {
                    ++unmatched;
                }
            }
            if (unmatched > 0) {
                issue(IssueKind::UnmatchedFaces, item, std::to_string(unmatched) + ':' + g.name,
                      Severity::Warning);
            }
        }
        std::vector<core::ExternalId> onFaces;
        for (const core::FaceRef& face : chosenFaces(targets, item, onFaces)) {
            add(face);
        }
        shells.insert(onFaces.begin(), onFaces.end());
        if (whole) {
            wholeShells(targets, item, shells);
        }
        resolved.shells.assign(shells.begin(), shells.end());
        return resolved;
    }

    // REQ-024-10 (design §5.4): the nodes of a region edge on this mesh;
    // null with an issue (MissingEntity, UnknownEdge, EntityNotMeshed, or
    // the IgnoredBySweep warning of REQ-026-25).
    [[nodiscard]] const std::vector<core::NodeIndex>* edgeNodes(const RegionEdgeTarget& t,
                                                                ItemId item) const
    {
        if (m_drawing.find(t.region) == nullptr) {
            issue(IssueKind::MissingEntity, item, idText(t.region));
            return nullptr;
        }
        if (ignored(t.region, item)) {
            return nullptr;
        }
        if (regionEdgeOf(m_drawing, t) == nullptr) {
            issue(IssueKind::UnknownEdge, item, edgeText(t));
            return nullptr;
        }
        const auto* nodes = m_index.hasMap() ? m_index.nodesOf(t) : nullptr;
        if (nodes == nullptr || nodes->empty()) {
            issue(IssueKind::EntityNotMeshed, item, edgeText(t));
            return nullptr;
        }
        return nodes;
    }

    // REQ-024-10: the edge with the border sides of the region's elements
    // whose two vertices are on it; none (with an issue) when it cannot be.
    [[nodiscard]] std::optional<ResolvedEdge> edgeSides(const RegionEdgeTarget& t,
                                                        ItemId item) const
    {
        const auto* nodes = edgeNodes(t, item);
        if (nodes == nullptr) {
            return std::nullopt;
        }
        ResolvedEdge out{.edge = regionEdgeOf(m_drawing, t), .nodes = nodes, .sides = {}};
        const auto on = [nodes](core::NodeIndex n) {
            return std::ranges::binary_search(*nodes, n);
        };
        for (const BorderSide& s : m_index.borderSides(t.region)) {
            if (on(s.a) && on(s.b)) {
                out.sides.push_back(s);
            }
        }
        if (out.sides.empty()) {
            issue(IssueKind::EntityNotMeshed, item, edgeText(t));
            return std::nullopt;
        }
        return out;
    }

    // REQ-035-06: the nodes of an edge of a surface with shells on this mesh,
    // in order; null with an issue.
    [[nodiscard]] const std::vector<core::NodeIndex>* edgeNodes(const SurfaceEdgeTarget& t,
                                                                ItemId item) const
    {
        const geom::Entity* drawn = m_drawing.find(t.surface);
        if (drawn == nullptr) {
            issueOnce(IssueKind::MissingEntity, item, idText(t.surface));
            return nullptr;
        }
        if (!hasSurfaceEdge(*drawn, t.edge)) {
            issueOnce(IssueKind::UnknownSurfaceEdge, item, surfaceEdgeText(t));
            return nullptr;
        }
        const auto* nodes = m_index.hasMap() ? m_index.nodesOf(t) : nullptr;
        if (nodes == nullptr || nodes->empty()) {
            issueOnce(IssueKind::EntityNotMeshed, item, idText(t.surface));
            return nullptr;
        }
        if (!hasShells(t.surface)) {
            refuseSurface(t.surface, item);
            return nullptr;
        }
        return nodes;
    }

    // REQ-035-04 (design 035 §4.4): the sides of the surface's shells on one
    // of its edges, in order along it; of two shells with the same side, the
    // one of the lower index has it.
    [[nodiscard]] std::vector<ShellSide> shellSides(const SurfaceEdgeTarget& t, ItemId item) const
    {
        std::vector<ShellSide> out;
        const auto* nodes = edgeNodes(t, item);
        if (nodes == nullptr) {
            return out;
        }
        const auto& sides = sidesOfShells(t.surface);
        for (std::size_t k = 0; k + 1 < nodes->size(); ++k) {
            // The vertices are next to each other, or (with quadratic
            // elements, which the core refuses) have a middle node between.
            for (const std::size_t step : {std::size_t{1}, std::size_t{2}}) {
                if (k + step >= nodes->size()) {
                    break;
                }
                const core::NodeIndex a = (*nodes)[k];
                const auto found = sides.find(std::minmax(a, (*nodes)[k + step]));
                if (found != sides.end()) {
                    out.push_back({.side = found->second, .along = found->second.a == a});
                    break;
                }
            }
        }
        return out;
    }

    // An issue that an item gives once, however many of its targets have it.
    void issueOnce(IssueKind kind, ItemId item, const std::string& detail,
                   Severity severity = Severity::Error) const
    {
        if (m_given.insert({kind, item, detail}).second) {
            issue(kind, item, detail, severity);
        }
    }

    [[nodiscard]] double tolerance() const { return m_drawing.tolerance(); }

    void issue(IssueKind kind, std::optional<ItemId> item, std::string detail,
               Severity severity = Severity::Error) const
    {
        m_issues.push_back(
            {.severity = severity, .kind = kind, .item = item, .detail = std::move(detail)});
    }

private:
    // Whether an element of the surface (or solid meshed as one) has a shell.
    [[nodiscard]] bool hasShells(geom::EntityId surface) const
    {
        return m_shellSurfaces.contains(static_cast<std::uint64_t>(surface));
    }

    // Whether node n is of an element with a shell.
    [[nodiscard]] bool onShell(core::NodeIndex n) const
    {
        const core::Mesh& mesh = m_index.mesh();
        if (m_onShell.empty()) {
            m_onShell.assign(static_cast<std::size_t>(mesh.nodeCount()), false);
            for (const core::ExternalId id : m_shells) {
                // NOLINTNEXTLINE(bugprone-unchecked-optional-access): an element of the mesh.
                for (const core::NodeIndex k : mesh.elementNodes(*mesh.findElement(id))) {
                    m_onShell[static_cast<std::size_t>(k)] = true;
                }
            }
        }
        return m_onShell[static_cast<std::size_t>(n)];
    }

    void addNodes(const std::vector<core::ExternalId>& elements,
                  std::set<core::ExternalId>& out) const
    {
        const core::Mesh& mesh = m_index.mesh();
        for (const core::ExternalId id : elements) {
            // NOLINTNEXTLINE(bugprone-unchecked-optional-access): an element of the mesh.
            for (const core::NodeIndex n : mesh.elementNodes(*mesh.findElement(id))) {
                out.insert(mesh.nodeId(n));
            }
        }
    }

    // REQ-035-03, 04: the elements of a surface, all of them or those with a
    // shell; none, with an issue, when there are none.
    [[nodiscard]] std::vector<core::ExternalId> ofSurface(geom::EntityId id, ItemId item,
                                                          bool all) const
    {
        const auto* found = m_index.hasMap() ? m_index.elementsOf(id) : nullptr;
        if (found == nullptr || found->empty()) {
            issueOnce(IssueKind::EntityNotMeshed, item, idText(id));
            return {};
        }
        if (all) {
            return *found;
        }
        std::vector<core::ExternalId> out;
        std::ranges::copy_if(*found, std::back_inserter(out),
                             [this](core::ExternalId e) { return isShell(e); });
        if (out.empty()) {
            refuseSurface(id, item);
        }
        return out;
    }

    // REQ-035-04: the shells of the entities and among the picked elements of
    // `targets`; what has none is told.
    void wholeShells(const Targets& targets, ItemId item, std::set<core::ExternalId>& out) const
    {
        for (const geom::EntityId id : targets.entities) {
            const geom::Entity* drawn = m_drawing.find(id);
            if (drawn != nullptr && isSurfaceBody(*drawn)) {
                const auto found = ofSurface(id, item, false);
                out.insert(found.begin(), found.end());
                continue;
            }
            const auto* found = entity(id, item, false);
            if (found == nullptr) {
                continue;
            }
            bool any = false;
            for (const core::ExternalId e : *found) {
                if (isShell(e)) {
                    out.insert(e);
                    any = true;
                }
            }
            if (!any) {
                issueOnce(IssueKind::NoShell, item, idText(id));
            }
        }
        if (targets.elements.empty() || !fresh(targets, item)) {
            return;
        }
        for (const core::ExternalId id : targets.elements) {
            if (isShell(id)) {
                out.insert(id);
            } else if (!m_index.mesh().findElement(id)) {
                issue(IssueKind::MissingElement, item, std::to_string(id));
            } else if (const auto it = m_surfaceElements.find(id); it != m_surfaceElements.end()) {
                refuseSurface(it->second, item);
            } else {
                issueOnce(IssueKind::NoShell, item, "element:" + std::to_string(id));
            }
        }
    }

    using ShellSides = std::map<std::pair<core::NodeIndex, core::NodeIndex>, BorderSide>;

    // The sides of the shells of a surface by their vertices, each of the
    // element of the lower index, made once per surface.
    [[nodiscard]] const ShellSides& sidesOfShells(geom::EntityId surface) const
    {
        const auto key = static_cast<std::uint64_t>(surface);
        if (const auto it = m_shellSides.find(key); it != m_shellSides.end()) {
            return it->second;
        }
        ShellSides sides;
        const core::Mesh& mesh = m_index.mesh();
        if (const auto* ids = m_index.elementsOf(surface)) {
            for (const core::ExternalId id : *ids) {
                const auto e = mesh.findElement(id);
                if (!e || !isShell(id)) {
                    continue;
                }
                const auto nodes = mesh.elementNodes(*e);
                const int n = core::elementTypeInfo(mesh.elementType(*e)).vertexCount;
                for (int k = 0; k < n; ++k) {
                    const BorderSide side{.element = *e,
                                          .side = k,
                                          .a = nodes[static_cast<std::size_t>(k)],
                                          .b = nodes[static_cast<std::size_t>((k + 1) % n)]};
                    const auto [it, added] = sides.try_emplace(std::minmax(side.a, side.b), side);
                    if (!added && *e < it->second.element) {
                        it->second = side;
                    }
                }
            }
        }
        return m_shellSides.emplace(key, std::move(sides)).first->second;
    }

    [[nodiscard]] const std::vector<core::ExternalId>* entity(geom::EntityId id, ItemId item,
                                                              bool nodes) const
    {
        const geom::Entity* drawn = m_drawing.find(id);
        if (drawn == nullptr) {
            issue(IssueKind::MissingEntity, item, idText(id));
            return nullptr;
        }
        if (isSurfaceBody(*drawn)) {
            refuseSurface(id, item); // REQ-027-28
            return nullptr;
        }
        const auto* found = nodes ? m_index.nodesOf(id) : m_index.elementsOf(id);
        if (!m_index.hasMap() || found == nullptr || found->empty()) {
            if (isVolume(*drawn)) {
                solidNotMeshed(id, item);
            } else {
                issue(IssueKind::EntityNotMeshed, item, idText(id));
            }
            return nullptr;
        }
        return found;
    }

    // REQ-026-24: a solid or a swept region with nothing in the mesh, with
    // the reason of the mesher; on a mesh without a map, as any entity.
    void solidNotMeshed(geom::EntityId id, ItemId item) const
    {
        // REQ-027-28: a solid meshed as a surface has no 3D elements; the
        // detail "<id>:surface" says why, whatever the mesher gave.
        if (const geom::Entity* drawn = m_drawing.find(id);
            drawn != nullptr && geom::isSolid(*drawn) && isSurfaceBody(*drawn)) {
            issueOnce(IssueKind::SolidNotMeshed, item, idText(id) + ":surface");
            return;
        }
        if (!m_index.hasMap()) {
            issueOnce(IssueKind::EntityNotMeshed, item, idText(id));
            return;
        }
        const auto reason = m_index.leftOut(id);
        issueOnce(IssueKind::SolidNotMeshed, item,
                  reason ? idText(id) + ':' + std::to_string(static_cast<int>(*reason))
                         : idText(id));
    }

    // REQ-027-28: an assignment on a surface (a warning, the target left
    // out), or on a solid meshed as a surface (as a solid without mesh).
    void refuseSurface(geom::EntityId id, ItemId item) const
    {
        const geom::Entity* drawn = m_drawing.find(id);
        if (drawn != nullptr && geom::isSolid(*drawn)) {
            solidNotMeshed(id, item);
            return;
        }
        issueOnce(IssueKind::SurfaceTarget, item, idText(id), Severity::Warning);
    }

    // REQ-026-25: whether `id` is a swept region, where the 2D items have no
    // effect, with a warning.
    [[nodiscard]] bool ignored(geom::EntityId id, ItemId item) const
    {
        const geom::Entity* drawn = m_drawing.find(id);
        if (drawn == nullptr || sweptRegionOf(*drawn) == nullptr) {
            return false;
        }
        issueOnce(IssueKind::IgnoredBySweep, item, idText(id), Severity::Warning);
        return true;
    }

    // REQ-026-22: the element faces on the faces of solids of `targets`;
    // REQ-035-04: into `shells`, the shells on those of surfaces.
    [[nodiscard]] std::vector<core::FaceRef> solidFaces(const Targets& targets, ItemId item,
                                                        std::vector<core::ExternalId>& shells) const
    {
        std::vector<core::FaceRef> out;
        for (const SolidFaceTarget& t : targets.solidFaces) {
            const geom::Entity* drawn = m_drawing.find(t.solid);
            if (drawn == nullptr) {
                issueOnce(IssueKind::MissingEntity, item, idText(t.solid));
                continue;
            }
            const bool shell = isSurfaceBody(*drawn) && hasShells(t.solid);
            if (geom::isSurface(*drawn) && !shell) {
                refuseSurface(t.solid, item); // REQ-027-28
                continue;
            }
            if (!hasSolidFace(*drawn, t.face)) {
                issueOnce(IssueKind::UnknownSolidFace, item, solidFaceText(t));
                continue;
            }
            if (shell) {
                shellsOnFace(t, item, shells);
                continue;
            }
            if (const auto* faces = m_index.facesOf(t)) {
                out.insert(out.end(), faces->begin(), faces->end());
            } else if (m_index.hasFacesOf(t.solid)) {
                // The wall of an edge on the axis of a revolution: no face.
                issueOnce(IssueKind::UnknownSolidFace, item, solidFaceText(t));
            } else {
                solidNotMeshed(t.solid, item);
            }
        }
        return out;
    }

    // REQ-035-04: the shells on a face of a surface, into `out`.
    void shellsOnFace(const SolidFaceTarget& t, ItemId item,
                      std::vector<core::ExternalId>& out) const
    {
        bool any = false;
        if (const auto* elements = m_index.elementsOfFace(t)) {
            for (const core::ElementIndex e : *elements) {
                const core::ExternalId id = m_index.mesh().elementId(e);
                if (isShell(id)) {
                    out.push_back(id);
                    any = true;
                }
            }
        }
        if (!any) {
            refuseSurface(t.solid, item);
        }
    }

    // The faces of 3D elements picked in the mesh and on the faces of solids;
    // into `shells`, the shells on the faces of surfaces.
    [[nodiscard]] std::vector<core::FaceRef>
    chosenFaces(const Targets& targets, ItemId item, std::vector<core::ExternalId>& shells) const
    {
        std::vector<core::FaceRef> out = pickedFaces(targets, item);
        const std::vector<core::FaceRef> ofSolids = solidFaces(targets, item, shells);
        out.insert(out.end(), ofSolids.begin(), ofSolids.end());
        return out;
    }

    [[nodiscard]] const core::Group* group(const GroupTarget& g, ItemId item) const
    {
        const core::Group* found = m_index.mesh().findGroup(g.name, g.dimension);
        if (found == nullptr) {
            issue(IssueKind::MissingGroup, item, g.name);
        }
        return found;
    }

    // REQ-025-09, 14: the picked faces on this mesh; none, with StaleFaces,
    // when picked on another, and MissingElement for an element that is not
    // a 3D element of the mesh with that face.
    [[nodiscard]] std::vector<core::FaceRef> pickedFaces(const Targets& targets, ItemId item) const
    {
        std::vector<core::FaceRef> out;
        if (targets.faces.empty()) {
            return out;
        }
        if (targets.meshGeneration != m_index.generation()) {
            issue(IssueKind::StaleFaces, item, {});
            return out;
        }
        const core::Mesh& mesh = m_index.mesh();
        for (const FaceTarget& t : targets.faces) {
            const auto e = mesh.findElement(t.element);
            const auto count =
                e ? core::elementFaces(core::elementTypeInfo(mesh.elementType(*e)).family).size()
                  : 0;
            if (!e || t.face < 0 || static_cast<std::size_t>(t.face) >= count) {
                issue(IssueKind::MissingElement, item, std::to_string(t.element));
                continue;
            }
            out.push_back({.element = *e, .face = static_cast<std::uint8_t>(t.face)});
        }
        return out;
    }

    [[nodiscard]] bool fresh(const Targets& targets, ItemId item) const
    {
        if (targets.meshGeneration != m_index.generation()) {
            issue(IssueKind::StaleSelection, item, {});
            return false;
        }
        return true;
    }

    const geom::Drawing& m_drawing;
    const MeshIndex& m_index;
    std::vector<BuildIssue>& m_issues;
    mutable std::set<std::tuple<IssueKind, ItemId, std::string>> m_given; // issueOnce
    std::unordered_map<core::ExternalId, geom::EntityId> m_surfaceElements;
    std::unordered_set<core::ExternalId> m_shells;
    std::unordered_set<std::uint64_t> m_shellSurfaces; // surfaces with a shell
    mutable std::vector<bool> m_onShell;               // per node, made once
    mutable std::unordered_map<std::uint64_t, ShellSides> m_shellSides;
};

// The load cases of the selection with their factors (design §5.4, step 5).
std::optional<std::vector<std::pair<ItemId, double>>> termsOf(const Document& document,
                                                              LoadSelection load)
{
    const Item* item = document.find(load.item);
    if (item == nullptr) {
        return std::nullopt;
    }
    if (std::holds_alternative<LoadCase>(*item)) {
        return std::vector<std::pair<ItemId, double>>{{load.item, load.factor}};
    }
    if (const auto* combination = std::get_if<Combination>(item)) {
        return combination->terms;
    }
    return std::nullopt;
}

core::ElementIds elementIds(std::vector<core::ExternalId> ids)
{
    return core::ElementIds{std::move(ids)};
}

core::NodeIds nodeIds(std::vector<core::ExternalId> ids)
{
    return core::NodeIds{std::move(ids)};
}

} // namespace

std::vector<LoadSelection> casesOf(const Document& document, LoadSelection load)
{
    std::vector<LoadSelection> cases;
    if (const auto terms = termsOf(document, load)) {
        for (const auto& [item, factor] : *terms) {
            cases.push_back({.item = item, .factor = factor});
        }
    }
    return cases;
}

BuildResult buildModel(const Document& document, const geom::Drawing& drawing,
                       const MeshContext& mesh, LoadSelection load)
{
    BuildResult result;
    auto& issues = result.issues;
    if (!mesh.mesh) {
        issues.push_back(
            {.severity = Severity::Error, .kind = IssueKind::NoMesh, .item = {}, .detail = {}});
        return result;
    }
    if (mesh.drawingRevision && *mesh.drawingRevision != drawing.revision()) {
        issues.push_back({.severity = Severity::Error,
                          .kind = IssueKind::MeshOutOfDate,
                          .item = {},
                          .detail = {}});
    }
    core::Model& model = result.model;
    model.mesh = mesh.mesh;
    const MeshIndex index(mesh);
    Resolver resolve(drawing, index, issues);

    // Materials and sections, by name (design §5.4, step 6).
    std::set<std::string> materials;
    std::set<std::string> sections;
    for (const Item& item : document.items()) {
        if (const auto* m = std::get_if<MaterialItem>(&item)) {
            model.materials.push_back(m->data);
            materials.insert(m->data.name);
        } else if (const auto* s = std::get_if<SectionItem>(&item)) {
            model.sections.push_back(s->data);
            sections.insert(s->data.name);
        }
    }

    // Supports held, by (node, dof); settlements add to them (step 4).
    std::map<std::pair<core::ExternalId, core::DofType>, double> restrained;
    std::map<std::pair<core::ExternalId, core::DofType>, ItemId> settledBy;
    // The elements of the bar assignments (REQ-024-10: the others on region
    // borders are inactive), and of all the assignments (REQ-025-07: in a
    // mesh with 3D elements, the 2D and line elements without are inactive).
    std::unordered_set<core::ExternalId> barElements;
    std::unordered_set<core::ExternalId> assigned;

    // REQ-035-03, 13: the shells first, whatever their place among the items:
    // the others need to know which elements have one.
    {
        std::set<core::ExternalId> shells;
        for (const Item& item : document.items()) {
            const auto* i = std::get_if<ShellAssignmentItem>(&item);
            if (i == nullptr) {
                continue;
            }
            const bool known = materials.contains(i->data.material);
            if (!known) {
                resolve.issue(IssueKind::UnknownMaterial, i->id, i->data.material);
            }
            auto ids = resolve.elements(i->targets, i->id, Use::MakesShells);
            shells.insert(ids.begin(), ids.end());
            if (known && !ids.empty()) {
                core::ShellAssignment a = i->data;
                a.elements = elementIds(std::move(ids));
                model.shellAssignments.push_back(std::move(a));
            }
        }
        assigned.insert(shells.begin(), shells.end());
        resolve.setShells(shells);
    }

    // REQ-024-10, 11, 14 (design §5.4): the sides of the region edges of
    // `targets`, each once, and the fractions s along its edge of their two
    // vertices (from the start of the edge in loop order) when `along`.
    struct SideAlong
    {
        core::ElementSide side;
        double s0 = 0.0;
        double s1 = 0.0;
    };
    // REQ-035-04, 05: the sides of shells apart, each geometric side once, of
    // the region edges and of the surface edges; and the edges that have some
    // and those that have none, as in the details of the issues.
    struct EdgeSides
    {
        std::vector<SideAlong> plane;
        std::vector<ShellSide> shells;
        std::vector<std::string> shellEdges;
        std::vector<std::string> otherEdges;
    };
    const auto sidesOf = [&](const Targets& targets, ItemId item, bool along) {
        EdgeSides out;
        std::set<std::pair<core::ExternalId, int>> seen;
        std::set<std::pair<core::NodeIndex, core::NodeIndex>> seenShells;
        const auto addShell = [&](const ShellSide& side) {
            if (seenShells.insert(std::minmax(side.side.a, side.side.b)).second) {
                out.shells.push_back(side);
            }
        };
        for (const RegionEdgeTarget& t : targets.regionEdges) {
            const auto resolved = resolve.edgeSides(t, item);
            if (!resolved) {
                continue;
            }
            const bool shell = std::ranges::any_of(resolved->sides, [&](const BorderSide& b) {
                return resolve.isShell(mesh.mesh->elementId(b.element));
            });
            (shell ? out.shellEdges : out.otherEdges).push_back(edgeText(t));
            std::optional<EdgeFractions> fractions;
            if (along || shell) {
                fractions.emplace(*resolved->edge, resolve.tolerance());
            }
            for (const BorderSide& b : resolved->sides) {
                const core::ExternalId id = mesh.mesh->elementId(b.element);
                if (fractions && resolve.isShell(id)) {
                    addShell({.side = b,
                              .along = fractions->along(mesh.mesh->nodeCoordinates(b.a),
                                                        mesh.mesh->nodeCoordinates(b.b))});
                    continue;
                }
                if (!seen.insert({id, b.side}).second) {
                    continue;
                }
                SideAlong side{.side = {.element = id, .side = b.side}};
                if (along && fractions) {
                    side.s0 = fractions->at(mesh.mesh->nodeCoordinates(b.a));
                    side.s1 = fractions->at(mesh.mesh->nodeCoordinates(b.b));
                }
                out.plane.push_back(side);
            }
        }
        for (const SurfaceEdgeTarget& t : targets.surfaceEdges) {
            const auto sides = resolve.shellSides(t, item);
            if (!sides.empty()) {
                out.shellEdges.push_back(surfaceEdgeText(t));
                std::ranges::for_each(sides, addShell);
            }
        }
        return out;
    };
    // REQ-035-05: springs per length on the sides of shells, as springs on
    // their nodes: half of the length of each side to each of its ends.
    const auto springsOnShellSides = [&](const SpringItem& spring, const EdgeSides& edges) {
        const Eigen::Vector3d& k = spring.translational;
        if (edges.shells.empty() || (k.isZero(0.0) && spring.rotational.isZero(0.0))) {
            return;
        }
        if (spring.axes == core::EdgeAxes::NormalTangent && (k.x() != k.y() || k.x() != k.z())) {
            for (const std::string& edge : edges.shellEdges) {
                resolve.issueOnce(IssueKind::ShellEdgeSpringAxes, spring.id, edge);
            }
            return;
        }
        std::map<core::ExternalId, double> lengths;
        for (const ShellSide& s : edges.shells) {
            const Eigen::Vector3d side =
                mesh.mesh->nodeCoordinates(s.side.b) - mesh.mesh->nodeCoordinates(s.side.a);
            const double half = 0.5 * side.norm();
            lengths[mesh.mesh->nodeId(s.side.a)] += half;
            lengths[mesh.mesh->nodeId(s.side.b)] += half;
        }
        for (const auto& [node, length] : lengths) {
            model.nodalSprings.push_back({.nodes = nodeIds({node}),
                                          .translational = length * k,
                                          .rotational = length * spring.rotational});
        }
    };

    for (const Item& item : document.items()) {
        std::visit(
            [&](const auto& i) {
                using T = std::decay_t<decltype(i)>;
                if constexpr (std::is_same_v<T, BarAssignment>) {
                    bool known = true;
                    if (!materials.contains(i.data.material)) {
                        resolve.issue(IssueKind::UnknownMaterial, i.id, i.data.material);
                        known = false;
                    }
                    if (!sections.contains(i.data.section)) {
                        resolve.issue(IssueKind::UnknownSection, i.id, i.data.section);
                        known = false;
                    }
                    auto ids = resolve.elements(i.targets, i.id);
                    barElements.insert(ids.begin(), ids.end());
                    assigned.insert(ids.begin(), ids.end());
                    if (known && !ids.empty()) {
                        core::Assignment a = i.data;
                        a.elements = elementIds(std::move(ids));
                        model.assignments.push_back(std::move(a));
                    }
                    // REQ-010-10
                    if (i.data.kind == core::ElementKind::Truss2D ||
                        i.data.kind == core::ElementKind::Truss3D) {
                        resolve.issue(IssueKind::TrussBuckling, i.id, {}, Severity::Warning);
                    }
                } else if constexpr (std::is_same_v<T, ConnectionItem> ||
                                     std::is_same_v<T, OffsetItem> ||
                                     std::is_same_v<T, FoundationItem> ||
                                     std::is_same_v<T, WarpingEndItem>) {
                    auto ids = resolve.elements(i.targets, i.id);
                    if (ids.empty()) {
                        return;
                    }
                    auto data = i.data;
                    data.elements = elementIds(std::move(ids));
                    if constexpr (std::is_same_v<T, ConnectionItem>) {
                        model.endConnections.push_back(std::move(data));
                    } else if constexpr (std::is_same_v<T, OffsetItem>) {
                        model.rigidOffsets.push_back(std::move(data));
                    } else if constexpr (std::is_same_v<T, FoundationItem>) {
                        model.foundations.push_back(std::move(data));
                    } else {
                        model.warpingEnds.push_back(std::move(data));
                    }
                } else if constexpr (std::is_same_v<T, PlaneAssignmentItem>) {
                    // REQ-024-06: regions (their 2D elements), groups of
                    // dimension 2 and picked elements.
                    const bool known = materials.contains(i.data.material);
                    if (!known) {
                        resolve.issue(IssueKind::UnknownMaterial, i.id, i.data.material);
                    }
                    auto ids = resolve.elements(i.targets, i.id, Use::Plane);
                    assigned.insert(ids.begin(), ids.end());
                    if (known && !ids.empty()) {
                        core::PlaneAssignment a = i.data;
                        a.elements = elementIds(std::move(ids));
                        model.planeAssignments.push_back(std::move(a));
                    }
                } else if constexpr (std::is_same_v<T, SolidAssignmentItem>) {
                    // REQ-025-06: groups of dimension 3 and picked elements;
                    // REQ-026-20: solids and swept regions.
                    const bool known = materials.contains(i.data.material);
                    if (!known) {
                        resolve.issue(IssueKind::UnknownMaterial, i.id, i.data.material);
                    }
                    auto ids = resolve.elements(i.targets, i.id);
                    assigned.insert(ids.begin(), ids.end());
                    if (known && !ids.empty()) {
                        core::SolidAssignment a = i.data;
                        a.elements = elementIds(std::move(ids));
                        model.solidAssignments.push_back(std::move(a));
                    }
                } else if constexpr (std::is_same_v<T, SpringItem>) {
                    // REQ-025-13: on faces (picked, of solids (026), or surface
                    // groups of a mesh with 3D elements), force per area per length.
                    // REQ-035-05: or of shells.
                    const bool surfaceGroups =
                        std::ranges::any_of(i.targets.groups, [&](const GroupTarget& g) {
                            if (g.dimension != 2 || index.hasSolids()) {
                                return g.dimension == 2;
                            }
                            const core::Group* group = mesh.mesh->findGroup(g.name, 2);
                            return group != nullptr &&
                                   std::ranges::any_of(group->elements, [&](core::ElementIndex e) {
                                       return resolve.isShell(mesh.mesh->elementId(e));
                                   });
                        });
                    // REQ-024-14: on region edges, or on nodes (onEdges()).
                    if (onFaces(i) || surfaceGroups) {
                        ResolvedFaces on = resolve.faces(i.targets, i.id, false);
                        const core::FaceAxes axes = i.axes == core::EdgeAxes::NormalTangent
                                                        ? core::FaceAxes::NormalTangent
                                                        : core::FaceAxes::Global;
                        if (!on.faces.empty()) {
                            model.faceSprings.push_back({.faces = std::move(on.faces),
                                                         .axes = axes,
                                                         .stiffness = i.translational});
                        }
                        if (!on.shells.empty()) {
                            model.shellSprings.push_back(
                                {.elements = elementIds(std::move(on.shells)),
                                 .axes = axes,
                                 .stiffness = i.translational});
                        }
                    } else if (onEdges(i)) {
                        core::EdgeSpring spring{.sides = {},
                                                .axes = i.axes,
                                                .stiffness = i.translational.template head<2>()};
                        const EdgeSides edges = sidesOf(i.targets, i.id, false);
                        for (const SideAlong& side : edges.plane) {
                            spring.sides.push_back(side.side);
                        }
                        if (!spring.sides.empty()) {
                            model.edgeSprings.push_back(std::move(spring));
                        }
                        springsOnShellSides(i, edges);
                    } else {
                        auto ids = resolve.nodes(i.targets, i.id);
                        if (!ids.empty()) {
                            model.nodalSprings.push_back({.nodes = nodeIds(std::move(ids)),
                                                          .translational = i.translational,
                                                          .rotational = i.rotational});
                        }
                    }
                } else if constexpr (std::is_same_v<T, NodalMassItem>) {
                    // REQ-033-09: in every load case.
                    auto ids = resolve.nodes(i.targets, i.id);
                    if (!ids.empty()) {
                        core::NodalMass m = i.data;
                        m.nodes = nodeIds(std::move(ids));
                        model.nodalMasses.push_back(std::move(m));
                    }
                } else if constexpr (std::is_same_v<T, SolidConnectionItem>) {
                    // REQ-036-02: the core finds which nodes touch the solids.
                    core::SolidConnection connection = i.data;
                    if (!connection.all) {
                        auto ids = resolve.nodes(i.targets, i.id);
                        if (ids.empty()) {
                            return;
                        }
                        connection.nodes = nodeIds(std::move(ids));
                    }
                    model.solidConnections.push_back(std::move(connection));
                } else if constexpr (std::is_same_v<T, SupportItem>) {
                    for (const core::ExternalId node : resolve.nodes(i.targets, i.id)) {
                        for (int d = 0; d < core::kDofTypeCount; ++d) {
                            if (i.held.at(static_cast<std::size_t>(d))) {
                                restrained.try_emplace({node, static_cast<core::DofType>(d)}, 0.0);
                            }
                        }
                    }
                }
            },
            item);
    }

    // The actions of the load case or combination (step 5).
    const auto terms = termsOf(document, load);
    if (!terms) {
        // REQ-033-07: the modal analysis needs no load case.
        const bool withoutLoads =
            load.item == ItemId{} && document.analysis().type == AnalysisType::Modal;
        if (!withoutLoads) {
            resolve.issue(IssueKind::UnknownLoad, load.item, {});
        }
    } else {
        Eigen::Vector3d gravity = Eigen::Vector3d::Zero();
        bool weighted = false;
        for (const auto& [loadCase, factor] : *terms) {
            for (const Item& item : document.items()) {
                const auto* l = std::get_if<LoadItem>(&item);
                if (l == nullptr || l->loadCase != loadCase) {
                    continue;
                }
                const double f = factor;
                std::visit(
                    [&](const auto& a) {
                        using A = std::decay_t<decltype(a)>;
                        if constexpr (std::is_same_v<A, SelfWeight>) {
                            gravity += f * a.acceleration;
                            weighted = true;
                        } else if constexpr (std::is_same_v<A, core::NodalForce>) {
                            auto ids = resolve.nodes(l->targets, l->id);
                            if (!ids.empty()) {
                                core::NodalForce n = a;
                                n.nodes = nodeIds(std::move(ids));
                                n.force *= f;
                                n.moment *= f;
                                n.bimoment *= f;
                                model.nodalForces.push_back(std::move(n));
                            }
                        } else if constexpr (std::is_same_v<A, Settlement>) {
                            for (const core::ExternalId node : resolve.nodes(l->targets, l->id)) {
                                const auto key = std::pair{node, a.dof};
                                const auto held = restrained.find(key);
                                if (held == restrained.end()) {
                                    resolve.issue(IssueKind::SettlementNotHeld, l->id,
                                                  std::to_string(node));
                                    continue;
                                }
                                held->second += f * a.value;
                                settledBy.try_emplace(key, l->id);
                            }
                        } else if constexpr (std::is_same_v<A, EdgeLoad>) {
                            // REQ-024-11 (design §5.4): to the sides of the 2D
                            // elements on the region edges; a pressure is the
                            // traction (-p, 0) in NormalTangent axes.
                            const bool pressure = a.kind == EdgeLoad::Kind::Pressure;
                            const auto traction = [&](const Eigen::Vector2d& v) {
                                return pressure ? Eigen::Vector2d(-v.x(), 0.0) : v;
                            };
                            const Eigen::Vector2d v0 = f * traction(a.start);
                            const Eigen::Vector2d v1 = a.linear ? f * traction(a.end) : v0;
                            core::EdgeLoad e;
                            e.axes = pressure ? core::EdgeAxes::NormalTangent : a.axes;
                            const EdgeSides edges = sidesOf(l->targets, l->id, a.linear);
                            // REQ-035-04: a force per area of the edge says
                            // nothing of a shell, whose edges carry one per
                            // length (a ShellEdgeLoad).
                            for (const std::string& edge : edges.shellEdges) {
                                resolve.issueOnce(IssueKind::ShellEdgeTraction, l->id, edge);
                            }
                            for (const SideAlong& side : edges.plane) {
                                e.sides.push_back(side.side);
                                e.start.emplace_back(v0 + (side.s0 * (v1 - v0)));
                                e.end.emplace_back(v0 + (side.s1 * (v1 - v0)));
                            }
                            if (!e.sides.empty()) {
                                model.edgeLoads.push_back(std::move(e));
                            }
                        } else if constexpr (std::is_same_v<A, FaceLoad>) {
                            // REQ-025-11: to the faces of the targets; a
                            // pressure is value.x(), positive inward.
                            // REQ-035-04: and to the shells among them.
                            ResolvedFaces on = resolve.faces(l->targets, l->id, true);
                            if (!on.faces.empty()) {
                                model.faceLoads.push_back({.faces = std::move(on.faces),
                                                           .kind = a.kind,
                                                           .value = f * a.value});
                            }
                            if (!on.shells.empty()) {
                                model.shellLoads.push_back(
                                    {.elements = elementIds(std::move(on.shells)),
                                     .kind = a.kind,
                                     .value = f * a.value});
                            }
                        } else if constexpr (std::is_same_v<A, ShellEdgeLoad>) {
                            // REQ-035-04 (design 035 §4.4): the core's load
                            // runs with the side of the element: against the
                            // edge, what goes along it changes sign.
                            const EdgeSides edges = sidesOf(l->targets, l->id, false);
                            for (const std::string& edge : edges.otherEdges) {
                                resolve.issueOnce(IssueKind::NoShell, l->id, edge);
                            }
                            core::ShellEdgeLoad with{.sides = {},
                                                     .axes = a.axes,
                                                     .force = f * a.force,
                                                     .moment = f * a.moment};
                            core::ShellEdgeLoad against = with;
                            against.moment = -with.moment;
                            if (a.axes == core::ShellEdgeAxes::Local) {
                                against.force.y() = -with.force.y();
                            }
                            const bool same =
                                against.moment == with.moment && against.force == with.force;
                            for (const ShellSide& s : edges.shells) {
                                (s.along || same ? with : against)
                                    .sides.push_back(
                                        {.element = mesh.mesh->elementId(s.side.element),
                                         .side = s.side.side});
                            }
                            for (core::ShellEdgeLoad* e : {&with, &against}) {
                                if (!e->sides.empty()) {
                                    model.shellEdgeLoads.push_back(std::move(*e));
                                }
                            }
                        } else {
                            constexpr Use kUse = std::is_same_v<A, core::PlaneInitialStrain>
                                                     ? Use::Plane
                                                 : std::is_same_v<A, core::TemperatureChange> ||
                                                         std::is_same_v<A, core::ShellGradient>
                                                     ? Use::OnShells
                                                     : Use::Any;
                            auto ids = resolve.elements(l->targets, l->id, kUse);
                            if (ids.empty()) {
                                return;
                            }
                            A e = a;
                            e.elements = elementIds(std::move(ids));
                            if constexpr (std::is_same_v<A, core::DistributedLoad>) {
                                e.startValue *= f;
                                e.endValue *= f;
                                e.startTorque *= f;
                                e.endTorque *= f;
                                model.distributedLoads.push_back(std::move(e));
                            } else if constexpr (std::is_same_v<A, core::ConcentratedLoad>) {
                                e.force *= f;
                                e.moment *= f;
                                model.concentratedLoads.push_back(std::move(e));
                            } else if constexpr (std::is_same_v<A, core::TemperatureChange>) {
                                e.deltaT *= f;
                                model.temperatureChanges.push_back(std::move(e));
                            } else if constexpr (std::is_same_v<A, core::TemperatureGradient>) {
                                e.alongY *= f;
                                e.alongZ *= f;
                                model.temperatureGradients.push_back(std::move(e));
                            } else if constexpr (std::is_same_v<A, core::InitialStrain>) {
                                e.strain *= f;
                                model.initialStrains.push_back(std::move(e));
                            } else if constexpr (std::is_same_v<A, core::PlaneInitialStrain>) {
                                e.strain.xx *= f;
                                e.strain.yy *= f;
                                e.strain.xy *= f;
                                e.strain.zz *= f;
                                model.planeInitialStrains.push_back(std::move(e));
                            } else if constexpr (std::is_same_v<A, core::SolidInitialStrain>) {
                                e.strain.xx *= f;
                                e.strain.yy *= f;
                                e.strain.zz *= f;
                                e.strain.xy *= f;
                                e.strain.yz *= f;
                                e.strain.zx *= f;
                                model.solidInitialStrains.push_back(std::move(e));
                            } else if constexpr (std::is_same_v<A, core::ShellGradient>) {
                                e.alongNormal *= f;
                                model.shellGradients.push_back(std::move(e));
                            }
                        }
                    },
                    l->action);
            }
        }
        if (weighted) {
            model.gravity = gravity;
        }
    }

    // REQ-027-28 (design §5.9), REQ-035-13: the elements of surfaces without
    // a shell take no part in any analysis, with one warning; detail "<count
    // of elements>".
    std::unordered_set<core::ExternalId> ignoredSurface;
    if (!resolve.surfaceElements().empty()) {
        for (core::ElementIndex e = 0; e < mesh.mesh->elementCount(); ++e) {
            const core::ExternalId id = mesh.mesh->elementId(e);
            if (resolve.surfaceElements().contains(id) && !resolve.isShell(id)) {
                model.inactive.ids.push_back(id);
                ignoredSurface.insert(id);
            }
        }
        if (!ignoredSurface.empty()) {
            issues.push_back({.severity = Severity::Warning,
                              .kind = IssueKind::IgnoredSurfaces,
                              .item = {},
                              .detail = std::to_string(ignoredSurface.size())});
        }
    }

    // REQ-024-10: the line elements without a bar assignment whose nodes
    // are all on region borders or edges of surfaces (REQ-035-13) take no part (no stiffness, no
    // error). REQ-025-07 (design §5.3): in a mesh with 3D elements, the 2D and line elements
    // without an assignment only carry targets.
    if (index.hasSolids()) {
        const core::Mesh& m = *mesh.mesh;
        for (core::ElementIndex e = 0; e < m.elementCount(); ++e) {
            const int dimension = core::elementTypeInfo(m.elementType(e)).dimension;
            if ((dimension == 1 || dimension == 2) && !assigned.contains(m.elementId(e)) &&
                !ignoredSurface.contains(m.elementId(e))) {
                model.inactive.ids.push_back(m.elementId(e));
            }
        }
    } else if (mesh.map) {
        const core::Mesh& m = *mesh.mesh;
        for (core::ElementIndex e = 0; e < m.elementCount(); ++e) {
            if (core::elementTypeInfo(m.elementType(e)).dimension != 1 ||
                barElements.contains(m.elementId(e))) {
                continue;
            }
            const auto nodes = m.elementNodes(e);
            if (!nodes.empty() &&
                std::ranges::all_of(nodes, [&](core::NodeIndex n) { return index.onBorder(n); })) {
                model.inactive.ids.push_back(m.elementId(e));
            }
        }
    }

    // One restraint per (dof, value), with all its nodes.
    std::map<std::pair<core::DofType, double>, std::vector<core::ExternalId>> byValue;
    for (const auto& [key, value] : restrained) {
        byValue[{key.second, value}].push_back(key.first);
    }
    for (auto& [key, nodes] : byValue) {
        model.restraints.push_back(
            {.nodes = nodeIds(std::move(nodes)), .dof = key.first, .value = key.second});
    }
    return result;
}

namespace detail {

void addCoreIssues(BuildResult& built)
{
    // The core's own validation of the model built. Its issues name elements
    // and nodes, not items of the document. REQ-025-08: its warnings do not
    // keep the model from being solved.
    for (core::ModelIssue& issue : core::validate(built.model)) {
        built.issues.push_back({.severity = issue.warning ? Severity::Warning : Severity::Error,
                                .kind = IssueKind::Core,
                                .item = std::nullopt,
                                .detail = std::move(issue.message)});
    }
}

} // namespace detail

std::vector<BuildIssue> checkModel(const Document& document, const geom::Drawing& drawing,
                                   const MeshContext& mesh, LoadSelection load)
{
    BuildResult built = buildModel(document, drawing, mesh, load);
    if (mesh.mesh) {
        detail::addCoreIssues(built);
    }
    return std::move(built.issues);
}

TargetState targetState(const Targets& targets, const geom::Drawing& drawing,
                        const MeshContext& mesh)
{
    for (const geom::EntityId e : targets.entities) {
        if (drawing.find(e) == nullptr) {
            return TargetState::MissingEntity;
        }
    }
    if ((!targets.elements.empty() || !targets.nodes.empty() || !targets.faces.empty()) &&
        targets.meshGeneration != mesh.generation) {
        return TargetState::StaleSelection;
    }
    for (const GroupTarget& g : targets.groups) {
        if (!mesh.mesh || mesh.mesh->findGroup(g.name, g.dimension) == nullptr) {
            return TargetState::MissingGroup;
        }
    }
    // REQ-024-10: the region of an edge gone, or the edge.
    for (const RegionEdgeTarget& t : targets.regionEdges) {
        if (drawing.find(t.region) == nullptr) {
            return TargetState::MissingEntity;
        }
        if (regionEdgeOf(drawing, t) == nullptr) {
            return TargetState::UnknownEdge;
        }
    }
    // REQ-026-23: the solid of a face gone, or the face.
    for (const SolidFaceTarget& t : targets.solidFaces) {
        const geom::Entity* entity = drawing.find(t.solid);
        if (entity == nullptr) {
            return TargetState::MissingEntity;
        }
        if (!hasSolidFace(*entity, t.face)) {
            return TargetState::UnknownSolidFace;
        }
    }
    // REQ-035-06: the same for the edges of surfaces.
    for (const SurfaceEdgeTarget& t : targets.surfaceEdges) {
        const geom::Entity* entity = drawing.find(t.surface);
        if (entity == nullptr) {
            return TargetState::MissingEntity;
        }
        if (!hasSurfaceEdge(*entity, t.edge)) {
            return TargetState::UnknownSolidFace;
        }
    }
    return TargetState::Valid;
}

} // namespace fem::setup
