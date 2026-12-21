#include "detail/check.hpp"

#include <fem/core/element_type.hpp>
#include <fem/core/mesh_surface.hpp>
#include <fem/core/static_analysis.hpp>
#include <fem/geom/curve.hpp>
#include <fem/geom/curve_algorithms.hpp>
#include <fem/geom/region.hpp>
#include <fem/setup/build.hpp>

#include <algorithm>
#include <array>
#include <cstddef>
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

// A side of a 2D element on the border of its region: side `side` runs
// from the vertex a to b (design §5.4).
struct BorderSide
{
    core::ElementIndex element = 0;
    int side = 0;
    core::NodeIndex a = 0;
    core::NodeIndex b = 0;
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
        }
    }

    [[nodiscard]] const core::Mesh& mesh() const { return *m_context.mesh; }
    [[nodiscard]] bool hasMap() const { return m_context.map != nullptr; }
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

    // Whether node n lies on a region border.
    [[nodiscard]] bool onBorder(core::NodeIndex n) const
    {
        if (!m_context.map) {
            return false;
        }
        const auto& borders = m_context.map->borders;
        return static_cast<std::size_t>(n) < borders.size() &&
               !borders[static_cast<std::size_t>(n)].empty();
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
    mutable std::unordered_map<std::uint64_t, std::vector<BorderSide>> m_borderSides;
    std::unordered_map<std::uint64_t, std::vector<core::ExternalId>> m_elements;
    std::unordered_map<std::uint64_t, std::vector<core::ExternalId>> m_nodes;
};

// The targets of an item resolved on the mesh; invalid parts give issues.
class Resolver
{
public:
    Resolver(const geom::Drawing& drawing, const MeshIndex& index, std::vector<BuildIssue>& issues)
        : m_drawing(drawing)
        , m_index(index)
        , m_issues(issues)
    {}

    // The external ids of the elements of `targets`; empty when nothing of
    // them could be found (issues given).
    [[nodiscard]] std::vector<core::ExternalId> elements(const Targets& targets, ItemId item) const
    {
        std::set<core::ExternalId> out;
        for (const geom::EntityId e : targets.entities) {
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
        return {out.begin(), out.end()};
    }

    // The external ids of the nodes of `targets`: the nodes of entities
    // (a point's, or all of a line's), of groups, of picked elements, and the
    // picked nodes.
    [[nodiscard]] std::vector<core::ExternalId> nodes(const Targets& targets, ItemId item) const
    {
        std::set<core::ExternalId> out;
        const core::Mesh& mesh = m_index.mesh();
        for (const geom::EntityId e : targets.entities) {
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
        // REQ-025-12 (design §5.3): the vertex nodes of picked faces (the
        // nodes of surface groups are those of their 2D elements, above).
        for (const core::FaceRef& face : pickedFaces(targets, item)) {
            for (const core::NodeIndex n : core::faceNodes(mesh, face)) {
                out.insert(mesh.nodeId(n));
            }
        }
        return {out.begin(), out.end()};
    }

    // REQ-025-09, 10 (design §5.3): the faces of 3D elements of `targets`,
    // each once: the picked faces and those matched by the 2D elements of
    // surface groups (groups of dimension 2); the elements of a group that
    // match no face give an UnmatchedFaces warning with their count.
    [[nodiscard]] std::vector<core::ElementFace> faces(const Targets& targets, ItemId item) const
    {
        const core::Mesh& mesh = m_index.mesh();
        std::vector<core::ElementFace> out;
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
        for (const core::FaceRef& face : pickedFaces(targets, item)) {
            add(face);
        }
        return out;
    }

    // REQ-024-10 (design §5.4): the nodes of a region edge on this mesh;
    // null with an issue (MissingEntity, UnknownEdge, EntityNotMeshed).
    [[nodiscard]] const std::vector<core::NodeIndex>* edgeNodes(const RegionEdgeTarget& t,
                                                                ItemId item) const
    {
        if (m_drawing.find(t.region) == nullptr) {
            issue(IssueKind::MissingEntity, item, idText(t.region));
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

    [[nodiscard]] double tolerance() const { return m_drawing.tolerance(); }

    void issue(IssueKind kind, std::optional<ItemId> item, std::string detail,
               Severity severity = Severity::Error) const
    {
        m_issues.push_back(
            {.severity = severity, .kind = kind, .item = item, .detail = std::move(detail)});
    }

private:
    [[nodiscard]] const std::vector<core::ExternalId>* entity(geom::EntityId id, ItemId item,
                                                              bool nodes) const
    {
        if (m_drawing.find(id) == nullptr) {
            issue(IssueKind::MissingEntity, item, idText(id));
            return nullptr;
        }
        const auto* found = nodes ? m_index.nodesOf(id) : m_index.elementsOf(id);
        if (!m_index.hasMap() || found == nullptr || found->empty()) {
            issue(IssueKind::EntityNotMeshed, item, idText(id));
            return nullptr;
        }
        return found;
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
        return std::vector<std::pair<ItemId, double>>{{load.item, 1.0}};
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
    const Resolver resolve(drawing, index, issues);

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

    // REQ-024-10, 11, 14 (design §5.4): the sides of the region edges of
    // `targets`, each once, and the fractions s along its edge of their two
    // vertices (from the start of the edge in loop order) when `along`.
    struct SideAlong
    {
        core::ElementSide side;
        double s0 = 0.0;
        double s1 = 0.0;
    };
    const auto sidesOf = [&](const Targets& targets, ItemId item, bool along) {
        std::vector<SideAlong> out;
        std::set<std::pair<core::ExternalId, int>> seen;
        for (const RegionEdgeTarget& t : targets.regionEdges) {
            const auto resolved = resolve.edgeSides(t, item);
            if (!resolved) {
                continue;
            }
            std::optional<EdgeFractions> fractions;
            if (along) {
                fractions.emplace(*resolved->edge, resolve.tolerance());
            }
            for (const BorderSide& b : resolved->sides) {
                const core::ExternalId id = mesh.mesh->elementId(b.element);
                if (!seen.insert({id, b.side}).second) {
                    continue;
                }
                SideAlong side{.side = {.element = id, .side = b.side}};
                if (fractions) {
                    side.s0 = fractions->at(mesh.mesh->nodeCoordinates(b.a));
                    side.s1 = fractions->at(mesh.mesh->nodeCoordinates(b.b));
                }
                out.push_back(side);
            }
        }
        return out;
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
                    auto ids = resolve.elements(i.targets, i.id);
                    assigned.insert(ids.begin(), ids.end());
                    if (known && !ids.empty()) {
                        core::PlaneAssignment a = i.data;
                        a.elements = elementIds(std::move(ids));
                        model.planeAssignments.push_back(std::move(a));
                    }
                } else if constexpr (std::is_same_v<T, SolidAssignmentItem>) {
                    // REQ-025-06: groups of dimension 3 and picked elements.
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
                    // REQ-025-13: on faces (picked, or surface groups of a
                    // mesh with 3D elements), force per area per length.
                    const bool surfaceGroups =
                        index.hasSolids() &&
                        std::ranges::any_of(i.targets.groups,
                                            [](const GroupTarget& g) { return g.dimension == 2; });
                    // REQ-024-14: on region edges, or on nodes (onEdges()).
                    if (onFaces(i) || surfaceGroups) {
                        core::FaceSpring spring{.faces = resolve.faces(i.targets, i.id),
                                                .axes = i.axes == core::EdgeAxes::NormalTangent
                                                            ? core::FaceAxes::NormalTangent
                                                            : core::FaceAxes::Global,
                                                .stiffness = i.translational};
                        if (!spring.faces.empty()) {
                            model.faceSprings.push_back(std::move(spring));
                        }
                    } else if (onEdges(i)) {
                        core::EdgeSpring spring{.sides = {},
                                                .axes = i.axes,
                                                .stiffness = i.translational.template head<2>()};
                        for (const SideAlong& side : sidesOf(i.targets, i.id, false)) {
                            spring.sides.push_back(side.side);
                        }
                        if (!spring.sides.empty()) {
                            model.edgeSprings.push_back(std::move(spring));
                        }
                    } else {
                        auto ids = resolve.nodes(i.targets, i.id);
                        if (!ids.empty()) {
                            model.nodalSprings.push_back({.nodes = nodeIds(std::move(ids)),
                                                          .translational = i.translational,
                                                          .rotational = i.rotational});
                        }
                    }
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
        resolve.issue(IssueKind::UnknownLoad, load.item, {});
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
                            for (const SideAlong& side : sidesOf(l->targets, l->id, a.linear)) {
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
                            core::FaceLoad e{.faces = resolve.faces(l->targets, l->id),
                                             .kind = a.kind,
                                             .value = f * a.value};
                            if (!e.faces.empty()) {
                                model.faceLoads.push_back(std::move(e));
                            }
                        } else {
                            auto ids = resolve.elements(l->targets, l->id);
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

    // REQ-024-10: the line elements without a bar assignment whose nodes
    // are all on region borders take no part (no stiffness, no error).
    // REQ-025-07 (design §5.3): in a mesh with 3D elements, the 2D and line
    // elements without an assignment only carry targets.
    if (index.hasSolids()) {
        const core::Mesh& m = *mesh.mesh;
        for (core::ElementIndex e = 0; e < m.elementCount(); ++e) {
            const int dimension = core::elementTypeInfo(m.elementType(e)).dimension;
            if ((dimension == 1 || dimension == 2) && !assigned.contains(m.elementId(e))) {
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
    return TargetState::Valid;
}

} // namespace fem::setup
