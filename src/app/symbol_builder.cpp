#include "symbol_builder.hpp"

#include "result_display_settings.hpp"

#include <fem/core/beam_element.hpp>
#include <fem/core/dof_map.hpp>
#include <fem/core/element_type.hpp>
#include <fem/core/mesh_surface.hpp>
#include <fem/core/shell.hpp>
#include <fem/geom/region.hpp>
#include <fem/render/region_edge_pick.hpp>

#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <map>
#include <set>
#include <tuple>
#include <unordered_map>
#include <utility>

namespace fem::app {

namespace {

using Eigen::Vector3d;

// A straight bar: its ends and how its assignment orients it.
struct Bar
{
    Vector3d from;
    Vector3d to;
    const core::Assignment* assignment = nullptr;
};

bool isThreeD(core::ElementKind kind)
{
    return kind == core::ElementKind::Truss3D || kind == core::ElementKind::Beam3D;
}

bool isBeam(core::ElementKind kind)
{
    return kind == core::ElementKind::Beam2D || kind == core::ElementKind::Beam3D;
}

// The local axes of a bar; none for a truss without its assignment or a
// degenerate bar.
std::optional<Eigen::Matrix3d> axesOf(const Bar& bar)
{
    const core::ElementKind kind =
        bar.assignment != nullptr ? bar.assignment->kind : core::ElementKind::Beam3D;
    const auto axes = core::beamAxes(
        bar.from, bar.to, bar.assignment != nullptr ? bar.assignment->reference : std::nullopt,
        bar.assignment != nullptr ? bar.assignment->rollAngle : 0.0, kind);
    return axes ? std::optional<Eigen::Matrix3d>(*axes) : std::nullopt;
}

double along(const core::BarPosition& at, double length)
{
    const double s = at.fraction ? at.value : (length > 0.0 ? at.value / length : 0.0);
    return std::clamp(s, 0.0, 1.0);
}

// The symbols of the actions on bars and nodes, wherever they come from.
struct Collector
{
    render::SymbolSet set;
    // Per node position (as a key), the sum of the forces and moments, so
    // that a combination or several loads draw one arrow.
    struct NodeLoad
    {
        Vector3d at;
        Vector3d force = Vector3d::Zero();
        Vector3d moment = Vector3d::Zero();
    };
    std::map<std::tuple<double, double, double>, NodeLoad> nodeLoads;
    std::map<std::tuple<double, double, double>, render::SupportSymbol> supports;
    std::set<std::tuple<double, double, double>> masses; // REQ-033-09

    static std::tuple<double, double, double> key(const Vector3d& p)
    {
        return {p.x(), p.y(), p.z()};
    }

    void support(const Vector3d& at, std::uint8_t held, bool planar)
    {
        auto [it, added] = supports.try_emplace(
            key(at), render::SupportSymbol{.at = at, .held = 0, .planar = planar});
        it->second.held = static_cast<std::uint8_t>(it->second.held | held);
    }

    void nodal(const Vector3d& at, const Vector3d& force, const Vector3d& moment)
    {
        auto [it, added] = nodeLoads.try_emplace(key(at), NodeLoad{.at = at});
        it->second.force += force;
        it->second.moment += moment;
    }

    void distributed(const Bar& bar, const core::DistributedLoad& load, double factor)
    {
        Vector3d start = factor * load.startValue;
        Vector3d end = factor * load.endValue;
        if (load.axes == core::Axes::Local) {
            const auto axes = axesOf(bar);
            if (!axes) {
                return;
            }
            start = *axes * start;
            end = *axes * end;
        }
        const double length = (bar.to - bar.from).norm();
        const double s0 = along(load.from, length);
        const double s1 = along(load.to, length);
        if (s1 <= s0) {
            return;
        }
        set.distributed.push_back({.from = bar.from + s0 * (bar.to - bar.from),
                                   .to = bar.from + s1 * (bar.to - bar.from),
                                   .startValue = start,
                                   .endValue = end});
    }

    void concentrated(const Bar& bar, const core::ConcentratedLoad& load, double factor)
    {
        Vector3d force = factor * load.force;
        Vector3d moment = factor * load.moment;
        if (load.axes == core::Axes::Local) {
            const auto axes = axesOf(bar);
            if (!axes) {
                return;
            }
            force = *axes * force;
            moment = *axes * moment;
        }
        const Vector3d at =
            bar.from + along(load.at, (bar.to - bar.from).norm()) * (bar.to - bar.from);
        if (force.norm() > 0.0) {
            set.forces.push_back({.at = at, .vector = force});
        }
        if (moment.norm() > 0.0) {
            set.moments.push_back({.at = at, .axis = moment});
        }
    }

    void axes(const Bar& bar)
    {
        if (bar.assignment == nullptr || !isBeam(bar.assignment->kind)) {
            return;
        }
        if (const auto a = axesOf(bar)) {
            set.axes.push_back({.at = 0.5 * (bar.from + bar.to), .axes = *a});
        }
    }

    render::SymbolSet finish()
    {
        for (const auto& [k, s] : supports) {
            set.supports.push_back(s);
        }
        for (const auto& [x, y, z] : masses) {
            set.masses.emplace_back(x, y, z);
        }
        for (const auto& [k, l] : nodeLoads) {
            if (l.force.norm() > 0.0) {
                set.forces.push_back({.at = l.at, .vector = l.force});
            }
            if (l.moment.norm() > 0.0) {
                set.moments.push_back({.at = l.at, .axis = l.moment});
            }
        }
        return std::move(set);
    }
};

std::uint8_t heldBits(const setup::SupportItem& support)
{
    unsigned bits = 0;
    for (std::size_t k = 0; k < support.held.size(); ++k) {
        if (support.held.at(k)) {
            bits |= 1U << k;
        }
    }
    return static_cast<std::uint8_t>(bits);
}

// The cases of the active load case or combination, with their factors.
std::vector<std::pair<setup::ItemId, double>> activeTerms(const setup::Document& document)
{
    const auto active = document.activeCase();
    if (!active) {
        return {};
    }
    const setup::ItemId id = *active;
    const setup::Item* item = document.find(id);
    if (item == nullptr) {
        return {};
    }
    if (const auto* c = std::get_if<setup::Combination>(item)) {
        return c->terms;
    }
    return {{id, 1.0}};
}

// ---- On the mesh: the model built. ----

// REQ-025-11: the arrow of a face load at the centroid of face `face` of
// the 3D element `element`: a pressure along the inward normal (towards
// the centroid of the element), a traction as it is.
void faceLoadSymbol(const core::Mesh& mesh, core::ElementIndex element, int face,
                    const core::FaceLoad& load, std::vector<render::ArrowSymbol>& out)
{
    if (face < 0 || face > 255) {
        return;
    }
    const std::vector<core::NodeIndex> nodes =
        core::faceNodes(mesh, {.element = element, .face = static_cast<std::uint8_t>(face)});
    if (nodes.size() < 3) {
        return;
    }
    Vector3d centroid = Vector3d::Zero();
    Vector3d normal = Vector3d::Zero(); // Newell
    for (std::size_t k = 0; k < nodes.size(); ++k) {
        const Vector3d a = mesh.nodeCoordinates(nodes[k]);
        const Vector3d b = mesh.nodeCoordinates(nodes[(k + 1) % nodes.size()]);
        centroid += a;
        normal += a.cross(b);
    }
    centroid /= static_cast<double>(nodes.size());
    Vector3d vector = load.value;
    if (load.kind == core::FaceLoad::Kind::Pressure) {
        if (normal.norm() <= 0.0) {
            return;
        }
        Vector3d inside = Vector3d::Zero();
        const auto all = mesh.elementNodes(element);
        for (const core::NodeIndex n : all) {
            inside += mesh.nodeCoordinates(n);
        }
        inside /= static_cast<double>(all.size());
        Vector3d inward = normal.normalized();
        if (inward.dot(inside - centroid) < 0.0) {
            inward = -inward;
        }
        vector = load.value.x() * inward;
    }
    if (vector.norm() > 0.0) {
        out.push_back({.at = centroid, .vector = vector});
    }
}

// ---- Feature 035: the shells. ----

// The centroid and the normal (Newell, unit; zero for no area) of a 2D
// element, as its nodes run.
struct Facet
{
    Vector3d centroid = Vector3d::Zero();
    Vector3d normal = Vector3d::Zero();
};

std::optional<Facet> facetOf(const core::Mesh& mesh, core::ElementIndex element)
{
    const core::ElementTypeInfo& info = core::elementTypeInfo(mesh.elementType(element));
    if (info.dimension != 2) {
        return std::nullopt;
    }
    const auto nodes = mesh.elementNodes(element).first(static_cast<std::size_t>(info.vertexCount));
    Facet out;
    for (const core::NodeIndex n : nodes) {
        out.centroid += mesh.nodeCoordinates(n) / static_cast<double>(nodes.size());
    }
    for (std::size_t k = 0; k < nodes.size(); ++k) {
        const Vector3d a = mesh.nodeCoordinates(nodes[k]) - out.centroid;
        const Vector3d b = mesh.nodeCoordinates(nodes[(k + 1) % nodes.size()]) - out.centroid;
        out.normal += a.cross(b);
    }
    const double size = out.normal.norm();
    out.normal = size > 0.0 ? Vector3d(out.normal / size) : Vector3d(Vector3d::Zero());
    return out;
}

// The shell assignment of each element of the model.
using ShellOwners = std::unordered_map<core::ElementIndex, const core::ShellAssignment*>;

ShellOwners shellOwners(const core::Mesh& mesh, const core::Model& model)
{
    ShellOwners owners;
    for (const core::ShellAssignment& a : model.shellAssignments) {
        if (const auto elements = core::resolve(mesh, a.elements)) {
            for (const core::ElementIndex e : *elements) {
                owners[e] = &a;
            }
        }
    }
    return owners;
}

// REQ-035-04: one arrow per element loaded, at its centroid: a pressure
// against the normal, already flipped; a traction as it is.
void faceLoadsOfShells(const core::Mesh& mesh, const core::Model& model, const ShellOwners& owners,
                       std::vector<render::ArrowSymbol>& out)
{
    for (const core::ShellLoad& load : model.shellLoads) {
        const auto elements = core::resolve(mesh, load.elements);
        if (!elements) {
            continue;
        }
        for (const core::ElementIndex e : *elements) {
            const auto facet = facetOf(mesh, e);
            if (!facet) {
                continue;
            }
            Vector3d vector = load.value;
            if (load.kind == core::FaceLoad::Kind::Pressure) {
                const auto owner = owners.find(e);
                const bool flip = owner != owners.end() && owner->second->flip;
                vector = (flip ? load.value.x() : -load.value.x()) * facet->normal;
            }
            if (vector.norm() > 0.0) {
                out.push_back({.at = facet->centroid, .vector = vector});
            }
        }
    }
}

// REQ-035-04: the force along each side loaded, and the moment as a few arcs
// along them.
void edgeLoadsOfShells(const core::Mesh& mesh, const core::Model& model, const ShellOwners& owners,
                       render::SymbolSet& out)
{
    constexpr std::size_t kMostArcs = 8; // of each load
    for (const core::ShellEdgeLoad& load : model.shellEdgeLoads) {
        const std::size_t step = std::max<std::size_t>(1, load.sides.size() / kMostArcs);
        for (std::size_t s = 0; s < load.sides.size(); ++s) {
            const core::ElementSide& side = load.sides[s];
            const auto element = mesh.findElement(side.element);
            const auto facet = element ? facetOf(mesh, *element) : std::nullopt;
            if (!facet) {
                continue;
            }
            const auto nodes = mesh.elementNodes(*element);
            const auto vertices = static_cast<std::size_t>(
                core::elementTypeInfo(mesh.elementType(*element)).vertexCount);
            const auto k = static_cast<std::size_t>(side.side);
            if (side.side < 0 || k >= vertices) {
                continue;
            }
            const Vector3d a = mesh.nodeCoordinates(nodes[k]);
            const Vector3d b = mesh.nodeCoordinates(nodes[(k + 1) % vertices]);
            if ((b - a).norm() <= 0.0) {
                continue;
            }
            const Vector3d along = (b - a).normalized();
            Vector3d force = load.force;
            if (load.axes == core::ShellEdgeAxes::Local) {
                // Design 035 §4.4: outward in the plane of the element, along
                // the side, and the normal of the shell.
                const Vector3d outward = along.cross(facet->normal).normalized();
                const auto owner = owners.find(*element);
                const bool flip = owner != owners.end() && owner->second->flip;
                force = load.force.x() * outward + load.force.y() * along +
                        (flip ? -load.force.z() : load.force.z()) * facet->normal;
            }
            if (force.norm() > 0.0) {
                out.distributed.push_back(
                    {.from = a, .to = b, .startValue = force, .endValue = force});
            }
            if (load.moment != 0.0 && s % step == step / 2) {
                out.moments.push_back({.at = 0.5 * (a + b), .axis = load.moment * along});
            }
        }
    }
}

// The cosine between two normals of a face shown as flat: about 2.5 degrees.
constexpr double kFlatFace = 0.999;

// REQ-035-12: the local axes (x, y, normal) of the shells of an assignment:
// once on a flat face, a few times on a curved one.
void shellAxesSymbols(const core::Mesh& mesh, const setup::MeshContext& context,
                      const setup::ShellAssignmentItem& item, std::vector<render::AxesSymbol>& out)
{
    const auto show = [&](core::ElementIndex e) {
        const auto facet = facetOf(mesh, e);
        if (!facet || facet->normal.isZero()) {
            return;
        }
        const core::ShellFrame frame = core::shellFrame(
            item.data.flip ? Vector3d(-facet->normal) : facet->normal, item.data.reference);
        Eigen::Matrix3d axes;
        axes.col(0) = frame.x;
        axes.col(1) = frame.y();
        axes.col(2) = frame.normal;
        out.push_back({.at = facet->centroid, .axes = axes});
    };
    const auto face = [&](const std::vector<core::ElementIndex>& elements) {
        constexpr std::size_t kOfCurved = 4;
        std::vector<std::pair<core::ElementIndex, Facet>> facets;
        Vector3d middle = Vector3d::Zero();
        for (const core::ElementIndex e : elements) {
            if (const auto facet = facetOf(mesh, e)) {
                facets.emplace_back(e, *facet);
                middle += facet->centroid;
            }
        }
        if (facets.empty()) {
            return;
        }
        middle /= static_cast<double>(facets.size());
        const bool flat = std::ranges::all_of(facets, [&](const auto& f) {
            return f.second.normal.dot(facets.front().second.normal) >= kFlatFace;
        });
        if (flat) {
            show(std::ranges::min_element(facets, {}, [&](const auto& f) {
                     return (f.second.centroid - middle).squaredNorm();
                 })->first);
            return;
        }
        const std::size_t count = std::min(kOfCurved, facets.size());
        for (std::size_t k = 0; k < count; ++k) {
            show(facets[(2 * k + 1) * facets.size() / (2 * count)].first);
        }
    };
    const setup::Targets& targets = item.targets;
    if (context.map) {
        for (const geom::EntityId id : targets.entities) {
            bool faces = false;
            for (const mesher::SurfaceFaceOrigin& f : context.map->surfaceFaces) {
                if (f.entity == id) {
                    face(f.elements);
                    faces = true;
                }
            }
            if (faces) {
                continue;
            }
            std::vector<core::ElementIndex> ofRegion;
            const auto& origins = context.map->elements;
            for (std::size_t e = 0; e < origins.size(); ++e) {
                if (origins[e].entity == id) {
                    ofRegion.push_back(static_cast<core::ElementIndex>(e));
                }
            }
            face(ofRegion);
        }
    }
    for (const setup::GroupTarget& g : targets.groups) {
        if (const core::Group* group = mesh.findGroup(g.name, g.dimension)) {
            face({group->elements.begin(), group->elements.end()});
        }
    }
    if (!targets.elements.empty() && targets.meshGeneration == context.generation) {
        std::vector<core::ElementIndex> picked;
        for (const core::ExternalId id : targets.elements) {
            if (const auto e = mesh.findElement(id)) {
                picked.push_back(*e);
            }
        }
        face(picked);
    }
}

render::SymbolSet onMesh(const setup::Document& document, const geom::Drawing& drawing,
                         const setup::MeshContext& context, const SymbolOptions& options)
{
    const core::Mesh& mesh = *context.mesh;
    const auto active = document.activeCase();
    const core::Model model =
        setup::buildModel(document, drawing, context, {.item = active.value_or(setup::ItemId{})})
            .model;
    bool threeD = !mesh.liesInXYPlane();
    std::unordered_map<core::ElementIndex, const core::Assignment*> assigned;
    for (const core::Assignment& a : model.assignments) {
        threeD = threeD || isThreeD(a.kind);
        if (const auto elements = core::resolve(mesh, a.elements)) {
            for (const core::ElementIndex e : *elements) {
                assigned[e] = &a;
            }
        }
    }
    const auto barOf = [&](core::ElementIndex e) -> std::optional<Bar> {
        const core::ElementType type = mesh.elementType(e);
        if (type != core::ElementType::Line2 && type != core::ElementType::Line3) {
            return std::nullopt;
        }
        const auto nodes = mesh.elementNodes(e);
        const auto found = assigned.find(e);
        return Bar{.from = mesh.nodeCoordinates(nodes[0]),
                   .to = mesh.nodeCoordinates(nodes[1]),
                   .assignment = found != assigned.end() ? found->second : nullptr};
    };

    Collector out;
    // Supports: the dofs held (value 0) per node; settlements are loads.
    std::unordered_map<core::NodeIndex, unsigned> held;
    for (const core::Restraint& r : model.restraints) {
        if (const auto nodes = core::resolve(mesh, r.nodes)) {
            for (const core::NodeIndex n : *nodes) {
                held[n] |= 1U << static_cast<unsigned>(r.dof);
            }
        }
    }
    for (const auto& [node, bits] : held) {
        out.support(mesh.nodeCoordinates(node), static_cast<std::uint8_t>(bits), !threeD);
    }
    for (const core::NodalMass& m : model.nodalMasses) {
        if (const auto nodes = core::resolve(mesh, m.nodes)) {
            for (const core::NodeIndex n : *nodes) {
                out.masses.insert(Collector::key(mesh.nodeCoordinates(n)));
            }
        }
    }
    // REQ-036-10: the nodes that follow the solids.
    for (const core::NodeIndex n : core::connectedNodes(model)) {
        out.set.connections.push_back(mesh.nodeCoordinates(n));
    }
    for (const core::NodalForce& f : model.nodalForces) {
        if (const auto nodes = core::resolve(mesh, f.nodes)) {
            for (const core::NodeIndex n : *nodes) {
                out.nodal(mesh.nodeCoordinates(n), f.force, f.moment);
            }
        }
    }
    const auto onBars = [&](const core::ElementTarget& target, const auto& add) {
        if (const auto elements = core::resolve(mesh, target)) {
            for (const core::ElementIndex e : *elements) {
                if (const auto bar = barOf(e)) {
                    add(*bar);
                }
            }
        }
    };
    for (const core::DistributedLoad& l : model.distributedLoads) {
        onBars(l.elements, [&](const Bar& bar) { out.distributed(bar, l, 1.0); });
    }
    for (const core::ConcentratedLoad& l : model.concentratedLoads) {
        onBars(l.elements, [&](const Bar& bar) { out.concentrated(bar, l, 1.0); });
    }
    // REQ-025-11: one arrow per face loaded, at its centroid.
    for (const core::FaceLoad& l : model.faceLoads) {
        for (const core::ElementFace& f : l.faces) {
            if (const auto e = mesh.findElement(f.element)) {
                faceLoadSymbol(mesh, *e, f.face, l, out.set.forces);
            }
        }
    }
    // REQ-035-04, 12: the loads of the shells, and the axes of the assignment
    // chosen.
    const render::SymbolSet shells = shellLoadSymbols(mesh, model);
    const auto append = [](auto& to, const auto& from) {
        to.insert(to.end(), from.begin(), from.end());
    };
    append(out.set.forces, shells.forces);
    append(out.set.moments, shells.moments);
    append(out.set.distributed, shells.distributed);
    if (const setup::Item* chosen =
            options.shellAxesOf ? document.find(*options.shellAxesOf) : nullptr) {
        if (const auto* item = std::get_if<setup::ShellAssignmentItem>(chosen)) {
            shellAxesSymbols(mesh, context, *item, out.set.axes);
        }
    }
    // REQ-010-09: the local axes.
    if (options.axes == AxesShown::All) {
        for (const auto& [e, a] : assigned) {
            if (const auto bar = barOf(e)) {
                out.axes(*bar);
            }
        }
    } else if (options.axes == AxesShown::Selected) {
        std::set<core::ElementIndex> chosen;
        for (const core::ExternalId id : options.axesOf.elements) {
            if (const auto e = mesh.findElement(id)) {
                chosen.insert(*e);
            }
        }
        // Selected entities: their elements through the map of MESH.
        if (context.map && !options.axesOf.entities.empty()) {
            const std::set<geom::EntityId> entities(options.axesOf.entities.begin(),
                                                    options.axesOf.entities.end());
            const auto& origins = context.map->elements;
            for (std::size_t e = 0; e < origins.size(); ++e) {
                if (entities.contains(origins[e].entity)) {
                    chosen.insert(static_cast<core::ElementIndex>(e));
                }
            }
        }
        for (const core::ElementIndex e : chosen) {
            if (const auto bar = barOf(e)) {
                out.axes(*bar);
            }
        }
    }
    return out.finish();
}

// ---- Without a mesh: the entities of the drawing. ----

render::SymbolSet onDrawing(const setup::Document& document, const geom::Drawing& drawing,
                            const SymbolOptions& options)
{
    // The assignment of each entity (the last one wins, as assign() keeps
    // one per target).
    std::unordered_map<std::uint64_t, const core::Assignment*> assigned;
    bool threeD = false;
    for (const setup::Item& item : document.items()) {
        if (const auto* bars = std::get_if<setup::BarAssignment>(&item)) {
            threeD = threeD || isThreeD(bars->data.kind);
            for (const geom::EntityId id : bars->targets.entities) {
                assigned[static_cast<std::uint64_t>(id)] = &bars->data;
            }
        }
    }
    for (const geom::Entity& entity : drawing.entities()) {
        for (const geom::Vec3& p : geom::verticesOf(entity)) {
            threeD = threeD || std::abs(p.z()) > 0.0;
        }
    }
    const auto barsOf = [&](geom::EntityId id) {
        std::vector<Bar> bars;
        const geom::Entity* entity = drawing.find(id);
        if (entity == nullptr) {
            return bars;
        }
        const auto found = assigned.find(static_cast<std::uint64_t>(id));
        for (const geom::Segment& s : geom::segmentsOf(*entity)) {
            bars.push_back({.from = s.a,
                            .to = s.b,
                            .assignment = found != assigned.end() ? found->second : nullptr});
        }
        return bars;
    };
    const auto verticesOf = [&](geom::EntityId id) {
        const geom::Entity* entity = drawing.find(id);
        return entity != nullptr ? geom::verticesOf(*entity) : std::vector<geom::Vec3>{};
    };

    Collector out;
    // REQ-035-06: a support on an edge of a surface: at its ends and, on a
    // curve, between them.
    const auto edgeSupport = [&](const std::vector<Vector3d>& points,
                                 const setup::SupportItem& support) {
        if (!points.empty()) {
            for (const std::size_t k : {std::size_t{0}, points.size() / 2, points.size() - 1}) {
                out.support(points[k], heldBits(support), false);
            }
        }
    };
    for (const setup::Item& item : document.items()) {
        if (const auto* support = std::get_if<setup::SupportItem>(&item)) {
            for (const setup::SurfaceEdgeTarget& e : support->targets.surfaceEdges) {
                edgeSupport(
                    render::surfaceEdgePoints(drawing, {.surface = e.surface, .edge = e.edge}),
                    *support);
            }
            for (const geom::EntityId id : support->targets.entities) {
                for (const geom::Vec3& p : verticesOf(id)) {
                    out.support(p, heldBits(*support), !threeD);
                }
            }
        } else if (const auto* mass = std::get_if<setup::NodalMassItem>(&item)) {
            for (const geom::EntityId id : mass->targets.entities) {
                for (const geom::Vec3& p : verticesOf(id)) {
                    out.masses.insert(Collector::key(p));
                }
            }
        }
    }
    for (const auto& [loadCase, factor] : activeTerms(document)) {
        for (const setup::Item& item : document.items()) {
            const auto* load = std::get_if<setup::LoadItem>(&item);
            if (load == nullptr || load->loadCase != loadCase) {
                continue;
            }
            for (const geom::EntityId id : load->targets.entities) {
                if (const auto* f = std::get_if<core::NodalForce>(&load->action)) {
                    for (const geom::Vec3& p : verticesOf(id)) {
                        out.nodal(p, factor * f->force, factor * f->moment);
                    }
                } else if (const auto* d = std::get_if<core::DistributedLoad>(&load->action)) {
                    for (const Bar& bar : barsOf(id)) {
                        out.distributed(bar, *d, factor);
                    }
                } else if (const auto* c = std::get_if<core::ConcentratedLoad>(&load->action)) {
                    for (const Bar& bar : barsOf(id)) {
                        out.concentrated(bar, *c, factor);
                    }
                }
            }
        }
    }
    if (options.axes != AxesShown::None) {
        for (const auto& [id, a] : assigned) {
            const geom::EntityId entity{id};
            if (options.axes == AxesShown::Selected &&
                std::ranges::find(options.axesOf.entities, entity) ==
                    options.axesOf.entities.end()) {
                continue;
            }
            for (const Bar& bar : barsOf(entity)) {
                out.axes(bar);
            }
        }
    }
    return out.finish();
}

// ---- REQ-024-11: the loads on region edges, from the drawing always. ----

// The points of a region edge in loop order, and the normal of its region;
// empty when the edge is not there.
std::pair<std::vector<Vector3d>, Vector3d> edgePath(const geom::Drawing& drawing,
                                                    const setup::RegionEdgeTarget& target)
{
    const geom::Entity* entity = drawing.find(target.region);
    const auto* region =
        entity != nullptr ? std::get_if<geom::RegionEntity>(&entity->shape) : nullptr;
    if (region == nullptr || target.loop < 0 ||
        static_cast<std::size_t>(target.loop) >= region->loops.size()) {
        return {};
    }
    const auto& loop = region->loops[static_cast<std::size_t>(target.loop)];
    if (target.edge < 0 || static_cast<std::size_t>(target.edge) >= loop.size()) {
        return {};
    }
    std::vector<Vector3d> points = render::regionEdgePoints(
        drawing, {.region = target.region, .loop = target.loop, .edge = target.edge});
    if (loop[static_cast<std::size_t>(target.edge)].reversed) {
        std::ranges::reverse(points);
    }
    return {std::move(points), region->normal.normalized()};
}

// The arrows of an edge load along each chord of the edge: the region on
// the left of the loop order (outer loop counterclockwise, holes
// clockwise), so the inward normal is normal x tangent.
void edgeLoadSymbols(const setup::EdgeLoad& load, const geom::Drawing& drawing,
                     const setup::RegionEdgeTarget& target, double factor,
                     std::vector<render::DistributedSymbol>& out)
{
    const auto path = edgePath(drawing, target);
    const std::vector<Vector3d>& points = path.first;
    const Vector3d normal = path.second;
    if (points.size() < 2) {
        return;
    }
    double total = 0.0;
    std::vector<double> at{0.0};
    for (std::size_t k = 1; k < points.size(); ++k) {
        total += (points[k] - points[k - 1]).norm();
        at.push_back(total);
    }
    if (total <= 0.0) {
        return;
    }
    const auto valueAt = [&](double s) -> Eigen::Vector2d {
        return load.linear ? Eigen::Vector2d((1.0 - s) * load.start + s * load.end) : load.start;
    };
    for (std::size_t k = 1; k < points.size(); ++k) {
        const Vector3d chord = points[k] - points[k - 1];
        if (chord.norm() <= 0.0) {
            continue;
        }
        const Vector3d tangent = chord.normalized();
        const Vector3d inward = normal.cross(tangent).normalized();
        const auto vectorOf = [&](const Eigen::Vector2d& v) -> Vector3d {
            if (load.kind == setup::EdgeLoad::Kind::Pressure) {
                return factor * v.x() * inward; // positive pushes into the region
            }
            if (load.axes == core::EdgeAxes::Global) {
                return factor * Vector3d(v.x(), v.y(), 0.0);
            }
            return factor * (-v.x() * inward + v.y() * tangent); // normal outward
        };
        out.push_back({.from = points[k - 1],
                       .to = points[k],
                       .startValue = vectorOf(valueAt(at[k - 1] / total)),
                       .endValue = vectorOf(valueAt(at[k] / total))});
    }
}

std::vector<render::DistributedSymbol> edgeLoads(const setup::Document& document,
                                                 const geom::Drawing& drawing)
{
    std::vector<render::DistributedSymbol> out;
    for (const auto& [loadCase, factor] : activeTerms(document)) {
        for (const setup::Item& item : document.items()) {
            const auto* load = std::get_if<setup::LoadItem>(&item);
            const auto* edge =
                load != nullptr ? std::get_if<setup::EdgeLoad>(&load->action) : nullptr;
            if (edge == nullptr || load->loadCase != loadCase) {
                continue;
            }
            for (const setup::RegionEdgeTarget& target : load->targets.regionEdges) {
                edgeLoadSymbols(*edge, drawing, target, factor, out);
            }
        }
    }
    return out;
}

} // namespace

render::SymbolSet shellLoadSymbols(const core::Mesh& mesh, const core::Model& model)
{
    render::SymbolSet out;
    if (!model.shellLoads.empty() || !model.shellEdgeLoads.empty()) {
        const ShellOwners owners = shellOwners(mesh, model);
        faceLoadsOfShells(mesh, model, owners, out.forces);
        edgeLoadsOfShells(mesh, model, owners, out);
    }
    return out;
}

render::SymbolSet buildSymbols(const setup::Document& document, const geom::Drawing& drawing,
                               const setup::MeshContext& mesh, const SymbolOptions& options)
{
    render::SymbolSet base = mesh.mesh ? onMesh(document, drawing, mesh, options)
                                       : onDrawing(document, drawing, options);
    // REQ-024-11: the edge loads follow the region edges, mesh or not.
    for (render::DistributedSymbol const& d : edgeLoads(document, drawing)) {
        base.distributed.push_back(d);
    }
    return withResults(base, options);
}

render::SymbolSet withResults(const render::SymbolSet& base, const SymbolOptions& options)
{
    render::SymbolSet set;
    set.supports = base.supports;
    set.masses = base.masses;
    set.connections = base.connections;
    set.axes = base.axes;
    if (options.loadsShown) {
        set.forces = base.forces;
        set.moments = base.moments;
        set.distributed = base.distributed;
    }
    set.reactionForces = options.reactionForces;
    set.reactionMoments = options.reactionMoments;
    return set;
}

ReactionSymbols reactionSymbols(const setup::AnalysisResult& result, int instant)
{
    ReactionSymbols out;
    const core::StaticResult* solved = staticOf(result, instant);
    if (solved == nullptr || !result.mesh) {
        return out;
    }
    double largestForce = 0.0;
    double largestMoment = 0.0;
    for (const core::NodeIndex node : result.supported) {
        const auto n = static_cast<std::size_t>(node);
        if (n < solved->reactions.size()) {
            largestForce = std::max(largestForce, solved->reactions[n].cwiseAbs().maxCoeff());
        }
        if (n < solved->reactionMoments.size()) {
            largestMoment =
                std::max(largestMoment, solved->reactionMoments[n].cwiseAbs().maxCoeff());
        }
    }
    constexpr double kNegligible = 1e-9;
    for (const core::NodeIndex node : result.supported) {
        const auto n = static_cast<std::size_t>(node);
        const Eigen::Vector3d at = result.mesh->nodeCoordinates(node);
        for (int k = 0; k < 3; ++k) {
            if (n < solved->reactions.size()) {
                const double v = solved->reactions[n](k);
                if (std::abs(v) > kNegligible * largestForce) {
                    out.forces.push_back({.at = at, .vector = v * Eigen::Vector3d::Unit(k)});
                }
            }
            if (n < solved->reactionMoments.size()) {
                const double v = solved->reactionMoments[n](k);
                if (std::abs(v) > kNegligible * largestMoment) {
                    out.moments.push_back({.at = at, .axis = v * Eigen::Vector3d::Unit(k)});
                }
            }
        }
    }
    return out;
}

} // namespace fem::app
