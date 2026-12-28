#include "detail/model_validation.hpp"

#include "detail/solid_ties.hpp"

#include <fem/core/beam_iso.hpp>
#include <fem/core/beam_state.hpp>
#include <fem/core/element_integration.hpp>
#include <fem/core/element_type.hpp>
#include <fem/core/mesh.hpp>
#include <fem/core/mesh_surface.hpp>
#include <fem/core/quadrature.hpp>
#include <fem/core/shape_functions.hpp>

#include <tbb/blocked_range.h>
#include <tbb/parallel_for.h>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <Eigen/LU>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <map>
#include <optional>
#include <set>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <variant>
#include <vector>

namespace fem::core::detail {

namespace {

constexpr double kPlaneTolerance = 1e-9;     // of the bounding box diagonal
constexpr double kFlexibleTolerance = 1e-9;  // of the length between the nodes
constexpr double kPositionTolerance = 1e-9;  // of the flexible length
constexpr double kSymmetryTolerance = 1e-12; // shear centre off y, of sqrt(A)
constexpr double kNoArea = 1e-12;            // of the square of the longest side
constexpr std::size_t kListedElements = 10;

std::string itemLabel(std::string_view kind, std::size_t position)
{
    return std::string(kind) + " " + std::to_string(position + 1);
}

// REQ-028-07: the shape functions of a quadratic type at the points of its
// full rule and at its nodes, computed once (they do not depend on the
// element); empty for the types without quadratic faces.
struct JacobianShapes
{
    std::span<const QuadraturePoint> points;
    std::vector<ShapeValues> atPoints;
    std::vector<ShapeValues> atNodes;
};

const JacobianShapes& jacobianShapes(ElementType type, bool axisymmetric)
{
    static const auto tables = [] {
        std::vector<JacobianShapes> all(static_cast<std::size_t>(kElementTypeCount) * 2);
        for (const ElementType t : allElementTypes()) {
            if (!hasQuadraticFaces(t)) {
                continue;
            }
            for (const bool a : {false, true}) {
                JacobianShapes& shapes = all[(static_cast<std::size_t>(t) * 2) + (a ? 1 : 0)];
                shapes.points = integrationRule(t, Integration::Full, a);
                for (const QuadraturePoint& point : shapes.points) {
                    evaluateShape(t, point.xi, shapes.atPoints.emplace_back());
                }
                for (const auto& xi : referenceNodeCoordinates(t)) {
                    evaluateShape(t, xi, shapes.atNodes.emplace_back());
                }
            }
        }
        return all;
    }();
    return tables[(static_cast<std::size_t>(type) * 2) + (axisymmetric ? 1 : 0)];
}

// What jacobianFault() finds: no fault, a fault at an integration point, or
// (>= 0) the local node where det J has the wrong sign.
constexpr int kJacobianOk = -1;
constexpr int kJacobianAtPoint = -2;

bool needsShearModulus(const Assignment& assignment)
{
    return assignment.kind == ElementKind::Beam3D ||
           (isBeam(assignment.kind) && assignment.theory == BeamTheory::Timoshenko);
}

bool hasGenericProperties(const Section& section)
{
    return section.area || section.inertiaY || section.inertiaZ || section.productOfInertia ||
           section.torsionConstant || section.shearCentre || section.shearAreaY ||
           section.shearAreaZ;
}

class Validator
{
public:
    explicit Validator(const Model& model)
        : m_model(model)
        , m_mesh(*model.mesh)
    {}

    ValidationTables run()
    {
        const auto elements = static_cast<std::size_t>(m_mesh.elementCount());
        m_tables.owner.assign(elements, kNoAssignment);
        m_tables.nodeDofs.assign(static_cast<std::size_t>(m_mesh.nodeCount()), 0);
        m_tables.sections.assign(m_model.sections.size(), nullptr);
        m_tables.offsetOf.assign(elements, kNoItem);
        m_tables.foundationOf.assign(elements, kNoItem);
        m_tables.connectionOf.assign(elements, {kNoItem, kNoItem});
        m_flexible.assign(elements, -1.0);
        m_valid.assign(m_model.assignments.size(), false);
        m_tables.planeOwner.assign(elements, kNoAssignment);
        m_tables.inactive.assign(elements, 0);
        m_tables.solidOwner.assign(elements, kNoAssignment);
        m_tables.shellOwner.assign(elements, kNoAssignment);
        for (ElementIndex element = 0; element < m_mesh.elementCount(); ++element) {
            if (elementTypeInfo(m_mesh.elementType(element)).dimension == 3) {
                m_solidMesh = true;
                break;
            }
        }
        for (const Assignment& assignment : m_model.assignments) {
            m_tables.hasBeams = m_tables.hasBeams || isBeam(assignment.kind);
        }
        checkInactive();
        checkAssignments();
        checkPlaneAssignments();
        checkSolidAssignments();
        checkShellAssignments();
        checkUnassigned();
        checkConnections();
        checkOffsets();
        checkFoundations();
        checkWarpingEnds();
        checkBars();
        checkPlanes();
        checkSolids();
        checkShells();
        checkQuadraticJacobians();
        checkConformity();
        checkArcMiddles();
        checkThermal();
        checkInitialStrains();
        checkPlaneInitialStrains();
        checkSolidInitialStrains();
        checkGradients();
        checkDistributedLoads();
        checkConcentratedLoads();
        checkRestraints();
        checkForces();
        checkEdgeLoads();
        checkEdgeSprings();
        checkNodalSprings();
        checkNodalMasses();
        checkFaceLoads();
        checkFaceSprings();
        checkShellLoads();
        checkShellEdgeLoads();
        checkShellSprings();
        checkShellGradients();
        checkSolidConnections();
        return std::move(m_tables);
    }

    std::vector<ModelIssue> issues() { return std::move(m_issues); }

private:
    void add(std::string message) { m_issues.push_back({.message = std::move(message)}); }
    // REQ-025-08: a problem that does not keep the model from being solved.
    void warn(std::string message)
    {
        m_issues.push_back({.message = std::move(message), .warning = true});
    }

    // For the problems of shared items (materials, sections), said once.
    void addOnce(std::string message)
    {
        if (m_said.insert(message).second) {
            add(std::move(message));
        }
    }

    [[nodiscard]] std::string elementName(ElementIndex element) const
    {
        return "element " + std::to_string(m_mesh.elementId(element));
    }

    [[nodiscard]] std::string nodeName(NodeIndex node) const
    {
        return "node " + std::to_string(m_mesh.nodeId(node));
    }

    [[nodiscard]] int ownerOf(ElementIndex element) const
    {
        return m_tables.owner[static_cast<std::size_t>(element)];
    }

    [[nodiscard]] const PlaneAssignment* planeAssignmentOf(ElementIndex element) const
    {
        const int owner = m_tables.planeOwner[static_cast<std::size_t>(element)];
        return owner == kNoAssignment ? nullptr
                                      : &m_model.planeAssignments[static_cast<std::size_t>(owner)];
    }

    [[nodiscard]] const Assignment* assignmentOf(ElementIndex element) const
    {
        const int owner = ownerOf(element);
        return owner == kNoAssignment ? nullptr
                                      : &m_model.assignments[static_cast<std::size_t>(owner)];
    }

    // The density of a self-weight. REQ-033-09: with nodal masses it may be
    // zero (a structure without mass that carries them).
    [[nodiscard]] bool hasWeight(const Material& material) const
    {
        const double density = material.density.value_or(-1.0);
        return density > 0.0 || (density == 0.0 && !m_model.nodalMasses.empty());
    }

    // Material problems; true when it can be used by the assignment.
    bool checkMaterial(const Material& material, const Assignment& assignment)
    {
        const std::string name = "Material " + quoted(material.name);
        bool valid = true;
        if (!(material.youngsModulus.value_or(0.0) > 0.0)) {
            addOnce(name + ": the Young's modulus must be given and positive.");
            valid = false;
        }
        if (m_model.gravity && !hasWeight(material)) {
            addOnce(name + ": the density must be given and positive for the self-weight.");
        }
        if (needsShearModulus(assignment)) {
            const double nu = material.poissonsRatio.value_or(1.0);
            if (!(nu > -1.0) || !(nu < 0.5)) {
                addOnce(name +
                        ": the Poisson's ratio must be given and between -1 and 0.5 for beams.");
                valid = false;
            }
        }
        return valid;
    }

    // Section problems for the use of the assignment; true when usable.
    bool checkSection(const Section& section, const Assignment& assignment)
    {
        const std::string name = "Section " + quoted(section.name);
        if (section.shape && hasGenericProperties(section)) {
            addOnce(name + ": give either a shape or its properties, not both.");
            return false;
        }
        const auto index = static_cast<std::size_t>(&section - m_model.sections.data());
        if (!m_tables.sections.at(index)) {
            auto solution = solveSection(section);
            if (!solution) {
                addOnce(solution.error().message);
                return false;
            }
            m_tables.sections.at(index) = std::move(*solution);
        }
        const SectionProperties* properties = &m_tables.sections.at(index)->properties();
        if (!section.shape && !(section.area.value_or(0.0) > 0.0)) {
            addOnce(name + ": the area must be given and positive.");
            return false;
        }
        if (!isBeam(assignment.kind)) {
            return true;
        }
        bool valid = true;
        if (!section.shape) {
            const bool space = assignment.kind == ElementKind::Beam3D;
            if (!(section.inertiaZ.value_or(0.0) > 0.0)) {
                addOnce(name + ": the inertia Iz must be given and positive for beams.");
                valid = false;
            }
            if (space && !(section.inertiaY.value_or(0.0) > 0.0)) {
                addOnce(name + ": the inertia Iy must be given and positive for 3D beams.");
                valid = false;
            }
            if (space && !(section.torsionConstant.value_or(0.0) > 0.0)) {
                addOnce(name + ": the torsion constant J must be given and positive for 3D beams.");
                valid = false;
            }
            const double iy = section.inertiaY.value_or(0.0);
            const double iz = section.inertiaZ.value_or(0.0);
            const double iyz = section.productOfInertia.value_or(0.0);
            if (space && iy > 0.0 && iz > 0.0 && !(iy * iz - iyz * iyz > 0.0)) {
                addOnce(name + ": Iy Iz - Iyz^2 must be positive.");
                valid = false;
            }
        }
        if (assignment.theory == BeamTheory::Timoshenko &&
            (!(properties->shearAreaY.value_or(0.0) > 0.0) ||
             !(properties->shearAreaZ.value_or(0.0) > 0.0))) {
            addOnce(name + ": the shear areas Asy and Asz must be given and positive for "
                           "Timoshenko beams.");
            valid = false;
        }
        if (assignment.kind == ElementKind::Beam2D &&
            (properties->principalAngle != 0.0 ||
             std::abs(properties->shearCentre.y()) >
                 kSymmetryTolerance * std::sqrt(properties->area))) {
            addOnce(name + ": a 2D beam needs a section symmetric about its local y axis.");
            valid = false;
        }
        return valid;
    }

    // REQ-008d-17: warping is for 3D beams whose section warps.
    bool checkWarping(const std::string& label, const Section& section,
                      const Assignment& assignment)
    {
        if (!assignment.warping) {
            return true;
        }
        if (assignment.kind != ElementKind::Beam3D) {
            add(label + ": warping (torsion with Vlasov's theory) is only for 3D beams.");
            return false;
        }
        const auto index = static_cast<std::size_t>(&section - m_model.sections.data());
        const auto& solved = m_tables.sections.at(index);
        const double iw =
            solved ? solved->properties().warpingConstant : section.warpingConstant.value_or(0.0);
        if (iw > 0.0) {
            return true;
        }
        if (section.shape) {
            add(label + ": section " + quoted(section.name) +
                " does not warp (its warping constant Iw is zero): it cannot have warping.");
        } else {
            add(label + ": warping needs the warping constant Iw of section " +
                quoted(section.name) + ", given and positive.");
        }
        return false;
    }

    void checkAssignments()
    {
        const auto& assignments = m_model.assignments;
        for (std::size_t i = 0; i < assignments.size(); ++i) {
            const Assignment& assignment = assignments[i];
            const std::string label = itemLabel("Assignment", i);
            bool valid = true;
            if (const Material* material = m_model.findMaterial(assignment.material)) {
                valid = checkMaterial(*material, assignment) && valid;
            } else {
                add(label + ": material " + quoted(assignment.material) + " does not exist.");
                valid = false;
            }
            if (const Section* section = m_model.findSection(assignment.section)) {
                valid = checkSection(*section, assignment) && valid;
                valid = checkWarping(label, *section, assignment) && valid;
            } else {
                add(label + ": section " + quoted(assignment.section) + " does not exist.");
                valid = false;
            }
            m_valid[i] = valid;
            const auto elements = resolve(m_mesh, assignment.elements);
            if (!elements) {
                add(label + ": " + elements.error().message);
                continue;
            }
            for (const ElementIndex element : *elements) {
                int& owner = m_tables.owner[static_cast<std::size_t>(element)];
                if (owner != kNoAssignment) {
                    add("The " + elementName(element) + " has two assignments (" +
                        std::to_string(owner + 1) + " and " + std::to_string(i + 1) + ").");
                    continue;
                }
                owner = static_cast<int>(i);
            }
        }
    }

    void checkUnassigned()
    {
        std::vector<ElementIndex> missing;
        std::vector<ElementIndex> missingSolids;
        bool anyAssigned = false;
        for (ElementIndex element = 0; element < m_mesh.elementCount(); ++element) {
            const auto e = static_cast<std::size_t>(element);
            const bool owned =
                ownerOf(element) != kNoAssignment || m_tables.planeOwner[e] != kNoAssignment ||
                m_tables.solidOwner[e] != kNoAssignment || m_tables.shellOwner[e] != kNoAssignment;
            if (m_tables.inactive[e] != 0) {
                // REQ-024-10: inactive elements need no assignment, and take
                // no part even with one.
                if (owned) {
                    add("The " + elementName(element) +
                        " is inactive (a line on a region border) but has an assignment.");
                }
                continue;
            }
            const int dimension = elementTypeInfo(m_mesh.elementType(element)).dimension;
            if (owned) {
                anyAssigned = true;
            } else if (m_solidMesh && dimension > 0) {
                // REQ-025-07, 08: in a mesh with 3D elements, the unassigned
                // lines and faces only carry targets; the unassigned 3D
                // elements are left out with a warning.
                m_tables.inactive[e] = 1;
                if (dimension == 3) {
                    missingSolids.push_back(element);
                }
            } else if (dimension > 0) {
                missing.push_back(element);
            }
        }
        if (!anyAssigned) {
            add("No element has an assignment: the model is empty.");
            return;
        }
        if (!missingSolids.empty()) {
            warnUnassignedSolids(missingSolids);
        }
        if (missing.empty()) {
            return;
        }
        std::string list;
        for (std::size_t k = 0; k < std::min(missing.size(), kListedElements); ++k) {
            list += (k == 0 ? "" : ", ") + std::to_string(m_mesh.elementId(missing[k]));
        }
        if (missing.size() > kListedElements) {
            list += " and " + std::to_string(missing.size() - kListedElements) + " more";
        }
        add("Elements without an assignment: " + list + ".");
    }

    // REQ-025-08: the count and a group of volumes (or an element) as an
    // example.
    void warnUnassignedSolids(const std::vector<ElementIndex>& missing)
    {
        const ElementIndex first = missing.front();
        std::string example = "for example the " + elementName(first);
        for (const Group& group : m_mesh.groups()) {
            if (group.dimension == 3 && std::ranges::binary_search(group.elements, first)) {
                example = "for example in the group " + quoted(group.name);
                break;
            }
        }
        const std::string count = std::to_string(missing.size());
        warn(count + (missing.size() == 1 ? " 3D element has" : " 3D elements have") +
             " no solid assignment (" + example +
             "): " + (missing.size() == 1 ? "it is" : "they are") + " left out of the analysis.");
    }

    // The elements of a beam-only item that are beams; the others are a
    // problem. Unassigned elements are reported elsewhere.
    std::vector<ElementIndex> beamsOf(const std::string& label, const ElementTarget& target)
    {
        const auto elements = resolve(m_mesh, target);
        if (!elements) {
            add(label + ": " + elements.error().message);
            return {};
        }
        std::vector<ElementIndex> beams;
        for (const ElementIndex element : *elements) {
            const Assignment* assignment = assignmentOf(element);
            if (assignment == nullptr) {
                continue;
            }
            if (!isBeam(assignment->kind)) {
                add(label + ": the " + elementName(element) + " is not a beam.");
                continue;
            }
            beams.push_back(element);
        }
        return beams;
    }

    // Records `item` in `slot`, or reports the second one.
    void claim(int& slot, std::size_t item, ElementIndex element, std::string_view what)
    {
        if (slot != kNoItem) {
            add("The " + elementName(element) + " has two " + std::string(what) + " (" +
                std::to_string(slot + 1) + " and " + std::to_string(item + 1) + ").");
            return;
        }
        slot = static_cast<int>(item);
    }

    // REQ-008-11, 12
    void checkConnections()
    {
        const auto& connections = m_model.endConnections;
        for (std::size_t i = 0; i < connections.size(); ++i) {
            const std::string label = itemLabel("End connection", i);
            const EndConnection& connection = connections[i];
            if (std::ranges::any_of(connection.stiffness, [](const std::optional<double>& k) {
                    return k && !(*k >= 0.0);
                })) {
                add(label + ": the stiffness must not be negative.");
            }
            for (const ElementIndex element : beamsOf(label, connection.elements)) {
                auto& slots = m_tables.connectionOf[static_cast<std::size_t>(element)];
                if (connection.end != BarEnd::End) {
                    claim(slots[0], i, element, "end connections at its start");
                }
                if (connection.end != BarEnd::Start) {
                    claim(slots[1], i, element, "end connections at its end");
                }
            }
        }
    }

    // REQ-008-14
    void checkOffsets()
    {
        const auto& offsets = m_model.rigidOffsets;
        for (std::size_t i = 0; i < offsets.size(); ++i) {
            for (const ElementIndex element :
                 beamsOf(itemLabel("Rigid offset", i), offsets[i].elements)) {
                claim(m_tables.offsetOf[static_cast<std::size_t>(element)], i, element,
                      "rigid offsets");
                if (offsets[i].alongNormal != 0.0) {
                    checkOffsetFromShell(i, element);
                }
            }
        }
    }

    // REQ-036-07: a straight 3D beam with both nodes on shells.
    void checkOffsetFromShell(std::size_t item, ElementIndex element)
    {
        const std::string label = itemLabel("Rigid offset", item);
        if (m_tables.shellNormals.empty()) {
            findShellNormals();
        }
        if (assignmentOf(element)->kind != ElementKind::Beam3D ||
            m_mesh.elementType(element) != ElementType::Line2) {
            addOnce(label + ": only straight 3D beams can be moved along the normal of a shell.");
            return;
        }
        for (const NodeIndex node : m_mesh.elementNodes(element)) {
            if (m_tables.shellNormals[static_cast<std::size_t>(node)].isZero(0.0)) {
                add(label + ": the " + nodeName(node) + " of the " + elementName(element) +
                    " is on no shell, so there is no normal to move the beam along.");
                return;
            }
        }
    }

    // The mean normal of the shells at each node, as their assignments turn it.
    void findShellNormals()
    {
        auto& normals = m_tables.shellNormals;
        normals.assign(static_cast<std::size_t>(m_mesh.nodeCount()), Eigen::Vector3d::Zero());
        for (ElementIndex element = 0; element < m_mesh.elementCount(); ++element) {
            const int owner = m_tables.shellOwner[static_cast<std::size_t>(element)];
            if (owner == kNoAssignment) {
                continue;
            }
            const auto nodes = m_mesh.elementNodes(element);
            const std::size_t last = nodes.size() - 1;
            // Twice the area, along the normal: the diagonals of a Quad4.
            const Eigen::Vector3d across =
                (m_mesh.nodeCoordinates(nodes[last == 3 ? 2 : 1]) -
                 m_mesh.nodeCoordinates(nodes[0]))
                    .cross(m_mesh.nodeCoordinates(nodes[last]) -
                           m_mesh.nodeCoordinates(nodes[last == 3 ? 1 : 0]));
            const bool flip = m_model.shellAssignments[static_cast<std::size_t>(owner)].flip;
            for (const NodeIndex node : nodes) {
                normals[static_cast<std::size_t>(node)] += flip ? (-across).eval() : across;
            }
        }
        for (Eigen::Vector3d& normal : normals) {
            normal = normal.norm() > 0.0 ? normal.normalized() : Eigen::Vector3d::Zero();
        }
    }

    // REQ-008-15
    void checkFoundations()
    {
        const auto& foundations = m_model.foundations;
        for (std::size_t i = 0; i < foundations.size(); ++i) {
            const std::string label = itemLabel("Elastic foundation", i);
            const ElasticFoundation& foundation = foundations[i];
            if (!(foundation.translational.minCoeff() >= 0.0) || !(foundation.torsional >= 0.0)) {
                add(label + ": the stiffness must not be negative.");
            }
            for (const ElementIndex element : beamsOf(label, foundation.elements)) {
                claim(m_tables.foundationOf[static_cast<std::size_t>(element)], i, element,
                      "elastic foundations");
            }
        }
    }

    // REQ-008d-17: warping conditions of beams with warping, springs not
    // negative.
    void checkWarpingEnds()
    {
        const auto& ends = m_model.warpingEnds;
        for (std::size_t i = 0; i < ends.size(); ++i) {
            const std::string label = itemLabel("Warping end", i);
            const WarpingEnd& end = ends[i];
            // Written so that a NaN stiffness is also refused.
            const bool usable = end.stiffness >= 0.0 && std::isfinite(end.stiffness);
            if (end.condition == WarpingCondition::Elastic && !usable) {
                add(label + ": the stiffness must not be negative.");
            }
            for (const ElementIndex element : beamsOf(label, end.elements)) {
                const Assignment* assignment = assignmentOf(element);
                if (assignment->kind != ElementKind::Beam3D || !assignment->warping) {
                    add(label + ": the " + elementName(element) + " has no warping.");
                }
            }
        }
    }

    // REQ-007-09, 10, 008-06, 10, 13, 14: bars are 2-node lines of nonzero
    // length; 2D bars lie in the XY plane; beams have axes, a flexible
    // length and stable connections. The dofs of the nodes come from the
    // valid bars.
    void checkBars()
    {
        const BoundingBox box = m_mesh.boundingBox();
        const double tolerance = kPlaneTolerance * (box.max - box.min).norm();
        for (ElementIndex element = 0; element < m_mesh.elementCount(); ++element) {
            const Assignment* assignment = assignmentOf(element);
            if (assignment == nullptr) {
                continue;
            }
            const ElementKind kind = assignment->kind;
            const bool beam = isBeam(kind);
            const ElementType type = m_mesh.elementType(element);
            // REQ-008b-12: beams may also be curved, on 3-node lines.
            const bool curved = beam && type == ElementType::Line3;
            if (type != ElementType::Line2 && !curved) {
                add("The " + elementName(element) + " is a " +
                    std::string(elementTypeInfo(type).name) +
                    (beam ? ", not a 2- or 3-node line, and cannot be a beam."
                          : ", not a 2-node line, and cannot be a truss bar."));
                continue;
            }
            const auto nodes = m_mesh.elementNodes(element);
            const Eigen::Vector3d a = m_mesh.nodeCoordinates(nodes[0]);
            const Eigen::Vector3d b = m_mesh.nodeCoordinates(nodes[1]);
            if (!((b - a).norm() > 0.0)) {
                add("The " + elementName(element) + " has zero length.");
                continue;
            }
            if (kind == ElementKind::Truss2D || kind == ElementKind::Beam2D) {
                bool flat = std::abs(a.z()) <= tolerance && std::abs(b.z()) <= tolerance;
                if (curved) {
                    flat = flat && std::abs(m_mesh.nodeCoordinates(nodes[2]).z()) <= tolerance;
                }
                const int offset = m_tables.offsetOf[static_cast<std::size_t>(element)];
                if (offset != kNoItem) {
                    const RigidOffset& o = m_model.rigidOffsets[static_cast<std::size_t>(offset)];
                    flat = flat && std::abs(o.start.z()) <= tolerance &&
                           std::abs(o.end.z()) <= tolerance;
                }
                if (!flat) {
                    add("The " + elementName(element) + " is a 2D " +
                        (beam ? "beam" : "truss bar") + " but does not lie in the XY plane.");
                    continue;
                }
            }
            if (beam) {
                // Its problems do not take the dofs from its nodes: the
                // supports there stay valid.
                checkBeam(element, (b - a).norm());
            }
            // The middle node of an arc has no dofs (design 008b Â§5.2).
            const bool arc = curved && assignment->curved == CurvedFormulation::Arc;
            if (arc) {
                m_arcMiddle[nodes[2]] = element;
            }
            // REQ-008d-01: a beam with warping may give its nodes the warping
            // dof (design 008d Â§5.2).
            DofMask dofs = dofsOf(kind);
            if (kind == ElementKind::Beam3D && assignment->warping) {
                dofs = static_cast<DofMask>(dofs | mask(DofType::Warp));
            }
            for (std::size_t k = 0; k < (arc ? 2U : nodes.size()); ++k) {
                m_tables.nodeDofs[static_cast<std::size_t>(nodes[k])] |= dofs;
            }
        }
    }

    // A beam with a valid assignment: axes, flexible length and connections.
    void checkBeam(ElementIndex element, double nodeDistance)
    {
        if (!m_valid[static_cast<std::size_t>(ownerOf(element))]) {
            return; // its material or section is already reported
        }
        const auto setup = beamSetup(m_model, element, m_tables);
        if (!setup) {
            add("The " + elementName(element) + ": " + setup.error().message);
            return;
        }
        if (!(setup->length > kFlexibleTolerance * nodeDistance)) {
            add("The " + elementName(element) + ": the rigid offsets leave no flexible length.");
            return;
        }
        const ElementKind kind = assignmentOf(element)->kind;
        bool stable = true;
        if (setup->isoparametric) {
            const IsoBeamData iso{.beam = setup->data,
                                  .reference = setup->reference,
                                  .roll = setup->roll,
                                  .loads = {}};
            ElementNodes nodes;
            nodes.type = ElementType::Line3;
            nodes.count = 3;
            const auto ids = m_mesh.elementNodes(element);
            for (std::size_t k = 0; k < 3; ++k) {
                nodes.x.at(k) = m_mesh.nodeCoordinates(ids[k]);
            }
            if (auto valid = isoCheck(iso, kind, nodes); !valid) {
                add("The " + elementName(element) + ": " + valid.error().message);
                return;
            }
            stable = hasStableIsoConnections(iso, kind, nodes);
        } else if (setup->data.arcLength > 0.0) {
            stable = hasStableExactConnections(setup->data, kind, setup->length);
        } else {
            stable = hasStableConnections(setup->data, setup->length, kind);
        }
        if (!stable) {
            add("The " + elementName(element) +
                " is unstable on its own: its end releases let it move without strain.");
            return;
        }
        m_flexible[static_cast<std::size_t>(element)] = setup->length;
    }

    // The thermal expansion of the material of an element, for `what`.
    void needExpansion(ElementIndex element, std::string_view what)
    {
        const std::string* name = nullptr;
        if (const Assignment* assignment = assignmentOf(element)) {
            name = &assignment->material;
        } else if (const PlaneAssignment* plane = planeAssignmentOf(element)) {
            name = &plane->material; // REQ-024-04
        } else if (const int solid = m_tables.solidOwner[static_cast<std::size_t>(element)];
                   solid != kNoAssignment) {
            name = &m_model.solidAssignments[static_cast<std::size_t>(solid)].material; // 025-04
        } else if (const int shell = m_tables.shellOwner[static_cast<std::size_t>(element)];
                   shell != kNoAssignment) {
            name = &m_model.shellAssignments[static_cast<std::size_t>(shell)].material; // 035-04
        }
        if (name == nullptr) {
            return;
        }
        const Material* material = m_model.findMaterial(*name);
        if (material != nullptr && !material->thermalExpansion) {
            addOnce("Material " + quoted(*name) + ": the thermal expansion must be given for the " +
                    std::string(what) + ".");
        }
    }

    void checkThermal()
    {
        const auto& changes = m_model.temperatureChanges;
        for (std::size_t i = 0; i < changes.size(); ++i) {
            const auto elements = resolveBarsAndPlanes(m_mesh, changes[i].elements);
            if (!elements) {
                add(itemLabel("Temperature change", i) + ": " + elements.error().message);
                continue;
            }
            for (const ElementIndex element : *elements) {
                needExpansion(element, "temperature change");
            }
        }
    }

    void checkInitialStrains()
    {
        const auto& strains = m_model.initialStrains;
        for (std::size_t i = 0; i < strains.size(); ++i) {
            if (const auto elements = resolve(m_mesh, strains[i].elements); !elements) {
                add(itemLabel("Initial strain", i) + ": " + elements.error().message);
            }
        }
    }

    // REQ-008-16
    void checkGradients()
    {
        const auto& gradients = m_model.temperatureGradients;
        for (std::size_t i = 0; i < gradients.size(); ++i) {
            for (const ElementIndex element :
                 beamsOf(itemLabel("Temperature gradient", i), gradients[i].elements)) {
                needExpansion(element, "temperature gradient");
            }
        }
    }

    // The flexible length of a beam, when it is known (valid beam).
    [[nodiscard]] std::optional<double> flexibleOf(ElementIndex element) const
    {
        const double length = m_flexible[static_cast<std::size_t>(element)];
        return length > 0.0 ? std::optional<double>(length) : std::nullopt;
    }

    // REQ-008-16, 17
    void checkDistributedLoads()
    {
        const auto& loads = m_model.distributedLoads;
        for (std::size_t i = 0; i < loads.size(); ++i) {
            const std::string label = itemLabel("Distributed load", i);
            for (const ElementIndex element : beamsOf(label, loads[i].elements)) {
                checkLoadPoint(label, loads[i].point, element);
                const auto length = flexibleOf(element);
                if (!length) {
                    continue;
                }
                const double from = positionOn(loads[i].from, *length);
                const double to = positionOn(loads[i].to, *length);
                const double slack = kPositionTolerance * *length;
                if (from > to + slack) {
                    add(label + ": on the " + elementName(element) +
                        ", the start is after the end.");
                } else if (from < -slack || to > *length + slack) {
                    add(label + ": on the " + elementName(element) +
                        ", the load goes beyond the flexible length.");
                }
            }
        }
    }

    // REQ-008d-17: the point of a load in the section is for 3D beams.
    void checkLoadPoint(const std::string& label, const std::optional<Eigen::Vector2d>& point,
                        ElementIndex element)
    {
        const Assignment* assignment = assignmentOf(element);
        if (point && assignment != nullptr && assignment->kind == ElementKind::Beam2D) {
            addOnce(label + ": the point of the section where it acts is only for 3D beams.");
        }
    }

    void checkConcentratedLoads()
    {
        const auto& loads = m_model.concentratedLoads;
        for (std::size_t i = 0; i < loads.size(); ++i) {
            const std::string label = itemLabel("Concentrated load", i);
            for (const ElementIndex element : beamsOf(label, loads[i].elements)) {
                checkLoadPoint(label, loads[i].point, element);
                const auto length = flexibleOf(element);
                if (!length) {
                    continue;
                }
                const double at = positionOn(loads[i].at, *length);
                const double slack = kPositionTolerance * *length;
                if (at < -slack || at > *length + slack) {
                    add(label + ": on the " + elementName(element) +
                        ", the position is beyond the flexible length.");
                }
            }
        }
    }

    // A node needs a bar, and the bar the direction; false with a problem.
    bool checkNode(const std::string& label, NodeIndex node, DofType dof)
    {
        const DofMask dofs = m_tables.nodeDofs[static_cast<std::size_t>(node)];
        if (const auto arc = m_arcMiddle.find(node); arc != m_arcMiddle.end() && dofs == 0) {
            add(label + ": the " + nodeName(node) + " is the middle node of the arc of the " +
                elementName(arc->second) +
                ", which only shapes it: it takes no supports nor loads.");
            return false;
        }
        if (dofs == 0) {
            add(label + ": the " + nodeName(node) + " is not connected to any bar.");
            return false;
        }
        if ((dofs & mask(dof)) != 0) {
            return true;
        }
        const bool rotates = (dofs & mask(DofType::RZ)) != 0;
        const bool rotation = dof == DofType::RX || dof == DofType::RY || dof == DofType::RZ;
        std::string why;
        if (dof == DofType::Warp) {
            why = "it belongs to no beam with warping";
        } else if (rotation && !rotates) {
            why = "it belongs to no beam";
        } else {
            why = rotates ? "it only belongs to 2D bars" : "it only belongs to 2D trusses";
        }
        add(label + ": the " + nodeName(node) + " has no dof " + std::string(dofName(dof)) + " (" +
            why + ").");
        return false;
    }

    // REQ-008b-16: the middle node of an arc belongs to that arc only.
    void checkArcMiddles()
    {
        for (ElementIndex element = 0; element < m_mesh.elementCount(); ++element) {
            for (const NodeIndex node : m_mesh.elementNodes(element)) {
                const auto arc = m_arcMiddle.find(node);
                if (arc != m_arcMiddle.end() && arc->second != element) {
                    addOnce("The " + nodeName(node) + " is the middle node of the arc of the " +
                            elementName(arc->second) +
                            ", which only shapes it: no other element can use it.");
                }
            }
        }
    }

    void checkRestraints()
    {
        const auto& restraints = m_model.restraints;
        for (std::size_t i = 0; i < restraints.size(); ++i) {
            const std::string label = itemLabel("Restraint", i);
            const DofType dof = restraints[i].dof;
            if (dof == DofType::T) {
                add(label + ": a structural model has no dof T.");
                continue;
            }
            if (dof != DofType::U && dof != DofType::V && dof != DofType::W && !m_tables.hasBeams &&
                !m_tables.hasShells) {
                add(label + ": a truss model only has the dofs u, v and w.");
                continue;
            }
            const auto nodes = resolve(m_mesh, restraints[i].nodes);
            if (!nodes) {
                add(label + ": " + nodes.error().message);
                continue;
            }
            for (const NodeIndex node : *nodes) {
                (void)checkNode(label, node, dof);
            }
        }
    }

    void checkForces()
    {
        const auto& forces = m_model.nodalForces;
        for (std::size_t i = 0; i < forces.size(); ++i) {
            const std::string label = itemLabel("Nodal force", i);
            const NodalForce& force = forces[i];
            const auto nodes = resolve(m_mesh, force.nodes);
            if (!nodes) {
                add(label + ": " + nodes.error().message);
                continue;
            }
            // A force without z only needs u and v; moments their rotation.
            std::vector<DofType> needed = {force.force.z() != 0.0 ? DofType::W : DofType::U};
            const std::array<DofType, 3> rotations = {DofType::RX, DofType::RY, DofType::RZ};
            for (std::size_t k = 0; k < rotations.size(); ++k) {
                if (force.moment(static_cast<Eigen::Index>(k)) != 0.0) {
                    needed.push_back(rotations.at(k));
                }
            }
            if (force.bimoment != 0.0) {
                needed.push_back(DofType::Warp); // REQ-008d-04
            }
            for (const NodeIndex node : *nodes) {
                for (const DofType dof : needed) {
                    if (!checkNode(label, node, dof)) {
                        break;
                    }
                }
            }
        }
    }

    // Feature 024 (design 024 §5.3).

    // REQ-024-10: the elements that take no part.
    void checkInactive()
    {
        for (const ExternalId id : m_model.inactive.ids) {
            const auto element = m_mesh.findElement(id);
            if (!element) {
                add("Inactive elements: the mesh has no element " + std::to_string(id) + ".");
                continue;
            }
            m_tables.inactive[static_cast<std::size_t>(*element)] = 1;
        }
    }

    // REQ-024-16: E, nu (and the density for the self-weight) of the
    // material of 2D elements; true when usable.
    bool checkPlaneMaterial(const Material& material, PlaneState state)
    {
        const std::string name = "Material " + quoted(material.name);
        bool valid = true;
        if (!(material.youngsModulus.value_or(0.0) > 0.0)) {
            addOnce(name + ": the Young's modulus must be given and positive.");
            valid = false;
        }
        if (!material.poissonsRatio) {
            addOnce(name + ": the Poisson's ratio must be given for 2D elements.");
            valid = false;
        } else if (const double nu = *material.poissonsRatio; !(nu > -1.0) || !(nu < 0.5)) {
            if (state == PlaneState::PlaneStress) {
                addOnce(name + ": the Poisson's ratio must be between -1 and 0.5 for 2D elements.");
            } else {
                addOnce(name + ": the Poisson's ratio must be between -1 and 0.5, and strictly "
                               "below 0.5, for plane strain and axisymmetric 2D elements (an "
                               "incompressible material cannot be solved there).");
            }
            valid = false;
        }
        if (m_model.gravity && !hasWeight(material)) {
            addOnce(name + ": the density must be given and positive for the self-weight.");
        }
        return valid;
    }

    static std::string stateName(PlaneState state)
    {
        switch (state) {
        case PlaneState::PlaneStress:
            return "plane stress";
        case PlaneState::PlaneStrain:
            return "plane strain";
        case PlaneState::Axisymmetric:
            break;
        }
        return "axisymmetric";
    }

    // REQ-024-01, 09, 15, 16: material, thickness, element types, one owner
    // per element, one state, bars only in plane stress and in 2D.
    void checkPlaneAssignments()
    {
        const auto& planes = m_model.planeAssignments;
        bool mixed = false;
        for (std::size_t i = 0; i < planes.size(); ++i) {
            const PlaneAssignment& plane = planes[i];
            const std::string label = itemLabel("Plane assignment", i);
            if (const Material* material = m_model.findMaterial(plane.material)) {
                (void)checkPlaneMaterial(*material, plane.state);
            } else {
                add(label + ": material " + quoted(plane.material) + " does not exist.");
            }
            if (plane.state == PlaneState::PlaneStress && !(plane.thickness > 0.0)) {
                add(label + ": the thickness must be positive.");
            }
            if (!m_tables.planeState) {
                m_tables.planeState = plane.state;
            } else if (*m_tables.planeState != plane.state) {
                mixed = true;
            }
            const auto elements = resolve(m_mesh, plane.elements, 2);
            if (!elements) {
                add(label + ": " + elements.error().message);
                continue;
            }
            bool typeSaid = false;
            for (const ElementIndex element : *elements) {
                const ElementType type = m_mesh.elementType(element);
                if (!isElasticityPlane(type)) {
                    if (!typeSaid) {
                        const ElementTypeInfo& info = elementTypeInfo(type);
                        add(label + ": the " + elementName(element) + " is a " +
                            std::string(info.name) +
                            (info.dimension == 2
                                 ? ": only the linear and quadratic Tri3, Quad4, Tri6, Quad8 and "
                                   "Quad9 are supported as 2D elements."
                                 : ", not a 2D element."));
                        typeSaid = true;
                    }
                    continue;
                }
                const auto e = static_cast<std::size_t>(element);
                if (const int bar = m_tables.owner[e]; bar != kNoAssignment) {
                    add("The " + elementName(element) + " has two assignments (assignment " +
                        std::to_string(bar + 1) + " and plane assignment " + std::to_string(i + 1) +
                        ").");
                    continue;
                }
                int& owner = m_tables.planeOwner[e];
                if (owner != kNoAssignment) {
                    add("The " + elementName(element) + " has two plane assignments (" +
                        std::to_string(owner + 1) + " and " + std::to_string(i + 1) + ").");
                    continue;
                }
                owner = static_cast<int>(i);
            }
        }
        if (mixed) {
            std::string list;
            for (std::size_t i = 0; i < planes.size(); ++i) {
                list += (i == 0 ? "" : ", ") + itemLabel("plane assignment", i) + " is " +
                        stateName(planes[i].state);
            }
            add("The 2D elements must all have the same state: " + list + ".");
        }
        if (!m_tables.planeState) {
            return;
        }
        const auto& bars = m_model.assignments;
        for (std::size_t i = 0; i < bars.size(); ++i) {
            const std::string label = itemLabel("Assignment", i);
            if (*m_tables.planeState != PlaneState::PlaneStress) {
                add(label + ": bars cannot be part of a " + stateName(*m_tables.planeState) +
                    " model; only plane stress 2D elements take bars.");
            } else if (bars[i].kind != ElementKind::Truss2D &&
                       bars[i].kind != ElementKind::Beam2D) {
                add(label + ": with 2D elements, bars must be 2D trusses or 2D beams.");
            }
        }
    }

    // REQ-024-08: 2D elements in the XY plane, at x >= 0 when axisymmetric;
    // their nodes get u and v.
    void checkPlanes()
    {
        const double tolerance = kPlaneTolerance * modelSize(m_mesh);
        const auto& planes = m_model.planeAssignments;
        std::vector<bool> offPlane(planes.size(), false);
        std::vector<bool> negative(planes.size(), false);
        const DofMask dofs = mask(DofType::U) | mask(DofType::V);
        for (ElementIndex element = 0; element < m_mesh.elementCount(); ++element) {
            const int owner = m_tables.planeOwner[static_cast<std::size_t>(element)];
            if (owner == kNoAssignment) {
                continue;
            }
            const auto i = static_cast<std::size_t>(owner);
            const std::string label = itemLabel("Plane assignment", i);
            const auto nodes = m_mesh.elementNodes(element);
            bool flat = true;
            bool positive = true;
            for (const NodeIndex node : nodes) {
                const Eigen::Vector3d x = m_mesh.nodeCoordinates(node);
                flat = flat && std::abs(x.z()) <= tolerance;
                positive = positive && x.x() >= -tolerance;
            }
            if (!flat) {
                if (!offPlane[i]) {
                    add(label + ": the " + elementName(element) +
                        " does not lie in the XY plane, where 2D elements must be.");
                    offPlane[i] = true;
                }
                continue;
            }
            if (planes[i].state == PlaneState::Axisymmetric && !positive) {
                if (!negative[i]) {
                    add(label + ": the " + elementName(element) +
                        " has a point with x < 0; an axisymmetric model lies at x >= 0 (x is the "
                        "radius).");
                    negative[i] = true;
                }
                continue;
            }
            for (const NodeIndex node : nodes) {
                m_tables.nodeDofs[static_cast<std::size_t>(node)] |= dofs;
            }
        }
    }

    // REQ-024-04
    void checkPlaneInitialStrains()
    {
        const auto& strains = m_model.planeInitialStrains;
        for (std::size_t i = 0; i < strains.size(); ++i) {
            const std::string label = itemLabel("Plane initial strain", i);
            const auto elements = resolve(m_mesh, strains[i].elements, 2);
            if (!elements) {
                add(label + ": " + elements.error().message);
                continue;
            }
            for (const ElementIndex element : *elements) {
                if (elementTypeInfo(m_mesh.elementType(element)).dimension != 2 ||
                    ownerOf(element) != kNoAssignment) {
                    add(label + ": the " + elementName(element) + " is not a 2D element.");
                    break;
                }
            }
        }
    }

    // ADR 0023: the sides of an edge item exist, on 2D elements.
    void checkSides(const std::string& label, const std::vector<ElementSide>& sides)
    {
        for (const ElementSide& side : sides) {
            const auto element = m_mesh.findElement(side.element);
            if (!element) {
                add(label + ": the mesh has no element " + std::to_string(side.element) + ".");
                return;
            }
            const ElementTypeInfo& info = elementTypeInfo(m_mesh.elementType(*element));
            if (info.dimension != 2 || ownerOf(*element) != kNoAssignment) {
                add(label + ": the " + elementName(*element) + " is not a 2D element.");
                return;
            }
            if (side.side < 0 || side.side >= info.vertexCount) {
                add(label + ": the " + elementName(*element) + " has no side " +
                    std::to_string(side.side) + " (its sides are 0 to " +
                    std::to_string(info.vertexCount - 1) + ").");
                return;
            }
        }
    }

    // REQ-024-11
    void checkEdgeLoads()
    {
        const auto& loads = m_model.edgeLoads;
        for (std::size_t i = 0; i < loads.size(); ++i) {
            const std::string label = itemLabel("Edge load", i);
            const EdgeLoad& load = loads[i];
            if (load.start.size() != load.sides.size() || load.end.size() != load.sides.size()) {
                add(label + ": it needs one value at the start and one at the end of each side.");
                continue;
            }
            checkSides(label, load.sides);
        }
    }

    // REQ-024-14
    void checkEdgeSprings()
    {
        const auto& springs = m_model.edgeSprings;
        std::map<std::pair<ExternalId, int>, EdgeAxes> axesOf;
        for (std::size_t i = 0; i < springs.size(); ++i) {
            const std::string label = itemLabel("Edge spring", i);
            if (!(springs[i].stiffness.minCoeff() >= 0.0) || !springs[i].stiffness.allFinite()) {
                add(label + ": the stiffness must not be negative.");
            }
            checkSides(label, springs[i].sides);
            // A side holds springs in one set of axes (PlaneSide).
            for (const ElementSide& side : springs[i].sides) {
                const auto [it, added] =
                    axesOf.try_emplace({side.element, side.side}, springs[i].axes);
                if (!added && it->second != springs[i].axes) {
                    add(label + ": the side " + std::to_string(side.side) + " of the element " +
                        std::to_string(side.element) +
                        " already has a spring in other axes (global or normal and tangent).");
                    break;
                }
            }
        }
    }

    // REQ-024-14: a rotational spring where the node rotates.
    void checkNodalSprings()
    {
        const auto& springs = m_model.nodalSprings;
        for (std::size_t i = 0; i < springs.size(); ++i) {
            const std::string label = itemLabel("Nodal spring", i);
            const NodalSpring& spring = springs[i];
            if (!(spring.translational.minCoeff() >= 0.0) ||
                !(spring.rotational.minCoeff() >= 0.0) || !spring.translational.allFinite() ||
                !spring.rotational.allFinite()) {
                add(label + ": the stiffness must not be negative.");
            }
            const auto nodes = resolve(m_mesh, spring.nodes);
            if (!nodes) {
                add(label + ": " + nodes.error().message);
                continue;
            }
            std::vector<DofType> needed = {DofType::U};
            const std::array<DofType, 3> rotations = {DofType::RX, DofType::RY, DofType::RZ};
            for (std::size_t k = 0; k < rotations.size(); ++k) {
                if (spring.rotational(static_cast<Eigen::Index>(k)) != 0.0) {
                    needed.push_back(rotations.at(k));
                }
            }
            for (const NodeIndex node : *nodes) {
                for (const DofType dof : needed) {
                    if (!checkNode(label, node, dof)) {
                        break;
                    }
                }
            }
        }
    }

    // REQ-033-09: an inertia where the node does not rotate has no effect.
    void checkNodalMasses()
    {
        const auto& masses = m_model.nodalMasses;
        for (std::size_t i = 0; i < masses.size(); ++i) {
            const std::string label = itemLabel("Nodal mass", i);
            const NodalMass& item = masses[i];
            if (!std::isfinite(item.mass) || !item.inertia.allFinite() || !(item.mass >= 0.0) ||
                !(item.inertia.minCoeff() >= 0.0)) {
                add(label + ": the mass and the inertias must not be negative.");
            } else if (item.mass == 0.0 && item.inertia.isZero(0.0)) {
                add(label + ": give the mass or an inertia, not all zero.");
            }
            const auto nodes = resolve(m_mesh, item.nodes);
            if (!nodes) {
                add(label + ": " + nodes.error().message);
                continue;
            }
            const std::array<DofType, 3> rotations = {DofType::RX, DofType::RY, DofType::RZ};
            std::size_t ignored = 0;
            NodeIndex example = 0;
            for (const NodeIndex node : *nodes) {
                if (!checkNode(label, node, DofType::U)) {
                    continue;
                }
                const DofMask dofs = m_tables.nodeDofs[static_cast<std::size_t>(node)];
                for (std::size_t k = 0; k < rotations.size(); ++k) {
                    if (item.inertia(static_cast<Eigen::Index>(k)) != 0.0 &&
                        (dofs & mask(rotations.at(k))) == 0) {
                        example = ignored == 0 ? node : example;
                        ++ignored;
                        break;
                    }
                }
            }
            if (ignored > 0) {
                warn(label + ": an inertia has no effect at " + std::to_string(ignored) +
                     (ignored == 1 ? " node" : " nodes") +
                     " without that rotation (for example the " + nodeName(example) + ").");
            }
        }
    }

    // Feature 025 (design 025 §7).

    // REQ-025-06: E, nu strictly below 0.5 (and the density for the
    // self-weight) of the material of 3D elements.
    void checkSolidMaterial(const Material& material)
    {
        const std::string name = "Material " + quoted(material.name);
        if (!(material.youngsModulus.value_or(0.0) > 0.0)) {
            addOnce(name + ": the Young's modulus must be given and positive.");
        }
        if (!material.poissonsRatio) {
            addOnce(name + ": the Poisson's ratio must be given for 3D elements.");
        } else if (const double nu = *material.poissonsRatio; !(nu > -1.0) || !(nu < 0.5)) {
            addOnce(name + ": the Poisson's ratio must be between -1 and 0.5, and strictly below "
                           "0.5, for 3D elements (an incompressible material cannot be solved).");
        }
        if (m_model.gravity && !hasWeight(material)) {
            addOnce(name + ": the density must be given and positive for the self-weight.");
        }
    }

    // REQ-025-01, 06, 07: material, linear 3D types, one owner per element;
    // no 2D elements as plates in a mesh with 3D elements, no 2D and 3D
    // elasticity in one model.
    void checkSolidAssignments()
    {
        const auto& solids = m_model.solidAssignments;
        for (std::size_t i = 0; i < solids.size(); ++i) {
            const SolidAssignment& solid = solids[i];
            const std::string label = itemLabel("Solid assignment", i);
            if (const Material* material = m_model.findMaterial(solid.material)) {
                checkSolidMaterial(*material);
            } else {
                add(label + ": material " + quoted(solid.material) + " does not exist.");
            }
            const auto elements = resolve(m_mesh, solid.elements, 3);
            if (!elements) {
                add(label + ": " + elements.error().message);
                continue;
            }
            bool typeSaid = false;
            for (const ElementIndex element : *elements) {
                const ElementType type = m_mesh.elementType(element);
                if (!isElasticitySolid(type)) {
                    if (!typeSaid) {
                        const ElementTypeInfo& info = elementTypeInfo(type);
                        add(label + ": the " + elementName(element) + " is a " +
                            std::string(info.name) +
                            (info.dimension == 3
                                 ? ": only the linear and quadratic Tet4, Wedge6, Pyramid5, Hex8, "
                                   "Tet10, Hex20, Hex27, Wedge15, Wedge18, Pyramid13 and Pyramid14 "
                                   "are "
                                   "supported as 3D elements."
                                 : ", not a 3D element."));
                        typeSaid = true;
                    }
                    continue;
                }
                const auto e = static_cast<std::size_t>(element);
                int& owner = m_tables.solidOwner[e];
                if (owner != kNoAssignment) {
                    add("The " + elementName(element) + " has two solid assignments (" +
                        std::to_string(owner + 1) + " and " + std::to_string(i + 1) + ").");
                    continue;
                }
                owner = static_cast<int>(i);
                m_tables.hasSolids = true;
            }
        }
        // REQ-025-07: the 2D elements of a mesh with 3D elements only mark
        // the faces of the 3D elements.
        const auto& planes = m_model.planeAssignments;
        bool planeOnSolidMesh = false;
        if (m_solidMesh) {
            for (std::size_t i = 0; i < planes.size(); ++i) {
                const std::string label = itemLabel("Plane assignment", i);
                const auto* group = std::get_if<GroupRef>(&planes[i].elements);
                add(label + ": " +
                    (group != nullptr ? "the group " + quoted(group->name) + " belongs to"
                                      : std::string("its elements belong to")) +
                    " a mesh with 3D elements, whose 2D elements only mark faces of the 3D "
                    "elements (for loads, supports and springs) and cannot be 2D elements of "
                    "their own.");
                planeOnSolidMesh = true;
            }
        }
        if (!planes.empty() && !solids.empty() && !planeOnSolidMesh) {
            add("Plane and solid assignments cannot be in the same model: 2D and 3D elasticity "
                "are separate analyses.");
        }
    }

    // REQ-025-01, 15: the nodes of the 3D elements get u, v and w.
    void checkSolids()
    {
        if (!m_tables.hasSolids) {
            return;
        }
        const DofMask dofs = mask(DofType::U) | mask(DofType::V) | mask(DofType::W);
        for (ElementIndex element = 0; element < m_mesh.elementCount(); ++element) {
            if (m_tables.solidOwner[static_cast<std::size_t>(element)] == kNoAssignment) {
                continue;
            }
            for (const NodeIndex node : m_mesh.elementNodes(element)) {
                m_tables.nodeDofs[static_cast<std::size_t>(node)] |= dofs;
            }
        }
    }

    // Feature 036 (design 036 §4.1).

    // REQ-036-02 to 06: the ties, in a model without other problems.
    void checkSolidConnections()
    {
        const auto& connections = m_model.solidConnections;
        for (std::size_t i = 0; i < connections.size(); ++i) {
            const std::string label = itemLabel("Connection to solids", i);
            if (!(connections[i].reach >= 0.0) || !std::isfinite(connections[i].reach)) {
                add(label + ": the reach must not be negative.");
            }
            if (!connections[i].all) {
                if (const auto nodes = resolve(m_mesh, connections[i].nodes); !nodes) {
                    add(label + ": " + nodes.error().message);
                }
            }
            if (!m_tables.hasSolids) {
                add(label + ": the model has no 3D elements to connect to.");
            }
        }
        if (std::ranges::any_of(m_issues, [](const ModelIssue& issue) { return !issue.warning; })) {
            return;
        }
        std::vector<std::uint8_t> joined(static_cast<std::size_t>(m_mesh.nodeCount()), 0);
        if (!connections.empty()) {
            SolidTies found = solidTies(m_model, m_tables);
            for (std::size_t k = 0; k < found.errors.size(); ++k) {
                add(itemLabel("Connection to solids",
                              static_cast<std::size_t>(found.errorItems[k])) +
                    ": " + found.errors[k]);
            }
            joined = std::move(found.joined);
            m_tables.ties = std::move(found.ties);
            for (std::size_t n = 0; n < joined.size(); ++n) {
                if (joined[n] != 0) {
                    m_tables.connected.push_back(static_cast<NodeIndex>(n));
                }
            }
            warnSupportedTies();
        }
        warnFreeTurning(joined);
    }

    // REQ-036-05: a support wins over the connection.
    void warnSupportedTies()
    {
        std::set<std::pair<NodeIndex, DofType>> held;
        for (const Restraint& restraint : m_model.restraints) {
            for (const NodeIndex node :
                 resolve(m_mesh, restraint.nodes).value_or(std::vector<NodeIndex>{})) {
                held.emplace(node, restraint.dof);
            }
        }
        const auto wins = [&held](const NodeTie& tie) {
            return held.contains({tie.node, tie.dof});
        };
        const auto first = std::ranges::find_if(m_tables.ties, wins);
        if (first == m_tables.ties.end()) {
            return;
        }
        warn("The " + nodeName(first->node) + " is supported in " +
             std::string(dofName(first->dof)) +
             " and connected to 3D elements: the support holds it there, not the 3D elements" +
             (std::ranges::count_if(m_tables.ties, wins) > 1 ? " (and at other places)." : "."));
    }

    // REQ-036-06: a beam, or the side of a shell, on nodes of 3D elements
    // without a connection.
    void warnFreeTurning(const std::vector<std::uint8_t>& joined)
    {
        if (!m_tables.hasSolids) {
            return;
        }
        std::vector<std::uint8_t> solidNode(joined.size(), 0);
        for (ElementIndex element = 0; element < m_mesh.elementCount(); ++element) {
            if (m_tables.solidOwner[static_cast<std::size_t>(element)] != kNoAssignment) {
                for (const NodeIndex node : m_mesh.elementNodes(element)) {
                    solidNode[static_cast<std::size_t>(node)] = 1;
                }
            }
        }
        for (ElementIndex element = 0; element < m_mesh.elementCount(); ++element) {
            const auto e = static_cast<std::size_t>(element);
            const Assignment* assignment = assignmentOf(element);
            const bool beam = assignment != nullptr && isBeam(assignment->kind);
            if (m_tables.inactive[e] != 0 || (!beam && m_tables.shellOwner[e] == kNoAssignment)) {
                continue;
            }
            const auto nodes = m_mesh.elementNodes(element);
            const auto shared = [&](NodeIndex node) {
                return solidNode[static_cast<std::size_t>(node)] != 0;
            };
            if (!beam && std::ranges::all_of(nodes, shared)) {
                continue; // a skin: its translations bend it
            }
            const auto free = std::ranges::find_if(nodes, [&](NodeIndex node) {
                return shared(node) && joined[static_cast<std::size_t>(node)] == 0;
            });
            if (free != nodes.end()) {
                warn("The " + elementName(element) + " shares the " + nodeName(*free) +
                     " with 3D elements without a connection: beams and shells turn freely "
                     "there. Connect them to the solids to pass moments.");
                return; // said once
            }
        }
    }

    // REQ-028-07: det J of a quadratic element at the points of its full
    // rule and at its nodes (where the scaled Jacobian has the sign of det
    // J); positive for 3D elements, of one sign for 2D elements (either
    // orientation, as the linear ones). Said once per assignment, with the
    // first element and the count.
    void checkQuadraticJacobians()
    {
        const auto& planes = m_model.planeAssignments;
        const auto& solids = m_model.solidAssignments;
        const auto axisymmetricOf = [&](std::size_t e) {
            const int plane = m_tables.planeOwner[e];
            return plane != kNoAssignment &&
                   planes[static_cast<std::size_t>(plane)].state == PlaneState::Axisymmetric;
        };
        // NFR-028-03: the elements in parallel (each one reads only the
        // mesh), the messages in order afterwards.
        std::vector<std::int8_t> faults(static_cast<std::size_t>(m_mesh.elementCount()),
                                        static_cast<std::int8_t>(kJacobianOk));
        tbb::parallel_for(
            tbb::blocked_range<ElementIndex>(0, m_mesh.elementCount()),
            [&](const tbb::blocked_range<ElementIndex>& range) {
                for (ElementIndex element = range.begin(); element != range.end(); ++element) {
                    const auto e = static_cast<std::size_t>(element);
                    if (elementTypeInfo(m_mesh.elementType(element)).order != 2 ||
                        (m_tables.planeOwner[e] == kNoAssignment &&
                         m_tables.solidOwner[e] == kNoAssignment)) {
                        continue;
                    }
                    faults[e] = static_cast<std::int8_t>(jacobianFault(element, axisymmetricOf(e)));
                }
            });
        std::vector<std::size_t> planeCount(planes.size(), 0);
        std::vector<std::size_t> solidCount(solids.size(), 0);
        std::vector<std::string> planeFirst(planes.size());
        std::vector<std::string> solidFirst(solids.size());
        for (ElementIndex element = 0; element < m_mesh.elementCount(); ++element) {
            const auto e = static_cast<std::size_t>(element);
            if (faults[e] == kJacobianOk) {
                continue;
            }
            const int plane = m_tables.planeOwner[e];
            const int solid = m_tables.solidOwner[e];
            auto& count = plane != kNoAssignment ? planeCount[static_cast<std::size_t>(plane)]
                                                 : solidCount[static_cast<std::size_t>(solid)];
            auto& first = plane != kNoAssignment ? planeFirst[static_cast<std::size_t>(plane)]
                                                 : solidFirst[static_cast<std::size_t>(solid)];
            if (count++ == 0) {
                first = jacobianProblem(element, faults[e]);
            }
        }
        const auto report = [this](std::string_view kind, std::size_t i, std::size_t count,
                                   const std::string& first) {
            if (count == 0) {
                return;
            }
            std::string message = itemLabel(kind, i) + ": the " + first;
            if (count > 1) {
                message += " " + std::to_string(count - 1) +
                           (count == 2 ? " other element has" : " other elements have") +
                           " the same problem.";
            }
            add(std::move(message));
        };
        for (std::size_t i = 0; i < planes.size(); ++i) {
            report("Plane assignment", i, planeCount[i], planeFirst[i]);
        }
        for (std::size_t i = 0; i < solids.size(); ++i) {
            report("Solid assignment", i, solidCount[i], solidFirst[i]);
        }
    }

    // Where det J of a quadratic element has the wrong sign: kJacobianOk,
    // kJacobianAtPoint or the local node. Thread safe.
    [[nodiscard]] int jacobianFault(ElementIndex element, bool axisymmetric) const
    {
        const ElementType type = m_mesh.elementType(element);
        const ElementTypeInfo& info = elementTypeInfo(type);
        const auto nodes = m_mesh.elementNodes(element);
        const bool solid = info.dimension == 3;
        std::array<Eigen::Vector3d, kMaxNodes> x{};
        for (std::size_t i = 0; i < nodes.size() && i < x.size(); ++i) {
            x[i] = m_mesh.nodeCoordinates(nodes[i]);
        }
        // det J from the shape functions at a reference point: the 3D one,
        // or the 2D one in the XY plane.
        const auto det = [&](const ShapeValues& shape) {
            Eigen::Matrix3d j = Eigen::Matrix3d::Zero();
            for (int i = 0; i < shape.count; ++i) {
                const auto ii = static_cast<std::size_t>(i);
                for (int d = 0; d < info.dimension; ++d) {
                    j.col(d) += shape.dn.at(ii).at(static_cast<std::size_t>(d)) * x.at(ii);
                }
            }
            return solid ? j.determinant() : j.topLeftCorner<2, 2>().determinant();
        };
        double sign = 1.0;
        if (!solid) {
            // The orientation, from the signed area of the polygon of the
            // corners (det J changes sign inside a badly distorted element).
            double area = 0.0;
            for (int k = 0; k < info.vertexCount; ++k) {
                const Eigen::Vector3d& a = x.at(static_cast<std::size_t>(k));
                const Eigen::Vector3d& b =
                    x.at(static_cast<std::size_t>((k + 1) % info.vertexCount));
                area += a.x() * b.y() - b.x() * a.y();
            }
            sign = area < 0.0 ? -1.0 : 1.0;
        }
        const JacobianShapes& cached = jacobianShapes(type, axisymmetric);
        ShapeValues shape;
        const auto reference = referenceNodeCoordinates(type);
        const std::span<const QuadraturePoint> points =
            cached.atPoints.empty() ? integrationRule(type, Integration::Full, axisymmetric)
                                    : cached.points;
        for (std::size_t q = 0; q < points.size(); ++q) {
            if (cached.atPoints.empty()) {
                evaluateShape(type, points[q].xi, shape);
            }
            if (!(sign * det(cached.atPoints.empty() ? shape : cached.atPoints[q]) > 0.0)) {
                return kJacobianAtPoint;
            }
        }
        for (std::size_t k = 0; k < nodes.size() && k < reference.size(); ++k) {
            if (cached.atNodes.empty()) {
                evaluateShape(type, reference[k], shape);
            }
            if (!(sign * det(cached.atNodes.empty() ? shape : cached.atNodes[k]) > 0.0)) {
                return static_cast<int>(k);
            }
        }
        return kJacobianOk;
    }

    // The problem of the Jacobian of a quadratic element ("element 5 (a
    // Tet10) is ...") from jacobianFault().
    [[nodiscard]] std::string jacobianProblem(ElementIndex element, int fault) const
    {
        const ElementTypeInfo& info = elementTypeInfo(m_mesh.elementType(element));
        const std::string name = elementName(element) + " (a " + std::string(info.name) + ")";
        const std::string distorted =
            " is distorted or inverted: its Jacobian determinant is zero or negative at ";
        if (fault == kJacobianAtPoint) {
            return name + distorted + "an integration point.";
        }
        const auto nodes = m_mesh.elementNodes(element);
        return name + distorted + "its " + nodeName(nodes[static_cast<std::size_t>(fault)]) +
               " (a mid-edge node may be too far from the middle of its edge).";
    }

    // REQ-028-11: a linear 2D or 3D element with an edge of a quadratic one
    // does not share its mid-edge node: a warning with the count and an
    // example.
    void checkConformity()
    {
        const auto owned = [this](std::size_t e) {
            return m_tables.inactive[e] == 0 && (m_tables.planeOwner[e] != kNoAssignment ||
                                                 m_tables.solidOwner[e] != kNoAssignment);
        };
        const auto key = [](NodeIndex a, NodeIndex b) {
            const auto lo = static_cast<std::uint64_t>(static_cast<std::uint32_t>(std::min(a, b)));
            const auto hi = static_cast<std::uint64_t>(static_cast<std::uint32_t>(std::max(a, b)));
            return (lo << 32U) | hi;
        };
        // The corner pairs of the edges of an element.
        const auto edgesOf = [this, &key](ElementIndex element, std::vector<std::uint64_t>& out) {
            out.clear();
            const ElementTypeInfo& info = elementTypeInfo(m_mesh.elementType(element));
            const auto nodes = m_mesh.elementNodes(element);
            if (info.dimension == 2) {
                for (int k = 0; k < info.vertexCount; ++k) {
                    out.push_back(key(nodes[static_cast<std::size_t>(k)],
                                      nodes[static_cast<std::size_t>((k + 1) % info.vertexCount)]));
                }
                return;
            }
            for (const LocalFace& face : elementFaces(info.family)) {
                const int count = face.vertexCount;
                for (int k = 0; k < count; ++k) {
                    const auto a = face.vertices.at(static_cast<std::size_t>(k));
                    const auto b = face.vertices.at(static_cast<std::size_t>((k + 1) % count));
                    out.push_back(key(nodes[a], nodes[b]));
                }
            }
        };
        std::vector<std::uint64_t> quadraticEdges;
        std::vector<std::uint64_t> edges;
        bool anyLinear = false;
        for (ElementIndex element = 0; element < m_mesh.elementCount(); ++element) {
            if (!owned(static_cast<std::size_t>(element))) {
                continue;
            }
            if (elementTypeInfo(m_mesh.elementType(element)).order == 2) {
                edgesOf(element, edges);
                quadraticEdges.insert(quadraticEdges.end(), edges.begin(), edges.end());
            } else {
                anyLinear = true;
            }
        }
        if (quadraticEdges.empty() || !anyLinear) {
            return;
        }
        std::ranges::sort(quadraticEdges);
        std::size_t count = 0;
        ElementIndex example = 0;
        for (ElementIndex element = 0; element < m_mesh.elementCount(); ++element) {
            if (!owned(static_cast<std::size_t>(element)) ||
                elementTypeInfo(m_mesh.elementType(element)).order != 1) {
                continue;
            }
            edgesOf(element, edges);
            if (std::ranges::any_of(edges, [&quadraticEdges](std::uint64_t edge) {
                    return std::ranges::binary_search(quadraticEdges, edge);
                })) {
                if (count++ == 0) {
                    example = element;
                }
            }
        }
        if (count == 0) {
            return;
        }
        warn(std::to_string(count) +
             (count == 1 ? " linear element shares" : " linear elements share") +
             " an edge with a quadratic element without its mid-edge node (for example the " +
             elementName(example) + "): the mesh is not conforming there.");
    }

    // REQ-025-04
    void checkSolidInitialStrains()
    {
        const auto& strains = m_model.solidInitialStrains;
        for (std::size_t i = 0; i < strains.size(); ++i) {
            const std::string label = itemLabel("Solid initial strain", i);
            const auto elements = resolve(m_mesh, strains[i].elements, 3);
            if (!elements) {
                add(label + ": " + elements.error().message);
                continue;
            }
            for (const ElementIndex element : *elements) {
                if (elementTypeInfo(m_mesh.elementType(element)).dimension != 3) {
                    add(label + ": the " + elementName(element) + " is not a 3D element.");
                    break;
                }
            }
        }
    }

    // REQ-025-09: the faces of a face item exist, on 3D elements.
    void checkFaces(const std::string& label, const std::vector<ElementFace>& faces)
    {
        for (const ElementFace& face : faces) {
            const auto element = m_mesh.findElement(face.element);
            if (!element) {
                add(label + ": the mesh has no element " + std::to_string(face.element) + ".");
                return;
            }
            const ElementTypeInfo& info = elementTypeInfo(m_mesh.elementType(*element));
            if (info.dimension != 3) {
                add(label + ": the " + elementName(*element) + " is not a 3D element.");
                return;
            }
            const auto count = static_cast<int>(elementFaces(info.family).size());
            if (face.face < 0 || face.face >= count) {
                add(label + ": the " + elementName(*element) + " has no face " +
                    std::to_string(face.face) + " (its faces are 0 to " +
                    std::to_string(count - 1) + ").");
                return;
            }
        }
    }

    // REQ-025-11
    void checkFaceLoads()
    {
        const auto& loads = m_model.faceLoads;
        for (std::size_t i = 0; i < loads.size(); ++i) {
            const std::string label = itemLabel("Face load", i);
            if (!loads[i].value.allFinite()) {
                add(label + ": the value must be a finite number.");
            }
            checkFaces(label, loads[i].faces);
        }
    }

    // REQ-025-13
    void checkFaceSprings()
    {
        const auto& springs = m_model.faceSprings;
        std::map<std::pair<ExternalId, int>, FaceAxes> axesOf;
        for (std::size_t i = 0; i < springs.size(); ++i) {
            const std::string label = itemLabel("Face spring", i);
            if (!(springs[i].stiffness.minCoeff() >= 0.0) || !springs[i].stiffness.allFinite()) {
                add(label + ": the stiffness must not be negative.");
            }
            checkFaces(label, springs[i].faces);
            // A face holds springs in one set of axes (SolidFace).
            for (const ElementFace& face : springs[i].faces) {
                const auto [it, added] =
                    axesOf.try_emplace({face.element, face.face}, springs[i].axes);
                if (!added && it->second != springs[i].axes) {
                    add(label + ": the face " + std::to_string(face.face) + " of the element " +
                        std::to_string(face.element) +
                        " already has a spring in other axes (global or normal and tangent).");
                    break;
                }
            }
        }
    }

    // Feature 035 (design 035 §4.5).

    // REQ-035-03, 07: material, thickness, linear 2D types and one owner per
    // element; no 2D or 3D elasticity in the model (036).
    void checkShellAssignments()
    {
        const auto& shells = m_model.shellAssignments;
        for (std::size_t i = 0; i < shells.size(); ++i) {
            const ShellAssignment& shell = shells[i];
            const std::string label = itemLabel("Shell assignment", i);
            if (const Material* material = m_model.findMaterial(shell.material)) {
                checkShellMaterial(*material);
            } else {
                add(label + ": material " + quoted(shell.material) + " does not exist.");
            }
            if (!(shell.thickness > 0.0) || !std::isfinite(shell.thickness)) {
                add(label + ": the thickness must be positive.");
            }
            if (shell.reference &&
                (!shell.reference->allFinite() || !(shell.reference->norm() > 0.0))) {
                add(label + ": the direction of the local x axis must not be zero.");
            }
            const auto elements = resolve(m_mesh, shell.elements, 2);
            if (!elements) {
                add(label + ": " + elements.error().message);
                continue;
            }
            bool typeSaid = false;
            for (const ElementIndex element : *elements) {
                const ElementType type = m_mesh.elementType(element);
                if (type != ElementType::Tri3 && type != ElementType::Quad4) {
                    if (!typeSaid) {
                        const ElementTypeInfo& info = elementTypeInfo(type);
                        add(label + ": the " + elementName(element) + " is a " +
                            std::string(info.name) +
                            (info.dimension == 2 ? ": shells take only linear elements (Tri3 and "
                                                   "Quad4); mesh again with the linear order."
                                                 : ", not a surface element."));
                        typeSaid = true;
                    }
                    continue;
                }
                const auto e = static_cast<std::size_t>(element);
                if (const int plane = m_tables.planeOwner[e]; plane != kNoAssignment) {
                    add("The " + elementName(element) + " has a plane assignment (" +
                        std::to_string(plane + 1) + ") and a shell assignment (" +
                        std::to_string(i + 1) + ").");
                    continue;
                }
                int& owner = m_tables.shellOwner[e];
                if (owner != kNoAssignment) {
                    add("The " + elementName(element) + " has two shell assignments (" +
                        std::to_string(owner + 1) + " and " + std::to_string(i + 1) + ").");
                    continue;
                }
                owner = static_cast<int>(i);
                m_tables.hasShells = true;
            }
        }
        if (!shells.empty() && !m_model.planeAssignments.empty()) {
            add("Shells and 2D elements cannot be in the same model: 2D elements only move in "
                "their plane. Make them shells too.");
        }
    }

    void checkShellMaterial(const Material& material)
    {
        const std::string name = "Material " + quoted(material.name);
        if (!(material.youngsModulus.value_or(0.0) > 0.0)) {
            addOnce(name + ": the Young's modulus must be given and positive.");
        }
        if (!material.poissonsRatio) {
            addOnce(name + ": the Poisson's ratio must be given for shells.");
        } else if (const double nu = *material.poissonsRatio; !(nu > -1.0) || !(nu <= 0.5)) {
            addOnce(name + ": the Poisson's ratio must be between -1 and 0.5.");
        }
        if (m_model.gravity && !hasWeight(material)) {
            addOnce(name + ": the density must be given and positive for the self-weight.");
        }
    }

    // REQ-035-01, 03: the nodes of the shells get the six dofs; an element
    // without area, or folded: the normal at a corner against the one at the
    // centre.
    void checkShells()
    {
        const DofMask dofs = dofsOf(ElementKind::Beam3D);
        std::vector<std::size_t> count(m_model.shellAssignments.size(), 0);
        std::vector<ElementIndex> first(m_model.shellAssignments.size(), -1);
        for (ElementIndex element = 0; element < m_mesh.elementCount(); ++element) {
            const int owner = m_tables.shellOwner[static_cast<std::size_t>(element)];
            if (owner == kNoAssignment) {
                continue;
            }
            const auto nodes = m_mesh.elementNodes(element);
            for (const NodeIndex node : nodes) {
                m_tables.nodeDofs[static_cast<std::size_t>(node)] |= dofs;
            }
            if (!isFair(nodes)) {
                const auto i = static_cast<std::size_t>(owner);
                if (count[i]++ == 0) {
                    first[i] = element;
                }
            }
        }
        for (std::size_t i = 0; i < count.size(); ++i) {
            if (count[i] == 0) {
                continue;
            }
            std::string message = itemLabel("Shell assignment", i) + ": the " +
                                  elementName(first[i]) + " has no area or is folded over itself.";
            if (count[i] > 1) {
                message += " " + std::to_string(count[i] - 1) +
                           (count[i] == 2 ? " other element has" : " other elements have") +
                           " the same problem.";
            }
            add(std::move(message));
        }
    }

    [[nodiscard]] bool isFair(std::span<const NodeIndex> nodes) const
    {
        const std::size_t n = nodes.size();
        const auto at = [&](std::size_t k) -> Eigen::Vector3d {
            return m_mesh.nodeCoordinates(nodes[k % n]);
        };
        const Eigen::Vector3d centre = n == 4 ? (at(2) - at(0)).cross(at(3) - at(1)).eval()
                                              : (at(1) - at(0)).cross(at(2) - at(0)).eval();
        double size = 0.0;
        for (std::size_t k = 0; k < n; ++k) {
            size = std::max(size, (at(k + 1) - at(k)).squaredNorm());
        }
        if (!(centre.norm() > kNoArea * size)) {
            return false;
        }
        const Eigen::Vector3d normal = centre.normalized();
        for (std::size_t k = 0; k < n; ++k) {
            const Eigen::Vector3d corner = (at(k + 1) - at(k)).cross(at(k + n - 1) - at(k));
            if (!(corner.dot(normal) > kNoArea * size)) {
                return false;
            }
        }
        return true;
    }

    // The elements of an item for shells: all of them must be shells.
    void needShells(const std::string& label, const ElementTarget& target,
                    std::string_view expansion = {})
    {
        const auto elements = resolve(m_mesh, target, 2);
        if (!elements) {
            add(label + ": " + elements.error().message);
            return;
        }
        for (const ElementIndex element : *elements) {
            if (m_tables.shellOwner[static_cast<std::size_t>(element)] == kNoAssignment) {
                add(label + ": the " + elementName(element) + " has no shell assignment.");
                return;
            }
            if (!expansion.empty()) {
                needExpansion(element, expansion);
            }
        }
    }

    // REQ-035-04
    void checkShellLoads()
    {
        const auto& loads = m_model.shellLoads;
        for (std::size_t i = 0; i < loads.size(); ++i) {
            const std::string label = itemLabel("Shell load", i);
            if (!loads[i].value.allFinite()) {
                add(label + ": the value must be a finite number.");
            }
            needShells(label, loads[i].elements);
        }
    }

    void checkShellGradients()
    {
        const auto& gradients = m_model.shellGradients;
        for (std::size_t i = 0; i < gradients.size(); ++i) {
            const std::string label = itemLabel("Shell temperature gradient", i);
            if (!std::isfinite(gradients[i].alongNormal)) {
                add(label + ": the value must be a finite number.");
            }
            needShells(label, gradients[i].elements, "temperature gradient");
        }
    }

    void checkShellEdgeLoads()
    {
        const auto& loads = m_model.shellEdgeLoads;
        for (std::size_t i = 0; i < loads.size(); ++i) {
            const std::string label = itemLabel("Shell edge load", i);
            if (!loads[i].force.allFinite() || !std::isfinite(loads[i].moment)) {
                add(label + ": the force and the moment must be finite numbers.");
            }
            for (const ElementSide& side : loads[i].sides) {
                const auto element = m_mesh.findElement(side.element);
                if (!element) {
                    add(label + ": the mesh has no element " + std::to_string(side.element) + ".");
                    break;
                }
                if (m_tables.shellOwner[static_cast<std::size_t>(*element)] == kNoAssignment) {
                    add(label + ": the " + elementName(*element) + " has no shell assignment.");
                    break;
                }
                if (side.side < 0 ||
                    side.side >= elementTypeInfo(m_mesh.elementType(*element)).vertexCount) {
                    add(label + ": the " + elementName(*element) + " has no side " +
                        std::to_string(side.side) + ".");
                    break;
                }
            }
        }
    }

    // REQ-035-05
    void checkShellSprings()
    {
        const auto& springs = m_model.shellSprings;
        std::map<ElementIndex, FaceAxes> axesOf;
        for (std::size_t i = 0; i < springs.size(); ++i) {
            const std::string label = itemLabel("Shell spring", i);
            if (!(springs[i].stiffness.minCoeff() >= 0.0) || !springs[i].stiffness.allFinite()) {
                add(label + ": the stiffness must not be negative.");
            }
            needShells(label, springs[i].elements);
            // An element holds springs in one set of axes (ShellData).
            for (const ElementIndex element :
                 resolve(m_mesh, springs[i].elements, 2).value_or(std::vector<ElementIndex>{})) {
                const auto [it, added] = axesOf.try_emplace(element, springs[i].axes);
                if (!added && it->second != springs[i].axes) {
                    add(label + ": the " + elementName(element) +
                        " already has a spring in other axes (global or normal and tangent).");
                    break;
                }
            }
        }
    }

    const Model& m_model;
    const Mesh& m_mesh;
    ValidationTables m_tables;
    std::vector<ModelIssue> m_issues;
    std::set<std::string, std::less<>> m_said;
    std::vector<bool> m_valid;                     // per assignment: material and section usable
    std::vector<double> m_flexible;                // per element: flexible length of a valid beam
    std::map<NodeIndex, ElementIndex> m_arcMiddle; // the middle nodes of the arcs
    bool m_solidMesh = false;                      // the mesh has 3D elements (025)
};

} // namespace

Expected<std::vector<ElementIndex>> resolveBarsAndPlanes(const Mesh& mesh,
                                                         const ElementTarget& target)
{
    const auto* group = std::get_if<GroupRef>(&target);
    if (group == nullptr) {
        return resolve(mesh, target);
    }
    auto lines = resolve(mesh, target, 1);
    auto surfaces = resolve(mesh, target, 2);
    auto volumes = resolve(mesh, target, 3);
    if (!lines && !surfaces && !volumes) {
        return makeError("The mesh has no group \"" + group->name +
                         "\" of lines, surfaces or volumes.");
    }
    std::vector<ElementIndex> elements = lines.value_or(std::vector<ElementIndex>{});
    const auto more = surfaces.value_or(std::vector<ElementIndex>{});
    elements.insert(elements.end(), more.begin(), more.end());
    const auto solids = volumes.value_or(std::vector<ElementIndex>{});
    elements.insert(elements.end(), solids.begin(), solids.end());
    std::ranges::sort(elements);
    return elements;
}

double modelSize(const Mesh& mesh)
{
    const BoundingBox box = mesh.boundingBox();
    return box.isEmpty() ? 0.0 : (box.max - box.min).norm();
}

std::string quoted(std::string_view name)
{
    return "\"" + std::string(name) + "\"";
}

bool isLinearSolid(ElementType type)
{
    return type == ElementType::Tet4 || type == ElementType::Wedge6 ||
           type == ElementType::Pyramid5 || type == ElementType::Hex8;
}

bool isElasticityPlane(ElementType type)
{
    switch (type) {
    case ElementType::Tri3:
    case ElementType::Quad4:
    case ElementType::Tri6:
    case ElementType::Quad8:
    case ElementType::Quad9:
        return true;
    default:
        return false;
    }
}

bool isElasticitySolid(ElementType type)
{
    switch (type) {
    case ElementType::Tet4:
    case ElementType::Wedge6:
    case ElementType::Pyramid5:
    case ElementType::Hex8:
    case ElementType::Tet10:
    case ElementType::Hex20:
    case ElementType::Hex27:
    case ElementType::Wedge15:
    case ElementType::Wedge18:
    case ElementType::Pyramid13:
    case ElementType::Pyramid14:
        return true;
    default:
        return false;
    }
}

std::string reducedIntegrationHint(const Model& model)
{
    constexpr const char* kHint =
        "Reduced integration can leave spurious modes; try Full integration.";
    if (!model.mesh) {
        return {};
    }
    const auto usesReduced = [&model](const ElementTarget& target, int dimension) {
        const auto elements = resolve(*model.mesh, target, dimension);
        return elements && std::ranges::any_of(*elements, [&model](ElementIndex element) {
                   return hasReducedIntegration(model.mesh->elementType(element));
               });
    };
    for (const PlaneAssignment& plane : model.planeAssignments) {
        if (plane.integration == Integration::Reduced && usesReduced(plane.elements, 2)) {
            return kHint;
        }
    }
    for (const SolidAssignment& solid : model.solidAssignments) {
        if (solid.integration == Integration::Reduced && usesReduced(solid.elements, 3)) {
            return kHint;
        }
    }
    return {};
}

bool isBeam(ElementKind kind)
{
    return kind == ElementKind::Beam2D || kind == ElementKind::Beam3D;
}

DofMask dofsOf(ElementKind kind)
{
    const DofMask plane = mask(DofType::U) | mask(DofType::V);
    switch (kind) {
    case ElementKind::Truss2D:
        return plane;
    case ElementKind::Truss3D:
        return static_cast<DofMask>(plane | mask(DofType::W));
    case ElementKind::Beam2D:
        return static_cast<DofMask>(plane | mask(DofType::RZ));
    case ElementKind::Beam3D:
        break;
    }
    return static_cast<DofMask>(plane | mask(DofType::W) | mask(DofType::RX) | mask(DofType::RY) |
                                mask(DofType::RZ));
}

std::shared_ptr<const SectionSolution>
solvedSection(const Model& model, const ValidationTables& tables, std::string_view name)
{
    const Section* section = model.findSection(name);
    if (section == nullptr) {
        return nullptr;
    }
    const auto index = static_cast<std::size_t>(section - model.sections.data());
    if (index < tables.sections.size() && tables.sections[index]) {
        return tables.sections[index];
    }
    auto solution = solveSection(*section);
    return solution ? *solution : nullptr;
}

double sectionArea(const Section& section)
{
    if (!section.shape) {
        return section.area.value_or(0.0);
    }
    return sectionProperties(section).value_or(SectionProperties{}).area;
}

Expected<BeamSetup> beamSetup(const Model& model, ElementIndex element,
                              const ValidationTables& tables)
{
    const Mesh& mesh = *model.mesh;
    const auto e = static_cast<std::size_t>(element);
    const Assignment& assignment = model.assignments[static_cast<std::size_t>(tables.owner[e])];
    const Material& material = *model.findMaterial(assignment.material);
    const auto solved = solvedSection(model, tables, assignment.section);
    const SectionProperties section = solved ? solved->properties() : SectionProperties{};

    BeamSetup setup;
    BeamData& beam = setup.data;
    if (const int offset = tables.offsetOf[e]; offset != kNoItem) {
        const RigidOffset& o = model.rigidOffsets[static_cast<std::size_t>(offset)];
        beam.offsets = {o.start, o.end};
        if (o.alongNormal != 0.0 && !tables.shellNormals.empty()) {
            const auto ends = mesh.elementNodes(element);
            for (std::size_t k = 0; k < 2; ++k) {
                beam.offsets.at(k) +=
                    o.alongNormal * tables.shellNormals[static_cast<std::size_t>(ends[k])];
            }
        }
    }
    const auto nodes = mesh.elementNodes(element);
    const Eigen::Vector3d p = mesh.nodeCoordinates(nodes[0]) + beam.offsets[0];
    const Eigen::Vector3d q = mesh.nodeCoordinates(nodes[1]) + beam.offsets[1];
    setup.length = (q - p).norm();
    if (!(setup.length > 0.0)) {
        return makeError("the rigid offsets leave no flexible length.");
    }
    // REQ-008b-13: an arc through the ends of the flexible length and the
    // middle node (design 008b Â§5.2).
    std::optional<Arc> arc;
    const bool line3 = mesh.elementType(element) == ElementType::Line3;
    Eigen::Vector3d towards = q;
    if (line3 && assignment.curved == CurvedFormulation::Isoparametric) {
        // REQ-008b-14: the quadratic curve through the ends and the middle
        // node; its tangent at the start gives the axes there (for the loads).
        const Eigen::Vector3d m = mesh.nodeCoordinates(nodes[2]);
        setup.isoparametric = true;
        setup.length = isoLength({p, q, m});
        towards = p + (-1.5 * p - 0.5 * q + 2.0 * m);
    } else if (line3) {
        auto through = arcThrough(p, mesh.nodeCoordinates(nodes[2]), q);
        if (!through) {
            return tl::unexpected(through.error());
        }
        arc = *through;
        setup.length = arc->length;
    }
    // The principal axes: the local ones turned by the principal angle.
    const double angle = assignment.kind == ElementKind::Beam2D ? 0.0 : section.principalAngle;
    if (arc) {
        towards = p + arc->startTangent;
    }
    const auto axes =
        beamAxes(p, towards, assignment.reference, assignment.rollAngle + angle, assignment.kind);
    if (!axes) {
        return makeError("the reference vector is parallel to the bar.");
    }
    beam.axes = *axes;
    beam.endAxes = beam.axes;
    if (arc) {
        beam.curvature = arcCurvature(beam.axes, *arc);
        beam.arcLength = arc->length;
        beam.endAxes = arcAxesAt(beam.axes, beam.curvature, arc->length);
    }

    const double e0 = material.youngsModulus.value_or(0.0);
    const double nu = material.poissonsRatio.value_or(0.0);
    const double g = material.poissonsRatio ? e0 / (2.0 * (1.0 + nu)) : 0.0;
    beam.axial = e0 * section.area;
    beam.bendingY = e0 * section.inertiaY;
    beam.bendingZ = e0 * section.inertiaZ;
    beam.torsional = g * section.torsionConstant;
    if (assignment.theory == BeamTheory::Timoshenko) {
        beam.shearY = g * section.shearAreaY.value_or(0.0);
        beam.shearZ = g * section.shearAreaZ.value_or(0.0);
    }
    beam.shearCentre = section.shearCentre;
    // REQ-008d-10, 12: the Wagner properties of the section.
    beam.polarRadius2 = section.polarRadius2;
    beam.monosymmetryY = section.monosymmetryY;
    beam.monosymmetryZ = section.monosymmetryZ;
    // REQ-008d-01: torsion with warping, 3D beams.
    if (assignment.warping && assignment.kind == ElementKind::Beam3D) {
        beam.warpingStiffness = e0 * section.warpingConstant;
    }
    // REQ-032-04, 05: the flexural rotary inertia only in Timoshenko's theory.
    const double rho = material.density.value_or(0.0);
    beam.mass.line = rho * section.area;
    beam.mass.polar = rho * (section.inertiaY + section.inertiaZ);
    if (assignment.theory == BeamTheory::Timoshenko) {
        beam.mass.rotaryY = rho * section.inertiaY;
        beam.mass.rotaryZ = rho * section.inertiaZ;
    }
    if (beam.warpingStiffness > 0.0) {
        beam.mass.warping = rho * section.warpingConstant;
    }
    for (int end = 0; end < 2; ++end) {
        const int item = tables.connectionOf[e][static_cast<std::size_t>(end)];
        if (item == kNoItem) {
            continue;
        }
        const auto& stiffness = model.endConnections[static_cast<std::size_t>(item)].stiffness;
        for (std::size_t k = 0; k < stiffness.size(); ++k) {
            beam.springs[static_cast<std::size_t>(end)][k] = stiffness[k].value_or(kRigid);
        }
    }
    if (const int foundation = tables.foundationOf[e]; foundation != kNoItem) {
        const ElasticFoundation& f = model.foundations[static_cast<std::size_t>(foundation)];
        beam.foundation << f.translational, f.torsional;
    }
    setup.frame.principalAxes = beam.axes;
    setup.frame.curvature = beam.curvature;
    setup.reference = assignment.reference;
    setup.roll = assignment.rollAngle + angle;
    setup.frame.principalAngle = angle;
    setup.frame.shearCentre = section.shearCentre;
    return setup;
}

Validation validateModel(const Model& model)
{
    Validator validator(model);
    Validation validation;
    validation.tables = validator.run();
    validation.issues = validator.issues();
    return validation;
}

} // namespace fem::core::detail
