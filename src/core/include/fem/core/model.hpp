#pragma once

#include <fem/core/dof_map.hpp>
#include <fem/core/element_integration.hpp>
#include <fem/core/expected.hpp>
#include <fem/core/material.hpp>
#include <fem/core/mesh.hpp>
#include <fem/core/plane.hpp>
#include <fem/core/plane_element.hpp>
#include <fem/core/shell_element.hpp>
#include <fem/core/solid.hpp>
#include <fem/core/solid_element.hpp>

#include <Eigen/Core>
#include <array>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <variant>
#include <vector>

namespace fem::core {

// A group of the mesh, by name.
struct GroupRef
{
    std::string name;
};

// External ids: the numbers the user sees.
struct ElementIds
{
    std::vector<ExternalId> ids;
};

struct NodeIds
{
    std::vector<ExternalId> ids;
};

// REQ-007-04: elements, as a group (of dimension 1; of dimension 2 for the
// targets of 2D elements, REQ-024-06) or a list of ids.
using ElementTarget = std::variant<GroupRef, ElementIds>;
// REQ-007-05: nodes, as the nodes of the groups with that name (of any
// dimension) or a list of ids.
using NodeTarget = std::variant<GroupRef, NodeIds>;

enum class ElementKind : std::uint8_t { Truss2D, Truss3D, Beam2D, Beam3D };

// REQ-008-07
enum class BeamTheory : std::uint8_t { EulerBernoulli, Timoshenko };

// The axes in which a load on a bar is given.
enum class Axes : std::uint8_t { Global, Local };

// REQ-008b-12: the formulation of a curved beam (a Line3 element).
enum class CurvedFormulation : std::uint8_t {
    Arc,          // circular arc through the three nodes, dofs at the ends
    Isoparametric // quadratic curve, dofs at the three nodes
};

// REQ-008d-03: the warping at one end of a beam with warping.
enum class WarpingCondition : std::uint8_t {
    Free,       // no bimoment
    Restrained, // no warping (end plate, stiffener)
    Elastic,    // a bimoment spring: B = stiffness * psi
    Continuous  // shares the warping dof of the node with the other continuous ends
};

// REQ-007-04, 008-07, 09: what the elements of a target are made of. The
// theory and the orientation only matter for beams.
struct Assignment
{
    ElementTarget elements;
    ElementKind kind = ElementKind::Truss3D;
    // NOLINTBEGIN(readability-redundant-member-init): GCC warns without the {}
    std::string material{};
    std::string section{};
    // NOLINTEND(readability-redundant-member-init)
    BeamTheory theory = BeamTheory::EulerBernoulli;
    // 3D beams: the local y is the part of this vector normal to the bar
    // (default: global Z, or global X for a bar along Z; design 008 §5.2).
    std::optional<Eigen::Vector3d> reference = std::nullopt;
    double rollAngle = 0.0; // about the bar axis, radians
    // REQ-008d-01: torsion with warping (Vlasov), 3D beams.
    bool warping = false;
    // REQ-008b-12: how Line3 beams are formulated.
    CurvedFormulation curved = CurvedFormulation::Arc;
};

// REQ-007-05, 008-16: a support (value 0) or a settlement in one direction,
// a translation (u, v, w), a rotation (rx, ry, rz) or the warping
// (REQ-008d-04).
struct Restraint
{
    NodeTarget nodes;
    DofType dof = DofType::U;
    double value = 0.0;
};

// REQ-007-06: actions of the single load case. Feature 008d (ADR 0008): in
// the second order and the buckling the nodal moments are semitangential,
// the conservative moments the flexural-torsional terms assume; they need
// no load stiffness.
struct NodalForce
{
    NodeTarget nodes;
    Eigen::Vector3d force = Eigen::Vector3d::Zero();  // on each node
    Eigen::Vector3d moment = Eigen::Vector3d::Zero(); // REQ-008-16: Mx, My, Mz
    double bimoment = 0.0;                            // REQ-008d-04, on the warping dof
};

struct TemperatureChange
{
    ElementTarget elements;
    double deltaT = 0.0;
};

struct InitialStrain
{
    ElementTarget elements;
    double strain = 0.0; // eps0: assembly defect or prestress
};

enum class BarEnd : std::uint8_t { Start, End, Both };

// REQ-008-11, 12: per local force of the end (N, Vy, Vz, T, My, Mz): empty is
// a rigid connection, 0 a release, a positive value a spring. 2D beams only
// use N, Vy and Mz.
struct EndConnection
{
    ElementTarget elements;
    BarEnd end = BarEnd::Both;
    std::array<std::optional<double>, 6> stiffness{};
};

// REQ-008-14: rigid links, in global axes, from each node to the start and to
// the end of the flexible length.
struct RigidOffset
{
    ElementTarget elements;
    Eigen::Vector3d start = Eigen::Vector3d::Zero();
    Eigen::Vector3d end = Eigen::Vector3d::Zero();
    // REQ-036-07: of a 3D beam on a shell, added at both ends: this length
    // along the normal of the shell at the node (that of its assignment).
    double alongNormal = 0.0;
};

// REQ-008-15: Winkler springs per length, in local axes.
struct ElasticFoundation
{
    ElementTarget elements;
    Eigen::Vector3d translational = Eigen::Vector3d::Zero(); // kx, ky, kz
    double torsional = 0.0;                                  // about x
};

// REQ-008-17: a position along the flexible length, as a fraction of it or
// as a length from its start.
struct BarPosition
{
    double value = 0.0;
    bool fraction = true;
};

// REQ-008-16: a load per length of the bar, uniform or linear between two
// positions.
struct DistributedLoad
{
    ElementTarget elements;
    Axes axes = Axes::Global;
    Eigen::Vector3d startValue = Eigen::Vector3d::Zero();
    Eigen::Vector3d endValue = Eigen::Vector3d::Zero();
    BarPosition from{.value = 0.0, .fraction = true};
    BarPosition to{.value = 1.0, .fraction = true};
    // REQ-008b-17: torque per length about the local x axis, 3D beams.
    double startTorque = 0.0;
    double endTorque = 0.0;
    // REQ-008d-13: where the forces act in the section, local (y, z) of the
    // bar as the user sees them, from the centroid; empty: the centroid.
    // 3D beams only.
    std::optional<Eigen::Vector2d> point = std::nullopt;
};

// REQ-008-16: a force and a moment at a point of the span.
struct ConcentratedLoad
{
    ElementTarget elements;
    Axes axes = Axes::Global;
    Eigen::Vector3d force = Eigen::Vector3d::Zero();
    Eigen::Vector3d moment = Eigen::Vector3d::Zero();
    BarPosition at{.value = 0.5, .fraction = true};
    std::optional<Eigen::Vector2d> point = std::nullopt; // REQ-008d-13, as DistributedLoad
};

// REQ-008-16: temperature gradients across the section, local axes, uniform
// along the bar.
struct TemperatureGradient
{
    ElementTarget elements;
    double alongY = 0.0; // dT/dy
    double alongZ = 0.0; // dT/dz
};

// REQ-008d-03: the warping condition of ends of beams with warping, instead
// of the default (continuous between collinear ends, free otherwise).
struct WarpingEnd
{
    ElementTarget elements;
    BarEnd end = BarEnd::Both;
    WarpingCondition condition = WarpingCondition::Restrained;
    double stiffness = 0.0; // Elastic: kw >= 0, bimoment per unit rate of twist
};

// Feature 024 (2D elasticity).

// REQ-024-01, 02, 06: what 2D elements (Tri3, Quad4) are made of.
struct PlaneAssignment
{
    ElementTarget elements; // groups of dimension 2
    PlaneState state = PlaneState::PlaneStress;
    // NOLINTNEXTLINE(readability-redundant-member-init): GCC warns without it
    std::string material{};
    double thickness = 1.0; // plane stress only
    QuadFormulation quad = QuadFormulation::IncompatibleModes;
    // REQ-028-10: for the types that have a reduced rule (else Full).
    Integration integration = Integration::Full;
};

// ADR 0023: side `side` of a 2D element, from its vertex `side` to the next.
struct ElementSide
{
    ExternalId element = 0;
    int side = 0;

    friend bool operator==(const ElementSide&, const ElementSide&) = default;
};

// REQ-024-11: a traction on sides of 2D elements, force per area, with its
// value at the two ends of each side (in the side's direction). A pressure
// p is the traction (-p, 0) in NormalTangent axes.
struct EdgeLoad
{
    // NOLINTBEGIN(readability-redundant-member-init): GCC warns without the {}
    std::vector<ElementSide> sides{};
    EdgeAxes axes = EdgeAxes::Global;
    std::vector<Eigen::Vector2d> start{}; // per side
    std::vector<Eigen::Vector2d> end{};   // per side
    // NOLINTEND(readability-redundant-member-init)
};

// REQ-024-14: a distributed spring on sides of 2D elements, force per
// length per displacement.
struct EdgeSpring
{
    // NOLINTNEXTLINE(readability-redundant-member-init): GCC warns without it
    std::vector<ElementSide> sides{};
    EdgeAxes axes = EdgeAxes::Global;
    Eigen::Vector2d stiffness = Eigen::Vector2d::Zero();
};

// REQ-024-14: springs to the ground at nodes, in global axes; a rotational
// one only where the node has the rotation (a beam).
struct NodalSpring
{
    NodeTarget nodes;
    Eigen::Vector3d translational = Eigen::Vector3d::Zero(); // kx, ky, kz
    Eigen::Vector3d rotational = Eigen::Vector3d::Zero();    // k about x, y, z
};

// REQ-033-09: a mass at each of the nodes, and its moments of inertia about
// x, y and z, which only count where the node has the rotation (a beam). It
// enters the mass and, with the gravity, the loads, along the displacements
// that the node has. Not scaled by the model, as a nodal force: per unit
// thickness in plane strain, of the whole turn (a ring) in an axisymmetric
// model.
struct NodalMass
{
    NodeTarget nodes;
    double mass = 0.0;
    Eigen::Vector3d inertia = Eigen::Vector3d::Zero();
};

// REQ-024-04: an initial strain of 2D elements (eps_x, eps_y, gamma_xy,
// eps_theta).
struct PlaneInitialStrain
{
    ElementTarget elements;
    PlaneTensor strain;
};

// Feature 025 (3D elasticity).

// REQ-025-06: what 3D elements (Tet4, Wedge6, Pyramid5, Hex8) are made of.
struct SolidAssignment
{
    ElementTarget elements; // groups of dimension 3
    // NOLINTNEXTLINE(readability-redundant-member-init): GCC warns without it
    std::string material{};
    HexFormulation hex = HexFormulation::IncompatibleModes;
    // REQ-028-10: for the types that have a reduced rule (else Full).
    Integration integration = Integration::Full;
};

// Face `face` of a 3D element, numbered as in elementFaces(family).
struct ElementFace
{
    ExternalId element = 0;
    int face = 0;

    friend bool operator==(const ElementFace&, const ElementFace&) = default;
};

// REQ-025-11: a uniform load on faces of 3D elements, force per area: a
// pressure (value.x(), positive inward) or a traction in global axes.
struct FaceLoad
{
    enum class Kind : std::uint8_t { Pressure, Traction };
    // NOLINTNEXTLINE(readability-redundant-member-init): GCC warns without it
    std::vector<ElementFace> faces{};
    Kind kind = Kind::Pressure;
    Eigen::Vector3d value = Eigen::Vector3d::Zero();
};

// REQ-025-13: a distributed spring on faces of 3D elements, force per area
// per displacement (NormalTangent: x normal, y tangential).
struct FaceSpring
{
    // NOLINTNEXTLINE(readability-redundant-member-init): GCC warns without it
    std::vector<ElementFace> faces{};
    FaceAxes axes = FaceAxes::Global;
    Eigen::Vector3d stiffness = Eigen::Vector3d::Zero();
};

// REQ-025-04: an initial strain of 3D elements (six components).
struct SolidInitialStrain
{
    ElementTarget elements;
    SolidTensor strain;
};

// Feature 035 (shells).

// REQ-035-03: what shell elements (Tri3, Quad4, anywhere in space) are made
// of.
struct ShellAssignment
{
    ElementTarget elements; // groups of dimension 2
    // NOLINTNEXTLINE(readability-redundant-member-init): GCC warns without it
    std::string material{};
    double thickness = 0.0;
    // The local x is this vector projected on the surface (default: global
    // X; design 035 §4.2).
    std::optional<Eigen::Vector3d> reference = std::nullopt;
    bool flip = false; // the normal opposite to the elements' own
};

// REQ-035-04: a uniform load on the face of shells, force per area: a
// pressure (value.x(), positive against the normal) or a traction in global
// axes.
struct ShellLoad
{
    ElementTarget elements;
    FaceLoad::Kind kind = FaceLoad::Kind::Pressure;
    Eigen::Vector3d value = Eigen::Vector3d::Zero();
};

// The axes of a load on the sides of shells: global, or those of the side
// (x outward in the plane of the shell, y along the side, z the normal).
enum class ShellEdgeAxes : std::uint8_t { Global, Local };

// REQ-035-04: a uniform load on sides of shells, per length: a force and a
// moment about the direction of the side (from its vertex to the next).
struct ShellEdgeLoad
{
    // NOLINTNEXTLINE(readability-redundant-member-init): GCC warns without it
    std::vector<ElementSide> sides{};
    ShellEdgeAxes axes = ShellEdgeAxes::Global;
    Eigen::Vector3d force = Eigen::Vector3d::Zero();
    double moment = 0.0;
};

// REQ-035-05: a distributed spring on the face of shells, force per area per
// displacement (NormalTangent: x normal, y tangential).
struct ShellSpring
{
    ElementTarget elements;
    FaceAxes axes = FaceAxes::Global;
    Eigen::Vector3d stiffness = Eigen::Vector3d::Zero();
};

// REQ-035-04: a temperature that varies across the thickness, dT/dz along
// the normal, zero at the middle surface.
struct ShellGradient
{
    ElementTarget elements;
    double alongNormal = 0.0;
};

// Feature 036 (bars, shells and 3D elements in one model).

// REQ-036-03: Rigid passes forces and moments; Hinge only forces.
enum class ConnectionKind : std::uint8_t { Rigid, Hinge };

// REQ-036-02, 04 (ADR 0034): the nodes of bars and shells, among `nodes` or of
// the whole model with `all`, that lie on or in the 3D elements follow them.
// `reach`: how far from them a node may be; 0 for a small part of the size of
// the element.
struct SolidConnection
{
    // NOLINTNEXTLINE(readability-redundant-member-init): GCC warns without it
    NodeTarget nodes{};
    bool all = false;
    ConnectionKind kind = ConnectionKind::Rigid;
    double reach = 0.0;
};

// REQ-007-03: the document of an analysis. A value type: copies share the
// immutable mesh. Materials and sections are referred to by name; nothing is
// checked on edit (see validate() in static_analysis.hpp).
struct Model
{
    std::shared_ptr<const Mesh> mesh;
    std::vector<Material> materials;
    std::vector<Section> sections;
    std::vector<Assignment> assignments;
    std::vector<Restraint> restraints;
    std::vector<NodalForce> nodalForces;
    std::optional<Eigen::Vector3d> gravity; // acceleration on the whole model
    std::vector<TemperatureChange> temperatureChanges;
    std::vector<InitialStrain> initialStrains;
    // Feature 008: beams.
    std::vector<EndConnection> endConnections;
    std::vector<RigidOffset> rigidOffsets;
    std::vector<ElasticFoundation> foundations;
    std::vector<DistributedLoad> distributedLoads;
    std::vector<ConcentratedLoad> concentratedLoads;
    std::vector<TemperatureGradient> temperatureGradients;
    // Feature 008d: warping.
    std::vector<WarpingEnd> warpingEnds;
    // Feature 024: 2D elasticity.
    std::vector<PlaneAssignment> planeAssignments;
    std::vector<EdgeLoad> edgeLoads;
    std::vector<EdgeSpring> edgeSprings;
    std::vector<NodalSpring> nodalSprings;
    std::vector<NodalMass> nodalMasses; // Feature 033
    std::vector<PlaneInitialStrain> planeInitialStrains;
    // Feature 025: 3D elasticity (nodalSprings and inactive are shared).
    std::vector<SolidAssignment> solidAssignments;
    std::vector<FaceLoad> faceLoads;
    std::vector<FaceSpring> faceSprings;
    std::vector<SolidInitialStrain> solidInitialStrains;
    // Feature 035: shells (nodalSprings, temperatureChanges are shared).
    std::vector<ShellAssignment> shellAssignments;
    std::vector<ShellLoad> shellLoads;
    std::vector<ShellEdgeLoad> shellEdgeLoads;
    std::vector<ShellSpring> shellSprings;
    std::vector<ShellGradient> shellGradients;
    std::vector<SolidConnection> solidConnections; // Feature 036
    // REQ-024-10: elements that take no part in the analysis (the lines
    // without a bar assignment on region borders): no assignment needed.
    ElementIds inactive;

    // The first with that name, or null.
    [[nodiscard]] const Material* findMaterial(std::string_view name) const;
    [[nodiscard]] const Section* findSection(std::string_view name) const;
};

// Internal indices of a target, sorted and unique, or why it does not
// resolve (missing group, unknown id).
[[nodiscard]] Expected<std::vector<ElementIndex>> resolve(const Mesh& mesh,
                                                          const ElementTarget& target);
// The same with the groups of dimension `dimension` (2 for 2D elements).
[[nodiscard]] Expected<std::vector<ElementIndex>>
resolve(const Mesh& mesh, const ElementTarget& target, int dimension);
[[nodiscard]] Expected<std::vector<NodeIndex>> resolve(const Mesh& mesh, const NodeTarget& target);

} // namespace fem::core
