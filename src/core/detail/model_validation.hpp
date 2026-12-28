#pragma once

// The validation of a model (REQ-007-09, 10, 14; REQ-008-24), shared by
// validate() and runLinearStatic(), and what both need to build the beams.

#include <fem/core/beam_element.hpp>
#include <fem/core/beam_loads.hpp>
#include <fem/core/dof_map.hpp>
#include <fem/core/model.hpp>
#include <fem/core/section.hpp>
#include <fem/core/static_analysis.hpp>

#include <Eigen/Core>
#include <array>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace fem::core::detail {

inline constexpr int kNoAssignment = -1;
inline constexpr int kNoItem = -1;

// Feature 036 (ADR 0034): the dof `dof` of `node`, of a bar or a shell, is the
// sum of `terms`, each `factor` times a dof of a node of a 3D element.
struct TieTerm
{
    NodeIndex node = 0;
    DofType dof = DofType::U;
    double factor = 0.0;
};
struct NodeTie
{
    NodeIndex node = 0;
    DofType dof = DofType::U;
    std::vector<TieTerm> terms;
};

// What validation learns about the model, reused by the analysis.
struct ValidationTables
{
    std::vector<int> owner;        // per element: assignment, or kNoAssignment
    std::vector<DofMask> nodeDofs; // per node, from the valid bars
    // Per element: the item of the model that applies, or kNoItem.
    std::vector<int> offsetOf;
    std::vector<int> foundationOf;
    std::vector<std::array<int, 2>> connectionOf; // start, end
    bool hasBeams = false;
    // Feature 024: per element, its PlaneAssignment or kNoAssignment; the
    // elements of Model::inactive (1); the state of the 2D elements.
    std::vector<int> planeOwner;
    std::vector<std::uint8_t> inactive;
    std::optional<PlaneState> planeState;
    // Feature 025: per element, its SolidAssignment or kNoAssignment. The
    // unassigned elements of a mesh with 3D elements are also inactive
    // (REQ-025-07, 08).
    std::vector<int> solidOwner;
    bool hasSolids = false; // some 3D element has an assignment
    // Feature 035: per element, its ShellAssignment or kNoAssignment.
    std::vector<int> shellOwner;
    bool hasShells = false;
    // Feature 036: the ties of the solid connections; per node, the unit
    // normal of its shells (zero without any), only when an offset needs it.
    std::vector<NodeTie> ties;
    std::vector<NodeIndex> connected; // the nodes on them, increasing
    std::vector<Eigen::Vector3d> shellNormals;
    // Per section of the model: solved once (design 008b §5.7), null when
    // invalid or unused.
    std::vector<std::shared_ptr<const SectionSolution>> sections;
};

struct Validation
{
    ValidationTables tables;
    std::vector<ModelIssue> issues;
};

// Every problem of a model that has a mesh, in model order.
[[nodiscard]] Validation validateModel(const Model& model);

// The elements of a target whose group may hold lines, surfaces or volumes
// (loads that apply to bars, 2D and 3D elements alike, features 024, 025): a
// group name takes the groups of dimension 1, 2 and 3 with that name.
[[nodiscard]] Expected<std::vector<ElementIndex>> resolveBarsAndPlanes(const Mesh& mesh,
                                                                       const ElementTarget& target);

// The length that scales the geometric tolerances: the diagonal of the
// bounding box of the mesh.
[[nodiscard]] double modelSize(const Mesh& mesh);

// REQ-025-01: the 3D element types analysed (Tet4, Wedge6, Pyramid5, Hex8).
[[nodiscard]] bool isLinearSolid(ElementType type);

// REQ-028-09: the types of 2D elasticity (Tri3, Quad4, Tri6, Quad8, Quad9)
// and of 3D elasticity (Tet4, Wedge6, Pyramid5, Hex8, Tet10, Hex20, Hex27,
// Wedge15, Wedge18, Pyramid13, Pyramid14).
[[nodiscard]] bool isElasticityPlane(ElementType type);
[[nodiscard]] bool isElasticitySolid(ElementType type);

// REQ-028-08: the hint added to a singular stiffness failure when a plane
// or solid assignment asks for the reduced rule and has an element of a
// type that has one; empty otherwise.
[[nodiscard]] std::string reducedIntegrationHint(const Model& model);

// The dofs an element kind gives to its nodes.
[[nodiscard]] DofMask dofsOf(ElementKind kind);

[[nodiscard]] bool isBeam(ElementKind kind);

[[nodiscard]] std::string quoted(std::string_view name);

// The section area that a bar uses (shape or generic).
[[nodiscard]] double sectionArea(const Section& section);

// The solved section of that name, from the tables (solving it if needed).
[[nodiscard]] std::shared_ptr<const SectionSolution>
solvedSection(const Model& model, const ValidationTables& tables, std::string_view name);

// A beam resolved from the model: its data without the span loads, the
// frame of the loads and the flexible length.
struct BeamSetup
{
    BeamData data;
    SpanFrame frame;
    double length = 0.0;
    // REQ-008b-14: an isoparametric curved beam, with the rule of its axes.
    bool isoparametric = false;
    std::optional<Eigen::Vector3d> reference;
    double roll = 0.0; // of the assignment plus the principal angle
};

// For an element whose assignment, material and section are valid; fails
// for a reference parallel to the bar or no flexible length.
[[nodiscard]] Expected<BeamSetup> beamSetup(const Model& model, ElementIndex element,
                                            const ValidationTables& tables);

} // namespace fem::core::detail
