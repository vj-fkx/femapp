#pragma once

// Feature 010: the core::Model of a load case or combination, built from
// the document on the current mesh (design 010 §5.3, §5.4; REQ-010-10, 13,
// 14, 17, 20, 21).

#include <fem/core/mesh.hpp>
#include <fem/core/model.hpp>
#include <fem/geom/drawing.hpp>
#include <fem/mesher/line_mesher.hpp>
#include <fem/setup/document.hpp>

#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace fem::setup {

// The mesh the model is built on.
struct MeshContext
{
    std::shared_ptr<const core::Mesh> mesh;
    // The map to the drawing (MESH); null for an imported mesh.
    std::shared_ptr<const mesher::LineMeshMap> map;
    // Bumped on every new mesh (REQ-010-13).
    std::uint64_t generation = 0;
    // The revision of the drawing meshed (MESH); none for an imported mesh.
    std::optional<std::uint64_t> drawingRevision;
};

// A load case or a combination (REQ-010-17). REQ-033-07: none (ItemId{}) is
// accepted when the analysis of the document is modal.
// REQ-034-05: `factor` multiplies the actions of a load case (a term of a
// combination on its own); a combination has its factors.
struct LoadSelection
{
    ItemId item{};
    double factor = 1.0;
};

enum class Severity : std::uint8_t { Error, Warning };

enum class IssueKind : std::uint8_t {
    NoMesh,            // no mesh to build on
    MeshOutOfDate,     // the drawing changed after MESH
    MissingEntity,     // an entity of the targets is not in the drawing
    EntityNotMeshed,   // an entity has nothing in the mesh (or the mesh has no map)
    MissingGroup,      // a group of the targets is not in the mesh
    StaleSelection,    // elements or nodes picked in another mesh
    MissingElement,    // a picked element is not in the mesh
    MissingNode,       // a picked node is not in the mesh
    UnknownMaterial,   // an assignment names a material that is not there
    UnknownSection,    // an assignment names a section that is not there
    UnknownLoad,       // the selection is not a load case or a combination
    SettlementNotHeld, // a settlement on a dof that no support holds
    TrussBuckling,     // REQ-010-10: trusses do not buckle between their nodes
    UnknownEdge,       // REQ-024-10: a region edge that its region no longer has
    Core,              // an issue of core::validate (REQ-010-21)
    // REQ-025-10 (warning): elements of a surface group that match no face
    // of a 3D element; detail "<count>:<group name>" (the count before the
    // first ':').
    UnmatchedFaces,
    // REQ-025-14: faces picked on another mesh (as StaleSelection).
    StaleFaces,
    // REQ-026-24: a solid or a swept region with something assigned and no
    // mesh; detail "<id>" or "<id>:<mesher::SweepLeftOut as a number>", or
    // "<id>:surface" for a solid meshed as a surface (REQ-027-28).
    SolidNotMeshed,
    // REQ-026-23: a face of a solid lost in an edit, or that it does not
    // have; detail "<id>" or "<id>:<face>".
    UnknownSolidFace,
    // REQ-026-25 (warning): a 2D assignment on a region that is swept, kept
    // without effect; detail "<id>".
    IgnoredBySweep,
    // REQ-027-28, REQ-035-13 (warning, once, without an item): the elements
    // of surfaces and of solids meshed as surfaces without a shell take no
    // part in the analysis; detail "<count of elements>".
    IgnoredSurfaces,
    // REQ-027-28 (warning): an assignment on a surface (an entity, a face, a
    // group or picked elements of one), left out; detail "<id>". On a solid
    // meshed as a surface it is a SolidNotMeshed with detail "<id>:surface".
    // Since 035 only when the surface has no shell, or the item is one of
    // bars, 2D or 3D elements.
    SurfaceTarget,
    // REQ-035-06: an edge of a surface lost in an edit, or that it does not
    // have; detail "<id>" or "<id>:<edge>".
    UnknownSurfaceEdge,
    // REQ-035-04: a load of shells where there is no shell; detail "<id>" of
    // the entity, "<region>/<loop>/<edge>" or "element:<element id>".
    NoShell,
    // REQ-035-04: a load of 2D edges (force per area) on an edge of shells,
    // which take one per length (ShellEdgeLoad); detail
    // "<region>/<loop>/<edge>" or "<surface>:<edge>".
    ShellEdgeTraction,
    // REQ-035-05: a spring in normal and tangential axes on an edge of
    // shells, which only takes global ones; the detail as above.
    ShellEdgeSpringAxes
};

// REQ-010-20: a problem of the build, with the item involved when there is
// one. `detail` names what is wrong (an entity id, a group, a name).
struct BuildIssue
{
    Severity severity = Severity::Error;
    IssueKind kind = IssueKind::NoMesh;
    std::optional<ItemId> item;
    std::string detail;
};

struct BuildResult
{
    core::Model model;
    std::vector<BuildIssue> issues;
};

// REQ-010-20: the core::Model of `load` on the mesh of `mesh`. Items with
// invalid targets give an issue and are left out; a combination is the sum
// of its cases times their factors, as one set of actions.
[[nodiscard]] BuildResult buildModel(const Document& document, const geom::Drawing& drawing,
                                     const MeshContext& mesh, LoadSelection load);

// REQ-034-05: the load cases of `load` with their factors: itself times
// `factor`, the terms of a combination, or none.
[[nodiscard]] std::vector<LoadSelection> casesOf(const Document& document, LoadSelection load);

// REQ-010-21: the issues of the build, then those of core::validate on the
// model built (kind Core, without an item; REQ-025-08: the core's warnings
// with Severity::Warning); without a mesh, only NoMesh.
[[nodiscard]] std::vector<BuildIssue> checkModel(const Document& document,
                                                 const geom::Drawing& drawing,
                                                 const MeshContext& mesh, LoadSelection load);

// REQ-010-13, 14: the state of the targets of an item, for the tree.
// REQ-024-10: UnknownEdge, a region edge its region no longer has.
// REQ-025-14: picked faces of another mesh are a StaleSelection.
enum class TargetState : std::uint8_t {
    Valid,
    MissingEntity,
    StaleSelection,
    MissingGroup,
    UnknownEdge,
    UnknownSolidFace // REQ-026-23; an edge of a surface too (REQ-035-06)
};

[[nodiscard]] TargetState targetState(const Targets& targets, const geom::Drawing& drawing,
                                      const MeshContext& mesh);

} // namespace fem::setup
