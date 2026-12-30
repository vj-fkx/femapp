#pragma once

// Feature 010: the model document (design 010 §4, §5.2, §5.3).

#include <fem/core/dof_map.hpp>
#include <fem/core/mesh.hpp>
#include <fem/core/model.hpp>
#include <fem/core/time_function.hpp>
#include <fem/geom/drawing.hpp>
#include <fem/setup/analysis_settings.hpp>
#include <fem/setup/units.hpp>

#include <Eigen/Core>
#include <array>
#include <cstdint>
#include <optional>
#include <span>
#include <string>
#include <utility>
#include <variant>
#include <vector>

namespace fem::setup {

// A stable identity of an item; 0 is never used, ids are never reused.
enum class ItemId : std::uint64_t {};

// REQ-010-12: a mesh group, by name and dimension.
struct GroupTarget
{
    std::string name;
    int dimension = 1;

    friend bool operator==(const GroupTarget&, const GroupTarget&) = default;
};

// REQ-024-10: an edge of a region of the drawing: the edge `edge` of its
// loop `loop` (0 the outer one, then the holes), in loop order. Kept by the
// region's id, never by the mesh: resolved on the mesh of each analysis.
struct RegionEdgeTarget
{
    geom::EntityId region{};
    int loop = 0;
    int edge = 0;

    friend bool operator==(const RegionEdgeTarget&, const RegionEdgeTarget&) = default;
};

// REQ-025-09: face `face` (as in core::elementFaces) of the 3D element
// `element` of the mesh of the targets' `meshGeneration` (stale after a new
// mesh, like picked elements, REQ-025-14).
struct FaceTarget
{
    core::ExternalId element = 0;
    int face = 0;

    friend bool operator==(const FaceTarget&, const FaceTarget&) = default;
};

// REQ-026-22 (ADR 0025): a face of a solid of the drawing, or of a swept
// region (geom::SweepShape numbers them), kept by its id, never by the mesh:
// resolved on the mesh of each analysis (mesher::LineMeshMap::solidFaces).
struct SolidFaceTarget
{
    geom::EntityId solid{};
    int face = 0; // kLostFace: an edit of the solid took it away (REQ-026-23)

    friend bool operator==(const SolidFaceTarget&, const SolidFaceTarget&) = default;
};
inline constexpr int kLostFace = -1;

// REQ-035-06: an edge of a surface of the drawing, or of a solid meshed as a
// surface (geom::shellTopology numbers them), kept by its id: resolved on the
// mesh of each analysis (mesher::LineMeshMap::surfaceEdges).
struct SurfaceEdgeTarget
{
    geom::EntityId surface{};
    int edge = 0; // kLostEdge: an edit of the surface numbered its edges anew

    friend bool operator==(const SurfaceEdgeTarget&, const SurfaceEdgeTarget&) = default;
};
inline constexpr int kLostEdge = -1;

// REQ-010-11, 12: what an item acts on, never mesh numbers alone:
// drawing entities, mesh groups, and elements and nodes picked in the mesh
// of `meshGeneration` (REQ-010-13).
struct Targets
{
    // NOLINTBEGIN(readability-redundant-member-init): GCC warns without the {}
    std::vector<geom::EntityId> entities{};
    std::vector<GroupTarget> groups{};
    std::vector<core::ExternalId> elements{};
    std::vector<core::ExternalId> nodes{};
    std::uint64_t meshGeneration = 0;
    std::vector<RegionEdgeTarget> regionEdges{};   // REQ-024-10
    std::vector<FaceTarget> faces{};               // REQ-025-09
    std::vector<SolidFaceTarget> solidFaces{};     // REQ-026-22; of surfaces too (REQ-035-04)
    std::vector<SurfaceEdgeTarget> surfaceEdges{}; // REQ-035-06
    // NOLINTEND(readability-redundant-member-init)

    [[nodiscard]] bool empty() const noexcept
    {
        return entities.empty() && groups.empty() && elements.empty() && nodes.empty() &&
               regionEdges.empty() && faces.empty() && solidFaces.empty() && surfaceEdges.empty();
    }
    friend bool operator==(const Targets&, const Targets&) = default;
};

// REQ-010-04: an extra property of a material, only informative (fy, fu,
// fck, G...): its key, its quantity for the unit conversion, its value.
// New keys need no change in the conversion (design §5.9).
struct MaterialProperty
{
    std::string key;
    Quantity quantity;
    double value = 0.0;

    friend bool operator==(const MaterialProperty&, const MaterialProperty&) = default;
};

// REQ-010-04, 05: the data of each item is the core type; where the core
// type has a target of its own, it is not used: `targets` is.
struct MaterialItem
{
    ItemId id{};
    core::Material data;
    // NOLINTBEGIN(readability-redundant-member-init): GCC warns without the {}
    std::string standard{}; // "EN 1993-1-1"; empty for a material of the user's
    std::string grade{};    // "S355"
    std::vector<MaterialProperty> properties{};
    // NOLINTEND(readability-redundant-member-init)
};

struct SectionItem
{
    ItemId id{};
    core::Section data;
};

// REQ-010-07
struct BarAssignment
{
    ItemId id{};
    Targets targets;
    core::Assignment data;
};

// REQ-010-08
struct ConnectionItem
{
    ItemId id{};
    Targets targets;
    core::EndConnection data;
};

struct OffsetItem
{
    ItemId id{};
    Targets targets;
    core::RigidOffset data;
};

struct FoundationItem
{
    ItemId id{};
    Targets targets;
    core::ElasticFoundation data;
};

struct WarpingEndItem
{
    ItemId id{};
    Targets targets;
    core::WarpingEnd data;
};

// REQ-010-15: the dofs held (value 0); settlements are loads.
struct SupportItem
{
    ItemId id{};
    Targets targets;
    std::array<bool, core::kDofTypeCount> held{};
};

// REQ-024-06: what 2D elements (regions, groups of dimension 2, picked
// elements) are made of.
struct PlaneAssignmentItem
{
    ItemId id{};
    Targets targets;
    core::PlaneAssignment data;
};

// REQ-025-06: what 3D elements (groups of dimension 3, picked elements) are
// made of.
struct SolidAssignmentItem
{
    ItemId id{};
    Targets targets;
    core::SolidAssignment data;
};

// REQ-035-03: the shell that regions, surfaces, solids meshed as surfaces,
// groups of dimension 2 and picked elements are made of.
struct ShellAssignmentItem
{
    ItemId id{};
    Targets targets;
    core::ShellAssignment data;
};

// REQ-036-02: the bars and shells of the targets (their nodes), or all of the
// model with data.all, joined to the 3D elements they touch.
struct SolidConnectionItem
{
    ItemId id{};
    Targets targets;
    // NOLINTNEXTLINE(readability-redundant-member-init): GCC warns without it
    core::SolidConnection data{};
};

// REQ-024-14: springs to the ground, like a support (not in a load case):
// on nodes (points, nodes, the nodes of entities), force per length and
// moment per radian; on region edges, force per length per length, in
// `axes`; on the edges of shells (REQ-035-05), also the third component and
// `rotational`, moment per radian per length, in global axes.
struct SpringItem
{
    ItemId id{};
    Targets targets;
    core::EdgeAxes axes = core::EdgeAxes::Global; // edges only
    Eigen::Vector3d translational = Eigen::Vector3d::Zero();
    Eigen::Vector3d rotational = Eigen::Vector3d::Zero(); // nodes, edges of shells
};

// REQ-024-14, REQ-035-05: a spring with region edges or surface edges among
// its targets is a spring on edges (translational x, y in `axes`,
// force/length^2, and on shells z and `rotational`, force; its other targets
// are not used); otherwise one on the nodes of its targets
// (force/length, moment/radian, global axes).
[[nodiscard]] inline bool onEdges(const SpringItem& spring) noexcept
{
    return !spring.targets.regionEdges.empty() || !spring.targets.surfaceEdges.empty();
}

// REQ-025-13: a spring with faces among its targets (faces, or groups of
// dimension 2 of a mesh with 3D elements) is a spring on faces: the
// translational x, y, z in `axes` (NormalTangent: x normal, y tangential),
// force/length^3. Only the picked faces are checked here; build.cpp also
// treats surface groups. REQ-035-05: the same on the faces of shells.
[[nodiscard]] inline bool onFaces(const SpringItem& spring) noexcept
{
    return !spring.targets.faces.empty() || !spring.targets.solidFaces.empty();
}

// REQ-033-09: a mass (and its inertias) at each node of the targets (points,
// nodes, the nodes of entities and groups), as a support: in every load case.
struct NodalMassItem
{
    ItemId id{};
    Targets targets;
    core::NodalMass data;
};

// REQ-025-11: a uniform pressure (value.x(), positive inward) or traction
// (global, force per area) on faces of 3D elements.
struct FaceLoad
{
    core::FaceLoad::Kind kind = core::FaceLoad::Kind::Pressure;
    Eigen::Vector3d value = Eigen::Vector3d::Zero();

    friend bool operator==(const FaceLoad&, const FaceLoad&) = default;
};

// REQ-024-11: a pressure (positive pushing into the region; start.x() is p)
// or a traction (force per area, in `axes`) on region edges, uniform or
// varying linearly from the start of each edge (in loop order) to its end.
struct EdgeLoad
{
    enum class Kind : std::uint8_t { Pressure, Traction };
    Kind kind = Kind::Pressure;
    core::EdgeAxes axes = core::EdgeAxes::Global; // traction only
    Eigen::Vector2d start = Eigen::Vector2d::Zero();
    Eigen::Vector2d end = Eigen::Vector2d::Zero(); // used when linear
    bool linear = false;

    friend bool operator==(const EdgeLoad&, const EdgeLoad&) = default;
};

// REQ-035-04: a load per length on edges of shells: region edges and surface
// edges. A pressure or a traction on their faces is a FaceLoad. The edge runs
// in the order of the loop of a region, and along its curve in a surface: the
// moment is about that direction, and it is the y of the Local axes (x is
// outward from the shell, z its normal), whatever way the elements run.
struct ShellEdgeLoad
{
    core::ShellEdgeAxes axes = core::ShellEdgeAxes::Global;
    Eigen::Vector3d force = Eigen::Vector3d::Zero();
    double moment = 0.0; // about the edge's direction, per length

    friend bool operator==(const ShellEdgeLoad&, const ShellEdgeLoad&) = default;
};

// REQ-010-16: the actions of a load case.
struct Settlement
{
    core::DofType dof = core::DofType::U;
    double value = 0.0;
};

struct SelfWeight
{
    Eigen::Vector3d acceleration = Eigen::Vector3d::Zero();
};

using Action = std::variant<core::NodalForce, core::DistributedLoad, core::ConcentratedLoad,
                            SelfWeight, core::TemperatureChange, core::TemperatureGradient,
                            core::InitialStrain, Settlement, EdgeLoad, core::PlaneInitialStrain,
                            FaceLoad, core::SolidInitialStrain, ShellEdgeLoad, core::ShellGradient>;

struct LoadCase
{
    ItemId id{};
    std::string name;
    // REQ-010-26: the standard and the category of its action (keys of
    // actionCategories()); empty for none.
    // NOLINTBEGIN(readability-redundant-member-init): GCC warns without the {}
    std::string standard{};
    std::string category{};
    // NOLINTEND(readability-redundant-member-init)
    // REQ-034-05: how its actions vary in time; the transient analysis only.
    core::TimeFunction time{};
};

struct LoadItem
{
    ItemId id{};
    ItemId loadCase{};
    Targets targets; // none for a self-weight
    Action action;
};

// REQ-010-17: a sum of load cases times factors.
struct Combination
{
    ItemId id{};
    std::string name;
    std::vector<std::pair<ItemId, double>> terms;
};

using Item = std::variant<MaterialItem, SectionItem, BarAssignment, ConnectionItem, OffsetItem,
                          FoundationItem, WarpingEndItem, SupportItem, LoadCase, LoadItem,
                          Combination, PlaneAssignmentItem, SpringItem, SolidAssignmentItem,
                          NodalMassItem, ShellAssignmentItem, SolidConnectionItem>;

[[nodiscard]] ItemId idOf(const Item& item);
// The targets of an item, or null for items without (materials, sections,
// load cases, combinations).
[[nodiscard]] const Targets* targetsOf(const Item& item);
[[nodiscard]] Targets* targetsOf(Item& item);

// REQ-010-23: one reversible change: the items taken out and put in (the
// same id in both is a change of that item), and the unit system, the
// active case and the options of the analysis before and after.
struct DocumentEdit
{
    std::vector<Item> removed;
    std::vector<Item> added;
    std::optional<std::pair<UnitSystem, UnitSystem>> units;
    std::optional<std::pair<std::optional<ItemId>, std::optional<ItemId>>> activeCase;
    std::optional<std::pair<AnalysisSettings, AnalysisSettings>> analysis; // REQ-011-01

    [[nodiscard]] bool empty() const noexcept
    {
        return removed.empty() && added.empty() && !units && !activeCase && !analysis;
    }
};

// REQ-010-01: the model document. A value type, without Qt; items are kept
// in the order they were made (by id), and keep their id for ever.
class Document
{
public:
    [[nodiscard]] UnitSystem units() const noexcept { return m_units; }
    [[nodiscard]] std::optional<ItemId> activeCase() const noexcept { return m_activeCase; }
    // REQ-011-01: the analysis run for every case.
    [[nodiscard]] const AnalysisSettings& analysis() const noexcept { return m_analysis; }
    // REQ-011-12 (design 011 §5.3): one per state. apply() gives a revision
    // never seen before; revert() brings back the one before the edit it
    // reverts (the undo is LIFO).
    [[nodiscard]] std::uint64_t revision() const noexcept { return m_revision; }

    // Reserves a fresh id.
    [[nodiscard]] ItemId nextId() noexcept;
    // REQ-014-03: the last id reserved, which the project file keeps.
    [[nodiscard]] std::uint64_t lastId() const noexcept { return m_lastId; }

    [[nodiscard]] const Item* find(ItemId id) const;
    [[nodiscard]] std::span<const Item> items() const noexcept { return m_items; }
    [[nodiscard]] std::size_t size() const noexcept { return m_items.size(); }

    // Takes out `edit.removed`, puts in `edit.added`, then sets the units,
    // the active case and the analysis to their values after.
    void apply(const DocumentEdit& edit);
    // The inverse of apply.
    void revert(const DocumentEdit& edit);
    // REQ-014-03: the items of a project in place of these, in the order of
    // their ids, with the units, the active case and the analysis. The next
    // id comes after the larger of `lastId` and the ids; the revision is one
    // never seen, and nothing is left to undo. The ids must be distinct.
    void restore(std::vector<Item> items, std::uint64_t lastId, UnitSystem units,
                 std::optional<ItemId> activeCase, const AnalysisSettings& analysis);

private:
    void insert(const Item& item);
    void erase(ItemId id);

    std::vector<Item> m_items; // sorted by id
    UnitSystem m_units = UnitSystem::KilonewtonMetre;
    std::optional<ItemId> m_activeCase;
    AnalysisSettings m_analysis;
    std::uint64_t m_lastId = 0;
    std::uint64_t m_revision = 0;
    std::uint64_t m_lastRevision = 0;     // the revisions handed out so far
    std::vector<std::uint64_t> m_earlier; // the revision before each apply
};

} // namespace fem::setup
