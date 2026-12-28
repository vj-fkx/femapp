#pragma once

// Feature 010 (design §5.5, REQ-010-19): the fields of each kind of item,
// for the properties panel. A field reads and writes its item; the panel
// only lays the fields out, so the rules live here and are tested without
// widgets.

#include <fem/geom/drawing.hpp>
#include <fem/setup/document.hpp>
#include <fem/setup/units.hpp>

#include <QString>
#include <QStringList>

#include <Eigen/Core>
#include <array>
#include <cstdint>
#include <functional>
#include <optional>
#include <span>
#include <utility>
#include <variant>
#include <vector>

namespace fem::app {

// The value of a field: empty (an optional value not given), a number, an
// integer index of a choice, a flag, a text or a vector.
using FieldValue = std::variant<std::monostate, double, int, bool, QString, Eigen::Vector3d>;

enum class FieldKind : std::uint8_t { Number, Choice, Flag, Text, Vector, Info };

// What a number may be.
enum class Range : std::uint8_t { Any, Positive, NonNegative, Poisson };

struct Field
{
    QString label;
    FieldKind kind = FieldKind::Number;
    setup::Quantity quantity; // Number and Vector
    bool optional = false;    // a Number that may be left empty
    Range range = Range::Any; // Number
    QStringList choices;      // Choice
    std::function<FieldValue(const setup::Item&)> get;
    // Writes a valid value; false (and the item untouched) for an invalid
    // one.
    std::function<bool(setup::Item&, const FieldValue&)> set;
};

// The fields of `item`; `document` gives the names to choose from (the
// materials and sections of an assignment). REQ-025-13: `faceSpring` shows
// a spring as a face spring whatever its targets (a dialog whose surface
// groups are still to be checked).
[[nodiscard]] std::vector<Field> fieldsOf(const setup::Item& item, const setup::Document& document,
                                          bool faceSpring = false);

// A number typed in a field: the point as decimal separator, whatever the
// locale (as the command line of 005); empty text is std::monostate.
[[nodiscard]] std::optional<FieldValue> parseNumber(const QString& text);
// A number shown in a field, with up to 12 significant digits.
[[nodiscard]] QString formatNumber(double value);

// REQ-010-15: the shortcuts of the Supports menu. Fixed holds the
// translations and rotations, Pinned the translations, Roller the
// translation along the global Y (vertical in the plane of the drawing);
// Custom holds nothing, to be checked dof by dof.
enum class SupportPreset : std::uint8_t { Fixed, Pinned, Roller, Custom };

[[nodiscard]] setup::SupportItem supportOf(SupportPreset preset);

// REQ-010-16: the actions of the Add load menu, in the order of
// setup::Action.
enum class LoadKind : std::uint8_t {
    Nodal,
    Distributed,
    Concentrated,
    SelfWeight,
    Temperature,
    Gradient,
    InitialStrain,
    Settlement,
    EdgeLoad,           // REQ-024-11: a pressure or a traction on region edges
    PlaneInitialStrain, // REQ-024-12: of 2D elements
    FaceLoad,           // REQ-025-11: a pressure or a traction on faces of 3D elements
    SolidInitialStrain, // REQ-025-04: of 3D elements
    ShellEdgeLoad,      // REQ-035-04: a force and a moment per length on edges of shells
    ShellGradient       // REQ-035-04: a temperature gradient through their thickness
};
inline constexpr std::array<LoadKind, 14> kLoadKinds{
    LoadKind::Nodal,         LoadKind::Distributed,
    LoadKind::Concentrated,  LoadKind::SelfWeight,
    LoadKind::Temperature,   LoadKind::Gradient,
    LoadKind::InitialStrain, LoadKind::Settlement,
    LoadKind::EdgeLoad,      LoadKind::PlaneInitialStrain,
    LoadKind::FaceLoad,      LoadKind::SolidInitialStrain,
    LoadKind::ShellEdgeLoad, LoadKind::ShellGradient};

// A new action of `kind`: zero, but the self-weight, which is the gravity
// along -Y (vertical in the plane of the drawing) in `units`, a distributed
// load over the whole bar and a settlement of V.
[[nodiscard]] setup::Action newAction(LoadKind kind, setup::UnitSystem units);
// Whether the action acts on nodes (its targets are nodes) or on bars.
[[nodiscard]] bool loadOnNodes(LoadKind kind);
// REQ-024-11, REQ-035-04: whether the action acts on edges: of regions, or
// those of surfaces too (of shells).
[[nodiscard]] bool loadOnEdges(LoadKind kind);
// REQ-025-11, REQ-035-04: whether the action acts on faces of 3D elements,
// or on shells.
[[nodiscard]] bool loadOnFaces(LoadKind kind);
// The dimension of the mesh groups the action can target: 0 (nodes), 1
// (bars), 2 (2D elements; for a face load, the surface groups) or 3 (3D
// elements).
[[nodiscard]] int loadGroupDimension(LoadKind kind);
// REQ-024-11: a new edge load of `kind`, zero and uniform.
[[nodiscard]] setup::Action newEdgeLoad(setup::EdgeLoad::Kind kind);
// REQ-024-06: a new 2D assignment: plane stress, thickness 1 and
// incompatible modes, with the first material of `document` (none: empty).
[[nodiscard]] setup::PlaneAssignmentItem newPlaneAssignment(const setup::Document& document);
// REQ-025-11: a new face load of `kind`, zero.
[[nodiscard]] setup::Action newFaceLoad(core::FaceLoad::Kind kind);
// REQ-025-06: a new 3D assignment: incompatible modes for the Hex8, with
// the first material of `document` (none: empty).
[[nodiscard]] setup::SolidAssignmentItem newSolidAssignment(const setup::Document& document);
// REQ-035-03: a new shell assignment: thickness 0.1 m in the units of
// `document`, with its first material (none: empty), automatic axes.
[[nodiscard]] setup::ShellAssignmentItem newShellAssignment(const setup::Document& document);
// REQ-025-13: whether a spring acts on faces: faces picked, or only groups
// of dimension 2 (surface groups of a mesh with 3D elements).
[[nodiscard]] bool springOnFaces(const setup::SpringItem& spring);

// REQ-035-03: whether MESH gives surface elements that a shell can be assigned
// to for `entity`: a region without a sweep, a surface, or a solid whose mesh
// type is Surface.
[[nodiscard]] bool takesShells(const geom::Entity& entity);
// REQ-035-05: whether a spring acts on edges of shells: of surfaces, or of a
// region that a shell assignment of `document` names.
[[nodiscard]] bool springOnShellEdges(const setup::SpringItem& spring,
                                      const setup::Document& document);

// REQ-010-17: the terms of a combination from the factors typed per load
// case: an empty or zero factor leaves the case out; none when a factor is
// not a number.
[[nodiscard]] std::optional<std::vector<std::pair<setup::ItemId, double>>>
termsOf(std::span<const std::pair<setup::ItemId, QString>> typed);

// Feature 016 (design §5.10; REQ-016-26, 27): the fields of the entities
// selected in the drawing: the type, the layer and the color, which can be
// chosen, and the data of the shape and the length, only shown. With
// several entities a field whose values differ is empty. Feature 018
// (REQ-018-17, 28): of dimensions, also the style (chosen) and the text
// (typed).
// Feature 021 (REQ-021-21): of regions, the mesh element (chosen) and the
// mesh divisions (typed).
enum class EntityFieldRole : std::uint8_t {
    Type,
    Layer,
    Color,
    Data,
    DimStyle,
    DimText,
    MeshElement,
    MeshDivisions,
    MeshMethod, // REQ-022-16: Free or Structured
    MeshSize,   // REQ-022-16: a length or "Auto"
    // REQ-026-17, 18: a mesh option of solids or a sweep of regions; the
    // field has its own edit, `choose` (a choice) or `type` (a text).
    MeshOption
};

// REQ-026-18: the edit of the entities `ids` of `drawing`; nullopt when the
// text or the choice is refused.
template <typename Value>
using EntityFieldEdit = std::function<std::optional<geom::DrawingEdit>(
    const geom::Drawing& drawing, std::span<const geom::EntityId> ids, Value value)>;

struct EntityField
{
    QString label;
    EntityFieldRole role = EntityFieldRole::Data;
    // The {} lets designated initializers leave them out without the
    // -Wmissing-field-initializers of g++.
    // NOLINTBEGIN(readability-redundant-member-init)
    setup::Quantity quantity{}; // the unit of a Data number or point
    QString text{};             // Type and Data: the common text, or empty
    QStringList choices{};      // Layer, Color and DimStyle
    int current = -1;           // Layer, Color and DimStyle: the common choice, or -1
    // Layer: the layer of each choice.
    std::vector<geom::LayerId> layers{};
    // Color: the color of each choice (nullopt: ByLayer), and the index of
    // "Other...", which asks for a color (no entry in `colors`).
    std::vector<std::optional<geom::Color>> colors{};
    // DimStyle: the style of each choice.
    std::vector<geom::DimStyleId> styles{};
    // MeshOption: one of the two; `hint` says what may be typed.
    QString hint{};
    EntityFieldEdit<const QString&> type{};
    EntityFieldEdit<int> choose{};
    // NOLINTEND(readability-redundant-member-init)
    int otherIndex = -1;
};

// The fields of the entities of `ids` that are in `drawing` (none for no
// such entity): Type, Layer, Color, then the data. The data of one kind of
// entity (several of the same kind: each field common or empty); of
// different kinds, only the length when none is a point nor a dimension.
// Dimensions: the kind, the measure, the style and the text, then whether
// each origin is associated.
[[nodiscard]] std::vector<EntityField> entityFieldsOf(const geom::Drawing& drawing,
                                                      std::span<const geom::EntityId> ids);

// REQ-016-27: the edit of picking the choice `index` of a Layer, Color,
// DimStyle or mesh field for the entities of `ids` (an empty edit when nothing
// changes); none for "Other..." or an index out of range, or when an entity
// does not allow it (REQ-026-17: the sweep mode of a solid).
[[nodiscard]] std::optional<geom::DrawingEdit> entityChoiceEdit(const geom::Drawing& drawing,
                                                                std::span<const geom::EntityId> ids,
                                                                const EntityField& field,
                                                                int index);
// REQ-021-21: the edit of typing `text` in the mesh divisions of the
// regions among `ids`: "Auto", or two integers >= 1 ("4 x 6", "4,6" or
// "4 6"); nullopt when `text` is none of these. Empty text: no change.
// REQ-022-16: the edit of typing `text` in the mesh size of the regions
// among `ids`: "Auto", or a number > 0 (the decimal point); nullopt when it
// is neither. Empty text: no change.
[[nodiscard]] std::optional<geom::DrawingEdit> regionSizeEdit(const geom::Drawing& drawing,
                                                              std::span<const geom::EntityId> ids,
                                                              const QString& text);
[[nodiscard]] std::optional<geom::DrawingEdit>
regionDivisionsEdit(const geom::Drawing& drawing, std::span<const geom::EntityId> ids,
                    const QString& text);
// REQ-026-18: the edit of typing `text` in a MeshOption field: nothing when
// it is what the field shows; empty over a common value is "Auto" where the
// field allows it; nullopt when it is refused.
[[nodiscard]] std::optional<geom::DrawingEdit>
meshOptionTextEdit(const geom::Drawing& drawing, std::span<const geom::EntityId> ids,
                   const EntityField& field, const QString& text);
// REQ-018-17: the edit of typing `text` for the dimensions among `ids`.
[[nodiscard]] geom::DrawingEdit
dimTextEdit(const geom::Drawing& drawing, std::span<const geom::EntityId> ids, const QString& text);

} // namespace fem::app
