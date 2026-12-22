#pragma once

// Feature 016 (design §5.5): one state machine per drafting command, behind
// a small interface. The CommandSession keeps what is common to all of them:
// the running command, Enter to repeat, the last point for '@', and folding
// what a command changed into one undo step.

#include <fem/geom/commands.hpp>
#include <fem/geom/construction.hpp>
#include <fem/geom/dimension.hpp>
#include <fem/geom/modify.hpp>

#include <cstdint>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace fem::geom::detail {

// What a running command can do to the session.
class Context
{
public:
    virtual ~Context() = default;

    [[nodiscard]] virtual Drawing& drawing() = 0;
    // Applies `edit` to the drawing as part of the running command, and
    // after it what the dimensions held by its entities must do (design
    // 018 §5.3); returns all that was applied, so that a command undoing a
    // step of its own (TRIM, EXTEND) undoes the dimensions too.
    virtual DrawingEdit apply(const DrawingEdit& edit) = 0;
    virtual void message(MessageId id, int count = 0) = 0;
    // REQ-018-01 to 05: a message with what was measured.
    virtual void report(MessageId id, std::vector<double> values) = 0;
    // REQ-019-05: a message with names of named UCS.
    virtual void list(MessageId id, std::vector<std::string> names) = 0;
    // REQ-018-19: what the point being fed snapped to; none for a typed
    // point and outside feedPoint.
    [[nodiscard]] virtual std::optional<Anchor> pointAnchor() const = 0;
    // REQ-019-07, 08 (design 019 §5.2): the plane of the new planar
    // entities and of the dimensions (018), and the view it came from.
    [[nodiscard]] virtual WorkPlane workPlane() const = 0;
    [[nodiscard]] virtual const ViewOrientation& view() const = 0;
    // The values the edit commands remember between runs (design 017 §4.3).
    [[nodiscard]] virtual EditDefaults& defaults() = 0;
    // REQ-019-04: the UCS made current before, the last at the back.
    [[nodiscard]] virtual std::vector<Ucs>& ucsHistory() = 0;
    // REQ-019-10: PLAN asks the application to look at `ucs`.
    virtual void requestPlan(const Ucs& ucs) = 0;
    // REQ-019-15: whether the entity has an assignment of the model.
    [[nodiscard]] virtual bool keepEntity(EntityId id) const = 0;
    // REQ-021-20 (design 021 §5.10): what the running command applied so
    // far becomes an undo step of its own, as if the command had finished
    // there; what it applies next goes to the next step.
    virtual void endStep() = 0;
};

// Whether the command goes on after an input.
enum class Outcome : std::uint8_t { Continue, Finished };

class DraftCommand
{
public:
    DraftCommand() = default;
    DraftCommand(const DraftCommand&) = delete;
    DraftCommand& operator=(const DraftCommand&) = delete;
    DraftCommand(DraftCommand&&) = delete;
    DraftCommand& operator=(DraftCommand&&) = delete;
    virtual ~DraftCommand() = default;

    // Called once, right after the command is made. `preselected` holds
    // entities of the drawing, each once (REQ-005-27).
    [[nodiscard]] virtual Outcome start(std::span<const EntityId> preselected, Context& context);

    [[nodiscard]] virtual Prompt prompt() const = 0;
    [[nodiscard]] virtual InputKind inputKind() const = 0;
    [[nodiscard]] virtual bool wantsPoint() const = 0;
    [[nodiscard]] virtual bool wantsSelection() const { return false; }
    // REQ-018-07: the prompt takes the line typed as it is (the text of a
    // dimension), given to feedText; an empty line too.
    [[nodiscard]] virtual bool wantsText() const { return false; }
    [[nodiscard]] virtual Outcome feedText(std::string_view text, Context& context);
    // The previous point: rubber band, ortho and direct distance start here.
    [[nodiscard]] virtual std::optional<Vec3> referencePoint() const { return std::nullopt; }

    // A keyword typed at this prompt that the command takes as an option
    // (which may be more than the options the prompt shows).
    [[nodiscard]] virtual std::optional<OptionId> optionFor(std::string_view keyword) const;
    [[nodiscard]] virtual Outcome option(OptionId option, Context& context);

    [[nodiscard]] virtual Outcome feedPoint(const Vec3& point, Context& context) = 0;
    // A number typed while inputKind() is Number or Angle (degrees, design
    // 016 §5.5). By default it is not taken (InvalidInput).
    [[nodiscard]] virtual Outcome feedNumber(double value, Context& context);
    // The objects selected so far, while "Select objects" is asked; each
    // id once and in the drawing.
    virtual void feedSelection(std::span<const EntityId> ids);
    // REQ-017-14 to 22: an entity clicked while inputKind() is Pick, and the
    // ray of a click while it is Ray. By default neither is taken
    // (InvalidInput).
    [[nodiscard]] virtual Outcome feedPick(EntityId entity, const Ray& ray, Context& context);
    [[nodiscard]] virtual Outcome feedRay(const Ray& ray, Context& context);
    // Enter (or Space) on an empty line.
    [[nodiscard]] virtual Outcome enter(Context& context);
    // The command ends (Enter, Esc, another command): it makes what it still
    // holds (PLINE) and reports what it did (REQ-005-07).
    virtual void finish(Context& context) = 0;

    [[nodiscard]] virtual Preview preview(const std::optional<Vec3>& cursor,
                                          const Drawing& drawing) const;
    // REQ-019b-14, 15: the edges picked so far (FILLETEDGE, CHAMFEREDGE).
    [[nodiscard]] virtual std::span<const EdgeShape> pickedEdges() const { return {}; }
};

// The command `name`, never UNDO or REDO (the application does those).
[[nodiscard]] std::unique_ptr<DraftCommand> makeCommand(CommandName name);
// PLINE, with the arc mode of feature 016 (pline_command.cpp).
[[nodiscard]] std::unique_ptr<DraftCommand> makePlineCommand();
// The drawing commands of feature 016 (draw_commands.cpp): CIRCLE, ARC,
// ELLIPSE, RECTANG, POLYGON, SPLINE.
[[nodiscard]] std::unique_ptr<DraftCommand> makeDrawCommand(CommandName name);

// ROTATE, MIRROR, SCALE, ARRAYRECT, ARRAYPOLAR, EXPLODE and JOIN
// (modify_commands.cpp; REQ-017-06 to 08, 24 to 28).
[[nodiscard]] std::unique_ptr<DraftCommand> makeModifyCommand(CommandName name);
// Puts in `edit` the copy `id` of `entity` under `s`, told as a copy (REQ-018-23).
// REQ-026-23: the copy of a swept region takes the targets of its faces, so
// a reflection tells its loops reversed as well (noteReversed).
void addCopy(DrawingEdit& edit, const Entity& entity, const Similarity& s, EntityId id);

// OFFSET (offset_commands.cpp; REQ-017-10 to 13).
[[nodiscard]] std::unique_ptr<DraftCommand> makeOffsetCommand();
// REQ-017-33 to 37: the edit of the grip at `grip` (grip_command.cpp): the
// grips there of the editable entities of `selection`; nullptr when none
// is there.
[[nodiscard]] std::unique_ptr<DraftCommand>
makeGripCommand(const Drawing& drawing, std::span<const EntityId> selection, const Vec3& grip);
// FILLET and CHAMFER (offset_commands.cpp; REQ-017-19 to 22).
[[nodiscard]] std::unique_ptr<DraftCommand> makeCornerCommand(CommandName name);

// TRIM and EXTEND (trim_commands.cpp; REQ-017-14 to 18).
[[nodiscard]] std::unique_ptr<DraftCommand> makeTrimCommand(CommandName name);

// DIST, MEASUREGEOM and AREA (measure_commands.cpp; REQ-018-01 to 05).
[[nodiscard]] std::unique_ptr<DraftCommand> makeMeasureCommand(CommandName name);
// DIMLINEAR, DIMALIGNED, DIMANGULAR, DIMRADIUS, DIMDIAMETER, DIMREASSOCIATE
// and DIMDISASSOCIATE (dimension_commands.cpp; REQ-018-07 to 10, 24).
[[nodiscard]] std::unique_ptr<DraftCommand> makeDimensionCommand(CommandName name);
// UCS and PLAN (ucs_commands.cpp; REQ-019-02 to 05, 10).
[[nodiscard]] std::unique_ptr<DraftCommand> makeUcsCommand(CommandName name);
// REGION, UNION, SUBTRACT, INTERSECT and MASSPROP (region_commands.cpp;
// REQ-019-13 to 17, 20).
[[nodiscard]] std::unique_ptr<DraftCommand> makeRegionCommand(CommandName name);
// The solid commands of feature 019b (solid_commands.cpp; design §5.4).
[[nodiscard]] std::unique_ptr<DraftCommand> makeSolidCommand(CommandName name);
// REQ-026-17: `made`, a solid made anew from one with the options `mesh`,
// gets them; the direction and the mode only if it can still be swept so.
void keepMeshOptions(SolidEntity& made, const SolidMeshOptions& mesh);
// REQ-026-23 (ADR 0025): the faces of `after`, the new solid `id`, that come
// from `before`, a solid as it was before the edit (Derivation::Kind::Faces).
[[nodiscard]] Derivation facesFrom(const Entity& before, EntityId id, const SolidEntity& after,
                                   double tol);
// MESHREGION (mesh_region_command.cpp; REQ-021-20, 22, 23).
[[nodiscard]] std::unique_ptr<DraftCommand> makeMeshRegionCommand();
// MESHSOLID and MESHSWEEP (mesh_solid_command.cpp, mesh_sweep_command.cpp;
// REQ-026-18).
[[nodiscard]] std::unique_ptr<DraftCommand> makeMeshSolidCommand();
[[nodiscard]] std::unique_ptr<DraftCommand> makeMeshSweepCommand();
// EDGESURF, PLANESURF and EXTRACTFACES (surface_commands.cpp; REQ-027-04
// to 06); MESHSURFACE (mesh_surface_command.cpp; REQ-027-12).
[[nodiscard]] std::unique_ptr<DraftCommand> makeSurfaceCommand(CommandName name);
[[nodiscard]] std::unique_ptr<DraftCommand> makeMeshSurfaceCommand();
// MESHORDER (mesh_order_command.cpp; REQ-028-13).
[[nodiscard]] std::unique_ptr<DraftCommand> makeMeshOrderCommand();
// The point of `entity` under the click `ray` (its own position for a
// point entity).
[[nodiscard]] Vec3 pickedPoint(const Entity& entity, const Ray& ray, double tol);
// The line, or the straight piece of a polyline nearest to `near`, as its
// two ends; none for any other (or a piece of no length).
[[nodiscard]] std::optional<std::pair<Vec3, Vec3>> straightPieceAt(const Entity& entity,
                                                                   const Vec3& near);
// REQ-018-16: takes the dimensions out of `selection`, with
// DimensionsSkipped and their number; true when any was taken out.
bool skipDimensions(std::vector<EntityId>& selection, Context& context);
// REQ-019b-22: takes the solids out of `selection`, with SolidsSkipped.
bool skipSolids(std::vector<EntityId>& selection, Context& context);
// REQ-027-10: takes the surfaces out of `selection`, with SurfacesSkipped.
bool skipSurfaces(std::vector<EntityId>& selection, Context& context);
// REQ-019-26: the same as skipDimensions, and the regions too
// (RegionsSkipped); REQ-019b-22: and the solids (skipSolids); REQ-027-10:
// and the surfaces (skipSurfaces).
bool skipAnnotationsAndRegions(std::vector<EntityId>& selection, Context& context);
// The message for leaving out an entity that isLeftOutByCuts.
[[nodiscard]] MessageId skippedMessage(const Entity& entity) noexcept;

// REQ-016-25, REQ-017-01: takes out of `selection` the entities that are
// gone or on locked or hidden layers, with LockedSkipped for those; false
// (with NothingSelected) when none is left.
[[nodiscard]] bool keepEditable(std::vector<EntityId>& selection, Context& context);
// The entities of `ids` still in the drawing, in that order.
[[nodiscard]] std::vector<Entity> entitiesOf(const Drawing& drawing, std::span<const EntityId> ids);

// REQ-016-22: an entity made by a command, with a fresh id, on the current
// layer and with the color of the layer.
[[nodiscard]] Entity newEntity(Context& context, EntityShape shape);

// REQ-016-06: the message of a refused construction.
[[nodiscard]] MessageId messageFor(ConstructionError error) noexcept;

} // namespace fem::geom::detail
