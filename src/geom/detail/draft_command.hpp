#pragma once

// Feature 016 (design §5.5): one state machine per drafting command, behind
// a small interface. The CommandSession keeps what is common to all of them:
// the running command, Enter to repeat, the last point for '@', and folding
// what a command changed into one undo step.

#include <fem/geom/commands.hpp>
#include <fem/geom/construction.hpp>

#include <cstdint>
#include <memory>
#include <optional>
#include <span>
#include <string_view>
#include <vector>

namespace fem::geom::detail {

// What a running command can do to the session.
class Context
{
public:
    virtual ~Context() = default;

    [[nodiscard]] virtual Drawing& drawing() = 0;
    // Applies `edit` to the drawing as part of the running command.
    virtual void apply(const DrawingEdit& edit) = 0;
    virtual void message(MessageId id, int count = 0) = 0;
    // The values the edit commands remember between runs (design 017 §4.3).
    [[nodiscard]] virtual EditDefaults& defaults() = 0;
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
