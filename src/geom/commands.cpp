#include "detail/draft_command.hpp"

#include <fem/geom/associate.hpp>
#include <fem/geom/commands.hpp>

#include <algorithm>
#include <utility>
#include <variant>

namespace fem::geom {

// --- The defaults of a command --------------------------------------------------

namespace detail {

Outcome DraftCommand::start(std::span<const EntityId> /*preselected*/, Context& /*context*/)
{
    return Outcome::Continue;
}

std::optional<OptionId> DraftCommand::optionFor(std::string_view /*keyword*/) const
{
    return std::nullopt;
}

Outcome DraftCommand::option(OptionId /*option*/, Context& /*context*/)
{
    return Outcome::Continue;
}

void DraftCommand::feedSelection(std::span<const EntityId> /*ids*/)
{}

Outcome DraftCommand::feedText(std::string_view /*text*/, Context& context)
{
    context.message(MessageId::InvalidInput);
    return Outcome::Continue;
}

bool skipDimensions(std::vector<EntityId>& selection, Context& context)
{
    const Drawing& drawing = context.drawing();
    const auto skipped = std::erase_if(selection, [&](EntityId id) {
        const Entity* entity = drawing.find(id);
        return entity != nullptr && isDimension(*entity);
    });
    if (skipped > 0) {
        context.message(MessageId::DimensionsSkipped, static_cast<int>(skipped));
    }
    return skipped > 0;
}

bool skipSolids(std::vector<EntityId>& selection, Context& context)
{
    const Drawing& drawing = context.drawing();
    const auto solids = std::erase_if(selection, [&](EntityId id) {
        const Entity* entity = drawing.find(id);
        return entity != nullptr && isSolid(*entity);
    });
    if (solids > 0) {
        context.message(MessageId::SolidsSkipped, static_cast<int>(solids));
    }
    return solids > 0;
}

bool skipSurfaces(std::vector<EntityId>& selection, Context& context)
{
    const Drawing& drawing = context.drawing();
    const auto surfaces = std::erase_if(selection, [&](EntityId id) {
        const Entity* entity = drawing.find(id);
        return entity != nullptr && isSurface(*entity);
    });
    if (surfaces > 0) {
        context.message(MessageId::SurfacesSkipped, static_cast<int>(surfaces));
    }
    return surfaces > 0;
}

bool skipAnnotationsAndRegions(std::vector<EntityId>& selection, Context& context)
{
    const Drawing& drawing = context.drawing();
    const bool dimensions = skipDimensions(selection, context);
    const auto regions = std::erase_if(selection, [&](EntityId id) {
        const Entity* entity = drawing.find(id);
        return entity != nullptr && isRegion(*entity);
    });
    if (regions > 0) {
        context.message(MessageId::RegionsSkipped, static_cast<int>(regions));
    }
    const bool solids = skipSolids(selection, context);
    const bool surfaces = skipSurfaces(selection, context);
    return dimensions || regions > 0 || solids || surfaces;
}

MessageId skippedMessage(const Entity& entity) noexcept
{
    if (isSolid(entity)) {
        return MessageId::SolidsSkipped;
    }
    if (isSurface(entity)) {
        return MessageId::SurfacesSkipped;
    }
    return isRegion(entity) ? MessageId::RegionsSkipped : MessageId::DimensionsSkipped;
}

Entity newEntity(Context& context, EntityShape shape)
{
    Drawing& drawing = context.drawing();
    return {.id = drawing.nextId(),
            .shape = std::move(shape),
            .layer = drawing.currentLayer(),
            .color = std::nullopt};
}

bool keepEditable(std::vector<EntityId>& selection, Context& context)
{
    const Drawing& drawing = context.drawing();
    const auto skipped = std::erase_if(selection, [&](EntityId id) {
        const Entity* entity = drawing.find(id);
        return entity == nullptr || !drawing.editable(*entity);
    });
    if (skipped > 0) {
        context.message(MessageId::LockedSkipped, static_cast<int>(skipped));
    }
    if (selection.empty()) {
        context.message(MessageId::NothingSelected);
        return false;
    }
    return true;
}

std::vector<Entity> entitiesOf(const Drawing& drawing, std::span<const EntityId> ids)
{
    std::vector<Entity> entities;
    entities.reserve(ids.size());
    for (const EntityId id : ids) {
        if (const Entity* entity = drawing.find(id)) {
            entities.push_back(*entity);
        }
    }
    return entities;
}

Outcome DraftCommand::feedNumber(double /*value*/, Context& context)
{
    context.message(MessageId::InvalidInput);
    return Outcome::Continue;
}

Outcome DraftCommand::feedPick(EntityId /*entity*/, const Ray& /*ray*/, Context& context)
{
    context.message(MessageId::InvalidInput);
    return Outcome::Continue;
}

Outcome DraftCommand::feedRay(const Ray& /*ray*/, Context& context)
{
    context.message(MessageId::InvalidInput);
    return Outcome::Continue;
}

Outcome DraftCommand::enter(Context& /*context*/)
{
    return Outcome::Finished;
}

Preview DraftCommand::preview(const std::optional<Vec3>& cursor, const Drawing& /*drawing*/) const
{
    Preview result;
    const auto reference = referencePoint();
    if (cursor && reference) {
        result.rubberBand = std::make_pair(*reference, *cursor);
    }
    return result;
}

} // namespace detail

// --- The session ----------------------------------------------------------------

// The context a running command sees: everything it applies is folded into
// the edit of the command.
class CommandSession::SessionContext final : public detail::Context
{
public:
    explicit SessionContext(CommandSession& session)
        : m_session(session)
    {}

    Drawing& drawing() override { return m_session.m_drawing; }

    DrawingEdit apply(const DrawingEdit& edit) override
    {
        Drawing& drawing = m_session.m_drawing;
        drawing.apply(edit);
        m_session.m_edit.append(edit);
        ++m_session.m_applies;
        // REQ-018-20 to 23: the dimensions follow, in the same undo step.
        const Followed followed = followDimensions(drawing, edit);
        if (followed.edit.empty()) {
            return edit;
        }
        drawing.apply(followed.edit);
        m_session.m_edit.append(followed.edit);
        ++m_session.m_applies;
        if (followed.disassociated > 0) {
            message(MessageId::Disassociated, static_cast<int>(followed.disassociated));
        }
        DrawingEdit all = edit;
        all.append(followed.edit);
        return all;
    }

    void message(MessageId id, int count) override
    {
        m_session.m_messages.push_back({.id = id, .count = count});
    }

    void report(MessageId id, std::vector<double> values) override
    {
        m_session.m_messages.push_back({.id = id, .count = 0, .values = std::move(values)});
    }

    void list(MessageId id, std::vector<std::string> names) override
    {
        m_session.m_messages.push_back(
            {.id = id, .count = 0, .values = {}, .names = std::move(names)});
    }

    [[nodiscard]] std::optional<Anchor> pointAnchor() const override
    {
        return m_session.m_pointAnchor;
    }

    [[nodiscard]] WorkPlane workPlane() const override { return m_session.workPlane(); }

    [[nodiscard]] const ViewOrientation& view() const override { return m_session.m_view; }

    EditDefaults& defaults() override { return m_session.m_defaults; }

    std::vector<Ucs>& ucsHistory() override { return m_session.m_ucsHistory; }

    [[nodiscard]] bool keepEntity(EntityId id) const override
    {
        return m_session.m_keepEntity && m_session.m_keepEntity(id);
    }

    void requestPlan(const Ucs& ucs) override
    {
        m_session.m_applicationRequest = CommandName::Plan;
        m_session.m_planRequest = ucs;
    }

    void endStep() override { m_session.endStep(); }

private:
    CommandSession& m_session;
};

CommandSession::CommandSession(Drawing& drawing)
    : m_drawing(drawing)
{}

CommandSession::~CommandSession() = default;

bool CommandSession::isActive() const noexcept
{
    return m_running != nullptr;
}

std::optional<CommandName> CommandSession::activeCommand() const noexcept
{
    return m_command;
}

Prompt CommandSession::prompt() const
{
    return m_running ? m_running->prompt() : Prompt{.id = PromptId::Command, .options = {}};
}

InputKind CommandSession::inputKind() const
{
    return m_running ? m_running->inputKind() : InputKind::Text;
}

bool CommandSession::wantsPoint() const
{
    return m_running && m_running->wantsPoint();
}

bool CommandSession::wantsSelection() const
{
    return m_running && m_running->wantsSelection();
}

std::optional<Vec3> CommandSession::referencePoint() const
{
    return m_running ? m_running->referencePoint() : std::nullopt;
}

void CommandSession::start(CommandName name, std::span<const EntityId> preselected)
{
    if (isActive()) {
        cancel();
    }
    if (name == CommandName::Undo || name == CommandName::Redo || name == CommandName::Layer ||
        name == CommandName::DimStyle) {
        m_applicationRequest = name;
        return;
    }
    m_command = name;
    m_lastCommand = name;
    m_edit = {};
    m_running = detail::makeCommand(name);

    // REQ-005-27: a selection made before the command, each entity once.
    std::vector<EntityId> selection;
    for (const EntityId id : preselected) {
        if (m_drawing.find(id) != nullptr && std::ranges::find(selection, id) == selection.end()) {
            selection.push_back(id);
        }
    }
    SessionContext context(*this);
    settle(m_running->start(selection, context) == detail::Outcome::Finished);
}

void CommandSession::feedText(std::string_view text, const Vec3& cursorDirection)
{
    // REQ-018-07: the text of a dimension, as typed.
    if (m_running && m_running->wantsText()) {
        SessionContext context(*this);
        settle(m_running->feedText(text, context) == detail::Outcome::Finished);
        return;
    }
    const auto input = parseInput(text);
    if (!input) {
        m_messages.push_back({.id = MessageId::InvalidInput, .count = 0});
        return;
    }
    if (std::holds_alternative<Empty>(*input)) {
        enter();
        return;
    }
    if (const auto* keyword = std::get_if<Keyword>(&*input)) {
        // Options of the prompt come first: "U" is Undo inside LINE.
        if (m_running) {
            if (const auto option = m_running->optionFor(keyword->text)) {
                SessionContext context(*this);
                settle(m_running->option(*option, context) == detail::Outcome::Finished);
                return;
            }
        }
        if (const auto command = findCommand(keyword->text)) {
            start(*command);
            return;
        }
        m_messages.push_back(
            {.id = isActive() ? MessageId::InvalidInput : MessageId::UnknownCommand, .count = 0});
        return;
    }
    // A number at a number or angle prompt is the value, not a distance
    // along the cursor (design 016 §5.5).
    if (const auto* number = std::get_if<Distance>(&*input)) {
        const InputKind kind = inputKind();
        if (m_running && (kind == InputKind::Number || kind == InputKind::Angle)) {
            SessionContext context(*this);
            settle(m_running->feedNumber(number->value, context) == detail::Outcome::Finished);
            return;
        }
    }
    if (!wantsPoint()) {
        m_messages.push_back({.id = MessageId::InvalidInput, .count = 0});
        return;
    }
    // @ refers to the previous point of the command, else to the last point
    // given, as in AutoCAD.
    const std::optional<Vec3> previous = referencePoint();
    const std::optional<Vec3> reference = previous ? previous : m_lastPoint;
    const std::optional<Vec3> from =
        std::holds_alternative<Distance>(*input) ? previous : reference;
    const auto point = resolvePoint(*input, from, cursorDirection, m_drawing.currentUcs());
    if (!point) {
        m_messages.push_back({.id = MessageId::NoPreviousPoint, .count = 0});
        return;
    }
    feedPoint(*point);
}

void CommandSession::feedPoint(const Vec3& point, const std::optional<Anchor>& anchor)
{
    if (!wantsPoint()) {
        return;
    }
    m_lastPoint = point;
    m_pointAnchor = anchor;
    SessionContext context(*this);
    const bool finished = m_running->feedPoint(point, context) == detail::Outcome::Finished;
    m_pointAnchor.reset();
    settle(finished);
}

void CommandSession::setViewOrientation(const ViewOrientation& view) noexcept
{
    m_view = view;
}

WorkPlane CommandSession::workPlane() const
{
    return workPlaneOf(m_drawing.currentUcs(), m_view, m_drawing.tolerance());
}

void CommandSession::feedPick(EntityId entity, const Ray& ray)
{
    if (inputKind() != InputKind::Pick || m_drawing.find(entity) == nullptr) {
        m_messages.push_back({.id = MessageId::InvalidInput, .count = 0});
        return;
    }
    SessionContext context(*this);
    settle(m_running->feedPick(entity, ray, context) == detail::Outcome::Finished);
}

void CommandSession::feedRay(const Ray& ray)
{
    if (inputKind() != InputKind::Ray) {
        m_messages.push_back({.id = MessageId::InvalidInput, .count = 0});
        return;
    }
    SessionContext context(*this);
    settle(m_running->feedRay(ray, context) == detail::Outcome::Finished);
}

void CommandSession::feedSelection(std::span<const EntityId> ids)
{
    if (!wantsSelection()) {
        return;
    }
    std::vector<EntityId> selection;
    for (const EntityId id : ids) {
        if (m_drawing.find(id) != nullptr && std::ranges::find(selection, id) == selection.end()) {
            selection.push_back(id);
        }
    }
    m_running->feedSelection(selection);
}

void CommandSession::startGrip(std::span<const EntityId> selection, const Vec3& grip)
{
    if (isActive()) {
        cancel();
    }
    auto command = detail::makeGripCommand(m_drawing, selection, grip);
    if (command == nullptr) {
        return;
    }
    m_edit = {};
    m_running = std::move(command);
    m_grip = true;
}

bool CommandSession::gripActive() const noexcept
{
    return m_grip && m_running != nullptr;
}

void CommandSession::enter()
{
    if (!isActive()) {
        // REQ-005-06: Enter on an empty line repeats the last command.
        if (m_lastCommand) {
            start(*m_lastCommand);
        }
        return;
    }
    SessionContext context(*this);
    settle(m_running->enter(context) == detail::Outcome::Finished);
}

void CommandSession::cancel()
{
    // REQ-005-07: what the command already did stays.
    if (isActive()) {
        finish();
    }
}

void CommandSession::settle(bool finished)
{
    if (finished && isActive()) {
        finish();
    }
}

void CommandSession::endStep()
{
    // REQ-011-12: the command is one revision step (REQ-021-20: or each
    // step of it).
    m_drawing.foldApplies(m_applies, m_edit.empty());
    m_applies = 0;
    if (!m_edit.empty()) {
        m_finished.push_back(std::move(m_edit));
    }
    m_edit = {};
}

void CommandSession::finish()
{
    SessionContext context(*this);
    m_running->finish(context);
    endStep();
    m_running.reset();
    m_command.reset();
    m_grip = false;
}

Preview CommandSession::preview(const std::optional<Vec3>& cursor) const
{
    return m_running ? m_running->preview(cursor, m_drawing) : Preview{};
}

std::span<const EdgeShape> CommandSession::pickedEdges() const
{
    return m_running ? m_running->pickedEdges() : std::span<const EdgeShape>{};
}

const EditDefaults& CommandSession::editDefaults() const noexcept
{
    return m_defaults;
}

std::vector<Message> CommandSession::takeMessages()
{
    return std::exchange(m_messages, {});
}

std::vector<DrawingEdit> CommandSession::takeFinishedEdits()
{
    return std::exchange(m_finished, {});
}

std::optional<CommandName> CommandSession::takeApplicationRequest()
{
    return std::exchange(m_applicationRequest, std::nullopt);
}

void CommandSession::setKeepEntity(std::function<bool(EntityId)> keep)
{
    m_keepEntity = std::move(keep);
}

std::optional<Ucs> CommandSession::takePlanRequest()
{
    return std::exchange(m_planRequest, std::nullopt);
}

} // namespace fem::geom
