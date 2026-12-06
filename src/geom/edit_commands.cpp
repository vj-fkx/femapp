// The commands of feature 005 (REQ-005-15 to 17, 27 to 30), one state
// machine each (design 016 §5.5): POINT, LINE, PLINE, MOVE, COPY and ERASE.

#include "detail/draft_command.hpp"

#include <cstdint>
#include <utility>
#include <vector>

namespace fem::geom::detail {

namespace {

// REQ-005-15
class PointCommand final : public DraftCommand
{
public:
    [[nodiscard]] Prompt prompt() const override { return {.id = PromptId::Point, .options = {}}; }
    [[nodiscard]] InputKind inputKind() const override { return InputKind::Point; }
    [[nodiscard]] bool wantsPoint() const override { return true; }

    Outcome feedPoint(const Vec3& point, Context& context) override
    {
        const Entity entity{.id = context.drawing().nextId(),
                            .shape = PointEntity{.position = point}};
        context.apply({.removed = {}, .added = {entity}});
        ++m_count;
        return Outcome::Continue;
    }

    void finish(Context& context) override
    {
        if (m_count > 0) {
            context.message(MessageId::PointsCreated, m_count);
        }
    }

private:
    int m_count = 0;
};

// What LINE and PLINE share: the first point, then the next ones, with Undo
// and Close (REQ-005-16, 17).
class PointsCommand : public DraftCommand
{
public:
    [[nodiscard]] Prompt prompt() const override
    {
        if (m_points.empty()) {
            return {.id = PromptId::FirstPoint, .options = {}};
        }
        Prompt next{.id = PromptId::NextPoint, .options = {OptionId::Undo}};
        if (canClose()) {
            next.options.push_back(OptionId::Close);
        }
        return next;
    }

    [[nodiscard]] InputKind inputKind() const override
    {
        return m_points.empty() ? InputKind::Point : InputKind::PointFromPrevious;
    }

    [[nodiscard]] bool wantsPoint() const override { return true; }

    [[nodiscard]] std::optional<Vec3> referencePoint() const override
    {
        if (m_points.empty()) {
            return std::nullopt;
        }
        return m_points.back();
    }

    // "U" and "C" are taken at the next point even when the prompt does
    // not show Close yet: the command then says why it cannot close.
    [[nodiscard]] std::optional<OptionId> optionFor(std::string_view keyword) const override
    {
        if (m_points.empty()) {
            return std::nullopt;
        }
        if (keyword == "U") {
            return OptionId::Undo;
        }
        if (keyword == "C") {
            return OptionId::Close;
        }
        return std::nullopt;
    }

protected:
    [[nodiscard]] virtual bool canClose() const = 0;
    // Takes the last point back.
    void dropLast()
    {
        if (m_points.size() > 1) {
            m_points.pop_back();
        } else {
            m_points.clear();
        }
    }

    std::vector<Vec3> m_points; // the vertices so far
};

// REQ-005-16: one line per segment.
class LineCommand final : public PointsCommand
{
public:
    Outcome feedPoint(const Vec3& point, Context& context) override
    {
        if (!m_points.empty()) {
            const Entity line{.id = context.drawing().nextId(),
                              .shape = LineEntity{.start = m_points.back(), .end = point}};
            context.apply({.removed = {}, .added = {line}});
            m_lines.push_back(line);
        }
        m_points.push_back(point);
        return Outcome::Continue;
    }

    Outcome option(OptionId option, Context& context) override
    {
        if (option == OptionId::Undo) {
            if (!m_lines.empty()) {
                context.apply({.removed = {m_lines.back()}, .added = {}});
                m_lines.pop_back();
            }
            dropLast();
            return Outcome::Continue;
        }
        if (m_lines.size() < 2) {
            context.message(MessageId::NeedTwoSegments);
            return Outcome::Continue;
        }
        const Entity closing{.id = context.drawing().nextId(),
                             .shape =
                                 LineEntity{.start = m_points.back(), .end = m_points.front()}};
        context.apply({.removed = {}, .added = {closing}});
        m_lines.push_back(closing);
        return Outcome::Finished;
    }

    void finish(Context& context) override
    {
        if (!m_lines.empty()) {
            context.message(MessageId::LinesCreated, static_cast<int>(m_lines.size()));
        }
    }

private:
    [[nodiscard]] bool canClose() const override { return m_lines.size() >= 2; }

    std::vector<Entity> m_lines; // made by this command, for U
};

// REQ-005-17: one polyline, made when the command ends.
class PlineCommand final : public PointsCommand
{
public:
    Outcome feedPoint(const Vec3& point, Context& /*context*/) override
    {
        m_points.push_back(point);
        return Outcome::Continue;
    }

    Outcome option(OptionId option, Context& context) override
    {
        if (option == OptionId::Undo) {
            dropLast();
            return Outcome::Continue;
        }
        if (m_points.size() < 3) {
            context.message(MessageId::NeedTwoSegments);
            return Outcome::Continue;
        }
        const Entity polyline{.id = context.drawing().nextId(),
                              .shape = PolylineEntity{.vertices = m_points, .closed = true}};
        context.apply({.removed = {}, .added = {polyline}});
        m_points.clear();
        context.message(MessageId::PolylineCreated, 1);
        return Outcome::Finished;
    }

    void finish(Context& context) override
    {
        if (m_points.size() >= 2) {
            const Entity polyline{.id = context.drawing().nextId(),
                                  .shape = PolylineEntity{.vertices = m_points, .closed = false}};
            context.apply({.removed = {}, .added = {polyline}});
            context.message(MessageId::PolylineCreated, 1);
        }
    }

    [[nodiscard]] Preview preview(const std::optional<Vec3>& cursor,
                                  const Drawing& drawing) const override
    {
        Preview result = DraftCommand::preview(cursor, drawing);
        if (m_points.size() >= 2) {
            result.ghosts.push_back(
                {.id = EntityId{}, .shape = PolylineEntity{.vertices = m_points, .closed = false}});
        }
        return result;
    }

private:
    [[nodiscard]] bool canClose() const override { return m_points.size() >= 3; }
};

// MOVE, COPY and ERASE (REQ-005-27 to 30): the objects, then for MOVE and
// COPY the base point and the second points.
class SelectionCommand final : public DraftCommand
{
public:
    explicit SelectionCommand(CommandName name)
        : m_name(name)
    {}

    Outcome start(std::span<const EntityId> preselected, Context& context) override
    {
        if (preselected.empty()) {
            return Outcome::Continue;
        }
        m_selection.assign(preselected.begin(), preselected.end());
        return confirm(context);
    }

    [[nodiscard]] Prompt prompt() const override
    {
        switch (m_step) {
        case Step::Select:
            return {.id = PromptId::SelectObjects, .options = {}};
        case Step::Base:
            return {.id = PromptId::BasePoint, .options = {}};
        case Step::Second:
            break;
        }
        return {.id = m_name == CommandName::Copy ? PromptId::SecondPointOrEnter
                                                  : PromptId::SecondPoint,
                .options = {}};
    }

    [[nodiscard]] InputKind inputKind() const override
    {
        switch (m_step) {
        case Step::Select:
            return InputKind::Text;
        case Step::Base:
            return InputKind::Point;
        case Step::Second:
            break;
        }
        return InputKind::PointFromPrevious;
    }

    [[nodiscard]] bool wantsPoint() const override { return m_step != Step::Select; }
    [[nodiscard]] bool wantsSelection() const override { return m_step == Step::Select; }

    [[nodiscard]] std::optional<Vec3> referencePoint() const override
    {
        return m_step == Step::Second ? m_base : std::nullopt;
    }

    void feedSelection(std::span<const EntityId> ids) override
    {
        m_selection.assign(ids.begin(), ids.end());
    }

    Outcome enter(Context& context) override
    {
        if (m_step == Step::Select) {
            return confirm(context);
        }
        return Outcome::Finished;
    }

    Outcome feedPoint(const Vec3& point, Context& context) override
    {
        if (m_step == Step::Base) {
            m_base = point;
            m_step = Step::Second;
            return Outcome::Continue;
        }
        const Vec3 delta = point - m_base.value_or(point);
        const std::vector<Entity> entities = selected(context.drawing());
        DrawingEdit edit;
        for (const Entity& entity : entities) {
            if (m_name == CommandName::Move) {
                edit.removed.push_back(entity);
                edit.added.push_back(translated(entity, delta, entity.id));
            } else {
                edit.added.push_back(translated(entity, delta, context.drawing().nextId()));
            }
        }
        context.apply(edit);
        m_count += static_cast<int>(entities.size());
        if (m_name == CommandName::Move) {
            context.message(MessageId::EntitiesMoved, m_count);
            return Outcome::Finished;
        }
        return Outcome::Continue;
    }

    void finish(Context& context) override
    {
        if (m_name == CommandName::Copy && m_count > 0) {
            context.message(MessageId::EntitiesCopied, m_count);
        }
    }

    [[nodiscard]] Preview preview(const std::optional<Vec3>& cursor,
                                  const Drawing& drawing) const override
    {
        Preview result = DraftCommand::preview(cursor, drawing);
        if (m_step == Step::Second && cursor && m_base) {
            const Vec3 delta = *cursor - *m_base;
            for (const Entity& entity : selected(drawing)) {
                result.ghosts.push_back(translated(entity, delta, entity.id));
            }
        }
        return result;
    }

private:
    enum class Step : std::uint8_t { Select, Base, Second };

    Outcome confirm(Context& context)
    {
        if (m_selection.empty()) {
            context.message(MessageId::NothingSelected);
            return Outcome::Finished;
        }
        if (m_name == CommandName::Erase) {
            const std::vector<Entity> entities = selected(context.drawing());
            context.apply({.removed = entities, .added = {}});
            context.message(MessageId::EntitiesErased, static_cast<int>(entities.size()));
            return Outcome::Finished;
        }
        m_step = Step::Base;
        return Outcome::Continue;
    }

    [[nodiscard]] std::vector<Entity> selected(const Drawing& drawing) const
    {
        std::vector<Entity> entities;
        entities.reserve(m_selection.size());
        for (const EntityId id : m_selection) {
            if (const Entity* entity = drawing.find(id)) {
                entities.push_back(*entity);
            }
        }
        return entities;
    }

    CommandName m_name;
    Step m_step = Step::Select;
    std::vector<EntityId> m_selection;
    std::optional<Vec3> m_base;
    int m_count = 0; // entities moved or copied
};

} // namespace

std::unique_ptr<DraftCommand> makeCommand(CommandName name)
{
    switch (name) {
    case CommandName::Point:
        return std::make_unique<PointCommand>();
    case CommandName::Line:
        return std::make_unique<LineCommand>();
    case CommandName::Pline:
        return std::make_unique<PlineCommand>();
    case CommandName::Move:
    case CommandName::Copy:
    case CommandName::Erase:
        return std::make_unique<SelectionCommand>(name);
    case CommandName::Circle:
    case CommandName::Arc:
    case CommandName::Ellipse:
    case CommandName::Rectang:
    case CommandName::Polygon:
    case CommandName::Spline:
        return makeDrawCommand(name);
    case CommandName::Undo:
    case CommandName::Redo:
        break;
    }
    return nullptr;
}

} // namespace fem::geom::detail
