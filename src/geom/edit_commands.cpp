// The commands of feature 005 (REQ-005-15 to 17, 27 to 30), one state
// machine each (design 016 §5.5): POINT, LINE, MOVE, COPY and ERASE; PLINE
// is in pline_command.cpp.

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
        const Entity entity = newEntity(context, PointEntity{.position = point});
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
            const Entity line =
                newEntity(context, LineEntity{.start = m_points.back(), .end = point});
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
        const Entity closing =
            newEntity(context, LineEntity{.start = m_points.back(), .end = m_points.front()});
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

// MOVE, COPY and ERASE (REQ-005-27 to 30; REQ-016-25, 29): the objects,
// then for MOVE and COPY the base point and the second points. Any shape;
// a moved entity keeps its layer and color, and a copy takes both.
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
                // REQ-018-23: the copies are told, for the dimensions.
                edit.added.push_back(translated(entity, delta, context.drawing().nextId()));
                edit.copies.emplace_back(entity.id, edit.added.back().id);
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
        // REQ-016-25: the entities on locked or hidden layers stay as they
        // are.
        if (!keepEditable(m_selection, context)) {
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
        return entitiesOf(drawing, m_selection);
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
        return makePlineCommand();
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
    case CommandName::Rotate:
    case CommandName::Mirror:
    case CommandName::Scale:
    case CommandName::ArrayRect:
    case CommandName::ArrayPolar:
    case CommandName::Explode:
    case CommandName::Join:
        return makeModifyCommand(name);
    case CommandName::Offset:
        return makeOffsetCommand();
    case CommandName::Trim:
    case CommandName::Extend:
        return makeTrimCommand(name);
    case CommandName::Fillet:
    case CommandName::Chamfer:
        return makeCornerCommand(name);
    case CommandName::Dist:
    case CommandName::MeasureGeom:
    case CommandName::Area:
        return makeMeasureCommand(name);
    case CommandName::DimLinear:
    case CommandName::DimAligned:
    case CommandName::DimAngular:
    case CommandName::DimRadius:
    case CommandName::DimDiameter:
    case CommandName::DimReassociate:
    case CommandName::DimDisassociate:
        return makeDimensionCommand(name);
    case CommandName::Ucs:
    case CommandName::Plan:
        return makeUcsCommand(name);
    case CommandName::Region:
    case CommandName::Union:
    case CommandName::Subtract:
    case CommandName::Intersect:
    case CommandName::MassProp:
        return makeRegionCommand(name);
    case CommandName::Box:
    case CommandName::Wedge:
    case CommandName::Cylinder:
    case CommandName::Cone:
    case CommandName::Sphere:
    case CommandName::Torus:
    case CommandName::Extrude:
    case CommandName::Revolve:
    case CommandName::Slice:
    case CommandName::FilletEdge:
    case CommandName::ChamferEdge:
    case CommandName::Isolines:
        return makeSolidCommand(name);
    case CommandName::MeshRegion:
        return makeMeshRegionCommand();
    case CommandName::MeshSolid:
        return makeMeshSolidCommand();
    case CommandName::MeshSweep:
        return makeMeshSweepCommand();
    case CommandName::EdgeSurf:
    case CommandName::PlaneSurf:
    case CommandName::ExtractFaces:
        return makeSurfaceCommand(name);
    case CommandName::MeshSurface:
        return makeMeshSurfaceCommand();
    case CommandName::MeshOrder:
        return makeMeshOrderCommand();
    case CommandName::Undo:
    case CommandName::Redo:
    case CommandName::Layer:
    case CommandName::DimStyle:
        break;
    }
    return nullptr;
}

} // namespace fem::geom::detail
