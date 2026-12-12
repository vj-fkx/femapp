// Feature 017 (design §4.3, §5.4; REQ-017-01, 14 to 18): the TRIM and
// EXTEND commands.

#include "detail/draft_command.hpp"

#include <fem/geom/curve.hpp>
#include <fem/geom/modify.hpp>

#include <cstdint>
#include <memory>
#include <optional>
#include <span>
#include <string_view>
#include <unordered_set>
#include <vector>

namespace fem::geom::detail {

namespace {

MessageId messageOf(TrimError error)
{
    switch (error) {
    case TrimError::NoCut:
        return MessageId::NoCut;
    case TrimError::OneCutOnClosed:
        return MessageId::OneCutOnClosed;
    case TrimError::NotExtendable:
        return MessageId::NotExtendable;
    case TrimError::NoBoundary:
        break;
    }
    return MessageId::NoBoundary;
}

// REQ-017-14, 15: Select objects (the edges; Enter with none: every visible
// entity, those of locked layers too), then TrimObject or ExtendObject (a
// pick), again until Enter, with Fence (FenceFirst, FenceSecond: two rays)
// and Undo (the last pick or fence). A refusal says why and asks again
// (REQ-017-18). Only editable entities are trimmed or extended
// (REQ-017-01). A trimmed entity keeps its id in the first part that
// stays, and the second part is a new piece of it (REQ-017-29); an
// extended one keeps its id.
class TrimCommand final : public DraftCommand
{
public:
    explicit TrimCommand(CommandName name)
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
        case Step::Edges:
            return {.id = PromptId::SelectObjects, .options = {}};
        case Step::FenceFirst:
            return {.id = PromptId::FenceFirst, .options = {}};
        case Step::FenceSecond:
            return {.id = PromptId::FenceSecond, .options = {}};
        case Step::Object:
            break;
        }
        return {.id = trims() ? PromptId::TrimObject : PromptId::ExtendObject,
                .options = {OptionId::Fence, OptionId::Undo}};
    }

    [[nodiscard]] InputKind inputKind() const override
    {
        switch (m_step) {
        case Step::Edges:
            return InputKind::Text;
        case Step::Object:
            return InputKind::Pick;
        case Step::FenceFirst:
        case Step::FenceSecond:
            break;
        }
        return InputKind::Ray;
    }

    [[nodiscard]] bool wantsPoint() const override { return false; }
    [[nodiscard]] bool wantsSelection() const override { return m_step == Step::Edges; }

    void feedSelection(std::span<const EntityId> ids) override
    {
        m_selection.assign(ids.begin(), ids.end());
    }

    [[nodiscard]] std::optional<OptionId> optionFor(std::string_view keyword) const override
    {
        if (m_step != Step::Object) {
            return std::nullopt;
        }
        if (keyword == "F" || keyword == "FENCE") {
            return OptionId::Fence;
        }
        if (keyword == "U" || keyword == "UNDO") {
            return OptionId::Undo;
        }
        return std::nullopt;
    }

    Outcome option(OptionId option, Context& context) override
    {
        if (option == OptionId::Fence) {
            m_step = Step::FenceFirst;
        } else if (option == OptionId::Undo) {
            undo(context);
        }
        return Outcome::Continue;
    }

    Outcome enter(Context& context) override
    {
        switch (m_step) {
        case Step::Edges:
            return confirm(context);
        case Step::FenceFirst:
        case Step::FenceSecond:
            m_step = Step::Object;
            return Outcome::Continue;
        case Step::Object:
            break;
        }
        return Outcome::Finished;
    }

    Outcome feedPoint(const Vec3& /*point*/, Context& /*context*/) override
    {
        return Outcome::Continue;
    }

    Outcome feedPick(EntityId entity, const Ray& ray, Context& context) override
    {
        Drawing& drawing = context.drawing();
        const Entity* picked = drawing.find(entity);
        if (picked == nullptr || !drawing.editable(*picked)) {
            context.message(MessageId::LockedSkipped, 1);
            return Outcome::Continue;
        }
        if (isAnnotationOrRegion(*picked)) {
            // REQ-018-16, REQ-019-26: a dimension or a region is left out.
            context.message(skippedMessage(*picked), 1);
            return Outcome::Continue;
        }
        const std::unique_ptr<Curve> curve = curveOf(*picked);
        if (curve == nullptr) {
            context.message(trims() ? MessageId::NoCut : MessageId::NotExtendable);
            return Outcome::Continue;
        }
        const double t = pickParameter(*curve, ray, drawing.tolerance());
        DrawingEdit edit;
        if (const auto error = change(*picked, t, drawing, edit)) {
            context.message(messageOf(*error));
            return Outcome::Continue;
        }
        commit(edit, 1, context);
        return Outcome::Continue;
    }

    Outcome feedRay(const Ray& ray, Context& context) override
    {
        if (m_step == Step::FenceFirst) {
            m_fenceStart = ray;
            m_step = Step::FenceSecond;
            return Outcome::Continue;
        }
        m_step = Step::Object;
        // Each entity the fence crosses, as if clicked there; the whole
        // fence is one step for Undo.
        Drawing& drawing = context.drawing();
        DrawingEdit edit;
        int changed = 0;
        std::optional<TrimError> firstError;
        for (const auto& [id, t] : fenceCrossings(drawing, m_fenceStart, ray)) {
            const Entity* entity = drawing.find(id);
            if (entity == nullptr) {
                continue;
            }
            if (const auto error = change(*entity, t, drawing, edit)) {
                firstError = firstError ? firstError : error;
            } else {
                ++changed;
            }
        }
        if (changed == 0) {
            context.message(firstError ? messageOf(*firstError) : MessageId::NothingSelected);
            return Outcome::Continue;
        }
        commit(edit, changed, context);
        return Outcome::Continue;
    }

    void finish(Context& context) override
    {
        if (m_count > 0) {
            context.message(trims() ? MessageId::EntitiesTrimmed : MessageId::EntitiesExtended,
                            m_count);
        }
    }

private:
    enum class Step : std::uint8_t { Edges, Object, FenceFirst, FenceSecond };

    // One pick or one fence, for Undo.
    struct Done
    {
        DrawingEdit edit;
        int count = 0;
    };

    [[nodiscard]] bool trims() const { return m_name == CommandName::Trim; }

    Outcome confirm(Context& context)
    {
        const Drawing& drawing = context.drawing();
        std::vector<Entity> edges;
        if (m_selection.empty()) {
            // Every visible entity, those of locked layers too (REQ-017-01).
            for (const Entity& entity : drawing.entities()) {
                if (drawing.visible(entity)) {
                    edges.push_back(entity);
                }
            }
        } else {
            // REQ-018-16, REQ-019-26: never a dimension nor a region as an
            // edge.
            skipAnnotationsAndRegions(m_selection, context);
            edges = entitiesOf(drawing, m_selection);
        }
        m_edges = std::make_unique<EdgeSet>(edges);
        for (const Entity& edge : edges) {
            m_edgeIds.insert(static_cast<std::uint64_t>(edge.id));
        }
        m_step = Step::Object;
        return Outcome::Continue;
    }

    // Trims or extends `entity` at `t` into `edit` (applied later, with the
    // others of a fence); the error when it cannot.
    std::optional<TrimError> change(const Entity& entity, double t, Drawing& drawing,
                                    DrawingEdit& edit) const
    {
        const double tol = drawing.tolerance();
        std::vector<EntityShape> shapes;
        if (trims()) {
            const auto result = trimAt(entity, t, *m_edges, tol);
            if (!result) {
                return result.error();
            }
            shapes = result->kept;
        } else {
            const auto result = extendAt(entity, t, *m_edges, tol);
            if (!result) {
                return result.error();
            }
            shapes.push_back(*result);
        }
        edit.removed.push_back(entity);
        for (std::size_t i = 0; i < shapes.size(); ++i) {
            const EntityId id = i == 0 ? entity.id : drawing.nextId();
            edit.added.push_back(
                {.id = id, .shape = shapes[i], .layer = entity.layer, .color = entity.color});
            if (i > 0) {
                edit.derived.push_back(
                    {.kind = Derivation::Kind::Piece, .entity = id, .from = {entity.id}});
            }
        }
        return std::nullopt;
    }

    void commit(const DrawingEdit& edit, int count, Context& context)
    {
        const DrawingEdit applied = context.apply(edit);
        updateEdges(edit);
        m_done.push_back({.edit = applied, .count = count});
        m_count += count;
    }

    void undo(Context& context)
    {
        if (m_done.empty()) {
            context.message(MessageId::NothingToUndo);
            return;
        }
        const Done last = std::move(m_done.back());
        m_done.pop_back();
        const DrawingEdit back{.removed = last.edit.added, .added = last.edit.removed};
        context.apply(back);
        updateEdges(back);
        m_count -= last.count;
    }

    // The edges follow an edit: what it changed of them, and the new pieces
    // of an edge, are edges; the entities that were not edges stay out.
    void updateEdges(const DrawingEdit& edit)
    {
        for (const Derivation& d : edit.derived) {
            if (m_edgeIds.contains(static_cast<std::uint64_t>(d.from.front()))) {
                m_edgeIds.insert(static_cast<std::uint64_t>(d.entity));
            }
        }
        std::vector<EntityId> removed;
        removed.reserve(edit.removed.size());
        for (const Entity& entity : edit.removed) {
            if (m_edgeIds.contains(static_cast<std::uint64_t>(entity.id))) {
                removed.push_back(entity.id);
            }
        }
        std::vector<Entity> added;
        added.reserve(edit.added.size());
        for (const Entity& entity : edit.added) {
            if (m_edgeIds.contains(static_cast<std::uint64_t>(entity.id))) {
                added.push_back(entity);
            }
        }
        m_edges->update(removed, added);
    }

    CommandName m_name;
    Step m_step = Step::Edges;
    std::vector<EntityId> m_selection; // the edges chosen
    std::unique_ptr<EdgeSet> m_edges;
    std::unordered_set<std::uint64_t> m_edgeIds; // the entities that are edges
    Ray m_fenceStart;
    std::vector<Done> m_done;
    int m_count = 0; // entities trimmed or extended, less those undone
};

} // namespace

std::unique_ptr<DraftCommand> makeTrimCommand(CommandName name)
{
    return std::make_unique<TrimCommand>(name);
}

} // namespace fem::geom::detail
