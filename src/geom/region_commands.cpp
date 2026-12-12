// Feature 019, T19 to T21 (design §5.4, §5.5, §5.8; REQ-019-13 to 17, 20,
// 34): REGION, UNION, SUBTRACT, INTERSECT and MASSPROP.

#include "detail/draft_command.hpp"

#include <fem/geom/region.hpp>

#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <span>
#include <string_view>
#include <vector>

namespace fem::geom::detail {

namespace {

// The regions of the selection, the others left out with a message.
std::vector<Entity> regionsOf(std::vector<EntityId>& selection, Context& context)
{
    const Drawing& drawing = context.drawing();
    const auto skipped = std::erase_if(selection, [&](EntityId id) {
        const Entity* entity = drawing.find(id);
        return entity == nullptr || !isRegion(*entity);
    });
    if (skipped > 0) {
        context.message(MessageId::NotRegionsSkipped, static_cast<int>(skipped));
    }
    return entitiesOf(drawing, selection);
}

std::vector<RegionEntity> shapesOf(const std::vector<Entity>& entities)
{
    std::vector<RegionEntity> regions;
    regions.reserve(entities.size());
    for (const Entity& entity : entities) {
        regions.push_back(std::get<RegionEntity>(entity.shape));
    }
    return regions;
}

// The base of the selection commands of this file: "Select objects" (at
// once with objects selected before), then `run`.
class SelectThenRun : public DraftCommand
{
public:
    Outcome start(std::span<const EntityId> preselected, Context& context) override
    {
        if (preselected.empty()) {
            return Outcome::Continue;
        }
        m_selection.assign(preselected.begin(), preselected.end());
        return enter(context);
    }

    [[nodiscard]] Prompt prompt() const override
    {
        return {.id = PromptId::SelectObjects, .options = {}};
    }
    [[nodiscard]] InputKind inputKind() const override { return InputKind::Text; }
    [[nodiscard]] bool wantsPoint() const override { return false; }
    [[nodiscard]] bool wantsSelection() const override { return true; }

    void feedSelection(std::span<const EntityId> ids) override
    {
        m_selection.assign(ids.begin(), ids.end());
    }

    Outcome feedPoint(const Vec3& /*point*/, Context& context) override
    {
        context.message(MessageId::InvalidInput);
        return Outcome::Continue;
    }

    void finish(Context& /*context*/) override {}

protected:
    std::vector<EntityId> m_selection;
};

// REQ-019-13 to 15: the regions of the closed loops of the selection.
class RegionCommand final : public SelectThenRun
{
public:
    [[nodiscard]] Prompt prompt() const override
    {
        if (m_asking) {
            return {.id = PromptId::RegionKeepSources, .options = {OptionId::Yes, OptionId::No}};
        }
        return {.id = PromptId::SelectObjects, .options = {OptionId::KeepSources}};
    }

    [[nodiscard]] bool wantsSelection() const override { return !m_asking; }

    [[nodiscard]] std::optional<OptionId> optionFor(std::string_view keyword) const override
    {
        if (m_asking) {
            if (keyword == "Y" || keyword == "YES") {
                return OptionId::Yes;
            }
            if (keyword == "N" || keyword == "NO") {
                return OptionId::No;
            }
            return std::nullopt;
        }
        if (keyword == "K" || keyword == "KEEP") {
            return OptionId::KeepSources;
        }
        return std::nullopt;
    }

    Outcome option(OptionId option, Context& context) override
    {
        if (option == OptionId::KeepSources) {
            m_asking = true;
        } else if (option == OptionId::Yes || option == OptionId::No) {
            // Kept in the drawing, as the DXF DELOBJ; not an edit.
            context.drawing().setKeepRegionSources(option == OptionId::Yes);
            m_asking = false;
        }
        return Outcome::Continue;
    }

    Outcome enter(Context& context) override
    {
        if (m_asking) {
            m_asking = false;
            return Outcome::Continue;
        }
        if (!keepEditable(m_selection, context)) {
            return Outcome::Finished;
        }
        Drawing& drawing = context.drawing();
        const RegionBuild build = buildRegions(drawing, m_selection, context.workPlane().axes.z);
        const std::size_t left =
            build.notPlanar + build.selfCrossing + build.crossing + build.open + build.branched;
        if (left > 0) {
            context.report(MessageId::RegionsLeftOut,
                           {static_cast<double>(build.notPlanar),
                            static_cast<double>(build.selfCrossing),
                            static_cast<double>(build.crossing), static_cast<double>(build.open),
                            static_cast<double>(build.branched)});
        }
        if (build.regions.empty()) {
            context.message(MessageId::NoRegionsCreated);
            return Outcome::Finished;
        }
        DrawingEdit edit;
        for (std::size_t i = 0; i < build.regions.size(); ++i) {
            const Entity* source = drawing.find(build.firstSources[i]);
            edit.added.push_back(
                {.id = drawing.nextId(),
                 .shape = build.regions[i],
                 .layer = source != nullptr ? source->layer : drawing.currentLayer(),
                 .color = source != nullptr ? source->color : std::nullopt});
        }
        // REQ-019-15: the sources go, unless the drawing keeps them or the
        // model has an assignment on them.
        int kept = 0;
        if (!drawing.keepRegionSources()) {
            for (const EntityId id : build.used) {
                if (context.keepEntity(id)) {
                    ++kept;
                } else if (const Entity* entity = drawing.find(id)) {
                    edit.removed.push_back(*entity);
                }
            }
        }
        context.apply(edit);
        context.report(MessageId::RegionsCreated, {static_cast<double>(build.loops),
                                                   static_cast<double>(build.regions.size())});
        if (kept > 0) {
            context.message(MessageId::RegionSourcesKept, kept);
        }
        return Outcome::Finished;
    }

private:
    bool m_asking = false; // KeepSources: Yes or No
};

// REQ-019-16, 17: UNION and INTERSECT of a set; SUBTRACT of a second set
// from the first.
class BooleanCommand final : public SelectThenRun
{
public:
    explicit BooleanCommand(CommandName name)
        : m_name(name)
    {}

    [[nodiscard]] Prompt prompt() const override
    {
        return {.id = m_second ? PromptId::SelectRegionsToSubtract : PromptId::SelectObjects,
                .options = {}};
    }

    void feedSelection(std::span<const EntityId> ids) override
    {
        (m_second ? m_away : m_selection).assign(ids.begin(), ids.end());
    }

    Outcome enter(Context& context) override
    {
        if (m_name == CommandName::Subtract && !m_second) {
            m_second = true;
            return Outcome::Continue;
        }
        const std::vector<Entity> first = regionsOf(m_selection, context);
        const std::vector<Entity> second = regionsOf(m_away, context);
        if (first.empty()) {
            context.message(MessageId::NothingSelected);
            return Outcome::Finished;
        }
        const RegionBoolean op = m_name == CommandName::Union      ? RegionBoolean::Union
                                 : m_name == CommandName::Subtract ? RegionBoolean::Subtract
                                                                   : RegionBoolean::Intersect;
        Drawing& drawing = context.drawing();
        const auto result =
            regionBoolean(op, shapesOf(first), shapesOf(second), drawing.tolerance());
        if (!result) {
            context.message(result.error() == BooleanProblem::NotCoplanar
                                ? MessageId::RegionsNotCoplanar
                                : MessageId::RegionBooleanFailed);
            return Outcome::Finished;
        }
        DrawingEdit edit;
        edit.removed = first;
        edit.removed.insert(edit.removed.end(), second.begin(), second.end());
        for (const RegionEntity& region : *result) {
            edit.added.push_back({.id = drawing.nextId(),
                                  .shape = region,
                                  .layer = first.front().layer,
                                  .color = first.front().color});
        }
        context.apply(edit);
        if (result->empty()) {
            context.message(MessageId::RegionBooleanEmpty);
        }
        return Outcome::Finished;
    }

private:
    CommandName m_name;
    bool m_second = false;        // SUBTRACT: the regions to take away
    std::vector<EntityId> m_away; // SUBTRACT
};

// REQ-019-20: the properties of the regions, in the frame of MASSPROP.
class MassPropCommand final : public SelectThenRun
{
public:
    Outcome enter(Context& context) override
    {
        const std::vector<Entity> entities = regionsOf(m_selection, context);
        if (entities.empty()) {
            context.message(MessageId::NothingSelected);
            return Outcome::Finished;
        }
        const Drawing& drawing = context.drawing();
        const std::vector<RegionEntity> regions = shapesOf(entities);
        const WorkPlane frame =
            massPropFrame(regions.front(), drawing.currentUcs(), drawing.tolerance());
        const auto p = areaProperties(regions, frame, drawing.tolerance());
        if (!p) {
            context.message(MessageId::RegionsNotCoplanar);
            return Outcome::Finished;
        }
        context.report(MessageId::MassProperties,
                       {p->area, p->perimeter, p->box.min.x(), p->box.min.y(), p->box.max.x(),
                        p->box.max.y(), p->centroid.x(), p->centroid.y(), p->ixx, p->iyy, p->ixy,
                        p->radiusX, p->radiusY, p->i1, p->i2, p->axis1.x(), p->axis1.y(),
                        p->axis2.x(), p->axis2.y()});
        return Outcome::Finished;
    }
};

} // namespace

std::unique_ptr<DraftCommand> makeRegionCommand(CommandName name)
{
    switch (name) {
    case CommandName::Region:
        return std::make_unique<RegionCommand>();
    case CommandName::MassProp:
        return std::make_unique<MassPropCommand>();
    default:
        break;
    }
    return std::make_unique<BooleanCommand>(name);
}

} // namespace fem::geom::detail
