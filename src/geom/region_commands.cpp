// Feature 019, T19 to T21 (design §5.4, §5.5, §5.8; REQ-019-13 to 17, 20,
// 34): REGION, UNION, SUBTRACT, INTERSECT and MASSPROP. Feature 019b, T18
// and T21 (design §5.3, §5.4; REQ-019b-11, 12, 17): the booleans and
// MASSPROP of solids.

#include "detail/draft_command.hpp"

#include <fem/geom/region.hpp>
#include <fem/geom/solid.hpp>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <iterator>
#include <memory>
#include <optional>
#include <span>
#include <string_view>
#include <utility>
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

// What a selection holds for a boolean (or MASSPROP): its regions, its
// solids and how many others.
struct Kinds
{
    std::vector<Entity> regions;
    std::vector<Entity> solids;
    int others = 0;
};

Kinds kindsOf(const Drawing& drawing, std::span<const EntityId> ids)
{
    Kinds kinds;
    for (const Entity& entity : entitiesOf(drawing, ids)) {
        if (isRegion(entity)) {
            kinds.regions.push_back(entity);
        } else if (isSolid(entity)) {
            kinds.solids.push_back(entity);
        } else {
            ++kinds.others;
        }
    }
    return kinds;
}

std::vector<SolidEntity> solidsOf(const std::vector<Entity>& entities)
{
    std::vector<SolidEntity> solids;
    solids.reserve(entities.size());
    for (const Entity& entity : entities) {
        solids.push_back(std::get<SolidEntity>(entity.shape));
    }
    return solids;
}

// REQ-019-16, 17: UNION and INTERSECT of a set; SUBTRACT of a second set
// from the first. REQ-019b-11, 12: of regions or of solids, never both.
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
        const Drawing& drawing = context.drawing();
        const Kinds first = kindsOf(drawing, m_selection);
        const Kinds second = kindsOf(drawing, m_away);
        const bool regions = !first.regions.empty() || !second.regions.empty();
        const bool solids = !first.solids.empty() || !second.solids.empty();
        if (regions && solids) {
            context.message(MessageId::MixedBoolean);
            return Outcome::Finished;
        }
        const int others = first.others + second.others;
        if (others > 0) {
            context.message(solids ? MessageId::NotSolidsSkipped : MessageId::NotRegionsSkipped,
                            others);
        }
        return solids ? ofSolids(first.solids, second.solids, context)
                      : ofRegions(first.regions, second.regions, context);
    }

private:
    [[nodiscard]] RegionBoolean op() const noexcept
    {
        return m_name == CommandName::Union      ? RegionBoolean::Union
               : m_name == CommandName::Subtract ? RegionBoolean::Subtract
                                                 : RegionBoolean::Intersect;
    }

    // The result in place of the entities, on the layer and in the color
    // of the first.
    template <typename Shapes>
    static void replace(const std::vector<Entity>& first, const std::vector<Entity>& second,
                        const Shapes& result, Context& context)
    {
        Drawing& drawing = context.drawing();
        DrawingEdit edit;
        edit.removed = first;
        edit.removed.insert(edit.removed.end(), second.begin(), second.end());
        for (const auto& shape : result) {
            edit.added.push_back({.id = drawing.nextId(),
                                  .shape = shape,
                                  .layer = first.front().layer,
                                  .color = first.front().color});
        }
        context.apply(edit);
    }

    Outcome ofRegions(const std::vector<Entity>& first, const std::vector<Entity>& second,
                      Context& context) const
    {
        if (first.empty()) {
            context.message(MessageId::NothingSelected);
            return Outcome::Finished;
        }
        const auto result =
            regionBoolean(op(), shapesOf(first), shapesOf(second), context.drawing().tolerance());
        if (!result) {
            context.message(result.error() == BooleanProblem::NotCoplanar
                                ? MessageId::RegionsNotCoplanar
                                : MessageId::RegionBooleanFailed);
            return Outcome::Finished;
        }
        replace(first, second, *result, context);
        if (result->empty()) {
            context.message(MessageId::RegionBooleanEmpty);
        }
        return Outcome::Finished;
    }

    Outcome ofSolids(const std::vector<Entity>& first, const std::vector<Entity>& second,
                     Context& context) const
    {
        if (first.empty()) {
            context.message(MessageId::NothingSelected);
            return Outcome::Finished;
        }
        auto result =
            solidBoolean(op(), solidsOf(first), solidsOf(second), context.drawing().tolerance());
        if (!result) {
            context.message(MessageId::SolidBooleanFailed);
            return Outcome::Finished;
        }
        const bool empty = result->empty();
        replaceSolids(first, second, std::move(*result), context);
        if (empty) {
            context.message(MessageId::SolidBooleanEmpty);
        }
        return Outcome::Finished;
    }

    static bool boxesTouch(const SolidEntity& a, const SolidEntity& b, double tol)
    {
        const Box& p = solidBox(a);
        const Box& q = solidBox(b);
        return ((p.min.array() - tol) <= q.max.array()).all() &&
               ((q.min.array() - tol) <= p.max.array()).all();
    }

    // As `replace`, with the mesh options and the lineage of the solids
    // (REQ-026-17, 23). The result is made of `first`; `second` (SUBTRACT)
    // only cuts it, and gives it faces.
    static void replaceSolids(const std::vector<Entity>& first, const std::vector<Entity>& second,
                              std::vector<SolidEntity> result, Context& context)
    {
        Drawing& drawing = context.drawing();
        const double tol = drawing.tolerance();
        DrawingEdit edit;
        edit.removed = first;
        edit.removed.insert(edit.removed.end(), second.begin(), second.end());
        if (result.empty()) {
            context.apply(edit);
            return;
        }
        std::vector<EntityId> made(result.size());
        std::ranges::generate(made, [&drawing] { return drawing.nextId(); });
        // The faces of each solid that went in, in each part of the result
        // that has some of them (`parts`); all lost: in the first part.
        std::vector<Derivation> faces;
        std::vector<std::vector<std::size_t>> parts(edit.removed.size());
        for (std::size_t s = 0; s < edit.removed.size(); ++s) {
            const Entity& source = edit.removed[s];
            for (std::size_t r = 0; r < result.size(); ++r) {
                if (!boxesTouch(std::get<SolidEntity>(source.shape), result[r], tol)) {
                    continue;
                }
                Derivation some = facesFrom(source, made[r], result[r], tol);
                if (!some.faces.empty()) {
                    parts[s].push_back(r);
                    faces.push_back(std::move(some));
                }
            }
            if (parts[s].empty()) {
                faces.push_back(
                    {.kind = Derivation::Kind::Faces, .entity = made.front(), .from = {source.id}});
            }
        }
        // Each part comes from the first solid; when there are several parts
        // (solids that do not touch), from the first solid with faces in it.
        std::vector<std::optional<std::size_t>> own(first.size()); // the first part of each
        for (std::size_t r = 0; r < result.size(); ++r) {
            std::size_t origin = 0;
            for (std::size_t s = 0; result.size() > 1 && s < first.size(); ++s) {
                if (std::ranges::find(parts[s], r) != parts[s].end()) {
                    origin = s;
                    break;
                }
            }
            own[origin] = own[origin].value_or(r);
            keepMeshOptions(result[r], std::get<SolidEntity>(first[origin].shape).mesh);
            edit.derived.push_back(
                {.kind = Derivation::Kind::Piece, .entity = made[r], .from = {first[origin].id}});
            edit.added.push_back({.id = made[r],
                                  .shape = std::move(result[r]),
                                  .layer = first.front().layer,
                                  .color = first.front().color});
        }
        // The solids are gone, their ids too: they leave the targets.
        std::vector<std::vector<EntityId>> joined(made.size());
        for (std::size_t s = 0; s < first.size(); ++s) {
            joined[own[s].value_or(parts[s].empty() ? 0 : parts[s].front())].push_back(first[s].id);
        }
        for (std::size_t r = 0; r < made.size(); ++r) {
            if (!joined[r].empty()) {
                edit.derived.push_back({.kind = Derivation::Kind::Joined,
                                        .entity = made[r],
                                        .from = std::move(joined[r])});
            }
        }
        edit.derived.insert(edit.derived.end(), std::make_move_iterator(faces.begin()),
                            std::make_move_iterator(faces.end()));
        context.apply(edit);
    }

    CommandName m_name;
    bool m_second = false;        // SUBTRACT: the entities to take away
    std::vector<EntityId> m_away; // SUBTRACT
};

// REQ-019-20: the properties of the regions, in the frame of MASSPROP.
// REQ-019b-17: of the solids, in the current UCS; never both.
class MassPropCommand final : public SelectThenRun
{
public:
    Outcome enter(Context& context) override
    {
        const Kinds kinds = kindsOf(context.drawing(), m_selection);
        if (!kinds.regions.empty() && !kinds.solids.empty()) {
            context.message(MessageId::MixedBoolean);
            return Outcome::Finished;
        }
        if (!kinds.solids.empty()) {
            if (kinds.others > 0) {
                context.message(MessageId::NotSolidsSkipped, kinds.others);
            }
            ofSolids(solidsOf(kinds.solids), context);
            return Outcome::Finished;
        }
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

private:
    static void ofSolids(const std::vector<SolidEntity>& solids, Context& context)
    {
        const VolumeProperties p = volumeProperties(solids, context.drawing().currentUcs());
        std::vector<double> values{
            p.mass,           p.volume,         p.area,           p.box.min.x(),   p.box.min.y(),
            p.box.min.z(),    p.box.max.x(),    p.box.max.y(),    p.box.max.z(),   p.centroid.x(),
            p.centroid.y(),   p.centroid.z(),   p.inertia(0, 0),  p.inertia(1, 1), p.inertia(2, 2),
            -p.inertia(0, 1), -p.inertia(1, 2), -p.inertia(2, 0), p.radii.x(),     p.radii.y(),
            p.radii.z(),      p.principal.x(),  p.principal.y(),  p.principal.z()};
        for (int k = 0; k < 3; ++k) {
            for (int i = 0; i < 3; ++i) {
                values.push_back(p.directions(i, k));
            }
        }
        context.report(MessageId::SolidMassProperties, std::move(values));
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
