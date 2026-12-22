// Feature 027, T06 (design §5.2; REQ-027-04 to 06): the commands that make
// surfaces: EDGESURF, PLANESURF and EXTRACTFACES, one state machine each,
// over surface.hpp.

#include "detail/draft_command.hpp"

#include <fem/geom/region.hpp>
#include <fem/geom/solid.hpp>
#include <fem/geom/surface.hpp>
#include <fem/geom/sweep.hpp>
#include <fem/geom/ucs.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <map>
#include <memory>
#include <optional>
#include <span>
#include <string_view>
#include <utility>
#include <variant>
#include <vector>

namespace fem::geom::detail {

namespace {

// The edges of a surface as ghosts of the preview.
void addEdges(Preview& preview, const SurfaceEntity& surface)
{
    for (const EdgeShape& edge : solidEdges(surface)) {
        preview.ghosts.push_back(
            {.id = EntityId{},
             .shape = std::visit([](const auto& curve) { return EntityShape(curve); }, edge)});
    }
}

// The curves EDGESURF takes: lines, arcs, arcs of ellipses, splines and
// polylines (the closed ones are refused by edgeSurface, with the reason).
bool isEdgeCurve(const EntityShape& shape) noexcept
{
    return std::holds_alternative<LineEntity>(shape) || std::holds_alternative<ArcEntity>(shape) ||
           std::holds_alternative<EllipseEntity>(shape) ||
           std::holds_alternative<SplineEntity>(shape) ||
           std::holds_alternative<PolylineEntity>(shape) ||
           std::holds_alternative<CircleEntity>(shape);
}

// REQ-027-04: EDGESURF. Four curves picked one by one (EdgeSurfCurve1 to
// 4); the Coons surface of them on the current layer, the curves kept.
// A refusal says why (EdgeSurfCount, EdgeSurfGap with the point,
// EdgeSurfDegenerate, EdgeSurfFailed) and ends the command.
class EdgeSurfCommand final : public DraftCommand
{
public:
    Outcome start(std::span<const EntityId> preselected, Context& context) override
    {
        // Four curves selected before: taken in that order.
        if (preselected.size() != 4) {
            return Outcome::Continue;
        }
        for (const EntityId id : preselected) {
            const Entity* entity = context.drawing().find(id);
            if (entity == nullptr || !isEdgeCurve(entity->shape)) {
                m_curves.clear();
                m_ids.clear();
                return Outcome::Continue;
            }
            m_ids.push_back(id);
            m_curves.push_back(entity->shape);
        }
        return make(context);
    }

    [[nodiscard]] Prompt prompt() const override
    {
        static constexpr std::array<PromptId, 4> kPrompts{
            PromptId::EdgeSurfCurve1, PromptId::EdgeSurfCurve2, PromptId::EdgeSurfCurve3,
            PromptId::EdgeSurfCurve4};
        return {.id = kPrompts[std::min<std::size_t>(m_curves.size(), 3)], .options = {}};
    }

    [[nodiscard]] InputKind inputKind() const override { return InputKind::Pick; }
    [[nodiscard]] bool wantsPoint() const override { return false; }

    Outcome feedPoint(const Vec3& /*point*/, Context& context) override
    {
        context.message(MessageId::InvalidInput);
        return Outcome::Continue;
    }

    Outcome feedPick(EntityId entity, const Ray& /*ray*/, Context& context) override
    {
        const Entity* picked = context.drawing().find(entity);
        if (picked == nullptr || !isEdgeCurve(picked->shape)) {
            context.message(MessageId::NotACurve);
            return Outcome::Continue;
        }
        if (std::ranges::find(m_ids, entity) != m_ids.end()) {
            context.message(MessageId::EdgeSurfDegenerate);
            return Outcome::Continue;
        }
        m_ids.push_back(entity);
        m_curves.push_back(picked->shape);
        return m_curves.size() == 4 ? make(context) : Outcome::Continue;
    }

    // Enter before the fourth curve: not four curves.
    Outcome enter(Context& context) override
    {
        if (!m_curves.empty()) {
            context.message(MessageId::EdgeSurfCount);
        }
        return Outcome::Finished;
    }

    void finish(Context& /*context*/) override {}

    [[nodiscard]] Preview preview(const std::optional<Vec3>& cursor,
                                  const Drawing& drawing) const override
    {
        Preview result = DraftCommand::preview(cursor, drawing);
        // The curves picked so far, drawn over.
        for (const EntityShape& curve : m_curves) {
            result.ghosts.push_back({.id = EntityId{}, .shape = curve});
        }
        return result;
    }

private:
    Outcome make(Context& context)
    {
        Drawing& drawing = context.drawing();
        const auto surface = edgeSurface(m_curves, drawing.tolerance());
        if (!surface) {
            const EdgeSurfaceRefusal& refusal = surface.error();
            switch (refusal.reason) {
            case EdgeSurfaceRefusal::Reason::Count:
                context.message(MessageId::EdgeSurfCount);
                break;
            case EdgeSurfaceRefusal::Reason::Gap:
                // Where: the end that meets no other.
                context.report(MessageId::EdgeSurfGap,
                               {refusal.point.x(), refusal.point.y(), refusal.point.z()});
                break;
            case EdgeSurfaceRefusal::Reason::Degenerate:
                context.message(MessageId::EdgeSurfDegenerate);
                break;
            case EdgeSurfaceRefusal::Reason::Failed:
                context.message(MessageId::EdgeSurfFailed);
                break;
            }
            return Outcome::Finished;
        }
        context.apply({.removed = {},
                       .added = {Entity{.id = drawing.nextId(),
                                        .shape = *surface,
                                        .layer = drawing.currentLayer(),
                                        .color = std::nullopt}}});
        context.message(MessageId::SurfacesCreated, 1);
        return Outcome::Finished;
    }

    std::vector<EntityId> m_ids;
    std::vector<EntityShape> m_curves;
};

// The reasons a profile is left out, as EXTRUDE counts them
// (ProfilesLeftOut: the ProfileRefusal, then the SolidProblem).
constexpr std::size_t kReasons = 8;

// REQ-027-05: PLANESURF. Two corners of a rectangle in the work plane, or
// Object: a planar surface of each region (with its holes) and of each
// closed planar curve chosen; those sources go as REGION's do.
class PlaneSurfCommand final : public DraftCommand
{
public:
    Outcome start(std::span<const EntityId> preselected, Context& context) override
    {
        m_plane = context.workPlane();
        if (preselected.empty()) {
            return Outcome::Continue;
        }
        m_step = Step::Select;
        m_selection.assign(preselected.begin(), preselected.end());
        return objects(context);
    }

    [[nodiscard]] Prompt prompt() const override
    {
        switch (m_step) {
        case Step::First:
            return {.id = PromptId::PlaneSurfFirstCorner, .options = {OptionId::Object}};
        case Step::Other:
            return {.id = PromptId::PlaneSurfOtherCorner, .options = {}};
        case Step::Select:
            break;
        }
        return {.id = PromptId::SelectObjects, .options = {}};
    }

    [[nodiscard]] InputKind inputKind() const override
    {
        switch (m_step) {
        case Step::First:
            return InputKind::Point;
        case Step::Other:
            return InputKind::PointFromPrevious;
        case Step::Select:
            break;
        }
        return InputKind::Text;
    }

    [[nodiscard]] bool wantsPoint() const override { return m_step != Step::Select; }
    [[nodiscard]] bool wantsSelection() const override { return m_step == Step::Select; }

    void feedSelection(std::span<const EntityId> ids) override
    {
        if (m_step == Step::Select) {
            m_selection.assign(ids.begin(), ids.end());
        }
    }

    [[nodiscard]] std::optional<Vec3> referencePoint() const override
    {
        return m_step == Step::Other ? std::optional(m_first) : std::nullopt;
    }

    [[nodiscard]] std::optional<OptionId> optionFor(std::string_view keyword) const override
    {
        if (m_step == Step::First && (keyword == "O" || keyword == "OBJECT")) {
            return OptionId::Object;
        }
        return std::nullopt;
    }

    Outcome option(OptionId option, Context& /*context*/) override
    {
        if (option == OptionId::Object && m_step == Step::First) {
            m_step = Step::Select;
        }
        return Outcome::Continue;
    }

    Outcome feedPoint(const Vec3& point, Context& context) override
    {
        if (m_step == Step::First) {
            m_first = point;
            m_step = Step::Other;
            return Outcome::Continue;
        }
        if (m_step != Step::Other) {
            context.message(MessageId::InvalidInput);
            return Outcome::Continue;
        }
        const double tol = context.drawing().tolerance();
        const auto region = rectangle(point, tol);
        if (!region) {
            context.message(MessageId::ZeroLength);
            return Outcome::Continue;
        }
        Drawing& drawing = context.drawing();
        const auto surface = planeSurface(*region, tol);
        if (!surface) {
            context.message(MessageId::InvalidInput);
            return Outcome::Continue;
        }
        context.apply({.removed = {},
                       .added = {Entity{.id = drawing.nextId(),
                                        .shape = *surface,
                                        .layer = drawing.currentLayer(),
                                        .color = std::nullopt}}});
        context.message(MessageId::SurfacesCreated, 1);
        return Outcome::Finished;
    }

    Outcome enter(Context& context) override
    {
        return m_step == Step::Select ? objects(context) : Outcome::Finished;
    }

    void finish(Context& /*context*/) override {}

    [[nodiscard]] Preview preview(const std::optional<Vec3>& cursor,
                                  const Drawing& drawing) const override
    {
        Preview result = DraftCommand::preview(cursor, drawing);
        if (m_step != Step::Other || !cursor) {
            return result;
        }
        if (const auto region = rectangle(*cursor, drawing.tolerance())) {
            for (const RegionEdge& edge : region->loops.front()) {
                result.ghosts.push_back({.id = EntityId{}, .shape = edgeShape(edge)});
            }
        }
        return result;
    }

private:
    enum class Step : std::uint8_t { First, Other, Select };

    // The rectangle of the first corner and `other`, in the work plane
    // through the first corner, counterclockwise about its z.
    [[nodiscard]] std::optional<RegionEntity> rectangle(const Vec3& other, double tol) const
    {
        const PlaneFrame& axes = m_plane.axes;
        const double du = (other - m_first).dot(axes.x);
        const double dv = (other - m_first).dot(axes.y);
        if (!(std::abs(du) > tol) || !(std::abs(dv) > tol)) {
            return std::nullopt;
        }
        std::array<Vec3, 4> corners{m_first, m_first + du * axes.x,
                                    m_first + du * axes.x + dv * axes.y, m_first + dv * axes.y};
        if (du * dv < 0.0) {
            std::swap(corners[1], corners[3]);
        }
        RegionEntity region{.normal = axes.z};
        RegionLoop loop;
        for (std::size_t k = 0; k < 4; ++k) {
            loop.push_back({.shape = LineEntity{.start = corners[k], .end = corners[(k + 1) % 4]}});
        }
        region.loops.push_back(std::move(loop));
        return region;
    }

    // Object: the surfaces of the regions and closed planar curves chosen.
    Outcome objects(Context& context)
    {
        if (!keepEditable(m_selection, context)) {
            return Outcome::Finished;
        }
        Drawing& drawing = context.drawing();
        const double tol = drawing.tolerance();
        std::array<int, kReasons> left{};
        DrawingEdit edit;
        std::vector<EntityId> used;
        for (const EntityId id : m_selection) {
            const Entity* entity = drawing.find(id);
            if (entity == nullptr) {
                continue;
            }
            const auto region = profileOf(entity->shape, tol);
            if (!region) {
                ++left[static_cast<std::size_t>(region.error())];
                continue;
            }
            auto surface = planeSurface(*region, tol);
            if (!surface) {
                ++left[kReasons - 1];
                continue;
            }
            edit.added.push_back({.id = drawing.nextId(),
                                  .shape = std::move(*surface),
                                  .layer = entity->layer,
                                  .color = entity->color});
            used.push_back(id);
        }
        // REQ-019-15: the sources go, unless the drawing keeps them or the
        // model has an assignment on them.
        int kept = 0;
        if (!drawing.keepRegionSources()) {
            for (const EntityId id : used) {
                if (context.keepEntity(id)) {
                    ++kept;
                } else if (const Entity* entity = drawing.find(id)) {
                    edit.removed.push_back(*entity);
                }
            }
        }
        if (std::ranges::any_of(left, [](int n) { return n > 0; })) {
            std::vector<double> values;
            values.reserve(kReasons);
            for (const int n : left) {
                values.push_back(static_cast<double>(n));
            }
            context.report(MessageId::ProfilesLeftOut, std::move(values));
        }
        const auto made = static_cast<int>(edit.added.size());
        if (!edit.empty()) {
            context.apply(edit);
        }
        context.message(MessageId::SurfacesCreated, made);
        if (kept > 0) {
            context.message(MessageId::RegionSourcesKept, kept);
        }
        return Outcome::Finished;
    }

    WorkPlane m_plane;
    Step m_step = Step::First;
    Vec3 m_first = Vec3::Zero();
    std::vector<EntityId> m_selection;
};

// REQ-027-06: EXTRACTFACES. Each click on a solid takes the face under it
// (a second click on it lets it go), Enter makes one surface per group of
// faces of a solid joined by their edges, on the layer and in the color of
// the solid, which stays as it is.
class ExtractFacesCommand final : public DraftCommand
{
public:
    [[nodiscard]] Prompt prompt() const override
    {
        return {.id = PromptId::SelectFaces, .options = {}};
    }
    [[nodiscard]] InputKind inputKind() const override { return InputKind::Pick; }
    [[nodiscard]] bool wantsPoint() const override { return false; }

    Outcome feedPoint(const Vec3& /*point*/, Context& context) override
    {
        context.message(MessageId::InvalidInput);
        return Outcome::Continue;
    }

    Outcome feedPick(EntityId entity, const Ray& ray, Context& context) override
    {
        const Entity* picked = context.drawing().find(entity);
        const auto* solid = picked != nullptr ? std::get_if<SolidEntity>(&picked->shape) : nullptr;
        if (solid == nullptr) {
            context.message(MessageId::NotSolidsSkipped, 1);
            return Outcome::Continue;
        }
        const auto hit = nearestFace(*solid, ray);
        if (!hit) {
            context.message(MessageId::InvalidInput);
            return Outcome::Continue;
        }
        Picked& faces = m_picked[entity];
        if (const auto at = std::ranges::find(faces.faces, hit->face); at != faces.faces.end()) {
            faces.faces.erase(at);
        } else {
            faces.faces.push_back(hit->face);
        }
        // What would be made, for the preview.
        faces.preview.clear();
        for (const SurfaceEntity& surface : extractFaces(*solid, faces.faces)) {
            Preview edges;
            addEdges(edges, surface);
            for (Entity& ghost : edges.ghosts) {
                faces.preview.push_back(std::move(ghost.shape));
            }
        }
        return Outcome::Continue;
    }

    Outcome enter(Context& context) override
    {
        Drawing& drawing = context.drawing();
        DrawingEdit edit;
        int faces = 0;
        for (const auto& [id, picked] : m_picked) {
            const Entity* entity = drawing.find(id);
            const auto* solid =
                entity != nullptr ? std::get_if<SolidEntity>(&entity->shape) : nullptr;
            if (solid == nullptr || picked.faces.empty()) {
                continue;
            }
            for (SurfaceEntity& surface : extractFaces(*solid, picked.faces)) {
                faces += surfaceSummary(surface).faces;
                edit.added.push_back({.id = drawing.nextId(),
                                      .shape = std::move(surface),
                                      .layer = entity->layer,
                                      .color = entity->color});
            }
        }
        const auto made = static_cast<int>(edit.added.size());
        if (!edit.empty()) {
            context.apply(edit);
        }
        context.message(MessageId::SurfacesCreated, made);
        if (faces > 0) {
            context.message(MessageId::FacesExtracted, faces);
        }
        return Outcome::Finished;
    }

    void finish(Context& /*context*/) override {}

    [[nodiscard]] Preview preview(const std::optional<Vec3>& cursor,
                                  const Drawing& drawing) const override
    {
        Preview result = DraftCommand::preview(cursor, drawing);
        for (const auto& [id, picked] : m_picked) {
            for (const EntityShape& shape : picked.preview) {
                result.ghosts.push_back({.id = EntityId{}, .shape = shape});
            }
        }
        return result;
    }

private:
    struct Picked
    {
        std::vector<int> faces;           // indices of solidMesh, in the order picked
        std::vector<EntityShape> preview; // the edges of the surfaces they make
    };
    std::map<EntityId, Picked> m_picked; // by solid, in the order of the ids
};

} // namespace

std::unique_ptr<DraftCommand> makeSurfaceCommand(CommandName name)
{
    switch (name) {
    case CommandName::EdgeSurf:
        return std::make_unique<EdgeSurfCommand>();
    case CommandName::PlaneSurf:
        return std::make_unique<PlaneSurfCommand>();
    case CommandName::ExtractFaces:
        return std::make_unique<ExtractFacesCommand>();
    default:
        break;
    }
    return nullptr;
}

} // namespace fem::geom::detail
