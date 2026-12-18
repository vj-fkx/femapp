// Feature 021, T09 (design §5.10; REQ-021-20, 22, 23): MESHREGION, the mesh
// options of regions: the corners, the divisions and the element type;
// feature 022, T11 (design §5.11, REQ-022-15): the method and the size.

#include "detail/draft_command.hpp"

#include <fem/geom/curve.hpp>
#include <fem/geom/curve_algorithms.hpp>
#include <fem/geom/plane_frame.hpp>
#include <fem/geom/region.hpp>
#include <fem/geom/region_corners.hpp>
#include <fem/geom/stroke_font.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <limits>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace fem::geom::detail {

namespace {

// The most divisions along a direction: far more than any mesh needs, and
// still an int when multiplied by the other direction.
constexpr double kMaxDivisions = 10000.0;
// A picked corner is on the outer loop within this many tolerances, as
// regionCorners takes it (design §5.1).
constexpr double kOnLoop = 10.0;
// The numbers of the preview, this fraction of the size of the region high.
constexpr double kLabelFraction = 0.05;

// The point of the outer loop of `region` nearest to `p`, and how far.
std::pair<Vec3, double> nearestOnLoop(const RegionEntity& region, const Vec3& p, double tol)
{
    Vec3 best = p;
    double distance = std::numeric_limits<double>::infinity();
    if (region.loops.empty()) {
        return {best, distance};
    }
    const std::vector<std::unique_ptr<Curve>> curves = regionCurves(region);
    const std::size_t outer = std::min(region.loops.front().size(), curves.size());
    for (std::size_t k = 0; k < outer; ++k) {
        const CurveProjection projection = closestPoint(*curves[k], p, tol);
        if (projection.distance < distance) {
            distance = projection.distance;
            best = projection.point;
        }
    }
    return {best, distance};
}

// REQ-021-22: the number `label` next to `at`, in the plane of `normal`, as
// line ghosts, with a point ghost on `at`.
void addMarker(Preview& preview, const Vec3& at, int label, const Vec3& normal, double height)
{
    preview.ghosts.push_back({.id = {}, .shape = PointEntity{.position = at}});
    const PlaneFrame frame = planeFrame(normal);
    const Vec3 origin = at + 0.4 * height * (frame.x + frame.y);
    const StrokeText text = strokeText(std::to_string(label), height);
    for (const auto& [a, b] : text.segments) {
        preview.ghosts.push_back(
            {.id = {},
             .shape = LineEntity{.start = origin + a.x() * frame.x + a.y() * frame.y,
                                 .end = origin + b.x() * frame.x + b.y() * frame.y}});
    }
}

// The height of the numbers of `region`: a fraction of the diagonal of the
// box of its outer loop.
double labelHeight(const RegionEntity& region)
{
    if (region.loops.empty()) {
        return 1.0;
    }
    const std::vector<Vec3> points = loopPoints(region.loops.front());
    if (points.empty()) {
        return 1.0;
    }
    Vec3 low = points.front();
    Vec3 high = points.front();
    for (const Vec3& p : points) {
        low = low.cwiseMin(p);
        high = high.cwiseMax(p);
    }
    const double size = (high - low).norm();
    return size > 0.0 ? kLabelFraction * size : 1.0;
}

// REQ-021-20, 22, 23 (design §5.10): "Select regions", then the options
// Corners, Divisions and Type until Enter or Esc. Each option applied is
// one DrawingEdit of the regions it changed, an undo step of its own.
class MeshRegionCommand final : public DraftCommand
{
public:
    Outcome start(std::span<const EntityId> preselected, Context& context) override
    {
        if (preselected.empty()) {
            return Outcome::Continue;
        }
        m_regions.assign(preselected.begin(), preselected.end());
        return choose(context);
    }

    [[nodiscard]] Prompt prompt() const override
    {
        switch (m_step) {
        case Step::Select:
            return {.id = PromptId::SelectRegions, .options = {}};
        case Step::Option:
            return {.id = PromptId::MeshRegionOption,
                    .options = {OptionId::Corners, OptionId::Divisions, OptionId::ElementType,
                                OptionId::Method, OptionId::Size}};
        case Step::Corner: {
            static constexpr std::array<PromptId, 4> kCorners = {
                PromptId::MeshCorner1, PromptId::MeshCorner2, PromptId::MeshCorner3,
                PromptId::MeshCorner4};
            return {.id = kCorners.at(std::min<std::size_t>(m_picked.size(), 3)),
                    .options = {OptionId::Auto}};
        }
        case Step::Divisions1:
            return {.id = PromptId::MeshDivisions1, .options = {OptionId::Auto}};
        case Step::Divisions2:
            return {.id = PromptId::MeshDivisions2, .options = {}};
        case Step::Type:
            return {.id = PromptId::MeshElementType, .options = {OptionId::Quad, OptionId::Tri}};
        case Step::Method:
            return {.id = PromptId::MeshMethod, .options = {OptionId::Free, OptionId::Structured}};
        case Step::Size:
            return {.id = PromptId::MeshSize, .options = {OptionId::Auto}};
        }
        return {.id = PromptId::MeshRegionOption, .options = {}};
    }

    [[nodiscard]] InputKind inputKind() const override
    {
        switch (m_step) {
        case Step::Corner:
            return InputKind::Point;
        case Step::Divisions1:
        case Step::Divisions2:
        case Step::Size:
            return InputKind::Number;
        default:
            return InputKind::Text;
        }
    }

    [[nodiscard]] bool wantsPoint() const override { return m_step == Step::Corner; }
    [[nodiscard]] bool wantsSelection() const override { return m_step == Step::Select; }

    void feedSelection(std::span<const EntityId> ids) override
    {
        m_regions.assign(ids.begin(), ids.end());
    }

    [[nodiscard]] std::optional<OptionId> optionFor(std::string_view keyword) const override
    {
        switch (m_step) {
        case Step::Option:
            if (keyword == "C" || keyword == "CORNERS") {
                return OptionId::Corners;
            }
            if (keyword == "D" || keyword == "DIVISIONS") {
                return OptionId::Divisions;
            }
            if (keyword == "T" || keyword == "TYPE") {
                return OptionId::ElementType;
            }
            if (keyword == "M" || keyword == "METHOD") {
                return OptionId::Method;
            }
            if (keyword == "S" || keyword == "SIZE") {
                return OptionId::Size;
            }
            if (keyword == "X" || keyword == "EXIT") {
                return OptionId::Exit;
            }
            break;
        case Step::Corner:
        case Step::Divisions1:
        case Step::Size:
            if (keyword == "A" || keyword == "AUTO") {
                return OptionId::Auto;
            }
            break;
        case Step::Type:
            if (keyword == "Q" || keyword == "QUAD") {
                return OptionId::Quad;
            }
            if (keyword == "T" || keyword == "TRI") {
                return OptionId::Tri;
            }
            break;
        case Step::Method:
            if (keyword == "F" || keyword == "FREE") {
                return OptionId::Free;
            }
            if (keyword == "S" || keyword == "STRUCTURED") {
                return OptionId::Structured;
            }
            break;
        default:
            break;
        }
        return std::nullopt;
    }

    Outcome option(OptionId option, Context& context) override
    {
        switch (option) {
        case OptionId::Corners:
            // Design §5.10: the corners belong to one region.
            if (m_regions.size() > 1) {
                context.message(MessageId::MeshCornersOneRegion);
                return Outcome::Continue;
            }
            m_picked.clear();
            m_step = Step::Corner;
            return Outcome::Continue;
        case OptionId::Divisions:
            m_step = Step::Divisions1;
            return Outcome::Continue;
        case OptionId::ElementType:
            m_step = Step::Type;
            return Outcome::Continue;
        case OptionId::Method:
            m_step = Step::Method;
            return Outcome::Continue;
        case OptionId::Size:
            m_step = Step::Size;
            return Outcome::Continue;
        case OptionId::Free:
        case OptionId::Structured: {
            // REQ-022-15: the method of the regions chosen.
            const RegionMethod method =
                option == OptionId::Free ? RegionMethod::Free : RegionMethod::Structured;
            change([method](RegionMeshOptions& mesh) { mesh.method = method; }, context);
            return Outcome::Continue;
        }
        case OptionId::Exit:
            return Outcome::Finished;
        case OptionId::Auto:
            if (m_step == Step::Corner) {
                // REQ-021-20: back to the automatic corners.
                setCorners({}, context);
            } else if (m_step == Step::Size) {
                // REQ-022-15: back to the MESH size.
                change([](RegionMeshOptions& mesh) { mesh.size.reset(); }, context);
            } else {
                change([](RegionMeshOptions& mesh) { mesh.divisions.reset(); }, context);
            }
            return Outcome::Continue;
        case OptionId::Quad:
        case OptionId::Tri: {
            const RegionElement element =
                option == OptionId::Quad ? RegionElement::Quad : RegionElement::Tri;
            change([element](RegionMeshOptions& mesh) { mesh.element = element; }, context);
            return Outcome::Continue;
        }
        default:
            break;
        }
        return Outcome::Continue;
    }

    Outcome feedPoint(const Vec3& point, Context& context) override
    {
        if (m_step != Step::Corner || m_regions.empty()) {
            context.message(MessageId::InvalidInput);
            return Outcome::Continue;
        }
        const Entity* entity = context.drawing().find(m_regions.front());
        if (entity == nullptr || !isRegion(*entity)) {
            m_step = Step::Option;
            return Outcome::Continue;
        }
        const double tol = context.drawing().tolerance();
        const auto [onLoop, distance] =
            nearestOnLoop(std::get<RegionEntity>(entity->shape), point, tol);
        if (distance > kOnLoop * tol) {
            // Design §5.10: refused, and asked again.
            context.message(MessageId::MeshCornerOffBoundary);
            return Outcome::Continue;
        }
        const bool taken = std::ranges::any_of(m_picked, [&](const Vec3& corner) {
            return (corner - onLoop).norm() <= kOnLoop * tol;
        });
        if (taken) {
            context.message(MessageId::InvalidInput);
            return Outcome::Continue;
        }
        m_picked.push_back(onLoop);
        if (m_picked.size() == 4) {
            setCorners(m_picked, context);
        }
        return Outcome::Continue;
    }

    Outcome feedNumber(double value, Context& context) override
    {
        if (m_step == Step::Size) {
            // REQ-022-15: a length greater than 0; refused and asked again.
            if (!std::isfinite(value) || value <= 0.0) {
                context.message(MessageId::BadSize);
                return Outcome::Continue;
            }
            change([value](RegionMeshOptions& mesh) { mesh.size = value; }, context);
            return Outcome::Continue;
        }
        if (m_step != Step::Divisions1 && m_step != Step::Divisions2) {
            context.message(MessageId::InvalidInput);
            return Outcome::Continue;
        }
        if (std::round(value) != value || value < 1.0 || value > kMaxDivisions) {
            context.message(MessageId::BadDivisions);
            return Outcome::Continue;
        }
        if (m_step == Step::Divisions1) {
            m_first = static_cast<int>(value);
            m_step = Step::Divisions2;
            return Outcome::Continue;
        }
        const std::array<int, 2> divisions = {m_first, static_cast<int>(value)};
        change([divisions](RegionMeshOptions& mesh) { mesh.divisions = divisions; }, context);
        return Outcome::Continue;
    }

    Outcome enter(Context& context) override
    {
        switch (m_step) {
        case Step::Select:
            return choose(context);
        case Step::Option:
            return Outcome::Finished;
        case Step::Corner:
            // "Corner 4 or <three corners>": Enter keeps three; before the
            // third, nothing is changed.
            if (m_picked.size() == 3) {
                setCorners(m_picked, context);
            } else {
                m_picked.clear();
                m_step = Step::Option;
            }
            return Outcome::Continue;
        case Step::Type:
            // "[Quad/Tri] <Quad>".
            change([](RegionMeshOptions& mesh) { mesh.element = RegionElement::Quad; }, context);
            return Outcome::Continue;
        case Step::Divisions1:
        case Step::Divisions2:
        case Step::Method:
        case Step::Size:
            // REQ-022-15: Enter keeps what each region has.
            m_step = Step::Option;
            return Outcome::Continue;
        }
        return Outcome::Finished;
    }

    void finish(Context& /*context*/) override {}

    // REQ-021-22: the corners of each region chosen, numbered; while the
    // corners are picked, those picked so far.
    [[nodiscard]] Preview preview(const std::optional<Vec3>& /*cursor*/,
                                  const Drawing& drawing) const override
    {
        Preview result;
        if (m_step == Step::Select) {
            return result;
        }
        for (const EntityId id : m_regions) {
            const Entity* entity = drawing.find(id);
            if (entity == nullptr || !isRegion(*entity)) {
                continue;
            }
            const auto& region = std::get<RegionEntity>(entity->shape);
            const double height = labelHeight(region);
            if (m_step == Step::Corner) {
                for (std::size_t k = 0; k < m_picked.size(); ++k) {
                    addMarker(result, m_picked[k], static_cast<int>(k) + 1, region.normal, height);
                }
                continue;
            }
            const RegionCorners corners = regionCorners(region, drawing.tolerance());
            if (corners.problem != RegionCorners::Problem::None) {
                continue;
            }
            for (std::size_t k = 0; k < corners.corners.size(); ++k) {
                addMarker(result, corners.corners[k].point, static_cast<int>(k) + 1, region.normal,
                          height);
            }
        }
        return result;
    }

private:
    enum class Step : std::uint8_t {
        Select,
        Option,
        Corner,
        Divisions1,
        Divisions2,
        Type,
        Method,
        Size
    };

    // "Select regions": the editable regions of the selection, the others
    // left out with a message.
    Outcome choose(Context& context)
    {
        if (!keepEditable(m_regions, context)) {
            return Outcome::Finished;
        }
        const Drawing& drawing = context.drawing();
        const auto others = std::erase_if(m_regions, [&](EntityId id) {
            const Entity* entity = drawing.find(id);
            return entity == nullptr || !isRegion(*entity);
        });
        if (others > 0) {
            context.message(MessageId::NotRegionsSkipped, static_cast<int>(others));
        }
        if (m_regions.empty()) {
            context.message(MessageId::NothingSelected);
            return Outcome::Finished;
        }
        m_step = Step::Option;
        reportProblems(context);
        return Outcome::Continue;
    }

    // Design §5.10: why the corners of a region chosen cannot be used.
    void reportProblems(Context& context) const
    {
        const Drawing& drawing = context.drawing();
        int holes = 0;
        for (const EntityId id : m_regions) {
            const Entity* entity = drawing.find(id);
            if (entity == nullptr || !isRegion(*entity)) {
                continue;
            }
            const RegionCorners corners =
                regionCorners(std::get<RegionEntity>(entity->shape), drawing.tolerance());
            if (corners.problem == RegionCorners::Problem::Holes) {
                ++holes;
            } else if (corners.problem != RegionCorners::Problem::None) {
                context.report(MessageId::MeshCornersFound,
                               {static_cast<double>(corners.automaticCount)});
            }
        }
        if (holes > 0) {
            context.message(MessageId::MeshRegionHoles, holes);
        }
    }

    void setCorners(std::vector<Vec3> corners, Context& context)
    {
        change([&corners](RegionMeshOptions& mesh) { mesh.corners = corners; }, context);
        m_picked.clear();
        reportProblems(context);
    }

    // One option applied to the regions chosen: one DrawingEdit of those it
    // changes, an undo step of its own (REQ-021-20); back to the options.
    void change(const std::function<void(RegionMeshOptions&)>& edit, Context& context)
    {
        m_step = Step::Option;
        const Drawing& drawing = context.drawing();
        DrawingEdit changes;
        for (const EntityId id : m_regions) {
            const Entity* entity = drawing.find(id);
            if (entity == nullptr || !isRegion(*entity)) {
                continue;
            }
            Entity changed = *entity;
            RegionMeshOptions& mesh = std::get<RegionEntity>(changed.shape).mesh;
            edit(mesh);
            if (mesh != std::get<RegionEntity>(entity->shape).mesh) {
                changes.removed.push_back(*entity);
                changes.added.push_back(std::move(changed));
            }
        }
        if (changes.empty()) {
            return;
        }
        const int count = static_cast<int>(changes.added.size());
        context.apply(changes);
        context.endStep();
        context.message(MessageId::MeshOptionsSet, count);
    }

    Step m_step = Step::Select;
    std::vector<EntityId> m_regions;
    std::vector<Vec3> m_picked; // the corners picked so far, on the outer loop
    int m_first = 1;            // the divisions along direction 1, while 2 is asked
};

} // namespace

std::unique_ptr<DraftCommand> makeMeshRegionCommand()
{
    return std::make_unique<MeshRegionCommand>();
}

} // namespace fem::geom::detail
