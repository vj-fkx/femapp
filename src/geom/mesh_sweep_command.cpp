// Feature 026, T05 (REQ-026-05, 18): MESHSWEEP, the sweep of regions.

#include "detail/mesh_layer_command.hpp"

#include <fem/geom/mesh_options.hpp>
#include <fem/geom/region.hpp>
#include <fem/geom/sweep.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <numbers>
#include <optional>
#include <string_view>
#include <utility>
#include <variant>
#include <vector>

namespace fem::geom::detail {

namespace {

// The regions whose end is previewed: the first few, as EXTRUDE.
constexpr std::size_t kPreviewRegions = 8;

const RegionEntity* regionAt(const Drawing& drawing, EntityId id)
{
    const Entity* entity = drawing.find(id);
    return entity != nullptr ? std::get_if<RegionEntity>(&entity->shape) : nullptr;
}

// REQ-026-05, 18: "Select regions", then Extrusion (a height along the
// normal of each, or a direction), Revolution (an axis and an angle),
// Layers, Grading and Remove until Enter or Esc.
class MeshSweepCommand final : public MeshLayerCommand
{
public:
    [[nodiscard]] bool wantsPoint() const override
    {
        return step() == Step::Own && m_ask != Ask::Angle;
    }

    [[nodiscard]] std::optional<Vec3> referencePoint() const override
    {
        if (step() == Step::Own && m_ask == Ask::Height) {
            return m_base;
        }
        if (step() == Step::Own && (m_ask == Ask::DirectionEnd || m_ask == Ask::AxisEnd)) {
            return m_first;
        }
        return std::nullopt;
    }

    Outcome feedPoint(const Vec3& point, Context& context) override
    {
        if (!wantsPoint()) {
            return MeshLayerCommand::feedPoint(point, context);
        }
        switch (m_ask) {
        case Ask::Height:
            return byHeight((point - m_base).dot(m_normal), context);
        case Ask::DirectionStart:
            m_first = point;
            m_ask = Ask::DirectionEnd;
            return Outcome::Continue;
        case Ask::AxisStart:
            m_first = point;
            m_ask = Ask::AxisEnd;
            return Outcome::Continue;
        default:
            break;
        }
        const Vec3 vector = point - m_first;
        if (vector.norm() <= context.drawing().tolerance()) {
            context.message(MessageId::ZeroLength);
            return Outcome::Continue;
        }
        if (m_ask == Ask::AxisEnd) {
            m_axis = vector.normalized();
            m_ask = Ask::Angle;
            return Outcome::Continue;
        }
        setSweep(
            [&vector](const RegionEntity&) {
                return RegionSweep{.kind = SweepKind::Extrusion, .vector = vector};
            },
            context);
        return Outcome::Continue;
    }

    Outcome feedNumber(double value, Context& context) override
    {
        if (step() == Step::Own && m_ask == Ask::Height) {
            return byHeight(value, context);
        }
        if (step() == Step::Own && m_ask == Ask::Angle) {
            return turn(value, context);
        }
        return MeshLayerCommand::feedNumber(value, context);
    }

    Outcome enter(Context& context) override
    {
        if (step() == Step::Own && m_ask == Ask::Angle) {
            return turn(360.0, context); // as REVOLVE
        }
        return MeshLayerCommand::enter(context);
    }

    // The rubber band, and the regions at the end of the extrusion.
    [[nodiscard]] Preview preview(const std::optional<Vec3>& cursor,
                                  const Drawing& drawing) const override
    {
        Preview result = DraftCommand::preview(cursor, drawing);
        if (!cursor || step() != Step::Own ||
            (m_ask != Ask::Height && m_ask != Ask::DirectionEnd)) {
            return result;
        }
        const std::size_t n = std::min(ids().size(), kPreviewRegions);
        for (std::size_t i = 0; i < n; ++i) {
            const Entity* entity = drawing.find(ids()[i]);
            if (entity == nullptr || !isRegion(*entity)) {
                continue;
            }
            const Vec3 vector = m_ask == Ask::Height
                                    ? Vec3((*cursor - m_base).dot(m_normal) *
                                           std::get<RegionEntity>(entity->shape).normal)
                                    : Vec3(*cursor - m_first);
            result.ghosts.push_back(translated(*entity, vector, entity->id));
        }
        return result;
    }

protected:
    [[nodiscard]] PromptId selectPrompt() const override { return PromptId::SelectRegions; }

    [[nodiscard]] Prompt optionPrompt() const override
    {
        return {.id = PromptId::MeshSweepOption,
                .options = {OptionId::Extrusion, OptionId::Revolution, OptionId::Layers,
                            OptionId::Grading, OptionId::RemoveSweep}};
    }

    [[nodiscard]] Prompt ownPrompt() const override
    {
        switch (m_ask) {
        case Ask::Height:
            return {.id = PromptId::SolidHeight, .options = {OptionId::Direction}};
        case Ask::DirectionStart:
            return {.id = PromptId::FirstPoint, .options = {}};
        case Ask::DirectionEnd:
            return {.id = PromptId::SecondPoint, .options = {}};
        case Ask::AxisStart:
            return {.id = PromptId::AxisStart, .options = {}};
        case Ask::AxisEnd:
            return {.id = PromptId::AxisEndpoint, .options = {}};
        case Ask::Angle:
            break;
        }
        return {.id = PromptId::RevolveAngle, .options = {}};
    }

    [[nodiscard]] InputKind ownKind() const override
    {
        switch (m_ask) {
        case Ask::Height:
            return InputKind::Number;
        case Ask::DirectionStart:
        case Ask::AxisStart:
            return InputKind::Point;
        case Ask::DirectionEnd:
        case Ask::AxisEnd:
            return InputKind::PointFromPrevious;
        case Ask::Angle:
            break;
        }
        return InputKind::Angle;
    }

    [[nodiscard]] std::optional<OptionId> ownOption(std::string_view keyword) const override
    {
        if (step() == Step::Option) {
            if (keyword == "E" || keyword == "EXTRUSION") {
                return OptionId::Extrusion;
            }
            if (keyword == "R" || keyword == "REVOLUTION") {
                return OptionId::Revolution;
            }
            if (keyword == "X" || keyword == "REMOVE") {
                return OptionId::RemoveSweep;
            }
        } else if (m_ask == Ask::Height && (keyword == "D" || keyword == "DIRECTION")) {
            return OptionId::Direction;
        }
        return std::nullopt;
    }

    Outcome applyOption(OptionId option, Context& context) override
    {
        switch (option) {
        case OptionId::Extrusion:
            // A height given by a point is measured from the first region.
            for (const EntityId id : ids()) {
                const RegionEntity* region = regionAt(context.drawing(), id);
                if (region != nullptr && !region->loops.empty() && !region->loops.front().empty()) {
                    m_base = edgeStart(region->loops.front().front());
                    m_normal = region->normal;
                    break;
                }
            }
            ask(Ask::Height);
            break;
        case OptionId::Direction:
            ask(Ask::DirectionStart);
            break;
        case OptionId::Revolution:
            ask(Ask::AxisStart);
            break;
        case OptionId::RemoveSweep:
            applyStep(changeRegionMesh(context.drawing(), ids(),
                                       [](RegionMeshOptions& mesh) { mesh.sweep.reset(); }),
                      MessageId::SweepsRemoved, context);
            break;
        default:
            break;
        }
        return Outcome::Continue;
    }

    [[nodiscard]] bool accepts(const Entity& entity) const override { return isRegion(entity); }
    [[nodiscard]] MessageId skippedId() const override { return MessageId::NotRegionsSkipped; }

    // The layers of the regions with a sweep, and of the sweeps that this
    // command gives next to the others.
    void changeLayers(const std::function<void(LayerOptions&)>& edit, Context& context) override
    {
        edit(m_layers);
        applyStep(changeRegionMesh(context.drawing(), ids(),
                                   [&edit](RegionMeshOptions& mesh) {
                                       if (mesh.sweep) {
                                           edit(mesh.sweep->layers);
                                       }
                                   }),
                  MessageId::SweepsSet, context);
    }

private:
    enum class Ask : std::uint8_t {
        Height,
        DirectionStart,
        DirectionEnd,
        AxisStart,
        AxisEnd,
        Angle
    };

    void ask(Ask what) noexcept
    {
        m_ask = what;
        go(Step::Own);
    }

    Outcome byHeight(double height, Context& context)
    {
        if (std::abs(height) <= context.drawing().tolerance()) {
            context.message(MessageId::ZeroLength);
            return Outcome::Continue;
        }
        setSweep(
            [height](const RegionEntity& region) {
                return RegionSweep{.kind = SweepKind::Extrusion, .vector = height * region.normal};
            },
            context);
        return Outcome::Continue;
    }

    // By the right hand about the axis from its start to its end, as REVOLVE;
    // a negative angle about the opposite axis, a whole turn at the most.
    Outcome turn(double degrees, Context& context)
    {
        if (std::abs(degrees) <= 1e-9) {
            context.message(MessageId::ZeroLength);
            return Outcome::Continue;
        }
        const RegionSweep sweep{.kind = SweepKind::Revolution,
                                .axisPoint = m_first,
                                .axisDirection = degrees < 0.0 ? Vec3(-m_axis) : m_axis,
                                .angle =
                                    std::min(std::abs(degrees), 360.0) * std::numbers::pi / 180.0};
        setSweep([&sweep](const RegionEntity&) { return sweep; }, context);
        return Outcome::Continue;
    }

    // REQ-026-05: `make` gives the sweep of each region; those that
    // regionSweep refuses are counted by reason and stay as they were.
    void setSweep(const std::function<RegionSweep(const RegionEntity&)>& make, Context& context)
    {
        go(Step::Option);
        const Drawing& drawing = context.drawing();
        DrawingEdit edit;
        int inPlane = 0;
        int outOfPlane = 0;
        int crosses = 0;
        int failed = 0;
        for (const EntityId id : ids()) {
            const Entity* before = drawing.find(id);
            if (before == nullptr || !isRegion(*before)) {
                continue;
            }
            const auto& region = std::get<RegionEntity>(before->shape);
            Entity after = *before;
            auto& swept = std::get<RegionEntity>(after.shape);
            swept.mesh.sweep = make(region);
            swept.mesh.sweep->layers = region.mesh.sweep ? region.mesh.sweep->layers : m_layers;
            if (const auto shape = regionSweep(swept, drawing.tolerance()); !shape) {
                switch (shape.error()) {
                case SweepRefusal::DirectionInPlane:
                    ++inPlane;
                    break;
                case SweepRefusal::AxisOutOfPlane:
                    ++outOfPlane;
                    break;
                case SweepRefusal::AxisCrosses:
                    ++crosses;
                    break;
                default:
                    ++failed;
                    break;
                }
                continue;
            }
            if (swept.mesh != region.mesh) {
                edit.removed.push_back(*before);
                edit.added.push_back(std::move(after));
            }
        }
        applyStep(edit, MessageId::SweepsSet, context);
        const auto report = [&context](MessageId id, int count) {
            if (count > 0) {
                context.message(id, count);
            }
        };
        report(MessageId::SweepDirectionInPlane, inPlane);
        report(MessageId::SweepAxisOutOfPlane, outOfPlane);
        report(MessageId::SweepAxisCrosses, crosses);
        report(MessageId::InvalidInput, failed);
    }

    Ask m_ask = Ask::Height;
    LayerOptions m_layers;         // of the regions that get their first sweep
    Vec3 m_base = Vec3::Zero();    // a point of the first region, and its normal,
    Vec3 m_normal = Vec3::UnitZ(); // for a height given by a point
    Vec3 m_first = Vec3::Zero();   // the first point of the direction or of the axis
    Vec3 m_axis = Vec3::UnitX();   // Revolution, while the angle is asked
};

} // namespace

std::unique_ptr<DraftCommand> makeMeshSweepCommand()
{
    return std::make_unique<MeshSweepCommand>();
}

} // namespace fem::geom::detail
