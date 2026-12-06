// The drawing commands of feature 016 (design §5.5; REQ-016-06, 07, 08,
// 14): CIRCLE and ARC, one state machine each, over the constructions of
// construction.hpp.

#include "detail/draft_command.hpp"

#include <fem/geom/construction.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <memory>
#include <numbers>
#include <optional>
#include <string_view>
#include <utility>

namespace fem::geom::detail {

MessageId messageFor(ConstructionError error) noexcept
{
    switch (error) {
    case ConstructionError::ZeroLength:
        return MessageId::ZeroLength;
    case ConstructionError::Collinear:
        return MessageId::Collinear;
    case ConstructionError::Coincident:
        return MessageId::Coincident;
    case ConstructionError::BadRatio:
        return MessageId::BadRatio;
    case ConstructionError::TooFewPoints:
        return MessageId::TooFewPoints;
    case ConstructionError::OutOfPlane:
        return MessageId::OutOfPlane;
    case ConstructionError::BadSides:
        return MessageId::BadSides;
    case ConstructionError::BadAngle:
        return MessageId::BadAngle;
    }
    return MessageId::InvalidInput;
}

namespace {

constexpr double kDegree = std::numbers::pi / 180.0;

// What a step asks for.
enum class Ask : std::uint8_t { Point, Number, Angle };

// The input of a step: the point given (or the cursor, for the preview), and
// the value of a number or angle step (degrees), typed or taken from the
// point.
struct Next
{
    Vec3 point = Vec3::Zero();
    double value = 0.0;
};

// The polar angle of `v` in the XY plane, in degrees.
double polarDegrees(const Vec3& v)
{
    return std::atan2(v.y(), v.x()) / kDegree;
}

// What CIRCLE and ARC share. Each step asks for a point, a number or an
// angle. A point at a number step gives its distance to the reference point
// in the XY plane, and at an angle step the polar angle from it (design
// §5.5). The step that completes the entity makes it, or says why it cannot
// and stays; the preview is that entity with the cursor as the input.
class DrawCommand : public DraftCommand
{
public:
    [[nodiscard]] InputKind inputKind() const override
    {
        switch (ask()) {
        case Ask::Number:
            return InputKind::Number;
        case Ask::Angle:
            return InputKind::Angle;
        case Ask::Point:
            break;
        }
        return referencePoint() ? InputKind::PointFromPrevious : InputKind::Point;
    }

    [[nodiscard]] bool wantsPoint() const override { return true; }

    Outcome feedPoint(const Vec3& point, Context& context) override
    {
        return take(nextOf(point), context);
    }

    Outcome feedNumber(double value, Context& context) override
    {
        if (ask() == Ask::Point) {
            return DraftCommand::feedNumber(value, context);
        }
        return take({.point = Vec3::Zero(), .value = value}, context);
    }

    void finish(Context& /*context*/) override {}

    [[nodiscard]] Preview preview(const std::optional<Vec3>& cursor,
                                  const Drawing& drawing) const override
    {
        Preview result = DraftCommand::preview(cursor, drawing);
        if (cursor) {
            if (auto shape = ghost(nextOf(*cursor), drawing.tolerance())) {
                result.ghosts.push_back({.id = EntityId{}, .shape = std::move(*shape)});
            }
        }
        return result;
    }

protected:
    [[nodiscard]] virtual Ask ask() const = 0;
    [[nodiscard]] virtual Outcome take(const Next& next, Context& context) = 0;
    // The entity `next` would make at this step: none when the step does
    // not complete it or the construction is refused.
    [[nodiscard]] virtual std::optional<EntityShape> ghost(const Next& next, double tol) const = 0;

    // The value a point gives at a number or angle step.
    [[nodiscard]] virtual double valueOf(const Vec3& point) const
    {
        const Vec3 d = point - referencePoint().value_or(point);
        return ask() == Ask::Number ? std::hypot(d.x(), d.y()) : polarDegrees(d);
    }

    // Adds the entity made, or says why it was refused and goes on.
    template <typename Shape>
    static Outcome make(const Constructed<Shape>& shape, MessageId made, Context& context)
    {
        if (!shape) {
            context.message(messageFor(shape.error()));
            return Outcome::Continue;
        }
        const Entity entity{.id = context.drawing().nextId(), .shape = *shape};
        context.apply({.removed = {}, .added = {entity}});
        context.message(made, 1);
        return Outcome::Finished;
    }

    template <typename Shape>
    static std::optional<EntityShape> shown(const Constructed<Shape>& shape)
    {
        if (!shape) {
            return std::nullopt;
        }
        return EntityShape(*shape);
    }

private:
    [[nodiscard]] Next nextOf(const Vec3& point) const
    {
        return {.point = point, .value = ask() == Ask::Point ? 0.0 : valueOf(point)};
    }
};

// REQ-016-07: center and radius (or Diameter), 3P and 2P.
class CircleCommand final : public DrawCommand
{
public:
    [[nodiscard]] Prompt prompt() const override
    {
        switch (m_step) {
        case Step::Center:
            return {.id = PromptId::CenterPoint,
                    .options = {OptionId::ThreePoint, OptionId::TwoPoint}};
        case Step::Radius:
            return {.id = PromptId::Radius, .options = {OptionId::Diameter}};
        case Step::Diameter:
            return {.id = PromptId::Diameter, .options = {}};
        case Step::First3:
            return {.id = PromptId::FirstCirclePoint, .options = {}};
        case Step::Second3:
            return {.id = PromptId::SecondCirclePoint, .options = {}};
        case Step::Third3:
            return {.id = PromptId::ThirdCirclePoint, .options = {}};
        case Step::First2:
            return {.id = PromptId::FirstDiameterPoint, .options = {}};
        case Step::Second2:
            return {.id = PromptId::SecondDiameterPoint, .options = {}};
        }
        return {};
    }

    [[nodiscard]] std::optional<Vec3> referencePoint() const override
    {
        switch (m_step) {
        case Step::Radius:
        case Step::Diameter:
        case Step::Second3:
        case Step::Second2:
            return m_a;
        case Step::Third3:
            return m_b;
        case Step::Center:
        case Step::First3:
        case Step::First2:
            break;
        }
        return std::nullopt;
    }

    [[nodiscard]] std::optional<OptionId> optionFor(std::string_view keyword) const override
    {
        if (m_step == Step::Center) {
            if (keyword == "3P") {
                return OptionId::ThreePoint;
            }
            if (keyword == "2P") {
                return OptionId::TwoPoint;
            }
        }
        if (m_step == Step::Radius && (keyword == "D" || keyword == "DIAMETER")) {
            return OptionId::Diameter;
        }
        return std::nullopt;
    }

    Outcome option(OptionId option, Context& /*context*/) override
    {
        if (option == OptionId::ThreePoint) {
            m_step = Step::First3;
        } else if (option == OptionId::TwoPoint) {
            m_step = Step::First2;
        } else if (option == OptionId::Diameter) {
            m_step = Step::Diameter;
        }
        return Outcome::Continue;
    }

protected:
    [[nodiscard]] Ask ask() const override
    {
        return m_step == Step::Radius || m_step == Step::Diameter ? Ask::Number : Ask::Point;
    }

    Outcome take(const Next& next, Context& context) override
    {
        switch (m_step) {
        case Step::Center:
            m_a = next.point;
            m_step = Step::Radius;
            return Outcome::Continue;
        case Step::First3:
            m_a = next.point;
            m_step = Step::Second3;
            return Outcome::Continue;
        case Step::Second3:
            m_b = next.point;
            m_step = Step::Third3;
            return Outcome::Continue;
        case Step::First2:
            m_a = next.point;
            m_step = Step::Second2;
            return Outcome::Continue;
        case Step::Radius:
        case Step::Diameter:
        case Step::Third3:
        case Step::Second2:
            break;
        }
        return make(build(next, context.drawing().tolerance()), MessageId::CirclesCreated, context);
    }

    [[nodiscard]] std::optional<EntityShape> ghost(const Next& next, double tol) const override
    {
        return completes() ? shown(build(next, tol)) : std::nullopt;
    }

private:
    enum class Step : std::uint8_t {
        Center,
        Radius,
        Diameter,
        First3,
        Second3,
        Third3,
        First2,
        Second2
    };

    [[nodiscard]] bool completes() const
    {
        return m_step == Step::Radius || m_step == Step::Diameter || m_step == Step::Third3 ||
               m_step == Step::Second2;
    }

    // The circle of a final step.
    [[nodiscard]] Constructed<CircleEntity> build(const Next& next, double tol) const
    {
        switch (m_step) {
        case Step::Radius:
            return circleCenterRadius(m_a, next.value, Vec3::UnitZ(), tol);
        case Step::Diameter:
            return circleCenterRadius(m_a, next.value / 2.0, Vec3::UnitZ(), tol);
        case Step::Third3:
            return circleThreePoints(m_a, m_b, next.point, tol);
        case Step::Second2:
            return circleTwoPoints(m_a, next.point, tol);
        case Step::Center:
        case Step::First3:
        case Step::Second3:
        case Step::First2:
            break;
        }
        return tl::unexpected(ConstructionError::ZeroLength);
    }

    Step m_step = Step::Center;
    Vec3 m_a = Vec3::Zero(); // the center, or the first point
    Vec3 m_b = Vec3::Zero(); // the second point of 3P
};

// REQ-016-08: three points; start, center and end, angle or chord length;
// center, start and end; start, end and center, angle, direction or radius.
class ArcCommand final : public DrawCommand
{
public:
    [[nodiscard]] Prompt prompt() const override
    {
        switch (m_step) {
        case Step::Start:
            return {.id = PromptId::ArcStart, .options = {OptionId::Center}};
        case Step::Second:
            return {.id = PromptId::ArcSecond, .options = {OptionId::Center, OptionId::End}};
        case Step::End3:
        case Step::EndAfterStart:
            return {.id = PromptId::ArcEnd, .options = {}};
        case Step::CenterAfterStart:
        case Step::CenterFirst:
            return {.id = PromptId::ArcCenter, .options = {}};
        case Step::EndAfterCenter:
            return {.id = PromptId::ArcEnd, .options = {OptionId::Angle, OptionId::Length}};
        case Step::AngleAfterCenter:
        case Step::AngleAfterEnd:
            return {.id = PromptId::IncludedAngle, .options = {}};
        case Step::ChordAfterCenter:
            return {.id = PromptId::ChordLength, .options = {}};
        case Step::StartAfterCenter:
            return {.id = PromptId::ArcStart, .options = {}};
        case Step::CenterAfterEnd:
            return {.id = PromptId::ArcCenter,
                    .options = {OptionId::Angle, OptionId::Direction, OptionId::Radius}};
        case Step::DirectionAfterEnd:
            return {.id = PromptId::TangentDirection, .options = {}};
        case Step::RadiusAfterEnd:
            return {.id = PromptId::ArcRadius, .options = {}};
        }
        return {};
    }

    [[nodiscard]] std::optional<Vec3> referencePoint() const override
    {
        switch (m_step) {
        case Step::Second:
        case Step::CenterAfterStart:
        case Step::ChordAfterCenter:
        case Step::EndAfterStart:
        case Step::AngleAfterEnd:
        case Step::DirectionAfterEnd:
            return m_start;
        case Step::End3:
            return m_second;
        case Step::EndAfterCenter:
        case Step::AngleAfterCenter:
        case Step::StartAfterCenter:
            return m_center;
        case Step::CenterAfterEnd:
        case Step::RadiusAfterEnd:
            return m_end;
        case Step::Start:
        case Step::CenterFirst:
            break;
        }
        return std::nullopt;
    }

    [[nodiscard]] std::optional<OptionId> optionFor(std::string_view keyword) const override
    {
        const bool center = keyword == "C" || keyword == "CE" || keyword == "CENTER";
        const bool angle = keyword == "A" || keyword == "ANGLE";
        switch (m_step) {
        case Step::Start:
            return center ? std::optional(OptionId::Center) : std::nullopt;
        case Step::Second:
            if (center) {
                return OptionId::Center;
            }
            return keyword == "E" || keyword == "END" ? std::optional(OptionId::End) : std::nullopt;
        case Step::EndAfterCenter:
            if (angle) {
                return OptionId::Angle;
            }
            return keyword == "L" || keyword == "LENGTH" ? std::optional(OptionId::Length)
                                                         : std::nullopt;
        case Step::CenterAfterEnd:
            if (angle) {
                return OptionId::Angle;
            }
            if (keyword == "D" || keyword == "DIRECTION") {
                return OptionId::Direction;
            }
            return keyword == "R" || keyword == "RADIUS" ? std::optional(OptionId::Radius)
                                                         : std::nullopt;
        default:
            return std::nullopt;
        }
    }

    Outcome option(OptionId option, Context& /*context*/) override
    {
        switch (option) {
        case OptionId::Center:
            m_step = m_step == Step::Start ? Step::CenterFirst : Step::CenterAfterStart;
            break;
        case OptionId::End:
            m_step = Step::EndAfterStart;
            break;
        case OptionId::Angle:
            m_step = m_step == Step::EndAfterCenter ? Step::AngleAfterCenter : Step::AngleAfterEnd;
            break;
        case OptionId::Length:
            m_step = Step::ChordAfterCenter;
            break;
        case OptionId::Direction:
            m_step = Step::DirectionAfterEnd;
            break;
        case OptionId::Radius:
            m_step = Step::RadiusAfterEnd;
            break;
        default:
            break;
        }
        return Outcome::Continue;
    }

protected:
    [[nodiscard]] Ask ask() const override
    {
        switch (m_step) {
        case Step::AngleAfterCenter:
        case Step::AngleAfterEnd:
        case Step::DirectionAfterEnd:
            return Ask::Angle;
        case Step::ChordAfterCenter:
        case Step::RadiusAfterEnd:
            return Ask::Number;
        default:
            return Ask::Point;
        }
    }

    // The included angle after the center, from a point: from the ray of
    // the start to the ray of the point, counterclockwise in [0, 360), so
    // the arc ends on the ray of the cursor.
    [[nodiscard]] double valueOf(const Vec3& point) const override
    {
        if (m_step != Step::AngleAfterCenter) {
            return DrawCommand::valueOf(point);
        }
        const double turn = polarDegrees(point - m_center) - polarDegrees(m_start - m_center);
        return turn < 0.0 ? turn + 360.0 : turn;
    }

    Outcome take(const Next& next, Context& context) override
    {
        switch (m_step) {
        case Step::Start:
            m_start = next.point;
            m_step = Step::Second;
            return Outcome::Continue;
        case Step::Second:
            m_second = next.point;
            m_step = Step::End3;
            return Outcome::Continue;
        case Step::CenterAfterStart:
            m_center = next.point;
            m_step = Step::EndAfterCenter;
            return Outcome::Continue;
        case Step::CenterFirst:
            m_center = next.point;
            m_step = Step::StartAfterCenter;
            return Outcome::Continue;
        case Step::StartAfterCenter:
            m_start = next.point;
            m_step = Step::EndAfterCenter;
            return Outcome::Continue;
        case Step::EndAfterStart:
            m_end = next.point;
            m_step = Step::CenterAfterEnd;
            return Outcome::Continue;
        default:
            break;
        }
        return make(build(next, context.drawing().tolerance()), MessageId::ArcCreated, context);
    }

    [[nodiscard]] std::optional<EntityShape> ghost(const Next& next, double tol) const override
    {
        return completes() ? shown(build(next, tol)) : std::nullopt;
    }

private:
    enum class Step : std::uint8_t {
        Start,
        Second,            // three points
        End3,              //
        CenterAfterStart,  // start, center, then end, angle or chord
        EndAfterCenter,    //
        AngleAfterCenter,  //
        ChordAfterCenter,  //
        CenterFirst,       // center, start, then as above
        StartAfterCenter,  //
        EndAfterStart,     // start, end, then center, angle, direction or radius
        CenterAfterEnd,    //
        AngleAfterEnd,     //
        DirectionAfterEnd, //
        RadiusAfterEnd,    //
    };

    [[nodiscard]] bool completes() const
    {
        switch (m_step) {
        case Step::Start:
        case Step::Second:
        case Step::CenterAfterStart:
        case Step::CenterFirst:
        case Step::StartAfterCenter:
        case Step::EndAfterStart:
            return false;
        default:
            return true;
        }
    }

    // The arc of a final step.
    [[nodiscard]] Constructed<ArcEntity> build(const Next& next, double tol) const
    {
        switch (m_step) {
        case Step::End3:
            return arcThreePoints(m_start, m_second, next.point, tol);
        case Step::EndAfterCenter:
            return arcStartCenterEnd(m_start, m_center, next.point, tol);
        case Step::AngleAfterCenter:
            return arcStartCenterAngle(m_start, m_center, next.value * kDegree, tol);
        case Step::ChordAfterCenter:
            return arcStartCenterChord(m_start, m_center, next.value, tol);
        case Step::CenterAfterEnd:
            return arcStartCenterEnd(m_start, next.point, m_end, tol);
        case Step::AngleAfterEnd:
            return arcStartEndAngle(m_start, m_end, next.value * kDegree, tol);
        case Step::DirectionAfterEnd: {
            // As long as the chord, so the tolerance does not refuse it.
            const double angle = next.value * kDegree;
            const double length = std::max(1.0, (m_end - m_start).norm());
            return arcStartEndDirection(m_start, m_end,
                                        length * Vec3(std::cos(angle), std::sin(angle), 0.0), tol);
        }
        case Step::RadiusAfterEnd:
            return arcStartEndRadius(m_start, m_end, next.value, tol);
        default:
            return tl::unexpected(ConstructionError::ZeroLength);
        }
    }

    Step m_step = Step::Start;
    Vec3 m_start = Vec3::Zero();
    Vec3 m_second = Vec3::Zero();
    Vec3 m_center = Vec3::Zero();
    Vec3 m_end = Vec3::Zero();
};

} // namespace

std::unique_ptr<DraftCommand> makeDrawCommand(CommandName name)
{
    switch (name) {
    case CommandName::Circle:
        return std::make_unique<CircleCommand>();
    case CommandName::Arc:
        return std::make_unique<ArcCommand>();
    default:
        return nullptr;
    }
}

} // namespace fem::geom::detail
