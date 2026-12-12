// The drawing commands of feature 016 (design §5.5; REQ-016-06 to 12, 14):
// CIRCLE, ARC, ELLIPSE, RECTANG, POLYGON and SPLINE, one state machine
// each, over the constructions of construction.hpp.

#include "detail/draft_command.hpp"

#include <fem/geom/construction.hpp>
#include <fem/geom/modify.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <numbers>
#include <optional>
#include <span>
#include <string_view>
#include <utility>
#include <vector>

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
    bool typed = false; // a number typed, not a point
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

    // REQ-019-08 (design 019 §5.2): the planar entities are made in the
    // axes of the work plane, as in the XY of 016, and placed on it.
    Outcome start(std::span<const EntityId> preselected, Context& context) override
    {
        const WorkPlane plane = context.workPlane();
        m_origin = plane.origin;
        m_axes.col(0) = plane.axes.x;
        m_axes.col(1) = plane.axes.y;
        m_axes.col(2) = plane.axes.z;
        m_local = planar() && !(plane.origin == Vec3::Zero() && m_axes.isIdentity(0.0));
        return DraftCommand::start(preselected, context);
    }

    // In the WCS: the session draws the rubber band from it.
    [[nodiscard]] std::optional<Vec3> referencePoint() const final
    {
        const std::optional<Vec3> local = localReference();
        return local ? std::optional(toWorld(*local)) : std::nullopt;
    }

    Outcome feedPoint(const Vec3& point, Context& context) override
    {
        return take(nextOf(toLocal(point)), context);
    }

    Outcome feedNumber(double value, Context& context) override
    {
        if (ask() == Ask::Point) {
            return DraftCommand::feedNumber(value, context);
        }
        return take({.point = Vec3::Zero(), .value = value, .typed = true}, context);
    }

    void finish(Context& /*context*/) override {}

    [[nodiscard]] Preview preview(const std::optional<Vec3>& cursor,
                                  const Drawing& drawing) const override
    {
        Preview result = DraftCommand::preview(cursor, drawing);
        if (cursor) {
            if (auto shape = ghost(nextOf(toLocal(*cursor)), drawing.tolerance())) {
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

    // The previous point, in the axes of the work plane.
    [[nodiscard]] virtual std::optional<Vec3> localReference() const { return std::nullopt; }
    // Whether the entity lies in the work plane (SPLINE does not: its points
    // are taken as they come).
    [[nodiscard]] virtual bool planar() const { return true; }

    // A point of the WCS in the axes of the work plane, and back.
    [[nodiscard]] Vec3 toLocal(const Vec3& world) const
    {
        return m_local ? Vec3(m_axes.transpose() * (world - m_origin)) : world;
    }
    [[nodiscard]] Vec3 toWorld(const Vec3& local) const
    {
        return m_local ? Vec3(m_axes * local + m_origin) : local;
    }

    // A shape made in the axes of the work plane, on it in the WCS.
    template <typename Shape>
    [[nodiscard]] Constructed<Shape> placed(const Constructed<Shape>& shape) const
    {
        if (!shape || !m_local) {
            return shape;
        }
        return placedShape(*shape);
    }
    template <typename Shape>
    [[nodiscard]] Shape placedShape(const Shape& shape) const
    {
        if (!m_local) {
            return shape;
        }
        Similarity toPlane;
        toPlane.q = m_axes;
        toPlane.shift = m_origin;
        return std::get<Shape>(
            transformed(Entity{.id = EntityId{}, .shape = shape}, toPlane, EntityId{}).shape);
    }
    // The value a point gives at a number or angle step.
    [[nodiscard]] virtual double valueOf(const Vec3& point) const
    {
        const Vec3 d = point - localReference().value_or(point);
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
        const Entity entity = newEntity(context, *shape);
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
        return {
            .point = point, .value = ask() == Ask::Point ? 0.0 : valueOf(point), .typed = false};
    }

    Vec3 m_origin = Vec3::Zero();
    Eigen::Matrix3d m_axes = Eigen::Matrix3d::Identity(); // columns: x, y, normal
    bool m_local = false;                                 // the work plane is not the XY of the WCS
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

    [[nodiscard]] std::optional<Vec3> localReference() const override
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
            return placed(circleCenterRadius(m_a, next.value, Vec3::UnitZ(), tol));
        case Step::Diameter:
            return placed(circleCenterRadius(m_a, next.value / 2.0, Vec3::UnitZ(), tol));
        case Step::Third3:
            // In the plane of the three points (016), whatever the work plane.
            return circleThreePoints(toWorld(m_a), toWorld(m_b), toWorld(next.point), tol);
        case Step::Second2:
            return placed(circleTwoPoints(m_a, next.point, tol));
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

    [[nodiscard]] std::optional<Vec3> localReference() const override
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
            // In the plane of the three points (016), whatever the work plane.
            return arcThreePoints(toWorld(m_start), toWorld(m_second), toWorld(next.point), tol);
        case Step::EndAfterCenter:
            return placed(arcStartCenterEnd(m_start, m_center, next.point, tol));
        case Step::AngleAfterCenter:
            return placed(arcStartCenterAngle(m_start, m_center, next.value * kDegree, tol));
        case Step::ChordAfterCenter:
            return placed(arcStartCenterChord(m_start, m_center, next.value, tol));
        case Step::CenterAfterEnd:
            return placed(arcStartCenterEnd(m_start, next.point, m_end, tol));
        case Step::AngleAfterEnd:
            return placed(arcStartEndAngle(m_start, m_end, next.value * kDegree, tol));
        case Step::DirectionAfterEnd: {
            // As long as the chord, so the tolerance does not refuse it.
            const double angle = next.value * kDegree;
            const double length = std::max(1.0, (m_end - m_start).norm());
            return placed(arcStartEndDirection(
                m_start, m_end, length * Vec3(std::cos(angle), std::sin(angle), 0.0), tol));
        }
        case Step::RadiusAfterEnd:
            return placed(arcStartEndRadius(m_start, m_end, next.value, tol));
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

// REQ-016-09: by the ends of an axis and the half of the other, or by the
// center (Center); Arc asks the same, then the start and end angles from
// the major axis (design §5.4).
class EllipseCommand final : public DrawCommand
{
public:
    [[nodiscard]] Prompt prompt() const override
    {
        switch (m_step) {
        case Step::First:
            return {.id = PromptId::AxisEnd,
                    .options = m_arc ? std::vector{OptionId::Center}
                                     : std::vector{OptionId::Arc, OptionId::Center}};
        case Step::OtherEnd:
            return {.id = PromptId::OtherAxisEnd, .options = {}};
        case Step::Center:
            return {.id = PromptId::CenterPoint, .options = {}};
        case Step::AxisEnd:
            return {.id = PromptId::AxisEnd, .options = {}};
        case Step::Half:
            return {.id = PromptId::OtherHalfAxis, .options = {}};
        case Step::Start:
            return {.id = PromptId::StartAngle, .options = {}};
        case Step::End:
            return {.id = PromptId::EndAngle, .options = {}};
        }
        return {};
    }

    [[nodiscard]] std::optional<Vec3> localReference() const override
    {
        switch (m_step) {
        case Step::OtherEnd:
        case Step::AxisEnd:
            return m_a;
        case Step::Half:
            return center();
        case Step::Start:
        case Step::End:
            return m_full.center;
        case Step::First:
        case Step::Center:
            break;
        }
        return std::nullopt;
    }

    [[nodiscard]] std::optional<OptionId> optionFor(std::string_view keyword) const override
    {
        if (m_step != Step::First) {
            return std::nullopt;
        }
        if (!m_arc && (keyword == "A" || keyword == "ARC")) {
            return OptionId::Arc;
        }
        if (keyword == "C" || keyword == "CE" || keyword == "CENTER") {
            return OptionId::Center;
        }
        return std::nullopt;
    }

    Outcome option(OptionId option, Context& /*context*/) override
    {
        if (option == OptionId::Arc) {
            m_arc = true;
        } else if (option == OptionId::Center) {
            m_byCenter = true;
            m_step = Step::Center;
        }
        return Outcome::Continue;
    }

protected:
    [[nodiscard]] Ask ask() const override
    {
        switch (m_step) {
        case Step::Half:
            return Ask::Number;
        case Step::Start:
        case Step::End:
            return Ask::Angle;
        default:
            return Ask::Point;
        }
    }

    // An angle from a point: from the major axis to the ray of the point.
    [[nodiscard]] double valueOf(const Vec3& point) const override
    {
        if (ask() != Ask::Angle) {
            return DrawCommand::valueOf(point);
        }
        return polarDegrees(point - m_full.center) - polarDegrees(m_full.majorAxis);
    }

    Outcome take(const Next& next, Context& context) override
    {
        const double tol = context.drawing().tolerance();
        switch (m_step) {
        case Step::First:
        case Step::Center:
            m_a = next.point;
            m_step = m_step == Step::First ? Step::OtherEnd : Step::AxisEnd;
            return Outcome::Continue;
        case Step::OtherEnd:
        case Step::AxisEnd:
            m_b = next.point;
            m_step = Step::Half;
            return Outcome::Continue;
        case Step::Half:
            if (!m_arc) {
                return make(placed(full(next.value, tol)), MessageId::EllipseCreated, context);
            }
            if (const auto ellipse = full(next.value, tol)) {
                m_full = *ellipse;
                m_step = Step::Start;
            } else {
                context.message(messageFor(ellipse.error()));
            }
            return Outcome::Continue;
        case Step::Start:
            m_startDeg = next.value;
            m_step = Step::End;
            return Outcome::Continue;
        case Step::End:
            break;
        }
        return make(placed(arc(next.value)), MessageId::EllipseCreated, context);
    }

    [[nodiscard]] std::optional<EntityShape> ghost(const Next& next, double tol) const override
    {
        switch (m_step) {
        case Step::Half:
            return shown(placed(full(next.value, tol)));
        case Step::Start:
            return EntityShape(placedShape(m_full));
        case Step::End:
            return shown(placed(arc(next.value)));
        default:
            return std::nullopt;
        }
    }

private:
    enum class Step : std::uint8_t { First, OtherEnd, Center, AxisEnd, Half, Start, End };

    // The center of the ellipse being drawn, once its axis is known.
    [[nodiscard]] Vec3 center() const
    {
        return m_byCenter ? m_a : (m_a + Vec3(m_b.x(), m_b.y(), m_a.z())) / 2.0;
    }

    [[nodiscard]] Constructed<EllipseEntity> full(double otherHalf, double tol) const
    {
        return m_byCenter ? ellipseCenter(m_a, m_b, otherHalf, tol)
                          : ellipseAxisEnds(m_a, m_b, otherHalf, tol);
    }

    [[nodiscard]] Constructed<EllipseEntity> arc(double endDeg) const
    {
        return ellipseArc(m_full, m_startDeg * kDegree, endDeg * kDegree);
    }

    Step m_step = Step::First;
    bool m_arc = false;
    bool m_byCenter = false;
    Vec3 m_a = Vec3::Zero(); // the first axis end, or the center
    Vec3 m_b = Vec3::Zero(); // the other axis end
    EllipseEntity m_full;    // with Arc: the ellipse, before the angles
    double m_startDeg = 0.0;
};

// REQ-016-11: by two opposite corners. REQ-017-23: Fillet (FilletRadius)
// and Chamfer (ChamferFirst, ChamferSecond) at the first corner make the
// four corners, remembered in the session; a radius sets the chamfer to 0
// and a chamfer the radius. A rectangle whose corners do not all fit is
// refused (TooLarge) and the other corner asked again (design §5.5).
class RectangCommand final : public DrawCommand
{
public:
    Outcome start(std::span<const EntityId> preselected, Context& context) override
    {
        (void)DrawCommand::start(preselected, context);
        const EditDefaults& d = context.defaults();
        m_radius = d.rectangFillet;
        m_chamferFirst = d.rectangChamferFirst;
        m_chamferSecond = d.rectangChamferSecond;
        return Outcome::Continue;
    }

    [[nodiscard]] Prompt prompt() const override
    {
        switch (m_step) {
        case Step::First:
            return {.id = PromptId::FirstCorner, .options = {OptionId::Chamfer, OptionId::Fillet}};
        case Step::Radius:
            return {.id = PromptId::FilletRadius, .options = {}};
        case Step::ChamferFirst:
            return {.id = PromptId::ChamferFirst, .options = {}};
        case Step::ChamferSecond:
            return {.id = PromptId::ChamferSecond, .options = {}};
        case Step::Other:
            break;
        }
        return {.id = PromptId::OtherCorner, .options = {}};
    }

    [[nodiscard]] std::optional<Vec3> localReference() const override
    {
        return m_step == Step::Other ? m_first : std::nullopt;
    }

    [[nodiscard]] std::optional<OptionId> optionFor(std::string_view keyword) const override
    {
        if (m_step != Step::First) {
            return std::nullopt;
        }
        if (keyword == "F" || keyword == "FILLET") {
            return OptionId::Fillet;
        }
        if (keyword == "C" || keyword == "CHAMFER") {
            return OptionId::Chamfer;
        }
        return std::nullopt;
    }

    Outcome option(OptionId option, Context& /*context*/) override
    {
        if (option == OptionId::Fillet) {
            m_step = Step::Radius;
        } else if (option == OptionId::Chamfer) {
            m_step = Step::ChamferFirst;
        }
        return Outcome::Continue;
    }

    Outcome feedPoint(const Vec3& point, Context& context) override
    {
        if (ask() == Ask::Number) {
            context.message(MessageId::InvalidInput);
            return Outcome::Continue;
        }
        return DrawCommand::feedPoint(point, context);
    }

    // Enter keeps a value (the second chamfer distance: the first).
    Outcome enter(Context& context) override
    {
        switch (m_step) {
        case Step::Radius:
            setRadius(m_radius, context);
            return Outcome::Continue;
        case Step::ChamferFirst:
            m_step = Step::ChamferSecond;
            return Outcome::Continue;
        case Step::ChamferSecond:
            setChamfer(m_chamferFirst, context);
            return Outcome::Continue;
        case Step::First:
        case Step::Other:
            break;
        }
        return DrawCommand::enter(context);
    }

protected:
    [[nodiscard]] Ask ask() const override
    {
        return m_step == Step::First || m_step == Step::Other ? Ask::Point : Ask::Number;
    }

    Outcome take(const Next& next, Context& context) override
    {
        if (ask() == Ask::Number && (!std::isfinite(next.value) || next.value < 0.0)) {
            context.message(MessageId::InvalidInput);
            return Outcome::Continue;
        }
        switch (m_step) {
        case Step::First:
            m_first = next.point;
            m_step = Step::Other;
            return Outcome::Continue;
        case Step::Radius:
            setRadius(next.value, context);
            return Outcome::Continue;
        case Step::ChamferFirst:
            m_chamferFirst = next.value;
            m_step = Step::ChamferSecond;
            return Outcome::Continue;
        case Step::ChamferSecond:
            setChamfer(next.value, context);
            return Outcome::Continue;
        case Step::Other:
            break;
        }
        const double tol = context.drawing().tolerance();
        const std::optional<Vec3> first = m_first; // set with Step::Other
        if (!first) {
            return Outcome::Continue;
        }
        const auto plain = rectangle(*first, next.point, tol);
        if (!plain) {
            context.message(messageFor(plain.error()));
            return Outcome::Continue;
        }
        const auto shape = withCorners(*plain, tol);
        if (!shape) {
            context.message(MessageId::TooLarge);
            return Outcome::Continue;
        }
        const Entity entity = newEntity(context, placedShape(*shape));
        context.apply({.removed = {}, .added = {entity}});
        context.message(MessageId::RectangleCreated, 1);
        return Outcome::Finished;
    }

    [[nodiscard]] std::optional<EntityShape> ghost(const Next& next, double tol) const override
    {
        const std::optional<Vec3> first = m_first;
        if (m_step != Step::Other || !first) {
            return std::nullopt;
        }
        const auto plain = rectangle(*first, next.point, tol);
        if (!plain) {
            return std::nullopt;
        }
        auto shape = withCorners(*plain, tol);
        if (!shape) {
            return std::nullopt;
        }
        return EntityShape(placedShape(*shape));
    }

private:
    enum class Step : std::uint8_t { First, Radius, ChamferFirst, ChamferSecond, Other };

    void setRadius(double radius, Context& context)
    {
        m_radius = radius;
        m_chamferFirst = 0.0;
        m_chamferSecond = 0.0;
        remember(context);
    }

    void setChamfer(double second, Context& context)
    {
        m_chamferSecond = second;
        m_radius = 0.0;
        remember(context);
    }

    void remember(Context& context)
    {
        EditDefaults& d = context.defaults();
        d.rectangFillet = m_radius;
        d.rectangChamferFirst = m_chamferFirst;
        d.rectangChamferSecond = m_chamferSecond;
        m_step = Step::First;
    }

    // The rectangle with its corners, none when one does not fit.
    [[nodiscard]] std::optional<PolylineEntity> withCorners(const PolylineEntity& plain,
                                                            double tol) const
    {
        if (m_radius > tol) {
            CornersDone done = filletAll(plain, m_radius, tol);
            return done.tooShort > 0 ? std::nullopt : std::optional(std::move(done.polyline));
        }
        if (m_chamferFirst > tol || m_chamferSecond > tol) {
            CornersDone done =
                chamferAll(plain, {.first = m_chamferFirst, .second = m_chamferSecond}, tol);
            return done.tooShort > 0 ? std::nullopt : std::optional(std::move(done.polyline));
        }
        return plain;
    }

    Step m_step = Step::First;
    std::optional<Vec3> m_first;
    double m_radius = 0.0;
    double m_chamferFirst = 0.0;
    double m_chamferSecond = 0.0;
};

// REQ-016-12: the number of sides, then the center and the radius
// (Inscribed, the default, or Circumscribed), or Edge and its two ends.
class PolygonCommand final : public DrawCommand
{
public:
    [[nodiscard]] Prompt prompt() const override
    {
        switch (m_step) {
        case Step::Sides:
            return {.id = PromptId::SideCount, .options = {}};
        case Step::Center:
            return {.id = PromptId::PolygonCenter, .options = {OptionId::Edge}};
        case Step::Radius:
            return {.id = PromptId::PolygonRadius,
                    .options = {OptionId::Inscribed, OptionId::Circumscribed}};
        case Step::EdgeStart:
            return {.id = PromptId::EdgeStart, .options = {}};
        case Step::EdgeEnd:
            return {.id = PromptId::EdgeEnd, .options = {}};
        }
        return {};
    }

    // The number of sides is only typed.
    [[nodiscard]] bool wantsPoint() const override { return m_step != Step::Sides; }

    [[nodiscard]] std::optional<Vec3> localReference() const override
    {
        if (m_step == Step::Radius || m_step == Step::EdgeEnd) {
            return m_a;
        }
        return std::nullopt;
    }

    [[nodiscard]] std::optional<OptionId> optionFor(std::string_view keyword) const override
    {
        if (m_step == Step::Center && (keyword == "E" || keyword == "EDGE")) {
            return OptionId::Edge;
        }
        if (m_step == Step::Radius) {
            if (keyword == "I" || keyword == "INSCRIBED") {
                return OptionId::Inscribed;
            }
            if (keyword == "C" || keyword == "CIRCUMSCRIBED") {
                return OptionId::Circumscribed;
            }
        }
        return std::nullopt;
    }

    Outcome option(OptionId option, Context& /*context*/) override
    {
        if (option == OptionId::Edge) {
            m_step = Step::EdgeStart;
        } else if (option == OptionId::Inscribed) {
            m_fit = PolygonFit::Inscribed;
        } else if (option == OptionId::Circumscribed) {
            m_fit = PolygonFit::Circumscribed;
        }
        return Outcome::Continue;
    }

protected:
    [[nodiscard]] Ask ask() const override
    {
        return m_step == Step::Sides || m_step == Step::Radius ? Ask::Number : Ask::Point;
    }

    Outcome take(const Next& next, Context& context) override
    {
        switch (m_step) {
        case Step::Sides: {
            // A whole number of 3 to 1024.
            const double sides = std::round(next.value);
            if (sides != next.value || sides < kMinSides || sides > kMaxSides) {
                context.message(MessageId::BadSides);
                return Outcome::Continue;
            }
            m_sides = static_cast<int>(sides);
            m_step = Step::Center;
            return Outcome::Continue;
        }
        case Step::Center:
        case Step::EdgeStart:
            m_a = next.point;
            m_step = m_step == Step::Center ? Step::Radius : Step::EdgeEnd;
            return Outcome::Continue;
        case Step::Radius:
        case Step::EdgeEnd:
            break;
        }
        return make(build(next, context.drawing().tolerance()), MessageId::PolygonCreated, context);
    }

    [[nodiscard]] std::optional<EntityShape> ghost(const Next& next, double tol) const override
    {
        if (m_step != Step::Radius && m_step != Step::EdgeEnd) {
            return std::nullopt;
        }
        return shown(build(next, tol));
    }

private:
    enum class Step : std::uint8_t { Sides, Center, Radius, EdgeStart, EdgeEnd };

    static constexpr int kMinSides = 3;
    static constexpr int kMaxSides = 1024;

    [[nodiscard]] Constructed<PolylineEntity> build(const Next& next, double tol) const
    {
        if (m_step == Step::EdgeEnd) {
            return placed(polygonEdge(m_sides, m_a, next.point, tol));
        }
        if (!next.typed) {
            return placed(polygonCenter(m_sides, m_a, next.point, m_fit, tol));
        }
        // A typed radius: the bottom side horizontal, as AutoCAD.
        const double half = std::numbers::pi / m_sides;
        const double angle = m_fit == PolygonFit::Inscribed ? -std::numbers::pi / 2.0 + half
                                                            : -std::numbers::pi / 2.0;
        const Vec3 at = m_a + next.value * Vec3(std::cos(angle), std::sin(angle), 0.0);
        return placed(polygonCenter(m_sides, m_a, at, m_fit, tol));
    }

    Step m_step = Step::Sides;
    int m_sides = 4;
    PolygonFit m_fit = PolygonFit::Inscribed;
    Vec3 m_a = Vec3::Zero(); // the center, or the first end of the edge
};

// REQ-016-10: the points, through them (Fit, the default) or as control
// points (CV, with Degree 1 to 5, 3 by default); Undo and Close as in
// PLINE; Enter makes the open spline once there are enough points.
class SplineCommand final : public DrawCommand
{
public:
    [[nodiscard]] Prompt prompt() const override
    {
        switch (m_step) {
        case Step::Method:
            return {.id = PromptId::SplineMethod,
                    .options = {OptionId::Fit, OptionId::ControlVertices}};
        case Step::Degree:
            return {.id = PromptId::SplineDegree, .options = {}};
        case Step::Points:
            break;
        }
        if (m_points.empty()) {
            return {.id = m_fit ? PromptId::FirstFitPoint : PromptId::FirstControlPoint,
                    .options = m_fit ? std::vector{OptionId::Method}
                                     : std::vector{OptionId::Method, OptionId::Degree}};
        }
        Prompt next{.id = m_fit ? PromptId::NextFitPoint : PromptId::NextControlPoint,
                    .options = {OptionId::Undo}};
        if (m_points.size() >= closeCount()) {
            next.options.push_back(OptionId::Close);
        }
        return next;
    }

    [[nodiscard]] InputKind inputKind() const override
    {
        return m_step == Step::Method ? InputKind::Text : DrawCommand::inputKind();
    }

    [[nodiscard]] bool wantsPoint() const override { return m_step == Step::Points; }

protected:
    // REQ-019-08 (design 019 §5.2): the points of a spline are taken as
    // they come.
    [[nodiscard]] bool planar() const override { return false; }

public:
    [[nodiscard]] std::optional<Vec3> localReference() const override
    {
        if (m_step != Step::Points || m_points.empty()) {
            return std::nullopt;
        }
        return m_points.back();
    }

    [[nodiscard]] std::optional<OptionId> optionFor(std::string_view keyword) const override
    {
        switch (m_step) {
        case Step::Method:
            if (keyword == "F" || keyword == "FIT") {
                return OptionId::Fit;
            }
            return keyword == "CV" ? std::optional(OptionId::ControlVertices) : std::nullopt;
        case Step::Degree:
            return std::nullopt;
        case Step::Points:
            break;
        }
        if (m_points.empty()) {
            if (keyword == "M" || keyword == "METHOD") {
                return OptionId::Method;
            }
            return !m_fit && (keyword == "D" || keyword == "DEGREE")
                       ? std::optional(OptionId::Degree)
                       : std::nullopt;
        }
        if (keyword == "U" || keyword == "UNDO") {
            return OptionId::Undo;
        }
        return keyword == "C" || keyword == "CLOSE" ? std::optional(OptionId::Close) : std::nullopt;
    }

    Outcome option(OptionId option, Context& context) override
    {
        switch (option) {
        case OptionId::Method:
            m_step = Step::Method;
            break;
        case OptionId::Fit:
        case OptionId::ControlVertices:
            m_fit = option == OptionId::Fit;
            m_step = Step::Points;
            break;
        case OptionId::Degree:
            m_step = Step::Degree;
            break;
        case OptionId::Undo:
            m_points.pop_back();
            break;
        case OptionId::Close:
            return make(build(m_points, true, context.drawing().tolerance()),
                        MessageId::SplineCreated, context);
        default:
            break;
        }
        return Outcome::Continue;
    }

    // Enter: the open spline. Without points it only ends the command; with
    // too few it says so and waits.
    Outcome enter(Context& context) override
    {
        if (m_step != Step::Points) {
            m_step = Step::Points;
            return Outcome::Continue;
        }
        if (m_points.empty()) {
            return Outcome::Finished;
        }
        return make(build(m_points, false, context.drawing().tolerance()), MessageId::SplineCreated,
                    context);
    }

    [[nodiscard]] Preview preview(const std::optional<Vec3>& cursor,
                                  const Drawing& drawing) const override
    {
        Preview result = DrawCommand::preview(cursor, drawing); // the rubber band
        if (m_step != Step::Points || m_points.empty() || !cursor) {
            return result;
        }
        std::vector<Vec3> points = m_points;
        points.push_back(*cursor);
        if (!m_fit) {
            // The control polygon.
            result.ghosts.push_back(
                {.id = EntityId{}, .shape = PolylineEntity{.vertices = points, .closed = false}});
        }
        if (auto spline = shown(build(points, false, drawing.tolerance()))) {
            result.ghosts.push_back({.id = EntityId{}, .shape = std::move(*spline)});
        }
        return result;
    }

protected:
    [[nodiscard]] Ask ask() const override
    {
        return m_step == Step::Degree ? Ask::Number : Ask::Point;
    }

    Outcome take(const Next& next, Context& context) override
    {
        if (m_step == Step::Degree) {
            const double degree = std::round(next.value);
            if (degree != next.value || degree < 1.0 || degree > kMaxDegree) {
                context.message(MessageId::InvalidInput);
                return Outcome::Continue;
            }
            m_degree = static_cast<int>(degree);
            m_step = Step::Points;
            return Outcome::Continue;
        }
        // A fit point on the last one makes no spline: it is refused now.
        const double tol = context.drawing().tolerance();
        if (m_fit && !m_points.empty()) {
            const Vec3 d = next.point - m_points.back();
            if (!(std::hypot(d.x(), d.y()) > tol)) {
                context.message(MessageId::Coincident);
                return Outcome::Continue;
            }
        }
        m_points.push_back(next.point);
        return Outcome::Continue;
    }

    [[nodiscard]] std::optional<EntityShape> ghost(const Next& /*next*/,
                                                   double /*tol*/) const override
    {
        return std::nullopt; // the preview is built above
    }

private:
    enum class Step : std::uint8_t { Points, Method, Degree };

    static constexpr int kMaxDegree = 5;

    // The points that Close needs: three through points, or degree + 1
    // control points.
    [[nodiscard]] std::size_t closeCount() const
    {
        return m_fit ? 3 : static_cast<std::size_t>(m_degree) + 1;
    }

    [[nodiscard]] Constructed<SplineEntity> build(const std::vector<Vec3>& points, bool closed,
                                                  double tol) const
    {
        return m_fit ? splineThroughPoints(points, closed, tol)
                     : splineControlPoints(points, m_degree, closed, tol);
    }

    Step m_step = Step::Points;
    bool m_fit = true;
    int m_degree = 3;
    std::vector<Vec3> m_points;
};

} // namespace

std::unique_ptr<DraftCommand> makeDrawCommand(CommandName name)
{
    switch (name) {
    case CommandName::Circle:
        return std::make_unique<CircleCommand>();
    case CommandName::Arc:
        return std::make_unique<ArcCommand>();
    case CommandName::Ellipse:
        return std::make_unique<EllipseCommand>();
    case CommandName::Rectang:
        return std::make_unique<RectangCommand>();
    case CommandName::Polygon:
        return std::make_unique<PolygonCommand>();
    case CommandName::Spline:
        return std::make_unique<SplineCommand>();
    default:
        return nullptr;
    }
}

} // namespace fem::geom::detail
