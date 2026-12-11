// Feature 018 (design §5.6; REQ-018-01 to 05): DIST, MEASUREGEOM and AREA.
// They change nothing in the drawing: what they measure goes out in the
// messages, as numbers that the application formats.

#include "detail/draft_command.hpp"

#include <fem/geom/curve.hpp>
#include <fem/geom/curve_algorithms.hpp>
#include <fem/geom/measure.hpp>
#include <fem/geom/modify.hpp>

#include <cstdint>
#include <memory>
#include <numbers>
#include <optional>
#include <string_view>
#include <variant>
#include <vector>

namespace fem::geom::detail {

namespace {

constexpr double kDegrees = 180.0 / std::numbers::pi;

MessageId messageOf(MeasureError error)
{
    switch (error) {
    case MeasureError::NotPlanar:
        return MessageId::NotPlanar;
    case MeasureError::NoArea:
        return MessageId::NoArea;
    case MeasureError::Parallel:
        return MessageId::Parallel;
    case MeasureError::NotACurve:
        break;
    }
    return MessageId::NotACurve;
}

// The parts of a measurement, one at a time: what each asks and takes. The
// commands put them together (DIST is only Distance; AREA only Area;
// MEASUREGEOM all four, from its options).
enum class Part : std::uint8_t { Distance, Radius, Angle, Area };

// The state of one measurement; done() when it has said its numbers.
class Measurement
{
public:
    explicit Measurement(Part part)
    {
        switch (part) {
        case Part::Distance:
            m_step = Step::First;
            break;
        case Part::Radius:
            m_step = Step::ArcOrCircle;
            break;
        case Part::Angle:
            m_step = Step::ArcLineOrVertex;
            break;
        case Part::Area:
            m_step = Step::AreaFirst;
            break;
        }
    }

    [[nodiscard]] bool done() const noexcept { return m_step == Step::Done; }

    [[nodiscard]] Prompt prompt() const
    {
        switch (m_step) {
        case Step::First:
            return {.id = PromptId::FirstPoint, .options = {}};
        case Step::Second:
            return {.id = PromptId::SecondPoint, .options = {}};
        case Step::ArcOrCircle:
            return {.id = PromptId::SelectArcOrCircle, .options = {}};
        case Step::ArcLineOrVertex:
            return {.id = PromptId::SelectArcLineOrVertex, .options = {}};
        case Step::SecondLine:
            return {.id = PromptId::SecondLine, .options = {}};
        case Step::Vertex:
            return {.id = PromptId::AngleVertex, .options = {}};
        case Step::VertexFirst:
            return {.id = PromptId::AngleFirstEnd, .options = {}};
        case Step::VertexSecond:
            return {.id = PromptId::AngleSecondEnd, .options = {}};
        case Step::AreaFirst: {
            std::vector<OptionId> options{OptionId::Object};
            if (m_mode != Mode::Add) {
                options.push_back(OptionId::AddArea);
            }
            if (m_mode != Mode::Subtract) {
                options.push_back(OptionId::SubtractArea);
            }
            if (m_mode != Mode::Plain) {
                options.push_back(OptionId::Exit);
            }
            return {.id = PromptId::AreaFirstCorner, .options = options};
        }
        case Step::AreaNext:
            return {.id = PromptId::AreaNextCorner, .options = {}};
        case Step::AreaObject:
            return {.id = PromptId::AreaObject, .options = {}};
        case Step::Done:
            break;
        }
        return {.id = PromptId::Command, .options = {}};
    }

    [[nodiscard]] InputKind inputKind() const
    {
        switch (m_step) {
        case Step::Second:
        case Step::VertexFirst:
        case Step::VertexSecond:
        case Step::AreaNext:
            return InputKind::PointFromPrevious;
        case Step::ArcOrCircle:
        case Step::ArcLineOrVertex:
        case Step::SecondLine:
        case Step::AreaObject:
            return InputKind::Pick;
        default:
            return InputKind::Point;
        }
    }

    [[nodiscard]] bool wantsPoint() const { return inputKind() != InputKind::Pick && !done(); }

    [[nodiscard]] std::optional<Vec3> referencePoint() const
    {
        switch (m_step) {
        case Step::Second:
            return m_first;
        case Step::VertexFirst:
        case Step::VertexSecond:
            return m_vertex;
        case Step::AreaNext:
            return m_points.empty() ? std::nullopt : std::optional{m_points.back()};
        default:
            return std::nullopt;
        }
    }

    [[nodiscard]] std::optional<OptionId> optionFor(std::string_view keyword) const
    {
        if (m_step != Step::AreaFirst) {
            return std::nullopt;
        }
        if (keyword == "O" || keyword == "OBJECT") {
            return OptionId::Object;
        }
        if (m_mode != Mode::Add && (keyword == "A" || keyword == "ADD")) {
            return OptionId::AddArea;
        }
        if (m_mode != Mode::Subtract && (keyword == "S" || keyword == "SUBTRACT")) {
            return OptionId::SubtractArea;
        }
        if (m_mode != Mode::Plain && (keyword == "X" || keyword == "EXIT")) {
            return OptionId::Exit;
        }
        return std::nullopt;
    }

    void option(OptionId option)
    {
        switch (option) {
        case OptionId::Object:
            m_step = Step::AreaObject;
            break;
        case OptionId::AddArea:
            m_mode = Mode::Add;
            break;
        case OptionId::SubtractArea:
            m_mode = Mode::Subtract;
            break;
        case OptionId::Exit:
            m_step = Step::Done;
            break;
        default:
            break;
        }
    }

    void enter(Context& context)
    {
        switch (m_step) {
        case Step::ArcLineOrVertex:
            m_step = Step::Vertex;
            return;
        case Step::AreaFirst:
            // Enter is Object at the start, and the end in Add or Subtract.
            m_step = m_mode == Mode::Plain ? Step::AreaObject : Step::Done;
            return;
        case Step::AreaNext:
            closePolygon(context);
            return;
        default:
            m_step = Step::Done;
            return;
        }
    }

    void feedPoint(const Vec3& point, Context& context)
    {
        switch (m_step) {
        case Step::First:
            m_first = point;
            m_step = Step::Second;
            return;
        case Step::Second: {
            const DistanceReport r = distanceBetween(m_first.value_or(point), point);
            context.report(
                MessageId::DistanceMeasured,
                {r.distance, r.dx, r.dy, r.dz, r.angleInXY * kDegrees, r.angleFromXY * kDegrees});
            m_step = Step::Done;
            return;
        }
        case Step::Vertex:
            m_vertex = point;
            m_step = Step::VertexFirst;
            return;
        case Step::VertexFirst:
            m_first = point;
            m_step = Step::VertexSecond;
            return;
        case Step::VertexSecond: {
            const auto angle = angleAt(m_vertex.value_or(point), m_first.value_or(point), point);
            if (!angle) {
                context.message(MessageId::ZeroLength);
                return;
            }
            context.report(MessageId::AngleMeasured, {*angle * kDegrees});
            m_step = Step::Done;
            return;
        }
        case Step::AreaFirst:
            m_points = {point};
            m_step = Step::AreaNext;
            return;
        case Step::AreaNext:
            m_points.push_back(point);
            return;
        default:
            return;
        }
    }

    void feedPick(EntityId id, const Ray& ray, Context& context)
    {
        const Drawing& drawing = context.drawing();
        const Entity* entity = drawing.find(id);
        if (entity == nullptr) {
            return;
        }
        const Vec3 near = pickedPoint(*entity, ray, drawing.tolerance());
        switch (m_step) {
        case Step::ArcOrCircle: {
            const auto radius = radiusAt(*entity, near);
            if (!radius) {
                context.message(messageOf(radius.error()));
                return;
            }
            context.report(MessageId::RadiusMeasured, {*radius, 2.0 * *radius});
            m_step = Step::Done;
            return;
        }
        case Step::ArcLineOrVertex: {
            if (straightPieceAt(*entity, near)) {
                m_firstLine = *entity;
                m_firstNear = near;
                m_step = Step::SecondLine;
                return;
            }
            const auto angle = angleOf(*entity);
            if (!angle) {
                context.message(messageOf(angle.error()));
                return;
            }
            context.report(MessageId::AngleMeasured, {*angle * kDegrees});
            m_step = Step::Done;
            return;
        }
        case Step::SecondLine: {
            const auto a = straightPieceAt(m_firstLine, m_firstNear);
            const auto b = straightPieceAt(*entity, near);
            if (!a || !b) {
                context.message(MessageId::NotACurve);
                return;
            }
            const Entity la{.id = {}, .shape = LineEntity{.start = a->first, .end = a->second}};
            const Entity lb{.id = {}, .shape = LineEntity{.start = b->first, .end = b->second}};
            // The angle of the sector between the arms that were picked.
            const auto angle = angleBetween(la, lb, (m_firstNear + near) / 2.0);
            if (!angle) {
                context.message(messageOf(angle.error()));
                return;
            }
            context.report(MessageId::AngleMeasured, {*angle * kDegrees});
            m_step = Step::Done;
            return;
        }
        case Step::AreaObject: {
            const auto area = areaOf(*entity);
            if (!area) {
                context.message(messageOf(area.error()));
                return;
            }
            say(*area, context);
            return;
        }
        default:
            return;
        }
    }

    [[nodiscard]] Preview preview(const std::optional<Vec3>& cursor) const
    {
        Preview result;
        const auto reference = referencePoint();
        if (cursor && reference) {
            result.rubberBand = std::make_pair(*reference, *cursor);
        }
        if (m_step == Step::AreaNext && m_points.size() >= 2) {
            PolylineEntity outline{.vertices = m_points, .closed = true};
            if (cursor) {
                outline.vertices.push_back(*cursor);
            }
            result.ghosts.push_back({.id = {}, .shape = outline});
        }
        return result;
    }

private:
    enum class Step : std::uint8_t {
        First,
        Second,
        ArcOrCircle,
        ArcLineOrVertex,
        SecondLine,
        Vertex,
        VertexFirst,
        VertexSecond,
        AreaFirst,
        AreaNext,
        AreaObject,
        Done,
    };
    enum class Mode : std::uint8_t { Plain, Add, Subtract };

    void closePolygon(Context& context)
    {
        const auto area = areaOf(m_points);
        m_points.clear();
        if (!area) {
            context.message(messageOf(area.error()));
            m_step = Step::AreaFirst;
            return;
        }
        say(*area, context);
    }

    // REQ-018-03, 04: the area and the perimeter, and in Add or Subtract
    // the total; then the next area, or the end.
    void say(const AreaReport& area, Context& context)
    {
        if (area.closedByChord) {
            context.message(MessageId::ClosedByChord);
        }
        context.report(MessageId::AreaMeasured, {area.area, area.perimeter});
        if (m_mode == Mode::Plain) {
            m_step = Step::Done;
            return;
        }
        m_total += m_mode == Mode::Subtract ? -area.area : area.area;
        context.report(MessageId::AreaTotal, {m_total});
        m_step = Step::AreaFirst;
    }

    Step m_step = Step::Done;
    Mode m_mode = Mode::Plain;
    std::optional<Vec3> m_first;
    std::optional<Vec3> m_vertex;
    Entity m_firstLine{};
    Vec3 m_firstNear = Vec3::Zero();
    std::vector<Vec3> m_points;
    double m_total = 0.0;
};

// REQ-018-01, 03: DIST and AREA, one part each. DIST ends with its
// measurement; AREA too, unless it is adding or subtracting.
class SingleMeasureCommand final : public DraftCommand
{
public:
    explicit SingleMeasureCommand(Part part)
        : m_measurement(part)
    {}

    [[nodiscard]] Prompt prompt() const override { return m_measurement.prompt(); }
    [[nodiscard]] InputKind inputKind() const override { return m_measurement.inputKind(); }
    [[nodiscard]] bool wantsPoint() const override { return m_measurement.wantsPoint(); }
    [[nodiscard]] std::optional<Vec3> referencePoint() const override
    {
        return m_measurement.referencePoint();
    }
    [[nodiscard]] std::optional<OptionId> optionFor(std::string_view keyword) const override
    {
        return m_measurement.optionFor(keyword);
    }
    Outcome option(OptionId option, Context& /*context*/) override
    {
        m_measurement.option(option);
        return settled();
    }
    Outcome enter(Context& context) override
    {
        m_measurement.enter(context);
        return settled();
    }
    Outcome feedPoint(const Vec3& point, Context& context) override
    {
        m_measurement.feedPoint(point, context);
        return settled();
    }
    Outcome feedPick(EntityId entity, const Ray& ray, Context& context) override
    {
        m_measurement.feedPick(entity, ray, context);
        return settled();
    }
    void finish(Context& /*context*/) override {}
    [[nodiscard]] Preview preview(const std::optional<Vec3>& cursor,
                                  const Drawing& /*drawing*/) const override
    {
        return m_measurement.preview(cursor);
    }

private:
    [[nodiscard]] Outcome settled() const
    {
        return m_measurement.done() ? Outcome::Finished : Outcome::Continue;
    }

    Measurement m_measurement;
};

// REQ-018-02: MEASUREGEOM: an option (Distance at first, Exit after a
// measurement), the measurement, and the option again, until Exit or Esc.
class MeasureGeomCommand final : public DraftCommand
{
public:
    [[nodiscard]] Prompt prompt() const override
    {
        if (m_measurement) {
            return m_measurement->prompt();
        }
        return {.id = PromptId::MeasureOption,
                .options = {OptionId::Distance, OptionId::Radius, OptionId::Angle, OptionId::Area,
                            OptionId::Exit}};
    }
    [[nodiscard]] InputKind inputKind() const override
    {
        return m_measurement ? m_measurement->inputKind() : InputKind::Text;
    }
    [[nodiscard]] bool wantsPoint() const override
    {
        return m_measurement && m_measurement->wantsPoint();
    }
    [[nodiscard]] std::optional<Vec3> referencePoint() const override
    {
        return m_measurement ? m_measurement->referencePoint() : std::nullopt;
    }
    [[nodiscard]] std::optional<OptionId> optionFor(std::string_view keyword) const override
    {
        if (m_measurement) {
            return m_measurement->optionFor(keyword);
        }
        if (keyword == "D" || keyword == "DISTANCE") {
            return OptionId::Distance;
        }
        if (keyword == "R" || keyword == "RADIUS") {
            return OptionId::Radius;
        }
        if (keyword == "A" || keyword == "ANGLE") {
            return OptionId::Angle;
        }
        if (keyword == "AR" || keyword == "AREA") {
            return OptionId::Area;
        }
        if (keyword == "X" || keyword == "EXIT") {
            return OptionId::Exit;
        }
        return std::nullopt;
    }
    Outcome option(OptionId option, Context& /*context*/) override
    {
        if (m_measurement) {
            m_measurement->option(option);
            return settled();
        }
        switch (option) {
        case OptionId::Distance:
            return begin(Part::Distance);
        case OptionId::Radius:
            return begin(Part::Radius);
        case OptionId::Angle:
            return begin(Part::Angle);
        case OptionId::Area:
            return begin(Part::Area);
        case OptionId::Exit:
            return Outcome::Finished;
        default:
            return Outcome::Continue;
        }
    }
    Outcome enter(Context& context) override
    {
        if (m_measurement) {
            m_measurement->enter(context);
            return settled();
        }
        // Distance at first; after a measurement, Exit.
        return m_measured ? Outcome::Finished : begin(Part::Distance);
    }
    Outcome feedPoint(const Vec3& point, Context& context) override
    {
        if (m_measurement) {
            m_measurement->feedPoint(point, context);
        }
        return settled();
    }
    Outcome feedPick(EntityId entity, const Ray& ray, Context& context) override
    {
        if (!m_measurement) {
            return DraftCommand::feedPick(entity, ray, context);
        }
        m_measurement->feedPick(entity, ray, context);
        return settled();
    }
    void finish(Context& /*context*/) override {}
    [[nodiscard]] Preview preview(const std::optional<Vec3>& cursor,
                                  const Drawing& /*drawing*/) const override
    {
        return m_measurement ? m_measurement->preview(cursor) : Preview{};
    }

private:
    Outcome begin(Part part)
    {
        m_measurement.emplace(part);
        return Outcome::Continue;
    }
    // Back to the options when the measurement is done; never the end.
    Outcome settled()
    {
        if (m_measurement && m_measurement->done()) {
            m_measurement.reset();
            m_measured = true;
        }
        return Outcome::Continue;
    }

    std::optional<Measurement> m_measurement;
    bool m_measured = false;
};

} // namespace

Vec3 pickedPoint(const Entity& entity, const Ray& ray, double tol)
{
    const std::unique_ptr<Curve> curve = curveOf(entity);
    if (curve == nullptr) {
        if (const auto* point = std::get_if<PointEntity>(&entity.shape)) {
            return point->position;
        }
        return ray.origin;
    }
    return curve->point(pickParameter(*curve, ray, tol));
}

std::optional<std::pair<Vec3, Vec3>> straightPieceAt(const Entity& entity, const Vec3& near)
{
    if (const auto* line = std::get_if<LineEntity>(&entity.shape)) {
        if (line->start == line->end) {
            return std::nullopt;
        }
        return std::pair{line->start, line->end};
    }
    if (!std::holds_alternative<PolylineEntity>(entity.shape)) {
        return std::nullopt;
    }
    const std::unique_ptr<Curve> curve = curveOf(entity);
    const auto* pieces = dynamic_cast<const PolylineCurve*>(curve.get());
    if (pieces == nullptr) {
        return std::nullopt;
    }
    const auto parameters = pieces->parameters();
    const std::size_t k = pieces->locate(closestPoint(*curve, near, 0.0).t).piece;
    if (!pieces->straight(k)) {
        return std::nullopt;
    }
    const Vec3 a = pieces->point(parameters[k]);
    const Vec3 b = pieces->point(parameters[k + 1]);
    if (a == b) {
        return std::nullopt;
    }
    return std::pair{a, b};
}

std::unique_ptr<DraftCommand> makeMeasureCommand(CommandName name)
{
    switch (name) {
    case CommandName::Dist:
        return std::make_unique<SingleMeasureCommand>(Part::Distance);
    case CommandName::Area:
        return std::make_unique<SingleMeasureCommand>(Part::Area);
    default:
        return std::make_unique<MeasureGeomCommand>();
    }
}

} // namespace fem::geom::detail
