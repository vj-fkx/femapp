// Feature 017 (design §4.3, §5.3, §5.5; REQ-017-01, 02, 10 to 13, 19 to
// 22): the OFFSET, FILLET and CHAMFER commands.

#include "detail/draft_command.hpp"

#include <fem/geom/curve.hpp>
#include <fem/geom/modify.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <numbers>
#include <optional>
#include <string_view>
#include <variant>
#include <vector>

namespace fem::geom::detail {

namespace {

// The message of a refused offset.
MessageId messageOf(OffsetError error)
{
    switch (error) {
    case OffsetError::ZeroDistance:
        return MessageId::ZeroLength;
    case OffsetError::Vanishes:
        return MessageId::OffsetVanishes;
    case OffsetError::NotPlanar:
        return MessageId::NotPlanar;
    case OffsetError::OnTheCurve:
        break;
    }
    return MessageId::OnTheCurve;
}

// REQ-017-10: OffsetDistance (a number, the distance between two points, or
// Enter for the last one; options Through and Erase), then OffsetObject (a
// pick) and OffsetSide (or ThroughPoint), again and again until Enter.
// Erase asks EraseSource (Yes, No; Enter keeps the answer it had). A refused
// offset says why and asks for the object again (REQ-017-13). The offsets go
// to the layer and color of their original; with Erase the first piece
// takes the id of the original and the others are its pieces
// (REQ-017-02, 29).
class OffsetCommand final : public DraftCommand
{
public:
    Outcome start(std::span<const EntityId> /*preselected*/, Context& context) override
    {
        m_distance = context.defaults().offsetDistance;
        return Outcome::Continue;
    }

    [[nodiscard]] Prompt prompt() const override
    {
        switch (m_step) {
        case Step::Distance:
            return {.id = PromptId::OffsetDistance,
                    .options = {OptionId::Through, OptionId::Erase}};
        case Step::DistanceSecond:
            return {.id = PromptId::SecondPoint, .options = {}};
        case Step::Erase:
            return {.id = PromptId::EraseSource, .options = {OptionId::Yes, OptionId::No}};
        case Step::Object:
            return {.id = PromptId::OffsetObject, .options = {}};
        case Step::Side:
            break;
        }
        return {.id = m_through ? PromptId::ThroughPoint : PromptId::OffsetSide, .options = {}};
    }

    [[nodiscard]] InputKind inputKind() const override
    {
        switch (m_step) {
        case Step::Distance:
            return InputKind::Number;
        case Step::DistanceSecond:
            return InputKind::PointFromPrevious;
        case Step::Erase:
            return InputKind::Text;
        case Step::Object:
            return InputKind::Pick;
        case Step::Side:
            break;
        }
        return InputKind::Point;
    }

    [[nodiscard]] bool wantsPoint() const override
    {
        return m_step == Step::Distance || m_step == Step::DistanceSecond || m_step == Step::Side;
    }

    [[nodiscard]] std::optional<Vec3> referencePoint() const override
    {
        return m_step == Step::DistanceSecond ? m_first : std::nullopt;
    }

    [[nodiscard]] std::optional<OptionId> optionFor(std::string_view keyword) const override
    {
        if (m_step == Step::Distance) {
            if (keyword == "T" || keyword == "THROUGH") {
                return OptionId::Through;
            }
            if (keyword == "E" || keyword == "ERASE") {
                return OptionId::Erase;
            }
        }
        if (m_step == Step::Erase) {
            if (keyword == "Y" || keyword == "YES") {
                return OptionId::Yes;
            }
            if (keyword == "N" || keyword == "NO") {
                return OptionId::No;
            }
        }
        return std::nullopt;
    }

    Outcome option(OptionId option, Context& /*context*/) override
    {
        switch (option) {
        case OptionId::Through:
            m_through = true;
            m_step = Step::Object;
            break;
        case OptionId::Erase:
            m_step = Step::Erase;
            break;
        case OptionId::Yes:
        case OptionId::No:
            m_erase = option == OptionId::Yes;
            m_step = Step::Distance;
            break;
        default:
            break;
        }
        return Outcome::Continue;
    }

    Outcome enter(Context& context) override
    {
        switch (m_step) {
        case Step::Distance:
            // The distance of the last time.
            return setDistance(m_distance, context);
        case Step::Erase:
            m_step = Step::Distance;
            return Outcome::Continue;
        default:
            return Outcome::Finished;
        }
    }

    Outcome feedNumber(double value, Context& context) override
    {
        if (m_step == Step::Distance) {
            return setDistance(value, context);
        }
        return DraftCommand::feedNumber(value, context);
    }

    Outcome feedPoint(const Vec3& point, Context& context) override
    {
        switch (m_step) {
        case Step::Distance:
            m_first = point;
            m_step = Step::DistanceSecond;
            return Outcome::Continue;
        case Step::DistanceSecond:
            return setDistance((point - m_first.value_or(point)).norm(), context);
        case Step::Side:
            return offset(point, context);
        default:
            return Outcome::Continue;
        }
    }

    Outcome feedPick(EntityId entity, const Ray& /*ray*/, Context& context) override
    {
        const Drawing& drawing = context.drawing();
        const Entity* picked = drawing.find(entity);
        if (picked == nullptr || !drawing.editable(*picked)) {
            // REQ-017-01: nothing is made from a locked or hidden one.
            context.message(MessageId::LockedSkipped, 1);
            return Outcome::Continue;
        }
        if (isAnnotationOrRegion(*picked)) {
            // REQ-018-16, REQ-019-26: a dimension or a region is left out.
            context.message(skippedMessage(*picked), 1);
            return Outcome::Continue;
        }
        m_object = entity;
        m_step = Step::Side;
        return Outcome::Continue;
    }

    void finish(Context& context) override
    {
        if (m_count > 0) {
            context.message(MessageId::OffsetCreated, m_count);
        }
    }

    [[nodiscard]] Preview preview(const std::optional<Vec3>& cursor,
                                  const Drawing& drawing) const override
    {
        Preview result = DraftCommand::preview(cursor, drawing);
        const Entity* entity = drawing.find(m_object);
        if (m_step != Step::Side || !cursor || entity == nullptr) {
            return result;
        }
        // REQ-017-03: the offset with the cursor as the side.
        const auto shapes = offsetFor(*entity, *cursor, drawing.tolerance());
        if (shapes) {
            for (const EntityShape& shape : *shapes) {
                result.ghosts.push_back({.id = EntityId{},
                                         .shape = shape,
                                         .layer = entity->layer,
                                         .color = entity->color});
            }
        }
        return result;
    }

private:
    enum class Step : std::uint8_t { Distance, DistanceSecond, Erase, Object, Side };

    Outcome setDistance(double value, Context& context)
    {
        if (!(value > context.drawing().tolerance())) {
            context.message(MessageId::ZeroLength);
            m_step = Step::Distance;
            return Outcome::Continue;
        }
        m_distance = value;
        m_through = false;
        context.defaults().offsetDistance = value;
        m_step = Step::Object;
        return Outcome::Continue;
    }

    [[nodiscard]] tl::expected<std::vector<EntityShape>, OffsetError>
    offsetFor(const Entity& entity, const Vec3& side, double tol) const
    {
        return m_through ? offsetThrough(entity, side, tol)
                         : offsetOf(entity, m_distance, side, tol);
    }

    Outcome offset(const Vec3& side, Context& context)
    {
        Drawing& drawing = context.drawing();
        m_step = Step::Object;
        const Entity* found = drawing.find(m_object);
        if (found == nullptr) {
            return Outcome::Continue;
        }
        const Entity original = *found;
        const auto shapes = offsetFor(original, side, drawing.tolerance());
        if (!shapes) {
            context.message(messageOf(shapes.error()));
            return Outcome::Continue;
        }
        DrawingEdit edit;
        edit.added.reserve(shapes->size());
        for (const EntityShape& shape : *shapes) {
            // With Erase, the first piece is the original, in place.
            const bool inPlace = m_erase && edit.added.empty();
            const EntityId id = inPlace ? original.id : drawing.nextId();
            edit.added.push_back(
                {.id = id, .shape = shape, .layer = original.layer, .color = original.color});
            if (m_erase && !inPlace) {
                edit.derived.push_back(
                    {.kind = Derivation::Kind::Piece, .entity = id, .from = {original.id}});
            }
        }
        if (m_erase) {
            edit.removed.push_back(original);
        }
        context.apply(edit);
        ++m_count;
        return Outcome::Continue;
    }

    Step m_step = Step::Distance;
    double m_distance = 1.0;
    bool m_through = false;
    bool m_erase = false;
    std::optional<Vec3> m_first; // of a distance by two points
    EntityId m_object{};         // the entity picked
    int m_count = 0;             // offsets made
};

// The message of a refused corner.
MessageId messageOf(CornerError error)
{
    switch (error) {
    case CornerError::NotCoplanar:
        return MessageId::NotCoplanar;
    case CornerError::Parallel:
        return MessageId::Parallel;
    case CornerError::TooLarge:
        return MessageId::TooLarge;
    case CornerError::NotSupported:
        return MessageId::NotSupported;
    case CornerError::NotAdjacent:
        break;
    }
    return MessageId::NotAdjacent;
}

// The piece of a polyline at the parameter `t` of its curve.
std::size_t pieceAt(const PolylineEntity& p, double t)
{
    const std::size_t n = p.vertices.size();
    const std::size_t pieces = p.closed && n >= 3 ? n : n - 1;
    const auto last = static_cast<double>(pieces - 1);
    return static_cast<std::size_t>(std::clamp(std::floor(t), 0.0, last));
}

// REQ-017-19 to 22: FirstObject and SecondObject (two picks) make the
// corner, with Radius (FilletRadius) for FILLET, Distance (ChamferFirst,
// ChamferSecond) and Angle (ChamferLength, ChamferAngle) for CHAMFER, and
// Polyline (PolylineObject: every corner of one polyline). The values are
// remembered in the session (EditDefaults). Two pieces of one polyline get
// the corner inside it; two entities change in place, and the arc or the
// chamfer line is a new entity on the layer of the first, a Bridge of both
// (REQ-017-21, 31). A refusal says why and asks for the first object again
// (REQ-017-22); the command ends with the corner made.
class CornerCommand final : public DraftCommand
{
public:
    explicit CornerCommand(CommandName name)
        : m_name(name)
    {}

    [[nodiscard]] Prompt prompt() const override
    {
        switch (m_step) {
        case Step::First:
            return {.id = PromptId::FirstObject,
                    .options = fillets() ? std::vector{OptionId::Radius, OptionId::Polyline}
                                         : std::vector{OptionId::Distance, OptionId::Angle,
                                                       OptionId::Polyline}};
        case Step::Second:
            return {.id = PromptId::SecondObject, .options = {}};
        case Step::Polyline:
            return {.id = PromptId::PolylineObject, .options = {}};
        case Step::Radius:
            return {.id = PromptId::FilletRadius, .options = {}};
        case Step::FirstDistance:
            return {.id = PromptId::ChamferFirst, .options = {}};
        case Step::SecondDistance:
            return {.id = PromptId::ChamferSecond, .options = {}};
        case Step::Length:
            return {.id = PromptId::ChamferLength, .options = {}};
        case Step::Angle:
            break;
        }
        return {.id = PromptId::ChamferAngle, .options = {}};
    }

    [[nodiscard]] InputKind inputKind() const override
    {
        switch (m_step) {
        case Step::First:
        case Step::Second:
        case Step::Polyline:
            return InputKind::Pick;
        case Step::Angle:
            return InputKind::Angle;
        case Step::Radius:
        case Step::FirstDistance:
        case Step::SecondDistance:
        case Step::Length:
            break;
        }
        return InputKind::Number;
    }

    [[nodiscard]] bool wantsPoint() const override { return false; }

    [[nodiscard]] std::optional<OptionId> optionFor(std::string_view keyword) const override
    {
        if (m_step != Step::First) {
            return std::nullopt;
        }
        if (keyword == "P" || keyword == "POLYLINE") {
            return OptionId::Polyline;
        }
        if (fillets()) {
            if (keyword == "R" || keyword == "RADIUS") {
                return OptionId::Radius;
            }
            return std::nullopt;
        }
        if (keyword == "D" || keyword == "DISTANCE") {
            return OptionId::Distance;
        }
        if (keyword == "A" || keyword == "ANGLE") {
            return OptionId::Angle;
        }
        return std::nullopt;
    }

    Outcome option(OptionId option, Context& /*context*/) override
    {
        if (option == OptionId::Polyline) {
            m_step = Step::Polyline;
        } else if (option == OptionId::Radius) {
            m_step = Step::Radius;
        } else if (option == OptionId::Distance) {
            m_step = Step::FirstDistance;
        } else if (option == OptionId::Angle) {
            m_step = Step::Length;
        }
        return Outcome::Continue;
    }

    Outcome feedPoint(const Vec3& /*point*/, Context& /*context*/) override
    {
        return Outcome::Continue;
    }

    Outcome feedNumber(double value, Context& context) override
    {
        if (inputKind() == InputKind::Pick) {
            return DraftCommand::feedNumber(value, context);
        }
        if (!std::isfinite(value) || value < 0.0) {
            context.message(MessageId::InvalidInput);
            return Outcome::Continue;
        }
        EditDefaults& d = context.defaults();
        switch (m_step) {
        case Step::Radius:
            d.filletRadius = value;
            m_step = Step::First;
            break;
        case Step::FirstDistance:
            d.chamferFirst = value;
            d.chamferByAngle = false;
            m_step = Step::SecondDistance;
            break;
        case Step::SecondDistance:
            d.chamferSecond = value;
            d.chamferByAngle = false;
            m_step = Step::First;
            break;
        case Step::Length:
            d.chamferLength = value;
            d.chamferByAngle = true;
            m_step = Step::Angle;
            break;
        case Step::Angle:
            d.chamferAngleDeg = value;
            d.chamferByAngle = true;
            m_step = Step::First;
            break;
        case Step::First:
        case Step::Second:
        case Step::Polyline:
            break;
        }
        return Outcome::Continue;
    }

    Outcome enter(Context& context) override
    {
        EditDefaults& d = context.defaults();
        switch (m_step) {
        case Step::First:
        case Step::Second:
            return Outcome::Finished;
        case Step::FirstDistance:
            d.chamferByAngle = false;
            m_step = Step::SecondDistance;
            return Outcome::Continue;
        case Step::SecondDistance:
            // As in AutoCAD, the second distance is the first by default.
            d.chamferSecond = d.chamferFirst;
            d.chamferByAngle = false;
            break;
        case Step::Length:
            d.chamferByAngle = true;
            m_step = Step::Angle;
            return Outcome::Continue;
        case Step::Angle:
            d.chamferByAngle = true;
            break;
        case Step::Radius:
        case Step::Polyline:
            break;
        }
        m_step = Step::First;
        return Outcome::Continue;
    }

    Outcome feedPick(EntityId entity, const Ray& ray, Context& context) override
    {
        const Drawing& drawing = context.drawing();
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
            context.message(MessageId::NotSupported);
            return Outcome::Continue;
        }
        const double t = pickParameter(*curve, ray, drawing.tolerance());
        switch (m_step) {
        case Step::First:
            m_first = entity;
            m_firstPick = t;
            m_step = Step::Second;
            return Outcome::Continue;
        case Step::Second:
            return corner(*picked, t, context);
        case Step::Polyline:
            return everyCorner(*picked, context);
        case Step::Radius:
        case Step::FirstDistance:
        case Step::SecondDistance:
        case Step::Length:
        case Step::Angle:
            break;
        }
        return DraftCommand::feedPick(entity, ray, context);
    }

    void finish(Context& /*context*/) override {}

private:
    enum class Step : std::uint8_t {
        First,
        Second,
        Polyline,
        Radius,
        FirstDistance,
        SecondDistance,
        Length,
        Angle
    };

    [[nodiscard]] bool fillets() const { return m_name == CommandName::Fillet; }

    [[nodiscard]] static ChamferSize sizeOf(const EditDefaults& d)
    {
        if (d.chamferByAngle) {
            return {.first = d.chamferLength,
                    .angle = d.chamferAngleDeg * std::numbers::pi / 180.0};
        }
        return {.first = d.chamferFirst, .second = d.chamferSecond};
    }

    // Refuses with `id` and asks for the first object again.
    Outcome refuse(MessageId id, Context& context)
    {
        context.message(id);
        m_step = Step::First;
        return Outcome::Continue;
    }

    Outcome corner(const Entity& second, double pick, Context& context)
    {
        Drawing& drawing = context.drawing();
        const double tol = drawing.tolerance();
        const EditDefaults& d = context.defaults();
        const Entity* first = drawing.find(m_first);
        if (first == nullptr) {
            return refuse(MessageId::NothingSelected, context);
        }
        if (first->id == second.id) {
            // Two pieces of one polyline; one entity of another kind has
            // no corner with itself.
            const auto* p = std::get_if<PolylineEntity>(&first->shape);
            if (p == nullptr) {
                return refuse(MessageId::NotAdjacent, context);
            }
            const std::size_t a = pieceAt(*p, m_firstPick);
            const std::size_t b = pieceAt(*p, pick);
            const auto inside = fillets() ? filletInside(*p, a, b, d.filletRadius, tol)
                                          : chamferInside(*p, a, b, sizeOf(d), tol);
            if (!inside) {
                return refuse(messageOf(inside.error()), context);
            }
            Entity changed = *first;
            changed.shape = *inside;
            context.apply({.removed = {*first}, .added = {changed}});
            return Outcome::Finished;
        }
        const auto made = fillets() ? fillet(*first, m_firstPick, second, pick, d.filletRadius, tol)
                                    : chamfer(*first, m_firstPick, second, pick, sizeOf(d), tol);
        if (!made) {
            return refuse(messageOf(made.error()), context);
        }
        Entity a = *first;
        a.shape = made->a;
        Entity b = second;
        b.shape = made->b;
        DrawingEdit edit{.removed = {*first, second}, .added = {a, b}};
        if (const std::optional<EntityShape>& bridge = made->bridge) {
            const EntityId id = drawing.nextId();
            edit.added.push_back(
                {.id = id, .shape = *bridge, .layer = first->layer, .color = first->color});
            edit.derived.push_back(
                {.kind = Derivation::Kind::Bridge, .entity = id, .from = {first->id, second.id}});
        }
        context.apply(edit);
        return Outcome::Finished;
    }

    // Polyline: every corner of one polyline, with the corners too short
    // counted (REQ-017-19, 20).
    Outcome everyCorner(const Entity& picked, Context& context)
    {
        const auto* p = std::get_if<PolylineEntity>(&picked.shape);
        if (p == nullptr) {
            return refuse(MessageId::NotSupported, context);
        }
        const EditDefaults& d = context.defaults();
        const double tol = context.drawing().tolerance();
        const CornersDone result =
            fillets() ? filletAll(*p, d.filletRadius, tol) : chamferAll(*p, sizeOf(d), tol);
        if (result.done > 0) {
            Entity changed = picked;
            changed.shape = result.polyline;
            context.apply({.removed = {picked}, .added = {changed}});
        }
        context.message(fillets() ? MessageId::CornersFilleted : MessageId::CornersChamfered,
                        result.done);
        if (result.tooShort > 0) {
            context.message(MessageId::CornersTooShort, result.tooShort);
        }
        return Outcome::Finished;
    }

    CommandName m_name;
    Step m_step = Step::First;
    EntityId m_first{}; // the first entity picked
    double m_firstPick = 0.0;
};

} // namespace

std::unique_ptr<DraftCommand> makeOffsetCommand()
{
    return std::make_unique<OffsetCommand>();
}

std::unique_ptr<DraftCommand> makeCornerCommand(CommandName name)
{
    return std::make_unique<CornerCommand>(name);
}

} // namespace fem::geom::detail
