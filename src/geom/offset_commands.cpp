// Feature 017 (design §4.3, §5.3; REQ-017-01, 02, 10 to 13): the OFFSET
// command.

#include "detail/draft_command.hpp"

#include <fem/geom/modify.hpp>

#include <cstdint>
#include <memory>
#include <optional>
#include <string_view>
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

} // namespace

std::unique_ptr<DraftCommand> makeOffsetCommand()
{
    return std::make_unique<OffsetCommand>();
}

} // namespace fem::geom::detail
