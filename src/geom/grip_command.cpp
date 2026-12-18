// Feature 017 (design §4.3, §5.7; REQ-017-33 to 37): the edit of a hot grip,
// started by the session when a grip of the selection is clicked with no
// command running.

#include "detail/draft_command.hpp"

#include <fem/geom/modify.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <iterator>
#include <memory>
#include <numbers>
#include <optional>
#include <span>
#include <string_view>
#include <utility>
#include <vector>

namespace fem::geom::detail {

namespace {

constexpr double kDegree = std::numbers::pi / 180.0;

double polarDegrees(const Vec3& v)
{
    return std::atan2(v.y(), v.x()) / kDegree;
}

// The modes, in the order Space or Enter go through them (REQ-017-36).
enum class Mode : std::uint8_t { Stretch, Move, Rotate, Scale, Mirror };

Mode nextMode(Mode mode)
{
    switch (mode) {
    case Mode::Stretch:
        return Mode::Move;
    case Mode::Move:
        return Mode::Rotate;
    case Mode::Rotate:
        return Mode::Scale;
    case Mode::Scale:
        return Mode::Mirror;
    case Mode::Mirror:
        break;
    }
    return Mode::Stretch;
}

// A grip of one entity of the selection that coincides with the hot one.
struct HotGrip
{
    EntityId entity{};
    Grip grip;
};

// REQ-017-33 to 37: a point (or a value) in the mode of the hot grip:
//  - Stretch: every grip of the selection on the hot one moves by the
//    displacement from the base point (REQ-017-35);
//  - Move, Rotate (with Reference), Scale (with Reference), Mirror (the
//    base point the first of the line): the whole selection, about the
//    base point.
// The base point is the hot grip, or the one given by Base point. Copy
// makes copies at each point until Enter; otherwise the first point taken
// ends the edit, one undo step (REQ-017-37). eXit ends it; Esc (the
// session's cancel) too, with nothing changed but the copies made.
class GripCommand final : public DraftCommand
{
public:
    GripCommand(std::vector<EntityId> selection, std::vector<HotGrip> hot, Vec3 point)
        : m_selection(std::move(selection))
        , m_hot(std::move(hot))
        , m_base(std::move(point))
    {}

    [[nodiscard]] Prompt prompt() const override
    {
        switch (m_step) {
        case Step::Base:
            return {.id = PromptId::BasePoint, .options = {}};
        case Step::ReferenceFirst:
            return {.id = m_mode == Mode::Rotate ? PromptId::ReferenceAngle
                                                 : PromptId::ReferenceLength,
                    .options = {}};
        case Step::ReferenceSecond:
            return {.id = PromptId::SecondPoint, .options = {}};
        case Step::NewValue:
            return {.id = m_mode == Mode::Rotate ? PromptId::NewAngle : PromptId::NewLength,
                    .options = {}};
        case Step::Value:
            break;
        }
        std::vector<OptionId> options{OptionId::BasePoint, OptionId::Copy};
        if (m_mode == Mode::Rotate || m_mode == Mode::Scale) {
            options.push_back(OptionId::Reference);
        }
        options.push_back(OptionId::Exit);
        return {.id = promptOf(m_mode), .options = options};
    }

    [[nodiscard]] InputKind inputKind() const override
    {
        switch (m_step) {
        case Step::Base:
            return InputKind::Point;
        case Step::ReferenceSecond:
            return InputKind::PointFromPrevious;
        case Step::Value:
        case Step::ReferenceFirst:
        case Step::NewValue:
            break;
        }
        if (m_mode == Mode::Rotate) {
            return InputKind::Angle;
        }
        if (m_mode == Mode::Scale) {
            return InputKind::Number;
        }
        return InputKind::PointFromPrevious;
    }

    [[nodiscard]] bool wantsPoint() const override { return true; }

    [[nodiscard]] std::optional<Vec3> referencePoint() const override
    {
        if (m_step == Step::Base) {
            return std::nullopt;
        }
        if (m_step == Step::ReferenceSecond) {
            return m_first;
        }
        return m_base;
    }

    [[nodiscard]] std::optional<OptionId> optionFor(std::string_view keyword) const override
    {
        if (m_step != Step::Value) {
            return std::nullopt;
        }
        if (keyword == "B" || keyword == "BASE") {
            return OptionId::BasePoint;
        }
        if (keyword == "C" || keyword == "COPY") {
            return OptionId::Copy;
        }
        if (keyword == "X" || keyword == "EXIT") {
            return OptionId::Exit;
        }
        if ((m_mode == Mode::Rotate || m_mode == Mode::Scale) &&
            (keyword == "R" || keyword == "REFERENCE")) {
            return OptionId::Reference;
        }
        return std::nullopt;
    }

    Outcome option(OptionId option, Context& /*context*/) override
    {
        if (option == OptionId::BasePoint) {
            m_step = Step::Base;
        } else if (option == OptionId::Copy) {
            m_copy = true;
        } else if (option == OptionId::Reference) {
            m_step = Step::ReferenceFirst;
        } else if (option == OptionId::Exit) {
            return Outcome::Finished;
        }
        return Outcome::Continue;
    }

    // Space or Enter: the next mode; with copies made, the end.
    Outcome enter(Context& /*context*/) override
    {
        if (m_copies > 0) {
            return Outcome::Finished;
        }
        if (m_step == Step::Value) {
            m_mode = nextMode(m_mode);
        }
        m_step = Step::Value;
        return Outcome::Continue;
    }

    Outcome feedNumber(double value, Context& context) override
    {
        if (m_step == Step::ReferenceFirst) {
            return setReference(value, context);
        }
        if ((m_step == Step::Value || m_step == Step::NewValue) &&
            (m_mode == Mode::Rotate || m_mode == Mode::Scale)) {
            return take(similarity(value, context.drawing().tolerance()), context);
        }
        return DraftCommand::feedNumber(value, context);
    }

    Outcome feedPoint(const Vec3& point, Context& context) override
    {
        const double tol = context.drawing().tolerance();
        switch (m_step) {
        case Step::Base:
            m_base = point;
            m_step = Step::Value;
            return Outcome::Continue;
        case Step::ReferenceFirst:
            m_first = point;
            m_step = Step::ReferenceSecond;
            return Outcome::Continue;
        case Step::ReferenceSecond: {
            const Vec3 d = point - m_first.value_or(point);
            return setReference(m_mode == Mode::Rotate ? polarDegrees(d) : d.norm(), context);
        }
        case Step::Value:
        case Step::NewValue:
            break;
        }
        if (m_mode == Mode::Stretch) {
            return stretch(point, context);
        }
        return take(similarityAt(point, tol), context);
    }

    void finish(Context& /*context*/) override {}

    [[nodiscard]] Preview preview(const std::optional<Vec3>& cursor,
                                  const Drawing& drawing) const override
    {
        Preview result = DraftCommand::preview(cursor, drawing);
        if (!cursor || (m_step != Step::Value && m_step != Step::NewValue)) {
            return result;
        }
        if (m_mode == Mode::Stretch) {
            if (const auto shapes = stretched(*cursor, drawing)) {
                result.ghosts = *shapes;
            }
            return result;
        }
        if (const auto s = similarityAt(*cursor, drawing.tolerance())) {
            for (const Entity& entity : entitiesOf(drawing, m_selection)) {
                result.ghosts.push_back(transformed(entity, *s, entity.id));
            }
        }
        return result;
    }

private:
    enum class Step : std::uint8_t { Value, Base, ReferenceFirst, ReferenceSecond, NewValue };

    static PromptId promptOf(Mode mode)
    {
        switch (mode) {
        case Mode::Stretch:
            return PromptId::GripStretch;
        case Mode::Move:
            return PromptId::GripMove;
        case Mode::Rotate:
            return PromptId::GripRotate;
        case Mode::Scale:
            return PromptId::GripScale;
        case Mode::Mirror:
            break;
        }
        return PromptId::GripMirror;
    }

    // The transformation of a value typed (degrees, or a factor; the new
    // one after a reference); none for a factor at or below tol.
    [[nodiscard]] std::optional<Similarity> similarity(double value, double tol) const
    {
        const bool referenced = m_step == Step::NewValue;
        if (m_mode == Mode::Rotate) {
            return Similarity::rotationZ(m_base,
                                         (value - (referenced ? m_reference : 0.0)) * kDegree);
        }
        const double factor = referenced ? value / m_reference : value;
        if (!(factor > tol)) {
            return std::nullopt;
        }
        return Similarity::scaling(m_base, factor);
    }

    // The transformation of a point in the Move, Rotate, Scale or Mirror
    // mode.
    [[nodiscard]] std::optional<Similarity> similarityAt(const Vec3& point, double tol) const
    {
        const Vec3 d = point - m_base;
        switch (m_mode) {
        case Mode::Move: {
            Similarity s;
            s.shift = d;
            return s;
        }
        case Mode::Rotate:
            return similarity(polarDegrees(d), tol);
        case Mode::Scale:
            return similarity(d.norm(), tol);
        case Mode::Mirror:
            return Similarity::mirror(m_base, point, tol);
        case Mode::Stretch:
            break;
        }
        return std::nullopt;
    }

    Outcome setReference(double value, Context& context)
    {
        if (m_mode == Mode::Scale && !(value > context.drawing().tolerance())) {
            context.message(MessageId::ZeroLength);
            return Outcome::Continue;
        }
        m_reference = value;
        m_step = Step::NewValue;
        return Outcome::Continue;
    }

    // The selection under `s`: in place, or copied with Copy.
    Outcome take(const std::optional<Similarity>& s, Context& context)
    {
        if (!s) {
            context.message(MessageId::ZeroLength);
            return Outcome::Continue;
        }
        Drawing& drawing = context.drawing();
        DrawingEdit edit;
        for (const Entity& entity : entitiesOf(drawing, m_selection)) {
            if (m_copy) {
                edit.added.push_back(transformed(entity, *s, drawing.nextId()));
                edit.copies.emplace_back(entity.id, edit.added.back().id);
            } else {
                edit.removed.push_back(entity);
                edit.added.push_back(transformed(entity, *s, entity.id));
                noteReversed(edit, entity, *s);
            }
        }
        return done(edit, context);
    }

    // The entities with a grip on the hot one, those grips moved by the
    // displacement from the base point to `point`; std::nullopt, with the
    // error, when one cannot be.
    [[nodiscard]] std::optional<std::vector<Entity>>
    stretched(const Vec3& point, const Drawing& drawing,
              std::optional<ConstructionError>* error = nullptr) const
    {
        const Vec3 d = point - m_base;
        std::vector<Entity> out;
        for (const HotGrip& h : m_hot) {
            const Entity* entity = drawing.find(h.entity);
            if (entity == nullptr) {
                continue;
            }
            auto it = std::ranges::find(out, h.entity, &Entity::id);
            if (it == out.end()) {
                out.push_back(*entity);
                it = std::prev(out.end());
            }
            const auto shape = stretchGrip(*it, h.grip, h.grip.point + d, drawing.tolerance());
            if (!shape) {
                if (error != nullptr) {
                    *error = shape.error();
                }
                return std::nullopt;
            }
            it->shape = *shape;
        }
        return out;
    }

    Outcome stretch(const Vec3& point, Context& context)
    {
        Drawing& drawing = context.drawing();
        std::optional<ConstructionError> error;
        auto shapes = stretched(point, drawing, &error);
        if (!shapes) {
            context.message(messageFor(error.value_or(ConstructionError::ZeroLength)));
            return Outcome::Continue;
        }
        // REQ-018-24: an origin moved by its grip is held by the snap of
        // the new point, or by nothing.
        for (const HotGrip& h : m_hot) {
            if (h.grip.kind != Grip::Kind::Origin) {
                continue;
            }
            const auto it = std::ranges::find(*shapes, h.entity, &Entity::id);
            auto* d = it == shapes->end() ? nullptr : std::get_if<DimensionEntity>(&it->shape);
            if (d != nullptr && h.grip.index < d->origins.size()) {
                d->anchors.resize(d->origins.size());
                d->anchors[h.grip.index] = context.pointAnchor();
            }
        }
        DrawingEdit edit;
        for (Entity entity : *shapes) {
            if (m_copy) {
                const EntityId original = entity.id;
                entity.id = drawing.nextId();
                edit.copies.emplace_back(original, entity.id);
            } else {
                const Entity* before = drawing.find(entity.id);
                if (before != nullptr) {
                    edit.removed.push_back(*before);
                }
            }
            edit.added.push_back(std::move(entity));
        }
        return done(edit, context);
    }

    Outcome done(const DrawingEdit& edit, Context& context)
    {
        if (!edit.added.empty()) {
            context.apply(edit);
        }
        if (!m_copy) {
            return Outcome::Finished;
        }
        ++m_copies;
        return Outcome::Continue;
    }

    std::vector<EntityId> m_selection; // the editable entities selected
    std::vector<HotGrip> m_hot;        // their grips on the hot one
    Vec3 m_base;                       // the hot grip, or the base point given
    Mode m_mode = Mode::Stretch;
    Step m_step = Step::Value;
    std::optional<Vec3> m_first; // of a reference by two points
    double m_reference = 0.0;    // degrees or a length
    bool m_copy = false;
    int m_copies = 0;
};

} // namespace

std::unique_ptr<DraftCommand> makeGripCommand(const Drawing& drawing,
                                              std::span<const EntityId> selection, const Vec3& grip)
{
    const double tol = drawing.tolerance();
    std::vector<EntityId> editable;
    std::vector<HotGrip> hot;
    for (const EntityId id : selection) {
        const Entity* entity = drawing.find(id);
        if (entity == nullptr || !drawing.editable(*entity) ||
            std::ranges::find(editable, id) != editable.end()) {
            continue;
        }
        editable.push_back(id);
        for (const Grip& g : gripsOf(*entity)) {
            if ((g.point - grip).norm() <= tol) {
                hot.push_back({.entity = id, .grip = g});
            }
        }
    }
    if (hot.empty()) {
        return nullptr;
    }
    return std::make_unique<GripCommand>(std::move(editable), std::move(hot), grip);
}

} // namespace fem::geom::detail
