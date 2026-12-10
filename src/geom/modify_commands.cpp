// Feature 017 (design §4.3, §5.1; REQ-017-01 to 08): ROTATE, SCALE and
// MIRROR, one state machine for the three.

#include "detail/draft_command.hpp"

#include <fem/geom/modify.hpp>

#include <cmath>
#include <cstdint>
#include <memory>
#include <numbers>
#include <optional>
#include <span>
#include <string_view>
#include <vector>

namespace fem::geom::detail {

namespace {

constexpr double kDegree = std::numbers::pi / 180.0;

// The polar angle of `v` in the XY plane, in degrees (REQ-017-04).
double polarDegrees(const Vec3& v)
{
    return std::atan2(v.y(), v.x()) / kDegree;
}

// ROTATE (REQ-017-06): Select objects, BasePoint, RotationAngle with
// Reference (ReferenceAngle, NewAngle) and Copy.
// SCALE (REQ-017-08): Select objects, BasePoint, ScaleFactor with Reference
// (ReferenceLength, NewLength) and Copy.
// MIRROR (REQ-017-07): Select objects, MirrorFirst, MirrorSecond,
// EraseSource (Yes, No; Enter is No).
// A point is taken where a number is asked (REQ-017-04): at an angle its
// polar angle from the base point, at a factor or a length its distance to
// the base point; the reference may also be given by two points. Done in
// place, the entities keep their ids; copies are new entities on the layer
// and with the color of their originals, without lineage (REQ-017-02).
class ModifyCommand final : public DraftCommand
{
public:
    explicit ModifyCommand(CommandName name)
        : m_name(name)
    {}

    Outcome start(std::span<const EntityId> preselected, Context& context) override
    {
        if (preselected.empty()) {
            return Outcome::Continue;
        }
        m_selection.assign(preselected.begin(), preselected.end());
        return confirm(context);
    }

    [[nodiscard]] Prompt prompt() const override
    {
        const bool rotate = m_name == CommandName::Rotate;
        switch (m_step) {
        case Step::Select:
            return {.id = PromptId::SelectObjects, .options = {}};
        case Step::Base:
            return {.id = PromptId::BasePoint, .options = {}};
        case Step::Value:
            return {.id = rotate ? PromptId::RotationAngle : PromptId::ScaleFactor,
                    .options = {OptionId::Copy, OptionId::Reference}};
        case Step::ReferenceFirst:
            return {.id = rotate ? PromptId::ReferenceAngle : PromptId::ReferenceLength,
                    .options = {}};
        case Step::ReferenceSecond:
            return {.id = PromptId::SecondPoint, .options = {}};
        case Step::NewValue:
            return {.id = rotate ? PromptId::NewAngle : PromptId::NewLength, .options = {}};
        case Step::MirrorFirst:
            return {.id = PromptId::MirrorFirst, .options = {}};
        case Step::MirrorSecond:
            return {.id = PromptId::MirrorSecond, .options = {}};
        case Step::Erase:
            break;
        }
        return {.id = PromptId::EraseSource, .options = {OptionId::Yes, OptionId::No}};
    }

    [[nodiscard]] InputKind inputKind() const override
    {
        const InputKind value =
            m_name == CommandName::Rotate ? InputKind::Angle : InputKind::Number;
        switch (m_step) {
        case Step::Select:
        case Step::Erase:
            return InputKind::Text;
        case Step::Base:
        case Step::MirrorFirst:
            return InputKind::Point;
        case Step::Value:
        case Step::ReferenceFirst:
        case Step::NewValue:
            return value;
        case Step::ReferenceSecond:
        case Step::MirrorSecond:
            break;
        }
        return InputKind::PointFromPrevious;
    }

    [[nodiscard]] bool wantsPoint() const override
    {
        return m_step != Step::Select && m_step != Step::Erase;
    }
    [[nodiscard]] bool wantsSelection() const override { return m_step == Step::Select; }

    [[nodiscard]] std::optional<Vec3> referencePoint() const override
    {
        switch (m_step) {
        case Step::Value:
        case Step::NewValue:
            return m_base;
        case Step::ReferenceSecond:
        case Step::MirrorSecond:
            return m_first;
        default:
            return std::nullopt;
        }
    }

    [[nodiscard]] std::optional<OptionId> optionFor(std::string_view keyword) const override
    {
        if (m_step == Step::Value) {
            if (keyword == "C" || keyword == "COPY") {
                return OptionId::Copy;
            }
            if (keyword == "R" || keyword == "REFERENCE") {
                return OptionId::Reference;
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

    Outcome option(OptionId option, Context& context) override
    {
        switch (option) {
        case OptionId::Copy:
            m_copy = true;
            return Outcome::Continue;
        case OptionId::Reference:
            m_step = Step::ReferenceFirst;
            return Outcome::Continue;
        case OptionId::Yes:
        case OptionId::No:
            if (m_mirror) {
                apply(*m_mirror, option == OptionId::Yes, context);
            }
            return Outcome::Finished;
        default:
            return Outcome::Continue;
        }
    }

    void feedSelection(std::span<const EntityId> ids) override
    {
        m_selection.assign(ids.begin(), ids.end());
    }

    Outcome enter(Context& context) override
    {
        if (m_step == Step::Select) {
            return confirm(context);
        }
        if (m_step == Step::Erase) {
            return option(OptionId::No, context);
        }
        return Outcome::Finished;
    }

    Outcome feedNumber(double value, Context& context) override
    {
        switch (m_step) {
        case Step::Value:
        case Step::NewValue:
            return take(value, context);
        case Step::ReferenceFirst:
            return setReference(value, context);
        default:
            return DraftCommand::feedNumber(value, context);
        }
    }

    Outcome feedPoint(const Vec3& point, Context& context) override
    {
        switch (m_step) {
        case Step::Base:
            m_base = point;
            m_step = Step::Value;
            return Outcome::Continue;
        case Step::Value:
        case Step::NewValue:
            return take(valueOf(point), context);
        case Step::ReferenceFirst:
        case Step::MirrorFirst:
            m_first = point;
            m_step = m_step == Step::MirrorFirst ? Step::MirrorSecond : Step::ReferenceSecond;
            return Outcome::Continue;
        case Step::ReferenceSecond: {
            const Vec3 d = point - m_first.value_or(point);
            return setReference(m_name == CommandName::Rotate ? polarDegrees(d) : d.norm(),
                                context);
        }
        case Step::MirrorSecond:
            m_mirror =
                Similarity::mirror(m_first.value_or(point), point, context.drawing().tolerance());
            if (!m_mirror) {
                context.message(MessageId::ZeroLength);
                return Outcome::Continue;
            }
            m_step = Step::Erase;
            return Outcome::Continue;
        case Step::Select:
        case Step::Erase:
            break;
        }
        return Outcome::Continue;
    }

    void finish(Context& /*context*/) override {}

    [[nodiscard]] Preview preview(const std::optional<Vec3>& cursor,
                                  const Drawing& drawing) const override
    {
        Preview result = DraftCommand::preview(cursor, drawing);
        std::optional<Similarity> s;
        if (m_step == Step::Erase) {
            s = m_mirror;
        } else if (cursor && m_step == Step::MirrorSecond) {
            s = Similarity::mirror(m_first.value_or(*cursor), *cursor, drawing.tolerance());
        } else if (cursor && (m_step == Step::Value || m_step == Step::NewValue)) {
            s = similarity(valueOf(*cursor), drawing.tolerance());
        }
        if (s) {
            for (const Entity& entity : entitiesOf(drawing, m_selection)) {
                result.ghosts.push_back(transformed(entity, *s, entity.id));
            }
        }
        return result;
    }

private:
    enum class Step : std::uint8_t {
        Select,
        Base,
        Value,
        ReferenceFirst,
        ReferenceSecond,
        NewValue,
        MirrorFirst,
        MirrorSecond,
        Erase,
    };

    Outcome confirm(Context& context)
    {
        if (!keepEditable(m_selection, context)) {
            return Outcome::Finished;
        }
        m_step = m_name == CommandName::Mirror ? Step::MirrorFirst : Step::Base;
        return Outcome::Continue;
    }

    // The value of a point at the angle or factor prompt.
    [[nodiscard]] double valueOf(const Vec3& point) const
    {
        const Vec3 d = point - m_base.value_or(point);
        return m_name == CommandName::Rotate ? polarDegrees(d) : d.norm();
    }

    // The transformation for a value typed or pointed at the angle or factor
    // prompt (the new one after a reference); none for a factor at or below
    // tol.
    [[nodiscard]] std::optional<Similarity> similarity(double value, double tol) const
    {
        const Vec3 base = m_base.value_or(Vec3::Zero());
        const bool referenced = m_step == Step::NewValue;
        if (m_name == CommandName::Rotate) {
            return Similarity::rotationZ(base,
                                         (value - (referenced ? m_reference : 0.0)) * kDegree);
        }
        const double factor = referenced ? value / m_reference : value;
        if (!(factor > tol)) {
            return std::nullopt;
        }
        return Similarity::scaling(base, factor);
    }

    // The reference angle, or the reference length (refused at or below
    // tol); then the new one is asked.
    Outcome setReference(double value, Context& context)
    {
        if (m_name == CommandName::Scale && !(value > context.drawing().tolerance())) {
            context.message(MessageId::ZeroLength);
            return Outcome::Continue;
        }
        m_reference = value;
        m_step = Step::NewValue;
        return Outcome::Continue;
    }

    Outcome take(double value, Context& context)
    {
        const auto s = similarity(value, context.drawing().tolerance());
        if (!s) {
            context.message(MessageId::ZeroLength);
            return Outcome::Continue;
        }
        apply(*s, !m_copy, context);
        return Outcome::Finished;
    }

    void apply(const Similarity& s, bool inPlace, Context& context)
    {
        Drawing& drawing = context.drawing();
        const std::vector<Entity> entities = entitiesOf(drawing, m_selection);
        DrawingEdit edit;
        edit.added.reserve(entities.size());
        for (const Entity& entity : entities) {
            if (inPlace) {
                edit.removed.push_back(entity);
                edit.added.push_back(transformed(entity, s, entity.id));
            } else {
                edit.added.push_back(transformed(entity, s, drawing.nextId()));
            }
        }
        context.apply(edit);
        const MessageId done = m_name == CommandName::Rotate  ? MessageId::EntitiesRotated
                               : m_name == CommandName::Scale ? MessageId::EntitiesScaled
                                                              : MessageId::EntitiesMirrored;
        context.message(done, static_cast<int>(entities.size()));
    }

    CommandName m_name;
    Step m_step = Step::Select;
    std::vector<EntityId> m_selection;
    std::optional<Vec3> m_base;
    std::optional<Vec3> m_first;        // of the reference, or of the mirror line
    double m_reference = 0.0;           // the reference angle (degrees) or length
    bool m_copy = false;                // Copy: the originals stay
    std::optional<Similarity> m_mirror; // the mirror, once its line is given
};

} // namespace

std::unique_ptr<DraftCommand> makeModifyCommand(CommandName name)
{
    return std::make_unique<ModifyCommand>(name);
}

} // namespace fem::geom::detail
