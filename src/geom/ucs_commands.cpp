// Feature 019, T09 to T11 (design §5.3; REQ-019-02 to 05, 10, 11, 34): the
// UCS and PLAN commands. The current UCS changes outside the undo; the
// named UCS saved and deleted are edits of the command (one undo step).

#include "detail/draft_command.hpp"

#include <fem/geom/ucs.hpp>

#include <algorithm>
#include <array>
#include <cctype>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace fem::geom::detail {

namespace {

// REQ-019-04: the UCS Previous goes back to.
constexpr std::size_t kHistory = 10;
// X, Y and Z turn by this when Enter is given.
constexpr double kDefaultRotation = 90.0;

std::string_view trimmed(std::string_view text)
{
    const auto blank = [](char c) { return std::isspace(static_cast<unsigned char>(c)) != 0; };
    while (!text.empty() && blank(text.front())) {
        text.remove_prefix(1);
    }
    while (!text.empty() && blank(text.back())) {
        text.remove_suffix(1);
    }
    return text;
}

std::string upper(std::string_view text)
{
    std::string result(text);
    std::ranges::transform(result, result.begin(), [](char c) {
        return static_cast<char>(std::toupper(static_cast<unsigned char>(c)));
    });
    return result;
}

MessageId messageOf(UcsRefusal refusal) noexcept
{
    switch (refusal) {
    case UcsRefusal::EmptyName:
    case UcsRefusal::BadName:
        return MessageId::UcsNameInvalid;
    case UcsRefusal::Reserved:
        return MessageId::UcsNameReserved;
    case UcsRefusal::NameTaken:
        return MessageId::UcsNameTaken;
    case UcsRefusal::UnknownUcs:
        break;
    }
    return MessageId::UcsUnknown;
}

void unknown(Context& context, std::string_view name)
{
    context.list(MessageId::UcsUnknown, {std::string(name)});
}

// REQ-019-02: World, Origin, 3point, Object, View, X, Y, Z, ZAxis, Previous
// and Named; a point at the first prompt is the origin, Enter the World.
class UcsCommand final : public DraftCommand
{
public:
    [[nodiscard]] Prompt prompt() const override
    {
        switch (m_step) {
        case Step::Start:
            return {.id = PromptId::UcsOrigin,
                    .options = {OptionId::World, OptionId::Origin, OptionId::ThreePoint,
                                OptionId::ObjectPlane, OptionId::View, OptionId::AxisX,
                                OptionId::AxisY, OptionId::AxisZ, OptionId::ZAxis,
                                OptionId::Previous, OptionId::Named}};
        case Step::Origin:
        case Step::ThreeOrigin:
        case Step::ZOrigin:
            return {.id = PromptId::UcsNewOrigin, .options = {}};
        case Step::ThreeX:
            return {.id = PromptId::UcsXAxisPoint, .options = {}};
        case Step::ThreeXY:
            return {.id = PromptId::UcsXYPoint, .options = {}};
        case Step::Object:
            return {.id = PromptId::UcsObject, .options = {}};
        case Step::Rotation:
            return {.id = PromptId::UcsRotation, .options = {}};
        case Step::ZPoint:
            return {.id = PromptId::UcsZAxisPoint, .options = {}};
        case Step::NamedOption:
            return {
                .id = PromptId::UcsNamedOption,
                .options = {OptionId::Restore, OptionId::Save, OptionId::Delete, OptionId::List}};
        case Step::Name:
            return {.id = PromptId::UcsName, .options = {}};
        case Step::Replace:
            return {.id = PromptId::UcsReplace, .options = {OptionId::Yes, OptionId::No}};
        }
        return {};
    }

    [[nodiscard]] InputKind inputKind() const override
    {
        switch (m_step) {
        case Step::Start:
        case Step::Origin:
        case Step::ThreeOrigin:
        case Step::ZOrigin:
            return InputKind::Point;
        case Step::ThreeX:
        case Step::ThreeXY:
        case Step::ZPoint:
            return InputKind::PointFromPrevious;
        case Step::Object:
            return InputKind::Pick;
        case Step::Rotation:
            return InputKind::Angle;
        case Step::NamedOption:
        case Step::Name:
        case Step::Replace:
            break;
        }
        return InputKind::Text;
    }

    [[nodiscard]] bool wantsPoint() const override
    {
        return inputKind() == InputKind::Point || inputKind() == InputKind::PointFromPrevious;
    }

    [[nodiscard]] bool wantsText() const override
    {
        return m_step == Step::NamedOption || m_step == Step::Name;
    }

    [[nodiscard]] std::optional<Vec3> referencePoint() const override
    {
        if (m_step == Step::ThreeX || m_step == Step::ZPoint) {
            return m_origin;
        }
        if (m_step == Step::ThreeXY) {
            return m_onX;
        }
        return std::nullopt;
    }

    [[nodiscard]] std::optional<OptionId> optionFor(std::string_view keyword) const override
    {
        if (m_step == Step::Replace) {
            if (keyword == "Y" || keyword == "YES") {
                return OptionId::Yes;
            }
            if (keyword == "N" || keyword == "NO") {
                return OptionId::No;
            }
            return std::nullopt;
        }
        if (m_step != Step::Start) {
            return std::nullopt;
        }
        struct Word
        {
            std::string_view text;
            std::string_view alias;
            OptionId option;
        };
        static constexpr std::array<Word, 11> kWords = {{
            {.text = "WORLD", .alias = "W", .option = OptionId::World},
            {.text = "ORIGIN", .alias = "O", .option = OptionId::Origin},
            {.text = "3POINT", .alias = "3P", .option = OptionId::ThreePoint},
            {.text = "OBJECT", .alias = "OB", .option = OptionId::ObjectPlane},
            {.text = "VIEW", .alias = "V", .option = OptionId::View},
            {.text = "X", .alias = "X", .option = OptionId::AxisX},
            {.text = "Y", .alias = "Y", .option = OptionId::AxisY},
            {.text = "Z", .alias = "Z", .option = OptionId::AxisZ},
            {.text = "ZAXIS", .alias = "ZA", .option = OptionId::ZAxis},
            {.text = "PREVIOUS", .alias = "P", .option = OptionId::Previous},
            {.text = "NAMED", .alias = "NA", .option = OptionId::Named},
        }};
        for (const Word& word : kWords) {
            if (keyword == word.text || keyword == word.alias) {
                return word.option;
            }
        }
        return std::nullopt;
    }

    Outcome option(OptionId option, Context& context) override
    {
        const Ucs& current = context.drawing().currentUcs();
        switch (option) {
        case OptionId::World:
            change(context, Ucs{});
            return Outcome::Finished;
        case OptionId::Origin:
            m_step = Step::Origin;
            return Outcome::Continue;
        case OptionId::ThreePoint:
            m_step = Step::ThreeOrigin;
            return Outcome::Continue;
        case OptionId::ObjectPlane:
            m_step = Step::Object;
            return Outcome::Continue;
        case OptionId::View:
            change(context, ucsFromView(current, context.view()));
            return Outcome::Finished;
        case OptionId::AxisX:
        case OptionId::AxisY:
        case OptionId::AxisZ:
            m_axis = option == OptionId::AxisX ? 0 : (option == OptionId::AxisY ? 1 : 2);
            m_step = Step::Rotation;
            return Outcome::Continue;
        case OptionId::ZAxis:
            m_step = Step::ZOrigin;
            return Outcome::Continue;
        case OptionId::Previous:
            previous(context);
            return Outcome::Finished;
        case OptionId::Named:
            m_step = Step::NamedOption;
            return Outcome::Continue;
        case OptionId::Yes:
            return save(context);
        case OptionId::No:
            m_step = Step::Name;
            return Outcome::Continue;
        default:
            break;
        }
        return Outcome::Continue;
    }

    Outcome feedPoint(const Vec3& point, Context& context) override
    {
        const Ucs& current = context.drawing().currentUcs();
        const double tol = context.drawing().tolerance();
        switch (m_step) {
        case Step::Start:
        case Step::Origin: {
            Ucs moved = current;
            moved.origin = point;
            change(context, moved);
            return Outcome::Finished;
        }
        case Step::ThreeOrigin:
            m_origin = point;
            m_step = Step::ThreeX;
            return Outcome::Continue;
        case Step::ThreeX:
            if (!((point - m_origin).norm() > tol)) {
                context.message(MessageId::UcsPointsInvalid);
                return Outcome::Continue;
            }
            m_onX = point;
            m_step = Step::ThreeXY;
            return Outcome::Continue;
        case Step::ThreeXY:
            return made(ucsFrom3Points(m_origin, m_onX, point, tol), context);
        case Step::ZOrigin:
            m_origin = point;
            m_step = Step::ZPoint;
            return Outcome::Continue;
        case Step::ZPoint:
            return made(ucsFromZAxis(m_origin, point, tol), context);
        default:
            break;
        }
        context.message(MessageId::InvalidInput);
        return Outcome::Continue;
    }

    Outcome feedNumber(double value, Context& context) override
    {
        if (m_step != Step::Rotation) {
            return DraftCommand::feedNumber(value, context);
        }
        change(context, ucsRotated(context.drawing().currentUcs(), m_axis, value));
        return Outcome::Finished;
    }

    Outcome feedPick(EntityId entity, const Ray& ray, Context& context) override
    {
        const Drawing& drawing = context.drawing();
        const Entity* picked = drawing.find(entity);
        if (m_step != Step::Object || picked == nullptr) {
            return DraftCommand::feedPick(entity, ray, context);
        }
        const auto ucs = ucsFromObject(drawing.currentUcs(), *picked, drawing.tolerance());
        if (!ucs) {
            context.message(MessageId::UcsObjectNotPlanar);
            return Outcome::Continue;
        }
        change(context, *ucs);
        return Outcome::Finished;
    }

    Outcome feedText(std::string_view text, Context& context) override
    {
        text = trimmed(text);
        if (m_step == Step::NamedOption) {
            const std::string word = upper(text);
            if (word.empty()) {
                return Outcome::Finished;
            }
            if (word == "?") {
                std::vector<std::string> names;
                for (const NamedUcs& named : context.drawing().namedUcs()) {
                    names.push_back(named.name);
                }
                context.list(MessageId::UcsList, std::move(names));
                return Outcome::Finished;
            }
            if (word == "R" || word == "RESTORE") {
                m_action = Action::Restore;
            } else if (word == "S" || word == "SAVE") {
                m_action = Action::Save;
            } else if (word == "D" || word == "DEL" || word == "DELETE") {
                m_action = Action::Delete;
            } else {
                context.message(MessageId::InvalidInput);
                return Outcome::Continue;
            }
            m_step = Step::Name;
            return Outcome::Continue;
        }
        if (m_step != Step::Name) {
            return DraftCommand::feedText(text, context);
        }
        if (text.empty()) {
            return Outcome::Finished;
        }
        m_name = std::string(text);
        const Drawing& drawing = context.drawing();
        const NamedUcs* named = drawing.findUcs(text);
        switch (m_action) {
        case Action::Restore:
            if (named == nullptr) {
                unknown(context, text);
                return Outcome::Continue;
            }
            change(context, named->ucs);
            return Outcome::Finished;
        case Action::Delete: {
            if (named == nullptr) {
                unknown(context, text);
                return Outcome::Continue;
            }
            const auto edit = deleteUcs(drawing, named->id);
            if (edit) {
                context.apply(*edit);
            }
            return Outcome::Finished;
        }
        case Action::Save:
            if (named != nullptr) {
                m_step = Step::Replace; // REQ-019-05: ask before replacing
                return Outcome::Continue;
            }
            return save(context);
        }
        return Outcome::Finished;
    }

    Outcome enter(Context& context) override
    {
        const Ucs& current = context.drawing().currentUcs();
        switch (m_step) {
        case Step::Start:
            change(context, Ucs{});
            return Outcome::Finished;
        case Step::ThreeOrigin:
            m_origin = current.origin;
            m_step = Step::ThreeX;
            return Outcome::Continue;
        case Step::ThreeX:
            m_onX = m_origin + current.x;
            m_step = Step::ThreeXY;
            return Outcome::Continue;
        case Step::ThreeXY:
            return feedPoint(m_origin + current.y, context);
        case Step::ZOrigin:
            m_origin = current.origin;
            m_step = Step::ZPoint;
            return Outcome::Continue;
        case Step::ZPoint:
            return feedPoint(m_origin + current.z(), context);
        case Step::Rotation:
            return feedNumber(kDefaultRotation, context);
        case Step::Replace:
            m_step = Step::Name;
            return Outcome::Continue;
        case Step::Origin:
        case Step::Object:
        case Step::NamedOption:
        case Step::Name:
            break;
        }
        return Outcome::Finished;
    }

    void finish(Context& /*context*/) override {}

private:
    enum class Step : std::uint8_t {
        Start,
        Origin,
        ThreeOrigin,
        ThreeX,
        ThreeXY,
        Object,
        Rotation,
        ZOrigin,
        ZPoint,
        NamedOption,
        Name,
        Replace,
    };
    enum class Action : std::uint8_t { Restore, Save, Delete };

    // REQ-019-04, 11: the UCS made current, the one before it remembered.
    static void change(Context& context, const Ucs& ucs)
    {
        Drawing& drawing = context.drawing();
        std::vector<Ucs>& history = context.ucsHistory();
        history.push_back(drawing.currentUcs());
        if (history.size() > kHistory) {
            history.erase(history.begin());
        }
        drawing.setCurrentUcs(ucs);
    }

    static void previous(Context& context)
    {
        std::vector<Ucs>& history = context.ucsHistory();
        if (history.empty()) {
            context.message(MessageId::NoPreviousUcs);
            return;
        }
        context.drawing().setCurrentUcs(history.back());
        history.pop_back();
    }

    // The UCS of 3point or ZAxis, or the prompt again (REQ-019-03).
    static Outcome made(const std::optional<Ucs>& ucs, Context& context)
    {
        if (!ucs) {
            context.message(MessageId::UcsPointsInvalid);
            return Outcome::Continue;
        }
        change(context, *ucs);
        return Outcome::Finished;
    }

    Outcome save(Context& context)
    {
        Drawing& drawing = context.drawing();
        const auto edit = saveUcs(drawing, m_name, drawing.currentUcs());
        if (!edit) {
            context.message(messageOf(edit.error()));
            m_step = Step::Name;
            return Outcome::Continue;
        }
        context.apply(*edit);
        return Outcome::Finished;
    }

    Step m_step = Step::Start;
    Action m_action = Action::Restore;
    int m_axis = 2;
    Vec3 m_origin = Vec3::Zero();
    Vec3 m_onX = Vec3::Zero();
    std::string m_name;
};

// REQ-019-10: the view looking at the XY of the current UCS (Enter), of the
// World or of a named UCS.
class PlanCommand final : public DraftCommand
{
public:
    [[nodiscard]] Prompt prompt() const override
    {
        if (m_named) {
            return {.id = PromptId::PlanName, .options = {}};
        }
        return {.id = PromptId::PlanOption,
                .options = {OptionId::Current, OptionId::World, OptionId::Named}};
    }

    [[nodiscard]] InputKind inputKind() const override { return InputKind::Text; }
    [[nodiscard]] bool wantsPoint() const override { return false; }
    [[nodiscard]] bool wantsText() const override { return m_named; }

    [[nodiscard]] std::optional<OptionId> optionFor(std::string_view keyword) const override
    {
        if (m_named) {
            return std::nullopt;
        }
        if (keyword == "C" || keyword == "CURRENT") {
            return OptionId::Current;
        }
        if (keyword == "W" || keyword == "WORLD") {
            return OptionId::World;
        }
        if (keyword == "NA" || keyword == "NAMED") {
            return OptionId::Named;
        }
        return std::nullopt;
    }

    Outcome option(OptionId option, Context& context) override
    {
        if (option == OptionId::Named) {
            m_named = true;
            return Outcome::Continue;
        }
        context.requestPlan(option == OptionId::World ? Ucs{} : context.drawing().currentUcs());
        return Outcome::Finished;
    }

    Outcome feedPoint(const Vec3& /*point*/, Context& context) override
    {
        context.message(MessageId::InvalidInput);
        return Outcome::Continue;
    }

    Outcome feedText(std::string_view text, Context& context) override
    {
        text = trimmed(text);
        if (text.empty()) {
            return Outcome::Finished;
        }
        const NamedUcs* named = context.drawing().findUcs(text);
        if (named == nullptr) {
            unknown(context, text);
            return Outcome::Continue;
        }
        context.requestPlan(named->ucs);
        return Outcome::Finished;
    }

    Outcome enter(Context& context) override
    {
        if (!m_named) {
            context.requestPlan(context.drawing().currentUcs());
        }
        return Outcome::Finished;
    }

    void finish(Context& /*context*/) override {}

private:
    bool m_named = false; // Named: the name is asked
};

} // namespace

std::unique_ptr<DraftCommand> makeUcsCommand(CommandName name)
{
    if (name == CommandName::Plan) {
        return std::make_unique<PlanCommand>();
    }
    return std::make_unique<UcsCommand>();
}

} // namespace fem::geom::detail
