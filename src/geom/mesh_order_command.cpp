// Feature 028, T04 (REQ-028-13): MESHORDER, the order of the elements the
// MESH makes.

#include "detail/draft_command.hpp"

#include <fem/geom/drawing.hpp>

#include <memory>
#include <optional>
#include <string_view>

namespace fem::geom::detail {

namespace {

// REQ-028-13: "Element order [Linear/Quadratic]"; L or Q makes it the order
// of the drawing, one undo step (none when it already is), and ends; Enter
// keeps it.
class MeshOrderCommand final : public DraftCommand
{
public:
    [[nodiscard]] Prompt prompt() const override
    {
        return {.id = PromptId::MeshOrder,
                .options = {OptionId::OrderLinear, OptionId::OrderQuadratic}};
    }
    [[nodiscard]] InputKind inputKind() const override { return InputKind::Text; }
    [[nodiscard]] bool wantsPoint() const override { return false; }

    [[nodiscard]] std::optional<OptionId> optionFor(std::string_view keyword) const override
    {
        if (keyword == "L" || keyword == "LINEAR") {
            return OptionId::OrderLinear;
        }
        if (keyword == "Q" || keyword == "QUADRATIC") {
            return OptionId::OrderQuadratic;
        }
        return std::nullopt;
    }

    Outcome option(OptionId option, Context& context) override
    {
        if (option != OptionId::OrderLinear && option != OptionId::OrderQuadratic) {
            context.message(MessageId::InvalidInput);
            return Outcome::Continue;
        }
        const bool quadratic = option == OptionId::OrderQuadratic;
        MeshSettings settings = context.drawing().meshSettings();
        settings.order = quadratic ? ElementOrder::Quadratic : ElementOrder::Linear;
        const DrawingEdit edit = changeMeshSettings(context.drawing(), settings);
        if (!edit.empty()) {
            context.apply(edit);
        }
        context.message(quadratic ? MessageId::MeshOrderQuadratic : MessageId::MeshOrderLinear);
        return Outcome::Finished;
    }

    Outcome feedPoint(const Vec3& /*point*/, Context& context) override
    {
        context.message(MessageId::InvalidInput);
        return Outcome::Continue;
    }

    Outcome enter(Context& /*context*/) override { return Outcome::Finished; }

    void finish(Context& /*context*/) override {}
};

} // namespace

std::unique_ptr<DraftCommand> makeMeshOrderCommand()
{
    return std::make_unique<MeshOrderCommand>();
}

} // namespace fem::geom::detail
