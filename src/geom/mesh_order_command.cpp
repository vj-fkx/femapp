// Feature 028, T04 (REQ-028-13): MESHORDER, the order of the elements the
// MESH makes; feature 029, T02 (REQ-029-10): and the quadratic family.

#include "detail/draft_command.hpp"

#include <fem/geom/drawing.hpp>

#include <memory>
#include <optional>
#include <string_view>

namespace fem::geom::detail {

namespace {

// REQ-028-13: "Element order [Linear/Quadratic/Family]"; L or Q makes it the
// order of the drawing, one undo step (none when it already is), and ends;
// Enter keeps it. REQ-029-10: Family asks "Quadratic family
// [Serendipity/Lagrange]"; S or L makes it the family, likewise.
class MeshOrderCommand final : public DraftCommand
{
public:
    [[nodiscard]] Prompt prompt() const override
    {
        if (m_family) {
            return {.id = PromptId::MeshFamily,
                    .options = {OptionId::FamilySerendipity, OptionId::FamilyLagrange}};
        }
        return {
            .id = PromptId::MeshOrder,
            .options = {OptionId::OrderLinear, OptionId::OrderQuadratic, OptionId::OrderFamily}};
    }
    [[nodiscard]] InputKind inputKind() const override { return InputKind::Text; }
    [[nodiscard]] bool wantsPoint() const override { return false; }

    [[nodiscard]] std::optional<OptionId> optionFor(std::string_view keyword) const override
    {
        if (m_family) {
            if (keyword == "S" || keyword == "SERENDIPITY") {
                return OptionId::FamilySerendipity;
            }
            if (keyword == "L" || keyword == "LA" || keyword == "LAGRANGE") {
                return OptionId::FamilyLagrange;
            }
            return std::nullopt;
        }
        if (keyword == "L" || keyword == "LINEAR") {
            return OptionId::OrderLinear;
        }
        if (keyword == "Q" || keyword == "QUADRATIC") {
            return OptionId::OrderQuadratic;
        }
        if (keyword == "F" || keyword == "FAMILY") {
            return OptionId::OrderFamily;
        }
        return std::nullopt;
    }

    Outcome option(OptionId option, Context& context) override
    {
        MeshSettings settings = context.drawing().meshSettings();
        MessageId said = MessageId::InvalidInput;
        if (m_family) {
            if (option != OptionId::FamilySerendipity && option != OptionId::FamilyLagrange) {
                context.message(MessageId::InvalidInput);
                return Outcome::Continue;
            }
            const bool lagrange = option == OptionId::FamilyLagrange;
            settings.family = lagrange ? ElementFamily::Lagrange : ElementFamily::Serendipity;
            said = lagrange ? MessageId::MeshFamilyLagrange : MessageId::MeshFamilySerendipity;
        } else if (option == OptionId::OrderFamily) {
            m_family = true;
            return Outcome::Continue;
        } else if (option == OptionId::OrderLinear || option == OptionId::OrderQuadratic) {
            const bool quadratic = option == OptionId::OrderQuadratic;
            settings.order = quadratic ? ElementOrder::Quadratic : ElementOrder::Linear;
            said = quadratic ? MessageId::MeshOrderQuadratic : MessageId::MeshOrderLinear;
        } else {
            context.message(MessageId::InvalidInput);
            return Outcome::Continue;
        }
        const DrawingEdit edit = changeMeshSettings(context.drawing(), settings);
        if (!edit.empty()) {
            context.apply(edit);
        }
        context.message(said);
        return Outcome::Finished;
    }

    Outcome feedPoint(const Vec3& /*point*/, Context& context) override
    {
        context.message(MessageId::InvalidInput);
        return Outcome::Continue;
    }

    Outcome enter(Context& /*context*/) override { return Outcome::Finished; }

    void finish(Context& /*context*/) override {}

private:
    bool m_family = false; // asking the family (REQ-029-10)
};

} // namespace

std::unique_ptr<DraftCommand> makeMeshOrderCommand()
{
    return std::make_unique<MeshOrderCommand>();
}

} // namespace fem::geom::detail
