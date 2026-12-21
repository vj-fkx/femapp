#pragma once

// Feature 026 (REQ-026-08, 17, 18): what MESHSOLID and MESHSWEEP share: the
// selection, the loop of options, and the number and the grading of the layers.

#include "detail/draft_command.hpp"

#include <cmath>
#include <cstdint>
#include <functional>
#include <optional>
#include <span>
#include <string_view>
#include <vector>

namespace fem::geom::detail {

// "Select ...", then the options until Enter or Exit. Each option applied is
// one DrawingEdit of the entities it changed, an undo step of its own, as
// in MESHREGION.
class MeshLayerCommand : public DraftCommand
{
public:
    Outcome start(std::span<const EntityId> preselected, Context& context) override
    {
        if (preselected.empty()) {
            return Outcome::Continue;
        }
        m_ids.assign(preselected.begin(), preselected.end());
        return choose(context);
    }

    [[nodiscard]] Prompt prompt() const override
    {
        switch (m_step) {
        case Step::Select:
            return {.id = selectPrompt(), .options = {}};
        case Step::Layers:
            return {.id = PromptId::MeshLayers, .options = {OptionId::Auto}};
        case Step::Grading:
            return {.id = PromptId::MeshGrading,
                    .options = {OptionId::GradeNone, OptionId::GradeStart, OptionId::GradeEnd,
                                OptionId::GradeBoth}};
        case Step::Ratio:
            return {.id = PromptId::MeshGradingRatio, .options = {}};
        case Step::Own:
            return ownPrompt();
        case Step::Option:
            break;
        }
        return optionPrompt();
    }

    [[nodiscard]] InputKind inputKind() const override
    {
        switch (m_step) {
        case Step::Layers:
        case Step::Ratio:
            return InputKind::Number;
        case Step::Own:
            return ownKind();
        default:
            break;
        }
        return InputKind::Text;
    }

    [[nodiscard]] bool wantsPoint() const override { return false; }
    [[nodiscard]] bool wantsSelection() const override { return m_step == Step::Select; }

    void feedSelection(std::span<const EntityId> ids) override
    {
        m_ids.assign(ids.begin(), ids.end());
    }

    [[nodiscard]] std::optional<OptionId> optionFor(std::string_view keyword) const override
    {
        switch (m_step) {
        case Step::Option:
            if (keyword == "L" || keyword == "LAYERS") {
                return OptionId::Layers;
            }
            if (keyword == "G" || keyword == "GRADING") {
                return OptionId::Grading;
            }
            if (keyword == "EXIT") {
                return OptionId::Exit;
            }
            return ownOption(keyword);
        case Step::Own:
            return ownOption(keyword);
        case Step::Layers:
            if (keyword == "A" || keyword == "AUTO") {
                return OptionId::Auto;
            }
            break;
        case Step::Grading:
            if (keyword == "N" || keyword == "NONE") {
                return OptionId::GradeNone;
            }
            if (keyword == "S" || keyword == "START") {
                return OptionId::GradeStart;
            }
            if (keyword == "E" || keyword == "END") {
                return OptionId::GradeEnd;
            }
            if (keyword == "B" || keyword == "BOTH") {
                return OptionId::GradeBoth;
            }
            break;
        default:
            break;
        }
        return std::nullopt;
    }

    Outcome option(OptionId option, Context& context) override
    {
        switch (option) {
        case OptionId::Layers:
            m_step = Step::Layers;
            return Outcome::Continue;
        case OptionId::Grading:
            m_step = Step::Grading;
            return Outcome::Continue;
        case OptionId::Exit:
            return Outcome::Finished;
        case OptionId::GradeNone:
            m_step = Step::Option;
            changeLayers(
                [](LayerOptions& layers) {
                    layers.grading = LayerOptions::Grading::None;
                    layers.ratio = 1.0;
                },
                context);
            return Outcome::Continue;
        case OptionId::GradeStart:
            return askRatio(LayerOptions::Grading::Start);
        case OptionId::GradeEnd:
            return askRatio(LayerOptions::Grading::End);
        case OptionId::GradeBoth:
            return askRatio(LayerOptions::Grading::Both);
        case OptionId::Auto:
            if (m_step == Step::Layers) {
                m_step = Step::Option;
                changeLayers([](LayerOptions& layers) { layers.count.reset(); }, context);
                return Outcome::Continue;
            }
            break;
        default:
            break;
        }
        return applyOption(option, context);
    }

    Outcome feedPoint(const Vec3& /*point*/, Context& context) override
    {
        context.message(MessageId::InvalidInput);
        return Outcome::Continue;
    }

    Outcome feedNumber(double value, Context& context) override
    {
        if (m_step == Step::Layers) {
            if (std::round(value) != value || value < 1.0 || value > kMaxLayers) {
                context.message(MessageId::BadDivisions);
                return Outcome::Continue;
            }
            m_step = Step::Option;
            const int count = static_cast<int>(value);
            changeLayers([count](LayerOptions& layers) { layers.count = count; }, context);
            return Outcome::Continue;
        }
        if (m_step == Step::Ratio) {
            if (!std::isfinite(value) || value < 1.0) {
                context.message(MessageId::BadGradingRatio);
                return Outcome::Continue;
            }
            m_step = Step::Option;
            changeLayers(
                [value, grading = m_grading](LayerOptions& layers) {
                    layers.grading = grading;
                    layers.ratio = value;
                },
                context);
            return Outcome::Continue;
        }
        return DraftCommand::feedNumber(value, context);
    }

    // Enter keeps what each has; at the options it ends the command.
    Outcome enter(Context& context) override
    {
        if (m_step == Step::Select) {
            return choose(context);
        }
        if (m_step == Step::Option) {
            return Outcome::Finished;
        }
        m_step = Step::Option;
        return Outcome::Continue;
    }

    void finish(Context& /*context*/) override {}

protected:
    // Own: a step of the command itself.
    enum class Step : std::uint8_t { Select, Option, Layers, Grading, Ratio, Own };

    [[nodiscard]] virtual PromptId selectPrompt() const = 0;
    [[nodiscard]] virtual Prompt optionPrompt() const = 0;
    [[nodiscard]] virtual Prompt ownPrompt() const = 0;
    [[nodiscard]] virtual InputKind ownKind() const = 0;
    // At the options and at a step of the command.
    [[nodiscard]] virtual std::optional<OptionId> ownOption(std::string_view keyword) const = 0;
    [[nodiscard]] virtual Outcome applyOption(OptionId option, Context& context) = 0;
    [[nodiscard]] virtual bool accepts(const Entity& entity) const = 0;
    // The message of the entities left out of the selection.
    [[nodiscard]] virtual MessageId skippedId() const = 0;
    virtual void changeLayers(const std::function<void(LayerOptions&)>& edit, Context& context) = 0;

    [[nodiscard]] Step step() const noexcept { return m_step; }
    void go(Step step) noexcept { m_step = step; }
    [[nodiscard]] const std::vector<EntityId>& ids() const noexcept { return m_ids; }

    // One undo step of `edit`, with how many it changed; nothing when empty.
    static void applyStep(const DrawingEdit& edit, MessageId done, Context& context)
    {
        if (edit.empty()) {
            return;
        }
        const int count = static_cast<int>(edit.added.size());
        context.apply(edit);
        context.endStep();
        context.message(done, count);
    }

private:
    // As the divisions of MESHREGION: far more than any mesh needs.
    static constexpr double kMaxLayers = 10000.0;

    Outcome askRatio(LayerOptions::Grading grading)
    {
        m_grading = grading;
        m_step = Step::Ratio;
        return Outcome::Continue;
    }

    Outcome choose(Context& context)
    {
        if (!keepEditable(m_ids, context)) {
            return Outcome::Finished;
        }
        const Drawing& drawing = context.drawing();
        const auto others = std::erase_if(m_ids, [&](EntityId id) {
            const Entity* entity = drawing.find(id);
            return entity == nullptr || !accepts(*entity);
        });
        if (others > 0) {
            context.message(skippedId(), static_cast<int>(others));
        }
        if (m_ids.empty()) {
            context.message(MessageId::NothingSelected);
            return Outcome::Finished;
        }
        m_step = Step::Option;
        return Outcome::Continue;
    }

    Step m_step = Step::Select;
    std::vector<EntityId> m_ids;
    LayerOptions::Grading m_grading = LayerOptions::Grading::None; // while its ratio is asked
};

} // namespace fem::geom::detail
