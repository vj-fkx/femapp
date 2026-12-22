// Feature 027, T06 (REQ-027-12): MESHSURFACE, the mesh options of surfaces.

#include "detail/mesh_layer_command.hpp"

#include <fem/geom/mesh_options.hpp>

#include <cmath>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <string_view>

namespace fem::geom::detail {

namespace {

// REQ-027-12: "Select surfaces", then the options Size (a number or Auto),
// Element (Quad/Tri) and Method (Free/Structured) until Enter or Esc, each
// change one undo step.
class MeshSurfaceCommand final : public MeshLayerCommand
{
public:
    // The surfaces have no layers: Layers and Grading are not options here.
    [[nodiscard]] std::optional<OptionId> optionFor(std::string_view keyword) const override
    {
        if (step() == Step::Option &&
            (keyword == "L" || keyword == "LAYERS" || keyword == "G" || keyword == "GRADING")) {
            return std::nullopt;
        }
        return MeshLayerCommand::optionFor(keyword);
    }

    Outcome feedNumber(double value, Context& context) override
    {
        if (step() != Step::Own || m_ask != Ask::Size) {
            return MeshLayerCommand::feedNumber(value, context);
        }
        if (!std::isfinite(value) || value <= 0.0) {
            context.message(MessageId::BadSize);
            return Outcome::Continue;
        }
        change([value](SurfaceMeshOptions& mesh) { mesh.size = value; }, context);
        return Outcome::Continue;
    }

protected:
    [[nodiscard]] PromptId selectPrompt() const override { return PromptId::SelectSurfaces; }

    [[nodiscard]] Prompt optionPrompt() const override
    {
        return {.id = PromptId::MeshSurfaceOption,
                .options = {OptionId::Size, OptionId::Element, OptionId::Method}};
    }

    [[nodiscard]] Prompt ownPrompt() const override
    {
        switch (m_ask) {
        case Ask::Size:
            return {.id = PromptId::MeshSize, .options = {OptionId::Auto}};
        case Ask::Element:
            return {.id = PromptId::MeshElementType, .options = {OptionId::Quad, OptionId::Tri}};
        case Ask::Method:
            break;
        }
        return {.id = PromptId::MeshMethod, .options = {OptionId::Free, OptionId::Structured}};
    }

    [[nodiscard]] InputKind ownKind() const override
    {
        return m_ask == Ask::Size ? InputKind::Number : InputKind::Text;
    }

    [[nodiscard]] std::optional<OptionId> ownOption(std::string_view keyword) const override
    {
        if (step() == Step::Option) {
            if (keyword == "S" || keyword == "SIZE") {
                return OptionId::Size;
            }
            if (keyword == "E" || keyword == "ELEMENT") {
                return OptionId::Element;
            }
            if (keyword == "M" || keyword == "METHOD") {
                return OptionId::Method;
            }
            if (keyword == "X") {
                return OptionId::Exit;
            }
            return std::nullopt;
        }
        switch (m_ask) {
        case Ask::Size:
            if (keyword == "A" || keyword == "AUTO") {
                return OptionId::Auto;
            }
            break;
        case Ask::Element:
            if (keyword == "Q" || keyword == "QUAD") {
                return OptionId::Quad;
            }
            if (keyword == "T" || keyword == "TRI") {
                return OptionId::Tri;
            }
            break;
        case Ask::Method:
            if (keyword == "F" || keyword == "FREE") {
                return OptionId::Free;
            }
            if (keyword == "S" || keyword == "STRUCTURED") {
                return OptionId::Structured;
            }
            break;
        }
        return std::nullopt;
    }

    Outcome applyOption(OptionId option, Context& context) override
    {
        switch (option) {
        case OptionId::Size:
            ask(Ask::Size);
            break;
        case OptionId::Element:
            ask(Ask::Element);
            break;
        case OptionId::Method:
            ask(Ask::Method);
            break;
        case OptionId::Quad:
            change([](SurfaceMeshOptions& mesh) { mesh.element = RegionElement::Quad; }, context);
            break;
        case OptionId::Tri:
            change([](SurfaceMeshOptions& mesh) { mesh.element = RegionElement::Tri; }, context);
            break;
        case OptionId::Free:
            change([](SurfaceMeshOptions& mesh) { mesh.method = RegionMethod::Free; }, context);
            break;
        case OptionId::Structured:
            change([](SurfaceMeshOptions& mesh) { mesh.method = RegionMethod::Structured; },
                   context);
            break;
        case OptionId::Auto:
            if (m_ask == Ask::Size) {
                change([](SurfaceMeshOptions& mesh) { mesh.size.reset(); }, context);
            }
            break;
        default:
            break;
        }
        return Outcome::Continue;
    }

    [[nodiscard]] bool accepts(const Entity& entity) const override { return isSurface(entity); }
    [[nodiscard]] MessageId skippedId() const override { return MessageId::NotSurfacesSkipped; }

    void changeLayers(const std::function<void(LayerOptions&)>& /*edit*/,
                      Context& /*context*/) override
    {}

private:
    enum class Ask : std::uint8_t { Size, Element, Method };

    void ask(Ask what) noexcept
    {
        m_ask = what;
        go(Step::Own);
    }

    void change(const std::function<void(SurfaceMeshOptions&)>& edit, Context& context)
    {
        go(Step::Option);
        applyStep(changeSurfaceMesh(context.drawing(), ids(), edit),
                  MessageId::SurfaceMeshOptionsSet, context);
    }

    Ask m_ask = Ask::Size;
};

} // namespace

std::unique_ptr<DraftCommand> makeMeshSurfaceCommand()
{
    return std::make_unique<MeshSurfaceCommand>();
}

} // namespace fem::geom::detail
