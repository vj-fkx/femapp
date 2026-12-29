// Feature 026, T05 (REQ-026-17, 18): MESHSOLID, the mesh options of solids.
// Feature 027, T06 (REQ-027-13): and the mesh type, Sweep or Surface.
// Feature 037, T07 (REQ-037-01): or Tetrahedra.

#include "detail/mesh_layer_command.hpp"

#include <fem/geom/mesh_options.hpp>
#include <fem/geom/sweep.hpp>

#include <cmath>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <string_view>
#include <variant>
#include <vector>

namespace fem::geom::detail {

namespace {

// REQ-026-17, 18: "Select solids", then the options Size, Element, Method,
// Layers, Grading, Sweep and (REQ-027-13) the mesh Type until Enter or Esc.
class MeshSolidCommand final : public MeshLayerCommand
{
public:
    [[nodiscard]] bool wantsPoint() const override
    {
        return step() == Step::Own && (m_ask == Ask::DirectionStart || m_ask == Ask::DirectionEnd);
    }

    [[nodiscard]] std::optional<Vec3> referencePoint() const override
    {
        return step() == Step::Own && m_ask == Ask::DirectionEnd ? std::optional(m_first)
                                                                 : std::nullopt;
    }

    Outcome feedPoint(const Vec3& point, Context& context) override
    {
        if (!wantsPoint()) {
            return MeshLayerCommand::feedPoint(point, context);
        }
        if (m_ask == Ask::DirectionStart) {
            m_first = point;
            m_ask = Ask::DirectionEnd;
            return Outcome::Continue;
        }
        const Vec3 direction = point - m_first;
        if (direction.norm() <= context.drawing().tolerance()) {
            context.message(MessageId::ZeroLength);
            return Outcome::Continue;
        }
        setSweep(Vec3(direction.normalized()), context);
        return Outcome::Continue;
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
        change([value](SolidMeshOptions& mesh) { mesh.size = value; }, context);
        return Outcome::Continue;
    }

    Outcome enter(Context& context) override
    {
        if (step() == Step::Own && m_ask == Ask::DirectionStart) {
            // The mode was already chosen: Enter takes Auto for its direction.
            setSweep(std::nullopt, context);
            return Outcome::Continue;
        }
        return MeshLayerCommand::enter(context);
    }

protected:
    [[nodiscard]] PromptId selectPrompt() const override { return PromptId::SelectSolids; }

    [[nodiscard]] Prompt optionPrompt() const override
    {
        return {.id = PromptId::MeshSolidOption,
                .options = {OptionId::Size, OptionId::Element, OptionId::Method, OptionId::Layers,
                            OptionId::Grading, OptionId::SweepMode, OptionId::MeshKind}};
    }

    [[nodiscard]] Prompt ownPrompt() const override
    {
        switch (m_ask) {
        case Ask::Size:
            return {.id = PromptId::MeshSize, .options = {OptionId::Auto}};
        case Ask::Element:
            return {.id = PromptId::MeshSolidElement,
                    .options = {OptionId::Hexahedra, OptionId::Prisms}};
        case Ask::Method:
            return {.id = PromptId::MeshMethod, .options = {OptionId::Free, OptionId::Structured}};
        case Ask::Mode:
            return {.id = PromptId::MeshSweepMode,
                    .options = {OptionId::Auto, OptionId::Extrusion, OptionId::Revolution}};
        case Ask::DirectionStart:
            return {.id = PromptId::SweepDirectionStart, .options = {OptionId::Auto}};
        case Ask::Kind:
            return {
                .id = PromptId::MeshSolidKind,
                .options = {OptionId::KindSweep, OptionId::KindSurface, OptionId::KindTetrahedra}};
        case Ask::DirectionEnd:
            break;
        }
        return {.id = PromptId::SecondPoint, .options = {}};
    }

    [[nodiscard]] InputKind ownKind() const override
    {
        switch (m_ask) {
        case Ask::Size:
            return InputKind::Number;
        case Ask::DirectionStart:
            return InputKind::Point;
        case Ask::DirectionEnd:
            return InputKind::PointFromPrevious;
        default:
            break;
        }
        return InputKind::Text;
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
            if (keyword == "W" || keyword == "SWEEP") {
                return OptionId::SweepMode;
            }
            if (keyword == "T" || keyword == "TYPE") {
                return OptionId::MeshKind;
            }
            if (keyword == "X") {
                return OptionId::Exit;
            }
            return std::nullopt;
        }
        const bool automatic = keyword == "A" || keyword == "AUTO";
        switch (m_ask) {
        case Ask::Size:
        case Ask::DirectionStart:
            if (automatic) {
                return OptionId::Auto;
            }
            break;
        case Ask::Element:
            if (keyword == "H" || keyword == "HEXAHEDRA") {
                return OptionId::Hexahedra;
            }
            if (keyword == "P" || keyword == "PRISMS") {
                return OptionId::Prisms;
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
        case Ask::Mode:
            if (automatic) {
                return OptionId::Auto;
            }
            if (keyword == "E" || keyword == "EXTRUSION") {
                return OptionId::Extrusion;
            }
            if (keyword == "R" || keyword == "REVOLUTION") {
                return OptionId::Revolution;
            }
            break;
        case Ask::Kind:
            if (keyword == "SW" || keyword == "SWEEP") {
                return OptionId::KindSweep;
            }
            if (keyword == "SU" || keyword == "SURFACE") {
                return OptionId::KindSurface;
            }
            if (keyword == "T" || keyword == "TETRAHEDRA") {
                return OptionId::KindTetrahedra;
            }
            break;
        case Ask::DirectionEnd:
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
        case OptionId::SweepMode:
            ask(Ask::Mode);
            break;
        case OptionId::MeshKind:
            ask(Ask::Kind);
            break;
        case OptionId::KindSweep:
            change([](SolidMeshOptions& mesh) { mesh.kind = SolidMeshKind::Sweep; }, context);
            break;
        case OptionId::KindSurface:
            change([](SolidMeshOptions& mesh) { mesh.kind = SolidMeshKind::Surface; }, context);
            break;
        case OptionId::KindTetrahedra:
            change([](SolidMeshOptions& mesh) { mesh.kind = SolidMeshKind::Tetrahedra; }, context);
            break;
        case OptionId::Hexahedra:
            change([](SolidMeshOptions& mesh) { mesh.element = RegionElement::Quad; }, context);
            break;
        case OptionId::Prisms:
            change([](SolidMeshOptions& mesh) { mesh.element = RegionElement::Tri; }, context);
            break;
        case OptionId::Free:
            change([](SolidMeshOptions& mesh) { mesh.method = RegionMethod::Free; }, context);
            break;
        case OptionId::Structured:
            change([](SolidMeshOptions& mesh) { mesh.method = RegionMethod::Structured; }, context);
            break;
        case OptionId::Extrusion:
        case OptionId::Revolution:
            m_mode = option == OptionId::Extrusion ? SweepKind::Extrusion : SweepKind::Revolution;
            ask(Ask::DirectionStart);
            break;
        case OptionId::Auto:
            if (m_ask == Ask::Size) {
                change([](SolidMeshOptions& mesh) { mesh.size.reset(); }, context);
            } else if (m_ask == Ask::Mode) {
                change(
                    [](SolidMeshOptions& mesh) {
                        mesh.mode.reset();
                        mesh.direction.reset();
                    },
                    context);
            } else {
                setSweep(std::nullopt, context);
            }
            break;
        default:
            break;
        }
        return Outcome::Continue;
    }

    [[nodiscard]] bool accepts(const Entity& entity) const override { return isSolid(entity); }
    [[nodiscard]] MessageId skippedId() const override { return MessageId::NotSolidsSkipped; }

    void changeLayers(const std::function<void(LayerOptions&)>& edit, Context& context) override
    {
        change([&edit](SolidMeshOptions& mesh) { edit(mesh.layers); }, context);
    }

private:
    enum class Ask : std::uint8_t {
        Size,
        Element,
        Method,
        Mode,
        DirectionStart,
        DirectionEnd,
        Kind
    };

    void ask(Ask what) noexcept
    {
        m_ask = what;
        go(Step::Own);
    }

    void change(const std::function<void(SolidMeshOptions&)>& edit, Context& context)
    {
        go(Step::Option);
        applyStep(changeSolidMesh(context.drawing(), ids(), edit), MessageId::SolidMeshOptionsSet,
                  context);
    }

    // REQ-026-17: the mode chosen and the direction, on the solids that can
    // be swept that way; the others are counted and keep theirs.
    void setSweep(const std::optional<Vec3>& direction, Context& context)
    {
        go(Step::Option);
        const auto set = [&](SolidMeshOptions& mesh) {
            mesh.mode = m_mode;
            mesh.direction = direction;
        };
        std::vector<EntityId> able;
        int missing = 0;
        int notSweepable = 0;
        for (const EntityId id : ids()) {
            const Entity* entity = context.drawing().find(id);
            if (entity == nullptr || !isSolid(*entity)) {
                continue;
            }
            SolidEntity solid = std::get<SolidEntity>(entity->shape);
            set(solid.mesh);
            if (const auto sweeps = allowedSweeps(solid)) {
                able.push_back(id);
            } else if (sweeps.error() == SweepRefusal::ModeNotAvailable) {
                ++missing;
            } else {
                ++notSweepable;
            }
        }
        applyStep(changeSolidMesh(context.drawing(), able, set), MessageId::SolidMeshOptionsSet,
                  context);
        if (missing > 0) {
            context.message(MessageId::SweepModeMissing, missing);
        }
        if (notSweepable > 0) {
            context.message(MessageId::SolidsNotSweepable, notSweepable);
        }
    }

    Ask m_ask = Ask::Size;
    SweepKind m_mode = SweepKind::Extrusion; // while its direction is asked
    Vec3 m_first = Vec3::Zero();             // the first point of the direction
};

} // namespace

std::unique_ptr<DraftCommand> makeMeshSolidCommand()
{
    return std::make_unique<MeshSolidCommand>();
}

} // namespace fem::geom::detail
