// Feature 019b, T15 to T20 (design §5.2 to §5.4; REQ-019b-03 to 16, 28,
// 29): the solid commands, one state machine each, over solid.hpp.

#include "detail/draft_command.hpp"

#include <fem/geom/region.hpp>
#include <fem/geom/solid.hpp>
#include <fem/geom/surface.hpp>
#include <fem/geom/sweep.hpp>
#include <fem/geom/ucs.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <iterator>
#include <memory>
#include <numbers>
#include <optional>
#include <span>
#include <string_view>
#include <type_traits>
#include <utility>
#include <variant>
#include <vector>

namespace fem::geom::detail {

namespace {

// The message of a refused solid.
MessageId messageFor(SolidProblem problem) noexcept
{
    switch (problem) {
    case SolidProblem::ZeroSize:
        return MessageId::ZeroLength;
    case SolidProblem::TooLarge:
        return MessageId::TooLarge;
    case SolidProblem::TubeTooLarge:
        return MessageId::TubeTooLarge;
    case SolidProblem::DirectionInPlane:
    case SolidProblem::AxisOutOfPlane:
    case SolidProblem::AxisCrossesProfile:
    case SolidProblem::Invalid:
    case SolidProblem::Failed:
        break;
    }
    return MessageId::InvalidInput;
}

// Design §5.4: a solid is previewed by its edges, as curves.
void addEdges(Preview& preview, const SolidEntity& solid)
{
    for (const EdgeShape& edge : solidEdges(solid)) {
        preview.ghosts.push_back(
            {.id = EntityId{},
             .shape = std::visit([](const auto& curve) { return EntityShape(curve); }, edge)});
    }
}

// REQ-027-03: a surface likewise.
void addEdges(Preview& preview, const SurfaceEntity& surface)
{
    for (const EdgeShape& edge : solidEdges(surface)) {
        preview.ghosts.push_back(
            {.id = EntityId{},
             .shape = std::visit([](const auto& curve) { return EntityShape(curve); }, edge)});
    }
}

void addLine(Preview& preview, const Vec3& a, const Vec3& b)
{
    preview.ghosts.push_back({.id = EntityId{}, .shape = LineEntity{.start = a, .end = b}});
}

// What a step asks for.
enum class Ask : std::uint8_t { Point, Number };

// What the primitives share (REQ-019b-03 to 06). They are made in the axes
// of the work plane taken at the start. A step asks for a point or a
// number; a point at a number step gives the value valueAt says (a radius
// in the plane, a height along its normal).
class PrimitiveCommand : public DraftCommand
{
public:
    Outcome start(std::span<const EntityId> preselected, Context& context) override
    {
        m_plane = context.workPlane();
        return DraftCommand::start(preselected, context);
    }

    [[nodiscard]] InputKind inputKind() const override
    {
        if (ask() == Ask::Number) {
            return InputKind::Number;
        }
        return referencePoint() ? InputKind::PointFromPrevious : InputKind::Point;
    }

    [[nodiscard]] bool wantsPoint() const override { return true; }

    Outcome feedPoint(const Vec3& point, Context& context) override
    {
        const Vec3 at = local(point);
        return take(at, ask() == Ask::Number ? valueAt(at) : 0.0, context);
    }

    Outcome feedNumber(double value, Context& context) override
    {
        if (ask() == Ask::Point) {
            return DraftCommand::feedNumber(value, context);
        }
        return take(Vec3::Zero(), value, context);
    }

    void finish(Context& /*context*/) override {}

    [[nodiscard]] Preview preview(const std::optional<Vec3>& cursor,
                                  const Drawing& drawing) const override
    {
        Preview result = DraftCommand::preview(cursor, drawing);
        if (cursor) {
            const Vec3 at = local(*cursor);
            show(at, ask() == Ask::Number ? valueAt(at) : 0.0, drawing.tolerance(), result);
        }
        return result;
    }

protected:
    [[nodiscard]] virtual Ask ask() const = 0;
    // The value of a point (in the axes of the plane) at a number step.
    [[nodiscard]] virtual double valueAt(const Vec3& point) const = 0;
    // A point (in the axes of the plane) or a value: the step goes on,
    // makes the solid, or says why not and asks again.
    [[nodiscard]] virtual Outcome take(const Vec3& point, double value, Context& context) = 0;
    // What the step would show with the cursor at `point`.
    virtual void show(const Vec3& point, double value, double tol, Preview& preview) const = 0;

    [[nodiscard]] const WorkPlane& plane() const noexcept { return m_plane; }
    // A point of the WCS in the axes of the work plane, and back.
    [[nodiscard]] Vec3 local(const Vec3& world) const
    {
        const Vec3 d = world - m_plane.origin;
        return {d.dot(m_plane.axes.x), d.dot(m_plane.axes.y), d.dot(m_plane.axes.z)};
    }
    [[nodiscard]] Vec3 world(const Vec3& local) const
    {
        return m_plane.origin + local.x() * m_plane.axes.x + local.y() * m_plane.axes.y +
               local.z() * m_plane.axes.z;
    }

    // Adds the solid made, or says why it was refused and goes on.
    static Outcome make(const SolidResult<SolidEntity>& solid, Context& context)
    {
        if (!solid) {
            context.message(messageFor(solid.error()));
            return Outcome::Continue;
        }
        context.apply({.removed = {}, .added = {newEntity(context, *solid)}});
        context.message(MessageId::SolidsCreated, 1);
        return Outcome::Finished;
    }

    static void showSolid(const SolidResult<SolidEntity>& solid, Preview& preview)
    {
        if (solid) {
            addEdges(preview, *solid);
        }
    }

private:
    WorkPlane m_plane;
};

// REQ-019b-03, 05, 06: BOX and WEDGE. A corner (or, with Center, the
// centre of the base), the other corner of the base (or a Cube, or the
// Length and the width) and the height: a number of either sign, a point
// (its height over the base, along the normal of the plane) or 2Point (the
// distance between two points).
class BoxCommand final : public PrimitiveCommand
{
public:
    explicit BoxCommand(bool wedge)
        : m_wedge(wedge)
    {}

    [[nodiscard]] Prompt prompt() const override
    {
        switch (m_step) {
        case Step::Corner:
            return {.id = PromptId::FirstCorner, .options = {OptionId::Center}};
        case Step::Center:
            return {.id = PromptId::CenterPoint, .options = {}};
        case Step::Other:
            return {.id = PromptId::OtherCorner, .options = {OptionId::Cube, OptionId::SideLength}};
        case Step::Cube:
        case Step::Length:
            return {.id = PromptId::SideLength, .options = {}};
        case Step::Width:
            return {.id = PromptId::SideWidth, .options = {}};
        case Step::Height:
            return {.id = PromptId::SolidHeight, .options = {OptionId::TwoPoint}};
        case Step::First:
            return {.id = PromptId::FirstPoint, .options = {}};
        case Step::Second:
            return {.id = PromptId::SecondPoint, .options = {}};
        }
        return {};
    }

    [[nodiscard]] std::optional<Vec3> referencePoint() const override
    {
        switch (m_step) {
        case Step::Corner:
        case Step::Center:
        case Step::First:
            break;
        case Step::Second:
            return world(m_first);
        case Step::Other:
        case Step::Cube:
        case Step::Length:
        case Step::Width:
        case Step::Height:
            return world(m_base);
        }
        return std::nullopt;
    }

    [[nodiscard]] std::optional<OptionId> optionFor(std::string_view keyword) const override
    {
        if (m_step == Step::Corner && (keyword == "C" || keyword == "CENTER")) {
            return OptionId::Center;
        }
        if (m_step == Step::Other) {
            if (keyword == "C" || keyword == "CUBE") {
                return OptionId::Cube;
            }
            if (keyword == "L" || keyword == "LENGTH") {
                return OptionId::SideLength;
            }
        }
        if (m_step == Step::Height && keyword == "2P") {
            return OptionId::TwoPoint;
        }
        return std::nullopt;
    }

    Outcome option(OptionId option, Context& /*context*/) override
    {
        switch (option) {
        case OptionId::Center:
            m_step = Step::Center;
            break;
        case OptionId::Cube:
            m_step = Step::Cube;
            break;
        case OptionId::SideLength:
            m_step = Step::Length;
            break;
        case OptionId::TwoPoint:
            m_step = Step::First;
            break;
        default:
            break;
        }
        return Outcome::Continue;
    }

protected:
    [[nodiscard]] Ask ask() const override
    {
        switch (m_step) {
        case Step::Cube:
        case Step::Length:
        case Step::Width:
        case Step::Height:
            return Ask::Number;
        case Step::Corner:
        case Step::Center:
        case Step::Other:
        case Step::First:
        case Step::Second:
            break;
        }
        return Ask::Point;
    }

    // From the centre, a point is half the side away.
    [[nodiscard]] double valueAt(const Vec3& point) const override
    {
        const Vec3 d = point - m_base;
        const double scale = m_centered ? 2.0 : 1.0;
        switch (m_step) {
        case Step::Cube:
            return scale * std::hypot(d.x(), d.y());
        case Step::Length:
            return scale * d.x();
        case Step::Width:
            return scale * d.y();
        case Step::Height:
            return d.z();
        default:
            break;
        }
        return 0.0;
    }

    Outcome take(const Vec3& point, double value, Context& context) override
    {
        const double tol = context.drawing().tolerance();
        switch (m_step) {
        case Step::Corner:
        case Step::Center:
            m_base = point;
            m_centered = m_step == Step::Center;
            m_step = Step::Other;
            return Outcome::Continue;
        case Step::Other: {
            const Vec3 side = sideOf(point);
            if (std::abs(side.x()) <= tol || std::abs(side.y()) <= tol) {
                context.message(MessageId::ZeroLength);
                return Outcome::Continue;
            }
            m_size = side;
            m_step = Step::Height;
            return Outcome::Continue;
        }
        case Step::Cube:
            if (std::abs(value) <= tol) {
                context.message(MessageId::ZeroLength);
                return Outcome::Continue;
            }
            return make(build(Vec3(value, value, value), tol), context);
        case Step::Length:
            if (std::abs(value) <= tol) {
                context.message(MessageId::ZeroLength);
                return Outcome::Continue;
            }
            m_size.x() = value;
            m_step = Step::Width;
            return Outcome::Continue;
        case Step::Width:
            if (std::abs(value) <= tol) {
                context.message(MessageId::ZeroLength);
                return Outcome::Continue;
            }
            m_size.y() = value;
            m_step = Step::Height;
            return Outcome::Continue;
        case Step::Height:
            return make(build(Vec3(m_size.x(), m_size.y(), value), tol), context);
        case Step::First:
            m_first = point;
            m_step = Step::Second;
            return Outcome::Continue;
        case Step::Second:
            return make(build(Vec3(m_size.x(), m_size.y(), (point - m_first).norm()), tol),
                        context);
        }
        return Outcome::Continue;
    }

    void show(const Vec3& point, double value, double tol, Preview& preview) const override
    {
        switch (m_step) {
        case Step::Other:
            rectangle(sideOf(point), preview);
            break;
        case Step::Cube:
            showSolid(build(Vec3(value, value, value), tol), preview);
            break;
        case Step::Length:
            rectangle(Vec3(value, 0.0, 0.0), preview);
            break;
        case Step::Width:
            rectangle(Vec3(m_size.x(), value, 0.0), preview);
            break;
        case Step::Height:
            showSolid(build(Vec3(m_size.x(), m_size.y(), value), tol), preview);
            break;
        case Step::Second:
            showSolid(build(Vec3(m_size.x(), m_size.y(), (point - m_first).norm()), tol), preview);
            break;
        case Step::Corner:
        case Step::Center:
        case Step::First:
            break;
        }
    }

private:
    enum class Step : std::uint8_t {
        Corner,
        Center,
        Other,
        Cube,
        Length,
        Width,
        Height,
        First, // 2Point
        Second,
    };

    // The sides of the base given by its other corner.
    [[nodiscard]] Vec3 sideOf(const Vec3& point) const
    {
        const Vec3 d = point - m_base;
        const double scale = m_centered ? 2.0 : 1.0;
        return {scale * d.x(), scale * d.y(), 0.0};
    }

    // The corner the sides go from, in the axes of the plane.
    [[nodiscard]] Vec3 corner(const Vec3& size) const
    {
        return m_centered ? Vec3(m_base - Vec3(size.x() / 2.0, size.y() / 2.0, 0.0)) : m_base;
    }

    [[nodiscard]] SolidResult<SolidEntity> build(const Vec3& size, double tol) const
    {
        const Vec3 at = world(corner(size));
        return m_wedge ? makeWedge(plane(), at, size, tol) : makeBox(plane(), at, size, tol);
    }

    // The base with the sides `size` (a line while one of them is zero).
    void rectangle(const Vec3& size, Preview& preview) const
    {
        const Vec3 c = corner(size);
        const Vec3 a = world(c);
        const Vec3 b = world(c + Vec3(size.x(), 0.0, 0.0));
        const Vec3 d = world(c + Vec3(size.x(), size.y(), 0.0));
        const Vec3 e = world(c + Vec3(0.0, size.y(), 0.0));
        addLine(preview, a, b);
        if (size.y() != 0.0) {
            addLine(preview, b, d);
            addLine(preview, d, e);
            addLine(preview, e, a);
        }
    }

    bool m_wedge;
    Step m_step = Step::Corner;
    Vec3 m_base = Vec3::Zero(); // the first corner, or the centre of the base
    bool m_centered = false;
    Vec3 m_size = Vec3::Zero();  // the sides of the base, then the height
    Vec3 m_first = Vec3::Zero(); // 2Point
};

// REQ-019b-04 to 06: CYLINDER, CONE, SPHERE and TORUS. The centre, then the
// radius (Diameter: a point at the diameter's distance); a point gives its
// distance in the plane. CYLINDER and CONE then take the height as BOX
// does, or the Axis endpoint (the axis from the centre to it); CONE has a
// Top radius (0, a cone, unless given). TORUS takes the tube radius (a
// point on the tube: its distance to the circle of the centres).
class RoundCommand final : public PrimitiveCommand
{
public:
    explicit RoundCommand(CommandName name)
        : m_name(name)
    {}

    [[nodiscard]] Prompt prompt() const override
    {
        switch (m_step) {
        case Step::Center:
            return {.id = PromptId::CenterPoint, .options = {}};
        case Step::Radius:
            return {.id = PromptId::Radius, .options = {OptionId::Diameter}};
        case Step::Diameter:
            return {.id = PromptId::Diameter, .options = {}};
        case Step::Height:
            if (m_name == CommandName::Cone) {
                return {
                    .id = PromptId::SolidHeight,
                    .options = {OptionId::TwoPoint, OptionId::AxisEndpoint, OptionId::TopRadius}};
            }
            return {.id = PromptId::SolidHeight,
                    .options = {OptionId::TwoPoint, OptionId::AxisEndpoint}};
        case Step::First:
            return {.id = PromptId::FirstPoint, .options = {}};
        case Step::Second:
            return {.id = PromptId::SecondPoint, .options = {}};
        case Step::Axis:
            return {.id = PromptId::AxisEndpoint, .options = {}};
        case Step::Top:
            return {.id = PromptId::TopRadius, .options = {}};
        case Step::Tube:
            return {.id = PromptId::TubeRadius, .options = {OptionId::Diameter}};
        case Step::TubeDiameter:
            return {.id = PromptId::TubeDiameter, .options = {}};
        }
        return {};
    }

    [[nodiscard]] std::optional<Vec3> referencePoint() const override
    {
        switch (m_step) {
        case Step::Center:
        case Step::First:
            return std::nullopt;
        case Step::Second:
            return world(m_first);
        default:
            break;
        }
        return world(m_center);
    }

    [[nodiscard]] std::optional<OptionId> optionFor(std::string_view keyword) const override
    {
        const bool diameter = keyword == "D" || keyword == "DIAMETER";
        if ((m_step == Step::Radius || m_step == Step::Tube) && diameter) {
            return OptionId::Diameter;
        }
        if (m_step == Step::Height) {
            if (keyword == "2P") {
                return OptionId::TwoPoint;
            }
            if (keyword == "A" || keyword == "AXIS") {
                return OptionId::AxisEndpoint;
            }
            if (m_name == CommandName::Cone && (keyword == "T" || keyword == "TOP")) {
                return OptionId::TopRadius;
            }
        }
        return std::nullopt;
    }

    Outcome option(OptionId option, Context& /*context*/) override
    {
        switch (option) {
        case OptionId::Diameter:
            m_step = m_step == Step::Tube ? Step::TubeDiameter : Step::Diameter;
            break;
        case OptionId::TwoPoint:
            m_step = Step::First;
            break;
        case OptionId::AxisEndpoint:
            m_step = Step::Axis;
            break;
        case OptionId::TopRadius:
            m_step = Step::Top;
            break;
        default:
            break;
        }
        return Outcome::Continue;
    }

protected:
    [[nodiscard]] Ask ask() const override
    {
        switch (m_step) {
        case Step::Center:
        case Step::First:
        case Step::Second:
        case Step::Axis:
            return Ask::Point;
        default:
            break;
        }
        return Ask::Number;
    }

    [[nodiscard]] double valueAt(const Vec3& point) const override
    {
        const Vec3 d = point - m_center;
        const double inPlane = std::hypot(d.x(), d.y());
        switch (m_step) {
        case Step::Height:
            return d.z();
        case Step::Tube:
            return std::hypot(inPlane - m_radius, d.z());
        case Step::TubeDiameter:
            return 2.0 * std::hypot(inPlane - m_radius, d.z());
        default:
            break;
        }
        return inPlane;
    }

    Outcome take(const Vec3& point, double value, Context& context) override
    {
        const double tol = context.drawing().tolerance();
        switch (m_step) {
        case Step::Center:
            m_center = point;
            m_step = Step::Radius;
            return Outcome::Continue;
        case Step::Radius:
        case Step::Diameter: {
            const double radius = m_step == Step::Diameter ? value / 2.0 : value;
            if (!(radius > tol)) {
                context.message(MessageId::ZeroLength);
                return Outcome::Continue;
            }
            m_radius = radius;
            if (m_name == CommandName::Sphere) {
                return make(makeSphere(plane(), world(m_center), m_radius, tol), context);
            }
            m_step = m_name == CommandName::Torus ? Step::Tube : Step::Height;
            return Outcome::Continue;
        }
        case Step::Height:
            return make(alongNormal(value, tol), context);
        case Step::First:
            m_first = point;
            m_step = Step::Second;
            return Outcome::Continue;
        case Step::Second:
            return make(alongNormal((point - m_first).norm(), tol), context);
        case Step::Axis:
            return make(build(world(point), tol), context);
        case Step::Top:
            if (value < 0.0) {
                context.message(MessageId::InvalidInput);
                return Outcome::Continue;
            }
            m_top = value;
            m_step = Step::Height;
            return Outcome::Continue;
        case Step::Tube:
        case Step::TubeDiameter: {
            const double tube = m_step == Step::TubeDiameter ? value / 2.0 : value;
            if (!(tube > tol)) {
                context.message(MessageId::ZeroLength);
                return Outcome::Continue;
            }
            return make(makeTorus(plane(), world(m_center), m_radius, tube, tol), context);
        }
        }
        return Outcome::Continue;
    }

    void show(const Vec3& point, double value, double tol, Preview& preview) const override
    {
        switch (m_step) {
        case Step::Radius:
            circle(m_center, value, preview);
            break;
        case Step::Diameter:
            circle(m_center, value / 2.0, preview);
            break;
        case Step::Height:
            showSolid(alongNormal(value, tol), preview);
            break;
        case Step::Second:
            showSolid(alongNormal((point - m_first).norm(), tol), preview);
            break;
        case Step::Axis:
            showSolid(build(world(point), tol), preview);
            break;
        case Step::Top:
            circle(m_center, m_radius, preview);
            circle(m_center, value, preview);
            break;
        case Step::Tube:
        case Step::TubeDiameter: {
            const double tube = m_step == Step::TubeDiameter ? value / 2.0 : value;
            circle(m_center, m_radius - tube, preview);
            circle(m_center, m_radius + tube, preview);
            break;
        }
        case Step::Center:
        case Step::First:
            break;
        }
    }

private:
    enum class Step : std::uint8_t {
        Center,
        Radius,
        Diameter,
        Height,
        First, // 2Point
        Second,
        Axis,
        Top,
        Tube,
        TubeDiameter,
    };

    // The cylinder or cone from the centre to `top` (WCS).
    [[nodiscard]] SolidResult<SolidEntity> build(const Vec3& top, double tol) const
    {
        const Vec3 base = world(m_center);
        if (m_name == CommandName::Cone) {
            return makeCone(base, top, m_radius, m_top, plane().axes.x, tol);
        }
        return makeCylinder(base, top, m_radius, plane().axes.x, tol);
    }
    [[nodiscard]] SolidResult<SolidEntity> alongNormal(double height, double tol) const
    {
        return build(world(m_center + Vec3(0.0, 0.0, height)), tol);
    }

    void circle(const Vec3& centre, double radius, Preview& preview) const
    {
        if (radius > 0.0) {
            preview.ghosts.push_back({.id = EntityId{},
                                      .shape = CircleEntity{.center = world(centre),
                                                            .radius = radius,
                                                            .normal = plane().axes.z}});
        }
    }

    CommandName m_name;
    Step m_step = Step::Center;
    Vec3 m_center = Vec3::Zero();
    double m_radius = 0.0;
    double m_top = 0.0;          // CONE
    Vec3 m_first = Vec3::Zero(); // 2Point
};

// REQ-019b-07 to 10, REQ-027-03: what EXTRUDE and REVOLVE share. The
// profiles are chosen first (profileOf for a solid, surfaceProfileOf for a
// surface; the others counted by reason); then the steps of the command,
// with the option Mode (Solid, the default, or Surface); then one solid of
// each profile, or (open curves always, closed ones with Surface) one
// surface of each chain (a region: one per loop), on its layer and in its
// color, the profiles erased as REGION erases its sources, in one undo step.
class ProfileCommand : public DraftCommand
{
public:
    Outcome start(std::span<const EntityId> preselected, Context& context) override
    {
        m_plane = context.workPlane();
        if (preselected.empty()) {
            return Outcome::Continue;
        }
        m_selection.assign(preselected.begin(), preselected.end());
        return enter(context);
    }

    [[nodiscard]] bool wantsSelection() const override { return m_selecting; }

    void feedSelection(std::span<const EntityId> ids) override
    {
        if (m_selecting) {
            m_selection.assign(ids.begin(), ids.end());
        }
    }

    Outcome enter(Context& context) override
    {
        if (m_choosingMode) {
            m_choosingMode = false; // Enter keeps the mode
            return Outcome::Continue;
        }
        return m_selecting ? choose(context) : enterStep(context);
    }

    void finish(Context& /*context*/) override {}

protected:
    struct Profile
    {
        EntityId source;
        // The profile of a solid; else why not.
        // NOLINTBEGIN(readability-redundant-member-init): GCC warns without the {}
        std::optional<RegionEntity> region{};
        ProfileRefusal refusal = ProfileRefusal::NotProfile;
        // REQ-027-03: the chains of the surfaces; else why not.
        std::vector<SurfaceProfile> chains{};
        // NOLINTEND(readability-redundant-member-init)
        ProfileRefusal chainRefusal = ProfileRefusal::NotProfile;
        // The direction of a height (the normal of the profile, or the z of
        // the work plane for a curve out of a plane), and a point of it.
        Vec3 normal = Vec3::UnitZ();
        Vec3 point = Vec3::Zero();
    };

    [[nodiscard]] bool selecting() const noexcept { return m_selecting; }
    [[nodiscard]] const WorkPlane& plane() const noexcept { return m_plane; }
    [[nodiscard]] const std::vector<Profile>& profiles() const noexcept { return m_profiles; }
    // Enter at a step of the command.
    [[nodiscard]] virtual Outcome enterStep(Context& context) = 0;

    // REQ-027-03: the Mode step, asked from a step of the command.
    [[nodiscard]] bool choosingMode() const noexcept { return m_choosingMode; }
    [[nodiscard]] static Prompt modePrompt()
    {
        return {.id = PromptId::CreationMode,
                .options = {OptionId::ModeSolid, OptionId::ModeSurface}};
    }
    [[nodiscard]] std::optional<OptionId> modeOption(std::string_view keyword) const
    {
        if (m_choosingMode) {
            if (keyword == "SO" || keyword == "SOLID") {
                return OptionId::ModeSolid;
            }
            if (keyword == "SU" || keyword == "SURFACE") {
                return OptionId::ModeSurface;
            }
            return std::nullopt;
        }
        if (keyword == "MO" || keyword == "MODE") {
            return OptionId::Mode;
        }
        return std::nullopt;
    }
    // Whether `option` was the Mode or one of its values (taken).
    bool takeModeOption(OptionId option) noexcept
    {
        switch (option) {
        case OptionId::Mode:
            m_choosingMode = true;
            return true;
        case OptionId::ModeSolid:
        case OptionId::ModeSurface:
            m_surface = option == OptionId::ModeSurface;
            m_choosingMode = false;
            return true;
        default:
            break;
        }
        return false;
    }

    // REQ-027-03: whether a profile makes surfaces in the mode chosen.
    [[nodiscard]] bool makesSurfaces(const Profile& profile) const noexcept
    {
        return !profile.chains.empty() &&
               (m_surface || (!profile.region && profile.refusal == ProfileRefusal::Open));
    }
    [[nodiscard]] bool makesSomething(const Profile& profile) const noexcept
    {
        return makesSurfaces(profile) || (!m_surface && profile.region);
    }
    // The first profile that makes something, for the point of a height.
    [[nodiscard]] const Profile* firstProfile() const noexcept
    {
        for (const Profile& profile : m_profiles) {
            if (makesSomething(profile)) {
                return &profile;
            }
        }
        return m_profiles.empty() ? nullptr : &m_profiles.front();
    }

    // Makes a solid of each profile with `sweep`, or the surfaces of its
    // chains with `sweepChain` (each given the profile too); what they
    // refuse is counted by reason.
    template <typename Sweep, typename SweepChain>
    Outcome makeAll(Context& context, const Sweep& sweep, const SweepChain& sweepChain)
    {
        Drawing& drawing = context.drawing();
        DrawingEdit edit;
        std::vector<EntityId> used;
        int solids = 0;
        int surfaces = 0;
        const auto add = [&](EntityShape shape, EntityId from) {
            const Entity* source = drawing.find(from);
            edit.added.push_back(
                {.id = drawing.nextId(),
                 .shape = std::move(shape),
                 .layer = source != nullptr ? source->layer : drawing.currentLayer(),
                 .color = source != nullptr ? source->color : std::nullopt});
            if (std::ranges::find(used, from) == used.end()) {
                used.push_back(from);
            }
        };
        for (const Profile& profile : m_profiles) {
            if (makesSurfaces(profile)) {
                for (const SurfaceProfile& chain : profile.chains) {
                    SolidResult<SurfaceEntity> surface = sweepChain(profile, chain);
                    if (!surface) {
                        ++m_left[leftIndex(surface.error())];
                        continue;
                    }
                    add(std::move(*surface), profile.source);
                    ++surfaces;
                }
                continue;
            }
            if (m_surface) {
                ++m_left[static_cast<std::size_t>(profile.chainRefusal)];
                continue;
            }
            if (!profile.region) {
                ++m_left[static_cast<std::size_t>(profile.refusal)];
                continue;
            }
            const SolidResult<SolidEntity> solid = sweep(profile, *profile.region);
            if (!solid) {
                ++m_left[leftIndex(solid.error())];
                continue;
            }
            add(*solid, profile.source);
            ++solids;
        }
        // REQ-019b-10: the profiles go, unless the drawing keeps them or the
        // model has an assignment on them.
        int kept = 0;
        if (!drawing.keepRegionSources()) {
            for (const EntityId id : used) {
                if (context.keepEntity(id)) {
                    ++kept;
                } else if (const Entity* entity = drawing.find(id)) {
                    edit.removed.push_back(*entity);
                }
            }
        }
        reportLeft(context);
        if (!edit.empty()) {
            context.apply(edit);
        }
        if (!m_surface && (solids > 0 || surfaces == 0)) {
            context.message(MessageId::SolidsCreated, solids);
        }
        if (m_surface || surfaces > 0) {
            context.message(MessageId::SurfacesCreated, surfaces);
        }
        if (kept > 0) {
            context.message(MessageId::RegionSourcesKept, kept);
        }
        return Outcome::Finished;
    }

    // A point of the first profile, and its normal turned to the z of the
    // work plane: a point given for a height is measured from there.
    [[nodiscard]] Vec3 firstPoint() const
    {
        const Profile* first = firstProfile();
        return first != nullptr ? first->point : Vec3::Zero();
    }
    [[nodiscard]] Vec3 facing(const Vec3& normal) const
    {
        return normal.dot(m_plane.axes.z) < 0.0 ? Vec3(-normal) : normal;
    }

private:
    static constexpr std::size_t kReasons = 8;

    static std::size_t leftIndex(SolidProblem problem) noexcept
    {
        switch (problem) {
        case SolidProblem::DirectionInPlane:
            return 4;
        case SolidProblem::AxisOutOfPlane:
            return 5;
        case SolidProblem::AxisCrossesProfile:
            return 6;
        default:
            break;
        }
        return 7;
    }

    // The profile of an entity, for a solid and for surfaces.
    [[nodiscard]] Profile profileOfEntity(const Entity& entity, double tol) const
    {
        Profile profile{.source = entity.id};
        auto region = profileOf(entity.shape, tol);
        if (region) {
            profile.region = std::move(*region);
        } else {
            profile.refusal = region.error();
        }
        if (const auto* shape = std::get_if<RegionEntity>(&entity.shape)) {
            // One chain per loop.
            for (const RegionLoop& loop : shape->loops) {
                SurfaceProfile chain{.pieces = {}, .closed = true};
                for (const RegionEdge& edge : loop) {
                    chain.pieces.push_back(edge.shape);
                }
                if (!chain.pieces.empty()) {
                    profile.chains.push_back(std::move(chain));
                }
            }
        } else if (auto chain = surfaceProfileOf(entity.shape, tol)) {
            profile.chains.push_back(std::move(*chain));
        } else {
            profile.chainRefusal = chain.error();
        }
        // The normal: of the region, or of a planar curve; else the z of
        // the work plane.
        profile.normal = std::visit(
            [this](const auto& s) -> Vec3 {
                using S = std::decay_t<decltype(s)>;
                if constexpr (std::is_same_v<S, RegionEntity> || std::is_same_v<S, ArcEntity> ||
                              std::is_same_v<S, CircleEntity> || std::is_same_v<S, EllipseEntity> ||
                              std::is_same_v<S, PolylineEntity>) {
                    return s.normal.normalized();
                } else {
                    return m_plane.axes.z;
                }
            },
            entity.shape);
        if (profile.region && !profile.region->loops.empty() &&
            !profile.region->loops.front().empty()) {
            profile.normal = profile.region->normal.normalized();
            profile.point = edgeStart(profile.region->loops.front().front());
        } else if (!profile.chains.empty()) {
            profile.point = edgeStart(RegionEdge{.shape = profile.chains.front().pieces.front()});
        }
        return profile;
    }

    Outcome choose(Context& context)
    {
        if (!keepEditable(m_selection, context)) {
            return Outcome::Finished;
        }
        const Drawing& drawing = context.drawing();
        for (const EntityId id : m_selection) {
            const Entity* entity = drawing.find(id);
            if (entity == nullptr) {
                continue;
            }
            Profile profile = profileOfEntity(*entity, drawing.tolerance());
            if (profile.region || !profile.chains.empty()) {
                m_profiles.push_back(std::move(profile));
            } else {
                ++m_left[static_cast<std::size_t>(profile.refusal)];
            }
        }
        if (m_profiles.empty()) {
            reportLeft(context);
            context.message(MessageId::SolidsCreated, 0);
            return Outcome::Finished;
        }
        m_selecting = false;
        return Outcome::Continue;
    }

    void reportLeft(Context& context) const
    {
        if (std::ranges::any_of(m_left, [](int n) { return n > 0; })) {
            std::vector<double> values;
            values.reserve(kReasons);
            for (const int n : m_left) {
                values.push_back(static_cast<double>(n));
            }
            context.report(MessageId::ProfilesLeftOut, std::move(values));
        }
    }

    WorkPlane m_plane;
    bool m_selecting = true;
    bool m_choosingMode = false;
    bool m_surface = false; // REQ-027-03: Mode Surface
    std::vector<EntityId> m_selection;
    std::vector<Profile> m_profiles;
    std::array<int, kReasons> m_left{}; // ProfileRefusal, then the SolidProblem of the sweep
};

// The profiles previewed by a sweep: the first few, by their edges.
constexpr std::size_t kPreviewProfiles = 8;

// REQ-019b-07: EXTRUDE. The height along the normal of each profile (turned
// to the z of the work plane), a number of either sign or a point (its
// height over the first profile), or Direction: the vector of two points,
// the same for all. REQ-027-03: and Mode.
class ExtrudeCommand final : public ProfileCommand
{
public:
    [[nodiscard]] Prompt prompt() const override
    {
        if (selecting()) {
            return {.id = PromptId::SelectObjects, .options = {}};
        }
        if (choosingMode()) {
            return modePrompt();
        }
        switch (m_step) {
        case Step::Height:
            return {.id = PromptId::SolidHeight, .options = {OptionId::Direction, OptionId::Mode}};
        case Step::First:
            return {.id = PromptId::FirstPoint, .options = {}};
        case Step::Second:
            return {.id = PromptId::SecondPoint, .options = {}};
        }
        return {};
    }

    [[nodiscard]] InputKind inputKind() const override
    {
        if (selecting() || choosingMode()) {
            return InputKind::Text;
        }
        switch (m_step) {
        case Step::Height:
            return InputKind::Number;
        case Step::First:
            return InputKind::Point;
        case Step::Second:
            break;
        }
        return InputKind::PointFromPrevious;
    }

    [[nodiscard]] bool wantsPoint() const override { return !selecting() && !choosingMode(); }

    [[nodiscard]] std::optional<Vec3> referencePoint() const override
    {
        if (selecting() || choosingMode() || m_step == Step::First) {
            return std::nullopt;
        }
        return m_step == Step::Second ? m_first : firstPoint();
    }

    [[nodiscard]] std::optional<OptionId> optionFor(std::string_view keyword) const override
    {
        if (selecting()) {
            return std::nullopt;
        }
        if (choosingMode()) {
            return modeOption(keyword);
        }
        if (m_step == Step::Height) {
            if (keyword == "D" || keyword == "DIRECTION") {
                return OptionId::Direction;
            }
            return modeOption(keyword);
        }
        return std::nullopt;
    }

    Outcome option(OptionId option, Context& /*context*/) override
    {
        if (takeModeOption(option)) {
            return Outcome::Continue;
        }
        if (option == OptionId::Direction) {
            m_step = Step::First;
        }
        return Outcome::Continue;
    }

    Outcome feedPoint(const Vec3& point, Context& context) override
    {
        if (choosingMode()) {
            context.message(MessageId::InvalidInput);
            return Outcome::Continue;
        }
        switch (m_step) {
        case Step::Height:
            return byHeight(heightAt(point), context);
        case Step::First:
            m_first = point;
            m_step = Step::Second;
            return Outcome::Continue;
        case Step::Second:
            break;
        }
        const Vec3 vector = point - m_first;
        if (vector.norm() <= context.drawing().tolerance()) {
            context.message(MessageId::ZeroLength);
            return Outcome::Continue;
        }
        const double tol = context.drawing().tolerance();
        return makeAll(
            context,
            [&](const Profile& /*profile*/, const RegionEntity& region) {
                return extrude(region, vector, tol);
            },
            [&](const Profile& /*profile*/, const SurfaceProfile& chain) {
                return extrudeSurface(chain, vector, tol);
            });
    }

    Outcome feedNumber(double value, Context& context) override
    {
        if (choosingMode() || m_step != Step::Height) {
            return DraftCommand::feedNumber(value, context);
        }
        return byHeight(value, context);
    }

    [[nodiscard]] Preview preview(const std::optional<Vec3>& cursor,
                                  const Drawing& drawing) const override
    {
        Preview result = DraftCommand::preview(cursor, drawing);
        if (!cursor || selecting() || choosingMode() || m_step == Step::First) {
            return result;
        }
        const double tol = drawing.tolerance();
        const double height = heightAt(*cursor);
        std::size_t shown = 0;
        for (const Profile& profile : profiles()) {
            if (shown == kPreviewProfiles) {
                break;
            }
            if (!makesSomething(profile)) {
                continue;
            }
            ++shown;
            const Vec3 vector =
                m_step == Step::Height ? Vec3(height * facing(profile.normal)) : *cursor - m_first;
            if (makesSurfaces(profile)) {
                for (const SurfaceProfile& chain : profile.chains) {
                    if (const auto surface = extrudeSurface(chain, vector, tol)) {
                        addEdges(result, *surface);
                    }
                }
            } else if (const auto solid = extrude(*profile.region, vector, tol)) {
                addEdges(result, *solid);
            }
        }
        return result;
    }

protected:
    Outcome enterStep(Context& /*context*/) override { return Outcome::Continue; }

private:
    enum class Step : std::uint8_t { Height, First, Second };

    [[nodiscard]] double heightAt(const Vec3& point) const
    {
        const Profile* first = firstProfile();
        if (first == nullptr) {
            return 0.0;
        }
        return (point - firstPoint()).dot(facing(first->normal));
    }

    Outcome byHeight(double height, Context& context)
    {
        const double tol = context.drawing().tolerance();
        if (std::abs(height) <= tol) {
            context.message(MessageId::ZeroLength);
            return Outcome::Continue;
        }
        // Each profile along its own normal.
        return makeAll(
            context,
            [&](const Profile& /*profile*/, const RegionEntity& region) {
                return extrude(region, height * facing(region.normal), tol);
            },
            [&](const Profile& profile, const SurfaceProfile& chain) {
                return extrudeSurface(chain, height * facing(profile.normal), tol);
            });
    }

    Step m_step = Step::Height;
    Vec3 m_first = Vec3::Zero(); // Direction
};

// REQ-019b-08: REVOLVE. The axis by two points, by a line or a straight
// piece of a polyline (Object), or by an axis of the current UCS through its
// origin (X, Y, Z); then the angle in degrees (Enter: 360), turning by the
// right hand about the axis from its start to its end. REQ-027-03: and Mode
// at the axis start.
class RevolveCommand final : public ProfileCommand
{
public:
    [[nodiscard]] Prompt prompt() const override
    {
        if (selecting()) {
            return {.id = PromptId::SelectObjects, .options = {}};
        }
        if (choosingMode()) {
            return modePrompt();
        }
        switch (m_step) {
        case Step::Start:
            return {.id = PromptId::AxisStart,
                    .options = {OptionId::Object, OptionId::AxisX, OptionId::AxisY, OptionId::AxisZ,
                                OptionId::Mode}};
        case Step::End:
            return {.id = PromptId::AxisEndpoint, .options = {}};
        case Step::Object:
            return {.id = PromptId::AxisObject, .options = {}};
        case Step::Angle:
            return {.id = PromptId::RevolveAngle, .options = {}};
        }
        return {};
    }

    [[nodiscard]] InputKind inputKind() const override
    {
        if (selecting() || choosingMode()) {
            return InputKind::Text;
        }
        switch (m_step) {
        case Step::Start:
            return InputKind::Point;
        case Step::End:
            return InputKind::PointFromPrevious;
        case Step::Object:
            return InputKind::Pick;
        case Step::Angle:
            break;
        }
        return InputKind::Angle;
    }

    [[nodiscard]] bool wantsPoint() const override
    {
        return !selecting() && !choosingMode() && (m_step == Step::Start || m_step == Step::End);
    }

    [[nodiscard]] std::optional<Vec3> referencePoint() const override
    {
        return !selecting() && m_step == Step::End ? std::optional(m_point) : std::nullopt;
    }

    [[nodiscard]] std::optional<OptionId> optionFor(std::string_view keyword) const override
    {
        if (selecting()) {
            return std::nullopt;
        }
        if (choosingMode()) {
            return modeOption(keyword);
        }
        if (m_step != Step::Start) {
            return std::nullopt;
        }
        if (const auto mode = modeOption(keyword)) {
            return mode;
        }
        if (keyword == "O" || keyword == "OBJECT") {
            return OptionId::Object;
        }
        if (keyword == "X") {
            return OptionId::AxisX;
        }
        if (keyword == "Y") {
            return OptionId::AxisY;
        }
        if (keyword == "Z") {
            return OptionId::AxisZ;
        }
        return std::nullopt;
    }

    Outcome option(OptionId option, Context& context) override
    {
        if (takeModeOption(option)) {
            return Outcome::Continue;
        }
        const Ucs& ucs = context.drawing().currentUcs();
        switch (option) {
        case OptionId::Object:
            m_step = Step::Object;
            break;
        case OptionId::AxisX:
            axis(ucs.origin, ucs.x);
            break;
        case OptionId::AxisY:
            axis(ucs.origin, ucs.y);
            break;
        case OptionId::AxisZ:
            axis(ucs.origin, ucs.z());
            break;
        default:
            break;
        }
        return Outcome::Continue;
    }

    Outcome feedPoint(const Vec3& point, Context& context) override
    {
        if (choosingMode()) {
            context.message(MessageId::InvalidInput);
            return Outcome::Continue;
        }
        if (m_step == Step::Start) {
            m_point = point;
            m_step = Step::End;
            return Outcome::Continue;
        }
        if ((point - m_point).norm() <= context.drawing().tolerance()) {
            context.message(MessageId::ZeroLength);
            return Outcome::Continue;
        }
        axis(m_point, point - m_point);
        return Outcome::Continue;
    }

    Outcome feedPick(EntityId entity, const Ray& ray, Context& context) override
    {
        const Drawing& drawing = context.drawing();
        const Entity* picked = drawing.find(entity);
        if (choosingMode() || m_step != Step::Object || picked == nullptr) {
            return DraftCommand::feedPick(entity, ray, context);
        }
        const auto piece = straightPieceAt(*picked, pickedPoint(*picked, ray, drawing.tolerance()));
        if (!piece) {
            context.message(MessageId::NotACurve);
            return Outcome::Continue;
        }
        axis(piece->first, piece->second - piece->first);
        return Outcome::Continue;
    }

    Outcome feedNumber(double value, Context& context) override
    {
        if (choosingMode() || m_step != Step::Angle) {
            return DraftCommand::feedNumber(value, context);
        }
        if (std::abs(value) <= 1e-9) {
            context.message(MessageId::ZeroLength);
            return Outcome::Continue;
        }
        return turn(value, context);
    }

protected:
    Outcome enterStep(Context& context) override
    {
        return m_step == Step::Angle ? turn(360.0, context) : Outcome::Continue;
    }

private:
    enum class Step : std::uint8_t { Start, End, Object, Angle };

    void axis(const Vec3& point, const Vec3& direction)
    {
        m_point = point;
        m_direction = direction.normalized();
        m_step = Step::Angle;
    }

    Outcome turn(double degrees, Context& context)
    {
        const double tol = context.drawing().tolerance();
        const double angle = degrees * std::numbers::pi / 180.0;
        return makeAll(
            context,
            [&](const Profile& /*profile*/, const RegionEntity& region) {
                return revolve(region, m_point, m_direction, angle, tol);
            },
            [&](const Profile& /*profile*/, const SurfaceProfile& chain) {
                return revolveSurface(chain, m_point, m_direction, angle, tol);
            });
    }

    Step m_step = Step::Start;
    Vec3 m_point = Vec3::Zero(); // the axis start, then a point of the axis
    Vec3 m_direction = Vec3::UnitZ();
};

// REQ-019b-13: SLICE. The solids; the plane by three points, by a point on
// the XY, YZ or ZX of the current UCS (Enter: its origin) or by a planar
// entity (Object); then a point on the side to keep, or Both. Each solid
// cut gives its pieces, on its layer and in its color; the others stay.
class SliceCommand final : public DraftCommand
{
public:
    Outcome start(std::span<const EntityId> preselected, Context& context) override
    {
        if (preselected.empty()) {
            return Outcome::Continue;
        }
        m_selection.assign(preselected.begin(), preselected.end());
        return enter(context);
    }

    [[nodiscard]] Prompt prompt() const override
    {
        switch (m_step) {
        case Step::Select:
            return {.id = PromptId::SelectObjects, .options = {}};
        case Step::Start:
            return {.id = PromptId::SliceStart,
                    .options = {OptionId::Object, OptionId::PlaneXY, OptionId::PlaneYZ,
                                OptionId::PlaneZX, OptionId::ThreePoint}};
        case Step::Second:
            return {.id = PromptId::SecondPoint, .options = {}};
        case Step::Third:
            return {.id = PromptId::ThirdPoint, .options = {}};
        case Step::OnPlane:
            return {.id = PromptId::SlicePlanePoint, .options = {}};
        case Step::Object:
            return {.id = PromptId::SliceObject, .options = {}};
        case Step::Side:
            return {.id = PromptId::SliceSide, .options = {OptionId::BothSides}};
        }
        return {};
    }

    [[nodiscard]] InputKind inputKind() const override
    {
        switch (m_step) {
        case Step::Select:
            return InputKind::Text;
        case Step::Object:
            return InputKind::Pick;
        case Step::Second:
        case Step::Third:
            return InputKind::PointFromPrevious;
        default:
            break;
        }
        return InputKind::Point;
    }

    [[nodiscard]] bool wantsPoint() const override
    {
        return m_step != Step::Select && m_step != Step::Object;
    }
    [[nodiscard]] bool wantsSelection() const override { return m_step == Step::Select; }

    void feedSelection(std::span<const EntityId> ids) override
    {
        m_selection.assign(ids.begin(), ids.end());
    }

    [[nodiscard]] std::optional<Vec3> referencePoint() const override
    {
        if (m_step == Step::Second) {
            return m_points[0];
        }
        if (m_step == Step::Third) {
            return m_points[1];
        }
        return std::nullopt;
    }

    [[nodiscard]] std::optional<OptionId> optionFor(std::string_view keyword) const override
    {
        if (m_step == Step::Start) {
            if (keyword == "O" || keyword == "OBJECT") {
                return OptionId::Object;
            }
            if (keyword == "XY") {
                return OptionId::PlaneXY;
            }
            if (keyword == "YZ") {
                return OptionId::PlaneYZ;
            }
            if (keyword == "ZX") {
                return OptionId::PlaneZX;
            }
            if (keyword == "3" || keyword == "3P" || keyword == "3POINTS") {
                return OptionId::ThreePoint;
            }
        }
        if (m_step == Step::Side && (keyword == "B" || keyword == "BOTH")) {
            return OptionId::BothSides;
        }
        return std::nullopt;
    }

    Outcome option(OptionId option, Context& context) override
    {
        const Ucs& ucs = context.drawing().currentUcs();
        switch (option) {
        case OptionId::Object:
            m_step = Step::Object;
            break;
        case OptionId::PlaneXY:
            m_normal = ucs.z();
            m_step = Step::OnPlane;
            break;
        case OptionId::PlaneYZ:
            m_normal = ucs.x;
            m_step = Step::OnPlane;
            break;
        case OptionId::PlaneZX:
            m_normal = ucs.y;
            m_step = Step::OnPlane;
            break;
        case OptionId::ThreePoint:
            break; // the start point is the first of the three
        case OptionId::BothSides:
            return cut(SliceKeep::Both, context);
        default:
            break;
        }
        return Outcome::Continue;
    }

    Outcome enter(Context& context) override
    {
        switch (m_step) {
        case Step::Select:
            return choose(context);
        case Step::OnPlane:
            return feedPoint(context.drawing().currentUcs().origin, context);
        default:
            break;
        }
        return Outcome::Continue;
    }

    Outcome feedPoint(const Vec3& point, Context& context) override
    {
        const double tol = context.drawing().tolerance();
        switch (m_step) {
        case Step::Start:
            m_points[0] = point;
            m_step = Step::Second;
            return Outcome::Continue;
        case Step::Second:
            if ((point - m_points[0]).norm() <= tol) {
                context.message(MessageId::Coincident);
                return Outcome::Continue;
            }
            m_points[1] = point;
            m_step = Step::Third;
            return Outcome::Continue;
        case Step::Third: {
            const Vec3 normal = (m_points[1] - m_points[0]).cross(point - m_points[0]);
            if (normal.norm() <= tol * (m_points[1] - m_points[0]).norm()) {
                context.message(MessageId::Collinear);
                return Outcome::Continue;
            }
            m_normal = normal.normalized();
            m_step = Step::Side;
            return Outcome::Continue;
        }
        case Step::OnPlane:
            m_points[0] = point;
            m_step = Step::Side;
            return Outcome::Continue;
        case Step::Side: {
            const double side = (point - m_points[0]).dot(m_normal);
            if (std::abs(side) <= tol) {
                context.message(MessageId::InvalidInput);
                return Outcome::Continue;
            }
            return cut(side > 0.0 ? SliceKeep::Positive : SliceKeep::Negative, context);
        }
        case Step::Select:
        case Step::Object:
            break;
        }
        context.message(MessageId::InvalidInput);
        return Outcome::Continue;
    }

    Outcome feedPick(EntityId entity, const Ray& ray, Context& context) override
    {
        const Drawing& drawing = context.drawing();
        const Entity* picked = drawing.find(entity);
        if (m_step != Step::Object || picked == nullptr) {
            return DraftCommand::feedPick(entity, ray, context);
        }
        const auto ucs = std::holds_alternative<LineEntity>(picked->shape)
                             ? std::nullopt
                             : ucsFromObject(drawing.currentUcs(), *picked, drawing.tolerance());
        if (!ucs) {
            context.message(MessageId::NotPlanar);
            return Outcome::Continue;
        }
        m_points[0] = ucs->origin;
        m_normal = ucs->z();
        m_step = Step::Side;
        return Outcome::Continue;
    }

    void finish(Context& /*context*/) override {}

private:
    enum class Step : std::uint8_t { Select, Start, Second, Third, OnPlane, Object, Side };

    Outcome choose(Context& context)
    {
        if (!keepEditable(m_selection, context)) {
            return Outcome::Finished;
        }
        const Drawing& drawing = context.drawing();
        const auto others = std::erase_if(m_selection, [&](EntityId id) {
            const Entity* entity = drawing.find(id);
            return entity == nullptr || !isSolid(*entity);
        });
        if (others > 0) {
            context.message(MessageId::NotSolidsSkipped, static_cast<int>(others));
        }
        if (m_selection.empty()) {
            context.message(MessageId::NothingSelected);
            return Outcome::Finished;
        }
        m_step = Step::Start;
        return Outcome::Continue;
    }

    Outcome cut(SliceKeep keep, Context& context)
    {
        Drawing& drawing = context.drawing();
        DrawingEdit edit;
        int sliced = 0;
        int missed = 0;
        int failed = 0;
        for (const Entity& entity : entitiesOf(drawing, m_selection)) {
            auto pieces = slice(std::get<SolidEntity>(entity.shape), m_points[0], m_normal, keep,
                                drawing.tolerance());
            if (!pieces) {
                ++failed;
                continue;
            }
            if (!*pieces) {
                ++missed;
                continue;
            }
            ++sliced;
            edit.removed.push_back(entity);
            const SolidMeshOptions& mesh = std::get<SolidEntity>(entity.shape).mesh;
            Derivation gone{.kind = Derivation::Kind::Joined, .entity = {}, .from = {entity.id}};
            // NOLINTNEXTLINE(bugprone-unchecked-optional-access): both checked above.
            std::vector<SolidEntity>& made = **pieces;
            for (SolidEntity& piece : made) {
                const EntityId id = drawing.nextId();
                keepMeshOptions(piece, mesh);
                // REQ-026-23: what the solid had goes to each of its pieces.
                edit.derived.push_back(
                    {.kind = Derivation::Kind::Piece, .entity = id, .from = {entity.id}});
                edit.derived.push_back(facesFrom(entity, id, piece, drawing.tolerance()));
                if (&piece == &made.front()) {
                    gone.entity = id;
                }
                edit.added.push_back({.id = id,
                                      .shape = std::move(piece),
                                      .layer = entity.layer,
                                      .color = entity.color});
            }
            // The solid cut is gone, its id too: it leaves the targets.
            edit.derived.push_back(std::move(gone));
        }
        if (!edit.empty()) {
            context.apply(edit);
        }
        context.message(MessageId::SolidsSliced, sliced);
        if (missed > 0) {
            context.message(MessageId::SolidsNotSliced, missed);
        }
        if (failed > 0) {
            context.message(MessageId::SolidBooleanFailed, failed);
        }
        return Outcome::Finished;
    }

    Step m_step = Step::Select;
    std::vector<EntityId> m_selection;
    std::array<Vec3, 2> m_points{Vec3::Zero(), Vec3::Zero()}; // a point of the plane first
    Vec3 m_normal = Vec3::UnitZ();
};

// REQ-019b-14 to 16: FILLETEDGE and CHAMFEREDGE. Each click on a solid
// takes the edge of it nearest the ray of the click (with Chain, the edges
// tangent to it as well); Enter rounds or cuts off the edges taken, one
// operation per solid, in one undo step. The radius and the distances are
// kept in the drawing (SolidSettings); a solid refused stays as it is.
class EdgeCommand final : public DraftCommand
{
public:
    explicit EdgeCommand(bool chamfer)
        : m_chamfer(chamfer)
    {}

    [[nodiscard]] Prompt prompt() const override
    {
        switch (m_step) {
        case Step::Edge:
            return {.id = m_chain ? PromptId::SelectEdgeChain : PromptId::SelectEdge,
                    .options = {m_chain ? OptionId::Edge : OptionId::Chain,
                                m_chamfer ? OptionId::Distance : OptionId::Radius}};
        case Step::Radius:
            return {.id = PromptId::FilletRadius, .options = {}};
        case Step::First:
            return {.id = PromptId::ChamferFirst, .options = {}};
        case Step::Second:
            return {.id = PromptId::ChamferSecond, .options = {}};
        }
        return {};
    }

    [[nodiscard]] InputKind inputKind() const override
    {
        return m_step == Step::Edge ? InputKind::Pick : InputKind::Number;
    }
    [[nodiscard]] bool wantsPoint() const override { return false; }

    Outcome feedPoint(const Vec3& /*point*/, Context& context) override
    {
        context.message(MessageId::InvalidInput);
        return Outcome::Continue;
    }

    [[nodiscard]] std::optional<OptionId> optionFor(std::string_view keyword) const override
    {
        if (m_step != Step::Edge) {
            return std::nullopt;
        }
        if (!m_chain && (keyword == "C" || keyword == "CHAIN")) {
            return OptionId::Chain;
        }
        if (m_chain && (keyword == "E" || keyword == "EDGE")) {
            return OptionId::Edge;
        }
        if (!m_chamfer && (keyword == "R" || keyword == "RADIUS")) {
            return OptionId::Radius;
        }
        if (m_chamfer && (keyword == "D" || keyword == "DISTANCE")) {
            return OptionId::Distance;
        }
        return std::nullopt;
    }

    Outcome option(OptionId option, Context& /*context*/) override
    {
        switch (option) {
        case OptionId::Chain:
            m_chain = true;
            break;
        case OptionId::Edge:
            m_chain = false;
            break;
        case OptionId::Radius:
            m_step = Step::Radius;
            break;
        case OptionId::Distance:
            m_step = Step::First;
            break;
        default:
            break;
        }
        return Outcome::Continue;
    }

    Outcome feedPick(EntityId entity, const Ray& ray, Context& context) override
    {
        const Drawing& drawing = context.drawing();
        const Entity* picked = drawing.find(entity);
        if (m_step != Step::Edge || picked == nullptr) {
            return DraftCommand::feedPick(entity, ray, context);
        }
        const auto* solid = std::get_if<SolidEntity>(&picked->shape);
        if (solid == nullptr) {
            context.message(MessageId::NotSolidsSkipped, 1);
            return Outcome::Continue;
        }
        if (!drawing.editable(*picked)) {
            context.message(MessageId::LockedSkipped, 1);
            return Outcome::Continue;
        }
        // The click is on the solid: any of its edges may be the one meant.
        const Box& box = solidBox(*solid);
        const auto edge = nearestEdge(*solid, ray, 2.0 * (box.max - box.min).norm() + 1.0);
        if (!edge) {
            context.message(MessageId::InvalidInput);
            return Outcome::Continue;
        }
        const std::vector<int> taken = m_chain ? tangentChain(*solid, *edge) : std::vector{*edge};
        auto found = std::ranges::find(m_picked, entity, &Picked::entity);
        if (found == m_picked.end()) {
            m_picked.push_back({.entity = entity, .edges = {}});
            found = std::prev(m_picked.end());
        }
        for (const int i : taken) {
            if (std::ranges::find(found->edges, i) == found->edges.end()) {
                found->edges.push_back(i);
                m_shown.push_back(solidEdges(*solid)[static_cast<std::size_t>(i)]);
            }
        }
        return Outcome::Continue;
    }

    Outcome feedNumber(double value, Context& context) override
    {
        if (m_step == Step::Edge) {
            return DraftCommand::feedNumber(value, context);
        }
        if (!(value > context.drawing().tolerance())) {
            context.message(MessageId::ZeroLength);
            return Outcome::Continue;
        }
        SolidSettings settings = context.drawing().solidSettings();
        switch (m_step) {
        case Step::Radius:
            settings.filletRadius = value;
            m_step = Step::Edge;
            break;
        case Step::First:
            m_first = value;
            m_step = Step::Second;
            return Outcome::Continue;
        case Step::Second:
            settings.chamferFirst = m_first;
            settings.chamferSecond = value;
            m_step = Step::Edge;
            break;
        case Step::Edge:
            break;
        }
        // Kept in the drawing, as the option of REGION; not an edit.
        context.drawing().setSolidSettings(settings);
        return Outcome::Continue;
    }

    Outcome enter(Context& context) override
    {
        switch (m_step) {
        case Step::Edge:
            return apply(context);
        case Step::Radius:
            m_step = Step::Edge; // keeps the radius
            return Outcome::Continue;
        case Step::First:
            m_first = context.drawing().solidSettings().chamferFirst;
            m_step = Step::Second;
            return Outcome::Continue;
        case Step::Second:
            return feedNumber(m_first, context); // the same as the first
        }
        return Outcome::Continue;
    }

    void finish(Context& /*context*/) override {}

    [[nodiscard]] std::span<const EdgeShape> pickedEdges() const override { return m_shown; }

private:
    enum class Step : std::uint8_t { Edge, Radius, First, Second };

    struct Picked
    {
        EntityId entity;
        std::vector<int> edges;
    };

    Outcome apply(Context& context)
    {
        const Drawing& drawing = context.drawing();
        const SolidSettings& settings = drawing.solidSettings();
        DrawingEdit edit;
        int done = 0;
        for (const Picked& picked : m_picked) {
            const Entity* entity = drawing.find(picked.entity);
            if (entity == nullptr) {
                continue;
            }
            const auto& solid = std::get<SolidEntity>(entity->shape);
            SolidResult<SolidEntity> result =
                m_chamfer ? chamferEdges(solid, picked.edges, settings.chamferFirst,
                                         settings.chamferSecond)
                          : filletEdges(solid, picked.edges, settings.filletRadius);
            if (!result) {
                context.message(result.error() == SolidProblem::TooLarge
                                    ? MessageId::TooLarge
                                    : MessageId::SolidBooleanFailed);
                continue;
            }
            edit.removed.push_back(*entity);
            Entity changed = *entity;
            keepMeshOptions(*result, solid.mesh);
            edit.derived.push_back(facesFrom(*entity, entity->id, *result, drawing.tolerance()));
            changed.shape = std::move(*result);
            edit.added.push_back(std::move(changed));
            done += static_cast<int>(picked.edges.size());
        }
        if (!edit.empty()) {
            context.apply(edit);
        }
        if (done > 0) {
            context.message(m_chamfer ? MessageId::EdgesChamfered : MessageId::EdgesFilleted, done);
        }
        return Outcome::Finished;
    }

    bool m_chamfer;
    Step m_step = Step::Edge;
    bool m_chain = false;
    double m_first = 0.0; // the first distance, while the second is asked
    std::vector<Picked> m_picked;
    std::vector<EdgeShape> m_shown; // the edges picked, for pickedEdges
};

// REQ-019b-30 (design §5.4): ISOLINES asks the number of isolines per
// direction of each curved face, a whole number of 0 to 2047, and keeps it
// in the drawing (SolidSettings), outside the undo; Enter keeps it.
class IsolinesCommand final : public DraftCommand
{
public:
    [[nodiscard]] Prompt prompt() const override
    {
        return {.id = PromptId::Isolines, .options = {}};
    }
    [[nodiscard]] InputKind inputKind() const override { return InputKind::Number; }
    [[nodiscard]] bool wantsPoint() const override { return false; }

    Outcome feedPoint(const Vec3& /*point*/, Context& context) override
    {
        context.message(MessageId::InvalidInput);
        return Outcome::Continue;
    }

    Outcome feedNumber(double value, Context& context) override
    {
        if (std::round(value) != value || value < 0.0 || value > kMaxIsolines) {
            context.message(MessageId::BadIsolines);
            return Outcome::Continue;
        }
        SolidSettings settings = context.drawing().solidSettings();
        settings.isolines = static_cast<int>(value);
        context.drawing().setSolidSettings(settings);
        context.message(MessageId::IsolinesSet, settings.isolines);
        return Outcome::Finished;
    }

    Outcome enter(Context& /*context*/) override { return Outcome::Finished; }

    void finish(Context& /*context*/) override {}
};

} // namespace

void keepMeshOptions(SolidEntity& made, const SolidMeshOptions& mesh)
{
    made.mesh = mesh;
    if (made.mesh.direction && !allowedSweeps(made)) {
        made.mesh.direction.reset();
    }
    if (made.mesh.mode && !allowedSweeps(made)) {
        made.mesh.mode.reset();
    }
}

Derivation facesFrom(const Entity& before, EntityId id, const SolidEntity& after, double tol)
{
    return {.kind = Derivation::Kind::Faces,
            .entity = id,
            .from = {before.id},
            .faces = matchFaces(std::get<SolidEntity>(before.shape), after, tol)};
}

std::unique_ptr<DraftCommand> makeSolidCommand(CommandName name)
{
    switch (name) {
    case CommandName::Box:
        return std::make_unique<BoxCommand>(false);
    case CommandName::Wedge:
        return std::make_unique<BoxCommand>(true);
    case CommandName::Cylinder:
    case CommandName::Cone:
    case CommandName::Sphere:
    case CommandName::Torus:
        return std::make_unique<RoundCommand>(name);
    case CommandName::Extrude:
        return std::make_unique<ExtrudeCommand>();
    case CommandName::Revolve:
        return std::make_unique<RevolveCommand>();
    case CommandName::Slice:
        return std::make_unique<SliceCommand>();
    case CommandName::FilletEdge:
        return std::make_unique<EdgeCommand>(false);
    case CommandName::ChamferEdge:
        return std::make_unique<EdgeCommand>(true);
    case CommandName::Isolines:
        return std::make_unique<IsolinesCommand>();
    default:
        break;
    }
    return nullptr;
}

} // namespace fem::geom::detail
