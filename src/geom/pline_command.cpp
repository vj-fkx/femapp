// PLINE (REQ-005-17; feature 016, T20: REQ-016-04, 13, 14): straight
// pieces, and in arc mode arcs tangent to the piece before, or through a
// second point; Undo and Close in both modes. One polyline, made when the
// command ends.

#include "detail/draft_command.hpp"

#include <fem/geom/construction.hpp>

#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <memory>
#include <numbers>
#include <optional>
#include <string_view>
#include <utility>
#include <vector>

namespace fem::geom::detail {

namespace {

constexpr double kDegree = std::numbers::pi / 180.0;

class PlineCommand final : public DraftCommand
{
public:
    // REQ-019-08 (design 019 §5.2): the arcs in the plane of the work plane.
    Outcome start(std::span<const EntityId> /*preselected*/, Context& context) override
    {
        const WorkPlane plane = context.workPlane();
        m_normal = plane.axes.z;
        m_x = plane.axes.x;
        return Outcome::Continue;
    }

    [[nodiscard]] Prompt prompt() const override
    {
        if (m_points.empty()) {
            return {.id = PromptId::FirstPoint, .options = {}};
        }
        switch (m_step) {
        case Step::Direction:
            return {.id = PromptId::TangentDirection,
                    .options = {OptionId::Line, OptionId::SecondPoint, OptionId::Undo}};
        case Step::Through:
            return {.id = PromptId::ArcSegmentSecond, .options = {}};
        case Step::End3:
            return {.id = PromptId::ArcSegmentThird, .options = {}};
        case Step::Points:
            break;
        }
        Prompt next =
            m_arc ? Prompt{.id = PromptId::ArcSegmentEnd,
                           .options = {OptionId::Line, OptionId::SecondPoint, OptionId::Undo}}
                  : Prompt{.id = PromptId::NextPoint, .options = {OptionId::Arc, OptionId::Undo}};
        if (canClose()) {
            next.options.push_back(OptionId::Close);
        }
        return next;
    }

    [[nodiscard]] InputKind inputKind() const override
    {
        if (m_points.empty()) {
            return InputKind::Point;
        }
        return m_step == Step::Direction ? InputKind::Angle : InputKind::PointFromPrevious;
    }

    [[nodiscard]] bool wantsPoint() const override { return true; }

    [[nodiscard]] std::optional<Vec3> referencePoint() const override
    {
        if (m_points.empty()) {
            return std::nullopt;
        }
        return m_step == Step::End3 ? m_through : m_points.back();
    }

    // As in LINE, "U" and "C" are taken even when the prompt does not show
    // Close yet: the command then says why it cannot close.
    [[nodiscard]] std::optional<OptionId> optionFor(std::string_view keyword) const override
    {
        if (m_points.empty()) {
            return std::nullopt;
        }
        if (keyword == "U") {
            return OptionId::Undo;
        }
        if (keyword == "C") {
            return OptionId::Close;
        }
        if (m_step == Step::Through || m_step == Step::End3) {
            return std::nullopt;
        }
        if (!m_arc) {
            return keyword == "A" || keyword == "ARC" ? std::optional(OptionId::Arc) : std::nullopt;
        }
        if (keyword == "L" || keyword == "LINE") {
            return OptionId::Line;
        }
        return keyword == "S" || keyword == "SECOND" ? std::optional(OptionId::SecondPoint)
                                                     : std::nullopt;
    }

    Outcome option(OptionId option, Context& context) override
    {
        switch (option) {
        case OptionId::Arc:
            m_arc = true;
            m_step = needsDirection() ? Step::Direction : Step::Points;
            break;
        case OptionId::Line:
            m_arc = false;
            m_step = Step::Points;
            break;
        case OptionId::SecondPoint:
            m_step = Step::Through;
            break;
        case OptionId::Undo:
            undo();
            break;
        case OptionId::Close:
            return close(context);
        default:
            break;
        }
        return Outcome::Continue;
    }

    Outcome feedPoint(const Vec3& point, Context& context) override
    {
        if (m_points.empty() || (!m_arc && m_step == Step::Points)) {
            push(point, 0.0);
            return Outcome::Continue;
        }
        const double tol = context.drawing().tolerance();
        switch (m_step) {
        case Step::Direction:
            return direction(point - m_points.back(), context);
        case Step::Through:
            m_through = point;
            m_step = Step::End3;
            return Outcome::Continue;
        case Step::End3:
        case Step::Points:
            break;
        }
        const Constructed<double> bulge = arcTo(point, tol);
        if (!bulge) {
            context.message(messageFor(bulge.error()));
            return Outcome::Continue;
        }
        push(point, *bulge);
        m_step = Step::Points;
        return Outcome::Continue;
    }

    // The direction of the first arc, typed in degrees.
    Outcome feedNumber(double value, Context& context) override
    {
        if (m_step != Step::Direction) {
            return DraftCommand::feedNumber(value, context);
        }
        return direction({std::cos(value * kDegree), std::sin(value * kDegree), 0.0}, context);
    }

    void finish(Context& context) override
    {
        if (m_points.size() >= 2) {
            make(false, context);
        }
    }

    [[nodiscard]] Preview preview(const std::optional<Vec3>& cursor,
                                  const Drawing& drawing) const override
    {
        Preview result = DraftCommand::preview(cursor, drawing);
        std::vector<Vec3> vertices = m_points;
        std::vector<double> bulges = m_bulges;
        // The arc to the cursor takes the place of the rubber band.
        const bool arcing = m_arc && (m_step == Step::Points || m_step == Step::End3);
        if (cursor && !m_points.empty() && arcing) {
            if (const auto bulge = arcTo(*cursor, drawing.tolerance())) {
                vertices.push_back(*cursor);
                bulges.push_back(*bulge);
                result.rubberBand.reset();
            }
        }
        if (vertices.size() >= 2) {
            result.ghosts.push_back({.id = EntityId{}, .shape = polyline(vertices, bulges, false)});
        }
        return result;
    }

private:
    enum class Step : std::uint8_t {
        Points,    // the next vertex: straight, or the end of a tangent arc
        Direction, // the first arc: the direction at its start
        Through,   // Second pt: a point on the arc
        End3,      //            then its end
    };

    // The first arc has no piece before it to be tangent to.
    [[nodiscard]] bool needsDirection() const { return m_points.size() == 1 && !m_direction; }

    [[nodiscard]] bool canClose() const
    {
        return m_points.size() >= (m_arc ? std::size_t{2} : std::size_t{3});
    }

    void push(const Vec3& point, double bulge)
    {
        if (!m_points.empty()) {
            m_bulges.push_back(bulge);
        }
        m_points.push_back(point);
    }

    Outcome direction(const Vec3& d, Context& context)
    {
        const Vec3 flat = d - d.dot(m_normal) * m_normal;
        if (!(flat.norm() > 0.0)) {
            context.message(MessageId::ZeroLength);
            return Outcome::Continue;
        }
        m_direction = flat;
        m_step = Step::Points;
        return Outcome::Continue;
    }

    // The direction at the end of the last piece, in the plane of the
    // arcs: along a straight piece; for an arc, its chord turned by half the
    // sweep about the normal.
    [[nodiscard]] Vec3 endTangent() const
    {
        if (m_bulges.empty()) {
            return m_direction.value_or(m_x);
        }
        const Vec3 along = m_points.back() - m_points[m_points.size() - 2];
        const Vec3 chord = along - along.dot(m_normal) * m_normal;
        const double turn = 2.0 * std::atan(m_bulges.back());
        return Vec3(std::cos(turn) * chord + std::sin(turn) * m_normal.cross(chord));
    }

    // The bulge of the arc from the last vertex to `point`: tangent, or
    // through the second point (End3).
    [[nodiscard]] Constructed<double> arcTo(const Vec3& point, double tol) const
    {
        if (m_step == Step::End3) {
            return threePointBulge(m_points.back(), m_through, point, m_normal, tol);
        }
        return tangentBulge(m_points.back(), endTangent(), point, m_normal, tol);
    }

    void undo()
    {
        if (m_step == Step::Through || m_step == Step::End3) {
            // Drops the second point only.
            m_step = needsDirection() ? Step::Direction : Step::Points;
            return;
        }
        if (m_points.size() > 1) {
            m_points.pop_back();
            m_bulges.pop_back();
        } else {
            m_points.clear();
            m_arc = false;
        }
        if (m_points.size() <= 1) {
            m_direction.reset();
        }
        m_step = m_arc && needsDirection() ? Step::Direction : Step::Points;
    }

    Outcome close(Context& context)
    {
        if (m_step == Step::Through || m_step == Step::End3) {
            context.message(MessageId::InvalidInput);
            return Outcome::Continue;
        }
        if (!canClose()) {
            context.message(MessageId::NeedTwoSegments);
            return Outcome::Continue;
        }
        double closing = 0.0;
        if (m_arc) {
            const Constructed<double> bulge =
                tangentBulge(m_points.back(), endTangent(), m_points.front(), m_normal,
                             context.drawing().tolerance());
            if (!bulge) {
                context.message(messageFor(bulge.error()));
                return Outcome::Continue;
            }
            closing = *bulge;
        }
        m_bulges.push_back(closing);
        make(true, context);
        m_points.clear();
        m_bulges.clear();
        return Outcome::Finished;
    }

    void make(bool closed, Context& context) const
    {
        const Entity entity = newEntity(context, polyline(m_points, m_bulges, closed));
        context.apply({.removed = {}, .added = {entity}});
        context.message(MessageId::PolylineCreated, 1);
    }

    // Without arcs the bulges stay empty: the polyline of feature 005.
    [[nodiscard]] PolylineEntity polyline(const std::vector<Vec3>& vertices,
                                          const std::vector<double>& bulges, bool closed) const
    {
        const bool arcs = std::ranges::any_of(bulges, [](double b) { return b != 0.0; });
        return {.vertices = vertices,
                .closed = closed,
                .bulges = arcs ? bulges : std::vector<double>{},
                .normal = arcs ? m_normal : Vec3::UnitZ()};
    }

    Vec3 m_normal = Vec3::UnitZ(); // of the work plane
    Vec3 m_x = Vec3::UnitX();
    std::vector<Vec3> m_points;
    std::vector<double> m_bulges; // one per piece so far
    bool m_arc = false;
    Step m_step = Step::Points;
    std::optional<Vec3> m_direction; // of the first arc
    Vec3 m_through = Vec3::Zero();   // the second point of Second pt
};

} // namespace

std::unique_ptr<DraftCommand> makePlineCommand()
{
    return std::make_unique<PlineCommand>();
}

} // namespace fem::geom::detail
