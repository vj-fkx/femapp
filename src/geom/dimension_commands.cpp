// Feature 018 (design §5.7; REQ-018-07 to 12, 19, 24): DIMLINEAR,
// DIMALIGNED, DIMANGULAR, DIMRADIUS, DIMDIAMETER, DIMREASSOCIATE and
// DIMDISASSOCIATE.

#include "detail/draft_command.hpp"

#include <fem/geom/associate.hpp>
#include <fem/geom/curve.hpp>
#include <fem/geom/curve_algorithms.hpp>
#include <fem/geom/dim_style.hpp>
#include <fem/geom/dimension.hpp>
#include <fem/geom/measure.hpp>

#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <initializer_list>
#include <memory>
#include <numbers>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <variant>
#include <vector>

namespace fem::geom::detail {

namespace {

constexpr double kPi = std::numbers::pi;
constexpr double kRadians = kPi / 180.0;

// The grip of `entity` of one of `kinds` at `point` (within `tol`), as an
// anchor: how an origin given by an object is held (design §5.7).
std::optional<Anchor> gripAnchorAt(const Entity& entity, const Vec3& point, double tol,
                                   std::initializer_list<Grip::Kind> kinds)
{
    std::optional<Anchor> best;
    double nearest = tol;
    for (const Grip& grip : anchorPointsOf(entity)) {
        if (std::ranges::find(kinds, grip.kind) == kinds.end()) {
            continue;
        }
        const double d = (grip.point - point).norm();
        if (d <= nearest) {
            nearest = d;
            best = Anchor{.kind = Anchor::Kind::Grip,
                          .entity = entity.id,
                          .grip = grip.kind,
                          .index = grip.index};
        }
    }
    return best;
}

// The ends of a line, of an arc, or of the piece of a polyline nearest to
// `near` (REQ-018-07: what a dimension by object measures).
std::optional<std::pair<Vec3, Vec3>> endsAt(const Entity& entity, const Vec3& near)
{
    if (std::holds_alternative<LineEntity>(entity.shape)) {
        return straightPieceAt(entity, near);
    }
    const std::unique_ptr<Curve> curve = curveOf(entity);
    if (std::holds_alternative<ArcEntity>(entity.shape) && curve != nullptr) {
        const Interval domain = curve->domain();
        return std::pair{curve->point(domain.t0), curve->point(domain.t1)};
    }
    const auto* pieces = dynamic_cast<const PolylineCurve*>(curve.get());
    if (pieces == nullptr) {
        return std::nullopt;
    }
    const auto parameters = pieces->parameters();
    const std::size_t k = pieces->locate(closestPoint(*curve, near, 0.0).t).piece;
    return std::pair{pieces->point(parameters[k]), pieces->point(parameters[k + 1])};
}

// The center and the radius of a circle, an arc or the arc piece of a
// polyline nearest to `near`.
std::optional<std::pair<Vec3, double>> circleAt(const Entity& entity, const Vec3& near)
{
    if (const auto* circle = std::get_if<CircleEntity>(&entity.shape)) {
        return std::pair{circle->center, circle->radius};
    }
    if (const auto* arc = std::get_if<ArcEntity>(&entity.shape)) {
        return std::pair{arc->center, arc->radius};
    }
    if (!std::holds_alternative<PolylineEntity>(entity.shape)) {
        return std::nullopt;
    }
    const std::unique_ptr<Curve> curve = curveOf(entity);
    const auto* pieces = dynamic_cast<const PolylineCurve*>(curve.get());
    if (pieces == nullptr) {
        return std::nullopt;
    }
    const std::size_t k = pieces->locate(closestPoint(*curve, near, 0.0).t).piece;
    if (pieces->straight(k)) {
        return std::nullopt;
    }
    const auto arc = pieces->arcAt(k);
    return std::pair{arc.center(), arc.radius()};
}

// The plane of a dimension (REQ-018-12): through `origin`, with the normal
// and the x axis of the view.
struct DimensionPlane
{
    Vec3 origin = Vec3::Zero();
    Vec3 normal = Vec3::UnitZ();
    Vec3 x = Vec3::UnitX();

    [[nodiscard]] Vec3 project(const Vec3& p) const
    {
        return p - (p - origin).dot(normal) * normal;
    }
    [[nodiscard]] Vec3 y() const { return normal.cross(x); }
    [[nodiscard]] double u(const Vec3& p) const { return (p - origin).dot(x); }
    [[nodiscard]] double v(const Vec3& p) const { return (p - origin).dot(y()); }
};

// The two lines, in the plane, meet at the returned point; none when they
// are parallel there.
std::optional<Vec3> meet(const DimensionPlane& plane, const std::pair<Vec3, Vec3>& a,
                         const std::pair<Vec3, Vec3>& b)
{
    const Vec3 a0 = plane.project(a.first);
    const Vec3 b0 = plane.project(b.first);
    const Vec3 da = plane.project(a.second) - a0;
    const Vec3 db = plane.project(b.second) - b0;
    const double denominator = da.cross(db).dot(plane.normal);
    if (std::abs(denominator) <= 1e-12 * da.norm() * db.norm()) {
        return std::nullopt;
    }
    const double t = (b0 - a0).cross(db).dot(plane.normal) / denominator;
    return a0 + t * da;
}

// REQ-018-07 to 10: one dimension, from its origins to the place of its
// line; it ends when the dimension is made.
class DimensionCommand final : public DraftCommand
{
public:
    explicit DimensionCommand(CommandName name)
    {
        switch (name) {
        case CommandName::DimAligned:
            m_kind = DimensionKind::Aligned;
            break;
        case CommandName::DimAngular:
            m_kind = DimensionKind::Angular;
            m_step = Step::ArcLineOrVertex;
            break;
        case CommandName::DimRadius:
            m_kind = DimensionKind::Radius;
            m_step = Step::ArcOrCircle;
            break;
        case CommandName::DimDiameter:
            m_kind = DimensionKind::Diameter;
            m_step = Step::ArcOrCircle;
            break;
        default:
            break;
        }
    }

    Outcome start(std::span<const EntityId> /*preselected*/, Context& context) override
    {
        const WorkPlane plane = context.workPlane();
        m_plane.normal = plane.axes.z;
        m_plane.x = plane.axes.x;
        return Outcome::Continue;
    }

    [[nodiscard]] Prompt prompt() const override
    {
        switch (m_step) {
        case Step::First:
            return {.id = PromptId::FirstOrigin, .options = {}};
        case Step::Second:
            return {.id = PromptId::SecondOrigin, .options = {}};
        case Step::Object:
            return {.id = PromptId::SelectObject, .options = {}};
        case Step::ArcLineOrVertex:
            return {.id = PromptId::SelectArcLineOrVertex, .options = {}};
        case Step::SecondLine:
            return {.id = PromptId::SecondLine, .options = {}};
        case Step::Vertex:
            return {.id = PromptId::AngleVertex, .options = {}};
        case Step::VertexFirst:
            return {.id = PromptId::AngleFirstEnd, .options = {}};
        case Step::VertexSecond:
            return {.id = PromptId::AngleSecondEnd, .options = {}};
        case Step::ArcOrCircle:
            return {.id = PromptId::SelectArcOrCircle, .options = {}};
        case Step::Text:
            return {.id = PromptId::DimText, .options = {}};
        case Step::TextAngle:
            return {.id = PromptId::TextAngle, .options = {}};
        case Step::Rotation:
            return {.id = PromptId::DimRotation, .options = {}};
        case Step::Place:
            break;
        }
        std::vector<OptionId> options{OptionId::Text, OptionId::Angle};
        if (m_kind == DimensionKind::Linear) {
            options.insert(options.end(),
                           {OptionId::Horizontal, OptionId::Vertical, OptionId::Rotated});
        }
        return {.id = m_kind == DimensionKind::Angular ? PromptId::ArcLocation
                                                       : PromptId::DimensionLine,
                .options = options};
    }

    [[nodiscard]] InputKind inputKind() const override
    {
        switch (m_step) {
        case Step::Second:
        case Step::VertexFirst:
        case Step::VertexSecond:
            return InputKind::PointFromPrevious;
        case Step::Object:
        case Step::ArcLineOrVertex:
        case Step::SecondLine:
        case Step::ArcOrCircle:
            return InputKind::Pick;
        case Step::Text:
            return InputKind::Text;
        case Step::TextAngle:
        case Step::Rotation:
            return InputKind::Angle;
        default:
            return InputKind::Point;
        }
    }

    [[nodiscard]] bool wantsPoint() const override
    {
        const InputKind kind = inputKind();
        return kind == InputKind::Point || kind == InputKind::PointFromPrevious;
    }

    [[nodiscard]] bool wantsText() const override { return m_step == Step::Text; }

    [[nodiscard]] std::optional<Vec3> referencePoint() const override
    {
        if (m_step == Step::Second && !m_origins.empty()) {
            return m_origins.front();
        }
        if ((m_step == Step::VertexFirst || m_step == Step::VertexSecond) && !m_origins.empty()) {
            return m_origins.front();
        }
        return std::nullopt;
    }

    [[nodiscard]] std::optional<OptionId> optionFor(std::string_view keyword) const override
    {
        if (m_step != Step::Place) {
            return std::nullopt;
        }
        if (keyword == "T" || keyword == "TEXT") {
            return OptionId::Text;
        }
        if (keyword == "A" || keyword == "ANGLE") {
            return OptionId::Angle;
        }
        if (m_kind == DimensionKind::Linear) {
            if (keyword == "H" || keyword == "HORIZONTAL") {
                return OptionId::Horizontal;
            }
            if (keyword == "V" || keyword == "VERTICAL") {
                return OptionId::Vertical;
            }
            if (keyword == "R" || keyword == "ROTATED") {
                return OptionId::Rotated;
            }
        }
        return std::nullopt;
    }

    Outcome option(OptionId option, Context& /*context*/) override
    {
        switch (option) {
        case OptionId::Text:
            m_step = Step::Text;
            break;
        case OptionId::Angle:
            m_step = Step::TextAngle;
            break;
        case OptionId::Horizontal:
            m_rotation = 0.0;
            break;
        case OptionId::Vertical:
            m_rotation = kPi / 2.0;
            break;
        case OptionId::Rotated:
            m_step = Step::Rotation;
            break;
        default:
            break;
        }
        return Outcome::Continue;
    }

    Outcome enter(Context& /*context*/) override
    {
        switch (m_step) {
        case Step::First:
            m_step = Step::Object;
            return Outcome::Continue;
        case Step::ArcLineOrVertex:
            m_step = Step::Vertex;
            return Outcome::Continue;
        case Step::TextAngle:
        case Step::Rotation:
            m_step = Step::Place;
            return Outcome::Continue;
        default:
            return Outcome::Finished;
        }
    }

    Outcome feedText(std::string_view text, Context& /*context*/) override
    {
        m_text = std::string(text);
        m_step = Step::Place;
        return Outcome::Continue;
    }

    Outcome feedNumber(double value, Context& context) override
    {
        if (m_step == Step::TextAngle) {
            m_textAngle = value * kRadians;
        } else if (m_step == Step::Rotation) {
            m_rotation = value * kRadians;
        } else {
            return DraftCommand::feedNumber(value, context);
        }
        m_step = Step::Place;
        return Outcome::Continue;
    }

    Outcome feedPoint(const Vec3& point, Context& context) override
    {
        switch (m_step) {
        case Step::First:
        case Step::Vertex:
            m_plane.origin = point;
            add(point, context.pointAnchor());
            m_step = m_step == Step::First ? Step::Second : Step::VertexFirst;
            return Outcome::Continue;
        case Step::Second: {
            const Vec3 first = m_origins.front();
            if ((m_plane.project(point) - first).norm() <= context.drawing().tolerance()) {
                context.message(MessageId::ZeroLength);
                return Outcome::Continue;
            }
            add(point, context.pointAnchor());
            m_step = Step::Place;
            return Outcome::Continue;
        }
        case Step::VertexFirst:
            add(point, context.pointAnchor());
            m_step = Step::VertexSecond;
            return Outcome::Continue;
        case Step::VertexSecond:
            add(point, context.pointAnchor());
            m_step = Step::Place;
            return Outcome::Continue;
        case Step::Place:
            return place(point, context);
        default:
            return Outcome::Continue;
        }
    }

    Outcome feedPick(EntityId id, const Ray& ray, Context& context) override
    {
        const Drawing& drawing = context.drawing();
        const Entity* entity = drawing.find(id);
        if (entity == nullptr || isDimension(*entity)) {
            context.message(MessageId::NotACurve);
            return Outcome::Continue;
        }
        const double tol = drawing.tolerance();
        const Vec3 near = pickedPoint(*entity, ray, tol);
        switch (m_step) {
        case Step::Object:
            return byObject(*entity, near, context);
        case Step::ArcLineOrVertex:
            return angularFirst(*entity, near, context);
        case Step::SecondLine:
            return angularSecond(*entity, near, context);
        case Step::ArcOrCircle:
            return radial(*entity, near, context);
        default:
            return Outcome::Continue;
        }
    }

    void finish(Context& /*context*/) override {}

    [[nodiscard]] Preview preview(const std::optional<Vec3>& cursor,
                                  const Drawing& drawing) const override
    {
        Preview result = DraftCommand::preview(cursor, drawing);
        if (m_step != Step::Place || !cursor) {
            return result;
        }
        const auto dimension = built(*cursor, drawing);
        if (dimension) {
            result.ghosts.push_back({.id = EntityId{},
                                     .shape = *dimension,
                                     .layer = drawing.currentLayer(),
                                     .color = std::nullopt});
        }
        return result;
    }

private:
    enum class Step : std::uint8_t {
        First,
        Second,
        Object,
        ArcLineOrVertex,
        SecondLine,
        Vertex,
        VertexFirst,
        VertexSecond,
        ArcOrCircle,
        Place,
        Text,
        TextAngle,
        Rotation,
    };

    void add(const Vec3& point, const std::optional<Anchor>& anchor)
    {
        m_origins.push_back(point);
        m_anchors.push_back(anchor);
    }

    // REQ-018-07, 08: the ends of a line, an arc or a piece of a polyline.
    Outcome byObject(const Entity& entity, const Vec3& near, Context& context)
    {
        const auto ends = endsAt(entity, near);
        if (!ends || (ends->first - ends->second).norm() <= context.drawing().tolerance()) {
            context.message(MessageId::NotACurve);
            return Outcome::Continue;
        }
        const double tol = context.drawing().tolerance();
        m_plane.origin = ends->first;
        for (const Vec3& p : {ends->first, ends->second}) {
            add(p, gripAnchorAt(entity, p, tol, {Grip::Kind::End, Grip::Kind::Vertex}));
        }
        m_step = Step::Place;
        return Outcome::Continue;
    }

    // REQ-018-09: a line (the second is asked), an arc, or a circle (the
    // point picked and a second point).
    Outcome angularFirst(const Entity& entity, const Vec3& near, Context& context)
    {
        const double tol = context.drawing().tolerance();
        if (straightPieceAt(entity, near)) {
            m_firstLine = entity;
            m_firstNear = near;
            m_step = Step::SecondLine;
            return Outcome::Continue;
        }
        if (const auto* arc = std::get_if<ArcEntity>(&entity.shape)) {
            const auto ends = endsAt(entity, near);
            if (!ends) {
                context.message(MessageId::NotACurve);
                return Outcome::Continue;
            }
            m_plane.origin = arc->center;
            add(arc->center, gripAnchorAt(entity, arc->center, tol, {Grip::Kind::Center}));
            add(ends->first, gripAnchorAt(entity, ends->first, tol, {Grip::Kind::End}));
            add(ends->second, gripAnchorAt(entity, ends->second, tol, {Grip::Kind::End}));
            m_step = Step::Place;
            return Outcome::Continue;
        }
        if (const auto* circle = std::get_if<CircleEntity>(&entity.shape)) {
            m_plane.origin = circle->center;
            add(circle->center, gripAnchorAt(entity, circle->center, tol, {Grip::Kind::Center}));
            add(near, radialAnchor(context.drawing(), entity.id, near));
            m_step = Step::VertexSecond;
            return Outcome::Continue;
        }
        context.message(MessageId::NotACurve);
        return Outcome::Continue;
    }

    Outcome angularSecond(const Entity& entity, const Vec3& near, Context& context)
    {
        const auto a = straightPieceAt(m_firstLine, m_firstNear);
        const auto b = straightPieceAt(entity, near);
        if (!a || !b) {
            context.message(MessageId::NotACurve);
            return Outcome::Continue;
        }
        m_plane.origin = a->first;
        const auto vertex = meet(m_plane, *a, *b);
        if (!vertex) {
            context.message(MessageId::Parallel);
            return Outcome::Continue;
        }
        m_plane.origin = *vertex;
        std::optional<Anchor> crossing;
        if (m_firstLine.id != entity.id) {
            crossing = Anchor{
                .kind = Anchor::Kind::Intersection, .entity = m_firstLine.id, .other = entity.id};
        }
        add(*vertex, crossing);
        // The arms are chosen by the place of the arc (arms()); for now the
        // ends picked.
        m_secondLine = entity;
        m_arms = {*a, *b};
        add(m_firstNear, std::nullopt);
        add(near, std::nullopt);
        m_step = Step::Place;
        return Outcome::Continue;
    }

    // REQ-018-09: of the four sectors of two lines, the one that holds
    // `line`: each arm along its line toward that side, at the end of the
    // line there (held by it), or as far as the line is long when the line
    // stops at the vertex.
    void arms(DimensionEntity& d, const Vec3& line, double tol) const
    {
        const Vec3 vertex = d.origins[0];
        const auto direction = [&](const std::pair<Vec3, Vec3>& ends) {
            return (m_plane.project(ends.second) - m_plane.project(ends.first)).normalized();
        };
        const Vec3 d1 = direction(m_arms[0]);
        const Vec3 d2 = direction(m_arms[1]);
        const auto [s1, s2] = sectorOf(vertex, d1, d2, line);
        const auto arm = [&](std::size_t i, const Entity& entity, const std::pair<Vec3, Vec3>& ends,
                             const Vec3& along) {
            const Vec3 a = m_plane.project(ends.first);
            const Vec3 b = m_plane.project(ends.second);
            const double ta = (a - vertex).dot(along);
            const double tb = (b - vertex).dot(along);
            const Vec3& end = ta >= tb ? ends.first : ends.second;
            if (std::max(ta, tb) > tol) {
                d.origins[i] = m_plane.project(end);
                d.anchors[i] =
                    gripAnchorAt(entity, end, tol, {Grip::Kind::End, Grip::Kind::Vertex});
            } else {
                d.origins[i] = vertex + (b - a).norm() * along;
                d.anchors[i] = std::nullopt;
            }
        };
        arm(1, m_firstLine, m_arms[0], s1 * d1);
        arm(2, m_secondLine, m_arms[1], s2 * d2);
    }

    // REQ-018-10: the center and the point of the curve toward the cursor.
    Outcome radial(const Entity& entity, const Vec3& near, Context& context)
    {
        const auto circle = circleAt(entity, near);
        if (!circle) {
            context.message(MessageId::NotACurve);
            return Outcome::Continue;
        }
        const double tol = context.drawing().tolerance();
        m_curve = entity.id;
        m_center = circle->first;
        m_radius = circle->second;
        m_plane.origin = m_center;
        add(m_center, gripAnchorAt(entity, m_center, tol, {Grip::Kind::Center}));
        add(near, radialAnchor(context.drawing(), entity.id, near));
        m_step = Step::Place;
        return Outcome::Continue;
    }

    // The dimension with its line at `cursor`; none when it measures nothing.
    [[nodiscard]] std::optional<DimensionEntity> built(const Vec3& cursor,
                                                       const Drawing& drawing) const
    {
        DimensionEntity d{.kind = m_kind,
                          .normal = m_plane.normal,
                          .xAxis = m_plane.x,
                          .origins = {},
                          .line = m_plane.project(cursor),
                          .rotation = 0.0,
                          .textAt = std::nullopt,
                          .textAngle = m_textAngle,
                          .text = m_text,
                          .style = drawing.currentDimStyle(),
                          .anchors = m_anchors};
        for (const Vec3& p : m_origins) {
            d.origins.push_back(m_plane.project(p));
        }
        if (m_kind == DimensionKind::Linear) {
            d.rotation = m_rotation.value_or(automaticRotation(d.line));
        }
        if (m_kind == DimensionKind::Angular && m_arms.size() == 2) {
            arms(d, d.line, drawing.tolerance());
        }
        if ((m_kind == DimensionKind::Radius || m_kind == DimensionKind::Diameter) &&
            d.origins.size() == 2) {
            // The point of the curve in the direction of the cursor.
            const Vec3 toward = d.line - d.origins[0];
            if (toward.norm() > 0.0) {
                d.origins[1] = d.origins[0] + m_radius * toward.normalized();
                d.anchors[1] = radialAnchor(drawing, m_curve, d.origins[1]);
            }
        }
        const DimStyle* style = drawing.findDimStyle(d.style);
        if (style == nullptr) {
            return std::nullopt;
        }
        if (!(measureOf(d, *style) > 0.0)) {
            return std::nullopt;
        }
        refreshGraphics(d, *style);
        return d;
    }

    // REQ-018-07: horizontal when the cursor is above or below the
    // origins, vertical when it is to their side.
    [[nodiscard]] double automaticRotation(const Vec3& cursor) const
    {
        const double u0 = m_plane.u(m_origins[0]);
        const double u1 = m_plane.u(m_origins[1]);
        const double v0 = m_plane.v(m_origins[0]);
        const double v1 = m_plane.v(m_origins[1]);
        const double u = m_plane.u(cursor);
        const double v = m_plane.v(cursor);
        const auto outside = [](double t, double a, double b) {
            return std::max({std::min(a, b) - t, t - std::max(a, b), 0.0});
        };
        return outside(u, u0, u1) > outside(v, v0, v1) ? kPi / 2.0 : 0.0;
    }

    Outcome place(const Vec3& cursor, Context& context)
    {
        const Drawing& drawing = context.drawing();
        const auto dimension = built(cursor, drawing);
        if (!dimension) {
            context.message(MessageId::ZeroLength);
            return Outcome::Continue;
        }
        const double measure = measureOf(*dimension, *drawing.findDimStyle(dimension->style));
        const Entity entity = newEntity(context, *dimension);
        context.apply({.removed = {}, .added = {entity}});
        context.report(MessageId::DimensionCreated,
                       {m_kind == DimensionKind::Angular ? measure * 180.0 / kPi : measure,
                        static_cast<double>(m_kind)});
        return Outcome::Finished;
    }

    DimensionKind m_kind = DimensionKind::Linear;
    Step m_step = Step::First;
    DimensionPlane m_plane;
    std::vector<Vec3> m_origins;
    std::vector<std::optional<Anchor>> m_anchors;
    std::optional<double> m_rotation;
    std::optional<double> m_textAngle;
    std::string m_text;
    Entity m_firstLine{};
    Entity m_secondLine{};
    Vec3 m_firstNear = Vec3::Zero();
    std::vector<std::pair<Vec3, Vec3>> m_arms; // the two lines of an angle
    EntityId m_curve{};
    Vec3 m_center = Vec3::Zero();
    double m_radius = 0.0;
};

// REQ-018-24: DIMREASSOCIATE (each origin of each dimension chosen: a point,
// held by its snap, or Enter for the next) and DIMDISASSOCIATE (every
// anchor of the dimensions chosen let go).
class AssociationCommand final : public DraftCommand
{
public:
    explicit AssociationCommand(CommandName name)
        : m_reassociate(name == CommandName::DimReassociate)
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
        return {.id = m_selecting ? PromptId::SelectObjects : PromptId::ReassociateOrigin,
                .options = {}};
    }
    [[nodiscard]] InputKind inputKind() const override
    {
        return m_selecting ? InputKind::Text : InputKind::Point;
    }
    [[nodiscard]] bool wantsPoint() const override { return !m_selecting; }
    [[nodiscard]] bool wantsSelection() const override { return m_selecting; }

    void feedSelection(std::span<const EntityId> ids) override
    {
        m_selection.assign(ids.begin(), ids.end());
    }

    Outcome enter(Context& context) override
    {
        if (m_selecting) {
            return confirm(context);
        }
        return next(context);
    }

    Outcome feedPoint(const Vec3& point, Context& context) override
    {
        const Drawing& drawing = context.drawing();
        const Entity* entity = drawing.find(m_selection[m_dimension]);
        if (entity == nullptr) {
            return next(context);
        }
        Entity changed = *entity;
        auto& d = std::get<DimensionEntity>(changed.shape);
        d.origins[m_origin] = point;
        d.anchors[m_origin] = context.pointAnchor();
        refreshGraphics(changed, drawing);
        context.apply({.removed = {*entity}, .added = {changed}});
        if (context.pointAnchor()) {
            ++m_count;
        }
        return next(context);
    }

    void finish(Context& context) override
    {
        if (m_reassociate && m_count > 0) {
            context.message(MessageId::DimensionsReassociated, m_count);
        }
    }

    [[nodiscard]] Preview preview(const std::optional<Vec3>& cursor,
                                  const Drawing& drawing) const override
    {
        Preview result;
        if (m_selecting || !cursor || m_dimension >= m_selection.size()) {
            return result;
        }
        if (const Entity* entity = drawing.find(m_selection[m_dimension])) {
            const auto& d = std::get<DimensionEntity>(entity->shape);
            result.rubberBand = std::make_pair(d.origins[m_origin], *cursor);
        }
        return result;
    }

private:
    Outcome confirm(Context& context)
    {
        const Drawing& drawing = context.drawing();
        std::erase_if(m_selection, [&](EntityId id) {
            const Entity* entity = drawing.find(id);
            return entity == nullptr || !isDimension(*entity);
        });
        if (!keepEditable(m_selection, context)) {
            return Outcome::Finished;
        }
        if (!m_reassociate) {
            return disassociate(context);
        }
        m_selecting = false;
        m_dimension = 0;
        m_origin = 0;
        return Outcome::Continue;
    }

    Outcome disassociate(Context& context)
    {
        const Drawing& drawing = context.drawing();
        DrawingEdit edit;
        for (const Entity& entity : entitiesOf(drawing, m_selection)) {
            Entity changed = entity;
            auto& d = std::get<DimensionEntity>(changed.shape);
            if (std::ranges::none_of(d.anchors, [](const auto& a) { return a.has_value(); })) {
                continue;
            }
            std::ranges::fill(d.anchors, std::nullopt);
            edit.removed.push_back(entity);
            edit.added.push_back(changed);
        }
        if (!edit.added.empty()) {
            context.apply(edit);
        }
        context.message(MessageId::DimensionsDisassociated, static_cast<int>(edit.added.size()));
        return Outcome::Finished;
    }

    // The next origin, of this dimension or the next one; the end after the
    // last.
    Outcome next(Context& context)
    {
        const Drawing& drawing = context.drawing();
        ++m_origin;
        while (m_dimension < m_selection.size()) {
            const Entity* entity = drawing.find(m_selection[m_dimension]);
            if (entity != nullptr &&
                m_origin < std::get<DimensionEntity>(entity->shape).origins.size()) {
                return Outcome::Continue;
            }
            ++m_dimension;
            m_origin = 0;
        }
        return Outcome::Finished;
    }

    bool m_reassociate;
    bool m_selecting = true;
    std::vector<EntityId> m_selection;
    std::size_t m_dimension = 0;
    std::size_t m_origin = 0;
    int m_count = 0;
};

} // namespace

std::unique_ptr<DraftCommand> makeDimensionCommand(CommandName name)
{
    if (name == CommandName::DimReassociate || name == CommandName::DimDisassociate) {
        return std::make_unique<AssociationCommand>(name);
    }
    return std::make_unique<DimensionCommand>(name);
}

} // namespace fem::geom::detail
