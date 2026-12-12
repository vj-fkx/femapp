// Feature 018: the anchors of the dimensions and how they follow the edits
// (T12 to T15; REQ-018-19 to 23; design §4.3, §5.3).

#include <fem/geom/associate.hpp>
#include <fem/geom/commands.hpp>
#include <fem/geom/dim_style.hpp>
#include <fem/geom/dimension.hpp>
#include <fem/geom/drawing.hpp>
#include <fem/geom/modify.hpp>
#include <fem/geom/point_resolver.hpp>

#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cmath>
#include <numbers>
#include <optional>
#include <stdexcept>
#include <string_view>
#include <utility>
#include <variant>
#include <vector>

namespace {

// The value of an optional a test has just required: clang-tidy's
// bugprone-unchecked-optional-access does not see through Catch2's REQUIRE.
template <typename T>
const T& checked(const std::optional<T>& value)
{
    if (!value.has_value()) {
        throw std::logic_error("the optional is empty");
    }
    return *value;
}

using fem::geom::Anchor;
using fem::geom::CommandName;
using fem::geom::CommandSession;
using fem::geom::DimensionEntity;
using fem::geom::DimensionKind;
using fem::geom::Drawing;
using fem::geom::DrawingEdit;
using fem::geom::Entity;
using fem::geom::EntityId;
using fem::geom::EntityShape;
using fem::geom::LineEntity;
using fem::geom::MessageId;
using fem::geom::SnapMode;
using fem::geom::SnapSource;
using fem::geom::Vec3;
using Kind = fem::geom::Grip::Kind;

constexpr double kPi = std::numbers::pi;

bool near(const Vec3& a, const Vec3& b, double tol = 1e-9)
{
    return (a - b).norm() <= tol;
}

Anchor grip(EntityId entity, Kind kind, std::size_t index = 0)
{
    return {.kind = Anchor::Kind::Grip, .entity = entity, .grip = kind, .index = index};
}

// A session on a drawing; what it says and finishes is gathered.
struct Run
{
    Drawing drawing;
    CommandSession session{drawing};
    std::vector<fem::geom::Message> messages;
    std::vector<DrawingEdit> edits;

    EntityId add(EntityShape shape)
    {
        const EntityId id = drawing.nextId();
        drawing.apply({.removed = {}, .added = {{.id = id, .shape = std::move(shape)}}});
        return id;
    }
    EntityId line(const Vec3& a, const Vec3& b) { return add(LineEntity{.start = a, .end = b}); }

    // A linear dimension between two points, with the anchors given, drawn
    // with the Standard.
    EntityId addDimension(const Vec3& a, const Vec3& b, const Vec3& line,
                          std::vector<std::optional<Anchor>> anchors,
                          DimensionKind kind = DimensionKind::Aligned)
    {
        DimensionEntity d{
            .kind = kind, .origins = {a, b}, .line = line, .anchors = std::move(anchors)};
        fem::geom::refreshGraphics(d, drawing.dimStyles().front());
        return add(d);
    }
    [[nodiscard]] const DimensionEntity& dim(EntityId id) const
    {
        return std::get<DimensionEntity>(drawing.find(id)->shape);
    }

    void start(CommandName name, std::vector<EntityId> selection)
    {
        session.start(name, selection);
        drain();
    }
    void text(std::string_view t)
    {
        session.feedText(t);
        drain();
    }
    void point(const Vec3& p)
    {
        session.feedPoint(p);
        drain();
    }
    void drain()
    {
        for (const auto& m : session.takeMessages()) {
            messages.push_back(m);
        }
        for (auto& e : session.takeFinishedEdits()) {
            edits.push_back(std::move(e));
        }
    }
    [[nodiscard]] int countOf(MessageId id) const
    {
        const auto it = std::ranges::find_if(messages, [id](const auto& m) { return m.id == id; });
        return it == messages.end() ? -1 : it->count;
    }
};

// The dimension is drawn as its style draws it.
bool drawnAsStyled(const Run& run, EntityId id)
{
    const DimensionEntity& d = run.dim(id);
    return d.graphics == fem::geom::dimensionGraphics(d, run.drawing.dimStyles().front());
}

} // namespace

// --- T12: anchors ----------------------------------------------------------------

TEST_CASE("the anchor of each snap", "[geom][associate]")
{
    Run run;
    const EntityId line = run.line(Vec3(0, 0, 0), Vec3(10, 0, 0));
    const EntityId other = run.line(Vec3(5, -5, 0), Vec3(5, 5, 0));
    const EntityId polyline = run.add(fem::geom::PolylineEntity{
        .vertices = {Vec3(0, 10, 0), Vec3(4, 10, 0), Vec3(4, 14, 0)}, .bulges = {1, 0}});
    const EntityId circle = run.add(fem::geom::CircleEntity{.center = Vec3(20, 0, 0), .radius = 2});
    const EntityId point = run.add(fem::geom::PointEntity{.position = Vec3(30, 0, 0)});
    const EntityId spline = run.add(fem::geom::SplineEntity{
        .degree = 3,
        .controlPoints = {Vec3(0, 20, 0), Vec3(1, 22, 0), Vec3(3, 22, 0), Vec3(4, 20, 0)},
        .knots = {0, 0, 0, 0, 1, 1, 1, 1},
        .fitPoints = {Vec3(0, 20, 0), Vec3(4, 20, 0)}});
    const Drawing& d = run.drawing;
    const auto at = [&](SnapMode mode, EntityId e, const Vec3& p,
                        std::optional<EntityId> o = std::nullopt) {
        return fem::geom::anchorAt(d, SnapSource{.mode = mode, .entity = e, .other = o}, p);
    };
    CHECK(at(SnapMode::Endpoint, line, Vec3(10, 0, 0)) == grip(line, Kind::End, 1));
    CHECK(at(SnapMode::Midpoint, line, Vec3(5, 0, 0)) == grip(line, Kind::Mid));
    CHECK(at(SnapMode::Endpoint, polyline, Vec3(4, 10, 0)) == grip(polyline, Kind::Vertex, 1));
    // The middle and the center of the arc piece of the polyline.
    CHECK(at(SnapMode::Midpoint, polyline, Vec3(2, 8, 0)) == grip(polyline, Kind::Mid, 0));
    CHECK(at(SnapMode::Center, polyline, Vec3(2, 10, 0)) == grip(polyline, Kind::Center, 0));
    CHECK(at(SnapMode::Center, circle, Vec3(20, 0, 0)) == grip(circle, Kind::Center));
    CHECK(at(SnapMode::Endpoint, point, Vec3(30, 0, 0)) == grip(point, Kind::Point));
    CHECK(at(SnapMode::Endpoint, spline, Vec3(4, 20, 0)) == grip(spline, Kind::FitPoint, 1));
    CHECK(at(SnapMode::Intersection, line, Vec3(5, 0, 0), other) ==
          Anchor{.kind = Anchor::Kind::Intersection, .entity = line, .other = other});
    // None for the nearest point, nor off the points of the entity.
    CHECK_FALSE(at(SnapMode::Nearest, line, Vec3(3, 0, 0)).has_value());
    CHECK_FALSE(at(SnapMode::Endpoint, line, Vec3(3, 0, 0)).has_value());
    CHECK_FALSE(at(SnapMode::Perpendicular, line, Vec3(3, 0, 0)).has_value());
    CHECK_FALSE(at(SnapMode::Endpoint, EntityId{999}, Vec3(3, 0, 0)).has_value());
    // A radial anchor: the angle on the circle.
    const auto radial = fem::geom::radialAnchor(d, circle, Vec3(20, 2, 0));
    REQUIRE(radial.has_value());
    CHECK(std::abs(checked(radial).angle - kPi / 2) < 1e-12);
    CHECK_FALSE(fem::geom::radialAnchor(d, line, Vec3(1, 0, 0)).has_value());
}

TEST_CASE("the resolver says where its snap came from", "[geom][associate]")
{
    Run run;
    const EntityId a = run.line(Vec3(0, 0, 0), Vec3(4, 0, 0));
    const EntityId b = run.line(Vec3(2, -2, 0), Vec3(2, 2, 0));
    fem::geom::ScreenView view;
    view.viewProjection << 0.1, 0, 0, 0, //
        0, 0.1, 0, 0,                    //
        0, 0, -0.01, 0,                  //
        0, 0, 0, 1;
    view.width = 800.0;
    view.height = 800.0;
    view.orthographic = true;
    view.rayDirection = -Vec3::UnitZ();
    const auto under = [&](double x, double y) {
        view.rayOrigin = Vec3(x, y, 100);
        view.cursor = {(x / 10.0 + 1.0) * 400.0, (1.0 - y / 10.0) * 400.0};
        return fem::geom::PointResolver{}.resolve(run.drawing, view, {}, std::nullopt);
    };
    const auto end = under(4.01, 0.01);
    REQUIRE(end.has_value());
    REQUIRE(checked(end).source.has_value());
    CHECK(checked(checked(end).source).mode == SnapMode::Endpoint);
    CHECK(checked(checked(end).source).entity == a);
    const auto cross = under(2.01, 0.02);
    REQUIRE(cross.has_value());
    REQUIRE(checked(cross).source.has_value());
    CHECK(checked(checked(cross).source).mode == SnapMode::Intersection);
    const std::vector got{checked(checked(cross).source).entity,
                          checked(checked(cross).source).other.value_or(EntityId{})};
    CHECK(std::ranges::is_permutation(got, std::vector{a, b}));
    // Off every snap: no source.
    const auto free = under(-7, 7);
    REQUIRE(free.has_value());
    CHECK_FALSE(checked(free).source.has_value());
}

TEST_CASE("an anchor gives the point it holds now", "[geom][associate]")
{
    Run run;
    const EntityId line = run.line(Vec3(0, 0, 0), Vec3(10, 0, 0));
    const EntityId other = run.line(Vec3(5, -5, 0), Vec3(5, 5, 0));
    const EntityId polyline = run.add(
        fem::geom::PolylineEntity{.vertices = {Vec3(0, 10, 0), Vec3(4, 10, 0), Vec3(4, 14, 0)}});
    const EntityId circle = run.add(fem::geom::CircleEntity{.center = Vec3(20, 0, 0), .radius = 2});
    Drawing& d = run.drawing;
    // Moved: the new end; the crossing moves with it.
    d.apply({.removed = {*d.find(other)},
             .added = {{.id = other,
                        .shape = LineEntity{.start = Vec3(7, -5, 0), .end = Vec3(7, 5, 0)}}}});
    CHECK(near(checked(fem::geom::evaluate(d, grip(other, Kind::End, 1), Vec3::Zero())),
               Vec3(7, 5, 0)));
    const Anchor crossing{.kind = Anchor::Kind::Intersection, .entity = line, .other = other};
    CHECK(near(checked(fem::geom::evaluate(d, crossing, Vec3(5, 0, 0))), Vec3(7, 0, 0)));
    // The circle scaled: the radial point at the same angle.
    d.apply({.removed = {*d.find(circle)},
             .added = {{.id = circle,
                        .shape = fem::geom::CircleEntity{.center = Vec3(20, 0, 0), .radius = 5}}}});
    const Anchor radial{.kind = Anchor::Kind::Radial, .entity = circle, .angle = kPi / 2};
    CHECK(near(checked(fem::geom::evaluate(d, radial, Vec3::Zero())), Vec3(20, 5, 0)));
    // Gone: the third vertex of a polyline that lost it; a line deleted; a
    // crossing that no longer exists.
    d.apply({.removed = {*d.find(polyline)},
             .added = {{.id = polyline,
                        .shape = fem::geom::PolylineEntity{
                            .vertices = {Vec3(0, 10, 0), Vec3(4, 10, 0)}}}}});
    CHECK_FALSE(fem::geom::evaluate(d, grip(polyline, Kind::Vertex, 2), Vec3::Zero()).has_value());
    d.apply({.removed = {*d.find(other)},
             .added = {{.id = other,
                        .shape = LineEntity{.start = Vec3(70, -5, 0), .end = Vec3(70, 5, 0)}}}});
    CHECK_FALSE(fem::geom::evaluate(d, crossing, Vec3(5, 0, 0)).has_value());
    d.apply({.removed = {*d.find(line)}, .added = {}});
    CHECK_FALSE(fem::geom::evaluate(d, grip(line, Kind::End, 0), Vec3::Zero()).has_value());
}

// --- T13: followDimensions without lineage ---------------------------------------

namespace {

// A line from (0, 0) to (10, 0) and a dimension held by its ends.
struct Held : Run
{
    EntityId held;
    EntityId dimension;

    Held()
        : held(line(Vec3(0, 0, 0), Vec3(10, 0, 0)))
        , dimension(Run::addDimension(Vec3(0, 0, 0), Vec3(10, 0, 0), Vec3(5, 4, 0),
                                      {grip(held, Kind::End, 0), grip(held, Kind::End, 1)}))
    {}
};

} // namespace

TEST_CASE("a dimension follows its line moved, rotated and scaled", "[geom][associate]")
{
    Held run;
    const DimensionEntity before = run.dim(run.dimension);
    run.start(CommandName::Move, {run.held});
    run.point(Vec3(0, 0, 0));
    run.point(Vec3(3, 2, 0));
    REQUIRE(run.edits.size() == 1);
    CHECK(near(run.dim(run.dimension).origins[0], Vec3(3, 2, 0)));
    CHECK(near(run.dim(run.dimension).origins[1], Vec3(13, 2, 0)));
    // The line goes with them, at the same distance.
    CHECK(near(run.dim(run.dimension).line, Vec3(8, 6, 0)));
    CHECK(drawnAsStyled(run, run.dimension));
    CHECK(run.countOf(MessageId::Disassociated) == -1);
    // One undo step for both.
    run.drawing.revert(run.edits.back());
    CHECK(run.dim(run.dimension) == before);

    run.start(CommandName::Rotate, {run.held});
    run.point(Vec3(0, 0, 0));
    run.text("90");
    CHECK(near(run.dim(run.dimension).origins[1], Vec3(0, 10, 0)));
    CHECK(near(run.dim(run.dimension).line, Vec3(-4, 5, 0)));
    CHECK(drawnAsStyled(run, run.dimension));

    run.start(CommandName::Scale, {run.held});
    run.point(Vec3(0, 0, 0));
    run.text("2");
    CHECK(near(run.dim(run.dimension).origins[1], Vec3(0, 20, 0)));
    CHECK(std::abs(fem::geom::measureOf(run.dim(run.dimension), {}) - 20.0) < 1e-12);
}

TEST_CASE("a dimension follows the grip of its line", "[geom][associate]")
{
    Held run;
    run.session.startGrip(std::vector{run.held}, Vec3(10, 0, 0));
    run.point(Vec3(12, 3, 0));
    REQUIRE(run.edits.size() == 1);
    CHECK(near(run.dim(run.dimension).origins[1], Vec3(12, 3, 0)));
    CHECK(run.dim(run.dimension).anchors[1] == grip(run.held, Kind::End, 1));
    CHECK(drawnAsStyled(run, run.dimension));
}

TEST_CASE("a moved text goes with the origins", "[geom][associate]")
{
    Held run;
    DimensionEntity moved = run.dim(run.dimension);
    moved.textAt = Vec3(5, 9, 0);
    run.drawing.apply({.removed = {*run.drawing.find(run.dimension)},
                       .added = {{.id = run.dimension, .shape = moved}}});
    run.start(CommandName::Move, {run.held});
    run.point(Vec3(0, 0, 0));
    run.point(Vec3(0, -1, 0));
    CHECK(near(checked(run.dim(run.dimension).textAt), Vec3(5, 8, 0)));
}

TEST_CASE("an erased line lets go of only its origins", "[geom][associate]")
{
    Held run;
    const EntityId other = run.line(Vec3(0, 5, 0), Vec3(0, 9, 0));
    const EntityId mixed =
        run.addDimension(Vec3(10, 0, 0), Vec3(0, 9, 0), Vec3(8, 8, 0),
                         {grip(run.held, Kind::End, 1), grip(other, Kind::End, 1)});
    run.start(CommandName::Erase, {run.held});
    REQUIRE(run.edits.size() == 1);
    CHECK(run.countOf(MessageId::Disassociated) == 2);
    CHECK_FALSE(run.dim(run.dimension).anchors[0].has_value());
    CHECK_FALSE(run.dim(run.dimension).anchors[1].has_value());
    CHECK(near(run.dim(run.dimension).origins[1], Vec3(10, 0, 0)));
    CHECK_FALSE(run.dim(mixed).anchors[0].has_value());
    CHECK(run.dim(mixed).anchors[1] == grip(other, Kind::End, 1));
    // Undone: held again.
    run.drawing.revert(run.edits.back());
    CHECK(run.dim(run.dimension).anchors[0] == grip(run.held, Kind::End, 0));
}

TEST_CASE("a dimension moved alone lets go; one not touched stays out", "[geom][associate]")
{
    Held run;
    const EntityId far = run.line(Vec3(0, 50, 0), Vec3(10, 50, 0));
    const EntityId untouched = run.addDimension(Vec3(0, 50, 0), Vec3(10, 50, 0), Vec3(5, 55, 0),
                                                {grip(far, Kind::End, 0), grip(far, Kind::End, 1)});
    run.start(CommandName::Move, {run.dimension});
    run.point(Vec3(0, 0, 0));
    run.point(Vec3(0, 1, 0));
    REQUIRE(run.edits.size() == 1);
    CHECK_FALSE(run.dim(run.dimension).anchors[0].has_value());
    CHECK(near(run.dim(run.dimension).origins[0], Vec3(0, 1, 0)));
    // The dimension and its line moved together keep their anchors.
    run.start(CommandName::Move, {far, untouched});
    run.point(Vec3(0, 0, 0));
    run.point(Vec3(1, 0, 0));
    CHECK(run.dim(untouched).anchors[0] == grip(far, Kind::End, 0));
    CHECK(near(run.dim(untouched).origins[0], Vec3(1, 50, 0)));
    // A line moved: the dimension of another line is not in the edit.
    run.start(CommandName::Move, {run.held});
    run.point(Vec3(0, 0, 0));
    run.point(Vec3(0, -3, 0));
    const DrawingEdit& last = run.edits.back();
    CHECK(std::ranges::find(last.added, untouched, &Entity::id) == last.added.end());
}

// --- T14: the lineage ------------------------------------------------------------

namespace {

fem::geom::Ray downOn(const Vec3& p)
{
    return {.origin = p + Vec3(0, 0, 10), .direction = -Vec3::UnitZ()};
}

void trim(Run& run, std::vector<EntityId> edges, EntityId at, const Vec3& p)
{
    run.session.start(CommandName::Trim);
    run.session.feedSelection(edges);
    run.text("");
    run.session.feedPick(at, downOn(p));
    run.drain();
    run.text("");
}

} // namespace

TEST_CASE("a dimension follows a trimmed line to its pieces", "[geom][associate]")
{
    Held run;
    const EntityId a = run.line(Vec3(3, -2, 0), Vec3(3, 2, 0));
    const EntityId b = run.line(Vec3(7, -2, 0), Vec3(7, 2, 0));

    SECTION("the middle: the far end is now the end of the new piece")
    {
        trim(run, {a, b}, run.held, Vec3(5, 0, 0));
        REQUIRE(run.edits.size() == 1);
        const auto& d = run.dim(run.dimension);
        CHECK(near(d.origins[0], Vec3(0, 0, 0)));
        CHECK(near(d.origins[1], Vec3(10, 0, 0)));
        CHECK(d.anchors[0] == grip(run.held, Kind::End, 0));
        REQUIRE(d.anchors[1].has_value());
        CHECK(checked(d.anchors[1]).entity != run.held);
        CHECK(run.countOf(MessageId::Disassociated) == -1);
        // The undo brings the anchor back to the whole line.
        run.drawing.revert(run.edits.back());
        CHECK(run.dim(run.dimension).anchors[1] == grip(run.held, Kind::End, 1));
    }
    SECTION("an end: the origin goes to the cut")
    {
        trim(run, {b}, run.held, Vec3(9, 0, 0));
        const auto& d = run.dim(run.dimension);
        CHECK(near(d.origins[1], Vec3(7, 0, 0)));
        CHECK(d.anchors[1] == grip(run.held, Kind::End, 1));
        CHECK(drawnAsStyled(run, run.dimension));
    }
    SECTION("the TRIM Undo undoes the dimension too")
    {
        run.session.start(CommandName::Trim);
        run.session.feedSelection(std::vector{b});
        run.text("");
        run.session.feedPick(run.held, downOn(Vec3(9, 0, 0)));
        run.drain();
        CHECK(near(run.dim(run.dimension).origins[1], Vec3(7, 0, 0)));
        run.text("U");
        CHECK(near(run.dim(run.dimension).origins[1], Vec3(10, 0, 0)));
        CHECK(run.dim(run.dimension).anchors[1] == grip(run.held, Kind::End, 1));
        run.text("");
    }
}

TEST_CASE("a dimension follows EXPLODE and JOIN", "[geom][associate]")
{
    Run run;
    const EntityId polyline = run.add(
        fem::geom::PolylineEntity{.vertices = {Vec3(0, 0, 0), Vec3(10, 0, 0), Vec3(10, 6, 0)}});
    // On the second and third vertices, and on the middle of the second
    // piece.
    const EntityId d1 =
        run.addDimension(Vec3(10, 0, 0), Vec3(10, 6, 0), Vec3(14, 3, 0),
                         {grip(polyline, Kind::Vertex, 1), grip(polyline, Kind::Vertex, 2)});
    const EntityId d2 =
        run.addDimension(Vec3(0, 0, 0), Vec3(10, 3, 0), Vec3(5, -4, 0),
                         {grip(polyline, Kind::Vertex, 0), grip(polyline, Kind::Mid, 1)});
    run.start(CommandName::Explode, {polyline});
    REQUIRE(run.edits.size() == 1);
    CHECK(run.countOf(MessageId::Disassociated) == -1);
    const auto& e1 = run.dim(d1);
    REQUIRE(e1.anchors[0].has_value());
    REQUIRE(e1.anchors[1].has_value());
    CHECK(near(checked(fem::geom::evaluate(run.drawing, checked(e1.anchors[0]), Vec3::Zero())),
               Vec3(10, 0, 0)));
    CHECK(near(checked(fem::geom::evaluate(run.drawing, checked(e1.anchors[1]), Vec3::Zero())),
               Vec3(10, 6, 0)));
    CHECK(checked(e1.anchors[1]).grip == Kind::End);
    const auto& e2 = run.dim(d2);
    REQUIRE(e2.anchors[1].has_value());
    CHECK(checked(e2.anchors[1]).grip == Kind::Mid);
    CHECK(near(checked(fem::geom::evaluate(run.drawing, checked(e2.anchors[1]), Vec3::Zero())),
               Vec3(10, 3, 0)));

    // Joined back: on the vertices of the one polyline.
    std::vector<EntityId> lines;
    for (const Entity& e : run.drawing.entities()) {
        if (std::holds_alternative<LineEntity>(e.shape)) {
            lines.push_back(e.id);
        }
    }
    REQUIRE(lines.size() == 2);
    run.start(CommandName::Join, lines);
    REQUIRE(run.edits.size() == 2);
    CHECK(run.countOf(MessageId::Disassociated) == -1);
    const auto& j1 = run.dim(d1);
    REQUIRE(j1.anchors[1].has_value());
    CHECK(checked(j1.anchors[1]).grip == Kind::Vertex);
    CHECK(std::holds_alternative<fem::geom::PolylineEntity>(
        run.drawing.find(checked(j1.anchors[1]).entity)->shape));
    CHECK(near(run.dim(d1).origins[1], Vec3(10, 6, 0)));
}

TEST_CASE("a point that is no longer there lets go", "[geom][associate]")
{
    // A circle trimmed into an arc has no quadrants: both origins let go,
    // and stay where they were.
    Run run;
    const EntityId circle = run.add(fem::geom::CircleEntity{.center = Vec3(0, 0, 0), .radius = 5});
    const EntityId edge = run.line(Vec3(-8, -2, 0), Vec3(8, -2, 0));
    const EntityId d =
        run.addDimension(Vec3(0, -5, 0), Vec3(0, 5, 0), Vec3(6, 0, 0),
                         {grip(circle, Kind::Quadrant, 3), grip(circle, Kind::Quadrant, 1)});
    trim(run, {edge}, circle, Vec3(0, -5, 0));
    REQUIRE(run.edits.size() == 1);
    CHECK(run.countOf(MessageId::Disassociated) == 1);
    CHECK_FALSE(run.dim(d).anchors[0].has_value());
    CHECK_FALSE(run.dim(d).anchors[1].has_value());
    CHECK(near(run.dim(d).origins[0], Vec3(0, -5, 0)));
}

// --- T15: the copies -------------------------------------------------------------

TEST_CASE("the copies of a dimension hold the copies of its line", "[geom][associate]")
{
    const auto copiesHeld = [](Run& run, EntityId original, EntityId dimension) {
        // Every dimension but the first holds a line that is not the first.
        std::size_t copies = 0;
        for (const Entity& e : run.drawing.entities()) {
            const auto* d = std::get_if<DimensionEntity>(&e.shape);
            if (d == nullptr || e.id == dimension) {
                continue;
            }
            ++copies;
            for (std::size_t i = 0; i < 2; ++i) {
                REQUIRE(d->anchors[i].has_value());
                CHECK(d->anchors[i]->entity != original);
                CHECK(near(*fem::geom::evaluate(run.drawing, *d->anchors[i], d->origins[i]),
                           d->origins[i]));
            }
        }
        return copies;
    };
    SECTION("COPY")
    {
        Held run;
        run.start(CommandName::Copy, {run.held, run.dimension});
        run.point(Vec3(0, 0, 0));
        run.point(Vec3(0, 20, 0));
        run.point(Vec3(0, 40, 0));
        run.text("");
        CHECK(copiesHeld(run, run.held, run.dimension) == 2);
        CHECK(run.dim(run.dimension).anchors[0] == grip(run.held, Kind::End, 0));
    }
    SECTION("MIRROR without erasing")
    {
        Held run;
        run.start(CommandName::Mirror, {run.held, run.dimension});
        run.point(Vec3(0, -5, 0));
        run.point(Vec3(10, -5, 0));
        run.text("N");
        CHECK(copiesHeld(run, run.held, run.dimension) == 1);
    }
    SECTION("ROTATE with Copy")
    {
        Held run;
        run.start(CommandName::Rotate, {run.held, run.dimension});
        run.point(Vec3(0, 0, 0));
        run.text("C");
        run.text("90");
        CHECK(copiesHeld(run, run.held, run.dimension) == 1);
    }
    SECTION("ARRAYRECT")
    {
        Held run;
        run.start(CommandName::ArrayRect, {run.held, run.dimension});
        for (const std::string_view value : {"2", "20", "3", "20", "1"}) {
            run.text(value);
        }
        CHECK(copiesHeld(run, run.held, run.dimension) == 5);
    }
    SECTION("ARRAYPOLAR")
    {
        Held run;
        run.start(CommandName::ArrayPolar, {run.held, run.dimension});
        run.point(Vec3(-5, 0, 0));
        for (const std::string_view value : {"4", "360", "Y"}) {
            run.text(value);
        }
        CHECK(copiesHeld(run, run.held, run.dimension) == 3);
    }
    SECTION("a grip in Move with Copy")
    {
        Held run;
        run.session.startGrip(std::vector{run.held, run.dimension}, Vec3(0, 0, 0));
        run.session.enter(); // Move
        run.drain();
        run.text("C");
        run.point(Vec3(0, 20, 0));
        run.text("");
        CHECK(copiesHeld(run, run.held, run.dimension) == 1);
    }
    SECTION("a copy without its line lets go, silently")
    {
        Held run;
        run.start(CommandName::Copy, {run.dimension});
        run.point(Vec3(0, 0, 0));
        run.point(Vec3(0, 20, 0));
        run.text("");
        CHECK(run.countOf(MessageId::Disassociated) == -1);
        const auto& entities = run.drawing.entities();
        const auto copy = std::ranges::find_if(entities, [&](const Entity& e) {
            return fem::geom::isDimension(e) && e.id != run.dimension;
        });
        REQUIRE(copy != entities.end());
        const auto& d = std::get<DimensionEntity>(copy->shape);
        CHECK_FALSE(d.anchors[0].has_value());
        CHECK_FALSE(d.anchors[1].has_value());
    }
}
