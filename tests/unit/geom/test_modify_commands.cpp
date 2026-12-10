#include <fem/geom/commands.hpp>
#include <fem/geom/curve.hpp>
#include <fem/geom/curve_algorithms.hpp>
#include <fem/geom/drawing.hpp>
#include <fem/geom/modify.hpp>

#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cmath>
#include <numbers>
#include <optional>
#include <string_view>
#include <utility>
#include <variant>
#include <vector>

// Feature 017, T18 (design §4.3, §5.1; REQ-017-01 to 08): ROTATE, SCALE and
// MIRROR through the session: the prompts and options, numbers and points,
// Reference and Copy, Yes and No, the refusals, the preview, one undo step
// with the ids back, the layers of the copies and the locked layers.

namespace {

using fem::geom::ArcEntity;
using fem::geom::Color;
using fem::geom::CommandName;
using fem::geom::CommandSession;
using fem::geom::Drawing;
using fem::geom::DrawingEdit;
using fem::geom::Entity;
using fem::geom::EntityId;
using fem::geom::InputKind;
using fem::geom::Layer;
using fem::geom::LayerId;
using fem::geom::LineEntity;
using fem::geom::MessageId;
using fem::geom::OptionId;
using fem::geom::PointEntity;
using fem::geom::PolylineEntity;
using fem::geom::PromptId;
using fem::geom::Similarity;
using fem::geom::Vec3;

constexpr double kPi = std::numbers::pi;
constexpr Color kRed{.r = 255, .g = 0, .b = 0};

bool near(const Vec3& a, const Vec3& b)
{
    return (a - b).norm() <= 1e-12;
}

// A session on a drawing with a line, a point and an arc on the layer
// "walls" (not current), in red.
struct Run
{
    Drawing drawing;
    CommandSession session{drawing};
    std::vector<fem::geom::Message> messages;
    std::vector<DrawingEdit> edits;
    LayerId walls{};
    std::vector<EntityId> ids;

    Run()
    {
        const auto layer = fem::geom::addLayer(drawing, "walls", Color{});
        REQUIRE(layer.has_value());
        drawing.apply(layer.value_or(DrawingEdit{}));
        walls = drawing.layers().back().id;
        DrawingEdit edit;
        for (const fem::geom::EntityShape& shape :
             {fem::geom::EntityShape{LineEntity{.start = Vec3(1, 0, 0), .end = Vec3(3, 0, 2)}},
              fem::geom::EntityShape{PointEntity{.position = Vec3(2, 1, 0)}},
              fem::geom::EntityShape{ArcEntity{.center = Vec3(1, 1, 0),
                                               .radius = 1.0,
                                               .startAngle = 0.0,
                                               .endAngle = kPi / 2.0}}}) {
            const EntityId id = drawing.nextId();
            ids.push_back(id);
            edit.added.push_back({.id = id, .shape = shape, .layer = walls, .color = kRed});
        }
        drawing.apply(edit);
    }

    void start(CommandName name, bool preselect = true)
    {
        if (preselect) {
            session.start(name, ids);
        } else {
            session.start(name);
        }
        drain();
    }
    void text(std::string_view line)
    {
        session.feedText(line);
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
    [[nodiscard]] std::optional<fem::geom::Message> said(MessageId id) const
    {
        const auto it = std::ranges::find_if(messages, [id](const auto& m) { return m.id == id; });
        return it == messages.end() ? std::nullopt : std::optional{*it};
    }
    // The count of the message `id`, or -1 when it was not said.
    [[nodiscard]] int countOf(MessageId id) const
    {
        return said(id).value_or(fem::geom::Message{.id = id, .count = -1}).count;
    }
    [[nodiscard]] PromptId prompt() const { return session.prompt().id; }

    // The entities as they were, under `s`, with their ids.
    [[nodiscard]] std::vector<Entity> expected(const std::vector<Entity>& before,
                                               const Similarity& s) const
    {
        std::vector<Entity> out;
        out.reserve(before.size());
        for (const Entity& e : before) {
            out.push_back(fem::geom::transformed(e, s, e.id));
        }
        return out;
    }
    [[nodiscard]] std::vector<Entity> originals() const
    {
        std::vector<Entity> out;
        out.reserve(ids.size());
        for (const EntityId id : ids) {
            out.push_back(*drawing.find(id));
        }
        return out;
    }
};

// The two entities have the same shape, within rounding.
bool sameShape(const Entity& a, const Entity& b)
{
    if (a.shape.index() != b.shape.index()) {
        return false;
    }
    const auto pa = fem::geom::verticesOf(a);
    const auto pb = fem::geom::verticesOf(b);
    return std::ranges::equal(pa, pb, [](const Vec3& p, const Vec3& q) { return near(p, q); });
}

// Every entity of `want` is in the drawing under its id, with that shape,
// on "walls" and red.
void requireInPlace(const Run& run, const std::vector<Entity>& want)
{
    REQUIRE(run.drawing.entities().size() == want.size());
    for (const Entity& w : want) {
        const Entity* got = run.drawing.find(w.id);
        REQUIRE(got != nullptr);
        CHECK(sameShape(*got, w));
        CHECK(got->layer == run.walls);
        CHECK(got->color == kRed);
    }
}

// The edit taken back gives the drawing as it was.
void requireUndone(Run& run, const std::vector<Entity>& before)
{
    REQUIRE(run.edits.size() == 1);
    run.drawing.revert(run.edits.front());
    REQUIRE(run.drawing.entities().size() == before.size());
    for (const Entity& b : before) {
        const Entity* got = run.drawing.find(b.id);
        REQUIRE(got != nullptr);
        CHECK(sameShape(*got, b));
    }
}

} // namespace

TEST_CASE("ROTATE by a typed angle, in place", "[geom][modify_commands]")
{
    Run run;
    const std::vector<Entity> before = run.originals();
    run.start(CommandName::Rotate, false);
    CHECK(run.prompt() == PromptId::SelectObjects);
    run.session.feedSelection(run.ids);
    run.text("");
    CHECK(run.prompt() == PromptId::BasePoint);
    CHECK(run.session.inputKind() == InputKind::Point);
    run.point({1.0, 0.0, 0.0});
    CHECK(run.prompt() == PromptId::RotationAngle);
    CHECK(run.session.prompt().options == std::vector{OptionId::Copy, OptionId::Reference});
    CHECK(run.session.inputKind() == InputKind::Angle);
    CHECK(run.session.referencePoint() == Vec3(1.0, 0.0, 0.0));

    // The preview turns them with the cursor, from the base point.
    const auto preview = run.session.preview(Vec3(1.0, 5.0, 0.0));
    REQUIRE(preview.ghosts.size() == 3);
    CHECK(preview.rubberBand.value_or(std::pair{Vec3::Ones(), Vec3::Ones()}).first ==
          Vec3(1.0, 0.0, 0.0));
    const Similarity quarter = Similarity::rotationZ(Vec3(1, 0, 0), kPi / 2.0);
    CHECK(sameShape(preview.ghosts[0], fem::geom::transformed(before[0], quarter, before[0].id)));

    run.text("90");
    CHECK_FALSE(run.session.isActive());
    requireInPlace(run, run.expected(before, quarter));
    // The line ends where expected: the height stays.
    const auto& line = std::get<LineEntity>(run.drawing.find(run.ids[0])->shape);
    CHECK(near(line.end, Vec3(1.0, 2.0, 2.0)));
    REQUIRE(run.said(MessageId::EntitiesRotated).has_value());
    CHECK(run.countOf(MessageId::EntitiesRotated) == 3);
    requireUndone(run, before);
}

TEST_CASE("ROTATE takes a point as the angle from the base point", "[geom][modify_commands]")
{
    Run run;
    const std::vector<Entity> before = run.originals();
    run.start(CommandName::Rotate);
    CHECK(run.prompt() == PromptId::BasePoint);
    run.point({0.0, 0.0, 0.0});
    run.point({-3.0, 0.0, 5.0});
    requireInPlace(run, run.expected(before, Similarity::rotationZ(Vec3::Zero(), kPi)));
}

TEST_CASE("ROTATE with Reference and Copy", "[geom][modify_commands]")
{
    Run run;
    const std::vector<Entity> before = run.originals();
    run.start(CommandName::Rotate);
    run.point({0.0, 0.0, 0.0});

    SECTION("a reference by two points and a typed new angle")
    {
        run.text("r");
        CHECK(run.prompt() == PromptId::ReferenceAngle);
        CHECK(run.session.inputKind() == InputKind::Angle);
        run.point({1.0, 1.0, 0.0});
        CHECK(run.prompt() == PromptId::SecondPoint);
        CHECK(run.session.referencePoint() == Vec3(1.0, 1.0, 0.0));
        run.point({1.0, 3.0, 0.0}); // 90 degrees
        CHECK(run.prompt() == PromptId::NewAngle);
        CHECK(run.session.referencePoint() == Vec3::Zero());
        run.text("30");
        requireInPlace(run, run.expected(before, Similarity::rotationZ(Vec3::Zero(), -kPi / 3.0)));
    }
    SECTION("a typed reference and a point for the new angle")
    {
        run.text("REFERENCE");
        run.text("45");
        // The preview turns by the new angle less the reference.
        const auto preview = run.session.preview(Vec3(0.0, -2.0, 0.0));
        REQUIRE(preview.ghosts.size() == 3);
        const Similarity turn = Similarity::rotationZ(Vec3::Zero(), -0.75 * kPi);
        CHECK(sameShape(preview.ghosts[1], fem::geom::transformed(before[1], turn, before[1].id)));
        run.point({0.0, -2.0, 0.0});
        requireInPlace(run, run.expected(before, turn));
    }
    SECTION("Copy: the originals stay, the copies are new on their layer")
    {
        run.text("c");
        CHECK(run.prompt() == PromptId::RotationAngle);
        run.text("90");
        REQUIRE(run.drawing.entities().size() == 6);
        const Similarity quarter = Similarity::rotationZ(Vec3::Zero(), kPi / 2.0);
        for (const Entity& old : before) {
            CHECK(sameShape(*run.drawing.find(old.id), old));
        }
        for (const Entity& e : run.drawing.entities()) {
            CHECK(e.layer == run.walls);
            CHECK(e.color == kRed);
        }
        const auto& copies = run.edits.front().added;
        REQUIRE(copies.size() == 3);
        for (std::size_t i = 0; i < 3; ++i) {
            CHECK(std::ranges::find(run.ids, copies[i].id) == run.ids.end());
            CHECK(sameShape(copies[i], fem::geom::transformed(before[i], quarter, copies[i].id)));
        }
        CHECK(run.edits.front().derived.empty());
        CHECK(run.countOf(MessageId::EntitiesRotated) == 3);
        run.drawing.revert(run.edits.front());
        CHECK(run.drawing.entities().size() == 3);
    }
}

TEST_CASE("SCALE by a factor, a point, a reference", "[geom][modify_commands]")
{
    Run run;
    const std::vector<Entity> before = run.originals();
    run.start(CommandName::Scale);
    CHECK(run.prompt() == PromptId::BasePoint);
    run.point({1.0, 0.0, 0.0});
    CHECK(run.prompt() == PromptId::ScaleFactor);
    CHECK(run.session.prompt().options == std::vector{OptionId::Copy, OptionId::Reference});
    CHECK(run.session.inputKind() == InputKind::Number);

    SECTION("a typed factor")
    {
        run.text("2.5");
        requireInPlace(run, run.expected(before, Similarity::scaling(Vec3(1, 0, 0), 2.5)));
        CHECK(run.countOf(MessageId::EntitiesScaled) == 3);
        requireUndone(run, before);
    }
    SECTION("a factor at or below zero is refused, and the prompt stays")
    {
        run.text("0");
        CHECK(run.said(MessageId::ZeroLength).has_value());
        run.messages.clear();
        run.text("-2");
        CHECK(run.said(MessageId::ZeroLength).has_value());
        CHECK(run.prompt() == PromptId::ScaleFactor);
        // Nor does the cursor on the base point give a preview.
        CHECK(run.session.preview(Vec3(1.0, 0.0, 0.0)).ghosts.empty());
        CHECK(run.edits.empty());
        run.text("0.5");
        requireInPlace(run, run.expected(before, Similarity::scaling(Vec3(1, 0, 0), 0.5)));
    }
    SECTION("a point gives its distance to the base point")
    {
        run.point({1.0, 3.0, 4.0});
        requireInPlace(run, run.expected(before, Similarity::scaling(Vec3(1, 0, 0), 5.0)));
    }
    SECTION("a reference by two points and a typed new length")
    {
        run.text("r");
        CHECK(run.prompt() == PromptId::ReferenceLength);
        run.point({0.0, 0.0, 0.0});
        run.point({0.0, 0.0, 0.0}); // no length: refused
        CHECK(run.said(MessageId::ZeroLength).has_value());
        CHECK(run.prompt() == PromptId::SecondPoint);
        run.point({0.0, 4.0, 0.0});
        CHECK(run.prompt() == PromptId::NewLength);
        run.text("6");
        requireInPlace(run, run.expected(before, Similarity::scaling(Vec3(1, 0, 0), 1.5)));
    }
    SECTION("a typed reference and a point for the new length, as copies")
    {
        run.text("c");
        run.text("r");
        run.text("0");
        CHECK(run.said(MessageId::ZeroLength).has_value());
        run.text("2");
        run.point({1.0, 1.0, 0.0});
        REQUIRE(run.drawing.entities().size() == 6);
        const auto& copies = run.edits.front().added;
        REQUIRE(copies.size() == 3);
        const Similarity half = Similarity::scaling(Vec3(1, 0, 0), 0.5);
        CHECK(sameShape(copies[2], fem::geom::transformed(before[2], half, copies[2].id)));
        CHECK(copies[2].layer == run.walls);
    }
}

TEST_CASE("MIRROR with No makes copies, with Yes keeps the ids", "[geom][modify_commands]")
{
    Run run;
    const std::vector<Entity> before = run.originals();
    run.start(CommandName::Mirror);
    CHECK(run.prompt() == PromptId::MirrorFirst);
    CHECK(run.session.inputKind() == InputKind::Point);
    run.point({0.0, 0.0, 0.0});
    CHECK(run.prompt() == PromptId::MirrorSecond);
    CHECK(run.session.inputKind() == InputKind::PointFromPrevious);
    CHECK(run.session.preview(Vec3(0.0, 3.0, 0.0)).ghosts.size() == 3);
    // A line with no length in XY is refused.
    run.point({0.0, 0.0, 7.0});
    CHECK(run.said(MessageId::ZeroLength).has_value());
    CHECK(run.prompt() == PromptId::MirrorSecond);
    run.point({0.0, 3.0, 0.0});
    CHECK(run.prompt() == PromptId::EraseSource);
    CHECK(run.session.prompt().options == std::vector{OptionId::Yes, OptionId::No});
    CHECK_FALSE(run.session.wantsPoint());
    CHECK(run.session.preview(std::nullopt).ghosts.size() == 3);
    const auto mirror = Similarity::mirror(Vec3::Zero(), Vec3(0, 3, 0), 1e-9);
    REQUIRE(mirror.has_value());
    const Similarity s = mirror.value_or(Similarity{});

    SECTION("Enter is No: the mirrored copies are new entities")
    {
        run.text("");
        REQUIRE(run.drawing.entities().size() == 6);
        for (const Entity& old : before) {
            CHECK(sameShape(*run.drawing.find(old.id), old));
        }
        const auto& copies = run.edits.front().added;
        REQUIRE(copies.size() == 3);
        for (std::size_t i = 0; i < 3; ++i) {
            CHECK(std::ranges::find(run.ids, copies[i].id) == run.ids.end());
            CHECK(sameShape(copies[i], fem::geom::transformed(before[i], s, copies[i].id)));
            CHECK(copies[i].layer == run.walls);
            CHECK(copies[i].color == kRed);
        }
        CHECK(run.countOf(MessageId::EntitiesMirrored) == 3);
    }
    SECTION("N is No")
    {
        run.text("n");
        CHECK(run.drawing.entities().size() == 6);
    }
    SECTION("Yes mirrors them in place")
    {
        run.text("Y");
        CHECK_FALSE(run.session.isActive());
        requireInPlace(run, run.expected(before, s));
        // The arc stays the quarter it was, reflected.
        const auto& arc = std::get<ArcEntity>(run.drawing.find(run.ids[2])->shape);
        CHECK(near(arc.center, Vec3(-1.0, 1.0, 0.0)));
        requireUndone(run, before);
    }
}

TEST_CASE("the transform commands leave out locked and hidden layers", "[geom][modify_commands]")
{
    Run run;
    Layer locked = *run.drawing.findLayer(run.walls);
    locked.locked = true;
    const auto lock = fem::geom::changeLayer(run.drawing, locked);
    REQUIRE(lock.has_value());
    run.drawing.apply(lock.value_or(DrawingEdit{}));
    // One more entity, on the current layer.
    const EntityId free = run.drawing.nextId();
    run.drawing.apply({.removed = {},
                       .added = {Entity{.id = free,
                                        .shape = PointEntity{.position = Vec3(5, 0, 0)},
                                        .layer = run.drawing.currentLayer(),
                                        .color = std::nullopt}}});

    SECTION("ROTATE turns only the free one")
    {
        std::vector<EntityId> all = run.ids;
        all.push_back(free);
        run.session.start(CommandName::Rotate, all);
        run.drain();
        REQUIRE(run.said(MessageId::LockedSkipped).has_value());
        CHECK(run.countOf(MessageId::LockedSkipped) == 3);
        run.point({0.0, 0.0, 0.0});
        run.text("90");
        const auto& p = std::get<PointEntity>(run.drawing.find(free)->shape);
        CHECK(near(p.position, Vec3(0.0, 5.0, 0.0)));
        CHECK(run.countOf(MessageId::EntitiesRotated) == 1);
        CHECK(std::get<PointEntity>(run.drawing.find(run.ids[1])->shape).position == Vec3(2, 1, 0));
    }
    SECTION("only locked ones: MIRROR has nothing to do")
    {
        run.start(CommandName::Mirror);
        CHECK(run.said(MessageId::NothingSelected).has_value());
        CHECK_FALSE(run.session.isActive());
        CHECK(run.edits.empty());
    }
}

TEST_CASE("Esc and Enter before the value change nothing", "[geom][modify_commands]")
{
    Run run;
    const std::vector<Entity> before = run.originals();
    run.start(CommandName::Scale);
    run.point({0.0, 0.0, 0.0});
    run.text("c");
    SECTION("Esc")
    {
        run.session.cancel();
        run.drain();
    }
    SECTION("Enter")
    {
        run.text("");
    }
    CHECK_FALSE(run.session.isActive());
    CHECK(run.edits.empty());
    requireInPlace(run, before);
}

// --- OFFSET (T19; REQ-017-01, 02, 03, 10, 13) --------------------------------

namespace {

// An entity on "walls", in red; its id.
EntityId add(Run& run, fem::geom::EntityShape shape)
{
    const EntityId id = run.drawing.nextId();
    run.drawing.apply(
        {.removed = {},
         .added = {
             Entity{.id = id, .shape = std::move(shape), .layer = run.walls, .color = kRed}}});
    return id;
}

void pick(Run& run, EntityId id)
{
    run.session.feedPick(id, fem::geom::Ray{});
    run.drain();
}

template <typename Shape>
const Shape& shapeOf(const Entity& entity)
{
    const auto* shape = std::get_if<Shape>(&entity.shape);
    REQUIRE(shape != nullptr);
    return *shape;
}

} // namespace

TEST_CASE("OFFSET a line by a typed distance, again and again", "[geom][modify_commands]")
{
    Run run;
    const EntityId line = add(run, LineEntity{.start = Vec3(0, 0, 0), .end = Vec3(4, 0, 0)});
    run.start(CommandName::Offset, false);
    CHECK(run.prompt() == PromptId::OffsetDistance);
    CHECK(run.session.prompt().options == std::vector{OptionId::Through, OptionId::Erase});
    CHECK(run.session.inputKind() == InputKind::Number);
    // A pick is not taken here.
    pick(run, line);
    CHECK(run.said(MessageId::InvalidInput).has_value());
    run.text("2");
    CHECK(run.prompt() == PromptId::OffsetObject);
    CHECK(run.session.inputKind() == InputKind::Pick);
    pick(run, line);
    CHECK(run.prompt() == PromptId::OffsetSide);
    CHECK(run.session.inputKind() == InputKind::Point);
    // The preview is the offset toward the cursor.
    const auto preview = run.session.preview(Vec3(1.0, -1.0, 0.0));
    REQUIRE(preview.ghosts.size() == 1);
    CHECK(near(shapeOf<LineEntity>(preview.ghosts[0]).start, Vec3(0.0, -2.0, 0.0)));

    run.point({1.0, 1.0, 0.0});
    CHECK(run.prompt() == PromptId::OffsetObject);
    pick(run, line);
    run.point({1.0, -5.0, 0.0});
    run.text("");
    CHECK_FALSE(run.session.isActive());
    CHECK(run.countOf(MessageId::OffsetCreated) == 2);
    REQUIRE(run.edits.size() == 1);
    const auto& made = run.edits.front().added;
    REQUIRE(made.size() == 2);
    CHECK(near(shapeOf<LineEntity>(made[0]).start, Vec3(0.0, 2.0, 0.0)));
    CHECK(near(shapeOf<LineEntity>(made[1]).end, Vec3(4.0, -2.0, 0.0)));
    for (const Entity& e : made) {
        CHECK(e.id != line);
        CHECK(e.layer == run.walls);
        CHECK(e.color == kRed);
    }
    CHECK(run.edits.front().derived.empty());
    CHECK(run.session.editDefaults().offsetDistance == 2.0);
    run.drawing.revert(run.edits.front());
    CHECK(run.drawing.entities().size() == 4);

    SECTION("Enter at the distance takes the last one")
    {
        run.start(CommandName::Offset, false);
        run.text("");
        CHECK(run.prompt() == PromptId::OffsetObject);
        pick(run, line);
        run.point({0.0, 9.0, 0.0});
        run.text("");
        REQUIRE(run.edits.size() == 2);
        CHECK(near(shapeOf<LineEntity>(run.edits.back().added.front()).start, Vec3(0.0, 2.0, 0.0)));
    }
    SECTION("a distance by two points")
    {
        run.start(CommandName::Offset, false);
        run.point({0.0, 0.0, 0.0});
        CHECK(run.prompt() == PromptId::SecondPoint);
        CHECK(run.session.referencePoint() == Vec3::Zero());
        run.point({0.0, 3.0, 4.0});
        pick(run, line);
        run.point({0.0, 1.0, 0.0});
        run.text("");
        CHECK(near(shapeOf<LineEntity>(run.edits.back().added.front()).start, Vec3(0.0, 5.0, 0.0)));
        CHECK(run.session.editDefaults().offsetDistance == 5.0);
    }
}

TEST_CASE("OFFSET Through and Erase", "[geom][modify_commands]")
{
    Run run;
    const EntityId circle =
        add(run, fem::geom::CircleEntity{.center = Vec3(0, 0, 0), .radius = 2.0});

    SECTION("Through: the circle through the point")
    {
        run.start(CommandName::Offset, false);
        run.text("t");
        CHECK(run.prompt() == PromptId::OffsetObject);
        pick(run, circle);
        CHECK(run.prompt() == PromptId::ThroughPoint);
        run.point({3.0, 4.0, 0.0});
        run.text("");
        REQUIRE(run.edits.size() == 1);
        CHECK(shapeOf<fem::geom::CircleEntity>(run.edits.front().added.front()).radius == 5.0);
    }
    SECTION("Erase: the offset takes the id of the original")
    {
        run.start(CommandName::Offset, false);
        run.text("e");
        CHECK(run.prompt() == PromptId::EraseSource);
        CHECK(run.session.prompt().options == std::vector{OptionId::Yes, OptionId::No});
        run.text("y");
        CHECK(run.prompt() == PromptId::OffsetDistance);
        run.text("1");
        pick(run, circle);
        run.point({0.0, 9.0, 0.0});
        run.text("");
        REQUIRE(run.drawing.entities().size() == 4);
        const Entity* now = run.drawing.find(circle);
        REQUIRE(now != nullptr);
        CHECK(shapeOf<fem::geom::CircleEntity>(*now).radius == 3.0);
        CHECK(now->layer == run.walls);
        CHECK(run.edits.front().derived.empty());
        run.drawing.revert(run.edits.front());
        CHECK(shapeOf<fem::geom::CircleEntity>(*run.drawing.find(circle)).radius == 2.0);
    }
    SECTION("Erase on a polyline that splits: the other pieces are its pieces")
    {
        // Two squares with a neck of width 1: inward at 0.75 the neck goes.
        const EntityId bell =
            add(run, PolylineEntity{.vertices = {Vec3(0, 0, 0), Vec3(4, 0, 0), Vec3(4, 1.5, 0),
                                                 Vec3(6, 1.5, 0), Vec3(6, 0, 0), Vec3(10, 0, 0),
                                                 Vec3(10, 4, 0), Vec3(6, 4, 0), Vec3(6, 2.5, 0),
                                                 Vec3(4, 2.5, 0), Vec3(4, 4, 0), Vec3(0, 4, 0)},
                                    .closed = true});
        run.start(CommandName::Offset, false);
        run.text("e");
        run.text("y");
        run.text("0.75");
        pick(run, bell);
        run.point({2.0, 2.0, 0.0});
        run.text("");
        REQUIRE(run.edits.size() == 1);
        const DrawingEdit& edit = run.edits.front();
        REQUIRE(edit.added.size() == 2);
        CHECK(edit.added[0].id == bell);
        REQUIRE(edit.derived.size() == 1);
        CHECK(edit.derived[0].kind == fem::geom::Derivation::Kind::Piece);
        CHECK(edit.derived[0].entity == edit.added[1].id);
        CHECK(edit.derived[0].from == std::vector{bell});
        CHECK(edit.added[1].layer == run.walls);
    }
}

TEST_CASE("OFFSET refusals keep asking", "[geom][modify_commands]")
{
    Run run;
    const EntityId circle =
        add(run, fem::geom::CircleEntity{.center = Vec3(0, 0, 0), .radius = 2.0});
    const EntityId line = add(run, LineEntity{.start = Vec3(0, 0, 0), .end = Vec3(4, 0, 0)});
    run.start(CommandName::Offset, false);
    run.text("0");
    CHECK(run.said(MessageId::ZeroLength).has_value());
    CHECK(run.prompt() == PromptId::OffsetDistance);
    run.text("3");

    // Inward past the radius: the circle vanishes, the object is asked again.
    pick(run, circle);
    CHECK(run.session.preview(Vec3(0.5, 0.0, 0.0)).ghosts.empty());
    run.point({0.5, 0.0, 0.0});
    CHECK(run.said(MessageId::OffsetVanishes).has_value());
    CHECK(run.prompt() == PromptId::OffsetObject);
    // The side on the line.
    pick(run, line);
    run.point({2.0, 0.0, 0.0});
    CHECK(run.said(MessageId::OnTheCurve).has_value());
    CHECK(run.prompt() == PromptId::OffsetObject);
    // A point has no offset.
    pick(run, run.ids[1]);
    run.point({9.0, 9.0, 0.0});
    CHECK(run.prompt() == PromptId::OffsetObject);
    run.text("");
    CHECK(run.edits.empty());
    CHECK_FALSE(run.said(MessageId::OffsetCreated).has_value());
}

TEST_CASE("OFFSET leaves out the entities of locked layers", "[geom][modify_commands]")
{
    Run run;
    const EntityId line = add(run, LineEntity{.start = Vec3(0, 0, 0), .end = Vec3(4, 0, 0)});
    Layer locked = *run.drawing.findLayer(run.walls);
    locked.locked = true;
    const auto lock = fem::geom::changeLayer(run.drawing, locked);
    REQUIRE(lock.has_value());
    run.drawing.apply(lock.value_or(DrawingEdit{}));
    run.start(CommandName::Offset, false);
    run.text("1");
    pick(run, line);
    CHECK(run.countOf(MessageId::LockedSkipped) == 1);
    CHECK(run.prompt() == PromptId::OffsetObject);
    run.text("");
    CHECK(run.edits.empty());
}

// --- TRIM and EXTEND (T20; REQ-017-01, 14 to 18) ------------------------------

namespace {

// The click straight down on `p`, as in a top view.
fem::geom::Ray downOn(const Vec3& p)
{
    return {.origin = p + Vec3(0, 0, 10), .direction = -Vec3::UnitZ()};
}

void pickAt(Run& run, EntityId id, const Vec3& p)
{
    run.session.feedPick(id, downOn(p));
    run.drain();
}

EntityId addOn(Run& run, LayerId layer, fem::geom::EntityShape shape)
{
    const EntityId id = run.drawing.nextId();
    run.drawing.apply(
        {.removed = {},
         .added = {Entity{.id = id, .shape = std::move(shape), .layer = layer, .color = kRed}}});
    return id;
}

LineEntity lineOf(const Run& run, EntityId id)
{
    const Entity* entity = run.drawing.find(id);
    REQUIRE(entity != nullptr);
    return shapeOf<LineEntity>(*entity);
}

} // namespace

TEST_CASE("TRIM at chosen edges, with Undo", "[geom][modify_commands]")
{
    Run run;
    const EntityId h = add(run, LineEntity{.start = Vec3(100, 0, 0), .end = Vec3(110, 0, 0)});
    const EntityId v1 = add(run, LineEntity{.start = Vec3(103, -2, 0), .end = Vec3(103, 2, 0)});
    const EntityId v2 = add(run, LineEntity{.start = Vec3(107, -2, 0), .end = Vec3(107, 2, 0)});
    run.start(CommandName::Trim, false);
    CHECK(run.prompt() == PromptId::SelectObjects);
    run.session.feedSelection(std::vector{v1, v2});
    run.text("");
    CHECK(run.prompt() == PromptId::TrimObject);
    CHECK(run.session.prompt().options == std::vector{OptionId::Fence, OptionId::Undo});
    CHECK(run.session.inputKind() == InputKind::Pick);

    SECTION("the middle part: two pieces, the second a Piece")
    {
        pickAt(run, h, {105.0, 0.0, 0.0});
        CHECK(run.prompt() == PromptId::TrimObject);
        CHECK(near(lineOf(run, h).end, Vec3(103, 0, 0)));
        // A line that only meets itself: no cut, and it goes on.
        pickAt(run, v1, {103.0, 1.0, 0.0});
        CHECK(run.said(MessageId::NoCut).has_value());
        CHECK(run.prompt() == PromptId::TrimObject);
        run.text("");
        CHECK_FALSE(run.session.isActive());
        CHECK(run.countOf(MessageId::EntitiesTrimmed) == 1);
        REQUIRE(run.edits.size() == 1);
        const DrawingEdit& edit = run.edits.front();
        REQUIRE(edit.derived.size() == 1);
        CHECK(edit.derived[0].from == std::vector{h});
        const Entity* piece = run.drawing.find(edit.derived[0].entity);
        REQUIRE(piece != nullptr);
        CHECK(near(shapeOf<LineEntity>(*piece).start, Vec3(107, 0, 0)));
        CHECK(piece->layer == run.walls);
        CHECK(piece->color == kRed);
        // One undo step brings back the whole line.
        run.drawing.revert(edit);
        CHECK(near(lineOf(run, h).end, Vec3(110, 0, 0)));
        CHECK(run.drawing.find(edit.derived[0].entity) == nullptr);
    }
    SECTION("Undo takes back the last one, and says when there is none")
    {
        pickAt(run, h, {105.0, 0.0, 0.0});
        run.text("u");
        CHECK(near(lineOf(run, h).end, Vec3(110, 0, 0)));
        CHECK(run.drawing.entities().size() == 6);
        run.text("U");
        CHECK(run.said(MessageId::NothingToUndo).has_value());
        // The end part: the line keeps its id and no piece is made.
        pickAt(run, h, {101.0, 0.0, 0.0});
        CHECK(near(lineOf(run, h).start, Vec3(103, 0, 0)));
        CHECK(near(lineOf(run, h).end, Vec3(110, 0, 0)));
        run.text("");
        CHECK(run.countOf(MessageId::EntitiesTrimmed) == 1);
        REQUIRE(run.edits.size() == 1);
        CHECK(run.edits.front().derived.empty());
        CHECK(run.drawing.entities().size() == 6);
    }
    SECTION("a trimmed entity that is not an edge does not become one")
    {
        // The trimmed h does not cut v1, which is no cut for itself.
        pickAt(run, h, {101.0, 0.0, 0.0});
        pickAt(run, v1, {103.0, 1.0, 0.0});
        CHECK(run.said(MessageId::NoCut).has_value());
    }
}

TEST_CASE("TRIM with Enter: every visible edge, locked ones too", "[geom][modify_commands]")
{
    Run run;
    const auto made = fem::geom::addLayer(run.drawing, "frozen", Color{});
    REQUIRE(made.has_value());
    run.drawing.apply(made.value_or(DrawingEdit{}));
    Layer frozen = run.drawing.layers().back();
    const EntityId h = add(run, LineEntity{.start = Vec3(100, 0, 0), .end = Vec3(110, 0, 0)});
    const EntityId v =
        addOn(run, frozen.id, LineEntity{.start = Vec3(103, -2, 0), .end = Vec3(103, 2, 0)});
    const EntityId circle =
        add(run, fem::geom::CircleEntity{.center = Vec3(120, 0, 0), .radius = 2.0});
    add(run, LineEntity{.start = Vec3(117, 0, 0), .end = Vec3(123, 0, 0)});
    const EntityId ring =
        add(run, fem::geom::CircleEntity{.center = Vec3(140, 0, 0), .radius = 2.0});
    add(run, LineEntity{.start = Vec3(140, 0, 0), .end = Vec3(145, 0, 0)});
    frozen.locked = true;
    const auto lock = fem::geom::changeLayer(run.drawing, frozen);
    REQUIRE(lock.has_value());
    run.drawing.apply(lock.value_or(DrawingEdit{}));

    run.start(CommandName::Trim, false);
    run.text("");
    CHECK(run.prompt() == PromptId::TrimObject);
    pickAt(run, h, {101.0, 0.0, 0.0});
    CHECK(near(lineOf(run, h).start, Vec3(103, 0, 0)));
    // The locked edge cuts, but is not trimmed.
    pickAt(run, v, {103.0, 1.0, 0.0});
    CHECK(run.countOf(MessageId::LockedSkipped) == 1);
    // A closed one with two cuts gives the open part away from the click.
    pickAt(run, circle, {120.0, 2.0, 0.0});
    const Entity* arc = run.drawing.find(circle);
    REQUIRE(arc != nullptr);
    REQUIRE(std::holds_alternative<ArcEntity>(arc->shape));
    // The bottom half stays: it passes through (120, -2) and not (120, 2).
    const auto curve = fem::geom::curveOf(*arc);
    CHECK(fem::geom::closestPoint(*curve, Vec3(120, -2, 0), 1e-12).distance <= 1e-9);
    CHECK(fem::geom::closestPoint(*curve, Vec3(120, 2, 0), 1e-12).distance > 1.0);
    // With one cut it says why.
    pickAt(run, ring, {140.0, 2.0, 0.0});
    CHECK(run.said(MessageId::OneCutOnClosed).has_value());
    run.text("");
    CHECK(run.countOf(MessageId::EntitiesTrimmed) == 2);
}

TEST_CASE("EXTEND to a boundary, and its refusals", "[geom][modify_commands]")
{
    Run run;
    const EntityId l = add(run, LineEntity{.start = Vec3(100, 10, 0), .end = Vec3(102, 10, 0)});
    const EntityId v = add(run, LineEntity{.start = Vec3(106, 8, 0), .end = Vec3(106, 12, 0)});
    const EntityId circle =
        add(run, fem::geom::CircleEntity{.center = Vec3(120, 10, 0), .radius = 1.0});
    run.start(CommandName::Extend, false);
    run.session.feedSelection(std::vector{v});
    run.text("");
    CHECK(run.prompt() == PromptId::ExtendObject);
    CHECK(run.session.prompt().options == std::vector{OptionId::Fence, OptionId::Undo});
    pickAt(run, l, {101.8, 10.0, 0.0});
    CHECK(near(lineOf(run, l).end, Vec3(106, 10, 0)));
    CHECK(near(lineOf(run, l).start, Vec3(100, 10, 0)));
    pickAt(run, v, {106.0, 11.5, 0.0});
    CHECK(run.said(MessageId::NoBoundary).has_value());
    pickAt(run, circle, {121.0, 10.0, 0.0});
    CHECK(run.said(MessageId::NotExtendable).has_value());
    CHECK(run.prompt() == PromptId::ExtendObject);
    run.text("");
    CHECK(run.countOf(MessageId::EntitiesExtended) == 1);
    REQUIRE(run.edits.size() == 1);
    CHECK(run.edits.front().derived.empty());
    run.drawing.revert(run.edits.front());
    CHECK(near(lineOf(run, l).end, Vec3(102, 10, 0)));
}

TEST_CASE("TRIM and EXTEND by a fence", "[geom][modify_commands]")
{
    Run run;
    const EntityId h1 = add(run, LineEntity{.start = Vec3(100, 0, 0), .end = Vec3(110, 0, 0)});
    const EntityId h2 = add(run, LineEntity{.start = Vec3(100, 1, 0), .end = Vec3(110, 1, 0)});
    add(run, LineEntity{.start = Vec3(103, -2, 0), .end = Vec3(103, 3, 0)});
    add(run, LineEntity{.start = Vec3(107, -2, 0), .end = Vec3(107, 3, 0)});

    SECTION("TRIM: both lines lose their middle, as one step for Undo")
    {
        run.start(CommandName::Trim, false);
        run.text("");
        run.text("f");
        CHECK(run.prompt() == PromptId::FenceFirst);
        CHECK(run.session.inputKind() == InputKind::Ray);
        run.session.feedRay(downOn({105.0, -1.0, 0.0}));
        run.drain();
        CHECK(run.prompt() == PromptId::FenceSecond);
        run.session.feedRay(downOn({105.0, 2.0, 0.0}));
        run.drain();
        CHECK(run.prompt() == PromptId::TrimObject);
        CHECK(near(lineOf(run, h1).end, Vec3(103, 0, 0)));
        CHECK(near(lineOf(run, h2).end, Vec3(103, 1, 0)));
        CHECK(run.drawing.entities().size() == 9);
        run.text("u");
        CHECK(near(lineOf(run, h1).end, Vec3(110, 0, 0)));
        CHECK(near(lineOf(run, h2).end, Vec3(110, 1, 0)));
        CHECK(run.drawing.entities().size() == 7);
        run.text("");
        CHECK_FALSE(run.said(MessageId::EntitiesTrimmed).has_value());
    }
    SECTION("EXTEND: both lines from their ends")
    {
        const EntityId a = add(run, LineEntity{.start = Vec3(100, 5, 0), .end = Vec3(101, 5, 0)});
        const EntityId b = add(run, LineEntity{.start = Vec3(100, 6, 0), .end = Vec3(101, 6, 0)});
        add(run, LineEntity{.start = Vec3(104, 4, 0), .end = Vec3(104, 7, 0)});
        run.start(CommandName::Extend, false);
        run.text("");
        run.text("F");
        run.session.feedRay(downOn({100.9, 4.0, 0.0}));
        run.session.feedRay(downOn({100.9, 7.0, 0.0}));
        run.drain();
        CHECK(near(lineOf(run, a).end, Vec3(104, 5, 0)));
        CHECK(near(lineOf(run, b).end, Vec3(104, 6, 0)));
        run.text("");
        CHECK(run.countOf(MessageId::EntitiesExtended) == 2);
    }
}

// Feature 017, T21 (design §4.3, §5.5; REQ-017-19 to 22): FILLET and CHAMFER
// through the session: the options and the values remembered, the two
// picks, the bridge on the layer of the first as a Bridge of both, the
// corner inside a polyline and Polyline, the refusals.

namespace {

bool close(const Vec3& a, const Vec3& b)
{
    return (a - b).norm() <= 1e-9;
}

// An L of two lines on "walls": (0,0)-(10,0) and (10,0)-(10,10), or with a
// gap at the corner.
std::pair<EntityId, EntityId> addL(Run& run, bool gap = false)
{
    const EntityId h =
        add(run, LineEntity{.start = Vec3(0, 0, 0), .end = Vec3(gap ? 8 : 10, 0, 0)});
    const EntityId v =
        add(run, LineEntity{.start = Vec3(10, gap ? 2 : 0, 0), .end = Vec3(10, 10, 0)});
    return {h, v};
}

const Entity& bridgeOf(const Run& run)
{
    REQUIRE(run.edits.size() == 1);
    const DrawingEdit& edit = run.edits.front();
    REQUIRE(edit.derived.size() == 1);
    CHECK(edit.derived[0].kind == fem::geom::Derivation::Kind::Bridge);
    const Entity* bridge = run.drawing.find(edit.derived[0].entity);
    REQUIRE(bridge != nullptr);
    return *bridge;
}

PolylineEntity polylineOf(const Run& run, EntityId id)
{
    const Entity* entity = run.drawing.find(id);
    REQUIRE(entity != nullptr);
    return shapeOf<PolylineEntity>(*entity);
}

int arcPieces(const PolylineEntity& p)
{
    return static_cast<int>(std::ranges::count_if(p.bulges, [](double b) { return b != 0.0; }));
}

} // namespace

TEST_CASE("FILLET two lines with a radius, the arc a Bridge", "[geom][modify_commands]")
{
    Run run;
    const auto [h, v] = addL(run);
    run.start(CommandName::Fillet, false);
    CHECK(run.prompt() == PromptId::FirstObject);
    CHECK(run.session.prompt().options == std::vector{OptionId::Radius, OptionId::Polyline});
    CHECK(run.session.inputKind() == InputKind::Pick);
    run.text("r");
    CHECK(run.prompt() == PromptId::FilletRadius);
    CHECK(run.session.inputKind() == InputKind::Number);
    run.text("-1");
    CHECK(run.said(MessageId::InvalidInput).has_value());
    CHECK(run.prompt() == PromptId::FilletRadius);
    run.text("2");
    CHECK(run.prompt() == PromptId::FirstObject);
    CHECK(run.session.editDefaults().filletRadius == 2.0);

    pickAt(run, h, {5.0, 0.0, 0.0});
    CHECK(run.prompt() == PromptId::SecondObject);
    pickAt(run, v, {10.0, 5.0, 0.0});
    CHECK_FALSE(run.session.isActive());
    CHECK(close(lineOf(run, h).end, Vec3(8, 0, 0)));
    CHECK(close(lineOf(run, h).start, Vec3(0, 0, 0)));
    CHECK(close(lineOf(run, v).start, Vec3(10, 2, 0)));
    const Entity& bridge = bridgeOf(run);
    const auto& arc = shapeOf<ArcEntity>(bridge);
    CHECK(close(arc.center, Vec3(8, 2, 0)));
    CHECK(std::abs(arc.radius - 2.0) <= 1e-12);
    // On the layer of the first, with its color, from both.
    CHECK(bridge.layer == run.walls);
    CHECK(bridge.color == kRed);
    CHECK(run.edits.front().derived[0].from == std::vector{h, v});

    SECTION("the radius is remembered, and one undo step takes it all back")
    {
        run.drawing.revert(run.edits.front());
        CHECK(close(lineOf(run, h).end, Vec3(10, 0, 0)));
        CHECK(run.drawing.find(bridge.id) == nullptr);
        run.start(CommandName::Fillet, false);
        run.text("r");
        run.text("");
        CHECK(run.session.editDefaults().filletRadius == 2.0);
        pickAt(run, v, {10.0, 5.0, 0.0});
        pickAt(run, h, {5.0, 0.0, 0.0});
        CHECK(close(lineOf(run, h).end, Vec3(8, 0, 0)));
        CHECK(run.edits.size() == 2);
    }
}

TEST_CASE("FILLET with radius 0 extends to the corner", "[geom][modify_commands]")
{
    Run run;
    const auto [h, v] = addL(run, true);
    run.start(CommandName::Fillet, false);
    pickAt(run, h, {5.0, 0.0, 0.0});
    pickAt(run, v, {10.0, 5.0, 0.0});
    CHECK_FALSE(run.session.isActive());
    CHECK(close(lineOf(run, h).end, Vec3(10, 0, 0)));
    CHECK(close(lineOf(run, v).start, Vec3(10, 0, 0)));
    REQUIRE(run.edits.size() == 1);
    CHECK(run.edits.front().derived.empty());
    CHECK(run.edits.front().added.size() == 2);
}

TEST_CASE("FILLET inside a polyline and with Polyline", "[geom][modify_commands]")
{
    Run run;
    run.session.start(CommandName::Fillet);
    run.text("r");
    run.text("1");
    run.text("");
    run.drain();

    SECTION("two pieces of one polyline: the arc goes in it")
    {
        const EntityId p =
            add(run, PolylineEntity{.vertices = {Vec3(0, 0, 0), Vec3(10, 0, 0), Vec3(10, 10, 0)}});
        const std::size_t before = run.drawing.entities().size();
        run.start(CommandName::Fillet, false);
        pickAt(run, p, {5.0, 0.0, 0.0});
        pickAt(run, p, {10.0, 5.0, 0.0});
        CHECK_FALSE(run.session.isActive());
        const PolylineEntity done = polylineOf(run, p);
        REQUIRE(done.vertices.size() == 4);
        CHECK(close(done.vertices[1], Vec3(9, 0, 0)));
        CHECK(close(done.vertices[2], Vec3(10, 1, 0)));
        CHECK(arcPieces(done) == 1);
        CHECK(run.drawing.entities().size() == before);
        REQUIRE(run.edits.size() == 1);
        CHECK(run.edits.front().derived.empty());
    }
    SECTION("Polyline: every corner, and the ones too short counted")
    {
        const EntityId rect = add(run, PolylineEntity{.vertices = {Vec3(0, 0, 0), Vec3(6, 0, 0),
                                                                   Vec3(6, 4, 0), Vec3(0, 4, 0)},
                                                      .closed = true});
        run.start(CommandName::Fillet, false);
        run.text("p");
        CHECK(run.prompt() == PromptId::PolylineObject);
        // A line is no polyline: refused, and asked for the first object.
        const EntityId line = add(run, LineEntity{.start = Vec3(0, 9, 0), .end = Vec3(5, 9, 0)});
        pickAt(run, line, {2.0, 9.0, 0.0});
        CHECK(run.said(MessageId::NotSupported).has_value());
        CHECK(run.prompt() == PromptId::FirstObject);
        run.text("P");
        pickAt(run, rect, {3.0, 0.0, 0.0});
        CHECK_FALSE(run.session.isActive());
        CHECK(run.countOf(MessageId::CornersFilleted) == 4);
        CHECK_FALSE(run.said(MessageId::CornersTooShort).has_value());
        const PolylineEntity done = polylineOf(run, rect);
        CHECK(done.vertices.size() == 8);
        CHECK(arcPieces(done) == 4);

        // A radius that fits no corner: none made, the four counted.
        const EntityId other = add(run, PolylineEntity{.vertices = {Vec3(20, 0, 0), Vec3(26, 0, 0),
                                                                    Vec3(26, 4, 0), Vec3(20, 4, 0)},
                                                       .closed = true});
        run.messages.clear();
        run.start(CommandName::Fillet, false);
        run.text("r");
        run.text("3.5");
        run.text("p");
        pickAt(run, other, {23.0, 0.0, 0.0});
        CHECK(run.countOf(MessageId::CornersFilleted) == 0);
        CHECK(run.countOf(MessageId::CornersTooShort) == 4);
        CHECK(polylineOf(run, other).vertices.size() == 4);
        CHECK(run.edits.size() == 1);
    }
}

TEST_CASE("FILLET refusals keep asking", "[geom][modify_commands]")
{
    Run run;
    const auto made = fem::geom::addLayer(run.drawing, "frozen", Color{});
    REQUIRE(made.has_value());
    run.drawing.apply(made.value_or(DrawingEdit{}));
    Layer frozen = run.drawing.layers().back();
    const auto [h, v] = addL(run);
    const EntityId parallel = add(run, LineEntity{.start = Vec3(0, 3, 0), .end = Vec3(10, 3, 0)});
    const EntityId circle =
        add(run, fem::geom::CircleEntity{.center = Vec3(30, 0, 0), .radius = 2.0});
    const EntityId locked =
        addOn(run, frozen.id, LineEntity{.start = Vec3(20, 0, 0), .end = Vec3(20, 5, 0)});
    frozen.locked = true;
    const auto lock = fem::geom::changeLayer(run.drawing, frozen);
    REQUIRE(lock.has_value());
    run.drawing.apply(lock.value_or(DrawingEdit{}));

    run.start(CommandName::Fillet, false);
    run.text("r");
    run.text("2");
    pickAt(run, h, {5.0, 0.0, 0.0});
    pickAt(run, parallel, {5.0, 3.0, 0.0});
    CHECK(run.said(MessageId::Parallel).has_value());
    CHECK(run.prompt() == PromptId::FirstObject);
    pickAt(run, h, {5.0, 0.0, 0.0});
    pickAt(run, h, {7.0, 0.0, 0.0});
    CHECK(run.said(MessageId::NotAdjacent).has_value());
    pickAt(run, h, {5.0, 0.0, 0.0});
    pickAt(run, circle, {32.0, 0.0, 0.0});
    CHECK(run.said(MessageId::NotSupported).has_value());
    pickAt(run, locked, {20.0, 2.0, 0.0});
    CHECK(run.countOf(MessageId::LockedSkipped) == 1);
    CHECK(run.prompt() == PromptId::FirstObject);
    run.text("r");
    run.text("20");
    pickAt(run, h, {5.0, 0.0, 0.0});
    pickAt(run, v, {10.0, 5.0, 0.0});
    CHECK(run.said(MessageId::TooLarge).has_value());
    CHECK(run.prompt() == PromptId::FirstObject);
    run.text("");
    CHECK_FALSE(run.session.isActive());
    CHECK(run.edits.empty());
    CHECK(close(lineOf(run, h).end, Vec3(10, 0, 0)));
}

TEST_CASE("CHAMFER by two distances and by an angle", "[geom][modify_commands]")
{
    Run run;
    const auto [h, v] = addL(run);
    run.start(CommandName::Chamfer, false);
    CHECK(run.prompt() == PromptId::FirstObject);
    CHECK(run.session.prompt().options ==
          std::vector{OptionId::Distance, OptionId::Angle, OptionId::Polyline});

    SECTION("Distance, the second the first by Enter")
    {
        run.text("d");
        CHECK(run.prompt() == PromptId::ChamferFirst);
        run.text("1");
        CHECK(run.prompt() == PromptId::ChamferSecond);
        run.text("");
        CHECK(run.prompt() == PromptId::FirstObject);
        CHECK(run.session.editDefaults().chamferSecond == 1.0);
        run.text("d");
        run.text("");
        run.text("2");
        CHECK(run.session.editDefaults().chamferFirst == 1.0);
        CHECK(run.session.editDefaults().chamferSecond == 2.0);
        pickAt(run, h, {5.0, 0.0, 0.0});
        pickAt(run, v, {10.0, 5.0, 0.0});
        CHECK_FALSE(run.session.isActive());
        CHECK(close(lineOf(run, h).end, Vec3(9, 0, 0)));
        CHECK(close(lineOf(run, v).start, Vec3(10, 2, 0)));
        const LineEntity bridge = shapeOf<LineEntity>(bridgeOf(run));
        CHECK(close(bridge.start, Vec3(9, 0, 0)));
        CHECK(close(bridge.end, Vec3(10, 2, 0)));
    }
    SECTION("Angle: a length on the first and the angle from it")
    {
        run.text("a");
        CHECK(run.prompt() == PromptId::ChamferLength);
        run.text("2");
        CHECK(run.prompt() == PromptId::ChamferAngle);
        CHECK(run.session.inputKind() == InputKind::Angle);
        run.text("45");
        CHECK(run.session.editDefaults().chamferByAngle);
        pickAt(run, h, {5.0, 0.0, 0.0});
        pickAt(run, v, {10.0, 5.0, 0.0});
        CHECK(close(lineOf(run, h).end, Vec3(8, 0, 0)));
        CHECK(close(lineOf(run, v).start, Vec3(10, 2, 0)));
    }
    SECTION("an arc has no chamfer")
    {
        const EntityId arc = run.ids[2];
        pickAt(run, h, {5.0, 0.0, 0.0});
        // The arc of Run (center (1,1), radius 1) is on "walls" too.
        pickAt(run, arc, {1.0 + std::sqrt(0.5), 1.0 + std::sqrt(0.5), 0.0});
        CHECK(run.said(MessageId::NotSupported).has_value());
        CHECK(run.prompt() == PromptId::FirstObject);
    }
}

TEST_CASE("CHAMFER with Polyline", "[geom][modify_commands]")
{
    Run run;
    const EntityId rect =
        add(run,
            PolylineEntity{.vertices = {Vec3(0, 0, 0), Vec3(6, 0, 0), Vec3(6, 4, 0), Vec3(0, 4, 0)},
                           .closed = true});
    run.start(CommandName::Chamfer, false);
    run.text("d");
    run.text("1");
    run.text("");
    run.text("p");
    pickAt(run, rect, {3.0, 0.0, 0.0});
    CHECK(run.countOf(MessageId::CornersChamfered) == 4);
    const PolylineEntity done = polylineOf(run, rect);
    CHECK(done.vertices.size() == 8);
    CHECK(arcPieces(done) == 0);
}

// Feature 017, T22 (design §4.3, §5.6; REQ-017-02, 03, 24, 25): ARRAYRECT and
// ARRAYPOLAR through the session: the values typed and kept by Enter, the
// cell by two points, the preview limited to 2 000 ghosts, TooManyCopies,
// the copies on the layer of their original and without lineage.

namespace {

bool hasPointAt(const Run& run, const Vec3& p)
{
    return std::ranges::any_of(run.drawing.entities(), [&](const Entity& e) {
        const auto* point = std::get_if<PointEntity>(&e.shape);
        return point != nullptr && close(point->position, p);
    });
}

bool hasLineFrom(const Run& run, const Vec3& p)
{
    return std::ranges::any_of(run.drawing.entities(), [&](const Entity& e) {
        const auto* line = std::get_if<LineEntity>(&e.shape);
        return line != nullptr && close(line->start, p);
    });
}

} // namespace

TEST_CASE("ARRAYRECT by typed counts and spacings", "[geom][modify_commands]")
{
    Run run;
    run.start(CommandName::ArrayRect);
    CHECK(run.prompt() == PromptId::Columns);
    CHECK(run.session.inputKind() == InputKind::Number);
    // The preview with the values of the session: 4 x 3 x 1, less the
    // original, for each of the 3 entities.
    CHECK(run.session.preview(std::nullopt).ghosts.size() == 33);
    run.text("0");
    run.text("2.5");
    CHECK(run.said(MessageId::InvalidInput).has_value());
    CHECK(run.prompt() == PromptId::Columns);
    run.text("3");
    CHECK(run.prompt() == PromptId::ColumnSpacing);
    run.text("2");
    CHECK(run.prompt() == PromptId::Rows);
    run.text("2");
    CHECK(run.prompt() == PromptId::RowSpacing);
    run.text("0");
    CHECK(run.said(MessageId::ZeroLength).has_value());
    run.text("-1");
    CHECK(run.prompt() == PromptId::Levels);
    run.text("2");
    CHECK(run.prompt() == PromptId::LevelSpacing);
    run.text("0.5");
    CHECK_FALSE(run.session.isActive());
    CHECK(run.countOf(MessageId::ArrayCreated) == 33);
    CHECK(run.drawing.entities().size() == 36);
    CHECK(hasPointAt(run, {6.0, 0.0, 0.5}));
    CHECK(hasLineFrom(run, {5.0, -1.0, 0.0}));
    REQUIRE(run.edits.size() == 1);
    CHECK(run.edits.front().derived.empty());
    CHECK(run.edits.front().removed.empty());
    for (const Entity& copy : run.edits.front().added) {
        CHECK(copy.layer == run.walls);
        CHECK(copy.color == kRed);
    }
    const fem::geom::EditDefaults& d = run.session.editDefaults();
    CHECK(d.arrayColumns == 3);
    CHECK(d.arrayRows == 2);
    CHECK(d.arrayLevels == 2);
    CHECK(d.arrayRowSpacing == -1.0);
    CHECK(d.arrayLevelSpacing == 0.5);

    SECTION("Enter keeps the values; one level asks no level spacing")
    {
        run.start(CommandName::ArrayRect);
        run.text("");
        run.text("");
        run.text("");
        run.text("");
        CHECK(run.prompt() == PromptId::Levels);
        run.text("1");
        CHECK_FALSE(run.session.isActive());
        CHECK(run.edits.size() == 2);
        CHECK(run.edits.back().added.size() == 15);
    }
}

TEST_CASE("ARRAYRECT by a cell, the preview limit and TooManyCopies", "[geom][modify_commands]")
{
    Run run;
    run.start(CommandName::ArrayRect);
    run.text("2");
    CHECK(run.session.wantsPoint());
    run.point({0.0, 0.0, 0.0});
    CHECK(run.prompt() == PromptId::OtherCorner);
    CHECK(run.session.referencePoint() == Vec3::Zero());
    run.point({3.0, 0.0, 0.0});
    CHECK(run.said(MessageId::ZeroLength).has_value());

    SECTION("the cell gives both spacings, and no row spacing is asked")
    {
        run.point({3.0, 4.0, 0.0});
        CHECK(run.prompt() == PromptId::Rows);
        run.text("2");
        CHECK(run.prompt() == PromptId::Levels);
        run.text("");
        CHECK(run.countOf(MessageId::ArrayCreated) == 9);
        CHECK(hasPointAt(run, {5.0, 5.0, 0.0}));
    }
    SECTION("at most 2 000 ghosts, and more than 1 000 000 copies refused")
    {
        run.point({1.0, 1.0, 0.0});
        run.text("1000");
        CHECK(run.prompt() == PromptId::Levels);
        CHECK(run.session.preview(std::nullopt).ghosts.size() == 2000);
        // 2 x 1000 x 200 places of 3 entities: too many.
        run.text("200");
        CHECK(run.said(MessageId::TooManyCopies).has_value());
        CHECK(run.prompt() == PromptId::Levels);
        CHECK(run.drawing.entities().size() == 3);
    }
}

TEST_CASE("ARRAYPOLAR with and without Rotate", "[geom][modify_commands]")
{
    Run run;
    run.start(CommandName::ArrayPolar);
    CHECK(run.prompt() == PromptId::ArrayCenter);
    run.point({0.0, 0.0, 0.0});
    CHECK(run.prompt() == PromptId::Items);
    run.text("1");
    CHECK(run.said(MessageId::InvalidInput).has_value());
    run.text("4");
    CHECK(run.prompt() == PromptId::FillAngle);
    CHECK(run.session.inputKind() == InputKind::Angle);
    run.text("0");
    CHECK(run.said(MessageId::BadAngle).has_value());
    run.text("400");
    CHECK(run.prompt() == PromptId::FillAngle);
    run.text("-90");
    CHECK(run.prompt() == PromptId::RotateItems);
    CHECK(run.session.prompt().options == std::vector{OptionId::Yes, OptionId::No});
    CHECK(run.session.preview(std::nullopt).ghosts.size() == 9);

    SECTION("Rotate: the line start (1,0,0) turns by -90 to (0,-1,0)")
    {
        run.text("y");
        CHECK(run.countOf(MessageId::ArrayCreated) == 9);
        CHECK(hasLineFrom(run, {0.0, -1.0, 0.0}));
        CHECK(run.session.editDefaults().polarItems == 4);
        CHECK(std::abs(run.session.editDefaults().polarFillAngleDeg + 90.0) <= 1e-12);
    }
    SECTION("No: the copies move as the center of the box (2,1,1) turns")
    {
        run.text("N");
        // (2,1,1) goes to (1,-2,1): the line start moves by (-1,-3,0).
        CHECK(hasLineFrom(run, {0.0, -3.0, 0.0}));
        CHECK_FALSE(run.session.editDefaults().polarRotateItems);
    }
    SECTION("the defaults: 6 items over a whole turn, rotated; a point as the angle")
    {
        Run other;
        other.start(CommandName::ArrayPolar);
        other.point({0.0, 0.0, 0.0});
        other.text("");
        CHECK(other.session.wantsPoint());
        other.point({0.0, 5.0, 0.0});
        CHECK(std::abs(other.session.editDefaults().polarFillAngleDeg - 360.0) <= 1e-12);
        other.text("");
        CHECK(other.countOf(MessageId::ArrayCreated) == 15);
        CHECK(std::abs(other.session.editDefaults().polarFillAngleDeg - 90.0) <= 1e-9);
        // 90 degrees over 6 items, 18 apart: the last at 90.
        CHECK(hasLineFrom(other, {0.0, 1.0, 0.0}));
    }
}

// Feature 017, T23 (design §4.3, §5.6; REQ-017-26 to 30): EXPLODE and JOIN
// through the session: the pieces of a polyline with its layer and color,
// the first with its id and the others Piece; the JOIN with the id of the
// first chosen and Joined; the counts of those left as they were.

namespace {

// Selects `ids` at the prompt of a running command and presses Enter.
void selectAndEnter(Run& run, const std::vector<EntityId>& ids)
{
    run.session.feedSelection(ids);
    run.text("");
}

} // namespace

TEST_CASE("EXPLODE a polyline into lines and arcs", "[geom][modify_commands]")
{
    Run run;
    const EntityId p =
        add(run, PolylineEntity{.vertices = {Vec3(0, 0, 0), Vec3(4, 0, 0), Vec3(4, 4, 0)},
                                .bulges = {0.0, 0.5}});
    const EntityId line = run.ids[0];
    run.start(CommandName::Explode, false);
    CHECK(run.prompt() == PromptId::SelectObjects);
    selectAndEnter(run, {p, line});
    CHECK_FALSE(run.session.isActive());
    CHECK(run.countOf(MessageId::Exploded) == 1);
    CHECK(run.countOf(MessageId::NotExploded) == 1);
    const LineEntity first = lineOf(run, p);
    CHECK(close(first.start, Vec3(0, 0, 0)));
    CHECK(close(first.end, Vec3(4, 0, 0)));
    REQUIRE(run.edits.size() == 1);
    const DrawingEdit& edit = run.edits.front();
    REQUIRE(edit.derived.size() == 1);
    CHECK(edit.derived[0].kind == fem::geom::Derivation::Kind::Piece);
    CHECK(edit.derived[0].from == std::vector{p});
    const Entity* arc = run.drawing.find(edit.derived[0].entity);
    REQUIRE(arc != nullptr);
    CHECK(std::holds_alternative<ArcEntity>(arc->shape));
    CHECK(arc->layer == run.walls);
    CHECK(arc->color == kRed);
    // The line stays as it was.
    CHECK(close(lineOf(run, line).start, Vec3(1, 0, 0)));
    run.drawing.revert(edit);
    CHECK(polylineOf(run, p).vertices.size() == 3);
    CHECK(run.drawing.find(arc->id) == nullptr);
}

TEST_CASE("EXPLODE at once on a selection, and with no polyline", "[geom][modify_commands]")
{
    Run run;
    SECTION("a rectangle chosen before gives four lines")
    {
        const EntityId rect = add(run, PolylineEntity{.vertices = {Vec3(0, 0, 0), Vec3(6, 0, 0),
                                                                   Vec3(6, 4, 0), Vec3(0, 4, 0)},
                                                      .closed = true});
        run.session.start(CommandName::Explode, std::vector{rect});
        run.drain();
        CHECK_FALSE(run.session.isActive());
        CHECK(run.countOf(MessageId::Exploded) == 1);
        REQUIRE(run.edits.size() == 1);
        CHECK(run.edits.front().added.size() == 4);
        CHECK(run.edits.front().derived.size() == 3);
        CHECK(close(lineOf(run, rect).end, Vec3(6, 0, 0)));
    }
    SECTION("no polyline: nothing changes, and the count says so")
    {
        run.start(CommandName::Explode);
        CHECK_FALSE(run.session.isActive());
        CHECK(run.countOf(MessageId::Exploded) == 0);
        CHECK(run.countOf(MessageId::NotExploded) == 3);
        CHECK(run.edits.empty());
    }
}

TEST_CASE("JOIN keeps the id of the first chosen", "[geom][modify_commands]")
{
    Run run;
    const EntityId a = add(run, LineEntity{.start = Vec3(10, 0, 0), .end = Vec3(12, 0, 0)});
    const EntityId b = add(run, LineEntity{.start = Vec3(12, 0, 0), .end = Vec3(15, 0, 0)});
    const EntityId circle =
        add(run, fem::geom::CircleEntity{.center = Vec3(30, 0, 0), .radius = 1.0});
    run.start(CommandName::Join, false);
    CHECK(run.prompt() == PromptId::SelectObjects);

    SECTION("collinear lines make one line; the circle is left out")
    {
        selectAndEnter(run, {b, a, circle});
        CHECK_FALSE(run.session.isActive());
        CHECK(run.countOf(MessageId::Joined) == 2);
        CHECK(run.countOf(MessageId::JoinLeftOut) == 1);
        CHECK(run.drawing.find(a) == nullptr);
        const LineEntity line = lineOf(run, b);
        CHECK(std::abs((line.end - line.start).norm() - 5.0) <= 1e-12);
        REQUIRE(run.edits.size() == 1);
        const DrawingEdit& edit = run.edits.front();
        REQUIRE(edit.derived.size() == 1);
        CHECK(edit.derived[0].kind == fem::geom::Derivation::Kind::Joined);
        CHECK(edit.derived[0].entity == b);
        CHECK(edit.derived[0].from == std::vector{a});
        CHECK(run.drawing.find(circle) != nullptr);
        run.drawing.revert(edit);
        CHECK(close(lineOf(run, a).end, Vec3(12, 0, 0)));
        CHECK(close(lineOf(run, b).start, Vec3(12, 0, 0)));
    }
    SECTION("a line and an arc make a polyline")
    {
        const EntityId arc = add(run, ArcEntity{.center = Vec3(15, 1, 0),
                                                .radius = 1.0,
                                                .startAngle = -kPi / 2.0,
                                                .endAngle = 0.0});
        selectAndEnter(run, {b, arc});
        CHECK(run.countOf(MessageId::Joined) == 2);
        CHECK_FALSE(run.said(MessageId::JoinLeftOut).has_value());
        const PolylineEntity p = polylineOf(run, b);
        CHECK(p.vertices.size() == 3);
        CHECK_FALSE(p.closed);
        CHECK(arcPieces(p) == 1);
        CHECK(run.drawing.find(arc) == nullptr);
    }
    SECTION("nothing joins: nothing changes")
    {
        selectAndEnter(run, {a, circle});
        CHECK(run.countOf(MessageId::Joined) == 0);
        CHECK(run.countOf(MessageId::JoinLeftOut) == 2);
        CHECK(run.edits.empty());
    }
    SECTION("a locked one is left out before the join")
    {
        const auto made = fem::geom::addLayer(run.drawing, "frozen", Color{});
        REQUIRE(made.has_value());
        run.drawing.apply(made.value_or(DrawingEdit{}));
        Layer frozen = run.drawing.layers().back();
        const EntityId c =
            addOn(run, frozen.id, LineEntity{.start = Vec3(15, 0, 0), .end = Vec3(16, 0, 0)});
        frozen.locked = true;
        const auto lock = fem::geom::changeLayer(run.drawing, frozen);
        REQUIRE(lock.has_value());
        run.drawing.apply(lock.value_or(DrawingEdit{}));
        selectAndEnter(run, {a, b, c});
        CHECK(run.countOf(MessageId::LockedSkipped) == 1);
        CHECK(run.countOf(MessageId::Joined) == 2);
        CHECK(close(lineOf(run, a).end, Vec3(15, 0, 0)));
        CHECK(run.drawing.find(c) != nullptr);
    }
}
