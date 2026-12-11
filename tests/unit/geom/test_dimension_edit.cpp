// Feature 018, T01 (design §4.1, ADR 0016; REQ-018-06, 18): the dimension
// is an entity of the drawing, drawn and picked by its derived lines, and
// left out by what only wants curves: the snaps, the edges of TRIM and
// EXTEND, and the bounds that set the tolerance.

#include <fem/geom/commands.hpp>
#include <fem/geom/curve.hpp>
#include <fem/geom/drawing.hpp>
#include <fem/geom/modify.hpp>
#include <fem/geom/point_resolver.hpp>

#include <catch2/catch_test_macros.hpp>

#include <optional>
#include <string_view>
#include <utility>
#include <variant>
#include <vector>

using fem::geom::DimensionEntity;
using fem::geom::Drawing;
using fem::geom::DrawingEdit;
using fem::geom::Entity;
using fem::geom::EntityId;
using fem::geom::LineEntity;
using fem::geom::Vec3;

namespace {

EntityId addLine(Drawing& drawing, const Vec3& a, const Vec3& b)
{
    const EntityId id = drawing.nextId();
    DrawingEdit edit;
    edit.added.push_back({.id = id, .shape = LineEntity{.start = a, .end = b}});
    drawing.apply(edit);
    return id;
}

// A dimension of the line from (0, 0) to (4, 0), its line at y = 2 and its
// graphics put by hand: a long line across the drawing, so that a snap, a
// cut or a mesh node would show if it were taken as geometry.
EntityId addDimension(Drawing& drawing)
{
    DimensionEntity dimension{.origins = {Vec3(0, 0, 0), Vec3(4, 0, 0)},
                              .line = Vec3(2, 2, 0),
                              .anchors = {std::nullopt, std::nullopt}};
    dimension.graphics.lines = {{Vec3(-1, 2, 0), Vec3(5, 2, 0)}, {Vec3(2, -3, 0), Vec3(2, 3, 0)}};
    const EntityId id = drawing.nextId();
    DrawingEdit edit;
    edit.added.push_back({.id = id, .shape = dimension});
    drawing.apply(edit);
    return id;
}

fem::geom::ScreenView topView(double x, double y)
{
    fem::geom::ScreenView view;
    view.viewProjection << 0.1, 0, 0, 0, //
        0, 0.1, 0, 0,                    //
        0, 0, -0.01, 0,                  //
        0, 0, 0, 1;
    view.width = 800.0;
    view.height = 800.0;
    view.orthographic = true;
    view.rayOrigin = Vec3(x, y, 100.0);
    view.rayDirection = -Vec3::UnitZ();
    view.cursor = {(x / 10.0 + 1.0) * 400.0, (1.0 - y / 10.0) * 400.0};
    return view;
}

} // namespace

TEST_CASE("a dimension is drawn by its derived lines, and has no curve", "[geom][dimension]")
{
    Drawing drawing;
    const EntityId id = addDimension(drawing);
    const Entity* dimension = drawing.find(id);
    REQUIRE(dimension != nullptr);
    CHECK(fem::geom::isDimension(*dimension));
    CHECK(fem::geom::curveOf(*dimension) == nullptr);
    // Its origins, its line and its text (T11).
    CHECK(fem::geom::gripsOf(*dimension).size() == 4);
    const auto segments = fem::geom::segmentsOf(*dimension);
    REQUIRE(segments.size() == 2);
    CHECK(segments[0].a == Vec3(-1, 2, 0));
    CHECK(segments[1].b == Vec3(2, 3, 0));
    CHECK(segments[0].entity == id);
    CHECK(fem::geom::segmentsOf(*dimension, 1e-3).size() == 2);
    // A dimension alone gives no bounds: the tolerance is that of the
    // geometry.
    CHECK_FALSE(drawing.bounds().has_value());
}

TEST_CASE("a dimension moves with all its points", "[geom][dimension]")
{
    Drawing drawing;
    const EntityId id = addDimension(drawing);
    const Entity moved = fem::geom::translated(*drawing.find(id), Vec3(1, 1, 1), id);
    const auto& d = std::get<DimensionEntity>(moved.shape);
    CHECK(d.origins[1] == Vec3(5, 1, 1));
    CHECK(d.line == Vec3(3, 3, 1));
    CHECK(d.graphics.lines[0].first == Vec3(0, 3, 1));
    // A turn about z moves the plane with it.
    const Entity turned = fem::geom::transformed(
        *drawing.find(id), fem::geom::Similarity::rotationZ(Vec3::Zero(), std::acos(-1.0) / 2.0),
        id);
    const auto& t = std::get<DimensionEntity>(turned.shape);
    CHECK((t.origins[1] - Vec3(0, 4, 0)).norm() < 1e-12);
    CHECK((t.xAxis - Vec3::UnitY()).norm() < 1e-12);
    CHECK((t.normal - Vec3::UnitZ()).norm() < 1e-12);
}

TEST_CASE("the snaps and the edges leave the dimensions out", "[geom][dimension]")
{
    Drawing drawing;
    const EntityId line = addLine(drawing, Vec3(0, 0, 0), Vec3(4, 0, 0));
    addDimension(drawing);
    // The ends of the dimension's line, and its crossing with the line, are
    // no snaps: the cursor there finds none.
    const fem::geom::PointResolver resolver;
    const fem::geom::DraftingSettings settings;
    for (const Vec3& p : {Vec3(-1, 2, 0), Vec3(5, 2, 0), Vec3(2, 3, 0)}) {
        const auto point = resolver.resolve(drawing, topView(p.x(), p.y()), settings, std::nullopt);
        REQUIRE(point.has_value());
        CHECK_FALSE(point.value_or(fem::geom::ResolvedPoint{}).snap.has_value());
    }
    // The vertical line of the dimension crosses the line at x = 2, and is
    // no edge for TRIM.
    const fem::geom::EdgeSet edges(drawing.entities());
    CHECK(edges.size() == 1);
    const auto curve = fem::geom::curveOf(*drawing.find(line));
    REQUIRE(curve != nullptr);
    CHECK(edges.cutsOf(line, *curve, 1e-9).empty());
    // The bounds are those of the line.
    const auto box = drawing.bounds();
    REQUIRE(box.has_value());
    CHECK(box.value_or(fem::geom::Box{}).max == Vec3(4, 0, 0));
}

// --- T22 (REQ-018-16; design §7): the dimensions in the edit commands ------------

namespace {

struct Session
{
    Drawing drawing;
    fem::geom::CommandSession session{drawing};
    std::vector<fem::geom::Message> messages;
    std::size_t edits = 0;

    void drain()
    {
        for (auto& m : session.takeMessages()) {
            messages.push_back(std::move(m));
        }
        edits += session.takeFinishedEdits().size();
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
    void pick(EntityId id, const Vec3& p)
    {
        session.feedPick(id, {.origin = p + Vec3(0, 0, 10), .direction = -Vec3::UnitZ()});
        drain();
    }
    [[nodiscard]] int skipped() const
    {
        int count = 0;
        for (const auto& m : messages) {
            if (m.id == fem::geom::MessageId::DimensionsSkipped) {
                count += m.count;
            }
        }
        return count;
    }
};

} // namespace

TEST_CASE("the copying commands take the dimensions", "[geom][dimension]")
{
    Session s;
    const EntityId dimension = addDimension(s.drawing);
    using fem::geom::CommandName;
    s.session.start(CommandName::Mirror, std::vector{dimension});
    s.point(Vec3(0, 0, 0));
    s.point(Vec3(0, 1, 0));
    s.text("N");
    s.session.start(CommandName::ArrayRect, std::vector{dimension});
    for (const std::string_view v : {"2", "10", "1", "10", "1"}) {
        s.text(v);
    }
    s.session.start(CommandName::Erase, std::vector{dimension});
    s.drain();
    CHECK(s.drawing.find(dimension) == nullptr);
    // One mirrored copy and one copy of the array.
    CHECK(s.drawing.entities().size() == 2);
    CHECK(s.skipped() == 0);
}

TEST_CASE("TRIM, EXTEND, OFFSET, FILLET, JOIN and EXPLODE leave the dimensions out",
          "[geom][dimension]")
{
    Session s;
    using fem::geom::CommandName;
    const EntityId a = addLine(s.drawing, Vec3(0, 0, 0), Vec3(10, 0, 0));
    const EntityId b = addLine(s.drawing, Vec3(5, -5, 0), Vec3(5, 5, 0));
    const EntityId dimension = addDimension(s.drawing);
    const DimensionEntity before = std::get<DimensionEntity>(s.drawing.find(dimension)->shape);

    SECTION("TRIM: never an edge, never trimmed")
    {
        s.session.start(CommandName::Trim);
        s.session.feedSelection(std::vector{b, dimension});
        s.text("");
        CHECK(s.skipped() == 1);
        s.pick(dimension, Vec3(4, 2, 0));
        CHECK(s.skipped() == 2);
        s.pick(a, Vec3(8, 0, 0));
        s.text("");
        // Cut by b only: the dimension line across x = 2 was no edge.
        const auto& line = std::get<LineEntity>(s.drawing.find(a)->shape);
        CHECK((line.end - Vec3(5, 0, 0)).norm() < 1e-9);
    }
    SECTION("EXTEND")
    {
        s.session.start(CommandName::Extend);
        s.text("");
        s.pick(dimension, Vec3(4, 2, 0));
        CHECK(s.skipped() == 1);
        s.text("");
    }
    SECTION("OFFSET")
    {
        s.session.start(CommandName::Offset);
        s.text("1");
        s.pick(dimension, Vec3(4, 2, 0));
        CHECK(s.skipped() == 1);
        s.text("");
    }
    SECTION("FILLET")
    {
        s.session.start(CommandName::Fillet);
        s.pick(dimension, Vec3(4, 2, 0));
        CHECK(s.skipped() == 1);
        s.session.cancel();
        s.drain();
    }
    SECTION("JOIN and EXPLODE")
    {
        s.session.start(CommandName::Explode, std::vector{a, dimension});
        s.drain();
        CHECK(s.skipped() == 1);
        s.session.start(CommandName::Join, std::vector{a, dimension});
        s.drain();
        CHECK(s.skipped() == 2);
    }
    CHECK(std::get<DimensionEntity>(s.drawing.find(dimension)->shape) == before);
}
