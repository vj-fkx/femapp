// Feature 018, T01 (design §4.1, ADR 0016; REQ-018-06, 18): the dimension
// is an entity of the drawing, drawn and picked by its derived lines, and
// left out by what only wants curves: the snaps, the edges of TRIM and
// EXTEND, and the bounds that set the tolerance.

#include <fem/geom/curve.hpp>
#include <fem/geom/drawing.hpp>
#include <fem/geom/modify.hpp>
#include <fem/geom/point_resolver.hpp>

#include <catch2/catch_test_macros.hpp>

#include <optional>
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
    CHECK(fem::geom::gripsOf(*dimension).empty());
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
