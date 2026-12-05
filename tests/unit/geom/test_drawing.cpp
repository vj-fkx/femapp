#include <fem/geom/drawing.hpp>

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <variant>
#include <vector>

using fem::geom::ArcEntity;
using fem::geom::CircleEntity;
using fem::geom::Color;
using fem::geom::Drawing;
using fem::geom::DrawingEdit;
using fem::geom::EllipseEntity;
using fem::geom::Entity;
using fem::geom::EntityId;
using fem::geom::LayerId;
using fem::geom::LineEntity;
using fem::geom::PointEntity;
using fem::geom::PolylineEntity;
using fem::geom::SplineEntity;
using fem::geom::Vec3;

namespace {

Entity line(EntityId id, const Vec3& a, const Vec3& b)
{
    return {.id = id, .shape = LineEntity{.start = a, .end = b}};
}

std::uint64_t value(EntityId id)
{
    return static_cast<std::uint64_t>(id);
}

const LineEntity& asLine(const Entity* entity)
{
    REQUIRE(entity != nullptr);
    const auto* shape = std::get_if<LineEntity>(&entity->shape);
    REQUIRE(shape != nullptr);
    return *shape;
}

} // namespace

// REQ-005-01, REQ-005-02
TEST_CASE("drawing inserts, finds and removes entities with stable ids", "[geom][drawing]")
{
    Drawing drawing;
    const EntityId a = drawing.nextId();
    const EntityId b = drawing.nextId();
    CHECK(value(a) == 1);
    CHECK(value(b) == 2);

    const auto before = drawing.revision();
    drawing.apply({.removed = {},
                   .added = {line(a, Vec3(0, 0, 0), Vec3(1, 0, 0)),
                             {.id = b, .shape = PointEntity{.position = Vec3(5, 5, 5)}}}});
    CHECK(drawing.size() == 2);
    CHECK(drawing.revision() > before);
    CHECK(asLine(drawing.find(a)).end == Vec3(1, 0, 0));

    // Removing the first keeps the second reachable.
    drawing.apply({.removed = {*drawing.find(a)}, .added = {}});
    CHECK(drawing.find(a) == nullptr);
    REQUIRE(drawing.find(b) != nullptr);
    CHECK(drawing.find(b)->id == b);

    // Ids are never reused.
    CHECK(value(drawing.nextId()) == 3);
}

// REQ-005-31, REQ-005-32: apply and revert of create, move and erase.
TEST_CASE("edits are reversible and restore the ids", "[geom][drawing]")
{
    Drawing drawing;
    const EntityId id = drawing.nextId();
    const Entity original = line(id, Vec3(0, 0, 0), Vec3(2, 0, 0));

    const DrawingEdit create{.removed = {}, .added = {original}};
    drawing.apply(create);

    const Entity moved = fem::geom::translated(original, Vec3(0, 1, 0), id);
    const DrawingEdit move{.removed = {original}, .added = {moved}};
    drawing.apply(move);
    CHECK(asLine(drawing.find(id)).start == Vec3(0, 1, 0));

    const DrawingEdit erase{.removed = {moved}, .added = {}};
    drawing.apply(erase);
    CHECK(drawing.empty());

    drawing.revert(erase);
    CHECK(asLine(drawing.find(id)).start == Vec3(0, 1, 0));
    drawing.revert(move);
    CHECK(asLine(drawing.find(id)).start == Vec3(0, 0, 0));
    drawing.revert(create);
    CHECK(drawing.empty());

    // Redo brings the same id back, and new ids keep growing.
    drawing.apply(create);
    REQUIRE(drawing.find(id) != nullptr);
    CHECK(value(drawing.nextId()) == 2);
}

// REQ-005-31: a command made of several steps is one edit.
TEST_CASE("edits are folded into one", "[geom][drawing]")
{
    const EntityId a{1};
    const EntityId b{2};
    const Entity a0 = line(a, Vec3(0, 0, 0), Vec3(1, 0, 0));
    const Entity a1 = fem::geom::translated(a0, Vec3(1, 0, 0), a);
    const Entity a2 = fem::geom::translated(a1, Vec3(1, 0, 0), a);
    const Entity b0 = line(b, Vec3(0, 0, 0), Vec3(0, 1, 0));

    // a existed before; moved twice. b created, then erased.
    DrawingEdit total{.removed = {a0}, .added = {a1}};
    total.append({.removed = {a1}, .added = {a2}});
    total.append({.removed = {}, .added = {b0}});
    total.append({.removed = {b0}, .added = {}});

    REQUIRE(total.removed.size() == 1);
    CHECK(asLine(&total.removed[0]).start == Vec3(0, 0, 0));
    REQUIRE(total.added.size() == 1);
    CHECK(asLine(&total.added[0]).start == Vec3(2, 0, 0));
    CHECK_FALSE(total.empty());
    CHECK(DrawingEdit{}.empty());
}

// REQ-005-01
TEST_CASE("segments, vertices and translation of each entity", "[geom][drawing]")
{
    const EntityId id{7};
    const Entity point{.id = id, .shape = PointEntity{.position = Vec3(1, 2, 3)}};
    const Entity open{.id = id,
                      .shape =
                          PolylineEntity{.vertices = {Vec3(0, 0, 0), Vec3(1, 0, 0), Vec3(1, 1, 0)},
                                         .closed = false}};
    Entity closed = open;
    std::get<PolylineEntity>(closed.shape).closed = true;

    CHECK(fem::geom::segmentsOf(point).empty());
    CHECK(fem::geom::segmentsOf(line(id, Vec3::Zero(), Vec3::UnitX())).size() == 1);
    CHECK(fem::geom::segmentsOf(open).size() == 2);
    const auto loop = fem::geom::segmentsOf(closed);
    REQUIRE(loop.size() == 3);
    CHECK(loop[2].a == Vec3(1, 1, 0));
    CHECK(loop[2].b == Vec3(0, 0, 0));
    CHECK(loop[2].entity == id);

    CHECK(fem::geom::verticesOf(point) == std::vector<Vec3>{Vec3(1, 2, 3)});
    const Entity shifted = fem::geom::translated(open, Vec3(0, 0, 2), EntityId{9});
    CHECK(shifted.id == EntityId{9});
    CHECK(fem::geom::verticesOf(shifted)[2] == Vec3(1, 1, 2));
}

// Feature 016, T04 (REQ-016-01 to 04, 23, 29): every shape moves by its
// points, keeps the rest of its data, and the layer and the color go with it.
TEST_CASE("the shapes of 016 are translated with their layer and color", "[geom][drawing]")
{
    const Vec3 by(1.0, -2.0, 3.0);
    const Vec3 tilted = Vec3(0.0, 1.0, 1.0).normalized();
    const auto check = [&](const Entity& original, const auto& expectShape) {
        const Entity moved = fem::geom::translated(original, by, EntityId{42});
        CHECK(moved.id == EntityId{42});
        CHECK(moved.layer == original.layer);
        CHECK(moved.color == original.color);
        expectShape(moved);
    };

    const Entity circle{.id = EntityId{1},
                        .shape =
                            CircleEntity{.center = Vec3(1, 2, 3), .radius = 2.5, .normal = tilted},
                        .layer = LayerId{3},
                        .color = Color{.r = 10, .g = 20, .b = 30}};
    check(circle, [&](const Entity& moved) {
        const auto& c = std::get<CircleEntity>(moved.shape);
        CHECK(c.center == Vec3(1, 2, 3) + by);
        CHECK(c.radius == 2.5);
        CHECK(c.normal == tilted);
    });

    const Entity arc{.id = EntityId{2},
                     .shape = ArcEntity{.center = Vec3(-1, 0, 0),
                                        .radius = 4.0,
                                        .normal = -Vec3::UnitZ(),
                                        .startAngle = 0.25,
                                        .endAngle = 2.5},
                     .layer = LayerId{1}};
    check(arc, [&](const Entity& moved) {
        const auto& a = std::get<ArcEntity>(moved.shape);
        CHECK(a.center == Vec3(-1, 0, 0) + by);
        CHECK(a.radius == 4.0);
        CHECK(a.normal == -Vec3::UnitZ());
        CHECK(a.startAngle == 0.25);
        CHECK(a.endAngle == 2.5);
    });

    const Entity ellipse{.id = EntityId{3},
                         .shape = EllipseEntity{.center = Vec3(5, 5, 0),
                                                .majorAxis = Vec3(3, 0, 0),
                                                .ratio = 0.5,
                                                .normal = Vec3::UnitZ(),
                                                .startParameter = 1.0,
                                                .endParameter = 4.0}};
    check(ellipse, [&](const Entity& moved) {
        const auto& e = std::get<EllipseEntity>(moved.shape);
        CHECK(e.center == Vec3(5, 5, 0) + by);
        CHECK(e.majorAxis == Vec3(3, 0, 0));
        CHECK(e.ratio == 0.5);
        CHECK(e.startParameter == 1.0);
        CHECK(e.endParameter == 4.0);
    });

    const SplineEntity spline{.degree = 2,
                              .controlPoints = {Vec3(0, 0, 0), Vec3(1, 2, 0), Vec3(3, 0, 1)},
                              .knots = {0, 0, 0, 1, 1, 1},
                              .weights = {1.0, 0.5, 1.0},
                              .fitPoints = {Vec3(0, 0, 0), Vec3(3, 0, 1)},
                              .closed = false};
    check({.id = EntityId{4}, .shape = spline, .color = Color{}}, [&](const Entity& moved) {
        const auto& m = std::get<SplineEntity>(moved.shape);
        REQUIRE(m.controlPoints.size() == 3);
        REQUIRE(m.fitPoints.size() == 2);
        for (std::size_t i = 0; i < 3; ++i) {
            CHECK(m.controlPoints[i] == spline.controlPoints[i] + by);
        }
        for (std::size_t i = 0; i < 2; ++i) {
            CHECK(m.fitPoints[i] == spline.fitPoints[i] + by);
        }
        CHECK(m.degree == 2);
        CHECK(m.knots == spline.knots);
        CHECK(m.weights == spline.weights);
        CHECK_FALSE(m.closed);
    });

    const PolylineEntity bulged{.vertices = {Vec3(0, 0, 0), Vec3(2, 0, 0), Vec3(2, 2, 0)},
                                .closed = false,
                                .bulges = {0.0, 1.0},
                                .normal = Vec3::UnitZ()};
    check({.id = EntityId{5}, .shape = bulged, .layer = LayerId{2}}, [&](const Entity& moved) {
        const auto& m = std::get<PolylineEntity>(moved.shape);
        REQUIRE(m.vertices.size() == 3);
        for (std::size_t i = 0; i < 3; ++i) {
            CHECK(m.vertices[i] == bulged.vertices[i] + by);
        }
        CHECK(m.bulges == bulged.bulges);
        CHECK(m.normal == Vec3::UnitZ());
    });
}

TEST_CASE("a new entity is on the layer 0 with the color of its layer", "[geom][drawing]")
{
    const Entity line{.id = EntityId{1},
                      .shape = LineEntity{.start = Vec3::Zero(), .end = Vec3::UnitX()}};
    CHECK(line.layer == LayerId{0});
    CHECK_FALSE(line.color.has_value());
    const PolylineEntity straight{.vertices = {Vec3::Zero(), Vec3::UnitX()}, .closed = false};
    CHECK(straight.bulges.empty());
    CHECK(straight.normal == Vec3::UnitZ());
    CHECK(Color{} == Color{.r = 255, .g = 255, .b = 255});
}

TEST_CASE("bounds and tolerance follow the drawing size", "[geom][drawing]")
{
    Drawing drawing;
    CHECK_FALSE(drawing.bounds().has_value());
    CHECK_THAT(drawing.tolerance(), Catch::Matchers::WithinRel(1e-9, 1e-12));

    const EntityId id = drawing.nextId();
    drawing.apply({.removed = {}, .added = {line(id, Vec3(0, 0, 0), Vec3(3000, 4000, 0))}});
    const auto box = drawing.bounds();
    REQUIRE(box.has_value());
    CHECK(box.value_or(fem::geom::Box{}).max == Vec3(3000, 4000, 0));
    CHECK_THAT(drawing.tolerance(), Catch::Matchers::WithinRel(5e-6, 1e-12));
}

// REQ-011-12 (design 011 §5.3): undoing an edit brings its revision back;
// a new edit gets a revision never seen before.
TEST_CASE("undo brings the revision back", "[geom][drawing]")
{
    Drawing drawing;
    const auto r0 = drawing.revision();
    const DrawingEdit first{.removed = {},
                            .added = {line(drawing.nextId(), Vec3(0, 0, 0), Vec3(1, 0, 0))}};
    drawing.apply(first);
    const auto r1 = drawing.revision();
    const DrawingEdit second{.removed = {},
                             .added = {line(drawing.nextId(), Vec3(0, 1, 0), Vec3(1, 1, 0))}};
    drawing.apply(second);
    const auto r2 = drawing.revision();
    CHECK(r1 != r0);
    CHECK(r2 != r1);

    drawing.revert(second);
    CHECK(drawing.revision() == r1);
    drawing.revert(first);
    CHECK(drawing.revision() == r0);

    // Redone, and another edit: new revisions, different from all.
    drawing.apply(first);
    const auto r3 = drawing.revision();
    CHECK(r3 != r0);
    CHECK(r3 != r1);
    CHECK(r3 != r2);
    drawing.revert(first);
    CHECK(drawing.revision() == r0);
}

// REQ-011-12: the applies of a command fold into one undo step; applies
// that cancel out bring the revision back at once.
TEST_CASE("the applies of a command fold into one step", "[geom][drawing]")
{
    Drawing drawing;
    const auto r0 = drawing.revision();
    DrawingEdit whole;
    for (int i = 0; i < 3; ++i) {
        const DrawingEdit part{.removed = {},
                               .added = {line(drawing.nextId(), Vec3(i, 0, 0), Vec3(i + 1, 0, 0))}};
        drawing.apply(part);
        whole.append(part);
    }
    const auto r3 = drawing.revision();
    drawing.foldApplies(3, false);
    CHECK(drawing.revision() == r3);
    drawing.revert(whole);
    CHECK(drawing.revision() == r0);

    // Applies that cancel out: back at once.
    const Entity made = line(drawing.nextId(), Vec3(0, 5, 0), Vec3(1, 5, 0));
    drawing.apply({.removed = {}, .added = {made}});
    drawing.apply({.removed = {made}, .added = {}});
    CHECK(drawing.revision() != r0);
    drawing.foldApplies(2, true);
    CHECK(drawing.revision() == r0);
}

// REQ-014-03 (design 014 §5.4): a drawing opened from a project keeps the
// ids and the order of its entities; new ids come after the larger of the
// saved counter and the ids; the revision is new and nothing is left to
// undo.
TEST_CASE("a drawing is restored as it was saved", "[geom][drawing][project]")
{
    Drawing drawing;
    drawing.apply({.removed = {}, .added = {line(drawing.nextId(), Vec3(0, 0, 0), Vec3(1, 0, 0))}});
    const auto before = drawing.revision();

    const std::vector<Entity> saved = {
        line(EntityId{9}, Vec3(0, 0, 0), Vec3(6, 0, 0)),
        {.id = EntityId{4}, .shape = PointEntity{.position = Vec3(1, 2, 3)}},
        {.id = EntityId{7},
         .shape = PolylineEntity{.vertices = {Vec3(0, 0, 0), Vec3(0, 0, 4), Vec3(3, 0, 4)},
                                 .closed = true}}};
    drawing.restore(saved, 12);
    CHECK(drawing.lastId() == 12);
    REQUIRE(drawing.size() == 3);
    for (std::size_t i = 0; i < saved.size(); ++i) {
        CHECK(drawing.entities()[i].id == saved[i].id);
    }
    CHECK(asLine(drawing.find(EntityId{9})).end == Vec3(6, 0, 0));
    CHECK(drawing.find(EntityId{1}) == nullptr); // the old one is gone
    CHECK(value(drawing.nextId()) == 13);
    CHECK(drawing.revision() != before);

    // Nothing to undo: a revert makes a revision never seen.
    const auto restored = drawing.revision();
    const DrawingEdit edit{.removed = {},
                           .added = {line(drawing.nextId(), Vec3(0, 1, 0), Vec3(1, 1, 0))}};
    drawing.apply(edit);
    drawing.revert(edit);
    CHECK(drawing.revision() == restored);
    drawing.revert({.removed = {}, .added = {}});
    CHECK(drawing.revision() != restored);
    CHECK(drawing.revision() != before);

    // A counter below the ids: after the largest id.
    drawing.restore(saved, 2);
    CHECK(drawing.lastId() == 9);
    CHECK(value(drawing.nextId()) == 10);
    CHECK(drawing.lastId() == 10);
    // Empty: the next id continues from the counter.
    drawing.restore({}, 40);
    CHECK(drawing.empty());
    CHECK(value(drawing.nextId()) == 41);
}
