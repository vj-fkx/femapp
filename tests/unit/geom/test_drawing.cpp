#include <fem/geom/curve.hpp>
#include <fem/geom/curve_algorithms.hpp>
#include <fem/geom/drawing.hpp>

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <numbers>
#include <optional>
#include <span>
#include <stdexcept>
#include <utility>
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

// REQ-017-29 to 31 (ADR 0015): the lineage rides along with the edit.
TEST_CASE("the lineage of an edit is folded with it", "[geom][drawing]")
{
    using Kind = fem::geom::Derivation::Kind;
    const EntityId x{1};
    const EntityId y{2};
    const EntityId z{3};
    const EntityId w{4};
    const Entity x0 = line(x, Vec3(0, 0, 0), Vec3(4, 0, 0));
    const Entity x1 = line(x, Vec3(0, 0, 0), Vec3(1, 0, 0));
    const Entity y0 = line(y, Vec3(2, 0, 0), Vec3(4, 0, 0));
    const Entity y1 = line(y, Vec3(3, 0, 0), Vec3(4, 0, 0));
    const Entity z0 = line(z, Vec3(2, 0, 0), Vec3(2.5, 0, 0));
    const Entity w0 = line(w, Vec3(0, 1, 0), Vec3(1, 1, 0));

    // x split into x and y; y trimmed again (changed, keeps its lineage); y
    // split into y and z; then z taken out for good, and w added as a copy.
    DrawingEdit total{.removed = {x0},
                      .added = {x1, y0},
                      .derived = {{.kind = Kind::Piece, .entity = y, .from = {x}}}};
    total.append({.removed = {y0}, .added = {y1}});
    total.append({.removed = {},
                  .added = {z0},
                  .derived = {{.kind = Kind::Piece, .entity = z, .from = {y}}}});
    CHECK(total.derived.size() == 2);
    total.append({.removed = {z0}, .added = {}});
    total.append({.removed = {}, .added = {w0}});

    REQUIRE(total.derived.size() == 1);
    CHECK(total.derived[0] == fem::geom::Derivation{.kind = Kind::Piece, .entity = y, .from = {x}});

    // The drawing ignores it: apply and revert as without.
    Drawing drawing;
    drawing.apply({.removed = {}, .added = {x0}});
    drawing.apply(total);
    CHECK(asLine(drawing.find(x)).end == Vec3(1, 0, 0));
    CHECK(asLine(drawing.find(y)).start == Vec3(3, 0, 0));
    CHECK(drawing.find(z) == nullptr);
    drawing.revert(total);
    CHECK(asLine(drawing.find(x)).end == Vec3(4, 0, 0));
    CHECK(drawing.size() == 1);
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

namespace {

constexpr double kPi = std::numbers::pi;

// One entity of each curved shape of 016, tilted and away from the origin.
std::vector<Entity> curvedEntities()
{
    const Vec3 tilted = Vec3(0.3, -0.5, 0.8).normalized();
    const Vec3 across = tilted.cross(Vec3::UnitX()).normalized();
    return {
        {.id = EntityId{1},
         .shape = CircleEntity{.center = Vec3(10, -5, 3), .radius = 2.0, .normal = tilted}},
        {.id = EntityId{2},
         .shape = ArcEntity{.center = Vec3(1, 2, 0),
                            .radius = 3.0,
                            .normal = Vec3::UnitZ(),
                            .startAngle = 2.0,
                            .endAngle = 0.5}},
        {.id = EntityId{3},
         .shape = EllipseEntity{.center = Vec3(-4, 1, 2),
                                .majorAxis = 3.0 * across,
                                .ratio = 0.4,
                                .normal = tilted,
                                .startParameter = 1.0,
                                .endParameter = 5.0}},
        {.id = EntityId{4},
         .shape = SplineEntity{.degree = 3,
                               .controlPoints = {Vec3(0, 0, 0), Vec3(1, 2, 0), Vec3(3, -1, 1),
                                                 Vec3(4, 2, 0), Vec3(6, 0, 0)},
                               .knots = {0, 0, 0, 0, 0.4, 1, 1, 1, 1}}},
        {.id = EntityId{5},
         .shape = PolylineEntity{.vertices = {Vec3(0, 0, 0), Vec3(2, 0, 0), Vec3(2, 3, 0),
                                              Vec3(0, 3, 0)},
                                 .closed = false,
                                 .bulges = {1.0, 0.0, std::tan(kPi / 8.0)}}},
    };
}

} // namespace

// Feature 016, T13 (design §4, §5.7; REQ-016-30): the approximation of each
// curve keeps its chords within the sag asked, end to end.
TEST_CASE("the segments of each curve keep the sag", "[geom][drawing]")
{
    for (const Entity& entity : curvedEntities()) {
        INFO("entity " << value(entity.id));
        const std::unique_ptr<fem::geom::Curve> curve = fem::geom::curveOf(entity);
        REQUIRE(curve != nullptr);
        const auto d = curve->domain();
        std::size_t previous = 0;
        for (const double sag : {1e-1, 1e-3, 1e-5}) {
            INFO("sag " << sag);
            const auto segments = fem::geom::segmentsOf(entity, sag);
            REQUIRE_FALSE(segments.empty());
            CHECK(segments.front().a == curve->point(d.t0));
            CHECK(segments.back().b == curve->point(d.t1));
            int far = 0;
            for (std::size_t k = 0; k < segments.size(); ++k) {
                CHECK(segments[k].entity == entity.id);
                if (k + 1 < segments.size()) {
                    CHECK(segments[k].b == segments[k + 1].a);
                }
                // The middle of the chord within the sag of the curve.
                const Vec3 middle = 0.5 * (segments[k].a + segments[k].b);
                const double distance = fem::geom::closestPoint(*curve, middle, 1e-12).distance;
                far += distance <= 1.05 * sag + 1e-12 ? 0 : 1;
            }
            CHECK(far == 0);
            // A smaller sag, more chords.
            CHECK(segments.size() > previous);
            previous = segments.size();
        }
    }
    // The straight shapes keep their vertices, whatever the sag.
    const Entity straight = line(EntityId{9}, Vec3::Zero(), Vec3(5, 0, 0));
    CHECK(fem::geom::segmentsOf(straight, 1e-9).size() == 1);
    const Entity square{.id = EntityId{10},
                        .shape = PolylineEntity{.vertices = {Vec3(0, 0, 0), Vec3(1, 0, 0),
                                                             Vec3(1, 1, 0), Vec3(0, 1, 0)},
                                                .closed = true}};
    CHECK(fem::geom::segmentsOf(square, 1e-9).size() == 4);
    CHECK(fem::geom::segmentsOf(
              Entity{.id = EntityId{11}, .shape = PointEntity{.position = Vec3::Zero()}}, 1e-3)
              .empty());
    CHECK_THROWS_AS(fem::geom::segmentsOf(square, 0.0), std::invalid_argument);
    CHECK_THROWS_AS(fem::geom::segmentsOf(square, -1.0), std::invalid_argument);
    CHECK_THROWS_AS(fem::geom::segmentsOf(square, std::nan("")), std::invalid_argument);
}

// REQ-016-16: the centers the snaps read.
TEST_CASE("the centers of each shape", "[geom][drawing]")
{
    const std::vector<Entity> curved = curvedEntities();
    CHECK(fem::geom::centersOf(curved[0]) == std::vector<Vec3>{Vec3(10, -5, 3)});
    CHECK(fem::geom::centersOf(curved[1]) == std::vector<Vec3>{Vec3(1, 2, 0)});
    CHECK(fem::geom::centersOf(curved[2]) == std::vector<Vec3>{Vec3(-4, 1, 2)});
    CHECK(fem::geom::centersOf(curved[3]).empty());
    // The polyline: the half circle about (1, 0), the quarter about (1, 2).
    const std::vector<Vec3> pieces = fem::geom::centersOf(curved[4]);
    REQUIRE(pieces.size() == 2);
    CHECK((pieces[0] - Vec3(1, 0, 0)).norm() <= 1e-15);
    CHECK((pieces[1] - Vec3(1, 2, 0)).norm() <= 1e-15);
    // Lines, points and straight polylines have none.
    CHECK(fem::geom::centersOf(line(EntityId{9}, Vec3::Zero(), Vec3::UnitX())).empty());
    CHECK(fem::geom::centersOf(
              Entity{.id = EntityId{9}, .shape = PointEntity{.position = Vec3::Zero()}})
              .empty());
    const Entity straight{.id = EntityId{9},
                          .shape = PolylineEntity{.vertices = {Vec3(0, 0, 0), Vec3(1, 0, 0)},
                                                  .closed = false,
                                                  .bulges = {0.0}}};
    CHECK(fem::geom::centersOf(straight).empty());
}

// REQ-016-28: the extremities of each shape, as the vertices of the entity.
TEST_CASE("the extremities of each shape", "[geom][drawing]")
{
    const std::vector<Entity> curved = curvedEntities();
    for (const Entity& entity : curved) {
        INFO("entity " << value(entity.id));
        const std::unique_ptr<fem::geom::Curve> curve = fem::geom::curveOf(entity);
        const std::vector<Vec3> ends = fem::geom::verticesOf(entity);
        if (std::holds_alternative<PolylineEntity>(entity.shape)) {
            CHECK(ends == std::get<PolylineEntity>(entity.shape).vertices);
        } else if (curve->closed()) {
            CHECK(ends == std::vector<Vec3>{curve->point(curve->domain().t0)});
        } else {
            CHECK(ends == std::vector<Vec3>{curve->point(curve->domain().t0),
                                            curve->point(curve->domain().t1)});
        }
    }
    // The circle at its angle 0; the arc at its two angles; the clamped
    // spline at its first and last points.
    CHECK(fem::geom::verticesOf(curved[0]).size() == 1);
    const auto arc = fem::geom::verticesOf(curved[1]);
    REQUIRE(arc.size() == 2);
    CHECK((arc[0] - Vec3(1 + 3 * std::cos(2.0), 2 + 3 * std::sin(2.0), 0)).norm() <= 1e-14);
    CHECK((arc[1] - Vec3(1 + 3 * std::cos(0.5), 2 + 3 * std::sin(0.5), 0)).norm() <= 1e-14);
    const auto spline = fem::geom::verticesOf(curved[3]);
    REQUIRE(spline.size() == 2);
    CHECK(spline[0] == Vec3(0, 0, 0));
    CHECK((spline[1] - Vec3(6, 0, 0)).norm() <= 1e-15);
    // A whole ellipse: the end of its major axis.
    const Entity whole{
        .id = EntityId{6},
        .shape = EllipseEntity{.center = Vec3(1, 1, 0), .majorAxis = Vec3(2, 0, 0), .ratio = 0.5}};
    const auto ellipse = fem::geom::verticesOf(whole);
    REQUIRE(ellipse.size() == 1);
    CHECK((ellipse[0] - Vec3(3, 1, 0)).norm() <= 1e-15);
}

// The bounds of a drawing take in the whole curves, not only their ends.
TEST_CASE("the bounds of a drawing with curves", "[geom][drawing]")
{
    Drawing drawing;
    const Entity circle{.id = drawing.nextId(),
                        .shape = CircleEntity{.center = Vec3(0, 0, 0), .radius = 2.0}};
    drawing.apply({.removed = {}, .added = {circle}});
    auto box = drawing.bounds().value_or(fem::geom::Box{});
    CHECK((box.min - Vec3(-2, -2, 0)).norm() <= 1e-15);
    CHECK((box.max - Vec3(2, 2, 0)).norm() <= 1e-15);

    // The half circle of a polyline below its chord, and the top of an
    // ellipse arc.
    const Entity bulge{.id = drawing.nextId(),
                       .shape = PolylineEntity{.vertices = {Vec3(4, 0, 0), Vec3(8, 0, 0)},
                                               .closed = false,
                                               .bulges = {1.0}}};
    const Entity ellipse{.id = drawing.nextId(),
                         .shape = EllipseEntity{.center = Vec3(0, 5, 0),
                                                .majorAxis = Vec3(3, 0, 0),
                                                .ratio = 0.5,
                                                .startParameter = 0.5,
                                                .endParameter = 2.5}};
    drawing.apply({.removed = {}, .added = {bulge, ellipse}});
    box = drawing.bounds().value_or(fem::geom::Box{});
    // The ellipse reaches x = 3 cos 2.5 at its end, past the circle.
    const Vec3 low(3.0 * std::cos(2.5), -2, 0);
    CHECK((box.min - low).norm() <= 1e-14);
    CHECK((box.max - Vec3(8, 6.5, 0)).norm() <= 1e-14);
    CHECK_THAT(drawing.tolerance(),
               Catch::Matchers::WithinRel(1e-9 * (Vec3(8, 6.5, 0) - low).norm(), 1e-12));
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

namespace {

// A dimension between two points, held by the anchors given.
Entity dimension(EntityId id, std::vector<std::optional<fem::geom::Anchor>> anchors)
{
    return {.id = id,
            .shape = fem::geom::DimensionEntity{.origins = {Vec3(0, 0, 0), Vec3(1, 0, 0)},
                                                .line = Vec3(0, 1, 0),
                                                .anchors = std::move(anchors)}};
}

fem::geom::Anchor endOf(EntityId entity, std::size_t index)
{
    return {.kind = fem::geom::Anchor::Kind::Grip,
            .entity = entity,
            .grip = fem::geom::Grip::Kind::End,
            .index = index};
}

std::vector<EntityId> sorted(std::span<const EntityId> ids)
{
    std::vector<EntityId> out(ids.begin(), ids.end());
    std::ranges::sort(out, {}, value);
    return out;
}

} // namespace

// Feature 018, T03 (REQ-018-33, design 018 §5.8): the geometry revision
// moves with what the mesh and the results depend on, and comes back with
// the undo as the revision does.
TEST_CASE("the geometry revision skips edits of dimensions and styles", "[geom][drawing]")
{
    Drawing drawing;
    const auto g0 = drawing.geometryRevision();
    const DrawingEdit lines{.removed = {},
                            .added = {line(drawing.nextId(), Vec3(0, 0, 0), Vec3(1, 0, 0))}};
    drawing.apply(lines);
    const auto g1 = drawing.geometryRevision();
    CHECK(g1 != g0);

    // Only a dimension: the revision moves, the geometry revision does not.
    const auto r1 = drawing.revision();
    const DrawingEdit dims{.removed = {}, .added = {dimension(drawing.nextId(), {})}};
    drawing.apply(dims);
    CHECK(drawing.revision() != r1);
    CHECK(drawing.geometryRevision() == g1);

    // Only a style.
    DrawingEdit styles;
    styles.stylesAdded.push_back({.id = drawing.nextDimStyleId(), .name = "S"});
    drawing.apply(styles);
    CHECK(drawing.geometryRevision() == g1);

    // A layer counts: it may hide entities from the mesh.
    DrawingEdit layers;
    layers.layersAdded.push_back({.id = drawing.nextLayerId(), .name = "L"});
    drawing.apply(layers);
    const auto g2 = drawing.geometryRevision();
    CHECK(g2 != g1);

    drawing.revert(layers);
    CHECK(drawing.geometryRevision() == g1);
    drawing.revert(styles);
    CHECK(drawing.geometryRevision() == g1);
    drawing.revert(dims);
    CHECK(drawing.geometryRevision() == g1);
    drawing.revert(lines);
    CHECK(drawing.geometryRevision() == g0);

    // A command of a line and a dimension folded into one step.
    const Entity made = line(drawing.nextId(), Vec3(0, 5, 0), Vec3(1, 5, 0));
    drawing.apply({.removed = {}, .added = {made}});
    drawing.apply({.removed = {}, .added = {dimension(drawing.nextId(), {})}});
    const auto g3 = drawing.geometryRevision();
    CHECK(g3 != g0);
    drawing.foldApplies(2, false);
    CHECK(drawing.geometryRevision() == g3);
    // A restore gives a new one.
    drawing.restore({}, 0);
    CHECK(drawing.geometryRevision() != g3);
    CHECK(drawing.geometryRevision() != g0);
}

// Feature 018, T04 (REQ-018-20, 23; design 018 §4.2, §5.3): the index of
// the dimensions by the entities of their anchors, and the copies of an
// edit.
TEST_CASE("the dimensions on an entity are indexed", "[geom][drawing]")
{
    Drawing drawing;
    const EntityId a = drawing.nextId();
    const EntityId b = drawing.nextId();
    drawing.apply(
        {.removed = {},
         .added = {line(a, Vec3(0, 0, 0), Vec3(1, 0, 0)), line(b, Vec3(0, 1, 0), Vec3(1, 1, 0))}});
    const EntityId d1 = drawing.nextId();
    const EntityId d2 = drawing.nextId();
    const Entity first = dimension(d1, {endOf(a, 0), endOf(a, 1)});
    fem::geom::Anchor crossing{
        .kind = fem::geom::Anchor::Kind::Intersection, .entity = a, .other = b};
    const DrawingEdit add{.removed = {}, .added = {first, dimension(d2, {endOf(b, 0), crossing})}};
    drawing.apply(add);
    CHECK(sorted(drawing.dimensionsOn(a)) == std::vector{d1, d2});
    CHECK(sorted(drawing.dimensionsOn(b)) == std::vector{d2});
    CHECK(drawing.dimensionsOn(d1).empty());

    // Changed: the first dimension lets go of a, and holds b.
    const DrawingEdit change{.removed = {first},
                             .added = {dimension(d1, {std::nullopt, endOf(b, 1)})}};
    drawing.apply(change);
    CHECK(sorted(drawing.dimensionsOn(a)) == std::vector{d2});
    CHECK(sorted(drawing.dimensionsOn(b)) == std::vector{d1, d2});

    // Erased, and the undo of each.
    const DrawingEdit erase{.removed = {*drawing.find(d2)}, .added = {}};
    drawing.apply(erase);
    CHECK(drawing.dimensionsOn(a).empty());
    CHECK(sorted(drawing.dimensionsOn(b)) == std::vector{d1});
    drawing.revert(erase);
    drawing.revert(change);
    CHECK(sorted(drawing.dimensionsOn(a)) == std::vector{d1, d2});
    CHECK(sorted(drawing.dimensionsOn(b)) == std::vector{d2});
    drawing.revert(add);
    CHECK(drawing.dimensionsOn(a).empty());
    CHECK(drawing.dimensionsOn(b).empty());

    // A restore indexes the dimensions it brings.
    drawing.restore({line(a, Vec3(0, 0, 0), Vec3(1, 0, 0)), first}, 9);
    CHECK(sorted(drawing.dimensionsOn(a)) == std::vector{d1});
}

TEST_CASE("the copies of an edit are kept by append and ignored by apply", "[geom][drawing]")
{
    Drawing drawing;
    const EntityId a = drawing.nextId();
    const EntityId copy = drawing.nextId();
    const EntityId gone = drawing.nextId();
    DrawingEdit first{.removed = {},
                      .added = {line(copy, Vec3(0, 1, 0), Vec3(1, 1, 0)),
                                line(gone, Vec3(0, 2, 0), Vec3(1, 2, 0))}};
    first.copies = {{a, copy}, {a, gone}};
    // Copies alone do not make an edit.
    DrawingEdit only;
    only.copies = {{a, copy}};
    CHECK(only.empty());
    drawing.apply(first);
    CHECK(drawing.size() == 2);
    // `gone` is taken out again by the next edit: its copy goes with it.
    DrawingEdit next{.removed = {*drawing.find(gone)}, .added = {}};
    next.copies = {{copy, gone}};
    DrawingEdit both = first;
    both.append(next);
    CHECK(both.copies == std::vector<std::pair<EntityId, EntityId>>{{a, copy}, {copy, gone}});
}
