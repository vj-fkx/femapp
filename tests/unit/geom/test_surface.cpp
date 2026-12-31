// Feature 027: the surfaces, open shells in the shape of the solids
// (REQ-027-01, 02, 10; ADR 0026).

#include "detail/solid_shape.hpp"

#include <fem/geom/commands.hpp>
#include <fem/geom/drawing.hpp>
#include <fem/geom/face_geometry.hpp>
#include <fem/geom/modify.hpp>
#include <fem/geom/point_resolver.hpp>
#include <fem/geom/solid.hpp>
#include <fem/geom/solid_record.hpp>
#include <fem/geom/surface.hpp>

#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakePolygon.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepPrimAPI_MakePrism.hxx>
#include <BRep_Builder.hxx>
#include <Geom_BSplineSurface.hxx>
#include <NCollection_Array1.hxx>
#include <NCollection_Array2.hxx>
#include <Precision.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Compound.hxx>
#include <TopoDS_Wire.hxx>
#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <gp_Ax2.hxx>
#include <gp_Ax3.hxx>
#include <gp_Circ.hxx>
#include <gp_Cylinder.hxx>
#include <gp_Dir.hxx>
#include <gp_Pln.hxx>
#include <gp_Pnt.hxx>
#include <gp_Vec.hxx>

#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <numbers>
#include <optional>
#include <span>
#include <string_view>
#include <utility>
#include <vector>

using namespace fem::geom;
using Catch::Approx;

namespace {

// A 4 x 3 rectangle in the plane y = 0: the line from (0,0,0) to (4,0,0)
// swept by 3 along z.
SurfaceEntity rectangle()
{
    const TopoDS_Edge edge =
        BRepBuilderAPI_MakeEdge(gp_Pnt(0.0, 0.0, 0.0), gp_Pnt(4.0, 0.0, 0.0)).Edge();
    const TopoDS_Shape face = BRepPrimAPI_MakePrism(edge, gp_Vec(0.0, 0.0, 3.0)).Shape();
    auto surface = detail::surfaceOf(face);
    REQUIRE(surface.has_value());
    return *surface;
}

} // namespace

TEST_CASE("an open shell is a surface with the caches of a solid", "[geom][surface]")
{
    const SurfaceEntity surface = rectangle();
    REQUIRE(surface.shape != nullptr);
    CHECK(surface.shape->open());
    CHECK_THROWS_AS(surface.shape->solid(), std::logic_error);

    const SolidMesh& mesh = solidMesh(surface);
    REQUIRE(mesh.faceStart.size() == 1);
    CHECK(mesh.indices.size() >= 6);
    double area = 0.0;
    for (std::size_t i = 0; i + 2 < mesh.indices.size(); i += 3) {
        const Vec3& a = mesh.positions[mesh.indices[i]];
        area += 0.5 * (mesh.positions[mesh.indices[i + 1]] - a)
                          .cross(mesh.positions[mesh.indices[i + 2]] - a)
                          .norm();
    }
    CHECK(area == Approx(12.0));

    CHECK(solidEdges(surface).size() == 4); // the boundary, no seam
    const Box& box = solidBox(surface);
    CHECK(box.min.isApprox(Vec3(0.0, 0.0, 0.0), 1e-9));
    CHECK((box.max - Vec3(4.0, 0.0, 3.0)).norm() < 1e-9);

    const SurfaceSummary summary = surfaceSummary(surface);
    CHECK(summary.area == Approx(12.0));
    CHECK(summary.faces == 1);
    CHECK((summary.centroid - Vec3(2.0, 0.0, 1.5)).norm() < 1e-9);
    CHECK(solidSummary(SolidEntity{.shape = surface.shape}).volume == 0.0);

    // A surface is not swept.
    CHECK_FALSE(solidSweeps(SolidEntity{.shape = surface.shape}).has_value());
}

TEST_CASE("a surface moves, keeps its options, and is an entity", "[geom][surface]")
{
    SurfaceEntity surface = rectangle();
    surface.mesh.size = 0.5;
    const SurfaceEntity moved =
        transformed(surface, Eigen::Affine3d(Eigen::Translation3d(Vec3(1.0, 2.0, 3.0))));
    CHECK(moved.shape->open());
    CHECK(moved.mesh == surface.mesh);
    CHECK((surfaceSummary(moved).centroid - Vec3(3.0, 2.0, 4.5)).norm() < 1e-9);
    CHECK((solidBox(moved).max - Vec3(5.0, 2.0, 6.0)).norm() < 1e-9);

    const Entity entity{.id = EntityId{1}, .shape = surface};
    CHECK(isSurface(entity));
    CHECK(isLeftOutByCuts(entity));
    CHECK(bodyOf(entity.shape) == surface.shape.get());
    const Entity shifted = translated(entity, Vec3(0.0, 1.0, 0.0), EntityId{2});
    CHECK((surfaceSummary(std::get<SurfaceEntity>(shifted.shape)).centroid - Vec3(2.0, 1.0, 1.5))
              .norm() < 1e-9);
    CHECK(std::get<SurfaceEntity>(shifted.shape).mesh.size == 0.5);
    CHECK(surface == surface);
}

TEST_CASE("a closed shell or nothing is no surface", "[geom][surface]")
{
    CHECK_FALSE(detail::surfaceOf(TopoDS_Shape()).has_value());
    const TopoDS_Shape box = BRepPrimAPI_MakeBox(1.0, 2.0, 3.0).Shape();
    CHECK(detail::surfaceOf(box).error() == SolidProblem::Invalid);
    // Two of its faces apart: not one piece.
    TopExp_Explorer it(box, TopAbs_FACE);
    const TopoDS_Shape first = it.Current();
    it.Next();
    const TopoDS_Shape second = it.Current(); // the opposite face
    const BRep_Builder builder;
    TopoDS_Compound both;
    builder.MakeCompound(both);
    builder.Add(both, first);
    builder.Add(both, second);
    CHECK_FALSE(detail::surfaceOf(both).has_value());
}

namespace {

constexpr double kPi = std::numbers::pi;

SurfaceEntity surfaceFrom(const TopoDS_Shape& shape)
{
    auto surface = detail::surfaceOf(shape);
    REQUIRE(surface.has_value());
    return *surface;
}

// The open side of a cylinder of radius 2 about z, from z = 0 to 3.
SurfaceEntity cylinderSide()
{
    const gp_Cylinder cylinder(gp_Ax3(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1)), 2.0);
    return surfaceFrom(BRepBuilderAPI_MakeFace(cylinder, 0.0, 2.0 * kPi, 0.0, 3.0).Face());
}

// A 6 x 4 plate in z = 0 with a hole of radius 1 at (3, 2).
SurfaceEntity plateWithHole()
{
    const TopoDS_Wire outer = BRepBuilderAPI_MakePolygon(gp_Pnt(0, 0, 0), gp_Pnt(6, 0, 0),
                                                         gp_Pnt(6, 4, 0), gp_Pnt(0, 4, 0), true)
                                  .Wire();
    const TopoDS_Wire circle =
        BRepBuilderAPI_MakeWire(
            BRepBuilderAPI_MakeEdge(gp_Circ(gp_Ax2(gp_Pnt(3, 2, 0), gp_Dir(0, 0, 1)), 1.0)).Edge())
            .Wire();
    BRepBuilderAPI_MakeFace maker(gp_Pln(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1)), outer);
    maker.Add(TopoDS::Wire(circle.Reversed()));
    return surfaceFrom(maker.Face());
}

// A polyline (0,0,0) (2,0,0) (2,3,0) (5,3,0) extruded by 1 along z: three faces.
SurfaceEntity bentWall()
{
    BRepBuilderAPI_MakePolygon path;
    path.Add(gp_Pnt(0, 0, 0));
    path.Add(gp_Pnt(2, 0, 0));
    path.Add(gp_Pnt(2, 3, 0));
    path.Add(gp_Pnt(5, 3, 0));
    return surfaceFrom(BRepPrimAPI_MakePrism(path.Wire(), gp_Vec(0, 0, 1)).Shape());
}

// A bicubic B-spline patch over [0, 3] x [0, 2], bumped in z.
SurfaceEntity bump()
{
    NCollection_Array2<gp_Pnt> poles(1, 4, 1, 4);
    for (int i = 1; i <= 4; ++i) {
        for (int j = 1; j <= 4; ++j) {
            const double z = (i == 2 || i == 3) && (j == 2 || j == 3) ? 1.0 : 0.0;
            poles(i, j) = gp_Pnt(i - 1.0, (j - 1.0) * 2.0 / 3.0, z);
        }
    }
    NCollection_Array1<double> knots(1, 2);
    knots(1) = 0.0;
    knots(2) = 1.0;
    NCollection_Array1<int> mults(1, 2);
    mults(1) = 4;
    mults(2) = 4;
    const occ::handle<Geom_BSplineSurface> patch =
        new Geom_BSplineSurface(poles, knots, knots, mults, mults, 3, 3);
    return surfaceFrom(BRepBuilderAPI_MakeFace(patch, Precision::Confusion()).Face());
}

// The record of the surface read back: the same faces in the same order,
// the same area and edges, and the same record again.
void checkRoundTrip(const SurfaceEntity& surface)
{
    const auto record = surfaceRecord(surface);
    REQUIRE(record.has_value());
    REQUIRE(record->shells.size() >= 4);
    CHECK(record->shells[2] == 0); // closed = 0
    const auto back = surfaceFromRecord(*record);
    REQUIRE(back.has_value());
    REQUIRE(back->shape != nullptr);
    CHECK(back->shape->open());
    CHECK(back->shape->root().ShapeType() == TopAbs_SHELL);
    CHECK(*back == surface);
    const auto again = surfaceRecord(*back);
    REQUIRE(again.has_value());
    CHECK(*again == *record);

    const SurfaceSummary a = surfaceSummary(surface);
    const SurfaceSummary b = surfaceSummary(*back);
    CHECK(b.faces == a.faces);
    CHECK(std::abs(b.area - a.area) < 1e-9 * a.area);
    CHECK((b.centroid - a.centroid).norm() < 1e-9);
    CHECK(solidEdges(*back).size() == solidEdges(surface).size());

    // The faces in the same order: the same surface at the same (u, v).
    const ShellTopology& first = shellTopology(surface);
    const ShellTopology& second = shellTopology(*back);
    REQUIRE(second.faces.size() == first.faces.size());
    CHECK(second.edges.size() == first.edges.size());
    for (std::size_t f = 0; f < first.faces.size(); ++f) {
        const std::array<double, 4> d = first.faces[f].surface->domain();
        const Vec2 uv(0.4 * d[0] + 0.6 * d[1], 0.7 * d[2] + 0.3 * d[3]);
        CHECK((first.faces[f].surface->point(uv) - second.faces[f].surface->point(uv)).norm() <
              1e-12);
        CHECK(first.faces[f].reversed == second.faces[f].reversed);
        CHECK(first.faces[f].loops.size() == second.faces[f].loops.size());
    }
}

// A click from above at (x, y).
Ray downAt(double x, double y)
{
    return {.origin = Vec3(x, y, 10), .direction = -Vec3::UnitZ()};
}

struct Run
{
    Drawing drawing;
    CommandSession session{drawing};
    std::vector<fem::geom::Message> messages;
    std::vector<DrawingEdit> edits;

    EntityId add(EntityShape shape)
    {
        const Entity entity{
            .id = drawing.nextId(), .shape = std::move(shape), .layer = drawing.currentLayer()};
        drawing.apply({.removed = {}, .added = {entity}});
        return entity.id;
    }
    void start(CommandName name, std::span<const EntityId> preselected = {})
    {
        session.start(name, preselected);
        drain();
    }
    void type(std::initializer_list<std::string_view> lines)
    {
        for (const std::string_view line : lines) {
            session.feedText(line);
            drain();
        }
    }
    void select(std::span<const EntityId> ids)
    {
        session.feedSelection(ids);
        drain();
    }
    void pick(EntityId id, const Ray& ray)
    {
        session.feedPick(id, ray);
        drain();
    }
    void enter()
    {
        session.enter();
        drain();
    }
    void drain()
    {
        for (auto& m : session.takeMessages()) {
            messages.push_back(std::move(m));
        }
        for (auto& e : session.takeFinishedEdits()) {
            edits.push_back(std::move(e));
        }
    }
    [[nodiscard]] int count(MessageId id) const
    {
        int n = 0;
        for (const fem::geom::Message& m : messages) {
            n += m.id == id ? std::max(m.count, 1) : 0;
        }
        return n;
    }
    [[nodiscard]] std::vector<SurfaceEntity> surfaces() const
    {
        std::vector<SurfaceEntity> out;
        for (const Entity& entity : drawing.entities()) {
            if (const auto* surface = std::get_if<SurfaceEntity>(&entity.shape)) {
                out.push_back(*surface);
            }
        }
        return out;
    }
};

// A plate 6 x 4 in z = 0, without a hole.
SurfaceEntity plate()
{
    return surfaceFrom(
        BRepBuilderAPI_MakeFace(gp_Pln(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1)), 0.0, 6.0, 0.0, 4.0)
            .Face());
}

} // namespace

TEST_CASE("REQ-027-11: the summary of a cylinder's side", "[geom][surface]")
{
    const SurfaceEntity side = cylinderSide();
    const SurfaceSummary summary = surfaceSummary(side);
    CHECK(summary.faces == 1);
    CHECK(summary.area == Approx(2.0 * kPi * 2.0 * 3.0));
    CHECK((summary.centroid - Vec3(0.0, 0.0, 1.5)).norm() < 1e-9);
    // The box of the drawing holds it; the seam is no edge that shows.
    const Box& box = solidBox(side);
    CHECK((box.min - Vec3(-2.0, -2.0, 0.0)).norm() < 1e-6);
    CHECK((box.max - Vec3(2.0, 2.0, 3.0)).norm() < 1e-6);
    CHECK(solidEdges(side).size() == 2);
    Drawing drawing;
    drawing.apply({.removed = {}, .added = {Entity{.id = drawing.nextId(), .shape = side}}});
    const std::optional<Box> bounds = drawing.bounds();
    REQUIRE(bounds.has_value());
    // NOLINTNEXTLINE(bugprone-unchecked-optional-access): checked by a REQUIRE.
    CHECK((bounds->max - Vec3(2.0, 2.0, 3.0)).norm() < 1e-6);
}

TEST_CASE("REQ-027-10, 12: a surface transformed, its mesh size scaled", "[geom][surface]")
{
    SurfaceEntity side = cylinderSide();
    side.mesh = SurfaceMeshOptions{
        .size = 0.25, .element = RegionElement::Quad, .method = RegionMethod::Structured};
    const Entity entity{.id = EntityId{7}, .shape = side};

    const Entity scaled = transformed(entity, Similarity::scaling(Vec3::Zero(), 2.0), EntityId{8});
    const auto& big = std::get<SurfaceEntity>(scaled.shape);
    REQUIRE(big.mesh.size.has_value());
    // NOLINTNEXTLINE(bugprone-unchecked-optional-access): checked by a REQUIRE.
    CHECK(*big.mesh.size == Approx(0.5));
    CHECK(big.mesh.element == RegionElement::Quad);
    CHECK(big.mesh.method == RegionMethod::Structured);
    CHECK(surfaceSummary(big).area == Approx(4.0 * surfaceSummary(side).area));

    const Entity turned =
        transformed(entity, Similarity::rotationZ(Vec3(5, 0, 0), kPi / 2.0), EntityId{9});
    const auto& t = std::get<SurfaceEntity>(turned.shape);
    CHECK((surfaceSummary(t).centroid - Vec3(5.0, -5.0, 1.5)).norm() < 1e-9);
    CHECK(t.mesh == side.mesh);

    const auto mirror = Similarity::mirror(Vec3(10, 0, 0), Vec3(10, 1, 0), 1e-9);
    REQUIRE(mirror.has_value());
    // NOLINTNEXTLINE(bugprone-unchecked-optional-access): checked by a REQUIRE.
    const Entity flipped = transformed(entity, *mirror, EntityId{10});
    const auto& m = std::get<SurfaceEntity>(flipped.shape);
    CHECK(m.shape->open());
    CHECK((surfaceSummary(m).centroid - Vec3(20.0, 0.0, 1.5)).norm() < 1e-9);
    CHECK(surfaceSummary(m).area == Approx(surfaceSummary(side).area));
    CHECK(m.mesh == side.mesh);
}

TEST_CASE("REQ-027-10: the grip of a surface is its centroid, which only moves it",
          "[geom][surface]")
{
    SurfaceEntity side = cylinderSide();
    side.mesh.size = 0.3;
    const Entity entity{.id = EntityId{1}, .shape = side};
    const std::vector<Grip> grips = gripsOf(entity);
    REQUIRE(grips.size() == 1);
    CHECK(grips[0].kind == Grip::Kind::Centroid);
    CHECK((grips[0].point - Vec3(0.0, 0.0, 1.5)).norm() < 1e-9);
    const auto moved = stretchGrip(entity, grips[0], Vec3(1.0, 2.0, 4.5), 1e-9);
    REQUIRE(moved.has_value());
    const auto& surface = std::get<SurfaceEntity>(*moved);
    CHECK((surfaceSummary(surface).centroid - Vec3(1.0, 2.0, 4.5)).norm() < 1e-9);
    CHECK(surfaceSummary(surface).area == Approx(surfaceSummary(side).area));
    CHECK(surface.mesh.size == 0.3);
}

TEST_CASE("REQ-027-09: the edges of a surface snap, under its id", "[geom][surface][snap]")
{
    Drawing drawing;
    const EntityId id = drawing.nextId();
    drawing.apply({.removed = {}, .added = {Entity{.id = id, .shape = plate()}}});
    // From above, 40 pixels per unit, the cursor near the corner (6, 0).
    ScreenView view;
    constexpr double kHalfWidth = 10.0;
    constexpr double kHalfHeight = 7.5;
    view.viewProjection << 1.0 / kHalfWidth, 0, 0, 0, //
        0, 1.0 / kHalfHeight, 0, 0,                   //
        0, 0, -0.01, 0,                               //
        0, 0, 0, 1;
    view.width = 800.0;
    view.height = 600.0;
    view.orthographic = true;
    const auto at = [&view](double x, double y) {
        view.rayOrigin = Vec3(x, y, 100.0);
        view.rayDirection = -Vec3::UnitZ();
        view.cursor = {(x / kHalfWidth + 1.0) * 400.0, (1.0 - y / kHalfHeight) * 300.0};
        return view;
    };
    const PointResolver resolver;
    const auto end = resolver.resolve(drawing, at(6.05, 0.05), DraftingSettings{}, std::nullopt);
    REQUIRE(end.has_value());
    // NOLINTBEGIN(bugprone-unchecked-optional-access): checked by a REQUIRE.
    CHECK(end->snap == SnapMode::Endpoint);
    CHECK((end->point - Vec3(6.0, 0.0, 0.0)).norm() < 1e-9);
    REQUIRE(end->source.has_value());
    CHECK(end->source->entity == id);
    // NOLINTEND(bugprone-unchecked-optional-access)
    const auto mid = resolver.resolve(drawing, at(3.05, 0.05), DraftingSettings{}, std::nullopt);
    REQUIRE(mid.has_value());
    // NOLINTBEGIN(bugprone-unchecked-optional-access): checked by a REQUIRE.
    CHECK(mid->snap == SnapMode::Midpoint);
    CHECK((mid->point - Vec3(3.0, 0.0, 0.0)).norm() < 1e-9);
    // NOLINTEND(bugprone-unchecked-optional-access)
}

TEST_CASE("REQ-027-10: the cutting commands leave the surfaces out", "[geom][surface]")
{
    Run run;
    const EntityId sheet = run.add(plate());
    const EntityId line = run.add(LineEntity{.start = Vec3(-2, 1, 0), .end = Vec3(8, 1, 0)});
    const double area = surfaceSummary(plate()).area;

    SECTION("TRIM: never an edge, never trimmed")
    {
        run.start(CommandName::Trim);
        const std::vector<EntityId> edges{sheet};
        run.select(edges);
        run.enter();
        CHECK(run.count(MessageId::SurfacesSkipped) == 1);
        run.pick(sheet, downAt(2, 0.01));
        CHECK(run.count(MessageId::SurfacesSkipped) == 2);
    }
    SECTION("EXTEND")
    {
        run.start(CommandName::Extend);
        run.enter();
        run.pick(sheet, downAt(2, 0.01));
        CHECK(run.count(MessageId::SurfacesSkipped) == 1);
    }
    SECTION("OFFSET")
    {
        run.start(CommandName::Offset);
        run.type({"1"});
        run.pick(sheet, downAt(2, 0.01));
        CHECK(run.count(MessageId::SurfacesSkipped) == 1);
    }
    SECTION("FILLET and CHAMFER")
    {
        for (const CommandName name : {CommandName::Fillet, CommandName::Chamfer}) {
            run.start(name);
            run.pick(sheet, downAt(2, 0.01));
            run.session.cancel();
            run.drain();
        }
        CHECK(run.count(MessageId::SurfacesSkipped) == 2);
    }
    SECTION("JOIN and EXPLODE")
    {
        const std::vector<EntityId> both{line, sheet};
        run.start(CommandName::Join, both);
        run.start(CommandName::Explode, both);
        CHECK(run.count(MessageId::SurfacesSkipped) == 2);
    }
    SECTION("UNION, with two solids")
    {
        const auto first = makeBox(WorkPlane{}, Vec3(10, 0, 0), Vec3(1, 1, 1), 1e-9);
        const auto second = makeBox(WorkPlane{}, Vec3(10.5, 0, 0), Vec3(1, 1, 1), 1e-9);
        REQUIRE(first.has_value());
        REQUIRE(second.has_value());
        const std::vector<EntityId> chosen{sheet, run.add(*first), run.add(*second)};
        run.start(CommandName::Union, chosen);
        CHECK(run.count(MessageId::NotSolidsSkipped) == 1);
    }
    SECTION("SLICE")
    {
        const std::vector<EntityId> chosen{sheet};
        run.start(CommandName::Slice, chosen);
        CHECK(run.count(MessageId::NotSolidsSkipped) == 1);
    }
    SECTION("FILLETEDGE and CHAMFEREDGE")
    {
        for (const CommandName name : {CommandName::FilletEdge, CommandName::ChamferEdge}) {
            run.start(name);
            run.pick(sheet, downAt(0.0, 2.0));
            CHECK(run.session.pickedEdges().empty());
            run.session.cancel();
            run.drain();
        }
        CHECK(run.count(MessageId::NotSolidsSkipped) == 2);
    }
    run.session.cancel();
    run.drain();
    const Entity* kept = run.drawing.find(sheet);
    REQUIRE(kept != nullptr);
    CHECK(surfaceSummary(std::get<SurfaceEntity>(kept->shape)).area == Approx(area));
}

TEST_CASE("REQ-027-12: COPY and MOVE keep the mesh options", "[geom][surface]")
{
    Run run;
    SurfaceEntity sheet = plate();
    sheet.mesh = SurfaceMeshOptions{.size = 0.5, .element = RegionElement::Quad};
    const EntityId id = run.add(sheet);
    const std::vector<EntityId> one{id};
    run.start(CommandName::Copy, one);
    run.type({"0,0,0", "0,5,0"});
    run.enter();
    const std::vector<SurfaceEntity> both = run.surfaces();
    REQUIRE(both.size() == 2);
    for (const SurfaceEntity& s : both) {
        CHECK(s.mesh == sheet.mesh);
    }
    CHECK((surfaceSummary(both[1]).centroid - Vec3(3.0, 7.0, 0.0)).norm() < 1e-9);

    run.start(CommandName::Move, one);
    run.type({"0,0,0", "0,0,2"});
    const Entity* moved = run.drawing.find(id);
    REQUIRE(moved != nullptr);
    const auto& s = std::get<SurfaceEntity>(moved->shape);
    CHECK(s.mesh == sheet.mesh);
    CHECK((surfaceSummary(s).centroid - Vec3(3.0, 2.0, 2.0)).norm() < 1e-9);
}

TEST_CASE("REQ-027-29: the record of an open shell and back", "[geom][surface][record]")
{
    SECTION("an extruded line")
    {
        checkRoundTrip(rectangle());
    }
    SECTION("a polyline extruded: three faces")
    {
        checkRoundTrip(bentWall());
    }
    SECTION("a B-spline face")
    {
        checkRoundTrip(bump());
    }
    SECTION("a face with a hole")
    {
        checkRoundTrip(plateWithHole());
    }
    SECTION("a cylinder's side, with its seam")
    {
        checkRoundTrip(cylinderSide());
    }
    SECTION("moved: the record of the shape placed")
    {
        checkRoundTrip(
            transformed(bentWall(), Eigen::Affine3d(Eigen::Translation3d(Vec3(1.0, 2.0, 3.0)))));
    }
}

TEST_CASE("REQ-027-29: a surface record is not a solid, nor the other way round",
          "[geom][surface][record]")
{
    const auto record = surfaceRecord(bentWall());
    REQUIRE(record.has_value());
    CHECK_FALSE(solidFromRecord(*record).has_value());
    const auto box = makeBox(WorkPlane{}, Vec3::Zero(), Vec3(1, 2, 3), 1e-9);
    REQUIRE(box.has_value());
    const auto solid = solidRecord(*box);
    REQUIRE(solid.has_value());
    CHECK_FALSE(surfaceFromRecord(*solid).has_value());
    // A broken table is refused, not thrown.
    SolidRecord broken = *record;
    broken.shells.push_back(1);
    CHECK_FALSE(surfaceFromRecord(broken).has_value());
    broken = *record;
    broken.shells.resize(3);
    CHECK_FALSE(surfaceFromRecord(broken).has_value());
    // Two different surfaces differ, equal ones are equal.
    CHECK_FALSE(bentWall() == plateWithHole());
    CHECK(bentWall() == bentWall());
}
