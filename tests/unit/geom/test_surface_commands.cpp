// Feature 027, T06 (design §5.2; REQ-027-03 to 06, 12, 13): the commands of
// the surfaces through the session.

#include <fem/geom/commands.hpp>
#include <fem/geom/drawing.hpp>
#include <fem/geom/region.hpp>
#include <fem/geom/solid.hpp>
#include <fem/geom/surface.hpp>
#include <fem/geom/ucs.hpp>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <initializer_list>
#include <numbers>
#include <optional>
#include <span>
#include <string_view>
#include <utility>
#include <variant>
#include <vector>

using namespace fem::geom;
using Catch::Approx;

namespace {

constexpr double kPi = std::numbers::pi;

struct Run
{
    Drawing drawing;
    CommandSession session{drawing};
    std::vector<Message> messages;
    std::vector<DrawingEdit> edits;

    EntityId add(EntityShape shape)
    {
        const Entity entity{
            .id = drawing.nextId(), .shape = std::move(shape), .layer = drawing.currentLayer()};
        drawing.apply({.removed = {}, .added = {entity}});
        return entity.id;
    }
    void start(CommandName name, std::initializer_list<EntityId> preselected = {})
    {
        session.start(name, std::vector(preselected));
        drain();
    }
    void type(std::initializer_list<std::string_view> lines)
    {
        for (const std::string_view line : lines) {
            session.feedText(line);
            drain();
        }
    }
    void point(const Vec3& p)
    {
        session.feedPoint(p);
        drain();
    }
    void select(std::initializer_list<EntityId> ids)
    {
        session.feedSelection(std::vector(ids));
        drain();
    }
    void pick(EntityId id, const Ray& ray = {})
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
    [[nodiscard]] PromptId prompt() const { return session.prompt().id; }
    [[nodiscard]] std::vector<OptionId> options() const { return session.prompt().options; }
    // The last message `id`; none without one.
    [[nodiscard]] const Message* said(MessageId id) const
    {
        const auto found = std::ranges::find_if(messages.rbegin(), messages.rend(),
                                                [id](const Message& m) { return m.id == id; });
        return found == messages.rend() ? nullptr : &*found;
    }
    [[nodiscard]] int count(MessageId id) const
    {
        const Message* m = said(id);
        return m == nullptr ? -1 : m->count;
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
    [[nodiscard]] double area() const
    {
        double total = 0.0;
        for (const SurfaceEntity& surface : surfaces()) {
            total += surfaceSummary(surface).area;
        }
        return total;
    }
};

RegionEntity squareWithHole()
{
    RegionEntity region;
    region.loops.push_back({
        {.shape = LineEntity{.start = Vec3(0, 0, 0), .end = Vec3(10, 0, 0)}},
        {.shape = LineEntity{.start = Vec3(10, 0, 0), .end = Vec3(10, 10, 0)}},
        {.shape = LineEntity{.start = Vec3(10, 10, 0), .end = Vec3(0, 10, 0)}},
        {.shape = LineEntity{.start = Vec3(0, 10, 0), .end = Vec3(0, 0, 0)}},
    });
    region.loops.push_back(
        {{.shape = CircleEntity{.center = Vec3(5, 5, 0), .radius = 2.0, .normal = Vec3::UnitZ()},
          .reversed = true}});
    return region;
}

SolidEntity cube()
{
    auto solid = makeBox(WorkPlane{}, Vec3::Zero(), Vec3(2, 2, 2), 1e-9);
    REQUIRE(solid.has_value());
    return *solid;
}

} // namespace

TEST_CASE("REQ-027-03: EXTRUDE makes surfaces of open curves, and of closed ones with Mode",
          "[geom][surface_commands]")
{
    Run run;
    const EntityId line = run.add(LineEntity{.start = Vec3(0, 0, 0), .end = Vec3(4, 0, 0)});
    const EntityId circle =
        run.add(CircleEntity{.center = Vec3(10, 0, 0), .radius = 1.0, .normal = Vec3::UnitZ()});

    SECTION("Solid: the open line a surface, the circle a solid")
    {
        run.start(CommandName::Extrude, {line, circle});
        CHECK(run.prompt() == PromptId::SolidHeight);
        CHECK(run.options() == std::vector{OptionId::Direction, OptionId::Mode});
        run.type({"3"});
        REQUIRE(run.surfaces().size() == 1);
        CHECK(run.area() == Approx(12.0));
        CHECK(run.count(MessageId::SurfacesCreated) == 1);
        CHECK(run.count(MessageId::SolidsCreated) == 1);
        CHECK(run.drawing.find(line) == nullptr); // the sources go as for solids
        REQUIRE(run.edits.size() == 1);
        run.drawing.revert(run.edits.front());
        CHECK(run.surfaces().empty());
        CHECK(run.drawing.find(line) != nullptr);
    }
    SECTION("Surface: the circle a wall without caps")
    {
        run.start(CommandName::Extrude, {circle});
        run.type({"MO"});
        CHECK(run.prompt() == PromptId::CreationMode);
        CHECK(run.options() == std::vector{OptionId::ModeSolid, OptionId::ModeSurface});
        run.type({"SU"});
        CHECK(run.prompt() == PromptId::SolidHeight);
        run.type({"2"});
        REQUIRE(run.surfaces().size() == 1);
        CHECK(run.area() == Approx(4.0 * kPi));
        CHECK(run.count(MessageId::SurfacesCreated) == 1);
        CHECK(run.said(MessageId::SolidsCreated) == nullptr);
    }
    SECTION("Enter keeps the mode")
    {
        run.start(CommandName::Extrude, {circle});
        run.type({"MO"});
        run.enter();
        CHECK(run.prompt() == PromptId::SolidHeight);
        run.type({"2"});
        CHECK(run.surfaces().empty());
        CHECK(run.count(MessageId::SolidsCreated) == 1);
    }
}

TEST_CASE("REQ-027-03: EXTRUDE with Surface makes one surface per loop of a region",
          "[geom][surface_commands]")
{
    Run run;
    const EntityId region = run.add(squareWithHole());
    run.drawing.setKeepRegionSources(true);
    run.start(CommandName::Extrude, {region});
    run.type({"MO", "SU", "1"});
    CHECK(run.surfaces().size() == 2);
    CHECK(run.area() == Approx(40.0 + 4.0 * kPi));
    CHECK(run.drawing.find(region) != nullptr); // kept, as the drawing asks
}

TEST_CASE("REQ-027-03: REVOLVE makes surfaces, with Mode at the axis", "[geom][surface_commands]")
{
    Run run;
    const EntityId line = run.add(LineEntity{.start = Vec3(1, 0, 0), .end = Vec3(1, 2, 0)});
    run.start(CommandName::Revolve, {line});
    CHECK(run.prompt() == PromptId::AxisStart);
    CHECK(run.options() == std::vector{OptionId::Object, OptionId::AxisX, OptionId::AxisY,
                                       OptionId::AxisZ, OptionId::Mode});
    run.type({"MO", "SU"});
    run.point(Vec3(0, 0, 0));
    run.point(Vec3(0, 1, 0));
    CHECK(run.prompt() == PromptId::RevolveAngle);
    run.enter(); // a whole turn: a cylinder
    REQUIRE(run.surfaces().size() == 1);
    CHECK(run.area() == Approx(4.0 * kPi));
    CHECK(run.count(MessageId::SurfacesCreated) == 1);
}

TEST_CASE("REQ-027-04: EDGESURF takes four curves one by one and keeps them",
          "[geom][surface_commands]")
{
    Run run;
    const EntityId a = run.add(LineEntity{.start = Vec3(0, 0, 0), .end = Vec3(4, 0, 0)});
    const EntityId b = run.add(LineEntity{.start = Vec3(4, 0, 0), .end = Vec3(4, 4, 1)});
    const EntityId c = run.add(LineEntity{.start = Vec3(0, 4, 0), .end = Vec3(4, 4, 1)});
    const EntityId d = run.add(LineEntity{.start = Vec3(0, 4, 0), .end = Vec3(0, 0, 0)});
    const EntityId p = run.add(PointEntity{});

    SECTION("a surface of the four")
    {
        run.start(CommandName::EdgeSurf);
        CHECK(run.prompt() == PromptId::EdgeSurfCurve1);
        CHECK(run.session.inputKind() == InputKind::Pick);
        run.pick(p);
        CHECK(run.said(MessageId::NotACurve) != nullptr);
        run.pick(a);
        CHECK(run.prompt() == PromptId::EdgeSurfCurve2);
        run.pick(a);
        CHECK(run.prompt() == PromptId::EdgeSurfCurve2);
        run.pick(c);
        CHECK(run.prompt() == PromptId::EdgeSurfCurve3);
        run.pick(b);
        CHECK(run.prompt() == PromptId::EdgeSurfCurve4);
        run.pick(d);
        CHECK_FALSE(run.session.isActive());
        REQUIRE(run.surfaces().size() == 1);
        CHECK(run.count(MessageId::SurfacesCreated) == 1);
        CHECK(run.drawing.size() == 6); // the curves stay
        REQUIRE(run.edits.size() == 1);
        run.drawing.revert(run.edits.front());
        CHECK(run.surfaces().empty());
    }
    SECTION("a gap is refused with where it is")
    {
        const EntityId e = run.add(LineEntity{.start = Vec3(0, 5, 0), .end = Vec3(4, 4, 1)});
        run.start(CommandName::EdgeSurf);
        run.pick(a);
        run.pick(b);
        run.pick(e);
        run.pick(d);
        CHECK_FALSE(run.session.isActive());
        CHECK(run.surfaces().empty());
        const Message* gap = run.said(MessageId::EdgeSurfGap);
        REQUIRE(gap != nullptr);
        REQUIRE(gap->values.size() == 3);
        CHECK((Vec3(gap->values[0], gap->values[1], gap->values[2]) - Vec3(0, 5, 0)).norm() < 1e-9);
    }
    SECTION("four curves selected before")
    {
        run.start(CommandName::EdgeSurf, {a, b, c, d});
        CHECK_FALSE(run.session.isActive());
        CHECK(run.surfaces().size() == 1);
    }
    SECTION("Enter before four: not four curves")
    {
        run.start(CommandName::EdgeSurf);
        run.pick(a);
        run.enter();
        CHECK_FALSE(run.session.isActive());
        CHECK(run.said(MessageId::EdgeSurfCount) != nullptr);
    }
}

TEST_CASE("REQ-027-05: PLANESURF by two corners or of objects", "[geom][surface_commands]")
{
    Run run;
    SECTION("two corners in the work plane")
    {
        run.start(CommandName::PlaneSurf);
        CHECK(run.prompt() == PromptId::PlaneSurfFirstCorner);
        CHECK(run.options() == std::vector{OptionId::Object});
        run.point(Vec3(1, 1, 0));
        CHECK(run.prompt() == PromptId::PlaneSurfOtherCorner);
        run.point(Vec3(1, 5, 0));
        CHECK(run.said(MessageId::ZeroLength) != nullptr); // no width
        run.point(Vec3(-2, 3, 0));
        REQUIRE(run.surfaces().size() == 1);
        CHECK(run.area() == Approx(6.0));
        CHECK(run.count(MessageId::SurfacesCreated) == 1);
    }
    SECTION("Object: regions and closed planar curves; the sources go")
    {
        const EntityId region = run.add(squareWithHole());
        const EntityId circle =
            run.add(CircleEntity{.center = Vec3(20, 0, 0), .radius = 1.0, .normal = Vec3::UnitZ()});
        const EntityId line = run.add(LineEntity{.start = Vec3(0, 0, 0), .end = Vec3(1, 0, 0)});
        run.start(CommandName::PlaneSurf);
        run.type({"O"});
        CHECK(run.prompt() == PromptId::SelectObjects);
        run.select({region, circle, line});
        run.enter();
        CHECK(run.surfaces().size() == 2);
        CHECK(run.area() == Approx(100.0 - 4.0 * kPi + kPi));
        CHECK(run.count(MessageId::SurfacesCreated) == 2);
        CHECK(run.said(MessageId::ProfilesLeftOut) != nullptr); // the line
        CHECK(run.drawing.find(region) == nullptr);
        CHECK(run.drawing.find(circle) == nullptr);
        CHECK(run.drawing.find(line) != nullptr);
    }
}

TEST_CASE("REQ-027-06: EXTRACTFACES copies the faces clicked, the solid stays",
          "[geom][surface_commands]")
{
    Run run;
    const EntityId box = run.add(cube());
    const Ray top{.origin = Vec3(1, 1, 10), .direction = -Vec3::UnitZ()};
    const Ray front{.origin = Vec3(1, -10, 1), .direction = Vec3::UnitY()};
    const Ray bottom{.origin = Vec3(1, 1, -10), .direction = Vec3::UnitZ()};

    run.start(CommandName::ExtractFaces);
    CHECK(run.prompt() == PromptId::SelectFaces);
    CHECK(run.session.inputKind() == InputKind::Pick);
    run.pick(box, top);
    run.pick(box, front);
    run.pick(box, bottom);
    run.pick(box, bottom); // let go again
    CHECK_FALSE(run.session.preview(std::nullopt).ghosts.empty());
    run.enter();
    CHECK_FALSE(run.session.isActive());
    const auto surfaces = run.surfaces();
    REQUIRE(surfaces.size() == 1);
    CHECK(surfaceSummary(surfaces.front()).faces == 2);
    CHECK(run.area() == Approx(8.0));
    CHECK(run.count(MessageId::FacesExtracted) == 2);
    const auto* solid = std::get_if<SolidEntity>(&run.drawing.find(box)->shape);
    REQUIRE(solid != nullptr);
    CHECK(solidSummary(*solid).volume == Approx(8.0));
}

TEST_CASE("REQ-027-12: MESHSURFACE sets the options, each an undo step", "[geom][surface_commands]")
{
    Run run;
    auto made = extrudeSurface(
        SurfaceProfile{.pieces = {LineEntity{.start = Vec3(0, 0, 0), .end = Vec3(4, 0, 0)}},
                       .closed = false},
        Vec3(0, 0, 2), 1e-9);
    REQUIRE(made.has_value());
    const EntityId surface = run.add(*made);
    const EntityId line = run.add(LineEntity{.start = Vec3(0, 0, 0), .end = Vec3(1, 0, 0)});
    const auto mesh = [&] {
        return std::get<SurfaceEntity>(run.drawing.find(surface)->shape).mesh;
    };

    run.start(CommandName::MeshSurface);
    CHECK(run.prompt() == PromptId::SelectSurfaces);
    run.select({surface, line});
    run.enter();
    CHECK(run.count(MessageId::NotSurfacesSkipped) == 1);
    CHECK(run.prompt() == PromptId::MeshSurfaceOption);
    CHECK(run.options() == std::vector{OptionId::Size, OptionId::Element, OptionId::Method});
    run.type({"S", "-1"});
    CHECK(run.said(MessageId::BadSize) != nullptr);
    run.type({"0.5", "E", "Q", "M", "S"});
    CHECK(mesh() == SurfaceMeshOptions{.size = 0.5,
                                       .element = RegionElement::Quad,
                                       .method = RegionMethod::Structured});
    CHECK(run.count(MessageId::SurfaceMeshOptionsSet) == 1);
    run.type({"S", "A"});
    CHECK_FALSE(mesh().size.has_value());
    run.enter();
    CHECK_FALSE(run.session.isActive());
    REQUIRE(run.edits.size() == 4);
    for (auto it = run.edits.rbegin(); it != run.edits.rend(); ++it) {
        run.drawing.revert(*it);
    }
    CHECK(mesh() == SurfaceMeshOptions{});
}

TEST_CASE("REQ-027-13: MESHSOLID sets the mesh type", "[geom][surface_commands]")
{
    Run run;
    const EntityId box = run.add(cube());
    run.start(CommandName::MeshSolid, {box});
    run.type({"T"});
    CHECK(run.prompt() == PromptId::MeshSolidKind);
    CHECK(run.options() ==
          std::vector{OptionId::KindSweep, OptionId::KindSurface, OptionId::KindTetrahedra});
    run.type({"SU"});
    CHECK(std::get<SolidEntity>(run.drawing.find(box)->shape).mesh.kind == SolidMeshKind::Surface);
    run.type({"T", "SW"});
    CHECK(std::get<SolidEntity>(run.drawing.find(box)->shape).mesh.kind == SolidMeshKind::Sweep);
    // REQ-037-01
    run.type({"T", "T"});
    CHECK(std::get<SolidEntity>(run.drawing.find(box)->shape).mesh.kind ==
          SolidMeshKind::Tetrahedra);
    run.enter();
    CHECK(run.edits.size() == 3);
}
