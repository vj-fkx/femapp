#include <fem/geom/commands.hpp>
#include <fem/geom/drawing.hpp>
#include <fem/geom/modify.hpp>
#include <fem/geom/region.hpp>
#include <fem/geom/solid.hpp>
#include <fem/geom/sweep.hpp>

#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <numbers>
#include <optional>
#include <span>
#include <string_view>
#include <utility>
#include <vector>

// Feature 019b, T15 to T24 (design §5.2 to §5.5; REQ-019b-03 to 17, 20 to
// 22, 28, 29): the solid commands through the session.

namespace {

using fem::geom::CircleEntity;
using fem::geom::Color;
using fem::geom::CommandName;
using fem::geom::CommandSession;
using fem::geom::Drawing;
using fem::geom::DrawingEdit;
using fem::geom::Entity;
using fem::geom::EntityId;
using fem::geom::EntityShape;
using fem::geom::LineEntity;
using fem::geom::Message;
using fem::geom::MessageId;
using fem::geom::PointEntity;
using fem::geom::PolylineEntity;
using fem::geom::PromptId;
using fem::geom::RegionEntity;
using fem::geom::SolidEntity;
using fem::geom::Ucs;
using fem::geom::Vec3;
using fem::geom::VolumeProperties;

constexpr double kPi = std::numbers::pi;

// A UCS moved and tilted: the typed points are in it.
Ucs tilted()
{
    return {
        .origin = Vec3(1, 2, 3), .x = Vec3(1, 1, 0).normalized(), .y = Vec3(-1, 1, 1).normalized()};
}

struct Run
{
    Drawing drawing;
    CommandSession session{drawing};
    std::vector<Message> messages;
    std::vector<DrawingEdit> edits;

    EntityId add(EntityShape shape, std::optional<Color> color = std::nullopt)
    {
        const Entity entity{.id = drawing.nextId(),
                            .shape = std::move(shape),
                            .layer = drawing.currentLayer(),
                            .color = color};
        drawing.apply({.removed = {}, .added = {entity}});
        return entity.id;
    }
    void start(CommandName name, std::span<const EntityId> preselected = {})
    {
        session.start(name, preselected);
        drain();
    }
    // Each line typed in turn.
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
    void select(std::span<const EntityId> ids)
    {
        session.feedSelection(ids);
        drain();
    }
    void pick(EntityId id, const Vec3& p)
    {
        session.feedPick(id, {.origin = p + Vec3(0, 0, 10), .direction = -Vec3::UnitZ()});
        drain();
    }
    [[nodiscard]] const Message* said(MessageId id) const
    {
        const auto found =
            std::ranges::find_if(messages, [id](const Message& m) { return m.id == id; });
        return found == messages.end() ? nullptr : &*found;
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
    [[nodiscard]] int count(MessageId id) const
    {
        int n = 0;
        for (const Message& m : messages) {
            n += m.id == id ? std::max(m.count, 1) : 0;
        }
        return n;
    }
    [[nodiscard]] std::vector<SolidEntity> solids() const
    {
        std::vector<SolidEntity> out;
        for (const Entity& entity : drawing.entities()) {
            if (const auto* solid = std::get_if<SolidEntity>(&entity.shape)) {
                out.push_back(*solid);
            }
        }
        return out;
    }
    // The properties of the only solid, in the current UCS.
    [[nodiscard]] VolumeProperties only() const
    {
        const std::vector<SolidEntity> all = solids();
        REQUIRE(all.size() == 1);
        return volumeProperties(all, drawing.currentUcs());
    }
};

bool close(const Vec3& a, const Vec3& b, double tol = 1e-9)
{
    return (a - b).norm() <= tol;
}

// The box of the solid in the UCS is [min, max].
void checkBox(const VolumeProperties& p, const Vec3& min, const Vec3& max)
{
    CHECK(close(p.box.min, min, 1e-6));
    CHECK(close(p.box.max, max, 1e-6));
    const Vec3 side = max - min;
    CHECK(std::abs(p.volume - side.x() * side.y() * side.z()) < 1e-9);
}

// The only solid has this volume and centroid (in the UCS).
void checkMass(const VolumeProperties& p, double volume, const Vec3& centroid)
{
    CHECK(std::abs(p.volume - volume) < 1e-6 * volume);
    CHECK(close(p.centroid, centroid, 1e-6));
}

} // namespace

TEST_CASE("BOX takes its corners and height in the UCS", "[solid_commands]")
{
    Run run;
    run.drawing.setCurrentUcs(tilted());
    run.start(CommandName::Box);
    CHECK(run.prompt() == PromptId::FirstCorner);

    SECTION("two corners and a height")
    {
        run.type({"1,1", "4,3", "5"});
        checkBox(run.only(), Vec3(1, 1, 0), Vec3(4, 3, 5));
        CHECK(run.count(MessageId::SolidsCreated) == 1);
        REQUIRE(run.edits.size() == 1);
        CHECK(run.edits.front().added.size() == 1);
        CHECK(run.edits.front().added.front().layer == run.drawing.currentLayer());
        CHECK_FALSE(run.session.isActive());
    }
    SECTION("the other corner and the height on the negative sides")
    {
        run.type({"1,1", "-1,-2", "-2"});
        checkBox(run.only(), Vec3(-1, -2, -2), Vec3(1, 1, 0));
    }
    SECTION("a height given by a point, along the normal")
    {
        run.type({"1,1", "4,3", "9,-9,7"});
        checkBox(run.only(), Vec3(1, 1, 0), Vec3(4, 3, 7));
    }
    SECTION("a base off the plane keeps its height")
    {
        run.type({"0,0,2", "2,2", "3"});
        checkBox(run.only(), Vec3(0, 0, 2), Vec3(2, 2, 5));
    }
    SECTION("the centre of the base")
    {
        run.type({"C"});
        CHECK(run.prompt() == PromptId::CenterPoint);
        run.type({"2,2", "3,4", "2"});
        checkBox(run.only(), Vec3(1, 0, 0), Vec3(3, 4, 2));
    }
    SECTION("a cube by a number and by a point")
    {
        run.type({"0,0", "C"});
        CHECK(run.prompt() == PromptId::SideLength);
        SECTION("number")
        {
            run.type({"3"});
            checkBox(run.only(), Vec3(0, 0, 0), Vec3(3, 3, 3));
        }
        SECTION("point")
        {
            run.type({"3,4"});
            checkBox(run.only(), Vec3(0, 0, 0), Vec3(5, 5, 5));
        }
    }
    SECTION("the length and the width")
    {
        run.type({"0,0", "L", "4"});
        CHECK(run.prompt() == PromptId::SideWidth);
        run.type({"-2", "3"});
        checkBox(run.only(), Vec3(0, -2, 0), Vec3(4, 0, 3));
    }
    SECTION("the height by two points")
    {
        run.type({"0,0", "2,2", "2P"});
        CHECK(run.prompt() == PromptId::FirstPoint);
        run.type({"5,5,5", "5,5,-1"});
        checkBox(run.only(), Vec3(0, 0, 0), Vec3(2, 2, 6));
    }
    SECTION("a measure of zero asks again")
    {
        run.type({"0,0", "0,5"});
        CHECK(run.count(MessageId::ZeroLength) == 1);
        CHECK(run.prompt() == PromptId::OtherCorner);
        run.type({"2,5", "0"});
        CHECK(run.count(MessageId::ZeroLength) == 2);
        CHECK(run.prompt() == PromptId::SolidHeight);
        run.type({"1"});
        checkBox(run.only(), Vec3(0, 0, 0), Vec3(2, 5, 1));
    }
    SECTION("a length of zero asks again")
    {
        run.type({"0,0", "L", "0"});
        CHECK(run.count(MessageId::ZeroLength) == 1);
        CHECK(run.prompt() == PromptId::SideLength);
        CHECK(run.solids().empty());
    }
}

TEST_CASE("BOX shows its base and then its edges", "[solid_commands]")
{
    Run run;
    run.start(CommandName::Box);
    run.type({"0,0"});
    CHECK(run.session.preview(Vec3(2, 3, 0)).ghosts.size() == 4);
    run.type({"2,3"});
    CHECK(run.session.preview(Vec3(0, 0, 4)).ghosts.size() == 12);
    CHECK(run.session.preview(Vec3(0, 0, 0)).ghosts.empty()); // no height
}

TEST_CASE("WEDGE slopes down from the first corner along x", "[solid_commands]")
{
    Run run;
    run.drawing.setCurrentUcs(tilted());
    run.start(CommandName::Wedge);
    run.type({"0,0", "4,2", "3"});
    const VolumeProperties p = run.only();
    CHECK(std::abs(p.volume - 12.0) < 1e-9);
    // The triangle of the side has its high side at x = 0.
    CHECK(close(p.centroid, Vec3(4.0 / 3.0, 1.0, 1.0), 1e-9));
    CHECK(close(p.box.max, Vec3(4, 2, 3), 1e-6));
    CHECK(run.edits.size() == 1);
}

TEST_CASE("CYLINDER takes a radius and a height or an axis", "[solid_commands]")
{
    Run run;
    run.drawing.setCurrentUcs(tilted());
    run.start(CommandName::Cylinder);
    CHECK(run.prompt() == PromptId::CenterPoint);
    run.type({"1,1"});
    CHECK(run.prompt() == PromptId::Radius);

    SECTION("a radius and a height")
    {
        run.type({"2", "5"});
        checkMass(run.only(), kPi * 4.0 * 5.0, Vec3(1, 1, 2.5));
        CHECK(run.count(MessageId::SolidsCreated) == 1);
        CHECK(run.edits.size() == 1);
    }
    SECTION("a diameter, a radius by a point, a negative height")
    {
        SECTION("diameter")
        {
            run.type({"D", "4", "3"});
            checkMass(run.only(), kPi * 4.0 * 3.0, Vec3(1, 1, 1.5));
        }
        SECTION("point")
        {
            run.type({"4,5", "-2"});
            checkMass(run.only(), kPi * 25.0 * 2.0, Vec3(1, 1, -1));
        }
    }
    SECTION("the height by two points")
    {
        run.type({"1", "2P", "7,7,7", "7,7,3"});
        checkMass(run.only(), kPi * 4.0, Vec3(1, 1, 2));
    }
    SECTION("the axis endpoint, off the normal")
    {
        run.type({"1", "A"});
        CHECK(run.prompt() == PromptId::AxisEndpoint);
        run.type({"4,1,4"});
        checkMass(run.only(), kPi * 5.0, Vec3(2.5, 1, 2));
    }
    SECTION("a radius or a height of zero asks again")
    {
        run.type({"0"});
        CHECK(run.count(MessageId::ZeroLength) == 1);
        CHECK(run.prompt() == PromptId::Radius);
        run.type({"1", "0"});
        CHECK(run.count(MessageId::ZeroLength) == 2);
        CHECK(run.prompt() == PromptId::SolidHeight);
        run.type({"A", "1,1"});
        CHECK(run.count(MessageId::ZeroLength) == 3);
        CHECK(run.solids().empty());
    }
}

TEST_CASE("CONE makes a cone or a frustum", "[solid_commands]")
{
    Run run;
    run.drawing.setCurrentUcs(tilted());
    run.start(CommandName::Cone);
    run.type({"0,0", "3"});
    REQUIRE(run.session.prompt().options.size() == 3);

    SECTION("a cone")
    {
        run.type({"4"});
        checkMass(run.only(), kPi * 9.0 * 4.0 / 3.0, Vec3(0, 0, 1));
    }
    SECTION("a frustum by the top radius")
    {
        run.type({"T"});
        CHECK(run.prompt() == PromptId::TopRadius);
        run.type({"1"});
        CHECK(run.prompt() == PromptId::SolidHeight);
        run.type({"4"});
        checkMass(run.only(), kPi * 4.0 / 3.0 * 13.0, Vec3(0, 0, 18.0 / 13.0));
    }
    SECTION("upside down by the axis endpoint")
    {
        run.type({"A", "0,0,-4"});
        checkMass(run.only(), kPi * 9.0 * 4.0 / 3.0, Vec3(0, 0, -1));
    }
}

TEST_CASE("SPHERE takes a radius or a diameter", "[solid_commands]")
{
    Run run;
    run.drawing.setCurrentUcs(tilted());
    run.start(CommandName::Sphere);
    run.type({"1,2,3"});
    SECTION("radius")
    {
        run.type({"2"});
        checkMass(run.only(), kPi * 32.0 / 3.0, Vec3(1, 2, 3));
    }
    SECTION("diameter")
    {
        run.type({"D", "6"});
        checkMass(run.only(), kPi * 36.0, Vec3(1, 2, 3));
    }
    SECTION("zero")
    {
        run.type({"0"});
        CHECK(run.count(MessageId::ZeroLength) == 1);
        CHECK(run.prompt() == PromptId::Radius);
    }
}

TEST_CASE("TORUS takes the radius and the tube", "[solid_commands]")
{
    Run run;
    run.drawing.setCurrentUcs(tilted());
    run.start(CommandName::Torus);
    run.type({"0,0"});
    SECTION("two radii")
    {
        run.type({"5"});
        CHECK(run.prompt() == PromptId::TubeRadius);
        run.type({"1"});
        checkMass(run.only(), 2.0 * kPi * kPi * 5.0, Vec3(0, 0, 0));
    }
    SECTION("diameters and a point on the tube")
    {
        run.type({"D", "10"});
        SECTION("point")
        {
            run.type({"5,0,1"});
            checkMass(run.only(), 2.0 * kPi * kPi * 5.0, Vec3(0, 0, 0));
        }
        SECTION("diameter")
        {
            run.type({"D", "2"});
            checkMass(run.only(), 2.0 * kPi * kPi * 5.0, Vec3(0, 0, 0));
        }
    }
    SECTION("a tube too large asks again")
    {
        run.type({"2", "3"});
        CHECK(run.count(MessageId::TubeTooLarge) == 1);
        CHECK(run.prompt() == PromptId::TubeRadius);
        CHECK(run.solids().empty());
        run.type({"1"});
        checkMass(run.only(), 2.0 * kPi * kPi * 2.0, Vec3(0, 0, 0));
    }
}

namespace {

PolylineEntity rectangle(double x0, double y0, double x1, double y1)
{
    return {.vertices = {Vec3(x0, y0, 0), Vec3(x1, y0, 0), Vec3(x1, y1, 0), Vec3(x0, y1, 0)},
            .closed = true};
}

// The reasons of ProfilesLeftOut.
std::vector<double> leftOut(const Run& run)
{
    const Message* m = run.said(MessageId::ProfilesLeftOut);
    return m != nullptr ? m->values : std::vector<double>{};
}

} // namespace

TEST_CASE("EXTRUDE pushes each profile along its normal", "[solid_commands]")
{
    constexpr Color kRed{.r = 255, .g = 0, .b = 0};
    Run run;
    const EntityId circle = run.add(CircleEntity{.center = Vec3::Zero(), .radius = 1.0}, kRed);
    const std::vector<EntityId> one{circle};

    SECTION("by a height, the profile erased in the same step")
    {
        run.start(CommandName::Extrude, one);
        CHECK(run.prompt() == PromptId::SolidHeight);
        run.type({"3"});
        checkMass(run.only(), 3.0 * kPi, Vec3(0, 0, 1.5));
        CHECK(run.drawing.find(circle) == nullptr);
        REQUIRE(run.edits.size() == 1);
        CHECK(run.edits.front().removed.size() == 1);
        REQUIRE(run.edits.front().added.size() == 1);
        CHECK(run.edits.front().added.front().color == kRed);
        CHECK(run.count(MessageId::SolidsCreated) == 1);
        CHECK(run.said(MessageId::ProfilesLeftOut) == nullptr);
    }
    SECTION("by a negative height and by a point")
    {
        run.start(CommandName::Extrude);
        CHECK(run.prompt() == PromptId::SelectObjects);
        run.select(one);
        run.enter();
        SECTION("negative")
        {
            run.type({"-2"});
            checkMass(run.only(), 2.0 * kPi, Vec3(0, 0, -1));
        }
        SECTION("point")
        {
            run.type({"5,5,4"});
            checkMass(run.only(), 4.0 * kPi, Vec3(0, 0, 2));
        }
        SECTION("zero asks again")
        {
            run.type({"0"});
            CHECK(run.count(MessageId::ZeroLength) == 1);
            CHECK(run.prompt() == PromptId::SolidHeight);
        }
    }
    SECTION("by a direction")
    {
        run.start(CommandName::Extrude, one);
        run.type({"D", "1,1,1", "1,2,3"});
        checkMass(run.only(), 2.0 * kPi, Vec3(0, 0.5, 1));
    }
    SECTION("in a tilted UCS, along its z")
    {
        run.drawing.setCurrentUcs(tilted());
        run.start(CommandName::Circle);
        run.type({"0,0", "1"});
        const std::vector<EntityId> made{run.drawing.entities().back().id};
        run.start(CommandName::Extrude, made);
        run.type({"2"});
        checkMass(run.only(), 2.0 * kPi, Vec3(0, 0, 1));
    }
    SECTION("the profile kept by the drawing or by an assignment")
    {
        SECTION("drawing")
        {
            run.drawing.setKeepRegionSources(true);
            run.start(CommandName::Extrude, one);
            run.type({"1"});
            CHECK(run.count(MessageId::RegionSourcesKept) == 0);
        }
        SECTION("assignment")
        {
            run.session.setKeepEntity([circle](EntityId id) { return id == circle; });
            run.start(CommandName::Extrude, one);
            run.type({"1"});
            CHECK(run.count(MessageId::RegionSourcesKept) == 1);
        }
        CHECK(run.drawing.find(circle) != nullptr);
        CHECK(run.solids().size() == 1);
        REQUIRE(run.edits.size() == 1);
        CHECK(run.edits.front().removed.empty());
    }
}

TEST_CASE("EXTRUDE leaves out what is not a profile and counts it", "[solid_commands]")
{
    Run run;
    const std::vector<EntityId> ids{
        run.add(CircleEntity{.center = Vec3::Zero(), .radius = 1.0}),
        run.add(rectangle(3, 0, 5, 1)),
        run.add(LineEntity{.start = Vec3::Zero(), .end = Vec3(1, 0, 0)}),
        run.add(
            PolylineEntity{.vertices = {Vec3(0, 0, 0), Vec3(3, 1, 0), Vec3(3, 0, 0), Vec3(0, 2, 0)},
                           .closed = true}),
        run.add(PointEntity{.position = Vec3::Zero()}),
        run.add(CircleEntity{.center = Vec3(9, 0, 0), .radius = 1.0, .normal = Vec3::UnitX()}),
    };

    SECTION("by a height")
    {
        run.start(CommandName::Extrude, ids);
        run.type({"1"});
        CHECK(run.solids().size() == 3);
        // REQ-027-03: the open line makes a surface, and goes as a profile.
        CHECK(leftOut(run) == std::vector<double>{0, 0, 1, 1, 0, 0, 0, 0});
        CHECK(run.count(MessageId::SolidsCreated) == 3);
        CHECK(run.count(MessageId::SurfacesCreated) == 1);
        CHECK(run.drawing.find(ids[2]) == nullptr);
    }
    SECTION("by a direction in the plane of some")
    {
        run.start(CommandName::Extrude, ids);
        run.type({"D", "0,0", "2,0"});
        REQUIRE(run.solids().size() == 1); // the circle across x
        // The line along x too: a direction in its plane.
        CHECK(leftOut(run) == std::vector<double>{0, 0, 1, 1, 3, 0, 0, 0});
        CHECK(run.drawing.find(ids[0]) != nullptr);
        CHECK(run.drawing.find(ids[2]) != nullptr);
        CHECK(run.drawing.find(ids[5]) == nullptr);
    }
    SECTION("nothing to extrude")
    {
        const std::vector<EntityId> point{ids[4]};
        run.start(CommandName::Extrude, point);
        CHECK_FALSE(run.session.isActive());
        CHECK(leftOut(run) == std::vector<double>{0, 0, 0, 1, 0, 0, 0, 0});
        CHECK(run.edits.empty());
    }
}

TEST_CASE("EXTRUDE of a region gives its holes to the solid", "[solid_commands]")
{
    Run run;
    const std::vector<EntityId> circles{
        run.add(CircleEntity{.center = Vec3::Zero(), .radius = 2.0}),
        run.add(CircleEntity{.center = Vec3::Zero(), .radius = 1.0}),
    };
    run.start(CommandName::Region, circles);
    REQUIRE(run.drawing.entities().size() == 1);
    const std::vector<EntityId> region{run.drawing.entities().front().id};
    run.start(CommandName::Extrude, region);
    run.type({"2"});
    checkMass(run.only(), 6.0 * kPi, Vec3(0, 0, 1));
    CHECK(run.drawing.entities().size() == 1);
}

TEST_CASE("REVOLVE turns each profile about an axis", "[solid_commands]")
{
    Run run;
    const EntityId profile = run.add(rectangle(1, 0, 2, 1));
    const std::vector<EntityId> one{profile};
    run.start(CommandName::Revolve, one);
    CHECK(run.prompt() == PromptId::AxisStart);

    SECTION("about two points, all the way round")
    {
        run.type({"0,0", "0,1"});
        CHECK(run.prompt() == PromptId::RevolveAngle);
        run.enter();
        checkMass(run.only(), 3.0 * kPi, Vec3(0, 0.5, 0));
        CHECK(run.drawing.find(profile) == nullptr);
        CHECK(run.edits.size() == 1);
    }
    SECTION("a quarter turn, by the right hand")
    {
        run.type({"0,0", "0,1", "90"});
        const VolumeProperties p = run.only();
        CHECK(std::abs(p.volume - 0.75 * kPi) < 1e-9);
        CHECK(p.centroid.x() > 0.5);
        CHECK(p.centroid.z() < -0.5); // +x turns to -z about +y
    }
    SECTION("about the Y of the UCS")
    {
        run.type({"Y"});
        run.enter();
        checkMass(run.only(), 3.0 * kPi, Vec3(0, 0.5, 0));
    }
    SECTION("about a line")
    {
        const EntityId line = run.add(LineEntity{.start = Vec3(0, -1, 0), .end = Vec3(0, 5, 0)});
        run.type({"O"});
        CHECK(run.prompt() == PromptId::AxisObject);
        run.pick(line, Vec3(0, 2, 0));
        run.type({"-90"});
        const VolumeProperties p = run.only();
        CHECK(std::abs(p.volume - 0.75 * kPi) < 1e-9);
        CHECK(p.centroid.z() > 0.5);
        CHECK(run.drawing.find(line) != nullptr);
    }
    SECTION("an angle of zero asks again")
    {
        run.type({"0,0", "0,1", "0"});
        CHECK(run.count(MessageId::ZeroLength) == 1);
        CHECK(run.prompt() == PromptId::RevolveAngle);
    }
    SECTION("an axis across the profile or out of its plane")
    {
        SECTION("across")
        {
            run.type({"1.5,0", "1.5,1"});
            run.enter();
            CHECK(leftOut(run) == std::vector<double>{0, 0, 0, 0, 0, 0, 1, 0});
        }
        SECTION("out of the plane")
        {
            run.type({"Z"});
            run.enter();
            CHECK(leftOut(run) == std::vector<double>{0, 0, 0, 0, 0, 1, 0, 0});
        }
        CHECK(run.solids().empty());
        CHECK(run.drawing.find(profile) != nullptr);
        CHECK(run.edits.empty());
        REQUIRE(run.said(MessageId::SolidsCreated) != nullptr);
        CHECK(run.said(MessageId::SolidsCreated)->count == 0);
    }
}

namespace {

SolidEntity block(const Vec3& corner, const Vec3& size)
{
    auto solid = fem::geom::makeBox(fem::geom::WorkPlane{}, corner, size, 1e-9);
    REQUIRE(solid.has_value());
    return *solid;
}

} // namespace

TEST_CASE("UNION, SUBTRACT and INTERSECT take solids", "[solid_commands]")
{
    constexpr Color kBlue{.r = 0, .g = 0, .b = 255};
    Run run;
    const EntityId a = run.add(block(Vec3(0, 0, 0), Vec3(2, 2, 2)), kBlue);
    const EntityId b = run.add(block(Vec3(1, 0, 0), Vec3(2, 2, 2)));
    const std::vector<EntityId> both{a, b};

    SECTION("union")
    {
        run.start(CommandName::Union, both);
        checkMass(run.only(), 12.0, Vec3(1.5, 1, 1));
        REQUIRE(run.edits.size() == 1);
        CHECK(run.edits.front().removed.size() == 2);
        REQUIRE(run.edits.front().added.size() == 1);
        CHECK(run.edits.front().added.front().color == kBlue);
    }
    SECTION("subtract")
    {
        const std::vector<EntityId> first{a};
        const std::vector<EntityId> second{b};
        run.start(CommandName::Subtract, first);
        CHECK(run.prompt() == PromptId::SelectRegionsToSubtract);
        run.select(second);
        run.enter();
        checkMass(run.only(), 4.0, Vec3(0.5, 1, 1));
        CHECK(run.edits.size() == 1);
    }
    SECTION("intersect, with a line left out")
    {
        const EntityId line = run.add(LineEntity{.start = Vec3::Zero(), .end = Vec3(1, 1, 1)});
        const std::vector<EntityId> three{a, b, line};
        run.start(CommandName::Intersect, three);
        checkMass(run.only(), 4.0, Vec3(1.5, 1, 1));
        CHECK(run.count(MessageId::NotSolidsSkipped) == 1);
        CHECK(run.drawing.find(line) != nullptr);
    }
    SECTION("an empty intersection removes the solids")
    {
        const EntityId away = run.add(block(Vec3(9, 9, 9), Vec3(1, 1, 1)));
        const std::vector<EntityId> apart{a, away};
        run.start(CommandName::Intersect, apart);
        CHECK(run.count(MessageId::SolidBooleanEmpty) == 1);
        CHECK(run.drawing.find(a) == nullptr);
        CHECK(run.drawing.find(away) == nullptr);
        CHECK(run.solids().size() == 1);
        CHECK(run.edits.size() == 1);
    }
    SECTION("regions and solids together are refused")
    {
        const std::vector<EntityId> circle{
            run.add(CircleEntity{.center = Vec3(5, 5, 0), .radius = 1.0})};
        run.start(CommandName::Region, circle);
        run.edits.clear();
        const std::size_t before = run.drawing.entities().size();
        const EntityId region = run.drawing.entities().back().id;
        SECTION("union")
        {
            const std::vector<EntityId> mixed{a, region};
            run.start(CommandName::Union, mixed);
        }
        SECTION("subtract")
        {
            const std::vector<EntityId> first{a};
            const std::vector<EntityId> second{region};
            run.start(CommandName::Subtract, first);
            run.select(second);
            run.enter();
        }
        CHECK(run.count(MessageId::MixedBoolean) == 1);
        CHECK(run.drawing.entities().size() == before);
        CHECK(run.edits.empty());
    }
}

TEST_CASE("SLICE cuts the solids by a plane", "[solid_commands]")
{
    Run run;
    const EntityId bar = run.add(block(Vec3(0, 0, 0), Vec3(4, 2, 2)));
    const EntityId cube = run.add(block(Vec3(10, 10, 10), Vec3(1, 1, 1)));
    const EntityId line = run.add(LineEntity{.start = Vec3::Zero(), .end = Vec3(1, 1, 1)});
    const std::vector<EntityId> chosen{bar, cube, line};
    run.start(CommandName::Slice, chosen);
    CHECK(run.count(MessageId::NotSolidsSkipped) == 1);
    CHECK(run.prompt() == PromptId::SliceStart);

    // The volumes of the solids in the drawing, sorted.
    const auto volumes = [&run] {
        std::vector<double> out;
        for (const SolidEntity& solid : run.solids()) {
            out.push_back(fem::geom::solidSummary(solid).volume);
        }
        std::ranges::sort(out);
        return out;
    };
    const auto check = [&](std::vector<double> expected) {
        const std::vector<double> got = volumes();
        REQUIRE(got.size() == expected.size());
        for (std::size_t i = 0; i < got.size(); ++i) {
            CHECK(std::abs(got[i] - expected[i]) < 1e-6);
        }
    };

    SECTION("by three points, one side")
    {
        run.type({"2,0,0", "2,1,0"});
        CHECK(run.prompt() == PromptId::ThirdPoint);
        run.type({"2,0,1"});
        CHECK(run.prompt() == PromptId::SliceSide);
        run.type({"3,1,1"});
        check({1.0, 8.0});
        CHECK(run.count(MessageId::SolidsSliced) == 1);
        CHECK(run.count(MessageId::SolidsNotSliced) == 1);
        CHECK(run.drawing.find(bar) == nullptr);
        CHECK(run.drawing.find(cube) != nullptr);
        CHECK(run.edits.size() == 1);
    }
    SECTION("both sides")
    {
        run.type({"3", "2,0,0", "2,1,0", "2,0,1", "B"});
        check({1.0, 8.0, 8.0});
    }
    SECTION("the YZ, ZX and XY of the UCS")
    {
        SECTION("YZ")
        {
            run.type({"YZ"});
            CHECK(run.prompt() == PromptId::SlicePlanePoint);
            run.type({"1,0,0", "0,0,0"});
            check({1.0, 4.0});
        }
        SECTION("ZX")
        {
            run.type({"ZX", "0,1,0", "B"});
            check({1.0, 8.0, 8.0});
        }
        SECTION("XY by its origin only touches")
        {
            run.type({"XY"});
            run.enter();
            run.type({"B"});
            check({1.0, 16.0});
            CHECK(run.count(MessageId::SolidsNotSliced) == 2);
            CHECK(run.edits.empty());
        }
    }
    SECTION("the plane of an object")
    {
        const EntityId circle =
            run.add(CircleEntity{.center = Vec3(3, 1, 1), .radius = 0.5, .normal = Vec3::UnitX()});
        run.type({"O"});
        CHECK(run.prompt() == PromptId::SliceObject);
        run.pick(line, Vec3::Zero());
        CHECK(run.count(MessageId::NotPlanar) == 1);
        CHECK(run.prompt() == PromptId::SliceObject);
        run.pick(circle, Vec3(3, 1, 1));
        run.type({"0,0,0"});
        check({1.0, 12.0});
    }
    SECTION("points on a line or on the plane are asked again")
    {
        run.type({"0,0,0", "1,0,0", "2,0,0"});
        CHECK(run.count(MessageId::Collinear) == 1);
        CHECK(run.prompt() == PromptId::ThirdPoint);
        run.type({"0,1,0", "5,5,0"});
        CHECK(run.count(MessageId::InvalidInput) == 1);
        CHECK(run.prompt() == PromptId::SliceSide);
    }
}

namespace {

// A click from above at (x, y).
fem::geom::Ray downAt(double x, double y)
{
    return {.origin = Vec3(x, y, 10), .direction = -Vec3::UnitZ()};
}

} // namespace

TEST_CASE("FILLETEDGE rounds the edges picked", "[solid_commands]")
{
    Run run;
    const EntityId bar = run.add(block(Vec3(0, 0, 0), Vec3(4, 2, 2)));
    run.start(CommandName::FilletEdge);
    CHECK(run.prompt() == PromptId::SelectEdge);
    CHECK(run.session.inputKind() == fem::geom::InputKind::Pick);

    SECTION("one edge, the one in front of the ray")
    {
        run.type({"R"});
        CHECK(run.prompt() == PromptId::FilletRadius);
        run.type({"0.5"});
        CHECK(run.drawing.solidSettings().filletRadius == 0.5);
        run.session.feedPick(bar, downAt(2, 0.1));
        run.drain();
        REQUIRE(run.session.pickedEdges().size() == 1);
        const auto* top = std::get_if<LineEntity>(&run.session.pickedEdges().front());
        REQUIRE(top != nullptr);
        CHECK(std::abs(top->start.z() - 2.0) < 1e-12); // not the bottom edge behind it
        run.session.feedPick(bar, downAt(3, 0.1));     // the same edge again
        CHECK(run.session.pickedEdges().size() == 1);
        run.enter();
        CHECK(std::abs(run.only().volume - (16.0 - 0.25 * (1.0 - kPi / 4.0) * 4.0)) < 1e-6);
        CHECK(run.count(MessageId::EdgesFilleted) == 1);
        REQUIRE(run.edits.size() == 1);
        REQUIRE(run.edits.front().added.size() == 1);
        CHECK(run.edits.front().added.front().id == bar);
        CHECK(run.session.pickedEdges().empty());
    }
    SECTION("edges of two solids in one step")
    {
        const EntityId other = run.add(block(Vec3(10, 0, 0), Vec3(2, 2, 2)));
        run.session.feedPick(bar, downAt(2, 0.1));
        run.session.feedPick(other, downAt(11, 0.1));
        run.drain();
        run.enter();
        CHECK(run.count(MessageId::EdgesFilleted) == 2);
        REQUIRE(run.edits.size() == 1);
        CHECK(run.edits.front().added.size() == 2);
        for (const SolidEntity& solid : run.solids()) {
            CHECK(fem::geom::solidSummary(solid).faces == 7);
        }
    }
    SECTION("a radius too large leaves the solid as it was")
    {
        run.type({"R", "5"});
        run.session.feedPick(bar, downAt(2, 0.1));
        run.enter();
        CHECK(run.count(MessageId::TooLarge) == 1);
        CHECK(run.edits.empty());
        CHECK(std::abs(run.only().volume - 16.0) < 1e-9);
    }
    SECTION("a radius of zero is asked again; Enter keeps it")
    {
        run.type({"R", "0"});
        CHECK(run.count(MessageId::ZeroLength) == 1);
        CHECK(run.prompt() == PromptId::FilletRadius);
        run.enter();
        CHECK(run.prompt() == PromptId::SelectEdge);
        CHECK(run.drawing.solidSettings().filletRadius == 1.0);
    }
    SECTION("only solids")
    {
        const EntityId line = run.add(LineEntity{.start = Vec3::Zero(), .end = Vec3(1, 1, 0)});
        run.session.feedPick(line, downAt(0.5, 0.5));
        run.drain();
        CHECK(run.count(MessageId::NotSolidsSkipped) == 1);
        CHECK(run.session.pickedEdges().empty());
    }
}

TEST_CASE("FILLETEDGE Chain takes the tangent edges", "[solid_commands]")
{
    Run run;
    const PolylineEntity slot{
        .vertices = {Vec3(0, 0, 0), Vec3(4, 0, 0), Vec3(4, 2, 0), Vec3(0, 2, 0)},
        .closed = true,
        .bulges = {0.0, 1.0, 0.0, 1.0}};
    const auto profile = fem::geom::profileOf(slot, 1e-9);
    REQUIRE(profile.has_value());
    const auto solid = fem::geom::extrude(*profile, Vec3(0, 0, 2), 1e-9);
    REQUIRE(solid.has_value());
    const EntityId id = run.add(*solid);
    const double before = fem::geom::solidSummary(*solid).volume;

    run.start(CommandName::FilletEdge);
    run.type({"C"});
    CHECK(run.prompt() == PromptId::SelectEdgeChain);
    run.type({"R", "0.25"});
    run.session.feedPick(id, downAt(2, 0.05));
    CHECK(run.session.pickedEdges().size() == 4);
    run.type({"E"});
    CHECK(run.prompt() == PromptId::SelectEdge);
    run.enter();
    CHECK(run.count(MessageId::EdgesFilleted) == 4);
    CHECK(run.only().volume < before - 0.1);
}

TEST_CASE("CHAMFEREDGE cuts off the edges picked", "[solid_commands]")
{
    Run run;
    const EntityId bar = run.add(block(Vec3(0, 0, 0), Vec3(4, 2, 2)));
    run.start(CommandName::ChamferEdge);
    REQUIRE(run.session.prompt().options.size() == 2);
    CHECK(run.session.prompt().options[1] == fem::geom::OptionId::Distance);
    run.type({"D"});
    CHECK(run.prompt() == PromptId::ChamferFirst);
    run.type({"0.5"});
    CHECK(run.prompt() == PromptId::ChamferSecond);
    SECTION("even, the second as the first")
    {
        run.enter();
        run.session.feedPick(bar, downAt(2, 0.1));
        run.enter();
        CHECK(std::abs(run.only().volume - 15.5) < 1e-9);
        CHECK(run.drawing.solidSettings().chamferSecond == 0.5);
    }
    SECTION("uneven")
    {
        run.type({"1"});
        run.session.feedPick(bar, downAt(2, 0.1));
        run.enter();
        CHECK(std::abs(run.only().volume - 15.0) < 1e-9);
        CHECK(run.drawing.solidSettings().chamferFirst == 0.5);
        CHECK(run.drawing.solidSettings().chamferSecond == 1.0);
    }
    CHECK(run.count(MessageId::EdgesChamfered) == 1);
    CHECK(run.edits.size() == 1);
}

TEST_CASE("MASSPROP reports solids in the UCS", "[solid_commands]")
{
    Run run;
    const EntityId bar = run.add(block(Vec3(0, 0, 0), Vec3(4, 2, 2)));
    const std::vector<EntityId> one{bar};
    const auto values = [&run]() -> std::vector<double> {
        const Message* m = run.said(MessageId::SolidMassProperties);
        REQUIRE(m != nullptr);
        REQUIRE(m->values.size() == 33);
        return m->values;
    };

    SECTION("one block in the WCS")
    {
        run.start(CommandName::MassProp, one);
        const std::vector<double> v = values();
        CHECK(std::abs(v[0] - 16.0) < 1e-9);         // mass
        CHECK(std::abs(v[1] - 16.0) < 1e-9);         // volume
        CHECK(std::abs(v[2] - 40.0) < 1e-9);         // surface
        CHECK(std::abs(v[6] - 4.0) < 1e-6);          // box max x
        CHECK(std::abs(v[9] - 2.0) < 1e-9);          // centroid x
        CHECK(std::abs(v[12] - 128.0 / 3.0) < 1e-9); // Ixx about the origin
        CHECK(std::abs(v[15] - 32.0) < 1e-9);        // product XY
        CHECK(run.edits.empty());
    }
    SECTION("in a UCS at the centroid")
    {
        run.drawing.setCurrentUcs(
            {.origin = Vec3(2, 1, 1), .x = Vec3::UnitX(), .y = Vec3::UnitY()});
        run.start(CommandName::MassProp, one);
        const std::vector<double> v = values();
        CHECK(std::abs(v[9]) < 1e-9);
        CHECK(std::abs(v[12] - 32.0 / 3.0) < 1e-9);
        CHECK(std::abs(v[15]) < 1e-9);
        CHECK(std::abs(v[21] - 80.0 / 3.0) < 1e-9); // the largest about z: 16 (16 + 4) / 12
    }
    SECTION("two solids together")
    {
        const std::vector<EntityId> two{bar, run.add(block(Vec3(9, 0, 0), Vec3(1, 1, 1)))};
        run.start(CommandName::MassProp, two);
        CHECK(std::abs(values()[1] - 17.0) < 1e-9);
    }
    SECTION("regions and solids together are refused")
    {
        const std::vector<EntityId> circle{
            run.add(CircleEntity{.center = Vec3(5, 5, 0), .radius = 1.0})};
        run.start(CommandName::Region, circle);
        const std::vector<EntityId> mixed{bar, run.drawing.entities().back().id};
        run.start(CommandName::MassProp, mixed);
        CHECK(run.count(MessageId::MixedBoolean) == 1);
        CHECK(run.said(MessageId::SolidMassProperties) == nullptr);
        CHECK(run.said(MessageId::MassProperties) == nullptr);
    }
}

TEST_CASE("the edit commands take a solid", "[solid_commands]")
{
    // REQ-019b-21: a cylinder of radius 1 from (2, 0, 0) to (2, 0, 4).
    Run run;
    const auto cylinder =
        fem::geom::makeCylinder(Vec3(2, 0, 0), Vec3(2, 0, 4), 1.0, Vec3::UnitX(), 1e-9);
    REQUIRE(cylinder.has_value());
    const EntityId id = run.add(*cylinder);
    const std::vector<EntityId> one{id};
    const double volume = 4.0 * kPi;

    SECTION("MOVE")
    {
        run.start(CommandName::Move, one);
        run.type({"0,0,0", "10,5,1"});
        checkMass(run.only(), volume, Vec3(12, 5, 3));
        CHECK(run.drawing.find(id) != nullptr);
    }
    SECTION("COPY")
    {
        run.start(CommandName::Copy, one);
        run.type({"0,0,0", "0,5,0"});
        run.enter();
        const std::vector<SolidEntity> both = run.solids();
        REQUIRE(both.size() == 2);
        checkMass(volumeProperties(std::span(both).last(1), Ucs{}), volume, Vec3(2, 5, 2));
    }
    SECTION("ROTATE")
    {
        run.start(CommandName::Rotate, one);
        run.type({"0,0,0", "90"});
        checkMass(run.only(), volume, Vec3(0, 2, 2));
    }
    SECTION("SCALE")
    {
        run.start(CommandName::Scale, one);
        run.type({"0,0,0", "2"});
        checkMass(run.only(), 8.0 * volume, Vec3(4, 0, 4));
    }
    SECTION("MIRROR, the source erased")
    {
        run.start(CommandName::Mirror, one);
        run.type({"0,0,0", "0,1,0", "Y"});
        checkMass(run.only(), volume, Vec3(-2, 0, 2));
    }
    SECTION("ARRAYPOLAR")
    {
        run.start(CommandName::ArrayPolar, one);
        run.type({"0,0,0", "4", "360", "Y"});
        REQUIRE(run.solids().size() == 4);
        const VolumeProperties all = volumeProperties(run.solids(), Ucs{});
        CHECK(std::abs(all.volume - 4.0 * volume) < 1e-6);
        CHECK(close(all.centroid, Vec3(0, 0, 2), 1e-6));
    }
    SECTION("ERASE")
    {
        run.start(CommandName::Erase, one);
        CHECK(run.solids().empty());
    }
    CHECK(run.edits.size() == 1);
}

TEST_CASE("the grip of a solid is its centroid, which moves it", "[solid_commands]")
{
    Run run;
    const EntityId id = run.add(block(Vec3(0, 0, 0), Vec3(4, 2, 2)));
    const Entity* entity = run.drawing.find(id);
    REQUIRE(entity != nullptr);
    const std::vector<fem::geom::Grip> grips = fem::geom::gripsOf(*entity);
    REQUIRE(grips.size() == 1);
    CHECK(grips[0].kind == fem::geom::Grip::Kind::Centroid);
    CHECK(close(grips[0].point, Vec3(2, 1, 1)));
    const std::vector<EntityId> one{id};
    run.session.startGrip(one, grips[0].point);
    run.drain();
    REQUIRE(run.session.gripActive());
    run.point(Vec3(5, 5, 1));
    CHECK_FALSE(run.session.isActive());
    REQUIRE(run.edits.size() == 1);
    checkMass(run.only(), 16.0, Vec3(5, 5, 1));
}

TEST_CASE("the cutting commands leave the solids out", "[solid_commands]")
{
    // REQ-019b-22.
    Run run;
    const EntityId bar = run.add(block(Vec3(0, 0, 0), Vec3(4, 2, 2)));
    const EntityId line = run.add(LineEntity{.start = Vec3(-2, 1, 1), .end = Vec3(6, 1, 1)});
    const auto pick = [&run](EntityId id) {
        run.session.feedPick(id, downAt(2, 0.01));
        run.drain();
    };

    SECTION("TRIM: never an edge, never trimmed")
    {
        run.start(CommandName::Trim);
        const std::vector<EntityId> edges{bar};
        run.select(edges);
        run.enter();
        CHECK(run.count(MessageId::SolidsSkipped) == 1);
        pick(bar);
        CHECK(run.count(MessageId::SolidsSkipped) == 2);
    }
    SECTION("EXTEND")
    {
        run.start(CommandName::Extend);
        run.enter();
        pick(bar);
        CHECK(run.count(MessageId::SolidsSkipped) == 1);
    }
    SECTION("OFFSET")
    {
        run.start(CommandName::Offset);
        run.type({"1"});
        pick(bar);
        CHECK(run.count(MessageId::SolidsSkipped) == 1);
    }
    SECTION("FILLET and CHAMFER")
    {
        for (const CommandName name : {CommandName::Fillet, CommandName::Chamfer}) {
            run.start(name);
            pick(bar);
            run.session.cancel();
            run.drain();
        }
        CHECK(run.count(MessageId::SolidsSkipped) == 2);
    }
    SECTION("JOIN and EXPLODE")
    {
        const std::vector<EntityId> both{line, bar};
        run.start(CommandName::Join, both);
        run.start(CommandName::Explode, both);
        CHECK(run.count(MessageId::SolidsSkipped) == 2);
    }
    run.session.cancel();
    run.drain();
    REQUIRE(run.drawing.find(bar) != nullptr);
    CHECK(std::abs(run.only().volume - 16.0) < 1e-9);
    CHECK(run.drawing.entities().size() == 2);
}

TEST_CASE("the solid commands have their names", "[solid_commands]")
{
    CHECK(fem::geom::findCommand("CYL") == CommandName::Cylinder);
    CHECK(fem::geom::findCommand("CONE") == CommandName::Cone);
    CHECK(fem::geom::findCommand("SPHERE") == CommandName::Sphere);
    CHECK(fem::geom::findCommand("TOR") == CommandName::Torus);
    CHECK(fem::geom::findCommand("EXT") == CommandName::Extrude);
    CHECK(fem::geom::findCommand("REV") == CommandName::Revolve);
    CHECK(fem::geom::findCommand("SL") == CommandName::Slice);
    CHECK(fem::geom::findCommand("filletedge") == CommandName::FilletEdge);
    CHECK(fem::geom::findCommand("CHAMFEREDGE") == CommandName::ChamferEdge);
    CHECK(fem::geom::findCommand("BOX") == CommandName::Box);
    CHECK(fem::geom::findCommand("we") == CommandName::Wedge);
    CHECK(fem::geom::findCommand("WEDGE") == CommandName::Wedge);
    CHECK(fem::geom::findCommand("isolines") == CommandName::Isolines);
}

TEST_CASE("ISOLINES sets the number of isolines, outside the undo", "[solid_commands]")
{
    // REQ-019b-29, 30 (T36).
    Run run;
    run.start(CommandName::Isolines);
    CHECK(run.prompt() == PromptId::Isolines);
    CHECK(run.session.inputKind() == fem::geom::InputKind::Number);

    SECTION("a whole number of 0 to 2047")
    {
        run.type({"12"});
        CHECK(run.drawing.solidSettings().isolines == 12);
        CHECK(run.count(MessageId::IsolinesSet) == 12);
        CHECK(run.prompt() == PromptId::Command);
        CHECK(run.edits.empty());
        run.start(CommandName::Isolines);
        run.type({"0"});
        CHECK(run.drawing.solidSettings().isolines == 0);
    }
    SECTION("anything else is asked again")
    {
        run.type({"2.5", "-1", "2048"});
        CHECK(run.count(MessageId::BadIsolines) == 3);
        CHECK(run.prompt() == PromptId::Isolines);
        run.type({"2047"});
        CHECK(run.drawing.solidSettings().isolines == 2047);
    }
    SECTION("Enter keeps it")
    {
        run.enter();
        CHECK(run.prompt() == PromptId::Command);
        CHECK(run.drawing.solidSettings().isolines == 4);
    }
}

// Feature 026, T04 (REQ-026-17, 23; ADR 0025): the options and the lineage of
// the faces through the commands that make a solid anew.
namespace {

using fem::geom::Derivation;
using fem::geom::SolidMeshOptions;
using fem::geom::SweepKind;
using FacePairs = std::vector<std::pair<int, int>>;

// The face of the solid on the plane x_axis = value, by its triangles.
int faceOn(const SolidEntity& solid, int axis, double value)
{
    const auto& mesh = fem::geom::solidMesh(solid);
    int found = -1;
    for (std::size_t f = 0; f < mesh.faceStart.size(); ++f) {
        const std::size_t end =
            f + 1 < mesh.faceStart.size() ? mesh.faceStart[f + 1] : mesh.indices.size();
        bool on = true;
        for (std::size_t i = mesh.faceStart[f]; i < end; ++i) {
            on = on && std::abs(mesh.positions[mesh.indices[i]][axis] - value) < 1e-9;
        }
        if (on) {
            found = static_cast<int>(f);
            break;
        }
    }
    INFO("no face on the plane");
    REQUIRE(found >= 0);
    return found;
}

// The pairs of the faces on each of `planes` (axis, value), sorted.
FacePairs pairsOn(const SolidEntity& before, const SolidEntity& after,
                  const std::vector<std::pair<int, double>>& planes)
{
    FacePairs pairs;
    for (const auto& [axis, value] : planes) {
        pairs.emplace_back(faceOn(before, axis, value), faceOn(after, axis, value));
    }
    std::ranges::sort(pairs);
    return pairs;
}

// The only derivation of `kind` into `entity` from `from`.
const Derivation& lineage(const DrawingEdit& edit, Derivation::Kind kind, EntityId entity,
                          EntityId from)
{
    const auto is = [&](const Derivation& d) {
        return d.kind == kind && d.entity == entity &&
               std::ranges::find(d.from, from) != d.from.end();
    };
    REQUIRE(std::ranges::count_if(edit.derived, is) == 1);
    return *std::ranges::find_if(edit.derived, is);
}

int countKind(const DrawingEdit& edit, Derivation::Kind kind)
{
    return static_cast<int>(std::ranges::count(edit.derived, kind, &Derivation::kind));
}

SolidEntity withMesh(SolidEntity solid, const SolidMeshOptions& mesh)
{
    solid.mesh = mesh;
    return solid;
}

const SolidEntity& solidOf(const Entity& entity)
{
    return std::get<SolidEntity>(entity.shape);
}

} // namespace

TEST_CASE("the booleans of solids give the lineage of the faces", "[solid_commands]")
{
    using Kind = Derivation::Kind;
    // a: x 0 to 2; b: x 1 to 3; both 2 along y and z.
    const SolidEntity first = withMesh(block(Vec3(0, 0, 0), Vec3(2, 2, 2)), {.size = 0.5});
    const SolidEntity second = withMesh(block(Vec3(1, 0, 0), Vec3(2, 2, 2)), {.size = 0.1});
    Run run;
    const EntityId a = run.add(first);
    const EntityId b = run.add(second);
    const std::vector<EntityId> both{a, b};

    SECTION("union: the ends and the four long sides")
    {
        run.start(CommandName::Union, both);
        REQUIRE(run.edits.size() == 1);
        const DrawingEdit& edit = run.edits.front();
        REQUIRE(edit.added.size() == 1);
        const EntityId id = edit.added.front().id;
        const SolidEntity& made = solidOf(edit.added.front());
        CHECK(made.mesh == first.mesh);
        CHECK(countKind(edit, Kind::Faces) == 2);
        CHECK(lineage(edit, Kind::Faces, id, a).faces ==
              pairsOn(first, made, {{0, 0.0}, {1, 0.0}, {1, 2.0}, {2, 0.0}, {2, 2.0}}));
        CHECK(lineage(edit, Kind::Faces, id, b).faces ==
              pairsOn(second, made, {{0, 3.0}, {1, 0.0}, {1, 2.0}, {2, 0.0}, {2, 2.0}}));
        CHECK(lineage(edit, Kind::Piece, id, a).from == std::vector{a});
        CHECK(lineage(edit, Kind::Joined, id, a).from == both);
        CHECK(countKind(edit, Kind::Piece) == 1);
        CHECK(countKind(edit, Kind::Joined) == 1);

        run.drawing.revert(edit);
        CHECK(solidOf(*run.drawing.find(a)) == first);
        CHECK(solidOf(*run.drawing.find(b)) == second);
        run.drawing.apply(edit);
        CHECK(run.solids().size() == 1);
    }
    SECTION("intersect")
    {
        run.start(CommandName::Intersect, both);
        const DrawingEdit& edit = run.edits.front();
        const EntityId id = edit.added.front().id;
        const SolidEntity& made = solidOf(edit.added.front());
        CHECK(made.mesh == first.mesh);
        CHECK(lineage(edit, Kind::Faces, id, a).faces ==
              pairsOn(first, made, {{0, 2.0}, {1, 0.0}, {1, 2.0}, {2, 0.0}, {2, 2.0}}));
        CHECK(lineage(edit, Kind::Faces, id, b).faces ==
              pairsOn(second, made, {{0, 1.0}, {1, 0.0}, {1, 2.0}, {2, 0.0}, {2, 2.0}}));
        CHECK(lineage(edit, Kind::Joined, id, b).from == both);
    }
    SECTION("subtract: the cutter only gives its faces")
    {
        run.start(CommandName::Subtract, std::vector{a});
        run.select(std::vector{b});
        run.enter();
        const DrawingEdit& edit = run.edits.front();
        const EntityId id = edit.added.front().id;
        const SolidEntity& made = solidOf(edit.added.front());
        CHECK(made.mesh == first.mesh);
        CHECK(lineage(edit, Kind::Faces, id, a).faces ==
              pairsOn(first, made, {{0, 0.0}, {1, 0.0}, {1, 2.0}, {2, 0.0}, {2, 2.0}}));
        const FacePairs cut = lineage(edit, Kind::Faces, id, b).faces;
        const FacePairs wall = pairsOn(second, made, {{0, 1.0}});
        CHECK(std::ranges::find(cut, wall.front()) != cut.end());
        CHECK(lineage(edit, Kind::Joined, id, a).from == std::vector{a});
        CHECK(countKind(edit, Kind::Piece) == 1);
    }
    SECTION("a union of solids apart: each part from its own")
    {
        const SolidEntity far = withMesh(block(Vec3(9, 0, 0), Vec3(1, 1, 1)), {.size = 0.2});
        const EntityId c = run.add(far);
        run.start(CommandName::Union, std::vector{a, c});
        const DrawingEdit& edit = run.edits.front();
        REQUIRE(edit.added.size() == 2);
        for (const Entity& part : edit.added) {
            const bool isFar = fem::geom::solidBox(solidOf(part)).min.x() > 5.0;
            const EntityId from = isFar ? c : a;
            const SolidEntity& source = isFar ? far : first;
            CHECK(solidOf(part).mesh == source.mesh);
            CHECK(lineage(edit, Kind::Piece, part.id, from).from == std::vector{from});
            CHECK(lineage(edit, Kind::Joined, part.id, from).from == std::vector{from});
            CHECK(lineage(edit, Kind::Faces, part.id, from).faces.size() == 6);
        }
        CHECK(countKind(edit, Kind::Faces) == 2);
    }
}

TEST_CASE("SLICE gives the lineage of both halves", "[solid_commands]")
{
    using Kind = Derivation::Kind;
    const SolidMeshOptions mesh{
        .size = 0.5, .mode = SweepKind::Extrusion, .direction = Vec3::UnitZ()};
    const SolidEntity bar = withMesh(block(Vec3(0, 0, 0), Vec3(4, 2, 2)), mesh);
    Run run;
    const EntityId id = run.add(bar);
    run.start(CommandName::Slice, std::vector{id});
    run.type({"YZ", "1,0,0"});

    SECTION("both")
    {
        run.type({"B"});
        REQUIRE(run.edits.size() == 1);
        const DrawingEdit& edit = run.edits.front();
        REQUIRE(edit.added.size() == 2);
        for (const Entity& piece : edit.added) {
            const SolidEntity& half = solidOf(piece);
            const double end = fem::geom::solidBox(half).min.x() > 0.5 ? 4.0 : 0.0;
            // Each half loses the end of the other; the cut comes from none.
            CHECK(lineage(edit, Kind::Faces, piece.id, id).faces ==
                  pairsOn(bar, half, {{0, end}, {1, 0.0}, {1, 2.0}, {2, 0.0}, {2, 2.0}}));
            CHECK(lineage(edit, Kind::Piece, piece.id, id).from == std::vector{id});
            CHECK(half.mesh == mesh); // still an extrusion along z
        }
        CHECK(lineage(edit, Kind::Joined, edit.added.front().id, id).from == std::vector{id});
        run.drawing.revert(edit);
        CHECK(run.solids() == std::vector{bar});
    }
    SECTION("one side")
    {
        run.type({"3,0,0"});
        const DrawingEdit& edit = run.edits.front();
        REQUIRE(edit.added.size() == 1);
        CHECK(lineage(edit, Kind::Faces, edit.added.front().id, id).faces.size() == 5);
    }
}

TEST_CASE("a solid cut keeps the mode only if it still has it", "[solid_commands]")
{
    auto round = fem::geom::makeCylinder(Vec3::Zero(), Vec3(0, 0, 4), 1.0, Vec3::UnitX(), 1e-9);
    REQUIRE(round.has_value());
    round->mesh = {.size = 0.5, .mode = SweepKind::Revolution, .direction = Vec3::UnitZ()};
    Run run;
    const EntityId id = run.add(*round);
    run.start(CommandName::Slice, std::vector{id});
    SECTION("across the axis: still a revolution")
    {
        run.type({"XY", "0,0,1", "0,0,3"});
        REQUIRE(run.solids().size() == 1);
        CHECK(run.solids().front().mesh == round->mesh);
    }
    SECTION("beside the axis: only an extrusion")
    {
        run.type({"YZ", "0.5,0,0", "0,0,0"});
        REQUIRE(run.solids().size() == 1);
        CHECK(run.solids().front().mesh == SolidMeshOptions{.size = 0.5});
    }
}

TEST_CASE("FILLETEDGE and CHAMFEREDGE keep the faces", "[solid_commands]")
{
    const CommandName name = GENERATE(CommandName::FilletEdge, CommandName::ChamferEdge);
    const SolidEntity bar =
        withMesh(block(Vec3(0, 0, 0), Vec3(4, 2, 2)),
                 {.size = 0.5, .mode = SweepKind::Extrusion, .direction = Vec3::UnitZ()});
    Run run;
    const EntityId id = run.add(bar);
    run.start(name);
    run.session.feedPick(id, downAt(2, 0.1)); // the top edge along x
    run.enter();
    REQUIRE(run.edits.size() == 1);
    const DrawingEdit& edit = run.edits.front();
    const SolidEntity& made = solidOf(edit.added.front());
    REQUIRE(fem::geom::solidSummary(made).faces == 7);
    // The six faces are there still, the new one from none.
    REQUIRE(edit.derived.size() == 1);
    CHECK(lineage(edit, Derivation::Kind::Faces, id, id).faces ==
          pairsOn(bar, made, {{0, 0.0}, {0, 4.0}, {1, 0.0}, {1, 2.0}, {2, 0.0}, {2, 2.0}}));
    // Swept along x only: the direction goes, the mode stays.
    CHECK(made.mesh == SolidMeshOptions{.size = 0.5, .mode = SweepKind::Extrusion});
}
