#include <fem/geom/commands.hpp>
#include <fem/geom/drawing.hpp>
#include <fem/geom/measure.hpp>
#include <fem/geom/modify.hpp>
#include <fem/geom/region.hpp>

#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <numbers>
#include <optional>
#include <span>
#include <string_view>
#include <variant>
#include <vector>

// Feature 019, T19 to T24 (design §5.4, §5.5, §5.7; REQ-019-13 to 17, 19,
// 20, 24 to 26, 34): the region commands through the session.

namespace {

using fem::geom::Color;
using fem::geom::CommandName;
using fem::geom::CommandSession;
using fem::geom::Drawing;
using fem::geom::DrawingEdit;
using fem::geom::Entity;
using fem::geom::EntityId;
using fem::geom::EntityShape;
using fem::geom::LayerId;
using fem::geom::LineEntity;
using fem::geom::Message;
using fem::geom::MessageId;
using fem::geom::PromptId;
using fem::geom::RegionEntity;
using fem::geom::Vec3;

constexpr Color kRed{.r = 255, .g = 0, .b = 0};
constexpr double kPi = std::numbers::pi;

struct Run
{
    Drawing drawing;
    CommandSession session{drawing};
    LayerId walls{};
    std::vector<Message> messages;
    std::vector<DrawingEdit> edits;

    Run()
    {
        const auto layer = fem::geom::addLayer(drawing, "walls", Color{});
        REQUIRE(layer.has_value());
        drawing.apply(layer.value_or(DrawingEdit{}));
        walls = drawing.layers().back().id;
    }

    void start(CommandName name, std::span<const EntityId> preselected = {})
    {
        session.start(name, preselected);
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
    void pick(EntityId id, const Vec3& p)
    {
        session.feedPick(id, {.origin = p + Vec3(0, 0, 10), .direction = -Vec3::UnitZ()});
        drain();
    }
    [[nodiscard]] int count(MessageId id) const
    {
        int n = 0;
        for (const Message& m : messages) {
            n += m.id == id ? std::max(m.count, 1) : 0;
        }
        return n;
    }
    void select(std::span<const EntityId> ids)
    {
        session.feedSelection(ids);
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
    [[nodiscard]] const Message* said(MessageId id) const
    {
        const auto found =
            std::ranges::find_if(messages, [id](const Message& m) { return m.id == id; });
        return found == messages.end() ? nullptr : &*found;
    }
    [[nodiscard]] std::vector<const Entity*> regions() const
    {
        std::vector<const Entity*> out;
        for (const Entity& entity : drawing.entities()) {
            if (isRegion(entity)) {
                out.push_back(&entity);
            }
        }
        return out;
    }
};

EntityId add(Run& run, EntityShape shape, std::optional<Color> color = kRed)
{
    const EntityId id = run.drawing.nextId();
    run.drawing.apply(
        {.removed = {},
         .added = {
             Entity{.id = id, .shape = std::move(shape), .layer = run.walls, .color = color}}});
    return id;
}

// The four sides of the rectangle [x0, x1] x [y0, y1] at height z.
std::vector<EntityId> rectangle(Run& run, double x0, double y0, double x1, double y1,
                                double z = 0.0)
{
    const Vec3 a(x0, y0, z);
    const Vec3 b(x1, y0, z);
    const Vec3 c(x1, y1, z);
    const Vec3 d(x0, y1, z);
    return {add(run, LineEntity{.start = a, .end = b}), add(run, LineEntity{.start = b, .end = c}),
            add(run, LineEntity{.start = c, .end = d}), add(run, LineEntity{.start = d, .end = a})};
}

// A region of the rectangle, made by REGION; its id.
EntityId regionOf(Run& run, double x0, double y0, double x1, double y1, double z = 0.0)
{
    const std::vector<EntityId> sides = rectangle(run, x0, y0, x1, y1, z);
    run.start(CommandName::Region, sides);
    const auto all = run.regions();
    REQUIRE(!all.empty());
    return all.back()->id;
}

double areaOfEntity(const Entity& entity)
{
    const auto report = fem::geom::areaOf(entity);
    REQUIRE(report.has_value());
    return report.has_value() ? report->area : 0.0;
}

double totalRegionArea(const Run& run)
{
    double sum = 0.0;
    for (const Entity* entity : run.regions()) {
        sum += areaOfEntity(*entity);
    }
    return sum;
}

} // namespace

TEST_CASE("REGION makes a region of the closed loops and erases them", "[region_commands]")
{
    Run run;
    const std::vector<EntityId> sides = rectangle(run, 0, 0, 4, 2);

    SECTION("the sources go, in one undo step")
    {
        run.start(CommandName::Region);
        CHECK(run.prompt() == PromptId::SelectObjects);
        run.select(sides);
        run.enter();
        REQUIRE(run.regions().size() == 1);
        const Entity& region = *run.regions().front();
        CHECK(std::abs(areaOfEntity(region) - 8.0) < 1e-9);
        CHECK(region.layer == run.walls);
        CHECK(region.color == kRed);
        for (const EntityId id : sides) {
            CHECK(run.drawing.find(id) == nullptr);
        }
        const Message* created = run.said(MessageId::RegionsCreated);
        REQUIRE(created != nullptr);
        CHECK(created->values == std::vector<double>{1.0, 1.0});
        REQUIRE(run.edits.size() == 1);
        run.drawing.revert(run.edits.front());
        CHECK(run.regions().empty());
        CHECK(run.drawing.size() == 4);
    }
    SECTION("the option keeps them, saved in the drawing")
    {
        run.start(CommandName::Region);
        run.text("K");
        CHECK(run.prompt() == PromptId::RegionKeepSources);
        run.text("Y");
        CHECK(run.drawing.keepRegionSources());
        CHECK(run.prompt() == PromptId::SelectObjects);
        run.select(sides);
        run.enter();
        CHECK(run.regions().size() == 1);
        CHECK(run.drawing.size() == 5);
        // And No puts it back.
        run.start(CommandName::Region);
        run.text("K");
        run.text("N");
        CHECK_FALSE(run.drawing.keepRegionSources());
    }
    SECTION("those with an assignment of the model stay, with a warning")
    {
        const EntityId assigned = sides[1];
        run.session.setKeepEntity([assigned](EntityId id) { return id == assigned; });
        run.start(CommandName::Region, sides);
        CHECK(run.regions().size() == 1);
        CHECK(run.drawing.find(assigned) != nullptr);
        CHECK(run.drawing.find(sides[0]) == nullptr);
        const Message* kept = run.said(MessageId::RegionSourcesKept);
        REQUIRE(kept != nullptr);
        CHECK(kept->count == 1);
    }
}

TEST_CASE("REGION nests holes and tells what it left out", "[region_commands]")
{
    Run run;
    std::vector<EntityId> chosen = rectangle(run, 0, 0, 10, 10);
    chosen.push_back(add(run, fem::geom::CircleEntity{
                                  .center = Vec3(5, 5, 0), .radius = 2, .normal = Vec3::UnitZ()}));
    chosen.push_back(add(run, LineEntity{.start = Vec3(20, 0, 0), .end = Vec3(25, 0, 0)}));
    run.start(CommandName::Region, chosen);
    REQUIRE(run.regions().size() == 1);
    const auto& region = std::get<RegionEntity>(run.regions().front()->shape);
    CHECK(region.loops.size() == 2);
    CHECK(std::abs(areaOfEntity(*run.regions().front()) - (100.0 - 4.0 * kPi)) < 1e-9);
    const Message* left = run.said(MessageId::RegionsLeftOut);
    REQUIRE(left != nullptr);
    CHECK(left->values == std::vector<double>{0.0, 0.0, 0.0, 1.0, 0.0});
    // The open line is not a source: it stays.
    CHECK(run.drawing.find(chosen.back()) != nullptr);
}

TEST_CASE("REGION with no closed loop changes nothing", "[region_commands]")
{
    Run run;
    const std::vector<EntityId> open{
        add(run, LineEntity{.start = Vec3(0, 0, 0), .end = Vec3(4, 0, 0)}),
        add(run, LineEntity{.start = Vec3(4, 0, 0), .end = Vec3(4, 3, 0)})};
    run.start(CommandName::Region, open);
    CHECK(run.said(MessageId::NoRegionsCreated) != nullptr);
    CHECK(run.regions().empty());
    CHECK(run.edits.empty());
    CHECK(run.drawing.size() == 2);
}

TEST_CASE("UNION, SUBTRACT and INTERSECT through the session", "[region_commands][occt]")
{
    Run run;
    const EntityId a = regionOf(run, 0, 0, 2, 2);
    const EntityId b = regionOf(run, 1, 0, 3, 2);
    run.edits.clear();
    // The first chosen gives the layer and the color.
    run.drawing.apply({.removed = {*run.drawing.find(b)}, .added = {[&] {
                                                              Entity blue = *run.drawing.find(b);
                                                              blue.color =
                                                                  Color{.r = 0, .g = 0, .b = 255};
                                                              return blue;
                                                          }()}});

    SECTION("UNION")
    {
        const std::vector<EntityId> both{a, b};
        run.start(CommandName::Union, both);
        REQUIRE(run.regions().size() == 1);
        CHECK(std::abs(totalRegionArea(run) - 6.0) < 1e-9);
        CHECK(run.regions().front()->color == kRed);
        CHECK(run.drawing.find(a) == nullptr);
        CHECK(run.drawing.find(b) == nullptr);
        // One undo step, and the redo.
        REQUIRE(run.edits.size() == 1);
        run.drawing.revert(run.edits.front());
        CHECK(run.regions().size() == 2);
        CHECK(run.drawing.find(a) != nullptr);
        run.drawing.apply(run.edits.front());
        CHECK(run.regions().size() == 1);
    }
    SECTION("SUBTRACT asks for the regions to take away")
    {
        const std::vector<EntityId> keep{a};
        const std::vector<EntityId> away{b};
        run.start(CommandName::Subtract);
        run.select(keep);
        run.enter();
        CHECK(run.prompt() == PromptId::SelectRegionsToSubtract);
        run.select(away);
        run.enter();
        REQUIRE(run.regions().size() == 1);
        CHECK(std::abs(totalRegionArea(run) - 2.0) < 1e-9);
        CHECK(run.edits.size() == 1);
    }
    SECTION("INTERSECT")
    {
        const std::vector<EntityId> both{a, b};
        run.start(CommandName::Intersect, both);
        REQUIRE(run.regions().size() == 1);
        CHECK(std::abs(totalRegionArea(run) - 2.0) < 1e-9);
    }
    SECTION("what is not a region is left out")
    {
        const EntityId line = add(run, LineEntity{.start = Vec3(9, 9, 0), .end = Vec3(9, 8, 0)});
        const std::vector<EntityId> mixed{a, line, b};
        run.start(CommandName::Union, mixed);
        const Message* skipped = run.said(MessageId::NotRegionsSkipped);
        REQUIRE(skipped != nullptr);
        CHECK(skipped->count == 1);
        CHECK(run.drawing.find(line) != nullptr);
        CHECK(run.regions().size() == 1);
    }
}

TEST_CASE("a boolean of regions in other planes is refused", "[region_commands][occt]")
{
    Run run;
    const EntityId a = regionOf(run, 0, 0, 2, 2);
    const EntityId b = regionOf(run, 1, 0, 3, 2, 1.0);
    run.edits.clear();
    const std::size_t before = run.drawing.size();
    const std::vector<EntityId> both{a, b};
    run.start(CommandName::Union, both);
    CHECK(run.said(MessageId::RegionsNotCoplanar) != nullptr);
    CHECK(run.edits.empty());
    CHECK(run.drawing.size() == before);
}

TEST_CASE("an empty INTERSECT removes the regions and says so", "[region_commands][occt]")
{
    Run run;
    const EntityId a = regionOf(run, 0, 0, 1, 1);
    const EntityId b = regionOf(run, 5, 5, 6, 6);
    run.edits.clear();
    const std::vector<EntityId> both{a, b};
    run.start(CommandName::Intersect, both);
    CHECK(run.said(MessageId::RegionBooleanEmpty) != nullptr);
    CHECK(run.regions().empty());
    REQUIRE(run.edits.size() == 1);
    run.drawing.revert(run.edits.front());
    CHECK(run.regions().size() == 2);
}

TEST_CASE("MASSPROP reports in the current UCS", "[region_commands]")
{
    Run run;
    const EntityId r = regionOf(run, 1, 1, 5, 3);
    const std::vector<EntityId> one{r};
    run.edits.clear();

    SECTION("in the World")
    {
        run.start(CommandName::MassProp, one);
        const Message* p = run.said(MessageId::MassProperties);
        REQUIRE(p != nullptr);
        REQUIRE(p->values.size() == 19);
        const std::vector<double>& v = p->values;
        CHECK(std::abs(v[0] - 8.0) < 1e-9);  // area
        CHECK(std::abs(v[1] - 12.0) < 1e-9); // perimeter
        CHECK(std::abs(v[2] - 1.0) < 1e-6);  // box
        CHECK(std::abs(v[5] - 3.0) < 1e-6);
        CHECK(std::abs(v[6] - 3.0) < 1e-9); // centroid
        CHECK(std::abs(v[7] - 2.0) < 1e-9);
        // Ixx = integral of y^2 over [1, 5] x [1, 3] = 4 (27 - 1) / 3.
        CHECK(std::abs(v[8] - 4.0 * 26.0 / 3.0) < 1e-9);
        CHECK(std::abs(v[13] - 4.0 * 4.0 * 4.0 * 2.0 / 12.0) < 1e-9); // I1 = b^3 h / 12
        CHECK(run.edits.empty());
    }
    SECTION("in a UCS moved to (1, 1)")
    {
        run.drawing.setCurrentUcs(
            {.origin = Vec3(1, 1, 0), .x = Vec3::UnitX(), .y = Vec3::UnitY()});
        run.start(CommandName::MassProp, one);
        const Message* p = run.said(MessageId::MassProperties);
        REQUIRE(p != nullptr);
        CHECK(std::abs(p->values[6] - 2.0) < 1e-9);
        CHECK(std::abs(p->values[7] - 1.0) < 1e-9);
    }
    SECTION("of two coplanar regions together")
    {
        const EntityId s = regionOf(run, 10, 1, 12, 3);
        const std::vector<EntityId> two{r, s};
        run.start(CommandName::MassProp, two);
        const Message* p = run.said(MessageId::MassProperties);
        REQUIRE(p != nullptr);
        CHECK(std::abs(p->values[0] - 12.0) < 1e-9);
    }
    SECTION("refused for regions in other planes")
    {
        const EntityId up = regionOf(run, 0, 0, 1, 1, 2.0);
        const std::vector<EntityId> two{r, up};
        run.start(CommandName::MassProp, two);
        CHECK(run.said(MessageId::RegionsNotCoplanar) != nullptr);
        CHECK(run.said(MessageId::MassProperties) == nullptr);
    }
}

namespace {

// The rectangle [0, 4] x [0, 2] with a hole of radius 0.5 at (1, 1).
EntityId holedRegion(Run& run)
{
    std::vector<EntityId> chosen = rectangle(run, 0, 0, 4, 2);
    chosen.push_back(add(run, fem::geom::CircleEntity{.center = Vec3(1, 1, 0), .radius = 0.5}));
    run.start(CommandName::Region, chosen);
    REQUIRE(run.regions().size() == 1);
    run.edits.clear();
    run.messages.clear();
    return run.regions().front()->id;
}

constexpr double kHoled = 8.0 - kPi / 4.0;

// The area is kept, the outer loop turns counterclockwise about the normal
// and the hole the other way.
void checkHoled(const Entity& entity, double scale = 1.0)
{
    const auto& region = std::get<RegionEntity>(entity.shape);
    REQUIRE(region.loops.size() == 2);
    CHECK(std::abs(areaOfEntity(entity) - scale * scale * kHoled) < 1e-6);
    CHECK(fem::geom::signedLoopArea(region.loops[0], region.normal) > 0.0);
    CHECK(fem::geom::signedLoopArea(region.loops[1], region.normal) < 0.0);
}

} // namespace

TEST_CASE("the edit commands take a region with a hole", "[region_commands]")
{
    Run run;
    const EntityId id = holedRegion(run);
    const std::vector<EntityId> one{id};

    SECTION("MOVE")
    {
        run.start(CommandName::Move, one);
        run.point(Vec3(0, 0, 0));
        run.point(Vec3(10, 5, 0));
        const Entity* moved = run.drawing.find(id);
        REQUIRE(moved != nullptr);
        checkHoled(*moved);
        CHECK((fem::geom::regionCentroid(std::get<RegionEntity>(moved->shape)) -
               Vec3(10 + (16.0 - kPi / 4.0) / kHoled, 6, 0))
                  .norm() < 1e-6);
    }
    SECTION("COPY")
    {
        run.start(CommandName::Copy, one);
        run.point(Vec3(0, 0, 0));
        run.point(Vec3(0, 5, 0));
        run.enter();
        REQUIRE(run.regions().size() == 2);
        checkHoled(*run.regions().back());
    }
    SECTION("ROTATE")
    {
        run.start(CommandName::Rotate, one);
        run.point(Vec3(0, 0, 0));
        run.text("90");
        checkHoled(*run.drawing.find(id));
    }
    SECTION("SCALE")
    {
        run.start(CommandName::Scale, one);
        run.point(Vec3(0, 0, 0));
        run.text("2");
        checkHoled(*run.drawing.find(id), 2.0);
    }
    SECTION("MIRROR, the source erased")
    {
        run.start(CommandName::Mirror, one);
        run.point(Vec3(0, 0, 0));
        run.point(Vec3(0, 1, 0));
        run.text("Y");
        REQUIRE(run.regions().size() == 1);
        const Entity& mirrored = *run.regions().front();
        checkHoled(mirrored);
        CHECK(fem::geom::regionCentroid(std::get<RegionEntity>(mirrored.shape)).x() < 0.0);
    }
    SECTION("ARRAYPOLAR")
    {
        run.start(CommandName::ArrayPolar, one);
        run.point(Vec3(-5, 0, 0));
        run.text("4");
        run.text("360");
        run.text("Y");
        REQUIRE(run.regions().size() == 4);
        for (const Entity* entity : run.regions()) {
            checkHoled(*entity);
        }
    }
    SECTION("ERASE")
    {
        run.start(CommandName::Erase, one);
        CHECK(run.regions().empty());
    }
}

TEST_CASE("the grip of a region is its centroid, which moves it", "[region_commands]")
{
    Run run;
    const EntityId id = holedRegion(run);
    const Entity* entity = run.drawing.find(id);
    REQUIRE(entity != nullptr);
    const std::vector<fem::geom::Grip> grips = fem::geom::gripsOf(*entity);
    REQUIRE(grips.size() == 1);
    CHECK(grips[0].kind == fem::geom::Grip::Kind::Centroid);
    const Vec3 c = grips[0].point;
    const std::vector<EntityId> one{id};
    run.session.startGrip(one, c);
    run.drain();
    REQUIRE(run.session.gripActive());
    run.point(c + Vec3(3, 4, 0));
    CHECK_FALSE(run.session.isActive());
    REQUIRE(run.edits.size() == 1);
    const Entity* moved = run.drawing.find(id);
    REQUIRE(moved != nullptr);
    checkHoled(*moved);
    CHECK((fem::geom::regionCentroid(std::get<RegionEntity>(moved->shape)) - (c + Vec3(3, 4, 0)))
              .norm() < 1e-9);
}

TEST_CASE("EXPLODE makes a region its curves", "[region_commands]")
{
    Run run;
    const EntityId id = holedRegion(run);
    const std::vector<EntityId> one{id};
    run.start(CommandName::Explode, one);
    CHECK(run.regions().empty());
    REQUIRE(run.edits.size() == 1);
    // Four lines and a circle, on the layer and in the color of the region.
    int lines = 0;
    int circles = 0;
    for (const Entity& entity : run.drawing.entities()) {
        lines += std::holds_alternative<LineEntity>(entity.shape) ? 1 : 0;
        circles += std::holds_alternative<fem::geom::CircleEntity>(entity.shape) ? 1 : 0;
        CHECK(entity.layer == run.walls);
        CHECK(entity.color == kRed);
    }
    CHECK(lines == 4);
    CHECK(circles == 1);
    run.drawing.revert(run.edits.front());
    CHECK(run.regions().size() == 1);
}

TEST_CASE("the cutting commands leave the regions out", "[region_commands]")
{
    // REQ-019-26.
    Run run;
    const EntityId region = holedRegion(run);
    const EntityId line = add(run, LineEntity{.start = Vec3(-2, 1, 0), .end = Vec3(6, 1, 0)});
    const auto before = std::get<RegionEntity>(run.drawing.find(region)->shape).loops.size();
    const auto unchanged = [&] {
        const Entity* entity = run.drawing.find(region);
        REQUIRE(entity != nullptr);
        CHECK(std::get<RegionEntity>(entity->shape).loops.size() == before);
    };

    SECTION("TRIM: never an edge, never trimmed")
    {
        run.start(CommandName::Trim);
        const std::vector<EntityId> edges{region};
        run.select(edges);
        run.enter();
        CHECK(run.count(MessageId::RegionsSkipped) == 1);
        run.pick(region, Vec3(4, 1, 0));
        CHECK(run.count(MessageId::RegionsSkipped) == 2);
        run.session.cancel();
        run.drain();
        unchanged();
    }
    SECTION("EXTEND")
    {
        run.start(CommandName::Extend);
        run.enter();
        run.pick(region, Vec3(4, 1, 0));
        CHECK(run.count(MessageId::RegionsSkipped) == 1);
        run.session.cancel();
        run.drain();
        unchanged();
    }
    SECTION("OFFSET")
    {
        run.start(CommandName::Offset);
        run.text("1");
        run.pick(region, Vec3(4, 1, 0));
        CHECK(run.count(MessageId::RegionsSkipped) == 1);
        run.enter();
        CHECK(run.regions().size() == 1);
    }
    SECTION("FILLET and CHAMFER")
    {
        for (const CommandName name : {CommandName::Fillet, CommandName::Chamfer}) {
            run.start(name);
            run.pick(region, Vec3(4, 1, 0));
            run.session.cancel();
            run.drain();
        }
        CHECK(run.count(MessageId::RegionsSkipped) == 2);
        unchanged();
    }
    SECTION("JOIN")
    {
        const std::vector<EntityId> both{line, region};
        run.start(CommandName::Join, both);
        CHECK(run.count(MessageId::RegionsSkipped) == 1);
        unchanged();
    }
}

// Feature 024, T07 (REQ-024-10, design §5.4): a region mirrored in place has
// its loops reversed, and the edit says so (Derivation::Reversed), so that
// the targets on its edges follow: edge i of n is now n - 1 - i.
TEST_CASE("MIRROR of a region in place reports its loops reversed", "[plane][region_commands]")
{
    Run run;
    const EntityId id = holedRegion(run);
    const std::vector<EntityId> one{id};
    const RegionEntity before = std::get<RegionEntity>(run.drawing.find(id)->shape);
    run.edits.clear();
    const auto reversedIn = [&](const DrawingEdit& edit) {
        return std::ranges::count_if(edit.derived, [&](const fem::geom::Derivation& d) {
            return d.kind == fem::geom::Derivation::Kind::Reversed && d.entity == id;
        });
    };

    SECTION("MIRROR, the source erased")
    {
        run.start(CommandName::Mirror, one);
        run.point(Vec3(0, 0, 0));
        run.point(Vec3(0, 1, 0));
        run.text("Y");
        REQUIRE(run.edits.size() == 1);
        CHECK(reversedIn(run.edits.front()) == 1);
        const auto& after = std::get<RegionEntity>(run.drawing.find(id)->shape);
        REQUIRE(after.loops.size() == before.loops.size());
        // Each edge i is the image of edge n - 1 - i, walked the other way
        // (the outer loop; the hole is one circle).
        const auto image = [](const Vec3& p) { return Vec3(-p.x(), p.y(), p.z()); };
        CHECK(after.loops[1].size() == 1);
        for (std::size_t l = 0; l < 1; ++l) {
            const std::size_t n = after.loops[l].size();
            REQUIRE(before.loops[l].size() == n);
            for (std::size_t i = 0; i < n; ++i) {
                const fem::geom::RegionEdge& was = before.loops[l][n - 1 - i];
                const fem::geom::RegionEdge& now = after.loops[l][i];
                CHECK((fem::geom::edgeStart(now) - image(fem::geom::edgeEnd(was))).norm() < 1e-9);
                CHECK((fem::geom::edgeEnd(now) - image(fem::geom::edgeStart(was))).norm() < 1e-9);
            }
        }
    }
    SECTION("MIRROR with copies: the copy is a new region, nothing reversed")
    {
        run.start(CommandName::Mirror, one);
        run.point(Vec3(0, 0, 0));
        run.point(Vec3(0, 1, 0));
        run.text("N");
        REQUIRE(run.edits.size() == 1);
        CHECK(run.edits.front().derived.empty());
    }
    SECTION("MOVE and ROTATE keep the edges")
    {
        run.start(CommandName::Move, one);
        run.point(Vec3(0, 0, 0));
        run.point(Vec3(10, 5, 0));
        run.start(CommandName::Rotate, one);
        run.point(Vec3(0, 0, 0));
        run.text("90");
        REQUIRE(run.edits.size() == 2);
        CHECK(run.edits[0].derived.empty());
        CHECK(run.edits[1].derived.empty());
    }
    SECTION("the mirror grip")
    {
        const Vec3 c = fem::geom::regionCentroid(before);
        run.session.startGrip(one, c);
        run.drain();
        REQUIRE(run.session.gripActive());
        for (int i = 0; i < 5 && run.prompt() != PromptId::GripMirror; ++i) {
            run.text("");
        }
        REQUIRE(run.prompt() == PromptId::GripMirror);
        run.point(c + Vec3(0, 1, 0));
        REQUIRE(run.edits.size() == 1);
        CHECK(reversedIn(run.edits.front()) == 1);
    }
}
