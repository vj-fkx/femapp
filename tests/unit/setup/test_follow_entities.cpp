#include <fem/setup/follow_entities.hpp>

#include <catch2/catch_test_macros.hpp>

#include <cstdint>
#include <initializer_list>
#include <utility>
#include <variant>
#include <vector>

// Feature 017, T25 (design §4.4, §5.8; REQ-017-29 to 32): the targets follow
// Piece, Joined and Bridge; the order of the ids; the warnings; and the
// edit applied and reverted.

namespace {

namespace s = fem::setup;
using fem::geom::Derivation;
using fem::geom::EntityId;
using s::Document;
using s::ItemId;

s::Targets on(std::initializer_list<std::uint64_t> ids)
{
    s::Targets t;
    for (const std::uint64_t id : ids) {
        t.entities.push_back(EntityId{id});
    }
    return t;
}

std::vector<EntityId> entities(std::initializer_list<std::uint64_t> ids)
{
    return on(ids).entities;
}

// The entities of the item `id`.
std::vector<EntityId> targetsOf(const Document& document, ItemId id)
{
    const s::Item* item = document.find(id);
    REQUIRE(item != nullptr);
    const s::Targets* t = s::targetsOf(*item);
    REQUIRE(t != nullptr);
    return t->entities;
}

struct Model
{
    Document document;

    ItemId add(s::Item item)
    {
        const ItemId id = document.nextId();
        std::visit([id](auto& i) { i.id = id; }, item);
        s::DocumentEdit edit;
        edit.added.push_back(item);
        document.apply(edit);
        return id;
    }
    ItemId bar(std::initializer_list<std::uint64_t> ids)
    {
        return add(s::BarAssignment{.id = {}, .targets = on(ids), .data = {}});
    }
    ItemId connection(std::initializer_list<std::uint64_t> ids)
    {
        return add(s::ConnectionItem{.id = {}, .targets = on(ids), .data = {}});
    }
    ItemId support(std::initializer_list<std::uint64_t> ids)
    {
        return add(s::SupportItem{.id = {}, .targets = on(ids), .held = {}});
    }
    ItemId load(std::initializer_list<std::uint64_t> ids)
    {
        return add(s::LoadItem{.id = {}, .loadCase = {}, .targets = on(ids), .action = {}});
    }
};

Derivation piece(std::uint64_t entity, std::uint64_t from)
{
    return {.kind = Derivation::Kind::Piece, .entity = EntityId{entity}, .from = {EntityId{from}}};
}

} // namespace

TEST_CASE("the pieces join the targets of the entity split", "[setup][follow]")
{
    Model m;
    const ItemId bar = m.bar({1, 2});
    const ItemId end = m.connection({1});
    const ItemId support = m.support({3});
    const std::vector<Derivation> derived{piece(10, 1), piece(11, 1)};
    const s::Followed f = s::followEntities(m.document, derived);
    CHECK(f.edit.removed.size() == 2);
    CHECK(f.edit.added.size() == 2);
    CHECK(f.report.endDetails == entities({1}));
    CHECK(f.report.lostAssignments.empty());

    m.document.apply(f.edit);
    // The order kept, the pieces at the end.
    CHECK(targetsOf(m.document, bar) == entities({1, 2, 10, 11}));
    CHECK(targetsOf(m.document, end) == entities({1, 10, 11}));
    CHECK(targetsOf(m.document, support) == entities({3}));
    m.document.revert(f.edit);
    CHECK(targetsOf(m.document, bar) == entities({1, 2}));
    CHECK(targetsOf(m.document, end) == entities({1}));
}

TEST_CASE("JOIN takes the absorbed out and reports what they lost", "[setup][follow]")
{
    Model m;
    const ItemId a = m.bar({1, 2});
    const ItemId b = m.bar({3});
    const ItemId load = m.load({2});
    const Derivation joined{
        .kind = Derivation::Kind::Joined, .entity = EntityId{1}, .from = entities({2, 3, 4})};
    const s::Followed f = s::followEntities(m.document, std::vector{joined});
    // 2 had the load too, 3 another bar; 4 had nothing to lose.
    CHECK(f.report.lostAssignments == entities({2, 3}));
    CHECK(f.report.endDetails.empty());
    m.document.apply(f.edit);
    CHECK(targetsOf(m.document, a) == entities({1}));
    CHECK(targetsOf(m.document, b).empty());
    CHECK(targetsOf(m.document, load).empty());
    m.document.revert(f.edit);
    CHECK(targetsOf(m.document, a) == entities({1, 2}));
    CHECK(targetsOf(m.document, b) == entities({3}));

    SECTION("the same items: nothing lost")
    {
        Model same;
        same.bar({1, 2});
        const Derivation j{
            .kind = Derivation::Kind::Joined, .entity = EntityId{1}, .from = entities({2})};
        CHECK(s::followEntities(same.document, std::vector{j}).report.empty());
    }
}

TEST_CASE("a bridge goes into the items of both", "[setup][follow]")
{
    Model m;
    const ItemId support = m.support({1, 2});
    const ItemId load = m.load({1});
    const Derivation bridge{
        .kind = Derivation::Kind::Bridge, .entity = EntityId{20}, .from = entities({1, 2})};
    const s::Followed f = s::followEntities(m.document, std::vector{bridge});
    m.document.apply(f.edit);
    CHECK(targetsOf(m.document, support) == entities({1, 2, 20}));
    CHECK(targetsOf(m.document, load) == entities({1}));
    CHECK(f.report.empty());
}

TEST_CASE("no target names the entities: an empty edit", "[setup][follow]")
{
    Model m;
    m.bar({5});
    const std::vector<Derivation> derived{piece(10, 1)};
    const s::Followed f = s::followEntities(m.document, derived);
    CHECK(f.edit.empty());
    CHECK(f.report.empty());
    CHECK(s::followEntities(m.document, {}).edit.empty());
}

// Feature 026, T12 (design §5.9; REQ-026-23): the faces of solids.

namespace {

s::Targets onFaces(std::initializer_list<std::pair<std::uint64_t, int>> faces)
{
    s::Targets t;
    for (const auto& [solid, face] : faces) {
        t.solidFaces.push_back({.solid = EntityId{solid}, .face = face});
    }
    return t;
}

std::vector<s::SolidFaceTarget> facesOf(const Document& document, ItemId id)
{
    const s::Item* item = document.find(id);
    REQUIRE(item != nullptr);
    return s::targetsOf(*item)->solidFaces;
}

Derivation facesDerived(std::uint64_t entity, std::uint64_t from,
                        std::vector<std::pair<int, int>> faces)
{
    return {.kind = Derivation::Kind::Faces,
            .entity = EntityId{entity},
            .from = {EntityId{from}},
            .faces = std::move(faces)};
}

s::SupportItem supportOn(s::Targets targets)
{
    return {.id = {}, .targets = std::move(targets), .held = {}};
}

s::LoadItem loadOn(s::Targets targets)
{
    return {.id = {}, .loadCase = {}, .targets = std::move(targets), .action = {}};
}

s::SolidAssignmentItem materialOn(s::Targets targets)
{
    return {.id = {}, .targets = std::move(targets), .data = {}};
}

// A region with an outer loop of four edges and a hole of three.
fem::geom::RegionEntity holed(bool swept)
{
    fem::geom::RegionEntity region;
    const fem::geom::RegionEdge edge{.shape = fem::geom::LineEntity{}, .reversed = false};
    region.loops = {fem::geom::RegionLoop(4, edge), fem::geom::RegionLoop(3, edge)};
    if (swept) {
        region.mesh.sweep = fem::geom::RegionSweep{.kind = fem::geom::SweepKind::Extrusion,
                                                   .vector = fem::geom::Vec3(0, 0, 1)};
    }
    return region;
}

// The entities 1, 2, ...
fem::geom::Drawing drawn(const std::vector<fem::geom::EntityShape>& shapes)
{
    fem::geom::Drawing drawing;
    fem::geom::DrawingEdit edit;
    for (const fem::geom::EntityShape& shape : shapes) {
        edit.added.push_back({.id = drawing.nextId(), .shape = shape});
    }
    drawing.apply(edit);
    REQUIRE(drawing.find(EntityId{1}) != nullptr);
    REQUIRE(drawing.find(EntityId{shapes.size()}) != nullptr);
    return drawing;
}

} // namespace

TEST_CASE("the faces of a solid cut in two", "[setup][follow][solid-faces]")
{
    // 1 cut into 1 and 10: its face 0 stays with 1 (now 2), 1 goes to 10
    // (now 0), 2 is on both; 3 is nowhere.
    Model m;
    const ItemId support = m.add(supportOn(onFaces({{1, 0}, {7, 3}, {1, 2}})));
    const ItemId load = m.add(loadOn(onFaces({{1, 1}, {1, 3}})));
    const ItemId material = m.add(materialOn(on({1})));
    const ItemId other = m.add(supportOn(onFaces({{7, 0}})));
    // The numbers cross, so that a second pass over the first would show.
    const std::vector<Derivation> derived{piece(10, 1), facesDerived(1, 1, {{0, 2}, {2, 0}}),
                                          facesDerived(10, 1, {{1, 0}, {2, 5}})};
    const s::Followed f = s::followEntities(m.document, derived);
    CHECK(f.edit.removed.size() == 3);
    CHECK(f.report.lostFaces == entities({1}));
    CHECK(f.report.lostAssignments.empty());
    m.document.apply(f.edit);
    CHECK(facesOf(m.document, support) == onFaces({{1, 2}, {7, 3}, {1, 0}, {10, 5}}).solidFaces);
    CHECK(facesOf(m.document, load) == onFaces({{10, 0}, {1, s::kLostFace}}).solidFaces);
    CHECK(targetsOf(m.document, material) == entities({1, 10}));
    CHECK(facesOf(m.document, other) == onFaces({{7, 0}}).solidFaces);

    SECTION("undone")
    {
        m.document.revert(f.edit);
        CHECK(facesOf(m.document, support) == onFaces({{1, 0}, {7, 3}, {1, 2}}).solidFaces);
    }
    SECTION("a face lost before is kept, not told again")
    {
        const std::vector<Derivation> next{facesDerived(1, 1, {{0, 0}, {2, 2}})};
        const s::Followed again = s::followEntities(m.document, next);
        CHECK(again.report.empty());
        CHECK(again.edit.empty());
    }
}

TEST_CASE("the faces of solids joined into one", "[setup][follow][solid-faces]")
{
    // UNION of 1 and 2 into 1. Both had a face on the plane that is now the
    // face 4; the face 0 of 2 and 5 of 1 were inside.
    Model m;
    const ItemId support = m.add(supportOn(onFaces({{1, 3}, {2, 3}, {2, 1}})));
    const ItemId load = m.add(loadOn(onFaces({{2, 0}, {1, 5}})));
    const ItemId material = m.add(materialOn(on({1, 2})));
    const Derivation joined{
        .kind = Derivation::Kind::Joined, .entity = EntityId{1}, .from = entities({2})};
    const std::vector<Derivation> derived{joined, facesDerived(1, 1, {{3, 4}}),
                                          facesDerived(1, 2, {{3, 4}, {1, 0}})};
    const s::Followed f = s::followEntities(m.document, derived);
    m.document.apply(f.edit);
    CHECK(facesOf(m.document, support) == onFaces({{1, 4}, {1, 0}}).solidFaces);
    CHECK(facesOf(m.document, load) == onFaces({{1, s::kLostFace}}).solidFaces);
    CHECK(targetsOf(m.document, material) == entities({1}));
    CHECK(f.report.lostFaces == entities({1}));
    CHECK(f.report.lostAssignments.empty());
}

TEST_CASE("copies of solids and swept regions take the items", "[setup][follow][solid-faces]")
{
    using fem::geom::LineEntity;
    using fem::geom::SolidEntity;
    // 1 a solid, 2 its copy; 3 a swept region, 4 its copy; 5 a plain region,
    // 6 its copy; 7 a line, 8 its copy.
    const fem::geom::Drawing drawing =
        drawn({SolidEntity{}, SolidEntity{}, holed(true), holed(true), holed(false), holed(false),
               LineEntity{}, LineEntity{}});
    const std::vector<std::pair<EntityId, EntityId>> copies{{EntityId{1}, EntityId{2}},
                                                            {EntityId{3}, EntityId{4}},
                                                            {EntityId{5}, EntityId{6}},
                                                            {EntityId{7}, EntityId{8}}};
    Model m;
    const ItemId material = m.add(materialOn(on({1, 3})));
    const ItemId support = m.add(supportOn(onFaces({{1, 0}, {3, 4}, {1, 5}})));
    const ItemId bar = m.bar({7});
    const ItemId plane = m.add(s::PlaneAssignmentItem{.id = {}, .targets = on({5}), .data = {}});
    const s::Followed f = s::followEntities(m.document, {}, &drawing, copies);
    CHECK(f.edit.removed.size() == 2);
    CHECK(f.report.empty());
    // Without the drawing the kinds are unknown.
    CHECK(s::followEntities(m.document, {}, nullptr, copies).edit.empty());
    m.document.apply(f.edit);
    CHECK(targetsOf(m.document, material) == entities({1, 3, 2, 4}));
    CHECK(facesOf(m.document, support) ==
          onFaces({{1, 0}, {3, 4}, {1, 5}, {2, 0}, {2, 5}, {4, 4}}).solidFaces);
    CHECK(targetsOf(m.document, bar) == entities({7}));
    CHECK(targetsOf(m.document, plane) == entities({5}));
}

TEST_CASE("a mirrored swept region renumbers its walls", "[setup][follow][solid-faces]")
{
    // The start 0 and the end 1; the walls of the four outer edges 2 to 5 and
    // of the three of the hole 6 to 8. Reversed: k becomes n - 1 - k in each.
    const fem::geom::Drawing drawing = drawn({holed(true), holed(true)});
    const auto reversed = [](std::uint64_t id) {
        return Derivation{
            .kind = Derivation::Kind::Reversed, .entity = EntityId{id}, .from = {EntityId{id}}};
    };
    Model m;
    const ItemId support =
        m.add(supportOn(onFaces({{1, 0}, {1, 1}, {1, 2}, {1, 4}, {1, 6}, {1, 7}, {1, 8}})));
    const s::Followed f = s::followEntities(m.document, std::vector{reversed(1)}, &drawing);
    CHECK(f.report.empty());
    m.document.apply(f.edit);
    CHECK(facesOf(m.document, support) ==
          onFaces({{1, 0}, {1, 1}, {1, 5}, {1, 3}, {1, 8}, {1, 7}, {1, 6}}).solidFaces);

    // A copy that was reversed: only its own faces.
    Model c;
    const ItemId id = c.add(supportOn(onFaces({{1, 2}})));
    const std::vector<std::pair<EntityId, EntityId>> copies{{EntityId{1}, EntityId{2}}};
    const s::Followed g = s::followEntities(c.document, std::vector{reversed(2)}, &drawing, copies);
    c.document.apply(g.edit);
    CHECK(facesOf(c.document, id) == onFaces({{1, 2}, {2, 5}}).solidFaces);
}

// REQ-035-06 (design 035 §4.6): the edges of surfaces.
TEST_CASE("REQ-035-06: the edges of surfaces follow copies and are lost with the faces",
          "[setup][follow][shell]")
{
    using fem::geom::SolidEntity;
    using fem::geom::SurfaceEntity;
    const auto onEdges = [](std::initializer_list<std::pair<std::uint64_t, int>> edges) {
        s::Targets t;
        for (const auto& [surface, edge] : edges) {
            t.surfaceEdges.push_back({.surface = EntityId{surface}, .edge = edge});
        }
        return t;
    };
    const auto edgesOf = [](const Document& document, ItemId id) {
        const s::Item* item = document.find(id);
        REQUIRE(item != nullptr);
        return s::targetsOf(*item)->surfaceEdges;
    };
    Model m;
    const ItemId held = m.add(supportOn(onEdges({{1, 0}, {2, 3}, {1, 4}})));
    const ItemId shell =
        m.add(s::ShellAssignmentItem{.id = {}, .targets = on({1}), .data = {.elements = {}}});
    const ItemId pressed = m.add(loadOn(onFaces({{1, 1}})));

    SECTION("a copy of a surface takes the items, the faces and the edges")
    {
        const fem::geom::Drawing drawing =
            drawn({SurfaceEntity{}, SolidEntity{}, SurfaceEntity{}, SolidEntity{}});
        const std::vector<std::pair<EntityId, EntityId>> copies{{EntityId{1}, EntityId{3}},
                                                                {EntityId{2}, EntityId{4}}};
        const s::Followed f = s::followEntities(m.document, {}, &drawing, copies);
        CHECK(f.report.empty());
        m.document.apply(f.edit);
        CHECK(edgesOf(m.document, held) ==
              onEdges({{1, 0}, {2, 3}, {1, 4}, {3, 0}, {3, 4}, {4, 3}}).surfaceEdges);
        CHECK(targetsOf(m.document, shell) == entities({1, 3}));
        CHECK(facesOf(m.document, pressed) == onFaces({{1, 1}, {3, 1}}).solidFaces);
        // Again: nothing new.
        CHECK(s::followEntities(m.document, {}, &drawing, copies).edit.empty());
    }
    SECTION("an edit of the entity loses its edges, told once")
    {
        const std::vector<Derivation> derived{facesDerived(1, 1, {{0, 0}, {1, 1}})};
        const s::Followed f = s::followEntities(m.document, derived);
        CHECK(f.report.lostFaces == entities({1}));
        m.document.apply(f.edit);
        CHECK(edgesOf(m.document, held) == onEdges({{1, s::kLostEdge}, {2, 3}}).surfaceEdges);
        CHECK(facesOf(m.document, pressed) == onFaces({{1, 1}}).solidFaces);
        // The next edit has nothing more to tell.
        const s::Followed again = s::followEntities(m.document, derived);
        CHECK(again.report.empty());
        CHECK(again.edit.empty());
        m.document.revert(f.edit);
        CHECK(edgesOf(m.document, held) == onEdges({{1, 0}, {2, 3}, {1, 4}}).surfaceEdges);
    }
}
