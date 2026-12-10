#include <fem/setup/follow_entities.hpp>

#include <catch2/catch_test_macros.hpp>

#include <cstdint>
#include <initializer_list>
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
