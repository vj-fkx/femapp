#include <fem/geom/drawing.hpp>

#include <catch2/catch_test_macros.hpp>

#include <array>
#include <optional>
#include <utility>
#include <vector>

// Feature 016, T05 (design §4, §7; REQ-016-22 to 24, 27): the layers of the
// drawing, the changes of the layer panel and their undo.

namespace {

using fem::geom::addLayer;
using fem::geom::assignColor;
using fem::geom::assignLayer;
using fem::geom::changeLayer;
using fem::geom::Color;
using fem::geom::deleteLayer;
using fem::geom::Drawing;
using fem::geom::DrawingEdit;
using fem::geom::Entity;
using fem::geom::EntityId;
using fem::geom::Layer;
using fem::geom::LayerId;
using fem::geom::LayerRefusal;
using fem::geom::LineEntity;
using fem::geom::renameLayer;
using fem::geom::setCurrentLayer;
using fem::geom::Vec3;

constexpr Color kRed{.r = 255, .g = 0, .b = 0};
constexpr Color kBlue{.r = 0, .g = 0, .b = 255};

Entity line(EntityId id, LayerId layer = LayerId{})
{
    return {
        .id = id, .shape = LineEntity{.start = Vec3::Zero(), .end = Vec3::UnitX()}, .layer = layer};
}

// Adds the layer `name` and returns its id.
LayerId add(Drawing& drawing, const char* name, Color color = Color{})
{
    const auto edit = addLayer(drawing, name, color);
    REQUIRE(edit.has_value());
    drawing.apply(*edit);
    return edit->layersAdded.front().id;
}

std::vector<Layer> layersOf(const Drawing& drawing)
{
    return {drawing.layers().begin(), drawing.layers().end()};
}

// Applies `edit`, then reverts it: the same layers, current layer, entities
// and revision as before.
void checkUndo(Drawing& drawing, const DrawingEdit& edit)
{
    const std::vector<Layer> layers = layersOf(drawing);
    const LayerId current = drawing.currentLayer();
    const std::size_t entities = drawing.size();
    const auto revision = drawing.revision();
    drawing.apply(edit);
    CHECK(drawing.revision() != revision);
    drawing.revert(edit);
    CHECK(layersOf(drawing) == layers);
    CHECK(drawing.currentLayer() == current);
    CHECK(drawing.size() == entities);
    CHECK(drawing.revision() == revision);
}

} // namespace

TEST_CASE("a new drawing has the layer 0, white, visible, unlocked and current", "[geom][layers]")
{
    const Drawing drawing;
    REQUIRE(drawing.layers().size() == 1);
    const Layer& zero = drawing.layers().front();
    CHECK(zero.id == LayerId{});
    CHECK(zero.name == "0");
    CHECK(zero.color == Color{.r = 255, .g = 255, .b = 255});
    CHECK(zero.visible);
    CHECK_FALSE(zero.locked);
    CHECK(drawing.currentLayer() == LayerId{});
    CHECK(drawing.findLayer(LayerId{}) == &zero);
    CHECK(drawing.findLayer("0") == &zero);
}

TEST_CASE("a layer is added with a fresh id and found by name without case", "[geom][layers]")
{
    Drawing drawing;
    const auto edit = addLayer(drawing, "  Beams ", kRed);
    REQUIRE(edit.has_value());
    REQUIRE(edit->layersAdded.size() == 1);
    CHECK(edit->layersRemoved.empty());
    CHECK_FALSE(edit->current.has_value());
    const Layer& added = edit->layersAdded.front();
    CHECK(added.id == LayerId{1});
    CHECK(added.name == "Beams");
    CHECK(added.color == kRed);
    CHECK(added.visible);
    CHECK_FALSE(added.locked);

    checkUndo(drawing, *edit);
    drawing.apply(*edit);
    CHECK(drawing.findLayer("BEAMS") == drawing.findLayer(LayerId{1}));
    CHECK(drawing.findLayer("beams")->name == "Beams");
    CHECK(drawing.findLayer("Columns") == nullptr);
    CHECK(drawing.findLayer(LayerId{7}) == nullptr);

    // Ids are never reused, also after undoing.
    drawing.revert(*edit);
    CHECK(addLayer(drawing, "Columns", kBlue)->layersAdded.front().id == LayerId{2});
}

TEST_CASE("a layer name must be filled and free", "[geom][layers]")
{
    Drawing drawing;
    add(drawing, "Beams");
    CHECK(addLayer(drawing, "", kRed).error().reason == LayerRefusal::EmptyName);
    CHECK(addLayer(drawing, " \t", kRed).error().reason == LayerRefusal::EmptyName);
    CHECK(addLayer(drawing, "bEAMS", kRed).error().reason == LayerRefusal::NameTaken);
    CHECK(addLayer(drawing, " 0 ", kRed).error().reason == LayerRefusal::NameTaken);
    CHECK(drawing.layers().size() == 2);
}

TEST_CASE("a layer is renamed, but not the layer 0", "[geom][layers]")
{
    Drawing drawing;
    const LayerId beams = add(drawing, "Beams");
    add(drawing, "Columns");

    const auto edit = renameLayer(drawing, beams, "Girders");
    REQUIRE(edit.has_value());
    REQUIRE(edit->layersRemoved.size() == 1);
    REQUIRE(edit->layersAdded.size() == 1);
    CHECK(edit->layersRemoved.front().name == "Beams");
    CHECK(edit->layersAdded.front().name == "Girders");
    CHECK(edit->layersAdded.front().id == beams);
    checkUndo(drawing, *edit);
    drawing.apply(*edit);
    CHECK(drawing.findLayer(beams)->name == "Girders");
    // The order of the layers does not change.
    CHECK(drawing.layers()[1].id == beams);

    // Its own name in other capitals is no clash.
    const auto capitals = renameLayer(drawing, beams, "GIRDERS");
    REQUIRE(capitals.has_value());
    CHECK(capitals->layersAdded.front().name == "GIRDERS");
    // The same name is no change.
    CHECK(renameLayer(drawing, beams, "Girders")->empty());

    CHECK(renameLayer(drawing, beams, "columns").error().reason == LayerRefusal::NameTaken);
    CHECK(renameLayer(drawing, beams, " ").error().reason == LayerRefusal::EmptyName);
    CHECK(renameLayer(drawing, LayerId{}, "Zero").error().reason == LayerRefusal::LayerZero);
    CHECK(renameLayer(drawing, LayerId{9}, "Other").error().reason == LayerRefusal::UnknownLayer);
}

TEST_CASE("a layer is deleted only when empty, not current and not the layer 0", "[geom][layers]")
{
    Drawing drawing;
    const LayerId beams = add(drawing, "Beams");
    const LayerId empty = add(drawing, "Empty");
    const LayerId columns = add(drawing, "Columns");
    drawing.apply(
        DrawingEdit{.removed = {},
                    .added = {line(drawing.nextId(), beams), line(drawing.nextId(), beams),
                              line(drawing.nextId(), LayerId{})}});

    const auto refused = deleteLayer(drawing, beams);
    REQUIRE_FALSE(refused.has_value());
    CHECK(refused.error().reason == LayerRefusal::HasEntities);
    CHECK(refused.error().entities == 2);
    CHECK(deleteLayer(drawing, LayerId{}).error().reason == LayerRefusal::LayerZero);
    CHECK(deleteLayer(drawing, LayerId{8}).error().reason == LayerRefusal::UnknownLayer);
    drawing.apply(*setCurrentLayer(drawing, columns));
    CHECK(deleteLayer(drawing, columns).error().reason == LayerRefusal::CurrentLayer);

    const auto edit = deleteLayer(drawing, empty);
    REQUIRE(edit.has_value());
    REQUIRE(edit->layersRemoved.size() == 1);
    CHECK(edit->layersRemoved.front().id == empty);
    CHECK(edit->layersAdded.empty());
    checkUndo(drawing, *edit);
    drawing.apply(*edit);
    CHECK(drawing.findLayer(empty) == nullptr);
    CHECK(drawing.layers().size() == 3);

    // Undone, it comes back in its place.
    drawing.revert(*edit);
    REQUIRE(drawing.layers().size() == 4);
    CHECK(drawing.layers()[2].id == empty);
}

TEST_CASE("the color, visibility and lock of a layer change, not of the current one",
          "[geom][layers]")
{
    Drawing drawing;
    const LayerId beams = add(drawing, "Beams");
    Layer changed = *drawing.findLayer(beams);
    changed.color = kBlue;
    changed.visible = false;
    changed.locked = true;
    const auto edit = changeLayer(drawing, changed);
    REQUIRE(edit.has_value());
    REQUIRE(edit->layersAdded.size() == 1);
    CHECK(edit->layersAdded.front() == changed);
    checkUndo(drawing, *edit);
    drawing.apply(*edit);
    CHECK(*drawing.findLayer(beams) == changed);

    // The color of the layer 0 can change; it cannot be hidden nor locked
    // while current, nor renamed.
    Layer zero = *drawing.findLayer(LayerId{});
    zero.color = kRed;
    CHECK(changeLayer(drawing, zero).has_value());
    zero.visible = false;
    CHECK(changeLayer(drawing, zero).error().reason == LayerRefusal::CurrentLayer);
    zero.visible = true;
    zero.locked = true;
    CHECK(changeLayer(drawing, zero).error().reason == LayerRefusal::CurrentLayer);
    zero.locked = false;
    zero.name = "Zero";
    CHECK(changeLayer(drawing, zero).error().reason == LayerRefusal::LayerZero);

    // Unchanged: an empty edit.
    CHECK(changeLayer(drawing, *drawing.findLayer(beams))->empty());
    Layer unknown;
    unknown.id = LayerId{5};
    unknown.name = "Other";
    CHECK(changeLayer(drawing, unknown).error().reason == LayerRefusal::UnknownLayer);
}

TEST_CASE("the current layer changes, and a hidden or locked one is shown and unlocked",
          "[geom][layers]")
{
    Drawing drawing;
    const LayerId beams = add(drawing, "Beams");
    const auto edit = setCurrentLayer(drawing, beams);
    REQUIRE(edit.has_value());
    CHECK(edit->current == std::pair{LayerId{}, beams});
    CHECK(edit->layersAdded.empty());
    checkUndo(drawing, *edit);
    drawing.apply(*edit);
    CHECK(drawing.currentLayer() == beams);
    CHECK(setCurrentLayer(drawing, beams)->empty());
    CHECK(setCurrentLayer(drawing, LayerId{4}).error().reason == LayerRefusal::UnknownLayer);

    Layer hidden = *drawing.findLayer(LayerId{});
    hidden.visible = false;
    hidden.locked = true;
    drawing.apply(*changeLayer(drawing, hidden));
    const auto back = setCurrentLayer(drawing, LayerId{});
    REQUIRE(back.has_value());
    REQUIRE(back->layersAdded.size() == 1);
    CHECK(back->layersAdded.front().visible);
    CHECK_FALSE(back->layersAdded.front().locked);
    checkUndo(drawing, *back);
    drawing.apply(*back);
    CHECK(drawing.currentLayer() == LayerId{});
    CHECK(drawing.findLayer(LayerId{})->visible);
    CHECK_FALSE(drawing.findLayer(LayerId{})->locked);
}

TEST_CASE("the color of an entity is its own or that of its layer", "[geom][layers]")
{
    Drawing drawing;
    const LayerId beams = add(drawing, "Beams", kRed);
    Entity onBeams = line(EntityId{1}, beams);
    CHECK(drawing.colorOf(onBeams) == kRed);
    CHECK(drawing.colorOf(line(EntityId{2})) == Color{});
    onBeams.color = kBlue;
    CHECK(drawing.colorOf(onBeams) == kBlue);

    CHECK(drawing.visible(onBeams));
    CHECK(drawing.editable(onBeams));
    Layer locked = *drawing.findLayer(beams);
    locked.locked = true;
    drawing.apply(*changeLayer(drawing, locked));
    CHECK(drawing.visible(onBeams));
    CHECK_FALSE(drawing.editable(onBeams));
    locked.visible = false;
    locked.locked = false;
    drawing.apply(*changeLayer(drawing, locked));
    CHECK_FALSE(drawing.visible(onBeams));
    CHECK_FALSE(drawing.editable(onBeams));
}

TEST_CASE("entities are moved to a layer and given a color in one undo step", "[geom][layers]")
{
    Drawing drawing;
    const LayerId beams = add(drawing, "Beams");
    const EntityId a = drawing.nextId();
    const EntityId b = drawing.nextId();
    const EntityId c = drawing.nextId();
    drawing.apply(DrawingEdit{.removed = {}, .added = {line(a), line(b), line(c, beams)}});

    // c is already there, the unknown id and the repeated a are left out.
    const std::array ids{a, c, EntityId{99}, a};
    const DrawingEdit moved = assignLayer(drawing, ids, beams);
    REQUIRE(moved.removed.size() == 1);
    REQUIRE(moved.added.size() == 1);
    CHECK(moved.added.front().id == a);
    CHECK(moved.added.front().layer == beams);
    CHECK(moved.removed.front().layer == LayerId{});
    checkUndo(drawing, moved);
    drawing.apply(moved);
    CHECK(drawing.find(a)->layer == beams);
    CHECK(drawing.find(b)->layer == LayerId{});
    CHECK(assignLayer(drawing, ids, LayerId{42}).empty());

    const std::array all{a, b, c};
    const DrawingEdit colored = assignColor(drawing, all, kRed);
    CHECK(colored.added.size() == 3);
    checkUndo(drawing, colored);
    drawing.apply(colored);
    CHECK(drawing.find(b)->color == kRed);
    CHECK(assignColor(drawing, all, kRed).empty());
    const DrawingEdit byLayer = assignColor(drawing, std::array{b}, std::nullopt);
    REQUIRE(byLayer.added.size() == 1);
    CHECK_FALSE(byLayer.added.front().color.has_value());
}

TEST_CASE("layer changes folded into one edit undo together", "[geom][layers]")
{
    Drawing drawing;
    const auto before = layersOf(drawing);
    const auto revision = drawing.revision();

    // A command that adds a layer, renames it, makes it current and moves an
    // entity to it: one edit.
    const EntityId id = drawing.nextId();
    DrawingEdit whole{.removed = {}, .added = {line(id)}};
    drawing.apply(whole);
    const auto added = addLayer(drawing, "Beams", kRed);
    drawing.apply(*added);
    whole.append(*added);
    const LayerId beams = added->layersAdded.front().id;
    const auto renamed = renameLayer(drawing, beams, "Girders");
    drawing.apply(*renamed);
    whole.append(*renamed);
    const auto current = setCurrentLayer(drawing, beams);
    drawing.apply(*current);
    whole.append(*current);
    const DrawingEdit moved = assignLayer(drawing, std::array{id}, beams);
    drawing.apply(moved);
    whole.append(moved);
    drawing.foldApplies(5, whole.empty());

    // The layer was made here: it is only added, with its last name.
    CHECK(whole.layersRemoved.empty());
    REQUIRE(whole.layersAdded.size() == 1);
    CHECK(whole.layersAdded.front().name == "Girders");
    CHECK(whole.current == std::pair{LayerId{}, beams});
    REQUIRE(whole.added.size() == 1);
    CHECK(whole.added.front().layer == beams);

    drawing.revert(whole);
    CHECK(layersOf(drawing) == before);
    CHECK(drawing.currentLayer() == LayerId{});
    CHECK(drawing.empty());
    CHECK(drawing.revision() == revision);

    CHECK_FALSE(DrawingEdit{.removed = {},
                            .added = {},
                            .layersRemoved = {},
                            .layersAdded = {},
                            .current = std::pair{LayerId{}, LayerId{}}}
                    .empty());
}

TEST_CASE("a drawing is restored with its layers and current layer", "[geom][layers]")
{
    Drawing drawing;
    add(drawing, "Old");
    const std::vector<Layer> layers{Layer{.id = LayerId{7}, .name = "Columns", .color = kBlue},
                                    Layer{},
                                    Layer{.id = LayerId{3}, .name = "Beams", .color = kRed}};
    drawing.restore({line(EntityId{4}, LayerId{3})}, layers, LayerId{3}, 10);
    REQUIRE(drawing.layers().size() == 3);
    // In the order of their ids.
    CHECK(drawing.layers()[0].id == LayerId{});
    CHECK(drawing.layers()[1].name == "Beams");
    CHECK(drawing.layers()[2].name == "Columns");
    CHECK(drawing.currentLayer() == LayerId{3});
    CHECK(drawing.findLayer("old") == nullptr);
    CHECK(drawing.colorOf(*drawing.find(EntityId{4})) == kRed);
    CHECK(drawing.nextLayerId() == LayerId{8});
    CHECK(drawing.nextId() == EntityId{11});

    // A project of version 1: only the layer 0.
    drawing.restore({line(EntityId{2})}, 2);
    REQUIRE(drawing.layers().size() == 1);
    CHECK(drawing.layers().front() == Layer{});
    CHECK(drawing.currentLayer() == LayerId{});
    CHECK(drawing.nextLayerId() == LayerId{1});
}
