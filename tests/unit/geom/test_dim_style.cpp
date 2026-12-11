// Feature 018: the dimension styles of a drawing (REQ-018-25 to 28; design
// §4.2, §5.2).

#include <fem/geom/dim_style.hpp>
#include <fem/geom/dimension.hpp>
#include <fem/geom/drawing.hpp>

#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <optional>
#include <utility>
#include <variant>
#include <vector>

using fem::geom::DimensionEntity;
using fem::geom::DimStyle;
using fem::geom::DimStyleId;
using fem::geom::DimStyleRefusal;
using fem::geom::Drawing;
using fem::geom::DrawingEdit;
using fem::geom::Entity;
using fem::geom::EntityId;
using fem::geom::LayerId;
using fem::geom::Vec3;

namespace {

// A drawing with a dimension of the style `style` (made, if new, as a copy
// of the Standard named "S"), drawn with it.
EntityId addDimension(Drawing& drawing, DimStyleId style)
{
    DimensionEntity d{.origins = {Vec3(0, 0, 0), Vec3(40, 0, 0)},
                      .line = Vec3(20, 5, 0),
                      .style = style,
                      .anchors = {std::nullopt, std::nullopt}};
    fem::geom::refreshGraphics(d, *drawing.findDimStyle(style));
    const EntityId id = drawing.nextId();
    drawing.apply({.removed = {}, .added = {{.id = id, .shape = d}}});
    return id;
}

const DimensionEntity& dimension(const Drawing& drawing, EntityId id)
{
    return std::get<DimensionEntity>(drawing.find(id)->shape);
}

} // namespace

// T02: the table in the Drawing.
TEST_CASE("a new drawing has the Standard style, current", "[geom][dimstyle]")
{
    const Drawing drawing;
    REQUIRE(drawing.dimStyles().size() == 1);
    const DimStyle& standard = drawing.dimStyles().front();
    CHECK(standard == DimStyle{});
    CHECK(standard.id == DimStyleId{});
    CHECK(standard.name == "Standard");
    CHECK(drawing.currentDimStyle() == DimStyleId{});
    CHECK(drawing.findDimStyle(DimStyleId{}) == &standard);
    CHECK(drawing.findDimStyle("STANDARD") == &standard);
    CHECK(drawing.findDimStyle(DimStyleId{7}) == nullptr);
    CHECK(drawing.findDimStyle("Other") == nullptr);
}

TEST_CASE("the styles and the current one are applied and undone", "[geom][dimstyle]")
{
    Drawing drawing;
    const DimStyleId id = drawing.nextDimStyleId();
    CHECK(id == DimStyleId{1});
    DimStyle large{.id = id, .name = "Large", .textHeight = 5.0};
    DrawingEdit add;
    add.stylesAdded.push_back(large);
    add.currentStyle = std::pair{DimStyleId{}, id};
    CHECK_FALSE(add.empty());
    drawing.apply(add);
    REQUIRE(drawing.dimStyles().size() == 2);
    CHECK(drawing.dimStyles()[1] == large);
    CHECK(drawing.currentDimStyle() == id);

    // A change: the style taken out as it was and put in as it is.
    DimStyle larger = large;
    larger.textHeight = 7.0;
    DrawingEdit change;
    change.stylesRemoved.push_back(large);
    change.stylesAdded.push_back(larger);
    drawing.apply(change);
    CHECK(drawing.findDimStyle(id)->textHeight == 7.0);

    drawing.revert(change);
    CHECK(drawing.findDimStyle(id)->textHeight == 5.0);
    drawing.revert(add);
    CHECK(drawing.dimStyles().size() == 1);
    CHECK(drawing.currentDimStyle() == DimStyleId{});
    // Ids are never reused, also after the undo.
    CHECK(drawing.nextDimStyleId() == DimStyleId{2});
    drawing.apply(add);
    CHECK(drawing.currentDimStyle() == id);
}

TEST_CASE("the style changes fold into one edit", "[geom][dimstyle]")
{
    Drawing drawing;
    const DimStyleId id = drawing.nextDimStyleId();
    DrawingEdit add;
    add.stylesAdded.push_back({.id = id, .name = "A"});
    add.currentStyle = std::pair{DimStyleId{}, id};
    DrawingEdit change;
    change.stylesRemoved.push_back({.id = id, .name = "A"});
    change.stylesAdded.push_back({.id = id, .name = "B"});
    change.currentStyle = std::pair{id, DimStyleId{}};
    DrawingEdit both = add;
    both.append(change);
    // What `add` made and `change` took out again just goes.
    CHECK(both.stylesRemoved.empty());
    REQUIRE(both.stylesAdded.size() == 1);
    CHECK(both.stylesAdded[0].name == "B");
    CHECK(both.currentStyle == std::pair{DimStyleId{}, DimStyleId{}});
    drawing.apply(both);
    CHECK(drawing.findDimStyle(id)->name == "B");
    drawing.revert(both);
    CHECK(drawing.findDimStyle(id) == nullptr);
}

TEST_CASE("a drawing is restored with its styles", "[geom][dimstyle][project]")
{
    Drawing drawing;
    const DimStyleId a{3};
    drawing.restore({}, {fem::geom::Layer{}}, LayerId{},
                    {DimStyle{.id = a, .name = "Three"}, DimStyle{}}, a, 0);
    REQUIRE(drawing.dimStyles().size() == 2);
    CHECK(drawing.dimStyles().front().id == DimStyleId{});
    CHECK(drawing.currentDimStyle() == a);
    // The next id after the largest one.
    CHECK(drawing.nextDimStyleId() == DimStyleId{4});
    // Without styles: only the Standard.
    drawing.restore({}, 0);
    CHECK(drawing.dimStyles().size() == 1);
    CHECK(drawing.currentDimStyle() == DimStyleId{});
}

// T10: the changes of the table, their refusals and the dimensions drawn
// again.
TEST_CASE("a style is added as a copy of the current one", "[geom][dimstyle]")
{
    Drawing drawing;
    DimStyle standard = drawing.dimStyles().front();
    standard.textHeight = 3.5;
    drawing.apply(fem::geom::changeDimStyle(drawing, standard).value());
    const auto add = fem::geom::addDimStyle(drawing, "  Large  ");
    REQUIRE(add.has_value());
    drawing.apply(*add);
    const DimStyle* large = drawing.findDimStyle("large");
    REQUIRE(large != nullptr);
    CHECK(large->name == "Large");
    CHECK(large->id != DimStyleId{});
    CHECK(large->textHeight == 3.5);
    // Refused names: empty, taken (capitals aside).
    CHECK(fem::geom::addDimStyle(drawing, "  ").error().reason == DimStyleRefusal::EmptyName);
    CHECK(fem::geom::addDimStyle(drawing, "STANDARD").error().reason == DimStyleRefusal::NameTaken);
    drawing.revert(*add);
    CHECK(drawing.findDimStyle("Large") == nullptr);
}

TEST_CASE("a changed style draws its dimensions again in the same edit", "[geom][dimstyle]")
{
    Drawing drawing;
    drawing.apply(fem::geom::addDimStyle(drawing, "S").value());
    const DimStyleId s = drawing.findDimStyle("S")->id;
    const EntityId mine = addDimension(drawing, s);
    const EntityId other = addDimension(drawing, DimStyleId{});
    const auto before = dimension(drawing, mine).graphics;
    DimStyle changed = *drawing.findDimStyle(s);
    changed.arrowSize = 5.0;
    changed.name = "Big";
    const auto change = fem::geom::changeDimStyle(drawing, changed);
    REQUIRE(change.has_value());
    // The style and its one dimension: one undo step.
    CHECK(change->stylesAdded.size() == 1);
    REQUIRE(change->added.size() == 1);
    CHECK(change->added[0].id == mine);
    drawing.apply(*change);
    CHECK(drawing.findDimStyle(s)->name == "Big");
    const auto& after = dimension(drawing, mine).graphics;
    CHECK(after.triangles != before.triangles);
    CHECK(after == fem::geom::dimensionGraphics(dimension(drawing, mine), changed));
    CHECK(dimension(drawing, other).graphics ==
          fem::geom::dimensionGraphics(dimension(drawing, other), DimStyle{}));
    drawing.revert(*change);
    CHECK(dimension(drawing, mine).graphics == before);
    // Nothing changed: an empty edit.
    CHECK(fem::geom::changeDimStyle(drawing, *drawing.findDimStyle(s))->empty());
}

TEST_CASE("the refusals of a style change leave everything as it was", "[geom][dimstyle]")
{
    Drawing drawing;
    drawing.apply(fem::geom::addDimStyle(drawing, "S").value());
    const DimStyleId s = drawing.findDimStyle("S")->id;
    const auto refusal = [&](const DimStyle& style) {
        const auto result = fem::geom::changeDimStyle(drawing, style);
        REQUIRE_FALSE(result.has_value());
        return result.error().reason;
    };
    DimStyle standard = drawing.dimStyles().front();
    standard.name = "Mine";
    CHECK(refusal(standard) == DimStyleRefusal::Standard);
    DimStyle style = *drawing.findDimStyle(s);
    style.name = "standard";
    CHECK(refusal(style) == DimStyleRefusal::NameTaken);
    style.name = "";
    CHECK(refusal(style) == DimStyleRefusal::EmptyName);
    const auto outOf = [&](auto set) {
        DimStyle bad = *drawing.findDimStyle(s);
        set(bad);
        return refusal(bad);
    };
    CHECK(outOf([](DimStyle& b) { b.textHeight = 0.0; }) == DimStyleRefusal::OutOfRange);
    CHECK(outOf([](DimStyle& b) { b.arrowSize = -1.0; }) == DimStyleRefusal::OutOfRange);
    CHECK(outOf([](DimStyle& b) { b.decimals = 9; }) == DimStyleRefusal::OutOfRange);
    CHECK(outOf([](DimStyle& b) { b.angleDecimals = -1; }) == DimStyleRefusal::OutOfRange);
    CHECK(outOf([](DimStyle& b) { b.scale = 0.0; }) == DimStyleRefusal::OutOfRange);
    CHECK(outOf([](DimStyle& b) { b.textGap = std::nan(""); }) == DimStyleRefusal::OutOfRange);
    DimStyle unknown;
    unknown.id = DimStyleId{42};
    CHECK(refusal(unknown) == DimStyleRefusal::UnknownStyle);
    // The Standard keeps its name, but its values change.
    standard = drawing.dimStyles().front();
    standard.decimals = 4;
    CHECK(fem::geom::changeDimStyle(drawing, standard).has_value());
}

TEST_CASE("a style is deleted only when unused, not current and not the Standard",
          "[geom][dimstyle]")
{
    Drawing drawing;
    drawing.apply(fem::geom::addDimStyle(drawing, "S").value());
    const DimStyleId s = drawing.findDimStyle("S")->id;
    CHECK(fem::geom::deleteDimStyle(drawing, DimStyleId{}).error().reason ==
          DimStyleRefusal::Standard);
    CHECK(fem::geom::deleteDimStyle(drawing, DimStyleId{9}).error().reason ==
          DimStyleRefusal::UnknownStyle);
    const auto current = fem::geom::setCurrentDimStyle(drawing, s);
    REQUIRE(current.has_value());
    drawing.apply(*current);
    CHECK(drawing.currentDimStyle() == s);
    CHECK(fem::geom::deleteDimStyle(drawing, s).error().reason == DimStyleRefusal::Current);
    drawing.revert(*current);
    CHECK(drawing.currentDimStyle() == DimStyleId{});
    addDimension(drawing, s);
    addDimension(drawing, s);
    const auto used = fem::geom::deleteDimStyle(drawing, s);
    REQUIRE_FALSE(used.has_value());
    CHECK(used.error().reason == DimStyleRefusal::InUse);
    CHECK(used.error().dimensions == 2);
    CHECK(fem::geom::setCurrentDimStyle(drawing, DimStyleId{8}).error().reason ==
          DimStyleRefusal::UnknownStyle);
    CHECK(fem::geom::setCurrentDimStyle(drawing, DimStyleId{})->empty());

    Drawing empty;
    empty.apply(fem::geom::addDimStyle(empty, "T").value());
    const DimStyleId t = empty.findDimStyle("T")->id;
    const auto erase = fem::geom::deleteDimStyle(empty, t);
    REQUIRE(erase.has_value());
    empty.apply(*erase);
    CHECK(empty.findDimStyle(t) == nullptr);
    empty.revert(*erase);
    CHECK(empty.findDimStyle(t) != nullptr);
}

TEST_CASE("the style and the text of chosen dimensions", "[geom][dimstyle]")
{
    Drawing drawing;
    drawing.apply(fem::geom::addDimStyle(drawing, "S").value());
    DimStyle s = *drawing.findDimStyle("S");
    s.decimals = 0;
    drawing.apply(fem::geom::changeDimStyle(drawing, s).value());
    const EntityId a = addDimension(drawing, DimStyleId{});
    const EntityId b = addDimension(drawing, DimStyleId{});
    const EntityId line = drawing.nextId();
    drawing.apply({.removed = {}, .added = {{.id = line, .shape = fem::geom::LineEntity{}}}});
    const std::vector<EntityId> chosen{a, line, EntityId{77}};
    const DrawingEdit style = fem::geom::assignDimStyle(drawing, chosen, s.id);
    REQUIRE(style.added.size() == 1);
    drawing.apply(style);
    CHECK(dimension(drawing, a).style == s.id);
    CHECK(dimension(drawing, b).style == DimStyleId{});
    CHECK(fem::geom::textOf(dimension(drawing, a), s) == "40");
    CHECK(dimension(drawing, a).graphics == fem::geom::dimensionGraphics(dimension(drawing, a), s));
    // Already so: nothing.
    CHECK(fem::geom::assignDimStyle(drawing, chosen, s.id).empty());
    CHECK(fem::geom::assignDimStyle(drawing, chosen, DimStyleId{55}).empty());

    const std::vector<EntityId> both{a, b};
    const DrawingEdit text = fem::geom::assignDimText(drawing, both, "<> max");
    CHECK(text.added.size() == 2);
    drawing.apply(text);
    CHECK(fem::geom::textOf(dimension(drawing, b), DimStyle{}) == "40.00 max");
    drawing.revert(text);
    drawing.revert(style);
    CHECK(dimension(drawing, a).style == DimStyleId{});
    CHECK(dimension(drawing, a).text.empty());
}
