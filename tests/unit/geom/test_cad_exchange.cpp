#include <fem/geom/cad_exchange.hpp>
#include <fem/geom/dim_style.hpp>
#include <fem/geom/dimension.hpp>

#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <variant>
#include <vector>

// Feature 020, T01 (design §4, §5.1; REQ-020-01, 05): the format of a CAD
// file from its first bytes, and the report of what stayed out. T02
// (design §5.7, §5.8; REQ-020-02, 07, 14, 17, 19, 21, 28): the edit of an
// import and the entities of an export.

namespace {

using fem::geom::CadEntity;
using fem::geom::CadFormat;
using fem::geom::cadFormatOf;
using fem::geom::CadImport;
using fem::geom::CadLayer;
using fem::geom::Color;
using fem::geom::DimensionEntity;
using fem::geom::DimensionKind;
using fem::geom::Drawing;
using fem::geom::DrawingEdit;
using fem::geom::Entity;
using fem::geom::EntityId;
using fem::geom::exportedEntities;
using fem::geom::importEdit;
using fem::geom::Layer;
using fem::geom::LayerId;
using fem::geom::LineEntity;
using fem::geom::PointEntity;
using fem::geom::Vec3;

constexpr Color kRed{.r = 255, .g = 0, .b = 0};
constexpr Color kBlue{.r = 0, .g = 0, .b = 255};

CadEntity line(double x, std::optional<std::size_t> layer = std::nullopt,
               std::optional<Color> color = std::nullopt)
{
    return CadEntity{.shape = LineEntity{.start = Vec3(x, 0, 0), .end = Vec3(x, 1, 0)},
                     .layer = layer,
                     .color = color};
}

CadEntity aligned(std::string style)
{
    return CadEntity{.shape = DimensionEntity{.kind = DimensionKind::Aligned,
                                              .origins = {Vec3(0, 0, 0), Vec3(10, 0, 0)},
                                              .line = Vec3(5, 3, 0)},
                     .dimStyle = std::move(style)};
}

// Adds a layer the panel's way and makes it current when asked.
LayerId addLayer(Drawing& drawing, std::string_view name, bool current = false)
{
    DrawingEdit edit = fem::geom::addLayer(drawing, name, kBlue).value();
    drawing.apply(edit);
    const LayerId id = edit.layersAdded.front().id;
    if (current) {
        drawing.apply(fem::geom::setCurrentLayer(drawing, id).value());
    }
    return id;
}
using fem::geom::CadReadReason;
using fem::geom::CadReport;
using fem::geom::CadSkip;

// An IGES start line: 72 columns of text, "S", the sequence number.
std::string igesLine(char section, std::string_view eol)
{
    std::string line(72, ' ');
    line.replace(0, 14, "femapp fixture");
    line += section;
    line += "      1";
    line += eol;
    return line;
}

} // namespace

TEST_CASE("a STEP file is told by its first line", "[cad][format]")
{
    CHECK(cadFormatOf("ISO-10303-21;\nHEADER;\n") == CadFormat::Step);
    CHECK(cadFormatOf("ISO-10303-21;\r\nHEADER;\r\n") == CadFormat::Step);
    CHECK(cadFormatOf("\xEF\xBB\xBF  \r\n\tISO-10303-21;\n") == CadFormat::Step);
    CHECK(cadFormatOf("ISO-10303-21;") == CadFormat::Step);
}

TEST_CASE("an IGES file is told by the column 73 of its first line", "[cad][format]")
{
    CHECK(cadFormatOf(igesLine('S', "\n") + igesLine('G', "\n")) == CadFormat::Iges);
    CHECK(cadFormatOf(igesLine('S', "\r\n") + igesLine('G', "\r\n")) == CadFormat::Iges);
    CHECK(cadFormatOf("\n   \n" + igesLine('S', "\n")) == CadFormat::Iges);
    CHECK(cadFormatOf("\xEF\xBB\xBF" + igesLine('S', "\n")) == CadFormat::Iges);

    // A compressed IGES ("C"), a line too long or too short: not IGES.
    CHECK(cadFormatOf(igesLine('C', "\n")).error().reason == CadReadReason::WrongFormat);
    CHECK(cadFormatOf(std::string(72, ' ') + "S       1   extra\n").error().reason ==
          CadReadReason::WrongFormat);
    CHECK(cadFormatOf(std::string(40, ' ') + "S\n").error().reason == CadReadReason::WrongFormat);
}

TEST_CASE("a DXF file is told by its first section", "[cad][format]")
{
    CHECK(cadFormatOf("0\nSECTION\n2\nHEADER\n") == CadFormat::Dxf);
    CHECK(cadFormatOf("  0\r\nSECTION\r\n  2\r\nENTITIES\r\n") == CadFormat::Dxf);
    CHECK(cadFormatOf("\xEF\xBB\xBF\n\n  0\nSECTION  \n") == CadFormat::Dxf);
    CHECK(cadFormatOf("999\nmade by hand\n999\nsecond comment\n0\nSECTION\n") == CadFormat::Dxf);

    CHECK(cadFormatOf("0\nEOF\n").error().reason == CadReadReason::WrongFormat);
    CHECK(cadFormatOf("0\n").error().reason == CadReadReason::WrongFormat);
    CHECK(cadFormatOf("999\nonly a comment\n").error().reason == CadReadReason::WrongFormat);
}

TEST_CASE("a DWG and a binary DXF are named in the refusal", "[cad][format]")
{
    const auto dwg = cadFormatOf(std::string_view("AC1032\0\0\0\0\0\x0f", 12));
    REQUIRE_FALSE(dwg.has_value());
    CHECK(dwg.error().reason == CadReadReason::UnsupportedVersion);
    CHECK(dwg.error().detail == fem::geom::kDwgFormat);

    const auto binary = cadFormatOf(std::string_view("AutoCAD Binary DXF\r\n\x1a\0", 22));
    REQUIRE_FALSE(binary.has_value());
    CHECK(binary.error().reason == CadReadReason::UnsupportedVersion);
    CHECK(binary.error().detail == fem::geom::kBinaryDxfFormat);

    // "AC10" without two digits is not a DWG.
    CHECK(cadFormatOf("AC10xx").error().reason == CadReadReason::WrongFormat);
}

TEST_CASE("empty and unknown contents are the wrong format", "[cad][format]")
{
    CHECK(cadFormatOf("").error().reason == CadReadReason::WrongFormat);
    CHECK(cadFormatOf("   \n\r\n").error().reason == CadReadReason::WrongFormat);
    CHECK(cadFormatOf("\xEF\xBB\xBF").error().reason == CadReadReason::WrongFormat);
    CHECK(cadFormatOf("solid cube\n  facet normal 0 0 1\n").error().reason ==
          CadReadReason::WrongFormat);
    CHECK(cadFormatOf(std::string_view("\x89PNG\r\n\x1a\n", 8)).error().reason ==
          CadReadReason::WrongFormat);
    CHECK(cadFormatOf("ISO-10303-2").error().reason == CadReadReason::WrongFormat);
}

TEST_CASE("the report gathers what stayed out by type and reason", "[cad][report]")
{
    CadReport report;
    report.skip("MTEXT", CadSkip::Unsupported, 3);
    report.skip("MTEXT", CadSkip::Unsupported);
    report.skip("MTEXT", CadSkip::PaperSpace);
    report.skip("solid", CadSkip::Invalid, 1, "bracket");
    report.skip("solid", CadSkip::Invalid, 1);

    REQUIRE(report.skipped.size() == 3);
    CHECK(report.skipped[0].type == "MTEXT");
    CHECK(report.skipped[0].reason == CadSkip::Unsupported);
    CHECK(report.skipped[0].count == 4);
    CHECK(report.skipped[1].reason == CadSkip::PaperSpace);
    CHECK(report.skipped[1].count == 1);
    CHECK(report.skipped[2].count == 2);
    CHECK(report.skipped[2].names == std::vector<std::string>{"bracket"});

    // Only the first 20 names are kept.
    for (int i = 0; i < 30; ++i) {
        report.skip("face", CadSkip::OpenShell, 1, "part " + std::to_string(i));
    }
    CHECK(report.skipped[3].count == 30);
    CHECK(report.skipped[3].names.size() == 20);
    CHECK(report.skipped[3].names.back() == "part 19");
}

TEST_CASE("an import is one edit with layers matched by name", "[cad][import]")
{
    Drawing drawing;
    const LayerId walls = addLayer(drawing, "Walls");
    const LayerId current = addLayer(drawing, "work", true);
    DrawingEdit point;
    point.added.push_back(Entity{.id = drawing.nextId(), .shape = PointEntity{}});
    drawing.apply(point);
    const std::size_t before = drawing.size();
    const std::uint64_t revision = drawing.revision();
    const std::vector<Layer> layersBefore(drawing.layers().begin(), drawing.layers().end());

    CadImport imported;
    imported.layers = {
        CadLayer{.name = "WALLS", .color = kRed, .visible = false, .locked = true},   // 0: existing
        CadLayer{.name = " Beams ", .color = kRed, .visible = false, .locked = true}, // 1: new
        CadLayer{.name = "beams"},                  // 2: same as 1
        CadLayer{.name = "0", .color = kRed},       // 3: layer "0"
        CadLayer{.name = "  "},                     // 4: no name
        CadLayer{.name = "unused", .color = kBlue}, // 5: new
    };
    imported.entities = {line(0, 0), line(1, 1, kRed), line(2, 2), line(3, 3),
                         line(4, 4), line(5),          line(6, 99)};

    const DrawingEdit edit = importEdit(drawing, imported);
    REQUIRE(edit.added.size() == 7);
    CHECK(edit.removed.empty());
    CHECK(edit.layersRemoved.empty());
    CHECK_FALSE(edit.current.has_value());

    // The new layers, as the file has them, once each; the others untouched.
    REQUIRE(edit.layersAdded.size() == 2);
    const Layer& beams = edit.layersAdded[0];
    CHECK(beams.name == "Beams");
    CHECK(beams.color == kRed);
    CHECK_FALSE(beams.visible);
    CHECK(beams.locked);
    CHECK(edit.layersAdded[1].name == "unused");
    CHECK(drawing.findLayer(beams.id) == nullptr); // not applied yet

    CHECK(edit.added[0].layer == walls);
    CHECK(edit.added[1].layer == beams.id);
    CHECK(edit.added[1].color == kRed);
    CHECK(edit.added[2].layer == beams.id);
    CHECK(edit.added[3].layer == LayerId{0});
    CHECK(edit.added[4].layer == current); // a layer without a name
    CHECK(edit.added[5].layer == current); // no layer
    CHECK(edit.added[6].layer == current); // an index out of the table
    CHECK_FALSE(edit.added[0].color.has_value());

    // Fresh ids, none taken, all distinct.
    std::vector<std::uint64_t> ids;
    for (const Entity& e : edit.added) {
        CHECK(drawing.find(e.id) == nullptr);
        ids.push_back(static_cast<std::uint64_t>(e.id));
    }
    std::ranges::sort(ids);
    CHECK(std::ranges::adjacent_find(ids) == ids.end());

    // One step: applied, then reverted, the drawing is as it was.
    drawing.apply(edit);
    CHECK(drawing.size() == before + 7);
    CHECK(drawing.findLayer("beams") != nullptr);
    CHECK(*drawing.findLayer(walls) == layersBefore[1]);
    CHECK(drawing.findLayer(LayerId{0})->color == Color{});
    drawing.revert(edit);
    CHECK(drawing.size() == before);
    CHECK(drawing.revision() == revision);
    CHECK(std::ranges::equal(drawing.layers(), layersBefore));
}

TEST_CASE("an import with nothing in it gives no edit", "[cad][import]")
{
    Drawing drawing;
    CHECK(importEdit(drawing, CadImport{}).empty());

    CadImport onlyLayers;
    onlyLayers.layers = {CadLayer{.name = "Walls"}};
    CHECK(importEdit(drawing, onlyLayers).empty());
    CHECK(drawing.layers().size() == 1);
}

TEST_CASE("an imported dimension takes the style of its name", "[cad][import]")
{
    Drawing drawing;
    DrawingEdit added = fem::geom::addDimStyle(drawing, "ISO-25").value();
    drawing.apply(added);
    fem::geom::DimStyle iso = added.stylesAdded.front();
    iso.textHeight = 5.0;
    drawing.apply(fem::geom::changeDimStyle(drawing, iso).value());

    CadImport imported;
    imported.entities = {aligned("iso-25"), aligned("Unknown"), aligned("")};
    const DrawingEdit edit = importEdit(drawing, imported);
    REQUIRE(edit.added.size() == 3);
    CHECK(edit.stylesAdded.empty());

    const auto& named = std::get<DimensionEntity>(edit.added[0].shape);
    CHECK(named.style == iso.id);
    CHECK(named.anchors.size() == 2);
    CHECK_FALSE(named.anchors[0].has_value());
    CHECK_FALSE(named.graphics.lines.empty());
    CHECK(named.graphics == fem::geom::dimensionGraphics(named, *drawing.findDimStyle(iso.id)));

    for (std::size_t i = 1; i < 3; ++i) {
        const auto& other = std::get<DimensionEntity>(edit.added[i].shape);
        CHECK(other.style == drawing.currentDimStyle());
        CHECK(other.graphics ==
              fem::geom::dimensionGraphics(other, *drawing.findDimStyle(other.style)));
    }
    // The style of the file changes the text height of the drawn text.
    CHECK_FALSE(named.graphics == std::get<DimensionEntity>(edit.added[1].shape).graphics);
}

TEST_CASE("the entities of an export, all or the selection", "[cad][export]")
{
    Drawing drawing;
    DrawingEdit edit;
    for (int i = 0; i < 4; ++i) {
        edit.added.push_back(
            Entity{.id = drawing.nextId(), .shape = PointEntity{.position = Vec3(i, 0, 0)}});
    }
    drawing.apply(edit);
    const std::array<EntityId, 4> ids{edit.added[0].id, edit.added[1].id, edit.added[2].id,
                                      edit.added[3].id};

    const auto all = exportedEntities(drawing, {});
    REQUIRE(all.size() == 4);
    for (std::size_t i = 0; i < 4; ++i) {
        CHECK(all[i]->id == ids[i]);
    }

    // In the order of the drawing, once each, without the unknown ids.
    const std::array<EntityId, 4> chosen{ids[3], ids[1], ids[3], EntityId{999}};
    const auto some = exportedEntities(drawing, chosen);
    REQUIRE(some.size() == 2);
    CHECK(some[0]->id == ids[1]);
    CHECK(some[1]->id == ids[3]);

    const std::array<EntityId, 1> unknown{EntityId{999}};
    CHECK(exportedEntities(drawing, unknown).empty());
    CHECK(exportedEntities(Drawing{}, {}).empty());
}
