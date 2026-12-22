// Feature 020 (T19 to T22): writing DXF (REQ-020-19, 21, 23 to 25, NFR-020-03).

#include <fem/geom/cad_exchange.hpp>
#include <fem/geom/construction.hpp>
#include <fem/geom/dim_style.hpp>
#include <fem/geom/dimension.hpp>
#include <fem/geom/drawing.hpp>
#include <fem/geom/plane_frame.hpp>
#include <fem/geom/solid.hpp>
#include <fem/geom/solid_record.hpp>
#include <fem/geom/surface.hpp>
#include <fem/geom/ucs.hpp>
#include <fem/io/dxf.hpp>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <cstddef>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <map>
#include <numbers>
#include <set>
#include <sstream>
#include <stop_token>
#include <string>
#include <variant>
#include <vector>

namespace {

namespace fs = std::filesystem;
using Catch::Approx;
using namespace fem::geom;

constexpr double kPi = std::numbers::pi;

// NOLINTNEXTLINE(bugprone-exception-escape): the drawing allocates.
struct Built
{
    Drawing drawing;
    std::vector<EntityId> ids;
};

Built built(const std::vector<std::pair<EntityShape, std::optional<Color>>>& shapes,
            const std::string& layerName = "Walls")
{
    Built out;
    DrawingEdit layer = addLayer(out.drawing, layerName, Color{.r = 255, .g = 0, .b = 0}).value();
    out.drawing.apply(layer);
    const LayerId walls = layer.layersAdded.front().id;
    DrawingEdit edit;
    for (const auto& [shape, color] : shapes) {
        Entity entity{.id = out.drawing.nextId(), .shape = shape, .layer = walls, .color = color};
        out.ids.push_back(entity.id);
        edit.added.push_back(std::move(entity));
        // nextId moves on only when applied: one at a time.
        out.drawing.apply(edit);
        edit = DrawingEdit{};
    }
    return out;
}

// T27: with FEMAPP_DXF_AUDIT_DIR set, the DXF written by the tests are kept
// there, for the audit of ezdxf in CI.
void keepForAudit(const std::string& text)
{
    static int count = 0;
    const char* folder = std::getenv("FEMAPP_DXF_AUDIT_DIR");
    if (folder == nullptr || *folder == '\0') {
        return;
    }
    fs::create_directories(folder);
    std::ofstream out(fs::path(folder) / ("written_" + std::to_string(++count) + ".dxf"),
                      std::ios::binary);
    out << text;
}

CadImport roundTrip(const Drawing& drawing, double unit = 1e-3, CadReport* written = nullptr)
{
    const auto all = exportedEntities(drawing, {});
    CadReport report;
    const std::string text = fem::io::dxfText(drawing, all, unit, report);
    keepForAudit(text);
    if (written != nullptr) {
        *written = report;
    }
    auto read = fem::io::parseDxf(text, unit);
    if (!read) {
        FAIL("parseDxf: " << read.error().detail << " at line " << read.error().line);
    }
    return std::move(*read);
}

template <typename T>
std::vector<T> shapes(const CadImport& in)
{
    std::vector<T> out;
    for (const auto& e : in.entities) {
        if (const auto* s = std::get_if<T>(&e.shape)) {
            out.push_back(*s);
        }
    }
    return out;
}

bool near(const Vec3& a, const Vec3& b, double tol = 1e-9)
{
    return (a - b).norm() <= tol * std::max(1.0, b.norm());
}

// The pairs of a DXF text.
std::vector<std::pair<int, std::string>> pairsOf(const std::string& text)
{
    std::vector<std::pair<int, std::string>> out;
    std::istringstream in(text);
    std::string code;
    std::string value;
    while (std::getline(in, code) && std::getline(in, value)) {
        out.emplace_back(std::stoi(code), value);
    }
    return out;
}

} // namespace

TEST_CASE("points, lines, circles and arcs go to DXF and back", "[dxf][write]")
{
    const Vec3 tilted = Vec3(1.0, 2.0, 3.0).normalized();
    const Built b = built({
        {PointEntity{.position = Vec3(1.5, -2.25, 3.125)}, std::nullopt},
        {LineEntity{.start = Vec3(0.1, 0.2, 0.3), .end = Vec3(1e5 / 3.0, 2.0, -7.0)},
         Color{.r = 0, .g = 0, .b = 255}},
        {CircleEntity{.center = Vec3(5, 6, 7), .radius = 2.5, .normal = tilted},
         Color{.r = 1, .g = 2, .b = 3}},
        {ArcEntity{.center = Vec3(1, 1, 0),
                   .radius = 3.0,
                   .normal = Vec3::UnitZ(),
                   .startAngle = 0.25,
                   .endAngle = 2.0},
         std::nullopt},
        {ArcEntity{.center = Vec3(1, 1, 4),
                   .radius = 1.0 / 3.0,
                   .normal = -Vec3::UnitZ(),
                   .startAngle = 1.0,
                   .endAngle = 4.0},
         std::nullopt},
    });
    CadReport written;
    const CadImport in = roundTrip(b.drawing, 1e-3, &written);
    CHECK(written.entities[0] == 1);
    REQUIRE(in.entities.size() == 5);
    CHECK(near(std::get<PointEntity>(in.entities[0].shape).position, Vec3(1.5, -2.25, 3.125)));
    const auto& line = std::get<LineEntity>(in.entities[1].shape);
    CHECK(line.end.x() == 1e5 / 3.0); // the shortest form that reads back the same
    CHECK(in.entities[1].color == Color{.r = 0, .g = 0, .b = 255});
    const auto& circle = std::get<CircleEntity>(in.entities[2].shape);
    CHECK(near(circle.center, Vec3(5, 6, 7)));
    CHECK(near(circle.normal, tilted));
    CHECK(circle.radius == Approx(2.5).epsilon(1e-12));
    CHECK(in.entities[2].color == Color{.r = 1, .g = 2, .b = 3});
    for (std::size_t k = 3; k < 5; ++k) {
        const auto& source = std::get<ArcEntity>(b.drawing.entities()[k].shape);
        const auto& arc = std::get<ArcEntity>(in.entities[k].shape);
        CHECK(near(arc.center, source.center));
        CHECK(near(arc.normal, source.normal));
        CHECK(arc.radius == Approx(source.radius).epsilon(1e-12));
        CHECK(arc.startAngle == Approx(source.startAngle).epsilon(1e-9));
        CHECK(arc.endAngle == Approx(source.endAngle).epsilon(1e-9));
    }
    // The layer, by name, with its color.
    const auto& layer = in.layers[*in.entities[0].layer];
    CHECK(layer.name == "Walls");
    CHECK(layer.color == Color{.r = 255, .g = 0, .b = 0});
    CHECK_FALSE(in.entities[0].color.has_value());
}

TEST_CASE("the structure of the DXF written", "[dxf][write]")
{
    Built b = built({{LineEntity{.start = Vec3::Zero(), .end = Vec3::UnitX()}, std::nullopt}});
    DrawingEdit hidden = addLayer(b.drawing, "Hidden", Color{.r = 10, .g = 20, .b = 30}).value();
    hidden.layersAdded.front().visible = false;
    hidden.layersAdded.front().locked = true;
    b.drawing.apply(hidden);
    DrawingEdit edit;
    edit.added.push_back(Entity{.id = b.drawing.nextId(),
                                .shape = PointEntity{.position = Vec3::Zero()},
                                .layer = hidden.layersAdded.front().id});
    b.drawing.apply(edit);

    CadReport report;
    const auto all = exportedEntities(b.drawing, {});
    const std::string text = fem::io::dxfText(b.drawing, all, 1e-3, report);
    const auto pairs = pairsOf(text);
    std::set<std::string> handles;
    std::set<std::string> owners;
    std::size_t seed = 0;
    for (std::size_t i = 0; i < pairs.size(); ++i) {
        const auto& [code, value] = pairs[i];
        if (code == 5 || code == 105) {
            CHECK(handles.insert(value).second); // unique
        } else if (code == 330 && value != "0") {
            owners.insert(value);
        } else if (code == 9 && value == "$HANDSEED") {
            seed = std::stoul(pairs[i + 1].second, nullptr, 16);
            ++i; // its group 5 is the seed, not a handle
        }
    }
    for (const std::string& owner : owners) {
        CHECK(handles.contains(owner));
    }
    for (const std::string& h : handles) {
        CHECK(std::stoul(h, nullptr, 16) < seed);
    }
    CHECK(text.find("AC1027") != std::string::npos);

    const auto in = fem::io::parseDxf(text, 1e-3);
    REQUIRE(in.has_value());
    CHECK(in->report.fileUnit == 1e-3);
    bool found = false;
    for (const auto& layer : in->layers) {
        if (layer.name == "Hidden") {
            found = true;
            CHECK_FALSE(layer.visible);
            CHECK(layer.locked);
            CHECK(layer.color == Color{.r = 10, .g = 20, .b = 30});
        }
    }
    CHECK(found);

    // $INSUNITS of each unit.
    for (const auto& [unit, code] : std::map<double, std::string>{
             {1e-3, "4"}, {1e-2, "5"}, {1.0, "6"}, {0.0254, "1"}, {0.3048, "2"}, {0.5, "0"}}) {
        CadReport r;
        const auto p = pairsOf(fem::io::dxfText(b.drawing, all, unit, r));
        for (std::size_t i = 0; i + 1 < p.size(); ++i) {
            if (p[i].first == 9 && p[i].second == "$INSUNITS") {
                CHECK(p[i + 1].second == code);
            }
        }
    }
}

TEST_CASE("polylines, ellipses and splines go to DXF and back", "[dxf][write]")
{
    const Vec3 tilted = Vec3(0.0, -1.0, 1.0).normalized();
    const PlaneFrame f = planeFrame(tilted);
    const Vec3 o(3, 4, 5);
    SplineEntity spline{
        .degree = 2,
        .controlPoints = {Vec3(0, 0, 0), Vec3(1, 2, 3), Vec3(2, 0, 1), Vec3(4, 4, 0)},
        .knots = {0, 0, 0, 0.5, 1, 1, 1},
        .weights = {1.0, 0.5, 2.0, 1.0}};
    const Built b = built({
        {PolylineEntity{.vertices = {Vec3(0, 0, 2), Vec3(4, 0, 2), Vec3(4, 3, 2)},
                        .closed = true,
                        .bulges = {0.0, 0.5, -0.25}},
         std::nullopt},
        {PolylineEntity{
             .vertices = {o, o + f.x, o + f.x + f.y}, .bulges = {1.0, 0.0}, .normal = tilted},
         std::nullopt},
        {PolylineEntity{.vertices = {Vec3(0, 0, 0), Vec3(1, 0, 0), Vec3(1, 1, 1)}}, std::nullopt},
        {EllipseEntity{.center = Vec3(1, 2, 3),
                       .majorAxis = 4.0 * f.x,
                       .ratio = 0.25,
                       .normal = tilted,
                       .startParameter = 0.5,
                       .endParameter = 5.0},
         std::nullopt},
        {spline, std::nullopt},
    });
    const CadImport in = roundTrip(b.drawing);
    REQUIRE(in.entities.size() == 5);
    for (std::size_t k = 0; k < 3; ++k) {
        const auto& source = std::get<PolylineEntity>(b.drawing.entities()[k].shape);
        const auto& back = std::get<PolylineEntity>(in.entities[k].shape);
        REQUIRE(back.vertices.size() == source.vertices.size());
        for (std::size_t v = 0; v < source.vertices.size(); ++v) {
            CHECK(near(back.vertices[v], source.vertices[v]));
        }
        CHECK(back.closed == source.closed);
        if (!source.bulges.empty()) {
            CHECK(back.bulges == source.bulges);
            CHECK(near(back.normal, source.normal.normalized()));
        }
    }
    const auto& ellipse = std::get<EllipseEntity>(in.entities[3].shape);
    CHECK(near(ellipse.majorAxis, 4.0 * f.x));
    CHECK(near(ellipse.normal, tilted));
    CHECK(ellipse.ratio == Approx(0.25).epsilon(1e-12));
    CHECK(ellipse.startParameter == Approx(0.5).epsilon(1e-12));
    CHECK(ellipse.endParameter == Approx(5.0).epsilon(1e-12));
    const auto& back = std::get<SplineEntity>(in.entities[4].shape);
    CHECK(back.degree == 2);
    CHECK(back.knots == spline.knots);
    CHECK(back.weights == spline.weights);
    REQUIRE(back.controlPoints.size() == 4);
    CHECK(near(back.controlPoints[1], Vec3(1, 2, 3)));
}

TEST_CASE("regions and solids go to DXF as their edges", "[dxf][write]")
{
    RegionEntity ring{.normal = Vec3::UnitZ(), .loops = {}};
    ring.loops.push_back(
        {RegionEdge{.shape = CircleEntity{.center = Vec3::Zero(), .radius = 5.0}}});
    ring.loops.push_back({RegionEdge{.shape = CircleEntity{.center = Vec3::Zero(), .radius = 2.0},
                                     .reversed = true}});
    const auto cylinder = makeCylinder(Vec3(20, 0, 0), Vec3(20, 0, 10), 3.0, Vec3::UnitX(), 1e-9);
    REQUIRE(cylinder.has_value());
    const Built b = built({{ring, Color{.r = 0, .g = 255, .b = 0}}, {*cylinder, std::nullopt}});
    CadReport written;
    const CadImport in = roundTrip(b.drawing, 1e-3, &written);
    CHECK(written.asEdges == 2);
    const auto circles = shapes<CircleEntity>(in);
    // The two of the ring and the two of the cylinder, no seam.
    REQUIRE(circles.size() == 4);
    CHECK(shapes<LineEntity>(in).empty());
    CHECK(in.entities[0].color == Color{.r = 0, .g = 255, .b = 0});
    CHECK(in.layers[*in.entities[3].layer].name == "Walls");
}

// REQ-027-07: a surface stays out of the DXF, counted as left out.
TEST_CASE("REQ-027-07: surfaces stay out of the DXF, counted", "[dxf][write][surface]")
{
    // Three faces of a box as a surface: the record of the box made into one
    // open shell.
    const auto solid = makeBox({}, Vec3(10, 0, 0), Vec3(1, 1, 1), 1e-9);
    REQUIRE(solid.has_value());
    const auto record = solidRecord(*solid);
    REQUIRE(record.has_value());
    SolidRecord open = *record;
    open.shells = {record->shells[1], 0, 0, 3};
    open.shells.insert(open.shells.end(), record->shells.begin() + 4, record->shells.begin() + 10);
    const auto surface = surfaceFromRecord(open);
    REQUIRE(surface.has_value());

    const Built b = built({{LineEntity{.start = Vec3(0, 0, 0), .end = Vec3(1, 0, 0)}, std::nullopt},
                           {*surface, std::nullopt}});
    CadReport written;
    const CadImport in = roundTrip(b.drawing, 1e-3, &written);
    REQUIRE(written.skipped.size() == 1);
    CHECK(written.skipped[0].type == "surface");
    CHECK(written.skipped[0].reason == CadSkip::Unsupported);
    CHECK(written.skipped[0].count == 1);
    CHECK(written.entities[EntityShape(*surface).index()] == 0);
    CHECK(written.entities[EntityShape(LineEntity{}).index()] == 1);
    // Only the line in the file.
    REQUIRE(in.entities.size() == 1);
    CHECK(shapes<LineEntity>(in).size() == 1);
}

TEST_CASE("dimensions go to DXF and back", "[dxf][write][dimension]")
{
    Drawing drawing;
    const DrawingEdit styleEdit = addDimStyle(drawing, "Arch").value();
    drawing.apply(styleEdit);
    const DimStyleId arch = drawing.findDimStyle("Arch")->id;
    std::vector<DimensionEntity> dims{
        DimensionEntity{.kind = DimensionKind::Linear,
                        .origins = {Vec3(0, 0, 0), Vec3(10, 3, 0)},
                        .line = Vec3(5, 8, 0),
                        .rotation = 0.0},
        DimensionEntity{.kind = DimensionKind::Aligned,
                        .origins = {Vec3(0, 0, 0), Vec3(10, 0, 0)},
                        .line = Vec3(5, 2, 0),
                        .text = "<> mm"},
        DimensionEntity{.kind = DimensionKind::Angular,
                        .origins = {Vec3(0, 0, 0), Vec3(5, 0, 0), Vec3(0, 5, 0)},
                        .line = Vec3(3, 3, 0)},
        DimensionEntity{.kind = DimensionKind::Radius,
                        .origins = {Vec3(1, 1, 0), Vec3(4, 5, 0)},
                        .line = Vec3(6, 7, 0)},
        DimensionEntity{.kind = DimensionKind::Diameter,
                        .origins = {Vec3(0, 0, 0), Vec3(2, 0, 0)},
                        .line = Vec3(4, 1, 0),
                        .textAt = Vec3(5, 5, 0)},
        DimensionEntity{.kind = DimensionKind::Linear,
                        .origins = {Vec3(0, 0, 0), Vec3(10, 3, 0)},
                        .line = Vec3(12, 1, 0),
                        .rotation = kPi / 2.0,
                        .style = arch},
    };
    DrawingEdit edit;
    for (DimensionEntity& d : dims) {
        if (d.style == DimStyleId{}) {
            d.style = drawing.currentDimStyle();
        }
        d.anchors.assign(d.origins.size(), std::nullopt);
        refreshGraphics(d, *drawing.findDimStyle(d.style));
        edit.added.push_back(Entity{.id = drawing.nextId(), .shape = d});
        drawing.apply(edit);
        edit = DrawingEdit{};
    }
    const auto all = exportedEntities(drawing, {});
    CadReport report;
    const std::string text = fem::io::dxfText(drawing, all, 1e-3, report);
    keepForAudit(text);
    const auto in = fem::io::parseDxf(text, 1e-3);
    REQUIRE(in.has_value());
    const auto back = shapes<DimensionEntity>(*in);
    REQUIRE(back.size() == dims.size());
    for (std::size_t k = 0; k < dims.size(); ++k) {
        INFO("dimension " << k);
        CHECK(back[k].kind == dims[k].kind);
        REQUIRE(back[k].origins.size() == dims[k].origins.size());
        for (std::size_t o = 0; o < dims[k].origins.size(); ++o) {
            CHECK(near(back[k].origins[o], dims[k].origins[o]));
        }
        // A radial dimension with its text moved: DXF keeps only the text
        // position (group 11), which becomes the leader point too.
        const bool radialMoved = dims[k].textAt && (dims[k].kind == DimensionKind::Radius ||
                                                    dims[k].kind == DimensionKind::Diameter);
        CHECK(near(back[k].line, radialMoved ? *dims[k].textAt : dims[k].line));
        CHECK(back[k].rotation == Approx(dims[k].rotation).margin(1e-12));
        CHECK(back[k].text == dims[k].text);
        CHECK(back[k].textAt.has_value() == dims[k].textAt.has_value());
        CHECK(in->entities[k].dimStyle == drawing.findDimStyle(dims[k].style)->name);
    }
    // Each has its block, with the lines of its graphics and SOLID arrows.
    std::size_t blocks = 0;
    std::size_t solids = 0;
    for (const auto& [code, value] : pairsOf(text)) {
        blocks += code == 2 && value.starts_with("*D") ? 1 : 0;
        solids += code == 0 && value == "SOLID" ? 1 : 0;
    }
    CHECK(blocks == 3 * dims.size()); // the record, the BLOCK and the DIMENSION
    CHECK(solids > 0);
}

TEST_CASE("writeDxf through a temporary file", "[dxf][write]")
{
    const Built b =
        built({{LineEntity{.start = Vec3::Zero(), .end = Vec3::UnitX()}, std::nullopt}});
    const auto all = exportedEntities(b.drawing, {});
    const fs::path folder = fs::temp_directory_path() / "femapp_dxf_write";
    fs::remove_all(folder);
    fs::create_directories(folder);
    const fs::path file = folder / "out.dxf";

    std::vector<double> seen;
    const auto written = fem::io::writeDxf(
        b.drawing, all, file, 1e-3, CadProgress{.report = [&](double f) { seen.push_back(f); }});
    REQUIRE(written.has_value());
    CHECK(written->entities[1] == 1);
    CHECK_FALSE(fs::exists(folder / "out.dxf.tmp"));
    CHECK(seen.back() == 1.0);
    std::ifstream in(file, std::ios::binary);
    const std::string content{std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>()};
    CadReport report;
    CHECK(content == fem::io::dxfText(b.drawing, all, 1e-3, report));
    in.close();

    const auto nothing = fem::io::writeDxf(b.drawing, {}, folder / "none.dxf", 1e-3, {});
    REQUIRE_FALSE(nothing.has_value());
    CHECK(nothing.error().reason == CadWriteReason::Nothing);
    CHECK_FALSE(fs::exists(folder / "none.dxf"));

    std::stop_source stop;
    stop.request_stop();
    const auto stopped =
        fem::io::writeDxf(b.drawing, all, file, 1e-3, CadProgress{.stop = stop.get_token()});
    REQUIRE_FALSE(stopped.has_value());
    CHECK(stopped.error().reason == CadWriteReason::Cancelled);
    CHECK_FALSE(fs::exists(folder / "out.dxf.tmp"));
    CHECK(fs::file_size(file) == content.size()); // the file before stays

    const auto nowhere = fem::io::writeDxf(b.drawing, all, folder / "no" / "such.dxf", 1e-3, {});
    REQUIRE_FALSE(nowhere.has_value());
    CHECK(nowhere.error().reason == CadWriteReason::CannotWrite);
    fs::remove_all(folder);
}
