// Feature 026, T13 (REQ-026-26; design §5.11): version 10 of the project
// file, in both formats: the mesh options of the solids, the sweep of the
// regions, the solid face targets, and the solid faces and the ones left out
// in the mesh map; a version 9 file opens with the defaults; the faces of a
// solid keep their numbers.

#include "binary_format.hpp"
#include "checked.hpp"
#include "json_codec.hpp"
#include "text_format.hpp"

#include <fem/core/element_type.hpp>
#include <fem/core/mesh.hpp>
#include <fem/core/mesh_builder.hpp>
#include <fem/core/static_analysis.hpp>
#include <fem/geom/drawing.hpp>
#include <fem/geom/region.hpp>
#include <fem/geom/solid.hpp>
#include <fem/io/project.hpp>
#include <fem/mesher/line_mesher.hpp>
#include <fem/mesher/sweep_mesher.hpp>
#include <fem/setup/analysis.hpp>
#include <fem/setup/build.hpp>
#include <fem/setup/document.hpp>

#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>
#include <nlohmann/json.hpp>
#include <tl/expected.hpp>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <array>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <numbers>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <variant>
#include <vector>

namespace {

namespace core = fem::core;
namespace detail = fem::io::detail;
namespace geom = fem::geom;
namespace mesher = fem::mesher;
namespace setup = fem::setup;
using fem::io::Project;
using fem::io::ProjectError;
using fem::io::ProjectFormat;
using fem::io::test::checked;
using geom::EntityId;
using geom::Vec3;
using Json = nlohmann::json;

constexpr double kTol = 1e-9;

template <typename T, typename E>
const T& value(const tl::expected<T, E>& expected)
{
    REQUIRE(expected.has_value());
    if (!expected.has_value()) {
        throw std::logic_error("no value");
    }
    return *expected;
}

void add(geom::Drawing& drawing, geom::EntityShape shape)
{
    drawing.apply({.removed = {}, .added = {{.id = drawing.nextId(), .shape = std::move(shape)}}});
}

// Every option of a solid away from its default. 0.6 and 0.8 are not exact:
// a unit vector only to the rounding.
geom::SolidMeshOptions solidOptions()
{
    return {.size = 0.1,
            .element = geom::RegionElement::Tri,
            .method = geom::RegionMethod::Structured,
            .layers = {.count = 7, .grading = geom::LayerOptions::Grading::Both, .ratio = 2.5},
            .mode = geom::SweepKind::Revolution,
            .direction = Vec3(0.6, 0.0, -0.8)};
}

geom::RegionSweep extrusion()
{
    geom::RegionSweep sweep;
    sweep.vector = Vec3(0.1, 1.0 / 3.0, -4);
    sweep.layers.count = 3;
    return sweep;
}

geom::RegionSweep revolution()
{
    geom::RegionSweep sweep;
    sweep.kind = geom::SweepKind::Revolution;
    sweep.axisPoint = Vec3(-1.0 / 3.0, 2, 0);
    sweep.axisDirection = Vec3(1, 2, 0).normalized();
    sweep.angle = 2.0 * std::numbers::pi;
    sweep.layers.grading = geom::LayerOptions::Grading::Start;
    sweep.layers.ratio = 1.5;
    return sweep;
}

geom::RegionEntity disc(double x)
{
    return value(geom::profileOf(geom::CircleEntity{.center = Vec3(x, 0, 0), .radius = 1.0}, kTol));
}

// Entities 1 to 3: the same box, with options, with others and with none;
// 4 to 6: a disc extruded, one revolved and one without a sweep.
geom::Drawing sweptDrawing()
{
    geom::Drawing drawing;
    const geom::SolidEntity box =
        value(geom::makeBox(geom::WorkPlane{}, Vec3::Zero(), Vec3(4, 2, 2), kTol));
    geom::SolidEntity first = box;
    first.mesh = solidOptions();
    geom::SolidEntity second = box;
    second.mesh.mode = geom::SweepKind::Extrusion;
    add(drawing, first);
    add(drawing, second);
    add(drawing, box);
    geom::RegionEntity region = disc(10);
    region.mesh.sweep = extrusion();
    region.mesh.element = geom::RegionElement::Tri;
    add(drawing, region);
    region = disc(20);
    region.mesh.sweep = revolution();
    add(drawing, region);
    add(drawing, disc(30));
    return drawing;
}

// By index: a Line2, a unit Hex8 and a Wedge6 on its face x = 1.
std::shared_ptr<const core::Mesh> sweptMesh()
{
    core::MeshBuilder builder;
    const std::array<Vec3, 10> points{Vec3(0, 0, 0), Vec3(1, 0, 0), Vec3(1, 1, 0), Vec3(0, 1, 0),
                                      Vec3(0, 0, 1), Vec3(1, 0, 1), Vec3(1, 1, 1), Vec3(0, 1, 1),
                                      Vec3(2, 0, 0), Vec3(2, 0, 1)};
    for (std::size_t i = 0; i < points.size(); ++i) {
        (void)value(builder.addNode(static_cast<core::ExternalId>(i + 1), points.at(i)));
    }
    const std::array<core::ExternalId, 2> line{1, 9};
    const std::array<core::ExternalId, 8> hex{1, 2, 3, 4, 5, 6, 7, 8};
    const std::array<core::ExternalId, 6> wedge{2, 9, 3, 6, 10, 7};
    (void)value(builder.addElement(core::ElementType::Line2, 1, line));
    (void)value(builder.addElement(core::ElementType::Hex8, 2, hex));
    (void)value(builder.addElement(core::ElementType::Wedge6, 3, wedge));
    auto mesh = std::make_shared<const core::Mesh>(value(builder.build()));
    REQUIRE(mesh->elementType(1) == core::ElementType::Hex8);
    REQUIRE(mesh->elementType(2) == core::ElementType::Wedge6);
    return mesh;
}

constexpr core::ElementIndex kBar = 0;
constexpr core::ElementIndex kHex = 1;
constexpr core::ElementIndex kWedge = 2;

std::vector<mesher::SolidFaceOrigin> solidFaces()
{
    return {{.solid = EntityId{1}, .face = 0, .faces = {{.element = kHex, .face = 0}}},
            {.solid = EntityId{1}, .face = 5, .faces = {}},
            {.solid = EntityId{4},
             .face = 2,
             .faces = {{.element = kHex, .face = 5}, {.element = kWedge, .face = 4}}}};
}

// One of each reason.
std::vector<std::pair<EntityId, mesher::SweepLeftOut>> leftOut()
{
    using Why = mesher::SweepLeftOut;
    return {{EntityId{2}, Why::NotSweepable},
            {EntityId{3}, Why::ModeNotAvailable},
            {EntityId{5}, Why::ZeroSize},
            {EntityId{6}, Why::DirectionInPlane},
            {EntityId{7}, Why::AxisOutOfPlane},
            {EntityId{8}, Why::AxisCrosses},
            {EntityId{9}, Why::Failed},
            {EntityId{10}, Why::SectionFailed},
            {EntityId{1ULL << 40U}, Why::Inverted}};
}

setup::Targets faceTargets()
{
    setup::Targets targets;
    targets.solidFaces = {{.solid = EntityId{1}, .face = 0},
                          {.solid = EntityId{1}, .face = setup::kLostFace},
                          {.solid = EntityId{4}, .face = 12}};
    return targets;
}

constexpr std::uint64_t kLoadCase = 1;

Project sweptProject()
{
    Project project;
    project.drawing = sweptDrawing();
    std::vector<setup::Item> items;
    items.emplace_back(setup::LoadCase{.id = setup::ItemId{kLoadCase}, .name = "G"});
    items.emplace_back(
        setup::LoadItem{.id = setup::ItemId{2},
                        .loadCase = setup::ItemId{kLoadCase},
                        .targets = faceTargets(),
                        .action = setup::FaceLoad{.kind = core::FaceLoad::Kind::Pressure,
                                                  .value = Vec3(12.5, 0, 0)}});
    project.document.restore(std::move(items), 2, setup::UnitSystem::KilonewtonMetre,
                             setup::ItemId{kLoadCase}, {});

    const auto mesh = sweptMesh();
    auto map = std::make_shared<mesher::LineMeshMap>();
    map->elements.resize(static_cast<std::size_t>(mesh->elementCount()));
    map->nodes.resize(static_cast<std::size_t>(mesh->nodeCount()));
    map->solidFaces = solidFaces();
    map->solidsLeftOut = leftOut();
    project.meshes.push_back({.mesh = mesh, .map = map});
    project.mesh = 0;
    project.meshGeneration = 5;
    project.meshCurrent = true;

    auto result = std::make_shared<setup::AnalysisResult>();
    result->item = setup::ItemId{kLoadCase};
    result->mesh = mesh;
    core::StaticResult data;
    data.mesh = mesh;
    const std::vector<Eigen::Vector3d> zeros(static_cast<std::size_t>(mesh->nodeCount()),
                                             Eigen::Vector3d::Zero());
    data.displacements = zeros;
    data.rotations = zeros;
    data.reactions = zeros;
    data.reactionMoments = zeros;
    result->data = data;
    result->warnings = {{.severity = setup::Severity::Warning,
                         .kind = setup::IssueKind::SolidNotMeshed,
                         .item = setup::ItemId{2},
                         .detail = "2:0"},
                        {.severity = setup::Severity::Warning,
                         .kind = setup::IssueKind::UnknownSolidFace,
                         .item = setup::ItemId{2},
                         .detail = "1:-1"},
                        {.severity = setup::Severity::Warning,
                         .kind = setup::IssueKind::IgnoredBySweep,
                         .item = std::nullopt,
                         .detail = "4"}};
    project.results.push_back({.result = result, .current = true});
    return project;
}

Json textTree(const Project& project)
{
    auto parsed = detail::readText(fem::io::writeProject(project, "test", ProjectFormat::Text));
    REQUIRE(parsed.has_value());
    return std::move(*parsed);
}

template <typename T>
const T& entityAs(const geom::Drawing& drawing, std::uint64_t id)
{
    const geom::Entity* entity = drawing.find(EntityId{id});
    REQUIRE(entity != nullptr);
    REQUIRE(std::holds_alternative<T>(entity->shape));
    return std::get<T>(entity->shape);
}

const setup::Targets& loadTargets(const Project& project)
{
    const setup::Item* item = project.document.find(setup::ItemId{2});
    REQUIRE(item != nullptr);
    REQUIRE(std::holds_alternative<setup::LoadItem>(*item));
    return std::get<setup::LoadItem>(*item).targets;
}

Json& bodyOf(Json& tree, std::size_t entity, const char* kind)
{
    return tree.at("drawing").at("entities").at(entity).at(kind);
}

// A change of a good tree, and the error it must give: `value` at `base` +
// `at` (null: removed), refused at `base` + `where`.
struct Bad
{
    const char* at;
    Json value;
    ProjectError::Kind kind;
    const char* where;
};

void checkRefused(const Json& good, const std::string& base, const std::vector<Bad>& cases)
{
    for (const Bad& bad : cases) {
        Json tree = good;
        const Json::json_pointer at(base + bad.at);
        INFO(at.to_string() << " = " << bad.value.dump());
        if (bad.value.is_null()) {
            tree.at(at.parent_pointer()).erase(at.back());
        } else {
            tree.at(at) = bad.value;
        }
        const auto read = fem::io::readProject(detail::writeText(tree));
        REQUIRE_FALSE(read.has_value());
        CHECK(read.error().where == base + bad.where);
        CHECK(read.error().kind == bad.kind);
    }
}

// The centroid of the triangles of each face of a solid.
std::vector<Vec3> faceCentroids(const geom::SolidEntity& solid)
{
    const geom::SolidMesh& mesh = geom::solidMesh(solid);
    std::vector<Vec3> out;
    for (std::size_t f = 0; f < mesh.faceStart.size(); ++f) {
        const std::size_t end =
            f + 1 < mesh.faceStart.size() ? mesh.faceStart[f + 1] : mesh.indices.size();
        Vec3 sum = Vec3::Zero();
        double area = 0.0;
        for (std::size_t t = mesh.faceStart[f]; t + 2 < end; t += 3) {
            const Vec3& a = mesh.positions[mesh.indices[t]];
            const Vec3& b = mesh.positions[mesh.indices[t + 1]];
            const Vec3& c = mesh.positions[mesh.indices[t + 2]];
            const double twice = (b - a).cross(c - a).norm();
            sum += twice * (a + b + c) / 3.0;
            area += twice;
        }
        REQUIRE(area > 0.0);
        out.emplace_back(sum / area);
    }
    return out;
}

} // namespace

TEST_CASE("a project with sweeps goes to version 10 and back in both formats", "[io][sweep]")
{
    const ProjectFormat format = GENERATE(ProjectFormat::Binary, ProjectFormat::Text);
    CHECK(fem::io::kProjectFormatVersion >= 10);
    CHECK(detail::kBinaryFormatVersion >= 10U);
    const Project project = sweptProject();
    const std::string file = fem::io::writeProject(project, "test", format);
    const auto opened = fem::io::readProject(file);
    const Project& read = value(opened);

    // The same shape with different options: each with its own.
    REQUIRE(read.drawing.entities().size() == 6);
    geom::SolidMeshOptions onlyMode;
    onlyMode.mode = geom::SweepKind::Extrusion;
    CHECK(entityAs<geom::SolidEntity>(read.drawing, 1).mesh == solidOptions());
    CHECK(entityAs<geom::SolidEntity>(read.drawing, 2).mesh == onlyMode);
    CHECK(entityAs<geom::SolidEntity>(read.drawing, 3).mesh == geom::SolidMeshOptions{});
    for (const std::uint64_t id : {1, 2, 3}) {
        CHECK(entityAs<geom::SolidEntity>(read.drawing, id) ==
              entityAs<geom::SolidEntity>(project.drawing, id));
    }
    const geom::RegionMeshOptions& extruded = entityAs<geom::RegionEntity>(read.drawing, 4).mesh;
    CHECK(checked(extruded.sweep) == extrusion());
    CHECK(extruded.element == geom::RegionElement::Tri);
    CHECK(checked(entityAs<geom::RegionEntity>(read.drawing, 5).mesh.sweep) == revolution());
    CHECK(entityAs<geom::RegionEntity>(read.drawing, 6).mesh == geom::RegionMeshOptions{});

    CHECK(loadTargets(read) == faceTargets());

    REQUIRE(read.meshes.size() == 1);
    REQUIRE(read.meshes[0].map != nullptr);
    CHECK(read.meshes[0].map->solidFaces == solidFaces());
    CHECK(read.meshes[0].map->solidsLeftOut == leftOut());

    REQUIRE(read.results.size() == 1);
    const auto& warnings = read.results[0].result->warnings;
    REQUIRE(warnings.size() == 3);
    CHECK(warnings[0].kind == setup::IssueKind::SolidNotMeshed);
    CHECK(warnings[0].detail == "2:0");
    CHECK(warnings[1].kind == setup::IssueKind::UnknownSolidFace);
    CHECK(warnings[1].detail == "1:-1");
    CHECK(warnings[2].kind == setup::IssueKind::IgnoredBySweep);
    CHECK_FALSE(warnings[2].item.has_value());

    // Nothing lost, nothing added: the same file when written again.
    CHECK(fem::io::writeProject(read, "test", format) == file);
}

TEST_CASE("version 10 writes the keys of the design", "[io][sweep]")
{
    Json tree = textTree(sweptProject());
    CHECK(tree.at("formatVersion") == fem::io::kProjectFormatVersion);
    CHECK(bodyOf(tree, 0, "solid").at("mesh") == Json::parse(R"({
        "size": 0.1, "element": "tri", "method": "structured",
        "layers": {"count": 7, "grading": "both", "ratio": 2.5},
        "mode": "revolution", "direction": [0.6, 0.0, -0.8]})"));
    CHECK(bodyOf(tree, 1, "solid").at("mesh") == Json::parse(R"({"mode": "extrusion"})"));
    CHECK(bodyOf(tree, 3, "region").at("mesh").at("sweep") == Json::parse(R"({
        "kind": "extrusion", "vector": [0.1, 0.3333333333333333, -4.0],
        "layers": {"count": 3}})"));
    Json turned = bodyOf(tree, 4, "region").at("mesh").at("sweep");
    turned.erase("axisPoint");
    turned.erase("axisDirection");
    CHECK(turned == Json::parse(R"({
        "kind": "revolution", "angle": 6.283185307179586,
        "layers": {"grading": "start", "ratio": 1.5}})"));
    // The defaults are not written.
    CHECK_FALSE(bodyOf(tree, 2, "solid").contains("mesh"));
    CHECK_FALSE(bodyOf(tree, 5, "region").contains("mesh"));

    CHECK(tree.at("/document/items/1/load/targets/solidFaces"_json_pointer) ==
          Json::parse("[[1, 0], [1, -1], [4, 12]]"));
    const Json& map = tree.at("/meshes/0/map"_json_pointer);
    CHECK(map.at("solidFaces") == Json::parse(R"({
        "entity": [1, 1, 4], "face": [0, 5, 2], "offsets": [0, 1, 1, 3],
        "element": [1, 1, 2], "localFace": [0, 5, 4]})"));
    // The reasons as their numbers.
    CHECK(map.at("solidsLeftOut") ==
          Json::parse("[[2, 0], [3, 1], [5, 2], [6, 3], [7, 4], [8, 5], [9, 6], [10, 7], "
                      "[1099511627776, 8]]"));

    // Nor what is empty.
    Project plain = sweptProject();
    auto bare = std::make_shared<mesher::LineMeshMap>(*plain.meshes[0].map);
    bare->solidFaces.clear();
    bare->solidsLeftOut.clear();
    plain.meshes[0].map = bare;
    const Json empty = textTree(plain);
    CHECK_FALSE(empty.at("/meshes/0/map"_json_pointer).contains("solidFaces"));
    CHECK_FALSE(empty.at("/meshes/0/map"_json_pointer).contains("solidsLeftOut"));
}

TEST_CASE("a version 9 file opens without sweeps", "[io][sweep]")
{
    // A version 10 file without what version 9 did not have, marked 9.
    Json tree = textTree(sweptProject());
    tree["formatVersion"] = 9;
    bodyOf(tree, 0, "solid").erase("mesh");
    bodyOf(tree, 1, "solid").erase("mesh");
    bodyOf(tree, 3, "region").at("mesh").erase("sweep"); // its element stays
    bodyOf(tree, 4, "region").erase("mesh");
    tree.at("/document/items/1/load/targets"_json_pointer).erase("solidFaces");
    tree.at("/meshes/0/map"_json_pointer).erase("solidFaces");
    tree.at("/meshes/0/map"_json_pointer).erase("solidsLeftOut");
    tree.at("/results/0/warnings"_json_pointer) = Json::array();
    const auto opened = fem::io::readProject(detail::writeText(tree));
    const Project& read = value(opened);
    for (const std::uint64_t id : {1, 2, 3}) {
        CHECK(entityAs<geom::SolidEntity>(read.drawing, id).mesh == geom::SolidMeshOptions{});
    }
    for (const std::uint64_t id : {4, 5, 6}) {
        CHECK_FALSE(entityAs<geom::RegionEntity>(read.drawing, id).mesh.sweep.has_value());
    }
    CHECK(entityAs<geom::RegionEntity>(read.drawing, 4).mesh.element == geom::RegionElement::Tri);
    CHECK(loadTargets(read).empty());
    REQUIRE(read.meshes.size() == 1);
    CHECK(read.meshes[0].map->solidFaces.empty());
    CHECK(read.meshes[0].map->solidsLeftOut.empty());

    // Written again, the same tree but for the version.
    tree["formatVersion"] = fem::io::kProjectFormatVersion;
    CHECK(textTree(read) == tree);
}

TEST_CASE("a version newer than the code is refused", "[io][sweep]")
{
    Json tree = textTree(sweptProject());
    tree["formatVersion"] = fem::io::kProjectFormatVersion + 1;
    const auto read = fem::io::readProject(detail::writeText(tree));
    REQUIRE_FALSE(read.has_value());
    CHECK(read.error().kind == ProjectError::Kind::NewerFormat);
    CHECK(read.error().version == fem::io::kProjectFormatVersion + 1);
}

// NOLINTBEGIN(modernize-use-designated-initializers): tables, one record per line.
TEST_CASE("bad records of version 10 are refused where they are", "[io][sweep]")
{
    const Json good = textTree(sweptProject());
    REQUIRE(fem::io::readProject(detail::writeText(good)).has_value());
    constexpr auto kBad = ProjectError::Kind::Inconsistent;
    constexpr auto kType = ProjectError::Kind::WrongType;
    constexpr auto kMissing = ProjectError::Kind::MissingField;
    constexpr auto kBlob = ProjectError::Kind::InvalidBlob;
    const auto list = [](const char* text) { return Json::parse(text); };

    SECTION("the options of a solid")
    {
        checkRefused(good, "/drawing/entities/0/solid/mesh",
                     {{"/size", 0.0, kBad, "/size"},
                      {"/size", -1.0, kBad, "/size"},
                      {"/size", "inf", kBad, "/size"},
                      {"/size", "nan", kBad, "/size"},
                      {"/size", true, kType, "/size"},
                      {"/element", "hex", kBad, "/element"},
                      {"/method", "mapped", kBad, "/method"},
                      {"/layers/count", 0, kBad, "/layers/count"},
                      {"/layers/count", 2.5, kType, "/layers/count"},
                      {"/layers/grading", "middle", kType, "/layers/grading"},
                      {"/layers/ratio", 0.99, kBad, "/layers/ratio"},
                      {"/layers/ratio", "inf", kBad, "/layers/ratio"},
                      {"/layers/ratio", "nan", kBad, "/layers/ratio"},
                      {"/mode", "Extrusion", kType, "/mode"},
                      {"/direction", list("[0, 0, 0]"), kBad, "/direction"},
                      {"/direction", list(R"([0, "nan", 1])"), kBad, "/direction"},
                      {"/direction", list(R"([0, "inf", 1])"), kBad, "/direction"},
                      {"/direction", list("[0, 1]"), kType, "/direction"}});
    }
    SECTION("an extrusion")
    {
        checkRefused(good, "/drawing/entities/3/region/mesh/sweep",
                     {{"/kind", "loft", kType, "/kind"},
                      {"/kind", nullptr, kMissing, "/kind"},
                      {"/vector", list("[0, 0, 0]"), kBad, "/vector"},
                      {"/vector", list(R"([0, 0, "inf"])"), kBad, "/vector"},
                      {"/vector", nullptr, kMissing, "/vector"},
                      {"/layers/count", -1, kBad, "/layers/count"}});
    }
    SECTION("a revolution")
    {
        checkRefused(good, "/drawing/entities/4/region/mesh/sweep",
                     {{"/axisPoint", list(R"([0, "nan", 0])"), kBad, "/axisPoint"},
                      {"/axisDirection", list("[0, 0, 0]"), kBad, "/axisDirection"},
                      {"/angle", 0.0, kBad, "/angle"},
                      {"/angle", -1.0, kBad, "/angle"},
                      {"/angle", 6.2832, kBad, "/angle"},
                      {"/angle", "nan", kBad, "/angle"},
                      {"/angle", nullptr, kMissing, "/angle"}});
    }
    SECTION("the solid face targets")
    {
        checkRefused(good, "/document/items/1/load/targets/solidFaces",
                     {{"/0", list("[1, -2]"), kBad, "/0"},
                      {"/0", list("[0, 1]"), kBad, "/0"},
                      {"/0", list("[1]"), kType, "/0"},
                      {"/0", list("[1, 0.5]"), kType, "/0/1"}});
    }
    SECTION("the solid faces of the map")
    {
        checkRefused(good, "/meshes/0/map/solidFaces",
                     {{"/entity/0", 0, kBad, "/entity"},
                      {"/face/0", -1, kBad, "/face"},
                      {"/face", list("[0, 5]"), kBlob, "/face"},
                      {"/offsets", list("[1, 1, 1, 3]"), kBad, "/offsets"},
                      {"/offsets", list("[0, 1, 1, 2]"), kBad, "/offsets"},
                      {"/offsets", list("[0, 2, 1, 3]"), kBad, "/offsets"},
                      {"/offsets", list("[0, 9, 9, 3]"), kBad, "/offsets"},
                      {"/element/0", 3, kBad, "/element"}, // there are three
                      {"/element/0", -1, kBad, "/element"},
                      {"/element/0", kBar, kBad, "/element"}, // not a 3D one
                      {"/localFace/0", 6, kBad, "/localFace"},
                      {"/localFace/2", 5, kBad, "/localFace"}, // a wedge has five
                      {"/localFace", list("[0, 5]"), kBlob, "/localFace"}});
    }
    SECTION("offsets of the nodes past the table before going back")
    {
        // Ten nodes of no entity: 11 offsets of 0.
        checkRefused(good, "/meshes/0/map/nodes",
                     {{"/offsets", list("[0, 9, 9, 9, 9, 9, 9, 9, 9, 9, 0]"), kBad, "/offsets"}});
    }
    SECTION("the solids left out")
    {
        checkRefused(good, "/meshes/0/map/solidsLeftOut",
                     {{"/0", list("[2, 13]"), kBad, "/0"},
                      {"/0", list("[0, 1]"), kBad, "/0"},
                      {"/0", list("[2]"), kType, "/0"},
                      {"/0", list("[2, -1]"), kType, "/0/1"}});
    }
}
// NOLINTEND(modernize-use-designated-initializers)

TEST_CASE("a direction that is not unit is made unit", "[io][sweep]")
{
    Json tree = textTree(sweptProject());
    bodyOf(tree, 0, "solid").at("mesh")["direction"] = Json::parse("[0, 0, -5]");
    bodyOf(tree, 4, "region").at("mesh").at("sweep")["axisDirection"] = Json::parse("[4, 0, 0]");
    const auto opened = fem::io::readProject(detail::writeText(tree));
    const Project& read = value(opened);
    CHECK(checked(entityAs<geom::SolidEntity>(read.drawing, 1).mesh.direction) == Vec3(0, 0, -1));
    CHECK(checked(entityAs<geom::RegionEntity>(read.drawing, 5).mesh.sweep).axisDirection ==
          Vec3(1, 0, 0));
}

// REQ-026-22, 26: the targets name the faces by their number, so a solid read
// back has them in the same order.
TEST_CASE("the faces of a solid keep their numbers through the file", "[io][sweep]")
{
    const ProjectFormat format = GENERATE(ProjectFormat::Binary, ProjectFormat::Text);
    const geom::SolidEntity box =
        value(geom::makeBox(geom::WorkPlane{}, Vec3::Zero(), Vec3(4, 2, 2), kTol));
    const geom::SolidEntity drill =
        value(geom::makeCylinder(Vec3(1.5, 1, -1), Vec3(1.5, 1, 3), 0.5, Vec3::UnitX(), kTol));
    const std::vector<geom::SolidEntity> whole{box};
    const std::vector<geom::SolidEntity> tool{drill};
    const std::vector<geom::SolidEntity> drilled =
        value(geom::solidBoolean(geom::RegionBoolean::Subtract, whole, tool, kTol));
    REQUIRE(drilled.size() == 1);
    const std::vector<int> edges{0};
    Project project;
    add(project.drawing, drilled[0]);
    add(project.drawing, value(geom::filletEdges(box, edges, 0.25)));

    const auto opened = fem::io::readProject(fem::io::writeProject(project, "test", format));
    const Project& read = value(opened);
    for (const std::uint64_t id : {1, 2}) {
        INFO("solid " << id);
        const auto before = faceCentroids(entityAs<geom::SolidEntity>(project.drawing, id));
        const auto after = faceCentroids(entityAs<geom::SolidEntity>(read.drawing, id));
        // The 6 of the box and the wall of the hole, or the fillet.
        REQUIRE(before.size() == 7);
        REQUIRE(after.size() == 7);
        for (std::size_t f = 0; f < before.size(); ++f) {
            INFO("face " << f);
            CHECK((after[f] - before[f]).norm() < 1e-9);
            // No two faces share it: a face out of its place would show.
            for (std::size_t g = 0; g < f; ++g) {
                CHECK((before[g] - before[f]).norm() > 1e-3);
            }
        }
    }
}
