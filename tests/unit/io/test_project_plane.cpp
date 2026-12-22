// Feature 024, T09 (REQ-024-21, 22; design §5.6, §5.7): the 2D elasticity
// in version 8 of the project file, in both formats (the items, the actions,
// the region edge targets, the borders of the mesh map and the 2D results);
// a version 7 file opens with the new fields empty; the .vtu carries the
// stresses of the 2D elements and the spring forces.

#include "binary_format.hpp"
#include "checked.hpp"
#include "json_codec.hpp"
#include "text_format.hpp"

#include <fem/core/element_type.hpp>
#include <fem/core/mesh.hpp>
#include <fem/core/mesh_builder.hpp>
#include <fem/core/plane.hpp>
#include <fem/core/static_analysis.hpp>
#include <fem/io/project.hpp>
#include <fem/io/vtu_export.hpp>
#include <fem/mesher/line_mesher.hpp>
#include <fem/setup/analysis.hpp>
#include <fem/setup/document.hpp>
#include <fem/setup/units.hpp>

#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>
#include <nlohmann/json.hpp>

#include <Eigen/Core>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <variant>
#include <vector>

namespace {

namespace core = fem::core;
namespace detail = fem::io::detail;
namespace geom = fem::geom;
namespace mesher = fem::mesher;
namespace setup = fem::setup;
using Eigen::Vector2d;
using Eigen::Vector3d;
using fem::io::Project;
using fem::io::ProjectFormat;
using fem::io::test::checked;
using Json = nlohmann::json;

template <typename T>
const T& value(const core::Expected<T>& expected)
{
    REQUIRE(expected.has_value());
    if (!expected.has_value()) {
        throw std::logic_error("no value");
    }
    return *expected;
}

// Two Quad4 and a Tri3 in the XY plane, and a Line2 on the bottom border.
std::shared_ptr<const core::Mesh> planeMesh()
{
    core::MeshBuilder builder;
    const std::array<Vector3d, 7> points{Vector3d(0, 0, 0),  Vector3d(1, 0, 0), Vector3d(2, 0, 0),
                                         Vector3d(0, 1, 0),  Vector3d(1, 1, 0), Vector3d(2, 1, 0),
                                         Vector3d(3, 0.5, 0)};
    for (std::size_t i = 0; i < points.size(); ++i) {
        (void)value(builder.addNode(static_cast<core::ExternalId>(i + 1), points.at(i)));
    }
    const std::array<core::ExternalId, 4> q1{1, 2, 5, 4};
    const std::array<core::ExternalId, 4> q2{2, 3, 6, 5};
    const std::array<core::ExternalId, 3> t1{3, 7, 6};
    const std::array<core::ExternalId, 2> l1{1, 2};
    (void)value(builder.addElement(core::ElementType::Quad4, 1, q1));
    (void)value(builder.addElement(core::ElementType::Quad4, 2, q2));
    (void)value(builder.addElement(core::ElementType::Tri3, 3, t1));
    (void)value(builder.addElement(core::ElementType::Line2, 4, l1));
    return std::make_shared<const core::Mesh>(value(builder.build()));
}

bool isPlane(core::ElementType type)
{
    return type == core::ElementType::Quad4 || type == core::ElementType::Tri3;
}

// The map of the mesh: region 10 everywhere, with borders on some nodes.
std::shared_ptr<const mesher::LineMeshMap> planeMap(const core::Mesh& mesh)
{
    mesher::LineMeshMap map;
    map.elements.assign(static_cast<std::size_t>(mesh.elementCount()),
                        {.entity = geom::EntityId{10}, .segment = 0});
    map.nodes.resize(static_cast<std::size_t>(mesh.nodeCount()));
    map.borders.resize(map.nodes.size());
    map.borders[0] = {{.region = geom::EntityId{10}, .side = -1, .loop = 0, .edge = 0},
                      {.region = geom::EntityId{10}, .side = -1, .loop = 0, .edge = 3}};
    map.borders[1] = {{.region = geom::EntityId{10}, .side = 0, .loop = 0, .edge = 0}};
    map.borders[6] = {{.region = geom::EntityId{11}, .side = -1, .loop = 1, .edge = 2}};
    return std::make_shared<const mesher::LineMeshMap>(std::move(map));
}

core::PlaneTensor tensor(double base)
{
    return {.xx = base, .yy = base + 0.25, .xy = -base / 3.0, .zz = base * 1e-3};
}

core::StaticResult planeResult(const std::shared_ptr<const core::Mesh>& mesh)
{
    core::StaticResult result;
    result.mesh = mesh;
    const auto nodes = static_cast<std::size_t>(mesh->nodeCount());
    const auto elements = static_cast<std::size_t>(mesh->elementCount());
    for (std::size_t n = 0; n < nodes; ++n) {
        const auto x = static_cast<double>(n);
        result.displacements.emplace_back(1e-3 * x, -2e-3 * x, 0.0);
        result.reactions.emplace_back(Vector3d::Zero());
        result.rotations.emplace_back(Vector3d::Zero());
        result.reactionMoments.emplace_back(Vector3d::Zero());
        result.springForces.emplace_back(n == 2 ? Vector3d(5.0, -1.0 / 3.0, 0) : Vector3d::Zero());
        result.springMoments.emplace_back(0.0, 0.0, n == 2 ? 0.125 : 0.0);
    }
    result.planes.clear();
    result.planeGroup.assign(elements, -1);
    for (std::size_t e = 0; e < elements; ++e) {
        const core::ElementType type = mesh->elementType(static_cast<core::ElementIndex>(e));
        if (!isPlane(type)) {
            result.planes.appendElement(0);
            continue;
        }
        const std::uint32_t corners = type == core::ElementType::Quad4 ? 4 : 3;
        const std::uint32_t first = result.planes.appendElement(corners);
        for (std::size_t k = 0; k < corners; ++k) {
            result.planes.stress[first + k] =
                tensor(10.0 * static_cast<double>(e) + static_cast<double>(k));
            result.planes.strain[first + k] = tensor(1e-4 * static_cast<double>(e + k + 1));
        }
        result.planes.centroidStress.back() = tensor(100.0 + static_cast<double>(e));
        result.planeGroup[e] = type == core::ElementType::Tri3 ? 1 : 0;
    }
    result.planeState = core::PlaneState::PlaneStrain;
    return result;
}

setup::Targets edgeTargets()
{
    return {.entities = {},
            .groups = {},
            .elements = {},
            .nodes = {},
            .meshGeneration = 3,
            .regionEdges = {{.region = geom::EntityId{10}, .loop = 0, .edge = 2},
                            {.region = geom::EntityId{11}, .loop = 1, .edge = 0}}};
}

constexpr std::uint64_t kLoadCase = 4;

setup::Document planeDocument()
{
    std::vector<setup::Item> items;
    core::PlaneAssignment assignment;
    assignment.state = core::PlaneState::PlaneStrain;
    assignment.material = "Concrete";
    assignment.thickness = 0.35;
    assignment.quad = core::QuadFormulation::Standard;
    items.emplace_back(setup::PlaneAssignmentItem{
        .id = setup::ItemId{1},
        .targets = {.entities = {geom::EntityId{10}}, .groups = {{.name = "web", .dimension = 2}}},
        .data = assignment});
    items.emplace_back(setup::SpringItem{.id = setup::ItemId{2},
                                         .targets = {.nodes = {3, 7}},
                                         .axes = core::EdgeAxes::Global,
                                         .translational = Vector3d(1e3, 2e3, 0),
                                         .rotational = Vector3d(0, 0, 5e2)});
    items.emplace_back(setup::SpringItem{.id = setup::ItemId{3},
                                         .targets = edgeTargets(),
                                         .axes = core::EdgeAxes::NormalTangent,
                                         .translational = Vector3d(7e4, 1.0 / 3.0, 0),
                                         .rotational = Vector3d::Zero()});
    items.emplace_back(setup::LoadCase{.id = setup::ItemId{kLoadCase}, .name = "G"});
    items.emplace_back(
        setup::LoadItem{.id = setup::ItemId{5},
                        .loadCase = setup::ItemId{kLoadCase},
                        .targets = edgeTargets(),
                        .action = setup::EdgeLoad{.kind = setup::EdgeLoad::Kind::Pressure,
                                                  .axes = core::EdgeAxes::Global,
                                                  .start = Vector2d(12.5, 0),
                                                  .end = Vector2d(12.5, 0),
                                                  .linear = false}});
    items.emplace_back(
        setup::LoadItem{.id = setup::ItemId{6},
                        .loadCase = setup::ItemId{kLoadCase},
                        .targets = edgeTargets(),
                        .action = setup::EdgeLoad{.kind = setup::EdgeLoad::Kind::Traction,
                                                  .axes = core::EdgeAxes::NormalTangent,
                                                  .start = Vector2d(-1.0, 2.0 / 3.0),
                                                  .end = Vector2d(4.0, -0.5),
                                                  .linear = true}});
    core::PlaneInitialStrain strain;
    strain.strain = tensor(-2e-4);
    items.emplace_back(setup::LoadItem{.id = setup::ItemId{7},
                                       .loadCase = setup::ItemId{kLoadCase},
                                       .targets = {.entities = {geom::EntityId{10}}},
                                       .action = strain});
    setup::Document document;
    document.restore(std::move(items), 7, setup::UnitSystem::KilonewtonMetre,
                     setup::ItemId{kLoadCase}, {});
    return document;
}

Project planeProject()
{
    Project project;
    project.document = planeDocument();
    const auto mesh = planeMesh();
    project.meshes.push_back({.mesh = mesh, .map = planeMap(*mesh)});
    project.mesh = 0;
    project.meshGeneration = 3;
    project.meshCurrent = true;
    auto result = std::make_shared<setup::AnalysisResult>();
    result->item = setup::ItemId{kLoadCase};
    result->mesh = mesh;
    result->data = planeResult(mesh);
    project.results.push_back({.result = result, .current = true});
    return project;
} // NOLINT(clang-analyzer-cplusplus.NewDeleteLeaks): false positive (shared_ptr)

template <typename T>
const T& itemAs(const setup::Document& document, std::uint64_t id)
{
    const setup::Item* item = document.find(setup::ItemId{id});
    REQUIRE(item != nullptr);
    REQUIRE(std::holds_alternative<T>(*item));
    return std::get<T>(*item);
}

template <typename T>
const T& actionOf(const setup::Document& document, std::uint64_t id)
{
    const auto& load = itemAs<setup::LoadItem>(document, id);
    REQUIRE(std::holds_alternative<T>(load.action));
    return std::get<T>(load.action);
}

void checkDocument(const setup::Document& after)
{
    const setup::Document before = planeDocument();
    const auto& assignment = itemAs<setup::PlaneAssignmentItem>(after, 1);
    const auto& expected = itemAs<setup::PlaneAssignmentItem>(before, 1);
    CHECK(assignment.targets == expected.targets);
    CHECK(assignment.data.state == core::PlaneState::PlaneStrain);
    CHECK(assignment.data.material == "Concrete");
    CHECK(assignment.data.thickness == 0.35);
    CHECK(assignment.data.quad == core::QuadFormulation::Standard);
    for (const std::uint64_t id : {2, 3}) {
        const auto& spring = itemAs<setup::SpringItem>(after, id);
        const auto& original = itemAs<setup::SpringItem>(before, id);
        CHECK(spring.targets == original.targets);
        CHECK(spring.axes == original.axes);
        CHECK(spring.translational == original.translational);
        CHECK(spring.rotational == original.rotational);
    }
    CHECK(itemAs<setup::SpringItem>(after, 3).targets.regionEdges.size() == 2);
    for (const std::uint64_t id : {5, 6}) {
        CHECK(actionOf<setup::EdgeLoad>(after, id) == actionOf<setup::EdgeLoad>(before, id));
        CHECK(itemAs<setup::LoadItem>(after, id).targets == edgeTargets());
    }
    CHECK(actionOf<core::PlaneInitialStrain>(after, 7).strain == tensor(-2e-4));
}

void checkMap(const mesher::LineMeshMap& after, const mesher::LineMeshMap& before)
{
    REQUIRE(after.nodes.size() == before.nodes.size());
    CHECK(after.borders == before.borders);
}

void checkResult(const core::StaticResult& after, const core::StaticResult& before)
{
    REQUIRE(after.planes.elementCount() == before.planes.elementCount());
    CHECK(after.planes.offsets == before.planes.offsets);
    CHECK(after.planes.stress == before.planes.stress);
    CHECK(after.planes.strain == before.planes.strain);
    CHECK(after.planes.centroidStress == before.planes.centroidStress);
    CHECK(after.planeGroup == before.planeGroup);
    CHECK(after.springForces == before.springForces);
    CHECK(after.springMoments == before.springMoments);
    CHECK(after.planeState == before.planeState);
}

Json treeOf(const std::string& file)
{
    if (fem::io::projectFormatOf(file) == ProjectFormat::Binary) {
        auto decoded = detail::decodeBinary(file);
        REQUIRE(decoded.has_value());
        return std::move(decoded->tree);
    }
    auto parsed = detail::readText(file);
    REQUIRE(parsed.has_value());
    return std::move(*parsed);
}

const core::StaticResult& staticOf(const Project& project)
{
    REQUIRE(project.results.size() == 1);
    REQUIRE(std::holds_alternative<core::StaticResult>(project.results[0].result->data));
    return std::get<core::StaticResult>(project.results[0].result->data);
}

} // namespace

TEST_CASE("a 2D project goes to version 8 and back in both formats", "[plane][io_plane]")
{
    const ProjectFormat format = GENERATE(ProjectFormat::Binary, ProjectFormat::Text);
    const Project project = planeProject();
    const std::string file = fem::io::writeProject(project, "test", format);
    if (format == ProjectFormat::Binary) {
        const auto decoded = detail::decodeBinary(file);
        REQUIRE(decoded.has_value());
        CHECK(decoded->version == static_cast<std::uint32_t>(fem::io::kProjectFormatVersion));
    } else {
        CHECK(treeOf(file).at("formatVersion") == fem::io::kProjectFormatVersion);
    }
    CHECK(fem::io::kProjectFormatVersion >= 8);

    const auto read = fem::io::readProject(file);
    REQUIRE(read.has_value());
    checkDocument(read->document);
    REQUIRE(read->meshes.size() == 1);
    REQUIRE(read->meshes[0].map != nullptr);
    checkMap(*read->meshes[0].map, *project.meshes[0].map);
    checkResult(staticOf(*read), staticOf(project));

    // Nothing lost, nothing added: the same file when written again.
    CHECK(fem::io::writeProject(*read, "test", format) == file);
}

TEST_CASE("the new fields are absent when empty", "[plane][io_plane]")
{
    Project project = planeProject();
    const Json tree = treeOf(fem::io::writeProject(project, "test", ProjectFormat::Text));
    const Json& items = tree.at("document").at("items");
    bool withEdges = false;
    bool withoutEdges = false;
    for (const Json& item : items) {
        for (const auto& [kind, body] : item.items()) {
            if (body.is_object() && body.contains("targets")) {
                (body.at("targets").contains("regionEdges") ? withEdges : withoutEdges) = true;
            }
        }
    }
    CHECK(withEdges);
    CHECK(withoutEdges);

    // A map without borders and a result of bars only write none of them.
    const auto mesh = project.meshes[0].mesh;
    mesher::LineMeshMap map = *project.meshes[0].map;
    map.borders.clear();
    project.meshes[0].map = std::make_shared<const mesher::LineMeshMap>(map);
    auto result = std::make_shared<setup::AnalysisResult>(*project.results[0].result);
    core::StaticResult bars = std::get<core::StaticResult>(result->data);
    bars.planes.clear();
    bars.planeGroup.clear();
    bars.springForces.clear();
    bars.springMoments.clear();
    bars.planeState.reset();
    result->data = bars;
    project.results[0].result = result;
    const Json plain = treeOf(fem::io::writeProject(project, "test", ProjectFormat::Text));
    CHECK_FALSE(plain.at("meshes").at(0).at("map").contains("borders"));
    const Json& data = plain.at("results").at(0).at("static");
    for (const char* key :
         {"planes", "planeGroup", "springForces", "springMoments", "planeState"}) {
        INFO(key);
        CHECK_FALSE(data.contains(key));
    }
    const auto read = fem::io::readProject(fem::io::writeProject(project, "test"));
    REQUIRE(read.has_value());
    CHECK(read->meshes[0].map->borders.empty());
    const core::StaticResult& empty = staticOf(*read);
    CHECK(empty.planes.empty());
    CHECK(empty.planeGroup.empty());
    CHECK(empty.springForces.empty());
    CHECK(empty.springMoments.empty());
    CHECK_FALSE(empty.planeState.has_value());
}

TEST_CASE("a version 7 file opens with the 2D fields empty", "[plane][io_plane]")
{
    // A version 8 file without what version 7 did not have, marked 7.
    Json tree = treeOf(fem::io::writeProject(planeProject(), "test", ProjectFormat::Text));
    tree["formatVersion"] = 7;
    Json& items = tree["document"]["items"];
    Json kept = Json::array();
    for (Json& item : items) {
        const bool isNew =
            item.contains("planeAssignment") || item.contains("spring") ||
            (item.contains("load") && item["load"]["action"].contains("edgeLoad")) ||
            (item.contains("load") && item["load"]["action"].contains("planeInitialStrain"));
        if (!isNew) {
            kept.push_back(item);
        }
    }
    items = kept;
    tree["meshes"][0]["map"].erase("borders");
    for (const char* key :
         {"planes", "planeGroup", "springForces", "springMoments", "planeState"}) {
        tree["results"][0]["static"].erase(key);
    }
    const std::string text = detail::writeText(tree);
    REQUIRE(fem::io::projectFormatOf(text) == ProjectFormat::Text);
    const auto read = fem::io::readProject(text);
    REQUIRE(read.has_value());
    CHECK(read->document.size() == 1); // the load case
    REQUIRE(read->meshes.size() == 1);
    REQUIRE(read->meshes[0].map != nullptr);
    CHECK(read->meshes[0].map->borders.empty());
    CHECK(read->meshes[0].map->nodes.size() == 7);
    const core::StaticResult& result = staticOf(*read);
    CHECK(result.planes.empty());
    CHECK(result.springForces.empty());
    CHECK_FALSE(result.planeState.has_value());
}

TEST_CASE("bad 2D records are refused", "[plane][io_plane]")
{
    const Json good = treeOf(fem::io::writeProject(planeProject(), "test", ProjectFormat::Text));
    const auto refused = [](const Json& bad) {
        const auto read = fem::io::readProject(detail::writeText(bad));
        REQUIRE_FALSE(read.has_value());
        return read.error();
    };
    SECTION("an edge target of two numbers")
    {
        Json bad = good;
        for (Json& item : bad["document"]["items"]) {
            if (item.contains("spring") && item["spring"]["targets"].contains("regionEdges")) {
                item["spring"]["targets"]["regionEdges"][0] = Json::array({10, 0});
            }
        }
        CHECK(refused(bad).kind == fem::io::ProjectError::Kind::WrongType);
    }
    SECTION("a plane with values at 5 nodes")
    {
        // Version 12: the table of the values at the element's nodes.
        Json bad = good;
        Json& offsets = bad["results"][0]["static"]["planes"]["offsets"];
        REQUIRE(offsets.is_array());
        offsets[1] = offsets[1].get<int>() + 1;
        CHECK(refused(bad).kind == fem::io::ProjectError::Kind::Inconsistent);
    }
    SECTION("borders of another size")
    {
        Json bad = good;
        bad["meshes"][0]["map"]["borders"]["offsets"] = Json::array({0, 0});
        CHECK(refused(bad).kind == fem::io::ProjectError::Kind::InvalidBlob);
    }
}

namespace {

class ScratchFolder
{
public:
    ScratchFolder()
        : m_path(std::filesystem::temp_directory_path() /
                 ("femapp_plane_vtu_" +
                  std::to_string(std::chrono::steady_clock::now().time_since_epoch().count())))
    {
        std::filesystem::create_directories(m_path);
    }
    ScratchFolder(const ScratchFolder&) = delete;
    ScratchFolder& operator=(const ScratchFolder&) = delete;
    ScratchFolder(ScratchFolder&&) = delete;
    ScratchFolder& operator=(ScratchFolder&&) = delete;
    ~ScratchFolder()
    {
        std::error_code ignored;
        std::filesystem::remove_all(m_path, ignored);
    }
    [[nodiscard]] const std::filesystem::path& path() const { return m_path; }

private:
    std::filesystem::path m_path;
};

std::string fileText(const std::filesystem::path& path)
{
    std::ifstream in(path, std::ios::binary);
    REQUIRE(in);
    return {std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>()};
}

// The doubles of the binary DataArray of that Name.
std::vector<double> arrayOf(const std::string& xml, const std::string& name)
{
    const std::string key = "Name=\"" + name + "\"";
    const std::size_t at = xml.find(key);
    REQUIRE(at != std::string::npos);
    const std::size_t open = xml.find('>', at);
    const std::size_t close = xml.find('<', open);
    std::string text = xml.substr(open + 1, close - open - 1);
    std::erase_if(text, [](char c) { return c == ' ' || c == '\n' || c == '\r'; });
    const auto bytes = detail::decodeBase64(text);
    REQUIRE(bytes.has_value());
    const std::vector<std::uint8_t>& raw = checked(bytes);
    REQUIRE(raw.size() >= 8);
    std::uint64_t size = 0;
    std::memcpy(&size, raw.data(), sizeof size);
    REQUIRE(raw.size() == 8 + size);
    std::vector<double> values(size / sizeof(double));
    if (!values.empty()) {
        std::memcpy(values.data(), raw.data() + 8, size);
    }
    return values;
}

} // namespace

TEST_CASE("the vtu carries the stresses of the 2D elements and the spring forces",
          "[plane][io_plane]")
{
    const Project project = planeProject();
    const setup::AnalysisResult& result = *project.results[0].result;
    const core::StaticResult& data = staticOf(project);
    const core::Mesh& mesh = *result.mesh;
    const ScratchFolder folder;
    const auto written = fem::io::exportVtu({.mesh = &mesh,
                                             .results = {&result},
                                             .current = {true},
                                             .names = {"G"},
                                             .units = setup::UnitSystem::KilonewtonMetre},
                                            folder.path() / "plane.vtu");
    REQUIRE(written.has_value());
    const std::string xml = fileText(folder.path() / "plane_0.vtu");
    const std::string stress =
        " [" + setup::unitLabel(setup::UnitSystem::KilonewtonMetre, setup::quantity::kStress) + "]";
    const std::string force =
        " [" + setup::unitLabel(setup::UnitSystem::KilonewtonMetre, setup::quantity::kForce) + "]";

    // Per cell, at the centroid; NaN for the line.
    const auto cells = static_cast<std::size_t>(mesh.elementCount());
    const auto xx = arrayOf(xml, "stress xx" + stress);
    const auto mises = arrayOf(xml, "von Mises" + stress);
    for (const char* name : {"stress yy", "stress xy", "stress zz"}) {
        CHECK(arrayOf(xml, name + stress).size() == cells);
    }
    REQUIRE(xx.size() == cells);
    REQUIRE(mises.size() == cells);
    for (std::size_t e = 0; e < cells; ++e) {
        const auto element = static_cast<core::ElementIndex>(e);
        if (data.planes.count(element) == 0) {
            CHECK(std::isnan(xx[e]));
            CHECK(std::isnan(mises[e]));
        } else {
            CHECK(xx[e] == data.planes.centroidOf(element).xx);
            CHECK(mises[e] == core::vonMises(data.planes.centroidOf(element)));
        }
    }

    // Per node, the average of the corners of the 2D elements touching it.
    const auto nodes = static_cast<std::size_t>(mesh.nodeCount());
    std::vector<double> sum(nodes, 0.0);
    std::vector<int> count(nodes, 0);
    for (std::size_t e = 0; e < cells; ++e) {
        const auto tensors = data.planes.stressOf(static_cast<core::ElementIndex>(e));
        const auto element = mesh.elementNodes(static_cast<core::ElementIndex>(e));
        for (std::size_t c = 0; c < tensors.size(); ++c) {
            const auto n = static_cast<std::size_t>(element[c]);
            sum[n] += tensors[c].yy;
            ++count[n];
        }
    }
    const auto yy = arrayOf(xml, "stress yy" + stress + " (nodal average)");
    REQUIRE(yy.size() == nodes);
    for (std::size_t n = 0; n < nodes; ++n) {
        REQUIRE(count[n] > 0);
        CHECK(std::abs(yy[n] - sum[n] / count[n]) <= 1e-12 * (1.0 + std::abs(yy[n])));
    }
    CHECK(arrayOf(xml, "von Mises" + stress + " (nodal average)").size() == nodes);

    const auto springs = arrayOf(xml, "spring force" + force);
    REQUIRE(springs.size() == 3 * nodes);
    for (std::size_t n = 0; n < nodes; ++n) {
        CHECK(springs[3 * n] == data.springForces[n].x());
        CHECK(springs[3 * n + 1] == data.springForces[n].y());
    }
}

TEST_CASE("a vtu without 2D elements has no stress arrays", "[plane][io_plane]")
{
    Project project = planeProject();
    auto result = std::make_shared<setup::AnalysisResult>(*project.results[0].result);
    core::StaticResult bars = std::get<core::StaticResult>(result->data);
    bars.planes.clear();
    bars.springForces.clear();
    result->data = bars;
    const ScratchFolder folder;
    const auto written = fem::io::exportVtu({.mesh = result->mesh.get(),
                                             .results = {result.get()},
                                             .current = {true},
                                             .names = {"G"},
                                             .units = setup::UnitSystem::KilonewtonMetre},
                                            folder.path() / "bars.vtu");
    REQUIRE(written.has_value());
    const std::string xml = fileText(folder.path() / "bars_0.vtu");
    CHECK(xml.find("stress xx") == std::string::npos);
    CHECK(xml.find("von Mises") == std::string::npos);
    CHECK(xml.find("spring force") == std::string::npos);
}
