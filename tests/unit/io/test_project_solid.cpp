// Feature 025, T09 (REQ-025-25, 26; design §5.5, §5.6): the 3D elasticity
// in version 9 of the project file, in both formats (the assignment, the
// face load and initial strain, the face targets, the solver settings, the
// 3D results and the solver report); a version 8 file opens with the
// defaults; the .vtu carries the stresses of the 3D elements.

#include "binary_format.hpp"
#include "checked.hpp"
#include "json_codec.hpp"
#include "text_format.hpp"

#include <fem/core/element_type.hpp>
#include <fem/core/mesh.hpp>
#include <fem/core/mesh_builder.hpp>
#include <fem/core/plane.hpp>
#include <fem/core/solid.hpp>
#include <fem/core/solid_element.hpp>
#include <fem/core/static_analysis.hpp>
#include <fem/io/project.hpp>
#include <fem/io/vtu_export.hpp>
#include <fem/setup/analysis.hpp>
#include <fem/setup/analysis_settings.hpp>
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
#include <stdexcept>
#include <string>
#include <utility>
#include <variant>
#include <vector>

namespace {

namespace core = fem::core;
namespace detail = fem::io::detail;
namespace geom = fem::geom;
namespace setup = fem::setup;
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

// A unit Hex8 (nodes 1 to 8), a Tet4 on its top, a Quad4 on its bottom and
// a Line2.
std::shared_ptr<const core::Mesh> solidMesh()
{
    core::MeshBuilder builder;
    const std::array<Vector3d, 9> points{
        Vector3d(0, 0, 0), Vector3d(1, 0, 0), Vector3d(1, 1, 0),
        Vector3d(0, 1, 0), Vector3d(0, 0, 1), Vector3d(1, 0, 1),
        Vector3d(1, 1, 1), Vector3d(0, 1, 1), Vector3d(0.5, 0.5, 2)};
    for (std::size_t i = 0; i < points.size(); ++i) {
        (void)value(builder.addNode(static_cast<core::ExternalId>(i + 1), points.at(i)));
    }
    const std::array<core::ExternalId, 8> hex{1, 2, 3, 4, 5, 6, 7, 8};
    const std::array<core::ExternalId, 4> tet{5, 6, 7, 9};
    const std::array<core::ExternalId, 4> quad{1, 2, 3, 4};
    const std::array<core::ExternalId, 2> line{1, 9};
    (void)value(builder.addElement(core::ElementType::Hex8, 1, hex));
    (void)value(builder.addElement(core::ElementType::Tet4, 2, tet));
    (void)value(builder.addElement(core::ElementType::Quad4, 3, quad));
    (void)value(builder.addElement(core::ElementType::Line2, 4, line));
    return std::make_shared<const core::Mesh>(value(builder.build()));
}

core::SolidTensor tensor(double base)
{
    return {.xx = base,
            .yy = base + 0.25,
            .zz = -base / 7.0,
            .xy = -base / 3.0,
            .yz = base * 1e-3,
            .zx = 2.0 * base - 1.0};
}

core::StaticResult solidResult(const std::shared_ptr<const core::Mesh>& mesh)
{
    core::StaticResult result;
    result.mesh = mesh;
    const auto nodes = static_cast<std::size_t>(mesh->nodeCount());
    const auto elements = static_cast<std::size_t>(mesh->elementCount());
    for (std::size_t n = 0; n < nodes; ++n) {
        const auto x = static_cast<double>(n);
        result.displacements.emplace_back(1e-3 * x, -2e-3 * x, 3e-4 * x);
        result.reactions.emplace_back(Vector3d::Zero());
        result.rotations.emplace_back(Vector3d::Zero());
        result.reactionMoments.emplace_back(Vector3d::Zero());
    }
    result.solids.clear();
    result.solidGroup.assign(elements, -1);
    for (std::size_t e = 0; e < elements; ++e) {
        const core::ElementType type = mesh->elementType(static_cast<core::ElementIndex>(e));
        if (type != core::ElementType::Hex8 && type != core::ElementType::Tet4) {
            result.solids.appendElement(0);
            continue;
        }
        const std::uint32_t corners = type == core::ElementType::Hex8 ? 8 : 4;
        const std::uint32_t first = result.solids.appendElement(corners);
        for (std::size_t k = 0; k < corners; ++k) {
            result.solids.stress[first + k] =
                tensor(10.0 * static_cast<double>(e) + static_cast<double>(k));
            result.solids.strain[first + k] = tensor(1e-4 * static_cast<double>(e + k + 1));
        }
        result.solids.centroidStress.back() = tensor(100.0 + static_cast<double>(e));
        result.solidGroup[e] = static_cast<std::int32_t>(e);
    }
    result.solver = {.iterative = true,
                     .dofs = 27,
                     .iterations = 13,
                     .residual = 3.5e-9,
                     .assembly = 0.125,
                     .factorization = 0.0,
                     .solution = 1.0 / 3.0,
                     .recovery = 0.0625,
                     .device = "A card",
                     .fallback = "A reason.",
                     .threads = 12,
                     .factorBytes = 123456789012};
    return result;
}

setup::Targets faceTargets()
{
    return {.entities = {},
            .groups = {{.name = "top", .dimension = 2}},
            .elements = {},
            .nodes = {},
            .meshGeneration = 5,
            .regionEdges = {},
            .faces = {{.element = 1, .face = 5}, {.element = 2, .face = 0}}};
}

constexpr std::uint64_t kLoadCase = 4;

setup::AnalysisSettings solverSettings()
{
    setup::AnalysisSettings settings;
    settings.solver = setup::SolverChoice::Iterative;
    settings.solverTolerance = 1e-10;
    settings.solverIterations = 2500;
    return settings;
}

setup::Document solidDocument()
{
    std::vector<setup::Item> items;
    core::SolidAssignment assignment;
    assignment.material = "Steel";
    assignment.hex = core::HexFormulation::Standard;
    items.emplace_back(setup::SolidAssignmentItem{
        .id = setup::ItemId{1},
        .targets = {.groups = {{.name = "body", .dimension = 3}}, .elements = {1, 2}},
        .data = assignment});
    items.emplace_back(setup::SpringItem{.id = setup::ItemId{2},
                                         .targets = faceTargets(),
                                         .axes = core::EdgeAxes::NormalTangent,
                                         .translational = Vector3d(7e4, 1.0 / 3.0, 0),
                                         .rotational = Vector3d::Zero()});
    items.emplace_back(setup::LoadCase{.id = setup::ItemId{kLoadCase}, .name = "G"});
    items.emplace_back(
        setup::LoadItem{.id = setup::ItemId{5},
                        .loadCase = setup::ItemId{kLoadCase},
                        .targets = faceTargets(),
                        .action = setup::FaceLoad{.kind = core::FaceLoad::Kind::Pressure,
                                                  .value = Vector3d(12.5, 0, 0)}});
    items.emplace_back(
        setup::LoadItem{.id = setup::ItemId{6},
                        .loadCase = setup::ItemId{kLoadCase},
                        .targets = faceTargets(),
                        .action = setup::FaceLoad{.kind = core::FaceLoad::Kind::Traction,
                                                  .value = Vector3d(-1.0, 2.0 / 3.0, 4.0)}});
    core::SolidInitialStrain strain;
    strain.strain = tensor(-2e-4);
    items.emplace_back(setup::LoadItem{.id = setup::ItemId{7},
                                       .loadCase = setup::ItemId{kLoadCase},
                                       .targets = {.elements = {1}, .meshGeneration = 5},
                                       .action = strain});
    setup::Document document;
    document.restore(std::move(items), 7, setup::UnitSystem::KilonewtonMetre,
                     setup::ItemId{kLoadCase}, solverSettings());
    return document;
}

Project solidProject()
{
    Project project;
    project.document = solidDocument();
    const auto mesh = solidMesh();
    project.meshes.push_back({.mesh = mesh, .map = nullptr});
    project.mesh = 0;
    project.meshGeneration = 5;
    project.meshCurrent = true;
    auto result = std::make_shared<setup::AnalysisResult>();
    result->item = setup::ItemId{kLoadCase};
    result->settings = solverSettings();
    result->mesh = mesh;
    result->data = solidResult(mesh);
    project.results.push_back({.result = result, .current = true});
    return project;
}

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
    const setup::Document before = solidDocument();
    const auto& assignment = itemAs<setup::SolidAssignmentItem>(after, 1);
    CHECK(assignment.targets == itemAs<setup::SolidAssignmentItem>(before, 1).targets);
    CHECK(assignment.data.material == "Steel");
    CHECK(assignment.data.hex == core::HexFormulation::Standard);
    const auto& spring = itemAs<setup::SpringItem>(after, 2);
    CHECK(spring.targets == faceTargets());
    CHECK(spring.axes == core::EdgeAxes::NormalTangent);
    CHECK(spring.translational == Vector3d(7e4, 1.0 / 3.0, 0));
    for (const std::uint64_t id : {5, 6}) {
        CHECK(actionOf<setup::FaceLoad>(after, id) == actionOf<setup::FaceLoad>(before, id));
        CHECK(itemAs<setup::LoadItem>(after, id).targets == faceTargets());
    }
    CHECK(actionOf<core::SolidInitialStrain>(after, 7).strain == tensor(-2e-4));
    CHECK(after.analysis() == solverSettings());
}

void checkResult(const core::StaticResult& after, const core::StaticResult& before)
{
    REQUIRE(after.solids.elementCount() == before.solids.elementCount());
    CHECK(after.solids.offsets == before.solids.offsets);
    CHECK(after.solids.stress == before.solids.stress);
    CHECK(after.solids.strain == before.solids.strain);
    CHECK(after.solids.centroidStress == before.solids.centroidStress);
    CHECK(after.solidGroup == before.solidGroup);
    const auto& r = after.solver;
    const auto& s = before.solver;
    CHECK(r.iterative == s.iterative);
    CHECK(r.dofs == s.dofs);
    CHECK(r.iterations == s.iterations);
    CHECK(r.residual == s.residual);
    CHECK(r.assembly == s.assembly);
    CHECK(r.factorization == s.factorization);
    CHECK(r.solution == s.solution);
    CHECK(r.recovery == s.recovery);
    CHECK(r.device == s.device); // REQ-038-11
    CHECK(r.fallback == s.fallback);
    CHECK(r.threads == s.threads);
    CHECK(r.factorBytes == s.factorBytes);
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

constexpr std::array kResultKeys{"solids", "solidGroup", "solver"};
constexpr std::array kSolverKeys{"solver", "solverTolerance", "solverIterations"};

} // namespace

TEST_CASE("a 3D project goes to the current version and back in both formats", "[io][solid]")
{
    const ProjectFormat format = GENERATE(ProjectFormat::Binary, ProjectFormat::Text);
    const Project project = solidProject();
    const std::string file = fem::io::writeProject(project, "test", format);
    CHECK(fem::io::kProjectFormatVersion >= 9);
    if (format == ProjectFormat::Binary) {
        const auto decoded = detail::decodeBinary(file);
        REQUIRE(decoded.has_value());
        CHECK(decoded->version == static_cast<std::uint32_t>(fem::io::kProjectFormatVersion));
    } else {
        CHECK(treeOf(file).at("formatVersion") == fem::io::kProjectFormatVersion);
    }

    const auto read = fem::io::readProject(file);
    REQUIRE(read.has_value());
    checkDocument(read->document);
    REQUIRE(read->results.size() == 1);
    CHECK(read->results[0].result->settings == solverSettings());
    checkResult(staticOf(*read), staticOf(project));

    // Nothing lost, nothing added: the same file when written again.
    CHECK(fem::io::writeProject(*read, "test", format) == file);
}

TEST_CASE("the 3D fields are absent when empty", "[io][solid]")
{
    Project project = solidProject();
    const Json tree = treeOf(fem::io::writeProject(project, "test", ProjectFormat::Text));
    bool withFaces = false;
    bool withoutFaces = false;
    for (const Json& item : tree.at("document").at("items")) {
        for (const auto& [kind, body] : item.items()) {
            if (body.is_object() && body.contains("targets")) {
                (body.at("targets").contains("faces") ? withFaces : withoutFaces) = true;
            }
        }
    }
    CHECK(withFaces);
    CHECK(withoutFaces);
    for (const char* key : kSolverKeys) {
        INFO(key);
        CHECK(tree.at("document").at("analysis").contains(key));
    }
    for (const char* key : kResultKeys) {
        INFO(key);
        CHECK(tree.at("results").at(0).at("static").contains(key));
    }

    // Default settings and a result without 3D elements write none of them.
    const std::vector<setup::Item> items(project.document.items().begin(),
                                         project.document.items().end());
    project.document.restore(items, project.document.lastId(), setup::UnitSystem::KilonewtonMetre,
                             project.document.activeCase(), {});
    auto result = std::make_shared<setup::AnalysisResult>(*project.results[0].result);
    result->settings = {};
    core::StaticResult bars = std::get<core::StaticResult>(result->data);
    bars.solids.clear();
    bars.solidGroup.assign(bars.solidGroup.size(), -1);
    bars.solver = {};
    result->data = bars;
    project.results[0].result = result;
    const Json plain = treeOf(fem::io::writeProject(project, "test", ProjectFormat::Text));
    for (const char* key : kSolverKeys) {
        INFO(key);
        CHECK_FALSE(plain.at("document").at("analysis").contains(key));
        CHECK_FALSE(plain.at("results").at(0).at("settings").contains(key));
    }
    const Json& data = plain.at("results").at(0).at("static");
    for (const char* key : kResultKeys) {
        INFO(key);
        CHECK_FALSE(data.contains(key));
    }
    const auto read = fem::io::readProject(fem::io::writeProject(project, "test"));
    REQUIRE(read.has_value());
    CHECK(read->document.analysis() == setup::AnalysisSettings{});
    const core::StaticResult& empty = staticOf(*read);
    CHECK(empty.solids.empty());
    CHECK(empty.solidGroup.empty());
    CHECK(empty.solver.dofs == 0);
}

TEST_CASE("a version 8 file opens with the 3D fields at their defaults", "[io][solid]")
{
    // A version 9 file without what version 8 did not have, marked 8.
    Json tree = treeOf(fem::io::writeProject(solidProject(), "test", ProjectFormat::Text));
    tree["formatVersion"] = 8;
    Json kept = Json::array();
    for (Json& item : tree["document"]["items"]) {
        const bool isNew =
            item.contains("solidAssignment") || item.contains("spring") ||
            (item.contains("load") && item["load"]["action"].contains("faceLoad")) ||
            (item.contains("load") && item["load"]["action"].contains("solidInitialStrain"));
        if (!isNew) {
            kept.push_back(item);
        }
    }
    tree["document"]["items"] = kept;
    for (const char* key : kSolverKeys) {
        tree["document"]["analysis"].erase(key);
        tree["results"][0]["settings"].erase(key);
    }
    for (const char* key : kResultKeys) {
        tree["results"][0]["static"].erase(key);
    }
    const std::string text = detail::writeText(tree);
    REQUIRE(fem::io::projectFormatOf(text) == ProjectFormat::Text);
    const auto read = fem::io::readProject(text);
    REQUIRE(read.has_value());
    CHECK(read->document.size() == 1); // the load case
    CHECK(read->document.analysis() == setup::AnalysisSettings{});
    REQUIRE(read->results.size() == 1);
    CHECK(read->results[0].result->settings == setup::AnalysisSettings{});
    const core::StaticResult& result = staticOf(*read);
    CHECK(result.solids.empty());
    CHECK(result.solidGroup.empty());
    CHECK(result.solver.dofs == 0);
    CHECK_FALSE(result.solver.iterative);
    // Written again, it is a file of the current version.
    CHECK(treeOf(fem::io::writeProject(*read, "test", ProjectFormat::Text)).at("formatVersion") ==
          fem::io::kProjectFormatVersion);
}

TEST_CASE("bad 3D records are refused", "[io][solid]")
{
    const Json good = treeOf(fem::io::writeProject(solidProject(), "test", ProjectFormat::Text));
    const auto refused = [](const Json& bad) {
        const auto read = fem::io::readProject(detail::writeText(bad));
        REQUIRE_FALSE(read.has_value());
        return read.error();
    };
    using ErrorKind = fem::io::ProjectError::Kind;
    const auto withFace = [&good](const Json& face) {
        Json bad = good;
        for (Json& item : bad["document"]["items"]) {
            if (item.contains("spring")) {
                item["spring"]["targets"]["faces"][0] = face;
            }
        }
        return bad;
    };
    SECTION("a face target of one number")
    {
        CHECK(refused(withFace(Json::array({1}))).kind == ErrorKind::WrongType);
    }
    SECTION("a face target on element 0")
    {
        CHECK(refused(withFace(Json::array({0, 1}))).kind == ErrorKind::Inconsistent);
    }
    SECTION("a negative face")
    {
        CHECK(refused(withFace(Json::array({1, -1}))).kind == ErrorKind::Inconsistent);
    }
    SECTION("an unknown hex formulation")
    {
        Json bad = good;
        for (Json& item : bad["document"]["items"]) {
            if (item.contains("solidAssignment")) {
                item["solidAssignment"]["data"]["hex"] = "Reduced";
            }
        }
        CHECK_FALSE(fem::io::readProject(detail::writeText(bad)).has_value());
    }
    SECTION("an initial strain of 4 components")
    {
        Json bad = good;
        for (Json& item : bad["document"]["items"]) {
            if (item.contains("load") && item["load"]["action"].contains("solidInitialStrain")) {
                item["load"]["action"]["solidInitialStrain"]["strain"] =
                    Json::array({1.0, 2.0, 3.0, 4.0});
            }
        }
        CHECK(refused(bad).kind == ErrorKind::WrongType);
    }
    SECTION("a non-positive solver tolerance")
    {
        Json bad = good;
        bad["document"]["analysis"]["solverTolerance"] = 0.0;
        CHECK(refused(bad).kind == ErrorKind::Inconsistent);
    }
    SECTION("a solid with values at 7 nodes")
    {
        // Version 12: the table of the values at the element's nodes.
        Json bad = good;
        Json& offsets = bad["results"][0]["static"]["solids"]["offsets"];
        REQUIRE(offsets.is_array());
        // By index: the Line2, the Quad4, the Tet4 (4 values), the Hex8.
        REQUIRE(offsets[3] == 4);
        offsets[3] = 3;
        CHECK(refused(bad).kind == ErrorKind::Inconsistent);
    }
    SECTION("tensors of another size")
    {
        Json bad = good;
        Json& tensors = bad["results"][0]["static"]["solids"]["stress"];
        REQUIRE(tensors.is_array());
        tensors.erase(tensors.size() - 1);
        CHECK(refused(bad).kind == ErrorKind::InvalidBlob);
    }
    SECTION("a solid group of another size")
    {
        Json bad = good;
        bad["results"][0]["static"]["solidGroup"] = Json::array({0, 1});
        CHECK(refused(bad).kind == ErrorKind::InvalidBlob);
    }
    SECTION("a negative time in the solver report")
    {
        Json bad = good;
        bad["results"][0]["static"]["solver"]["assembly"] = -1.0;
        CHECK(refused(bad).kind == ErrorKind::Inconsistent);
    }
}

namespace {

class ScratchFolder
{
public:
    ScratchFolder()
        : m_path(std::filesystem::temp_directory_path() /
                 ("femapp_solid_vtu_" +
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

std::string exported(const setup::AnalysisResult& result, const std::filesystem::path& folder)
{
    const auto written = fem::io::exportVtu({.mesh = result.mesh.get(),
                                             .results = {&result},
                                             .current = {true},
                                             .names = {"G"},
                                             .units = setup::UnitSystem::KilonewtonMetre},
                                            folder / "solid.vtu");
    REQUIRE(written.has_value());
    return fileText(folder / "solid_0.vtu");
}

const std::string& stressUnit()
{
    static const std::string unit =
        " [" + setup::unitLabel(setup::UnitSystem::KilonewtonMetre, setup::quantity::kStress) + "]";
    return unit;
}

bool near(double a, double b)
{
    return std::abs(a - b) <= 1e-12 * (1.0 + std::abs(b));
}

} // namespace

TEST_CASE("the vtu carries the stresses of the 3D elements", "[io][solid]")
{
    const Project project = solidProject();
    const setup::AnalysisResult& result = *project.results[0].result;
    const core::StaticResult& data = staticOf(project);
    const core::Mesh& mesh = *result.mesh;
    const ScratchFolder folder;
    const std::string xml = exported(result, folder.path());
    const std::string& stress = stressUnit();

    constexpr std::array<const char*, 6> kNames{"stress xx", "stress yy", "stress xy",
                                                "stress zz", "stress yz", "stress zx"};
    const auto component = [](const core::SolidTensor& t, std::size_t k) {
        const std::array<double, 6> values{t.xx, t.yy, t.xy, t.zz, t.yz, t.zx};
        return values.at(k);
    };

    // Per cell, at the centroid; NaN for the quad and the line.
    const auto cells = static_cast<std::size_t>(mesh.elementCount());
    const auto nodes = static_cast<std::size_t>(mesh.nodeCount());
    for (std::size_t k = 0; k < kNames.size(); ++k) {
        INFO(kNames.at(k));
        const auto column = arrayOf(xml, kNames.at(k) + stress);
        REQUIRE(column.size() == cells);
        for (std::size_t e = 0; e < cells; ++e) {
            const auto element = static_cast<core::ElementIndex>(e);
            if (data.solids.count(element) == 0) {
                CHECK(std::isnan(column[e]));
            } else {
                CHECK(column[e] == component(data.solids.centroidOf(element), k));
            }
        }
        // Per node, the average of the corners of the 3D elements touching it.
        std::vector<double> sum(nodes, 0.0);
        std::vector<int> count(nodes, 0);
        for (std::size_t e = 0; e < cells; ++e) {
            const auto solid = data.solids.stressOf(static_cast<core::ElementIndex>(e));
            const auto element = mesh.elementNodes(static_cast<core::ElementIndex>(e));
            for (std::size_t c = 0; c < solid.size(); ++c) {
                const auto n = static_cast<std::size_t>(element[c]);
                sum[n] += component(solid[c], k);
                ++count[n];
            }
        }
        const auto average = arrayOf(xml, kNames.at(k) + stress + " (nodal average)");
        REQUIRE(average.size() == nodes);
        for (std::size_t n = 0; n < nodes; ++n) {
            REQUIRE(count[n] > 0);
            CHECK(near(average[n], sum[n] / count[n]));
        }
    }
    const auto mises = arrayOf(xml, "von Mises" + stress);
    REQUIRE(mises.size() == cells);
    for (std::size_t e = 0; e < cells; ++e) {
        const auto element = static_cast<core::ElementIndex>(e);
        if (data.solids.count(element) == 0) {
            CHECK(std::isnan(mises[e]));
        } else {
            CHECK(mises[e] == core::vonMises(data.solids.centroidOf(element)));
        }
    }
    CHECK(arrayOf(xml, "von Mises" + stress + " (nodal average)").size() == nodes);
}

TEST_CASE("2D and 3D elements share the stress arrays of the vtu", "[io][solid]")
{
    Project project = solidProject();
    auto result = std::make_shared<setup::AnalysisResult>(*project.results[0].result);
    core::StaticResult data = std::get<core::StaticResult>(result->data);
    const core::Mesh& mesh = *result->mesh;
    const auto cells = static_cast<std::size_t>(mesh.elementCount());
    // The internal indices of the hex and of the quad.
    std::size_t h = cells;
    std::size_t q = cells;
    for (std::size_t e = 0; e < cells; ++e) {
        const core::ElementType type = mesh.elementType(static_cast<core::ElementIndex>(e));
        if (type == core::ElementType::Hex8) {
            h = e;
        } else if (type == core::ElementType::Quad4) {
            q = e;
        }
    }
    REQUIRE(h < cells);
    REQUIRE(q < cells);
    data.planes.clear();
    for (std::size_t e = 0; e < cells; ++e) {
        const std::uint32_t first = data.planes.appendElement(e == q ? 4 : 0);
        if (e != q) {
            continue;
        }
        for (std::size_t c = 0; c < 4; ++c) {
            const double v = 1000.0 + static_cast<double>(c);
            data.planes.stress[first + c] = {.xx = v, .yy = -v, .xy = v / 2.0, .zz = 0.5};
        }
        data.planes.centroidStress.back() = {.xx = 7.0, .yy = -7.0, .xy = 3.5, .zz = 0.5};
    }
    result->data = data;
    const ScratchFolder folder;
    const std::string xml = exported(*result, folder.path());
    const std::string& stress = stressUnit();

    const auto xx = arrayOf(xml, "stress xx" + stress);
    const auto yz = arrayOf(xml, "stress yz" + stress);
    CHECK(xx[q] == 7.0);
    CHECK(std::isnan(yz[q]));
    CHECK(xx[h] == data.solids.centroidOf(static_cast<core::ElementIndex>(h)).xx);
    // Node 1: corner 0 of the hex and of the quad, of no other element; yz
    // of the hex only.
    const auto node =
        static_cast<std::size_t>(mesh.elementNodes(static_cast<core::ElementIndex>(q))[0]);
    REQUIRE(node ==
            static_cast<std::size_t>(mesh.elementNodes(static_cast<core::ElementIndex>(h))[0]));
    const auto xxNodes = arrayOf(xml, "stress xx" + stress + " (nodal average)");
    const auto yzNodes = arrayOf(xml, "stress yz" + stress + " (nodal average)");
    CHECK(near(xxNodes[node],
               (data.solids.stressOf(static_cast<core::ElementIndex>(h))[0].xx + 1000.0) / 2.0));
    CHECK(near(yzNodes[node], data.solids.stressOf(static_cast<core::ElementIndex>(h))[0].yz));
}

TEST_CASE("a vtu without 3D results has no 3D arrays", "[io][solid]")
{
    Project project = solidProject();
    auto result = std::make_shared<setup::AnalysisResult>(*project.results[0].result);
    core::StaticResult bars = std::get<core::StaticResult>(result->data);
    bars.solids.clear();
    result->data = bars;
    const ScratchFolder folder;
    const std::string xml = exported(*result, folder.path());
    CHECK(xml.find("stress") == std::string::npos);
    CHECK(xml.find("von Mises") == std::string::npos);
}
