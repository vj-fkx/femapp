// Feature 028, T11 (REQ-028-22, 24; design §5.8; ADR 0027): version 12 of
// the project file, in both formats: the order of the elements of the
// drawing, the integration of the 2D and 3D assignments and the 2D and 3D
// results at every node of the elements; a version 11 file opens with
// Linear, Full and its corner results in the tables; version 13 is refused.
// The .vtu of quadratic elements averages the values at every node.

#include "binary_format.hpp"
#include "checked.hpp"
#include "crc32.hpp"
#include "json_codec.hpp"
#include "text_format.hpp"

#include <fem/core/element_integration.hpp>
#include <fem/core/element_type.hpp>
#include <fem/core/mesh.hpp>
#include <fem/core/mesh_builder.hpp>
#include <fem/core/plane.hpp>
#include <fem/core/solid.hpp>
#include <fem/core/static_analysis.hpp>
#include <fem/geom/drawing.hpp>
#include <fem/io/project.hpp>
#include <fem/io/vtu_export.hpp>
#include <fem/setup/analysis.hpp>
#include <fem/setup/document.hpp>
#include <fem/setup/units.hpp>

#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>
#include <nlohmann/json.hpp>
#include <tl/expected.hpp>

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
using core::ElementType;
using Eigen::Vector3d;
using fem::io::Project;
using fem::io::ProjectError;
using fem::io::ProjectFormat;
using fem::io::test::checked;
using Json = nlohmann::json;

template <typename T, typename E>
const T& value(const tl::expected<T, E>& expected)
{
    REQUIRE(expected.has_value());
    if (!expected.has_value()) {
        throw std::logic_error("no value");
    }
    return *expected;
}

bool isPlane(ElementType type)
{
    const core::ElementFamily family = core::elementTypeInfo(type).family;
    return family == core::ElementFamily::Triangle || family == core::ElementFamily::Quadrilateral;
}

bool isSolid(ElementType type)
{
    return core::elementTypeInfo(type).dimension == 3;
}

// One element of each of `types`, each at Gmsh's reference coordinates moved
// 10 along x per element (element k + 1, nodes 100 k + 1 on), and a Line2
// from the first node of the first element to that of the last.
std::shared_ptr<const core::Mesh> meshOf(const std::vector<ElementType>& types)
{
    core::MeshBuilder builder;
    std::vector<std::vector<core::ExternalId>> nodes;
    for (std::size_t k = 0; k < types.size(); ++k) {
        std::vector<core::ExternalId> ids;
        const auto reference = core::referenceNodeCoordinates(types[k]);
        for (std::size_t n = 0; n < reference.size(); ++n) {
            const auto id = static_cast<core::ExternalId>((100 * k) + n + 1);
            const std::array<double, 3>& p = reference[n];
            (void)value(
                builder.addNode(id, Vector3d(p[0] + (10.0 * static_cast<double>(k)), p[1], p[2])));
            ids.push_back(id);
        }
        nodes.push_back(std::move(ids));
    }
    for (std::size_t k = 0; k < types.size(); ++k) {
        (void)value(builder.addElement(types[k], static_cast<core::ExternalId>(k + 1), nodes[k]));
    }
    const std::array<core::ExternalId, 2> line{nodes.front().front(), nodes.back().front()};
    (void)value(builder.addElement(ElementType::Line2,
                                   static_cast<core::ExternalId>(types.size() + 1), line));
    return std::make_shared<const core::Mesh>(value(builder.build()));
}

core::PlaneTensor planeTensor(double base)
{
    return {.xx = base, .yy = base + 0.25, .xy = -base / 3.0, .zz = base * 1e-3};
}

core::SolidTensor solidTensor(double base)
{
    return {.xx = base,
            .yy = base + 0.25,
            .zz = -base / 7.0,
            .xy = -base / 3.0,
            .yz = base * 1e-3,
            .zx = 2.0 * base - 1.0};
}

// Values at every node of the 2D and 3D elements, none on the line.
core::StaticResult resultOf(const std::shared_ptr<const core::Mesh>& mesh)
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
    result.planeGroup.assign(elements, -1);
    result.solidGroup.assign(elements, -1);
    bool anyPlane = false;
    bool anySolid = false;
    for (std::size_t e = 0; e < elements; ++e) {
        const auto element = static_cast<core::ElementIndex>(e);
        const ElementType type = mesh->elementType(element);
        const auto count = static_cast<std::uint32_t>(core::elementTypeInfo(type).nodeCount);
        const std::uint32_t planeFirst = result.planes.appendElement(isPlane(type) ? count : 0);
        const std::uint32_t solidFirst = result.solids.appendElement(isSolid(type) ? count : 0);
        const auto base = 10.0 * static_cast<double>(e);
        for (std::uint32_t k = 0; k < count; ++k) {
            const double at = base + static_cast<double>(k);
            if (isPlane(type)) {
                result.planes.stress[planeFirst + k] = planeTensor(at);
                result.planes.strain[planeFirst + k] = planeTensor(1e-4 * at);
            } else if (isSolid(type)) {
                result.solids.stress[solidFirst + k] = solidTensor(at);
                result.solids.strain[solidFirst + k] = solidTensor(1e-4 * at);
            }
        }
        if (isPlane(type)) {
            result.planes.centroidStress.back() = planeTensor(100.0 + base);
            result.planeGroup[e] = 0;
            anyPlane = true;
        } else if (isSolid(type)) {
            result.solids.centroidStress.back() = solidTensor(100.0 + base);
            result.solidGroup[e] = static_cast<std::int32_t>(e);
            anySolid = true;
        }
    }
    if (!anyPlane) {
        result.planes.clear();
        result.planeGroup.clear();
    } else {
        result.planeState = core::PlaneState::PlaneStress;
    }
    if (!anySolid) {
        result.solids.clear();
        result.solidGroup.clear();
    } else {
        result.solver = {.iterative = false,
                         .dofs = 30,
                         .iterations = 0,
                         .residual = 0.0,
                         .assembly = 0.125,
                         .factorization = 0.25,
                         .solution = 0.0625,
                         .recovery = 0.0};
    }
    return result;
}

constexpr std::uint64_t kLoadCase = 4;

// A 2D assignment (1), a 3D one (2) and another 3D one (3), and the load case.
setup::Document documentOf(core::Integration plane, core::Integration solid)
{
    std::vector<setup::Item> items;
    core::PlaneAssignment flat;
    flat.material = "Steel";
    flat.thickness = 0.25;
    flat.integration = plane;
    items.emplace_back(
        setup::PlaneAssignmentItem{.id = setup::ItemId{1},
                                   .targets = {.groups = {{.name = "web", .dimension = 2}}},
                                   .data = flat});
    core::SolidAssignment body;
    body.material = "Steel";
    body.integration = solid;
    items.emplace_back(setup::SolidAssignmentItem{
        .id = setup::ItemId{2}, .targets = {.elements = {2}, .meshGeneration = 5}, .data = body});
    body.integration = core::Integration::Full;
    items.emplace_back(setup::SolidAssignmentItem{
        .id = setup::ItemId{3}, .targets = {.elements = {3}, .meshGeneration = 5}, .data = body});
    items.emplace_back(setup::LoadCase{.id = setup::ItemId{kLoadCase}, .name = "G"});
    setup::Document document;
    document.restore(std::move(items), kLoadCase, setup::UnitSystem::KilonewtonMetre,
                     setup::ItemId{kLoadCase}, setup::AnalysisSettings{});
    return document;
}

Project projectOf(const std::vector<ElementType>& types, geom::ElementOrder order,
                  core::Integration plane, core::Integration solid)
{
    Project project;
    project.drawing.setMeshSettings({.order = order});
    project.document = documentOf(plane, solid);
    const auto mesh = meshOf(types);
    project.meshes.push_back({.mesh = mesh, .map = nullptr});
    project.mesh = 0;
    project.meshGeneration = 5;
    project.meshCurrent = true;
    auto result = std::make_shared<setup::AnalysisResult>();
    result->item = setup::ItemId{kLoadCase};
    result->mesh = mesh;
    result->data = resultOf(mesh);
    project.results.push_back({.result = result, .current = true});
    return project;
}

const std::vector<ElementType> kQuadratic{ElementType::Quad8, ElementType::Hex20,
                                          ElementType::Tet10};
const std::vector<ElementType> kLinear{ElementType::Quad4, ElementType::Hex8, ElementType::Tet4};

Project quadraticProject()
{
    return projectOf(kQuadratic, geom::ElementOrder::Quadratic, core::Integration::Reduced,
                     core::Integration::Reduced);
}

Project linearProject()
{
    return projectOf(kLinear, geom::ElementOrder::Linear, core::Integration::Full,
                     core::Integration::Full);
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

core::ElementIndex indexOf(const core::Mesh& mesh, core::ExternalId id)
{
    const auto index = mesh.findElement(id);
    REQUIRE(index.has_value());
    return index.value_or(-1);
}

const core::StaticResult& staticOf(const Project& project)
{
    REQUIRE(project.results.size() == 1);
    REQUIRE(std::holds_alternative<core::StaticResult>(project.results[0].result->data));
    return std::get<core::StaticResult>(project.results[0].result->data);
}

template <typename T>
const T& itemAs(const setup::Document& document, std::uint64_t id)
{
    const setup::Item* item = document.find(setup::ItemId{id});
    REQUIRE(item != nullptr);
    REQUIRE(std::holds_alternative<T>(*item));
    return std::get<T>(*item);
}

template <class Tensor>
void checkTable(const core::ElementTensors<Tensor>& after,
                const core::ElementTensors<Tensor>& before)
{
    CHECK(after.offsets == before.offsets);
    CHECK(after.stress == before.stress);
    CHECK(after.strain == before.strain);
    CHECK(after.centroidStress == before.centroidStress);
}

void checkResults(const Project& read, const Project& project)
{
    const core::StaticResult& after = staticOf(read);
    const core::StaticResult& before = staticOf(project);
    checkTable(after.planes, before.planes);
    checkTable(after.solids, before.solids);
}

// The table `key` of a result of version 12 as version 11 had it: the count
// of values ("corners", at most `slots`) and per element `slots` stresses,
// `slots` strains (zeros after the corners) and the centroid stress.
void toVersion11(Json& data, const char* key, std::size_t size, std::size_t slots)
{
    Json& table = data.at(key);
    const detail::JsonReader reader(table);
    const auto blob = [&](const char* name, auto tag) {
        using T = decltype(tag);
        const auto read =
            reader.at(name).and_then([](const detail::JsonReader& r) { return r.blob<T>(); });
        REQUIRE(read.has_value());
        return *read;
    };
    const std::vector<std::uint64_t> offsets = blob("offsets", std::uint64_t{});
    const std::vector<double> stress = blob("stress", double{});
    const std::vector<double> strain = blob("strain", double{});
    const std::vector<double> centroid = blob("centroid", double{});
    std::vector<std::uint8_t> corners;
    std::vector<double> tensors;
    for (std::size_t e = 0; e + 1 < offsets.size(); ++e) {
        const std::size_t first = offsets[e];
        const std::size_t count = offsets[e + 1] - first;
        REQUIRE(count <= slots);
        corners.push_back(static_cast<std::uint8_t>(count));
        for (const std::vector<double>* values : {&stress, &strain}) {
            for (std::size_t k = 0; k < slots * size; ++k) {
                tensors.push_back(k < count * size ? (*values)[(first * size) + k] : 0.0);
            }
        }
        for (std::size_t k = 0; k < size; ++k) {
            tensors.push_back(centroid[(e * size) + k]);
        }
    }
    table = Json{{"corners", detail::writeBlob<std::uint8_t>(corners)},
                 {"tensors", detail::writeBlob<double>(tensors)}};
}

// The tree of a version 12 file of the linear project as version 11 wrote it.
Json version11Tree(ProjectFormat format)
{
    Json tree = treeOf(fem::io::writeProject(linearProject(), "test", format));
    Json& data = tree.at("results").at(0).at("static");
    toVersion11(data, "planes", 4, 4);
    toVersion11(data, "solids", 6, 8);
    return tree;
}

// The binary file of `tree` marked `version`, its CRC made right (design
// 014 §5.1.2: the version at byte 8, the header's CRC at its end).
std::string binaryOf(const Json& tree, std::uint32_t version)
{
    std::string file = detail::encodeBinary(tree, "test");
    for (std::size_t k = 0; k < 4; ++k) {
        file[8 + k] = static_cast<char>(static_cast<std::uint8_t>(version >> (8 * k)));
    }
    std::uint32_t header = 0;
    for (std::size_t k = 0; k < 4; ++k) {
        header |= static_cast<std::uint32_t>(static_cast<std::uint8_t>(file[12 + k])) << (8 * k);
    }
    const std::uint32_t crc = detail::crc32(
        {reinterpret_cast<const std::uint8_t*>(file.data()), static_cast<std::size_t>(header - 4)});
    for (std::size_t k = 0; k < 4; ++k) {
        file[header - 4 + k] = static_cast<char>(static_cast<std::uint8_t>(crc >> (8 * k)));
    }
    return file;
}

} // namespace

TEST_CASE("REQ-028-24: the order, the integration and the quadratic results go to version 12 "
          "and back in both formats",
          "[io][quadratic]")
{
    const ProjectFormat format = GENERATE(ProjectFormat::Binary, ProjectFormat::Text);
    CHECK(fem::io::kProjectFormatVersion >= 12);
    CHECK(detail::kBinaryFormatVersion >= 12U);
    const Project project = quadraticProject();
    const std::string file = fem::io::writeProject(project, "test", format);
    const auto opened = fem::io::readProject(file);
    const Project& read = value(opened);

    CHECK(read.drawing.meshSettings().order == geom::ElementOrder::Quadratic);
    CHECK(itemAs<setup::PlaneAssignmentItem>(read.document, 1).data.integration ==
          core::Integration::Reduced);
    CHECK(itemAs<setup::SolidAssignmentItem>(read.document, 2).data.integration ==
          core::Integration::Reduced);
    CHECK(itemAs<setup::SolidAssignmentItem>(read.document, 3).data.integration ==
          core::Integration::Full);
    checkResults(read, project);
    // The values at all the nodes: 8 of the Quad8, 20 of the Hex20, 10 of
    // the Tet10.
    const core::StaticResult& result = staticOf(read);
    const core::Mesh& mesh = *read.meshes.at(0).mesh;
    CHECK(result.planes.count(indexOf(mesh, 1)) == 8);
    CHECK(result.solids.count(indexOf(mesh, 2)) == 20);
    CHECK(result.solids.count(indexOf(mesh, 3)) == 10);
    CHECK(result.solids.count(indexOf(mesh, 4)) == 0);

    // Nothing lost, nothing added: the same file when written again.
    CHECK(fem::io::writeProject(read, "test", format) == file);
}

TEST_CASE("REQ-028-24: version 12 writes the keys of the design", "[io][quadratic]")
{
    const Json tree =
        treeOf(fem::io::writeProject(quadraticProject(), "test", ProjectFormat::Text));
    CHECK(tree.at("formatVersion") == fem::io::kProjectFormatVersion);
    CHECK(tree.at("drawing").at("meshSettings").at("order") == "Quadratic");
    const Json& items = tree.at("document").at("items");
    CHECK(items.at(0).at("planeAssignment").at("data").at("integration") == "Reduced");
    CHECK(items.at(1).at("solidAssignment").at("data").at("integration") == "Reduced");
    // Full, the default, is not written; nor the Linear order.
    CHECK_FALSE(items.at(2).at("solidAssignment").at("data").contains("integration"));
    const Json linear = treeOf(fem::io::writeProject(linearProject(), "test", ProjectFormat::Text));
    CHECK_FALSE(linear.at("drawing").contains("meshSettings"));
    CHECK_FALSE(linear.at("document")
                    .at("items")
                    .at(0)
                    .at("planeAssignment")
                    .at("data")
                    .contains("integration"));

    // The tables: offsets per element (by index: the Line2, the Quad8, the
    // Tet10, the Hex20) and one more, the doubles of each node's tensor, the
    // centroid per element.
    const Json& data = tree.at("results").at(0).at("static");
    const Json& planes = data.at("planes");
    CHECK(planes.at("offsets") == Json::parse("[0, 0, 8, 8, 8]"));
    CHECK(planes.at("stress").size() == std::size_t{4} * 8);
    CHECK(planes.at("strain").size() == std::size_t{4} * 8);
    CHECK(planes.at("centroid").size() == std::size_t{4} * 4);
    CHECK(planes.at("stress").at(std::size_t{4} * 7) == 17.0); // the last mid node of element 1
    const Json& solids = data.at("solids");
    CHECK(solids.at("offsets") == Json::parse("[0, 0, 0, 10, 30]"));
    CHECK(solids.at("stress").size() == std::size_t{6} * 30);
    CHECK(solids.at("centroid").size() == std::size_t{6} * 4);
    CHECK_FALSE(planes.contains("corners"));
    CHECK_FALSE(solids.contains("tensors"));
}

TEST_CASE("REQ-028-24: a version 11 file opens with Linear, Full and its corner results",
          "[io][quadratic]")
{
    const ProjectFormat format = GENERATE(ProjectFormat::Binary, ProjectFormat::Text);
    const Project project = linearProject();
    Json tree = version11Tree(format);
    std::string file;
    if (format == ProjectFormat::Binary) {
        file = binaryOf(tree, 11);
        const auto decoded = detail::decodeBinary(file);
        REQUIRE(decoded.has_value());
        CHECK(decoded->version == 11U);
    } else {
        tree["formatVersion"] = 11;
        file = detail::writeText(tree);
    }
    const auto opened = fem::io::readProject(file);
    const Project& read = value(opened);
    CHECK(read.drawing.meshSettings() == geom::MeshSettings{});
    for (const std::uint64_t id : {2, 3}) {
        CHECK(itemAs<setup::SolidAssignmentItem>(read.document, id).data.integration ==
              core::Integration::Full);
    }
    CHECK(itemAs<setup::PlaneAssignmentItem>(read.document, 1).data.integration ==
          core::Integration::Full);
    // The corners are the nodes of the linear elements.
    checkResults(read, project);
    const core::StaticResult& result = staticOf(read);
    const core::Mesh& mesh = *read.meshes.at(0).mesh;
    CHECK(result.planes.count(indexOf(mesh, 1)) == 4);
    CHECK(result.solids.count(indexOf(mesh, 2)) == 8);
    CHECK(result.solids.count(indexOf(mesh, 3)) == 4);

    // Written again, it is the file of the current version of the same project.
    CHECK(fem::io::writeProject(read, "test", format) ==
          fem::io::writeProject(project, "test", format));
}

TEST_CASE("REQ-028-24: a version 11 table of another layout is refused", "[io][quadratic]")
{
    // As the text has it: the blobs as arrays.
    const auto parsed = detail::readText(detail::writeText(version11Tree(ProjectFormat::Text)));
    REQUIRE(parsed.has_value());
    Json tree = *parsed;
    tree["formatVersion"] = 11;
    // 3 corners on the Quad4 (element 1, after the line): the table of
    // version 12 does not match its 4 nodes.
    Json& corners = tree.at("results").at(0).at("static").at("planes").at("corners");
    REQUIRE(corners.is_array());
    REQUIRE(corners.at(1) == 4);
    corners.at(1) = 3;
    const auto read = fem::io::readProject(detail::writeText(tree));
    REQUIRE_FALSE(read.has_value());
    CHECK(read.error().kind == ProjectError::Kind::Inconsistent);
    CHECK(read.error().where == "/results/0/static/planes/offsets");
}

TEST_CASE("REQ-028-24: a newer version is refused as too new", "[io][quadratic]")
{
    constexpr int kNewer = fem::io::kProjectFormatVersion + 1;
    Json tree = treeOf(fem::io::writeProject(quadraticProject(), "test", ProjectFormat::Text));
    tree["formatVersion"] = kNewer;
    const auto text = fem::io::readProject(detail::writeText(tree));
    REQUIRE_FALSE(text.has_value());
    CHECK(text.error().kind == ProjectError::Kind::NewerFormat);
    CHECK(text.error().version == kNewer);

    const Json binaryTree =
        treeOf(fem::io::writeProject(quadraticProject(), "test", ProjectFormat::Binary));
    const auto binary = fem::io::readProject(binaryOf(binaryTree, kNewer));
    REQUIRE_FALSE(binary.has_value());
    CHECK(binary.error().kind == ProjectError::Kind::NewerFormat);
    CHECK(binary.error().version == kNewer);
}

TEST_CASE("REQ-028-24: bad orders, integrations and tables are refused where they are",
          "[io][quadratic]")
{
    const Json good =
        treeOf(fem::io::writeProject(quadraticProject(), "test", ProjectFormat::Text));
    const auto refused = [&](const std::string& pointer, const Json& bad, ProjectError::Kind kind,
                             const std::string& where) {
        Json tree = good;
        tree.at(Json::json_pointer(pointer)) = bad;
        const auto read = fem::io::readProject(detail::writeText(tree));
        INFO(pointer << " = " << bad.dump());
        REQUIRE_FALSE(read.has_value());
        CHECK(read.error().kind == kind);
        CHECK(read.error().where == where);
    };
    constexpr auto kBad = ProjectError::Kind::Inconsistent;
    constexpr auto kName = ProjectError::Kind::WrongType;
    refused("/drawing/meshSettings/order", "Cubic", kName, "/drawing/meshSettings/order");
    refused("/document/items/0/planeAssignment/data/integration", "Selective", kName,
            "/document/items/0/planeAssignment/data/integration");
    refused("/document/items/1/solidAssignment/data/integration", "Selective", kName,
            "/document/items/1/solidAssignment/data/integration");
    // The elements by index: the Line2, the Quad8, the Tet10, the Hex20.
    CHECK(good.at("/results/0/static/planes/offsets"_json_pointer) ==
          Json::parse("[0, 0, 8, 8, 8]"));
    CHECK(good.at("/results/0/static/solids/offsets"_json_pointer) ==
          Json::parse("[0, 0, 0, 10, 30]"));
    // 4 values on the Quad8 (the corners of version 11 in a file of 12).
    refused("/results/0/static/planes/offsets", Json::parse("[0, 0, 4, 4, 4]"), kBad,
            "/results/0/static/planes/offsets");
    // 20 on the Tet10, 10 on the Hex20.
    refused("/results/0/static/solids/offsets", Json::parse("[0, 0, 0, 20, 30]"), kBad,
            "/results/0/static/solids/offsets");
    // Values on the line.
    refused("/results/0/static/solids/offsets", Json::parse("[0, 2, 2, 12, 32]"), kBad,
            "/results/0/static/solids/offsets");
    refused("/results/0/static/solids/offsets", Json::parse("[1, 1, 1, 11, 31]"), kBad,
            "/results/0/static/solids/offsets");
    Json shortStress = good.at("/results/0/static/solids/stress"_json_pointer);
    shortStress.erase(shortStress.size() - 1);
    refused("/results/0/static/solids/stress", shortStress, ProjectError::Kind::InvalidBlob,
            "/results/0/static/solids/stress");
}

namespace {

class ScratchFolder
{
public:
    ScratchFolder()
        : m_path(std::filesystem::temp_directory_path() /
                 ("femapp_quadratic_vtu_" +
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

// The values of the binary DataArray of that Name.
template <typename T>
std::vector<T> arrayOf(const std::string& xml, const std::string& name)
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
    std::vector<T> values(size / sizeof(T));
    if (!values.empty()) {
        std::memcpy(values.data(), raw.data() + 8, size);
    }
    return values;
}

} // namespace

TEST_CASE("REQ-028-22: the .vtu has the quadratic cells and the values at every node",
          "[io][quadratic][vtu]")
{
    // One element of each type, apart; each type to its VTK cell, the nodes
    // in VTK's order.
    const std::vector<ElementType> types{ElementType::Quad8, ElementType::Hex20,
                                         ElementType::Wedge15, ElementType::Pyramid13,
                                         ElementType::Tet10};
    const auto mesh = meshOf(types);
    setup::AnalysisResult result;
    result.item = setup::ItemId{kLoadCase};
    result.mesh = mesh;
    result.data = resultOf(mesh);
    const core::StaticResult& data = std::get<core::StaticResult>(result.data);
    const ScratchFolder folder;
    const auto written = fem::io::exportVtu({.mesh = mesh.get(),
                                             .results = {&result},
                                             .current = {true},
                                             .names = {"G"},
                                             .units = setup::UnitSystem::KilonewtonMetre},
                                            folder.path() / "quadratic.vtu");
    REQUIRE(written.has_value());
    CHECK(written->empty()); // no type written reduced
    const std::string xml = fileText(folder.path() / "quadratic_0.vtu");

    const auto cellTypes = arrayOf<std::uint8_t>(xml, "types");
    // By index the elements go by type: Line2, Quad8, Tet10, Hex20, Wedge15,
    // Pyramid13.
    CHECK(cellTypes == std::vector<std::uint8_t>{3, 23, 24, 25, 26, 27});
    const auto connectivity = arrayOf<std::int64_t>(xml, "connectivity");
    std::size_t start = 0;
    for (int e = 0; e < mesh->elementCount(); ++e) {
        const detail::VtkCell cell = detail::vtkCellOf(mesh->elementType(e));
        const auto nodes = mesh->elementNodes(e);
        REQUIRE(cell.nodes.size() == nodes.size());
        for (std::size_t j = 0; j < cell.nodes.size(); ++j) {
            CHECK(connectivity.at(start + j) == nodes[static_cast<std::size_t>(cell.nodes[j])]);
        }
        start += cell.nodes.size();
    }

    // Per node, the values of the elements at it: every node, the mid nodes
    // included, has its element's value (no node is shared here but the
    // ends of the line, which has none).
    const std::string stress =
        " [" + setup::unitLabel(setup::UnitSystem::KilonewtonMetre, setup::quantity::kStress) + "]";
    const auto xx = arrayOf<double>(xml, "stress xx" + stress + " (nodal average)");
    const auto mises = arrayOf<double>(xml, "von Mises" + stress + " (nodal average)");
    REQUIRE(xx.size() == static_cast<std::size_t>(mesh->nodeCount()));
    REQUIRE(mises.size() == xx.size());
    std::size_t checked2d = 0;
    std::size_t checked3d = 0;
    for (int e = 0; e < mesh->elementCount(); ++e) {
        const auto nodes = mesh->elementNodes(e);
        const auto planes = data.planes.stressOf(e);
        const auto solids = data.solids.stressOf(e);
        for (std::size_t k = 0; k < planes.size(); ++k) {
            const auto n = static_cast<std::size_t>(nodes[k]);
            CHECK(xx[n] == planes[k].xx);
            ++checked2d;
        }
        for (std::size_t k = 0; k < solids.size(); ++k) {
            const auto n = static_cast<std::size_t>(nodes[k]);
            CHECK(xx[n] == solids[k].xx);
            CHECK(std::abs(mises[n] - core::vonMises(solids[k])) <= 1e-12 * (1.0 + mises[n]));
            ++checked3d;
        }
    }
    CHECK(checked2d == 8);
    CHECK(checked3d == 20 + 15 + 13 + 10);
}

TEST_CASE("REQ-028-22: a mid node shared by two elements has their average", "[io][quadratic][vtu]")
{
    // Two Quad8 side by side: the first on [0, 1] x [0, 1], the second on
    // [1, 2] x [0, 1], sharing the corners 2, 3 and the mid node 6.
    core::MeshBuilder builder;
    const std::array<Vector3d, 13> points{
        Vector3d(0, 0, 0),   Vector3d(1, 0, 0),   Vector3d(1, 1, 0),   Vector3d(0, 1, 0),
        Vector3d(0.5, 0, 0), Vector3d(1, 0.5, 0), Vector3d(0.5, 1, 0), Vector3d(0, 0.5, 0),
        Vector3d(2, 0, 0),   Vector3d(2, 1, 0),   Vector3d(1.5, 0, 0), Vector3d(2, 0.5, 0),
        Vector3d(1.5, 1, 0)};
    for (std::size_t i = 0; i < points.size(); ++i) {
        (void)value(builder.addNode(static_cast<core::ExternalId>(i + 1), points.at(i)));
    }
    const std::array<core::ExternalId, 8> first{1, 2, 3, 4, 5, 6, 7, 8};
    const std::array<core::ExternalId, 8> second{2, 9, 10, 3, 11, 12, 13, 6};
    (void)value(builder.addElement(ElementType::Quad8, 1, first));
    (void)value(builder.addElement(ElementType::Quad8, 2, second));
    const auto mesh = std::make_shared<const core::Mesh>(value(builder.build()));

    core::StaticResult data;
    data.mesh = mesh;
    data.displacements.assign(points.size(), Vector3d::Zero());
    data.reactions = data.rotations = data.reactionMoments = data.displacements;
    for (int e = 0; e < 2; ++e) {
        const std::uint32_t at = data.planes.appendElement(8);
        for (std::uint32_t k = 0; k < 8; ++k) {
            data.planes.stress[at + k] =
                planeTensor((100.0 * static_cast<double>(e)) + static_cast<double>(k));
        }
    }
    setup::AnalysisResult result;
    result.item = setup::ItemId{kLoadCase};
    result.mesh = mesh;
    result.data = data;
    const ScratchFolder folder;
    REQUIRE(fem::io::exportVtu({.mesh = mesh.get(),
                                .results = {&result},
                                .current = {true},
                                .names = {"G"},
                                .units = setup::UnitSystem::KilonewtonMetre},
                               folder.path() / "two.vtu")
                .has_value());
    const std::string xml = fileText(folder.path() / "two_0.vtu");
    const std::string stress =
        " [" + setup::unitLabel(setup::UnitSystem::KilonewtonMetre, setup::quantity::kStress) + "]";
    const auto xx = arrayOf<double>(xml, "stress xx" + stress + " (nodal average)");
    REQUIRE(xx.size() == points.size());
    const auto index = [&](core::ExternalId id) {
        const auto node = mesh->findNode(id);
        REQUIRE(node.has_value());
        return static_cast<std::size_t>(node.value_or(0));
    };
    // The mid node 6: local 5 of the first (5) and local 7 of the second (107).
    CHECK(xx[index(6)] == (5.0 + 107.0) / 2.0);
    // The corner 2: local 1 (1) and local 0 (100); a mid node of one only.
    CHECK(xx[index(2)] == (1.0 + 100.0) / 2.0);
    CHECK(xx[index(12)] == 105.0);
}
