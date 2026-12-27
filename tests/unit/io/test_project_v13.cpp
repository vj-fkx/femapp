// Feature 029, T10 (REQ-029-13, 17; design §5.8): version 13 of the project
// file, in both formats: the family of the quadratic elements of the drawing
// and the results of the Pyramid14 (no change of their layout); a version 12
// file opens with Serendipity; version 14 is refused.

#include "binary_format.hpp"
#include "crc32.hpp"
#include "json_codec.hpp"
#include "text_format.hpp"

#include <fem/core/element_type.hpp>
#include <fem/core/mesh.hpp>
#include <fem/core/mesh_builder.hpp>
#include <fem/core/solid.hpp>
#include <fem/core/static_analysis.hpp>
#include <fem/geom/drawing.hpp>
#include <fem/io/project.hpp>
#include <fem/setup/analysis.hpp>
#include <fem/setup/document.hpp>
#include <fem/setup/units.hpp>

#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>
#include <nlohmann/json.hpp>
#include <tl/expected.hpp>

#include <Eigen/Core>
#include <array>
#include <cstddef>
#include <cstdint>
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

// One Pyramid14 at Gmsh's reference coordinates (nodes 1 to 14, element 1).
std::shared_ptr<const core::Mesh> pyramidMesh()
{
    core::MeshBuilder builder;
    const auto reference = core::referenceNodeCoordinates(ElementType::Pyramid14);
    std::vector<core::ExternalId> ids;
    for (std::size_t n = 0; n < reference.size(); ++n) {
        const auto id = static_cast<core::ExternalId>(n + 1);
        const std::array<double, 3>& p = reference[n];
        (void)value(builder.addNode(id, Vector3d(p[0], p[1], p[2])));
        ids.push_back(id);
    }
    (void)value(builder.addElement(ElementType::Pyramid14, 1, ids));
    return std::make_shared<const core::Mesh>(value(builder.build()));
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

// The values at the 14 nodes of the pyramid.
core::StaticResult pyramidResult(const std::shared_ptr<const core::Mesh>& mesh)
{
    core::StaticResult result;
    result.mesh = mesh;
    for (int n = 0; n < mesh->nodeCount(); ++n) {
        const auto x = static_cast<double>(n);
        result.displacements.emplace_back(1e-3 * x, -2e-3 * x, 3e-4 * x);
        result.reactions.emplace_back(Vector3d::Zero());
        result.rotations.emplace_back(Vector3d::Zero());
        result.reactionMoments.emplace_back(Vector3d::Zero());
    }
    const std::uint32_t first = result.solids.appendElement(14);
    for (std::uint32_t k = 0; k < 14; ++k) {
        const double at = static_cast<double>(k);
        result.solids.stress[first + k] = solidTensor(at);
        result.solids.strain[first + k] = solidTensor(1e-4 * at);
    }
    result.solids.centroidStress.back() = solidTensor(100.0);
    result.solidGroup = {0};
    result.solver = {.iterative = false,
                     .dofs = 42,
                     .iterations = 0,
                     .residual = 0.0,
                     .assembly = 0.125,
                     .factorization = 0.25,
                     .solution = 0.0625,
                     .recovery = 0.0};
    return result;
}

constexpr std::uint64_t kLoadCase = 2;

Project projectOf(geom::MeshSettings settings)
{
    Project project;
    project.drawing.setMeshSettings(settings);
    std::vector<setup::Item> items;
    core::SolidAssignment body;
    body.material = "Steel";
    items.emplace_back(setup::SolidAssignmentItem{
        .id = setup::ItemId{1}, .targets = {.elements = {1}, .meshGeneration = 3}, .data = body});
    items.emplace_back(setup::LoadCase{.id = setup::ItemId{kLoadCase}, .name = "G"});
    project.document.restore(std::move(items), kLoadCase, setup::UnitSystem::KilonewtonMetre,
                             setup::ItemId{kLoadCase}, setup::AnalysisSettings{});
    const auto mesh = pyramidMesh();
    project.meshes.push_back({.mesh = mesh, .map = nullptr});
    project.mesh = 0;
    project.meshGeneration = 3;
    project.meshCurrent = true;
    auto result = std::make_shared<setup::AnalysisResult>();
    result->item = setup::ItemId{kLoadCase};
    result->mesh = mesh;
    result->data = pyramidResult(mesh);
    project.results.push_back({.result = result, .current = true});
    return project;
}

Project lagrangeProject()
{
    return projectOf(
        {.order = geom::ElementOrder::Quadratic, .family = geom::ElementFamily::Lagrange});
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

// `tree` as a file of `format` marked `version`.
std::string fileOf(Json tree, ProjectFormat format, int version)
{
    if (format == ProjectFormat::Binary) {
        return binaryOf(tree, static_cast<std::uint32_t>(version));
    }
    tree["formatVersion"] = version;
    return detail::writeText(tree);
}

const core::StaticResult& staticOf(const Project& project)
{
    REQUIRE(project.results.size() == 1);
    REQUIRE(std::holds_alternative<core::StaticResult>(project.results[0].result->data));
    return std::get<core::StaticResult>(project.results[0].result->data);
}

} // namespace

TEST_CASE("REQ-029-17: the family and the Pyramid14 results go to version 13 and back in both "
          "formats",
          "[io][quadratic]")
{
    const ProjectFormat format = GENERATE(ProjectFormat::Binary, ProjectFormat::Text);
    CHECK(fem::io::kProjectFormatVersion >= 13);
    CHECK(detail::kBinaryFormatVersion >= 13U);
    const Project project = lagrangeProject();
    const std::string file = fem::io::writeProject(project, "test", format);
    const auto opened = fem::io::readProject(file);
    const Project& read = value(opened);

    CHECK(read.drawing.meshSettings().order == geom::ElementOrder::Quadratic);
    CHECK(read.drawing.meshSettings().family == geom::ElementFamily::Lagrange);
    const core::Mesh& mesh = *read.meshes.at(0).mesh;
    REQUIRE(mesh.elementCount() == 1);
    CHECK(mesh.elementType(0) == ElementType::Pyramid14);
    const core::StaticResult& after = staticOf(read);
    const core::StaticResult& before = staticOf(project);
    CHECK(after.solids.count(0) == 14);
    CHECK(after.solids.offsets == before.solids.offsets);
    CHECK(after.solids.stress == before.solids.stress);
    CHECK(after.solids.strain == before.solids.strain);
    CHECK(after.solids.centroidStress == before.solids.centroidStress);

    // Nothing lost, nothing added: the same file when written again.
    CHECK(fem::io::writeProject(read, "test", format) == file);
}

TEST_CASE("REQ-029-17: version 13 writes the family next to the order", "[io][quadratic]")
{
    const Json tree = treeOf(fem::io::writeProject(lagrangeProject(), "test", ProjectFormat::Text));
    CHECK(tree.at("formatVersion") == fem::io::kProjectFormatVersion);
    CHECK(tree.at("drawing").at("meshSettings") ==
          Json::parse(R"({"order": "Quadratic", "family": "Lagrange"})"));
    const Json serendipity = treeOf(fem::io::writeProject(
        projectOf({.order = geom::ElementOrder::Quadratic}), "test", ProjectFormat::Text));
    CHECK(serendipity.at("drawing").at("meshSettings") ==
          Json::parse(R"({"order": "Quadratic", "family": "Serendipity"})"));
    // The default settings (Linear, Serendipity) are not written.
    const Json linear = treeOf(fem::io::writeProject(projectOf({}), "test", ProjectFormat::Text));
    CHECK_FALSE(linear.at("drawing").contains("meshSettings"));
}

TEST_CASE("REQ-029-17: a version 12 file opens with the Serendipity family", "[io][quadratic]")
{
    const ProjectFormat format = GENERATE(ProjectFormat::Binary, ProjectFormat::Text);
    const Project project = projectOf({.order = geom::ElementOrder::Quadratic});
    // Version 12 wrote the order alone.
    Json tree = treeOf(fem::io::writeProject(project, "test", format));
    tree.at("drawing").at("meshSettings").erase("family");
    REQUIRE(tree.at("drawing").at("meshSettings") == Json::parse(R"({"order": "Quadratic"})"));
    const std::string file = fileOf(tree, format, 12);
    if (format == ProjectFormat::Binary) {
        const auto decoded = detail::decodeBinary(file);
        REQUIRE(decoded.has_value());
        CHECK(decoded->version == 12U);
    }
    const auto opened = fem::io::readProject(file);
    const Project& read = value(opened);
    CHECK(read.drawing.meshSettings().order == geom::ElementOrder::Quadratic);
    CHECK(read.drawing.meshSettings().family == geom::ElementFamily::Serendipity);
    CHECK(staticOf(read).solids.count(0) == 14);

    // Written again, it is the version 13 file of the same project.
    CHECK(fem::io::writeProject(read, "test", format) ==
          fem::io::writeProject(project, "test", format));
}

TEST_CASE("REQ-029-17: the version after the present one is refused as too new", "[io][quadratic]")
{
    const ProjectFormat format = GENERATE(ProjectFormat::Binary, ProjectFormat::Text);
    const Json tree = treeOf(fem::io::writeProject(lagrangeProject(), "test", format));
    const auto read =
        fem::io::readProject(fileOf(tree, format, fem::io::kProjectFormatVersion + 1));
    REQUIRE_FALSE(read.has_value());
    CHECK(read.error().kind == ProjectError::Kind::NewerFormat);
    CHECK(read.error().version == fem::io::kProjectFormatVersion + 1);
}

TEST_CASE("REQ-029-17: a bad family is refused where it is", "[io][quadratic]")
{
    Json tree = treeOf(fem::io::writeProject(lagrangeProject(), "test", ProjectFormat::Text));
    tree.at("drawing").at("meshSettings").at("family") = "Hierarchical";
    const auto read = fem::io::readProject(detail::writeText(tree));
    REQUIRE_FALSE(read.has_value());
    CHECK(read.error().kind == ProjectError::Kind::WrongType);
    CHECK(read.error().where == "/drawing/meshSettings/family");
}
