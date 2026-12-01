// Feature 014 (T12): the whole project file in both formats (REQ-014-02, 03,
// 04, 07, 19, 20; AC-1, AC-12).

#include "binary_format.hpp"
#include "crc32.hpp"
#include "frame_document.hpp"
#include "text_format.hpp"

#include <fem/io/project.hpp>
#include <fem/setup/analysis.hpp>
#include <fem/setup/editing.hpp>

#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>
#include <nlohmann/json.hpp>

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <utility>
#include <variant>

using fem::io::Project;
using fem::io::ProjectError;
using fem::io::ProjectFormat;
using fem::io::projectFormatOf;
using fem::io::readProject;
using fem::io::writeProject;
namespace core = fem::core;
namespace detail = fem::io::detail;
namespace setup = fem::setup;
namespace ft = fem::setup::test;
using Json = nlohmann::json;

namespace {

// The 2 x 2 frame of 010 meshed, with a current static result and an
// out-of-date buckling one.
Project frameProject()
{
    ft::Frame frame;
    ft::drawFrame(frame);
    ft::Setup prepared;
    ft::prepare(prepared, frame);
    setup::Document& d = prepared.document;
    const setup::MeshContext mesh = ft::meshOf(frame.drawing);

    const setup::CaseOutcome linear = setup::runCase(d, frame.drawing, mesh, prepared.loadCase, {});
    REQUIRE(linear.result.has_value());
    d.apply(setup::changeAnalysis(d, {.type = setup::AnalysisType::Buckling,
                                      .tolerance = 1e-8,
                                      .maxIterations = 50,
                                      .modes = 2}));
    const setup::ItemId combination = ft::added(
        d, setup::addItem(d, setup::Combination{
                                 .id = {}, .name = "ULS", .terms = {{prepared.loadCase, 1.5}}}));
    const setup::CaseOutcome buckling = setup::runCase(d, frame.drawing, mesh, combination, {});
    REQUIRE(buckling.result.has_value());

    Project project;
    project.drawing = std::move(frame.drawing);
    project.document = std::move(d);
    project.meshes.push_back({.mesh = mesh.mesh, .map = mesh.map});
    project.mesh = 0;
    project.meshGeneration = 7;
    project.meshCurrent = true;
    project.results.push_back({.result = *buckling.result, .current = false});
    project.results.push_back({.result = *linear.result, .current = true});
    project.view = Json{{"camera", {{"yaw", 0.5}}}, {"grid", true}};
    return project;
}

// The tree of a file, in either format, as the tests change it.
Json treeOf(const std::string& file)
{
    if (projectFormatOf(file) == ProjectFormat::Binary) {
        auto decoded = detail::decodeBinary(file);
        REQUIRE(decoded.has_value());
        return std::move(decoded->tree);
    }
    auto parsed = detail::readText(file);
    REQUIRE(parsed.has_value());
    return std::move(*parsed);
}

// A changed tree back into a file of the format.
std::string fileOf(const Json& tree, ProjectFormat format)
{
    return format == ProjectFormat::Binary ? detail::encodeBinary(tree, "femapp 0.2.0")
                                           : detail::writeText(tree);
}

ProjectError readError(const std::string& bytes)
{
    const auto read = readProject(bytes);
    REQUIRE_FALSE(read.has_value());
    return read.error();
}

const char* nameOf(ProjectFormat format)
{
    return format == ProjectFormat::Binary ? "binary" : "text";
}

} // namespace

TEST_CASE("a project is written, read and written again to the same file", "[io][project]")
{
    const ProjectFormat format = GENERATE(ProjectFormat::Binary, ProjectFormat::Text);
    INFO(nameOf(format));
    const Project project = frameProject();
    const std::string file = writeProject(project, "0.2.0", format);
    CHECK(projectFormatOf(file) == format);

    const Json root = treeOf(file);
    CHECK(root.at("units") == "KilonewtonMetre");
    CHECK(root.at("meshes").size() == 1); // both results and the current mesh share it
    // The results in the order of their items.
    REQUIRE(root.at("results").size() == 2);
    CHECK(root.at("results").at(0).at("item") < root.at("results").at(1).at("item"));
    if (format == ProjectFormat::Text) {
        CHECK(root.at("format") == "femapp-project");
        CHECK(root.at("formatVersion") == 1);
        CHECK(root.at("writtenBy") == "femapp 0.2.0");
    } else {
        CHECK_FALSE(root.contains("format"));
        CHECK(detail::decodeBinary(file)->writtenBy == "femapp 0.2.0");
    }

    const auto read = readProject(file);
    REQUIRE(read.has_value());
    CHECK(writeProject(*read, "0.2.0", format) == file);

    CHECK(read->drawing.size() == project.drawing.size());
    CHECK(read->document.size() == project.document.size());
    REQUIRE(read->mesh == std::optional<std::size_t>{0});
    CHECK(read->meshGeneration == 7);
    CHECK(read->meshCurrent);
    REQUIRE(read->meshes.size() == 1);
    CHECK(read->meshes[0].map != nullptr);
    REQUIRE(read->results.size() == 2);
    for (const auto& result : read->results) {
        CHECK(result.result.mesh == read->meshes[0].mesh);
        CHECK(result.current == std::holds_alternative<core::StaticResult>(result.result.data));
    }
    CHECK(read->view == project.view);
}

TEST_CASE("binary to text to binary gives the first file", "[io][project]")
{
    const std::string binary = writeProject(frameProject(), "0.2.0");
    const auto fromBinary = readProject(binary);
    REQUIRE(fromBinary.has_value());
    const std::string text = writeProject(*fromBinary, "0.2.0", ProjectFormat::Text);
    const auto fromText = readProject(text);
    REQUIRE(fromText.has_value());
    CHECK(writeProject(*fromText, "0.2.0") == binary);
    CHECK(writeProject(*fromText, "0.2.0", ProjectFormat::Text) == text);
}

TEST_CASE("an empty project goes back empty", "[io][project]")
{
    const ProjectFormat format = GENERATE(ProjectFormat::Binary, ProjectFormat::Text);
    INFO(nameOf(format));
    const Project project;
    const std::string file = writeProject(project, "0.2.0", format);
    const auto read = readProject(file);
    REQUIRE(read.has_value());
    CHECK(read->drawing.empty());
    CHECK(read->document.size() == 0);
    CHECK(read->meshes.empty());
    CHECK_FALSE(read->mesh.has_value());
    CHECK(read->results.empty());
    CHECK(read->view == Json::object());
    CHECK(writeProject(*read, "0.2.0", format) == file);
}

TEST_CASE("the format is found by the content", "[io][project]")
{
    const std::string binary = writeProject(Project{}, "0.2.0");
    const std::string text = writeProject(Project{}, "0.2.0", ProjectFormat::Text);
    CHECK(projectFormatOf(binary) == ProjectFormat::Binary);
    CHECK(projectFormatOf(text) == ProjectFormat::Text);
    CHECK(projectFormatOf("\xEF\xBB\xBF \r\n\t{") == ProjectFormat::Text);
    CHECK(projectFormatOf("  {}") == ProjectFormat::Text);

    // A BOM and white space before a text file are fine.
    CHECK(readProject("\xEF\xBB\xBF\n  " + text).has_value());

    // The last one: the binary signature cut short.
    for (const std::string other : {"", "   ", "[1, 2]", "\xEF\xBB\xBF", "PK\x03\x04",
                                    "\x89PNG\r\n\x1A\n", "\x89\x46\x45MAP"}) {
        INFO(other);
        CHECK_FALSE(projectFormatOf(other).has_value());
        CHECK(readError(other).kind == ProjectError::Kind::UnknownFormat);
    }
}

TEST_CASE("a bad project file says what and where", "[io][project]")
{
    SECTION("not JSON")
    {
        const ProjectError error = readError("{\n  \"format\": \"femapp-project\",\n  oops\n}");
        CHECK(error.kind == ProjectError::Kind::InvalidJson);
        CHECK(error.where == "line 3, column 3");
    }
    SECTION("another kind of JSON file")
    {
        const ProjectError error = readError(R"({"format": "something else"})");
        CHECK(error.kind == ProjectError::Kind::WrongType);
        CHECK(error.where == "/format");
    }
    SECTION("a damaged binary file")
    {
        std::string file = writeProject(frameProject(), "0.2.0");
        file.resize(file.size() - 8);
        const ProjectError error = readError(file);
        CHECK(error.kind == ProjectError::Kind::Corrupted);
        CHECK(error.detail.starts_with("truncated"));
    }
    SECTION("a newer text format")
    {
        Json root = treeOf(writeProject(Project{}, "0.2.0", ProjectFormat::Text));
        root["formatVersion"] = 2;
        const ProjectError error = readError(detail::writeText(root));
        CHECK(error.kind == ProjectError::Kind::NewerFormat);
        CHECK(error.version == 2);
    }
    SECTION("a newer binary format")
    {
        std::string file = writeProject(Project{}, "0.2.0");
        file[8] = 2; // formatVersion, then the header's CRC made right
        const auto headerSize = static_cast<std::size_t>(static_cast<std::uint8_t>(file[12]));
        const std::uint32_t crc =
            detail::crc32({reinterpret_cast<const std::uint8_t*>(file.data()), headerSize - 4});
        for (std::size_t k = 0; k < 4; ++k) {
            file[headerSize - 4 + k] = static_cast<char>(static_cast<std::uint8_t>(crc >> (8 * k)));
        }
        const ProjectError error = readError(file);
        CHECK(error.kind == ProjectError::Kind::NewerFormat);
        CHECK(error.version == 2);
    }
}

TEST_CASE("a bad project content has the same pointer in both formats", "[io][project]")
{
    const ProjectFormat format = GENERATE(ProjectFormat::Binary, ProjectFormat::Text);
    INFO(nameOf(format));
    Json root = treeOf(writeProject(frameProject(), "0.2.0", format));

    SECTION("a result of an item that is not in the document")
    {
        root["results"][0]["item"] = 999;
        const ProjectError error = readError(fileOf(root, format));
        CHECK(error.kind == ProjectError::Kind::Inconsistent);
        CHECK(error.where == "/results/0/item");
    }
    SECTION("two results of one item")
    {
        root["results"][1]["item"] = root["results"][0]["item"];
        const ProjectError error = readError(fileOf(root, format));
        CHECK(error.kind == ProjectError::Kind::Inconsistent);
        CHECK(error.where == "/results/1/item");
    }
    SECTION("a current mesh that is not in the file")
    {
        root["mesh"]["index"] = 3;
        const ProjectError error = readError(fileOf(root, format));
        CHECK(error.kind == ProjectError::Kind::Inconsistent);
        CHECK(error.where == "/mesh/index");
    }
    SECTION("a missing part")
    {
        root.erase("drawing");
        const ProjectError error = readError(fileOf(root, format));
        CHECK(error.kind == ProjectError::Kind::MissingField);
        CHECK(error.where == "/drawing");
    }
    SECTION("a view that is not an object")
    {
        root["view"] = 3;
        const ProjectError error = readError(fileOf(root, format));
        CHECK(error.kind == ProjectError::Kind::WrongType);
        CHECK(error.where == "/view");
    }
}
