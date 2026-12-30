// Feature 038 (REQ-038-10, 11, 14): version 19 of the project: the choice of
// the graphics card and what the solver report says of it; and the file
// written in parts, the same as the one made in memory.

#include "binary_format.hpp"
#include "blob_spill.hpp"
#include "json_codec.hpp"
#include "text_format.hpp"

#include <fem/core/mesh_builder.hpp>
#include <fem/io/project.hpp>
#include <fem/setup/analysis.hpp>
#include <fem/setup/analysis_settings.hpp>
#include <fem/setup/document.hpp>
#include <fem/setup/units.hpp>

#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>
#include <nlohmann/json.hpp>

#include <algorithm>
#include <array>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <memory>
#include <optional>
#include <random>
#include <string>
#include <utility>
#include <vector>

namespace {

namespace core = fem::core;
namespace detail = fem::io::detail;
namespace setup = fem::setup;
using fem::io::Project;
using fem::io::ProjectFormat;
using Json = nlohmann::json;

std::string bytesOf(const std::filesystem::path& path)
{
    std::ifstream in(path, std::ios::binary);
    return {std::istreambuf_iterator<char>(in), {}};
}

// A folder of its own (the tests may run at the same time), taken away at
// the end.
struct Folder
{
    std::filesystem::path path = std::filesystem::temp_directory_path() /
                                 ("femapp_test_v19_" + std::to_string(std::random_device{}()));
    Folder()
    {
        std::filesystem::remove_all(path);
        std::filesystem::create_directories(path);
    }
    ~Folder()
    {
        std::error_code ignored;
        std::filesystem::remove_all(path, ignored);
    }
    Folder(const Folder&) = delete;
    Folder& operator=(const Folder&) = delete;
    Folder(Folder&&) = delete;
    Folder& operator=(Folder&&) = delete;
};

} // namespace

TEST_CASE("REQ-038-10: the choice of the graphics card is kept", "[io][project][v19]")
{
    const auto format = GENERATE(ProjectFormat::Binary, ProjectFormat::Text);
    CHECK(fem::io::kProjectFormatVersion >= 19);
    setup::AnalysisSettings settings;
    settings.gpu = setup::GpuChoice::Off;
    Project project;
    project.document.restore({}, 0, setup::UnitSystem::KilonewtonMetre, std::nullopt, settings);
    const std::string file = fem::io::writeProject(project, "test", format);
    const auto read = fem::io::readProject(file);
    REQUIRE(read);
    CHECK(read->document.analysis().gpu == setup::GpuChoice::Off);
    CHECK(fem::io::writeProject(*read, "test", format) == file);

    // Left out at its default, as in the files before.
    const auto tree = detail::readText(fem::io::writeProject(Project{}, "t", ProjectFormat::Text));
    REQUIRE(tree);
    CHECK_FALSE(tree->at("document").at("analysis").contains("gpu"));
}

TEST_CASE("REQ-038-14: a file in parts is the one made in memory", "[io][project][v19]")
{
    const Folder folder;
    const auto blobOf = [](std::size_t count, double first) {
        std::vector<double> values(count);
        for (std::size_t i = 0; i < count; ++i) {
            values[i] = first + (0.1 * static_cast<double>(i));
        }
        return detail::writeBlob<double>(values);
    };
    const auto build = [&] {
        Json tree = Json::object();
        tree["small"] = blobOf(3, 1.0);
        tree["large"] = blobOf(400000, 2.0); // 3 pieces and a bit
        tree["again"] = blobOf(400000, 2.0);
        tree["other"] = blobOf(200001, 5.0);
        tree["bytes"] = detail::writeBlob<std::uint8_t>(std::vector<std::uint8_t>(1500001, 7));
        tree["text"] = "end";
        return tree;
    };
    const Json whole = build();
    const std::string expected = detail::encodeBinary(whole, "test");
    const auto path = folder.path / "spill";
    {
        detail::BlobSpill spill(path);
        const Json tree = build();
        CHECK(detail::BlobSpill::isPlace(tree.at("large").get_binary()));
        CHECK_FALSE(detail::BlobSpill::isPlace(tree.at("small").get_binary()));
        // Equal blobs are equal nodes, stored once.
        CHECK(tree.at("large") == tree.at("again"));
        CHECK(tree.at("large") != tree.at("other"));
        CHECK(spill.whole(tree.at("large")) == whole.at("large"));
        std::string parts;
        std::size_t longest = 0;
        const std::string header = detail::encodeBinary(tree, "test", [&](std::string_view p) {
            parts.append(p);
            longest = std::max(longest, p.size());
        });
        parts.replace(0, header.size(), header);
        CHECK(parts == expected);
        CHECK(longest <= detail::BlobSpill::kPiece);
        CHECK_FALSE(spill.failed());
    }
    CHECK_FALSE(std::filesystem::exists(path));
    CHECK(detail::BlobSpill::current() == nullptr);
    CHECK(detail::decodeBinary(expected)->tree == whole);
}

TEST_CASE("REQ-038-11, 14: a large result saved in parts opens the same", "[io][project][v19]")
{
    const Folder folder;
    // 60 000 bars in a line, and a result with every vector of theirs.
    constexpr int kNodes = 60001;
    core::MeshBuilder builder;
    for (int i = 0; i < kNodes; ++i) {
        REQUIRE(builder.addNode(i + 1, Eigen::Vector3d(0.1 * i, 0.0, 0.0)));
    }
    for (int i = 1; i < kNodes; ++i) {
        const std::array<core::ExternalId, 2> ends = {i, i + 1};
        REQUIRE(builder.addElement(core::ElementType::Line2, i, ends));
    }
    auto built = builder.build();
    REQUIRE(built);
    const auto mesh = std::make_shared<const core::Mesh>(std::move(*built));

    core::StaticResult result;
    const auto elements = static_cast<std::size_t>(mesh->elementCount());
    result.reactions.assign(kNodes, Eigen::Vector3d::Zero());
    result.rotations.assign(kNodes, Eigen::Vector3d(1.0, 2.0, 3.0));
    result.reactionMoments.assign(kNodes, Eigen::Vector3d::Zero());
    for (int i = 0; i < kNodes; ++i) {
        result.displacements.emplace_back(i / 3.0, -i / 7.0, 1e-9 * i);
    }
    result.warping.assign(kNodes, 0.5);
    result.reactionBimoments.assign(kNodes, 0.0);
    result.axialForce.assign(elements, 10.0);
    result.strain.assign(elements, 1e-5);
    result.stress.assign(elements, 2e6);

    Project project;
    project.meshes.push_back({.mesh = mesh, .map = nullptr});
    project.mesh = 0;
    auto analysis = std::make_shared<setup::AnalysisResult>();
    analysis->mesh = mesh;
    analysis->data = result;
    project.results.push_back({.result = analysis, .current = true});

    const auto path = folder.path / "large.femapp";
    REQUIRE(fem::io::saveProject(project, path, "test", ProjectFormat::Binary));
    CHECK(bytesOf(path) == fem::io::writeProject(project, "test"));
    // Nothing is left beside it.
    CHECK(std::distance(std::filesystem::directory_iterator(folder.path), {}) == 1);

    // Without a place for the parts, the old file stays.
    std::filesystem::create_directories(folder.path / "large.femapp.blobs.tmp" / "in");
    const std::string before = bytesOf(path);
    CHECK_FALSE(fem::io::saveProject(project, path, "other", ProjectFormat::Binary));
    CHECK(bytesOf(path) == before);
}
