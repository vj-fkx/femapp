// Feature 014 (T12, T13): the whole project file in both formats, and the
// files on disk (REQ-014-02, 03, 04, 07, 08, 09, 19, 20; AC-1, AC-3, AC-4,
// AC-12). Feature 016 (T06): the version 2, with the curves and the layers,
// and the migration of the version 1 (REQ-016-35, 36; AC-8).

#include "binary_format.hpp"
#include "checked.hpp"
#include "crc32.hpp"
#include "frame_document.hpp"
#include "text_format.hpp"

#include <fem/geom/drawing.hpp>
#include <fem/io/project.hpp>
#include <fem/setup/analysis.hpp>
#include <fem/setup/editing.hpp>

#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>
#include <nlohmann/json.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iterator>
#include <memory>
#include <numbers>
#include <optional>
#include <sstream>
#include <string>
#include <type_traits>
#include <utility>
#include <variant>
#include <vector>

using fem::io::loadProject;
using fem::io::Project;
using fem::io::ProjectError;
using fem::io::ProjectFormat;
using fem::io::projectFormatOf;
using fem::io::readProject;
using fem::io::saveProject;
using fem::io::writeProject;
namespace core = fem::core;
namespace detail = fem::io::detail;
namespace geom = fem::geom;
namespace setup = fem::setup;
namespace ft = fem::setup::test;
using Json = nlohmann::json;

using fem::io::test::checked;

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
    project.results.push_back(
        {.result = std::make_shared<fem::setup::AnalysisResult>(checked(buckling.result)),
         .current = false});
    project.results.push_back(
        {.result = std::make_shared<fem::setup::AnalysisResult>(checked(linear.result)),
         .current = true});
    project.view = Json{{"camera", {{"yaw", 0.5}}}, {"grid", true}};
    return project;
}

// Feature 016: the frame with every new shape and three layers: "Curves"
// (red, current), "Splines" (locked) and "Hidden" (hidden), and an entity
// with its own color.
Project v2Project()
{
    Project project = frameProject();
    geom::Drawing& drawing = project.drawing;
    const auto layer = [&drawing](const char* name, geom::Color color) {
        const auto edit = geom::addLayer(drawing, name, color);
        REQUIRE(edit.has_value());
        drawing.apply(*edit);
        return edit->layersAdded.front().id;
    };
    const geom::LayerId curves = layer("Curves", {.r = 255, .g = 0, .b = 0});
    const geom::LayerId splines = layer("Splines", {.r = 0, .g = 128, .b = 255});
    const geom::LayerId hidden = layer("Hidden", {.r = 10, .g = 20, .b = 30});
    const geom::Vec3 tilted = geom::Vec3(0.0, -1.0, 1.0).normalized();
    const std::vector<geom::Entity> entities{
        {.id = drawing.nextId(),
         .shape = geom::CircleEntity{.center = {1.0, 2.0, 0.0}, .radius = 0.5},
         .layer = curves},
        {.id = drawing.nextId(),
         .shape = geom::ArcEntity{.center = {0.0, 0.0, 3.0},
                                  .radius = 2.0,
                                  .normal = tilted,
                                  .startAngle = 0.25,
                                  .endAngle = 2.5},
         .layer = curves,
         .color = geom::Color{.r = 0, .g = 255, .b = 0}},
        {.id = drawing.nextId(),
         .shape = geom::EllipseEntity{.center = {4.0, 0.0, 0.0},
                                      .majorAxis = {2.0, 1.0, 0.0},
                                      .ratio = 0.4,
                                      .normal = geom::Vec3::UnitZ(),
                                      .startParameter = 0.5,
                                      .endParameter = 4.0},
         .layer = curves},
        {.id = drawing.nextId(),
         .shape = geom::SplineEntity{.degree = 3,
                                     .controlPoints = {{0, 0, 0}, {1, 2, 0}, {3, 2, 0}, {4, 0, 0}},
                                     .knots = {0, 0, 0, 0, 1, 1, 1, 1},
                                     .weights = {},
                                     .fitPoints = {{0, 0, 0}, {2, 1.5, 0}, {4, 0, 0}},
                                     .closed = false},
         .layer = splines},
        {.id = drawing.nextId(),
         .shape = geom::SplineEntity{.degree = 2,
                                     .controlPoints = {{0, 5, 0}, {1, 6, 0}, {2, 5, 0}},
                                     .knots = {0, 0, 0, 1, 1, 1},
                                     .weights = {1.0, std::numbers::sqrt2 / 2.0, 1.0},
                                     .fitPoints = {},
                                     .closed = false},
         .layer = splines},
        {.id = drawing.nextId(),
         .shape = geom::PolylineEntity{.vertices = {{0, -2, 0}, {2, -2, 0}, {2, -4, 0}},
                                       .closed = true,
                                       .bulges = {0.0, 0.5, -0.25},
                                       .normal = geom::Vec3::UnitZ()},
         .layer = hidden}};
    drawing.apply(geom::DrawingEdit{.removed = {}, .added = entities});
    drawing.apply(*geom::setCurrentLayer(drawing, curves));
    geom::Layer locked = *drawing.findLayer(splines);
    locked.locked = true;
    drawing.apply(*geom::changeLayer(drawing, locked));
    geom::Layer off = *drawing.findLayer(hidden);
    off.visible = false;
    drawing.apply(*geom::changeLayer(drawing, off));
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

// The binary file with another version in its header, the header's CRC
// made right.
std::string withBinaryVersion(std::string file, std::uint8_t version)
{
    file[8] = static_cast<char>(version);
    const auto headerSize = static_cast<std::size_t>(static_cast<std::uint8_t>(file[12]));
    const std::uint32_t crc =
        detail::crc32({reinterpret_cast<const std::uint8_t*>(file.data()), headerSize - 4});
    for (std::size_t k = 0; k < 4; ++k) {
        file[headerSize - 4 + k] = static_cast<char>(static_cast<std::uint8_t>(crc >> (8 * k)));
    }
    return file;
}

// T13: the files kept in the repository, written once by the hidden test
// "[generate-project-data]" with this program version.
const std::filesystem::path kDataDir = std::filesystem::path(FEMAPP_TEST_DATA_DIR) / "project";
constexpr const char* kDataVersion = "0.1.0";

std::string fileBytes(const std::filesystem::path& path)
{
    std::ifstream in(path, std::ios::binary);
    REQUIRE(in);
    return {std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>()};
}

void writeBytes(const std::filesystem::path& path, const std::string& bytes)
{
    std::ofstream out(path, std::ios::binary | std::ios::trunc);
    out.write(bytes.data(), static_cast<std::streamsize>(bytes.size()));
    REQUIRE(out);
}

// A folder of its own under the temporary one, removed at the end.
class ScratchFolder
{
public:
    ScratchFolder()
        : m_path(std::filesystem::temp_directory_path() /
                 ("femapp_project_" +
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
        std::filesystem::permissions(m_path, std::filesystem::perms::owner_all,
                                     std::filesystem::perm_options::add, ignored);
        std::filesystem::remove_all(m_path, ignored);
    }
    [[nodiscard]] const std::filesystem::path& path() const { return m_path; }

private:
    std::filesystem::path m_path;
};

// The first place two trees differ, or "": the doubles of the mesh and the
// drawing may differ in the last bits between compilers, so they are
// compared to 1e-9 of their size; those of the results come out of the
// solvers, whose rounding grows with the conditioning of the model and whose
// buckling modes converge only to a residual of 1e-9, so they are compared
// to 1e-6. All else must be equal.
bool closeDoubles(double a, double b, double tolerance)
{
    if (std::isnan(a) || std::isnan(b)) {
        return std::isnan(a) && std::isnan(b);
    }
    return a == b || std::abs(a - b) <= tolerance * std::max({1.0, std::abs(a), std::abs(b)});
}

std::string numberText(double value)
{
    std::ostringstream text;
    text << std::setprecision(17) << value;
    return text.str();
}

double toleranceAt(const std::string& where)
{
    return where.starts_with("/results/") ? 1e-6 : 1e-9;
}

std::string firstDifference(const Json& a, const Json& b, const std::string& where)
{
    if (a.is_number_float() && b.is_number()) {
        return closeDoubles(a.get<double>(), b.get<double>(), toleranceAt(where))
                   ? ""
                   : where + " (" + numberText(a.get<double>()) + " vs " +
                         numberText(b.get<double>()) + ")";
    }
    if (a.type() != b.type()) {
        return where;
    }
    if (a.is_object()) {
        if (a.size() != b.size()) {
            return where;
        }
        for (const auto& [key, value] : a.items()) {
            std::string inner = where;
            inner += '/';
            inner += key;
            if (!b.contains(key)) {
                return inner;
            }
            if (auto found = firstDifference(value, b.at(key), inner); !found.empty()) {
                return found;
            }
        }
        return "";
    }
    if (a.is_array()) {
        if (a.size() != b.size()) {
            return where;
        }
        for (std::size_t k = 0; k < a.size(); ++k) {
            if (auto found = firstDifference(a[k], b[k], where + "/" + std::to_string(k));
                !found.empty()) {
                return found;
            }
        }
        return "";
    }
    if (a.is_binary() && a.get_binary().has_subtype() && a.get_binary().subtype() == 1 &&
        b.get_binary().has_subtype() && b.get_binary().subtype() == 1) {
        const auto& x = a.get_binary();
        const auto& y = b.get_binary();
        if (x.size() != y.size()) {
            return where;
        }
        for (std::size_t k = 0; k + 8 <= x.size(); k += 8) {
            double u = 0;
            double v = 0;
            std::memcpy(&u, x.data() + k, 8);
            std::memcpy(&v, y.data() + k, 8);
            if (!closeDoubles(u, v, toleranceAt(where))) {
                return where + " [" + std::to_string(k / 8) + "] (" + numberText(u) + " vs " +
                       numberText(v) + ")";
            }
        }
        return "";
    }
    return a == b ? "" : where;
}

// The tree with one blob changed.
Json::binary_t& blobAt(Json& tree, const char* pointer)
{
    return tree.at(Json::json_pointer(pointer)).get_binary();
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
        CHECK(root.at("formatVersion") == fem::io::kProjectFormatVersion);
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
        CHECK(result.result->mesh == read->meshes[0].mesh);
        CHECK(result.current == std::holds_alternative<core::StaticResult>(result.result->data));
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
        root["formatVersion"] = fem::io::kProjectFormatVersion + 1;
        const ProjectError error = readError(detail::writeText(root));
        CHECK(error.kind == ProjectError::Kind::NewerFormat);
        CHECK(error.version == fem::io::kProjectFormatVersion + 1);
    }
    SECTION("a newer binary format")
    {
        const ProjectError error = readError(
            withBinaryVersion(writeProject(Project{}, "0.2.0"),
                              static_cast<std::uint8_t>(fem::io::kProjectFormatVersion + 1)));
        CHECK(error.kind == ProjectError::Kind::NewerFormat);
        CHECK(error.version == fem::io::kProjectFormatVersion + 1);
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

// Feature 016 (T06): wrote the examples of the version 2 in
// tests/data/project, run once by hand with
// `test_io "[generate-project-data]"`; the files are kept in the repository
// and must keep opening as they are (REQ-014-09). Like the frame_v1 files,
// they cannot be written again since version 3 (feature 018): this writes
// the same project in the current version, to a scratch name.
TEST_CASE("generate the project test files", "[.][generate-project-data]")
{
    std::filesystem::create_directories(kDataDir);
    const Project project = v2Project();
    writeBytes(kDataDir / "frame_current.femapp", writeProject(project, kDataVersion));
    writeBytes(kDataDir / "frame_current.femapp.json",
               writeProject(project, kDataVersion, ProjectFormat::Text));
}

// T13: writes the damaged files of tests/data/project, from the frame of
// the current version (they were written with the version 1; written again
// they change, and so do the bytes and lines in the test below). Run by
// hand, with `test_io "[generate-project-defects]"`.
TEST_CASE("generate the damaged project test files", "[.][generate-project-defects]")
{
    std::filesystem::create_directories(kDataDir);
    const Project project = frameProject();
    const std::string binary = writeProject(project, kDataVersion);
    const std::string text = writeProject(project, kDataVersion, ProjectFormat::Text);

    // The defects of one format.
    writeBytes(kDataDir / "bad_truncated.femapp", binary.substr(0, binary.size() / 2));
    std::string crc = binary;
    crc[crc.size() - 16] = static_cast<char>(crc[crc.size() - 16] ^ 0x01);
    writeBytes(kDataDir / "bad_crc.femapp", crc);
    std::string syntax = text;
    const std::size_t at = syntax.find("\"generation\"");
    REQUIRE(at != std::string::npos);
    syntax.insert(at, "oops ");
    writeBytes(kDataDir / "bad_syntax.femapp.json", syntax);

    // The defects of the content, in both formats.
    for (const ProjectFormat format : {ProjectFormat::Binary, ProjectFormat::Text}) {
        const std::string extension = format == ProjectFormat::Binary ? ".femapp" : ".femapp.json";
        // From the binary tree, whose blobs are binary nodes (the text gives
        // them back as arrays), with the keys of the text's header.
        Json root = treeOf(binary);
        if (format == ProjectFormat::Text) {
            const Json header = treeOf(text);
            for (const char* key : {"format", "formatVersion", "writtenBy"}) {
                root[key] = header.at(key);
            }
        }
        const auto write = [&](const char* name, const Json& tree) {
            const std::string bytes =
                format == ProjectFormat::Binary
                    ? detail::encodeBinary(tree, std::string("femapp ") + kDataVersion)
                    : detail::writeText(tree);
            writeBytes(kDataDir / (std::string(name) + extension), bytes);
        };

        Json missing = root;
        missing.at("meshes").at(0).at("nodes").erase("xyz");
        write("bad_missing_field", missing);

        Json wrongType = root;
        wrongType["mesh"]["generation"] = "seven";
        write("bad_wrong_type", wrongType);

        Json blob = root;
        Json::binary_t& xyz = blobAt(blob, "/meshes/0/nodes/xyz");
        xyz.resize(xyz.size() - 8); // a node without its z
        write("bad_blob", blob);

        Json index = root;
        Json::binary_t& nodes = blobAt(index, "/meshes/0/blocks/0/nodes");
        nodes[0] = 0xFF; // the first node of the first element: 0x7FFFFFFF
        nodes[1] = 0xFF;
        nodes[2] = 0xFF;
        nodes[3] = 0x7F;
        write("bad_mesh_index", index);

        if (format == ProjectFormat::Text) {
            Json newer = root;
            newer["formatVersion"] = 99;
            write("bad_version_99", newer);
        } else {
            writeBytes(kDataDir / "bad_version_99.femapp", withBinaryVersion(binary, 99));
        }
    }
}

TEST_CASE("the version 1 examples open migrated, as the project built here", "[io][project]")
{
    const std::string name = GENERATE("frame_v1.femapp", "frame_v1.femapp.json");
    INFO(name);
    const bool binary = !name.ends_with(".json");

    const auto loaded = loadProject(kDataDir / name);
    REQUIRE(loaded.has_value());
    CHECK(loaded->format == (binary ? ProjectFormat::Binary : ProjectFormat::Text));
    // REQ-016-36: only the layer "0", current, with every entity on it.
    const geom::Drawing& drawing = loaded->project.drawing;
    REQUIRE(drawing.layers().size() == 1);
    CHECK(drawing.layers().front() == geom::Layer{});
    CHECK(drawing.currentLayer() == geom::LayerId{});
    CHECK_FALSE(drawing.empty());
    for (const geom::Entity& entity : drawing.entities()) {
        CHECK(entity.layer == geom::LayerId{});
        CHECK_FALSE(entity.color.has_value());
    }

    // Written back, it is a file of the current version holding the project
    // built here:
    // every count, id and flag equal, and the doubles equal but for the last
    // bits of another compiler.
    const std::string written = writeProject(loaded->project, kDataVersion, loaded->format);
    const Json built = treeOf(writeProject(frameProject(), kDataVersion, loaded->format));
    CHECK(firstDifference(treeOf(written), built, "") == "");
    if (!binary) {
        CHECK(treeOf(written).at("formatVersion") == fem::io::kProjectFormatVersion);
    }
}

TEST_CASE("the version 2 examples open as the project built here", "[io][project]")
{
    const std::string name = GENERATE("frame_v2.femapp", "frame_v2.femapp.json");
    INFO(name);
    const bool binary = !name.ends_with(".json");
    const auto loaded = loadProject(kDataDir / name);
    REQUIRE(loaded.has_value());
    CHECK(loaded->format == (binary ? ProjectFormat::Binary : ProjectFormat::Text));
    // REQ-016-35, REQ-018-30: written back, a file of the current version
    // holding the project built here (version 3 adds only the styles).
    const std::string written = writeProject(loaded->project, kDataVersion, loaded->format);
    const Json built = treeOf(writeProject(v2Project(), kDataVersion, loaded->format));
    CHECK(firstDifference(treeOf(written), built, "") == "");

    const geom::Drawing& drawing = loaded->project.drawing;
    REQUIRE(drawing.layers().size() == 4);
    CHECK(drawing.findLayer("curves")->id == drawing.currentLayer());
    CHECK(drawing.findLayer("Splines")->locked);
    CHECK_FALSE(drawing.findLayer("Hidden")->visible);
    const auto count = [&drawing](const auto& shape) {
        using Shape = std::decay_t<decltype(shape)>;
        return std::ranges::count_if(drawing.entities(), [](const geom::Entity& entity) {
            return std::holds_alternative<Shape>(entity.shape);
        });
    };
    CHECK(count(geom::CircleEntity{}) == 1);
    CHECK(count(geom::ArcEntity{}) == 1);
    CHECK(count(geom::EllipseEntity{}) == 1);
    CHECK(count(geom::SplineEntity{}) == 2);
    CHECK(std::ranges::count_if(drawing.entities(), [](const geom::Entity& entity) {
              return entity.color.has_value();
          }) == 1);
}

TEST_CASE("the new shapes and the layers come back equal", "[io][project]")
{
    const ProjectFormat format = GENERATE(ProjectFormat::Binary, ProjectFormat::Text);
    INFO(nameOf(format));
    const Project project = v2Project();
    const auto read = readProject(writeProject(project, "0.2.0", format));
    REQUIRE(read.has_value());
    const geom::Drawing& before = project.drawing;
    const geom::Drawing& after = read->drawing;
    CHECK(std::ranges::equal(after.layers(), before.layers()));
    CHECK(after.currentLayer() == before.currentLayer());
    REQUIRE(after.size() == before.size());
    for (const geom::Entity& entity : before.entities()) {
        const geom::Entity* other = after.find(entity.id);
        REQUIRE(other != nullptr);
        CHECK(other->layer == entity.layer);
        CHECK(other->color == entity.color);
        CHECK(other->shape.index() == entity.shape.index());
    }
    // The same shapes: written again, the same file.
    CHECK(writeProject(*read, "0.2.0", format) == writeProject(project, "0.2.0", format));
    // A polyline without arcs is written as in version 1.
    const Json root = treeOf(writeProject(project, "0.2.0", format));
    for (const Json& entity : root.at("drawing").at("entities")) {
        if (entity.contains("polyline")) {
            const Json& polyline = entity.at("polyline");
            CHECK(polyline.contains("bulges") == polyline.contains("normal"));
        }
    }
}

TEST_CASE("a bad drawing of version 2 has the same pointer in both formats", "[io][project]")
{
    const ProjectFormat format = GENERATE(ProjectFormat::Binary, ProjectFormat::Text);
    INFO(nameOf(format));
    Json root = treeOf(writeProject(v2Project(), "0.2.0", format));
    Json& drawing = root["drawing"];
    Json& entities = drawing["entities"];
    // The index of the first entity of a kind.
    const auto first = [&entities](const char* kind) {
        std::size_t k = 0;
        while (k < entities.size() && !entities[k].contains(kind)) {
            ++k;
        }
        REQUIRE(k < entities.size());
        return k;
    };
    const auto check = [&](const std::string& where) {
        const ProjectError error = readError(fileOf(root, format));
        INFO(error.detail);
        CHECK(error.kind == ProjectError::Kind::Inconsistent);
        CHECK(error.where == where);
    };

    SECTION("an entity on a layer that does not exist")
    {
        entities[3]["layer"] = 40;
        check("/drawing/entities/3/layer");
    }
    SECTION("two layers with one id")
    {
        drawing["layers"][2]["id"] = drawing["layers"][1]["id"];
        check("/drawing/layers/2/id");
    }
    SECTION("two layers with one name, capitals aside")
    {
        drawing["layers"][2]["name"] = "CURVES";
        check("/drawing/layers/2/name");
    }
    SECTION("no layer 0")
    {
        drawing["layers"].erase(0);
        check("/drawing/layers");
    }
    SECTION("a current layer that does not exist")
    {
        drawing["currentLayer"] = 77;
        check("/drawing/currentLayer");
    }
    SECTION("a hidden current layer")
    {
        drawing["currentLayer"] = 3;
        check("/drawing/currentLayer");
    }
    SECTION("a spline with a knot too many")
    {
        const std::size_t k = first("spline");
        entities[k]["spline"]["knots"].push_back(1.0);
        check("/drawing/entities/" + std::to_string(k) + "/spline/knots");
    }
    SECTION("a spline with knots out of order")
    {
        const std::size_t k = first("spline");
        entities[k]["spline"]["knots"][4] = -1.0;
        check("/drawing/entities/" + std::to_string(k) + "/spline/knots");
    }
    SECTION("a spline with a weight too few")
    {
        const std::size_t k = first("spline") + 1;
        entities[k]["spline"]["weights"].erase(0);
        check("/drawing/entities/" + std::to_string(k) + "/spline/weights");
    }
    SECTION("a spline of degree 6")
    {
        const std::size_t k = first("spline");
        entities[k]["spline"]["degree"] = 6;
        check("/drawing/entities/" + std::to_string(k) + "/spline/degree");
    }
    SECTION("a polyline with a bulge too few")
    {
        std::size_t k = 0;
        while (!(entities[k].contains("polyline") && entities[k]["polyline"].contains("bulges"))) {
            ++k;
        }
        entities[k]["polyline"]["bulges"].erase(0);
        check("/drawing/entities/" + std::to_string(k) + "/polyline/bulges");
    }
    SECTION("a circle without radius")
    {
        const std::size_t k = first("circle");
        entities[k]["circle"]["radius"] = 0.0;
        check("/drawing/entities/" + std::to_string(k) + "/circle/radius");
    }
    SECTION("an ellipse with a ratio above 1")
    {
        const std::size_t k = first("ellipse");
        entities[k]["ellipse"]["ratio"] = 1.5;
        check("/drawing/entities/" + std::to_string(k) + "/ellipse/ratio");
    }
    SECTION("an arc with a zero normal")
    {
        const std::size_t k = first("arc");
        entities[k]["arc"]["normal"] = Json::array({0.0, 0.0, 0.0});
        check("/drawing/entities/" + std::to_string(k) + "/arc/normal");
    }
}

TEST_CASE("each damaged file says what and where", "[io][project]")
{
    struct Damaged
    {
        const char* name;
        ProjectError::Kind kind;
        const char* where;
        int version;
    };
    using Kind = ProjectError::Kind;
    const Damaged damaged = GENERATE(
        Damaged{"bad_truncated.femapp", Kind::Corrupted, "", 0},
        Damaged{"bad_crc.femapp", Kind::Corrupted, "byte 8928", 0},
        Damaged{"bad_syntax.femapp.json", Kind::InvalidJson, "line 332, column 5", 0},
        Damaged{"bad_missing_field.femapp", Kind::MissingField, "/meshes/0/nodes/xyz", 0},
        Damaged{"bad_missing_field.femapp.json", Kind::MissingField, "/meshes/0/nodes/xyz", 0},
        Damaged{"bad_wrong_type.femapp", Kind::WrongType, "/mesh/generation", 0},
        Damaged{"bad_wrong_type.femapp.json", Kind::WrongType, "/mesh/generation", 0},
        Damaged{"bad_blob.femapp", Kind::InvalidBlob, "/meshes/0/nodes/xyz", 0},
        Damaged{"bad_blob.femapp.json", Kind::InvalidBlob, "/meshes/0/nodes/xyz", 0},
        Damaged{"bad_mesh_index.femapp", Kind::Inconsistent, "/meshes/0/blocks/0/nodes", 0},
        Damaged{"bad_mesh_index.femapp.json", Kind::Inconsistent, "/meshes/0/blocks/0/nodes", 0},
        Damaged{"bad_version_99.femapp", Kind::NewerFormat, "", 99},
        Damaged{"bad_version_99.femapp.json", Kind::NewerFormat, "/formatVersion", 99});
    INFO(damaged.name);
    const auto loaded = loadProject(kDataDir / damaged.name);
    REQUIRE_FALSE(loaded.has_value());
    INFO(loaded.error().detail);
    CHECK(loaded.error().kind == damaged.kind);
    CHECK(loaded.error().where == damaged.where);
    CHECK(loaded.error().version == damaged.version);
}

TEST_CASE("a saved project loads back in its format", "[io][project]")
{
    const ProjectFormat format = GENERATE(ProjectFormat::Binary, ProjectFormat::Text);
    INFO(nameOf(format));
    const ScratchFolder folder;
    const std::filesystem::path path = folder.path() / "frame.femapp";
    const Project project = frameProject();

    REQUIRE(saveProject(Project{}, path, "0.2.0", format).has_value());
    REQUIRE(saveProject(project, path, "0.2.0", format).has_value()); // over the old one
    CHECK_FALSE(std::filesystem::exists(folder.path() / "frame.femapp.tmp"));
    CHECK(fileBytes(path) == writeProject(project, "0.2.0", format));

    const auto loaded = loadProject(path);
    REQUIRE(loaded.has_value());
    CHECK(loaded->format == format); // by the content, whatever the extension
    CHECK(writeProject(loaded->project, "0.2.0", format) == fileBytes(path));
}

TEST_CASE("a file that cannot be read says so", "[io][project]")
{
    const ScratchFolder folder;
    const auto loaded = loadProject(folder.path() / "missing.femapp");
    REQUIRE_FALSE(loaded.has_value());
    CHECK(loaded.error().kind == ProjectError::Kind::CannotOpen);
    CHECK_FALSE(loaded.error().detail.empty());
}

TEST_CASE("a failed save leaves the old file as it was", "[io][project]")
{
    const ScratchFolder folder;
    const std::filesystem::path path = folder.path() / "frame.femapp";
    REQUIRE(saveProject(Project{}, path, "0.2.0", ProjectFormat::Binary).has_value());
    const std::string before = fileBytes(path);
    const Project project = frameProject();

    SECTION("the .tmp cannot be made")
    {
        // A folder with the .tmp's name, with a file in it.
        const std::filesystem::path temporary = folder.path() / "frame.femapp.tmp";
        std::filesystem::create_directory(temporary);
        writeBytes(temporary / "keep", "x");
        const auto saved = saveProject(project, path, "0.2.0", ProjectFormat::Text);
        REQUIRE_FALSE(saved.has_value());
        CHECK(saved.error().kind == ProjectError::Kind::CannotWrite);
        CHECK(std::filesystem::exists(temporary / "keep")); // not ours to remove
    }
    SECTION("the old file cannot be replaced")
    {
#ifdef _WIN32
        // Open in another program, without sharing the right to delete it.
        const std::ifstream open(path, std::ios::binary);
        REQUIRE(open);
#else
        // A folder that cannot be written.
        std::filesystem::permissions(folder.path(),
                                     std::filesystem::perms::owner_write |
                                         std::filesystem::perms::group_write |
                                         std::filesystem::perms::others_write,
                                     std::filesystem::perm_options::remove);
        if (std::ofstream(folder.path() / "probe")) {
            SKIP("the folder can still be written (running as root)");
        }
#endif
        const auto saved = saveProject(project, path, "0.2.0", ProjectFormat::Binary);
        REQUIRE_FALSE(saved.has_value());
        CHECK(saved.error().kind == ProjectError::Kind::CannotWrite);
        CHECK_FALSE(std::filesystem::exists(folder.path() / "frame.femapp.tmp"));
    }
    CHECK(fileBytes(path) == before);
}
