// Feature 035 (T05, REQ-035-14): version 16 of the project: the assignments,
// the targets, the loads and the results of the shells, and the edges of the
// surfaces in the mesh map.

#include "binary_format.hpp"
#include "crc32.hpp"
#include "json_codec.hpp"
#include "text_format.hpp"

#include <fem/core/element_type.hpp>
#include <fem/core/mesh_builder.hpp>
#include <fem/core/modal_analysis.hpp>
#include <fem/core/model.hpp>
#include <fem/core/shell.hpp>
#include <fem/core/static_analysis.hpp>
#include <fem/core/transient_analysis.hpp>
#include <fem/io/project.hpp>
#include <fem/mesher/line_mesher.hpp>
#include <fem/setup/analysis.hpp>
#include <fem/setup/build.hpp>
#include <fem/setup/document.hpp>
#include <fem/setup/units.hpp>

#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>
#include <nlohmann/json.hpp>
#include <tl/expected.hpp>

#include <Eigen/Core>
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <memory>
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
using Eigen::Vector3d;
using fem::io::Project;
using fem::io::ProjectError;
using fem::io::ProjectFormat;
using Json = nlohmann::json;
using ErrorKind = ProjectError::Kind;

std::string textOf(const core::Error& error)
{
    return error.message;
}

std::string textOf(const ProjectError& error)
{
    return error.where + ": " + error.detail;
}

template <typename T, typename E>
const T& value(const tl::expected<T, E>& expected)
{
    INFO((expected ? std::string() : textOf(expected.error())));
    REQUIRE(expected.has_value());
    if (!expected.has_value()) {
        throw std::logic_error("no value");
    }
    return *expected;
}

// --- The project ------------------------------------------------------------------

constexpr setup::ItemId kCase{1};
constexpr setup::ItemId kShell{2};
constexpr setup::ItemId kPlainShell{3};
constexpr setup::ItemId kEdgeLoad{4};
constexpr setup::ItemId kGradient{5};

setup::ShellAssignmentItem shellItem()
{
    setup::ShellAssignmentItem item;
    item.id = kShell;
    item.targets.entities = {geom::EntityId{4}};
    item.targets.groups = {{.name = "slab", .dimension = 2}};
    item.data.material = "Concrete";
    item.data.thickness = 0.1 / 3.0;
    item.data.reference = Vector3d(0.0, 1.0 / 3.0, -2.0);
    item.data.flip = true;
    return item;
}

setup::ShellEdgeLoad edgeLoad()
{
    return {.axes = core::ShellEdgeAxes::Local,
            .force = Vector3d(1.0 / 3.0, -2.0, 5.0),
            .moment = -0.7};
}

std::vector<setup::SurfaceEdgeTarget> edgeTargets()
{
    return {{.surface = geom::EntityId{4}, .edge = 0},
            {.surface = geom::EntityId{7}, .edge = 12},
            {.surface = geom::EntityId{7}, .edge = setup::kLostEdge}};
}

Project shellProject()
{
    std::vector<setup::Item> items;
    items.emplace_back(setup::LoadCase{.id = kCase, .name = "Q"});
    items.emplace_back(shellItem());
    setup::ShellAssignmentItem plain;
    plain.id = kPlainShell;
    plain.data.material = "Steel";
    plain.data.thickness = 0.01;
    items.emplace_back(plain);
    setup::LoadItem edge;
    edge.id = kEdgeLoad;
    edge.loadCase = kCase;
    edge.targets.surfaceEdges = edgeTargets();
    edge.action = edgeLoad();
    items.emplace_back(edge);
    setup::LoadItem gradient;
    gradient.id = kGradient;
    gradient.loadCase = kCase;
    gradient.targets.entities = {geom::EntityId{4}};
    gradient.action = core::ShellGradient{.elements = {}, .alongNormal = -12.5};
    items.emplace_back(gradient);
    Project project;
    project.document.restore(std::move(items), 5, setup::UnitSystem::KilonewtonMetre, kCase, {});
    return project;
}

Json treeOf(const Project& project)
{
    auto parsed = detail::readText(fem::io::writeProject(project, "test", ProjectFormat::Text));
    REQUIRE(parsed.has_value());
    return std::move(*parsed);
}

// The tree with `bad` at `path` is refused at `path` or in the array it is in.
ErrorKind refusedWith(const Json& good, const std::string& path, const Json& bad)
{
    INFO(path << " = " << bad.dump());
    Json tree = good;
    tree[Json::json_pointer(path)] = bad;
    const auto read = fem::io::readProject(detail::writeText(tree));
    REQUIRE_FALSE(read.has_value());
    const std::string& where = read.error().where;
    INFO("refused at " << where);
    CHECK((where.starts_with(path) || where == path.substr(0, path.rfind('/'))));
    return read.error().kind;
}

ErrorKind refusedWithout(const Json& good, const std::string& path)
{
    INFO("without " << path);
    Json tree = good;
    const std::size_t slash = path.rfind('/');
    tree.at(Json::json_pointer(path.substr(0, slash))).erase(path.substr(slash + 1));
    const auto read = fem::io::readProject(detail::writeText(tree));
    REQUIRE_FALSE(read.has_value());
    return read.error().kind;
}

// The pointer to the object that has `key` with the value `wanted`.
std::string pointerTo(const Json& tree, const std::string& key, const Json& wanted)
{
    const Json flat = tree.flatten();
    for (const auto& [pointer, found] : flat.items()) {
        if (pointer.ends_with("/" + key) && found == wanted) {
            return pointer.substr(0, pointer.size() - key.size() - 1);
        }
    }
    throw std::logic_error("no " + key);
}

template <typename Item>
const Item& itemOf(const Project& project, setup::ItemId id)
{
    const setup::Item* item = project.document.find(id);
    REQUIRE(item != nullptr);
    return std::get<Item>(*item);
}

// --- The mesh and the results -------------------------------------------------------

// A bar, a triangle and a quadrilateral: elements 0, 1 and 2.
std::shared_ptr<const core::Mesh> mixedMesh()
{
    core::MeshBuilder builder;
    const std::vector<Vector3d> points{{0, 0, 0}, {1, 0, 0}, {1, 1, 0},
                                       {0, 1, 0}, {2, 0, 1}, {3, 0, 0}};
    for (std::size_t k = 0; k < points.size(); ++k) {
        (void)value(builder.addNode(static_cast<core::ExternalId>(k + 1), points[k]));
    }
    const std::vector<core::ExternalId> bar{2, 6};
    const std::vector<core::ExternalId> triangle{2, 5, 3};
    const std::vector<core::ExternalId> square{1, 2, 3, 4};
    (void)value(builder.addElement(core::ElementType::Line2, 1, bar));
    (void)value(builder.addElement(core::ElementType::Tri3, 2, triangle));
    (void)value(builder.addElement(core::ElementType::Quad4, 3, square));
    return std::make_shared<const core::Mesh>(value(builder.build()));
}

std::vector<mesher::SurfaceEdgeOrigin> surfaceEdges()
{
    return {{.entity = geom::EntityId{4}, .edge = 0, .nodes = {0, 1}},
            {.entity = geom::EntityId{4}, .edge = 3, .nodes = {}},
            {.entity = geom::EntityId{7}, .edge = 1, .nodes = {1, 4, 2, 1}}};
}

std::shared_ptr<mesher::LineMeshMap> mapOf(const core::Mesh& mesh)
{
    auto map = std::make_shared<mesher::LineMeshMap>();
    map->elements.resize(static_cast<std::size_t>(mesh.elementCount()));
    map->nodes.resize(static_cast<std::size_t>(mesh.nodeCount()));
    map->surfaceFaces = {{.entity = geom::EntityId{4}, .face = 0, .elements = {1, 2}}};
    map->surfaceEdges = surfaceEdges();
    return map;
}

core::ShellTensor tensorOf(double seed)
{
    return {.nxx = seed,
            .nyy = -seed / 3.0,
            .nxy = seed + 0.1,
            .mxx = seed * 1e-3,
            .myy = 7.0,
            .mxy = -seed,
            .vxz = seed * seed,
            .vyz = 1.0 / seed};
}

// A result with the two surface elements as shells, or as 2D elements.
core::StaticResult shellResult(const std::shared_ptr<const core::Mesh>& mesh, double scale = 1.0)
{
    core::StaticResult result;
    result.mesh = mesh;
    const auto nodes = static_cast<std::size_t>(mesh->nodeCount());
    for (std::size_t n = 0; n < nodes; ++n) {
        const double x = scale * static_cast<double>(n + 1);
        result.displacements.emplace_back(x, -x / 3.0, 0.5);
    }
    double seed = scale;
    for (const std::uint32_t count : {0U, 3U, 4U}) {
        const std::uint32_t first = result.shells.appendElement(count);
        for (std::uint32_t k = first; k < first + count; ++k) {
            result.shells.stress[k] = tensorOf(seed);
            result.shells.strain[k] = tensorOf(seed * 1e-4);
            seed += scale;
        }
        if (count != 0U) {
            result.shells.centroidStress.back() = tensorOf(seed / 7.0);
        }
    }
    result.shellGroup = {-1, 1, 0};
    result.shellThickness = {0.0, 0.1, 0.2 / 3.0};
    const double r = std::sqrt(0.5);
    result.shellFrames = {{},
                          {.x = Vector3d(r, 0.0, r), .normal = Vector3d(r, 0.0, -r)},
                          {.x = Vector3d::UnitY(), .normal = -Vector3d::UnitZ()}};
    return result;
}

core::StaticResult planeResult(const std::shared_ptr<const core::Mesh>& mesh)
{
    core::StaticResult result;
    result.mesh = mesh;
    result.displacements.assign(static_cast<std::size_t>(mesh->nodeCount()), Vector3d(1, 2, 3));
    for (const std::uint32_t count : {0U, 3U, 4U}) {
        result.planes.appendElement(count);
    }
    result.planes.stress[1] = {.xx = 1.0, .yy = 2.0, .xy = 3.0, .zz = 4.0};
    result.planeGroup = {-1, 0, 0};
    return result;
}

template <typename Data>
Project projectWith(Data data, const std::shared_ptr<const core::Mesh>& mesh,
                    std::shared_ptr<const mesher::LineMeshMap> map)
{
    Project project = shellProject();
    project.meshes.push_back({.mesh = mesh, .map = std::move(map)});
    project.mesh = 0;
    project.meshGeneration = 1;
    project.meshCurrent = true;
    auto result = std::make_shared<setup::AnalysisResult>();
    result->item = kCase;
    result->mesh = mesh;
    result->data = std::move(data);
    project.results.push_back({.result = result, .current = true});
    return project;
}

void checkShells(const core::StaticResult& after, const core::StaticResult& before)
{
    CHECK(after.displacements == before.displacements);
    CHECK(after.shells.offsets == before.shells.offsets);
    CHECK(after.shells.stress == before.shells.stress);
    CHECK(after.shells.strain == before.shells.strain);
    CHECK(after.shells.centroidStress == before.shells.centroidStress);
    CHECK(after.shellGroup == before.shellGroup);
    CHECK(after.shellThickness == before.shellThickness);
    CHECK(after.shellFrames == before.shellFrames);
}

// A file of version 16 with the number of version 15: the same but for it.
std::string asVersion15(const Project& project, ProjectFormat format)
{
    if (format == ProjectFormat::Text) {
        Json tree = treeOf(project);
        CHECK(tree.at("formatVersion") == fem::io::kProjectFormatVersion);
        tree.at("formatVersion") = 15;
        return detail::writeText(tree);
    }
    // The version at byte 8, the header's CRC at its end (design 014 §5.1.2).
    std::string old = fem::io::writeProject(project, "test", format);
    old[8] = 15;
    const auto header = static_cast<std::size_t>(static_cast<std::uint8_t>(old[12])) +
                        (static_cast<std::size_t>(static_cast<std::uint8_t>(old[13])) << 8U);
    const std::uint32_t crc =
        detail::crc32({reinterpret_cast<const std::uint8_t*>(old.data()), header - 4});
    for (std::size_t k = 0; k < 4; ++k) {
        old[header - 4 + k] = static_cast<char>(static_cast<std::uint8_t>(crc >> (8 * k)));
    }
    const auto decoded = detail::decodeBinary(old);
    REQUIRE(decoded.has_value());
    CHECK(decoded->version == 15U);
    return old;
}

} // namespace

// --- The document -----------------------------------------------------------------------

TEST_CASE("REQ-035-14: the assignments, targets and loads of shells go to the project and back",
          "[io][project][shell]")
{
    const ProjectFormat format = GENERATE(ProjectFormat::Binary, ProjectFormat::Text);
    CHECK(fem::io::kProjectFormatVersion >= 16);
    const Project project = shellProject();
    const std::string file = fem::io::writeProject(project, "test", format);
    const auto opened = fem::io::readProject(file);
    const Project& read = value(opened);

    const auto& shell = itemOf<setup::ShellAssignmentItem>(read, kShell);
    const setup::ShellAssignmentItem expected = shellItem();
    CHECK(shell.targets == expected.targets);
    CHECK(shell.data.material == expected.data.material);
    CHECK(shell.data.thickness == expected.data.thickness);
    CHECK(shell.data.reference == expected.data.reference);
    CHECK(shell.data.flip);

    const auto& plain = itemOf<setup::ShellAssignmentItem>(read, kPlainShell);
    CHECK_FALSE(plain.data.reference.has_value());
    CHECK_FALSE(plain.data.flip);

    const auto& edge = itemOf<setup::LoadItem>(read, kEdgeLoad);
    CHECK(edge.targets.surfaceEdges == edgeTargets());
    const auto& load = std::get<setup::ShellEdgeLoad>(edge.action);
    CHECK(load.axes == edgeLoad().axes);
    CHECK(load.force == edgeLoad().force);
    CHECK(load.moment == edgeLoad().moment);
    const auto& gradient = itemOf<setup::LoadItem>(read, kGradient);
    CHECK(std::get<core::ShellGradient>(gradient.action).alongNormal == -12.5);

    CHECK(fem::io::writeProject(read, "test", format) == file);
}

TEST_CASE("REQ-035-14: the surface edges of the targets are pairs, absent when there are none",
          "[io][project][shell]")
{
    const Json tree = treeOf(shellProject());
    const Json flat = tree.flatten();
    const std::string load = pointerTo(tree, "moment", -0.7);
    const std::string body = load.substr(0, load.find("/action"));
    CHECK(tree.at(Json::json_pointer(body + "/targets/surfaceEdges")) ==
          Json::parse("[[4, 0], [7, 12], [7, -1]]"));
    int lists = 0;
    for (const auto& [pointer, entry] : flat.items()) {
        lists += pointer.ends_with("/surfaceEdges/0/0") ? 1 : 0;
    }
    CHECK(lists == 1);
    // No reference: absent.
    const std::string plain = pointerTo(tree, "thickness", 0.01);
    CHECK_FALSE(tree.at(Json::json_pointer(plain)).contains("reference"));
}

TEST_CASE("REQ-035-14: a thickness that only the analysis refuses still opens",
          "[io][project][shell]")
{
    // As that of a 2D assignment: the checks are of the analysis.
    Json tree = treeOf(shellProject());
    const std::string data = pointerTo(tree, "material", "Steel");
    for (const double thickness : {0.0, -1.0}) {
        tree.at(Json::json_pointer(data)).at("thickness") = thickness;
        const auto opened = fem::io::readProject(detail::writeText(tree));
        CHECK(itemOf<setup::ShellAssignmentItem>(value(opened), kPlainShell).data.thickness ==
              thickness);
    }
}

TEST_CASE("REQ-035-14: a corrupted shell item is refused where it is", "[io][project][shell]")
{
    const Json good = treeOf(shellProject());
    const std::string data = pointerTo(good, "material", "Concrete");
    CHECK(refusedWith(good, data + "/thickness", "thin") == ErrorKind::WrongType);
    CHECK(refusedWith(good, data + "/material", 3) == ErrorKind::WrongType);
    CHECK(refusedWith(good, data + "/flip", 1) == ErrorKind::WrongType);
    CHECK(refusedWith(good, data + "/reference", Json::array({0, 1})) == ErrorKind::WrongType);
    for (const char* key : {"/thickness", "/material", "/flip"}) {
        CHECK(refusedWithout(good, data + key) == ErrorKind::MissingField);
    }

    const std::string load = pointerTo(good, "moment", -0.7);
    CHECK(refusedWith(good, load + "/axes", "Sideways") == ErrorKind::WrongType);
    CHECK(refusedWith(good, load + "/force", Json::array({1})) == ErrorKind::WrongType);
    CHECK(refusedWith(good, load + "/moment", "big") == ErrorKind::WrongType);
    CHECK(refusedWithout(good, load + "/moment") == ErrorKind::MissingField);
    const std::string gradient = pointerTo(good, "alongNormal", -12.5);
    CHECK(refusedWith(good, gradient + "/alongNormal", true) == ErrorKind::WrongType);
    CHECK(refusedWithout(good, gradient + "/alongNormal") == ErrorKind::MissingField);

    const std::string edges = load.substr(0, load.find("/action")) + "/targets/surfaceEdges";
    CHECK(refusedWith(good, edges, 4) == ErrorKind::WrongType);
    CHECK(refusedWith(good, edges + "/0", Json::array({4})) == ErrorKind::WrongType);
    CHECK(refusedWith(good, edges + "/0", Json::array({4, 0, 0})) == ErrorKind::WrongType);
    CHECK(refusedWith(good, edges + "/0", Json::array({0, 0})) == ErrorKind::Inconsistent);
    CHECK(refusedWith(good, edges + "/2", Json::array({7, -2})) == ErrorKind::Inconsistent);
    CHECK(refusedWith(good, edges + "/1/1", "edge") == ErrorKind::WrongType);
}

// --- The mesh map -----------------------------------------------------------------------

TEST_CASE("REQ-035-14: the surface edges of the mesh go to the project and back",
          "[io][project][shell]")
{
    const ProjectFormat format = GENERATE(ProjectFormat::Binary, ProjectFormat::Text);
    const auto mesh = mixedMesh();
    const Project project = projectWith(shellResult(mesh), mesh, mapOf(*mesh));
    const auto opened = fem::io::readProject(fem::io::writeProject(project, "test", format));
    const Project& read = value(opened);
    REQUIRE(read.meshes.size() == 1);
    REQUIRE(read.meshes[0].map != nullptr);
    CHECK(read.meshes[0].map->surfaceEdges == surfaceEdges());
    CHECK(read.meshes[0].map->surfaceFaces == mapOf(*mesh)->surfaceFaces);

    const Json tree = treeOf(project);
    CHECK(tree.at("/meshes/0/map/surfaceEdges"_json_pointer) == Json::parse(R"({
        "entity": [4, 4, 7], "edge": [0, 3, 1],
        "offsets": [0, 2, 2, 6], "node": [0, 1, 1, 4, 2, 1]})"));
    auto bare = mapOf(*mesh);
    bare->surfaceEdges.clear();
    const Json plain = treeOf(projectWith(shellResult(mesh), mesh, bare));
    CHECK_FALSE(plain.at("/meshes/0/map"_json_pointer).contains("surfaceEdges"));
}

TEST_CASE("REQ-035-14: corrupted surface edges of the mesh are refused where they are",
          "[io][project][shell]")
{
    const auto mesh = mixedMesh();
    const Json good = treeOf(projectWith(shellResult(mesh), mesh, mapOf(*mesh)));
    const std::string edges = "/meshes/0/map/surfaceEdges";
    CHECK(refusedWith(good, edges + "/node/0", 6) == ErrorKind::Inconsistent);
    CHECK(refusedWith(good, edges + "/node/0", -1) == ErrorKind::Inconsistent);
    CHECK(refusedWith(good, edges + "/entity/0", 0) == ErrorKind::Inconsistent);
    CHECK(refusedWith(good, edges + "/edge/0", -1) == ErrorKind::Inconsistent);
    CHECK(refusedWith(good, edges + "/offsets/3", 5) == ErrorKind::Inconsistent);
    CHECK(refusedWith(good, edges + "/offsets/1", 7) == ErrorKind::Inconsistent);
    CHECK(refusedWith(good, edges + "/offsets/0", 1) == ErrorKind::Inconsistent);
    CHECK(refusedWith(good, edges + "/edge", Json::array({0})) == ErrorKind::InvalidBlob);
    CHECK(refusedWithout(good, edges + "/node") == ErrorKind::MissingField);
}

// --- The results ------------------------------------------------------------------------

TEST_CASE("REQ-035-14: the results of shells go to the project and back", "[io][project][shell]")
{
    const ProjectFormat format = GENERATE(ProjectFormat::Binary, ProjectFormat::Text);
    const auto mesh = mixedMesh();
    const Project project = projectWith(shellResult(mesh), mesh, nullptr);
    const std::string file = fem::io::writeProject(project, "test", format);
    const auto opened = fem::io::readProject(file);
    const Project& read = value(opened);
    checkShells(std::get<core::StaticResult>(read.results.at(0).result->data), shellResult(mesh));
    CHECK(fem::io::writeProject(read, "test", format) == file);
}

TEST_CASE("REQ-035-14: a result without shells has nothing of them", "[io][project][shell]")
{
    const auto mesh = mixedMesh();
    core::StaticResult result = planeResult(mesh);
    // As the analysis may leave them: a table that covers the elements, empty.
    for (int e = 0; e < 3; ++e) {
        result.shells.appendElement(0);
    }
    result.shellGroup = {-1, -1, -1};
    const Json tree = treeOf(projectWith(result, mesh, nullptr));
    const Json& saved = tree.at("/results/0/static"_json_pointer);
    CHECK(saved.contains("planes"));
    for (const char* key : {"shells", "shellGroup", "shellThickness", "shellFrames"}) {
        INFO(key);
        CHECK_FALSE(saved.contains(key));
    }
}

TEST_CASE("REQ-035-14: the instants of shells go to the project and back", "[io][project][shell]")
{
    const ProjectFormat format = GENERATE(ProjectFormat::Binary, ProjectFormat::Text);
    const auto mesh = mixedMesh();
    core::TransientResult transient;
    const std::vector<Vector3d> motion(static_cast<std::size_t>(mesh->nodeCount()),
                                       Vector3d(1, 2, 3));
    for (int i = 0; i < 3; ++i) {
        transient.frames.push_back({.time = 0.1 * i,
                                    .state = shellResult(mesh, i + 1.0),
                                    .velocities = motion,
                                    .accelerations = motion});
    }
    const Project project = projectWith(transient, mesh, nullptr);
    const std::string file = fem::io::writeProject(project, "test", format);
    const auto opened = fem::io::readProject(file);
    const auto& read = std::get<core::TransientResult>(value(opened).results.at(0).result->data);
    REQUIRE(read.frames.size() == 3);
    for (std::size_t i = 0; i < 3; ++i) {
        INFO("instant " << i);
        checkShells(read.frames[i].state, transient.frames[i].state);
    }
    CHECK(fem::io::writeProject(value(opened), "test", format) == file);

    // What does not change in time is written once.
    const Json tree = treeOf(project);
    const std::vector<std::string> same =
        tree.at("/results/0/transient/frames/2/same"_json_pointer);
    for (const char* field : {"shells/offsets", "shellGroup", "shellThickness", "shellFrames"}) {
        INFO(field);
        CHECK(std::ranges::find(same, field) != same.end());
    }
}

TEST_CASE("REQ-035-14: the shells of a modal result go to the project and back",
          "[io][project][shell]")
{
    using Role = core::ElementRole;
    const ProjectFormat format = GENERATE(ProjectFormat::Binary, ProjectFormat::Text);
    const auto mesh = mixedMesh();
    core::ModalResult modal;
    modal.roles = {Role::Beam, Role::Shell, Role::Shell};
    modal.mass = 2.0;
    core::VibrationMode mode;
    mode.frequency = 3.5;
    mode.displacements.assign(static_cast<std::size_t>(mesh->nodeCount()), Vector3d(0, 0, 1));
    modal.modes.push_back(mode);
    const Project project = projectWith(modal, mesh, nullptr);
    const auto opened = fem::io::readProject(fem::io::writeProject(project, "test", format));
    const auto& read = std::get<core::ModalResult>(value(opened).results.at(0).result->data);
    CHECK(read.roles == modal.roles);

    const Json good = treeOf(project);
    CHECK(refusedWith(good, "/results/0/modal/roles/0", 5) == ErrorKind::Inconsistent);
    CHECK(refusedWith(good, "/results/0/modal/roles/1", 6) == ErrorKind::Inconsistent);
}

TEST_CASE("REQ-035-14: a corrupted result of shells is refused where it is", "[io][project][shell]")
{
    const auto mesh = mixedMesh();
    const Json good = treeOf(projectWith(shellResult(mesh), mesh, nullptr));
    const std::string root = "/results/0/static";
    CHECK(refusedWith(good, root + "/shells/offsets/1", 2) == ErrorKind::Inconsistent); // a bar
    CHECK(refusedWith(good, root + "/shells/offsets/2", 4) == ErrorKind::Inconsistent);
    CHECK(refusedWith(good, root + "/shells/offsets/3", 6) == ErrorKind::Inconsistent);
    for (const char* key : {"/shells/stress", "/shells/strain", "/shells/centroid", "/shellGroup",
                            "/shellThickness", "/shellFrames"}) {
        CHECK(refusedWith(good, root + key, Json::array({0, 0})) == ErrorKind::InvalidBlob);
        CHECK(refusedWithout(good, root + key) == ErrorKind::MissingField);
    }
    for (const Json& bad : {Json(0.0), Json(-0.1), Json("nan"), Json("inf")}) {
        CHECK(refusedWith(good, root + "/shellThickness/1", bad) == ErrorKind::Inconsistent);
    }
    // The bar has no thickness.
    CHECK(good.at(Json::json_pointer(root + "/shellThickness/0")) == 0.0);
    // Element 2: x is the global Y, the normal is -Z.
    CHECK(refusedWith(good, root + "/shellFrames/13", 1.1) == ErrorKind::Inconsistent);
    CHECK(refusedWith(good, root + "/shellFrames/13", "nan") == ErrorKind::Inconsistent);
    CHECK(refusedWith(good, root + "/shellFrames/17", 0.0) == ErrorKind::Inconsistent);
    Json slanted = good;
    slanted.at(Json::json_pointer(root + "/shellFrames/13")) = 0.6;
    CHECK(refusedWith(slanted, root + "/shellFrames/14", -0.8) == ErrorKind::Inconsistent);
}

TEST_CASE("REQ-035-14: every kind of issue goes to the project and back", "[io][project][shell]")
{
    const ProjectFormat format = GENERATE(ProjectFormat::Binary, ProjectFormat::Text);
    const auto mesh = mixedMesh();
    Project project = projectWith(shellResult(mesh), mesh, nullptr);
    auto result = std::make_shared<setup::AnalysisResult>(*project.results[0].result);
    constexpr int kLast = static_cast<int>(setup::IssueKind::ShellEdgeSpringAxes);
    for (int k = 0; k <= kLast; ++k) {
        result->warnings.push_back({.severity = setup::Severity::Warning,
                                    .kind = static_cast<setup::IssueKind>(k),
                                    .item = kShell,
                                    .detail = "4:" + std::to_string(k)});
    }
    project.results[0].result = result;
    const auto opened = fem::io::readProject(fem::io::writeProject(project, "test", format));
    const auto& read = value(opened).results.at(0).result->warnings;
    REQUIRE(read.size() == result->warnings.size());
    for (std::size_t k = 0; k < read.size(); ++k) {
        CHECK(read[k].kind == result->warnings[k].kind);
        CHECK(read[k].detail == result->warnings[k].detail);
    }
    // By name: a number would change with the enum.
    const Json tree = treeOf(project);
    const Json& warnings = tree.at("/results/0/warnings"_json_pointer);
    CHECK(warnings.at(static_cast<std::size_t>(setup::IssueKind::UnknownSurfaceEdge)).at("kind") ==
          "UnknownSurfaceEdge");
    CHECK(warnings.at(static_cast<std::size_t>(setup::IssueKind::NoShell)).at("kind") == "NoShell");
    CHECK(warnings.at(static_cast<std::size_t>(setup::IssueKind::ShellEdgeTraction)).at("kind") ==
          "ShellEdgeTraction");
    CHECK(warnings.at(static_cast<std::size_t>(kLast)).at("kind") == "ShellEdgeSpringAxes");
}

// --- Version 15 --------------------------------------------------------------------------

TEST_CASE("REQ-035-14: a version 15 file opens the same and is saved as version 16",
          "[io][project][shell]")
{
    const ProjectFormat format = GENERATE(ProjectFormat::Binary, ProjectFormat::Text);
    // What version 15 could have: 2D elements and a map without edges.
    const auto mesh = mixedMesh();
    auto map = mapOf(*mesh);
    map->surfaceEdges.clear();
    Project project = projectWith(planeResult(mesh), mesh, map);
    std::vector<setup::Item> items;
    items.emplace_back(setup::LoadCase{.id = kCase, .name = "Q"});
    setup::PlaneAssignmentItem wall;
    wall.id = kShell;
    wall.targets.solidFaces = {{.solid = geom::EntityId{4}, .face = 1}};
    wall.data.material = "Concrete";
    wall.data.thickness = 0.15;
    items.emplace_back(wall);
    project.document.restore(std::move(items), 5, setup::UnitSystem::KilonewtonMetre, kCase, {});

    // Nothing of version 16 in it.
    const std::string text = treeOf(project).dump();
    for (const char* key : {"shell", "surfaceEdges"}) {
        INFO(key);
        CHECK(text.find(key) == std::string::npos);
    }
    const std::string file = fem::io::writeProject(project, "test", format);
    const std::string old = asVersion15(project, format);
    REQUIRE(old != file);
    const auto opened = fem::io::readProject(old);
    const Project& read = value(opened);
    CHECK(itemOf<setup::PlaneAssignmentItem>(read, kShell).targets == wall.targets);
    CHECK(read.meshes.at(0).map->surfaceEdges.empty());
    CHECK(read.meshes.at(0).map->surfaceFaces == map->surfaceFaces);
    const auto& result = std::get<core::StaticResult>(read.results.at(0).result->data);
    CHECK(result.planes.stress == planeResult(mesh).planes.stress);
    CHECK_FALSE(result.shells.any());
    CHECK(result.shellGroup.empty());
    CHECK(result.shellThickness.empty());
    CHECK(result.shellFrames.empty());
    CHECK(fem::io::writeProject(read, "test", format) == file);
}
