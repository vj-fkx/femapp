// Feature 033: version 14 of the project (T03, T04).

#include "binary_format.hpp"
#include "crc32.hpp"
#include "json_codec.hpp"
#include "text_format.hpp"

#include <fem/core/element_type.hpp>
#include <fem/core/mesh_builder.hpp>
#include <fem/core/modal_analysis.hpp>
#include <fem/core/model.hpp>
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
#include <bit>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <variant>
#include <vector>

// ---- T03 (REQ-033-13): the nodal masses. ----

namespace {
namespace nodal_mass {

namespace setup = fem::setup;
using fem::io::Project;
using fem::io::ProjectError;
using fem::io::ProjectFormat;
using Json = nlohmann::json;

Project project(bool withMass)
{
    Project out;
    std::vector<setup::Item> items;
    setup::SupportItem support{.id = setup::ItemId{1}, .targets = {}, .held = {}};
    support.targets.groups = {{.name = "base", .dimension = 0}};
    support.held[1] = true;
    items.emplace_back(support);
    if (withMass) {
        setup::NodalMassItem mass{.id = setup::ItemId{2}, .targets = {}, .data = {}};
        mass.targets.entities = {fem::geom::EntityId{7}};
        mass.targets.groups = {{.name = "tips", .dimension = 0}};
        mass.targets.nodes = {4, 9};
        mass.targets.meshGeneration = 3;
        mass.data.mass = 1.0 / 3.0;
        mass.data.inertia = Eigen::Vector3d(0.1, 0.0, 2.5);
        items.emplace_back(mass);
    }
    out.document.restore(std::move(items), 2, setup::UnitSystem::KilonewtonMetre, {}, {});
    return out;
}

Json treeOf(const Project& p)
{
    auto parsed = fem::io::detail::readText(fem::io::writeProject(p, "test", ProjectFormat::Text));
    REQUIRE(parsed.has_value());
    return std::move(*parsed);
}

} // namespace nodal_mass
} // namespace

TEST_CASE("REQ-033-13: a nodal mass goes to the project and back in both formats",
          "[io][nodal_mass]")
{
    using namespace nodal_mass;
    const ProjectFormat format = GENERATE(ProjectFormat::Binary, ProjectFormat::Text);
    CHECK(fem::io::kProjectFormatVersion >= 14);
    const std::string file = fem::io::writeProject(project(true), "test", format);
    const auto read = fem::io::readProject(file);
    REQUIRE(read.has_value());
    const setup::Item* item = read->document.find(setup::ItemId{2});
    REQUIRE(item != nullptr);
    REQUIRE(std::holds_alternative<setup::NodalMassItem>(*item));
    const auto& mass = std::get<setup::NodalMassItem>(*item);
    CHECK(mass.targets.entities == std::vector{fem::geom::EntityId{7}});
    CHECK(mass.targets.groups == std::vector<setup::GroupTarget>{{.name = "tips", .dimension = 0}});
    CHECK(mass.targets.nodes == std::vector<fem::core::ExternalId>{4, 9});
    CHECK(mass.targets.meshGeneration == 3);
    CHECK(mass.data.mass == 1.0 / 3.0);
    CHECK(mass.data.inertia == Eigen::Vector3d(0.1, 0.0, 2.5));
    CHECK(fem::io::writeProject(*read, "test", format) == file);
}

TEST_CASE("REQ-033-13: a project of version 13 opens the same", "[io][nodal_mass]")
{
    using namespace nodal_mass;
    // Without a nodal mass, the tree is the one of version 13.
    Json tree = treeOf(project(false));
    CHECK(tree.dump().find("nodalMass") == std::string::npos);
    tree["formatVersion"] = 13;
    const auto read = fem::io::readProject(fem::io::detail::writeText(tree));
    REQUIRE(read.has_value());
    CHECK(read->document.size() == 1);
    CHECK(fem::io::writeProject(*read, "test", ProjectFormat::Text) ==
          fem::io::writeProject(project(false), "test", ProjectFormat::Text));
}

TEST_CASE("REQ-033-13: a bad nodal mass is refused where it is", "[io][nodal_mass]")
{
    using namespace nodal_mass;
    const Json tree = treeOf(project(true));
    const auto refused = [&tree](const std::string& key, const Json& bad) {
        // The body of the item is the object with the mass and the inertia.
        Json changed = tree;
        const Json flat = tree.flatten();
        std::string body;
        for (const auto& [pointer, value] : flat.items()) {
            if (pointer.ends_with("/mass")) {
                body = pointer.substr(0, pointer.size() - 5);
            }
        }
        REQUIRE_FALSE(body.empty());
        const std::string where = body + '/' + key;
        changed.at(Json::json_pointer(where)) = bad;
        auto read = fem::io::readProject(fem::io::detail::writeText(changed));
        REQUIRE_FALSE(read.has_value());
        CHECK(read.error().where.starts_with(where));
        return read.error().kind;
    };
    CHECK(refused("mass", -1.0) == ProjectError::Kind::Inconsistent);
    CHECK(refused("mass", "heavy") == ProjectError::Kind::WrongType);
    CHECK(refused("inertia", Json::array({0.0, -1.0, 0.0})) == ProjectError::Kind::Inconsistent);
    CHECK(refused("inertia", Json::array({0.0, 1.0})) == ProjectError::Kind::WrongType);
}

// --- T04 (REQ-033-13): the modal options and results ------------------------------
//
// The modes are made by hand from static solutions of small models: the file
// keeps what it is given.

namespace modal_results {
namespace {

namespace core = fem::core;
namespace detail = fem::io::detail;
namespace setup = fem::setup;
using Eigen::Vector3d;
using fem::io::Project;
using fem::io::ProjectError;
using fem::io::ProjectFormat;
using Json = nlohmann::json;

constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();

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

bool sameBits(double a, double b)
{
    return std::bit_cast<std::uint64_t>(a) == std::bit_cast<std::uint64_t>(b);
}

// The same bits, or both NaN (the text has one NaN).
bool same(const Vector3d& a, const Vector3d& b)
{
    for (int k = 0; k < 3; ++k) {
        if (!sameBits(a(k), b(k)) && !(std::isnan(a(k)) && std::isnan(b(k)))) {
            return false;
        }
    }
    return true;
}

bool same(const std::vector<Vector3d>& a, const std::vector<Vector3d>& b)
{
    if (a.size() != b.size()) {
        return false;
    }
    for (std::size_t i = 0; i < a.size(); ++i) {
        if (!same(a[i], b[i])) {
            return false;
        }
    }
    return true;
}

// A unit cube on nodes 1 to 8 (element 1) and a beam apart from it, from
// the node 10 to the node 9 (element 2), or one of them, solved with a force
// at a node of each.
core::StaticResult solved(bool beam, bool solid)
{
    core::MeshBuilder builder;
    core::Model model;
    model.materials.push_back({.name = "Steel",
                               .youngsModulus = 2.0e11,
                               .poissonsRatio = 0.3,
                               .density = 7850.0,
                               .thermalExpansion = {},
                               .conductivity = {},
                               .specificHeat = {}});
    const std::vector<Vector3d> cube{{0, 0, 0}, {1, 0, 0}, {1, 1, 0}, {0, 1, 0},
                                     {0, 0, 1}, {1, 0, 1}, {1, 1, 1}, {0, 1, 1}};
    std::vector<core::ExternalId> ids;
    if (solid) {
        for (std::size_t i = 0; i < cube.size(); ++i) {
            ids.push_back(static_cast<core::ExternalId>(i + 1));
            (void)value(builder.addNode(ids.back(), cube[i]));
        }
    }
    if (beam) { // every node before the first element
        (void)value(builder.addNode(9, Vector3d(4.0, 1.0, 1.0)));
        (void)value(builder.addNode(10, Vector3d(2.0, 1.0, 1.0)));
    }
    const auto fix = [&model](std::vector<core::ExternalId> nodes, core::DofType dof) {
        model.restraints.push_back(
            {.nodes = core::NodeIds{std::move(nodes)}, .dof = dof, .value = 0.0});
    };
    using core::DofType;
    if (solid) {
        (void)value(builder.addElement(core::ElementType::Hex8, 1, ids));
        core::SolidAssignment body;
        body.elements = core::ElementIds{{1}};
        body.material = "Steel";
        model.solidAssignments.push_back(body);
        for (const DofType dof : {DofType::U, DofType::V, DofType::W}) {
            fix({1, 2, 3, 4}, dof);
        }
    }
    if (beam) {
        const std::vector<core::ExternalId> line{10, 9};
        (void)value(builder.addElement(core::ElementType::Line2, 2, line));
        core::Section section{.name = "S", .area = 1.0e-2};
        section.inertiaY = 2.0e-5;
        section.inertiaZ = 8.0e-5;
        section.torsionConstant = 3.0e-5;
        model.sections.push_back(section);
        core::Assignment bar;
        bar.elements = core::ElementIds{{2}};
        bar.kind = core::ElementKind::Beam3D;
        bar.material = "Steel";
        bar.section = "S";
        model.assignments.push_back(bar);
        for (const DofType dof :
             {DofType::U, DofType::V, DofType::W, DofType::RX, DofType::RY, DofType::RZ}) {
            fix({9}, dof);
        }
    }
    std::vector<core::ExternalId> loaded;
    if (solid) {
        loaded.push_back(7);
    }
    if (beam) {
        loaded.push_back(10);
    }
    model.nodalForces.push_back({.nodes = core::NodeIds{loaded},
                                 .force = Vector3d(1.0e3, -2.0e3, 5.0e2),
                                 .moment = Vector3d::Zero(),
                                 .bimoment = 0.0});
    model.mesh = std::make_shared<const core::Mesh>(value(builder.build()));
    return value(core::runLinearStatic(model));
}

// Three modes of the shape of `shape`: a rigid one and two others.
core::ModalResult modalOf(const core::StaticResult& shape)
{
    core::ModalResult result;
    for (int m = 0; m < 3; ++m) {
        core::VibrationMode mode;
        mode.frequency = m == 0 ? 0.0 : 10.0 * m / 3.0;
        for (std::size_t i = 0; i < shape.displacements.size(); ++i) {
            mode.displacements.emplace_back(shape.displacements[i] * (m + 1.0) / 7.0);
            mode.rotations.emplace_back(shape.rotations[i] * (m - 1.0) / 3.0);
        }
        mode.warping = shape.warping;
        mode.beams = shape.beams;
        mode.participation = Vector3d(-12.5 / (m + 1), 1.0 / 3.0, m == 1 ? kNaN : 0.0);
        mode.effectiveMass = mode.participation.cwiseAbs2();
        result.modes.push_back(std::move(mode));
    }
    result.roles.assign(static_cast<std::size_t>(shape.mesh->elementCount()),
                        core::ElementRole::None);
    for (core::ElementIndex e = 0; e < shape.mesh->elementCount(); ++e) {
        const int dimension = core::elementTypeInfo(shape.mesh->elementType(e)).dimension;
        if (dimension == 3) {
            result.roles[static_cast<std::size_t>(e)] = core::ElementRole::Solid;
        } else if (dimension == 1) {
            result.roles[static_cast<std::size_t>(e)] = core::ElementRole::Beam;
        }
    }
    result.rigidModes = 1;
    result.mass = 7850.0 / 3.0;
    result.centre = Vector3d(0.5, -1.0 / 3.0, 1.0e-3);
    result.note = "Only 3 of the 5 frequencies asked: \"note\".";
    return result;
}

constexpr std::uint64_t kLoadCase = 1;

Project projectOf(const core::StaticResult& shape, const setup::AnalysisSettings& settings)
{
    Project project;
    std::vector<setup::Item> items;
    items.emplace_back(setup::LoadCase{.id = setup::ItemId{kLoadCase}, .name = "G"});
    project.document.restore(std::move(items), kLoadCase, setup::UnitSystem::KilonewtonMetre,
                             setup::ItemId{kLoadCase}, settings);
    project.meshes.push_back({.mesh = shape.mesh, .map = nullptr});
    project.mesh = 0;
    project.meshGeneration = 1;
    project.meshCurrent = true;
    auto result = std::make_shared<setup::AnalysisResult>();
    result->item = setup::ItemId{kLoadCase};
    result->mesh = shape.mesh;
    result->settings = settings;
    if (settings.type == setup::AnalysisType::Modal) {
        result->data = modalOf(shape);
    } else {
        result->data = shape;
    }
    project.results.push_back({.result = result, .current = true});
    return project;
}

setup::AnalysisSettings modalSettings()
{
    setup::AnalysisSettings settings;
    settings.type = setup::AnalysisType::Modal;
    settings.frequencies = core::kMaxFrequencies;
    settings.mass = setup::MassChoice::Lumped;
    return settings;
}

Json treeOf(const Project& project)
{
    auto parsed = detail::readText(fem::io::writeProject(project, "test", ProjectFormat::Text));
    REQUIRE(parsed.has_value());
    return std::move(*parsed);
}

ProjectError errorOf(const Json& tree)
{
    const auto read = fem::io::readProject(detail::writeText(tree));
    REQUIRE_FALSE(read.has_value());
    return read.error();
}

void checkModal(const core::ModalResult& after, const core::ModalResult& before)
{
    CHECK(after.note == before.note);
    CHECK(after.rigidModes == before.rigidModes);
    CHECK(after.roles == before.roles);
    CHECK(sameBits(after.mass, before.mass));
    CHECK(same(after.centre, before.centre));
    REQUIRE(after.modes.size() == before.modes.size());
    for (std::size_t m = 0; m < before.modes.size(); ++m) {
        INFO("mode " << m);
        const core::VibrationMode& a = after.modes[m];
        const core::VibrationMode& b = before.modes[m];
        CHECK(sameBits(a.frequency, b.frequency));
        CHECK(same(a.displacements, b.displacements));
        CHECK(same(a.rotations, b.rotations));
        CHECK(a.warping == b.warping);
        CHECK(same(a.participation, b.participation));
        CHECK(same(a.effectiveMass, b.effectiveMass));
        REQUIRE(a.beams.size() == b.beams.size());
        for (std::size_t e = 0; e < b.beams.size(); ++e) {
            REQUIRE(a.beams[e].has_value() == b.beams[e].has_value());
            const auto& x1 = a.beams[e];
            const auto& x2 = b.beams[e];
            if (x1 && x2) {
                for (const double x : {0.0, 0.7, 2.0}) {
                    const core::BeamPoint p = x1->at(x);
                    const core::BeamPoint q = x2->at(x);
                    CHECK(same(p.displacement, q.displacement));
                    CHECK(same(p.rotation, q.rotation));
                    CHECK(sameBits(p.forces.mz, q.forces.mz));
                }
            }
        }
    }
}

} // namespace

TEST_CASE("REQ-033-13: a modal result goes to the project and back in both formats",
          "[io][project][modal]")
{
    const ProjectFormat format = GENERATE(ProjectFormat::Binary, ProjectFormat::Text);
    const auto [beam, solid] =
        GENERATE(std::pair{true, false}, std::pair{false, true}, std::pair{true, true});
    CAPTURE(beam, solid);
    const Project project = projectOf(solved(beam, solid), modalSettings());
    const std::string file = fem::io::writeProject(project, "test", format);
    const auto opened = fem::io::readProject(file);
    const Project& read = value(opened);

    CHECK(read.document.analysis() == modalSettings());
    REQUIRE(read.results.size() == 1);
    CHECK(read.results[0].result->settings == modalSettings());
    REQUIRE(std::holds_alternative<core::ModalResult>(read.results[0].result->data));
    checkModal(std::get<core::ModalResult>(read.results[0].result->data),
               std::get<core::ModalResult>(project.results[0].result->data));
    // Nothing lost, nothing added.
    CHECK(fem::io::writeProject(read, "test", format) == file);
}

TEST_CASE("REQ-033-13: a modal result without modes goes back", "[io][project][modal]")
{
    Project project = projectOf(solved(true, false), modalSettings());
    auto empty = std::make_shared<setup::AnalysisResult>(*project.results[0].result);
    empty->data = core::ModalResult{};
    project.results[0].result = empty;
    const auto opened =
        fem::io::readProject(fem::io::writeProject(project, "test", ProjectFormat::Binary));
    const auto& after = std::get<core::ModalResult>(value(opened).results.at(0).result->data);
    CHECK(after.modes.empty());
    CHECK(after.rigidModes == 0);
}

TEST_CASE("REQ-033-13: the modal options are written only when not at their defaults",
          "[io][project][modal]")
{
    const core::StaticResult shape = solved(true, false);
    const Json plain = treeOf(projectOf(shape, {}));
    const Json& before = plain.at("document").at("analysis");
    CHECK_FALSE(before.contains("frequencies"));
    CHECK_FALSE(before.contains("mass"));
    const Json modal = treeOf(projectOf(shape, modalSettings()));
    const Json& after = modal.at("document").at("analysis");
    CHECK(after.at("type") == "Modal");
    CHECK(after.at("frequencies") == core::kMaxFrequencies);
    CHECK(after.at("mass") == "Lumped");
}

TEST_CASE("REQ-033-13: a version 13 file opens the same", "[io][project][modal]")
{
    const ProjectFormat format = GENERATE(ProjectFormat::Binary, ProjectFormat::Text);
    const Project project = projectOf(solved(true, true), {});
    const std::string file = fem::io::writeProject(project, "test", format);
    std::string old;
    if (format == ProjectFormat::Text) {
        Json tree = treeOf(project);
        tree.at("formatVersion") = 13;
        old = detail::writeText(tree);
    } else {
        // The version at byte 8, the header's CRC at its end (design 014 §5.1.2).
        old = file;
        old[8] = 13;
        const auto header = static_cast<std::size_t>(static_cast<std::uint8_t>(old[12])) +
                            (static_cast<std::size_t>(static_cast<std::uint8_t>(old[13])) << 8U);
        const std::uint32_t crc =
            detail::crc32({reinterpret_cast<const std::uint8_t*>(old.data()), header - 4});
        for (std::size_t k = 0; k < 4; ++k) {
            old[header - 4 + k] = static_cast<char>(static_cast<std::uint8_t>(crc >> (8 * k)));
        }
        const auto decoded = detail::decodeBinary(old);
        REQUIRE(decoded.has_value());
        CHECK(decoded->version == 13U);
    }
    REQUIRE(old != file);
    const auto opened = fem::io::readProject(old);
    const Project& read = value(opened);
    CHECK(read.document.analysis() == setup::AnalysisSettings{});
    CHECK(fem::io::writeProject(read, "test", format) == file);
}

TEST_CASE("REQ-033-13: bad modal options are refused where they are", "[io][project][modal]")
{
    const Json good = treeOf(projectOf(solved(true, false), modalSettings()));
    const auto refused = [&good](const char* key, const Json& bad) {
        INFO(key << " = " << bad.dump());
        Json tree = good;
        tree.at("document").at("analysis").at(key) = bad;
        const ProjectError error = errorOf(tree);
        CHECK(error.where == std::string("/document/analysis/") + key);
        return error.kind;
    };
    CHECK(refused("frequencies", 0) == ProjectError::Kind::Inconsistent);
    CHECK(refused("frequencies", -3) == ProjectError::Kind::Inconsistent);
    CHECK(refused("frequencies", core::kMaxFrequencies + 1) == ProjectError::Kind::Inconsistent);
    CHECK(refused("frequencies", 2.5) == ProjectError::Kind::WrongType);
    CHECK(refused("mass", "Heavy") == ProjectError::Kind::WrongType);
}

TEST_CASE("REQ-033-13: a corrupted modal result is refused where it is", "[io][project][modal]")
{
    const Json good = treeOf(projectOf(solved(true, true), modalSettings()));
    const auto refused = [&good](const std::string& path, const Json& bad) {
        INFO(path << " = " << bad.dump());
        Json tree = good;
        Json& modal = tree.at("results").at(0).at("modal");
        modal.at(Json::json_pointer(path)) = bad;
        const ProjectError error = errorOf(tree);
        CHECK(error.where == "/results/0/modal" + path);
        return error.kind;
    };
    using Kind = ProjectError::Kind;
    for (const Json& bad : {Json(-1.0), Json("nan"), Json("inf")}) {
        CHECK(refused("/modes/1/frequency", bad) == Kind::Inconsistent);
        CHECK(refused("/mass", bad) == Kind::Inconsistent);
    }
    CHECK(refused("/modes/2/frequency", 0.5) == Kind::Inconsistent); // below the mode before
    CHECK(refused("/modes/0/frequency", true) == Kind::WrongType);
    CHECK(refused("/rigidModes", 4) == Kind::Inconsistent); // of 3
    CHECK(refused("/rigidModes", -1) == Kind::Inconsistent);
    // One role per element, a known one, and one that its type can have.
    const auto elements = static_cast<std::size_t>(solved(true, true).mesh->elementCount());
    CHECK(refused("/roles", Json(std::vector<int>(elements + 1, 0))) == Kind::Inconsistent);
    CHECK(refused("/roles", Json(std::vector<int>(elements, 5))) == Kind::Inconsistent);
    CHECK(refused("/roles", Json(std::vector<int>(elements, 1))) == Kind::Inconsistent);
    CHECK(refused("/centre", Json::parse(R"([0, 1])")) == Kind::InvalidBlob);
    CHECK(refused("/centre", Json::parse(R"([0, "nan", 1])")) == Kind::Inconsistent);
    CHECK(refused("/modes/1/displacements", Json::parse(R"([0, 0, 1])")) == Kind::Inconsistent);
    CHECK(refused("/modes/1/rotations", Json::parse(R"([0, 0, 1])")) == Kind::Inconsistent);
    CHECK(refused("/modes/1/participation", Json::parse(R"([0, "inf", 1])")) == Kind::Inconsistent);
    CHECK(refused("/modes/1/participation", Json::parse(R"([0, 0, 1, 1])")) == Kind::InvalidBlob);
    CHECK(refused("/modes/1/effectiveMass", Json::parse(R"([0, -1, 1])")) == Kind::Inconsistent);

    for (const char* key : {"note", "mass", "centre", "rigidModes", "roles", "modes"}) {
        INFO("without " << key);
        Json tree = good;
        tree.at("results").at(0).at("modal").erase(key);
        CHECK(errorOf(tree).kind == Kind::MissingField);
    }
}

} // namespace modal_results
