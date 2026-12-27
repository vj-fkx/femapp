// Feature 034 (T04, REQ-034-17): version 15 of the project: the functions of
// time of the load cases, the options of the transient analysis and its
// results.

#include "binary_format.hpp"
#include "crc32.hpp"
#include "json_codec.hpp"
#include "text_format.hpp"

#include <fem/core/element_type.hpp>
#include <fem/core/mesh_builder.hpp>
#include <fem/core/modal_analysis.hpp>
#include <fem/core/model.hpp>
#include <fem/core/static_analysis.hpp>
#include <fem/core/time_function.hpp>
#include <fem/core/transient_analysis.hpp>
#include <fem/io/project.hpp>
#include <fem/setup/analysis.hpp>
#include <fem/setup/document.hpp>
#include <fem/setup/units.hpp>

#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>
#include <nlohmann/json.hpp>
#include <tl/expected.hpp>

#include <Eigen/Core>
#include <algorithm>
#include <cctype>
#include <cmath>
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
namespace setup = fem::setup;
using Eigen::Vector3d;
using fem::io::Project;
using fem::io::ProjectError;
using fem::io::ProjectFormat;
using Json = nlohmann::json;
using FunctionKind = core::TimeFunction::Kind;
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

constexpr std::uint64_t kLoadCase = 1;

Project projectOf(const core::TimeFunction& time, const setup::AnalysisSettings& settings)
{
    Project project;
    std::vector<setup::Item> items;
    items.emplace_back(setup::LoadCase{.id = setup::ItemId{kLoadCase}, .name = "Q", .time = time});
    project.document.restore(std::move(items), kLoadCase, setup::UnitSystem::KilonewtonMetre,
                             setup::ItemId{kLoadCase}, settings);
    return project;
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

const core::TimeFunction& timeOf(const Project& project)
{
    const setup::Item* item = project.document.find(setup::ItemId{kLoadCase});
    REQUIRE(item != nullptr);
    return std::get<setup::LoadCase>(*item).time;
}

// The body of the load case in the tree, wherever the item is.
std::string pointerOfLoadCase(const Json& tree)
{
    const Json flat = tree.flatten();
    const std::string end = "/loadCase/name";
    for (const auto& [pointer, name] : flat.items()) {
        if (pointer.ends_with(end)) {
            return pointer.substr(0, pointer.size() - 5);
        }
    }
    throw std::logic_error("no load case");
}

std::vector<core::TimeFunction> functions()
{
    std::vector<core::TimeFunction> all{
        {},
        {.kind = FunctionKind::Step},
        {.kind = FunctionKind::Step, .start = 0.1},
        {.kind = FunctionKind::Ramp, .start = 1.0 / 3.0, .duration = 0.7},
        {.kind = FunctionKind::Rectangle, .duration = 1e-3},
        {.kind = FunctionKind::Triangle, .start = 2.0, .duration = 0.02},
        {.kind = FunctionKind::HalfSine, .duration = 0.011},
        {.kind = FunctionKind::Harmonic, .start = 0.5, .frequency = 50.0 / 3.0, .phase = -0.3},
        {.kind = FunctionKind::Table,
         .points = {{0.0, 0.1}, {0.02, -0.3}, {0.02, 0.0}, {5.0, 1.0}}}};
    // The fields of another kind are kept, as the dialog left them.
    core::TimeFunction mixed{.kind = FunctionKind::Constant, .duration = 3.0, .frequency = 7.0};
    mixed.points = {{1.0, 2.0}};
    all.push_back(mixed);
    return all;
}

setup::AnalysisSettings everyOption()
{
    setup::AnalysisSettings settings;
    settings.type = setup::AnalysisType::Transient;
    settings.mass = setup::MassChoice::Lumped;
    settings.transient = {.method = setup::IntegrationChoice::Modal,
                          .duration = 10.0,
                          .step = 1.0 / 300.0,
                          .outputEvery = 7,
                          .initial = setup::InitialChoice::Equilibrium,
                          .newmarkBeta = 0.3025,
                          .newmarkGamma = 0.6,
                          .modes = core::kMaxFrequencies,
                          .damping = setup::DampingChoice::ModalRatio,
                          .alpha = 0.2,
                          .beta = 1e-4,
                          .frequency1 = 2.5,
                          .ratio1 = 0.02,
                          .frequency2 = 33.0,
                          .ratio2 = 0.03,
                          .ratio = 0.0,
                          .groundMotion = true,
                          .groundAcceleration = Vector3d(0.1, -9.81 / 3.0, 0.0),
                          .groundFunction = functions().at(8)};
    return settings;
}

// --- The results --------------------------------------------------------------------

// Two beams and a cube apart from each other, or the ones asked; with a square
// (that no model has together with a cube) the beams are plane ones.
struct Parts
{
    bool beam = true;
    bool plane = false;
    bool solid = true;
};

core::Model modelOf(const Parts& parts)
{
    using core::DofType;
    core::MeshBuilder builder;
    core::Model model;
    model.materials.push_back({.name = "Steel",
                               .youngsModulus = 2.0e11,
                               .poissonsRatio = 0.3,
                               .density = 7850.0,
                               .thermalExpansion = {},
                               .conductivity = {},
                               .specificHeat = {}});
    model.gravity = Vector3d(0.5, -9.81, 0.0);
    const auto addNodes = [&builder](core::ExternalId first, const std::vector<Vector3d>& points) {
        std::vector<core::ExternalId> ids;
        for (const Vector3d& p : points) {
            ids.push_back(first + static_cast<core::ExternalId>(ids.size()));
            (void)value(builder.addNode(ids.back(), p));
        }
        return ids;
    };
    const auto fix = [&model](const std::vector<core::ExternalId>& nodes,
                              const std::vector<DofType>& dofs) {
        for (const DofType dof : dofs) {
            model.restraints.push_back({.nodes = core::NodeIds{nodes}, .dof = dof, .value = 0.0});
        }
    };
    std::vector<core::ExternalId> line;
    std::vector<core::ExternalId> square;
    std::vector<core::ExternalId> cube;
    std::vector<core::ExternalId> loaded;
    if (parts.beam) {
        line = addNodes(1, {{2, 0, 0}, {4, 0, 0}, {6, 1, 0}});
        fix({1}, parts.plane ? std::vector{DofType::U, DofType::V, DofType::RZ}
                             : std::vector{DofType::U, DofType::V, DofType::W, DofType::RX,
                                           DofType::RY, DofType::RZ});
        loaded.push_back(3);
    }
    if (parts.plane) {
        square = addNodes(11, {{10, 0, 0}, {11, 0, 0}, {11, 1, 0}, {10, 1, 0}});
        fix({11, 12}, {DofType::U, DofType::V});
        loaded.push_back(13);
    }
    if (parts.solid) {
        cube = addNodes(21, {{0, 0, 0},
                             {1, 0, 0},
                             {1, 1, 0},
                             {0, 1, 0},
                             {0, 0, 1},
                             {1, 0, 1},
                             {1, 1, 1},
                             {0, 1, 1}});
        fix({21, 22, 23, 24}, {DofType::U, DofType::V, DofType::W});
        loaded.push_back(27);
    }
    if (parts.beam) {
        const std::vector<core::ExternalId> first{line[0], line[1]};
        const std::vector<core::ExternalId> second{line[1], line[2]};
        (void)value(builder.addElement(core::ElementType::Line2, 1, first));
        (void)value(builder.addElement(core::ElementType::Line2, 2, second));
        core::Section section{.name = "S", .area = 1.0e-2};
        section.inertiaY = 2.0e-5;
        section.inertiaZ = 8.0e-5;
        section.torsionConstant = 3.0e-5;
        model.sections.push_back(section);
        core::Assignment bar;
        bar.elements = core::ElementIds{{1, 2}};
        bar.kind = parts.plane ? core::ElementKind::Beam2D : core::ElementKind::Beam3D;
        bar.material = "Steel";
        bar.section = "S";
        model.assignments.push_back(bar);
    }
    if (parts.plane) {
        (void)value(builder.addElement(core::ElementType::Quad4, 3, square));
        core::PlaneAssignment web;
        web.elements = core::ElementIds{{3}};
        web.material = "Steel";
        web.thickness = 0.02;
        model.planeAssignments.push_back(web);
    }
    if (parts.solid) {
        (void)value(builder.addElement(core::ElementType::Hex8, 4, cube));
        core::SolidAssignment body;
        body.elements = core::ElementIds{{4}};
        body.material = "Steel";
        model.solidAssignments.push_back(body);
    }
    model.nodalForces.push_back({.nodes = core::NodeIds{loaded},
                                 .force = Vector3d(1.0e3, -2.0e3, 0.0),
                                 .moment = Vector3d::Zero(),
                                 .bimoment = 0.0});
    model.mesh = std::make_shared<const core::Mesh>(value(builder.build()));
    return model;
}

// The static answer to the loads times sin(6 t), at rest at the start.
core::TransientResult responseOf(const Parts& parts, int instants)
{
    core::Model model = modelOf(parts);
    const Vector3d gravity = model.gravity.value_or(Vector3d::Zero());
    const Vector3d force = model.nodalForces[0].force;
    core::TransientResult result;
    for (int i = 0; i < instants; ++i) {
        core::TransientFrame frame;
        frame.time = 0.1 * i;
        const double factor = std::sin(6.0 * frame.time);
        model.gravity = gravity * factor;
        model.nodalForces[0].force = force * factor;
        frame.state = value(core::runLinearStatic(model));
        for (const Vector3d& u : frame.state.displacements) {
            frame.velocities.emplace_back(u * 6.0 + Vector3d(0.0, 1.0 / 3.0, 0.0));
            frame.accelerations.emplace_back(u * -36.0);
        }
        result.frames.push_back(std::move(frame));
    }
    result.peak = {.value = -1.25e-3, .node = 2, .direction = 1, .time = 0.255};
    result.step = 0.005;
    result.steps = 20LL * (instants - 1);
    result.damping = {.alpha = 0.1, .beta = 2e-4, .ratio = std::nullopt};
    result.groundMotion = true;
    result.note = "The step is \"long\".";
    return result;
}

Project projectWith(core::TransientResult transient, const std::shared_ptr<const core::Mesh>& mesh)
{
    Project project = projectOf(functions().at(7), everyOption());
    project.meshes.push_back({.mesh = mesh, .map = nullptr});
    project.mesh = 0;
    project.meshGeneration = 1;
    project.meshCurrent = true;
    auto result = std::make_shared<setup::AnalysisResult>();
    result->item = setup::ItemId{kLoadCase};
    result->mesh = mesh;
    result->settings = everyOption();
    result->data = std::move(transient);
    project.results.push_back({.result = result, .current = true});
    return project;
}

Project projectWith(const core::TransientResult& transient)
{
    return projectWith(transient, transient.frames.at(0).state.mesh);
}

const core::TransientResult& transientOf(const Project& project)
{
    REQUIRE(project.results.size() == 1);
    REQUIRE(std::holds_alternative<core::TransientResult>(project.results[0].result->data));
    return std::get<core::TransientResult>(project.results[0].result->data);
}

template <class Tensor>
bool sameTable(const core::ElementTensors<Tensor>& a, const core::ElementTensors<Tensor>& b)
{
    return a.offsets == b.offsets && a.stress == b.stress && a.strain == b.strain &&
           a.centroidStress == b.centroidStress;
}

void checkBeams(const core::StaticResult& after, const core::StaticResult& before)
{
    REQUIRE(after.beams.size() == before.beams.size());
    for (std::size_t e = 0; e < before.beams.size(); ++e) {
        const auto& a = after.beams[e];
        const auto& b = before.beams[e];
        REQUIRE(a.has_value() == b.has_value());
        if (!a || !b) {
            continue;
        }
        for (const double x : {0.0, 0.7, 2.0}) {
            const core::BeamPoint p = a->at(x);
            const core::BeamPoint q = b->at(x);
            CHECK(p.displacement == q.displacement);
            CHECK(p.rotation == q.rotation);
            CHECK(p.forces.n == q.forces.n);
            CHECK(p.forces.vy == q.forces.vy);
            CHECK(p.forces.mz == q.forces.mz);
        }
    }
}

void checkTransient(const core::TransientResult& after, const core::TransientResult& before)
{
    CHECK(after.note == before.note);
    CHECK(after.step == before.step);
    CHECK(after.steps == before.steps);
    CHECK(after.modes == before.modes);
    CHECK(after.groundMotion == before.groundMotion);
    CHECK(after.damping.alpha == before.damping.alpha);
    CHECK(after.damping.beta == before.damping.beta);
    CHECK(after.damping.ratio == before.damping.ratio);
    CHECK(after.peak.value == before.peak.value);
    CHECK(after.peak.node == before.peak.node);
    CHECK(after.peak.direction == before.peak.direction);
    CHECK(after.peak.time == before.peak.time);
    REQUIRE(after.frames.size() == before.frames.size());
    for (std::size_t i = 0; i < before.frames.size(); ++i) {
        INFO("instant " << i);
        const core::TransientFrame& a = after.frames[i];
        const core::TransientFrame& b = before.frames[i];
        CHECK(a.time == b.time);
        CHECK(a.velocities == b.velocities);
        CHECK(a.accelerations == b.accelerations);
        CHECK(a.state.mesh != nullptr);
        CHECK(a.state.displacements == b.state.displacements);
        CHECK(a.state.reactions == b.state.reactions);
        CHECK(a.state.appliedForce == b.state.appliedForce);
        CHECK(sameTable(a.state.planes, b.state.planes));
        CHECK(sameTable(a.state.solids, b.state.solids));
        CHECK(a.state.planeState == b.state.planeState);
        checkBeams(a.state, b.state);
    }
}

} // namespace

// --- The functions and the options ------------------------------------------------------

TEST_CASE("REQ-034-17: every function of time goes to the project and back",
          "[io][project][transient]")
{
    const ProjectFormat format = GENERATE(ProjectFormat::Binary, ProjectFormat::Text);
    CHECK(fem::io::kProjectFormatVersion >= 15);
    for (const core::TimeFunction& function : functions()) {
        INFO("kind " << static_cast<int>(function.kind));
        setup::AnalysisSettings settings;
        settings.transient.groundFunction = function;
        const Project project = projectOf(function, settings);
        const std::string file = fem::io::writeProject(project, "test", format);
        const auto opened = fem::io::readProject(file);
        const Project& read = value(opened);
        CHECK(timeOf(read) == function);
        CHECK(read.document.analysis() == settings);
        CHECK(fem::io::writeProject(read, "test", format) == file);
    }
}

TEST_CASE("REQ-034-17: the transient options go to the project and back",
          "[io][project][transient]")
{
    const ProjectFormat format = GENERATE(ProjectFormat::Binary, ProjectFormat::Text);
    const Project project = projectOf({}, everyOption());
    const auto opened = fem::io::readProject(fem::io::writeProject(project, "test", format));
    CHECK(value(opened).document.analysis() == everyOption());
}

TEST_CASE("REQ-034-17: the function and the options are written only when not at their defaults",
          "[io][project][transient]")
{
    const Json plain = treeOf(projectOf({}, {}));
    CHECK_FALSE(plain.at("document").at("analysis").contains("transient"));
    const Json::json_pointer loadCase(pointerOfLoadCase(plain));
    CHECK_FALSE(plain.at(loadCase).contains("time"));

    setup::AnalysisSettings settings;
    settings.transient.step = 0.25;
    const Json changed = treeOf(projectOf({.kind = FunctionKind::Step}, settings));
    CHECK(changed.at("document").at("analysis").at("transient") == Json{{"step", 0.25}});
    CHECK(changed.at(loadCase).at("time") == Json{{"kind", "Step"}});
}

TEST_CASE("REQ-034-17: a version 14 file opens the same", "[io][project][transient]")
{
    const ProjectFormat format = GENERATE(ProjectFormat::Binary, ProjectFormat::Text);
    // A static result, as version 14 could have.
    const core::TransientResult response = responseOf({}, 2);
    Project project = projectWith(response);
    auto linear = std::make_shared<setup::AnalysisResult>(*project.results[0].result);
    linear->data = response.frames[1].state;
    linear->settings = {};
    const Project plain = projectOf({}, {});
    project.document = plain.document;
    project.results[0].result = linear;
    const std::string file = fem::io::writeProject(project, "test", format);
    std::string old;
    if (format == ProjectFormat::Text) {
        Json tree = treeOf(project);
        CHECK(tree.dump().find("\"time\"") == std::string::npos);
        tree.at("formatVersion") = 14;
        old = detail::writeText(tree);
    } else {
        // The version at byte 8, the header's CRC at its end (design 014 §5.1.2).
        old = file;
        old[8] = 14;
        const auto header = static_cast<std::size_t>(static_cast<std::uint8_t>(old[12])) +
                            (static_cast<std::size_t>(static_cast<std::uint8_t>(old[13])) << 8U);
        const std::uint32_t crc =
            detail::crc32({reinterpret_cast<const std::uint8_t*>(old.data()), header - 4});
        for (std::size_t k = 0; k < 4; ++k) {
            old[header - 4 + k] = static_cast<char>(static_cast<std::uint8_t>(crc >> (8 * k)));
        }
        const auto decoded = detail::decodeBinary(old);
        REQUIRE(decoded.has_value());
        CHECK(decoded->version == 14U);
    }
    REQUIRE(old != file);
    const auto opened = fem::io::readProject(old);
    const Project& read = value(opened);
    CHECK(read.document.analysis() == setup::AnalysisSettings{});
    CHECK(timeOf(read) == core::TimeFunction{});
    CHECK(fem::io::writeProject(read, "test", format) == file);
}

TEST_CASE("REQ-034-17: a bad function of time is refused where it is", "[io][project][transient]")
{
    const Json good = treeOf(projectOf(functions().at(8), {}));
    const std::string where = pointerOfLoadCase(good) + "/time";
    const auto refused = [&](const Json& bad) {
        INFO(bad.dump());
        Json tree = good;
        tree.at(Json::json_pointer(where)) = bad;
        const ProjectError error = errorOf(tree);
        CHECK(error.where.starts_with(where));
        CHECK_FALSE(error.detail.empty());
        return error.kind;
    };
    CHECK(refused({{"kind", "Sawtooth"}}) == ErrorKind::WrongType);
    CHECK(refused({{"start", 1.0}}) == ErrorKind::MissingField);
    CHECK(refused("Step") == ErrorKind::WrongType);
    CHECK(refused({{"kind", "Step"}, {"start", -1.0}}) == ErrorKind::Inconsistent);
    CHECK(refused({{"kind", "Step"}, {"phase", "nan"}}) == ErrorKind::Inconsistent);
    CHECK(refused({{"kind", "Ramp"}, {"duration", 0.0}}) == ErrorKind::Inconsistent);
    CHECK(refused({{"kind", "HalfSine"}, {"duration", "inf"}}) == ErrorKind::Inconsistent);
    CHECK(refused({{"kind", "Harmonic"}, {"frequency", -2.0}}) == ErrorKind::Inconsistent);
    CHECK(refused({{"kind", "Table"}}) == ErrorKind::Inconsistent);
    const auto table = [](const char* points) {
        return Json{{"kind", "Table"}, {"points", Json::parse(points)}};
    };
    CHECK(refused(table("[0, 1, 2]")) == ErrorKind::Inconsistent);
    CHECK(refused(table("[1, 0, 0, 1]")) == ErrorKind::Inconsistent); // the times decrease
    CHECK(refused(table(R"([0, "nan"])")) == ErrorKind::Inconsistent);
    CHECK(refused(table(R"([0, "x"])")) == ErrorKind::InvalidBlob);
}

TEST_CASE("REQ-034-17: bad transient options are refused where they are",
          "[io][project][transient]")
{
    const Json good = treeOf(projectOf({}, everyOption()));
    const auto refused = [&good](const std::string& key, const Json& bad) {
        INFO(key << " = " << bad.dump());
        Json tree = good;
        tree.at("document").at("analysis").at("transient").at(key) = bad;
        const ProjectError error = errorOf(tree);
        CHECK(error.where.starts_with("/document/analysis/transient/" + key));
        return error.kind;
    };
    for (const char* key : {"method", "initial", "damping"}) {
        CHECK(refused(key, "Other") == ErrorKind::WrongType);
    }
    for (const char* key : {"duration", "step", "frequency1", "frequency2"}) {
        CHECK(refused(key, 0.0) == ErrorKind::Inconsistent);
        CHECK(refused(key, "inf") == ErrorKind::Inconsistent);
    }
    CHECK(refused("step", 1e-9) == ErrorKind::Inconsistent); // too many steps
    for (const char* key : {"newmarkBeta", "newmarkGamma", "alpha", "beta"}) {
        CHECK(refused(key, -1.0) == ErrorKind::Inconsistent);
        CHECK(refused(key, "nan") == ErrorKind::Inconsistent);
    }
    for (const char* key : {"ratio", "ratio1", "ratio2"}) {
        CHECK(refused(key, 1.0) == ErrorKind::Inconsistent);
        CHECK(refused(key, -0.1) == ErrorKind::Inconsistent);
    }
    CHECK(refused("outputEvery", 0) == ErrorKind::Inconsistent);
    CHECK(refused("outputEvery", 1.5) == ErrorKind::WrongType);
    CHECK(refused("modes", 0) == ErrorKind::Inconsistent);
    CHECK(refused("modes", core::kMaxFrequencies + 1) == ErrorKind::Inconsistent);
    CHECK(refused("groundMotion", 1) == ErrorKind::WrongType);
    CHECK(refused("groundAcceleration", Json::array({0.0, 1.0})) == ErrorKind::WrongType);
    CHECK(refused("groundAcceleration", Json::array({0.0, 1.0, "nan"})) == ErrorKind::Inconsistent);
    CHECK(refused("groundFunction", Json{{"kind", "Table"}}) == ErrorKind::Inconsistent);
}

TEST_CASE("REQ-034-17: options that only the analysis refuses still open",
          "[io][project][transient]")
{
    // Unstable constants and two equal frequencies: the message is the
    // analysis's, and the project can be saved and opened.
    setup::AnalysisSettings settings;
    settings.transient.newmarkBeta = 0.0;
    settings.transient.damping = setup::DampingChoice::TwoRatios;
    settings.transient.frequency2 = settings.transient.frequency1;
    settings.transient.duration = 1.0;
    settings.transient.step = 1.0 / static_cast<double>(core::kMaxTimeSteps);
    const auto opened = fem::io::readProject(
        fem::io::writeProject(projectOf({}, settings), "test", ProjectFormat::Text));
    CHECK(value(opened).document.analysis() == settings);
}

// --- The results ------------------------------------------------------------------------

TEST_CASE("REQ-034-17: a transient result goes to the project and back in both formats",
          "[io][project][transient]")
{
    const ProjectFormat format = GENERATE(ProjectFormat::Binary, ProjectFormat::Text);
    const Parts parts = GENERATE(Parts{.beam = true, .plane = false, .solid = false},
                                 Parts{.beam = true, .plane = true, .solid = false},
                                 Parts{.beam = false, .plane = false, .solid = true}, Parts{});
    CAPTURE(parts.beam, parts.plane, parts.solid);
    const Project project = projectWith(responseOf(parts, 4));
    const std::string file = fem::io::writeProject(project, "test", format);
    const auto opened = fem::io::readProject(file);
    const Project& read = value(opened);
    CHECK(read.results.at(0).result->settings == everyOption());
    checkTransient(transientOf(read), transientOf(project));
    // Nothing lost, nothing added: also the fields not looked at here.
    CHECK(fem::io::writeProject(read, "test", format) == file);
}

TEST_CASE("REQ-034-17: a field that is only in the first instant does not come back in another",
          "[io][project][transient]")
{
    core::TransientResult result = responseOf({}, 3);
    // As springs that are loaded at the start and let go after it, and a beam
    // of the first instant that the last one does not have.
    const std::size_t nodes = result.frames[0].state.displacements.size();
    result.frames[0].state.springForces.assign(nodes, Vector3d(1.0, 0.0, 0.0));
    result.frames[2].state.beams.at(1).reset();
    result.damping.ratio = 0.05;
    result.modes = 12;
    const Project project = projectWith(result);
    const std::string file = fem::io::writeProject(project, "test", ProjectFormat::Binary);
    const auto opened = fem::io::readProject(file);
    const core::TransientResult& read = transientOf(value(opened));
    checkTransient(read, result);
    CHECK(read.frames[0].state.springForces.size() == nodes);
    CHECK(read.frames[1].state.springForces.empty());
    CHECK(fem::io::writeProject(value(opened), "test", ProjectFormat::Binary) == file);
}

TEST_CASE("REQ-034-17: what does not change in time is written once", "[io][project][transient]")
{
    const bool plane = GENERATE(true, false);
    const std::string table = plane ? "planes" : "solids";
    const std::string group = plane ? "planeGroup" : "solidGroup";
    const Json tree = treeOf(projectWith(responseOf({.plane = plane, .solid = !plane}, 3)));
    const Json& frames = tree.at("results").at(0).at("transient").at("frames");
    CHECK_FALSE(frames.at(0).contains("same"));
    CHECK_FALSE(frames.at(0).contains("beamColumns"));
    for (const std::size_t i : {std::size_t{1}, std::size_t{2}}) {
        const Json& frame = frames.at(i);
        const std::vector<std::string> same = frame.at("same");
        for (const std::string& field :
             {table + "/offsets", group, std::string("beams/has"), std::string("beams/flags")}) {
            INFO(field);
            CHECK(std::ranges::find(same, field) != same.end());
        }
        CHECK_FALSE(frame.at("state").contains(group));
        CHECK_FALSE(frame.at("state").at(table).contains("offsets"));
        // Of 116 values of a beam: the forces, the displacements and the
        // loads, not the section, the axes or the length.
        CHECK(frame.at("beamColumns").size() < 58);
    }
}

TEST_CASE("REQ-034-17: a transient result without instants goes back", "[io][project][transient]")
{
    const core::Model model = modelOf({});
    const Project project = projectWith(core::TransientResult{}, model.mesh);
    const auto opened =
        fem::io::readProject(fem::io::writeProject(project, "test", ProjectFormat::Binary));
    const core::TransientResult& read = transientOf(value(opened));
    CHECK(read.frames.empty());
    CHECK(read.peak.node == -1);
}

TEST_CASE("REQ-034-17: a corrupted transient result is refused where it is",
          "[io][project][transient]")
{
    const Json good = treeOf(projectWith(responseOf({}, 3)));
    const std::string root = "/results/0/transient";
    const auto refused = [&](const std::string& path, const Json& bad) {
        INFO(path << " = " << bad.dump());
        Json tree = good;
        tree[Json::json_pointer(root + path)] = bad;
        const ProjectError error = errorOf(tree);
        // At the value, inside it, or at the array that has it.
        const std::string parent = root + path.substr(0, path.rfind('/'));
        CHECK((
            error.where.starts_with(root + path) ||
            (std::isdigit(static_cast<unsigned char>(path.back())) != 0 && error.where == parent)));
        return error.kind;
    };
    const Json none = Json::array();
    const Json three = Json::array({0, 0, 1});
    for (const Json& bad : {Json(-1.0), Json("nan"), Json("inf")}) {
        for (const char* path : {"/step", "/damping/alpha", "/damping/beta", "/damping/ratio",
                                 "/peak/time", "/frames/1/time"}) {
            CHECK(refused(path, bad) == ErrorKind::Inconsistent);
        }
    }
    CHECK(refused("/peak/value", "nan") == ErrorKind::Inconsistent);
    CHECK(refused("/peak/node", 1000) == ErrorKind::Inconsistent);
    CHECK(refused("/peak/node", -2) == ErrorKind::Inconsistent);
    CHECK(refused("/peak/direction", 3) == ErrorKind::Inconsistent);
    CHECK(refused("/steps", -1) == ErrorKind::Inconsistent);
    CHECK(refused("/steps", core::kMaxTimeSteps + 1) == ErrorKind::Inconsistent);
    CHECK(refused("/modes", core::kMaxFrequencies + 1) == ErrorKind::Inconsistent);
    CHECK(refused("/groundMotion", "no") == ErrorKind::WrongType);
    CHECK(refused("/frames", 3) == ErrorKind::WrongType);
    CHECK(refused("/frames/2/time", 0.1) == ErrorKind::Inconsistent); // as the one before
    CHECK(refused("/frames/1/velocities", none) == ErrorKind::Inconsistent);
    CHECK(refused("/frames/1/accelerations", three) == ErrorKind::Inconsistent);
    CHECK(refused("/frames/0/velocities/0", "nan") == ErrorKind::Inconsistent);
    CHECK(refused("/frames/1/state/displacements/1", "inf") == ErrorKind::Inconsistent);
    CHECK(refused("/frames/1/state/displacements", three) == ErrorKind::Inconsistent);
    CHECK(refused("/frames/1/state", 5) == ErrorKind::WrongType);
    CHECK(refused("/frames/1/state/beams", 5) != ErrorKind::MissingField);
    CHECK(refused("/frames/1/state/solids/stress", three) == ErrorKind::InvalidBlob);
    CHECK(refused("/frames/1/state/beams/values", three) == ErrorKind::InvalidBlob);

    // What is left out.
    CHECK(refused("/frames/1/same", 1) == ErrorKind::WrongType);
    for (const char* name : {"", "/", "nothing", "displacements", "beams/values", "beams/nothing",
                             "planeGroup/x", "a/b/c"}) {
        CHECK(refused("/frames/1/same/0", name) == ErrorKind::Inconsistent);
    }
    CHECK(refused("/frames/1/same/0", 7) == ErrorKind::WrongType);
    CHECK(refused("/frames/1/beamColumns/0", 116) == ErrorKind::Inconsistent);
    CHECK(refused("/frames/1/beamColumns/0", -1) == ErrorKind::Inconsistent);
    CHECK(refused("/frames/1/beamColumns/1", 0) == ErrorKind::Inconsistent); // not increasing

    const auto error = [&good](const auto& change) {
        Json tree = good;
        change(tree.at("results").at(0).at("transient"));
        return errorOf(tree);
    };
    // The first instant has nothing to take the rest from.
    CHECK(error([](Json& t) {
              t.at("frames").at(0)["same"] = Json::array({"solidGroup"});
          }).where == root + "/frames/0");
    CHECK(error([](Json& t) { t.at("frames").erase(0); }).where == root + "/frames/0");
    CHECK(error([](Json& t) { t.at("frames").at(1).erase("same"); }).kind ==
          ErrorKind::MissingField);
    CHECK(error([](Json& t) { t.at("frames").at(1).erase("beamColumns"); }).where ==
          root + "/frames/1/state/beams/values");
    for (const char* key :
         {"note", "step", "steps", "modes", "groundMotion", "damping", "peak", "frames"}) {
        INFO("without " << key);
        CHECK(error([key](Json& t) { t.erase(key); }).kind == ErrorKind::MissingField);
    }
    for (const char* key : {"time", "state", "velocities", "accelerations"}) {
        INFO("without " << key);
        CHECK(error([key](Json& t) { t.at("frames").at(1).erase(key); }).kind ==
              ErrorKind::MissingField);
    }
}
