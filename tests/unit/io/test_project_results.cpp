// Feature 014 (T07): the results in the project file (REQ-014-02, 03, 07;
// design §5.3). The beams are evaluated before and after, in bits.

#include "checked.hpp"
#include "frame_document.hpp"
#include "json_codec.hpp"
#include "project_results.hpp"
#include "tree_text.hpp"

#include <fem/core/beam_iso.hpp>
#include <fem/core/beam_result.hpp>
#include <fem/core/mesh_builder.hpp>
#include <fem/core/model.hpp>
#include <fem/core/stability_analysis.hpp>
#include <fem/core/static_analysis.hpp>
#include <fem/setup/analysis.hpp>
#include <fem/setup/editing.hpp>

#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>

#include <Eigen/Core>
#include <bit>
#include <cmath>
#include <cstdint>
#include <memory>
#include <numbers>
#include <set>
#include <span>
#include <string>
#include <variant>
#include <vector>

using fem::io::detail::CodecError;
using fem::io::detail::Json;
using fem::io::detail::JsonReader;
using fem::io::detail::readResult;
using fem::io::detail::SavedMesh;
using fem::io::detail::writeBlob;
using fem::io::detail::writeResult;
namespace core = fem::core;
namespace setup = fem::setup;
namespace ft = fem::setup::test;
using Eigen::Vector3d;

using fem::io::test::checked;

namespace {

bool sameBits(double a, double b)
{
    return std::bit_cast<std::uint64_t>(a) == std::bit_cast<std::uint64_t>(b);
}

bool sameBits(const Vector3d& a, const Vector3d& b)
{
    return sameBits(a.x(), b.x()) && sameBits(a.y(), b.y()) && sameBits(a.z(), b.z());
}

bool sameBits(const core::BeamPoint& a, const core::BeamPoint& b)
{
    const auto& f = a.forces;
    const auto& g = b.forces;
    return sameBits(f.n, g.n) && sameBits(f.vy, g.vy) && sameBits(f.vz, g.vz) &&
           sameBits(f.t, g.t) && sameBits(f.my, g.my) && sameBits(f.mz, g.mz) &&
           sameBits(f.b, g.b) && sameBits(f.tsv, g.tsv) && sameBits(f.tw, g.tw) &&
           sameBits(a.displacement, b.displacement) && sameBits(a.rotation, b.rotation) &&
           sameBits(a.warping, b.warping);
}

bool sameBits(const std::vector<Vector3d>& a, const std::vector<Vector3d>& b)
{
    if (a.size() != b.size()) {
        return false;
    }
    for (std::size_t i = 0; i < a.size(); ++i) {
        if (!sameBits(a[i], b[i])) {
            return false;
        }
    }
    return true;
}

bool sameBits(const std::vector<double>& a, const std::vector<double>& b)
{
    if (a.size() != b.size()) {
        return false;
    }
    for (std::size_t i = 0; i < a.size(); ++i) {
        if (!sameBits(a[i], b[i])) {
            return false;
        }
    }
    return true;
}

using fem::io::test::throughText;

// Every beam at 9 points, on both sides of the concentrated loads and the
// junctions, and where it is.
void checkBeams(const std::vector<std::optional<core::BeamResult>>& after,
                const std::vector<std::optional<core::BeamResult>>& before)
{
    REQUIRE(after.size() == before.size());
    int compared = 0;
    for (std::size_t e = 0; e < before.size(); ++e) {
        REQUIRE(after[e].has_value() == before[e].has_value());
        if (!before[e] || !after[e]) {
            continue;
        }
        const core::BeamResult& a = *after[e];
        const core::BeamResult& b = *before[e];
        REQUIRE(sameBits(a.length(), b.length()));
        std::vector<double> xs;
        for (int k = 0; k <= 8; ++k) {
            xs.push_back(b.length() * k / 8.0);
        }
        for (const auto& point : b.concentrated()) {
            xs.push_back(point.at);
        }
        for (const double junction : b.junctions()) {
            xs.push_back(junction);
        }
        for (const double x : xs) {
            for (const core::Side side : {core::Side::Before, core::Side::After}) {
                CHECK(sameBits(a.at(x, side), b.at(x, side)));
            }
            const core::BeamPlacement pa = a.placementAt(x);
            const core::BeamPlacement pb = b.placementAt(x);
            CHECK(sameBits(pa.position, pb.position));
            CHECK((pa.axes.array() == pb.axes.array()).all());
        }
        ++compared;
    }
    CHECK(compared > 0);
}

void checkStatic(const core::StaticResult& after, const core::StaticResult& before)
{
    CHECK(sameBits(after.displacements, before.displacements));
    CHECK(sameBits(after.reactions, before.reactions));
    CHECK(sameBits(after.rotations, before.rotations));
    CHECK(sameBits(after.reactionMoments, before.reactionMoments));
    CHECK(sameBits(after.warping, before.warping));
    CHECK(sameBits(after.reactionBimoments, before.reactionBimoments));
    CHECK(sameBits(after.axialForce, before.axialForce));
    CHECK(sameBits(after.strain, before.strain));
    CHECK(sameBits(after.stress, before.stress));
    CHECK(sameBits(after.appliedForce, before.appliedForce));
    CHECK(after.mesh == before.mesh);
    checkBeams(after.beams, before.beams);
}

// Written, read back on the same mesh and written again.
setup::AnalysisResult roundTrip(const setup::AnalysisResult& result, Json* text = nullptr)
{
    const std::vector<SavedMesh> meshes{{.mesh = result.mesh, .map = nullptr}};
    const Json written = throughText(writeResult(result, 0));
    auto read = readResult(JsonReader(written), meshes);
    REQUIRE(read.has_value());
    CHECK(read->mesh == result.mesh);
    CHECK(read->item == result.item);
    CHECK(read->settings == result.settings);
    CHECK(read->supported == result.supported);
    REQUIRE(read->warnings.size() == result.warnings.size());
    CHECK(throughText(writeResult(*read, 0)).dump() == written.dump());

    // The tree with its binary blobs, as the binary format keeps it.
    const Json tree = writeResult(result, 0);
    const auto fromTree = readResult(JsonReader(tree), meshes);
    REQUIRE(fromTree.has_value());
    CHECK(writeResult(*fromTree, 0) == tree);
    if (text != nullptr) {
        *text = written;
    }
    return std::move(*read);
}

// The 2 x 2 frame of 010 with span loads on the beams.
struct LoadedFrame
{
    ft::Frame frame;
    ft::Setup setup;
    setup::MeshContext mesh;
};

void prepareFrame(LoadedFrame& p)
{
    ft::drawFrame(p.frame);
    ft::prepare(p.setup, p.frame);
    setup::Document& d = p.setup.document;
    const std::vector<fem::geom::EntityId> beams(p.frame.bars.begin() + 6, p.frame.bars.end());
    core::DistributedLoad distributed;
    distributed.startValue = Vector3d(0.0, -12.0, 0.0);
    distributed.endValue = Vector3d(0.0, -4.0, 0.0);
    distributed.from = {.value = 0.25, .fraction = true};
    ft::added(d, setup::addItem(d, setup::LoadItem{.id = {},
                                                   .loadCase = p.setup.loadCase,
                                                   .targets = ft::entities(beams),
                                                   .action = distributed}));
    core::ConcentratedLoad concentrated;
    concentrated.force = Vector3d(0.0, -30.0, 0.0);
    concentrated.at = {.value = 0.4, .fraction = true};
    ft::added(d, setup::addItem(d, setup::LoadItem{.id = {},
                                                   .loadCase = p.setup.loadCase,
                                                   .targets = ft::entities(beams),
                                                   .action = concentrated}));
    p.mesh = ft::meshOf(p.frame.drawing);
}

setup::AnalysisResult run(const LoadedFrame& p, setup::ItemId item)
{
    const setup::CaseOutcome outcome =
        setup::runCase(p.setup.document, p.frame.drawing, p.mesh, item, {});
    return checked(outcome.result);
}

// A quarter-circle Line3 beam fixed at one end, with span loads, analysed
// with `formulation`.
setup::AnalysisResult curvedBeam(core::CurvedFormulation formulation)
{
    constexpr double kRadius = 3.0;
    core::MeshBuilder builder;
    const double half = std::numbers::pi / 4.0;
    REQUIRE(builder.addNode(1, Vector3d(kRadius, 0, 0)).has_value());
    REQUIRE(builder.addNode(2, Vector3d(0, kRadius, 0)).has_value());
    REQUIRE(builder.addNode(3, Vector3d(kRadius * std::cos(half), kRadius * std::sin(half), 0))
                .has_value());
    const std::vector<core::ExternalId> nodes{1, 2, 3};
    REQUIRE(builder.addElement(core::ElementType::Line3, 1, nodes).has_value());
    auto built = builder.build();
    REQUIRE(built.has_value());

    core::Model model;
    model.mesh = std::make_shared<const core::Mesh>(std::move(*built));
    model.materials.push_back({.name = "steel",
                               .youngsModulus = 2.0e11,
                               .poissonsRatio = 0.3,
                               .density = {},
                               .thermalExpansion = {},
                               .conductivity = {},
                               .specificHeat = {}});
    core::Section section{.name = "S", .area = 1.0e-2};
    section.inertiaY = 2.0e-5;
    section.inertiaZ = 8.0e-5;
    section.torsionConstant = 3.0e-5;
    section.shearAreaY = 8.0e-3;
    section.shearAreaZ = 8.0e-3;
    model.sections.push_back(section);
    core::Assignment assignment;
    assignment.elements = core::ElementIds{{1}};
    assignment.kind = core::ElementKind::Beam3D;
    assignment.material = "steel";
    assignment.section = "S";
    assignment.curved = formulation;
    model.assignments.push_back(assignment);
    for (const core::DofType dof : {core::DofType::U, core::DofType::V, core::DofType::W,
                                    core::DofType::RX, core::DofType::RY, core::DofType::RZ}) {
        model.restraints.push_back({.nodes = core::NodeIds{{1}}, .dof = dof, .value = 0.0});
    }
    core::DistributedLoad distributed;
    distributed.elements = core::ElementIds{{1}};
    distributed.startValue = Vector3d(0, 0, -2.0e3);
    distributed.endValue = Vector3d(0, 0, -1.0e3);
    model.distributedLoads.push_back(distributed);
    core::ConcentratedLoad concentrated;
    concentrated.elements = core::ElementIds{{1}};
    concentrated.axes = core::Axes::Local;
    concentrated.force = Vector3d(0, 1.0e3, -5.0e2);
    concentrated.at = {.value = 0.3, .fraction = true};
    model.concentratedLoads.push_back(concentrated);
    model.nodalForces.push_back(
        {.nodes = core::NodeIds{{2}}, .force = Vector3d(1.0e3, 0, 0), .moment = {}, .bimoment = 0});
    auto solved = core::runLinearStatic(model);
    REQUIRE(solved.has_value());

    setup::AnalysisResult result;
    result.item = setup::ItemId{5};
    result.mesh = model.mesh;
    result.data = std::move(*solved);
    result.supported = {0};
    result.warnings.push_back({.severity = setup::Severity::Warning,
                               .kind = setup::IssueKind::Core,
                               .item = setup::ItemId{3},
                               .detail = "a warning"});
    return result;
}

} // namespace

TEST_CASE("a static result of the frame goes back in bits", "[io][project]")
{
    LoadedFrame p;
    prepareFrame(p);
    const setup::AnalysisResult result = run(p, p.setup.loadCase);
    const auto& before = std::get<core::StaticResult>(result.data);
    bool hasPoints = false;
    for (const auto& beam : before.beams) {
        hasPoints = hasPoints || (beam && !beam->concentrated().empty());
    }
    REQUIRE(hasPoints);

    const setup::AnalysisResult read = roundTrip(result);
    checkStatic(std::get<core::StaticResult>(read.data), before);
}

TEST_CASE("a second-order combination goes back in bits", "[io][project]")
{
    LoadedFrame p;
    prepareFrame(p);
    setup::Document& d = p.setup.document;
    d.apply(setup::changeAnalysis(d, {.type = setup::AnalysisType::SecondOrder,
                                      .tolerance = 1e-9,
                                      .maxIterations = 40,
                                      .modes = 1}));
    const setup::ItemId combination = ft::added(
        d, setup::addItem(d, setup::Combination{
                                 .id = {}, .name = "ULS", .terms = {{p.setup.loadCase, 1.35}}}));
    const setup::AnalysisResult result = run(p, combination);
    const auto& before = std::get<core::SecondOrderResult>(result.data);

    Json text;
    const setup::AnalysisResult read = roundTrip(result, &text);
    const auto& after = std::get<core::SecondOrderResult>(read.data);
    CHECK(after.iterations == before.iterations);
    CHECK(sameBits(after.change, before.change));
    checkStatic(after.result, before.result);

    // Each reference state once.
    std::set<const core::ReferenceProfile*> profiles;
    for (const auto& beam : before.result.beams) {
        if (beam && beam->data().beam.reference) {
            profiles.insert(beam->data().beam.reference.get());
        }
    }
    REQUIRE_FALSE(profiles.empty());
    CHECK(text.at("references").at("count").size() == profiles.size());
}

TEST_CASE("a buckling result keeps its modes and shared states", "[io][project]")
{
    LoadedFrame p;
    prepareFrame(p);
    setup::Document& d = p.setup.document;
    d.apply(setup::changeAnalysis(d, {.type = setup::AnalysisType::Buckling,
                                      .tolerance = 1e-8,
                                      .maxIterations = 50,
                                      .modes = 3}));
    const setup::AnalysisResult result = run(p, p.setup.loadCase);
    const auto& before = std::get<core::BucklingResult>(result.data);
    REQUIRE(before.modes.size() == 3);

    Json text;
    const setup::AnalysisResult read = roundTrip(result, &text);
    const auto& after = std::get<core::BucklingResult>(read.data);
    CHECK(after.note == before.note);
    REQUIRE(after.modes.size() == before.modes.size());
    std::set<const core::ReferenceProfile*> profiles;
    for (std::size_t m = 0; m < before.modes.size(); ++m) {
        CHECK(sameBits(after.modes[m].factor, before.modes[m].factor));
        CHECK(sameBits(after.modes[m].displacements, before.modes[m].displacements));
        CHECK(sameBits(after.modes[m].rotations, before.modes[m].rotations));
        CHECK(sameBits(after.modes[m].warping, before.modes[m].warping));
        checkBeams(after.modes[m].beams, before.modes[m].beams);
        for (std::size_t e = 0; e < before.modes[m].beams.size(); ++e) {
            const auto& beam = before.modes[m].beams[e];
            if (beam && beam->data().beam.reference) {
                profiles.insert(beam->data().beam.reference.get());
            }
            // Shared before, shared after.
            const auto& first = after.modes[0].beams[e];
            const auto& other = after.modes[m].beams[e];
            const auto& firstBefore = before.modes[0].beams[e];
            if (first && other && firstBefore && beam) {
                CHECK((first->data().beam.reference == other->data().beam.reference) ==
                      (firstBefore->data().beam.reference == beam->data().beam.reference));
            }
        }
    }
    CHECK(text.at("references").at("count").size() == profiles.size());
}

TEST_CASE("curved beams go back in bits, exact and isoparametric", "[io][project]")
{
    const auto formulation =
        GENERATE(core::CurvedFormulation::Arc, core::CurvedFormulation::Isoparametric);
    const setup::AnalysisResult result = curvedBeam(formulation);
    const auto& before = std::get<core::StaticResult>(result.data);
    REQUIRE(before.beams.size() == 1);
    const auto& beam = before.beams[0];
    REQUIRE(beam.has_value());
    if (!beam) {
        return;
    }
    const auto& data = beam->data();
    if (formulation == core::CurvedFormulation::Arc) {
        CHECK(data.exact);
        CHECK_FALSE(data.loads.fixedPieces.empty());
    } else {
        REQUIRE(data.iso != nullptr);
        CHECK(data.isoNodes.count == 3);
        CHECK_FALSE(data.iso->loads.distributed.empty());
        CHECK_FALSE(data.iso->loads.concentrated.empty());
    }

    const setup::AnalysisResult read = roundTrip(result);
    checkStatic(std::get<core::StaticResult>(read.data), before);
    REQUIRE(read.warnings.size() == 1);
    CHECK(read.warnings[0].item == setup::ItemId{3});
    CHECK(read.warnings[0].kind == setup::IssueKind::Core);
    CHECK(read.warnings[0].detail == "a warning");
}

TEST_CASE("a result that does not fit its mesh is refused", "[io][project]")
{
    const setup::AnalysisResult result = curvedBeam(core::CurvedFormulation::Arc);
    const std::vector<SavedMesh> meshes{{.mesh = result.mesh, .map = nullptr}};
    const Json good = writeResult(result, 0);
    const auto readError = [&meshes](const Json& bad) {
        const auto read = readResult(JsonReader(bad), meshes);
        REQUIRE_FALSE(read.has_value());
        return read.error();
    };

    SECTION("more nodes than its mesh")
    {
        Json bad = good;
        std::vector<double> values(std::size_t{3} * 4, 0.0); // 4 nodes, the mesh has 3
        bad["static"]["displacements"] = writeBlob<double>(values);
        const CodecError error = readError(bad);
        CHECK(error.kind == CodecError::Kind::Inconsistent);
        CHECK(error.where == "/static/displacements");
    }
    SECTION("a mesh that is not in the file")
    {
        Json bad = good;
        bad["mesh"] = 1;
        const CodecError error = readError(bad);
        CHECK(error.kind == CodecError::Kind::Inconsistent);
        CHECK(error.where == "/mesh");
    }
    SECTION("a supported node outside the mesh")
    {
        Json bad = good;
        bad["supported"] = writeBlob<std::int32_t>(std::vector<std::int32_t>{3});
        const CodecError error = readError(bad);
        CHECK(error.kind == CodecError::Kind::Inconsistent);
        CHECK(error.where == "/supported");
    }
    SECTION("a reference state that is not in the table")
    {
        Json bad = good;
        bad["static"]["beams"]["reference"] = writeBlob<std::int32_t>(std::vector<std::int32_t>{0});
        const CodecError error = readError(bad);
        CHECK(error.kind == CodecError::Kind::Inconsistent);
        CHECK(error.where == "/static/beams/reference");
    }
    SECTION("two kinds of result")
    {
        Json bad = good;
        bad["buckling"] = Json::object();
        const CodecError error = readError(bad);
        CHECK(error.kind == CodecError::Kind::WrongType);
        CHECK(error.where.empty());
    }
    SECTION("an unknown warning")
    {
        Json bad = good;
        bad["warnings"][0]["kind"] = "Gremlins";
        const CodecError error = readError(bad);
        CHECK(error.kind == CodecError::Kind::WrongType);
        CHECK(error.where == "/warnings/0/kind");
    }
}
