// REQ-036-01, 07, 08 and NFR-036-02, 03: bars, shells and 3D elements in one
// model against solutions of beam theory.

// GCC 13 at -O2 warns that the std::vector of the inactive NodeIds or
// ElementIds alternative "may be used uninitialized" when a temporary holding
// a GroupRef is moved into the model: a false positive of its variant
// analysis.
#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC diagnostic ignored "-Wmaybe-uninitialized"
#endif

#include "beam_models.hpp"
#include "solid_models.hpp"

#include <fem/core/modal_analysis.hpp>
#include <fem/core/static_analysis.hpp>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <Eigen/Core>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <numbers>
#include <string>
#include <string_view>
#include <vector>

using Catch::Approx;
using fem::core::DofType;
using fem::core::ElementKind;
using fem::core::ExternalId;
using fem::core::GroupRef;
using fem::core::Model;
using fem::core::NodeIds;
using fem::core::test::Box;
using fem::core::test::brick;
using fem::core::test::solve;
using Vec = Eigen::Vector3d;

namespace {

constexpr double kYoung = 2.0e8;

int addNode(Box& box, const Vec& x)
{
    box.mesh.nodes.push_back(x);
    return static_cast<int>(box.mesh.nodes.size()) - 1;
}

fem::core::Section rectangle(double b, double h) // b along the local y, h along z
{
    fem::core::Section section{.name = "S", .area = b * h};
    section.inertiaY = b * h * h * h / 12.0;
    section.inertiaZ = h * b * b * b / 12.0;
    section.torsionConstant = 0.1406; // of the unit square
    return section;
}

std::size_t errorsWith(const Model& model, std::string_view text)
{
    const auto issues = fem::core::validate(model);
    return static_cast<std::size_t>(std::ranges::count_if(issues, [&](const auto& issue) {
        return !issue.warning && issue.message.find(text) != std::string::npos;
    }));
}

void holdStart(Model& model, const Box& box)
{
    for (const DofType dof : {DofType::U, DofType::V, DofType::W}) {
        fem::core::test::restrain(model, box.sideNodes(5), dof);
    }
}

// A cantilever of length 10 and section 1 x 1 along x: 3D elements up to 5,
// one beam from there on, on its own node.
struct HalfBeam
{
    Box box;
    int tip = 0;
    Model model;

    explicit HalfBeam(int across)
        : box(brick(10, across, across, 5.0, 1.0, 1.0, Vec(0.0, -0.5, -0.5)))
    {
        const int joint = addNode(box, Vec(5.0, 0.0, 0.0));
        tip = addNode(box, Vec(10.0, 0.0, 0.0));
        box.mesh.lines.push_back({joint, tip});
        model = fem::core::test::solidModel(fem::core::test::buildMesh(box.mesh), kYoung, 0.0);
        model.materials[0].density = 7.85;
        model.sections.push_back(rectangle(1.0, 1.0));
        model.assignments.push_back({.elements = GroupRef{"bars"},
                                     .kind = ElementKind::Beam3D,
                                     .material = "Steel",
                                     .section = "S"});
        model.solidConnections.push_back({.nodes = {}, .all = true});
        holdStart(model, box);
    }
};

} // namespace

TEST_CASE("NFR-036-02: a cantilever, half 3D elements and half beam", "[mixed][static]")
{
    const double inertia = 1.0 / 12.0;
    for (const int across : {1, 2, 3, 8}) {
        INFO(across << " elements across");
        HalfBeam half(across);
        half.model.nodalForces.push_back({.nodes = NodeIds{{half.box.mesh.nodeId(half.tip)}},
                                          .force = Vec(1000.0, 100.0, -100.0),
                                          .moment = Vec(50.0, 0.0, 0.0)});
        const auto result = solve(half.model);
        const auto tip = static_cast<std::size_t>(half.tip);
        const double bent = 100.0 * 1000.0 / (3.0 * kYoung * inertia);
        CHECK(result.displacements[tip].z() == Approx(-bent).epsilon(0.02));
        CHECK(result.displacements[tip].y() == Approx(bent).epsilon(0.02));
        CHECK(result.displacements[tip].x() == Approx(1000.0 * 10.0 / kYoung).epsilon(0.02));
        CHECK(result.rotations[tip].y() == Approx(100.0 * 50.0 / (kYoung * inertia)).epsilon(0.02));
        if (across >= 3) { // the torsion of the 3D elements needs a finer section
            const double twist = 50.0 * 10.0 / (kYoung / 2.0 * 0.1406);
            CHECK(result.rotations[tip].x() == Approx(twist).epsilon(0.05));
        }
        // The beam receives the statics at the joint.
        const auto& beam = fem::core::test::beamOf(result, 0);
        CHECK(std::abs(beam.at(0.0).forces.my) == Approx(500.0));
    }
}

TEST_CASE("NFR-036-02: a cantilever, half 3D elements and half shell", "[mixed][static]")
{
    // Section 1 x 0.5; the meshes do not match across the width.
    for (const int deep : {1, 2, 5}) {
        INFO(deep << " elements through the thickness");
        Box box = brick(12, 2, deep, 5.0, 1.0, 0.5, Vec(0.0, 0.0, -0.25));
        std::vector<int> nodes;
        constexpr int kAlong = 10;
        constexpr int kAcross = 3;
        for (int j = 0; j <= kAcross; ++j) {
            for (int i = 0; i <= kAlong; ++i) {
                nodes.push_back(addNode(box, Vec(5.0 + 5.0 * i / kAlong, 1.0 * j / kAcross, 0.0)));
            }
        }
        for (int j = 0; j < kAcross; ++j) {
            for (int i = 0; i < kAlong; ++i) {
                const auto a =
                    (static_cast<std::size_t>(j) * static_cast<std::size_t>(kAlong + 1)) +
                    static_cast<std::size_t>(i);
                box.mesh.quads.push_back(
                    {nodes[a], nodes[a + 1], nodes[a + kAlong + 2], nodes[a + kAlong + 1]});
            }
        }
        Model model =
            fem::core::test::solidModel(fem::core::test::buildMesh(box.mesh), kYoung, 0.0);
        model.shellAssignments.push_back(
            {.elements = GroupRef{"faces"}, .material = "Steel", .thickness = 0.5});
        model.solidConnections.push_back({.nodes = {}, .all = true});
        holdStart(model, box);
        fem::core::ShellEdgeLoad load{.sides = {}, .force = Vec(1000.0, 0.0, -100.0)};
        for (std::size_t j = 0; j < kAcross; ++j) {
            load.sides.push_back(
                {.element = box.mesh.quadId((j * kAlong) + kAlong - 1), .side = 1});
        }
        model.shellEdgeLoads.push_back(load);
        const auto result = solve(model);
        const double inertia = 0.5 * 0.5 * 0.5 / 12.0;
        const auto tip = static_cast<std::size_t>(nodes.back());
        const double bent = 100.0 * 1000.0 / (3.0 * kYoung * inertia);
        CHECK(result.displacements[tip].z() == Approx(-bent).epsilon(0.02));
        CHECK(result.displacements[tip].x() ==
              Approx(1000.0 * 10.0 / (kYoung * 0.5)).epsilon(0.02));
    }
}

TEST_CASE("REQ-036-01: the first frequencies of a cantilever, half 3D and half beam",
          "[mixed][modal]")
{
    HalfBeam half(2);
    // The beam in short pieces, for its consistent mass.
    half.box.mesh.lines.clear();
    int last = half.tip - 1;
    for (int i = 1; i <= 5; ++i) {
        const int next = i == 5 ? half.tip : addNode(half.box, Vec(5.0 + i, 0.0, 0.0));
        half.box.mesh.lines.push_back({last, next});
        last = next;
    }
    half.model.mesh = fem::core::test::buildMesh(half.box.mesh);
    const auto result = fem::core::runModal(half.model, {.count = 2});
    if (!result) {
        FAIL(result.error().message);
    }
    CHECK(result->mass == Approx(7.85 * 10.0));
    const double beta = 1.8751041;
    const double exact =
        beta * beta / (2.0 * std::numbers::pi * 100.0) * std::sqrt(kYoung / (12.0 * 7.85));
    CHECK(result->modes[0].frequency == Approx(exact).epsilon(0.02));
    CHECK(result->modes[1].frequency == Approx(exact).epsilon(0.02));
}

namespace {

// A flange 1 wide and 0.1 thick along x with a rib 0.1 x 0.3 below it.
struct Tee
{
    static constexpr int kAlong = 20;
    static constexpr int kAcross = 4;
    static constexpr double kLength = 10.0;
    Box box{};
    Model model;

    [[nodiscard]] static int node(int i, int j) { return (j * (kAlong + 1)) + i; }

    Tee()
    {
        for (int j = 0; j <= kAcross; ++j) {
            for (int i = 0; i <= kAlong; ++i) {
                (void)addNode(box, Vec(kLength * i / kAlong, 1.0 * j / kAcross - 0.5, 0.0));
            }
        }
        for (int j = 0; j < kAcross; ++j) {
            for (int i = 0; i < kAlong; ++i) {
                box.mesh.quads.push_back(
                    {node(i, j), node(i + 1, j), node(i + 1, j + 1), node(i, j + 1)});
            }
        }
        for (int i = 0; i < kAlong; ++i) {
            box.mesh.lines.push_back({node(i, 2), node(i + 1, 2)});
        }
        model.mesh = fem::core::test::buildMesh(box.mesh);
        model.materials.push_back(fem::core::test::elastic("Steel", kYoung, 0.0));
        fem::core::Section rib = rectangle(0.3, 0.1); // the local y is vertical
        rib.torsionConstant = 1e-4;
        model.sections.push_back(rib);
        model.assignments.push_back({.elements = GroupRef{"bars"},
                                     .kind = ElementKind::Beam3D,
                                     .material = "Steel",
                                     .section = "S"});
        model.shellAssignments.push_back(
            {.elements = GroupRef{"faces"}, .material = "Steel", .thickness = 0.1});
    }
    [[nodiscard]] double tip()
    {
        std::vector<ExternalId> start;
        for (int j = 0; j <= kAcross; ++j) {
            start.push_back(box.mesh.nodeId(node(0, j)));
        }
        for (const DofType dof :
             {DofType::U, DofType::V, DofType::W, DofType::RX, DofType::RY, DofType::RZ}) {
            fem::core::test::restrain(model, start, dof);
        }
        model.nodalForces.push_back(
            {.nodes = NodeIds{{box.mesh.nodeId(node(kAlong, 2))}}, .force = Vec(0.0, 0.0, -1.0)});
        return -solve(model).displacements[static_cast<std::size_t>(node(kAlong, 2))].z();
    }
};

} // namespace

TEST_CASE("NFR-036-03: a rib below a shell works as a T section", "[mixed][offset]")
{
    // Flange 1 x 0.1 at 0, rib 0.1 x 0.3 at -0.2.
    const double flange = 0.1;
    const double rib = 0.03;
    const double centroid = -0.2 * rib / (flange + rib);
    const double inertia = 0.001 / 12.0 + flange * centroid * centroid + 0.1 * 0.027 / 12.0 +
                           rib * (-0.2 - centroid) * (-0.2 - centroid);
    const double exact = 1000.0 / (3.0 * kYoung * inertia);
    SECTION("along the normal")
    {
        Tee tee;
        tee.model.rigidOffsets.push_back({.elements = GroupRef{"bars"}, .alongNormal = -0.2});
        CHECK(tee.tip() == Approx(exact).epsilon(0.02));
    }
    SECTION("the normal turns with the assignment")
    {
        Tee tee;
        tee.model.shellAssignments[0].flip = true;
        tee.model.rigidOffsets.push_back({.elements = GroupRef{"bars"}, .alongNormal = 0.2});
        CHECK(tee.tip() == Approx(exact).epsilon(0.02));
    }
    SECTION("added to a global offset")
    {
        Tee tee;
        tee.model.rigidOffsets.push_back({.elements = GroupRef{"bars"},
                                          .start = Vec(0.0, 0.0, -0.05),
                                          .end = Vec(0.0, 0.0, -0.05),
                                          .alongNormal = -0.15});
        CHECK(tee.tip() == Approx(exact).epsilon(0.02));
    }
    SECTION("without it the two only add their own stiffness")
    {
        Tee tee;
        const double apart = 1000.0 / (3.0 * kYoung * (0.001 / 12.0 + 0.1 * 0.027 / 12.0));
        CHECK(tee.tip() == Approx(apart).epsilon(0.02));
    }
}

TEST_CASE("REQ-036-07: an offset along the normal needs a shell and a straight 3D beam",
          "[mixed][validation]")
{
    Tee tee;
    tee.model.rigidOffsets.push_back({.elements = GroupRef{"bars"}, .alongNormal = -0.2});
    CHECK(errorsWith(tee.model, "") == 0);
    tee.model.assignments[0].kind = ElementKind::Beam2D;
    CHECK(errorsWith(tee.model, "only straight 3D beams") == 1);

    HalfBeam half(1);
    half.model.rigidOffsets.push_back({.elements = GroupRef{"bars"}, .alongNormal = -0.2});
    CHECK(errorsWith(half.model, "is on no shell") == 1);
}

TEST_CASE("REQ-036-06: a model whose bars only touch the solids says what is missing",
          "[mixed][static]")
{
    HalfBeam half(1);
    half.model.solidConnections.clear();
    half.model.nodalForces.push_back(
        {.nodes = NodeIds{{half.box.mesh.nodeId(half.tip)}}, .force = Vec(0.0, 0.0, -1.0)});
    const auto result = fem::core::runLinearStatic(half.model);
    REQUIRE_FALSE(result);
    CHECK(result.error().message.find("connection to solids") != std::string::npos);
}

TEST_CASE("REQ-036-01: the automatic solver always gives an answer", "[mixed][static]")
{
    Box box = brick(12, 12, 12, 1.0, 1.0, 1.0);
    const int foot = addNode(box, Vec(0.5, 0.5, 1.0));
    const int head = addNode(box, Vec(0.5, 0.5, 3.0));
    box.mesh.lines.push_back({foot, head});
    Model model = fem::core::test::solidModel(fem::core::test::buildMesh(box.mesh), kYoung, 0.3);
    for (const DofType dof : {DofType::U, DofType::V, DofType::W}) {
        fem::core::test::restrain(model, box.sideNodes(0), dof);
    }
    model.nodalForces.push_back(
        {.nodes = NodeIds{{box.mesh.nodeId(box.node(6, 6, 12))}}, .force = Vec(1.0, 2.0, 3.0)});
    SECTION("3D elements only: the direct solver when the iterative one does not converge")
    {
        model.inactive.ids = {box.mesh.lineId(0)};
        const auto usual = fem::core::runLinearStatic(model, {.directOperations = 0.0}).value();
        CHECK(usual.solver.dofs > fem::core::kIterativeThreshold);
        CHECK(usual.solver.iterative);
        const auto rescued =
            fem::core::runLinearStatic(model, {.maxIterations = 2, .directOperations = 0.0});
        REQUIRE(rescued);
        CHECK_FALSE(rescued->solver.iterative);
        CHECK(rescued->solver.residual < 1e-10);
        // Asked for by name, it says that it did not converge.
        CHECK_FALSE(fem::core::runLinearStatic(
            model, {.solver = fem::core::SolverKind::Iterative, .maxIterations = 2}));
    }
    SECTION("with a beam: always the direct one")
    {
        fem::core::Section section = rectangle(0.2, 0.2);
        section.torsionConstant = 2e-4;
        model.sections.push_back(section);
        model.assignments.push_back({.elements = GroupRef{"bars"},
                                     .kind = ElementKind::Beam3D,
                                     .material = "Steel",
                                     .section = "S"});
        model.solidConnections.push_back({.nodes = {}, .all = true});
        const auto result = solve(model);
        CHECK(result.solver.dofs > fem::core::kIterativeThreshold);
        CHECK_FALSE(result.solver.iterative);
    }
}
