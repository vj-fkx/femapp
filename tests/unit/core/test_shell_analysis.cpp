// REQ-035-03 to 05, 07, 08, 10, 11 and NFR-035-06: shells in the model, its
// validation, the analyses and the fields of their results.

// GCC 13 at -O2 warns that the std::vector of the inactive NodeIds or
// ElementIds alternative "may be used uninitialized" when a temporary holding
// a GroupRef is moved into the model: a false positive of its variant
// analysis.
#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC diagnostic ignored "-Wmaybe-uninitialized"
#endif

#include "plane_models.hpp"

#include <fem/core/modal_analysis.hpp>
#include <fem/core/plane_fields.hpp>
#include <fem/core/shell.hpp>
#include <fem/core/stability_analysis.hpp>
#include <fem/core/static_analysis.hpp>
#include <fem/core/transient_analysis.hpp>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <numbers>
#include <string>
#include <string_view>
#include <vector>

using Catch::Approx;
using fem::core::Averaging;
using fem::core::DofType;
using fem::core::ElementIndex;
using fem::core::ExternalId;
using fem::core::Model;
using fem::core::NodeIndex;
using fem::core::PlaneCorners;
using fem::core::PlaneField;
using fem::core::ResultQuantity;
using fem::core::ShellSide;
using fem::core::ShellTensor;
using fem::core::StaticResult;
using fem::core::test::checked;
using fem::core::test::PlaneMesh;

namespace {

constexpr double kYoung = 2.0e8;
constexpr double kNu = 0.3;
constexpr double kThickness = 0.1;

// A plate of nx x ny Quad4 over lx x ly in the XY plane.
PlaneMesh plateMesh(int nx, int ny, double lx, double ly)
{
    PlaneMesh mesh;
    for (int j = 0; j <= ny; ++j) {
        for (int i = 0; i <= nx; ++i) {
            mesh.nodes.emplace_back(lx * i / nx, ly * j / ny, 0.0);
        }
    }
    for (int j = 0; j < ny; ++j) {
        for (int i = 0; i < nx; ++i) {
            const int a = (j * (nx + 1)) + i;
            mesh.quads.push_back({a, a + 1, a + nx + 2, a + nx + 1});
        }
    }
    return mesh;
}

Model shellModel(const PlaneMesh& mesh)
{
    Model model;
    model.mesh = fem::core::test::buildMesh(mesh);
    model.materials.push_back({.name = "steel",
                               .youngsModulus = kYoung,
                               .poissonsRatio = kNu,
                               .density = 7.85,
                               .thermalExpansion = 1.2e-5});
    model.shellAssignments.push_back(
        {.elements = fem::core::GroupRef{"plate"}, .material = "steel", .thickness = kThickness});
    return model;
}

std::vector<ExternalId> nodesWhere(const PlaneMesh& mesh, const auto& condition)
{
    std::vector<ExternalId> ids;
    for (std::size_t n = 0; n < mesh.nodes.size(); ++n) {
        if (condition(mesh.nodes[n])) {
            ids.push_back(mesh.nodeId(static_cast<int>(n)));
        }
    }
    return ids;
}

void hold(Model& model, const std::vector<ExternalId>& nodes, const std::vector<DofType>& dofs)
{
    for (const DofType dof : dofs) {
        model.restraints.push_back({.nodes = fem::core::NodeIds{nodes}, .dof = dof, .value = 0.0});
    }
}

const std::vector<DofType> kAll = {DofType::U,  DofType::V,  DofType::W,
                                   DofType::RX, DofType::RY, DofType::RZ};

// The messages that hold `text`; warnings apart.
std::size_t errorsWith(const Model& model, std::string_view text)
{
    const auto issues = fem::core::validate(model);
    return static_cast<std::size_t>(std::ranges::count_if(issues, [text](const auto& issue) {
        return !issue.warning && issue.message.find(text) != std::string::npos;
    }));
}

std::size_t errorCount(const Model& model)
{
    return static_cast<std::size_t>(std::ranges::count_if(
        fem::core::validate(model), [](const auto& issue) { return !issue.warning; }));
}

} // namespace

TEST_CASE("REQ-035-03: a sound shell model has no issue", "[shell][validation]")
{
    const PlaneMesh mesh = plateMesh(2, 2, 1.0, 1.0);
    Model model = shellModel(mesh);
    hold(model, {1}, kAll);
    model.shellLoads.push_back({.elements = fem::core::GroupRef{"plate"}, .value = {1.0, 0, 0}});
    model.shellGradients.push_back({.elements = fem::core::GroupRef{"plate"}, .alongNormal = 5.0});
    model.shellSprings.push_back(
        {.elements = fem::core::GroupRef{"plate"}, .stiffness = {0.0, 0.0, 10.0}});
    model.shellEdgeLoads.push_back({.sides = {{.element = 1, .side = 0}}, .force = {0, 0, 1.0}});
    CHECK(errorCount(model) == 0);
}

TEST_CASE("REQ-035-03: the problems of a shell assignment, by name", "[shell][validation]")
{
    const PlaneMesh mesh = plateMesh(2, 1, 2.0, 1.0);
    Model model = shellModel(mesh);
    SECTION("the thickness")
    {
        model.shellAssignments[0].thickness = 0.0;
        CHECK(errorsWith(model, "the thickness must be positive") == 1);
    }
    SECTION("the material")
    {
        model.shellAssignments[0].material = "wood";
        CHECK(errorsWith(model, "\"wood\" does not exist") == 1);
    }
    SECTION("the Poisson's ratio")
    {
        model.materials[0].poissonsRatio = 0.7;
        CHECK(errorsWith(model, "Poisson's ratio") == 1);
        model.materials[0].poissonsRatio.reset();
        CHECK(errorsWith(model, "must be given for shells") == 1);
    }
    SECTION("the direction of x")
    {
        model.shellAssignments[0].reference = Eigen::Vector3d::Zero();
        CHECK(errorsWith(model, "local x axis must not be zero") == 1);
    }
    SECTION("two assignments")
    {
        model.shellAssignments.push_back(model.shellAssignments[0]);
        model.shellAssignments[1].elements = fem::core::ElementIds{{2}};
        CHECK(errorsWith(model, "The element 2 has two shell assignments (1 and 2)") == 1);
    }
    SECTION("2D elasticity too")
    {
        model.planeAssignments.push_back(
            {.elements = fem::core::ElementIds{{2}}, .material = "steel"});
        CHECK(errorsWith(model, "has a plane assignment (1) and a shell assignment (1)") == 1);
        CHECK(errorsWith(model, "Shells and 2D elements cannot be in the same model") == 1);
    }
    SECTION("no expansion for a temperature")
    {
        model.materials[0].thermalExpansion.reset();
        model.shellGradients.push_back(
            {.elements = fem::core::GroupRef{"plate"}, .alongNormal = 1.0});
        CHECK(errorsWith(model, "thermal expansion must be given") == 1);
    }
    SECTION("no density for the weight")
    {
        model.materials[0].density.reset();
        model.gravity = Eigen::Vector3d(0, 0, -9.81);
        CHECK(errorsWith(model, "density must be given") == 1);
    }
}

TEST_CASE("REQ-035-03: a folded element and one without area", "[shell][validation]")
{
    PlaneMesh mesh = plateMesh(2, 1, 2.0, 1.0);
    SECTION("folded: a reentrant corner")
    {
        mesh.nodes[0] = {0.9, 0.9, 0.0};
        CHECK(errorsWith(shellModel(mesh), "element 1 has no area or is folded") == 1);
    }
    SECTION("no area")
    {
        mesh.nodes[0] = mesh.nodes[1];
        mesh.nodes[3] = mesh.nodes[4];
        CHECK(errorsWith(shellModel(mesh), "element 1 has no area or is folded") == 1);
    }
    SECTION("a warped one is fine")
    {
        mesh.nodes[0].z() = 0.5;
        CHECK(errorCount(shellModel(mesh)) == 0);
    }
}

TEST_CASE("REQ-035-04, 05: the loads and springs of shells need shells", "[shell][validation]")
{
    const PlaneMesh mesh = plateMesh(2, 1, 2.0, 1.0);
    Model model = shellModel(mesh);
    model.shellAssignments[0].elements = fem::core::ElementIds{{1}};
    model.inactive.ids = {2};
    CHECK(errorCount(model) == 0);
    SECTION("a load")
    {
        model.shellLoads.push_back(
            {.elements = fem::core::GroupRef{"plate"}, .value = {1.0, 0, 0}});
        CHECK(errorsWith(model, "Shell load 1: the element 2 has no shell assignment") == 1);
    }
    SECTION("an edge load")
    {
        model.shellEdgeLoads.push_back({.sides = {{.element = 2, .side = 0}}});
        CHECK(errorsWith(model, "Shell edge load 1: the element 2 has no shell") == 1);
        model.shellEdgeLoads[0].sides = {{.element = 1, .side = 4}};
        CHECK(errorsWith(model, "has no side 4") == 1);
    }
    SECTION("springs in two sets of axes, and a negative one")
    {
        model.shellSprings.push_back(
            {.elements = fem::core::ElementIds{{1}}, .stiffness = {0, 0, 1.0}});
        model.shellSprings.push_back({.elements = fem::core::ElementIds{{1}},
                                      .axes = fem::core::FaceAxes::NormalTangent,
                                      .stiffness = {1.0, 0, 0}});
        CHECK(errorsWith(model, "already has a spring in other axes") == 1);
        model.shellSprings[1].stiffness.x() = -1.0;
        CHECK(errorsWith(model, "must not be negative") == 1);
    }
}

TEST_CASE("REQ-035-08: the second order and the buckling refuse shells", "[shell][validation]")
{
    const Model model = shellModel(plateMesh(1, 1, 1.0, 1.0));
    const auto second = fem::core::runSecondOrderStatic(model, {});
    REQUIRE(!second.has_value());
    CHECK(second.error().message.find("of shells") != std::string::npos);
    const auto buckling = fem::core::runLinearBuckling(model, {});
    REQUIRE(!buckling.has_value());
    CHECK(buckling.error().message.find("of shells") != std::string::npos);
}

TEST_CASE("REQ-035-09: the local axes of a shell", "[shell][axes]")
{
    const auto plain = fem::core::shellFrame(Eigen::Vector3d::UnitZ(), {});
    CHECK((plain.x - Eigen::Vector3d::UnitX()).norm() == 0.0);
    CHECK((plain.y() - Eigen::Vector3d::UnitY()).norm() == 0.0);
    // The normal along the default reference: Y instead.
    const auto side = fem::core::shellFrame(Eigen::Vector3d::UnitX(), {});
    CHECK((side.x - Eigen::Vector3d::UnitY()).norm() == 0.0);
    // The normal along a reference that is Y: Z instead.
    const auto y = fem::core::shellFrame(Eigen::Vector3d::UnitY(), Eigen::Vector3d(0, 3, 0));
    CHECK((y.x - Eigen::Vector3d::UnitZ()).norm() == 0.0);
    const Eigen::Vector3d n = Eigen::Vector3d(1, 2, 3).normalized();
    const auto any = fem::core::shellFrame(n, Eigen::Vector3d(0.2, -1.0, 0.4));
    CHECK(any.x.norm() == Approx(1.0));
    CHECK(std::abs(any.x.dot(n)) < 1e-15);
    CHECK(any.x.dot(Eigen::Vector3d(0.2, -1.0, 0.4)) > 0.0);
}

TEST_CASE("REQ-035-10: the stresses and strains at the faces", "[shell][fields]")
{
    const ShellTensor forces{.nxx = 10.0, .nxy = 2.0, .mxx = 3.0, .myy = -1.0};
    const auto top = fem::core::surfaceStress(forces, 0.2, ShellSide::Top);
    CHECK(top.xx == Approx(10.0 / 0.2 + 6.0 * 3.0 / 0.04));
    CHECK(top.yy == Approx(-6.0 / 0.04));
    CHECK(top.xy == Approx(10.0));
    const auto bottom = fem::core::surfaceStress(forces, 0.2, ShellSide::Bottom);
    CHECK(bottom.xx == Approx(10.0 / 0.2 - 6.0 * 3.0 / 0.04));
    CHECK(fem::core::surfaceStress(forces, 0.2, ShellSide::Middle).xx == Approx(50.0));
    const ShellTensor strains{.nxx = 1e-3, .mxx = 2e-3};
    CHECK(fem::core::surfaceStrain(strains, 0.2, ShellSide::Bottom).xx == Approx(0.8e-3));
}

namespace {

// Four Quad4 in a row bent at 30 degrees after the second one; the fourth in
// another assignment. The forces are nxx = 1, 2, 4, 8 and mxx = the same.
StaticResult foldedResult()
{
    PlaneMesh mesh = plateMesh(4, 1, 4.0, 1.0);
    const double angle = std::numbers::pi / 6.0;
    for (Eigen::Vector3d& x : mesh.nodes) {
        const double past = std::max(0.0, x.x() - 2.0);
        x = {x.x() - past + (past * std::cos(angle)), x.y(), past * std::sin(angle)};
    }
    StaticResult result;
    result.mesh = fem::core::test::buildMesh(mesh);
    result.displacements.assign(mesh.nodes.size(), Eigen::Vector3d::Zero());
    result.shellGroup = {0, 0, 0, 1};
    for (int e = 0; e < 4; ++e) {
        const Eigen::Vector3d n = e < 2 ? Eigen::Vector3d::UnitZ()
                                        : Eigen::Vector3d(-std::sin(angle), 0.0, std::cos(angle));
        const std::uint32_t first = result.shells.appendElement(4);
        for (std::uint32_t k = 0; k < 4; ++k) {
            const auto value = static_cast<double>(1 << e);
            result.shells.stress[first + k] = {.nxx = value, .mxx = value};
        }
        result.shellThickness.push_back(1.0);
        result.shellFrames.push_back(fem::core::shellFrame(n, {}));
    }
    return result;
}

} // namespace

TEST_CASE("REQ-035-10, 11: the averages stop at folds and assignments", "[shell][fields]")
{
    const StaticResult result = foldedResult();
    const PlaneCorners corners = fem::core::planeCorners(result);
    REQUIRE(corners.count() == 16);
    CHECK(corners.elements == std::vector<ElementIndex>{0, 1, 2, 3});
    const PlaneField n =
        fem::core::planeField(result, corners, ResultQuantity::Nxx, Averaging::Nodal);
    // Corners 1 and 2 of each element are on its far side.
    CHECK(n.values[1] == Approx(1.5F)); // elements 1 and 2 together
    CHECK(n.values[4] == Approx(1.5F));
    CHECK(n.values[5] == Approx(2.0F)); // the fold
    CHECK(n.values[8] == Approx(4.0F));
    CHECK(n.values[9] == Approx(4.0F)); // another assignment
    CHECK(n.values[12] == Approx(8.0F));
    CHECK(n.max.value == Approx(8.0));
    // A stress has a side: N/t + 6M/t^2 at the top.
    const auto valueAt = [&](ShellSide side) {
        return fem::core::cornerValue(result, 1, 0, ResultQuantity::Sxx, side);
    };
    CHECK(valueAt(ShellSide::Top) == Approx(14.0));
    CHECK(valueAt(ShellSide::Middle) == Approx(2.0));
    CHECK(valueAt(ShellSide::Bottom) == Approx(-10.0));
    const PlaneField bottom = fem::core::planeField(result, corners, ResultQuantity::VonMises,
                                                    Averaging::Element, 1, ShellSide::Bottom);
    CHECK(bottom.max.value == Approx(40.0));
    CHECK(std::isnan(fem::core::cornerValue(result, 1, 0, ResultQuantity::Syz)));
    CHECK(std::isnan(fem::core::cornerValue(result, 1, 0, ResultQuantity::N)));
}

TEST_CASE("REQ-035-11: opposite normals are never averaged", "[shell][fields]")
{
    StaticResult result = foldedResult();
    result.shellFrames[1].normal = -result.shellFrames[1].normal;
    const PlaneCorners corners = fem::core::planeCorners(result);
    const PlaneField m =
        fem::core::planeField(result, corners, ResultQuantity::Mxx, Averaging::Nodal);
    CHECK(m.values[1] == Approx(1.0F));
    CHECK(m.values[4] == Approx(2.0F));
}
