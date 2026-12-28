// NFR-035-01: the patch tests of the shell elements. The distorted patch of
// MacNeal and Harder (1985) in a rotated plane, with a field of constant
// strain or curvature on the outer nodes: the inner nodes and every force
// must come out exact, for Quad4, Tri3 and both together.

#include "shell_models.hpp"

#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <vector>

using Eigen::Matrix3d;
using Eigen::Vector2d;
using Eigen::Vector3d;
using fem::core::DofType;
using fem::core::ShellData;
using fem::core::ShellMotion;
using fem::core::ShellTensor;
using fem::core::ShellTensors;
using fem::core::test::nameOf;
using fem::core::test::ShellMesh;
using fem::core::test::ShellModel;

namespace {

constexpr double kTolerance = 1e-9;

const std::array<Vector2d, 8> kPatchNodes = {{
    {0.0, 0.0},
    {0.24, 0.0},
    {0.24, 0.12},
    {0.0, 0.12},
    {0.04, 0.02},
    {0.18, 0.03},
    {0.16, 0.08},
    {0.08, 0.08},
}};
constexpr std::array<std::array<int, 4>, 5> kPatchQuads = {{
    {0, 1, 5, 4},
    {1, 2, 6, 5},
    {2, 3, 7, 6},
    {3, 0, 4, 7},
    {4, 5, 6, 7},
}};
constexpr std::size_t kOuter = 4;

// The strains of a field that is linear in the plane and quadratic across it.
struct State
{
    Vector3d strain = Vector3d::Zero();    // eps_x, eps_y, gamma_xy
    double turn = 0.0;                     // the in-plane rotation
    Vector3d curvature = Vector3d::Zero(); // kappa_x, kappa_y, 2 kappa_xy

    // u, v, w, rx, ry, rz in the axes of the plane: w = -(kappa_x x^2 +
    // kappa_y y^2 + 2 kappa_xy x y) / 2, rx = dw/dy, ry = -dw/dx.
    [[nodiscard]] ShellMotion at(const Vector2d& p) const
    {
        const double x = p.x();
        const double y = p.y();
        const double half = 0.5 * strain.z();
        ShellMotion m;
        m << (strain.x() * x) + ((half - turn) * y), ((half + turn) * x) + (strain.y() * y),
            -0.5 * ((curvature.x() * x * x) + (curvature.y() * y * y) + (curvature.z() * x * y)),
            -(curvature.y() * y) - (0.5 * curvature.z() * x),
            (curvature.x() * x) + (0.5 * curvature.z() * y), turn;
        return m;
    }
};

std::array<double, 8> values(const ShellTensor& t)
{
    return {t.nxx, t.nyy, t.nxy, t.mxx, t.myy, t.mxy, t.vxz, t.vyz};
}

} // namespace

TEST_CASE("NFR-035-01: constant membrane, bending and twisting on a distorted patch",
          "[shell][patch]")
{
    const ShellMesh kind = GENERATE(ShellMesh::Quad4, ShellMesh::Tri3, ShellMesh::Mixed);
    const double thickness = GENERATE(0.02, 0.0005);
    const bool flip = GENERATE(false, true);
    const int which = GENERATE(0, 1, 2, 3, 4);
    CAPTURE(nameOf(kind), thickness, flip, which);

    State state;
    switch (which) {
    case 0:
        state.strain = {1e-3, -0.4e-3, 0.0};
        state.turn = 0.7e-3;
        break;
    case 1:
        state.strain = {0.0, 0.0, 1.3e-3};
        break;
    case 2:
        state.curvature = {1e-2, 0.0, 0.0};
        break;
    case 3:
        state.curvature = {-0.3e-2, 0.8e-2, 0.0};
        break;
    default:
        state.curvature = {0.0, 0.0, 2e-2};
        break;
    }

    // The plane: its axes x and y, and its normal.
    const Matrix3d axes = (Eigen::AngleAxisd(0.7, Vector3d(1.0, -2.0, 0.5).normalized()) *
                           Eigen::AngleAxisd(1.1, Vector3d::UnitZ()))
                              .toRotationMatrix();
    const Vector3d origin(3.0, -1.0, 2.0);
    const auto inSpace = [&](const ShellMotion& m) {
        ShellMotion out;
        out << axes * m.head<3>(), axes * m.tail<3>();
        return out;
    };

    ShellModel model;
    for (const Vector2d& p : kPatchNodes) {
        model.nodes.emplace_back(origin + axes.leftCols<2>() * p);
    }
    for (std::size_t q = 0; q < kPatchQuads.size(); ++q) {
        model.addCell(kPatchQuads.at(q),
                      kind == ShellMesh::Tri3 || (kind == ShellMesh::Mixed && q % 2 == 0));
    }
    ShellData data;
    data.youngsModulus = 1.0e6;
    data.poissonsRatio = 0.25;
    data.thickness = thickness;
    data.reference = axes.col(0);
    data.flip = flip;
    model.data = {data};
    for (std::size_t i = 0; i < kOuter; ++i) {
        const ShellMotion m = inSpace(state.at(kPatchNodes.at(i)));
        for (int d = 0; d < 6; ++d) {
            model.supports.push_back(
                {.node = static_cast<int>(i), .type = static_cast<DofType>(d), .value = m(d)});
        }
    }

    const auto motions = model.solve();
    double shift = 0.0;
    double turn = 0.0;
    for (const Vector2d& p : kPatchNodes) {
        const ShellMotion exact = state.at(p);
        shift = std::max(shift, exact.head<3>().norm());
        turn = std::max(turn, exact.tail<3>().norm());
    }
    turn = std::max(turn, shift / 0.24);
    for (std::size_t i = 0; i < kPatchNodes.size(); ++i) {
        const ShellMotion exact = inSpace(state.at(kPatchNodes.at(i)));
        CHECK((motions[i] - exact).head<3>().norm() < kTolerance * shift);
        CHECK((motions[i] - exact).tail<3>().norm() < kTolerance * turn);
    }

    // Turned, the normal and the local y change sign.
    const double side = flip ? -1.0 : 1.0;
    const double plane = 1.0e6 * thickness / (1.0 - 0.0625);
    const auto forces = [&](const Vector3d& e) {
        return Vector3d(plane * (e.x() + (0.25 * e.y())), plane * (e.y() + (0.25 * e.x())),
                        plane * 0.375 * e.z());
    };
    const Vector3d n = forces(state.strain);
    const Vector3d m = side * thickness * thickness / 12.0 * forces(state.curvature);
    const std::array<double, 8> exact = {n.x(), n.y(),        side * n.z(), m.x(),
                                         m.y(), side * m.z(), 0.0,          0.0};
    // Forces that are zero are measured against the ones that are not, as
    // they add up in the stress at the faces.
    const double membrane = std::max(n.cwiseAbs().maxCoeff(), m.cwiseAbs().maxCoeff() / thickness);
    const double bending = membrane * thickness;
    ShellTensors results;
    for (std::size_t e = 0; e < model.elements.size(); ++e) {
        std::vector<ShellMotion> local;
        for (const int node : model.elements[e]) {
            local.push_back(motions[static_cast<std::size_t>(node)]);
        }
        const auto frame = fem::core::appendShellResult(model.nodesOf(e), data, local, results);
        REQUIRE(frame.has_value());
        CHECK((frame->x - axes.col(0)).norm() < 1e-12);
        CHECK((frame->normal - side * axes.col(2)).norm() < 1e-12);
    }
    std::vector<ShellTensor> all = results.stress;
    all.insert(all.end(), results.centroidStress.begin(), results.centroidStress.end());
    std::array<double, 3> worst{};
    for (const ShellTensor& tensor : all) {
        const auto value = values(tensor);
        for (std::size_t c = 0; c < 8; ++c) {
            const double scale = c >= 3 && c < 6 ? bending : membrane;
            double& w = worst.at(c / 3);
            w = std::max(w, std::abs(value.at(c) - exact.at(c)) / scale);
        }
    }
    CHECK(worst[0] < kTolerance);
    CHECK(worst[1] < kTolerance);
    CHECK(worst[2] < kTolerance);
}

TEST_CASE("NFR-035-01: a constant transverse shear on a distorted Quad4", "[shell][patch]")
{
    // w = a x + b y without rotations: gamma_xz = a, gamma_yz = b anywhere.
    // Not for the Tri3: no moment balances this shear, and the inner rotation
    // of the MITC3+ gives way to it.
    const std::vector<Vector3d> x = {
        {0.0, 0.0, 0.0}, {1.1, 0.2, 0.0}, {0.9, 1.3, 0.0}, {-0.2, 0.8, 0.0}};
    ShellData data;
    data.youngsModulus = 1000.0;
    data.poissonsRatio = 0.25;
    data.thickness = 0.1;
    std::vector<ShellMotion> motions;
    for (const Vector3d& p : x) {
        ShellMotion m = ShellMotion::Zero();
        m(2) = (0.3 * p.x()) - (0.2 * p.y());
        motions.push_back(m);
    }
    ShellTensors out;
    REQUIRE(fem::core::appendShellResult(fem::core::test::elementNodes(x), data, motions, out)
                .has_value());
    const double rigidity = 5.0 / 6.0 * 400.0 * 0.1;
    for (const ShellTensor& v : out.stress) {
        CHECK(std::abs(v.vxz - 0.3 * rigidity) < 1e-10 * rigidity);
        CHECK(std::abs(v.vyz + 0.2 * rigidity) < 1e-10 * rigidity);
        CHECK(std::abs(v.mxx) < 1e-10);
        CHECK(std::abs(v.nxx) < 1e-10);
    }
}

TEST_CASE("NFR-035-01: a uniform tension on the edges gives a uniform stress", "[shell][patch]")
{
    const ShellMesh kind = GENERATE(ShellMesh::Quad4, ShellMesh::Tri3, ShellMesh::Mixed);
    const bool flip = GENERATE(false, true);
    CAPTURE(nameOf(kind), flip);
    ShellModel model;
    for (const Vector2d& p : kPatchNodes) {
        model.nodes.emplace_back(p.x(), p.y(), 0.0);
    }
    for (std::size_t q = 0; q < kPatchQuads.size(); ++q) {
        model.addCell(kPatchQuads.at(q),
                      kind == ShellMesh::Tri3 || (kind == ShellMesh::Mixed && q % 2 == 0));
    }
    ShellData data;
    data.youngsModulus = 1.0e6;
    data.poissonsRatio = 0.25;
    data.thickness = 0.01;
    data.flip = flip;
    // Pulled along x on the outer sides 1-2 and 3-0 only.
    const auto isEnd = [](int a, int b) { return (a == 1 && b == 2) || (a == 3 && b == 0); };
    for (const auto& element : model.elements) {
        ShellData own = data;
        for (std::size_t k = 0; k < element.size(); ++k) {
            if (isEnd(element[k], element[(k + 1) % element.size()])) {
                own.edges.at(k).local.x() = 7.0;
                own.hasEdges = true;
            }
        }
        model.data.push_back(own);
    }
    model.support(0, {DofType::U, DofType::V, DofType::W, DofType::RX, DofType::RY});
    model.support(1, {DofType::V, DofType::W});
    const auto motions = model.solve();
    for (std::size_t e = 0; e < model.elements.size(); ++e) {
        std::vector<ShellMotion> local;
        for (const int node : model.elements[e]) {
            local.push_back(motions[static_cast<std::size_t>(node)]);
        }
        ShellTensors out;
        REQUIRE(fem::core::appendShellResult(model.nodesOf(e), data, local, out).has_value());
        for (const ShellTensor& n : out.stress) {
            CHECK(std::abs(n.nxx - 7.0) < kTolerance * 7.0);
            CHECK(std::abs(n.nyy) < kTolerance * 7.0);
            CHECK(std::abs(n.nxy) < kTolerance * 7.0);
        }
    }
}
