// REQ-024-01 to 03: the distorted patch test of MacNeal and Harder (1985):
// five quadrilaterals (or their ten triangles), a linear displacement field
// on the four outer nodes; the inner nodes and every stress must come out
// exact, in the three states and for Tri3, Quad4 and QM6.

#include "element_results.hpp"

#include <fem/core/plane_element.hpp>

#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>

#include <Eigen/Dense>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <vector>

using fem::core::ElementNodes;
using fem::core::ElementType;
using fem::core::PlaneData;
using fem::core::PlaneElement;
using fem::core::PlaneState;
using fem::core::PlaneTensor;
using fem::core::QuadFormulation;

namespace {

enum class Kind : std::uint8_t { Tri3, Quad4Standard, Quad4Qm6 };

template <typename T>
T checked(const fem::core::Expected<T>& value)
{
    REQUIRE(value.has_value());
    return value.value(); // NOLINT(bugprone-unchecked-optional-access)
}

// The MacNeal-Harder patch: 0.24 x 0.12, four inner nodes (4 to 7).
const std::array<Eigen::Vector2d, 8> kPatchNodes = {{
    {0.0, 0.0},
    {0.24, 0.0},
    {0.24, 0.12},
    {0.0, 0.12},
    {0.04, 0.02},
    {0.18, 0.03},
    {0.16, 0.08},
    {0.08, 0.08},
}};
const std::array<std::array<int, 4>, 5> kPatchQuads = {{
    {0, 1, 5, 4},
    {1, 2, 6, 5},
    {2, 3, 7, 6},
    {3, 0, 4, 7},
    {4, 5, 6, 7},
}};
constexpr int kOuter = 4;

// The connectivity: the quadrilaterals or, for Tri3, each one split along its
// diagonal 0-2.
std::vector<std::vector<int>> connectivity(Kind kind)
{
    std::vector<std::vector<int>> elements;
    for (const auto& q : kPatchQuads) {
        if (kind == Kind::Tri3) {
            elements.push_back({q[0], q[1], q[2]});
            elements.push_back({q[0], q[2], q[3]});
        } else {
            elements.push_back({q[0], q[1], q[2], q[3]});
        }
    }
    return elements;
}

struct Field
{
    // u = a0 + a1 x + a2 y, v = b0 + b1 x + b2 y.
    std::array<double, 3> a{};
    std::array<double, 3> b{};

    [[nodiscard]] Eigen::Vector2d at(const Eigen::Vector2d& x) const
    {
        return {a[0] + a[1] * x.x() + a[2] * x.y(), b[0] + b[1] * x.x() + b[2] * x.y()};
    }
};

double relativeError(const PlaneTensor& value, const PlaneTensor& exact, double scale)
{
    return std::max({std::abs(value.xx - exact.xx), std::abs(value.yy - exact.yy),
                     std::abs(value.xy - exact.xy), std::abs(value.zz - exact.zz)}) /
           scale;
}

} // namespace

TEST_CASE("distorted patch test", "[plane][patch]")
{
    const Kind kind = GENERATE(Kind::Tri3, Kind::Quad4Standard, Kind::Quad4Qm6);
    const PlaneState state =
        GENERATE(PlaneState::PlaneStress, PlaneState::PlaneStrain, PlaneState::Axisymmetric);
    CAPTURE(static_cast<int>(kind), static_cast<int>(state));
    const bool axisymmetric = state == PlaneState::Axisymmetric;

    // Away from the axis in axisymmetric.
    const Eigen::Vector2d offset =
        axisymmetric ? Eigen::Vector2d(0.1, 0.0) : Eigen::Vector2d::Zero();
    std::array<Eigen::Vector2d, 8> x{};
    for (std::size_t i = 0; i < 8; ++i) {
        x[i] = kPatchNodes[i] + offset;
    }

    // A constant strain field. Axisymmetric: u = a r (eps_r = eps_theta = a),
    // v = d z (+ a rigid axial shift): no shear, since a constant tau_rz is not
    // in equilibrium there (d tau_rz / dr + tau_rz / r != 0).
    Field field;
    if (axisymmetric) {
        field.a = {0.0, 1e-3, 0.0};
        field.b = {2e-4, 0.0, -0.7e-3};
    } else {
        field.a = {1e-3, 1e-3, 0.5e-3};
        field.b = {-2e-3, 0.5e-3, 1e-3};
    }

    PlaneData data;
    data.state = state;
    data.quad = kind == Kind::Quad4Standard ? QuadFormulation::Standard
                                            : QuadFormulation::IncompatibleModes;
    data.youngsModulus = 1.0e6;
    data.poissonsRatio = 0.25;
    data.thickness = state == PlaneState::PlaneStress ? 0.001 : 1.0;
    const std::vector<PlaneData> all = {data};
    const PlaneElement element(all);

    // Assemble.
    const auto elements = connectivity(kind);
    Eigen::MatrixXd k = Eigen::MatrixXd::Zero(16, 16);
    std::vector<ElementNodes> nodesOf;
    for (const auto& e : elements) {
        ElementNodes nodes;
        nodes.type = e.size() == 3 ? ElementType::Tri3 : ElementType::Quad4;
        nodes.count = static_cast<int>(e.size());
        for (std::size_t i = 0; i < e.size(); ++i) {
            const Eigen::Vector2d& p = x[static_cast<std::size_t>(e[i])];
            nodes.x[i] = Eigen::Vector3d(p.x(), p.y(), 0.0);
        }
        const int size = 2 * nodes.count;
        Eigen::MatrixXd ke = Eigen::MatrixXd::Zero(size, size);
        Eigen::VectorXd fe = Eigen::VectorXd::Zero(size);
        REQUIRE(element.compute(nodes, 0, ke, fe).has_value());
        for (int i = 0; i < nodes.count; ++i) {
            for (int j = 0; j < nodes.count; ++j) {
                k.block<2, 2>(Eigen::Index{2} * e[static_cast<std::size_t>(i)],
                              Eigen::Index{2} * e[static_cast<std::size_t>(j)]) +=
                    ke.block<2, 2>(Eigen::Index{2} * i, Eigen::Index{2} * j);
            }
        }
        nodesOf.push_back(nodes);
    }

    // Prescribe the outer nodes, solve the inner ones.
    Eigen::VectorXd exact(16);
    for (std::size_t i = 0; i < 8; ++i) {
        exact.segment<2>(static_cast<Eigen::Index>(2 * i)) = field.at(x[i]);
    }
    const int outer = 2 * kOuter;
    const int inner = 16 - outer;
    const Eigen::VectorXd ub = exact.head(outer);
    const Eigen::VectorXd ui =
        k.bottomRightCorner(inner, inner).fullPivLu().solve(-k.bottomLeftCorner(inner, outer) * ub);
    const double innerError =
        (ui - exact.tail(inner)).cwiseAbs().maxCoeff() / exact.tail(inner).cwiseAbs().maxCoeff();
    CHECK(innerError < 1e-10);
    Eigen::VectorXd u = exact;
    u.tail(inner) = ui;

    // The exact stresses.
    Eigen::Vector4d strain;
    strain << field.a[1], field.b[2], field.a[2] + field.b[1], axisymmetric ? field.a[1] : 0.0;
    const Eigen::Vector4d sigma =
        fem::core::elasticity(state, data.youngsModulus, data.poissonsRatio) * strain;
    PlaneTensor stress{.xx = sigma(0), .yy = sigma(1), .xy = sigma(2), .zz = sigma(3)};
    if (state == PlaneState::PlaneStrain) {
        stress.zz = data.poissonsRatio * (sigma(0) + sigma(1));
    }
    const double scale = sigma.cwiseAbs().maxCoeff();

    double stressError = 0.0;
    double strainError = 0.0;
    for (std::size_t e = 0; e < elements.size(); ++e) {
        std::vector<Eigen::Vector2d> local;
        for (const int node : elements[e]) {
            local.emplace_back(u.segment<2>(Eigen::Index{2} * node));
        }
        const auto result = checked(fem::test::planeResultOf(nodesOf[e], data, local));
        stressError = std::max(stressError, relativeError(result.centroidStress, stress, scale));
        for (std::size_t c = 0; c < result.corners; ++c) {
            stressError = std::max(stressError, relativeError(result.stress[c], stress, scale));
            const PlaneTensor& t = result.strain[c];
            strainError =
                std::max({strainError, std::abs(t.xx - strain(0)) / 1e-3,
                          std::abs(t.yy - strain(1)) / 1e-3, std::abs(t.xy - strain(2)) / 1e-3});
        }
    }
    CHECK(stressError < 1e-10);
    CHECK(strainError < 1e-10);
}
