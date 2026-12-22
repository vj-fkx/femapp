// REQ-025-01 to 03: the constant strain patch test in 3D. The distorted
// patch of MacNeal and Harder (1985): a unit cube with eight inner nodes and
// seven hexahedra; and a mixed patch of the same cube where one hexahedron is
// two wedges and the inner one five pyramids and two tetrahedra around a
// centre node, with both Hex8 formulations. A linear displacement field on
// the outer nodes; the inner nodes and every stress must come out exact.

#include "element_results.hpp"

#include <fem/core/solid_element.hpp>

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
using fem::core::HexFormulation;
using fem::core::SolidData;
using fem::core::SolidElement;
using fem::core::SolidTensor;

namespace {

template <typename T>
T checked(const fem::core::Expected<T>& value)
{
    REQUIRE(value.has_value());
    return value.value(); // NOLINT(bugprone-unchecked-optional-access)
}

// Outer nodes 0..7 (the cube's corners, in Hex8 order), inner nodes 8..15
// (MacNeal-Harder), 16 a centre node for the mixed patch.
const std::array<Eigen::Vector3d, 17> kNodes = {{
    {0.0, 0.0, 0.0},
    {1.0, 0.0, 0.0},
    {1.0, 1.0, 0.0},
    {0.0, 1.0, 0.0},
    {0.0, 0.0, 1.0},
    {1.0, 0.0, 1.0},
    {1.0, 1.0, 1.0},
    {0.0, 1.0, 1.0},
    {0.249, 0.342, 0.192},
    {0.826, 0.288, 0.288},
    {0.850, 0.649, 0.263},
    {0.273, 0.750, 0.230},
    {0.320, 0.186, 0.643},
    {0.677, 0.305, 0.683},
    {0.788, 0.693, 0.644}, // NOLINT(modernize-use-std-numbers): a coordinate, not ln 2
    {0.165, 0.745, 0.702},
    {0.52, 0.47, 0.49},
}};
constexpr int kOuter = 8;

// The six faces of the cube (outer nodes); face + 8 is the matching face of
// the inner hexahedron.
constexpr std::array<std::array<int, 4>, 6> kCubeFaces = {{
    {0, 1, 2, 3},
    {4, 5, 6, 7},
    {0, 1, 5, 4},
    {1, 2, 6, 5},
    {2, 3, 7, 6},
    {3, 0, 4, 7},
}};

struct Element
{
    ElementType type = ElementType::Hex8;
    std::vector<int> nodes;
    HexFormulation hex = HexFormulation::IncompatibleModes;
};

std::array<int, 4> inner(const std::array<int, 4>& face)
{
    return {face[0] + 8, face[1] + 8, face[2] + 8, face[3] + 8};
}

// The seven hexahedra.
std::vector<Element> hexPatch(HexFormulation hex)
{
    std::vector<Element> elements;
    for (const auto& f : kCubeFaces) {
        const auto g = inner(f);
        elements.push_back({.type = ElementType::Hex8,
                            .nodes = {f[0], f[1], f[2], f[3], g[0], g[1], g[2], g[3]},
                            .hex = hex});
    }
    elements.push_back(
        {.type = ElementType::Hex8, .nodes = {8, 9, 10, 11, 12, 13, 14, 15}, .hex = hex});
    return elements;
}

// The mixed patch: the hexahedron of face 2 as two wedges (their triangles on
// the outer and the inner face), the inner hexahedron as pyramids on its faces
// with the apex at node 16, except face 2, two tetrahedra (the same diagonal
// as the wedges). Hex8 of faces 0, 1, 5 with incompatible modes, 3 and 4
// standard.
std::vector<Element> mixedPatch()
{
    std::vector<Element> elements;
    for (std::size_t k = 0; k < kCubeFaces.size(); ++k) {
        const auto& f = kCubeFaces[k];
        const auto g = inner(f);
        if (k == 2) {
            elements.push_back(
                {.type = ElementType::Wedge6, .nodes = {f[0], f[1], f[2], g[0], g[1], g[2]}});
            elements.push_back(
                {.type = ElementType::Wedge6, .nodes = {f[0], f[2], f[3], g[0], g[2], g[3]}});
            elements.push_back({.type = ElementType::Tet4, .nodes = {g[0], g[1], g[2], 16}});
            elements.push_back({.type = ElementType::Tet4, .nodes = {g[0], g[2], g[3], 16}});
            continue;
        }
        const HexFormulation hex =
            k == 3 || k == 4 ? HexFormulation::Standard : HexFormulation::IncompatibleModes;
        elements.push_back({.type = ElementType::Hex8,
                            .nodes = {f[0], f[1], f[2], f[3], g[0], g[1], g[2], g[3]},
                            .hex = hex});
        elements.push_back({.type = ElementType::Pyramid5, .nodes = {g[0], g[1], g[2], g[3], 16}});
    }
    return elements;
}

// The same element with the opposite orientation.
std::vector<int> flipped(ElementType type, const std::vector<int>& n)
{
    switch (type) {
    case ElementType::Tet4:
        return {n[0], n[2], n[1], n[3]};
    case ElementType::Wedge6:
        return {n[3], n[4], n[5], n[0], n[1], n[2]};
    case ElementType::Pyramid5:
        return {n[0], n[3], n[2], n[1], n[4]};
    default:
        return {n[4], n[5], n[6], n[7], n[0], n[1], n[2], n[3]};
    }
}

ElementNodes nodesOf(const Element& e)
{
    ElementNodes nodes;
    nodes.type = e.type;
    nodes.count = static_cast<int>(e.nodes.size());
    for (std::size_t i = 0; i < e.nodes.size(); ++i) {
        nodes.x[i] = kNodes[static_cast<std::size_t>(e.nodes[i])];
    }
    return nodes;
}

SolidData dataOf(const Element& e)
{
    SolidData data;
    data.hex = e.hex;
    data.youngsModulus = 1.0e6;
    data.poissonsRatio = 0.25;
    return data;
}

double relativeError(const SolidTensor& value, const Eigen::Matrix<double, 6, 1>& exact,
                     double scale)
{
    return std::max({std::abs(value.xx - exact(0)), std::abs(value.yy - exact(1)),
                     std::abs(value.zz - exact(2)), std::abs(value.xy - exact(3)),
                     std::abs(value.yz - exact(4)), std::abs(value.zx - exact(5))}) /
           scale;
}

void runPatch(std::vector<Element> elements, int nodeCount)
{
    // Orient every element (the construction above does not care).
    for (Element& e : elements) {
        const std::vector<SolidData> one = {dataOf(e)};
        const SolidElement element(one);
        const int size = 3 * static_cast<int>(e.nodes.size());
        Eigen::MatrixXd ke = Eigen::MatrixXd::Zero(size, size);
        Eigen::VectorXd fe = Eigen::VectorXd::Zero(size);
        if (!element.compute(nodesOf(e), 0, ke, fe)) {
            e.nodes = flipped(e.type, e.nodes);
        }
    }

    std::vector<SolidData> data;
    data.reserve(elements.size());
    for (const Element& e : elements) {
        data.push_back(dataOf(e));
    }
    const SolidElement element(data);
    const int dofs = 3 * nodeCount;
    Eigen::MatrixXd k = Eigen::MatrixXd::Zero(dofs, dofs);
    for (std::size_t i = 0; i < elements.size(); ++i) {
        const Element& e = elements[i];
        CAPTURE(i);
        const int size = 3 * static_cast<int>(e.nodes.size());
        Eigen::MatrixXd ke = Eigen::MatrixXd::Zero(size, size);
        Eigen::VectorXd fe = Eigen::VectorXd::Zero(size);
        REQUIRE(element.compute(nodesOf(e), static_cast<fem::core::ElementIndex>(i), ke, fe)
                    .has_value());
        for (std::size_t a = 0; a < e.nodes.size(); ++a) {
            for (std::size_t b = 0; b < e.nodes.size(); ++b) {
                k.block<3, 3>(Eigen::Index{3} * e.nodes[a], Eigen::Index{3} * e.nodes[b]) +=
                    ke.block<3, 3>(static_cast<Eigen::Index>(3 * a),
                                   static_cast<Eigen::Index>(3 * b));
            }
        }
    }

    // u = c + A x, A general (strain and rotation).
    const Eigen::Vector3d c(1e-3, -2e-3, 0.5e-3);
    Eigen::Matrix3d a;
    a << 1e-3, 0.5e-3, -0.3e-3, 0.2e-3, -0.7e-3, 0.4e-3, 0.6e-3, -0.1e-3, 0.9e-3;
    Eigen::VectorXd exact(dofs);
    for (int i = 0; i < nodeCount; ++i) {
        exact.segment<3>(Eigen::Index{3} * i) = c + a * kNodes[static_cast<std::size_t>(i)];
    }
    const int outer = 3 * kOuter;
    const int free = dofs - outer;
    const Eigen::VectorXd ui = k.bottomRightCorner(free, free)
                                   .ldlt()
                                   .solve(-k.bottomLeftCorner(free, outer) * exact.head(outer));
    const double innerError =
        (ui - exact.tail(free)).cwiseAbs().maxCoeff() / exact.tail(free).cwiseAbs().maxCoeff();
    CHECK(innerError < 1e-10);
    Eigen::VectorXd u = exact;
    u.tail(free) = ui;

    Eigen::Matrix<double, 6, 1> strain;
    strain << a(0, 0), a(1, 1), a(2, 2), a(0, 1) + a(1, 0), a(1, 2) + a(2, 1), a(2, 0) + a(0, 2);
    const Eigen::Matrix<double, 6, 1> sigma = fem::core::elasticity3d(1.0e6, 0.25) * strain;
    const double scale = sigma.cwiseAbs().maxCoeff();
    const double strainScale = strain.cwiseAbs().maxCoeff();

    double stressError = 0.0;
    double strainError = 0.0;
    for (std::size_t i = 0; i < elements.size(); ++i) {
        const Element& e = elements[i];
        std::vector<Eigen::Vector3d> local;
        local.reserve(e.nodes.size());
        for (const int node : e.nodes) {
            local.emplace_back(u.segment<3>(Eigen::Index{3} * node));
        }
        const auto result = checked(fem::test::solidResultOf(nodesOf(e), data[i], local));
        REQUIRE(result.corners == e.nodes.size());
        stressError = std::max(stressError, relativeError(result.centroidStress, sigma, scale));
        for (std::size_t corner = 0; corner < result.corners; ++corner) {
            stressError = std::max(stressError, relativeError(result.stress[corner], sigma, scale));
            strainError =
                std::max(strainError, relativeError(result.strain[corner], strain, strainScale));
        }
    }
    CHECK(stressError < 1e-10);
    CHECK(strainError < 1e-10);
}

} // namespace

TEST_CASE("3D distorted patch test: hexahedra", "[solid][patch]")
{
    const HexFormulation hex =
        GENERATE(HexFormulation::Standard, HexFormulation::IncompatibleModes);
    CAPTURE(static_cast<int>(hex));
    runPatch(hexPatch(hex), 16);
}

TEST_CASE("3D distorted patch test: mixed hexahedra, wedges, pyramids and tetrahedra",
          "[solid][patch]")
{
    const auto elements = mixedPatch();
    REQUIRE(elements.size() == 14);
    runPatch(elements, 17);
}

TEST_CASE("3D patch test: pyramids and tetrahedra around one node", "[solid][patch]")
{
    // The cube's six faces as pyramid bases with the apex at an inner node;
    // or each face split in two tetrahedra.
    const bool pyramids = GENERATE(true, false);
    CAPTURE(pyramids);
    std::vector<Element> elements;
    for (const auto& f : kCubeFaces) {
        if (pyramids) {
            elements.push_back(
                {.type = ElementType::Pyramid5, .nodes = {f[0], f[1], f[2], f[3], 8}});
        } else {
            elements.push_back({.type = ElementType::Tet4, .nodes = {f[0], f[1], f[2], 8}});
            elements.push_back({.type = ElementType::Tet4, .nodes = {f[0], f[2], f[3], 8}});
        }
    }
    runPatch(elements, 9);
}
