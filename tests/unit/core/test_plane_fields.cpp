// REQ-024-17, 18, 19: the values of the 2D elements at their corners, the
// nodal averages per assignment, the extremes and the interpolation.

#include "plane_models.hpp"

#include <fem/core/plane_fields.hpp>
#include <fem/core/static_analysis.hpp>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

using fem::core::Averaging;
using fem::core::ElementType;
using fem::core::PlaneCorners;
using fem::core::PlaneField;
using fem::core::PlaneTensor;
using fem::core::ResultQuantity;
using fem::core::StaticResult;

namespace {

// A row of three Quad4 (2 x 1 each) and a bar on the bottom edge (element
// 1, without values); the quads have a constant stress xx = 1, -1 and
// 10, the first two in assignment 0, the third in assignment 1.
StaticResult rowResult()
{
    fem::core::test::Grid grid = fem::core::test::rectangle(3, 1, 6.0, 1.0);
    grid.mesh.lines.push_back({0, 1});
    StaticResult result;
    result.mesh = fem::core::test::buildMesh(grid.mesh);
    const auto nodes = static_cast<std::size_t>(result.mesh->nodeCount());
    result.displacements.resize(nodes);
    for (std::size_t n = 0; n < nodes; ++n) {
        result.displacements[n] = Eigen::Vector3d(0.1 * static_cast<double>(n), -0.2, 0.0);
    }
    result.planes.appendElement(0); // the bar
    result.planeGroup = {-1, 0, 0, 1};
    const std::array<double, 3> sxx = {1.0, -1.0, 10.0};
    for (std::size_t q = 0; q < 3; ++q) {
        const std::uint32_t first = result.planes.appendElement(4);
        for (std::size_t k = 0; k < 4; ++k) {
            result.planes.stress[first + k] = {.xx = sxx.at(q), .yy = 0.0, .xy = 0.0, .zz = 0.0};
            result.planes.strain[first + k] = {.xx = 0.001 * sxx.at(q) +
                                                     0.0001 * static_cast<double>(k),
                                               .yy = 0.0,
                                               .xy = 0.0,
                                               .zz = 0.0};
        }
        result.planes.centroidStress.back() = result.planes.stress[first];
    }
    return result;
}

} // namespace

TEST_CASE("the corners of the 2D elements", "[plane][plane_fields]")
{
    const StaticResult result = rowResult();
    const PlaneCorners corners = fem::core::planeCorners(result);
    CHECK(corners.elements == std::vector<fem::core::ElementIndex>{1, 2, 3});
    CHECK(corners.offsets == std::vector<std::uint32_t>{0, 4, 8, 12});
    CHECK(corners.count() == 12);
    const auto quad = result.mesh->elementNodes(2);
    CHECK(std::vector<fem::core::NodeIndex>(corners.nodes.begin() + 4, corners.nodes.begin() + 8) ==
          std::vector<fem::core::NodeIndex>(quad.begin(), quad.end()));
    CHECK(fem::core::planeCorners(StaticResult{}).count() == 0);
}

TEST_CASE("values per element and nodal averages per assignment", "[plane][plane_fields]")
{
    const StaticResult result = rowResult();
    const PlaneCorners corners = fem::core::planeCorners(result);
    const auto& mesh = *result.mesh;
    // The corners of element `e` at node `node`.
    const auto cornerAt = [&](std::size_t i, fem::core::NodeIndex node) {
        const std::uint32_t end = corners.offsets[i + 1];
        std::uint32_t found = end;
        for (std::uint32_t c = corners.offsets[i]; c < end; ++c) {
            if (corners.nodes[c] == node) {
                found = c;
                break;
            }
        }
        INFO("no corner");
        REQUIRE(found < end);
        return found;
    };
    // Node (1, 0) is shared by quads 0 and 1 (same assignment); node (2, 0)
    // by quads 1 and 2 (different ones).
    const fem::core::NodeIndex shared = 1;
    const fem::core::NodeIndex border = 2;
    REQUIRE(mesh.elementNodes(1)[1] == shared);

    SECTION("per element")
    {
        const PlaneField field =
            fem::core::planeField(result, corners, ResultQuantity::Sxx, Averaging::Element);
        CHECK(field.values[cornerAt(0, shared)] == 1.0F);
        CHECK(field.values[cornerAt(1, shared)] == -1.0F);
        CHECK(field.min.value == -1.0);
        CHECK(field.min.corner == 4);
        CHECK(field.max.value == 10.0);
        CHECK(field.max.corner == 8);
    }
    SECTION("nodal: never across assignments")
    {
        const PlaneField field =
            fem::core::planeField(result, corners, ResultQuantity::Sxx, Averaging::Nodal);
        CHECK(field.values[cornerAt(0, shared)] == 0.0F);
        CHECK(field.values[cornerAt(1, shared)] == 0.0F);
        CHECK(field.values[cornerAt(0, 0)] == 1.0F);
        CHECK(field.values[cornerAt(1, border)] == -1.0F);
        CHECK(field.values[cornerAt(2, border)] == 10.0F);
    }
    SECTION("derived values come from each element before the average")
    {
        const PlaneField field =
            fem::core::planeField(result, corners, ResultQuantity::VonMises, Averaging::Nodal);
        CHECK(field.values[cornerAt(0, shared)] == Catch::Approx(1.0));
        const PlaneField s1 =
            fem::core::planeField(result, corners, ResultQuantity::S1, Averaging::Nodal);
        CHECK(s1.values[cornerAt(0, shared)] == Catch::Approx(0.5)); // (1 + 0) / 2
    }
    SECTION("strains differ per corner")
    {
        const PlaneField field =
            fem::core::planeField(result, corners, ResultQuantity::Exx, Averaging::Element);
        CHECK(field.values[2] == Catch::Approx(0.001 + 0.0002));
    }
    SECTION("displacements are the nodes'; forces and rotations have no value")
    {
        for (const Averaging averaging : {Averaging::Nodal, Averaging::Element}) {
            const PlaneField ux =
                fem::core::planeField(result, corners, ResultQuantity::Ux, averaging);
            for (std::uint32_t c = 0; c < corners.count(); ++c) {
                CHECK(ux.values[c] == static_cast<float>(0.1 * corners.nodes[c]));
            }
            const PlaneField n =
                fem::core::planeField(result, corners, ResultQuantity::N, averaging);
            CHECK(std::ranges::all_of(n.values, [](float v) { return std::isnan(v); }));
            CHECK(n.min.value == 0.0);
            const PlaneField rz =
                fem::core::planeField(result, corners, ResultQuantity::Rz, averaging);
            CHECK(std::isnan(rz.values[0]));
        }
        const PlaneField mag =
            fem::core::planeField(result, corners, ResultQuantity::UMagnitude, Averaging::Nodal);
        CHECK(mag.values[0] == Catch::Approx(0.2));
    }
    SECTION("the same for any number of threads")
    {
        for (const ResultQuantity q : {ResultQuantity::VonMises, ResultQuantity::Sxx}) {
            for (const Averaging a : {Averaging::Nodal, Averaging::Element}) {
                const PlaneField one = fem::core::planeField(result, corners, q, a, 1);
                const PlaneField all = fem::core::planeField(result, corners, q, a, 0);
                CHECK(one.values == all.values);
                CHECK(one.min.corner == all.min.corner);
                CHECK(one.max.corner == all.max.corner);
            }
        }
    }
}

TEST_CASE("the value of one element at a corner", "[plane][plane_fields]")
{
    const StaticResult result = rowResult();
    CHECK(fem::core::cornerValue(result, 3, 0, ResultQuantity::Sxx) == 10.0);
    CHECK(fem::core::cornerValue(result, 3, 0, ResultQuantity::Tresca) == Catch::Approx(10.0));
    CHECK(std::isnan(fem::core::cornerValue(result, 0, 0, ResultQuantity::Sxx))); // a bar
    CHECK(std::isnan(fem::core::cornerValue(result, 1, 4, ResultQuantity::Sxx)));
    CHECK(std::isnan(fem::core::cornerValue(result, 1, 0, ResultQuantity::Vy)));
}

TEST_CASE("values inside a 2D element from its corners", "[plane][plane_fields]")
{
    const std::array<double, 3> tri = {1.0, 3.0, 7.0};
    CHECK(fem::core::interpolateNodes(ElementType::Tri3, tri, {0.0, 0.0}) == 1.0);
    CHECK(fem::core::interpolateNodes(ElementType::Tri3, tri, {1.0, 0.0}) == 3.0);
    CHECK(fem::core::interpolateNodes(ElementType::Tri3, tri, {0.25, 0.5}) ==
          Catch::Approx(0.25 * 1.0 + 0.25 * 3.0 + 0.5 * 7.0));
    const std::array<double, 4> quad = {1.0, 2.0, 4.0, 8.0};
    CHECK(fem::core::interpolateNodes(ElementType::Quad4, quad, {-1.0, -1.0}) == 1.0);
    CHECK(fem::core::interpolateNodes(ElementType::Quad4, quad, {1.0, 1.0}) == 4.0);
    CHECK(fem::core::interpolateNodes(ElementType::Quad4, quad, {-1.0, 1.0}) == 8.0);
    CHECK(fem::core::interpolateNodes(ElementType::Quad4, quad, {0.0, 0.0}) ==
          Catch::Approx(15.0 / 4.0));
    CHECK(fem::core::interpolateNodes(ElementType::Quad4, quad, {0.5, -1.0}) ==
          Catch::Approx(1.75));
    CHECK(std::isnan(fem::core::interpolateNodes(ElementType::Line2, quad, {0.0, 0.0})));
}

TEST_CASE("REQ-028-18: per element node tables keep the range of each element",
          "[plane][plane_fields]")
{
    fem::core::PlaneTensors table;
    CHECK(table.empty());
    CHECK(table.count(0) == 0);
    CHECK(table.stressOf(0).empty());
    CHECK(table.appendElement(3) == 0);
    CHECK(table.appendElement(0) == 3);
    CHECK(table.appendElement(4) == 3);
    table.stress[5].xx = 2.0;
    table.centroidStress[2].yy = 1.0;
    CHECK(table.elementCount() == 3);
    CHECK(table.count(0) == 3);
    CHECK(table.count(1) == 0);
    CHECK(table.count(2) == 4);
    CHECK(table.count(3) == 0);
    CHECK(table.count(-1) == 0);
    CHECK(table.stressOf(1).empty());
    REQUIRE(table.stressOf(2).size() == 4);
    CHECK(table.stressOf(2)[2].xx == 2.0);
    CHECK(table.strainOf(2).size() == 4);
    CHECK(table.centroidOf(2).yy == 1.0);
    CHECK(table.centroidOf(7) == fem::core::PlaneTensor{});
    CHECK(table.any());
}

TEST_CASE("REQ-028-18: values inside a quadratic 2D element from all its nodes",
          "[plane][plane_fields]")
{
    // Quad8: the value of a node at the node; a linear field is exact.
    const std::array<std::array<double, 2>, 8> xi = {
        {{-1, -1}, {1, -1}, {1, 1}, {-1, 1}, {0, -1}, {1, 0}, {0, 1}, {-1, 0}}};
    std::array<double, 8> values{};
    for (std::size_t k = 0; k < 8; ++k) {
        values.at(k) = 1.0 + 2.0 * xi.at(k)[0] - 3.0 * xi.at(k)[1];
    }
    for (std::size_t k = 0; k < 8; ++k) {
        CHECK(fem::core::interpolateNodes(ElementType::Quad8, values, {xi.at(k)[0], xi.at(k)[1]}) ==
              Catch::Approx(values.at(k)).margin(1e-12));
    }
    CHECK(fem::core::interpolateNodes(ElementType::Quad8, values, {0.25, -0.5}) ==
          Catch::Approx(1.0 + 0.5 + 1.5));
    // Tri6 at its midside node 3 (between corners 0 and 1).
    const std::array<double, 6> tri = {0.0, 1.0, 2.0, 5.0, 6.0, 7.0};
    CHECK(fem::core::interpolateNodes(ElementType::Tri6, tri, {0.5, 0.0}) ==
          Catch::Approx(5.0).margin(1e-12));
    // Too few values: NaN.
    CHECK(std::isnan(
        fem::core::interpolateNodes(ElementType::Tri6, std::span(tri).first(3), {0.2, 0.2})));
}
