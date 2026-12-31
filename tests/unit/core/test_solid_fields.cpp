// REQ-025-21: the values of 3D elements at their corners, averaged per node
// and assignment or per element, and their extremes.

#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC diagnostic ignored "-Wmaybe-uninitialized"
#endif

#include "solid_models.hpp"

#include <fem/core/solid_fields.hpp>
#include <fem/core/static_analysis.hpp>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <vector>

using fem::core::Averaging;
using fem::core::DofType;
using fem::core::FaceLoad;
using fem::core::GroupRef;
using fem::core::Model;
using fem::core::ResultQuantity;
using fem::core::SolidCorners;
using fem::core::SolidField;
using fem::core::StaticResult;
using fem::core::test::Box;
using fem::core::test::brick;
using fem::core::test::checked;
using fem::core::test::restrain;

namespace {

constexpr double kStrain = 1e-3;
constexpr double kSoft = 1000.0;
constexpr double kStiff = 3000.0;

// A 2 x 1 x 1 block of 2 x 1 x 1 Hex8, x < 1 soft and x > 1 stiff, with
// nu = 0, stretched along y by kStrain: sigma_yy = E kStrain in each, the
// same strain. The nodes at x = 1 are shared by both assignments.
StaticResult twoMaterials(const Box& box)
{
    Model model;
    model.mesh = fem::core::test::buildMesh(box.mesh);
    model.materials.push_back(fem::core::test::elastic("Soft", kSoft, 0.0));
    model.materials.push_back(fem::core::test::elastic("Stiff", kStiff, 0.0));
    model.solidAssignments.push_back({.elements = GroupRef{"soft"}, .material = "Soft"});
    model.solidAssignments.push_back({.elements = GroupRef{"stiff"}, .material = "Stiff"});
    restrain(model, box.sideNodes(5), DofType::U);
    restrain(model, box.sideNodes(2), DofType::V);
    restrain(model, box.sideNodes(4), DofType::V, kStrain);
    restrain(model, box.sideNodes(0), DofType::W);
    return checked(fem::core::runLinearStatic(model));
}

Box twoBlocks()
{
    Box box = brick(2, 1, 1, 2.0, 1.0, 1.0);
    box.mesh.volumeGroups = {"soft", "stiff"};
    box.mesh.solids[1].group = 1;
    return box;
}

} // namespace

TEST_CASE("the corners of the 3D elements", "[solid][solid_fields]")
{
    const Box box = twoBlocks();
    const StaticResult result = twoMaterials(box);
    const SolidCorners corners = fem::core::solidCorners(result);
    REQUIRE(corners.elements.size() == 2);
    REQUIRE(corners.offsets == std::vector<std::uint32_t>{0, 8, 16});
    CHECK(corners.count() == 16);
    for (std::size_t k = 0; k < 8; ++k) {
        CHECK(corners.nodes[k] ==
              // NOLINTNEXTLINE(bugprone-unchecked-optional-access): it is in the mesh.
              *result.mesh->findNode(box.mesh.nodeId(box.mesh.solids[0].nodes[k])));
    }
}

TEST_CASE("nodal averages do not mix assignments", "[solid][solid_fields]")
{
    const Box box = twoBlocks();
    const StaticResult result = twoMaterials(box);
    const SolidCorners corners = fem::core::solidCorners(result);
    for (const Averaging averaging : {Averaging::Nodal, Averaging::Element}) {
        const SolidField field =
            fem::core::solidField(result, corners, ResultQuantity::Syy, averaging);
        REQUIRE(field.values.size() == 16);
        for (std::size_t c = 0; c < 16; ++c) {
            const double expected = (c < 8 ? kSoft : kStiff) * kStrain;
            CHECK(field.values[c] == Catch::Approx(expected).epsilon(1e-6));
        }
        CHECK(field.min.value == Catch::Approx(kSoft * kStrain).epsilon(1e-10));
        CHECK(field.min.corner < 8);
        CHECK(field.max.value == Catch::Approx(kStiff * kStrain).epsilon(1e-10));
        CHECK(field.max.corner >= 8);
    }
    // The strain is the same in both.
    const SolidField strain =
        fem::core::solidField(result, corners, ResultQuantity::Eyy, Averaging::Nodal);
    for (const float value : strain.values) {
        CHECK(value == Catch::Approx(kStrain).epsilon(1e-6));
    }
}

TEST_CASE("the values of a corner", "[solid][solid_fields]")
{
    const Box box = twoBlocks();
    const StaticResult result = twoMaterials(box);
    const SolidCorners corners = fem::core::solidCorners(result);
    // Displacements are the node's.
    const SolidField uy =
        fem::core::solidField(result, corners, ResultQuantity::Uy, Averaging::Element);
    for (std::size_t c = 0; c < corners.count(); ++c) {
        const auto node = static_cast<std::size_t>(corners.nodes[c]);
        CHECK(uy.values[c] == static_cast<float>(result.displacements[node].y()));
    }
    // Bar quantities have no value.
    const SolidField n =
        fem::core::solidField(result, corners, ResultQuantity::N, Averaging::Nodal);
    for (const float value : n.values) {
        CHECK(std::isnan(value));
    }
    CHECK_FALSE(fem::core::solidCornerValue(result, 0, 0, ResultQuantity::N));
    CHECK_FALSE(fem::core::solidCornerValue(result, 0, 8, ResultQuantity::Syy));
    CHECK_FALSE(fem::core::solidCornerValue(result, 5, 0, ResultQuantity::Syy));
    const auto value = fem::core::solidCornerValue(result, 1, 3, ResultQuantity::Syy);
    REQUIRE(value);
    // NOLINTNEXTLINE(bugprone-unchecked-optional-access): checked by a REQUIRE.
    CHECK(*value == Catch::Approx(kStiff * kStrain).epsilon(1e-10));
    // The shear of 3D elements is valid (zero here).
    const auto shear = fem::core::solidCornerValue(result, 0, 0, ResultQuantity::Syz);
    REQUIRE(shear);
    // NOLINTNEXTLINE(bugprone-unchecked-optional-access): checked by a REQUIRE.
    CHECK(std::abs(*shear) <= 1e-10);
    const auto mises = fem::core::solidCornerValue(result, 0, 0, ResultQuantity::VonMises);
    REQUIRE(mises);
    // NOLINTNEXTLINE(bugprone-unchecked-optional-access): checked by a REQUIRE.
    CHECK(*mises == Catch::Approx(kSoft * kStrain).epsilon(1e-10));
}

TEST_CASE("solid fields do not depend on the threads", "[solid][solid_fields]")
{
    const Box box = brick(6, 2, 2, 3.0, 1.0, 1.0);
    Model model = fem::core::test::solidModel(fem::core::test::buildMesh(box.mesh), 1000.0, 0.3);
    for (const DofType dof : {DofType::U, DofType::V, DofType::W}) {
        restrain(model, box.sideNodes(5), dof);
    }
    model.faceLoads.push_back(
        {.faces = box.side(3), .kind = FaceLoad::Kind::Traction, .value = {1.0, -2.0, 0.5}});
    const StaticResult result = checked(fem::core::runLinearStatic(model));
    const SolidCorners corners = fem::core::solidCorners(result);
    for (const ResultQuantity quantity :
         {ResultQuantity::VonMises, ResultQuantity::Szx, ResultQuantity::S1}) {
        for (const Averaging averaging : {Averaging::Nodal, Averaging::Element}) {
            const SolidField one = fem::core::solidField(result, corners, quantity, averaging, 1);
            const SolidField many = fem::core::solidField(result, corners, quantity, averaging, 4);
            REQUIRE(one.values.size() == many.values.size());
            for (std::size_t c = 0; c < one.values.size(); ++c) {
                CHECK(one.values[c] == many.values[c]);
            }
            CHECK(one.min.value == many.min.value);
            CHECK(one.max.corner == many.max.corner);
        }
    }
    // A nodal average is the mean of the element values at the node.
    const SolidField element =
        fem::core::solidField(result, corners, ResultQuantity::VonMises, Averaging::Element);
    const SolidField nodal =
        fem::core::solidField(result, corners, ResultQuantity::VonMises, Averaging::Nodal);
    // NOLINTNEXTLINE(bugprone-unchecked-optional-access): it is in the mesh.
    const auto shared = *result.mesh->findNode(box.mesh.nodeId(box.node(3, 1, 1)));
    double sum = 0.0;
    int count = 0;
    float average = 0.0F;
    for (std::size_t c = 0; c < corners.count(); ++c) {
        if (corners.nodes[c] == shared) {
            sum += element.values[c];
            ++count;
            average = nodal.values[c];
        }
    }
    CHECK(count == 8);
    CHECK(average == Catch::Approx(sum / count).epsilon(1e-6));
}
