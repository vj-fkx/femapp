// Feature 024, T11 (REQ-024-23): the texts of 2D elasticity.

#include "plane_text.hpp"

#include <catch2/catch_test_macros.hpp>

#include <array>

namespace {

namespace c = fem::core;
namespace app = fem::app;

} // namespace

TEST_CASE("the names of the states and formulations", "[plane][plane_text]")
{
    CHECK(app::planeStateName(c::PlaneState::PlaneStress) == QStringLiteral("Plane stress"));
    CHECK(app::planeStateName(c::PlaneState::PlaneStrain) == QStringLiteral("Plane strain"));
    CHECK(app::planeStateName(c::PlaneState::Axisymmetric) == QStringLiteral("Axisymmetric"));
    CHECK(app::planeStateNames().size() == 3);
    CHECK(app::planeStateNames().at(2) == app::planeStateName(c::PlaneState::Axisymmetric));
    CHECK(app::quadFormulationName(c::QuadFormulation::IncompatibleModes) ==
          QStringLiteral("Incompatible modes"));
    CHECK(app::quadFormulationName(c::QuadFormulation::Standard) == QStringLiteral("Standard"));
    CHECK(app::quadFormulationNames().size() == 2);
    CHECK(app::edgeAxesNames().size() == 2);
    CHECK(app::edgeLoadKindNames() ==
          QStringList{QStringLiteral("Pressure"), QStringLiteral("Traction")});
}

TEST_CASE("the names of the 2D quantities per state", "[plane][plane_text]")
{
    constexpr std::array kQuantities{
        c::ResultQuantity::Sxx, c::ResultQuantity::Syy,      c::ResultQuantity::Sxy,
        c::ResultQuantity::Szz, c::ResultQuantity::S1,       c::ResultQuantity::S2,
        c::ResultQuantity::S3,  c::ResultQuantity::VonMises, c::ResultQuantity::Tresca,
        c::ResultQuantity::Exx, c::ResultQuantity::Eyy,      c::ResultQuantity::Gxy,
        c::ResultQuantity::Ezz};
    for (const c::PlaneState state :
         {c::PlaneState::PlaneStress, c::PlaneState::PlaneStrain, c::PlaneState::Axisymmetric}) {
        for (const c::ResultQuantity q : kQuantities) {
            CHECK_FALSE(app::planeQuantityName(q, state).isEmpty());
        }
    }
    // Axisymmetric: r, z and theta.
    CHECK(app::planeQuantityName(c::ResultQuantity::Sxx, c::PlaneState::PlaneStress) ==
          QStringLiteral("σx"));
    CHECK(app::planeQuantityName(c::ResultQuantity::Sxx, c::PlaneState::Axisymmetric) ==
          QStringLiteral("σr"));
    CHECK(app::planeQuantityName(c::ResultQuantity::Szz, c::PlaneState::Axisymmetric) ==
          QStringLiteral("σθ"));
    CHECK(app::planeQuantityName(c::ResultQuantity::Gxy, c::PlaneState::Axisymmetric) ==
          QStringLiteral("γrz"));
    // Not a 2D quantity.
    CHECK(app::planeQuantityName(c::ResultQuantity::N, c::PlaneState::PlaneStress).isEmpty());
}

TEST_CASE("the texts of the 2D items", "[plane][plane_text]")
{
    for (const QString& text :
         {app::planeAssignmentText(), app::planeRegionsGroupText(), app::springsGroupText(),
          app::nodalSpringText(), app::edgeSpringText(), app::edgePressureText(),
          app::edgeTractionText(), app::planeInitialStrainText(), app::pickRegionEdgesPrompt()}) {
        CHECK_FALSE(text.isEmpty());
    }
    CHECK(app::regionEdgesText(3).startsWith(QStringLiteral("3 region edge")));
    CHECK(app::unknownEdgeText(QStringLiteral("7/0/2")).contains(QStringLiteral("7/0/2")));
}
