// Feature 013 (design §4; REQ-013-07, 08): the bars of a model without an
// analysis are where the analysis puts them.

#include "bar_meshes.hpp"
#include "beam_models.hpp"

#include <fem/core/bar_geometry.hpp>
#include <fem/core/mesh_builder.hpp>
#include <fem/core/result_sampling.hpp>
#include <fem/core/static_analysis.hpp>

#include <catch2/catch_test_macros.hpp>

#include <Eigen/Core>
#include <cmath>
#include <memory>
#include <numbers>
#include <utility>
#include <vector>

using fem::core::BeamResult;
using fem::core::ElementKind;
using Vec = Eigen::Vector3d;

namespace {

// A quarter of a circle of radius r from (r, 0) to (0, r), one Line3,
// fixed at node 1 and loaded at node 2.
fem::core::Model quarterRing(double r, fem::core::CurvedFormulation curved)
{
    fem::core::MeshBuilder builder;
    REQUIRE(builder.addNode(1, Vec(r, 0.0, 0.0)).has_value());
    REQUIRE(builder.addNode(2, Vec(0.0, r, 0.0)).has_value());
    const double c = std::numbers::pi / 4;
    REQUIRE(builder.addNode(3, r * Vec(std::cos(c), std::sin(c), 0.0)).has_value());
    const std::vector<fem::core::ExternalId> line = {1, 2, 3};
    REQUIRE(builder.addElement(fem::core::ElementType::Line3, 1, line).has_value());
    auto mesh = builder.build();
    REQUIRE(mesh.has_value());
    fem::core::Model model;
    model.mesh = std::make_shared<const fem::core::Mesh>(std::move(*mesh));
    model.materials.push_back(fem::core::test::steel());
    model.sections.push_back(fem::core::test::genericSection());
    model.assignments.push_back({.elements = fem::core::ElementIds{{1}},
                                 .kind = ElementKind::Beam3D,
                                 .material = "Steel",
                                 .section = "S",
                                 .theory = fem::core::BeamTheory::Timoshenko,
                                 .curved = curved});
    fem::core::test::fixAll(model, {1}, ElementKind::Beam3D);
    model.nodalForces.push_back({.nodes = fem::core::NodeIds{{2}}, .force = Vec(1e3, -2e3, 5e2)});
    return model;
}

// Every beam of the geometry is placed as in the analysis.
void samePlaces(const fem::core::Model& model)
{
    const fem::core::StaticResult result = fem::core::test::solve(model);
    const auto geometry = fem::core::geometryOf(model);
    REQUIRE(geometry.has_value());
    const fem::core::ModelGeometry& g = geometry.value();
    REQUIRE(g.beams.size() == result.beams.size());
    for (std::size_t e = 0; e < g.beams.size(); ++e) {
        CAPTURE(e);
        const auto& analysed = result.beams[e];
        const auto& placed = g.beams[e];
        REQUIRE(analysed.has_value() == placed.has_value());
        if (!analysed || !placed) {
            continue;
        }
        const BeamResult& a = *analysed;
        const BeamResult& p = *placed;
        CHECK(std::abs(a.length() - p.length()) <= 1e-12 * a.length());
        for (const double t : {0.0, 0.25, 0.5, 0.8, 1.0}) {
            const double x = t * a.length();
            CAPTURE(x);
            const fem::core::BeamPlacement pa = a.placementAt(x);
            const fem::core::BeamPlacement pp = p.placementAt(x);
            CHECK((pa.position - pp.position).norm() <= 1e-12 * std::max(1.0, pa.position.norm()));
            CHECK((pa.axes - pp.axes).norm() <= 1e-12);
            // No displacement in the geometry.
            CHECK(p.at(x).displacement.norm() == 0.0);
        }
    }
}

} // namespace

// REQ-013-08: straight beams with offsets, arcs, Line3 and trusses.
TEST_CASE("the bars of a model without an analysis", "[core][geometry]")
{
    using namespace fem::core::test;
    SECTION("straight beams with rigid offsets and a roll")
    {
        const TrussSpec spec{.nodes = {Vec(0, 0, 0), Vec(4, 1, 0.5), Vec(4, 1, 3.5)},
                             .bars = {{0, 1}, {1, 2}},
                             .lineGroups = {},
                             .pointGroups = {}};
        fem::core::Model model = beamModel(spec, ElementKind::Beam3D);
        model.assignments.front().rollAngle = 0.5;
        model.rigidOffsets.push_back({.elements = fem::core::ElementIds{{1}},
                                      .start = Vec(0.1, -0.2, 0.05),
                                      .end = Vec(-0.1, 0.0, 0.0)});
        fixAll(model, {1}, ElementKind::Beam3D);
        model.nodalForces.push_back({.nodes = fem::core::NodeIds{{3}}, .force = Vec(1e3, 0, 0)});
        samePlaces(model);
    }
    SECTION("an arc and a Line3")
    {
        samePlaces(quarterRing(2.0, fem::core::CurvedFormulation::Arc));
        samePlaces(quarterRing(2.0, fem::core::CurvedFormulation::Isoparametric));
    }
    SECTION("a truss, and the sections of the bars")
    {
        const TrussSpec spec{.nodes = {Vec(0, 0, 0), Vec(3, 4, 0), Vec(6, 0, 0)},
                             .bars = {{0, 1}, {1, 2}, {0, 2}},
                             .lineGroups = {},
                             .pointGroups = {}};
        fem::core::Model model = beamModel(spec, ElementKind::Truss2D);
        restrain(model, {1}, {fem::core::DofType::U, fem::core::DofType::V});
        restrain(model, {3}, {fem::core::DofType::V});
        const auto geometry = fem::core::geometryOf(model);
        REQUIRE(geometry.has_value());
        const fem::core::ModelGeometry& g = geometry.value();
        for (std::size_t e = 0; e < 3; ++e) {
            CHECK_FALSE(g.beams[e].has_value());
            CHECK(g.axialForce[e] == 0.0);
            CHECK(g.sections[e] == "S");
        }
        // Sampled as a result: the chords, nothing moves.
        const fem::core::ShapeSamples shape =
            fem::core::sampleShape(g.fields(), {.perBeam = 0, .threads = 0, .frames = true});
        CHECK(shape.bars.size() == 3);
        for (const Vec& d : shape.displacements) {
            CHECK(d.norm() == 0.0);
        }
        CHECK((shape.axes[0].col(0) - Vec(0.6, 0.8, 0.0)).norm() <= 1e-15);
    }
    SECTION("an element without an assignment is left out")
    {
        const TrussSpec spec{.nodes = {Vec(0, 0, 0), Vec(4, 0, 0), Vec(8, 0, 0)},
                             .bars = {{0, 1}, {1, 2}},
                             .lineGroups = {},
                             .pointGroups = {}};
        fem::core::Model model = beamModel(spec, ElementKind::Beam2D);
        model.assignments.front().elements = fem::core::ElementIds{{1}};
        const auto geometry = fem::core::geometryOf(model);
        REQUIRE(geometry.has_value());
        CHECK(geometry->beams[0].has_value());
        CHECK_FALSE(geometry->beams[1].has_value());
        CHECK(std::isnan(geometry->axialForce[1]));
        CHECK(geometry->sections[1].empty());
    }
    SECTION("without a mesh")
    {
        CHECK_FALSE(fem::core::geometryOf(fem::core::Model{}).has_value());
    }
}
