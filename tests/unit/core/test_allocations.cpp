// REQ-006-05: evaluating shape functions and element geometry does not
// allocate; REQ-006-12: nor do the truss element of 007 and the beam element
// of 008. A test executable of its own, because it replaces the global
// operator new to count the allocations.

#include <fem/core/beam_element.hpp>
#include <fem/core/beam_iso.hpp>
#include <fem/core/beam_state.hpp>
#include <fem/core/element_type.hpp>
#include <fem/core/isoparametric.hpp>
#include <fem/core/plane_element.hpp>
#include <fem/core/quadrature.hpp>
#include <fem/core/shape_functions.hpp>
#include <fem/core/shell_element.hpp>
#include <fem/core/solid_element.hpp>
#include <fem/core/truss_element.hpp>

#include <catch2/catch_test_macros.hpp>

#include <array>
#include <atomic>
#include <cmath>
#include <cstddef>
#include <cstdlib>
#include <memory>
#include <new>

namespace {

std::atomic<bool> gCounting{false};
std::atomic<long> gAllocations{0};

} // namespace

// NOLINTBEGIN(cppcoreguidelines-no-malloc)
// NOLINTBEGIN(cppcoreguidelines-owning-memory)
// NOLINTBEGIN(misc-new-delete-overloads)
void* operator new(std::size_t size)
{
    if (gCounting) {
        ++gAllocations;
    }
    if (void* p = std::malloc(size == 0 ? 1 : size)) {
        return p;
    }
    throw std::bad_alloc();
}

void operator delete(void* p) noexcept
{
    std::free(p);
}

void operator delete(void* p, std::size_t /*size*/) noexcept
{
    std::free(p);
}
// NOLINTEND(misc-new-delete-overloads)
// NOLINTEND(cppcoreguidelines-owning-memory)
// NOLINTEND(cppcoreguidelines-no-malloc)

TEST_CASE("shape functions and geometry do not allocate", "[core][allocations]")
{
    const auto types = {fem::core::ElementType::Line3,   fem::core::ElementType::Tri6,
                        fem::core::ElementType::Quad8,   fem::core::ElementType::Tet10,
                        fem::core::ElementType::Hex27,   fem::core::ElementType::Wedge15,
                        fem::core::ElementType::Pyramid5};
    fem::core::ShapeValues values;
    fem::core::ElementNodes nodes;
    // First calls prepare the tables (allowed to allocate).
    for (const auto type : types) {
        fem::core::evaluateShape(type, {0.1, 0.1, 0.1}, values);
        (void)fem::core::quadrature(fem::core::elementTypeInfo(type).family, 2);
    }

    double sink = 0.0;
    gCounting = true;
    for (const auto type : types) {
        const auto reference = fem::core::referenceNodeCoordinates(type);
        nodes.type = type;
        nodes.count = static_cast<int>(reference.size());
        for (std::size_t i = 0; i < reference.size(); ++i) {
            nodes.x.at(i) = Eigen::Vector3d(reference[i][0], reference[i][1], reference[i][2]) +
                            Eigen::Vector3d(0.0, 0.0, 0.01 * static_cast<double>(i));
        }
        const auto family = fem::core::elementTypeInfo(type).family;
        for (const auto& point : fem::core::quadrature(family, 2)) {
            fem::core::evaluateShape(type, point.xi, values);
            sink += values.n[0];
            const auto g = fem::core::evaluateGeometry(nodes, point.xi);
            sink += g ? g->measure : 0.0;
        }
    }
    gCounting = false;
    CHECK(gAllocations == 0);
    CHECK(sink != 0.0);
}

TEST_CASE("the truss element does not allocate", "[core][allocations]")
{
    // On the stack: a heap vector here trips GCC's mismatched-new-delete
    // check against the counting operator new above.
    const std::array<fem::core::BarData, 1> bars{};
    const fem::core::TrussElement element(fem::core::ElementKind::Truss3D, bars);
    fem::core::ElementNodes nodes;
    nodes.type = fem::core::ElementType::Line2;
    nodes.count = 2;
    nodes.x[0] = Eigen::Vector3d(0.0, 0.0, 0.0);
    nodes.x[1] = Eigen::Vector3d(1.0, 2.0, 3.0);
    Eigen::MatrixXd matrix = Eigen::MatrixXd::Zero(6, 6);
    Eigen::VectorXd vector = Eigen::VectorXd::Zero(6);

    gAllocations = 0;
    gCounting = true;
    const bool computed = element.compute(nodes, 0, matrix, vector).has_value();
    gCounting = false;
    CHECK(computed);
    CHECK(gAllocations == 0);
}

TEST_CASE("the beam element does not allocate", "[core][allocations]")
{
    // With connections (internal dofs), offsets, a shear centre and a
    // foundation: every branch of compute().
    std::array<fem::core::BeamData, 1> beams{};
    fem::core::BeamData& beam = beams[0];
    beam.axial = 1e6;
    beam.torsional = 1e3;
    beam.bendingY = beam.bendingZ = 1e4;
    beam.shearY = beam.shearZ = 1e5;
    beam.shearCentre = Eigen::Vector2d(0.01, 0.02);
    beam.offsets[0] = Eigen::Vector3d(0.1, 0.0, 0.0);
    beam.springs[1][5] = 0.0;
    beam.springs[1][4] = 1e4;
    beam.foundation = Eigen::Vector4d(1.0, 2.0, 3.0, 4.0);
    const fem::core::BeamElement element(fem::core::ElementKind::Beam3D, beams);
    fem::core::ElementNodes nodes;
    nodes.type = fem::core::ElementType::Line2;
    nodes.count = 2;
    nodes.x[0] = Eigen::Vector3d(0.0, 0.0, 0.0);
    nodes.x[1] = Eigen::Vector3d(3.0, 0.0, 0.0);
    Eigen::MatrixXd matrix = Eigen::MatrixXd::Zero(12, 12);
    Eigen::VectorXd vector = Eigen::VectorXd::Zero(12);

    gAllocations = 0;
    gCounting = true;
    const bool computed = element.compute(nodes, 0, matrix, vector).has_value();
    gCounting = false;
    CHECK(computed);
    CHECK(gAllocations == 0);
}

// ADR 0006: the exponential of the exact beam works on the stack.
TEST_CASE("the matrix exponential does not allocate", "[core][allocations]")
{
    const int n = fem::core::kMaxStates;
    fem::core::StateMatrix m = fem::core::StateMatrix::Zero(n, n);
    for (int i = 0; i + 1 < n; ++i) {
        m(i, i + 1) = 3.0;
        m(i + 1, i) = -1.0;
    }
    gAllocations = 0;
    gCounting = true;
    const fem::core::StateMatrix e = fem::core::matrixExponential(m);
    gCounting = false;
    CHECK(std::isfinite(e.norm()));
    CHECK(gAllocations == 0);
}

// REQ-008b: the exact beam element, with warping, springs and a span load,
// computes on the stack.
TEST_CASE("the exact beam element does not allocate", "[core][allocations]")
{
    std::array<fem::core::BeamData, 1> beams{};
    fem::core::BeamData& beam = beams[0];
    beam.axial = 1e6;
    beam.torsional = 1e3;
    beam.bendingY = beam.bendingZ = 1e4;
    beam.shearY = beam.shearZ = 1e5;
    beam.warpingStiffness = 50.0;
    beam.shearCentre = Eigen::Vector2d(0.01, 0.02);
    beam.springs[1][5] = 0.0;
    beam.warpingSprings[1] = 0.0;
    beam.curvature = Eigen::Vector3d(0.0, 0.1, 0.2);
    // Feature 008d: a full reference profile, varying, read through its
    // shared pointer (made before the counting).
    fem::core::ReferenceProfile profile;
    profile.count = 2 * fem::core::kMaxReferenceParts;
    for (int i = 0; i < profile.count; ++i) {
        profile.values.at(static_cast<std::size_t>(i)) = {
            .n = -10.0 - i, .vy = 1.0, .vz = 2.0, .t = 3.0, .my = 4.0 + i, .mz = 5.0 - i};
    }
    beam.reference = std::make_shared<const fem::core::ReferenceProfile>(profile);
    std::array<fem::core::SpanLoads, 1> loads{};
    const fem::core::ExactBeamElement element(fem::core::ElementKind::Beam3D, beams, loads);
    fem::core::ElementNodes nodes;
    nodes.type = fem::core::ElementType::Line2;
    nodes.count = 2;
    nodes.x[0] = Eigen::Vector3d(0.0, 0.0, 0.0);
    nodes.x[1] = Eigen::Vector3d(3.0, 0.0, 0.0);
    Eigen::MatrixXd matrix = Eigen::MatrixXd::Zero(12, 12);
    Eigen::VectorXd vector = Eigen::VectorXd::Zero(12);

    gAllocations = 0;
    gCounting = true;
    const bool computed = element.compute(nodes, 0, matrix, vector).has_value();
    gCounting = false;
    CHECK(computed);
    CHECK(gAllocations == 0);
}

// REQ-008b-14: the isoparametric element, with a spring, an offset, a
// foundation and loads, computes on the stack; feature 008d (T24), also with
// the full reference state.
TEST_CASE("the isoparametric beam element does not allocate", "[core][allocations]")
{
    std::array<fem::core::IsoBeamData, 1> beams{};
    fem::core::IsoBeamData& data = beams[0];
    data.beam.axial = 1e6;
    data.beam.torsional = 1e3;
    data.beam.bendingY = data.beam.bendingZ = 1e4;
    data.beam.shearY = data.beam.shearZ = 1e5;
    data.beam.shearCentre = Eigen::Vector2d(0.01, 0.02);
    data.beam.springs[1][5] = 0.0;
    data.beam.offsets[0] = Eigen::Vector3d(0.05, 0.0, 0.0);
    data.beam.foundation = Eigen::Vector4d(1.0, 2.0, 3.0, 4.0);
    data.loads.distributed.push_back({.axes = fem::core::Axes::Local,
                                      .startValue = Eigen::Vector3d(0.0, 1.0, 0.0),
                                      .endValue = Eigen::Vector3d(0.0, 2.0, 0.0),
                                      .from = 0.1,
                                      .to = 1.0,
                                      .point = Eigen::Vector2d(0.03, 0.0)});
    // Feature 008d (T24): the six forces of the reference state, a load
    // factor (the load at a height) and the Wagner properties.
    fem::core::ReferenceProfile reference = fem::core::ReferenceProfile::constant(
        fem::core::ReferencePoint{.n = -5.0, .vy = 1.0, .vz = 2.0, .t = 3.0, .my = 4.0, .mz = 5.0});
    reference.loadFactor = 1.5;
    data.beam.reference = std::make_shared<const fem::core::ReferenceProfile>(reference);
    data.beam.polarRadius2 = 0.02;
    data.beam.monosymmetryY = 0.01;
    data.beam.monosymmetryZ = -0.02;
    fem::core::ElementNodes nodes;
    nodes.type = fem::core::ElementType::Line3;
    nodes.count = 3;
    nodes.x[0] = Eigen::Vector3d(0.0, 0.0, 0.0);
    nodes.x[1] = Eigen::Vector3d(2.0, 1.0, 0.0);
    nodes.x[2] = Eigen::Vector3d(1.1, 0.8, 0.0);
    // Feature 008d: also with warping, a spring at one end and the other
    // continuous (20 dofs: 7 at the middle and the continuous end).
    for (const bool warping : {false, true}) {
        INFO("warping " << warping);
        if (warping) {
            data.beam.warpingStiffness = 50.0;
            data.beam.warpingSprings = {30.0, 0.0};
            data.beam.warpingContinuous = {false, true};
        }
        const fem::core::IsoBeamElement element(fem::core::ElementKind::Beam3D, beams, warping,
                                                {false, warping});
        const Eigen::Index size = warping ? 20 : 18;
        Eigen::MatrixXd matrix = Eigen::MatrixXd::Zero(size, size);
        Eigen::VectorXd vector = Eigen::VectorXd::Zero(size);
        // The first call prepares the tables of the shape functions.
        REQUIRE(element.compute(nodes, 0, matrix, vector).has_value());

        gAllocations = 0;
        gCounting = true;
        const bool computed = element.compute(nodes, 0, matrix, vector).has_value();
        gCounting = false;
        CHECK(computed);
        CHECK(gAllocations == 0);
    }
}

// Feature 032 (REQ-032-01, 02): the mass of the 2D and 3D elements.
TEST_CASE("the mass of the continuum elements does not allocate", "[core][allocations]")
{
    const std::array<fem::core::PlaneData, 1> planes{};
    const std::array<fem::core::SolidData, 1> solids{};
    const fem::core::PlaneElement plane(planes);
    const fem::core::SolidElement solid(solids);
    Eigen::MatrixXd matrix = Eigen::MatrixXd::Zero(81, 81);
    for (const auto type : {fem::core::ElementType::Quad9, fem::core::ElementType::Hex27,
                            fem::core::ElementType::Pyramid13}) {
        const auto reference = fem::core::referenceNodeCoordinates(type);
        fem::core::ElementNodes nodes;
        nodes.type = type;
        nodes.count = static_cast<int>(reference.size());
        for (std::size_t i = 0; i < reference.size(); ++i) {
            nodes.x.at(i) = Eigen::Vector3d(reference[i][0], reference[i][1], reference[i][2]);
        }
        const bool flat = fem::core::elementTypeInfo(type).dimension == 2;
        for (const auto kind : {fem::core::MassKind::Consistent, fem::core::MassKind::Lumped}) {
            const auto computed = [&] {
                return flat ? plane.mass(nodes, 0, kind, matrix).has_value()
                            : solid.mass(nodes, 0, kind, matrix).has_value();
            };
            CHECK(computed()); // the first call prepares the tables
            gAllocations = 0;
            gCounting = true;
            const bool again = computed();
            gCounting = false;
            CHECK(again);
            CHECK(gAllocations == 0);
        }
    }
}

// Feature 035: the shell element, with its springs and every load, and its
// mass.
TEST_CASE("the shell element does not allocate", "[core][allocations]")
{
    std::array<fem::core::ShellData, 1> shells{};
    fem::core::ShellData& shell = shells[0];
    shell.youngsModulus = 1000.0;
    shell.poissonsRatio = 0.3;
    shell.thickness = 0.1;
    shell.density = 1.0;
    shell.freeStrain = 1e-3;
    shell.freeCurvature = 1e-3;
    shell.pressure = 1.0;
    shell.springAxes = fem::core::FaceAxes::NormalTangent;
    shell.spring = Eigen::Vector3d(1.0, 2.0, 0.0);
    shell.hasEdges = true;
    shell.edges[1].local = Eigen::Vector3d(1.0, 2.0, 3.0);
    shell.edges[2].moment = 1.0;
    const fem::core::ShellElement element(shells);
    fem::core::ElementNodes nodes;
    nodes.x[0] = Eigen::Vector3d(0.0, 0.0, 0.0);
    nodes.x[1] = Eigen::Vector3d(1.0, 0.0, 0.2);
    nodes.x[2] = Eigen::Vector3d(1.1, 1.0, 0.0);
    nodes.x[3] = Eigen::Vector3d(0.0, 0.9, 0.1);
    for (const int count : {3, 4}) {
        nodes.type = count == 3 ? fem::core::ElementType::Tri3 : fem::core::ElementType::Quad4;
        nodes.count = count;
        const Eigen::Index size = Eigen::Index{6} * count;
        Eigen::MatrixXd matrix = Eigen::MatrixXd::Zero(size, size);
        Eigen::VectorXd vector = Eigen::VectorXd::Zero(size);
        gAllocations = 0;
        gCounting = true;
        const bool computed = element.compute(nodes, 0, matrix, vector).has_value();
        const bool weighed =
            element.mass(nodes, 0, fem::core::MassKind::Consistent, matrix).has_value();
        gCounting = false;
        CHECK(computed);
        CHECK(weighed);
        CHECK(gAllocations == 0);
    }
}
