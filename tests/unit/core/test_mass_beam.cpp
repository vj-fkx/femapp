// Feature 032, T03 (REQ-032-04 to 07, 11; NFR-032-01, 02): the mass of the
// straight and of the exact beams: textbook matrices, rigid motions, releases,
// offsets, arcs, warping, and frequencies against closed forms.

#include "beam_models.hpp"
#include "detail/static_stages.hpp"

#include <fem/core/beam_element.hpp>
#include <fem/core/beam_state.hpp>
#include <fem/core/mass_matrix.hpp>
#include <fem/core/mesh_builder.hpp>

#include <catch2/catch_test_macros.hpp>

#include <Eigen/Core>
#include <Eigen/Eigenvalues>
#include <Eigen/Geometry>
#include <array>
#include <cmath>
#include <cstddef>
#include <functional>
#include <memory>
#include <numbers>
#include <optional>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

using fem::core::BarEnd;
using fem::core::BeamData;
using fem::core::BeamTheory;
using fem::core::DofType;
using fem::core::ElementIds;
using fem::core::ElementKind;
using fem::core::ElementNodes;
using fem::core::ElementType;
using fem::core::ExternalId;
using fem::core::MassKind;
using fem::core::Model;
using fem::core::SpanLoads;
using fem::core::detail::StaticProblem;
using fem::core::test::kArea;
using fem::core::test::kE;
using fem::core::test::kG;
using fem::core::test::kIy;
using fem::core::test::kIz;
using fem::core::test::kJ;
using fem::core::test::kShearArea;
using fem::core::test::near;
using Matrix = Eigen::MatrixXd;
using Vec = Eigen::Vector3d;

namespace {

constexpr double kPi = std::numbers::pi;
constexpr double kRho = 7850.0;
constexpr double kLine = kRho * kArea;

// 3-point Gauss rule on [0, 1].
constexpr std::array<double, 3> kPoints = {0.1127016653792583, 0.5, 0.8872983346207417};
constexpr std::array<double, 3> kWeights = {5.0 / 18.0, 8.0 / 18.0, 5.0 / 18.0};

// Steel, the generic section, from a to b, with the mass of the section.
BeamData straightBeam(const Vec& a, const Vec& b, BeamTheory theory = BeamTheory::EulerBernoulli,
                      double roll = 0.0, ElementKind kind = ElementKind::Beam3D)
{
    BeamData beam;
    beam.axial = kE * kArea;
    beam.torsional = kG * kJ;
    beam.bendingY = kE * kIy;
    beam.bendingZ = kE * kIz;
    beam.mass.line = kLine;
    beam.mass.polar = kRho * (kIy + kIz);
    if (theory == BeamTheory::Timoshenko) {
        beam.shearY = kG * kShearArea;
        beam.shearZ = 0.6 * kG * kShearArea;
        beam.mass.rotaryY = kRho * kIy;
        beam.mass.rotaryZ = kRho * kIz;
    }
    const auto axes = fem::core::beamAxes(a, b, std::nullopt, roll, kind);
    REQUIRE(axes.has_value());
    beam.axes = beam.endAxes = axes.value_or(Eigen::Matrix3d::Identity());
    return beam;
}

// The same along the arc through a, m, b.
BeamData arcBeam(const Vec& a, const Vec& m, const Vec& b, BeamTheory theory, double roll = 0.0)
{
    const auto arc = fem::core::arcThrough(a, m, b);
    REQUIRE(arc.has_value());
    BeamData beam = straightBeam(a, a + arc->startTangent, theory, roll);
    beam.curvature = fem::core::arcCurvature(beam.axes, *arc);
    beam.arcLength = arc->length;
    beam.endAxes = fem::core::arcAxesAt(beam.axes, beam.curvature, arc->length);
    return beam;
}

int sizeOf(const BeamData& beam, ElementKind kind)
{
    return kind == ElementKind::Beam2D
               ? 6
               : 12 + (beam.warpingContinuous[0] ? 1 : 0) + (beam.warpingContinuous[1] ? 1 : 0);
}

Matrix massOf(const fem::core::ElementFormulation& element, const Vec& a, const Vec& b, int size,
              MassKind massKind)
{
    ElementNodes nodes;
    nodes.type = ElementType::Line2;
    nodes.count = 2;
    nodes.x[0] = a;
    nodes.x[1] = b;
    Matrix m = Matrix::Zero(size, size);
    REQUIRE(element.mass(nodes, 0, massKind, m).has_value());
    return m;
}

Matrix straightMass(const BeamData& beam, const Vec& a, const Vec& b, MassKind massKind,
                    ElementKind kind = ElementKind::Beam3D)
{
    const std::vector<BeamData> beams = {beam};
    return massOf(fem::core::BeamElement(kind, beams), a, b, sizeOf(beam, kind), massKind);
}

Matrix exactMass(const BeamData& beam, const Vec& a, const Vec& b, MassKind massKind,
                 ElementKind kind = ElementKind::Beam3D, const SpanLoads& load = {})
{
    const std::vector<BeamData> beams = {beam};
    const std::vector<SpanLoads> loads = {load};
    return massOf(fem::core::ExactBeamElement(kind, beams, loads, {}, beam.warpingContinuous), a, b,
                  sizeOf(beam, kind), massKind);
}

double difference(const Matrix& a, const Matrix& b)
{
    return (a - b).norm() / b.norm();
}

Eigen::Matrix3d skew(const Vec& r)
{
    Eigen::Matrix3d m;
    m << 0.0, -r.z(), r.y(), r.z(), 0.0, -r.x(), -r.y(), r.x(), 0.0;
    return m;
}

// The nodal values of the six rigid motions about the origin (the warping
// dofs stay at zero).
Matrix rigidMotions(const BeamData& beam, const Vec& a, const Vec& b)
{
    const int first = beam.warpingContinuous[0] ? 7 : 6;
    Matrix r = Matrix::Zero(sizeOf(beam, ElementKind::Beam3D), 6);
    for (int end = 0; end < 2; ++end) {
        const int o = end * first;
        r.block<3, 3>(o, 0).setIdentity();
        r.block<3, 3>(o, 3) = -skew(end == 0 ? a : b); // theta x r
        r.block<3, 3>(o + 3, 3).setIdentity();
    }
    return r;
}

// The mass matrix of the flexible length as a rigid body, about the origin,
// by a fine Gauss rule along the axis.
Matrix rigidMass(const BeamData& beam, const Vec& a, const Vec& b)
{
    const Vec start = a + beam.offsets[0];
    constexpr int kSlices = 200;
    const double h = fem::core::exactLength(beam, a, b) / kSlices;
    const double rate = beam.curvature.norm();
    Matrix m = Matrix::Zero(6, 6);
    for (int i = 0; i < kSlices; ++i) {
        for (std::size_t g = 0; g < kPoints.size(); ++g) {
            const double s = (i + kPoints.at(g)) * h;
            const Eigen::Matrix3d axes = fem::core::arcAxesAt(beam.axes, beam.curvature, s);
            Vec at = start + s * beam.axes.col(0);
            if (rate > 0.0) {
                const Vec normal = beam.axes * beam.curvature / rate;
                const Vec centre = start + normal.cross(beam.axes.col(0)) / rate;
                at = centre + Eigen::AngleAxisd(rate * s, normal) * (start - centre);
            }
            Matrix motion = Matrix::Zero(3, 6);
            motion.leftCols<3>().setIdentity();
            motion.rightCols<3>() = -skew(at);
            m += kWeights.at(g) * h * beam.mass.line * motion.transpose() * motion;
            const Vec section(beam.mass.polar, beam.mass.rotaryY, beam.mass.rotaryZ);
            m.bottomRightCorner<3, 3>() +=
                kWeights.at(g) * h * axes * section.asDiagonal() * axes.transpose();
        }
    }
    return m;
}

struct Case
{
    std::string name;
    BeamData beam;
    Vec a;
    Vec b;
    bool straight = false; // also for BeamElement
};

// Inclined bars and arcs with everything that must keep a rigid motion exact.
std::vector<Case> rigidCases()
{
    const Vec a(1.0, -2.0, 0.5);
    const Vec b(3.5, 1.0, 2.0);
    const double rigid = fem::core::kRigid;
    std::vector<Case> cases;
    for (const BeamTheory theory : {BeamTheory::EulerBernoulli, BeamTheory::Timoshenko}) {
        const std::string suffix = theory == BeamTheory::Timoshenko ? ", Timoshenko" : "";
        BeamData plain = straightBeam(a, b, theory, 0.4);
        plain.shearCentre = Eigen::Vector2d(0.05, -0.08);
        cases.push_back(
            {.name = "straight" + suffix, .beam = plain, .a = a, .b = b, .straight = true});

        const Vec oa(0.3, 0.1, -0.2);
        const Vec ob(-0.1, 0.4, 0.25);
        BeamData offsets = straightBeam(a + oa, b + ob, theory, 0.4);
        offsets.shearCentre = plain.shearCentre;
        offsets.offsets = {oa, ob};
        cases.push_back(
            {.name = "offsets" + suffix, .beam = offsets, .a = a, .b = b, .straight = true});

        BeamData joints = offsets;
        joints.springs[0] = {rigid, 3e6, rigid, rigid, 0.0, 2e5};
        joints.springs[1] = {5e8, rigid, rigid, 1e5, rigid, 0.0};
        cases.push_back({.name = "offsets, releases and springs" + suffix,
                         .beam = joints,
                         .a = a,
                         .b = b,
                         .straight = true});

        BeamData warping = joints;
        warping.warpingStiffness = kE * 3.0e-7;
        warping.mass.warping = kRho * 3.0e-7;
        warping.warpingContinuous = {true, false};
        warping.warpingSprings = {0.0, 4e4};
        cases.push_back(
            {.name = "warping" + suffix, .beam = warping, .a = a, .b = b, .straight = false});

        const Vec m(2.6, -1.0, 0.7);
        BeamData arc = arcBeam(a, m, b, theory, 0.7);
        arc.shearCentre = plain.shearCentre;
        cases.push_back({.name = "arc" + suffix, .beam = arc, .a = a, .b = b, .straight = false});

        BeamData full = arcBeam(a + oa, m, b + ob, theory, 0.7);
        full.offsets = {oa, ob};
        full.shearCentre = plain.shearCentre;
        full.springs = joints.springs;
        cases.push_back({.name = "arc, offsets, releases and springs" + suffix,
                         .beam = full,
                         .a = a,
                         .b = b,
                         .straight = false});

        full.warpingStiffness = kE * 3.0e-7;
        full.mass.warping = kRho * 3.0e-7;
        full.warpingContinuous = {true, true};
        cases.push_back(
            {.name = "arc with warping" + suffix, .beam = full, .a = a, .b = b, .straight = false});
    }
    return cases;
}

} // namespace

TEST_CASE("REQ-032-04: the consistent mass of the Euler-Bernoulli beam", "[core][beam][mass]")
{
    const double l = 3.0;
    const Vec a = Vec::Zero();
    const Vec b(l, 0.0, 0.0);
    Eigen::Matrix4d textbook;                          // v1, t1, v2, t2
    textbook << 156.0, 22.0 * l, 54.0, -13.0 * l,      //
        22.0 * l, 4.0 * l * l, 13.0 * l, -3.0 * l * l, //
        54.0, 13.0 * l, 156.0, -22.0 * l,              //
        -13.0 * l, -3.0 * l * l, -22.0 * l, 4.0 * l * l;
    textbook *= kLine * l / 420.0;
    const auto bar = [l](double perLength) {
        Eigen::Matrix2d m;
        m << 2.0, 1.0, 1.0, 2.0;
        return Eigen::Matrix2d(m * perLength * l / 6.0);
    };

    // In the plane.
    const std::array<int, 4> flat = {1, 2, 4, 5};
    const std::array<int, 2> flatAxial = {0, 3};
    const BeamData plane = straightBeam(a, b, BeamTheory::EulerBernoulli, 0.0, ElementKind::Beam2D);
    Matrix expected = Matrix::Zero(6, 6);
    expected(flat, flat) = textbook;
    expected(flatAxial, flatAxial) = bar(kLine);
    CHECK(difference(straightMass(plane, a, b, MassKind::Consistent, ElementKind::Beam2D),
                     expected) <= 1e-14);
    CHECK(difference(exactMass(plane, a, b, MassKind::Consistent, ElementKind::Beam2D), expected) <=
          1e-12);

    // In space: the same in both planes, with ry = -dw/dx.
    const BeamData beam = straightBeam(a, b);
    expected = Matrix::Zero(12, 12);
    const std::array<int, 4> xy = {1, 5, 7, 11};
    const std::array<int, 4> xz = {2, 4, 8, 10};
    const std::array<int, 2> axial = {0, 6};
    const std::array<int, 2> twist = {3, 9};
    const Eigen::Vector4d flip(1.0, -1.0, 1.0, -1.0);
    expected(xy, xy) = textbook;
    expected(xz, xz) = flip.asDiagonal() * textbook * flip.asDiagonal();
    expected(axial, axial) = bar(kLine);
    expected(twist, twist) = bar(kRho * (kIy + kIz));
    CHECK(difference(straightMass(beam, a, b, MassKind::Consistent), expected) <= 1e-14);
    CHECK(difference(exactMass(beam, a, b, MassKind::Consistent), expected) <= 1e-12);
}

TEST_CASE("REQ-032-05: the consistent mass of the Timoshenko beam", "[core][beam][mass]")
{
    // Friedman and Kosmatka, 1993: the translation and the rotary inertia.
    const double l = 0.9;
    const Vec a = Vec::Zero();
    const Vec b(l, 0.0, 0.0);
    const BeamData beam = straightBeam(a, b, BeamTheory::Timoshenko, 0.0, ElementKind::Beam2D);
    const double p = 12.0 * beam.bendingZ / (beam.shearY * l * l);
    REQUIRE(p > 0.1); // the shear matters
    const auto symmetric = [l](double d1, double c12, double c13, double c14, double d2,
                               double c24) {
        Eigen::Matrix4d m;
        m << d1, c12 * l, c13, c14 * l,                 //
            c12 * l, d2 * l * l, -c14 * l, c24 * l * l, //
            c13, -c14 * l, d1, -c12 * l,                //
            c14 * l, c24 * l * l, -c12 * l, d2 * l * l;
        return m;
    };
    const double p2 = p * p;
    const Eigen::Matrix4d translation =
        symmetric(70 * p2 + 147 * p + 78, (35 * p2 + 77 * p + 44) / 4, 35 * p2 + 63 * p + 27,
                  -(35 * p2 + 63 * p + 26) / 4, (7 * p2 + 14 * p + 8) / 4,
                  -(7 * p2 + 14 * p + 6) / 4) *
        kLine * l / (210.0 * (1 + p) * (1 + p));
    const Eigen::Matrix4d rotary =
        symmetric(36, 3 - 15 * p, -36, 3 - 15 * p, 10 * p2 + 5 * p + 4, 5 * p2 - 5 * p - 1) * kRho *
        kIz / (30.0 * (1 + p) * (1 + p) * l);
    const std::array<int, 4> flat = {1, 2, 4, 5};
    const Eigen::Matrix4d expected = translation + rotary;
    const Matrix m = straightMass(beam, a, b, MassKind::Consistent, ElementKind::Beam2D);
    CHECK(difference(m(flat, flat), expected) <= 1e-13);
    const Matrix e = exactMass(beam, a, b, MassKind::Consistent, ElementKind::Beam2D);
    CHECK(difference(e(flat, flat), expected) <= 1e-12);
}

TEST_CASE("NFR-032-01: rigid motions of the beams", "[core][beam][mass]")
{
    for (const Case& item : rigidCases()) {
        const Matrix r = rigidMotions(item.beam, item.a, item.b);
        const Matrix body = rigidMass(item.beam, item.a, item.b);
        const double mass = item.beam.mass.line * fem::core::exactLength(item.beam, item.a, item.b);
        const auto check = [&](const Matrix& consistent, const Matrix& lumped) {
            const Eigen::Matrix3d whole = mass * Eigen::Matrix3d::Identity();
            const Matrix c = r.transpose() * consistent * r;
            const Matrix d = r.transpose() * lumped * r;
            const double translation = (c.topLeftCorner<3, 3>() - whole).norm() / mass;
            INFO(item.name << ": translation " << translation << ", all " << difference(c, body));
            CHECK(translation <= 1e-12);
            CHECK(difference(c, body) <= 1e-10);
            CHECK((d.topLeftCorner<3, 3>() - whole).norm() <= 1e-12 * mass);
        };
        check(exactMass(item.beam, item.a, item.b, MassKind::Consistent),
              exactMass(item.beam, item.a, item.b, MassKind::Lumped));
        if (item.straight) {
            check(straightMass(item.beam, item.a, item.b, MassKind::Consistent),
                  straightMass(item.beam, item.a, item.b, MassKind::Lumped));
        }
    }
}

TEST_CASE("REQ-032-04, 07: the beam masses are symmetric, semidefinite or definite, and the "
          "lumped one by node",
          "[core][beam][mass]")
{
    for (const Case& item : rigidCases()) {
        INFO(item.name);
        const Matrix consistent = exactMass(item.beam, item.a, item.b, MassKind::Consistent);
        const Matrix lumped = exactMass(item.beam, item.a, item.b, MassKind::Lumped);
        for (const Matrix* m : {&consistent, &lumped}) {
            CHECK((*m - m->transpose()).norm() <= 1e-15 * m->norm());
        }
        const auto eigenvalues = [](const Matrix& m) {
            return Eigen::VectorXd(Eigen::SelfAdjointEigenSolver<Matrix>(m).eigenvalues());
        };
        const Eigen::VectorXd c = eigenvalues(consistent);
        CHECK(c.minCoeff() >= -1e-14 * c.maxCoeff());
        CHECK(eigenvalues(lumped).minCoeff() > 0.0);
        const int first = item.beam.warpingContinuous[0] ? 7 : 6;
        CHECK(lumped.topRightCorner(first, lumped.cols() - first).isZero(0.0));
        if (item.straight) {
            CHECK(difference(straightMass(item.beam, item.a, item.b, MassKind::Lumped), lumped) <=
                  1e-15);
            // The exact straight beam is the same element.
            CHECK(difference(straightMass(item.beam, item.a, item.b, MassKind::Consistent),
                             consistent) <= 1e-9);
        }
        // The releases do not change the lumped mass.
        BeamData rigid = item.beam;
        rigid.springs = BeamData{}.springs;
        CHECK(exactMass(rigid, item.a, item.b, MassKind::Lumped) == lumped);
    }
}

TEST_CASE("REQ-032-07: the lumped mass of a straight beam", "[core][beam][mass]")
{
    const double l = 3.0;
    const Vec a = Vec::Zero();
    const Vec b(l, 0.0, 0.0);
    BeamData beam = straightBeam(a, b, BeamTheory::Timoshenko);
    beam.warpingStiffness = kE * 3.0e-7;
    beam.mass.warping = kRho * 3.0e-7;
    beam.warpingContinuous = {true, true};
    // The local y is the global Z: Iz bends about the global Y.
    const double half = l / 2.0;
    const double bending = kLine * l * l * l / 78.0;
    Eigen::VectorXd both(14);
    both.head<7>() << kLine * half, kLine * half, kLine * half, kRho * (kIy + kIz) * half,
        kRho * kIz * half, kRho * kIy * half, kRho * 3.0e-7 * half;
    both.tail<7>() = both.head<7>().eval();
    CHECK(difference(exactMass(beam, a, b, MassKind::Lumped), Matrix(both.asDiagonal())) <= 1e-14);

    // The warping of an end without a dof goes to the other end, unless it is
    // restrained.
    beam.warpingContinuous = {true, false};
    for (const double spring : {0.0, 1e4, fem::core::kRigid}) {
        beam.warpingSprings = {0.0, spring};
        const double length = spring == fem::core::kRigid ? half : l;
        const Matrix m = exactMass(beam, a, b, MassKind::Lumped);
        CHECK(near(m(6, 6), kRho * 3.0e-7 * length, 1e-14));
    }

    const BeamData plane = straightBeam(a, b, BeamTheory::EulerBernoulli, 0.0, ElementKind::Beam2D);
    Eigen::VectorXd flat(6);
    flat << kLine * half, kLine * half, bending, kLine * half, kLine * half, bending;
    for (const Matrix& f : {straightMass(plane, a, b, MassKind::Lumped, ElementKind::Beam2D),
                            exactMass(plane, a, b, MassKind::Lumped, ElementKind::Beam2D)}) {
        CHECK(difference(f, Matrix(flat.asDiagonal())) <= 1e-14);
    }
}

TEST_CASE("REQ-032-06: the mass of a beam with a hinge is condensed", "[core][beam][mass]")
{
    // The propped beam: v1, v2, rz2 with the moment of the first end free.
    const double l = 2.5;
    const Vec a = Vec::Zero();
    const Vec b(l, 0.0, 0.0);
    const auto straight = [&](const BeamData& beam) {
        return straightMass(beam, a, b, MassKind::Consistent, ElementKind::Beam2D);
    };
    BeamData beam = straightBeam(a, b, BeamTheory::EulerBernoulli, 0.0, ElementKind::Beam2D);
    const Matrix fixed = straight(beam);
    beam.springs[0][5] = 0.0;
    Matrix expected = Matrix::Zero(6, 6);
    const std::array<int, 3> used = {1, 4, 5};
    Eigen::Matrix3d propped;
    propped << 99.0, 58.5, -16.5 * l, 58.5, 204.0, -36.0 * l, -16.5 * l, -36.0 * l, 8.0 * l * l;
    expected(used, used) = propped * kLine * l / 420.0;
    expected(0, 0) = expected(3, 3) = kLine * l / 3.0;
    expected(0, 3) = expected(3, 0) = kLine * l / 6.0;
    CHECK(difference(straight(beam), expected) <= 1e-13);
    CHECK(difference(exactMass(beam, a, b, MassKind::Consistent, ElementKind::Beam2D), expected) <=
          1e-12);
    // A stiff spring is a rigid connection; a soft one, the hinge.
    beam.springs[0][5] = 1e14;
    CHECK(difference(straight(beam), fixed) <= 1e-6);
    beam.springs[0][5] = 1e-3;
    CHECK(difference(straight(beam), expected) <= 1e-8);
}

TEST_CASE("REQ-032-04: the exact mass is the integral of the fields of the engine",
          "[core][beam][mass]")
{
    // The states of the engine for unit end dofs, on a rule finer than the
    // element's; bars of one part and of several (growth above 8 per part).
    const Vec a = Vec::Zero();
    const Vec b(4.0, 0.0, 0.0);
    BeamData warping = straightBeam(a, b, BeamTheory::Timoshenko);
    warping.shearCentre = Eigen::Vector2d(0.05, -0.08);
    warping.mass.warping = kRho * 1e-7;
    BeamData arc = arcBeam(a, Vec(2.0, 1.5, 0.3), b, BeamTheory::Timoshenko, 0.3);
    arc.shearCentre = warping.shearCentre;
    arc.warpingStiffness = kE * 1e-6;
    arc.mass.warping = kRho * 1e-6;
    BeamData foundation = straightBeam(a, b, BeamTheory::Timoshenko);
    foundation.foundation << 0.0, 5e8, 1e9, 0.0;
    std::vector<std::pair<std::string, BeamData>> cases = {{"arc", arc},
                                                           {"foundation", foundation}};
    // kL = L sqrt(GJ / E Iw)
    for (const double growth : {0.4, 1.4, 3.9, 7.9, 30.0}) {
        warping.warpingStiffness = warping.torsional * 16.0 / (growth * growth);
        cases.emplace_back("warping, kL = " + std::to_string(growth), warping);
    }
    for (const auto& [name, beam] : cases) {
        const double length = fem::core::exactLength(beam, a, b);
        const int n = 2 * fem::core::stateDofs(beam, false);
        constexpr int kSlices = 60;
        std::vector<double> positions;
        for (int i = 0; i < kSlices; ++i) {
            for (const double at : kPoints) {
                positions.push_back((i + at) * length / kSlices);
            }
        }
        std::vector<Matrix> fields(positions.size(), Matrix::Zero(7, n));
        std::vector<fem::core::BarState> states(positions.size());
        for (int j = 0; j < n; ++j) {
            const fem::core::StateBarVector unit = Eigen::VectorXd::Unit(n, j);
            fem::core::statesAt(beam, length, {}, false, unit, positions, fem::core::Side::After,
                                {}, states);
            for (std::size_t p = 0; p < positions.size(); ++p) {
                fields[p].col(j) << states[p].displacement, states[p].rotation, states[p].warping;
            }
        }
        Eigen::VectorXd line(7);
        line << beam.mass.line, beam.mass.line, beam.mass.line, beam.mass.polar, beam.mass.rotaryY,
            beam.mass.rotaryZ, beam.mass.warping;
        Matrix expected = Matrix::Zero(n, n);
        for (std::size_t p = 0; p < positions.size(); ++p) {
            expected += kWeights.at(p % 3) * length / kSlices * fields[p].transpose() *
                        line.asDiagonal() * fields[p];
        }
        const auto bar = fem::core::stateBarMass(beam, length, false);
        const auto reference = fem::core::stateBarMatrices(beam, length, {}, false);
        INFO(name << ": mass " << difference(bar.mass, expected) << ", stiffness "
                  << difference(bar.stiffness, reference.stiffness));
        CHECK(difference(bar.mass, expected) <= 1e-8);
        CHECK(difference(bar.stiffness, reference.stiffness) <= 1e-10);
    }
}

TEST_CASE("REQ-032-04: the mass of a flat arc tends to the straight beam", "[core][beam][mass]")
{
    const Vec a = Vec::Zero();
    const Vec b(3.0, 0.0, 0.0);
    const Matrix straight =
        straightMass(straightBeam(a, b, BeamTheory::Timoshenko), a, b, MassKind::Consistent);
    double previous = 0.0;
    for (const double sagitta : {1e-3, 1e-4, 1e-5}) {
        const BeamData arc = arcBeam(a, Vec(1.5, 0.0, sagitta), b, BeamTheory::Timoshenko);
        const double error = difference(exactMass(arc, a, b, MassKind::Consistent), straight);
        INFO("sagitta " << sagitta << ": " << error);
        CHECK(error <= 10.0 * sagitta);
        if (previous > 0.0) {
            CHECK(error < 0.2 * previous);
        }
        previous = error;
    }
}

TEST_CASE("REQ-032-11: the mass ignores the loads and the reference state", "[core][beam][mass]")
{
    fem::core::ReferenceProfile reference = fem::core::ReferenceProfile::constant(
        {.n = -3e5, .vy = 1e3, .vz = -2e3, .t = 500.0, .my = 4e3, .mz = -6e3});
    reference.loadFactor = 1.0;
    SpanLoads loads;
    fem::core::SpanPiece piece;
    piece.from = 0.3;
    piece.to = 2.0;
    piece.start << 1e2, -3e2, 2e2, 10.0;
    piece.end << 0.0, 5e2, -1e2, 0.0;
    piece.point = Eigen::Vector2d(0.0, 0.1);
    loads.pieces = {piece};
    loads.imposedStrain = 1e-4;
    for (const Case& item : rigidCases()) {
        INFO(item.name);
        BeamData loaded = item.beam;
        loaded.fixedEndLoads.setConstant(1e4);
        loaded.reference = std::make_shared<const fem::core::ReferenceProfile>(reference);
        CHECK(exactMass(loaded, item.a, item.b, MassKind::Consistent, ElementKind::Beam3D, loads) ==
              exactMass(item.beam, item.a, item.b, MassKind::Consistent));
        if (item.straight) {
            CHECK(straightMass(loaded, item.a, item.b, MassKind::Consistent) ==
                  straightMass(item.beam, item.a, item.b, MassKind::Consistent));
        }
    }
}

namespace {

// n equal bars from the origin along `direction`.
Model chain(int n, double length, const Vec& direction, ElementKind kind, BeamTheory theory)
{
    fem::core::test::TrussSpec spec;
    for (int i = 0; i <= n; ++i) {
        spec.nodes.emplace_back(direction.normalized() * length * i / n);
    }
    for (int i = 0; i < n; ++i) {
        spec.bars.push_back({i, i + 1});
    }
    return fem::core::test::beamModel(spec, kind, theory);
}

struct Modes
{
    Eigen::VectorXd values; // omega^2, increasing
    Matrix vectors;         // orthonormal in the mass
    Matrix mass;
    std::vector<std::pair<int, DofType>> dofs; // node and type per equation
};

Modes modesOf(const Model& model, MassKind kind)
{
    const auto problem = StaticProblem::prepare(model, {}, false);
    REQUIRE(problem.has_value());
    const auto stiffness = (*problem)->assemble();
    const auto mass = (*problem)->assembleMass(kind);
    REQUIRE(stiffness.has_value());
    REQUIRE(mass.has_value());
    const auto full = [](const fem::core::SparseMatrix& lower) {
        const Matrix dense(lower);
        return Matrix(dense.selfadjointView<Eigen::Lower>());
    };
    Modes modes;
    modes.mass = full(*mass);
    const Eigen::GeneralizedSelfAdjointEigenSolver<Matrix> solver(full(stiffness->matrix),
                                                                  modes.mass);
    REQUIRE(solver.info() == Eigen::Success);
    modes.values = solver.eigenvalues();
    modes.vectors = solver.eigenvectors();
    const fem::core::DofMap& map = (*problem)->dofs();
    modes.dofs.resize(static_cast<std::size_t>(mass->rows()));
    for (fem::core::DofIndex d = 0; d < map.size(); ++d) {
        if (const std::int32_t equation = map.equation(d); equation >= 0) {
            modes.dofs[static_cast<std::size_t>(equation)] = {static_cast<int>(map.nodeOf(d)),
                                                              map.typeOf(d)};
        }
    }
    return modes;
}

// omega^2 of the mode closest to the nodal field `shape`, in the mass.
double modeLike(const Modes& modes, const std::function<double(int, DofType)>& shape)
{
    Eigen::VectorXd field(modes.mass.rows());
    for (Eigen::Index i = 0; i < field.size(); ++i) {
        const auto& [node, type] = modes.dofs[static_cast<std::size_t>(i)];
        field(i) = shape(node, type);
    }
    Eigen::Index best = 0;
    (modes.vectors.transpose() * modes.mass * field).cwiseAbs().maxCoeff(&best);
    return modes.values(best);
}

// The relative errors of omega^2, signed, each mesh with twice the elements.
struct Study
{
    std::vector<double> errors;
    [[nodiscard]] double rate(std::size_t i) const
    {
        return std::log2(std::abs(errors[i] / errors[i + 1]));
    }
    [[nodiscard]] std::string text() const
    {
        std::ostringstream out;
        for (std::size_t i = 0; i < errors.size(); ++i) {
            out << errors[i];
            if (i + 1 < errors.size()) {
                out << " [" << rate(i) << "] ";
            }
        }
        return out.str();
    }
};

Study study(const std::vector<int>& counts, double exact, const std::function<double(int)>& value)
{
    Study s;
    for (const int n : counts) {
        s.errors.push_back(value(n) / exact - 1.0);
    }
    return s;
}

// From above, at `order`.
void checkConsistent(const Study& s, double order)
{
    INFO("consistent: " << s.text());
    for (const double e : s.errors) {
        CHECK(e > 0.0);
    }
    for (std::size_t i = 0; i + 1 < s.errors.size(); ++i) {
        CHECK(std::abs(s.rate(i) - order) <= 0.25);
    }
}

// Converging, at `order` or better, to `last` on the finest mesh.
void checkLumped(const Study& s, double order, double last)
{
    INFO("lumped: " << s.text());
    CHECK(std::abs(s.errors.back()) <= last);
    CHECK(s.rate(s.errors.size() - 2) >= order - 0.25);
}

// The first and second modes of a simply supported plane beam.
double supportedMode(int n, double length, BeamTheory theory, MassKind kind, int mode)
{
    Model model = chain(n, length, Vec::UnitX(), ElementKind::Beam2D, theory);
    fem::core::test::restrain(model, {1}, {DofType::U, DofType::V});
    fem::core::test::restrain(model, {static_cast<ExternalId>(n) + 1}, {DofType::V});
    return modeLike(modesOf(model, kind), [&](int node, DofType type) {
        return type == DofType::V ? std::sin(mode * kPi * node / n) : 0.0;
    });
}

} // namespace

TEST_CASE("NFR-032-02: the frequencies of the Euler-Bernoulli beam", "[core][beam][mass]")
{
    const double length = 6.0;
    const auto exact = [length](double beta) {
        return std::pow(beta / length, 4) * kE * kIz / kLine;
    };
    SECTION("simply supported")
    {
        for (const int mode : {1, 2}) {
            const auto computed = [&](MassKind kind) {
                return [&, kind](int n) {
                    return supportedMode(n, length, BeamTheory::EulerBernoulli, kind, mode);
                };
            };
            INFO("mode " << mode);
            const double value = exact(mode * kPi);
            checkConsistent(study({4, 8, 16}, value, computed(MassKind::Consistent)), 4.0);
            checkLumped(study({4, 8, 16, 32}, value, computed(MassKind::Lumped)), 2.0, 2e-2);
        }
    }
    SECTION("cantilever")
    {
        const double value = exact(1.8751040687119611);
        const auto computed = [&](MassKind kind) {
            return [&, kind](int n) {
                Model model =
                    chain(n, length, Vec::UnitX(), ElementKind::Beam2D, BeamTheory::EulerBernoulli);
                fem::core::test::fixAll(model, {1}, ElementKind::Beam2D);
                return modesOf(model, kind).values(0);
            };
        };
        checkConsistent(study({2, 4, 8, 16}, value, computed(MassKind::Consistent)), 4.0);
        checkLumped(study({4, 8, 16, 32}, value, computed(MassKind::Lumped)), 2.0, 2e-2);
    }
    SECTION("an inclined cantilever in space has the same frequencies")
    {
        const auto first = [&](const Vec& direction, MassKind kind) {
            Model model =
                chain(4, length, direction, ElementKind::Beam3D, BeamTheory::EulerBernoulli);
            fem::core::test::fixAll(model, {1}, ElementKind::Beam3D);
            return Eigen::VectorXd(modesOf(model, kind).values.head(8));
        };
        for (const MassKind kind : {MassKind::Consistent, MassKind::Lumped}) {
            const Eigen::VectorXd aligned = first(Vec::UnitX(), kind);
            const Eigen::VectorXd inclined = first(Vec(1.0, 1.0, 1.0), kind);
            CHECK((inclined - aligned).cwiseAbs().cwiseQuotient(aligned).maxCoeff() <= 1e-9);
        }
    }
}

TEST_CASE("NFR-032-02: the frequencies of the Timoshenko beam", "[core][beam][mass]")
{
    // omega^2 of the simply supported beam is the smaller root of
    // EI k^4 - (rho A + (rho I + EI rho A / G As) k^2) x + rho I rho A / G As x^2.
    const double length = 1.5;
    const double flexibility = 1.0 / (kG * kShearArea);
    const auto exact = [length, flexibility](int mode) {
        const double k = mode * kPi / length;
        const double ei = kE * kIz;
        const double c = ei * std::pow(k, 4);
        const double half = (kLine + (kRho * kIz + ei * kLine * flexibility) * k * k) / 2.0;
        return c / (half + std::sqrt(half * half - kRho * kIz * kLine * flexibility * c));
    };
    for (const int mode : {1, 2}) {
        const auto computed = [&](MassKind kind) {
            return [&, kind](int n) {
                return supportedMode(n, length, BeamTheory::Timoshenko, kind, mode);
            };
        };
        INFO("mode " << mode);
        // The shear and the rotary inertia matter.
        CHECK(exact(mode) < 0.9 * std::pow(mode * kPi / length, 4) * kE * kIz / kLine);
        // Order 2, not the 4 of Euler-Bernoulli: the static field has a constant
        // shear force in each element, against V' = -omega^2 rho A v. The energy
        // of that error is the relative one, with theta / v of the mode:
        // omega^2 rho A h^2 / (12 G As) / (1 + rho I theta^2 / rho A v^2).
        const Study s = study({4, 8, 16}, exact(mode), computed(MassKind::Consistent));
        checkConsistent(s, 2.0);
        const double k = mode * kPi / length;
        const double shear = exact(mode) * kLine * flexibility;
        const double slope = k - shear / k;
        const double expected =
            shear * std::pow(length / 16.0, 2) / 12.0 / (1.0 + kRho * kIz * slope * slope / kLine);
        CHECK(std::abs(s.errors.back() / expected - 1.0) <= 0.05);
        checkLumped(study({4, 8, 16, 32}, exact(mode), computed(MassKind::Lumped)), 2.0, 2e-2);
    }
}

TEST_CASE("NFR-032-02: the frequency of a shaft in torsion", "[core][beam][mass]")
{
    const double length = 3.0;
    const double exact = std::pow(kPi / (2.0 * length), 2) * kG * kJ / (kRho * (kIy + kIz));
    for (const Vec& direction : {Vec(1.0, 0.0, 0.0), Vec(1.0, 1.0, 1.0)}) {
        const Vec axis = direction.normalized();
        const auto computed = [&](MassKind kind) {
            return [&, kind](int n) {
                Model model =
                    chain(n, length, direction, ElementKind::Beam3D, BeamTheory::EulerBernoulli);
                fem::core::test::fixAll(model, {1}, ElementKind::Beam3D);
                return modeLike(modesOf(model, kind), [&](int node, DofType type) {
                    const int component = static_cast<int>(type) - static_cast<int>(DofType::RX);
                    return component >= 0 && component < 3
                               ? axis(component) * std::sin(kPi * node / (2.0 * n))
                               : 0.0;
                });
            };
        };
        INFO("along " << direction.transpose());
        checkConsistent(study({2, 4, 8, 16}, exact, computed(MassKind::Consistent)), 2.0);
        checkLumped(study({2, 4, 8, 16}, exact, computed(MassKind::Lumped)), 2.0, 1e-3);
    }
}

TEST_CASE("NFR-032-02: the frequency in torsion with warping", "[core][beam][mass]")
{
    // Fork supports, the warping free: omega^2 = (GJ k^2 + E Iw k^4) /
    // (rho Ip + rho Iw k^2).
    const double length = 3.0;
    const double iw = 2.0e-6;
    const double k = kPi / length;
    const double exact =
        (kG * kJ * k * k + kE * iw * std::pow(k, 4)) / (kRho * (kIy + kIz) + kRho * iw * k * k);
    const auto computed = [&](MassKind kind, bool allFree = false) {
        return [&, kind, allFree](int n) {
            Model model =
                chain(n, length, Vec::UnitX(), ElementKind::Beam3D, BeamTheory::EulerBernoulli);
            model.sections.front().warpingConstant = iw;
            model.assignments.front().warping = true;
            if (allFree) {
                model.warpingEnds.push_back({.elements = model.assignments.front().elements,
                                             .end = BarEnd::Both,
                                             .condition = fem::core::WarpingCondition::Free});
            }
            fem::core::test::restrain(model, {1},
                                      {DofType::U, DofType::V, DofType::W, DofType::RX});
            fem::core::test::restrain(model, {static_cast<ExternalId>(n) + 1},
                                      {DofType::V, DofType::W, DofType::RX});
            return modeLike(modesOf(model, kind), [&](int node, DofType type) {
                const double x = kPi * node / n;
                if (type == DofType::RX) {
                    return std::sin(x);
                }
                return type == DofType::Warp ? k * std::cos(x) : 0.0;
            });
        };
    };
    checkConsistent(study({2, 4, 8}, exact, computed(MassKind::Consistent)), 4.0);
    checkLumped(study({4, 8, 16, 32}, exact, computed(MassKind::Lumped)), 2.0, 2e-3);

    // Every end free: uniform torsion, and no warping dof anywhere. The
    // consistent mass keeps rho Iw; the lumped one has no place for it and
    // converges to the frequency without it.
    const double uniform = kG * kJ * k * k / (kRho * (kIy + kIz) + kRho * iw * k * k);
    checkConsistent(study({4, 8, 16}, uniform, computed(MassKind::Consistent, true)), 2.0);
    const double without = kG * kJ * k * k / (kRho * (kIy + kIz));
    checkLumped(study({4, 8, 16, 32}, without, computed(MassKind::Lumped, true)), 2.0, 2e-3);
}

TEST_CASE("NFR-032-02: the frequencies on an elastic foundation", "[core][beam][mass]")
{
    // omega^2 = (EI k^4 + kf) / rho A, with the cubic of the straight beam and
    // with the field on the foundation of the exact one (by the warping).
    const double length = 6.0;
    const double exact = (kE * kIz * std::pow(kPi / length, 4) + 5e6) / kLine;
    for (const bool warping : {false, true}) {
        const auto computed = [&](MassKind kind) {
            return [&, kind](int n) {
                Model model =
                    chain(n, length, Vec::UnitX(), ElementKind::Beam3D, BeamTheory::EulerBernoulli);
                model.sections.front().warpingConstant = 2.0e-7;
                model.assignments.front().warping = warping;
                fem::core::ElasticFoundation foundation;
                foundation.elements = model.assignments.front().elements;
                foundation.translational = Vec(0.0, 5e6, 0.0); // local y, the global Z
                model.foundations.push_back(foundation);
                fem::core::test::restrain(model, {1},
                                          {DofType::U, DofType::V, DofType::W, DofType::RX});
                fem::core::test::restrain(model, {static_cast<ExternalId>(n) + 1},
                                          {DofType::V, DofType::W, DofType::RX});
                return modeLike(modesOf(model, kind), [&](int node, DofType type) {
                    return type == DofType::W ? std::sin(kPi * node / n) : 0.0;
                });
            };
        };
        INFO((warping ? "exact" : "cubic"));
        checkConsistent(study({2, 4, 8}, exact, computed(MassKind::Consistent)), 4.0);
        checkLumped(study({4, 8, 16, 32}, exact, computed(MassKind::Lumped)), 2.0, 2e-2);
    }
}

TEST_CASE("NFR-032-02: the free vibration of a ring of arcs", "[core][beam][mass]")
{
    // Harmonic 2 of a closed ring in its plane: u = A cos ks, v = B sin ks,
    // theta = C cos ks turn the strains u' - v / R, v' + u / R - theta and
    // theta' into an algebraic problem of three unknowns.
    const double r = 1.0;
    const double k = 2.0 / r;
    const Vec axial(k, 1.0 / r, 0.0);
    const Vec shear(1.0 / r, k, -1.0);
    const Vec bending(0.0, 0.0, k);
    const Eigen::Matrix3d stiffness = kE * kArea * axial * axial.transpose() +
                                      kG * kShearArea * shear * shear.transpose() +
                                      kE * kIz * bending * bending.transpose();
    const Eigen::Matrix3d mass = Vec(kLine, kLine, kRho * kIz).asDiagonal();
    const double exact =
        Eigen::GeneralizedSelfAdjointEigenSolver<Eigen::Matrix3d>(stiffness, mass).eigenvalues()(0);
    const auto ring = [r](int n) {
        fem::core::MeshBuilder builder;
        for (int i = 0; i < 2 * n; ++i) { // the ends, then the middles
            const double angle = 2.0 * kPi * (i < n ? i : i - n + 0.5) / n;
            REQUIRE(builder.addNode(i + 1, Vec(r * std::cos(angle), r * std::sin(angle), 0.0))
                        .has_value());
        }
        ElementIds all;
        for (int i = 0; i < n; ++i) {
            const std::vector<ExternalId> line = {i + 1, (i + 1) % n + 1, n + i + 1};
            REQUIRE(builder.addElement(ElementType::Line3, i + 1, line).has_value());
            all.ids.push_back(i + 1);
        }
        auto mesh = builder.build();
        REQUIRE(mesh.has_value());
        Model model;
        model.mesh = std::make_shared<const fem::core::Mesh>(std::move(*mesh));
        model.materials.push_back(fem::core::test::steel());
        model.sections.push_back(fem::core::test::genericSection());
        model.assignments.push_back({.elements = all,
                                     .kind = ElementKind::Beam2D,
                                     .material = "Steel",
                                     .section = "S",
                                     .theory = BeamTheory::Timoshenko});
        return model;
    };
    const auto summary = fem::core::massSummary(ring(5));
    REQUIRE(summary.has_value());
    CHECK(std::abs(summary->mass / (kLine * 2.0 * kPi * r) - 1.0) <= 1e-12);
    CHECK(summary->centre.norm() <= 1e-12 * r);

    const auto computed = [&](MassKind kind) {
        // Three rigid motions, then the pair of harmonic 2.
        return [&, kind](int n) { return modesOf(ring(n), kind).values(3); };
    };
    // Order 2, as the shear of the Timoshenko beam (and the axial force).
    checkConsistent(study({6, 12, 24}, exact, computed(MassKind::Consistent)), 2.0);
    checkLumped(study({6, 12, 24, 48}, exact, computed(MassKind::Lumped)), 2.0, 2e-2);
}

TEST_CASE("REQ-032-11: the second order gives the mass of the first", "[core][beam][mass]")
{
    // The straight beams of the second order are exact elements.
    Model model = chain(3, 5.0, Vec(1.0, 2.0, -0.5), ElementKind::Beam3D, BeamTheory::Timoshenko);
    model.sections.front().shearCentre = Eigen::Vector2d(0.02, -0.03);
    model.rigidOffsets.push_back(
        {.elements = ElementIds{{2}}, .start = Vec(0.0, 0.1, 0.2), .end = Vec(0.0, 0.1, 0.1)});
    model.endConnections.push_back(
        {.elements = ElementIds{{3}},
         .end = BarEnd::Start,
         .stiffness = {std::nullopt, std::nullopt, std::nullopt, std::nullopt, 0.0, 1e6}});
    fem::core::test::fixAll(model, {1}, ElementKind::Beam3D);
    const auto first = StaticProblem::prepare(model, {}, false);
    const auto second = StaticProblem::prepare(model, {}, true);
    REQUIRE(first.has_value());
    REQUIRE(second.has_value());
    for (const MassKind kind : {MassKind::Consistent, MassKind::Lumped}) {
        const auto a = (*first)->assembleMass(kind);
        const auto b = (*second)->assembleMass(kind);
        REQUIRE(a.has_value());
        REQUIRE(b.has_value());
        CHECK(difference(Matrix(*b), Matrix(*a)) <= 1e-9);
    }
}
