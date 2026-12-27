// Feature 032, T04 (REQ-032-04 to 07, 11; NFR-032-01, 02): the mass of the
// isoparametric 3-node beam: rigid motions, the condensation of the
// connections, the lumped blocks, and frequencies against exact solutions.

#include "beam_models.hpp"
#include "detail/static_stages.hpp"

#include <fem/core/beam_iso.hpp>
#include <fem/core/mesh_builder.hpp>

#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>

#include <Eigen/Core>
#include <Eigen/Eigenvalues>
#include <Eigen/Geometry>
#include <array>
#include <cmath>
#include <cstddef>
#include <functional>
#include <initializer_list>
#include <memory>
#include <numbers>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

using fem::core::BeamTheory;
using fem::core::DofType;
using fem::core::ElementKind;
using fem::core::ExternalId;
using fem::core::IsoBeamData;
using fem::core::kRigid;
using fem::core::MassKind;
using fem::core::Model;
using fem::core::detail::StaticProblem;
using Vec = Eigen::Vector3d;

namespace {

constexpr double kPi = std::numbers::pi;
constexpr double kRho = 7850.0;

using Points = std::array<Vec, 3>; // start, end, middle

// Every property different from the others, so that a swap shows.
IsoBeamData sample(bool timoshenko)
{
    using namespace fem::core::test;
    IsoBeamData data;
    data.beam.axial = kE * kArea;
    data.beam.torsional = kG * kJ;
    data.beam.bendingY = kE * kIy;
    data.beam.bendingZ = kE * kIz;
    data.beam.shearCentre = Eigen::Vector2d(0.01, -0.02);
    data.beam.mass.line = kRho * kArea;
    data.beam.mass.polar = kRho * (kIy + kIz);
    if (timoshenko) {
        data.beam.shearY = data.beam.shearZ = kG * kShearArea;
        data.beam.mass.rotaryY = kRho * kIy;
        data.beam.mass.rotaryZ = kRho * kIz;
    }
    return data;
}

fem::core::ElementNodes nodesOf(const Points& points)
{
    fem::core::ElementNodes nodes;
    nodes.type = fem::core::ElementType::Line3;
    nodes.count = 3;
    for (std::size_t i = 0; i < 3; ++i) {
        nodes.x.at(i) = points.at(i);
    }
    return nodes;
}

Eigen::MatrixXd massOf(const IsoBeamData& data, const Points& points, MassKind mass,
                       ElementKind kind = ElementKind::Beam3D)
{
    const std::vector<IsoBeamData> beams = {data};
    const bool warping = data.beam.warpingStiffness > 0.0;
    const fem::core::IsoBeamElement element(kind, beams, warping, data.beam.warpingContinuous);
    int size = kind == ElementKind::Beam2D ? 9 : 18;
    if (warping) {
        size +=
            1 + (data.beam.warpingContinuous[0] ? 1 : 0) + (data.beam.warpingContinuous[1] ? 1 : 0);
    }
    Eigen::MatrixXd m = Eigen::MatrixXd::Zero(size, size);
    const auto done = element.mass(nodesOf(points), 0, mass, m);
    REQUIRE(done.has_value());
    return m;
}

// The nodal values of the translations along the axes and the rotations
// about them through the origin; no warping in a rigid motion.
Eigen::MatrixXd rigidMotions(const IsoBeamData& data, const Points& points)
{
    const bool warping = data.beam.warpingStiffness > 0.0;
    std::vector<Eigen::Matrix<double, 1, 6>> rows;
    for (std::size_t node = 0; node < 3; ++node) {
        Eigen::Matrix<double, 6, 6> r = Eigen::Matrix<double, 6, 6>::Identity();
        for (int k = 0; k < 3; ++k) {
            r.block<3, 1>(0, 3 + k) = Vec::Unit(k).cross(points.at(node));
        }
        for (int i = 0; i < 6; ++i) {
            rows.emplace_back(r.row(i));
        }
        if (warping && (node == 2 || data.beam.warpingContinuous.at(node))) {
            rows.emplace_back(Eigen::Matrix<double, 1, 6>::Zero());
        }
    }
    Eigen::MatrixXd motions(static_cast<Eigen::Index>(rows.size()), 6);
    for (std::size_t i = 0; i < rows.size(); ++i) {
        motions.row(static_cast<Eigen::Index>(i)) = rows[i];
    }
    return motions;
}

// The 6x6 inertia of the flexible curve about the origin, by Simpson's rule
// with many intervals and the axes of the default reference (y toward Z).
Eigen::Matrix<double, 6, 6> inertiaOf(const IsoBeamData& data, const Points& points)
{
    const Vec p = points[0] + data.beam.offsets[0];
    const Vec q = points[1] + data.beam.offsets[1];
    const Vec a = (q - p) / 2.0;
    const Vec b = points[2] - (p + q) / 2.0;
    const auto& mass = data.beam.mass;
    Eigen::Matrix<double, 6, 6> total = Eigen::Matrix<double, 6, 6>::Zero();
    constexpr int kIntervals = 2000;
    for (int i = 0; i <= kIntervals; ++i) {
        const double xi = -1.0 + 2.0 * i / kIntervals;
        const double end = i == 0 || i == kIntervals ? 1.0 : 0.0;
        const double weight = end > 0.0 ? 1.0 : (i % 2 == 1 ? 4.0 : 2.0);
        const Vec x = (p + q) / 2.0 + xi * a + (1.0 - xi * xi) * b;
        const Vec d = a - 2.0 * xi * b;
        const Vec t = d.normalized();
        const Vec y = (Vec::UnitZ() - t.z() * t).normalized();
        const Vec z = t.cross(y);
        Eigen::Matrix<double, 3, 6> h = Eigen::Matrix<double, 3, 6>::Zero();
        h.leftCols<3>().setIdentity();
        for (int k = 0; k < 3; ++k) {
            h.col(3 + k) = Vec::Unit(k).cross(x);
        }
        const double w = weight * d.norm() * (2.0 / kIntervals) / 3.0;
        total += w * mass.line * h.transpose() * h;
        total.bottomRightCorner<3, 3>() +=
            w * (mass.polar * t * t.transpose() + mass.rotaryY * y * y.transpose() +
                 mass.rotaryZ * z * z.transpose());
    }
    return total;
}

const Points kStraight = {Vec(1.0, 0.5, -0.3), Vec(3.0, 2.0, 0.9), Vec(2.0, 1.25, 0.3)};
const Points kPlane = {Vec(2.0, 0.0, 0.0), Vec(0.0, 2.0, 0.0), Vec(1.45, 1.4, 0.0)};
const Points kSpace = {Vec(2.0, 0.0, 0.0), Vec(0.0, 2.0, 0.5), Vec(1.5, 1.3, 0.1)};

struct Case
{
    std::string name;
    std::function<void(IsoBeamData&)> change;
};

void addWarping(IsoBeamData& data)
{
    data.beam.warpingStiffness = fem::core::test::kE * 4.0e-7;
    data.beam.mass.warping = kRho * 4.0e-7;
}

std::vector<Case> cases()
{
    return {
        {.name = "plain", .change = [](IsoBeamData&) {}},
        {.name = "offsets",
         .change =
             [](IsoBeamData& data) {
                 data.beam.offsets = {Vec(0.1, -0.05, 0.2), Vec(-0.02, 0.1, 0.15)};
             }},
        {.name = "warping, both ends continuous",
         .change =
             [](IsoBeamData& data) {
                 addWarping(data);
                 data.beam.warpingContinuous = {true, true};
             }},
        {.name = "warping, a restrained and a sprung end",
         .change =
             [](IsoBeamData& data) {
                 addWarping(data);
                 data.beam.warpingSprings = {kRigid, 1e3};
             }},
        {.name = "releases, springs, offsets and warping",
         .change =
             [](IsoBeamData& data) {
                 addWarping(data);
                 data.beam.warpingContinuous = {false, true};
                 data.beam.offsets = {Vec(0.1, -0.05, 0.2), Vec(-0.02, 0.1, 0.15)};
                 data.beam.springs[0] = {kRigid, kRigid, 5e7, kRigid, 0.0, 0.0};
                 data.beam.springs[1] = {kRigid, kRigid, kRigid, 0.0, 0.0, 3e5};
             }},
    };
}

} // namespace

TEST_CASE("NFR-032-01: rigid motions of the isoparametric beam", "[core][mass][beam][iso]")
{
    const bool timoshenko = GENERATE(false, true);
    for (const Points& points : {kStraight, kPlane, kSpace}) {
        for (const Case& c : cases()) {
            IsoBeamData data = sample(timoshenko);
            c.change(data);
            const Eigen::MatrixXd r = rigidMotions(data, points);
            const Eigen::Matrix<double, 6, 6> exact = inertiaOf(data, points);
            const double total =
                data.beam.mass.line *
                fem::core::isoLength(fem::core::isoNodes(data.beam, nodesOf(points)));
            // The curve of 8 Gauss points against the fine one.
            CHECK(std::abs(total - exact(0, 0)) <= 1e-7 * total);
            for (const MassKind kind : {MassKind::Consistent, MassKind::Lumped}) {
                const Eigen::MatrixXd m = massOf(data, points, kind);
                const Eigen::MatrixXd rigid = r.transpose() * m * r;
                const bool consistent = kind == MassKind::Consistent;
                INFO(c.name << (timoshenko ? ", Timoshenko" : ", Euler-Bernoulli")
                            << (consistent ? ", consistent" : ", lumped") << ", start "
                            << points[0].transpose() << ", end " << points[1].transpose());
                const Eigen::Matrix3d mass = rigid.topLeftCorner<3, 3>();
                const double massError =
                    (mass - total * Eigen::Matrix3d::Identity()).norm() / total;
                // Also the first moment (the lumped centre is exact too).
                const double momentError =
                    (rigid.topRightCorner<3, 3>() - exact.topRightCorner<3, 3>()).norm() /
                    exact.topRightCorner<3, 3>().norm();
                const double turnError =
                    (rigid.bottomRightCorner<3, 3>() - exact.bottomRightCorner<3, 3>()).norm() /
                    exact.bottomRightCorner<3, 3>().norm();
                INFO("mass " << massError << ", moment " << momentError << ", rotation "
                             << turnError);
                CHECK(massError <= 1e-12);
                // Exact on a straight curve; 8 points on a curved one.
                const bool straight = points == kStraight;
                const double quadrature = straight && data.beam.offsets[0].isZero() ? 1e-10 : 1e-7;
                CHECK(momentError <= quadrature);
                if (consistent) {
                    CHECK(turnError <= quadrature);
                }
            }
        }
    }
}

TEST_CASE("REQ-032-04, 07: the matrices of the isoparametric beam", "[core][mass][beam][iso]")
{
    for (const Points& points : {kStraight, kPlane, kSpace}) {
        for (const Case& c : cases()) {
            for (const bool timoshenko : {false, true}) {
                INFO(c.name << (timoshenko ? ", Timoshenko" : ", Euler-Bernoulli"));
                IsoBeamData data = sample(timoshenko);
                c.change(data);
                const Eigen::MatrixXd m = massOf(data, points, MassKind::Consistent);
                CHECK((m - m.transpose()).norm() <= 1e-14 * m.norm());
                const Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd> modes(m,
                                                                           Eigen::EigenvaluesOnly);
                CHECK(modes.eigenvalues().minCoeff() >= -1e-13 * modes.eigenvalues().maxCoeff());

                // Lumped: positive definite, in blocks of a node.
                const Eigen::MatrixXd lumped = massOf(data, points, MassKind::Lumped);
                REQUIRE(lumped.rows() == m.rows());
                CHECK((lumped - lumped.transpose()).norm() <= 1e-15 * lumped.norm());
                const Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd> blocks(lumped,
                                                                            Eigen::EigenvaluesOnly);
                CHECK(blocks.eigenvalues().minCoeff() > 0.0);
                const bool warping = data.beam.warpingStiffness > 0.0;
                const int first = warping && data.beam.warpingContinuous[0] ? 7 : 6;
                const int second = first + (warping && data.beam.warpingContinuous[1] ? 7 : 6);
                const auto n = lumped.rows();
                CHECK(lumped.block(0, first, first, n - first).isZero(0.0));
                CHECK(lumped.block(first, second, second - first, n - second).isZero(0.0));
            }
        }
    }
}

TEST_CASE("REQ-032-05: Euler-Bernoulli has no rotary inertia in bending", "[core][mass][beam][iso]")
{
    // Along x: only the twist and the translations have consistent mass.
    const Points points = {Vec(0, 0, 0), Vec(2.0, 0, 0), Vec(1.0, 0, 0)};
    const double line = kRho * fem::core::test::kArea;
    const Eigen::MatrixXd m = massOf(sample(false), points, MassKind::Consistent);
    // The integrals of N_i N_j on a straight element with its middle node
    // halfway: L / 30 times (4, -1, 2; -1, 4, 2; 2, 2, 16).
    Eigen::Matrix3d nn;
    nn << 4.0, -1.0, 2.0, -1.0, 4.0, 2.0, 2.0, 2.0, 16.0;
    nn *= 2.0 / 30.0;
    const Eigen::Matrix<double, 6, 1> inertia{
        line, line, line, kRho * (fem::core::test::kIy + fem::core::test::kIz), 0.0, 0.0};
    Eigen::MatrixXd expected = Eigen::MatrixXd::Zero(18, 18);
    for (Eigen::Index i = 0; i < 3; ++i) {
        for (Eigen::Index j = 0; j < 3; ++j) {
            expected.block<6, 6>(6 * i, 6 * j).diagonal() = nn(i, j) * inertia;
        }
    }
    CHECK((m - expected).norm() <= 1e-14 * expected.norm());

    // Lumped: lengths L / 6, L / 6 and 4 L / 6, with line L^3 / 78 shared.
    const Eigen::MatrixXd lumped = massOf(sample(false), points, MassKind::Lumped);
    CHECK(lumped.isDiagonal(1e-15));
    CHECK(fem::core::test::near(lumped(0, 0), line * 2.0 / 6.0, 1e-13));
    CHECK(fem::core::test::near(lumped(12, 12), line * 8.0 / 6.0, 1e-13));
    CHECK(fem::core::test::near(lumped(4, 4) + lumped(10, 10) + lumped(16, 16), line * 8.0 / 78.0,
                                1e-13));
}

TEST_CASE("REQ-032-06: the dofs of the isoparametric beam in the plane", "[core][mass][beam][iso]")
{
    IsoBeamData data = sample(true);
    data.beam.offsets = {Vec(0.1, -0.05, 0.0), Vec(-0.02, 0.1, 0.0)};
    data.beam.shearCentre.setZero();
    data.beam.springs[0] = {kRigid, kRigid, kRigid, kRigid, kRigid, 0.0};
    data.beam.springs[1] = {kRigid, 5e7, kRigid, kRigid, kRigid, 3e5};
    IsoBeamData space = data;
    // The local y in the plane, as in 2D: toward the centre of this curve.
    space.reference = Vec(-1.0, -1.0, 0.0);
    const std::array<int, 9> order = {0, 1, 5, 6, 7, 11, 12, 13, 17};
    for (const MassKind kind : {MassKind::Consistent, MassKind::Lumped}) {
        const Eigen::MatrixXd plane = massOf(data, kPlane, kind, ElementKind::Beam2D);
        const Eigen::MatrixXd full = massOf(space, kPlane, kind);
        Eigen::MatrixXd part(9, 9);
        for (int i = 0; i < 9; ++i) {
            for (int j = 0; j < 9; ++j) {
                part(i, j) = full(order.at(static_cast<std::size_t>(i)),
                                  order.at(static_cast<std::size_t>(j)));
            }
        }
        CHECK((plane - part).norm() <= 1e-12 * part.norm());
    }
}

TEST_CASE("REQ-032-11: the mass ignores the loads and the reference state",
          "[core][mass][beam][iso]")
{
    IsoBeamData data = sample(true);
    data.beam.springs[0] = {kRigid, kRigid, kRigid, kRigid, 0.0, 2e5};
    IsoBeamData loaded = data;
    loaded.loads.distributed.push_back(
        {.startValue = Vec(1e4, 2e4, 3e4), .endValue = Vec(0, 0, 1e4), .from = 0.0, .to = 1.0});
    loaded.loads.imposedStrain = 1e-3;
    loaded.beam.reference = std::make_shared<const fem::core::ReferenceProfile>(
        fem::core::ReferenceProfile::constant(-1e6));
    for (const MassKind kind : {MassKind::Consistent, MassKind::Lumped}) {
        CHECK(massOf(data, kSpace, kind) == massOf(loaded, kSpace, kind));
    }
    // Releases leave the lumped mass as it is, and change the consistent one.
    const IsoBeamData rigid = sample(true);
    CHECK(massOf(data, kSpace, MassKind::Lumped) == massOf(rigid, kSpace, MassKind::Lumped));
    CHECK_FALSE(massOf(data, kSpace, MassKind::Consistent)
                    .isApprox(massOf(rigid, kSpace, MassKind::Consistent), 1e-6));
}

TEST_CASE("REQ-032-07: the lumped mass with the middle node far from the middle",
          "[core][mass][beam][iso]")
{
    // The curve folds when the middle node passes a quarter of the length:
    // the length of the near end stays positive up to there.
    for (const double middle : {0.2500001, 0.3, 0.5, 0.7, 0.7499999}) {
        const Points points = {Vec(0, 0, 0), Vec(1.0, 0, 0), Vec(middle, 0, 0)};
        const Eigen::MatrixXd m = massOf(sample(false), points, MassKind::Lumped);
        INFO("middle at " << middle << ": " << m(0, 0) << " " << m(6, 6) << " " << m(12, 12));
        CHECK(m.diagonal().minCoeff() > 0.0);
        CHECK(fem::core::test::near(m(0, 0) + m(6, 6) + m(12, 12), kRho * fem::core::test::kArea,
                                    1e-12));
    }
    const std::vector<IsoBeamData> beams = {sample(false)};
    const fem::core::IsoBeamElement element(ElementKind::Beam3D, beams);
    Eigen::MatrixXd m = Eigen::MatrixXd::Zero(18, 18);
    const Points folded = {Vec(0, 0, 0), Vec(1.0, 0, 0), Vec(0.2, 0, 0)};
    CHECK_FALSE(element.mass(nodesOf(folded), 0, MassKind::Lumped, m).has_value());
    CHECK_FALSE(element.mass(nodesOf(folded), 0, MassKind::Consistent, m).has_value());
}

namespace {

// Isoparametric beams through the points of `curve` at i / (2 n), i = 0 to
// 2 n: the ends numbered 1 to n + 1 and the middle nodes from 1001; a closed
// curve joins the last element to node 1.
Model chain(int n, const std::function<Vec(double)>& curve, ElementKind kind, BeamTheory theory,
            bool closed = false)
{
    fem::core::MeshBuilder builder;
    for (int i = 0; i < (closed ? n : n + 1); ++i) {
        REQUIRE(builder.addNode(ExternalId{i} + 1, curve(static_cast<double>(i) / n)).has_value());
    }
    fem::core::ElementIds all;
    for (int i = 0; i < n; ++i) {
        REQUIRE(builder.addNode(ExternalId{1001} + i, curve((i + 0.5) / n)).has_value());
    }
    for (int i = 0; i < n; ++i) {
        const ExternalId next = closed && i == n - 1 ? 1 : i + 2;
        const std::vector<ExternalId> line = {ExternalId{i} + 1, next, ExternalId{1001} + i};
        REQUIRE(
            builder.addElement(fem::core::ElementType::Line3, ExternalId{i} + 1, line).has_value());
        all.ids.push_back(ExternalId{i} + 1);
    }
    auto mesh = builder.build();
    REQUIRE(mesh.has_value());
    Model model;
    model.mesh = std::make_shared<const fem::core::Mesh>(std::move(*mesh));
    model.materials.push_back(fem::core::test::steel());
    model.sections.push_back(fem::core::test::genericSection());
    model.assignments.push_back({.elements = all,
                                 .kind = kind,
                                 .material = "Steel",
                                 .section = "S",
                                 .theory = theory,
                                 .curved = fem::core::CurvedFormulation::Isoparametric});
    return model;
}

std::function<Vec(double)> segment(const Vec& end)
{
    return [end](double s) { return Vec(s * end); };
}

std::function<Vec(double)> circle(double r)
{
    return [r](double s) { return Vec(r * std::cos(2 * kPi * s), r * std::sin(2 * kPi * s), 0.0); };
}

// omega^2 in ascending order. The mass can be singular (Euler-Bernoulli) and
// the stiffness too (a free ring): M x = mu (K + shift M) x, omega^2 = 1 / mu
// - shift, the lowest from the largest mu.
std::vector<double> squares(const Model& model, MassKind kind, int count, double shift = 0.0)
{
    const auto problem = StaticProblem::prepare(model, {.threads = 1}, false);
    if (!problem) {
        INFO(problem.error().message);
        REQUIRE(problem.has_value());
    }
    const auto stiffness = (*problem)->assemble();
    const auto mass = (*problem)->assembleMass(kind);
    REQUIRE(stiffness.has_value());
    REQUIRE(mass.has_value());
    const Eigen::MatrixXd m = Eigen::MatrixXd(*mass).selfadjointView<Eigen::Lower>();
    Eigen::MatrixXd k = Eigen::MatrixXd(stiffness->matrix).selfadjointView<Eigen::Lower>();
    k += shift * m;
    const Eigen::GeneralizedSelfAdjointEigenSolver<Eigen::MatrixXd> solver(m, k,
                                                                           Eigen::EigenvaluesOnly);
    REQUIRE(solver.info() == Eigen::Success);
    const Eigen::VectorXd& mu = solver.eigenvalues();
    std::vector<double> out;
    out.reserve(static_cast<std::size_t>(count));
    for (int i = 0; i < count; ++i) {
        out.push_back(1.0 / mu(mu.size() - 1 - i) - shift);
    }
    return out;
}

struct Study
{
    std::vector<double> errors; // signed, relative, of omega^2
    [[nodiscard]] double rate(std::size_t i) const
    {
        return std::log2(std::abs(errors[i] / errors[i + 1]));
    }
    [[nodiscard]] std::string text() const
    {
        std::ostringstream out;
        for (std::size_t i = 0; i < errors.size(); ++i) {
            out << errors[i];
            if (i > 0) {
                out << " (rate " << rate(i - 1) << ")";
            }
            out << "  ";
        }
        return out.str();
    }
};

// From above and of order 4 = 2p in omega^2.
void checkConsistent(const Study& s)
{
    for (std::size_t i = 0; i < s.errors.size(); ++i) {
        CHECK(s.errors[i] > 0.0);
        if (i > 0) {
            CHECK(s.rate(i - 1) >= 3.7);
            CHECK(s.rate(i - 1) <= 4.3);
        }
    }
}

// In Euler-Bernoulli of order 2 in the limit: the bending inertia line L^3 / 78
// of the nodes (design 4.2) is an error of h^2. Without it, order 4.
void checkLumped(const Study& s, double order = 2.0)
{
    CHECK(s.rate(s.errors.size() - 2) >= order - 0.5);
    CHECK(std::abs(s.errors.back()) <= 3e-3);
}

// The mode `mode` (0-based) of the model of n elements, for every n.
Study study(const std::function<Model(int)>& model, MassKind kind, int mode, double exact,
            std::initializer_list<int> meshes, double shift = 0.0)
{
    Study out;
    for (const int n : meshes) {
        const auto values = squares(model(n), kind, mode + 1, shift);
        out.errors.push_back(values.back() / exact - 1.0);
    }
    return out;
}

} // namespace

TEST_CASE("NFR-032-02: frequencies of straight isoparametric beams", "[core][mass][beam][iso]")
{
    using namespace fem::core::test;
    const double length = 10.0;
    const auto beam = [&](int n, BeamTheory theory) {
        Model model = chain(n, segment(Vec(length, 0, 0)), ElementKind::Beam2D, theory);
        restrain(model, {1}, {DofType::U});
        restrain(model, {1, ExternalId{n} + 1}, {DofType::V});
        return model;
    };
    const auto check = [&](const std::function<Model(int)>& model,
                           const std::function<double(int)>& exact, double lumpedOrder = 2.0) {
        for (const int mode : {0, 1}) {
            const double reference = exact(mode + 1);
            const Study consistent =
                study(model, MassKind::Consistent, mode, reference, {4, 8, 16});
            const Study lumped = study(model, MassKind::Lumped, mode, reference, {4, 8, 16});
            INFO("mode " << mode + 1 << ": consistent " << consistent.text() << "; lumped "
                         << lumped.text());
            checkConsistent(consistent);
            checkLumped(lumped, lumpedOrder);
        }
    };
    SECTION("simply supported, Euler-Bernoulli")
    {
        check([&](int n) { return beam(n, BeamTheory::EulerBernoulli); },
              [&](int n) { return std::pow(n * kPi / length, 4) * kE * kIz / (kRho * kArea); });
    }
    SECTION("clamped nodes, released ends")
    {
        check(
            [&](int n) {
                Model model = beam(n, BeamTheory::EulerBernoulli);
                restrain(model, {1, ExternalId{n} + 1}, {DofType::RZ});
                fem::core::EndConnection hinge{.elements = fem::core::ElementIds{{1}},
                                               .end = fem::core::BarEnd::Start};
                hinge.stiffness[5] = 0.0;
                model.endConnections.push_back(hinge);
                hinge.elements = fem::core::ElementIds{{n}};
                hinge.end = fem::core::BarEnd::End;
                model.endConnections.push_back(hinge);
                return model;
            },
            [&](int n) { return std::pow(n * kPi / length, 4) * kE * kIz / (kRho * kArea); });
    }
    SECTION("simply supported, Timoshenko")
    {
        check([&](int n) { return beam(n, BeamTheory::Timoshenko); },
              [&](int n) {
                  // v = V sin(k x), theta = T cos(k x).
                  const double k = n * kPi / length;
                  const double gas = kG * kShearArea;
                  Eigen::Matrix2d stiffness;
                  stiffness << gas * k * k, -gas * k, -gas * k, gas + kE * kIz * k * k;
                  const Eigen::Vector2d mass(kRho * kArea, kRho * kIz);
                  const Eigen::GeneralizedSelfAdjointEigenSolver<Eigen::Matrix2d> solver(
                      stiffness, Eigen::Matrix2d(mass.asDiagonal()));
                  return solver.eigenvalues()(0);
              },
              4.0);
    }
}

TEST_CASE("NFR-032-02: torsion of inclined isoparametric shafts", "[core][mass][beam][iso]")
{
    using namespace fem::core::test;
    const Vec direction(1.0, 2.0, 2.0); // of length 3
    const double length = 3.0;
    // Every node held in place: the twist is the lowest motion.
    const auto shaft = [&](int n) {
        Model model = chain(n, segment(direction), ElementKind::Beam3D, BeamTheory::EulerBernoulli);
        for (int i = 0; i < n; ++i) {
            restrain(model, {ExternalId{i} + 1, ExternalId{1001} + i},
                     {DofType::U, DofType::V, DofType::W});
        }
        restrain(model, {ExternalId{n} + 1}, {DofType::U, DofType::V, DofType::W});
        restrain(model, {1}, {DofType::RX, DofType::RY, DofType::RZ});
        return model;
    };
    const double polar = kRho * (kIy + kIz);
    SECTION("fixed and free, uniform torsion")
    {
        const double k = kPi / (2.0 * length);
        const double exact = k * k * kG * kJ / polar;
        for (const MassKind kind : {MassKind::Consistent, MassKind::Lumped}) {
            // Both of order 4: the lumped lengths are Simpson's rule.
            Study s = study(shaft, kind, 0, exact, {2, 4, 8});
            INFO((kind == MassKind::Consistent ? "consistent " : "lumped ") << s.text());
            if (kind == MassKind::Lumped) {
                for (double& error : s.errors) {
                    error = -error; // from below
                }
            }
            checkConsistent(s);
        }
    }
    SECTION("fork supports with free warping")
    {
        const double j = 1.0e-7;
        const double iw = 2.0e-6;
        const auto forks = [&](int n) {
            Model model = shaft(n);
            restrain(model, {ExternalId{n} + 1}, {DofType::RX, DofType::RY, DofType::RZ});
            model.sections.front().torsionConstant = j;
            model.sections.front().warpingConstant = iw;
            model.assignments.front().warping = true;
            return model;
        };
        const double k = kPi / length;
        const double exact = k * k * (kG * j + kE * iw * k * k) / (polar + kRho * iw * k * k);
        for (const MassKind kind : {MassKind::Consistent, MassKind::Lumped}) {
            const Study s = study(forks, kind, 0, exact, {4, 8, 16});
            INFO((kind == MassKind::Consistent ? "consistent " : "lumped ") << s.text());
            kind == MassKind::Consistent ? checkConsistent(s) : checkLumped(s);
        }
    }
}

// The inextensional bending of a thin free ring (Love; Timoshenko): in its
// plane omega_n^2 = n^2 (n^2 - 1)^2 / (n^2 + 1) EI / (rho A R^4), out of it
// n^2 (n^2 - 1)^2 / (n^2 + EI / GJ) EI / (rho A R^4).
TEST_CASE("NFR-032-02: frequencies of a free ring of isoparametric beams",
          "[core][mass][beam][iso]")
{
    using namespace fem::core::test;
    const double inertia = 1.0e-10; // of a radius of gyration R / 10^4
    const auto ring = [&](int n, ElementKind kind) {
        Model model = chain(n, circle(1.0), kind, BeamTheory::EulerBernoulli, true);
        fem::core::Section& section = model.sections.front();
        section.inertiaY = section.inertiaZ = inertia;
        section.torsionConstant = 2.0 * inertia;
        return model;
    };
    const double unit = kE * inertia / (kRho * kArea);
    SECTION("in the plane")
    {
        for (const MassKind kind : {MassKind::Consistent, MassKind::Lumped}) {
            const auto flat = [&](int n) { return ring(n, ElementKind::Beam2D); };
            const Study two = study(flat, kind, 3, 7.2 * unit, {8, 16, 32}, unit);
            const Study three = study(flat, kind, 5, 57.6 * unit, {8, 16, 32}, unit);
            INFO((kind == MassKind::Consistent ? "consistent" : "lumped")
                 << ": n = 2 " << two.text() << "; n = 3 " << three.text());
            for (const Study& s : {two, three}) {
                kind == MassKind::Consistent ? checkConsistent(s) : checkLumped(s);
            }
        }
    }
    SECTION("in space")
    {
        for (const MassKind kind : {MassKind::Consistent, MassKind::Lumped}) {
            const auto space = [&](int n) { return ring(n, ElementKind::Beam3D); };
            const double ratio = kE / (2.0 * kG);
            const Study out = study(space, kind, 6, 36.0 / (4.0 + ratio) * unit, {8, 16}, unit);
            const Study in = study(space, kind, 8, 7.2 * unit, {8, 16}, unit);
            INFO((kind == MassKind::Consistent ? "consistent" : "lumped")
                 << ": out of the plane " << out.text() << "; in the plane " << in.text());
            for (const Study& s : {out, in}) {
                if (kind == MassKind::Consistent) {
                    checkConsistent(s);
                } else {
                    CHECK(std::abs(s.errors.back()) <= 1e-2);
                }
            }
        }
    }
}
