// REQ-035-01 to 05, 08, 09: the shell element on its own.

#include "detail/shell_points.hpp"
#include "shell_models.hpp"

#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>
#include <catch2/generators/catch_generators_range.hpp>

#include <Eigen/Core>
#include <Eigen/Eigenvalues>
#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <optional>
#include <vector>

using Eigen::Matrix3d;
using Eigen::MatrixXd;
using Eigen::Vector3d;
using Eigen::VectorXd;
using fem::core::ElementNodes;
using fem::core::ElementType;
using fem::core::FaceAxes;
using fem::core::MassKind;
using fem::core::ShellData;
using fem::core::ShellElement;
using fem::core::ShellMotion;
using fem::core::ShellTensor;
using fem::core::ShellTensors;
using fem::core::test::elementNodes;

namespace {

using Shape = std::vector<Vector3d>;

// Square, distorted, slender and two warped quadrilaterals (0 to 4); right,
// distorted and slender triangles (5 to 7).
constexpr int kShapes = 8;
const Shape& shapeOf(int which)
{
    static const std::vector<Shape> all = {
        {{0, 0, 0}, {1, 0, 0}, {1, 1, 0}, {0, 1, 0}},
        {{0, 0, 0}, {1.3, 0.1, 0}, {0.9, 1.2, 0}, {-0.2, 0.7, 0}},
        {{0, 0, 0}, {1, 0, 0}, {1.02, 0.1, 0}, {0, 0.12, 0}},
        {{0, 0, 0.1}, {1, 0, -0.1}, {1, 1, 0.1}, {0, 1, -0.1}},
        {{0, 0, 0.3}, {1.2, 0.1, -0.2}, {0.9, 1.1, 0.25}, {-0.1, 0.8, -0.3}},
        {{0, 0, 0}, {1, 0, 0}, {0, 1, 0}},
        {{0, 0, 0}, {1.4, 0.2, 0}, {0.3, 0.6, 0}},
        {{0, 0, 0}, {1, 0, 0}, {1.02, 0.1, 0}},
    };
    return all.at(static_cast<std::size_t>(which));
}

bool isFlat(int which)
{
    return which != 3 && which != 4;
}

ShellData someData(double thickness = 0.1)
{
    ShellData data;
    data.youngsModulus = 1000.0;
    data.poissonsRatio = 0.3;
    data.thickness = thickness;
    data.density = 2.0;
    return data;
}

const Matrix3d& someRotation()
{
    static const Matrix3d r = (Eigen::AngleAxisd(2.1, Vector3d(0.3, 1.0, -0.8).normalized()) *
                               Eigen::AngleAxisd(0.6, Vector3d::UnitX()))
                                  .toRotationMatrix();
    return r;
}

Shape moved(const Shape& x)
{
    Shape out;
    for (const Vector3d& p : x) {
        out.emplace_back((someRotation() * p) + Vector3d(5.0, -3.0, 2.0));
    }
    return out;
}

Eigen::Index rowOf(std::size_t node)
{
    return static_cast<Eigen::Index>(6 * node);
}

struct System
{
    MatrixXd k;
    VectorXd f;
};

System systemOf(const Shape& x, const ShellData& data)
{
    const std::vector<ShellData> all = {data};
    const auto n = rowOf(x.size());
    System s{.k = MatrixXd::Zero(n, n), .f = VectorXd::Zero(n)};
    const auto done = ShellElement(all).compute(elementNodes(x), 0, s.k, s.f);
    REQUIRE(done.has_value());
    return s;
}

MatrixXd massOf(const Shape& x, const ShellData& data, MassKind kind)
{
    const std::vector<ShellData> all = {data};
    const auto n = rowOf(x.size());
    MatrixXd m = MatrixXd::Zero(n, n);
    const auto done = ShellElement(all).mass(elementNodes(x), 0, kind, m);
    REQUIRE(done.has_value());
    return m;
}

// The six motions of a rigid body, the rotations about `centre`.
MatrixXd rigidMotions(const Shape& x, const Vector3d& centre = Vector3d::Zero())
{
    MatrixXd r = MatrixXd::Zero(rowOf(x.size()), 6);
    for (std::size_t i = 0; i < x.size(); ++i) {
        r.block<3, 3>(rowOf(i), 0).setIdentity();
        for (int a = 0; a < 3; ++a) {
            r.block<3, 1>(rowOf(i), 3 + a) = Vector3d::Unit(a).cross(x[i] - centre);
        }
        r.block<3, 3>(rowOf(i) + 3, 3).setIdentity();
    }
    return r;
}

// The integral of the normal over the element.
Vector3d areaVector(const Shape& x)
{
    return x.size() == 3 ? Vector3d(0.5 * (x[1] - x[0]).cross(x[2] - x[0]))
                         : Vector3d(0.5 * (x[2] - x[0]).cross(x[3] - x[1]));
}

// Of a flat element, over the triangles 012 and 023.
struct Body
{
    double area = 0.0;
    Vector3d first = Vector3d::Zero();  // the integral of p
    Matrix3d second = Matrix3d::Zero(); // the integral of p p^T
};

Body bodyOf(const Shape& x)
{
    const Vector3d n = areaVector(x).normalized();
    Body body;
    for (std::size_t i = 1; i + 1 < x.size(); ++i) {
        const std::array<Vector3d, 3> p = {x[0], x[i], x[i + 1]};
        const double part = areaVector({p[0], p[1], p[2]}).dot(n);
        const Vector3d sum = p[0] + p[1] + p[2];
        body.area += part;
        body.first += part * sum / 3.0;
        body.second += part / 12.0 * (sum * sum.transpose());
        for (const Vector3d& q : p) {
            body.second += part / 12.0 * (q * q.transpose());
        }
    }
    return body;
}

ShellTensors resultOf(const Shape& x, const ShellData& data, const VectorXd& u)
{
    std::vector<ShellMotion> motions;
    motions.reserve(x.size());
    for (std::size_t i = 0; i < x.size(); ++i) {
        motions.emplace_back(u.segment<6>(rowOf(i)));
    }
    ShellTensors out;
    REQUIRE(fem::core::appendShellResult(elementNodes(x), data, motions, out).has_value());
    return out;
}

double largest(const ShellTensor& t)
{
    return std::max({std::abs(t.nxx), std::abs(t.nyy), std::abs(t.nxy), std::abs(t.mxx),
                     std::abs(t.myy), std::abs(t.mxy), std::abs(t.vxz), std::abs(t.vyz)});
}

} // namespace

TEST_CASE("REQ-035-01: a free shell element has exactly the six rigid motions", "[shell][element]")
{
    const int which = GENERATE(range(0, kShapes));
    const double thickness = GENERATE(0.1, 0.001);
    CAPTURE(which, thickness);
    const Shape x = moved(shapeOf(which));
    const MatrixXd k = systemOf(x, someData(thickness)).k;
    CHECK(k == k.transpose());
    const double norm = k.cwiseAbs().maxCoeff();
    CHECK((k * rigidMotions(x, x[0])).cwiseAbs().maxCoeff() < 1e-12 * norm);
    const VectorXd values = Eigen::SelfAdjointEigenSolver<MatrixXd>(k).eigenvalues();
    CAPTURE(values(5), values(6), values.maxCoeff());
    CHECK(values.head<6>().cwiseAbs().maxCoeff() < 1e-14 * values.maxCoeff());
    // The softest of the others: the bending of a thin plate, or the in-plane
    // twist of the MITC3+, which its authors made soft on purpose.
    CHECK(values(6) > 1e-12 * values.maxCoeff());
}

TEST_CASE("REQ-035-01: the bending of the Tri3 is that of the published MITC3+", "[shell][element]")
{
    // Lee, Lee and Bathe (2015), "The modal behavior of the MITC3+ triangular
    // shell element", Comput. Struct. 153, table 2: the eigenvalues of a right
    // triangle of unit sides, t = 1e-4, E = 1.7472e7, nu = 0.3, with the
    // rotation of its internal node as a dof.
    ShellData data;
    data.youngsModulus = 1.7472e7;
    data.poissonsRatio = 0.3;
    data.thickness = 1e-4;
    const auto points = fem::core::detail::shellPoints(elementNodes(shapeOf(5)), data);
    REQUIRE(points.has_value());
    // w, rx, ry of the corners and rx, ry of the internal node: the inner dof
    // is theta x n of that node minus the mean of the corners.
    MatrixXd to = MatrixXd::Zero(fem::core::detail::kShellAll, 11);
    for (Eigen::Index i = 0; i < 3; ++i) {
        to.block<3, 3>((6 * i) + 2, 3 * i).setIdentity();
        to(24, (3 * i) + 2) = -1.0 / 3.0;
        to(25, (3 * i) + 1) = 1.0 / 3.0;
    }
    to(24, 10) = 1.0;
    to(25, 9) = -1.0;
    const auto rigidity = fem::core::detail::shellRigidity(data, 3);
    // The published ones have no shear factor.
    const double shear = 6.0 / 5.0 * rigidity.shear;
    MatrixXd k = MatrixXd::Zero(11, 11);
    for (int q = 0; q < points->count; ++q) {
        const auto& p = points->point.at(static_cast<std::size_t>(q));
        const MatrixXd b = p.b * to;
        k += p.area * (b.middleRows(3, 3).transpose() * rigidity.bending * b.middleRows(3, 3) +
                       shear * b.middleRows(6, 2).transpose() * b.middleRows(6, 2));
    }
    const VectorXd values = Eigen::SelfAdjointEigenSolver<MatrixXd>(k).eigenvalues();
    const std::array<double, 8> published = {6.6685e-7, 7.9621e-7, 2.4921e-6, 8.3107e-6,
                                             1.3599e-5, 1.4128e-5, 4.6667e2,  1.1760e3};
    for (int i = 0; i < 8; ++i) {
        CAPTURE(i, values(3 + i));
        CHECK(std::abs((values(3 + i) / published.at(static_cast<std::size_t>(i))) - 1.0) < 1e-3);
    }
}

TEST_CASE("REQ-035-01: the shell element depends neither on the axes nor on its first node",
          "[shell][element]")
{
    const int which = GENERATE(range(0, kShapes));
    CAPTURE(which);
    const Shape& x = shapeOf(which);
    ShellData data = someData();
    const MatrixXd k = systemOf(x, data).k;
    const double norm = k.cwiseAbs().maxCoeff();
    const auto n = k.rows();
    MatrixXd t = MatrixXd::Zero(n, n);
    for (Eigen::Index i = 0; i < n; i += 3) {
        t.block<3, 3>(i, i) = someRotation();
    }
    CHECK((systemOf(moved(x), data).k - t * k * t.transpose()).cwiseAbs().maxCoeff() <
          1e-11 * norm);

    data.flip = true;
    CHECK((systemOf(x, data).k - k).cwiseAbs().maxCoeff() < 1e-11 * norm);
    data.flip = false;

    Shape shifted(x.begin() + 1, x.end());
    shifted.push_back(x[0]);
    MatrixXd p = MatrixXd::Zero(n, n);
    for (Eigen::Index i = 0; i < n; ++i) {
        p(i, (i + 6) % n) = 1.0;
    }
    CHECK((systemOf(shifted, data).k - p * k * p.transpose()).cwiseAbs().maxCoeff() < 1e-11 * norm);
}

TEST_CASE("REQ-035-09: turning the normal exchanges the sides of the shell", "[shell][element]")
{
    const int which = GENERATE(1, 4, 6);
    const Shape x = moved(shapeOf(which));
    ShellData data = someData();
    data.reference = Vector3d(0.2, 1.0, 0.4);
    VectorXd u(rowOf(x.size()));
    for (Eigen::Index i = 0; i < u.size(); ++i) {
        u(i) = std::sin((1.7 * static_cast<double>(i)) + 0.4) * 1e-3;
    }
    const ShellTensors a = resultOf(x, data, u);
    data.flip = true;
    const ShellTensors b = resultOf(x, data, u);
    // x stays; y and the normal change sign.
    for (std::size_t i = 0; i < a.stress.size(); ++i) {
        const ShellTensor& p = a.stress[i];
        const ShellTensor& q = b.stress[i];
        const ShellTensor difference{.nxx = p.nxx - q.nxx,
                                     .nyy = p.nyy - q.nyy,
                                     .nxy = p.nxy + q.nxy,
                                     .mxx = p.mxx + q.mxx,
                                     .myy = p.myy + q.myy,
                                     .mxy = p.mxy - q.mxy,
                                     .vxz = p.vxz + q.vxz,
                                     .vyz = p.vyz - q.vyz};
        CHECK(largest(p) > 0.0);
        CHECK(largest(difference) < 1e-10 * largest(p));
    }
}

TEST_CASE("REQ-035-09: the forces of a shell are in its axes", "[shell][element]")
{
    // In the plane yz: global X is along the normal, so the local x is global
    // Y and the local y is global Z. A tension along Z and a moment with
    // tension on the side of +X: there u_z = X (theta x n)_z = -ry X.
    const Shape x = {{0, 0, 0}, {0, 2, 0}, {0, 2, 1}, {0, 0, 1}};
    const ShellData data = someData();
    constexpr double kStrain = 1e-3;
    constexpr double kCurvature = 2e-3;
    VectorXd u = VectorXd::Zero(24);
    for (std::size_t i = 0; i < 4; ++i) {
        const double z = x[i].z();
        u(rowOf(i)) = -0.5 * kCurvature * z * z;
        u(rowOf(i) + 2) = kStrain * z;
        u(rowOf(i) + 4) = -kCurvature * z;
    }
    CHECK(fem::core::shellFrame(Vector3d::UnitX(), std::nullopt).x.isApprox(Vector3d::UnitY()));
    const ShellTensors out = resultOf(x, data, u);
    constexpr double kPlane = 1000.0 * 0.1 / 0.91;
    for (const ShellTensor& t : out.stress) {
        CHECK(std::abs((t.nyy / (kPlane * kStrain)) - 1.0) < 1e-10);
        CHECK(std::abs((t.nxx / (0.3 * kPlane * kStrain)) - 1.0) < 1e-10);
        CHECK(std::abs((t.myy / (kPlane * 0.01 / 12.0 * kCurvature)) - 1.0) < 1e-10);
    }
    CHECK(std::abs(out.strain[0].nyy - kStrain) < 1e-15);
    CHECK(std::abs(out.strain[0].myy - kCurvature) < 1e-14);
}

TEST_CASE("REQ-035-04: the loads of the face have the right resultants", "[shell][loads]")
{
    const int which = GENERATE(range(0, kShapes));
    CAPTURE(which);
    const Shape x = moved(shapeOf(which));
    const Vector3d area = areaVector(x);
    const auto resultants = [&x](const VectorXd& f) {
        return Eigen::Matrix<double, 6, 1>(rigidMotions(x).transpose() * f);
    };
    // A load per area puts no moments on the nodes.
    const auto hasMoments = [](const VectorXd& f) {
        bool any = false;
        for (Eigen::Index i = 3; i < f.size(); i += 6) {
            any = any || !f.segment<3>(i).isZero(0.0);
        }
        return any;
    };
    ShellData data = someData();
    data.pressure = 3.0;
    VectorXd f = systemOf(x, data).f;
    CHECK((resultants(f).head<3>() + 3.0 * area).norm() < 1e-13);
    CHECK_FALSE(hasMoments(f));
    data.flip = true;
    f = systemOf(x, data).f;
    CHECK((resultants(f).head<3>() - 3.0 * area).norm() < 1e-13);

    data = someData();
    data.traction = Vector3d(1.0, 2.0, -3.0);
    data.bodyForce = Vector3d(0.0, 5.0, 1.0);
    f = systemOf(x, data).f;
    CHECK_FALSE(hasMoments(f));
    const Vector3d load = data.traction + (data.thickness * data.bodyForce);
    const auto total = resultants(f);
    CHECK(total.head<3>().normalized().isApprox(load.normalized(), 1e-12));
    if (isFlat(which)) {
        const Body body = bodyOf(x);
        CHECK((total.head<3>() - body.area * load).norm() < 1e-12);
        CHECK((total.tail<3>() - body.first.cross(load)).norm() < 1e-11);
    }
}

TEST_CASE("REQ-035-04: the loads of the edges", "[shell][loads]")
{
    const bool flip = GENERATE(false, true);
    const bool triangle = GENERATE(false, true);
    // In the plane xy; side 1 goes up at x = 2: outward is +x.
    Shape x = {{0, 0, 0}, {2, 0, 0}, {2, 3, 0}};
    if (!triangle) {
        x.emplace_back(0, 3, 0);
    }
    ShellData data = someData();
    data.flip = flip;
    data.hasEdges = true;
    data.edges[1].local = Vector3d(5.0, 7.0, 11.0);
    data.edges[1].global = Vector3d(0.0, 0.0, 1.0);
    data.edges[1].moment = 2.0;
    const VectorXd f = systemOf(x, data).f;
    const Vector3d force(5.0, 7.0, flip ? -10.0 : 12.0);
    for (const std::size_t node : {1U, 2U}) {
        CHECK((f.segment<3>(rowOf(node)) - 1.5 * force).norm() < 1e-13);
        // The couple of the outward force on the bulge of the side:
        // 3/2 q L^2 / 12, against each other.
        const double couple = (node == 1 ? -1.0 : 1.0) * 1.5 * 5.0 * 9.0 / 12.0;
        CHECK((f.segment<3>(rowOf(node) + 3) - Vector3d(0.0, 3.0, couple)).norm() < 1e-13);
    }
    CHECK(f.head<6>().isZero(0.0));
}

TEST_CASE("REQ-035-04: a free shell takes its thermal shape without forces", "[shell][loads]")
{
    const int which = GENERATE(0, 1, 2, 5, 6);
    const bool flip = GENERATE(false, true);
    CAPTURE(which, flip);
    const Shape& x = shapeOf(which);
    ShellData data = someData();
    data.freeStrain = 1e-3;
    data.freeCurvature = 4e-3; // along the turned normal
    data.flip = flip;
    const double curvature = flip ? -4e-3 : 4e-3;
    VectorXd u = VectorXd::Zero(rowOf(x.size()));
    for (std::size_t i = 0; i < x.size(); ++i) {
        u.segment<2>(rowOf(i)) = 1e-3 * x[i].head<2>();
        u(rowOf(i) + 2) = -0.5 * curvature * x[i].squaredNorm();
        u(rowOf(i) + 3) = -curvature * x[i].y();
        u(rowOf(i) + 4) = curvature * x[i].x();
    }
    const System s = systemOf(x, data);
    CHECK((s.k * u - s.f).cwiseAbs().maxCoeff() < 1e-12 * s.f.cwiseAbs().maxCoeff());
    const ShellTensors out = resultOf(x, data, u);
    for (std::size_t i = 0; i < x.size(); ++i) {
        CHECK(largest(out.stress[i]) < 1e-12);
        CHECK(std::abs(out.strain[i].nxx - 1e-3) < 1e-14);
        CHECK(std::abs(out.strain[i].myy - 4e-3) < 1e-13);
    }
    // Held, the plate pushes: N = -E t alpha dT / (1 - nu), M likewise.
    const ShellTensors held = resultOf(x, data, VectorXd::Zero(u.size()));
    CHECK(std::abs((held.stress[0].nxx / (-1000.0 * 0.1 * 1e-3 / 0.7)) - 1.0) < 1e-12);
    CHECK(std::abs((held.centroidStress[0].mxx / (-1000.0 * 1e-3 / 12.0 * 4e-3 / 0.7)) - 1.0) <
          1e-12);
}

TEST_CASE("REQ-035-05: the springs of the face", "[shell][loads]")
{
    const int which = GENERATE(range(0, kShapes));
    CAPTURE(which);
    const Shape x = moved(shapeOf(which));
    ShellData data = someData();
    data.spring = Vector3d(10.0, 20.0, 40.0);
    data.springAxes = GENERATE(FaceAxes::Global, FaceAxes::NormalTangent);
    const MatrixXd springs = systemOf(x, data).k - systemOf(x, someData()).k;

    const Vector3d shift(1.0, -2.0, 0.5);
    const std::vector<Vector3d> shifts(x.size(), shift);
    const VectorXd f = springs * (rigidMotions(x).leftCols<3>() * shift);
    const auto forces = fem::core::shellSpringForces(elementNodes(x), data, shifts);
    REQUIRE(forces.size() == x.size());
    Vector3d total = Vector3d::Zero();
    for (std::size_t i = 0; i < x.size(); ++i) {
        CHECK((f.segment<3>(rowOf(i)) - forces[i]).norm() < 1e-11);
        CHECK(f.segment<3>(rowOf(i) + 3).norm() < 1e-11);
        total += forces[i];
    }
    if (isFlat(which)) {
        const double area = areaVector(x).norm();
        const Vector3d n = areaVector(x) / area;
        const Vector3d normal = n * n.dot(shift);
        const Vector3d perArea = data.springAxes == FaceAxes::Global
                                     ? Vector3d(10.0, -40.0, 20.0)
                                     : Vector3d((10.0 * normal) + (20.0 * (shift - normal)));
        CHECK((total - area * perArea).norm() < 1e-11);
    }
    const auto none = fem::core::shellSpringForces(elementNodes(x), someData(), shifts);
    REQUIRE(none.size() == x.size());
    CHECK(none[0].isZero(0.0));
}

TEST_CASE("REQ-035-08: the mass of a shell element moves as a rigid body", "[shell][mass]")
{
    const int which = GENERATE(range(0, kShapes));
    const MassKind kind = GENERATE(MassKind::Consistent, MassKind::Lumped);
    CAPTURE(which, static_cast<int>(kind));
    const Shape x = moved(shapeOf(which));
    const ShellData data = someData();
    const MatrixXd m = massOf(x, data, kind);
    CHECK((m - m.transpose()).cwiseAbs().maxCoeff() < 1e-16);
    // Definite: the rotation about the normal has a little inertia.
    CHECK(Eigen::SelfAdjointEigenSolver<MatrixXd>(m).eigenvalues()(0) > 0.0);

    const MatrixXd motions = rigidMotions(x);
    const MatrixXd rigid = motions.transpose() * m * motions;
    const double line = data.density * data.thickness; // per area
    const double mass = rigid(0, 0);
    CHECK((rigid.topLeftCorner<3, 3>() - mass * Matrix3d::Identity()).cwiseAbs().maxCoeff() <
          1e-14);
    if (!isFlat(which)) {
        // The area of a warped element is above that of its projection.
        CHECK(mass > line * areaVector(x).norm());
        CHECK(mass < 1.25 * line * areaVector(x).norm());
        return;
    }
    const Body body = bodyOf(x);
    CHECK(std::abs((mass / (line * body.area)) - 1.0) < 1e-13);
    for (int a = 0; a < 3; ++a) {
        const Vector3d exact = line * Vector3d::Unit(a).cross(body.first);
        CHECK((rigid.block<3, 1>(0, 3 + a) - exact).norm() < 1e-12);
    }
    if (kind == MassKind::Consistent) {
        const Vector3d n = areaVector(x).normalized();
        const double rotary = line * data.thickness * data.thickness / 12.0 * body.area;
        const Matrix3d inertia =
            (line * (body.second.trace() * Matrix3d::Identity() - body.second)) +
            (rotary * (Matrix3d::Identity() - n * n.transpose()));
        CHECK((rigid.bottomRightCorner<3, 3>() - inertia).cwiseAbs().maxCoeff() <
              1e-12 * inertia.cwiseAbs().maxCoeff());
        return;
    }
    // Lumped: no terms between nodes (ADR 0030).
    MatrixXd between = m;
    for (std::size_t i = 0; i < x.size(); ++i) {
        between.block<6, 6>(rowOf(i), rowOf(i)).setZero();
    }
    CHECK(between.isZero(0.0));
}

TEST_CASE("REQ-035-03: degenerate and folded shell elements are refused", "[shell][element]")
{
    const std::vector<ShellData> data = {someData()};
    const std::vector<Shape> bad = {
        {{0, 0, 0}, {1, 0, 0}, {2, 0, 0}},                // in a line
        {{0, 0, 0}, {1, 0, 0}, {2, 0, 0}, {3, 0, 0}},     // in a line
        {{0, 0, 0}, {1, 0, 0}, {0, 1, 0}, {1, 1, 0}},     // crossed
        {{0, 0, 0}, {1, 0, 0}, {0.2, 0.2, 0}, {0, 1, 0}}, // reentrant
        {{0, 0, 0}, {1, 0, 0}, {1, 0, 0}, {0, 1, 0}},     // two nodes together
    };
    for (std::size_t i = 0; i < bad.size(); ++i) {
        CAPTURE(i);
        const auto n = rowOf(bad[i].size());
        MatrixXd k = MatrixXd::Zero(n, n);
        VectorXd f = VectorXd::Zero(n);
        const ElementNodes nodes = elementNodes(bad[i]);
        CHECK_FALSE(ShellElement(data).compute(nodes, 0, k, f).has_value());
        CHECK_FALSE(ShellElement(data).mass(nodes, 0, MassKind::Lumped, k).has_value());
        ShellTensors out;
        CHECK_FALSE(fem::core::appendShellResult(nodes, data[0], {}, out).has_value());
        CHECK(out.empty());
    }
    // Strongly warped but not folded: accepted.
    CHECK(systemOf({{0, 0, 0}, {1, 0, 0.8}, {1, 1, 0}, {0, 1, 0.8}}, data[0]).k.allFinite());

    ElementNodes other = elementNodes(shapeOf(5));
    other.type = ElementType::Tri6;
    MatrixXd k = MatrixXd::Zero(18, 18);
    VectorXd f = VectorXd::Zero(18);
    CHECK_FALSE(ShellElement(data).compute(other, 0, k, f).has_value());
}
