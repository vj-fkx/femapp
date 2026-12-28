#include "detail/shell_points.hpp"

#include <Eigen/Geometry>
#include <Eigen/LU> // inverse(): without it Eigen recurses forever in Release
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <numbers>
#include <utility>

namespace fem::core::detail {

namespace {

using Eigen::Matrix2d;
using Eigen::Matrix3d;
using Eigen::Vector2d;
using Eigen::Vector3d;
using Row = Eigen::Matrix<double, 1, kShellAll>;

constexpr double kZeroArea = 1e-12; // of the square of the size
constexpr double kShearFactor = 5.0 / 6.0;

constexpr std::array<double, 4> kQuadXi = {-1.0, 1.0, 1.0, -1.0};
constexpr std::array<double, 4> kQuadEta = {-1.0, -1.0, 1.0, 1.0};

std::size_t at(int i)
{
    return static_cast<std::size_t>(i);
}

// The columns of the displacements and of the rotations of node i.
auto shiftOf(Row& row, int i)
{
    return row.segment<3>(Eigen::Index{6} * i);
}
auto turnOf(Row& row, int i)
{
    return row.segment<3>((Eigen::Index{6} * i) + 3);
}

double size2Of(const ElementNodes& nodes)
{
    double size2 = 0.0;
    for (int i = 1; i < nodes.count; ++i) {
        size2 = std::max(size2, (nodes.x[at(i)] - nodes.x[0]).squaredNorm());
    }
    return size2;
}

// --- Quad4 -----------------------------------------------------------------

struct QuadShape
{
    std::array<double, 4> n{};
    std::array<Vector2d, 4> d{}; // along xi and eta
};

QuadShape quadShape(double xi, double eta)
{
    QuadShape s;
    for (std::size_t i = 0; i < 4; ++i) {
        const double a = 1.0 + (xi * kQuadXi[i]);
        const double b = 1.0 + (eta * kQuadEta[i]);
        s.n[i] = 0.25 * a * b;
        s.d[i] = Vector2d(0.25 * kQuadXi[i] * b, 0.25 * a * kQuadEta[i]);
    }
    return s;
}

// The value and the derivatives along xi and eta (columns) of a vector field
// given at the nodes.
struct Field
{
    Vector3d value = Vector3d::Zero();
    Eigen::Matrix<double, 3, 2> d = Eigen::Matrix<double, 3, 2>::Zero();
};

template <std::size_t N>
Field fieldAt(const QuadShape& s, const std::array<Vector3d, N>& nodal)
{
    Field f;
    for (std::size_t i = 0; i < 4; ++i) {
        f.value += s.n[i] * nodal[i];
        f.d += nodal[i] * s.d[i].transpose();
    }
    return f;
}

// The axes `from` turned the shortest way until their normal is `normal`.
Matrix3d carried(const Matrix3d& from, const Vector3d& normal)
{
    const Vector3d old = from.col(2);
    const Vector3d sum = old + normal;
    Matrix3d to;
    const Vector3d x = from.col(0) - (sum * (normal.dot(from.col(0)) / (1.0 + old.dot(normal))));
    to.col(2) = normal;
    to.col(0) = (x - x.dot(normal) * normal).normalized();
    to.col(1) = normal.cross(to.col(0));
    return to;
}

class Quad
{
public:
    Quad(const ElementNodes& nodes, double turn)
        : m_x{nodes.x[0], nodes.x[1], nodes.x[2], nodes.x[3]}
        , m_turn(turn)
    {}

    Expected<void> prepare(double size2)
    {
        const Vector3d centre = cross(fieldAt(quadShape(0.0, 0.0), m_x));
        const double tolerance = kZeroArea * size2;
        if (!(centre.norm() > tolerance)) {
            return makeError("The element has zero area.");
        }
        const Vector3d normal = centre.normalized();
        for (int i = 0; i < 4; ++i) {
            const Vector3d c = cross(fieldAt(quadShape(kQuadXi[at(i)], kQuadEta[at(i)]), m_x));
            // Along the normal of the centre the Jacobian is linear in xi and
            // eta: the corners bound it over the element.
            if (!(c.dot(normal) > tolerance)) {
                return makeError("The element is folded or distorted: its Jacobian is zero or "
                                 "changes sign inside it.");
            }
            m_normals[at(i)] = c.normalized();
        }
        const Field x = fieldAt(quadShape(0.0, 0.0), m_x);
        m_axes.col(2) = normal;
        m_axes.col(0) = x.d.col(0).normalized();
        m_axes.col(1) = normal.cross(m_axes.col(0));
        m_centreJacobian = jacobian(x, m_axes);
        // The sides bulge with the rotations of their ends as those of the
        // triangle do (Felippa's eq. 22, side by side), so that both agree on
        // the forces along a shared side: a mean strain, zero for equal
        // rotations. Without it a mesh of both fails the patch test.
        const double scale = m_turn * kSideBulge / (12.0 * centre.norm() * 4.0);
        for (int i = 0; i < 4; ++i) {
            const Vector3d& here = m_x[at(i)];
            const Vector2d before =
                m_axes.leftCols<2>().transpose() * (here - m_x[at((i + 3) % 4)]);
            const Vector2d after = m_axes.leftCols<2>().transpose() * (m_x[at((i + 1) % 4)] - here);
            m_bulge(0, i) = scale * (before.y() * before.y() - after.y() * after.y());
            m_bulge(1, i) = scale * (before.x() * before.x() - after.x() * after.x());
            m_bulge(2, i) = -2.0 * scale * (before.x() * before.y() - after.x() * after.y());
        }
        // Dvorkin and Bathe (1984): gamma_xi zeta at (0, -+1), gamma_eta zeta
        // at (-+1, 0).
        for (int k = 0; k < 2; ++k) {
            const double side = k == 0 ? -1.0 : 1.0;
            m_tied[at(k)] = covariantShear(quadShape(0.0, side), 0);
            m_tied[at(2 + k)] = covariantShear(quadShape(side, 0.0), 1);
        }
        return {};
    }

    [[nodiscard]] const std::array<Vector3d, 4>& normals() const { return m_normals; }
    [[nodiscard]] const Matrix3d& centreAxes() const { return m_axes; }

    void fill(ShellPoint& point, double xi, double eta) const
    {
        const QuadShape s = quadShape(xi, eta);
        const Field x = fieldAt(s, m_x);
        const Field director = fieldAt(s, m_normals);
        const Vector3d area = cross(x);
        point.n = s.n;
        point.area = area.norm();
        point.axes = carried(m_axes, area / point.area);
        const Vector3d e1 = point.axes.col(0);
        const Vector3d e2 = point.axes.col(1);
        const Vector3d normal = point.axes.col(2);
        const Matrix2d inverse = jacobian(x, point.axes).inverse();
        // Of the director along the local x and y.
        const Eigen::Matrix<double, 3, 2> bend = director.d * inverse.transpose();

        std::array<Row, kShellRows> row{};
        row.fill(Row::Zero());
        for (int i = 0; i < 4; ++i) {
            const Vector2d d = inverse * s.d[at(i)];
            const Vector3d& n = m_normals[at(i)];
            shiftOf(row[0], i) = d.x() * e1;
            shiftOf(row[1], i) = d.y() * e2;
            shiftOf(row[2], i) = d.y() * e1 + d.x() * e2;
            // u(z) = u + z theta x n and x(z) = x + z n, n that of the node:
            // the part linear in z of x,a . u,b (symmetric).
            shiftOf(row[3], i) = d.x() * bend.col(0);
            shiftOf(row[4], i) = d.y() * bend.col(1);
            shiftOf(row[5], i) = d.x() * bend.col(1) + d.y() * bend.col(0);
            turnOf(row[3], i) = d.x() * n.cross(e1);
            turnOf(row[4], i) = d.y() * n.cross(e2);
            turnOf(row[5], i) = d.y() * n.cross(e1) + d.x() * n.cross(e2);
            shiftOf(row[kDrillRow], i) = 0.5 * (d.y() * e1 - d.x() * e2);
            turnOf(row[kDrillRow], i) = s.n[at(i)] * normal;
        }
        for (int r = 0; r < 3; ++r) {
            for (int i = 0; i < 4; ++i) {
                turnOf(row[at(r)], i) = m_bulge(r, i) * m_axes.col(2);
            }
        }
        // The lines of a warped surface off its middle are longer or shorter:
        // eps(z) = F^-1 e(z) F^-T, F = 1 + z S, S = the curvature.
        const Matrix2d curvature = bend.transpose() * point.axes.leftCols<2>();
        const Row xx = row[0];
        const Row yy = row[1];
        const Row xy = 0.5 * row[2];
        row[3] -= 2.0 * (curvature(0, 0) * xx + curvature(0, 1) * xy);
        row[4] -= 2.0 * (curvature(1, 0) * xy + curvature(1, 1) * yy);
        row[5] -= 2.0 * (curvature(1, 0) * xx + curvature(0, 1) * yy +
                         (curvature(0, 0) + curvature(1, 1)) * xy);

        const double along = director.value.dot(normal);
        const Row shearXi = (0.5 * (1.0 - eta) * m_tied[0] + 0.5 * (1.0 + eta) * m_tied[1]) / along;
        const Row shearEta = (0.5 * (1.0 - xi) * m_tied[2] + 0.5 * (1.0 + xi) * m_tied[3]) / along;
        row[6] = inverse(0, 0) * shearXi + inverse(0, 1) * shearEta;
        row[7] = inverse(1, 0) * shearXi + inverse(1, 1) * shearEta;
        for (int r = 0; r < kShellRows; ++r) {
            point.b.row(r) = row[at(r)];
        }

        // The QM6 modes 1 - xi^2 and 1 - eta^2, in the plane of the centre.
        const double scale = m_centreJacobian.determinant() * m_turn / point.area;
        const Matrix2d inverse0 = m_centreJacobian.inverse();
        const std::array<Vector2d, 2> d = {
            scale * (inverse0 * Vector2d(-2.0 * xi, 0.0)),
            scale * (inverse0 * Vector2d(0.0, -2.0 * eta)),
        };
        for (int m = 0; m < 2; ++m) {
            const int u = kShellDofs + m;
            const int v = u + 2;
            point.b(0, u) = d[at(m)].x();
            point.b(1, v) = d[at(m)].y();
            point.b(2, u) = d[at(m)].y();
            point.b(2, v) = d[at(m)].x();
            point.b(kDrillRow, u) = 0.5 * d[at(m)].y();
            point.b(kDrillRow, v) = -0.5 * d[at(m)].x();
        }
    }

private:
    [[nodiscard]] Vector3d cross(const Field& x) const
    {
        return m_turn * x.d.col(0).cross(x.d.col(1));
    }
    // Rows: xi and eta; columns: the local x and y.
    [[nodiscard]] static Matrix2d jacobian(const Field& x, const Matrix3d& axes)
    {
        return x.d.transpose() * axes.leftCols<2>();
    }
    [[nodiscard]] Row covariantShear(const QuadShape& s, int direction) const
    {
        const Field x = fieldAt(s, m_x);
        const Field director = fieldAt(s, m_normals);
        const Vector3d g = x.d.col(direction);
        Row row = Row::Zero();
        for (int i = 0; i < 4; ++i) {
            shiftOf(row, i) = s.d[at(i)](direction) * director.value;
            turnOf(row, i) = s.n[at(i)] * m_normals[at(i)].cross(g);
        }
        return row;
    }

    std::array<Vector3d, 4> m_x;
    double m_turn; // -1: the normal turned
    std::array<Vector3d, 4> m_normals{};
    Matrix3d m_axes = Matrix3d::Identity(); // at the centre
    Matrix2d m_centreJacobian = Matrix2d::Identity();
    std::array<Row, 4> m_tied{};
    // eps_x, eps_y, gamma_xy per rotation of each node about the normal of
    // the centre.
    Eigen::Matrix<double, 3, 4> m_bulge = Eigen::Matrix<double, 3, 4>::Zero();
};

Expected<ShellPoints> quadPoints(const ElementNodes& nodes, bool flip)
{
    Quad quad(nodes, flip ? -1.0 : 1.0);
    if (auto ready = quad.prepare(size2Of(nodes)); !ready) {
        return tl::unexpected(ready.error());
    }
    ShellPoints out;
    out.nodes = 4;
    out.inner = 4;
    out.count = 4;
    out.normals = quad.normals();
    for (int i = 0; i < 4; ++i) {
        out.axes[at(i)] = carried(quad.centreAxes(), quad.normals()[at(i)]);
    }
    out.axes[4] = quad.centreAxes();
    Eigen::Matrix<double, kShellRows, kShellInner> mean =
        Eigen::Matrix<double, kShellRows, kShellInner>::Zero();
    double area = 0.0;
    for (int q = 0; q < 4; ++q) {
        ShellPoint& point = out.point[at(q)];
        quad.fill(point, kQuadXi[at(q)] * std::numbers::inv_sqrt3,
                  kQuadEta[at(q)] * std::numbers::inv_sqrt3);
        mean += point.area * point.b.rightCols<kShellInner>();
        area += point.area;
    }
    // The patch test: the integral of the strains of the modes is zero.
    mean /= area;
    for (int q = 0; q < 4; ++q) {
        out.point[at(q)].b.rightCols<kShellInner>() -= mean;
    }
    return out;
}

// --- Tri3 ------------------------------------------------------------------

using Matrix39 = Eigen::Matrix<double, 3, 9>;

// The plane triangle, its nodes counterclockwise about its normal.
struct Triangle
{
    std::array<int, 3> order{0, 1, 2}; // the element's nodes
    std::array<Vector2d, 3> x{};
    Matrix3d axes = Matrix3d::Identity();
    double area = 0.0;
};

Expected<Triangle> triangleOf(const ElementNodes& nodes, bool flip)
{
    Triangle t;
    if (flip) {
        std::swap(t.order[1], t.order[2]);
    }
    const Vector3d& origin = nodes.x[at(t.order[0])];
    const Vector3d a = nodes.x[at(t.order[1])] - origin;
    const Vector3d b = nodes.x[at(t.order[2])] - origin;
    const Vector3d normal = a.cross(b);
    if (!(normal.norm() > kZeroArea * size2Of(nodes))) {
        return makeError("The element has zero area.");
    }
    t.area = 0.5 * normal.norm();
    t.axes.col(2) = normal.normalized();
    t.axes.col(0) = a.normalized();
    t.axes.col(1) = t.axes.col(2).cross(t.axes.col(0));
    t.x = {Vector2d::Zero(), t.axes.leftCols<2>().transpose() * a,
           t.axes.leftCols<2>().transpose() * b};
    return t;
}

// The optimal triangle with drilling freedoms of Felippa (2003), "A study of
// optimal membrane triangles with drilling freedoms", CMAME 192, eqs. (16),
// (22), (29) and the listing of fig. 10: the strains on u, v, theta of each
// node are basic + higher at the corners, linear between them. `higher`
// comes without its scale: (3/2) sqrt(beta0) in the stiffness and 3/2 in the
// recovery (eq. 49).
struct TriangleMembrane
{
    Matrix39 basic = Matrix39::Zero();
    std::array<Matrix39, 3> higher{};
};

TriangleMembrane membraneOf(const Triangle& t)
{
    TriangleMembrane m;
    const auto d = [&t](int i, int j) -> Vector2d { return t.x[at(i)] - t.x[at(j)]; };
    // eq. (22), node by node: i, and j and k after it.
    for (int i = 0; i < 3; ++i) {
        const int j = (i + 1) % 3;
        const int k = (i + 2) % 3;
        const Vector2d jk = d(j, k);
        const Vector2d ik = d(i, k);
        const Vector2d ji = d(j, i);
        const Eigen::Index c = Eigen::Index{3} * i;
        m.basic(0, c) = jk.y();
        m.basic(1, c + 1) = -jk.x();
        m.basic(2, c) = -jk.x();
        m.basic(2, c + 1) = jk.y();
        m.basic(0, c + 2) = kSideBulge / 6.0 * jk.y() * (ik.y() - ji.y());
        m.basic(1, c + 2) = kSideBulge / 6.0 * -jk.x() * (-ik.x() + ji.x());
        m.basic(2, c + 2) = kSideBulge / 3.0 * (-ik.x() * ik.y() + ji.x() * ji.y());
    }
    m.basic /= 2.0 * t.area;

    // The hierarchical rotations: theta minus that of the linear field.
    Eigen::Matrix<double, 3, 9> turns = Eigen::Matrix<double, 3, 9>::Zero();
    for (int i = 0; i < 3; ++i) {
        const Vector2d kj = d((i + 2) % 3, (i + 1) % 3);
        for (int r = 0; r < 3; ++r) {
            turns(r, Eigen::Index{3} * i) = kj.x() / (4.0 * t.area);
            turns(r, (Eigen::Index{3} * i) + 1) = kj.y() / (4.0 * t.area);
        }
        turns(i, (Eigen::Index{3} * i) + 2) = 1.0;
    }
    const Vector2d d12 = d(0, 1);
    const Vector2d d23 = d(1, 2);
    const Vector2d d31 = d(2, 0);
    // From the natural strains along the sides 21, 32 and 13, each times the
    // square of its length, which the matrices Q divide by.
    Matrix3d natural;
    natural.row(0) << -d23.y() * d31.y(), -d31.y() * d12.y(), -d12.y() * d23.y();
    natural.row(1) << -d23.x() * d31.x(), -d31.x() * d12.x(), -d12.x() * d23.x();
    natural.row(2) << d23.y() * d31.x() + d23.x() * d31.y(), //
        d31.y() * d12.x() + d31.x() * d12.y(),               //
        d12.y() * d23.x() + d12.x() * d23.y();
    natural /= 4.0 * t.area * t.area;
    // beta1 to beta9 of the optimal triangle: 1 2 1, 0 1 -1, -1 -1 -2.
    std::array<Matrix3d, 3> q{};
    q[0] << 1.0, 2.0, 1.0, 0.0, 1.0, -1.0, -1.0, -1.0, -2.0;
    q[1] << -2.0, -1.0, -1.0, 1.0, 1.0, 2.0, -1.0, 0.0, 1.0;
    q[2] << 1.0, -1.0, 0.0, -1.0, -2.0, -1.0, 2.0, 1.0, 1.0;
    for (std::size_t i = 0; i < 3; ++i) {
        m.higher[i] = (2.0 * t.area / 3.0) * natural * q[i] * turns;
    }
    return m;
}

// r, s and the part of the area; of degree 5 (Radon): the bubble is a cubic.
std::array<std::array<double, 3>, kShellPoints> triangleRule()
{
    const double root = std::sqrt(15.0);
    const double a = (6.0 - root) / 21.0;
    const double b = (6.0 + root) / 21.0;
    const double wa = (155.0 - root) / 1200.0;
    const double wb = (155.0 + root) / 1200.0;
    const double c = 1.0 / 3.0;
    return {{{c, c, 0.225},
             {a, a, wa},
             {1.0 - (2.0 * a), a, wa},
             {a, 1.0 - (2.0 * a), wa},
             {b, b, wb},
             {1.0 - (2.0 * b), b, wb},
             {b, 1.0 - (2.0 * b), wb}}};
}

// The MITC3+ transverse shear (Lee, Lee and Bathe, 2014, "The MITC3+ shell
// element and its performance", Comput. Struct. 138; as in Lee, Lee and Bathe
// 2015, Comput. Struct. 153, eq. 9 and table 1): the covariant strains tied
// at the points A to F. The rotation is linear plus the bubble
// 27 r s (1 - r - s) times an inner one (the rotation of the internal node
// minus the mean of the corners).
class TriangleShear
{
public:
    explicit TriangleShear(const Triangle& t)
        : m_t(t)
    {
        constexpr double kD = 1e-4; // d of table 1
        constexpr double kSixth = 1.0 / 6.0;
        constexpr double kThird = 1.0 / 3.0;
        const Row centre = along(0, kSixth, kSixth) + along(1, kSixth, kSixth); // C
        const auto atB = [&](int i) { return along(i, 2.0 * kThird, kSixth); };
        const auto atA = [&](int i) { return along(i, kSixth, 2.0 * kThird); };
        m_r = 2.0 * kThird * (atB(0) - 0.5 * atB(1)) + kThird * centre;
        m_s = 2.0 * kThird * (atA(1) - 0.5 * atA(0)) + kThird * centre;
        m_twist = along(0, kThird + kD, kThird + kD) - along(0, kThird + kD, kThird - 2.0 * kD) -
                  along(1, kThird + kD, kThird + kD) + along(1, kThird - 2.0 * kD, kThird + kD);
        Matrix2d jacobian;
        jacobian.row(0) = t.x[1].transpose();
        jacobian.row(1) = t.x[2].transpose();
        m_inverse = jacobian.inverse();
    }

    // gamma_xz and gamma_yz.
    [[nodiscard]] std::array<Row, 2> at(double r, double s) const
    {
        const Row rt = m_r + (m_twist * ((3.0 * s) - 1.0) / 3.0);
        const Row st = m_s + (m_twist * (1.0 - (3.0 * r)) / 3.0);
        return {m_inverse(0, 0) * rt + m_inverse(0, 1) * st,
                m_inverse(1, 0) * rt + m_inverse(1, 1) * st};
    }
    // Rows: d/dx, d/dy; columns: d/dr, d/ds.
    [[nodiscard]] const Matrix2d& inverse() const { return m_inverse; }

private:
    // The covariant strain of the displacement field along r (0) or s (1).
    [[nodiscard]] Row along(int direction, double r, double s) const
    {
        const Vector2d g = m_t.x[detail::at(direction + 1)];
        const Vector3d g3 = m_t.axes.leftCols<2>() * g;
        const Vector3d normal = m_t.axes.col(2);
        const std::array<double, 3> h = {1.0 - r - s, r, s};
        Row row = Row::Zero();
        shiftOf(row, m_t.order[0]) = -normal;
        shiftOf(row, m_t.order[detail::at(direction + 1)]) = normal;
        for (int i = 0; i < 3; ++i) {
            turnOf(row, m_t.order[detail::at(i)]) = h[detail::at(i)] * normal.cross(g3);
        }
        row.segment<2>(kShellDofs) = 27.0 * h[0] * h[1] * h[2] * g;
        return row;
    }

    const Triangle& m_t;
    Row m_r = Row::Zero();
    Row m_s = Row::Zero();
    Row m_twist = Row::Zero();
    Matrix2d m_inverse = Matrix2d::Identity();
};

// Adds a 3 x 9 membrane matrix (u, v, theta per node) to the dofs in space.
void addMembrane(ShellB& b, const Triangle& t, const Matrix39& membrane)
{
    for (int i = 0; i < 3; ++i) {
        const Eigen::Index c = Eigen::Index{3} * i;
        const Eigen::Index to = Eigen::Index{6} * t.order[at(i)];
        b.block<3, 3>(0, to) += membrane.middleCols<2>(c) * t.axes.leftCols<2>().transpose();
        b.block<3, 3>(0, to + 3) += membrane.col(c + 2) * t.axes.col(2).transpose();
    }
}

Expected<ShellPoints> trianglePoints(const ElementNodes& nodes, const ShellData& data)
{
    const auto triangle = triangleOf(nodes, data.flip);
    if (!triangle) {
        return tl::unexpected(triangle.error());
    }
    const Triangle& t = *triangle;
    ShellPoints out;
    out.nodes = 3;
    out.inner = 2;
    out.count = kShellPoints;
    out.normals.fill(t.axes.col(2));
    out.axes.fill(t.axes);

    const TriangleMembrane membrane = membraneOf(t);
    const double nu = data.poissonsRatio;
    // eq. (42), with the floor that keeps the element stable near nu = 1/2.
    const double beta0 = std::max(0.5 * (1.0 - 4.0 * nu * nu), 0.01);
    const double scale = 1.5 * std::sqrt(beta0);
    const TriangleShear shear(t);
    const Matrix2d& inverse = shear.inverse();
    const Vector3d e1 = t.axes.col(0);
    const Vector3d e2 = t.axes.col(1);
    // Of the linear shape functions.
    const std::array<Vector2d, 3> d = {inverse * Vector2d(-1.0, -1.0), inverse * Vector2d(1.0, 0.0),
                                       inverse * Vector2d(0.0, 1.0)};
    const auto rule = triangleRule();
    for (int q = 0; q < kShellPoints; ++q) {
        const auto& [r, s, weight] = rule[at(q)];
        const std::array<double, 3> h = {1.0 - r - s, r, s};
        ShellPoint& point = out.point[at(q)];
        point.axes = t.axes;
        point.area = weight * t.area;
        Matrix39 strain = membrane.basic;
        for (std::size_t i = 0; i < 3; ++i) {
            strain += scale * h[i] * membrane.higher[i];
        }
        addMembrane(point.b, t, strain);
        for (int i = 0; i < 3; ++i) {
            const int node = t.order[at(i)];
            const Vector2d& g = d[at(i)];
            point.n[at(node)] = h[at(i)];
            // beta = theta x n: beta_x = theta_y, beta_y = -theta_x.
            const Eigen::Index c = (Eigen::Index{6} * node) + 3;
            point.b.block<1, 3>(3, c) = g.x() * e2.transpose();
            point.b.block<1, 3>(4, c) = -g.y() * e1.transpose();
            point.b.block<1, 3>(5, c) = (g.y() * e2 - g.x() * e1).transpose();
            point.b.block<1, 3>(kDrillRow, c - 3) = 0.5 * (g.y() * e1 - g.x() * e2).transpose();
            point.b.block<1, 3>(kDrillRow, c) = h[at(i)] * t.axes.col(2).transpose();
        }
        const Vector2d bubble =
            27.0 * (inverse * Vector2d(s * (1.0 - 2.0 * r - s), r * (1.0 - r - 2.0 * s)));
        point.b(3, kShellDofs) = bubble.x();
        point.b(4, kShellDofs + 1) = bubble.y();
        point.b(5, kShellDofs) = bubble.y();
        point.b(5, kShellDofs + 1) = bubble.x();
        const auto gamma = shear.at(r, s);
        point.b.row(6) = gamma[0];
        point.b.row(7) = gamma[1];
    }
    return out;
}

} // namespace

Expected<ShellPoints> shellPoints(const ElementNodes& nodes, const ShellData& data)
{
    if (nodes.type == ElementType::Quad4 && nodes.count == 4) {
        return quadPoints(nodes, data.flip);
    }
    if (nodes.type == ElementType::Tri3 && nodes.count == 3) {
        return trianglePoints(nodes, data);
    }
    return makeError("A shell element must be a Tri3 or a Quad4.");
}

ShellSidePoint shellSidePoint(const ElementNodes& nodes, int side, double s, bool flip)
{
    const int next = (side + 1) % nodes.count;
    const Vector3d along = nodes.x[at(next)] - nodes.x[at(side)];
    Vector3d normal;
    if (nodes.count == 4) {
        const double xi = ((1.0 - s) * kQuadXi[at(side)]) + (s * kQuadXi[at(next)]);
        const double eta = ((1.0 - s) * kQuadEta[at(side)]) + (s * kQuadEta[at(next)]);
        const Field x = fieldAt(quadShape(xi, eta), nodes.x);
        normal = x.d.col(0).cross(x.d.col(1)).normalized();
    } else {
        normal = (nodes.x[1] - nodes.x[0]).cross(nodes.x[2] - nodes.x[0]).normalized();
    }
    return {.normal = flip ? Vector3d(-normal) : normal,
            .outward = along.cross(normal).normalized()};
}

ShellStrain ShellRigidity::forces(const ShellStrain& strain) const
{
    ShellStrain out;
    out.head<3>().noalias() = membrane * strain.head<3>();
    out.segment<3>(3).noalias() = bending * strain.segment<3>(3);
    out.segment<2>(6) = shear * strain.segment<2>(6);
    out(kDrillRow) = drill * strain(kDrillRow);
    return out;
}

ShellRigidity shellRigidity(const ShellData& data, int nodes)
{
    const double t = data.thickness;
    const double nu = data.poissonsRatio;
    const double shear = data.youngsModulus / (2.0 * (1.0 + nu));
    const double plane = data.youngsModulus / (1.0 - nu * nu);
    ShellRigidity r;
    r.membrane << plane, nu * plane, 0.0, nu * plane, plane, 0.0, 0.0, 0.0, shear;
    r.membrane *= t;
    r.bending = r.membrane * (t * t / 12.0);
    r.shear = kShearFactor * shear * t;
    // The triangle has the rotation about its normal in its membrane.
    r.drill = nodes == 4 ? kShellDrill * shear * t : 0.0;
    return r;
}

std::array<Vector3d, 3> triangleMembraneVariation(const ElementNodes& nodes,
                                                  const ShellPoints& points,
                                                  const Eigen::Matrix<double, kShellDofs, 1>& u)
{
    std::array<Vector3d, 3> out{};
    out.fill(Vector3d::Zero());
    const Vector3d normal = (nodes.x[1] - nodes.x[0]).cross(nodes.x[2] - nodes.x[0]);
    const auto triangle = triangleOf(nodes, normal.dot(points.normals[0]) < 0.0);
    if (!triangle) {
        return out;
    }
    const TriangleMembrane membrane = membraneOf(*triangle);
    for (std::size_t i = 0; i < 3; ++i) {
        ShellB b = ShellB::Zero();
        addMembrane(b, *triangle, 1.5 * membrane.higher[i]);
        out[at(triangle->order[i])] = b.topLeftCorner<3, kShellDofs>() * u;
    }
    return out;
}

} // namespace fem::core::detail
