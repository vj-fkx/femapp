#include <fem/core/shape_functions.hpp>

#include <Eigen/LU>
#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <stdexcept>
#include <utility>
#include <vector>

namespace fem::core {

namespace {

// A monomial xi^a eta^b zeta^c.
using Exponents = std::array<std::uint8_t, 3>;

// Polynomial space of a type (design 006 §5.1).
std::vector<Exponents> spaceOf(ElementType type)
{
    std::vector<Exponents> space;
    const auto add = [&space](int a, int b, int c) {
        space.push_back({static_cast<std::uint8_t>(a), static_cast<std::uint8_t>(b),
                         static_cast<std::uint8_t>(c)});
    };
    // Complete polynomials of total degree <= p in `dims` variables.
    const auto complete = [&](int p, int dims) {
        for (int a = 0; a <= p; ++a) {
            for (int b = 0; b <= (dims > 1 ? p - a : 0); ++b) {
                for (int c = 0; c <= (dims > 2 ? p - a - b : 0); ++c) {
                    add(a, b, c);
                }
            }
        }
    };
    // Tensor products of degree p in each of `dims` variables; with
    // `serendipity`, at most one variable reaches the degree 2.
    const auto tensor = [&](int p, int dims, bool serendipity) {
        for (int a = 0; a <= p; ++a) {
            for (int b = 0; b <= (dims > 1 ? p : 0); ++b) {
                for (int c = 0; c <= (dims > 2 ? p : 0); ++c) {
                    const int squares = (a == 2 ? 1 : 0) + (b == 2 ? 1 : 0) + (c == 2 ? 1 : 0);
                    if (!serendipity || squares <= 1) {
                        add(a, b, c);
                    }
                }
            }
        }
    };
    // Prism: P_p(xi, eta) x {zeta^0 .. zeta^q}, plus P1(xi, eta) x zeta^2
    // for the 15-node serendipity prism.
    const auto prism = [&](int p, int q, bool serendipity) {
        for (int c = 0; c <= q; ++c) {
            for (int a = 0; a <= p; ++a) {
                for (int b = 0; b <= p - a; ++b) {
                    add(a, b, c);
                }
            }
        }
        if (serendipity) {
            add(0, 0, 2);
            add(1, 0, 2);
            add(0, 1, 2);
        }
    };

    switch (type) {
    case ElementType::Line2:
        tensor(1, 1, false);
        break;
    case ElementType::Line3:
        tensor(2, 1, false);
        break;
    case ElementType::Tri3:
        complete(1, 2);
        break;
    case ElementType::Tri6:
        complete(2, 2);
        break;
    case ElementType::Quad4:
        tensor(1, 2, false);
        break;
    case ElementType::Quad8:
        tensor(2, 2, true);
        break;
    case ElementType::Quad9:
        tensor(2, 2, false);
        break;
    case ElementType::Tet4:
        complete(1, 3);
        break;
    case ElementType::Tet10:
        complete(2, 3);
        break;
    case ElementType::Hex8:
        tensor(1, 3, false);
        break;
    case ElementType::Hex20:
        tensor(2, 3, true);
        break;
    case ElementType::Hex27:
        tensor(2, 3, false);
        break;
    case ElementType::Wedge6:
        prism(1, 1, false);
        break;
    case ElementType::Wedge15:
        prism(2, 1, true);
        break;
    case ElementType::Wedge18:
        prism(2, 2, false);
        break;
    default:
        break;
    }
    return space;
}

// Coefficients of the Lagrange basis in the monomials of the space:
// N_i(xi) = sum_j m_j(xi) C(j, i).
struct Basis
{
    int dimension = 0;
    std::vector<Exponents> space;
    Eigen::MatrixXd coefficients;
};

double power(double x, int k)
{
    double result = 1.0;
    for (int i = 0; i < k; ++i) {
        result *= x;
    }
    return result;
}

Basis makeBasis(ElementType type)
{
    Basis basis;
    basis.dimension = elementTypeInfo(type).dimension;
    basis.space = spaceOf(type);
    const auto nodes = referenceNodeCoordinates(type);
    const auto n = static_cast<Eigen::Index>(nodes.size());
    if (static_cast<Eigen::Index>(basis.space.size()) != n) {
        throw std::logic_error("shape functions: the space does not match the nodes");
    }
    Eigen::MatrixXd vandermonde(n, n);
    for (Eigen::Index i = 0; i < n; ++i) {
        const auto& x = nodes[static_cast<std::size_t>(i)];
        for (Eigen::Index j = 0; j < n; ++j) {
            const Exponents& e = basis.space[static_cast<std::size_t>(j)];
            vandermonde(i, j) = power(x[0], e[0]) * power(x[1], e[1]) * power(x[2], e[2]);
        }
    }
    const Eigen::FullPivLU<Eigen::MatrixXd> lu(vandermonde);
    if (!lu.isInvertible()) {
        throw std::logic_error("shape functions: singular Vandermonde matrix");
    }
    basis.coefficients = lu.inverse();
    return basis;
}

// Tables, prepared once per type on first use (thread safe).
const Basis& basisOf(ElementType type)
{
    static const auto tables = [] {
        std::array<Basis, kElementTypeCount> all{};
        for (const ElementType t : allElementTypes()) {
            if (hasShapeFunctions(t) && t != ElementType::Pyramid5 && t != ElementType::Pyramid13 &&
                t != ElementType::Pyramid14) {
                all.at(static_cast<std::size_t>(t)) = makeBasis(t);
            }
        }
        return all;
    }();
    return tables.at(static_cast<std::size_t>(type));
}

// Pyramid5: rational functions (design 006 §5.1). Base nodes 0..3 at
// (-1,-1), (1,-1), (1,1), (-1,1) on z = 0, apex at (0, 0, 1).
void evaluatePyramid(const std::array<double, 3>& xi, ShapeValues& out)
{
    constexpr std::array<std::array<double, 2>, 4> kSigns = {
        {{-1.0, -1.0}, {1.0, -1.0}, {1.0, 1.0}, {-1.0, 1.0}}};
    constexpr double kApex = 1e-12;
    const double x = xi[0];
    const double y = xi[1];
    const double z = xi[2];
    const double r = 1.0 - z;
    // xy / r -> 0 at the apex, where |x|, |y| <= r.
    const bool apex = r < kApex;
    const double xyOverR = apex ? 0.0 : x * y / r;
    const double xyOverR2 = apex ? 0.0 : x * y / (r * r);
    const double yOverR = apex ? 0.0 : y / r;
    const double xOverR = apex ? 0.0 : x / r;
    out.count = 5;
    for (std::size_t i = 0; i < 4; ++i) {
        const double sx = kSigns.at(i)[0];
        const double sy = kSigns.at(i)[1];
        out.n.at(i) = 0.25 * (r + sx * x + sy * y + sx * sy * xyOverR);
        out.dn.at(i) = {0.25 * (sx + sx * sy * yOverR), 0.25 * (sy + sx * sy * xOverR),
                        0.25 * (-1.0 + sx * sy * xyOverR2)};
    }
    out.n.at(4) = z;
    out.dn.at(4) = {0.0, 0.0, 1.0};
}

// x / r and y / r of a pyramid point, r = 1 - z: bounded inside, as
// |x|, |y| <= r; taken as 0 at the apex (their value along the axis).
std::array<double, 2> pyramidRatios(double x, double y, double r)
{
    constexpr double kApex = 1e-12;
    if (r < kApex) {
        return {0.0, 0.0};
    }
    return {x / r, y / r};
}

// Pyramid13 (REQ-028-02): the rational serendipity functions of Bedrosian
// (1992) on Gmsh's reference pyramid, in Gmsh's node order: base corners
// 0..3, apex 4, then the edges 0-1, 0-3, 0-4, 1-2, 1-4, 2-3, 2-4, 3-4. With
// r = 1 - z, u = x / r, v = y / r and P_i the Pyramid5 function of corner
// i (signs sx, sy):
//   corner i:          (sx x + sy y - 1) P_i
//   apex:              z (2 z - 1)
//   base edge along x: r (1 - u^2) (r + sy y) / 2
//   base edge along y: r (1 - v^2) (r + sx x) / 2
//   edge i to apex:    4 z P_i
// They restrict to Tri6 on the triangular faces and to Quad8 on the base.
// u and v are bounded; at the apex they take their value along the axis
// (0), so values and derivatives are finite there.
void evaluatePyramid13(const std::array<double, 3>& xi, ShapeValues& out)
{
    constexpr std::array<std::array<double, 2>, 4> kSigns = {
        {{-1.0, -1.0}, {1.0, -1.0}, {1.0, 1.0}, {-1.0, 1.0}}};
    // The node of the edge from corner i to the apex.
    constexpr std::array<std::size_t, 4> kApexEdge = {7, 9, 11, 12};
    const double x = xi[0];
    const double y = xi[1];
    const double z = xi[2];
    const double r = 1.0 - z;
    const auto [u, v] = pyramidRatios(x, y, r);
    out.count = 13;
    for (std::size_t i = 0; i < 4; ++i) {
        const double sx = kSigns.at(i)[0];
        const double sy = kSigns.at(i)[1];
        // Pyramid5 function and its derivatives (x v = x y / r).
        const double p = 0.25 * (r + sx * x + sy * y + sx * sy * x * v);
        const std::array<double, 3> dp = {0.25 * (sx + sx * sy * v), 0.25 * (sy + sx * sy * u),
                                          0.25 * (-1.0 + sx * sy * u * v)};
        const double f = sx * x + sy * y - 1.0;
        out.n.at(i) = f * p;
        out.dn.at(i) = {sx * p + f * dp[0], sy * p + f * dp[1], f * dp[2]};
        const std::size_t e = kApexEdge.at(i);
        out.n.at(e) = 4.0 * z * p;
        out.dn.at(e) = {4.0 * z * dp[0], 4.0 * z * dp[1], 4.0 * p + 4.0 * z * dp[2]};
    }
    out.n.at(4) = z * (2.0 * z - 1.0);
    out.dn.at(4) = {0.0, 0.0, 4.0 * z - 1.0};
    // Base edges along x: nodes 5 (y = -1) and 10 (y = 1).
    for (const auto& [node, sy] : {std::pair<std::size_t, double>{5, -1.0}, {10, 1.0}}) {
        out.n.at(node) = 0.5 * r * (1.0 - u * u) * (r + sy * y);
        out.dn.at(node) = {-u * (r + sy * y), 0.5 * r * (1.0 - u * u) * sy,
                           -u * u * (r + sy * y) - 0.5 * (1.0 - u * u) * (2.0 * r + sy * y)};
    }
    // Base edges along y: nodes 6 (x = -1) and 8 (x = 1).
    for (const auto& [node, sx] : {std::pair<std::size_t, double>{6, -1.0}, {8, 1.0}}) {
        out.n.at(node) = 0.5 * r * (1.0 - v * v) * (r + sx * x);
        out.dn.at(node) = {0.5 * r * (1.0 - v * v) * sx, -v * (r + sx * x),
                           -v * v * (r + sx * x) - 0.5 * (1.0 - v * v) * (2.0 * r + sx * x)};
    }
}

// Pyramid14 (REQ-029-12, design 029 §5.6): Pyramid13 plus the base centre
// node 13 (Gmsh type 14). With the base bubble
//   b = (r - x)(r + x)(r - y)(r + y) / r^2 = r^2 (1 - u^2)(1 - v^2),
// N_13 = b and N_i = N_i^Pyramid13 - c_i b, c_i = N_i^Pyramid13(0, 0, 0):
// -1/4 at the base corners, 1/2 at the base mid-edges, 0 elsewhere. b is
// the Quad9 centre function on the base and vanishes on the triangular
// faces, so the base restricts to Quad9 and the triangles stay Tri6. b and
// its gradient tend to 0 at the apex (u and v bounded, r -> 0).
void evaluatePyramid14(const std::array<double, 3>& xi, ShapeValues& out)
{
    evaluatePyramid13(xi, out);
    const double r = 1.0 - xi[2];
    const auto [u, v] = pyramidRatios(xi[0], xi[1], r);
    const double au = 1.0 - u * u;
    const double av = 1.0 - v * v;
    const double b = r * r * au * av;
    const std::array<double, 3> db = {-2.0 * r * u * av, -2.0 * r * v * au,
                                      -2.0 * r * (au * av + u * u * av + v * v * au)};
    constexpr std::array<std::pair<std::size_t, double>, 8> kCoefficients = {
        {{0, -0.25}, {1, -0.25}, {2, -0.25}, {3, -0.25}, {5, 0.5}, {6, 0.5}, {8, 0.5}, {10, 0.5}}};
    for (const auto& [node, c] : kCoefficients) {
        out.n.at(node) -= c * b;
        for (std::size_t k = 0; k < 3; ++k) {
            out.dn.at(node).at(k) -= c * db.at(k);
        }
    }
    out.count = 14;
    out.n.at(13) = b;
    out.dn.at(13) = db;
}

} // namespace

bool hasShapeFunctions(ElementType type) noexcept
{
    switch (type) {
    case ElementType::Line2:
    case ElementType::Line3:
    case ElementType::Tri3:
    case ElementType::Tri6:
    case ElementType::Quad4:
    case ElementType::Quad8:
    case ElementType::Quad9:
    case ElementType::Tet4:
    case ElementType::Tet10:
    case ElementType::Hex8:
    case ElementType::Hex20:
    case ElementType::Hex27:
    case ElementType::Wedge6:
    case ElementType::Wedge15:
    case ElementType::Wedge18:
    case ElementType::Pyramid5:
    case ElementType::Pyramid13:
    case ElementType::Pyramid14:
        return true;
    default:
        return false;
    }
}

void evaluateShape(ElementType type, const std::array<double, 3>& xi, ShapeValues& out)
{
    assert(hasShapeFunctions(type));
    if (type == ElementType::Pyramid5) {
        evaluatePyramid(xi, out);
        return;
    }
    if (type == ElementType::Pyramid13) {
        evaluatePyramid13(xi, out);
        return;
    }
    if (type == ElementType::Pyramid14) {
        evaluatePyramid14(xi, out);
        return;
    }
    const Basis& basis = basisOf(type);
    const auto count = static_cast<int>(basis.space.size());
    const int dims = basis.dimension;

    // Monomials and their derivatives at xi, in fixed storage.
    std::array<double, kMaxNodes> m{};
    std::array<std::array<double, 3>, kMaxNodes> dm{};
    for (int j = 0; j < count; ++j) {
        const Exponents& e = basis.space[static_cast<std::size_t>(j)];
        std::array<double, 3> p{};
        std::array<double, 3> dp{};
        for (std::size_t k = 0; k < 3; ++k) {
            p.at(k) = power(xi.at(k), e.at(k));
            dp.at(k) = e.at(k) == 0 ? 0.0 : e.at(k) * power(xi.at(k), e.at(k) - 1);
        }
        const auto jj = static_cast<std::size_t>(j);
        m.at(jj) = p[0] * p[1] * p[2];
        dm.at(jj) = {dp[0] * p[1] * p[2], p[0] * dp[1] * p[2], p[0] * p[1] * dp[2]};
    }

    out.count = count;
    for (int i = 0; i < count; ++i) {
        double value = 0.0;
        std::array<double, 3> gradient{};
        for (int j = 0; j < count; ++j) {
            const double c = basis.coefficients(j, i);
            const auto jj = static_cast<std::size_t>(j);
            value += c * m.at(jj);
            for (std::size_t k = 0; k < static_cast<std::size_t>(dims); ++k) {
                gradient.at(k) += c * dm.at(jj).at(k);
            }
        }
        const auto ii = static_cast<std::size_t>(i);
        out.n.at(ii) = value;
        out.dn.at(ii) = gradient;
    }
}

} // namespace fem::core
