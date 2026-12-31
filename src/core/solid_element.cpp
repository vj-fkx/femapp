#include "detail/continuum_mass.hpp"
#include "detail/quadratic_continuum.hpp"

#include <fem/core/mesh_surface.hpp>
#include <fem/core/solid_element.hpp>

#include <Eigen/Cholesky>
#include <Eigen/Core>
#include <Eigen/Geometry> // cross()
#include <Eigen/LU>       // inverse(): without it Eigen recurses forever in Release
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <numbers>

namespace fem::core {

namespace {

// Everything here is fixed size: compute() must not allocate (REQ-006-12).
constexpr int kMaxCorners = 8;
constexpr int kMaxDofs = 3 * kMaxCorners;
constexpr int kModes = 9; // Wilson-Taylor: (1 - xi^2), (1 - eta^2), (1 - zeta^2) in u, v, w
constexpr int kAll = kMaxDofs + kModes;
constexpr int kMaxPoints = 8;

using StrainB = Eigen::Matrix<double, 6, kMaxDofs>;
using ModeB = Eigen::Matrix<double, 6, kModes>;
using Matrix6 = Eigen::Matrix<double, 6, 6>;
using Vector6 = Eigen::Matrix<double, 6, 1>;
using Matrix24 = Eigen::Matrix<double, kMaxDofs, kMaxDofs>;
using Vector24 = Eigen::Matrix<double, kMaxDofs, 1>;
using MatrixAll = Eigen::Matrix<double, kAll, kAll>;
using VectorAll = Eigen::Matrix<double, kAll, 1>;
using Matrix9 = Eigen::Matrix<double, kModes, kModes>;

const double kInvSqrt3 = std::numbers::inv_sqrt3;
const double kSqrt3 = std::numbers::sqrt3;

// The corners of the reference hexahedron in Gmsh order (also the order of
// its 2 x 2 x 2 points, and of the collapsed hexahedron of a pyramid).
constexpr std::array<std::array<double, 3>, 8> kHexCorners = {{
    {-1.0, -1.0, -1.0},
    {1.0, -1.0, -1.0},
    {1.0, 1.0, -1.0},
    {-1.0, 1.0, -1.0},
    {-1.0, -1.0, 1.0},
    {1.0, -1.0, 1.0},
    {1.0, 1.0, 1.0},
    {-1.0, 1.0, 1.0},
}};

// The 3-point triangle rule (point k next to corner k), weight 1/6 each.
constexpr std::array<std::array<double, 2>, 3> kTrianglePoints = {{
    {1.0 / 6.0, 1.0 / 6.0},
    {2.0 / 3.0, 1.0 / 6.0},
    {1.0 / 6.0, 2.0 / 3.0},
}};

enum class Shape3 : std::uint8_t { Tet4, Wedge6, Pyramid5, Hex8 };

// Shape functions and their derivatives with respect to the integration
// coordinates (for a pyramid, the collapsed hexahedron's).
struct Shape
{
    std::array<double, kMaxCorners> n{};
    std::array<Eigen::Vector3d, kMaxCorners> d{};
};

Shape shapeAt(Shape3 kind, const std::array<double, 3>& xi)
{
    Shape s;
    s.d.fill(Eigen::Vector3d::Zero());
    const double x = xi[0];
    const double y = xi[1];
    const double z = xi[2];
    switch (kind) {
    case Shape3::Tet4:
        s.n = {1.0 - x - y - z, x, y, z};
        s.d[0] = {-1.0, -1.0, -1.0};
        s.d[1] = {1.0, 0.0, 0.0};
        s.d[2] = {0.0, 1.0, 0.0};
        s.d[3] = {0.0, 0.0, 1.0};
        break;
    case Shape3::Wedge6: {
        // Triangle (x, y) in [0, 1] times z in [-1, 1].
        const std::array<double, 3> l = {1.0 - x - y, x, y};
        const std::array<Eigen::Vector2d, 3> dl = {
            Eigen::Vector2d(-1.0, -1.0), Eigen::Vector2d(1.0, 0.0), Eigen::Vector2d(0.0, 1.0)};
        for (std::size_t i = 0; i < 3; ++i) {
            const double below = 0.5 * (1.0 - z);
            const double above = 0.5 * (1.0 + z);
            s.n[i] = l[i] * below;
            s.n[i + 3] = l[i] * above;
            s.d[i] = {dl[i].x() * below, dl[i].y() * below, -0.5 * l[i]};
            s.d[i + 3] = {dl[i].x() * above, dl[i].y() * above, 0.5 * l[i]};
        }
        break;
    }
    case Shape3::Pyramid5:
        // The rational (Bedrosian) pyramid with its apex at zeta = 1, written
        // on the collapsed hexahedron xi = u (1 - zeta), eta = v (1 - zeta),
        // zeta = (1 + t) / 2 (the Duffy map), where it is trilinear: the
        // base nodes (1 + u u_i)(1 + v v_i)(1 - t) / 8, the apex (1 + t) / 2.
        for (std::size_t i = 0; i < 4; ++i) {
            const double a = 1.0 + x * kHexCorners[i][0];
            const double b = 1.0 + y * kHexCorners[i][1];
            const double c = 0.125 * (1.0 - z);
            s.n[i] = a * b * c;
            s.d[i] = {kHexCorners[i][0] * b * c, a * kHexCorners[i][1] * c, -0.125 * a * b};
        }
        s.n[4] = 0.5 * (1.0 + z);
        s.d[4] = {0.0, 0.0, 0.5};
        break;
    case Shape3::Hex8:
        for (std::size_t i = 0; i < 8; ++i) {
            const double a = 1.0 + x * kHexCorners[i][0];
            const double b = 1.0 + y * kHexCorners[i][1];
            const double c = 1.0 + z * kHexCorners[i][2];
            s.n[i] = 0.125 * a * b * c;
            s.d[i] = {0.125 * kHexCorners[i][0] * b * c, 0.125 * a * kHexCorners[i][1] * c,
                      0.125 * a * b * kHexCorners[i][2]};
        }
        break;
    }
    return s;
}

// The Jacobian J(r, c) = d x_c / d xi_r.
Eigen::Matrix3d jacobian(const ElementNodes& nodes, const Shape& s)
{
    Eigen::Matrix3d j = Eigen::Matrix3d::Zero();
    for (int i = 0; i < nodes.count; ++i) {
        const auto k = static_cast<std::size_t>(i);
        j += s.d[k] * nodes.x[k].transpose();
    }
    return j;
}

// The strains of a displacement g_k (gradient `g`) in direction `c` (u, v, w)
// into column `column` of `b` (rows xx yy zz xy yz zx, engineering shears).
template <typename Matrix>
void strainColumn(Matrix& b, Eigen::Index column, int c, const Eigen::Vector3d& g)
{
    switch (c) {
    case 0:
        b(0, column) = g.x();
        b(3, column) = g.y();
        b(5, column) = g.z();
        break;
    case 1:
        b(1, column) = g.y();
        b(3, column) = g.x();
        b(4, column) = g.z();
        break;
    default:
        b(2, column) = g.z();
        b(4, column) = g.y();
        b(5, column) = g.x();
        break;
    }
}

struct GaussPoint
{
    std::array<double, kMaxCorners> n{}; // N_i
    StrainB b = StrainB::Zero();         // strains per node dof
    ModeB inc = ModeB::Zero();           // the same for the incompatible modes
    std::array<double, 3> p{};           // (1 - xi^2), (1 - eta^2), (1 - zeta^2)
    double volume = 0.0;                 // det J w
};

struct Points
{
    Shape3 kind = Shape3::Tet4;
    int count = 0;
    bool incompatible = false;
    std::array<GaussPoint, kMaxPoints> point{};
};

struct RulePoint
{
    std::array<double, 3> xi{};
    double weight = 0.0;
};

// The rules of design 025 §5.1, with point q next to corner q where the
// corner extrapolation needs it.
int ruleOf(Shape3 kind, std::array<RulePoint, kMaxPoints>& rule)
{
    switch (kind) {
    case Shape3::Tet4:
        rule[0] = {.xi = {0.25, 0.25, 0.25}, .weight = 1.0 / 6.0};
        return 1;
    case Shape3::Wedge6:
        for (std::size_t level = 0; level < 2; ++level) {
            for (std::size_t k = 0; k < 3; ++k) {
                rule[3 * level + k] = {.xi = {kTrianglePoints[k][0], kTrianglePoints[k][1],
                                              (level == 0 ? -1.0 : 1.0) * kInvSqrt3},
                                       .weight = 1.0 / 6.0};
            }
        }
        return 6;
    case Shape3::Pyramid5:
    case Shape3::Hex8:
        // 2 x 2 x 2 Gauss (for the pyramid, on its collapsed hexahedron).
        for (std::size_t q = 0; q < 8; ++q) {
            rule[q] = {.xi = {kHexCorners[q][0] * kInvSqrt3, kHexCorners[q][1] * kInvSqrt3,
                              kHexCorners[q][2] * kInvSqrt3},
                       .weight = 1.0};
        }
        return 8;
    }
    return 0;
}

Expected<Shape3> kindOf(const ElementNodes& nodes)
{
    switch (nodes.type) {
    case ElementType::Tet4:
        if (nodes.count == 4) {
            return Shape3::Tet4;
        }
        break;
    case ElementType::Wedge6:
        if (nodes.count == 6) {
            return Shape3::Wedge6;
        }
        break;
    case ElementType::Pyramid5:
        if (nodes.count == 5) {
            return Shape3::Pyramid5;
        }
        break;
    case ElementType::Hex8:
        if (nodes.count == 8) {
            return Shape3::Hex8;
        }
        break;
    default:
        break;
    }
    return makeError("A 3D elasticity element must be a Tet4, Wedge6, Pyramid5, Hex8, Tet10, "
                     "Hex20, Hex27, Wedge15, Wedge18, Pyramid13 or Pyramid14.");
}

constexpr const char* kDistorted =
    "The element is distorted or inverted: its Jacobian determinant is zero or negative at an "
    "integration point.";

// REQ-025-01 to 03, 05: the strain-displacement matrices at the points, with
// the Wilson-Taylor modes of a Hex8 corrected so that their volume integral
// is zero (design 025 §5.1).
Expected<Points> evaluatePoints(const ElementNodes& nodes, const SolidData& data)
{
    const auto kind = kindOf(nodes);
    if (!kind) {
        return tl::unexpected(kind.error());
    }
    Points pts;
    pts.kind = *kind;
    pts.incompatible = *kind == Shape3::Hex8 && data.hex == HexFormulation::IncompatibleModes;
    const int corners = nodes.count;

    // Size for the tolerance of det J.
    double size2 = 0.0;
    for (int i = 1; i < corners; ++i) {
        size2 = std::max(size2, (nodes.x[static_cast<std::size_t>(i)] - nodes.x[0]).squaredNorm());
    }
    const double tolerance = 1e-12 * size2 * std::sqrt(size2);

    Eigen::Matrix3d inv0 = Eigen::Matrix3d::Identity();
    double det0 = 1.0;
    if (pts.incompatible) {
        const Eigen::Matrix3d j0 = jacobian(nodes, shapeAt(Shape3::Hex8, {0.0, 0.0, 0.0}));
        det0 = j0.determinant();
        if (!(det0 > tolerance)) {
            return makeError(kDistorted);
        }
        inv0 = j0.inverse();
    }

    std::array<RulePoint, kMaxPoints> rule{};
    pts.count = ruleOf(*kind, rule);
    ModeB incSum = ModeB::Zero();
    double volume = 0.0;
    for (int q = 0; q < pts.count; ++q) {
        const RulePoint& rp = rule[static_cast<std::size_t>(q)];
        GaussPoint& gp = pts.point[static_cast<std::size_t>(q)];
        const Shape s = shapeAt(*kind, rp.xi);
        const Eigen::Matrix3d j = jacobian(nodes, s);
        const double det = j.determinant();
        if (!(det > tolerance)) {
            return makeError(kDistorted);
        }
        const Eigen::Matrix3d inv = j.inverse();
        gp.n = s.n;
        gp.volume = det * rp.weight;
        for (int i = 0; i < corners; ++i) {
            const Eigen::Vector3d g = inv * s.d[static_cast<std::size_t>(i)];
            for (int c = 0; c < 3; ++c) {
                strainColumn(gp.b, Eigen::Index{3} * i + c, c, g);
            }
        }
        if (pts.incompatible) {
            // Derivatives with the Jacobian of the centre, times det J0 / det J.
            const double scale = det0 / det;
            for (std::size_t m = 0; m < 3; ++m) {
                const double xm = rp.xi[m];
                gp.p[m] = 1.0 - xm * xm;
                const Eigen::Vector3d g =
                    scale * (-2.0 * xm) * inv0.col(static_cast<Eigen::Index>(m));
                for (int c = 0; c < 3; ++c) {
                    strainColumn(gp.inc, static_cast<Eigen::Index>(3 * m) + c, c, g);
                }
            }
            incSum += gp.inc * gp.volume;
        }
        volume += gp.volume;
    }
    if (pts.incompatible) {
        // The patch test: the integral of the modes' strains is zero.
        const ModeB mean = incSum / volume;
        for (int q = 0; q < pts.count; ++q) {
            pts.point[static_cast<std::size_t>(q)].inc -= mean;
        }
    }
    return pts;
}

// REQ-025-04: the strain the material would take free of stress.
Vector6 initialStrain(const SolidData& data)
{
    const SolidTensor& e = data.initialStrain;
    const double a = data.freeStrain;
    Vector6 strain;
    strain << a + e.xx, a + e.yy, a + e.zz, e.xy, e.yz, e.zx;
    return strain;
}

// The full matrix and vector, node dofs first and then the modes.
struct Full
{
    MatrixAll k = MatrixAll::Zero();
    VectorAll f = VectorAll::Zero();
};

void integrate(const Points& pts, const SolidData& data, Full& full)
{
    const Matrix6 d = elasticity3d(data.youngsModulus, data.poissonsRatio);
    const Vector6 stress0 = d * initialStrain(data);
    for (int q = 0; q < pts.count; ++q) {
        const GaussPoint& gp = pts.point[static_cast<std::size_t>(q)];
        Eigen::Matrix<double, 6, kAll> b;
        b.leftCols<kMaxDofs>() = gp.b;
        b.rightCols<kModes>() = gp.inc;
        full.k.noalias() += (b.transpose() * d * b) * gp.volume;
        full.f.noalias() += b.transpose() * stress0 * gp.volume;
        for (std::size_t i = 0; i < kMaxCorners; ++i) {
            full.f.segment<3>(static_cast<Eigen::Index>(3 * i)) +=
                gp.n[i] * gp.volume * data.bodyForce;
        }
        if (pts.incompatible) {
            for (std::size_t m = 0; m < 3; ++m) {
                full.f.segment<3>(static_cast<Eigen::Index>(kMaxDofs + 3 * m)) +=
                    gp.p[m] * gp.volume * data.bodyForce;
            }
        }
    }
}

// REQ-025-11, 13: the pressures, tractions and springs of the faces, added to
// the node dofs (design 025 §5.1). Faces as in elementFaces(), outward.
void addFaces(const ElementNodes& nodes, const SolidData& data, Matrix24* matrix, Vector24* vector)
{
    if (!data.hasFaces) {
        return;
    }
    const auto faces = elementFaces(elementTypeInfo(nodes.type).family);
    for (std::size_t f = 0; f < faces.size() && f < data.faces.size(); ++f) {
        const SolidFace& face = data.faces[f];
        const bool loaded = vector != nullptr && face.loaded();
        const bool sprung = matrix != nullptr && face.sprung();
        if (!loaded && !sprung) {
            continue;
        }
        const LocalFace& local = faces[f];
        const bool quad = local.vertexCount == 4;
        const int count = quad ? 4 : 3;
        for (int q = 0; q < count; ++q) {
            const auto qi = static_cast<std::size_t>(q);
            // Face shape functions and their derivatives at the point.
            std::array<double, 4> n{};
            std::array<double, 4> ds{};
            std::array<double, 4> dt{};
            double weight = 0.0;
            if (quad) {
                const double s = kHexCorners[qi][0] * kInvSqrt3;
                const double t = kHexCorners[qi][1] * kInvSqrt3;
                for (std::size_t i = 0; i < 4; ++i) {
                    const double si = kHexCorners[i][0];
                    const double ti = kHexCorners[i][1];
                    n[i] = 0.25 * (1.0 + si * s) * (1.0 + ti * t);
                    ds[i] = 0.25 * si * (1.0 + ti * t);
                    dt[i] = 0.25 * (1.0 + si * s) * ti;
                }
                weight = 1.0;
            } else {
                const double s = kTrianglePoints[qi][0];
                const double t = kTrianglePoints[qi][1];
                n = {1.0 - s - t, s, t, 0.0};
                ds = {-1.0, 1.0, 0.0, 0.0};
                dt = {-1.0, 0.0, 1.0, 0.0};
                weight = 1.0 / 6.0;
            }
            Eigen::Vector3d a = Eigen::Vector3d::Zero();
            Eigen::Vector3d b = Eigen::Vector3d::Zero();
            for (int i = 0; i < count; ++i) {
                const auto k = static_cast<std::size_t>(i);
                const Eigen::Vector3d& x = nodes.x[local.vertices[k]];
                a += ds[k] * x;
                b += dt[k] * x;
            }
            // The vertices go counterclockwise seen from outside: a x b is
            // the outward normal times the area element.
            const Eigen::Vector3d areaNormal = a.cross(b);
            const double area = areaNormal.norm();
            if (!(area > 0.0)) {
                continue;
            }
            const Eigen::Vector3d normal = areaNormal / area;
            if (loaded) {
                // Pressure is positive inward: -p n.
                const Eigen::Vector3d force =
                    weight * (face.traction * area - face.pressure * areaNormal);
                for (int i = 0; i < count; ++i) {
                    const auto k = static_cast<std::size_t>(i);
                    vector->segment<3>(Eigen::Index{3} * local.vertices[k]) += n[k] * force;
                }
            }
            if (sprung) {
                // R^T diag(kn, kt, kt) R = kt I + (kn - kt) n n^T for any
                // tangents t1, t2.
                Eigen::Matrix3d ks;
                if (face.springAxes == FaceAxes::NormalTangent) {
                    const double kn = face.spring.x();
                    const double kt = face.spring.y();
                    ks = kt * Eigen::Matrix3d::Identity() + (kn - kt) * normal * normal.transpose();
                } else {
                    ks = face.spring.asDiagonal();
                }
                for (int i = 0; i < count; ++i) {
                    for (int jj = 0; jj < count; ++jj) {
                        const auto ki = static_cast<std::size_t>(i);
                        const auto kj = static_cast<std::size_t>(jj);
                        matrix->block<3, 3>(Eigen::Index{3} * local.vertices[ki],
                                            Eigen::Index{3} * local.vertices[kj]) +=
                            n[ki] * n[kj] * weight * area * ks;
                    }
                }
            }
        }
    }
}

// The condensed element: K = Kuu - Kua Kaa^-1 Kau, f likewise.
Expected<void> condense(const Full& full, bool incompatible, Matrix24& k, Vector24& f)
{
    k = full.k.topLeftCorner<kMaxDofs, kMaxDofs>();
    f = full.f.head<kMaxDofs>();
    if (!incompatible) {
        return {};
    }
    const Eigen::LLT<Matrix9> llt(full.k.bottomRightCorner<kModes, kModes>());
    if (llt.info() != Eigen::Success) {
        return makeError("The incompatible modes of the element are singular.");
    }
    const Eigen::Matrix<double, kMaxDofs, kModes> kua = full.k.topRightCorner<kMaxDofs, kModes>();
    const Eigen::Matrix<double, kModes, kMaxDofs> x = llt.solve(kua.transpose());
    k.noalias() -= kua * x;
    // lazyProduct: clang-analyzer misreads Eigen's matrix-vector kernel.
    f.noalias() -= x.transpose().lazyProduct(full.f.tail<kModes>());
    return {};
}

// The weight of point q at corner c for the corner values (design 025 §5.1).
double cornerWeight(Shape3 kind, int c, int q)
{
    const auto ci = static_cast<std::size_t>(c);
    const auto qi = static_cast<std::size_t>(q);
    switch (kind) {
    case Shape3::Tet4:
        return 1.0; // the constant
    case Shape3::Wedge6: {
        // Linear in the triangle through its 3 points (point k next to
        // corner k), linear in the thickness through +-1/sqrt(3).
        const double inTriangle = c % 3 == q % 3 ? 5.0 / 3.0 : -1.0 / 3.0;
        const double zc = c < 3 ? -1.0 : 1.0;
        const double zq = q < 3 ? -1.0 : 1.0;
        return inTriangle * 0.5 * (1.0 + kSqrt3 * zc * zq);
    }
    case Shape3::Pyramid5:
        // The mean of the points at every corner (the rational field does
        // not extrapolate to the apex).
        return 1.0 / 8.0;
    case Shape3::Hex8: {
        // Trilinear through the 2 x 2 x 2 points: xi' = sqrt(3) xi.
        double w = 0.125;
        for (std::size_t k = 0; k < 3; ++k) {
            w *= 1.0 + kSqrt3 * kHexCorners[ci][k] * kHexCorners[qi][k];
        }
        return w;
    }
    }
    return 0.0;
}

SolidTensor toTensor(const Vector6& v)
{
    return {.xx = v(0), .yy = v(1), .zz = v(2), .xy = v(3), .yz = v(4), .zx = v(5)};
}

} // namespace

SolidElement::SolidElement(std::span<const SolidData> data)
    : m_data(data)
{}

DofMask SolidElement::dofsAt(ElementType /*type*/, int /*localNode*/) const
{
    return static_cast<DofMask>(mask(DofType::U) | mask(DofType::V) | mask(DofType::W));
}

// REQ-025-01 to 05, 11, 13.
Expected<void> SolidElement::compute(const ElementNodes& nodes, ElementIndex element,
                                     Eigen::Ref<Eigen::MatrixXd> matrix,
                                     Eigen::Ref<Eigen::VectorXd> vector) const
{
    const SolidData& data = m_data[static_cast<std::size_t>(element)];
    if (detail::isQuadraticSolid(nodes.type)) {
        // REQ-028-02 to 06 (the assembler names the element on failure).
        return detail::quadraticSolidStiffness(nodes, data, data.integration, matrix, vector);
    }
    const auto pts = evaluatePoints(nodes, data);
    if (!pts) {
        return tl::unexpected(pts.error());
    }
    Full full;
    integrate(*pts, data, full);
    Matrix24 k;
    Vector24 f;
    if (auto ok = condense(full, pts->incompatible, k, f); !ok) {
        return ok;
    }
    addFaces(nodes, data, &k, &f);
    const int n = 3 * nodes.count;
    matrix.topLeftCorner(n, n) += k.topLeftCorner(n, n);
    vector.head(n) += f.head(n);
    return {};
}

// REQ-032-02, 07 (the assembler names the element on failure).
Expected<void> SolidElement::mass(const ElementNodes& nodes, ElementIndex element, MassKind kind,
                                  Eigen::Ref<Eigen::MatrixXd> matrix) const
{
    return detail::solidMass(nodes, m_data[static_cast<std::size_t>(element)], kind, matrix);
}

// REQ-025-21.
Expected<void> appendSolidResult(const ElementNodes& nodes, const SolidData& data,
                                 std::span<const Eigen::Vector3d> displacements, SolidTensors& out)
{
    if (detail::isQuadraticSolid(nodes.type)) {
        // REQ-028-18: every node (corners and mid nodes) and the centroid.
        const auto tensors = detail::quadraticSolidStresses(nodes, data, displacements);
        if (!tensors) {
            return tl::unexpected(tensors.error());
        }
        const std::uint32_t first = out.appendElement(static_cast<std::uint32_t>(tensors->count));
        for (int k = 0; k < tensors->count; ++k) {
            const auto i = static_cast<std::size_t>(k);
            out.stress[first + i] = tensors->stress[i];
            out.strain[first + i] = tensors->strain[i];
        }
        out.centroidStress.back() = tensors->centroidStress;
        return {};
    }
    const auto pts = evaluatePoints(nodes, data);
    if (!pts) {
        return tl::unexpected(pts.error());
    }
    const int corners = nodes.count;
    Vector24 u = Vector24::Zero();
    for (int i = 0; i < corners && i < static_cast<int>(displacements.size()); ++i) {
        u.segment<3>(Eigen::Index{3} * i) = displacements[static_cast<std::size_t>(i)];
    }
    Eigen::Matrix<double, kModes, 1> alpha = Eigen::Matrix<double, kModes, 1>::Zero();
    if (pts->incompatible) {
        Full full;
        integrate(*pts, data, full);
        const Eigen::LLT<Matrix9> llt(full.k.bottomRightCorner<kModes, kModes>());
        if (llt.info() != Eigen::Success) {
            return makeError("The incompatible modes of the element are singular.");
        }
        alpha = -llt.solve(full.k.bottomLeftCorner<kModes, kMaxDofs>() * u - full.f.tail<kModes>());
    }

    const Matrix6 d = elasticity3d(data.youngsModulus, data.poissonsRatio);
    const Vector6 strain0 = initialStrain(data);
    std::array<Vector6, kMaxPoints> stress{};
    std::array<Vector6, kMaxPoints> strain{};
    Vector6 centroid = Vector6::Zero();
    for (int q = 0; q < pts->count; ++q) {
        const auto qi = static_cast<std::size_t>(q);
        const GaussPoint& gp = pts->point[qi];
        strain[qi] = gp.b * u + gp.inc * alpha;
        stress[qi] = d * (strain[qi] - strain0);
        centroid += stress[qi] / pts->count;
    }

    // The linear types: the corners are all the nodes of the element.
    const std::uint32_t first = out.appendElement(static_cast<std::uint32_t>(corners));
    out.centroidStress.back() = toTensor(centroid);
    for (int c = 0; c < corners; ++c) {
        Vector6 s = Vector6::Zero();
        Vector6 e = Vector6::Zero();
        for (int q = 0; q < pts->count; ++q) {
            const auto qi = static_cast<std::size_t>(q);
            const double w = cornerWeight(pts->kind, c, q);
            s += w * stress[qi];
            e += w * strain[qi];
        }
        out.stress[first + static_cast<std::size_t>(c)] = toTensor(s);
        out.strain[first + static_cast<std::size_t>(c)] = toTensor(e);
    }
    return {};
}

// REQ-025-13.
std::vector<Eigen::Vector3d> faceSpringForces(const ElementNodes& nodes, const SolidData& data,
                                              std::span<const Eigen::Vector3d> displacements)
{
    if (detail::isQuadraticSolid(nodes.type)) {
        return detail::quadraticFaceSpringForces(nodes, data, displacements);
    }
    std::vector<Eigen::Vector3d> forces(static_cast<std::size_t>(std::max(nodes.count, 0)),
                                        Eigen::Vector3d::Zero());
    if (!data.hasFaces || !kindOf(nodes)) {
        return forces;
    }
    Matrix24 k = Matrix24::Zero();
    addFaces(nodes, data, &k, nullptr);
    Vector24 u = Vector24::Zero();
    for (int i = 0; i < nodes.count && i < static_cast<int>(displacements.size()); ++i) {
        u.segment<3>(Eigen::Index{3} * i) = displacements[static_cast<std::size_t>(i)];
    }
    const Vector24 f = k * u;
    for (int i = 0; i < nodes.count; ++i) {
        forces[static_cast<std::size_t>(i)] = f.segment<3>(Eigen::Index{3} * i);
    }
    return forces;
}

} // namespace fem::core
