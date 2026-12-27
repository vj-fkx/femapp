#include "detail/continuum_mass.hpp"
#include "detail/quadratic_continuum.hpp"

#include <fem/core/plane_element.hpp>

#include <Eigen/Cholesky>
#include <Eigen/Core>
#include <Eigen/LU> // inverse(): without it Eigen recurses forever in Release
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <numbers>

namespace fem::core {

namespace {

// Everything here is fixed size: compute() must not allocate (REQ-006-12).
constexpr int kMaxCorners = 4;
constexpr int kMaxDofs = 2 * kMaxCorners;
constexpr int kIncompatible = 4; // QM6: (1 - xi^2), (1 - eta^2) in u and v
constexpr int kAll = kMaxDofs + kIncompatible;
constexpr int kMaxPoints = 4;

using StrainB = Eigen::Matrix<double, 4, kMaxDofs>;
using IncB = Eigen::Matrix<double, 4, kIncompatible>;
using Matrix8 = Eigen::Matrix<double, kMaxDofs, kMaxDofs>;
using Vector8 = Eigen::Matrix<double, kMaxDofs, 1>;
using MatrixAll = Eigen::Matrix<double, kAll, kAll>;
using VectorAll = Eigen::Matrix<double, kAll, 1>;

const double kInvSqrt3 = std::numbers::inv_sqrt3;

// The reference corners of a Quad4 (the order of its nodes and of the 2 x 2
// Gauss points).
constexpr std::array<double, 4> kQuadXi = {-1.0, 1.0, 1.0, -1.0};
constexpr std::array<double, 4> kQuadEta = {-1.0, -1.0, 1.0, 1.0};

struct Shape
{
    std::array<double, 4> n{};
    std::array<double, 4> dXi{};
    std::array<double, 4> dEta{};
};

Shape shapeAt(int corners, double xi, double eta)
{
    Shape s;
    if (corners == 3) {
        s.n = {1.0 - xi - eta, xi, eta, 0.0};
        s.dXi = {-1.0, 1.0, 0.0, 0.0};
        s.dEta = {-1.0, 0.0, 1.0, 0.0};
        return s;
    }
    for (std::size_t i = 0; i < 4; ++i) {
        const double a = 1.0 + xi * kQuadXi[i];
        const double b = 1.0 + eta * kQuadEta[i];
        s.n[i] = 0.25 * a * b;
        s.dXi[i] = 0.25 * kQuadXi[i] * b;
        s.dEta[i] = 0.25 * a * kQuadEta[i];
    }
    return s;
}

// The 2D Jacobian [dx/dxi dy/dxi; dx/deta dy/deta] (z ignored).
Eigen::Matrix2d jacobian(const ElementNodes& nodes, const Shape& s)
{
    Eigen::Matrix2d j = Eigen::Matrix2d::Zero();
    for (int i = 0; i < nodes.count; ++i) {
        const auto k = static_cast<std::size_t>(i);
        j(0, 0) += s.dXi[k] * nodes.x[k].x();
        j(0, 1) += s.dXi[k] * nodes.x[k].y();
        j(1, 0) += s.dEta[k] * nodes.x[k].x();
        j(1, 1) += s.dEta[k] * nodes.x[k].y();
    }
    return j;
}

// Twice the signed area of the polygon of the corners (> 0: counterclockwise).
double signedArea2(const ElementNodes& nodes)
{
    double sum = 0.0;
    for (int i = 0; i < nodes.count; ++i) {
        const Eigen::Vector3d& a = nodes.x[static_cast<std::size_t>(i)];
        const Eigen::Vector3d& b = nodes.x[static_cast<std::size_t>((i + 1) % nodes.count)];
        sum += a.x() * b.y() - b.x() * a.y();
    }
    return sum;
}

struct GaussPoint
{
    std::array<double, 4> n{};   // N_i
    StrainB b = StrainB::Zero(); // (eps_x, eps_y, gamma_xy, eps_theta) per node dof
    IncB inc = IncB::Zero();     // the same for the incompatible modes (QM6)
    std::array<double, 2> p{};   // (1 - xi^2), (1 - eta^2)
    double volume = 0.0;         // |det J| w (x t, or x 2 pi r)
};

struct Points
{
    int count = 0;
    bool incompatible = false;
    std::array<GaussPoint, kMaxPoints> point{};
};

bool isAxisymmetric(const PlaneData& data)
{
    return data.state == PlaneState::Axisymmetric;
}

// The strain-displacement matrices at the Gauss points, with the QM6 modes
// corrected so that their volume integral is zero (design 024 §5.1).
Expected<Points> evaluatePoints(const ElementNodes& nodes, const PlaneData& data)
{
    Points pts;
    const int corners = nodes.count;
    if ((nodes.type != ElementType::Tri3 || corners != 3) &&
        (nodes.type != ElementType::Quad4 || corners != 4)) {
        return makeError("A 2D elasticity element must be a Tri3, Quad4, Tri6, Quad8 or Quad9.");
    }
    const bool axisymmetric = isAxisymmetric(data);
    pts.incompatible = corners == 4 && data.quad == QuadFormulation::IncompatibleModes;

    // Size for the tolerance of det J.
    double size2 = 0.0;
    for (int i = 1; i < corners; ++i) {
        size2 = std::max(
            size2, (nodes.x[static_cast<std::size_t>(i)] - nodes.x[0]).head<2>().squaredNorm());
    }
    const double tolerance = 1e-12 * size2;

    // The orientation (the sign of det J) from the centre; det J of a Quad4 is
    // linear in xi and eta, so the corners bound it over the element.
    const double xc = corners == 3 ? 1.0 / 3.0 : 0.0;
    const Eigen::Matrix2d j0 = jacobian(nodes, shapeAt(corners, xc, xc));
    const double det0 = j0.determinant();
    if (!(std::abs(det0) > tolerance)) {
        return makeError("The element has zero area.");
    }
    const double sign = det0 > 0.0 ? 1.0 : -1.0;
    if (corners == 4) {
        for (std::size_t i = 0; i < 4; ++i) {
            const double det = jacobian(nodes, shapeAt(4, kQuadXi[i], kQuadEta[i])).determinant();
            if (!(sign * det > tolerance)) {
                return makeError("The element is distorted: its Jacobian is zero or changes "
                                 "sign inside it.");
            }
        }
    }
    const Eigen::Matrix2d inv0 = j0.inverse();

    // The rule.
    std::array<std::array<double, 3>, kMaxPoints> rule{}; // xi, eta, weight
    if (corners == 3) {
        if (axisymmetric) {
            pts.count = 3;
            const double w = 1.0 / 6.0;
            rule[0] = {1.0 / 6.0, 1.0 / 6.0, w};
            rule[1] = {2.0 / 3.0, 1.0 / 6.0, w};
            rule[2] = {1.0 / 6.0, 2.0 / 3.0, w};
        } else {
            pts.count = 1;
            rule[0] = {1.0 / 3.0, 1.0 / 3.0, 0.5};
        }
    } else {
        pts.count = 4;
        for (std::size_t i = 0; i < 4; ++i) {
            rule[i] = {kQuadXi[i] * kInvSqrt3, kQuadEta[i] * kInvSqrt3, 1.0};
        }
    }

    IncB incSum = IncB::Zero();
    double volume = 0.0;
    for (int q = 0; q < pts.count; ++q) {
        const auto& [xi, eta, w] = rule[static_cast<std::size_t>(q)];
        GaussPoint& gp = pts.point[static_cast<std::size_t>(q)];
        const Shape s = shapeAt(corners, xi, eta);
        const Eigen::Matrix2d j = jacobian(nodes, s);
        const double det = j.determinant();
        if (!(sign * det > tolerance)) {
            return makeError(
                "The element is distorted: its Jacobian is zero or changes sign inside it.");
        }
        const Eigen::Matrix2d inv = j.inverse();
        double r = 0.0;
        for (int i = 0; i < corners; ++i) {
            r += s.n[static_cast<std::size_t>(i)] * nodes.x[static_cast<std::size_t>(i)].x();
        }
        double factor = 1.0;
        if (data.state == PlaneState::PlaneStress) {
            factor = data.thickness;
        } else if (axisymmetric) {
            if (!(r > 0.0)) {
                return makeError("An axisymmetric element must lie at x > 0.");
            }
            factor = 2.0 * std::numbers::pi * r;
        }
        gp.n = s.n;
        gp.volume = std::abs(det) * w * factor;
        for (int i = 0; i < corners; ++i) {
            const auto k = static_cast<std::size_t>(i);
            const double dx = inv(0, 0) * s.dXi[k] + inv(0, 1) * s.dEta[k];
            const double dy = inv(1, 0) * s.dXi[k] + inv(1, 1) * s.dEta[k];
            gp.b(0, Eigen::Index{2} * i) = dx;
            gp.b(1, 2 * i + 1) = dy;
            gp.b(2, Eigen::Index{2} * i) = dy;
            gp.b(2, 2 * i + 1) = dx;
            if (axisymmetric) {
                gp.b(3, Eigen::Index{2} * i) = s.n[k] / r;
            }
        }
        if (pts.incompatible) {
            // Derivatives with the Jacobian of the centre, times det J0 / det J.
            const double scale = det0 / det;
            const std::array<double, 2> dXi = {-2.0 * xi, 0.0};
            const std::array<double, 2> dEta = {0.0, -2.0 * eta};
            gp.p = {1.0 - xi * xi, 1.0 - eta * eta};
            for (std::size_t m = 0; m < 2; ++m) {
                const double dx = scale * (inv0(0, 0) * dXi[m] + inv0(0, 1) * dEta[m]);
                const double dy = scale * (inv0(1, 0) * dXi[m] + inv0(1, 1) * dEta[m]);
                const auto u = static_cast<int>(m);
                const int v = u + 2;
                gp.inc(0, u) = dx;
                gp.inc(1, v) = dy;
                gp.inc(2, u) = dy;
                gp.inc(2, v) = dx;
                if (axisymmetric) {
                    gp.inc(3, u) = gp.p[m] / r;
                }
            }
            incSum += gp.inc * gp.volume;
        }
        volume += gp.volume;
    }
    if (pts.incompatible) {
        // The patch test: the integral of the modes' strains is zero.
        const IncB mean = incSum / volume;
        for (int q = 0; q < pts.count; ++q) {
            pts.point[static_cast<std::size_t>(q)].inc -= mean;
        }
    }
    return pts;
}

// The strain the material would take free of stress: the temperature and the
// user's initial strain (design 024 §5.1). In plane strain the out-of-plane
// part of the initial strain is ignored.
Eigen::Vector4d initialStrain(const PlaneData& data)
{
    const PlaneTensor& e = data.initialStrain;
    const double a = data.freeStrain;
    switch (data.state) {
    case PlaneState::PlaneStress:
        return {a + e.xx, a + e.yy, e.xy, 0.0};
    case PlaneState::PlaneStrain: {
        const double t = (1.0 + data.poissonsRatio) * a;
        return {t + e.xx, t + e.yy, e.xy, 0.0};
    }
    case PlaneState::Axisymmetric:
        return {a + e.xx, a + e.yy, e.xy, a + e.zz};
    }
    return Eigen::Vector4d::Zero();
}

// The full matrix and vector, node dofs first and then the QM6 modes.
struct Full
{
    MatrixAll k = MatrixAll::Zero();
    VectorAll f = VectorAll::Zero();
};

void integrate(const Points& pts, const PlaneData& data, Full& full)
{
    const Eigen::Matrix4d d = elasticity(data.state, data.youngsModulus, data.poissonsRatio);
    const Eigen::Vector4d stress0 = d * initialStrain(data);
    for (int q = 0; q < pts.count; ++q) {
        const GaussPoint& gp = pts.point[static_cast<std::size_t>(q)];
        Eigen::Matrix<double, 4, kAll> b;
        b.leftCols<kMaxDofs>() = gp.b;
        b.rightCols<kIncompatible>() = gp.inc;
        full.k.noalias() += (b.transpose() * d * b) * gp.volume;
        full.f.noalias() += b.transpose() * stress0 * gp.volume;
        for (std::size_t i = 0; i < 4; ++i) {
            full.f(static_cast<Eigen::Index>(2 * i)) += gp.n[i] * data.bodyForce.x() * gp.volume;
            full.f(static_cast<Eigen::Index>(2 * i + 1)) +=
                gp.n[i] * data.bodyForce.y() * gp.volume;
        }
        if (pts.incompatible) {
            for (std::size_t m = 0; m < 2; ++m) {
                const auto u = static_cast<Eigen::Index>(kMaxDofs + m);
                full.f(u) += gp.p[m] * data.bodyForce.x() * gp.volume;
                full.f(u + 2) += gp.p[m] * data.bodyForce.y() * gp.volume;
            }
        }
    }
}

// The rotation from global (x, y) to the axes of a side: rows n, t.
Eigen::Matrix2d sideRotation(EdgeAxes axes, const Eigen::Vector2d& normal)
{
    if (axes == EdgeAxes::Global) {
        return Eigen::Matrix2d::Identity();
    }
    Eigen::Matrix2d r;
    r << normal.x(), normal.y(), -normal.y(), normal.x(); // t = z x n
    return r;
}

// REQ-024-11, 14: the tractions and springs of the sides, added to the node
// dofs (design 024 §5.1).
void addSides(const ElementNodes& nodes, const PlaneData& data, Matrix8* matrix, Vector8* vector)
{
    if (!data.hasSides) {
        return;
    }
    const int corners = nodes.count;
    const bool axisymmetric = isAxisymmetric(data);
    const double orientation = signedArea2(nodes) >= 0.0 ? 1.0 : -1.0;
    // Gauss on [0, 1]: 2 points (exact for a linear traction), 3 with 2 pi r.
    std::array<std::array<double, 2>, 3> rule{};
    int count = 2;
    if (axisymmetric) {
        count = 3;
        const double h = 0.5 * std::sqrt(0.6);
        rule = {{{0.5 - h, 5.0 / 18.0}, {0.5, 4.0 / 9.0}, {0.5 + h, 5.0 / 18.0}}};
    } else {
        const double h = 0.5 * kInvSqrt3;
        rule = {{{0.5 - h, 0.5}, {0.5 + h, 0.5}, {0.0, 0.0}}};
    }
    for (int k = 0; k < corners; ++k) {
        const PlaneSide& side = data.sides[static_cast<std::size_t>(k)];
        const bool loaded = vector != nullptr && side.loaded();
        const bool sprung = matrix != nullptr && side.sprung();
        if (!loaded && !sprung) {
            continue;
        }
        const int l = (k + 1) % corners;
        const Eigen::Vector2d a = nodes.x[static_cast<std::size_t>(k)].head<2>();
        const Eigen::Vector2d b = nodes.x[static_cast<std::size_t>(l)].head<2>();
        const Eigen::Vector2d delta = b - a;
        const double length = delta.norm();
        if (!(length > 0.0)) {
            continue;
        }
        // Outward: to the right of the walk for a counterclockwise element.
        const Eigen::Vector2d normal =
            orientation * Eigen::Vector2d(delta.y(), -delta.x()) / length;
        const Eigen::Matrix2d rt = sideRotation(side.tractionAxes, normal).transpose();
        const Eigen::Matrix2d rs = sideRotation(side.springAxes, normal);
        const Eigen::Matrix2d ks = rs.transpose() * side.springStiffness.asDiagonal() * rs;
        for (int q = 0; q < count; ++q) {
            const double s = rule[static_cast<std::size_t>(q)][0];
            const double w = rule[static_cast<std::size_t>(q)][1] * length;
            const std::array<double, 2> n = {1.0 - s, s};
            const std::array<int, 2> at = {2 * k, 2 * l};
            const double r = n[0] * a.x() + n[1] * b.x();
            const double around = axisymmetric ? 2.0 * std::numbers::pi * r : 1.0;
            if (loaded) {
                const double factor =
                    w * around * (data.state == PlaneState::PlaneStress ? data.thickness : 1.0);
                const Eigen::Vector2d traction =
                    rt * (n[0] * side.tractionStart + n[1] * side.tractionEnd);
                for (std::size_t i = 0; i < 2; ++i) {
                    vector->segment<2>(at[i]) += n[i] * factor * traction;
                }
            }
            if (sprung) {
                // Per length of the side: not times the thickness.
                const double factor = w * around;
                for (std::size_t i = 0; i < 2; ++i) {
                    for (std::size_t j = 0; j < 2; ++j) {
                        matrix->block<2, 2>(at[i], at[j]) += n[i] * n[j] * factor * ks;
                    }
                }
            }
        }
    }
}

// The condensed element: K = Kuu - Kua Kaa^-1 Kau, f likewise.
Expected<void> condense(const Full& full, bool incompatible, Matrix8& k, Vector8& f)
{
    k = full.k.topLeftCorner<kMaxDofs, kMaxDofs>();
    f = full.f.head<kMaxDofs>();
    if (!incompatible) {
        return {};
    }
    const Eigen::LLT<Eigen::Matrix4d> llt(full.k.bottomRightCorner<kIncompatible, kIncompatible>());
    if (llt.info() != Eigen::Success) {
        return makeError("The incompatible modes of the element are singular.");
    }
    const Eigen::Matrix<double, kMaxDofs, kIncompatible> kua =
        full.k.topRightCorner<kMaxDofs, kIncompatible>();
    const Eigen::Matrix<double, kIncompatible, kMaxDofs> x = llt.solve(kua.transpose());
    k.noalias() -= kua * x;
    f.noalias() -= x.transpose() * full.f.tail<kIncompatible>();
    return {};
}

} // namespace

PlaneElement::PlaneElement(std::span<const PlaneData> data)
    : m_data(data)
{}

DofMask PlaneElement::dofsAt(ElementType /*type*/, int /*localNode*/) const
{
    return static_cast<DofMask>(mask(DofType::U) | mask(DofType::V));
}

// REQ-024-01 to 04, 11, 14.
Expected<void> PlaneElement::compute(const ElementNodes& nodes, ElementIndex element,
                                     Eigen::Ref<Eigen::MatrixXd> matrix,
                                     Eigen::Ref<Eigen::VectorXd> vector) const
{
    const PlaneData& data = m_data[static_cast<std::size_t>(element)];
    if (detail::isQuadraticPlane(nodes.type)) {
        // REQ-028-01, 03 to 06 (the assembler names the element on failure).
        return detail::quadraticPlaneStiffness(nodes, data, data.integration, matrix, vector);
    }
    const auto pts = evaluatePoints(nodes, data);
    if (!pts) {
        return tl::unexpected(pts.error());
    }
    Full full;
    integrate(*pts, data, full);
    Matrix8 k;
    Vector8 f;
    if (auto ok = condense(full, pts->incompatible, k, f); !ok) {
        return ok;
    }
    addSides(nodes, data, &k, &f);
    const int n = 2 * nodes.count;
    matrix.topLeftCorner(n, n) += k.topLeftCorner(n, n);
    vector.head(n) += f.head(n);
    return {};
}

// REQ-032-01, 07 (the assembler names the element on failure).
Expected<void> PlaneElement::mass(const ElementNodes& nodes, ElementIndex element, MassKind kind,
                                  Eigen::Ref<Eigen::MatrixXd> matrix) const
{
    return detail::planeMass(nodes, m_data[static_cast<std::size_t>(element)], kind, matrix);
}

// REQ-024-05.
Expected<void> appendPlaneResult(const ElementNodes& nodes, const PlaneData& data,
                                 std::span<const Eigen::Vector2d> displacements, PlaneTensors& out)
{
    if (detail::isQuadraticPlane(nodes.type)) {
        // REQ-028-18: every node (corners and mid nodes) and the centroid.
        const auto tensors = detail::quadraticPlaneStresses(nodes, data, displacements);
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
    Vector8 u = Vector8::Zero();
    for (int i = 0; i < corners && i < static_cast<int>(displacements.size()); ++i) {
        u.segment<2>(Eigen::Index{2} * i) = displacements[static_cast<std::size_t>(i)];
    }
    Eigen::Vector4d alpha = Eigen::Vector4d::Zero();
    if (pts->incompatible) {
        Full full;
        integrate(*pts, data, full);
        const Eigen::LLT<Eigen::Matrix4d> llt(
            full.k.bottomRightCorner<kIncompatible, kIncompatible>());
        if (llt.info() != Eigen::Success) {
            return makeError("The incompatible modes of the element are singular.");
        }
        alpha = -llt.solve(full.k.bottomLeftCorner<kIncompatible, kMaxDofs>() * u -
                           full.f.tail<kIncompatible>());
    }

    const Eigen::Matrix4d d = elasticity(data.state, data.youngsModulus, data.poissonsRatio);
    const Eigen::Vector4d strain0 = initialStrain(data);
    const double e = data.youngsModulus;
    const double nu = data.poissonsRatio;
    std::array<PlaneTensor, kMaxPoints> stress{};
    std::array<PlaneTensor, kMaxPoints> strain{};
    for (int q = 0; q < pts->count; ++q) {
        const GaussPoint& gp = pts->point[static_cast<std::size_t>(q)];
        const Eigen::Vector4d eps = gp.b * u + gp.inc * alpha;
        const Eigen::Vector4d sigma = d * (eps - strain0);
        PlaneTensor& s = stress[static_cast<std::size_t>(q)];
        PlaneTensor& t = strain[static_cast<std::size_t>(q)];
        s = {.xx = sigma(0), .yy = sigma(1), .xy = sigma(2), .zz = sigma(3)};
        t = {.xx = eps(0), .yy = eps(1), .xy = eps(2), .zz = eps(3)};
        // strain.zz: plane strain 0 (the constraint); plane stress the free
        // out-of-plane strain -nu/E (sx + sy) + alpha dT (the user's initial
        // strain is in-plane there); axisymmetric eps_theta = u / r.
        if (data.state == PlaneState::PlaneStrain) {
            s.zz = outOfPlaneStress(data.state, e, nu, s.xx, s.yy, data.freeStrain);
            t.zz = 0.0;
        } else if (data.state == PlaneState::PlaneStress) {
            s.zz = 0.0;
            t.zz = -nu / e * (s.xx + s.yy) + data.freeStrain;
        }
    }

    // The linear types: the corners are all the nodes of the element.
    const std::uint32_t first = out.appendElement(static_cast<std::uint32_t>(corners));
    PlaneTensor& centroid = out.centroidStress.back();
    const auto add = [](PlaneTensor& to, const PlaneTensor& from, double w) {
        to.xx += w * from.xx;
        to.yy += w * from.yy;
        to.xy += w * from.xy;
        to.zz += w * from.zz;
    };
    for (int q = 0; q < pts->count; ++q) {
        add(centroid, stress[static_cast<std::size_t>(q)], 1.0 / pts->count);
    }
    for (int c = 0; c < corners; ++c) {
        const auto ci = static_cast<std::size_t>(c);
        PlaneTensor& nodeStress = out.stress[first + ci];
        PlaneTensor& nodeStrain = out.strain[first + ci];
        for (int q = 0; q < pts->count; ++q) {
            const auto qi = static_cast<std::size_t>(q);
            double w = 1.0;
            if (corners == 4) {
                // Bilinear through the 2 x 2 points: xi' = sqrt(3) xi.
                const double s3 = std::numbers::sqrt3;
                w = 0.25 * (1.0 + s3 * kQuadXi[ci] * kQuadXi[qi]) *
                    (1.0 + s3 * kQuadEta[ci] * kQuadEta[qi]);
            } else if (pts->count == 3) {
                // Axisymmetric Tri3: the linear field through the 3 points
                // (point q lies next to corner q).
                w = c == q ? 5.0 / 3.0 : -1.0 / 3.0;
            }
            add(nodeStress, stress[qi], w);
            add(nodeStrain, strain[qi], w);
        }
    }
    return {};
}

// REQ-024-14.
std::vector<Eigen::Vector2d> sideSpringForces(const ElementNodes& nodes, const PlaneData& data,
                                              std::span<const Eigen::Vector2d> displacements)
{
    if (detail::isQuadraticPlane(nodes.type)) {
        return detail::quadraticSideSpringForces(nodes, data, displacements);
    }
    std::vector<Eigen::Vector2d> forces(static_cast<std::size_t>(std::max(nodes.count, 0)),
                                        Eigen::Vector2d::Zero());
    if (!data.hasSides || nodes.count < 3 || nodes.count > 4) {
        return forces;
    }
    Matrix8 k = Matrix8::Zero();
    addSides(nodes, data, &k, nullptr);
    Vector8 u = Vector8::Zero();
    for (int i = 0; i < nodes.count && i < static_cast<int>(displacements.size()); ++i) {
        u.segment<2>(Eigen::Index{2} * i) = displacements[static_cast<std::size_t>(i)];
    }
    const Vector8 f = k * u;
    for (int i = 0; i < nodes.count; ++i) {
        forces[static_cast<std::size_t>(i)] = f.segment<2>(Eigen::Index{2} * i);
    }
    return forces;
}

} // namespace fem::core
