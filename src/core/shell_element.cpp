#include "detail/shell_points.hpp"

#include <fem/core/shell_element.hpp>

#include <Eigen/Cholesky>
#include <Eigen/Core>
#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <numbers>

namespace fem::core {

namespace {

using detail::kShellAll;
using detail::kShellDofs;
using detail::kShellInner;
using detail::kShellRows;
using detail::ShellB;
using detail::ShellPoint;
using detail::ShellPoints;
using detail::ShellRigidity;
using detail::ShellStrain;
using Eigen::Matrix3d;
using Eigen::Vector3d;
using MatrixAll = Eigen::Matrix<double, kShellAll, kShellAll>;
using VectorAll = Eigen::Matrix<double, kShellAll, 1>;
using InnerDofs = Eigen::Matrix<double, kShellInner, kShellDofs>;
using InnerVector = Eigen::Matrix<double, kShellInner, 1>;

// The least pivot of the inner dofs against their diagonal.
constexpr double kInnerPivot = 1e-12;

// The strains of an element free of forces.
ShellStrain thermalStrain(const ShellData& data)
{
    ShellStrain e = ShellStrain::Zero();
    e.head<2>().setConstant(data.freeStrain);
    e.segment<2>(3).setConstant(data.freeCurvature);
    return e;
}

// The stiffness and the thermal loads, the inner dofs last.
struct Full
{
    MatrixAll k = MatrixAll::Zero();
    VectorAll f = VectorAll::Zero();
};

Full integrate(const ShellPoints& points, const ShellData& data)
{
    Full full;
    const ShellRigidity rigidity = detail::shellRigidity(data, points.nodes);
    const ShellStrain free = rigidity.forces(thermalStrain(data));
    for (int q = 0; q < points.count; ++q) {
        const ShellPoint& point = points.point[static_cast<std::size_t>(q)];
        ShellB s;
        s.topRows<3>().noalias() = rigidity.membrane * point.b.topRows<3>();
        s.middleRows<3>(3).noalias() = rigidity.bending * point.b.middleRows<3>(3);
        s.middleRows<2>(6) = rigidity.shear * point.b.middleRows<2>(6);
        s.row(detail::kDrillRow) = rigidity.drill * point.b.row(detail::kDrillRow);
        full.k.noalias() += point.area * (point.b.transpose() * s).eval();
        full.f.noalias() += point.area * (point.b.transpose() * free).eval();
    }
    return full;
}

// The inner dofs for the motions of the nodes: a = load - perMotion u.
struct Inner
{
    InnerDofs perMotion = InnerDofs::Zero();
    InnerVector load = InnerVector::Zero();
};

Expected<Inner> innerDofs(const Full& full, int inner)
{
    Eigen::Matrix4d k = Eigen::Matrix4d::Identity(); // where there are only two
    k.topLeftCorner(inner, inner) = full.k.block(kShellDofs, kShellDofs, inner, inner);
    const Eigen::LLT<Eigen::Matrix4d> llt(k);
    bool regular = llt.info() == Eigen::Success;
    for (int i = 0; regular && i < inner; ++i) {
        const double pivot = llt.matrixLLT()(i, i);
        regular = pivot * pivot > kInnerPivot * k(i, i);
    }
    if (!regular) {
        return makeError("The inner modes of the shell element are singular: check its shape, its "
                         "material and its thickness.");
    }
    Inner out;
    out.perMotion = llt.solve(full.k.bottomLeftCorner<kShellInner, kShellDofs>());
    out.load = llt.solve(full.f.tail<kShellInner>());
    return out;
}

// REQ-035-04: the loads of the face and of the weight, on the translations.
void addAreaLoads(const ShellPoints& points, const ShellData& data, Eigen::Ref<Eigen::VectorXd>& f)
{
    const Vector3d fixed = data.thickness * data.bodyForce + data.traction;
    if (fixed.isZero(0.0) && data.pressure == 0.0) {
        return;
    }
    for (int q = 0; q < points.count; ++q) {
        const ShellPoint& point = points.point[static_cast<std::size_t>(q)];
        const Vector3d load = point.area * (fixed - data.pressure * point.axes.col(2));
        for (int i = 0; i < points.nodes; ++i) {
            f.segment<3>(Eigen::Index{6} * i) += point.n[static_cast<std::size_t>(i)] * load;
        }
    }
}

// REQ-035-04: the loads per length of the sides. The normal of a warped
// quadrilateral turns along them: two points. A force outwards in the surface
// also works on the bulge of the side (kSideBulge): a couple of opposite
// moments about the normal, without which a uniform tension would not give a
// uniform stress. Along a loaded line they cancel but at its ends.
void addEdgeLoads(const ElementNodes& nodes, const ShellData& data, Eigen::Ref<Eigen::VectorXd>& f)
{
    if (!data.hasEdges) {
        return;
    }
    for (int k = 0; k < nodes.count; ++k) {
        const ShellEdge& edge = data.edges[static_cast<std::size_t>(k)];
        if (!edge.loaded()) {
            continue;
        }
        const int next = (k + 1) % nodes.count;
        const Vector3d side =
            nodes.x[static_cast<std::size_t>(next)] - nodes.x[static_cast<std::size_t>(k)];
        const double length = side.norm();
        const Vector3d along = side / length;
        for (const double sign : {-1.0, 1.0}) {
            const double s = 0.5 * (1.0 + sign * std::numbers::inv_sqrt3);
            const auto axes = detail::shellSidePoint(nodes, k, s, data.flip);
            const Vector3d force = edge.global + edge.local.x() * axes.outward +
                                   edge.local.y() * along + edge.local.z() * axes.normal;
            f.segment<3>(Eigen::Index{6} * k) += 0.5 * length * (1.0 - s) * force;
            f.segment<3>(Eigen::Index{6} * next) += 0.5 * length * s * force;
            // Counterclockwise about the normal of the nodes' order.
            const Vector3d couple =
                (0.5 * detail::kSideBulge / 12.0 * length * length * force.dot(axes.outward)) *
                axes.outward.cross(along);
            f.segment<3>((Eigen::Index{6} * k) + 3) -= couple;
            f.segment<3>((Eigen::Index{6} * next) + 3) += couple;
        }
        for (const int node : {k, next}) {
            f.segment<3>((Eigen::Index{6} * node) + 3) += 0.5 * length * edge.moment * along;
        }
    }
}

// REQ-035-05: the springs of the face at a point, times its area.
Matrix3d springAt(const ShellPoint& point, const ShellData& data)
{
    if (data.springAxes == FaceAxes::Global) {
        return point.area * Matrix3d(data.spring.asDiagonal());
    }
    const Vector3d normal = point.axes.col(2);
    return point.area * (data.spring.y() * Matrix3d::Identity() +
                         (data.spring.x() - data.spring.y()) * normal * normal.transpose());
}

// Of the generalized strains or forces from the axes `from` to those of
// `frame`, about the same normal.
ShellTensor turned(const ShellStrain& v, bool strain, const Matrix3d& from, const ShellFrame& frame)
{
    const double c = from.col(0).dot(frame.x);
    const double s = from.col(1).dot(frame.x);
    // The shear strain is twice the tensor's component.
    const double shear = strain ? 0.5 : 1.0;
    const auto turn = [&](double xx, double yy, double xy) -> Vector3d {
        const double t = shear * xy;
        return {c * c * xx + s * s * yy + 2.0 * c * s * t,
                s * s * xx + c * c * yy - 2.0 * c * s * t,
                (c * s * (yy - xx) + (c * c - s * s) * t) / shear};
    };
    const Vector3d n = turn(v(0), v(1), v(2));
    const Vector3d m = turn(v(3), v(4), v(5));
    return {.nxx = n.x(),
            .nyy = n.y(),
            .nxy = n.z(),
            .mxx = m.x(),
            .myy = m.y(),
            .mxy = m.z(),
            .vxz = c * v(6) + s * v(7),
            .vyz = c * v(7) - s * v(6)};
}

} // namespace

ShellElement::ShellElement(std::span<const ShellData> data)
    : m_data(data)
{}

DofMask ShellElement::dofsAt(ElementType /*type*/, int /*localNode*/) const
{
    return static_cast<DofMask>(mask(DofType::U) | mask(DofType::V) | mask(DofType::W) |
                                mask(DofType::RX) | mask(DofType::RY) | mask(DofType::RZ));
}

// REQ-035-01, 02, 04, 05 (the assembler names the element on failure).
Expected<void> ShellElement::compute(const ElementNodes& nodes, ElementIndex element,
                                     Eigen::Ref<Eigen::MatrixXd> matrix,
                                     Eigen::Ref<Eigen::VectorXd> vector) const
{
    const ShellData& data = m_data[static_cast<std::size_t>(element)];
    const auto points = detail::shellPoints(nodes, data);
    if (!points) {
        return tl::unexpected(points.error());
    }
    const Full full = integrate(*points, data);
    const auto inner = innerDofs(full, points->inner);
    if (!inner) {
        return tl::unexpected(inner.error());
    }
    const auto coupling = full.k.topRightCorner<kShellDofs, kShellInner>();
    Eigen::Matrix<double, kShellDofs, kShellDofs> k =
        full.k.topLeftCorner<kShellDofs, kShellDofs>();
    k.noalias() -= coupling * inner->perMotion;
    Eigen::Matrix<double, kShellDofs, 1> f = full.f.head<kShellDofs>();
    f.noalias() -= coupling * inner->load;

    const int size = 6 * nodes.count;
    // Symmetric to the last bit.
    matrix.topLeftCorner(size, size) += 0.5 * (k + k.transpose()).topLeftCorner(size, size);
    vector.head(size) += f.head(size);
    if (!data.spring.isZero(0.0)) {
        for (int q = 0; q < points->count; ++q) {
            const ShellPoint& point = points->point[static_cast<std::size_t>(q)];
            const Matrix3d spring = springAt(point, data);
            for (int i = 0; i < nodes.count; ++i) {
                for (int j = 0; j < nodes.count; ++j) {
                    matrix.block<3, 3>(Eigen::Index{6} * i, Eigen::Index{6} * j) +=
                        (point.n[static_cast<std::size_t>(i)] *
                         point.n[static_cast<std::size_t>(j)]) *
                        spring;
                }
            }
        }
    }
    addAreaLoads(*points, data, vector);
    addEdgeLoads(nodes, data, vector);
    return {};
}

// REQ-035-08 (the assembler names the element on failure). A plate has no
// inertia against the rotation about its normal; without any the mass matrix
// would be singular in directions that are not those of the dofs, which the
// transient analysis does not look for (only a dof with a zero diagonal). So
// that rotation, apart from the one of the surface around it, gets the part
// kShellDrill of rho t^3 / 12: the same factor as its stiffness puts its
// frequency at sqrt(12 G / rho) / t, above the first one of the shear across
// the thickness, away from the modes of any plate or shell.
Expected<void> ShellElement::mass(const ElementNodes& nodes, ElementIndex element, MassKind kind,
                                  Eigen::Ref<Eigen::MatrixXd> matrix) const
{
    const ShellData& data = m_data[static_cast<std::size_t>(element)];
    const auto points = detail::shellPoints(nodes, data);
    if (!points) {
        return tl::unexpected(points.error());
    }
    const double line = data.density * data.thickness; // per area
    const double rotary = line * data.thickness * data.thickness / 12.0;
    const auto normalOf = [&](int i) -> const Vector3d& {
        return points->normals[static_cast<std::size_t>(i)];
    };
    for (int q = 0; q < points->count; ++q) {
        const ShellPoint& point = points->point[static_cast<std::size_t>(q)];
        const auto shape = [&](int i) { return point.n[static_cast<std::size_t>(i)]; };
        for (int i = 0; i < nodes.count; ++i) {
            const Eigen::Index a = Eigen::Index{6} * i;
            if (kind == MassKind::Lumped) {
                // The share of the node, by the sum of its row: the mass and
                // its first moments are exact.
                const double part = point.area * shape(i);
                matrix.block<3, 3>(a, a) += line * part * Matrix3d::Identity();
                matrix.block<3, 3>(a + 3, a + 3) +=
                    rotary * part *
                    (Matrix3d::Identity() -
                     (1.0 - detail::kShellDrill) * normalOf(i) * normalOf(i).transpose());
                continue;
            }
            for (int j = 0; j < nodes.count; ++j) {
                const Eigen::Index b = Eigen::Index{6} * j;
                const double part = point.area * shape(i) * shape(j);
                matrix.block<3, 3>(a, b) += line * part * Matrix3d::Identity();
                // (theta_i x n_i) . (theta_j x n_j).
                matrix.block<3, 3>(a + 3, b + 3) +=
                    rotary * part *
                    (normalOf(i).dot(normalOf(j)) * Matrix3d::Identity() -
                     normalOf(j) * normalOf(i).transpose());
            }
        }
        if (kind == MassKind::Consistent) {
            // Against the rotation of the surface: none in a rigid motion.
            const int size = 6 * nodes.count;
            const auto drill = point.b.block(detail::kDrillRow, 0, 1, size);
            matrix.topLeftCorner(size, size) +=
                (detail::kShellDrill * rotary * point.area) * (drill.transpose() * drill).eval();
        }
    }
    return {};
}

// REQ-035-09.
Expected<ShellFrame> appendShellResult(const ElementNodes& nodes, const ShellData& data,
                                       std::span<const ShellMotion> motions, ShellTensors& out)
{
    const auto points = detail::shellPoints(nodes, data);
    if (!points) {
        return tl::unexpected(points.error());
    }
    const auto inner = innerDofs(integrate(*points, data), points->inner);
    if (!inner) {
        return tl::unexpected(inner.error());
    }
    VectorAll u = VectorAll::Zero();
    for (int i = 0; i < nodes.count && i < static_cast<int>(motions.size()); ++i) {
        u.segment<6>(Eigen::Index{6} * i) = motions[static_cast<std::size_t>(i)];
    }
    u.tail<kShellInner>() = inner->load - inner->perMotion * u.head<kShellDofs>();

    std::array<ShellStrain, detail::kShellPoints> strains{};
    ShellStrain mean = ShellStrain::Zero();
    double area = 0.0;
    for (int q = 0; q < points->count; ++q) {
        const ShellPoint& point = points->point[static_cast<std::size_t>(q)];
        ShellStrain& strain = strains[static_cast<std::size_t>(q)];
        strain.noalias() = point.b * u;
        mean += point.area * strain;
        area += point.area;
    }
    mean /= area;

    std::array<ShellStrain, detail::kShellNodes + 1> nodal{}; // the last at the centre
    nodal.fill(mean);
    if (nodes.count == 4) {
        // Bilinear through the 2 x 2 points, each next to its node.
        constexpr std::array<double, 5> kXi = {-1.0, 1.0, 1.0, -1.0, 0.0};
        constexpr std::array<double, 5> kEta = {-1.0, -1.0, 1.0, 1.0, 0.0};
        for (std::size_t c = 0; c < 5; ++c) {
            nodal[c].setZero();
            for (std::size_t q = 0; q < 4; ++q) {
                nodal[c] += 0.25 * (1.0 + std::numbers::sqrt3 * kXi[c] * kXi[q]) *
                            (1.0 + std::numbers::sqrt3 * kEta[c] * kEta[q]) * strains[q];
            }
        }
    } else {
        // Of the bending and the shear the triangle knows the mean; its
        // membrane varies linearly.
        const auto variation =
            detail::triangleMembraneVariation(nodes, *points, u.head<kShellDofs>());
        for (std::size_t c = 0; c < 3; ++c) {
            nodal[c].head<3>() += variation[c];
        }
    }

    const ShellRigidity rigidity = detail::shellRigidity(data, nodes.count);
    const ShellStrain free = thermalStrain(data);
    const auto forcesOf = [&](const ShellStrain& strain) { return rigidity.forces(strain - free); };
    const std::uint32_t first = out.appendElement(static_cast<std::uint32_t>(nodes.count));
    for (int i = 0; i < nodes.count; ++i) {
        const auto k = static_cast<std::size_t>(i);
        const ShellFrame frame = shellFrame(points->normals[k], data.reference);
        out.stress[first + k] = turned(forcesOf(nodal[k]), false, points->axes[k], frame);
        out.strain[first + k] = turned(nodal[k], true, points->axes[k], frame);
    }
    const Matrix3d& centre = points->axes[detail::kShellNodes];
    const ShellFrame frame = shellFrame(centre.col(2), data.reference);
    out.centroidStress.back() = turned(forcesOf(nodal[detail::kShellNodes]), false, centre, frame);
    return frame;
}

// REQ-035-05.
std::vector<Vector3d> shellSpringForces(const ElementNodes& nodes, const ShellData& data,
                                        std::span<const Vector3d> displacements)
{
    std::vector<Vector3d> forces(static_cast<std::size_t>(std::max(nodes.count, 0)),
                                 Vector3d::Zero());
    if (data.spring.isZero(0.0)) {
        return forces;
    }
    const auto points = detail::shellPoints(nodes, data);
    if (!points) {
        return forces;
    }
    const std::size_t count = std::min(forces.size(), displacements.size());
    for (int q = 0; q < points->count; ++q) {
        const ShellPoint& point = points->point[static_cast<std::size_t>(q)];
        Vector3d u = Vector3d::Zero();
        for (std::size_t i = 0; i < count; ++i) {
            u += point.n[i] * displacements[i];
        }
        const Vector3d force = springAt(point, data) * u;
        for (std::size_t i = 0; i < forces.size(); ++i) {
            forces[i] += point.n[i] * force;
        }
    }
    return forces;
}

} // namespace fem::core
