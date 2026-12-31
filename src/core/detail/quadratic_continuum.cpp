#include "detail/quadratic_continuum.hpp"

#include <fem/core/mesh_surface.hpp>
#include <fem/core/quadrature.hpp>

#include <Eigen/Core>
#include <Eigen/Geometry> // cross()
#include <Eigen/LU>       // inverse(): without it Eigen recurses forever in Release
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <numbers>

namespace fem::core::detail {

namespace {

// Fixed maximum sizes: the stiffness does not allocate (REQ-006-12).
constexpr int kMaxPlaneDofs = 2 * kMaxNodes;
constexpr int kMaxSolidDofs = 3 * kMaxNodes;
constexpr int kMaxRecoveryPoints = 27;

using PlaneB = Eigen::Matrix<double, 4, Eigen::Dynamic, Eigen::ColMajor, 4, kMaxPlaneDofs>;
using SolidB = Eigen::Matrix<double, 6, Eigen::Dynamic, Eigen::ColMajor, 6, kMaxSolidDofs>;
using PlaneU = Eigen::Matrix<double, Eigen::Dynamic, 1, Eigen::ColMajor, kMaxPlaneDofs, 1>;
using SolidU = Eigen::Matrix<double, Eigen::Dynamic, 1, Eigen::ColMajor, kMaxSolidDofs, 1>;
using Matrix6 = Eigen::Matrix<double, 6, 6>;
using Vector6 = Eigen::Matrix<double, 6, 1>;
template <int Columns>
using PointValues =
    Eigen::Matrix<double, Eigen::Dynamic, Columns, Eigen::ColMajor, kMaxRecoveryPoints, Columns>;
template <int Columns>
using NodeValues =
    Eigen::Matrix<double, Eigen::Dynamic, Columns, Eigen::ColMajor, kMaxNodes, Columns>;

constexpr const char* kPlaneType =
    "A quadratic 2D elasticity element must be a Tri6, Quad8 or Quad9.";
constexpr const char* kSolidType =
    "A quadratic 3D elasticity element must be a Tet10, Hex20, Hex27, "
    "Wedge15, Wedge18, Pyramid13 or Pyramid14.";
constexpr const char* kPlaneDistorted =
    "The element is distorted: its Jacobian is zero or changes sign inside it.";
constexpr const char* kSolidDistorted =
    "The element is distorted or inverted: its Jacobian determinant is zero or negative at an "
    "integration point.";
constexpr const char* kAxisymmetricX = "An axisymmetric element must lie at x > 0.";

bool hasTypeCount(const ElementNodes& nodes)
{
    return nodes.count == elementTypeInfo(nodes.type).nodeCount;
}

// The largest squared distance from the first vertex to the others.
double vertexSize2(const ElementNodes& nodes)
{
    const int vertices = elementTypeInfo(nodes.type).vertexCount;
    double size2 = 0.0;
    for (int i = 1; i < vertices; ++i) {
        size2 = std::max(size2, (nodes.x[static_cast<std::size_t>(i)] - nodes.x[0]).squaredNorm());
    }
    return size2;
}

// ---------------------------------------------------------------------------
// 2D

bool isAxisymmetric(const PlaneData& data)
{
    return data.state == PlaneState::Axisymmetric;
}

// The orientation of the element (the sign of det J, taken from the first
// point) and the tolerance of det J.
struct PlaneFrame
{
    double tolerance = 0.0;
    double sign = 0.0;
};

// The geometry of an element at one point: per node the derivatives of N in
// x and y and, axisymmetric, N / r (else 0), and the weight of the point.
struct PlaneGeometry
{
    std::array<std::array<double, 3>, kMaxNodes> g{}; // dN/dx, dN/dy, N/r
    double volume = 0.0;                              // |det J| w (x t, or x 2 pi r)
};

Expected<void> planeGeometry(const ElementNodes& nodes, const PlaneData& data,
                             const ShapeValues& shape, double weight, PlaneFrame& frame,
                             PlaneGeometry& p)
{
    const int n = nodes.count;
    Eigen::Matrix2d j = Eigen::Matrix2d::Zero(); // rows xi, eta; columns x, y
    double r = 0.0;
    for (int i = 0; i < n; ++i) {
        const auto k = static_cast<std::size_t>(i);
        const Eigen::Vector3d& x = nodes.x[k];
        const auto& dn = shape.dn[k];
        j(0, 0) += dn[0] * x.x();
        j(0, 1) += dn[0] * x.y();
        j(1, 0) += dn[1] * x.x();
        j(1, 1) += dn[1] * x.y();
        r += shape.n[k] * x.x();
    }
    const double det = j.determinant();
    if (frame.sign == 0.0) {
        if (!(std::abs(det) > frame.tolerance)) {
            return makeError(kPlaneDistorted);
        }
        frame.sign = det > 0.0 ? 1.0 : -1.0;
    }
    if (!(frame.sign * det > frame.tolerance)) {
        return makeError(kPlaneDistorted);
    }
    const bool axisymmetric = isAxisymmetric(data);
    double factor = 1.0;
    if (data.state == PlaneState::PlaneStress) {
        factor = data.thickness;
    } else if (axisymmetric) {
        if (!(r > 0.0)) {
            return makeError(kAxisymmetricX);
        }
        factor = 2.0 * std::numbers::pi * r;
    }
    p.volume = std::abs(det) * weight * factor;
    const Eigen::Matrix2d inv = j.inverse();
    for (int i = 0; i < n; ++i) {
        const auto k = static_cast<std::size_t>(i);
        const auto& dn = shape.dn[k];
        p.g[k][0] = inv(0, 0) * dn[0] + inv(0, 1) * dn[1];
        p.g[k][1] = inv(1, 0) * dn[0] + inv(1, 1) * dn[1];
        p.g[k][2] = axisymmetric ? shape.n[k] / r : 0.0;
    }
    return {};
}

struct PlanePoint
{
    ShapeValues shape;
    PlaneB b;            // (eps_x, eps_y, gamma_xy, eps_theta) per node dof
    double volume = 0.0; // |det J| w (x t, or x 2 pi r)
};

// The strains of every node dof at a point (stress recovery).
Expected<void> evaluatePlanePoint(const ElementNodes& nodes, const PlaneData& data,
                                  const QuadraturePoint& qp, PlaneFrame& frame, PlanePoint& p)
{
    evaluateShape(nodes.type, qp.xi, p.shape);
    PlaneGeometry geometry;
    if (auto ok = planeGeometry(nodes, data, p.shape, qp.weight, frame, geometry); !ok) {
        return ok;
    }
    p.volume = geometry.volume;
    const int n = nodes.count;
    p.b.setZero(4, Eigen::Index{2} * n);
    for (int i = 0; i < n; ++i) {
        const auto& g = geometry.g[static_cast<std::size_t>(i)];
        const Eigen::Index u = Eigen::Index{2} * i;
        p.b(0, u) = g[0];
        p.b(1, u + 1) = g[1];
        p.b(2, u) = g[1];
        p.b(2, u + 1) = g[0];
        p.b(3, u) = g[2];
    }
    return {};
}

PlaneFrame planeFrame(const ElementNodes& nodes)
{
    return {.tolerance = 1e-12 * vertexSize2(nodes), .sign = 0.0};
}

// The strain the material would take free of stress, as in plane_element.cpp
// (design 024 §5.1): in plane strain the out-of-plane part of the initial
// strain is ignored and the temperature acts as (1 + nu) alpha dT.
Eigen::Vector4d planeInitialStrain(const PlaneData& data)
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

// Twice the signed area of the polygon of the vertices (> 0: counterclockwise).
double signedArea2(const ElementNodes& nodes)
{
    const int vertices = elementTypeInfo(nodes.type).vertexCount;
    double sum = 0.0;
    for (int i = 0; i < vertices; ++i) {
        const Eigen::Vector3d& a = nodes.x[static_cast<std::size_t>(i)];
        const Eigen::Vector3d& b = nodes.x[static_cast<std::size_t>((i + 1) % vertices)];
        sum += a.x() * b.y() - b.x() * a.y();
    }
    return sum;
}

// REQ-028-06: the tractions and springs of the sides (Line3: the two
// vertices and the mid node), 3 Gauss points (design 028 §5.1). The traction
// is linear in the side's parameter from its start to its end.
template <class Matrix, class Vector>
void addSides(const ElementNodes& nodes, const PlaneData& data, Matrix* matrix, Vector* vector)
{
    if (!data.hasSides) {
        return;
    }
    const int corners = elementTypeInfo(nodes.type).vertexCount;
    const bool axisymmetric = isAxisymmetric(data);
    const double orientation = signedArea2(nodes) >= 0.0 ? 1.0 : -1.0;
    const std::span<const QuadraturePoint> rule = quadrature(ElementFamily::Line, 5);
    ShapeValues sv;
    for (int k = 0; k < corners; ++k) {
        const PlaneSide& side = data.sides[static_cast<std::size_t>(k)];
        const bool loaded = vector != nullptr && side.loaded();
        const bool sprung = matrix != nullptr && side.sprung();
        if (!loaded && !sprung) {
            continue;
        }
        const std::array<int, 3> at = {k, (k + 1) % corners, corners + k};
        for (const QuadraturePoint& qp : rule) {
            evaluateShape(ElementType::Line3, qp.xi, sv);
            Eigen::Vector2d position = Eigen::Vector2d::Zero();
            Eigen::Vector2d tangent = Eigen::Vector2d::Zero();
            for (std::size_t i = 0; i < 3; ++i) {
                const Eigen::Vector2d x = nodes.x[static_cast<std::size_t>(at[i])].head<2>();
                position += sv.n[i] * x;
                tangent += sv.dn[i][0] * x;
            }
            const double length = tangent.norm();
            if (!(length > 0.0)) {
                continue;
            }
            // Outward: to the right of the walk for a counterclockwise element.
            const Eigen::Vector2d normal =
                orientation * Eigen::Vector2d(tangent.y(), -tangent.x()) / length;
            const double w = qp.weight * length;
            const double around = axisymmetric ? 2.0 * std::numbers::pi * position.x() : 1.0;
            if (loaded) {
                const double s = 0.5 * (qp.xi[0] + 1.0);
                const double factor =
                    w * around * (data.state == PlaneState::PlaneStress ? data.thickness : 1.0);
                const Eigen::Vector2d traction =
                    sideRotation(side.tractionAxes, normal).transpose() *
                    ((1.0 - s) * side.tractionStart + s * side.tractionEnd);
                for (std::size_t i = 0; i < 3; ++i) {
                    vector->template segment<2>(Eigen::Index{2} * at[i]) +=
                        sv.n[i] * factor * traction;
                }
            }
            if (sprung) {
                // Per length of the side: not times the thickness.
                const Eigen::Matrix2d rs = sideRotation(side.springAxes, normal);
                const Eigen::Matrix2d ks = rs.transpose() * side.springStiffness.asDiagonal() * rs;
                const double factor = w * around;
                for (std::size_t i = 0; i < 3; ++i) {
                    for (std::size_t jj = 0; jj < 3; ++jj) {
                        matrix->template block<2, 2>(Eigen::Index{2} * at[i],
                                                     Eigen::Index{2} * at[jj]) +=
                            sv.n[i] * sv.n[jj] * factor * ks;
                    }
                }
            }
        }
    }
}

PlaneTensor planeTensor(const Eigen::Vector4d& v)
{
    return {.xx = v(0), .yy = v(1), .xy = v(2), .zz = v(3)};
}

// ---------------------------------------------------------------------------
// 3D

// The geometry of an element at one point: per node the gradient of N in
// x, y, z, and the weight of the point.
struct SolidGeometry
{
    std::array<Eigen::Vector3d, kMaxNodes> g{};
    double volume = 0.0; // det J w
};

Expected<void> solidGeometry(const ElementNodes& nodes, const ShapeValues& shape, double weight,
                             double tolerance, SolidGeometry& p)
{
    const int n = nodes.count;
    Eigen::Matrix3d j = Eigen::Matrix3d::Zero(); // J(r, c) = d x_c / d xi_r
    for (int i = 0; i < n; ++i) {
        const auto k = static_cast<std::size_t>(i);
        const auto& dn = shape.dn[k];
        j += Eigen::Vector3d(dn[0], dn[1], dn[2]) * nodes.x[k].transpose();
    }
    const double det = j.determinant();
    if (!(det > tolerance)) {
        return makeError(kSolidDistorted);
    }
    p.volume = det * weight;
    const Eigen::Matrix3d inv = j.inverse();
    for (int i = 0; i < n; ++i) {
        const auto k = static_cast<std::size_t>(i);
        const auto& dn = shape.dn[k];
        p.g[k] = inv * Eigen::Vector3d(dn[0], dn[1], dn[2]);
    }
    return {};
}

struct SolidPoint
{
    ShapeValues shape;
    SolidB b;            // strains (xx yy zz xy yz zx) per node dof
    double volume = 0.0; // det J w
};

// The strains of a displacement in direction `c` with gradient `g` into
// column `column` of `b` (engineering shears), as in solid_element.cpp.
void strainColumn(SolidB& b, Eigen::Index column, int c, const Eigen::Vector3d& g)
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

// The strains of every node dof at a point (stress recovery).
Expected<void> evaluateSolidPoint(const ElementNodes& nodes, const QuadraturePoint& qp,
                                  double tolerance, SolidPoint& p)
{
    evaluateShape(nodes.type, qp.xi, p.shape);
    SolidGeometry geometry;
    if (auto ok = solidGeometry(nodes, p.shape, qp.weight, tolerance, geometry); !ok) {
        return ok;
    }
    p.volume = geometry.volume;
    const int n = nodes.count;
    p.b.setZero(6, Eigen::Index{3} * n);
    for (int i = 0; i < n; ++i) {
        for (int c = 0; c < 3; ++c) {
            strainColumn(p.b, Eigen::Index{3} * i + c, c, geometry.g[static_cast<std::size_t>(i)]);
        }
    }
    return {};
}

double solidTolerance(const ElementNodes& nodes)
{
    const double size2 = vertexSize2(nodes);
    return 1e-12 * size2 * std::sqrt(size2);
}

// REQ-025-04: the strain the material would take free of stress.
Vector6 solidInitialStrain(const SolidData& data)
{
    const SolidTensor& e = data.initialStrain;
    const double a = data.freeStrain;
    Vector6 strain;
    strain << a + e.xx, a + e.yy, a + e.zz, e.xy, e.yz, e.zx;
    return strain;
}

SolidTensor solidTensor(const Vector6& v)
{
    return {.xx = v(0), .yy = v(1), .zz = v(2), .xy = v(3), .yz = v(4), .zx = v(5)};
}

// REQ-028-06: the pressures, tractions and springs of the faces, with the
// face's own shape functions (Tri6, Quad8, Quad9) and a degree 4 rule.
template <class Matrix, class Vector>
void addFaces(const ElementNodes& nodes, const SolidData& data, Matrix* matrix, Vector* vector)
{
    if (!data.hasFaces) {
        return;
    }
    const std::span<const QuadraticFace> faces = quadraticFaces(nodes.type);
    ShapeValues sv;
    for (std::size_t f = 0; f < faces.size() && f < data.faces.size(); ++f) {
        const SolidFace& face = data.faces[f];
        const bool loaded = vector != nullptr && face.loaded();
        const bool sprung = matrix != nullptr && face.sprung();
        if (!loaded && !sprung) {
            continue;
        }
        const QuadraticFace& local = faces[f];
        const auto count = static_cast<std::size_t>(local.count);
        const std::span<const QuadraturePoint> rule =
            quadrature(local.type == ElementType::Tri6 ? ElementFamily::Triangle
                                                       : ElementFamily::Quadrilateral,
                       4);
        for (const QuadraturePoint& qp : rule) {
            evaluateShape(local.type, qp.xi, sv);
            Eigen::Vector3d a = Eigen::Vector3d::Zero();
            Eigen::Vector3d b = Eigen::Vector3d::Zero();
            for (std::size_t i = 0; i < count; ++i) {
                const Eigen::Vector3d& x = nodes.x[local.nodes[i]];
                a += sv.dn[i][0] * x;
                b += sv.dn[i][1] * x;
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
                    qp.weight * (face.traction * area - face.pressure * areaNormal);
                for (std::size_t i = 0; i < count; ++i) {
                    vector->template segment<3>(Eigen::Index{3} * local.nodes[i]) +=
                        sv.n[i] * force;
                }
            }
            if (sprung) {
                // R^T diag(kn, kt, kt) R = kt I + (kn - kt) n n^T.
                Eigen::Matrix3d ks;
                if (face.springAxes == FaceAxes::NormalTangent) {
                    const double kn = face.spring.x();
                    const double kt = face.spring.y();
                    ks = kt * Eigen::Matrix3d::Identity() + (kn - kt) * normal * normal.transpose();
                } else {
                    ks = face.spring.asDiagonal();
                }
                for (std::size_t i = 0; i < count; ++i) {
                    for (std::size_t jj = 0; jj < count; ++jj) {
                        matrix->template block<3, 3>(Eigen::Index{3} * local.nodes[i],
                                                     Eigen::Index{3} * local.nodes[jj]) +=
                            sv.n[i] * sv.n[jj] * qp.weight * area * ks;
                    }
                }
            }
        }
    }
}

// The faces of a quadratic solid type from the reference coordinates of its
// nodes: the mid node of an edge sits at the middle of its vertices, the
// centre of a Quad9 face at the mean of its four.
std::vector<QuadraticFace> buildFaces(ElementType type)
{
    const ElementTypeInfo& info = elementTypeInfo(type);
    const auto reference = referenceNodeCoordinates(type);
    const auto at = [&](int node) {
        const auto& r = reference[static_cast<std::size_t>(node)];
        return Eigen::Vector3d(r[0], r[1], r[2]);
    };
    const auto find = [&](const Eigen::Vector3d& target) {
        for (int k = info.vertexCount; k < info.nodeCount; ++k) {
            if ((at(k) - target).norm() < 1e-9) {
                return k;
            }
        }
        return -1;
    };
    std::vector<QuadraticFace> faces;
    for (const LocalFace& lf : elementFaces(info.family)) {
        QuadraticFace face;
        const int k = lf.vertexCount;
        Eigen::Vector3d centre = Eigen::Vector3d::Zero();
        for (int v = 0; v < k; ++v) {
            const auto vi = static_cast<std::size_t>(v);
            face.nodes[vi] = lf.vertices[vi];
            centre += at(lf.vertices[vi]) / k;
            const int mid = find(0.5 * (at(lf.vertices[vi]) +
                                        at(lf.vertices[static_cast<std::size_t>((v + 1) % k)])));
            face.nodes[static_cast<std::size_t>(k) + vi] = static_cast<std::uint8_t>(mid);
        }
        face.count = 2 * k;
        face.type = k == 3 ? ElementType::Tri6 : ElementType::Quad8;
        if (k == 4) {
            if (const int c = find(centre); c >= 0) {
                face.nodes[8] = static_cast<std::uint8_t>(c);
                face.count = 9;
                face.type = ElementType::Quad9;
            }
        }
        faces.push_back(face);
    }
    return faces;
}

// ---------------------------------------------------------------------------
// The kernels of the stiffness (T14: per pair of nodes, no dense B)

// The shape functions of a rule at its points, computed once per type: they
// do not depend on the element.
struct CachedRule
{
    std::span<const QuadraturePoint> points;
    std::vector<ShapeValues> shapes;
};

std::size_t cachedIndex(ElementType type, Integration integration, bool axisymmetric)
{
    return (static_cast<std::size_t>(type) * 4) + (static_cast<std::size_t>(integration) * 2) +
           (axisymmetric ? 1 : 0);
}

const CachedRule& cachedRule(ElementType type, Integration integration, bool axisymmetric)
{
    static const auto tables = [] {
        std::vector<CachedRule> all(static_cast<std::size_t>(kElementTypeCount) * 4);
        for (const ElementType t : allElementTypes()) {
            if (!isQuadraticPlane(t) && !isQuadraticSolid(t)) {
                continue;
            }
            for (const Integration i : {Integration::Full, Integration::Reduced}) {
                for (const bool a : {false, true}) {
                    CachedRule& rule = all[cachedIndex(t, i, a)];
                    rule.points = integrationRule(t, i, a);
                    rule.shapes.resize(rule.points.size());
                    for (std::size_t q = 0; q < rule.points.size(); ++q) {
                        evaluateShape(t, rule.points[q].xi, rule.shapes[q]);
                    }
                }
            }
        }
        return all;
    }();
    return tables[cachedIndex(type, integration, axisymmetric)];
}

using PlaneMatrix = Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic, Eigen::ColMajor,
                                  kMaxPlaneDofs, kMaxPlaneDofs>;
using SolidMatrix = Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic, Eigen::ColMajor,
                                  kMaxSolidDofs, kMaxSolidDofs>;
using PlaneW = Eigen::Matrix<double, 4, 2>;
using SolidW = Eigen::Matrix<double, 6, 3>;

// Adds B_a^T D B_b |det J| w to the 2 x 2 blocks a <= b of `k` (the upper
// triangle of blocks; mirrorBlocks() fills the rest). B_a has the columns
// (dx, 0, dy, N/r) and (0, dy, dx, 0).
void addPlaneStiffness(int n, const Eigen::Matrix4d& d, const PlaneGeometry& p, PlaneMatrix& k)
{
    std::array<PlaneW, kMaxNodes> w{};
    for (int b = 0; b < n; ++b) {
        const auto& g = p.g[static_cast<std::size_t>(b)];
        PlaneW& wb = w[static_cast<std::size_t>(b)];
        wb.col(0) = p.volume * (d.col(0) * g[0] + d.col(2) * g[1] + d.col(3) * g[2]);
        wb.col(1) = p.volume * (d.col(1) * g[1] + d.col(2) * g[0]);
    }
    for (int b = 0; b < n; ++b) {
        const PlaneW& wb = w[static_cast<std::size_t>(b)];
        for (int a = 0; a <= b; ++a) {
            const auto& g = p.g[static_cast<std::size_t>(a)];
            const Eigen::Index row = Eigen::Index{2} * a;
            const Eigen::Index column = Eigen::Index{2} * b;
            for (int c = 0; c < 2; ++c) {
                k(row, column + c) += wb(0, c) * g[0] + wb(2, c) * g[1] + wb(3, c) * g[2];
                k(row + 1, column + c) += wb(1, c) * g[1] + wb(2, c) * g[0];
            }
        }
    }
}

// Adds B^T stress0 + N body force, times |det J| w.
void addPlaneLoad(int n, const ShapeValues& shape, const PlaneGeometry& p,
                  const Eigen::Vector4d& stress0, const Eigen::Vector2d& body, PlaneU& f)
{
    const Eigen::Vector4d s = p.volume * stress0;
    const Eigen::Vector2d force = p.volume * body;
    for (int a = 0; a < n; ++a) {
        const auto k = static_cast<std::size_t>(a);
        const auto& g = p.g[k];
        const Eigen::Index row = Eigen::Index{2} * a;
        f(row) += g[0] * s(0) + g[1] * s(2) + g[2] * s(3) + shape.n[k] * force.x();
        f(row + 1) += g[1] * s(1) + g[0] * s(2) + shape.n[k] * force.y();
    }
}

// Adds B_a^T D B_b det J w to the 3 x 3 blocks a <= b of `k`. The columns of
// B_a: (gx 0 0 gy 0 gz), (0 gy 0 gx gz 0), (0 0 gz 0 gy gx).
void addSolidStiffness(int n, const Matrix6& d, const SolidGeometry& p, SolidMatrix& k)
{
    std::array<SolidW, kMaxNodes> w{};
    for (int b = 0; b < n; ++b) {
        const Eigen::Vector3d g = p.volume * p.g[static_cast<std::size_t>(b)];
        SolidW& wb = w[static_cast<std::size_t>(b)];
        wb.col(0) = d.col(0) * g.x() + d.col(3) * g.y() + d.col(5) * g.z();
        wb.col(1) = d.col(1) * g.y() + d.col(3) * g.x() + d.col(4) * g.z();
        wb.col(2) = d.col(2) * g.z() + d.col(4) * g.y() + d.col(5) * g.x();
    }
    for (int b = 0; b < n; ++b) {
        const SolidW& wb = w[static_cast<std::size_t>(b)];
        const Eigen::Index column = Eigen::Index{3} * b;
        for (int a = 0; a <= b; ++a) {
            const Eigen::Vector3d& g = p.g[static_cast<std::size_t>(a)];
            const Eigen::Index row = Eigen::Index{3} * a;
            for (int c = 0; c < 3; ++c) {
                k(row, column + c) += wb(0, c) * g.x() + wb(3, c) * g.y() + wb(5, c) * g.z();
                k(row + 1, column + c) += wb(1, c) * g.y() + wb(3, c) * g.x() + wb(4, c) * g.z();
                k(row + 2, column + c) += wb(2, c) * g.z() + wb(4, c) * g.y() + wb(5, c) * g.x();
            }
        }
    }
}

// Adds B^T stress0 + N body force, times det J w.
void addSolidLoad(int n, const ShapeValues& shape, const SolidGeometry& p, const Vector6& stress0,
                  const Eigen::Vector3d& body, SolidU& f)
{
    const Vector6 s = p.volume * stress0;
    const Eigen::Vector3d force = p.volume * body;
    for (int a = 0; a < n; ++a) {
        const auto k = static_cast<std::size_t>(a);
        const Eigen::Vector3d& g = p.g[k];
        const Eigen::Index row = Eigen::Index{3} * a;
        f(row) += g.x() * s(0) + g.y() * s(3) + g.z() * s(5) + shape.n[k] * force.x();
        f(row + 1) += g.y() * s(1) + g.x() * s(3) + g.z() * s(4) + shape.n[k] * force.y();
        f(row + 2) += g.z() * s(2) + g.y() * s(4) + g.x() * s(5) + shape.n[k] * force.z();
    }
}

// The lower triangle from the upper one (the stiffness is symmetric).
template <class Matrix>
void mirrorUpper(Matrix& k)
{
    const Eigen::Index size = k.rows();
    for (Eigen::Index c = 0; c < size; ++c) {
        for (Eigen::Index r = c + 1; r < size; ++r) {
            k(r, c) = k(c, r);
        }
    }
}

} // namespace

bool isQuadraticPlane(ElementType type) noexcept
{
    return type == ElementType::Tri6 || type == ElementType::Quad8 || type == ElementType::Quad9;
}

bool isQuadraticSolid(ElementType type) noexcept
{
    switch (type) {
    case ElementType::Tet10:
    case ElementType::Hex20:
    case ElementType::Hex27:
    case ElementType::Wedge15:
    case ElementType::Wedge18:
    case ElementType::Pyramid13:
    case ElementType::Pyramid14:
        return true;
    default:
        return false;
    }
}

std::span<const QuadraticFace> quadraticFaces(ElementType type)
{
    static const auto tables = [] {
        std::array<std::vector<QuadraticFace>, kElementTypeCount> all{};
        for (const ElementType t : allElementTypes()) {
            if (isQuadraticSolid(t)) {
                all.at(static_cast<std::size_t>(t)) = buildFaces(t);
            }
        }
        return all;
    }();
    return tables.at(static_cast<std::size_t>(type));
}

// REQ-028-01, 03 to 06.
Expected<void> quadraticPlaneStiffness(const ElementNodes& nodes, const PlaneData& data,
                                       Integration integration, Eigen::Ref<Eigen::MatrixXd> matrix,
                                       Eigen::Ref<Eigen::VectorXd> vector)
{
    if (!isQuadraticPlane(nodes.type) || !hasTypeCount(nodes)) {
        return makeError(kPlaneType);
    }
    const int n = nodes.count;
    const Eigen::Index dofs = Eigen::Index{2} * n;
    const bool axisymmetric = isAxisymmetric(data);
    const Eigen::Matrix4d d = elasticity(data.state, data.youngsModulus, data.poissonsRatio);
    const Eigen::Vector4d stress0 = d * planeInitialStrain(data);
    const CachedRule& stiffnessRule = cachedRule(nodes.type, integration, axisymmetric);
    // REQ-028-05: the loads with the full rule; in one pass when it is the
    // rule of the stiffness.
    const CachedRule& loadRule = cachedRule(nodes.type, Integration::Full, axisymmetric);
    const bool together = stiffnessRule.points.data() == loadRule.points.data();
    PlaneFrame frame = planeFrame(nodes);
    PlaneGeometry p;
    PlaneMatrix k = PlaneMatrix::Zero(dofs, dofs);
    PlaneU f = PlaneU::Zero(dofs);
    for (std::size_t q = 0; q < stiffnessRule.points.size(); ++q) {
        const ShapeValues& shape = stiffnessRule.shapes[q];
        if (auto ok = planeGeometry(nodes, data, shape, stiffnessRule.points[q].weight, frame, p);
            !ok) {
            return ok;
        }
        addPlaneStiffness(n, d, p, k);
        if (together) {
            addPlaneLoad(n, shape, p, stress0, data.bodyForce, f);
        }
    }
    if (!together) {
        for (std::size_t q = 0; q < loadRule.points.size(); ++q) {
            const ShapeValues& shape = loadRule.shapes[q];
            if (auto ok = planeGeometry(nodes, data, shape, loadRule.points[q].weight, frame, p);
                !ok) {
                return ok;
            }
            addPlaneLoad(n, shape, p, stress0, data.bodyForce, f);
        }
    }
    mirrorUpper(k);
    matrix.topLeftCorner(dofs, dofs) += k;
    vector.head(dofs) += f;
    addSides(nodes, data, &matrix, &vector);
    return {};
}

// REQ-028-18.
Expected<QuadraticPlaneTensors>
quadraticPlaneStresses(const ElementNodes& nodes, const PlaneData& data,
                       std::span<const Eigen::Vector2d> displacements)
{
    if (!isQuadraticPlane(nodes.type) || !hasTypeCount(nodes)) {
        return makeError(kPlaneType);
    }
    const int n = nodes.count;
    PlaneU u = PlaneU::Zero(Eigen::Index{2} * n);
    for (int i = 0; i < n && i < static_cast<int>(displacements.size()); ++i) {
        u.segment<2>(Eigen::Index{2} * i) = displacements[static_cast<std::size_t>(i)];
    }
    const RecoveryRule& recovery = recoveryRule(nodes.type);
    const auto count = static_cast<Eigen::Index>(recovery.points.size());
    const Eigen::Matrix4d d = elasticity(data.state, data.youngsModulus, data.poissonsRatio);
    const Eigen::Vector4d strain0 = planeInitialStrain(data);
    const double e = data.youngsModulus;
    const double nu = data.poissonsRatio;
    PointValues<4> stress(count, 4);
    PointValues<4> strain(count, 4);
    PlaneFrame frame = planeFrame(nodes);
    PlanePoint p;
    for (Eigen::Index q = 0; q < count; ++q) {
        if (auto ok = evaluatePlanePoint(nodes, data, recovery.points[static_cast<std::size_t>(q)],
                                         frame, p);
            !ok) {
            return tl::unexpected(ok.error());
        }
        Eigen::Vector4d eps = p.b * u;
        Eigen::Vector4d sigma = d * (eps - strain0);
        // As planeResult: plane strain eps_z = 0 and sigma_z from the
        // constraint; plane stress sigma_z = 0 and eps_z free.
        if (data.state == PlaneState::PlaneStrain) {
            sigma(3) = outOfPlaneStress(data.state, e, nu, sigma(0), sigma(1), data.freeStrain);
            eps(3) = 0.0;
        } else if (data.state == PlaneState::PlaneStress) {
            sigma(3) = 0.0;
            eps(3) = -nu / e * (sigma(0) + sigma(1)) + data.freeStrain;
        }
        stress.row(q) = sigma.transpose();
        strain.row(q) = eps.transpose();
    }
    const NodeValues<4> nodeStress = recovery.toNodes * stress;
    const NodeValues<4> nodeStrain = recovery.toNodes * strain;
    QuadraticPlaneTensors result;
    result.count = n;
    for (int i = 0; i < n; ++i) {
        const auto k = static_cast<std::size_t>(i);
        result.stress[k] = planeTensor(nodeStress.row(i).transpose());
        result.strain[k] = planeTensor(nodeStrain.row(i).transpose());
    }
    result.centroidStress = planeTensor((recovery.toCentre * stress).transpose());
    return result;
}

// REQ-028-06.
std::vector<Eigen::Vector2d>
quadraticSideSpringForces(const ElementNodes& nodes, const PlaneData& data,
                          std::span<const Eigen::Vector2d> displacements)
{
    if (!isQuadraticPlane(nodes.type) || !hasTypeCount(nodes)) {
        return {};
    }
    const int n = nodes.count;
    std::vector<Eigen::Vector2d> forces(static_cast<std::size_t>(n), Eigen::Vector2d::Zero());
    if (!data.hasSides) {
        return forces;
    }
    const Eigen::Index dofs = Eigen::Index{2} * n;
    Eigen::MatrixXd k = Eigen::MatrixXd::Zero(dofs, dofs);
    addSides<Eigen::MatrixXd, Eigen::VectorXd>(nodes, data, &k, nullptr);
    Eigen::VectorXd u = Eigen::VectorXd::Zero(dofs);
    for (int i = 0; i < n && i < static_cast<int>(displacements.size()); ++i) {
        u.segment<2>(Eigen::Index{2} * i) = displacements[static_cast<std::size_t>(i)];
    }
    const Eigen::VectorXd f = k * u;
    for (int i = 0; i < n; ++i) {
        forces[static_cast<std::size_t>(i)] = f.segment<2>(Eigen::Index{2} * i);
    }
    return forces;
}

// REQ-028-02 to 06.
Expected<void> quadraticSolidStiffness(const ElementNodes& nodes, const SolidData& data,
                                       Integration integration, Eigen::Ref<Eigen::MatrixXd> matrix,
                                       Eigen::Ref<Eigen::VectorXd> vector)
{
    if (!isQuadraticSolid(nodes.type) || !hasTypeCount(nodes)) {
        return makeError(kSolidType);
    }
    const int n = nodes.count;
    const Eigen::Index dofs = Eigen::Index{3} * n;
    const Matrix6 d = elasticity3d(data.youngsModulus, data.poissonsRatio);
    const Vector6 stress0 = d * solidInitialStrain(data);
    const double tolerance = solidTolerance(nodes);
    const CachedRule& stiffnessRule = cachedRule(nodes.type, integration, false);
    // REQ-028-05: the loads with the full rule; in one pass when it is the
    // rule of the stiffness.
    const CachedRule& loadRule = cachedRule(nodes.type, Integration::Full, false);
    const bool together = stiffnessRule.points.data() == loadRule.points.data();
    SolidGeometry p;
    SolidMatrix k = SolidMatrix::Zero(dofs, dofs);
    SolidU f = SolidU::Zero(dofs);
    for (std::size_t q = 0; q < stiffnessRule.points.size(); ++q) {
        const ShapeValues& shape = stiffnessRule.shapes[q];
        if (auto ok = solidGeometry(nodes, shape, stiffnessRule.points[q].weight, tolerance, p);
            !ok) {
            return ok;
        }
        addSolidStiffness(n, d, p, k);
        if (together) {
            addSolidLoad(n, shape, p, stress0, data.bodyForce, f);
        }
    }
    if (!together) {
        for (std::size_t q = 0; q < loadRule.points.size(); ++q) {
            const ShapeValues& shape = loadRule.shapes[q];
            if (auto ok = solidGeometry(nodes, shape, loadRule.points[q].weight, tolerance, p);
                !ok) {
                return ok;
            }
            addSolidLoad(n, shape, p, stress0, data.bodyForce, f);
        }
    }
    mirrorUpper(k);
    matrix.topLeftCorner(dofs, dofs) += k;
    vector.head(dofs) += f;
    addFaces(nodes, data, &matrix, &vector);
    return {};
}

// REQ-028-18.
Expected<QuadraticSolidTensors>
quadraticSolidStresses(const ElementNodes& nodes, const SolidData& data,
                       std::span<const Eigen::Vector3d> displacements)
{
    if (!isQuadraticSolid(nodes.type) || !hasTypeCount(nodes)) {
        return makeError(kSolidType);
    }
    const int n = nodes.count;
    SolidU u = SolidU::Zero(Eigen::Index{3} * n);
    for (int i = 0; i < n && i < static_cast<int>(displacements.size()); ++i) {
        u.segment<3>(Eigen::Index{3} * i) = displacements[static_cast<std::size_t>(i)];
    }
    const RecoveryRule& recovery = recoveryRule(nodes.type);
    const auto count = static_cast<Eigen::Index>(recovery.points.size());
    const Matrix6 d = elasticity3d(data.youngsModulus, data.poissonsRatio);
    const Vector6 strain0 = solidInitialStrain(data);
    const double tolerance = solidTolerance(nodes);
    PointValues<6> stress(count, 6);
    PointValues<6> strain(count, 6);
    SolidPoint p;
    for (Eigen::Index q = 0; q < count; ++q) {
        if (auto ok = evaluateSolidPoint(nodes, recovery.points[static_cast<std::size_t>(q)],
                                         tolerance, p);
            !ok) {
            return tl::unexpected(ok.error());
        }
        const Vector6 eps = p.b * u;
        strain.row(q) = eps.transpose();
        stress.row(q) = (d * (eps - strain0)).transpose();
    }
    const NodeValues<6> nodeStress = recovery.toNodes * stress;
    const NodeValues<6> nodeStrain = recovery.toNodes * strain;
    QuadraticSolidTensors result;
    result.count = n;
    for (int i = 0; i < n; ++i) {
        const auto k = static_cast<std::size_t>(i);
        result.stress[k] = solidTensor(nodeStress.row(i).transpose());
        result.strain[k] = solidTensor(nodeStrain.row(i).transpose());
    }
    result.centroidStress = solidTensor((recovery.toCentre * stress).transpose());
    return result;
}

// REQ-028-06.
std::vector<Eigen::Vector3d>
quadraticFaceSpringForces(const ElementNodes& nodes, const SolidData& data,
                          std::span<const Eigen::Vector3d> displacements)
{
    if (!isQuadraticSolid(nodes.type) || !hasTypeCount(nodes)) {
        return {};
    }
    const int n = nodes.count;
    std::vector<Eigen::Vector3d> forces(static_cast<std::size_t>(n), Eigen::Vector3d::Zero());
    if (!data.hasFaces) {
        return forces;
    }
    const Eigen::Index dofs = Eigen::Index{3} * n;
    Eigen::MatrixXd k = Eigen::MatrixXd::Zero(dofs, dofs);
    addFaces<Eigen::MatrixXd, Eigen::VectorXd>(nodes, data, &k, nullptr);
    Eigen::VectorXd u = Eigen::VectorXd::Zero(dofs);
    for (int i = 0; i < n && i < static_cast<int>(displacements.size()); ++i) {
        u.segment<3>(Eigen::Index{3} * i) = displacements[static_cast<std::size_t>(i)];
    }
    const Eigen::VectorXd f = k * u;
    for (int i = 0; i < n; ++i) {
        forces[static_cast<std::size_t>(i)] = f.segment<3>(Eigen::Index{3} * i);
    }
    return forces;
}

} // namespace fem::core::detail
