#include "detail/continuum_mass.hpp"

#include <fem/core/element_integration.hpp>
#include <fem/core/element_type.hpp>
#include <fem/core/shape_functions.hpp>

#include <Eigen/LU>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <numbers>
#include <vector>

namespace fem::core::detail {

namespace {

using ScalarMass =
    Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic, Eigen::ColMajor, kMaxNodes, kMaxNodes>;

struct RulePoint
{
    double weight = 0.0;
    ShapeValues shape;
};
using RuleTable = std::vector<RulePoint>;

// massRule() of a type with the shape functions at its points: built once,
// on first use (thread safe).
const RuleTable& ruleTable(ElementType type, bool axisymmetric)
{
    static const auto tables = [] {
        std::array<std::array<RuleTable, 2>, kElementTypeCount> all{};
        for (const ElementType t : allElementTypes()) {
            for (const bool ring : {false, true}) {
                RuleTable& table = all.at(static_cast<std::size_t>(t)).at(ring ? 1 : 0);
                for (const QuadraturePoint& q : massRule(t, ring)) {
                    RulePoint& point = table.emplace_back();
                    point.weight = q.weight;
                    evaluateShape(t, q.xi, point.shape);
                }
            }
        }
        return all;
    }();
    return tables.at(static_cast<std::size_t>(type)).at(axisymmetric ? 1 : 0);
}

bool isType(const ElementNodes& nodes, int dimension)
{
    const auto& info = elementTypeInfo(nodes.type);
    return info.dimension == dimension && info.nodeCount == nodes.count &&
           !ruleTable(nodes.type, false).empty();
}

// The square of the largest distance from the first node to the others.
double size2Of(const ElementNodes& nodes, int dims)
{
    double size2 = 0.0;
    for (int i = 1; i < nodes.count; ++i) {
        const Eigen::Vector3d d = nodes.x[static_cast<std::size_t>(i)] - nodes.x[0];
        size2 = std::max(size2, d.head(dims).squaredNorm());
    }
    return size2;
}

// J(r, c) = d x_c / d xi_r.
template <int Dims>
double jacobianDeterminant(const ElementNodes& nodes, const ShapeValues& shape)
{
    Eigen::Matrix<double, Dims, Dims> j = Eigen::Matrix<double, Dims, Dims>::Zero();
    for (int i = 0; i < nodes.count; ++i) {
        const auto k = static_cast<std::size_t>(i);
        const Eigen::Map<const Eigen::Matrix<double, Dims, 1>> dn(shape.dn[k].data());
        j.noalias() += dn * nodes.x[k].template head<Dims>().transpose();
    }
    return j.determinant();
}

// Integrates N^T N over the element and writes `density` times it in each of
// the `dims` directions. `volumeAt(point)` gives the volume of a point of
// the rule, or an error.
template <class VolumeAt>
Expected<void> addMass(const ElementNodes& nodes, const RuleTable& rule, int dims, double density,
                       MassKind kind, Eigen::Ref<Eigen::MatrixXd>& matrix, const VolumeAt& volumeAt)
{
    const Eigen::Index n = nodes.count;
    const bool lumped = kind == MassKind::Lumped;
    ScalarMass m = ScalarMass::Zero(n, n); // the lower triangle, or the diagonal
    double volume = 0.0;
    for (const RulePoint& point : rule) {
        const Expected<double> v = volumeAt(point);
        if (!v) {
            return tl::unexpected(v.error());
        }
        volume += *v;
        const Eigen::Map<const Eigen::VectorXd> shape(point.shape.n.data(), n);
        if (lumped) {
            m.diagonal() += *v * shape.cwiseAbs2();
            continue;
        }
        for (Eigen::Index b = 0; b < n; ++b) {
            m.col(b).tail(n - b) += (*v * shape(b)) * shape.tail(n - b);
        }
    }
    // HRZ: scaled before the density, which may be zero.
    const double scale = lumped ? density * volume / m.diagonal().sum() : density;
    for (Eigen::Index b = 0; b < n; ++b) {
        for (Eigen::Index a = b; a < (lumped ? b + 1 : n); ++a) {
            const double value = scale * m(a, b);
            for (Eigen::Index c = 0; c < dims; ++c) {
                matrix(dims * a + c, dims * b + c) = value;
                matrix(dims * b + c, dims * a + c) = value;
            }
        }
    }
    return {};
}

} // namespace

Expected<void> planeMass(const ElementNodes& nodes, const PlaneData& data, MassKind kind,
                         Eigen::Ref<Eigen::MatrixXd>& matrix)
{
    if (!isType(nodes, 2)) {
        return makeError("A 2D elasticity element must be a Tri3, Quad4, Tri6, Quad8 or Quad9.");
    }
    const bool axisymmetric = data.state == PlaneState::Axisymmetric;
    const double tolerance = 1e-12 * size2Of(nodes, 2);
    const double thickness = data.state == PlaneState::PlaneStress ? data.thickness : 1.0;
    double sign = 0.0; // the orientation, from the first point
    const auto volumeAt = [&](const RulePoint& point) -> Expected<double> {
        const double det = jacobianDeterminant<2>(nodes, point.shape);
        if (sign == 0.0) {
            sign = det < 0.0 ? -1.0 : 1.0;
        }
        if (!(sign * det > tolerance)) {
            return makeError(
                "The element is distorted: its Jacobian is zero or changes sign inside it.");
        }
        double factor = thickness;
        if (axisymmetric) {
            double r = 0.0;
            for (int i = 0; i < nodes.count; ++i) {
                const auto k = static_cast<std::size_t>(i);
                r += point.shape.n[k] * nodes.x[k].x();
            }
            if (!(r > 0.0)) {
                return makeError("An axisymmetric element must lie at x > 0.");
            }
            factor = 2.0 * std::numbers::pi * r;
        }
        return sign * det * point.weight * factor;
    };
    return addMass(nodes, ruleTable(nodes.type, axisymmetric), 2, data.density, kind, matrix,
                   volumeAt);
}

Expected<void> solidMass(const ElementNodes& nodes, const SolidData& data, MassKind kind,
                         Eigen::Ref<Eigen::MatrixXd>& matrix)
{
    if (!isType(nodes, 3)) {
        return makeError("A 3D elasticity element must be a Tet4, Wedge6, Pyramid5, Hex8, Tet10, "
                         "Hex20, Hex27, Wedge15, Wedge18, Pyramid13 or Pyramid14.");
    }
    const double size2 = size2Of(nodes, 3);
    const double tolerance = 1e-12 * size2 * std::sqrt(size2);
    const auto volumeAt = [&](const RulePoint& point) -> Expected<double> {
        const double det = jacobianDeterminant<3>(nodes, point.shape);
        if (!(det > tolerance)) {
            return makeError("The element is distorted or inverted: its Jacobian determinant is "
                             "zero or negative at an integration point.");
        }
        return det * point.weight;
    };
    return addMass(nodes, ruleTable(nodes.type, false), 3, data.density, kind, matrix, volumeAt);
}

} // namespace fem::core::detail
