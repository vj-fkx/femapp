// REQ-008b-07, 09, 11, 13: the exact beam element (design 008b §5.3, 5.4):
// the flexible length of the state engine, its connections and the
// transformation to the nodes, with a warping dof per end.

#include "detail/beam_mass.hpp"

#include <fem/core/beam_state.hpp>

#include <Eigen/Cholesky>
#include <Eigen/Eigenvalues>
#include <Eigen/LU>
#include <array>
#include <cstddef>
#include <optional>
#include <vector>

namespace fem::core {

namespace {

constexpr double kSingular = 1e-12; // pivot of the internal dofs, of the largest

using SystemMatrix =
    Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic, 0, kMaxStateDofs, kMaxStateDofs>;
using SystemVector = Eigen::Matrix<double, Eigen::Dynamic, 1, 0, kMaxStateDofs, 1>;

bool planarKind(ElementKind kind)
{
    return kind == ElementKind::Beam2D;
}

// The components of the 008 springs for the local dofs of one end.
constexpr std::array<int, 3> kPlanarComponents = {0, 1, 5};

// What each local dof of the flexible length is tied to (design 008 §5.4
// and 008b §5.4): an external dof (rigid), an internal one (a spring to
// the external, or none for a free warping), or nothing (a restrained
// warping, held at zero).
struct Layout
{
    int dofs = 0;     // per end of the flexible length
    int external = 0; // external local dofs, both ends
    int internal = 0;
    std::array<int, kMaxStateDofs> externalOf{}; // per flexible dof, -1 if none
    std::array<int, kMaxStateDofs> internalOf{}; // per flexible dof, -1 if none
    std::array<double, kMaxStateDofs> spring{};  // per flexible dof with both
    std::array<int, 2> firstExternal{};          // per end
    std::array<int, 2> endExternal{};            // external count per end
};

Layout layoutOf(const BeamData& beam, ElementKind kind)
{
    Layout l;
    const bool planar = planarKind(kind);
    l.dofs = stateDofs(beam, planar);
    const int translational = planar ? 3 : 6;
    for (int end = 0; end < 2; ++end) {
        l.firstExternal.at(static_cast<std::size_t>(end)) = l.external;
        for (int c = 0; c < l.dofs; ++c) {
            const auto j = static_cast<std::size_t>(end) * static_cast<std::size_t>(l.dofs) +
                           static_cast<std::size_t>(c);
            l.externalOf.at(j) = -1;
            l.internalOf.at(j) = -1;
            if (c >= translational) { // the warping
                const auto e = static_cast<std::size_t>(end);
                if (beam.warpingContinuous.at(e)) {
                    l.externalOf.at(j) = l.external++;
                } else if (beam.warpingSprings.at(e) != kRigid) {
                    // REQ-008d-03: free (0) or a bimoment spring to the ground.
                    l.internalOf.at(j) = l.internal++;
                    l.spring.at(j) = beam.warpingSprings.at(e);
                }
                continue;
            }
            const int component = planar ? kPlanarComponents.at(static_cast<std::size_t>(c)) : c;
            const double spring = beam.springs.at(static_cast<std::size_t>(end))
                                      .at(static_cast<std::size_t>(component));
            l.externalOf.at(j) = l.external++;
            if (spring != kRigid) {
                l.internalOf.at(j) = l.internal++;
                l.spring.at(j) = spring;
            }
        }
        l.endExternal.at(static_cast<std::size_t>(end)) =
            l.external - l.firstExternal.at(static_cast<std::size_t>(end));
    }
    return l;
}

// The flexible length and its connections, condensed on the external dofs.
class ExactConnections
{
public:
    // `indefinite`: with an axial force (feature 008c) the internal dofs may
    // be indefinite; they are solved by LU and their negative eigenvalues
    // counted (design 008c §5.4).
    ExactConnections(const Layout& layout, const StateBarMatrix& k, const StateBarVector& f,
                     bool indefinite = false)
        : m_layout(layout)
        , m_indefinite(indefinite)
    {
        const int ne = layout.external;
        const int ni = layout.internal;
        m_kee = SystemMatrix::Zero(ne, ne);
        m_kei = SystemMatrix::Zero(ne, ni);
        m_kii = SystemMatrix::Zero(ni, ni);
        m_fe = SystemVector::Zero(ne);
        m_fi = SystemVector::Zero(ni);
        const int n = 2 * layout.dofs;
        for (int a = 0; a < n; ++a) {
            const auto sa = static_cast<std::size_t>(a);
            const int ia = layout.internalOf.at(sa);
            const int ea = ia < 0 ? layout.externalOf.at(sa) : -1;
            if (ia < 0 && ea < 0) {
                continue; // held at zero
            }
            for (int b = 0; b < n; ++b) {
                const auto sb = static_cast<std::size_t>(b);
                const int ib = layout.internalOf.at(sb);
                const int eb = ib < 0 ? layout.externalOf.at(sb) : -1;
                if (ib < 0 && eb < 0) {
                    continue;
                }
                const double value = k(a, b);
                if (ia < 0 && ib < 0) {
                    m_kee(ea, eb) += value;
                } else if (ia < 0) {
                    m_kei(ea, ib) += value;
                } else if (ib >= 0) {
                    m_kii(ia, ib) += value;
                }
            }
            (ia < 0 ? m_fe(ea) : m_fi(ia)) += f(a);
        }
        // The springs between the external dof and its internal one, and
        // the bimoment springs of the warping to the ground (design 008d §5.2).
        for (int a = 0; a < n; ++a) {
            const auto sa = static_cast<std::size_t>(a);
            const int i = layout.internalOf.at(sa);
            const int e = layout.externalOf.at(sa);
            const double s = layout.spring.at(sa);
            if (i >= 0 && e >= 0) {
                m_kee(e, e) += s;
                m_kii(i, i) += s;
                m_kei(e, i) -= s;
            } else if (i >= 0) {
                m_kii(i, i) += s;
            }
        }
        if (ni > 0 && m_indefinite) {
            m_lu.compute(m_kii);
            m_negative = negativeEigenvalues(m_kii);
        } else if (ni > 0) {
            m_ldlt.compute(m_kii);
        }
    }

    // The negative eigenvalues of the internal dofs (indefinite only).
    [[nodiscard]] int negative() const { return m_negative; }

    [[nodiscard]] bool stable() const
    {
        if (m_layout.internal == 0) {
            return true;
        }
        const auto d = m_ldlt.vectorD();
        const double largest =
            std::max(d.cwiseAbs().maxCoeff(), m_kii.diagonal().cwiseAbs().maxCoeff());
        return m_ldlt.info() == Eigen::Success && d.minCoeff() > kSingular * largest;
    }

    void condense(SystemMatrix& k, SystemVector& f) const
    {
        k = m_kee;
        f = m_fe;
        if (m_layout.internal == 0) {
            return;
        }
        const SystemMatrix x = solve(m_kei.transpose()).transpose();
        k.noalias() -= x * m_kei.transpose();
        f.noalias() -= x * m_fi;
    }

    // The flexible dofs from the external ones.
    [[nodiscard]] StateBarVector flexible(const SystemVector& external) const
    {
        const int n = 2 * m_layout.dofs;
        SystemVector internal = SystemVector::Zero(m_layout.internal);
        if (m_layout.internal > 0) {
            internal = solve(m_fi - m_kei.transpose() * external);
        }
        StateBarVector d = StateBarVector::Zero(n);
        for (int a = 0; a < n; ++a) {
            const auto sa = static_cast<std::size_t>(a);
            if (m_layout.internalOf.at(sa) >= 0) {
                d(a) = internal(m_layout.internalOf.at(sa));
            } else if (m_layout.externalOf.at(sa) >= 0) {
                d(a) = external(m_layout.externalOf.at(sa));
            }
        }
        return d;
    }

private:
    template <typename Rhs>
    [[nodiscard]] SystemMatrix solve(const Rhs& rhs) const
    {
        if (m_indefinite) {
            return m_lu.solve(rhs);
        }
        return m_ldlt.solve(rhs);
    }

    const Layout& m_layout;
    bool m_indefinite = false;
    int m_negative = 0;
    Eigen::PartialPivLU<SystemMatrix> m_lu;
    SystemMatrix m_kee;
    SystemMatrix m_kei;
    SystemMatrix m_kii;
    SystemVector m_fe;
    SystemVector m_fi;
    Eigen::LDLT<SystemMatrix> m_ldlt;
};

Eigen::Matrix3d cross(const Eigen::Vector3d& r)
{
    Eigen::Matrix3d m;
    m << 0.0, -r.z(), r.y(), r.z(), 0.0, -r.x(), -r.y(), r.x(), 0.0;
    return m;
}

// External local dofs from the element's nodal dofs (per node u, v, w, rx,
// ry, rz [, warp], or u, v, rz in the plane): the offsets and the rotation
// to the principal axes of each end; the warping passes as it is.
SystemMatrix nodesToExternal(const BeamData& beam, ElementKind kind, const Layout& layout)
{
    const bool planar = planarKind(kind);
    const int perNodeBase = planar ? 3 : 6;
    int columns = 0;
    std::array<int, 2> firstColumn{};
    for (std::size_t end = 0; end < 2; ++end) {
        firstColumn.at(end) = columns;
        columns += layout.endExternal.at(end);
    }
    SystemMatrix t = SystemMatrix::Zero(layout.external, columns);
    for (std::size_t end = 0; end < 2; ++end) {
        const Eigen::Matrix3d r = (end == 0 ? beam.axes : beam.endAxes).transpose();
        Eigen::Matrix<double, 6, 6> full = Eigen::Matrix<double, 6, 6>::Zero();
        full.topLeftCorner<3, 3>() = r;
        full.topRightCorner<3, 3>() = -r * cross(beam.offsets.at(end));
        full.bottomRightCorner<3, 3>() = r;
        const int row0 = layout.firstExternal.at(end);
        const int col0 = firstColumn.at(end);
        for (int i = 0; i < perNodeBase; ++i) {
            const int fi = planar ? kPlanarComponents.at(static_cast<std::size_t>(i)) : i;
            for (int j = 0; j < perNodeBase; ++j) {
                const int fj = planar ? kPlanarComponents.at(static_cast<std::size_t>(j)) : j;
                t(row0 + i, col0 + j) = full(fi, fj);
            }
        }
        if (layout.endExternal.at(end) > perNodeBase) {
            t(row0 + perNodeBase, col0 + perNodeBase) = 1.0; // the warping
        }
    }
    return t;
}

// Feature 008c (design 008c §5.3): a rigid offset turns with its node and
// carries the force F that the flexible length applies on its tip; the
// second-order part of its tip, theta x (theta x e) / 2, adds
// (F . e) I - (F e^T + e F^T) / 2 to the rotations of the node. F is the
// axial force of the reference state along the axis at that end.
void addOffsetGeometry(const BeamData& beam, ElementKind kind, double length,
                       Eigen::Ref<Eigen::MatrixXd> matrix)
{
    const bool planar = planarKind(kind);
    // The element's dofs: those of the first node (with its warping, when
    // continuous), then those of the second.
    const int firstNode = planar ? 3 : (beam.warpingContinuous[0] ? 7 : 6);
    for (std::size_t end = 0; end < 2; ++end) {
        const Eigen::Vector3d& e = beam.offsets.at(end);
        if (e.isZero()) {
            continue;
        }
        const Eigen::Vector3d axis = (end == 0 ? beam.axes : beam.endAxes).col(0);
        const double n = referenceOf(beam).axialAt(end == 0 ? 0.0 : length, length);
        const Eigen::Vector3d force = (end == 0 ? n : -n) * axis;
        const Eigen::Matrix3d g = force.dot(e) * Eigen::Matrix3d::Identity() -
                                  0.5 * (force * e.transpose() + e * force.transpose());
        const Eigen::Index first = end == 0 ? 0 : firstNode;
        if (planar) {
            matrix(first + 2, first + 2) += g(2, 2);
        } else {
            matrix.block(first + 3, first + 3, 3, 3) += g;
        }
    }
}

} // namespace

double exactLength(const BeamData& beam, const Eigen::Vector3d& x1, const Eigen::Vector3d& x2)
{
    return beam.arcLength > 0.0 ? beam.arcLength : flexibleLength(beam, x1, x2);
}

ExactBeamElement::ExactBeamElement(ElementKind kind, std::span<const BeamData> beams,
                                   std::span<const SpanLoads> loads, std::span<int> negativePivots,
                                   std::array<bool, 2> continuous)
    : m_kind(kind)
    , m_beams(beams)
    , m_loads(loads)
    , m_negativePivots(negativePivots)
    , m_continuous(continuous)
{}

DofMask ExactBeamElement::dofsAt(ElementType type, int localNode) const
{
    if (type == ElementType::Line3 && localNode == 2) {
        return 0; // the middle node of an arc only shapes it
    }
    const DofMask plane = mask(DofType::U) | mask(DofType::V) | mask(DofType::RZ);
    if (planarKind(m_kind)) {
        return plane;
    }
    auto dofs =
        static_cast<DofMask>(plane | mask(DofType::W) | mask(DofType::RX) | mask(DofType::RY));
    if (m_continuous.at(localNode == 0 ? 0 : 1)) {
        dofs = static_cast<DofMask>(dofs | mask(DofType::Warp));
    }
    return dofs;
}

Expected<void> ExactBeamElement::compute(const ElementNodes& nodes, ElementIndex element,
                                         Eigen::Ref<Eigen::MatrixXd> matrix,
                                         Eigen::Ref<Eigen::VectorXd> vector) const
{
    if (nodes.type != ElementType::Line2 && nodes.type != ElementType::Line3) {
        return makeError("An exact beam element must be a 2- or 3-node line.");
    }
    const auto index = static_cast<std::size_t>(element);
    const BeamData& beam = m_beams[index];
    const double length = exactLength(beam, nodes.x[0], nodes.x[1]);
    if (!(length > 0.0)) {
        return makeError("The bar has zero length.");
    }
    const StateBarMatrices bar = stateBarMatrices(beam, length, m_loads[index], planarKind(m_kind));
    const Layout layout = layoutOf(beam, m_kind);
    const bool second = referenceOf(beam).active();
    const ExactConnections connections(layout, bar.stiffness, bar.loads, second);
    SystemMatrix k;
    SystemVector f;
    connections.condense(k, f);
    const SystemMatrix t = nodesToExternal(beam, m_kind, layout);
    matrix = t.transpose() * k * t;
    vector = t.transpose() * f;
    if (second) {
        addOffsetGeometry(beam, m_kind, length, matrix);
    }
    if (!m_negativePivots.empty()) {
        m_negativePivots[index] = bar.negativePivots + connections.negative();
    }
    return {};
}

Expected<void> ExactBeamElement::mass(const ElementNodes& nodes, ElementIndex element,
                                      MassKind kind, Eigen::Ref<Eigen::MatrixXd> matrix) const
{
    if (nodes.type != ElementType::Line2 && nodes.type != ElementType::Line3) {
        return makeError("An exact beam element must be a 2- or 3-node line.");
    }
    const BeamData& beam = m_beams[static_cast<std::size_t>(element)];
    const double length = exactLength(beam, nodes.x[0], nodes.x[1]);
    if (!(length > 0.0)) {
        return makeError("The bar has zero length.");
    }
    const bool planar = planarKind(m_kind);
    const Layout layout = layoutOf(beam, m_kind);
    if (kind == MassKind::Lumped) {
        // The dofs of the element: those of the first node, then the second.
        const int base = planar ? 3 : 6;
        matrix.setZero();
        for (std::size_t end = 0; end < 2; ++end) {
            const detail::Matrix6 m = detail::lumpedNodeMass(
                beam.mass, length, end == 0 ? beam.axes : beam.endAxes, beam.offsets.at(end));
            const int first = layout.firstExternal.at(end);
            for (int i = 0; i < base; ++i) {
                const int fi = planar ? kPlanarComponents.at(static_cast<std::size_t>(i)) : i;
                for (int j = 0; j < base; ++j) {
                    const int fj = planar ? kPlanarComponents.at(static_cast<std::size_t>(j)) : j;
                    matrix(first + i, first + j) = m(fi, fj);
                }
            }
            if (beam.warpingContinuous.at(end) && layout.endExternal.at(end) > base) {
                // The warping dof of the node: half the length, and the half
                // of the other end when that one warps without a dof.
                const std::size_t other = 1 - end;
                const bool alone =
                    !beam.warpingContinuous.at(other) && beam.warpingSprings.at(other) != kRigid;
                matrix(first + base, first + base) =
                    beam.mass.warping * length * (alone ? 1.0 : 0.5);
            }
        }
        return {};
    }
    // M = S^T Mf S: S gives the dofs of the flexible length, unloaded.
    const StateBarMass bar = stateBarMass(beam, length, planar);
    const ExactConnections connections(layout, bar.stiffness,
                                       StateBarVector::Zero(2 * Eigen::Index{layout.dofs}));
    const SystemMatrix t = nodesToExternal(beam, m_kind, layout);
    SystemMatrix s(2 * Eigen::Index{layout.dofs}, t.cols());
    for (Eigen::Index j = 0; j < t.cols(); ++j) {
        s.col(j) = connections.flexible(t.col(j));
    }
    const SystemMatrix m = s.transpose() * bar.mass * s;
    matrix = (m + m.transpose()) / 2.0;
    return {};
}

StateBarVector exactBeamEnds(const BeamData& beam, ElementKind kind, const SpanLoads& loads,
                             const Eigen::Vector3d& x1, const Eigen::Vector3d& x2,
                             std::span<const double> nodeValues, StateBarVector* endLoads)
{
    const double length = exactLength(beam, x1, x2);
    const StateBarMatrices bar = stateBarMatrices(beam, length, loads, planarKind(kind));
    const Layout layout = layoutOf(beam, kind);
    const ExactConnections connections(layout, bar.stiffness, bar.loads,
                                       referenceOf(beam).active());
    const SystemMatrix t = nodesToExternal(beam, kind, layout);
    SystemVector values(t.cols());
    for (Eigen::Index i = 0; i < t.cols(); ++i) {
        values(i) = nodeValues[static_cast<std::size_t>(i)];
    }
    StateBarVector ends = connections.flexible(t * values);
    if (endLoads != nullptr) {
        *endLoads = bar.stiffness * ends - bar.loads;
    }
    return ends;
}

StateBarVector exactEndLoads(const BeamData& beam, double length, const SpanLoads& loads,
                             bool planar, const StateBarVector& ends)
{
    const StateBarMatrices bar = stateBarMatrices(beam, length, loads, planar);
    return bar.stiffness * ends - bar.loads;
}

std::optional<ExactInternalMode> exactInternalMode(const BeamData& beam, ElementKind kind,
                                                   const Eigen::Vector3d& x1,
                                                   const Eigen::Vector3d& x2,
                                                   const SpanLoads& loads)
{
    const bool planar = planarKind(kind);
    const double length = exactLength(beam, x1, x2);
    const std::vector<StateBarMatrix> parts = partStiffnesses(beam, length, planar, loads);
    const Layout layout = layoutOf(beam, kind);
    const Eigen::Index d = layout.dofs;
    const auto count = static_cast<Eigen::Index>(parts.size());
    // The chain of the flexible bar: its start, the junctions, its end.
    const Eigen::Index total = (count + 1) * d;
    Eigen::MatrixXd k = Eigen::MatrixXd::Zero(total, total);
    for (Eigen::Index i = 0; i < count; ++i) {
        k.block(i * d, i * d, 2 * d, 2 * d) += parts[static_cast<std::size_t>(i)];
    }
    // The unknowns: the junctions and the ends tied to internal dofs (a
    // release, or a spring to the held node).
    std::vector<Eigen::Index> unknown;
    for (Eigen::Index end = 0; end < 2; ++end) {
        for (Eigen::Index c = 0; c < d; ++c) {
            const auto j = static_cast<std::size_t>(end * d + c);
            const Eigen::Index chain = end == 0 ? c : count * d + c;
            if (layout.internalOf.at(j) >= 0) {
                unknown.push_back(chain);
                if (layout.externalOf.at(j) >= 0) {
                    k(chain, chain) += layout.spring.at(j);
                }
            }
        }
    }
    for (Eigen::Index i = d; i < count * d; ++i) {
        unknown.push_back(i);
    }
    if (unknown.empty()) {
        return std::nullopt;
    }
    const auto n = static_cast<Eigen::Index>(unknown.size());
    Eigen::MatrixXd kuu(n, n);
    for (Eigen::Index a = 0; a < n; ++a) {
        for (Eigen::Index b = 0; b < n; ++b) {
            kuu(a, b) =
                k(unknown[static_cast<std::size_t>(a)], unknown[static_cast<std::size_t>(b)]);
        }
    }
    // The singular direction: the eigenvalue nearest zero.
    const Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd> eigen((kuu + kuu.transpose()) / 2.0);
    Eigen::Index nearest = 0;
    eigen.eigenvalues().cwiseAbs().minCoeff(&nearest);
    Eigen::VectorXd chain = Eigen::VectorXd::Zero(total);
    for (Eigen::Index a = 0; a < n; ++a) {
        chain(unknown[static_cast<std::size_t>(a)]) = eigen.eigenvectors()(a, nearest);
    }
    ExactInternalMode mode;
    mode.ends = StateBarVector(2 * d);
    mode.ends.head(d) = chain.head(d);
    mode.ends.tail(d) = chain.tail(d);
    mode.junctions.assign(chain.data() + d, chain.data() + count * d);
    return mode;
}

bool hasStableExactConnections(const BeamData& beam, ElementKind kind, double length)
{
    const StateBarMatrices bar = stateBarMatrices(beam, length, SpanLoads{}, planarKind(kind));
    const Layout layout = layoutOf(beam, kind);
    const ExactConnections connections(layout, bar.stiffness, bar.loads);
    return connections.stable();
}

} // namespace fem::core
