#include "detail/solid_ties.hpp"

#include "detail/solid_locator.hpp"

#include <fem/core/element_type.hpp>
#include <fem/core/shape_functions.hpp>

#include <Eigen/Eigenvalues>
#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <limits>
#include <map>
#include <memory>
#include <utility>

namespace fem::core::detail {

namespace {

// Design 036 §4.1: a node on or in a 3D element: this part of its size.
constexpr double kReach = 1e-3;
// A direction in which the points spread less than this part of the most.
constexpr double kFlat = 0.05;
// Without a footprint in the solid: points this part of the element away.
constexpr double kAround = 0.25;
constexpr double kNothing = 1e-14;
constexpr int kMaxStations = 6;
constexpr int kEdgeStations = 3;
constexpr std::size_t kLooked = 200; // nodes, for the distance in an error

struct FootPoint
{
    Eigen::Vector3d position = Eigen::Vector3d::Zero();
    double weight = 0.0;
};

// A point of the footprint, moved into the solid.
struct Sample
{
    SolidPoint at;
    double weight = 0.0;
};

// How the samples spread about their centre.
struct Spread
{
    Eigen::Vector3d centre = Eigen::Vector3d::Zero();
    Eigen::Matrix3d directions = Eigen::Matrix3d::Identity(); // the widest first
    Eigen::Vector3d squares = Eigen::Vector3d::Zero();        // the variances along them
    int rank = 0;
};

int stationCount(double size, double element, int most)
{
    return std::clamp(1 + static_cast<int>(std::ceil(std::min(size / element, 100.0))), 2, most);
}

// `count` equal parts of [-size/2, size/2], at the points that keep the
// second moment of the segment.
std::vector<double> stations(double size, int count)
{
    const double n = count;
    const double scale = size / std::sqrt(1.0 - 1.0 / (n * n));
    std::vector<double> out;
    out.reserve(static_cast<std::size_t>(count));
    for (int i = 0; i < count; ++i) {
        out.push_back(((i + 0.5) / n - 0.5) * scale);
    }
    return out;
}

Eigen::Matrix3d crossOf(const Eigen::Vector3d& a)
{
    Eigen::Matrix3d m;
    m << 0.0, -a.z(), a.y(), a.z(), 0.0, -a.x(), -a.y(), a.x(), 0.0;
    return m;
}

std::string lengthText(double value)
{
    std::array<char, 32> text{};
    std::snprintf(text.data(), text.size(), "%.4g", value);
    return text.data();
}

double totalOf(const std::vector<Sample>& samples)
{
    double total = 0.0;
    for (const Sample& s : samples) {
        total += s.weight;
    }
    return total;
}

Spread spreadOf(const std::vector<Sample>& samples)
{
    Spread spread;
    const double total = totalOf(samples);
    if (!(total > 0.0)) {
        return spread;
    }
    for (const Sample& s : samples) {
        spread.centre += s.weight / total * s.at.position;
    }
    Eigen::Matrix3d c = Eigen::Matrix3d::Zero();
    for (const Sample& s : samples) {
        const Eigen::Vector3d d = s.at.position - spread.centre;
        c += s.weight / total * d * d.transpose();
    }
    const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eigen(c);
    spread.squares = eigen.eigenvalues().reverse();
    spread.directions = eigen.eigenvectors().rowwise().reverse();
    const double widest = spread.squares(0);
    for (int k = 0; k < 3; ++k) {
        if (widest > 0.0 && spread.squares(k) > kFlat * kFlat * widest) {
            ++spread.rank;
        }
    }
    return spread;
}

class Ties
{
public:
    Ties(const Model& model, const ValidationTables& tables)
        : m_model(model)
        , m_mesh(*model.mesh)
        , m_tables(tables)
    {}

    SolidTies run()
    {
        findMembers();
        std::vector<ElementIndex> solids;
        const auto nodes = static_cast<std::size_t>(m_mesh.nodeCount());
        m_solidNode.assign(nodes, 0);
        for (ElementIndex e = 0; e < m_mesh.elementCount(); ++e) {
            if (m_tables.solidOwner[static_cast<std::size_t>(e)] != kNoAssignment) {
                solids.push_back(e);
                for (const NodeIndex node : m_mesh.elementNodes(e)) {
                    m_solidNode[static_cast<std::size_t>(node)] = 1;
                }
            }
        }
        double reach = 0.0;
        for (const SolidConnection& connection : m_model.solidConnections) {
            reach = std::max(reach, connection.reach);
        }
        m_locator = std::make_unique<SolidLocator>(m_mesh, std::move(solids), reach);
        m_done.assign(nodes, 0);
        // The named ones first, the rigid before the hinges.
        pass(false, ConnectionKind::Rigid);
        pass(false, ConnectionKind::Hinge);
        pass(true, ConnectionKind::Rigid);
        pass(true, ConnectionKind::Hinge);
        std::ranges::stable_sort(m_out.ties, {}, [](const NodeTie& tie) { return tie.node; });
        m_out.joined = std::move(m_done);
        return std::move(m_out);
    }

private:
    void pass(bool all, ConnectionKind kind)
    {
        for (std::size_t i = 0; i < m_model.solidConnections.size(); ++i) {
            const SolidConnection& connection = m_model.solidConnections[i];
            if (connection.all == all && connection.kind == kind) {
                connect(static_cast<int>(i), connection);
            }
        }
    }

    // The active bars and shells at each node.
    void findMembers()
    {
        m_members.assign(static_cast<std::size_t>(m_mesh.nodeCount()), {});
        for (ElementIndex e = 0; e < m_mesh.elementCount(); ++e) {
            const auto i = static_cast<std::size_t>(e);
            if (m_tables.inactive[i] != 0 ||
                (m_tables.owner[i] == kNoAssignment && m_tables.shellOwner[i] == kNoAssignment)) {
                continue;
            }
            const auto nodes = m_mesh.elementNodes(e);
            for (std::size_t k = 0; k < nodes.size(); ++k) {
                if (k == 2 && isArc(i)) {
                    continue; // the middle node of an arc only shapes it
                }
                m_members[static_cast<std::size_t>(nodes[k])].push_back(e);
            }
        }
    }

    [[nodiscard]] bool isArc(std::size_t e) const
    {
        const int owner = m_tables.owner[e];
        return owner != kNoAssignment &&
               m_model.assignments[static_cast<std::size_t>(owner)].curved ==
                   CurvedFormulation::Arc;
    }

    void fail(int item, std::string message)
    {
        m_out.errors.push_back(std::move(message));
        m_out.errorItems.push_back(item);
    }

    void connect(int item, const SolidConnection& connection)
    {
        std::vector<NodeIndex> nodes;
        if (connection.all) {
            for (NodeIndex node = 0; node < m_mesh.nodeCount(); ++node) {
                nodes.push_back(node);
            }
        } else {
            nodes = resolve(m_mesh, connection.nodes).value_or(std::vector<NodeIndex>{});
        }
        std::erase_if(nodes, [this](NodeIndex node) {
            return m_members[static_cast<std::size_t>(node)].empty();
        });
        if (nodes.empty()) {
            fail(item, connection.all ? "the model has no bars or shells."
                                      : "its targets have no nodes of bars or shells.");
            return;
        }
        bool touches = false;
        for (const NodeIndex node : nodes) {
            const auto n = static_cast<std::size_t>(node);
            const bool shared = m_solidNode[n] != 0;
            const auto at = m_locator->closest(m_mesh.nodeCoordinates(node));
            if (!at) {
                continue;
            }
            const double reach = connection.reach > 0.0 ? connection.reach : kReach * at->size;
            if (!shared && at->distance > reach) {
                continue;
            }
            touches = true;
            if (m_done[n] != 0) {
                continue;
            }
            m_done[n] = 1;
            if (!tie(node, *at, shared, connection.kind)) {
                fail(item, "the node " + std::to_string(m_mesh.nodeId(node)) +
                               " only touches the 3D elements at a point.");
            }
        }
        if (!touches) {
            fail(item,
                 "no node of its bars and shells touches the 3D elements" + nearest(nodes) + ".");
        }
    }

    // How far the nearest node is, among some of `nodes`.
    [[nodiscard]] std::string nearest(const std::vector<NodeIndex>& nodes) const
    {
        double least = std::numeric_limits<double>::infinity();
        NodeIndex which = 0;
        const std::size_t step = std::max<std::size_t>(1, nodes.size() / kLooked);
        for (std::size_t i = 0; i < nodes.size(); i += step) {
            const auto at = m_locator->closestAnywhere(m_mesh.nodeCoordinates(nodes[i]));
            if (at && at->distance < least) {
                least = at->distance;
                which = nodes[i];
            }
        }
        if (!std::isfinite(least)) {
            return {};
        }
        return ": the nearest, the node " + std::to_string(m_mesh.nodeId(which)) + ", is " +
               lengthText(least) + " away; a larger reach would join it";
    }

    // The section of a bar at the node.
    void barFootprint(ElementIndex element, NodeIndex node, double size,
                      std::vector<FootPoint>& out) const
    {
        const auto e = static_cast<std::size_t>(element);
        const Assignment& assignment =
            m_model.assignments[static_cast<std::size_t>(m_tables.owner[e])];
        const Section* section = m_model.findSection(assignment.section);
        const auto ids = m_mesh.elementNodes(element);
        const double area = section != nullptr ? sectionArea(*section) : 0.0;
        double sideY = std::sqrt(area);
        double sideZ = sideY;
        Eigen::Vector3d y;
        Eigen::Vector3d z;
        if (isBeam(assignment.kind)) {
            const auto setup = beamSetup(m_model, element, m_tables);
            if (!setup) {
                return;
            }
            // The rectangle with the radii of gyration of the section.
            const BeamData& beam = setup->data;
            const Eigen::Matrix3d& axes =
                ids[1] == node && beam.arcLength > 0.0 ? beam.endAxes : beam.axes;
            y = axes.col(1);
            z = axes.col(2);
            sideY = std::sqrt(12.0 * beam.bendingZ / beam.axial);
            sideZ = std::sqrt(12.0 * beam.bendingY / beam.axial);
        } else {
            const Eigen::Vector3d x =
                (m_mesh.nodeCoordinates(ids[1]) - m_mesh.nodeCoordinates(ids[0])).normalized();
            y = x.unitOrthogonal();
            z = x.cross(y);
        }
        if (!(sideY > 0.0) || !(sideZ > 0.0)) {
            return;
        }
        const auto alongY = stations(sideY, stationCount(sideY, size, kMaxStations));
        const auto alongZ = stations(sideZ, stationCount(sideZ, size, kMaxStations));
        const double weight = area / static_cast<double>(alongY.size() * alongZ.size());
        for (const double a : alongY) {
            for (const double b : alongZ) {
                out.push_back(
                    {.position = m_mesh.nodeCoordinates(node) + a * y + b * z, .weight = weight});
            }
        }
    }

    // The thickness of a shell, over half of the element from the node.
    void shellFootprint(ElementIndex element, NodeIndex node, double size,
                        std::vector<FootPoint>& out) const
    {
        const auto e = static_cast<std::size_t>(element);
        const double thickness =
            m_model.shellAssignments[static_cast<std::size_t>(m_tables.shellOwner[e])].thickness;
        const auto ids = m_mesh.elementNodes(element);
        const std::size_t count = ids.size();
        const auto at = static_cast<std::size_t>(std::ranges::find(ids, node) - ids.begin());
        const Eigen::Vector3d x = m_mesh.nodeCoordinates(node);
        const Eigen::Vector3d a = m_mesh.nodeCoordinates(ids[(at + 1) % count]) - x;
        const Eigen::Vector3d b = m_mesh.nodeCoordinates(ids[(at + count - 1) % count]) - x;
        const Eigen::Vector3d square = a.cross(b);
        const Eigen::Vector3d normal = square.normalized();
        const auto through = stations(thickness, stationCount(thickness, size, kMaxStations));
        const int na = stationCount(a.norm() / 2.0, size, kEdgeStations);
        const int nb = stationCount(b.norm() / 2.0, size, kEdgeStations);
        const double weight = thickness * square.norm() /
                              (static_cast<double>(through.size()) * (na + 1.0) * (nb + 1.0));
        // From the lines of the sides on: a shell that stands on the solid
        // only has those of its edge there.
        for (int i = 0; i <= na; ++i) {
            for (int j = 0; j <= nb; ++j) {
                const Eigen::Vector3d middle = x + 0.5 * i / na * a + 0.5 * j / nb * b;
                for (const double c : through) {
                    out.push_back({.position = middle + c * normal, .weight = weight});
                }
            }
        }
    }

    // Ties the dofs of the node; false when the solid gives no rotation.
    bool tie(NodeIndex node, const SolidPoint& at, bool shared, ConnectionKind kind)
    {
        const auto n = static_cast<std::size_t>(node);
        constexpr DofMask kRotations = mask(DofType::RX) | mask(DofType::RY) | mask(DofType::RZ);
        const bool turns =
            kind == ConnectionKind::Rigid && (m_tables.nodeDofs[n] & kRotations) != 0;
        if (shared && !turns) {
            return true; // the node itself joins them
        }
        std::vector<FootPoint> footprint;
        for (const ElementIndex member : m_members[n]) {
            if (m_tables.shellOwner[static_cast<std::size_t>(member)] != kNoAssignment) {
                shellFootprint(member, node, at.size, footprint);
            } else {
                barFootprint(member, node, at.size, footprint);
            }
        }
        std::vector<Sample> samples;
        for (const FootPoint& point : footprint) {
            const auto found = m_locator->closest(point.position);
            if (found &&
                found->distance <= std::max(SolidLocator::kNear * found->size, at.distance)) {
                samples.push_back({.at = *found, .weight = point.weight});
            }
        }
        Spread spread = spreadOf(samples);
        if (spread.rank < 2) {
            // Too little of the section in the solid: what is around the node.
            samples.clear();
            for (int k = 0; k < 6; ++k) {
                Eigen::Vector3d p = m_mesh.nodeCoordinates(node);
                p(k / 2) += (k % 2 == 0 ? 1.0 : -1.0) * kAround * at.size;
                samples.push_back({.at = m_locator->closest(p).value_or(at), .weight = 1.0});
            }
            spread = spreadOf(samples);
            if (spread.rank < 2) {
                return false;
            }
        }
        fit(node, samples, spread, shared, turns);
        return true;
    }

    // The least squares fit of design 036 §4.3.
    void fit(NodeIndex node, const std::vector<Sample>& samples, const Spread& spread, bool shared,
             bool turns)
    {
        const double total = totalOf(samples);
        const Eigen::Matrix3d& d = spread.directions;
        const Eigen::Vector3d normal = d.col(0).cross(d.col(1));
        const Eigen::Vector3d from = m_mesh.nodeCoordinates(node) - spread.centre;
        Eigen::Vector3d outside = from;
        for (int k = 0; k < spread.rank; ++k) {
            outside -= from.dot(d.col(k)) * d.col(k);
        }
        // Per node of the solid: what its motion gives to the translation and
        // to the rotation of `node`.
        struct Parts
        {
            Eigen::Matrix3d translation = Eigen::Matrix3d::Zero();
            Eigen::Matrix3d rotation = Eigen::Matrix3d::Zero();
        };
        std::map<NodeIndex, Parts> parts;
        ShapeValues shape;
        for (const Sample& s : samples) {
            const double weight = s.weight / total;
            const Eigen::Vector3d r = s.at.position - spread.centre;
            double direct = weight;
            Eigen::Matrix3d rotation = Eigen::Matrix3d::Zero();
            for (int k = 0; k < spread.rank; ++k) {
                // The part of this point in the derivative along d_k.
                const double slope = weight * r.dot(d.col(k)) / spread.squares(k);
                direct += from.dot(d.col(k)) * slope;
                if (spread.rank == 3) {
                    rotation += 0.5 * slope * crossOf(d.col(k));
                } else {
                    rotation += slope * d.col(k).cross(normal) * normal.transpose();
                    rotation += 0.5 * slope * normal * normal.cross(d.col(k)).transpose();
                }
            }
            const Eigen::Matrix3d translation =
                direct * Eigen::Matrix3d::Identity() - crossOf(outside) * rotation;
            evaluateShape(m_mesh.elementType(s.at.element), s.at.xi, shape);
            const auto ids = m_mesh.elementNodes(s.at.element);
            for (std::size_t i = 0; i < ids.size(); ++i) {
                Parts& part = parts[ids[i]];
                part.translation += shape.n.at(i) * translation;
                part.rotation += shape.n.at(i) * rotation;
            }
        }
        const DofMask dofs = m_tables.nodeDofs[static_cast<std::size_t>(node)];
        const double size = std::sqrt(spread.squares(0)); // rotations are per length
        for (int k = 0; k < 6; ++k) {
            const auto type = static_cast<DofType>(k);
            const bool rotation = k >= 3;
            if ((dofs & mask(type)) == 0 || (rotation ? !turns : shared)) {
                continue;
            }
            NodeTie tie{.node = node, .dof = type, .terms = {}};
            for (const auto& [solidNode, part] : parts) {
                for (int j = 0; j < 3; ++j) {
                    const double factor =
                        rotation ? part.rotation(k - 3, j) : part.translation(k, j);
                    if (std::abs(factor) * (rotation ? size : 1.0) > kNothing) {
                        tie.terms.push_back(
                            {.node = solidNode, .dof = static_cast<DofType>(j), .factor = factor});
                    }
                }
            }
            m_out.ties.push_back(std::move(tie));
        }
    }

    const Model& m_model;
    const Mesh& m_mesh;
    const ValidationTables& m_tables;
    std::unique_ptr<SolidLocator> m_locator;          // set by run(), before the ties
    std::vector<std::vector<ElementIndex>> m_members; // per node
    std::vector<std::uint8_t> m_solidNode;            // per node
    std::vector<std::uint8_t> m_done;                 // per node
    SolidTies m_out;
};

} // namespace

SolidTies solidTies(const Model& model, const ValidationTables& tables)
{
    return Ties(model, tables).run();
}

} // namespace fem::core::detail
