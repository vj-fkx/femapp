#include "detail/solid_locator.hpp"

#include <fem/core/element_type.hpp>
#include <fem/core/shape_functions.hpp>

#include <Eigen/LU>
#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>
#include <utility>

namespace fem::core::detail {

namespace {

constexpr int kIterations = 30;
constexpr double kConverged = 1e-13; // in the reference element
constexpr double kInside = 1e-9;     // of the size: on the element
constexpr int kDescent = 200;
constexpr double kDescended = 1e-9;
constexpr double kSame = 1e-10; // of the size: equal distances
constexpr int kMaxCells = 128;  // per direction

// The closest point of the reference element (Gmsh's).
Eigen::Vector3d intoReference(ElementFamily family, Eigen::Vector3d p)
{
    switch (family) {
    case ElementFamily::Tetrahedron:
        // Onto the simplex: the negative parts to zero, the excess shared by
        // the positive ones.
        for (int pass = 0; pass < 4; ++pass) {
            p = p.cwiseMax(0.0);
            const double over = p.sum() - 1.0;
            if (over <= 0.0) {
                break;
            }
            const auto positive = static_cast<double>((p.array() > 0.0).count());
            for (int k = 0; k < 3; ++k) {
                if (p(k) > 0.0) {
                    p(k) -= over / positive;
                }
            }
        }
        return p.cwiseMax(0.0);
    case ElementFamily::Wedge:
        p.x() = std::max(p.x(), 0.0);
        p.y() = std::max(p.y(), 0.0);
        if (const double over = p.x() + p.y() - 1.0; over > 0.0) {
            p.x() = std::clamp(p.x() - over / 2.0, 0.0, 1.0);
            p.y() = 1.0 - p.x();
        }
        p.z() = std::clamp(p.z(), -1.0, 1.0);
        return p;
    case ElementFamily::Pyramid: {
        p.z() = std::clamp(p.z(), 0.0, 1.0);
        const double half = 1.0 - p.z();
        p.x() = std::clamp(p.x(), -half, half);
        p.y() = std::clamp(p.y(), -half, half);
        return p;
    }
    default:
        return p.cwiseMax(-1.0).cwiseMin(1.0);
    }
}

Eigen::Vector3d centreOf(ElementFamily family)
{
    switch (family) {
    case ElementFamily::Tetrahedron:
        return Eigen::Vector3d::Constant(0.25);
    case ElementFamily::Wedge:
        return {1.0 / 3.0, 1.0 / 3.0, 0.0};
    case ElementFamily::Pyramid:
        return {0.0, 0.0, 0.25};
    default:
        return Eigen::Vector3d::Zero();
    }
}

} // namespace

namespace {

struct Mapped
{
    Eigen::Vector3d at = Eigen::Vector3d::Zero();
    Eigen::Matrix3d jacobian = Eigen::Matrix3d::Zero(); // dx/dxi
};

Mapped mapped(const ElementNodes& nodes, const Eigen::Vector3d& p)
{
    Mapped m;
    ShapeValues shape;
    evaluateShape(nodes.type, {p.x(), p.y(), p.z()}, shape);
    for (int i = 0; i < nodes.count; ++i) {
        const auto k = static_cast<std::size_t>(i);
        m.at += shape.n.at(k) * nodes.x.at(k);
        for (int d = 0; d < 3; ++d) {
            m.jacobian.col(d) += shape.dn.at(k).at(static_cast<std::size_t>(d)) * nodes.x.at(k);
        }
    }
    return m;
}

} // namespace

SolidPoint closestIn(const ElementNodes& nodes, const Eigen::Vector3d& x)
{
    const ElementFamily family = elementTypeInfo(nodes.type).family;
    Eigen::Vector3d low = nodes.x[0];
    Eigen::Vector3d high = nodes.x[0];
    for (int i = 1; i < nodes.count; ++i) {
        low = low.cwiseMin(nodes.x.at(static_cast<std::size_t>(i)));
        high = high.cwiseMax(nodes.x.at(static_cast<std::size_t>(i)));
    }
    SolidPoint best;
    best.size = (high - low).norm() / std::numbers::sqrt3;
    best.distance = std::numeric_limits<double>::infinity();
    const auto look = [&](const Eigen::Vector3d& p) {
        const Mapped m = mapped(nodes, p);
        if (const double distance = (x - m.at).norm(); distance < best.distance) {
            best.xi = {p.x(), p.y(), p.z()};
            best.position = m.at;
            best.distance = distance;
        }
        return m;
    };
    // Newton, which finds the points inside.
    Eigen::Vector3d p = centreOf(family);
    for (int iteration = 0; iteration < kIterations; ++iteration) {
        const Mapped m = look(p);
        const Eigen::FullPivLU<Eigen::Matrix3d> lu(m.jacobian);
        if (!lu.isInvertible()) {
            break; // the apex of a pyramid
        }
        const Eigen::Vector3d next = intoReference(family, p + lu.solve(x - m.at));
        const double moved = (next - p).cwiseAbs().maxCoeff();
        p = next;
        if (moved < kConverged) {
            break;
        }
    }
    // Outside, on a skewed element, it slides along the element: descend to
    // the closest point of the border.
    p = Eigen::Vector3d(best.xi[0], best.xi[1], best.xi[2]);
    for (int step = 0; best.distance > kInside * best.size && step < kDescent; ++step) {
        const Mapped m = look(p);
        const Eigen::Vector3d next = intoReference(family, p + m.jacobian.transpose() * (x - m.at) /
                                                                   m.jacobian.squaredNorm());
        const double moved = (next - p).cwiseAbs().maxCoeff();
        p = next;
        if (moved < kDescended) {
            break;
        }
    }
    return best;
}

double SolidLocator::Box::distance(const Eigen::Vector3d& x) const
{
    return (min - x).cwiseMax(x - max).cwiseMax(0.0).norm();
}

SolidLocator::SolidLocator(const Mesh& mesh, std::vector<ElementIndex> elements, double reach)
    : m_mesh(mesh)
    , m_elements(std::move(elements))
{
    std::ranges::sort(m_elements);
    m_boxes.reserve(m_elements.size());
    constexpr double kHuge = std::numeric_limits<double>::max();
    m_whole = {.min = Eigen::Vector3d::Constant(kHuge), .max = Eigen::Vector3d::Constant(-kHuge)};
    for (const ElementIndex element : m_elements) {
        Box box{.min = Eigen::Vector3d::Constant(kHuge), .max = Eigen::Vector3d::Constant(-kHuge)};
        for (const NodeIndex node : mesh.elementNodes(element)) {
            box.min = box.min.cwiseMin(mesh.nodeCoordinates(node));
            box.max = box.max.cwiseMax(mesh.nodeCoordinates(node));
        }
        const double size = (box.max - box.min).norm() / std::numbers::sqrt3;
        // A curved face may bulge past its nodes: twice the margin.
        const Eigen::Vector3d margin =
            Eigen::Vector3d::Constant(std::max(reach, 2.0 * kNear * size));
        box.min -= margin;
        box.max += margin;
        m_whole.min = m_whole.min.cwiseMin(box.min);
        m_whole.max = m_whole.max.cwiseMax(box.max);
        m_boxes.push_back(box);
    }
    if (m_elements.empty()) {
        m_whole = {};
        m_first.assign(2, 0);
        return;
    }
    // About one element per cell.
    const Eigen::Vector3d extent = m_whole.max - m_whole.min;
    const double cell = std::cbrt(extent.prod() / static_cast<double>(m_elements.size()));
    for (int k = 0; k < 3; ++k) {
        m_cells.at(static_cast<std::size_t>(k)) =
            std::clamp(static_cast<int>(std::min(extent(k) / cell, static_cast<double>(kMaxCells))),
                       1, kMaxCells);
        m_cellSize(k) = extent(k) / m_cells.at(static_cast<std::size_t>(k));
    }
    const auto forCells = [this](const Box& box, const auto& visit) {
        const auto low = cellOf(box.min);
        const auto high = cellOf(box.max);
        for (int i = low[0]; i <= high[0]; ++i) {
            for (int j = low[1]; j <= high[1]; ++j) {
                for (int k = low[2]; k <= high[2]; ++k) {
                    visit(indexOf(i, j, k));
                }
            }
        }
    };
    m_first.assign(indexOf(m_cells[0] - 1, m_cells[1] - 1, m_cells[2] - 1) + 2, 0);
    for (const Box& box : m_boxes) {
        forCells(box, [this](std::size_t c) { ++m_first[c + 1]; });
    }
    for (std::size_t c = 1; c < m_first.size(); ++c) {
        m_first[c] += m_first[c - 1];
    }
    m_items.resize(m_first.back());
    std::vector<std::size_t> next(m_first.begin(), m_first.end() - 1);
    for (std::size_t e = 0; e < m_boxes.size(); ++e) {
        forCells(m_boxes[e], [&](std::size_t c) { m_items[next[c]++] = e; });
    }
}

std::array<int, 3> SolidLocator::cellOf(const Eigen::Vector3d& x) const
{
    std::array<int, 3> cell{};
    for (int k = 0; k < 3; ++k) {
        const int count = m_cells.at(static_cast<std::size_t>(k));
        const double at = (x(k) - m_whole.min(k)) / m_cellSize(k);
        cell.at(static_cast<std::size_t>(k)) =
            static_cast<int>(std::clamp(at, 0.0, static_cast<double>(count - 1)));
    }
    return cell;
}

std::size_t SolidLocator::indexOf(int i, int j, int k) const
{
    return (static_cast<std::size_t>(i) * static_cast<std::size_t>(m_cells[1]) +
            static_cast<std::size_t>(j)) *
               static_cast<std::size_t>(m_cells[2]) +
           static_cast<std::size_t>(k);
}

void SolidLocator::look(std::size_t at, const Eigen::Vector3d& x,
                        std::optional<SolidPoint>& best) const
{
    const ElementIndex element = m_elements[at];
    ElementNodes nodes;
    nodes.type = m_mesh.elementType(element);
    const auto ids = m_mesh.elementNodes(element);
    nodes.count = static_cast<int>(ids.size());
    for (std::size_t k = 0; k < ids.size(); ++k) {
        nodes.x.at(k) = m_mesh.nodeCoordinates(ids[k]);
    }
    SolidPoint point = closestIn(nodes, x);
    point.element = element;
    if (!best || point.distance < best->distance - kSame * point.size) {
        best = point;
    }
}

std::optional<SolidPoint> SolidLocator::closest(const Eigen::Vector3d& x) const
{
    std::optional<SolidPoint> best;
    if (m_elements.empty() || m_whole.distance(x) > 0.0) {
        return best;
    }
    const auto cell = cellOf(x);
    const std::size_t c = indexOf(cell[0], cell[1], cell[2]);
    for (std::size_t i = m_first[c]; i < m_first[c + 1]; ++i) {
        if (m_boxes[m_items[i]].distance(x) == 0.0) {
            look(m_items[i], x, best);
        }
    }
    return best;
}

std::optional<SolidPoint> SolidLocator::closestAnywhere(const Eigen::Vector3d& x) const
{
    std::optional<SolidPoint> best;
    for (std::size_t e = 0; e < m_boxes.size(); ++e) {
        if (!best || m_boxes[e].distance(x) < best->distance) {
            look(e, x, best);
        }
    }
    return best;
}

} // namespace fem::core::detail
