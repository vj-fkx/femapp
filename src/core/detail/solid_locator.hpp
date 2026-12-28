#pragma once

// Feature 036 (design 036 §4.1): where a point lies in the 3D elements.

#include <fem/core/isoparametric.hpp>
#include <fem/core/mesh.hpp>

#include <Eigen/Core>
#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

namespace fem::core::detail {

// The point of a 3D element closest to a given one (within rounding for the
// points inside; on a skewed element, near it for the others).
struct SolidPoint
{
    ElementIndex element = 0;
    std::array<double, 3> xi{}; // Gmsh's reference element
    Eigen::Vector3d position = Eigen::Vector3d::Zero();
    double distance = 0.0;
    double size = 0.0; // of the element: the diagonal of its box over sqrt(3)
};

[[nodiscard]] SolidPoint closestIn(const ElementNodes& nodes, const Eigen::Vector3d& x);

class SolidLocator
{
public:
    // Over `elements`, all of dimension 3. Points farther than `reach`, and
    // than kNear of the size of an element, need not be found.
    SolidLocator(const Mesh& mesh, std::vector<ElementIndex> elements, double reach);

    static constexpr double kNear = 0.1;

    // The closest point of all; of equal ones, that of the lowest element.
    [[nodiscard]] std::optional<SolidPoint> closest(const Eigen::Vector3d& x) const;
    // The same however far, looking at every element.
    [[nodiscard]] std::optional<SolidPoint> closestAnywhere(const Eigen::Vector3d& x) const;

private:
    struct Box
    {
        Eigen::Vector3d min = Eigen::Vector3d::Zero();
        Eigen::Vector3d max = Eigen::Vector3d::Zero();
        [[nodiscard]] double distance(const Eigen::Vector3d& x) const;
    };
    [[nodiscard]] std::array<int, 3> cellOf(const Eigen::Vector3d& x) const;
    [[nodiscard]] std::size_t indexOf(int i, int j, int k) const;
    void look(std::size_t at, const Eigen::Vector3d& x, std::optional<SolidPoint>& best) const;

    const Mesh& m_mesh;
    std::vector<ElementIndex> m_elements; // increasing
    std::vector<Box> m_boxes;             // with the margin
    Box m_whole;
    std::array<int, 3> m_cells{1, 1, 1};
    Eigen::Vector3d m_cellSize = Eigen::Vector3d::Ones();
    std::vector<std::size_t> m_first; // per cell, plus one
    std::vector<std::size_t> m_items; // indices in m_elements
};

} // namespace fem::core::detail
