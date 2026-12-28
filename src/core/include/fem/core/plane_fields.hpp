#pragma once

#include <fem/core/mesh.hpp>
#include <fem/core/result_sampling.hpp>
#include <fem/core/static_analysis.hpp>

#include <Eigen/Core>
#include <cstdint>
#include <span>
#include <vector>

namespace fem::core {

// REQ-024-18: nodal averages (per node and per PlaneAssignment, never across
// assignments) or the values of each element at its corners.
enum class Averaging : std::uint8_t { Nodal, Element };

// The element nodes of the 2D elements of a result, in the order every
// per-"corner" array uses (the render's PlaneScene too): the 2D elements in
// ascending index, each with all its nodes in local order (ADR 0027; for the
// linear types the nodes are the corners). The name is kept from 024: a
// "corner" below is a node of an element.
struct PlaneCorners
{
    std::vector<ElementIndex> elements; // the 2D elements
    std::vector<std::uint32_t> offsets; // per element, its first node; one more at the end
    std::vector<NodeIndex> nodes;       // per element node

    [[nodiscard]] std::uint32_t count() const noexcept
    {
        return offsets.empty() ? 0U : offsets.back();
    }
};

// The elements with values in result.planes or in result.shells (REQ-035-12).
[[nodiscard]] PlaneCorners planeCorners(const StaticResult& result);

struct PlaneExtreme
{
    double value = 0.0;
    std::uint32_t corner = 0;
};

struct PlaneField
{
    ResultQuantity quantity = ResultQuantity::VonMises;
    Averaging averaging = Averaging::Nodal;
    std::vector<float> values; // per corner; NaN where there is none
    PlaneExtreme min;          // the first corner of the smallest finite value
    PlaneExtreme max;
};

// REQ-024-17, 18: the quantity at every corner. Displacements (Ux, Uy, Uz,
// UMagnitude) are the nodes' (averaging does not apply); stresses and
// strains are the element's at the corner, their derived values (principal,
// von Mises, Tresca) computed per element before any averaging; forces and
// rotations are NaN. The same for any number of threads.
[[nodiscard]] PlaneField planeField(const StaticResult& result, const PlaneCorners& corners,
                                    ResultQuantity quantity, Averaging averaging, int threads = 0,
                                    ShellSide side = ShellSide::Top);

// The quantity of one element at one of its corners, without averaging.
// REQ-035-10: `side` is that of the shells, for their stresses and strains.
[[nodiscard]] double cornerValue(const StaticResult& result, ElementIndex element, int corner,
                                 ResultQuantity quantity, ShellSide side = ShellSide::Top);

// REQ-024-19: the value inside a 2D element at the reference point xi (Tri3:
// the reference coordinates u, v; Quad4: in [-1, 1]^2) from the values at
// all its nodes, by the shape functions of the type; NaN for a type without
// them or too few values.
[[nodiscard]] double interpolateNodes(ElementType type, std::span<const double> nodeValues,
                                      const Eigen::Vector2d& xi);

} // namespace fem::core
