#pragma once

#include <fem/core/plane_fields.hpp>
#include <fem/core/result_sampling.hpp>
#include <fem/core/static_analysis.hpp>

#include <cstdint>
#include <optional>
#include <vector>

namespace fem::core {

// REQ-025-21: the corners of the 3D elements of a result, in the order every
// per-corner array uses (the render's solid and cut scenes too): the 3D
// elements in ascending index, each with its vertices in local order.
struct SolidCorners
{
    std::vector<ElementIndex> elements; // the 3D elements
    std::vector<std::uint32_t> offsets; // per element, its first corner; one more at the end
    std::vector<NodeIndex> nodes;       // per corner

    [[nodiscard]] std::uint32_t count() const noexcept
    {
        return offsets.empty() ? 0U : offsets.back();
    }
};

// The elements with a SolidResult (corners > 0).
[[nodiscard]] SolidCorners solidCorners(const StaticResult& result);

struct SolidField
{
    ResultQuantity quantity = ResultQuantity::VonMises;
    Averaging averaging = Averaging::Nodal;
    std::vector<float> values; // per corner; NaN where there is none
    PlaneExtreme min;
    PlaneExtreme max;
};

// REQ-025-21: one value per corner, of the element (Element) or averaged
// over the elements of the same assignment at the node (Nodal); the derived
// values (principal, von Mises, Tresca) are taken per element before the
// average. Displacement quantities give the node's value; bar quantities,
// NaN. In parallel; the same values for every thread count.
[[nodiscard]] SolidField solidField(const StaticResult& result, const SolidCorners& corners,
                                    ResultQuantity quantity, Averaging averaging, int threads = 0);

// The value of an element at one of its corners (local index), of the
// element itself; nullopt outside 3D elements or for bar quantities.
[[nodiscard]] std::optional<double> solidCornerValue(const StaticResult& result,
                                                     ElementIndex element, int corner,
                                                     ResultQuantity quantity);

} // namespace fem::core
