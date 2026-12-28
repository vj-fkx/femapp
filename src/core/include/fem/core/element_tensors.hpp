#pragma once

#include <fem/core/mesh.hpp>
#include <fem/core/plane.hpp>
#include <fem/core/shell.hpp>
#include <fem/core/solid.hpp>

#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

namespace fem::core {

// ADR 0027: per element, the values at every node of the element (local
// order) in flat tables, and one value at its centroid. Elements without
// them (bars, elements of another kind) have an empty range; a table
// without elements has no offsets at all.
template <class Tensor>
struct ElementTensors
{
    std::vector<std::uint32_t> offsets; // per element, its first node; one more at the end
    std::vector<Tensor> stress;         // per element node
    std::vector<Tensor> strain;         // total strains, per element node
    std::vector<Tensor> centroidStress; // per element (zero where empty)

    // The number of elements the table covers.
    [[nodiscard]] std::size_t elementCount() const noexcept
    {
        return offsets.empty() ? 0U : offsets.size() - 1U;
    }
    // The number of nodes element `e` has values at; 0 outside the table.
    [[nodiscard]] std::uint32_t count(ElementIndex e) const noexcept
    {
        const auto i = static_cast<std::size_t>(e);
        return e < 0 || i + 1U >= offsets.size() ? 0U : offsets[i + 1U] - offsets[i];
    }
    // Whether the table covers no element.
    [[nodiscard]] bool empty() const noexcept { return offsets.empty(); }
    // Whether any element has values.
    [[nodiscard]] bool any() const noexcept { return !stress.empty(); }
    [[nodiscard]] std::span<const Tensor> stressOf(ElementIndex e) const noexcept
    {
        return rangeOf(stress, e);
    }
    [[nodiscard]] std::span<const Tensor> strainOf(ElementIndex e) const noexcept
    {
        return rangeOf(strain, e);
    }
    [[nodiscard]] std::span<Tensor> stressOf(ElementIndex e) noexcept { return rangeOf(stress, e); }
    [[nodiscard]] std::span<Tensor> strainOf(ElementIndex e) noexcept { return rangeOf(strain, e); }
    // The centroid value of element `e`; zero outside the table.
    [[nodiscard]] Tensor centroidOf(ElementIndex e) const noexcept
    {
        const auto i = static_cast<std::size_t>(e);
        return e < 0 || i >= centroidStress.size() ? Tensor{} : centroidStress[i];
    }
    // Appends one element with `nodes` values (zero), returning the index of
    // its first one; `nodes` may be 0 (an element without values).
    std::uint32_t appendElement(std::uint32_t nodes)
    {
        if (offsets.empty()) {
            offsets.push_back(0U);
        }
        const std::uint32_t first = offsets.back();
        offsets.push_back(first + nodes);
        stress.resize(first + nodes);
        strain.resize(first + nodes);
        centroidStress.emplace_back();
        return first;
    }
    void clear() noexcept
    {
        offsets.clear();
        stress.clear();
        strain.clear();
        centroidStress.clear();
    }

private:
    [[nodiscard]] std::span<const Tensor> rangeOf(const std::vector<Tensor>& values,
                                                  ElementIndex e) const noexcept
    {
        const std::uint32_t n = count(e);
        if (n == 0U) {
            return {};
        }
        const std::uint32_t first = offsets[static_cast<std::size_t>(e)];
        return std::span<const Tensor>(values).subspan(first, n);
    }
    [[nodiscard]] std::span<Tensor> rangeOf(std::vector<Tensor>& values, ElementIndex e) noexcept
    {
        const std::uint32_t n = count(e);
        if (n == 0U) {
            return {};
        }
        const std::uint32_t first = offsets[static_cast<std::size_t>(e)];
        return std::span<Tensor>(values).subspan(first, n);
    }
};

using PlaneTensors = ElementTensors<PlaneTensor>;
using SolidTensors = ElementTensors<SolidTensor>;
// REQ-035-09: `stress` holds the forces per length, `strain` the generalized
// strains.
using ShellTensors = ElementTensors<ShellTensor>;

} // namespace fem::core
