#pragma once

// Feature 038 (design §5.1, ADR 0036): the order in which the equations of a
// symmetric matrix are eliminated, chosen to keep its factor sparse. The same
// matrix always gives the same order, with any number of threads.

#include <fem/core/assembler.hpp>

#include <cstdint>
#include <span>
#include <vector>

namespace fem::core::detail {

// An undirected graph with weights on its vertices; adjacency without the
// vertex itself, sorted.
struct Graph
{
    std::vector<std::int64_t> start; // size vertices + 1
    std::vector<std::int32_t> adjacent;
    std::vector<std::int32_t> weight;

    [[nodiscard]] std::int32_t size() const { return static_cast<std::int32_t>(weight.size()); }
    [[nodiscard]] std::span<const std::int32_t> neighbours(std::int32_t v) const
    {
        const auto at = static_cast<std::size_t>(v);
        return {adjacent.data() + start[at], static_cast<std::size_t>(start[at + 1] - start[at])};
    }
};

// The equations with the same neighbours (the dofs of a node) as one vertex.
struct Compressed
{
    Graph graph;
    std::vector<std::int32_t> vertexOf;    // per equation
    std::vector<std::int32_t> memberStart; // per vertex, into members
    std::vector<std::int32_t> members;     // equations, increasing within a vertex
};
[[nodiscard]] Compressed compress(const SparseMatrix& lower);

// Splits the vertices into two sides (0 and 1) with no edge between them, and
// a separator (2). Empty when no useful split was found.
[[nodiscard]] std::vector<std::uint8_t> separate(const Graph& graph);

// The vertices in the order of elimination: nested dissection down to small
// parts, those by minimum degree. Runs in the current TBB arena.
[[nodiscard]] std::vector<std::int32_t> eliminationOrder(const Graph& graph);

// Minimum degree alone (Eigen's AMD).
[[nodiscard]] std::vector<std::int32_t> minimumDegree(const Graph& graph);

} // namespace fem::core::detail
