#include "detail/ordering.hpp"

#include <queue>

#include <tbb/parallel_for.h>
#include <tbb/parallel_invoke.h>

#include <Eigen/OrderingMethods>
#include <algorithm>
#include <array>
#include <cstddef>
#include <limits>
#include <numeric>
#include <tuple>
#include <utility>

namespace fem::core::detail {

namespace {

// Below this many vertices, minimum degree is as good and faster.
constexpr std::int32_t kLeaf = 200;
// The sides of a split are ordered in parallel from this size on.
constexpr std::int32_t kParallel = 1500;
constexpr std::int32_t kCoarsest = 100;
// A side holds at most this part of the weight.
constexpr double kLargestSide = 0.58;
constexpr int kSeeds = 6;
constexpr int kPasses = 6;
constexpr std::size_t kTries = 4;
constexpr std::uint8_t kSeparator = 2;

std::uint64_t mix(std::uint64_t x)
{
    // splitmix64: a well spread 64-bit hash.
    x += 0x9E3779B97F4A7C15ULL;
    x = (x ^ (x >> 30U)) * 0xBF58476D1CE4E5B9ULL;
    x = (x ^ (x >> 27U)) * 0x94D049BB133111EBULL;
    return x ^ (x >> 31U);
}

std::size_t at(std::int32_t i)
{
    return static_cast<std::size_t>(i);
}

// The graph with weights on the edges too, while it is coarsened.
struct Level
{
    Graph graph;
    std::vector<std::int32_t> edgeWeight;
    std::vector<std::int32_t> coarse; // per vertex, in the next level
};

using Sides = std::vector<std::uint8_t>;

// Joins pairs of vertices along heavy edges. The order of the visits is
// scattered by a fixed hash: along the numbering, the pairs would line up.
Level coarsen(Level& fine, std::uint64_t salt)
{
    const Graph& g = fine.graph;
    const std::int32_t n = g.size();
    std::vector<std::int32_t> visit(at(n));
    std::iota(visit.begin(), visit.end(), 0);
    std::ranges::sort(visit, {},
                      [salt](std::int32_t v) { return mix(static_cast<std::uint64_t>(v) ^ salt); });
    const std::int64_t total = std::accumulate(g.weight.begin(), g.weight.end(), std::int64_t{0});
    const std::int64_t heaviest =
        std::max<std::int64_t>(1, (3 * total) / (std::int64_t{2} * kCoarsest));
    std::vector<std::int32_t> match(at(n), -1);
    for (const std::int32_t v : visit) {
        if (match[at(v)] >= 0) {
            continue;
        }
        std::int32_t best = v;
        std::int32_t heavy = 0;
        for (auto e = g.start[at(v)]; e < g.start[at(v) + 1]; ++e) {
            const std::int32_t u = g.adjacent[static_cast<std::size_t>(e)];
            const std::int32_t w = fine.edgeWeight[static_cast<std::size_t>(e)];
            if (match[at(u)] < 0 && w > heavy &&
                std::int64_t{g.weight[at(u)]} + g.weight[at(v)] <= heaviest) {
                heavy = w;
                best = u;
            }
        }
        match[at(v)] = best;
        match[at(best)] = v;
    }
    Level next;
    fine.coarse.assign(at(n), -1);
    std::vector<std::int32_t> first;
    for (std::int32_t v = 0; v < n; ++v) {
        if (fine.coarse[at(v)] < 0) {
            const auto c = static_cast<std::int32_t>(first.size());
            fine.coarse[at(v)] = c;
            fine.coarse[at(match[at(v)])] = c;
            first.push_back(v);
        }
    }
    const auto m = static_cast<std::int32_t>(first.size());
    next.graph.weight.resize(at(m));
    next.graph.start.assign(at(m) + 1, 0);
    next.graph.adjacent.reserve(g.adjacent.size() / 2);
    next.edgeWeight.reserve(g.adjacent.size() / 2);
    std::vector<std::int64_t> place(at(m), -1);
    for (std::int32_t c = 0; c < m; ++c) {
        const auto begin = static_cast<std::int64_t>(next.graph.adjacent.size());
        const std::array<std::int32_t, 2> parts = {first[at(c)], match[at(first[at(c)])]};
        const int count = parts[0] == parts[1] ? 1 : 2;
        std::int32_t weight = 0;
        for (int k = 0; k < count; ++k) {
            const std::int32_t v = parts.at(static_cast<std::size_t>(k));
            weight += g.weight[at(v)];
            for (auto e = g.start[at(v)]; e < g.start[at(v) + 1]; ++e) {
                const auto edge = static_cast<std::size_t>(e);
                const std::int32_t to = fine.coarse[at(g.adjacent[edge])];
                if (to == c) {
                    continue;
                }
                if (place[at(to)] < begin) {
                    place[at(to)] = static_cast<std::int64_t>(next.graph.adjacent.size());
                    next.graph.adjacent.push_back(to);
                    next.edgeWeight.push_back(fine.edgeWeight[edge]);
                } else {
                    next.edgeWeight[static_cast<std::size_t>(place[at(to)])] +=
                        fine.edgeWeight[edge];
                }
            }
        }
        next.graph.weight[at(c)] = weight;
        next.graph.start[at(c) + 1] = static_cast<std::int64_t>(next.graph.adjacent.size());
    }
    return next;
}

// How good a split is: the weight of the separator, then the balance; a side
// too heavy is worse than any separator.
struct Score
{
    std::int64_t excess = 0;
    std::int64_t separator = 0;
    std::int64_t difference = 0;
    friend auto operator<=>(const Score&, const Score&) = default;
};

class Refiner
{
public:
    Refiner(const Graph& graph, Sides& side)
        : m_graph(graph)
        , m_side(side)
        , m_stamp(at(graph.size()), 0)
        , m_locked(at(graph.size()), 0)
    {
        for (std::int32_t v = 0; v < graph.size(); ++v) {
            m_weight.at(side[at(v)]) += graph.weight[at(v)];
        }
        const auto total = static_cast<double>(m_weight[0] + m_weight[1] + m_weight[2]);
        m_limit = static_cast<std::int64_t>(kLargestSide * total);
    }

    // Fiduccia-Mattheyses on the separator: a vertex of it goes to a side and
    // pulls its neighbours on the other side in. Keeps the best state seen.
    Score run()
    {
        Score best = score();
        for (int pass = 0; pass < kPasses; ++pass) {
            const Score before = best;
            best = onePass(best);
            if (!(best < before)) {
                break;
            }
        }
        return best;
    }

    [[nodiscard]] Score score() const
    {
        const std::int64_t largest = std::max(m_weight[0], m_weight[1]);
        return {.excess = std::max<std::int64_t>(0, largest - m_limit),
                .separator = m_weight[2],
                .difference = std::abs(m_weight[0] - m_weight[1])};
    }

private:
    struct Move
    {
        std::int64_t gain = 0;
        std::int32_t vertex = 0;
        std::uint8_t to = 0;
        std::uint32_t stamp = 0;
        // The best first; ties by the vertex, for the same result every time.
        bool operator<(const Move& o) const
        {
            return std::tie(gain, o.vertex, o.to) < std::tie(o.gain, vertex, to);
        }
    };

    void offer(std::int32_t v)
    {
        std::array<std::int64_t, 2> pulled{};
        for (const std::int32_t u : m_graph.neighbours(v)) {
            if (const auto s = m_side[at(u)]; s != kSeparator) {
                pulled.at(s) += m_graph.weight[at(u)];
            }
        }
        const std::uint32_t stamp = ++m_stamp[at(v)];
        for (std::uint8_t to = 0; to < 2; ++to) {
            m_moves.push({.gain = m_graph.weight[at(v)] - pulled.at(1U - to),
                          .vertex = v,
                          .to = to,
                          .stamp = stamp});
        }
    }

    void set(std::int32_t v, std::uint8_t to)
    {
        m_undo.emplace_back(v, m_side[at(v)]);
        m_weight.at(m_side[at(v)]) -= m_graph.weight[at(v)];
        m_weight.at(to) += m_graph.weight[at(v)];
        m_side[at(v)] = to;
    }

    Score onePass(Score best)
    {
        ++m_pass;
        m_moves = {};
        m_undo.clear();
        for (std::int32_t v = 0; v < m_graph.size(); ++v) {
            if (m_side[at(v)] == kSeparator) {
                offer(v);
            }
        }
        std::size_t kept = 0;
        int idle = 0;
        const int patience = std::clamp(m_graph.size() / 100, 50, 300);
        std::vector<std::int32_t> touched;
        while (!m_moves.empty() && idle < patience) {
            const Move move = m_moves.top();
            m_moves.pop();
            const std::int32_t v = move.vertex;
            if (m_side[at(v)] != kSeparator || move.stamp != m_stamp[at(v)] ||
                m_locked[at(v)] == m_pass) {
                continue;
            }
            const std::int64_t after = m_weight.at(move.to) + m_graph.weight[at(v)];
            if (after > m_limit && after > m_weight.at(1U - move.to)) {
                continue;
            }
            set(v, move.to);
            m_locked[at(v)] = m_pass;
            touched.clear();
            for (const std::int32_t u : m_graph.neighbours(v)) {
                if (m_side[at(u)] == 1U - move.to) {
                    set(u, kSeparator);
                    touched.push_back(u);
                    for (const std::int32_t w : m_graph.neighbours(u)) {
                        if (m_side[at(w)] == kSeparator) {
                            touched.push_back(w);
                        }
                    }
                } else if (m_side[at(u)] == kSeparator) {
                    touched.push_back(u);
                }
            }
            std::ranges::sort(touched);
            const auto rest = std::ranges::unique(touched);
            touched.erase(rest.begin(), rest.end());
            for (const std::int32_t u : touched) {
                if (m_locked[at(u)] != m_pass) {
                    offer(u);
                }
            }
            if (const Score now = score(); now < best) {
                best = now;
                kept = m_undo.size();
                idle = 0;
            } else {
                ++idle;
            }
        }
        while (m_undo.size() > kept) {
            const auto [v, from] = m_undo.back();
            m_undo.pop_back();
            m_weight.at(m_side[at(v)]) -= m_graph.weight[at(v)];
            m_weight.at(from) += m_graph.weight[at(v)];
            m_side[at(v)] = from;
        }
        return best;
    }

    const Graph& m_graph;
    Sides& m_side;
    std::vector<std::uint32_t> m_stamp;
    std::vector<std::uint32_t> m_locked;
    std::array<std::int64_t, 3> m_weight{};
    std::int64_t m_limit = 0;
    std::uint32_t m_pass = 0;
    std::priority_queue<Move> m_moves;
    std::vector<std::pair<std::int32_t, std::uint8_t>> m_undo;
};

// Grows a side from `seed`, breadth first, to half the weight; its boundary
// is the separator.
Sides grow(const Graph& g, std::int32_t seed)
{
    const std::int32_t n = g.size();
    const std::int64_t total = std::accumulate(g.weight.begin(), g.weight.end(), std::int64_t{0});
    Sides side(at(n), 1);
    std::vector<std::int32_t> queue;
    std::vector<std::uint8_t> seen(at(n), 0);
    std::int64_t taken = 0;
    std::int32_t next = 0;
    std::size_t head = 0;
    queue.push_back(seed);
    seen[at(seed)] = 1;
    while (2 * taken < total) {
        if (head == queue.size()) {
            while (next < n && seen[at(next)] != 0) {
                ++next;
            }
            if (next == n) {
                break;
            }
            seen[at(next)] = 1;
            queue.push_back(next);
        }
        const std::int32_t v = queue[head++];
        side[at(v)] = 0;
        taken += g.weight[at(v)];
        for (const std::int32_t u : g.neighbours(v)) {
            if (seen[at(u)] == 0) {
                seen[at(u)] = 1;
                queue.push_back(u);
            }
        }
    }
    for (std::int32_t v = 0; v < n; ++v) {
        if (side[at(v)] == 0 && std::ranges::any_of(g.neighbours(v), [&](std::int32_t u) {
                return side[at(u)] == 1;
            })) {
            side[at(v)] = kSeparator;
        }
    }
    return side;
}

Sides firstSplit(const Graph& g, std::uint64_t salt)
{
    Sides best;
    Score bestScore{.excess = std::numeric_limits<std::int64_t>::max()};
    const std::int32_t n = g.size();
    for (int k = 0; k < kSeeds; ++k) {
        const auto seed = static_cast<std::int32_t>(mix(static_cast<std::uint64_t>(k) ^ salt) %
                                                    static_cast<std::uint64_t>(n));
        Sides side = grow(g, seed);
        const Score score = Refiner(g, side).run();
        if (score < bestScore) {
            bestScore = score;
            best = std::move(side);
        }
    }
    return best;
}

// One split of the graph: coarsened, split small, and refined on the way back.
Score split(const Graph& graph, std::uint64_t salt, Sides& side)
{
    std::vector<Level> levels(1);
    levels[0].graph = graph;
    levels[0].edgeWeight.assign(graph.adjacent.size(), 1);
    while (levels.back().graph.size() > kCoarsest) {
        Level next = coarsen(levels.back(), salt);
        const bool stuck = next.graph.size() > levels.back().graph.size() * 19 / 20;
        levels.push_back(std::move(next));
        if (stuck) {
            break;
        }
    }
    side = firstSplit(levels.back().graph, salt);
    Score score = Refiner(levels.back().graph, side).score();
    for (std::size_t l = levels.size() - 1; l-- > 0;) {
        const Level& fine = levels[l];
        Sides finer(at(fine.graph.size()));
        for (std::size_t v = 0; v < finer.size(); ++v) {
            finer[v] = side[at(fine.coarse[v])];
        }
        side = std::move(finer);
        score = Refiner(fine.graph, side).run();
    }
    return score;
}

// The part of the graph on one side, and its vertices in the whole.
Graph subgraph(const Graph& g, const Sides& side, std::uint8_t which,
               std::vector<std::int32_t>& vertices)
{
    std::vector<std::int32_t> local(at(g.size()), -1);
    for (std::int32_t v = 0; v < g.size(); ++v) {
        if (side[at(v)] == which) {
            local[at(v)] = static_cast<std::int32_t>(vertices.size());
            vertices.push_back(v);
        }
    }
    Graph part;
    part.start.reserve(vertices.size() + 1);
    part.start.push_back(0);
    part.weight.reserve(vertices.size());
    for (const std::int32_t v : vertices) {
        part.weight.push_back(g.weight[at(v)]);
        for (const std::int32_t u : g.neighbours(v)) {
            if (local[at(u)] >= 0) {
                part.adjacent.push_back(local[at(u)]);
            }
        }
        part.start.push_back(static_cast<std::int64_t>(part.adjacent.size()));
    }
    return part;
}

void dissect(const Graph& g, std::span<const std::int32_t> names, std::span<std::int32_t> out)
{
    const auto finish = [&] {
        const auto order = minimumDegree(g);
        for (std::size_t k = 0; k < order.size(); ++k) {
            out[k] = names[at(order[k])];
        }
    };
    if (g.size() <= kLeaf) {
        finish();
        return;
    }
    const Sides side = separate(g);
    if (side.empty()) {
        finish();
        return;
    }
    std::array<std::vector<std::int32_t>, 2> vertices;
    std::array<Graph, 2> parts = {subgraph(g, side, 0, vertices[0]),
                                  subgraph(g, side, 1, vertices[1])};
    for (auto& list : vertices) {
        for (std::int32_t& v : list) {
            v = names[at(v)];
        }
    }
    const std::size_t a = vertices[0].size();
    const std::size_t b = vertices[1].size();
    std::size_t k = a + b;
    for (std::int32_t v = 0; v < g.size(); ++v) {
        if (side[at(v)] == kSeparator) {
            out[k++] = names[at(v)];
        }
    }
    const auto first = [&] { dissect(parts[0], vertices[0], out.subspan(0, a)); };
    const auto second = [&] { dissect(parts[1], vertices[1], out.subspan(a, b)); };
    if (g.size() >= kParallel) {
        tbb::parallel_invoke(first, second);
    } else {
        first();
        second();
    }
}

} // namespace

Compressed compress(const SparseMatrix& lower)
{
    const auto n = static_cast<std::int32_t>(lower.cols());
    const std::int32_t* outer = lower.outerIndexPtr();
    const std::int32_t* inner = lower.innerIndexPtr();
    // The sum of the hashes of the neighbours and of itself: equal for equal
    // neighbourhoods. A collision only costs some fill: the graph below takes
    // the neighbours of every member.
    std::vector<std::uint64_t> key(at(n));
    for (std::int32_t j = 0; j < n; ++j) {
        key[at(j)] += mix(static_cast<std::uint64_t>(j));
        for (std::int32_t e = outer[j]; e < outer[j + 1]; ++e) {
            const std::int32_t i = inner[e];
            if (i > j) {
                key[at(j)] += mix(static_cast<std::uint64_t>(i));
                key[at(i)] += mix(static_cast<std::uint64_t>(j));
            }
        }
    }
    std::vector<std::int32_t> byKey(at(n));
    std::iota(byKey.begin(), byKey.end(), 0);
    std::ranges::sort(byKey, {}, [&](std::int32_t i) { return std::pair(key[at(i)], i); });
    std::vector<std::int32_t> leader(at(n));
    for (std::size_t k = 0; k < byKey.size(); ++k) {
        const std::int32_t i = byKey[k];
        leader[at(i)] = k > 0 && key[at(byKey[k - 1])] == key[at(i)] ? leader[at(byKey[k - 1])] : i;
    }
    Compressed result;
    result.vertexOf.assign(at(n), -1);
    std::int32_t count = 0;
    for (std::int32_t i = 0; i < n; ++i) {
        if (leader[at(i)] == i) {
            result.vertexOf[at(i)] = count++;
        } else {
            result.vertexOf[at(i)] = result.vertexOf[at(leader[at(i)])];
        }
    }
    Graph& graph = result.graph;
    graph.weight.assign(at(count), 0);
    for (const std::int32_t v : result.vertexOf) {
        ++graph.weight[at(v)];
    }
    result.memberStart.assign(at(count) + 1, 0);
    std::partial_sum(graph.weight.begin(), graph.weight.end(), result.memberStart.begin() + 1);
    result.members.resize(at(n));
    {
        std::vector<std::int32_t> next(result.memberStart.begin(), result.memberStart.end() - 1);
        for (std::int32_t i = 0; i < n; ++i) {
            result.members[at(next[at(result.vertexOf[at(i)])]++)] = i;
        }
    }
    // Every pair of vertices joined by some entry, once from each column.
    std::vector<std::int32_t> mark(at(count), -1);
    const auto forEachPair = [&](auto&& use) {
        std::ranges::fill(mark, -1);
        for (std::int32_t v = 0; v < count; ++v) {
            mark[at(v)] = v;
            for (auto m = result.memberStart[at(v)]; m < result.memberStart[at(v) + 1]; ++m) {
                const std::int32_t j = result.members[at(m)];
                for (std::int32_t e = outer[j]; e < outer[j + 1]; ++e) {
                    const std::int32_t u = result.vertexOf[at(inner[e])];
                    if (inner[e] > j && mark[at(u)] != v) {
                        mark[at(u)] = v;
                        use(v, u);
                    }
                }
            }
        }
    };
    std::vector<std::int64_t> start(at(count) + 1, 0);
    forEachPair([&](std::int32_t v, std::int32_t u) {
        ++start[at(v) + 1];
        ++start[at(u) + 1];
    });
    std::partial_sum(start.begin(), start.end(), start.begin());
    std::vector<std::int32_t> all(static_cast<std::size_t>(start.back()));
    {
        std::vector<std::int64_t> next(start.begin(), start.end() - 1);
        forEachPair([&](std::int32_t v, std::int32_t u) {
            all[static_cast<std::size_t>(next[at(v)]++)] = u;
            all[static_cast<std::size_t>(next[at(u)]++)] = v;
        });
    }
    graph.start.assign(1, 0);
    graph.start.reserve(at(count) + 1);
    std::size_t to = 0;
    for (std::int32_t v = 0; v < count; ++v) {
        const auto begin = all.begin() + start[at(v)];
        const auto end = all.begin() + start[at(v) + 1];
        std::sort(begin, end);
        for (auto it = begin; it != end; ++it) {
            if (it == begin || *it != *(it - 1)) {
                all[to++] = *it;
            }
        }
        graph.start.push_back(static_cast<std::int64_t>(to));
    }
    all.resize(to);
    graph.adjacent = std::move(all);
    return result;
}

std::vector<std::uint8_t> separate(const Graph& graph)
{
    if (graph.size() < 3) {
        return {};
    }
    // A few independent splits, and the best of them: one alone may be a tenth
    // off, and the factorization costs far more.
    std::array<Sides, kTries> sides;
    std::array<Score, kTries> scores;
    const auto attempt = [&](std::size_t t) { scores.at(t) = split(graph, mix(t), sides.at(t)); };
    if (graph.size() >= kParallel) {
        tbb::parallel_for(std::size_t{0}, std::size_t{kTries}, attempt);
    } else {
        for (std::size_t t = 0; t < kTries; ++t) {
            attempt(t);
        }
    }
    const auto best = std::ranges::min_element(scores) - scores.begin();
    Sides side = std::move(sides.at(static_cast<std::size_t>(best)));
    std::array<std::int64_t, 3> count{};
    for (const std::uint8_t s : side) {
        ++count.at(s);
    }
    // A graph without a small separator (nearly complete) is not split.
    if (count[0] == 0 || count[1] == 0 || count[2] > graph.size() / 2) {
        return {};
    }
    return side;
}

std::vector<std::int32_t> minimumDegree(const Graph& graph)
{
    const std::int32_t n = graph.size();
    if (n == 0) {
        return {};
    }
    // Eigen wants the pattern of a matrix, with its diagonal.
    Eigen::SparseMatrix<double, Eigen::ColMajor, std::int32_t> pattern(n, n);
    pattern.resizeNonZeros(static_cast<Eigen::Index>(graph.adjacent.size()) + n);
    std::int32_t* outer = pattern.outerIndexPtr();
    std::int32_t* inner = pattern.innerIndexPtr();
    std::int32_t k = 0;
    for (std::int32_t v = 0; v < n; ++v) {
        outer[v] = k;
        bool placed = false;
        for (const std::int32_t u : graph.neighbours(v)) {
            if (!placed && u > v) {
                inner[k++] = v;
                placed = true;
            }
            inner[k++] = u;
        }
        if (!placed) {
            inner[k++] = v;
        }
    }
    outer[n] = k;
    std::fill(pattern.valuePtr(), pattern.valuePtr() + k, 1.0);
    Eigen::PermutationMatrix<Eigen::Dynamic, Eigen::Dynamic, std::int32_t> order;
    Eigen::AMDOrdering<std::int32_t>()(pattern, order);
    return {order.indices().data(), order.indices().data() + n};
}

std::vector<std::int32_t> eliminationOrder(const Graph& graph)
{
    std::vector<std::int32_t> names(at(graph.size()));
    std::iota(names.begin(), names.end(), 0);
    std::vector<std::int32_t> order(names.size());
    dissect(graph, names, order);
    return order;
}

} // namespace fem::core::detail
