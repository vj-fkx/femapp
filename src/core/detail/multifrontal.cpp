#include "detail/multifrontal.hpp"

#include "detail/ordering.hpp"

#include <tbb/blocked_range.h>
#include <tbb/enumerable_thread_specific.h>
#include <tbb/parallel_for.h>
#include <tbb/task_arena.h>
#include <tbb/task_group.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstring>
#include <mutex>
#include <numeric>
#include <span>
#include <utility>

namespace fem::core::detail {

namespace {

// Subtrees with less work than this are done by one task.
constexpr double kTaskWork = 2e6;
constexpr double kSolveTask = 2e4; // entries of the factor
// Rows of a front above which its assembly and its products go in parallel.
constexpr std::int64_t kLargeFront = 1024;
constexpr double kReportSeconds = 0.2;

std::size_t at(std::int64_t i)
{
    return static_cast<std::size_t>(i);
}

// Memory that is not cleared when taken: the owner does it, in parallel.
using Buffer = std::unique_ptr<double[]>; // NOLINT(modernize-avoid-c-arrays)

template <typename Run>
void overRange(std::int64_t count, bool parallel, std::int64_t grain, const Run& run)
{
    if (!parallel) {
        run(std::int64_t{0}, count);
        return;
    }
    tbb::this_task_arena::isolate([&] {
        tbb::parallel_for(
            tbb::blocked_range<std::int64_t>(0, count, grain),
            [&](const tbb::blocked_range<std::int64_t>& r) { run(r.begin(), r.end()); });
    });
}

// Entries of the lower trapezoid of `columns` columns with `rows` rows below.
std::int64_t trapezoid(std::int64_t columns, std::int64_t rows)
{
    return (columns * (columns + 1) / 2) + (columns * rows);
}

// to -= a * b. clang-analyzer misreads Eigen's matrix-vector kernel (false
// leaks and garbage values), so it sees the plain sums instead.
template <typename To, typename A, typename B>
void subtractProduct(To to, const A& a, const B& b)
{
#ifdef __clang_analyzer__
    to.noalias() -= a.lazyProduct(b);
#else
    to.noalias() -= a * b;
#endif
}

} // namespace

struct Multifrontal::Impl
{
    // A supernode: columns [first, last) of the new numbering of the vertices,
    // and the vertices of the rows below.
    struct Node
    {
        std::int32_t first = 0;
        std::int32_t last = 0;
        std::int32_t parent = -1;
        std::int64_t firstEquation = 0;
        std::int64_t columns = 0; // equations
        std::int64_t rows = 0;
        std::vector<std::int32_t> below;    // vertices, increasing
        std::vector<std::int32_t> children; // increasing
        double work = 0.0;                  // of its front
        double subtreeWork = 0.0;
        std::int32_t subtreeFirst = 0; // the first node of its subtree
        std::int64_t subtreeEntries = 0;
    };

    std::int64_t n = 0;
    std::vector<std::int32_t> outer; // the pattern analysed
    std::vector<std::int32_t> inner;

    // In the new numbering.
    std::vector<std::int32_t> order;       // equation -> of the matrix
    std::vector<std::int32_t> vertexOf;    // equation -> vertex
    std::vector<std::int64_t> vertexStart; // vertex -> its first equation
    std::vector<std::int64_t> entryStart;  // per column: the entries of the matrix
    std::vector<std::int32_t> entryRow;    // equation
    std::vector<std::int32_t> entrySource; // place in the values of the matrix
    std::vector<Node> nodes;
    std::int64_t entries = 0;
    std::int64_t stack = 0; // doubles, one front after the other
    double operations = 0.0;

    std::vector<Buffer> factor; // per node, (columns + rows) x columns
    std::vector<double> pivots;

    void number(const Compressed& compressed, const std::vector<std::int32_t>& elimination,
                const std::vector<std::int32_t>& outerOf, const std::vector<std::int32_t>& innerOf);
    void findNodes(const Graph& graph, const std::vector<std::int32_t>& vertexOrder);

    // Tasks go up the tree: a node starts after all of its children. `tasks`
    // are the nodes whose whole subtree is one task, or that have none below.
    struct Plan
    {
        std::vector<std::int32_t> starts;
        std::vector<std::uint8_t> inside; // done by the task of an ancestor
    };
    [[nodiscard]] Plan plan(double limit, bool solving) const;

    [[nodiscard]] std::int64_t height(const Node& node) const { return node.columns + node.rows; }
};

// The order of the vertices after the postorder of the elimination tree, and
// from it the numbering of the equations.
void Multifrontal::Impl::number(const Compressed& compressed,
                                const std::vector<std::int32_t>& elimination,
                                const std::vector<std::int32_t>& outerOf,
                                const std::vector<std::int32_t>& innerOf)
{
    const auto count = compressed.graph.size();
    vertexStart.assign(at(count) + 1, 0);
    order.resize(at(n));
    vertexOf.resize(at(n));
    std::vector<std::int32_t> newOf(at(n));
    std::int64_t next = 0;
    for (std::int32_t k = 0; k < count; ++k) {
        const std::int32_t v = elimination[at(k)];
        vertexStart[at(k)] = next;
        for (auto m = compressed.memberStart[at(v)]; m < compressed.memberStart[at(v) + 1]; ++m) {
            const std::int32_t equation = compressed.members[at(m)];
            order[at(next)] = equation;
            vertexOf[at(next)] = k;
            newOf[at(equation)] = static_cast<std::int32_t>(next);
            ++next;
        }
    }
    vertexStart[at(count)] = next;
    // The lower triangle in the new numbering, by columns.
    entryStart.assign(at(n) + 1, 0);
    const auto forEachEntry = [&](auto&& use) {
        for (std::int32_t j = 0; j < static_cast<std::int32_t>(n); ++j) {
            for (std::int32_t e = outerOf[at(j)]; e < outerOf[at(j) + 1]; ++e) {
                const std::int32_t i = innerOf[at(e)];
                if (i >= j) {
                    const auto [low, high] = std::minmax(newOf[at(i)], newOf[at(j)]);
                    use(low, high, e);
                }
            }
        }
    };
    forEachEntry(
        [&](std::int32_t column, std::int32_t, std::int32_t) { ++entryStart[at(column) + 1]; });
    std::partial_sum(entryStart.begin(), entryStart.end(), entryStart.begin());
    entryRow.resize(at(entryStart.back()));
    entrySource.resize(at(entryStart.back()));
    std::vector<std::int64_t> place(entryStart.begin(), entryStart.end() - 1);
    forEachEntry([&](std::int32_t column, std::int32_t row, std::int32_t e) {
        const auto to = at(place[at(column)]++);
        entryRow[to] = row;
        entrySource[to] = e;
    });
}

// The supernodes of the factor, on the graph of the vertices in the order
// given (a postorder of the elimination tree).
void Multifrontal::Impl::findNodes(const Graph& graph, const std::vector<std::int32_t>& vertexOrder)
{
    const std::int32_t count = graph.size();
    std::vector<std::int32_t> newOf(at(count));
    for (std::int32_t k = 0; k < count; ++k) {
        newOf[at(vertexOrder[at(k)])] = k;
    }
    // The elimination tree (Liu), and the equations below each column: row i
    // of the factor has the columns on the paths from the entries of row i of
    // the matrix up to i.
    std::vector<std::int32_t> parent(at(count), -1);
    std::vector<std::int32_t> ancestor(at(count), -1);
    std::vector<std::int32_t> mark(at(count), -1);
    std::vector<std::int64_t> below(at(count), 0);
    for (std::int32_t i = 0; i < count; ++i) {
        for (const std::int32_t old : graph.neighbours(vertexOrder[at(i)])) {
            std::int32_t k = newOf[at(old)];
            while (k >= 0 && k < i) {
                const std::int32_t up = ancestor[at(k)];
                ancestor[at(k)] = i;
                if (up < 0) {
                    parent[at(k)] = i;
                }
                k = up == i ? -1 : up;
            }
        }
    }
    for (std::int32_t i = 0; i < count; ++i) {
        mark[at(i)] = i;
        const std::int32_t weight = graph.weight[at(vertexOrder[at(i)])];
        for (const std::int32_t old : graph.neighbours(vertexOrder[at(i)])) {
            for (std::int32_t k = newOf[at(old)]; k < i && mark[at(k)] != i; k = parent[at(k)]) {
                mark[at(k)] = i;
                below[at(k)] += weight;
            }
        }
    }
    // Columns with the same rows, together; then small ones with their parent,
    // where that adds few zeros.
    struct Group
    {
        std::int32_t first = 0;
        std::int32_t last = 0;
        std::int64_t columns = 0;
        std::int64_t zeros = 0;
    };
    std::vector<Group> groups;
    for (std::int32_t v = 0; v < count; ++v) {
        const std::int64_t weight = graph.weight[at(vertexOrder[at(v)])];
        if (v > 0 && parent[at(v) - 1] == v && below[at(v) - 1] == below[at(v)] + weight) {
            groups.back().last = v + 1;
            groups.back().columns += weight;
        } else {
            groups.push_back({.first = v, .last = v + 1, .columns = weight, .zeros = 0});
        }
        // A finished group may take the one just before it, if it is a child.
        const bool finished =
            v + 1 == count || parent[at(v)] != v + 1 ||
            below[at(v)] != below[at(v) + 1] + graph.weight[at(vertexOrder[at(v) + 1])];
        while (finished && groups.size() > 1) {
            const Group& child = groups[groups.size() - 2];
            const Group& own = groups.back();
            const std::int32_t top = parent[at(child.last) - 1];
            if (top < own.first || top >= own.last) {
                break;
            }
            const std::int64_t rows = below[at(own.last) - 1];
            const std::int64_t childRows = below[at(child.last) - 1];
            const std::int64_t columns = child.columns + own.columns;
            const std::int64_t zeros = child.zeros + own.zeros + trapezoid(columns, rows) -
                                       trapezoid(own.columns, rows) -
                                       trapezoid(child.columns, childRows);
            const double part =
                static_cast<double>(zeros) / static_cast<double>(trapezoid(columns, rows));
            const bool merge = columns <= 8 || (columns <= 24 && part < 0.5) ||
                               (columns <= 64 && part < 0.15) || part < 0.05;
            if (!merge) {
                break;
            }
            const Group merged{
                .first = child.first, .last = own.last, .columns = columns, .zeros = zeros};
            groups.pop_back();
            groups.back() = merged;
        }
    }
    std::vector<std::int32_t> nodeOf(at(count));
    nodes.assign(groups.size(), {});
    for (std::size_t s = 0; s < groups.size(); ++s) {
        nodes[s].first = groups[s].first;
        nodes[s].last = groups[s].last;
        std::fill(nodeOf.begin() + groups[s].first, nodeOf.begin() + groups[s].last,
                  static_cast<std::int32_t>(s));
    }
    // The rows below: those of the matrix and of the children.
    std::ranges::fill(mark, -1);
    entries = 0;
    stack = 0;
    operations = 0.0;
    std::vector<std::int64_t> peak(nodes.size(), 0);
    for (std::size_t s = 0; s < nodes.size(); ++s) {
        Node& node = nodes[s];
        const auto name = static_cast<std::int32_t>(s);
        const auto add = [&](std::int32_t v) {
            if (v >= node.last && mark[at(v)] != name) {
                mark[at(v)] = name;
                node.below.push_back(v);
            }
        };
        for (std::int32_t v = node.first; v < node.last; ++v) {
            for (const std::int32_t old : graph.neighbours(vertexOrder[at(v)])) {
                add(newOf[at(old)]);
            }
        }
        for (const std::int32_t c : node.children) {
            for (const std::int32_t v : nodes[at(c)].below) {
                add(v);
            }
        }
        std::ranges::sort(node.below);
        for (const std::int32_t v : node.below) {
            node.rows += graph.weight[at(vertexOrder[at(v)])];
        }
        for (std::int32_t v = node.first; v < node.last; ++v) {
            node.columns += graph.weight[at(vertexOrder[at(v)])];
        }
        if (!node.below.empty()) {
            node.parent = nodeOf[at(node.below.front())];
            nodes[at(node.parent)].children.push_back(name);
        }
        node.work = frontOperations(node.columns, node.rows);
        node.subtreeWork = node.work;
        node.subtreeEntries = node.columns * height(node);
        node.subtreeFirst = name;
        entries += node.columns * height(node);
        operations += node.work;
        // The fronts alive at once, one node after the other.
        std::int64_t held = 0;
        for (const std::int32_t c : node.children) {
            const Node& child = nodes[at(c)];
            node.subtreeWork += child.subtreeWork;
            node.subtreeEntries += child.subtreeEntries;
            node.subtreeFirst = std::min(node.subtreeFirst, child.subtreeFirst);
            peak[s] = std::max(peak[s], held + peak[at(c)]);
            held += child.rows * child.rows;
        }
        peak[s] = std::max(peak[s], held + (node.rows * node.rows));
        stack = std::max(stack, peak[s]);
    }
}

Multifrontal::Impl::Plan Multifrontal::Impl::plan(double limit, bool solving) const
{
    Plan result;
    result.inside.assign(nodes.size(), 0);
    const auto small = [&](const Node& node) {
        return solving ? static_cast<double>(node.subtreeEntries) < limit
                       : node.subtreeWork < limit;
    };
    for (std::size_t s = 0; s < nodes.size(); ++s) {
        const Node& node = nodes[s];
        if (small(node)) {
            if (node.parent >= 0 && small(nodes[at(node.parent)])) {
                result.inside[s] = 1;
            } else {
                result.starts.push_back(static_cast<std::int32_t>(s));
            }
        } else if (node.children.empty()) {
            result.starts.push_back(static_cast<std::int32_t>(s));
        }
    }
    return result;
}

Multifrontal::Multifrontal()
    : m_impl(std::make_unique<Impl>())
{}
Multifrontal::~Multifrontal() = default;
Multifrontal::Multifrontal(Multifrontal&&) noexcept = default;
Multifrontal& Multifrontal::operator=(Multifrontal&&) noexcept = default;

void Multifrontal::analyze(const SparseMatrix& lower)
{
    Impl& m = *m_impl;
    m = Impl{};
    m.n = lower.cols();
    m.outer.assign(lower.outerIndexPtr(), lower.outerIndexPtr() + m.n + 1);
    m.inner.assign(lower.innerIndexPtr(), lower.innerIndexPtr() + lower.nonZeros());
    if (m.n == 0) {
        return;
    }
    const Compressed compressed = compress(lower);
    const Graph& graph = compressed.graph;
    const std::vector<std::int32_t> elimination = eliminationOrder(graph);

    // A postorder of the elimination tree, the largest child last: it is the
    // one next to its parent, which may take it in, and the stack is smaller.
    const std::int32_t count = graph.size();
    std::vector<std::int32_t> newOf(at(count));
    for (std::int32_t k = 0; k < count; ++k) {
        newOf[at(elimination[at(k)])] = k;
    }
    std::vector<std::int32_t> parent(at(count), -1);
    std::vector<std::int32_t> ancestor(at(count), -1);
    for (std::int32_t i = 0; i < count; ++i) {
        for (const std::int32_t old : graph.neighbours(elimination[at(i)])) {
            std::int32_t k = newOf[at(old)];
            while (k >= 0 && k < i) {
                const std::int32_t up = ancestor[at(k)];
                ancestor[at(k)] = i;
                if (up < 0) {
                    parent[at(k)] = i;
                }
                k = up == i ? -1 : up;
            }
        }
    }
    std::vector<std::int64_t> size(at(count), 1);
    std::vector<std::int32_t> childStart(at(count) + 2, 0);
    for (std::int32_t v = 0; v < count; ++v) {
        const std::int32_t up = parent[at(v)] < 0 ? count : parent[at(v)];
        ++childStart[at(up) + 1];
        if (parent[at(v)] >= 0) {
            size[at(parent[at(v)])] += size[at(v)];
        }
    }
    std::partial_sum(childStart.begin(), childStart.end(), childStart.begin());
    std::vector<std::int32_t> children(at(count));
    {
        std::vector<std::int32_t> next(childStart.begin(), childStart.end() - 1);
        for (std::int32_t v = 0; v < count; ++v) {
            children[at(next[at(parent[at(v)] < 0 ? count : parent[at(v)])]++)] = v;
        }
    }
    for (std::int32_t v = 0; v <= count; ++v) {
        std::stable_sort(children.begin() + childStart[at(v)],
                         children.begin() + childStart[at(v) + 1],
                         [&](std::int32_t a, std::int32_t b) { return size[at(a)] < size[at(b)]; });
    }
    std::vector<std::int32_t> vertexOrder;
    vertexOrder.reserve(at(count));
    std::vector<std::pair<std::int32_t, std::int32_t>> path; // a vertex, its next child
    path.emplace_back(count, childStart[at(count)]);
    while (!path.empty()) {
        auto& [v, next] = path.back();
        if (next < childStart[at(v) + 1]) {
            const std::int32_t child = children[at(next++)];
            path.emplace_back(child, childStart[at(child)]);
            continue;
        }
        if (v < count) {
            vertexOrder.push_back(elimination[at(v)]);
        }
        path.pop_back();
    }
    m.findNodes(graph, vertexOrder);
    m.number(compressed, vertexOrder, m.outer, m.inner);
    for (Impl::Node& node : m.nodes) {
        node.firstEquation = m.vertexStart[at(node.first)];
    }
}

bool Multifrontal::analyzed(const SparseMatrix& lower) const
{
    const Impl& m = *m_impl;
    return lower.isCompressed() && m.outer.size() == at(lower.outerSize()) + 1 &&
           m.inner.size() == at(lower.nonZeros()) &&
           std::equal(m.outer.begin(), m.outer.end(), lower.outerIndexPtr()) &&
           std::equal(m.inner.begin(), m.inner.end(), lower.innerIndexPtr());
}

std::int64_t Multifrontal::factorEntries() const
{
    return m_impl->entries;
}

std::int64_t Multifrontal::bytes() const
{
    constexpr auto kDouble = static_cast<std::int64_t>(sizeof(double));
    // Branches of the tree in parallel hold more fronts than one at a time.
    return kDouble * (m_impl->entries + m_impl->stack + (m_impl->stack / 2)) +
           (static_cast<std::int64_t>(m_impl->entryRow.size()) * 12);
}

double Multifrontal::operations() const
{
    return m_impl->operations;
}

const std::vector<double>& Multifrontal::pivots() const
{
    return m_impl->pivots;
}

const std::vector<std::int32_t>& Multifrontal::order() const
{
    return m_impl->order;
}

namespace {

// Runs `run(node)` for every node after its children, in parallel over the
// tree; `run` returns false to stop everything.
template <typename Nodes, typename Plan, typename Run>
void upTheTree(const Nodes& nodes, const Plan& plan, const Run& run)
{
    std::vector<std::atomic<std::int32_t>> waiting(nodes.size());
    for (std::size_t s = 0; s < nodes.size(); ++s) {
        waiting[s] = static_cast<std::int32_t>(nodes[s].children.size());
    }
    const auto climb = [&](std::int32_t start) {
        // The whole subtree of a small node, in postorder.
        std::int32_t s = start;
        for (std::int32_t k = nodes[at(s)].subtreeFirst; k < s; ++k) {
            if (!run(k)) {
                return;
            }
        }
        while (run(s)) {
            s = nodes[at(s)].parent;
            if (s < 0 || waiting[at(s)].fetch_sub(1) != 1) {
                return;
            }
        }
    };
    if (plan.starts.size() == 1) {
        climb(plan.starts.front());
        return;
    }
    tbb::task_group group;
    for (const std::int32_t start : plan.starts) {
        group.run([&climb, start] { climb(start); });
    }
    group.wait();
}

class Progress final : public Watch
{
public:
    Progress(const RunControl& control, double total)
        : m_control(control)
        , m_total(total)
    {}
    [[nodiscard]] bool stopped() override
    {
        if (!m_stopped && m_control.cancelled()) {
            m_stopped = true;
        }
        return m_stopped;
    }
    void add(double work)
    {
        const std::scoped_lock lock(m_mutex);
        m_done += work;
        const auto now = std::chrono::steady_clock::now();
        if (std::chrono::duration<double>(now - m_last).count() >= kReportSeconds) {
            m_last = now;
            m_control.report({.stage = RunStage::Factorization,
                              .fraction = std::min(1.0, m_done / m_total),
                              .iteration = 0});
        }
    }

private:
    const RunControl& m_control;
    double m_total;
    std::atomic<bool> m_stopped{false};
    std::mutex m_mutex;
    double m_done = 0.0;
    std::chrono::steady_clock::time_point m_last = std::chrono::steady_clock::now();
};

} // namespace

bool Multifrontal::factorize(const SparseMatrix& lower, const RunControl& control, Kernel kernel)
{
    Impl& m = *m_impl;
    m.factor.clear();
    m.factor.resize(m.nodes.size());
    m.pivots.assign(at(m.n), 0.0);
    const double* values = lower.valuePtr();
    std::vector<Buffer> rest(m.nodes.size());
    Progress progress(control, std::max(1.0, m.operations));
    // Per thread: the place of each vertex in the front at hand.
    tbb::enumerable_thread_specific<std::vector<std::int32_t>> places;

    const auto run = [&](std::int32_t s) {
        if (progress.stopped()) {
            return false;
        }
        const Impl::Node& node = m.nodes[at(s)];
        const std::int64_t height = m.height(node);
        const std::int64_t columns = node.columns;
        const std::int64_t rows = node.rows;
        Buffer& own = m.factor[at(s)];
        own = Buffer(new double[at(height * columns)]);
        rest[at(s)] = Buffer(new double[at(rows * rows)]);
        Buffer& schur = rest[at(s)];
        const bool large = height > kLargeFront;
        overRange(columns, large, 16, [&](std::int64_t begin, std::int64_t end) {
            std::fill(own.get() + (begin * height), own.get() + (end * height), 0.0);
        });
        overRange(rows, large, 16, [&](std::int64_t begin, std::int64_t end) {
            std::fill(schur.get() + (begin * rows), schur.get() + (end * rows), 0.0);
        });

        std::vector<std::int32_t>& place = places.local();
        place.resize(m.vertexStart.size());
        std::int32_t next = 0;
        const auto width = [&](std::int32_t v) {
            return static_cast<std::int32_t>(m.vertexStart[at(v) + 1] - m.vertexStart[at(v)]);
        };
        for (std::int32_t v = node.first; v < node.last; ++v) {
            place[at(v)] = next;
            next += width(v);
        }
        for (const std::int32_t v : node.below) {
            place[at(v)] = next;
            next += width(v);
        }
        for (std::int64_t c = 0; c < columns; ++c) {
            double* column = own.get() + (c * height);
            const std::int64_t j = node.firstEquation + c;
            for (auto e = m.entryStart[at(j)]; e < m.entryStart[at(j) + 1]; ++e) {
                const std::int64_t i = m.entryRow[at(e)];
                const std::int32_t v = m.vertexOf[at(i)];
                column[place[at(v)] + (i - m.vertexStart[at(v)])] += values[m.entrySource[at(e)]];
            }
        }
        std::vector<std::int32_t> to;
        for (const std::int32_t c : node.children) {
            const Impl::Node& child = m.nodes[at(c)];
            Buffer& given = rest[at(c)];
            to.clear();
            for (const std::int32_t v : child.below) {
                for (std::int32_t k = 0; k < width(v); ++k) {
                    to.push_back(place[at(v)] + k);
                }
            }
            overRange(child.rows, child.rows > kLargeFront, 16,
                      [&](std::int64_t begin, std::int64_t end) {
                          for (std::int64_t j = begin; j < end; ++j) {
                              const double* from = given.get() + (j * child.rows);
                              const std::int64_t column = to[at(j)];
                              double* into =
                                  column < columns
                                      ? own.get() + (column * height)
                                      : schur.get() + ((column - columns) * rows) - columns;
                              for (std::int64_t i = j; i < child.rows; ++i) {
                                  into[to[at(i)]] += from[i];
                              }
                          }
                      });
            given.reset();
        }
        factorizeFront({.columns = columns, .rows = rows, .factor = own.get(), .rest = schur.get()},
                       std::span(m.pivots).subspan(at(node.firstEquation), at(columns)), kernel,
                       &progress);
        progress.add(node.work);
        return !progress.stopped();
    };
    upTheTree(m.nodes, m.plan(std::max(kTaskWork, m.operations / 400.0), false), run);
    return !progress.stopped();
}

Eigen::MatrixXd Multifrontal::solve(const Eigen::MatrixXd& rhs) const
{
    const Impl& m = *m_impl;
    using Matrix = Eigen::MatrixXd;
    using Stride = Eigen::OuterStride<>;
    using Block = Eigen::Map<const Matrix, 0, Stride>;
    const Eigen::Index lanes = rhs.cols();
    // By columns of right sides within an equation: the values of an equation
    // together would need a transposition at every front.
    Matrix x(rhs.rows(), lanes);
    for (Eigen::Index l = 0; l < lanes; ++l) {
        for (std::int64_t k = 0; k < m.n; ++k) {
            x(k, l) = rhs(m.order[at(k)], l);
        }
    }
    const Impl::Plan plan = m.plan(kSolveTask, true);
    constexpr std::int64_t kRows = 512;

    // L y = b, up the tree: the part for the rows below goes to the parent.
    std::vector<Matrix> given(m.nodes.size());
    upTheTree(m.nodes, plan, [&](std::int32_t s) {
        const Impl::Node& node = m.nodes[at(s)];
        const std::int64_t height = m.height(node);
        auto top = x.middleRows(node.firstEquation, node.columns);
        Matrix& bottom = given[at(s)];
        bottom = Matrix::Zero(node.rows, lanes);
        for (const std::int32_t c : node.children) {
            const Impl::Node& child = m.nodes[at(c)];
            const Matrix& part = given[at(c)];
            for (Eigen::Index l = 0; l < lanes; ++l) {
                std::int64_t from = 0;
                std::int64_t row = 0; // in `bottom`, both lists increasing
                std::size_t q = 0;
                for (const std::int32_t v : child.below) {
                    const std::int64_t width = m.vertexStart[at(v) + 1] - m.vertexStart[at(v)];
                    if (v < node.last) {
                        const std::int64_t first = m.vertexStart[at(v)] - node.firstEquation;
                        for (std::int64_t k = 0; k < width; ++k) {
                            top(first + k, l) += part(from + k, l);
                        }
                    } else {
                        while (node.below[q] != v) {
                            row += m.vertexStart[at(node.below[q]) + 1] -
                                   m.vertexStart[at(node.below[q])];
                            ++q;
                        }
                        for (std::int64_t k = 0; k < width; ++k) {
                            bottom(row + k, l) += part(from + k, l);
                        }
                    }
                    from += width;
                }
            }
            given[at(c)] = Matrix();
        }
        const double* f = m.factor[at(s)].get();
        const bool large = height > kLargeFront;
        for (std::int64_t k = 0; k < node.columns; k += 64) {
            const std::int64_t b = std::min<std::int64_t>(64, node.columns - k);
            const Block triangle(f + k + (k * height), b, b, Stride(height));
            auto now = top.middleRows(k, b);
            triangle.triangularView<Eigen::UnitLower>().solveInPlace(now);
            const std::int64_t left = node.columns - k - b;
            overRange(left, large, kRows, [&](std::int64_t begin, std::int64_t end) {
                const Block under(f + k + b + begin + (k * height), end - begin, b, Stride(height));
                subtractProduct(top.middleRows(k + b + begin, end - begin), under, now);
            });
        }
        overRange(node.rows, large, kRows, [&](std::int64_t begin, std::int64_t end) {
            const Block under(f + node.columns + begin, end - begin, node.columns, Stride(height));
            subtractProduct(bottom.middleRows(begin, end - begin), under, top);
        });
        return true;
    });

    for (std::int64_t k = 0; k < m.n; ++k) {
        const double d = m.pivots[at(k)];
        x.row(k) *= d == 0.0 ? 0.0 : 1.0 / d;
    }

    // L^T x = y, down the tree.
    const auto down = [&](std::int32_t s) {
        const Impl::Node& node = m.nodes[at(s)];
        const std::int64_t height = m.height(node);
        const double* f = m.factor[at(s)].get();
        auto top = x.middleRows(node.firstEquation, node.columns);
        Matrix bottom(node.rows, lanes);
        for (Eigen::Index l = 0; l < lanes; ++l) {
            std::int64_t row = 0;
            for (const std::int32_t v : node.below) {
                for (auto k = m.vertexStart[at(v)]; k < m.vertexStart[at(v) + 1]; ++k) {
                    bottom(row++, l) = x(k, l);
                }
            }
        }
        const bool large = height > kLargeFront;
        overRange(node.columns, large, 32, [&](std::int64_t begin, std::int64_t end) {
            const Block under(f + node.columns + (begin * height), node.rows, end - begin,
                              Stride(height));
            subtractProduct(top.middleRows(begin, end - begin), under.transpose(), bottom);
        });
        for (std::int64_t last = node.columns; last > 0;) {
            const std::int64_t b = std::min<std::int64_t>(64, last);
            const std::int64_t k = last - b;
            auto now = top.middleRows(k, b);
            const std::int64_t left = node.columns - last;
            overRange(left > 0 ? b : 0, large, 8, [&](std::int64_t begin, std::int64_t end) {
                if (left == 0) {
                    return;
                }
                const Block under(f + last + ((k + begin) * height), left, end - begin,
                                  Stride(height));
                subtractProduct(now.middleRows(begin, end - begin), under.transpose(),
                                top.middleRows(last, left));
            });
            const Block triangle(f + k + (k * height), b, b, Stride(height));
            triangle.triangularView<Eigen::UnitLower>().transpose().solveInPlace(now);
            last = k;
        }
    };
    tbb::task_group group;
    const auto descend = [&](const auto& self, std::int32_t start) -> void {
        std::int32_t s = start;
        while (true) {
            const Impl::Node& node = m.nodes[at(s)];
            down(s);
            if (node.children.empty()) {
                return;
            }
            if (plan.inside[at(node.children.front())] != 0 ||
                static_cast<double>(node.subtreeEntries) < kSolveTask) {
                // One task for the whole subtree, the parents first.
                for (std::int32_t k = s - 1; k >= node.subtreeFirst; --k) {
                    down(k);
                }
                return;
            }
            for (std::size_t c = 0; c + 1 < node.children.size(); ++c) {
                group.run([&self, child = node.children[c]] { self(self, child); });
            }
            s = node.children.back();
        }
    };
    for (std::size_t s = 0; s < m.nodes.size(); ++s) {
        if (m.nodes[s].parent < 0) {
            group.run([&descend, s] { descend(descend, static_cast<std::int32_t>(s)); });
        }
    }
    group.wait();

    Matrix result(rhs.rows(), lanes);
    for (Eigen::Index l = 0; l < lanes; ++l) {
        for (std::int64_t k = 0; k < m.n; ++k) {
            result(m.order[at(k)], l) = x(k, l);
        }
    }
    return result;
}

} // namespace fem::core::detail
