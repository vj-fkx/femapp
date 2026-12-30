#include <fem/core/assembler.hpp>

#include <tbb/blocked_range.h>
#include <tbb/enumerable_thread_specific.h>
#include <tbb/parallel_for.h>
#include <tbb/task_arena.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <cstddef>
#include <mutex>
#include <numeric>
#include <optional>
#include <string>
#include <vector>

namespace fem::core {

namespace {

// One element to assemble: its set and its index.
struct Item
{
    std::int32_t set = 0;
    ElementIndex element = 0;
};

// Per-thread work space, created once per thread (no allocation per element).
struct Workspace
{
    Eigen::MatrixXd matrix = Eigen::MatrixXd::Zero(kMaxElementDofs, kMaxElementDofs);
    Eigen::VectorXd vector = Eigen::VectorXd::Zero(kMaxElementDofs);
    std::array<DofIndex, kMaxElementDofs> dofs{};
    ElementNodes nodes;
    // Feature 036: the same over the dofs that the tied ones follow.
    std::vector<DofIndex> tiedDofs;
    Eigen::MatrixXd tiedMatrix;
    Eigen::VectorXd tiedVector;
};

// The matrix, the vector and the dofs of an element as they go into the
// system.
struct Local
{
    std::span<const DofIndex> dofs;
    Eigen::Ref<const Eigen::MatrixXd> matrix;
    Eigen::Ref<const Eigen::VectorXd> vector;

    [[nodiscard]] int size() const { return static_cast<int>(dofs.size()); }
};

// The dofs that `local` goes to: itself, or what the tied ones follow, once
// each.
void followedDofs(const DofMap& dofs, std::span<const DofIndex> local, std::vector<DofIndex>& out)
{
    out.clear();
    for (const DofIndex d : local) {
        if (d < 0) {
            continue;
        }
        if (dofs.isTied(d)) {
            for (const DofTerm& term : dofs.termsOf(d)) {
                out.push_back(term.dof);
            }
        } else {
            out.push_back(d);
        }
    }
    std::ranges::sort(out);
    const auto rest = std::ranges::unique(out);
    out.erase(rest.begin(), rest.end());
}

bool anyTied(const DofMap& dofs, std::span<const DofIndex> local)
{
    return dofs.hasTies() &&
           std::ranges::any_of(local, [&dofs](DofIndex d) { return d >= 0 && dofs.isTied(d); });
}

// ADR 0034: T^t K T and T^t f of the first `size` dofs of the workspace, with
// T the combinations of the tied ones; as they are without any.
Local withTies(const DofMap& dofs, int size, Workspace& ws)
{
    const auto count = static_cast<std::size_t>(size);
    const std::span<const DofIndex> local(ws.dofs.data(), count);
    if (!anyTied(dofs, local)) {
        return {.dofs = local,
                .matrix = ws.matrix.topLeftCorner(size, size),
                .vector = ws.vector.head(size)};
    }
    followedDofs(dofs, local, ws.tiedDofs);
    Eigen::MatrixXd t = Eigen::MatrixXd::Zero(size, static_cast<Eigen::Index>(ws.tiedDofs.size()));
    const auto place = [&ws](DofIndex d) {
        return static_cast<Eigen::Index>(std::ranges::lower_bound(ws.tiedDofs, d) -
                                         ws.tiedDofs.begin());
    };
    for (std::size_t a = 0; a < count; ++a) {
        const DofIndex d = local[a];
        const auto row = static_cast<Eigen::Index>(a);
        if (d < 0) {
            continue;
        }
        if (!dofs.isTied(d)) {
            t(row, place(d)) = 1.0;
            continue;
        }
        for (const DofTerm& term : dofs.termsOf(d)) {
            t(row, place(term.dof)) += term.factor;
        }
    }
    ws.tiedMatrix.noalias() = t.transpose() * (ws.matrix.topLeftCorner(size, size) * t);
    ws.tiedVector.noalias() = t.transpose() * ws.vector.head(size);
    return {.dofs = ws.tiedDofs, .matrix = ws.tiedMatrix, .vector = ws.tiedVector};
}

// `value` at `dof`, or shared among the dofs it follows.
template <typename Put>
void putAt(const DofMap& dofs, DofIndex dof, double value, const Put& put)
{
    if (!dofs.isTied(dof)) {
        put(dof, value);
        return;
    }
    for (const DofTerm& term : dofs.termsOf(dof)) {
        put(term.dof, term.factor * value);
    }
}

// Global dofs of an element, in local order; returns the count.
int elementDofs(const Mesh& mesh, const DofMap& dofs, const ElementFormulation& formulation,
                ElementIndex element, std::array<DofIndex, kMaxElementDofs>& out)
{
    const ElementType type = mesh.elementType(element);
    const auto nodes = mesh.elementNodes(element);
    int count = 0;
    for (std::size_t k = 0; k < nodes.size(); ++k) {
        const DofMask used = formulation.dofsAt(type, static_cast<int>(k));
        for (int t = 0; t < kDofTypeCount; ++t) {
            const auto dofType = static_cast<DofType>(t);
            if ((used & mask(dofType)) != 0) {
                out.at(static_cast<std::size_t>(count++)) =
                    dofs.find(nodes[k], dofType).value_or(-1);
            }
        }
    }
    return count;
}

void fillNodes(const Mesh& mesh, ElementIndex element, ElementNodes& out)
{
    out.type = mesh.elementType(element);
    const auto nodes = mesh.elementNodes(element);
    out.count = static_cast<int>(nodes.size());
    for (std::size_t k = 0; k < nodes.size() && k < out.x.size(); ++k) {
        out.x.at(k) = mesh.nodeCoordinates(nodes[k]);
    }
}

std::vector<Item> itemsOf(std::span<const ElementSet> sets)
{
    std::vector<Item> items;
    for (std::size_t s = 0; s < sets.size(); ++s) {
        for (const ElementIndex e : sets[s].elements) {
            items.push_back({.set = static_cast<std::int32_t>(s), .element = e});
        }
    }
    return items;
}

// Greedy colouring: elements of one colour share no node (design 006 §5.5).
// Returns the items grouped by colour and the start of each colour.
struct Colouring
{
    std::vector<Item> items;
    std::vector<std::size_t> start; // size colours + 1
};

constexpr int kColourWords = 4; // up to 256 colours

Expected<Colouring> colour(const Mesh& mesh, const std::vector<Item>& items)
{
    std::vector<std::array<std::uint64_t, kColourWords>> used(
        static_cast<std::size_t>(mesh.nodeCount()), std::array<std::uint64_t, kColourWords>{});
    std::vector<int> colourOf(items.size(), 0);
    int colours = 0;
    for (std::size_t i = 0; i < items.size(); ++i) {
        std::array<std::uint64_t, kColourWords> taken{};
        const auto nodes = mesh.elementNodes(items[i].element);
        for (const NodeIndex n : nodes) {
            const auto& u = used[static_cast<std::size_t>(n)];
            for (std::size_t w = 0; w < kColourWords; ++w) {
                taken.at(w) |= u.at(w);
            }
        }
        int c = -1;
        for (std::size_t w = 0; w < kColourWords && c < 0; ++w) {
            if (taken.at(w) != ~std::uint64_t{0}) {
                const std::uint64_t free = ~taken.at(w);
                c = static_cast<int>(w * 64) + std::countr_zero(free);
            }
        }
        if (c < 0) {
            return makeError("The mesh needs too many element colours for parallel assembly.");
        }
        for (const NodeIndex n : nodes) {
            used[static_cast<std::size_t>(n)].at(static_cast<std::size_t>(c / 64)) |=
                std::uint64_t{1} << static_cast<unsigned>(c % 64);
        }
        colourOf[i] = c;
        colours = std::max(colours, c + 1);
    }
    Colouring result;
    result.start.assign(static_cast<std::size_t>(colours) + 1, 0);
    for (const int c : colourOf) {
        ++result.start[static_cast<std::size_t>(c) + 1];
    }
    for (std::size_t c = 1; c < result.start.size(); ++c) {
        result.start[c] += result.start[c - 1];
    }
    result.items.resize(items.size());
    std::vector<std::size_t> next(result.start.begin(), result.start.end() - 1);
    for (std::size_t i = 0; i < items.size(); ++i) {
        result.items[next[static_cast<std::size_t>(colourOf[i])]++] = items[i];
    }
    return result;
}

// Runs `work` over every element, colour by colour, in parallel within a
// colour. Stops at the first element error. With a control (REQ-011-09),
// each block checks the cancel flag first and reports the fraction of
// elements done in `stage` after its work.
// Feature 036: the elements with tied dofs go last, one after the other: they
// write to the nodes that those follow, which the colours do not know.
template <typename Work>
Expected<void> forEachElement(const Mesh& mesh, const DofMap& dofs,
                              std::span<const ElementSet> sets, int threads,
                              const RunControl* control, RunStage stage, Work&& work)
{
    std::vector<Item> items = itemsOf(sets);
    std::vector<Item> tied;
    if (dofs.hasTies()) {
        std::array<DofIndex, kMaxElementDofs> local{};
        const auto hasTied = [&](const Item& item) {
            const int size =
                elementDofs(mesh, dofs, *sets[static_cast<std::size_t>(item.set)].formulation,
                            item.element, local);
            return anyTied(dofs, std::span(local).first(static_cast<std::size_t>(size)));
        };
        const auto last = std::ranges::stable_partition(
            items, [&hasTied](const Item& item) { return !hasTied(item); });
        tied.assign(last.begin(), last.end());
        items.erase(last.begin(), last.end());
    }
    const auto coloured = colour(mesh, items);
    if (!coloured) {
        return tl::unexpected(coloured.error());
    }
    tbb::enumerable_thread_specific<Workspace> workspaces;
    std::atomic<bool> failed{false};
    std::mutex errorMutex;
    std::optional<Error> firstError;
    const bool watched =
        control != nullptr && (control->cancel != nullptr || control->progress != nullptr);
    const std::size_t total = coloured->items.size();
    std::atomic<std::size_t> finished{0};

    tbb::task_arena arena(threads > 0 ? threads : tbb::task_arena::automatic);
    arena.execute([&] {
        for (std::size_t c = 0; c + 1 < coloured->start.size() && !failed; ++c) {
            const std::size_t begin = coloured->start[c];
            const std::size_t end = coloured->start[c + 1];
            tbb::parallel_for(
                tbb::blocked_range<std::size_t>(begin, end),
                [&](const tbb::blocked_range<std::size_t>& range) {
                    if (watched && control->cancelled()) {
                        failed = true;
                        return;
                    }
                    Workspace& ws = workspaces.local();
                    for (std::size_t i = range.begin(); i != range.end(); ++i) {
                        if (failed) {
                            return;
                        }
                        const Item& item = coloured->items[i];
                        const ElementSet& set = sets[static_cast<std::size_t>(item.set)];
                        auto result = work(set, item.element, ws);
                        if (!result) {
                            const std::scoped_lock lock(errorMutex);
                            if (!firstError) {
                                firstError =
                                    Error{.message = "Element " +
                                                     std::to_string(mesh.elementId(item.element)) +
                                                     ": " + result.error().message,
                                          .cancelled = false};
                            }
                            failed = true;
                            return;
                        }
                    }
                    if (watched) {
                        const std::size_t done = finished.fetch_add(range.size()) + range.size();
                        control->report(
                            {.stage = stage,
                             .fraction = static_cast<double>(done) / static_cast<double>(total),
                             .iteration = 0});
                    }
                });
        }
    });
    if (firstError) {
        return tl::unexpected(*firstError);
    }
    Workspace ws;
    for (const Item& item : tied) {
        if (watched && control->cancelled()) {
            return makeCancelled();
        }
        if (auto result = work(sets[static_cast<std::size_t>(item.set)], item.element, ws);
            !result) {
            return makeError("Element " + std::to_string(mesh.elementId(item.element)) + ": " +
                             result.error().message);
        }
    }
    if (watched && control->cancelled()) {
        return makeCancelled();
    }
    return {};
}

// Computes the local matrix and vector of an element into the workspace;
// returns the number of local dofs.
Expected<int> computeLocal(const Mesh& mesh, const DofMap& dofs, const ElementSet& set,
                           ElementIndex element, Workspace& ws)
{
    const int size = elementDofs(mesh, dofs, *set.formulation, element, ws.dofs);
    fillNodes(mesh, element, ws.nodes);
    auto matrix = ws.matrix.topLeftCorner(size, size);
    auto vector = ws.vector.head(size);
    matrix.setZero();
    vector.setZero();
    auto computed = set.formulation->compute(ws.nodes, element, matrix, vector);
    if (!computed) {
        return tl::unexpected(computed.error());
    }
    return size;
}

// The same for the mass matrix (REQ-032-08).
Expected<int> computeMass(const Mesh& mesh, const DofMap& dofs, const ElementSet& set,
                          ElementIndex element, MassKind kind, Workspace& ws)
{
    const int size = elementDofs(mesh, dofs, *set.formulation, element, ws.dofs);
    fillNodes(mesh, element, ws.nodes);
    auto matrix = ws.matrix.topLeftCorner(size, size);
    matrix.setZero();
    auto computed = set.formulation->mass(ws.nodes, element, kind, matrix);
    if (!computed) {
        return tl::unexpected(computed.error());
    }
    return size;
}

// Runs `run(begin, end)` over [0, count) in parallel.
template <typename Run>
void overBlocks(std::size_t count, const Run& run)
{
    tbb::parallel_for(
        tbb::blocked_range<std::size_t>(0, count, 256),
        [&](const tbb::blocked_range<std::size_t>& range) { run(range.begin(), range.end()); });
}

// The equations of every element, one list after the other (REQ-038-13).
struct EquationLists
{
    std::vector<std::int64_t> start; // per element, into equations
    std::vector<std::int32_t> equations;
    std::vector<std::uint8_t> tied; // per element: over the dofs that it follows
};

EquationLists equationLists(const Mesh& mesh, const DofMap& dofs, std::span<const ElementSet> sets,
                            const std::vector<Item>& items)
{
    EquationLists lists;
    lists.start.assign(items.size() + 1, 0);
    lists.tied.assign(items.size(), 0);
    // Calls use(equation) for each equation of the element.
    const auto visit = [&](std::size_t i, std::vector<DofIndex>& followed, const auto& use) {
        std::array<DofIndex, kMaxElementDofs> local{};
        const ElementSet& set = sets[static_cast<std::size_t>(items[i].set)];
        const int size = elementDofs(mesh, dofs, *set.formulation, items[i].element, local);
        std::span<const DofIndex> of(local.data(), static_cast<std::size_t>(size));
        if (anyTied(dofs, of)) {
            lists.tied[i] = 1;
            followedDofs(dofs, of, followed);
            of = followed;
        }
        for (const DofIndex d : of) {
            if (const std::int32_t equation = d < 0 ? -1 : dofs.equation(d); equation >= 0) {
                use(equation);
            }
        }
    };
    overBlocks(items.size(), [&](std::size_t begin, std::size_t end) {
        std::vector<DofIndex> followed;
        for (std::size_t i = begin; i < end; ++i) {
            visit(i, followed, [&](std::int32_t) { ++lists.start[i + 1]; });
        }
    });
    std::partial_sum(lists.start.begin(), lists.start.end(), lists.start.begin());
    lists.equations.resize(static_cast<std::size_t>(lists.start.back()));
    overBlocks(items.size(), [&](std::size_t begin, std::size_t end) {
        std::vector<DofIndex> followed;
        for (std::size_t i = begin; i < end; ++i) {
            auto to = static_cast<std::size_t>(lists.start[i]);
            visit(i, followed, [&](std::int32_t equation) { lists.equations[to++] = equation; });
        }
    });
    return lists;
}

// Lower triangle pattern: in each column, the rows of the elements that have
// it, sorted and unique; with `nodeBlocks`, only those of its own node (but a
// tied dof couples the nodes it follows, in a lumped mass too).
SparseMatrix pattern(const Mesh& mesh, const DofMap& dofs, std::span<const ElementSet> sets,
                     bool nodeBlocks = false)
{
    const std::vector<Item> items = itemsOf(sets);
    const EquationLists lists = equationLists(mesh, dofs, sets, items);
    const std::int32_t n = dofs.freeCount();
    const auto columns = static_cast<std::size_t>(n);
    // The elements of each equation, increasing.
    std::vector<std::int64_t> ownerStart(columns + 1, 0);
    for (const std::int32_t equation : lists.equations) {
        ++ownerStart[static_cast<std::size_t>(equation) + 1];
    }
    std::partial_sum(ownerStart.begin(), ownerStart.end(), ownerStart.begin());
    std::vector<std::int32_t> owners(lists.equations.size());
    {
        std::vector<std::int64_t> next(ownerStart.begin(), ownerStart.end() - 1);
        for (std::size_t i = 0; i < items.size(); ++i) {
            for (auto k = lists.start[i]; k < lists.start[i + 1]; ++k) {
                const auto equation =
                    static_cast<std::size_t>(lists.equations[static_cast<std::size_t>(k)]);
                owners[static_cast<std::size_t>(next[equation]++)] = static_cast<std::int32_t>(i);
            }
        }
    }
    std::vector<NodeIndex> nodeOf;
    if (nodeBlocks) {
        nodeOf.resize(columns);
        for (DofIndex d = 0; d < dofs.size(); ++d) {
            if (const std::int32_t equation = dofs.equation(d); equation >= 0) {
                nodeOf[static_cast<std::size_t>(equation)] = dofs.nodeOf(d);
            }
        }
    }
    const auto ownersOf = [&](std::size_t column) {
        return std::span(owners).subspan(
            static_cast<std::size_t>(ownerStart[column]),
            static_cast<std::size_t>(ownerStart[column + 1] - ownerStart[column]));
    };

    // Blocks of columns, each with its rows; put together at the end.
    constexpr std::size_t kColumns = 2048;
    const std::size_t blocks = (columns + kColumns - 1) / kColumns;
    std::vector<std::vector<std::int32_t>> rowsOf(blocks);
    std::vector<std::int32_t> count(columns, 0);
    tbb::enumerable_thread_specific<std::vector<std::int32_t>> marks(
        [&] { return std::vector<std::int32_t>(columns, -1); });
    tbb::parallel_for(std::size_t{0}, blocks, [&](std::size_t block) {
        std::vector<std::int32_t>& rows = rowsOf[block];
        std::vector<std::int32_t>& mark = marks.local();
        const std::size_t first = block * kColumns;
        const std::size_t last = std::min(columns, first + kColumns);
        std::size_t before = 0; // the rows of the column before
        for (std::size_t column = first; column < last; ++column) {
            const auto name = static_cast<std::int32_t>(column);
            const std::size_t begin = rows.size();
            // The dofs of a node have the same elements: the rows of the
            // column before, without its first one, the diagonal.
            if (!nodeBlocks && column > first &&
                std::ranges::equal(ownersOf(column), ownersOf(column - 1))) {
                rows.resize(begin + (begin - before) - 1);
                std::copy(rows.begin() + static_cast<std::ptrdiff_t>(before) + 1,
                          rows.begin() + static_cast<std::ptrdiff_t>(begin),
                          rows.begin() + static_cast<std::ptrdiff_t>(begin));
            } else {
                mark[column] = name;
                rows.push_back(name);
                for (const std::int32_t owner : ownersOf(column)) {
                    const auto i = static_cast<std::size_t>(owner);
                    const bool blocked = nodeBlocks && lists.tied[i] == 0;
                    for (auto k = lists.start[i]; k < lists.start[i + 1]; ++k) {
                        const std::int32_t row = lists.equations[static_cast<std::size_t>(k)];
                        const auto r = static_cast<std::size_t>(row);
                        if (row > name && mark[r] != name &&
                            (!blocked || nodeOf[r] == nodeOf[column])) {
                            mark[r] = name;
                            rows.push_back(row);
                        }
                    }
                }
                std::sort(rows.begin() + static_cast<std::ptrdiff_t>(begin), rows.end());
            }
            count[column] = static_cast<std::int32_t>(rows.size() - begin);
            before = begin;
        }
    });

    SparseMatrix matrix(n, n);
    std::int32_t* outer = matrix.outerIndexPtr();
    outer[0] = 0;
    for (std::size_t c = 0; c < columns; ++c) {
        outer[c + 1] = outer[c] + count[c];
    }
    matrix.resizeNonZeros(outer[n]);
    std::int32_t* inner = matrix.innerIndexPtr();
    double* values = matrix.valuePtr();
    tbb::parallel_for(std::size_t{0}, blocks, [&](std::size_t block) {
        const std::int32_t to = outer[block * kColumns];
        std::ranges::copy(rowsOf[block], inner + to);
        std::fill_n(values + to, rowsOf[block].size(), 0.0);
        rowsOf[block] = {};
    });
    return matrix;
}

// Position of (row, column) in the compressed lower triangle. `last` is the
// row looked up before in this column and its place: the dofs of a node follow
// each other.
struct Place
{
    std::int32_t row = -2;
    std::int32_t at = 0;
};
double& entry(SparseMatrix& matrix, std::int32_t row, std::int32_t column, Place& last)
{
    const std::int32_t* inner = matrix.innerIndexPtr();
    const std::int32_t end = matrix.outerIndexPtr()[column + 1];
    if (row == last.row + 1 && last.at + 1 < end && inner[last.at + 1] == row) {
        last = {.row = row, .at = last.at + 1};
    } else {
        const std::int32_t begin = matrix.outerIndexPtr()[column];
        last = {.row = row,
                .at = static_cast<std::int32_t>(std::lower_bound(inner + begin, inner + end, row) -
                                                inner)};
    }
    return matrix.valuePtr()[last.at];
}

} // namespace

Expected<AssembledSystem> assemble(const Mesh& mesh, const DofMap& dofs,
                                   std::span<const ElementSet> sets,
                                   std::span<const NodalLoad> loads, int threads,
                                   const RunControl* control, Eigen::VectorXd* applied)
{
    AssembledSystem system;
    const std::int32_t n = dofs.freeCount(); // numbers the equations before going parallel
    tbb::task_arena arena(threads > 0 ? threads : tbb::task_arena::automatic);
    arena.execute([&] { system.matrix = pattern(mesh, dofs, sets); });
    system.rhs = Eigen::VectorXd::Zero(n);
    if (applied != nullptr) {
        *applied = Eigen::VectorXd::Zero(dofs.size());
    }

    auto done = forEachElement(
        mesh, dofs, sets, threads, control, RunStage::Assembly,
        [&](const ElementSet& set, ElementIndex element, Workspace& ws) -> Expected<void> {
            const auto size = computeLocal(mesh, dofs, set, element, ws);
            if (!size) {
                return tl::unexpected(size.error());
            }
            const Local local = withTies(dofs, *size, ws);
            std::array<std::int32_t, kMaxElementDofs> few{};
            std::vector<std::int32_t> many;
            std::span<std::int32_t> equations(few);
            if (local.dofs.size() > few.size()) {
                many.resize(local.dofs.size()); // the dofs that tied ones follow
                equations = many;
            }
            for (int a = 0; a < local.size(); ++a) {
                const DofIndex da = local.dofs[static_cast<std::size_t>(a)];
                equations[static_cast<std::size_t>(a)] = dofs.equation(da);
                if (applied != nullptr) {
                    (*applied)[da] += local.vector[a]; // colours: no other element writes here
                }
                if (const std::int32_t row = dofs.equation(da); row >= 0) {
                    system.rhs[row] += local.vector[a];
                }
            }
            for (int b = 0; b < local.size(); ++b) {
                const std::int32_t column = equations[static_cast<std::size_t>(b)];
                // REQ-006-10: settlements on the right side.
                const double settled =
                    column < 0 ? dofs.prescribedValue(local.dofs[static_cast<std::size_t>(b)])
                               : 0.0;
                if (column < 0 && settled == 0.0) {
                    continue;
                }
                Place place;
                for (int a = 0; a < local.size(); ++a) {
                    const std::int32_t row = equations[static_cast<std::size_t>(a)];
                    if (column < 0) {
                        if (row >= 0) {
                            system.rhs[row] -= local.matrix(a, b) * settled;
                        }
                    } else if (row >= column) {
                        entry(system.matrix, row, column, place) += local.matrix(a, b);
                    }
                }
            }
            return {};
        });
    if (!done) {
        return tl::unexpected(done.error());
    }

    // REQ-006-14
    for (const NodalLoad& load : loads) {
        const auto dof = dofs.find(load.node, load.type);
        if (!dof) {
            return makeError("Node " + std::to_string(mesh.nodeId(load.node)) + " has no dof " +
                             std::string(dofName(load.type)) + " for a load.");
        }
        putAt(dofs, *dof, load.value, [&](DofIndex d, double value) {
            if (applied != nullptr) {
                (*applied)[d] += value;
            }
            if (const std::int32_t row = dofs.equation(d); row >= 0) {
                system.rhs[row] += value;
            }
        });
    }
    return system;
}

Expected<SparseMatrix> assembleMass(const Mesh& mesh, const DofMap& dofs,
                                    std::span<const ElementSet> sets, MassKind kind, int threads,
                                    const RunControl* control)
{
    (void)dofs.freeCount(); // numbers the equations before going parallel
    const bool lumped = kind == MassKind::Lumped;
    SparseMatrix matrix;
    tbb::task_arena arena(threads > 0 ? threads : tbb::task_arena::automatic);
    arena.execute([&] { matrix = pattern(mesh, dofs, sets, lumped); });
    auto done = forEachElement(
        mesh, dofs, sets, threads, control, RunStage::Assembly,
        [&](const ElementSet& set, ElementIndex element, Workspace& ws) -> Expected<void> {
            const auto size = computeMass(mesh, dofs, set, element, kind, ws);
            if (!size) {
                return tl::unexpected(size.error());
            }
            const Local local = withTies(dofs, *size, ws);
            for (int a = 0; a < local.size(); ++a) {
                const std::int32_t row = dofs.equation(local.dofs[static_cast<std::size_t>(a)]);
                if (row < 0) {
                    continue;
                }
                for (int b = 0; b < local.size(); ++b) {
                    Place place;
                    const double value = local.matrix(a, b);
                    const std::int32_t column =
                        dofs.equation(local.dofs[static_cast<std::size_t>(b)]);
                    if (value != 0.0 && column >= 0 && row >= column) {
                        entry(matrix, row, column, place) += value;
                    }
                }
            }
            return {};
        });
    if (!done) {
        return tl::unexpected(done.error());
    }
    // The components of a node are seldom coupled: only what is there stays.
    matrix.prune([](const auto& row, const auto& column, double value) {
        return row == column || value != 0.0;
    });
    return matrix;
}

Expected<Eigen::MatrixXd> massTimes(const Mesh& mesh, const DofMap& dofs,
                                    std::span<const ElementSet> sets, MassKind kind,
                                    const Eigen::MatrixXd& values, int threads,
                                    const RunControl* control)
{
    Eigen::MatrixXd result = Eigen::MatrixXd::Zero(values.rows(), values.cols());
    auto done = forEachElement(
        mesh, dofs, sets, threads, control, RunStage::Assembly,
        [&](const ElementSet& set, ElementIndex element, Workspace& ws) -> Expected<void> {
            const auto size = computeMass(mesh, dofs, set, element, kind, ws);
            if (!size) {
                return tl::unexpected(size.error());
            }
            const Local local = withTies(dofs, *size, ws);
            for (int a = 0; a < local.size(); ++a) {
                const DofIndex da = local.dofs[static_cast<std::size_t>(a)];
                for (int b = 0; b < local.size(); ++b) {
                    // Colours: no other element writes to this row now.
                    result.row(da) +=
                        local.matrix(a, b) * values.row(local.dofs[static_cast<std::size_t>(b)]);
                }
            }
            return {};
        });
    if (!done) {
        return tl::unexpected(done.error());
    }
    return result;
}

Expected<MassMoments> massMoments(const Mesh& mesh, const DofMap& dofs,
                                  std::span<const ElementSet> sets, int threads)
{
    // By element, summed in order: the same with any number of threads.
    std::vector<Eigen::Vector4d> parts(static_cast<std::size_t>(mesh.elementCount()),
                                       Eigen::Vector4d::Zero());
    auto done = forEachElement(
        mesh, dofs, sets, threads, nullptr, RunStage::Assembly,
        [&](const ElementSet& set, ElementIndex element, Workspace& ws) -> Expected<void> {
            const auto size = computeMass(mesh, dofs, set, element, MassKind::Consistent, ws);
            if (!size) {
                return tl::unexpected(size.error());
            }
            // The rigid motions, about the first node: the translations along
            // x and y and the rotations about x and z.
            const Eigen::Vector3d origin = ws.nodes.x[0];
            using Motions = Eigen::Matrix<double, Eigen::Dynamic, 4, 0, kMaxElementDofs, 4>;
            Motions r = Motions::Zero(*size, 4);
            bool spatial = false;
            for (int a = 0; a < *size; ++a) {
                const DofIndex da = ws.dofs.at(static_cast<std::size_t>(a));
                const Eigen::Vector3d d = mesh.nodeCoordinates(dofs.nodeOf(da)) - origin;
                switch (dofs.typeOf(da)) {
                case DofType::U:
                    r.row(a) << 1.0, 0.0, 0.0, -d.y();
                    break;
                case DofType::V:
                    r.row(a) << 0.0, 1.0, -d.z(), d.x();
                    break;
                case DofType::W:
                    r(a, 2) = d.y();
                    spatial = true;
                    break;
                case DofType::RX:
                    r(a, 2) = 1.0;
                    break;
                case DofType::RZ:
                    r(a, 3) = 1.0;
                    break;
                default:
                    break;
                }
            }
            const Eigen::Matrix4d m = r.transpose() * ws.matrix.topLeftCorner(*size, *size) * r;
            const double mass = m(1, 1);
            const Eigen::Vector3d moment(m(1, 3), -m(0, 3), spatial ? -m(1, 2) : 0.0);
            parts[static_cast<std::size_t>(element)] << mass, moment + mass * origin;
            return {};
        });
    if (!done) {
        return tl::unexpected(done.error());
    }
    MassMoments total;
    for (const Eigen::Vector4d& part : parts) {
        total.mass += part(0);
        total.first += part.tail<3>();
    }
    return total;
}

Expected<Eigen::VectorXd> reactions(const Mesh& mesh, const DofMap& dofs,
                                    std::span<const ElementSet> sets,
                                    std::span<const NodalLoad> loads, const Eigen::VectorXd& values,
                                    int threads, const RunControl* control,
                                    Eigen::VectorXd* applied)
{
    Eigen::VectorXd result = Eigen::VectorXd::Zero(dofs.size());
    if (applied != nullptr) {
        *applied = Eigen::VectorXd::Zero(dofs.size());
    }
    auto done = forEachElement(
        mesh, dofs, sets, threads, control, RunStage::Recovery,
        [&](const ElementSet& set, ElementIndex element, Workspace& ws) -> Expected<void> {
            if (applied == nullptr) {
                // REQ-038-13: only the elements at a support have a part.
                const int count = elementDofs(mesh, dofs, *set.formulation, element, ws.dofs);
                followedDofs(dofs, std::span(ws.dofs).first(static_cast<std::size_t>(count)),
                             ws.tiedDofs);
                if (std::ranges::none_of(ws.tiedDofs,
                                         [&dofs](DofIndex d) { return dofs.isPrescribed(d); })) {
                    return {};
                }
            }
            const auto size = computeLocal(mesh, dofs, set, element, ws);
            if (!size) {
                return tl::unexpected(size.error());
            }
            const Local local = withTies(dofs, *size, ws);
            for (int a = 0; a < local.size(); ++a) {
                const DofIndex da = local.dofs[static_cast<std::size_t>(a)];
                if (applied != nullptr) {
                    (*applied)[da] += local.vector[a]; // colours: no other element writes here
                }
                if (!dofs.isPrescribed(da)) {
                    continue;
                }
                double force = -local.vector[a];
                for (int b = 0; b < local.size(); ++b) {
                    force += local.matrix(a, b) * values[local.dofs[static_cast<std::size_t>(b)]];
                }
                result[da] += force;
            }
            return {};
        });
    if (!done) {
        return tl::unexpected(done.error());
    }
    for (const NodalLoad& load : loads) {
        const auto dof = dofs.find(load.node, load.type);
        if (!dof) {
            continue;
        }
        putAt(dofs, *dof, load.value, [&](DofIndex d, double value) {
            if (applied != nullptr) {
                (*applied)[d] += value;
            }
            if (dofs.isPrescribed(d)) {
                result[d] -= value;
            }
        });
    }
    return result;
}

Expected<RowMatrix> prescribedRows(const Mesh& mesh, const DofMap& dofs,
                                   std::span<const ElementSet> sets, std::optional<MassKind> mass,
                                   const RunControl* control)
{
    Workspace ws;
    std::vector<Eigen::Triplet<double, std::int32_t>> entries;
    for (const Item& item : itemsOf(sets)) {
        // Few elements touch a support: one after the other.
        const ElementSet& set = sets[static_cast<std::size_t>(item.set)];
        const int count = elementDofs(mesh, dofs, *set.formulation, item.element, ws.dofs);
        followedDofs(dofs, std::span(ws.dofs).first(static_cast<std::size_t>(count)), ws.tiedDofs);
        if (std::ranges::none_of(ws.tiedDofs,
                                 [&dofs](DofIndex d) { return dofs.isPrescribed(d); })) {
            continue;
        }
        if (control != nullptr && control->cancelled()) {
            return makeCancelled();
        }
        const auto size = mass ? computeMass(mesh, dofs, set, item.element, *mass, ws)
                               : computeLocal(mesh, dofs, set, item.element, ws);
        if (!size) {
            return makeError("Element " + std::to_string(mesh.elementId(item.element)) + ": " +
                             size.error().message);
        }
        const Local local = withTies(dofs, *size, ws);
        for (int a = 0; a < local.size(); ++a) {
            const DofIndex da = local.dofs[static_cast<std::size_t>(a)];
            if (!dofs.isPrescribed(da)) {
                continue;
            }
            for (int b = 0; b < local.size(); ++b) {
                if (const double value = local.matrix(a, b); value != 0.0) {
                    entries.emplace_back(da, local.dofs[static_cast<std::size_t>(b)], value);
                }
            }
        }
    }
    RowMatrix rows(dofs.size(), dofs.size());
    rows.setFromTriplets(entries.begin(), entries.end());
    return rows;
}

Expected<std::vector<double>> elementEnergies(const Mesh& mesh, const DofMap& dofs,
                                              std::span<const ElementSet> sets,
                                              const Eigen::VectorXd& values, int threads)
{
    std::vector<double> energies(static_cast<std::size_t>(mesh.elementCount()), 0.0);
    auto done = forEachElement(
        mesh, dofs, sets, threads, nullptr, RunStage::Recovery,
        [&](const ElementSet& set, ElementIndex element, Workspace& ws) -> Expected<void> {
            const auto size = computeLocal(mesh, dofs, set, element, ws);
            if (!size) {
                return tl::unexpected(size.error());
            }
            Eigen::Matrix<double, Eigen::Dynamic, 1, 0, kMaxElementDofs, 1> local(*size);
            for (int a = 0; a < *size; ++a) {
                const DofIndex da = ws.dofs.at(static_cast<std::size_t>(a));
                local[a] = da < 0 ? 0.0 : values[da];
            }
            energies[static_cast<std::size_t>(element)] =
                local.dot(ws.matrix.topLeftCorner(*size, *size) * local);
            return {};
        });
    if (!done) {
        return tl::unexpected(done.error());
    }
    return energies;
}

} // namespace fem::core
