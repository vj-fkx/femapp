#pragma once

// Feature 035: structured shell meshes and their solution straight from the
// element (assemble() and SparseCholesky), without the static analysis.

#include <fem/core/assembler.hpp>
#include <fem/core/dof_map.hpp>
#include <fem/core/element_formulation.hpp>
#include <fem/core/linear_solver.hpp>
#include <fem/core/mesh.hpp>
#include <fem/core/mesh_builder.hpp>
#include <fem/core/shell_element.hpp>

#include <catch2/catch_test_macros.hpp>

#include <Eigen/Core>
#include <array>
#include <cstddef>
#include <cstdint>
#include <initializer_list>
#include <memory>
#include <numeric>
#include <string>
#include <utility>
#include <vector>

namespace fem::core::test {

enum class ShellMesh : std::uint8_t { Quad4, Tri3, Mixed };

[[nodiscard]] inline std::string nameOf(ShellMesh kind)
{
    return kind == ShellMesh::Quad4 ? "Quad4" : kind == ShellMesh::Tri3 ? "Tri3" : "mixed";
}

[[nodiscard]] inline ElementNodes elementNodes(const std::vector<Eigen::Vector3d>& x)
{
    ElementNodes nodes;
    nodes.type = x.size() == 3 ? ElementType::Tri3 : ElementType::Quad4;
    nodes.count = static_cast<int>(x.size());
    for (std::size_t i = 0; i < x.size(); ++i) {
        nodes.x.at(i) = x[i];
    }
    return nodes;
}

struct Support
{
    int node = 0;
    DofType type = DofType::U;
    double value = 0.0;
};

class ShellModel
{
public:
    std::vector<Eigen::Vector3d> nodes;
    std::vector<std::vector<int>> elements;
    std::vector<ShellData> data; // per element
    std::vector<Support> supports;
    std::vector<NodalLoad> loads;

    // A quadrilateral, or the two triangles of its diagonal 0-2.
    void addCell(const std::array<int, 4>& c, bool split)
    {
        if (split) {
            elements.push_back({c[0], c[1], c[2]});
            elements.push_back({c[0], c[2], c[3]});
        } else {
            elements.push_back({c[0], c[1], c[2], c[3]});
        }
    }
    void support(int node, std::initializer_list<DofType> types)
    {
        for (const DofType type : types) {
            supports.push_back({.node = node, .type = type});
        }
    }
    void clamp(int node)
    {
        support(node, {DofType::U, DofType::V, DofType::W, DofType::RX, DofType::RY, DofType::RZ});
    }
    [[nodiscard]] ElementNodes nodesOf(std::size_t element) const
    {
        std::vector<Eigen::Vector3d> x;
        for (const int n : elements[element]) {
            x.push_back(nodes[static_cast<std::size_t>(n)]);
        }
        return elementNodes(x);
    }

    // The mesh, its dofs and its elements, in the order of the types.
    struct Problem
    {
        Mesh mesh;
        DofMap dofs;
        std::vector<ShellData> data; // per ElementIndex
        std::vector<ElementIndex> all;
        std::unique_ptr<ShellElement> element;
        std::vector<ElementSet> sets;
    };
    [[nodiscard]] std::unique_ptr<Problem> prepare() const
    {
        auto out = std::make_unique<Problem>();
        MeshBuilder builder;
        for (std::size_t i = 0; i < nodes.size(); ++i) {
            REQUIRE(builder.addNode(static_cast<ExternalId>(i) + 1, nodes[i]).has_value());
        }
        for (const std::size_t corners : {3U, 4U}) { // the order of the blocks
            for (std::size_t e = 0; e < elements.size(); ++e) {
                if (elements[e].size() != corners) {
                    continue;
                }
                std::vector<ExternalId> ids;
                for (const int n : elements[e]) {
                    ids.push_back(static_cast<ExternalId>(n) + 1);
                }
                REQUIRE(builder
                            .addElement(corners == 3 ? ElementType::Tri3 : ElementType::Quad4,
                                        static_cast<ExternalId>(e) + 1, ids)
                            .has_value());
                out->data.push_back(data.size() == 1 ? data[0] : data[e]);
            }
        }
        auto mesh = builder.build();
        REQUIRE(mesh.has_value());
        out->mesh = std::move(*mesh);
        out->all.resize(elements.size());
        std::iota(out->all.begin(), out->all.end(), 0);
        out->element = std::make_unique<ShellElement>(out->data);
        out->sets = {{.elements = out->all, .formulation = out->element.get()}};
        out->dofs = DofMap::build(out->mesh, out->sets);
        for (const Support& s : supports) {
            REQUIRE(out->dofs.prescribe(s.node, s.type, s.value).has_value());
        }
        return out;
    }

    // u, v, w, rx, ry, rz of every node.
    [[nodiscard]] std::vector<ShellMotion> solve() const
    {
        const auto problem = prepare();
        const auto system = assemble(problem->mesh, problem->dofs, problem->sets, loads);
        if (!system) {
            FAIL(system.error().message);
        }
        std::vector<ShellMotion> motions(nodes.size(), ShellMotion::Zero());
        Eigen::VectorXd u;
        if (problem->dofs.freeCount() > 0) {
            SparseCholesky solver;
            const auto factorized = solver.factorize(system->matrix);
            if (!factorized) {
                FAIL(factorized.error().message);
            }
            u = solver.solve(system->rhs).value();
        }
        for (DofIndex d = 0; d < problem->dofs.size(); ++d) {
            const auto eq = problem->dofs.equation(d);
            motions[static_cast<std::size_t>(problem->dofs.nodeOf(d))](static_cast<Eigen::Index>(
                problem->dofs.typeOf(d))) = eq >= 0 ? u[eq] : problem->dofs.prescribedValue(d);
        }
        return motions;
    }
};

// nx x ny cells over the unit square, `at` giving the position of (s, t).
// Node (i, j) is j (nx + 1) + i. In a mixed mesh every other cell is split.
template <class At>
[[nodiscard]] ShellModel shellGrid(int nx, int ny, ShellMesh kind, const At& at)
{
    ShellModel model;
    for (int j = 0; j <= ny; ++j) {
        for (int i = 0; i <= nx; ++i) {
            model.nodes.push_back(at(static_cast<double>(i) / nx, static_cast<double>(j) / ny));
        }
    }
    const auto node = [nx](int i, int j) { return (j * (nx + 1)) + i; };
    for (int j = 0; j < ny; ++j) {
        for (int i = 0; i < nx; ++i) {
            model.addCell({node(i, j), node(i + 1, j), node(i + 1, j + 1), node(i, j + 1)},
                          kind == ShellMesh::Tri3 ||
                              (kind == ShellMesh::Mixed && (i + j) % 2 == 1));
        }
    }
    return model;
}

} // namespace fem::core::test
