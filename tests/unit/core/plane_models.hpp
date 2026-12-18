#pragma once

// Meshes and models of 2D elements for the tests of feature 024: structured
// grids of Quad4 mapped from the unit square, with bars on chosen nodes.

#include <fem/core/mesh.hpp>
#include <fem/core/mesh_builder.hpp>
#include <fem/core/model.hpp>

#include <catch2/catch_test_macros.hpp>

#include <Eigen/Core>
#include <array>
#include <cstddef>
#include <functional>
#include <memory>
#include <string>
#include <utility>
#include <vector>

namespace fem::core::test {

template <typename T>
T checked(const Expected<T>& value)
{
    if (!value) {
        INFO(value.error().message);
        REQUIRE(value.has_value());
    }
    return value.value(); // NOLINT(bugprone-unchecked-optional-access)
}

// Nodes (ids from 1) and elements given by node indices; element ids from 1
// in the order lines, triangles, quads. Groups: "plate" (dimension 2, all 2D
// elements) and "bars" (dimension 1, all lines) when there are any.
struct PlaneMesh
{
    std::vector<Eigen::Vector3d> nodes;
    std::vector<std::array<int, 2>> lines;
    std::vector<std::array<int, 3>> tris;
    std::vector<std::array<int, 4>> quads;

    [[nodiscard]] ExternalId nodeId(int node) const { return node + 1; }
    [[nodiscard]] ExternalId lineId(std::size_t line) const
    {
        return static_cast<ExternalId>(line + 1);
    }
    [[nodiscard]] ExternalId triId(std::size_t tri) const
    {
        return static_cast<ExternalId>(lines.size() + tri + 1);
    }
    [[nodiscard]] ExternalId quadId(std::size_t quad) const
    {
        return static_cast<ExternalId>(lines.size() + tris.size() + quad + 1);
    }
};

inline std::shared_ptr<const Mesh> buildMesh(const PlaneMesh& spec)
{
    MeshBuilder builder;
    for (std::size_t i = 0; i < spec.nodes.size(); ++i) {
        (void)checked(builder.addNode(static_cast<ExternalId>(i + 1), spec.nodes[i]));
    }
    std::vector<ElementHandle> bars;
    std::vector<ElementHandle> plates;
    const auto ids = [&spec](const auto& nodes) {
        std::vector<ExternalId> out;
        out.reserve(nodes.size());
        for (const int node : nodes) {
            out.push_back(spec.nodeId(node));
        }
        return out;
    };
    bars.reserve(spec.lines.size());
    for (std::size_t i = 0; i < spec.lines.size(); ++i) {
        bars.push_back(
            checked(builder.addElement(ElementType::Line2, spec.lineId(i), ids(spec.lines[i]))));
    }
    plates.reserve(spec.tris.size() + spec.quads.size());
    for (std::size_t i = 0; i < spec.tris.size(); ++i) {
        plates.push_back(
            checked(builder.addElement(ElementType::Tri3, spec.triId(i), ids(spec.tris[i]))));
    }
    for (std::size_t i = 0; i < spec.quads.size(); ++i) {
        plates.push_back(
            checked(builder.addElement(ElementType::Quad4, spec.quadId(i), ids(spec.quads[i]))));
    }
    if (!plates.empty()) {
        REQUIRE(builder.addGroup("plate", 2, plates));
    }
    if (!bars.empty()) {
        REQUIRE(builder.addGroup("bars", 1, bars));
    }
    return std::make_shared<const Mesh>(checked(builder.build()));
}

// A grid of nx x ny Quad4 mapped from the unit square by `map`; node (i, j)
// is i + j (nx + 1), quad (i, j) is i + j nx, with its vertices (i, j),
// (i+1, j), (i+1, j+1), (i, j+1): sides 0 bottom (j), 1 right (i+1),
// 2 top (j+1), 3 left (i).
struct Grid
{
    PlaneMesh mesh;
    int nx = 0;
    int ny = 0;

    [[nodiscard]] int node(int i, int j) const { return i + j * (nx + 1); }
    [[nodiscard]] std::size_t quad(int i, int j) const
    {
        return static_cast<std::size_t>(i) +
               (static_cast<std::size_t>(j) * static_cast<std::size_t>(nx));
    }
    // The sides on one border of the square: 0 bottom, 1 right, 2 top,
    // 3 left, in the order of the quads along it.
    [[nodiscard]] std::vector<ElementSide> border(int side) const
    {
        std::vector<ElementSide> sides;
        const int count = side == 0 || side == 2 ? nx : ny;
        for (int k = 0; k < count; ++k) {
            const int i = side == 0 || side == 2 ? k : (side == 1 ? nx - 1 : 0);
            const int j = side == 1 || side == 3 ? k : (side == 2 ? ny - 1 : 0);
            sides.push_back({.element = mesh.quadId(quad(i, j)), .side = side});
        }
        return sides;
    }
    // The node ids on one border (as in border()), all of them.
    [[nodiscard]] std::vector<ExternalId> borderNodes(int side) const
    {
        std::vector<ExternalId> nodes;
        const int count = side == 0 || side == 2 ? nx : ny;
        for (int k = 0; k <= count; ++k) {
            const int i = side == 0 || side == 2 ? k : (side == 1 ? nx : 0);
            const int j = side == 1 || side == 3 ? k : (side == 2 ? ny : 0);
            nodes.push_back(mesh.nodeId(node(i, j)));
        }
        return nodes;
    }
    // The two vertices (positions) of a side of a quad.
    [[nodiscard]] std::pair<Eigen::Vector3d, Eigen::Vector3d> sideEnds(const ElementSide& s) const
    {
        const auto& quadNodes = mesh.quads[static_cast<std::size_t>(s.element) - mesh.lines.size() -
                                           mesh.tris.size() - 1];
        const auto k = static_cast<std::size_t>(s.side);
        return {mesh.nodes[static_cast<std::size_t>(quadNodes.at(k))],
                mesh.nodes[static_cast<std::size_t>(quadNodes.at((k + 1) % 4))]};
    }
};

inline Grid makeGrid(int nx, int ny, const std::function<Eigen::Vector2d(double, double)>& map)
{
    Grid grid;
    grid.nx = nx;
    grid.ny = ny;
    for (int j = 0; j <= ny; ++j) {
        for (int i = 0; i <= nx; ++i) {
            const Eigen::Vector2d p = map(static_cast<double>(i) / nx, static_cast<double>(j) / ny);
            grid.mesh.nodes.emplace_back(p.x(), p.y(), 0.0);
        }
    }
    for (int j = 0; j < ny; ++j) {
        for (int i = 0; i < nx; ++i) {
            grid.mesh.quads.push_back({grid.node(i, j), grid.node(i + 1, j),
                                       grid.node(i + 1, j + 1), grid.node(i, j + 1)});
        }
    }
    return grid;
}

// A rectangle [x0, x0 + width] x [y0, y0 + height].
inline Grid rectangle(int nx, int ny, double width, double height, double x0 = 0.0, double y0 = 0.0)
{
    return makeGrid(nx, ny, [=](double s, double t) {
        return Eigen::Vector2d(x0 + s * width, y0 + t * height);
    });
}

inline Material elastic(std::string name, double e, double nu)
{
    return {.name = std::move(name),
            .youngsModulus = e,
            .poissonsRatio = nu,
            .density = {},
            .thermalExpansion = {},
            .conductivity = {},
            .specificHeat = {}};
}

// A model of the mesh with every 2D element in one PlaneAssignment.
inline Model planeModel(std::shared_ptr<const Mesh> mesh, PlaneState state, double e, double nu,
                        double thickness = 1.0,
                        QuadFormulation quad = QuadFormulation::IncompatibleModes)
{
    Model model;
    model.mesh = std::move(mesh);
    model.materials.push_back(elastic("Steel", e, nu));
    model.planeAssignments.push_back({.elements = GroupRef{"plate"},
                                      .state = state,
                                      .material = "Steel",
                                      .thickness = thickness,
                                      .quad = quad});
    return model;
}

inline void restrain(Model& model, std::vector<ExternalId> nodes, DofType dof, double value = 0.0)
{
    model.restraints.push_back({.nodes = NodeIds{std::move(nodes)}, .dof = dof, .value = value});
}

} // namespace fem::core::test
