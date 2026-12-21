#pragma once

// Meshes and models of 3D elements for the tests of feature 025: structured
// grids of Hex8 mapped from the unit cube, with optional 2D faces and lines.

#include "plane_models.hpp"

#include <fem/core/element_type.hpp>
#include <fem/core/mesh.hpp>
#include <fem/core/mesh_builder.hpp>
#include <fem/core/model.hpp>
#include <fem/core/solid.hpp>

#include <catch2/catch_test_macros.hpp>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <array>
#include <cstddef>
#include <functional>
#include <memory>
#include <string>
#include <utility>
#include <vector>

namespace fem::core::test {

// Nodes (ids from 1) and elements by node index; element ids from 1 in the
// order lines, quads, then the 3D elements as given. Groups: "solid"
// (dimension 3, the 3D elements of group 0) and the named groups of
// `volumeGroups`, "faces" (dimension 2, all quads) and "bars" (dimension 1,
// all lines) when there are any.
struct SolidMesh
{
    std::vector<Eigen::Vector3d> nodes;
    std::vector<std::array<int, 2>> lines;
    std::vector<std::array<int, 4>> quads;
    struct Element
    {
        ElementType type = ElementType::Hex8;
        std::vector<int> nodes;
        int group = 0; // index into volumeGroups
    };
    std::vector<Element> solids;
    std::vector<std::string> volumeGroups = {"solid"};

    [[nodiscard]] ExternalId nodeId(int node) const { return node + 1; }
    [[nodiscard]] ExternalId lineId(std::size_t line) const
    {
        return static_cast<ExternalId>(line + 1);
    }
    [[nodiscard]] ExternalId quadId(std::size_t quad) const
    {
        return static_cast<ExternalId>(lines.size() + quad + 1);
    }
    [[nodiscard]] ExternalId solidId(std::size_t solid) const
    {
        return static_cast<ExternalId>(lines.size() + quads.size() + solid + 1);
    }
};

// The signed volume measure of a Hex8 or Wedge6 at its centre (positive for
// the Gmsh order with outward faces).
inline double orientation(const SolidMesh& mesh, const SolidMesh::Element& element)
{
    const auto x = [&](std::size_t k) {
        return mesh.nodes[static_cast<std::size_t>(element.nodes[k])];
    };
    if (element.type == ElementType::Hex8) {
        const Eigen::Vector3d a = (x(1) + x(2) + x(5) + x(6)) - (x(0) + x(3) + x(4) + x(7));
        const Eigen::Vector3d b = (x(2) + x(3) + x(6) + x(7)) - (x(0) + x(1) + x(4) + x(5));
        const Eigen::Vector3d c = (x(4) + x(5) + x(6) + x(7)) - (x(0) + x(1) + x(2) + x(3));
        return a.cross(b).dot(c);
    }
    if (element.type == ElementType::Wedge6) {
        const Eigen::Vector3d a = x(1) + x(4) - x(0) - x(3);
        const Eigen::Vector3d b = x(2) + x(5) - x(0) - x(3);
        const Eigen::Vector3d c = x(3) + x(4) + x(5) - x(0) - x(1) - x(2);
        return a.cross(b).dot(c);
    }
    const Eigen::Vector3d a = x(1) - x(0); // Tet4
    const Eigen::Vector3d b = x(2) - x(0);
    const Eigen::Vector3d c = x(3) - x(0);
    return a.cross(b).dot(c);
}

inline std::shared_ptr<const Mesh> buildMesh(const SolidMesh& spec)
{
    MeshBuilder builder;
    for (std::size_t i = 0; i < spec.nodes.size(); ++i) {
        (void)checked(builder.addNode(static_cast<ExternalId>(i + 1), spec.nodes[i]));
    }
    const auto ids = [&spec](const auto& nodes) {
        std::vector<ExternalId> out;
        out.reserve(nodes.size());
        for (const int node : nodes) {
            out.push_back(spec.nodeId(node));
        }
        return out;
    };
    std::vector<ElementHandle> bars;
    bars.reserve(spec.lines.size());
    std::vector<ElementHandle> faces;
    faces.reserve(spec.quads.size());
    std::vector<std::vector<ElementHandle>> volumes(spec.volumeGroups.size());
    for (std::size_t i = 0; i < spec.lines.size(); ++i) {
        bars.push_back(
            checked(builder.addElement(ElementType::Line2, spec.lineId(i), ids(spec.lines[i]))));
    }
    for (std::size_t i = 0; i < spec.quads.size(); ++i) {
        faces.push_back(
            checked(builder.addElement(ElementType::Quad4, spec.quadId(i), ids(spec.quads[i]))));
    }
    for (std::size_t i = 0; i < spec.solids.size(); ++i) {
        const SolidMesh::Element& element = spec.solids[i];
        volumes.at(static_cast<std::size_t>(element.group))
            .push_back(
                checked(builder.addElement(element.type, spec.solidId(i), ids(element.nodes))));
    }
    for (std::size_t g = 0; g < volumes.size(); ++g) {
        if (!volumes[g].empty()) {
            REQUIRE(builder.addGroup(spec.volumeGroups[g], 3, volumes[g]));
        }
    }
    if (!faces.empty()) {
        REQUIRE(builder.addGroup("faces", 2, faces));
    }
    if (!bars.empty()) {
        REQUIRE(builder.addGroup("bars", 1, bars));
    }
    return std::make_shared<const Mesh>(checked(builder.build()));
}

// A grid of nx x ny x nz Hex8 mapped from the unit cube by `map`; node
// (i, j, k) is i + (nx + 1) (j + (ny + 1) k), hex (i, j, k) is
// i + nx (j + ny k). Hex faces (elementFaces): 0 zeta = -1 (k), 1 zeta = 1
// (k + 1), 2 eta = -1 (j), 3 xi = 1 (i + 1), 4 eta = 1 (j + 1), 5 xi = -1 (i).
struct Box
{
    SolidMesh mesh;
    int nx = 0;
    int ny = 0;
    int nz = 0;

    [[nodiscard]] int node(int i, int j, int k) const
    {
        return i + ((nx + 1) * (j + ((ny + 1) * k)));
    }
    [[nodiscard]] std::size_t hex(int i, int j, int k) const
    {
        const int index = i + (nx * (j + (ny * k)));
        return static_cast<std::size_t>(index);
    }
    // The faces of the hexes on one side of the cube, as numbered above.
    [[nodiscard]] std::vector<ElementFace> side(int face) const
    {
        std::vector<ElementFace> faces;
        for (int k = 0; k < nz; ++k) {
            for (int j = 0; j < ny; ++j) {
                for (int i = 0; i < nx; ++i) {
                    const bool on = (face == 0 && k == 0) || (face == 1 && k == nz - 1) ||
                                    (face == 2 && j == 0) || (face == 3 && i == nx - 1) ||
                                    (face == 4 && j == ny - 1) || (face == 5 && i == 0);
                    if (on) {
                        faces.push_back({.element = mesh.solidId(hex(i, j, k)), .face = face});
                    }
                }
            }
        }
        return faces;
    }
    // The node ids on one side of the cube (numbered as the faces).
    [[nodiscard]] std::vector<ExternalId> sideNodes(int face) const
    {
        std::vector<ExternalId> nodes;
        for (int k = 0; k <= nz; ++k) {
            for (int j = 0; j <= ny; ++j) {
                for (int i = 0; i <= nx; ++i) {
                    const bool on = (face == 0 && k == 0) || (face == 1 && k == nz) ||
                                    (face == 2 && j == 0) || (face == 3 && i == nx) ||
                                    (face == 4 && j == ny) || (face == 5 && i == 0);
                    if (on) {
                        nodes.push_back(mesh.nodeId(node(i, j, k)));
                    }
                }
            }
        }
        return nodes;
    }
};

inline Box makeBox(int nx, int ny, int nz,
                   const std::function<Eigen::Vector3d(double, double, double)>& map)
{
    Box box;
    box.nx = nx;
    box.ny = ny;
    box.nz = nz;
    for (int k = 0; k <= nz; ++k) {
        for (int j = 0; j <= ny; ++j) {
            for (int i = 0; i <= nx; ++i) {
                box.mesh.nodes.push_back(map(static_cast<double>(i) / nx,
                                             static_cast<double>(j) / ny,
                                             static_cast<double>(k) / nz));
            }
        }
    }
    for (int k = 0; k < nz; ++k) {
        for (int j = 0; j < ny; ++j) {
            for (int i = 0; i < nx; ++i) {
                SolidMesh::Element hex;
                hex.nodes = {box.node(i, j, k),
                             box.node(i + 1, j, k),
                             box.node(i + 1, j + 1, k),
                             box.node(i, j + 1, k),
                             box.node(i, j, k + 1),
                             box.node(i + 1, j, k + 1),
                             box.node(i + 1, j + 1, k + 1),
                             box.node(i, j + 1, k + 1)};
                box.mesh.solids.push_back(std::move(hex));
            }
        }
    }
    return box;
}

// A brick [x0, x0 + a] x [y0, y0 + b] x [z0, z0 + c].
inline Box brick(int nx, int ny, int nz, double a, double b, double c,
                 const Eigen::Vector3d& origin = Eigen::Vector3d::Zero())
{
    return makeBox(nx, ny, nz, [=](double s, double t, double r) {
        return Eigen::Vector3d(origin.x() + s * a, origin.y() + t * b, origin.z() + r * c);
    });
}

// A model of the mesh with the 3D elements of group "solid" in one
// SolidAssignment.
inline Model solidModel(std::shared_ptr<const Mesh> mesh, double e, double nu,
                        HexFormulation hex = HexFormulation::IncompatibleModes)
{
    Model model;
    model.mesh = std::move(mesh);
    model.materials.push_back(elastic("Steel", e, nu));
    model.solidAssignments.push_back(
        {.elements = GroupRef{"solid"}, .material = "Steel", .hex = hex});
    return model;
}

// The stress tensor as a matrix.
inline Eigen::Matrix3d matrixOf(const SolidTensor& s)
{
    Eigen::Matrix3d m;
    m << s.xx, s.xy, s.zx, s.xy, s.yy, s.yz, s.zx, s.yz, s.zz;
    return m;
}

} // namespace fem::core::test
