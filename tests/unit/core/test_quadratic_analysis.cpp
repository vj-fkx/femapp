// Feature 028 end to end: quadratic 2D and 3D elements solved by
// runLinearStatic (REQ-028-01 to 06, 08, 18, 19): fields a quadratic
// element represents exactly, the loads and springs of quadratic sides and
// faces, the stresses at every node, the nodal averages with the mid nodes
// and the hint of a singular reduced rule.

#include "detail/quadratic_continuum.hpp"
#include "plane_models.hpp"

#include <fem/core/element_integration.hpp>
#include <fem/core/element_type.hpp>
#include <fem/core/mesh.hpp>
#include <fem/core/mesh_builder.hpp>
#include <fem/core/model.hpp>
#include <fem/core/plane_fields.hpp>
#include <fem/core/shape_functions.hpp>
#include <fem/core/solid_fields.hpp>
#include <fem/core/static_analysis.hpp>

#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <string>
#include <utility>
#include <vector>

using fem::core::DofType;
using fem::core::ElementIndex;
using fem::core::ElementType;
using fem::core::ExternalId;
using fem::core::GroupRef;
using fem::core::Integration;
using fem::core::Model;
using fem::core::NodeIds;
using fem::core::NodeIndex;
using fem::core::PlaneState;
using fem::core::ResultQuantity;
using fem::core::StaticResult;
using fem::core::test::checked;

namespace {

constexpr double kE = 1000.0;
constexpr double kNu = 0.3;

using Lattice = std::array<int, 3>;

// A mesh on an integer lattice: the vertices of the elements on even
// points, their other nodes where the shape functions of the linear type
// put them (so mid nodes are midway). Point p is at x(p) = map(p / 2).
class LatticeMesh
{
public:
    explicit LatticeMesh(std::function<Eigen::Vector3d(const Eigen::Vector3d&)> map)
        : m_map(std::move(map))
    {}

    // Moving the index may throw: the std::map of MSVC allocates its head
    // node when moved, so the moves say so instead of being noexcept.
    LatticeMesh(const LatticeMesh&) = default;
    LatticeMesh& operator=(const LatticeMesh&) = default;
    LatticeMesh(LatticeMesh&&) noexcept(false) = default;
    LatticeMesh& operator=(LatticeMesh&&) noexcept(false) = default;
    ~LatticeMesh() = default;

    // An element of `type` with the vertices given in its local order.
    void add(ElementType type, const std::vector<Lattice>& vertices)
    {
        const ElementType linear = linearOf(type);
        std::vector<int> nodes;
        for (const auto& xi : fem::core::referenceNodeCoordinates(type)) {
            fem::core::ShapeValues shape;
            fem::core::evaluateShape(linear, xi, shape);
            Eigen::Vector3d p = Eigen::Vector3d::Zero();
            for (std::size_t i = 0; i < vertices.size(); ++i) {
                p +=
                    shape.n.at(i) * Eigen::Vector3d(vertices[i][0], vertices[i][1], vertices[i][2]);
            }
            const Lattice key = {static_cast<int>(std::lround(p.x())),
                                 static_cast<int>(std::lround(p.y())),
                                 static_cast<int>(std::lround(p.z()))};
            const auto [it, added] = m_index.try_emplace(key, static_cast<int>(m_nodes.size()));
            if (added) {
                m_nodes.push_back(m_map(0.5 * Eigen::Vector3d(key[0], key[1], key[2])));
            }
            nodes.push_back(it->second);
        }
        m_elements.emplace_back(type, std::move(nodes));
    }

    // Nodes with ids from 1, elements with ids from 1, all in "body".
    [[nodiscard]] std::shared_ptr<const fem::core::Mesh> build() const
    {
        fem::core::MeshBuilder builder;
        for (std::size_t i = 0; i < m_nodes.size(); ++i) {
            (void)checked(builder.addNode(static_cast<ExternalId>(i + 1), m_nodes[i]));
        }
        std::vector<fem::core::ElementHandle> handles;
        for (std::size_t i = 0; i < m_elements.size(); ++i) {
            std::vector<ExternalId> ids;
            for (const int node : m_elements[i].second) {
                ids.push_back(node + 1);
            }
            handles.push_back(checked(
                builder.addElement(m_elements[i].first, static_cast<ExternalId>(i + 1), ids)));
        }
        const int dimension = fem::core::elementTypeInfo(m_elements.front().first).dimension;
        REQUIRE(builder.addGroup("body", dimension, handles));
        return std::make_shared<const fem::core::Mesh>(checked(builder.build()));
    }

private:
    static ElementType linearOf(ElementType type)
    {
        switch (fem::core::elementTypeInfo(type).family) {
        case fem::core::ElementFamily::Triangle:
            return ElementType::Tri3;
        case fem::core::ElementFamily::Quadrilateral:
            return ElementType::Quad4;
        case fem::core::ElementFamily::Tetrahedron:
            return ElementType::Tet4;
        case fem::core::ElementFamily::Wedge:
            return ElementType::Wedge6;
        default:
            return ElementType::Hex8;
        }
    }

    std::function<Eigen::Vector3d(const Eigen::Vector3d&)> m_map;
    std::map<Lattice, int> m_index;
    std::vector<Eigen::Vector3d> m_nodes;
    std::vector<std::pair<ElementType, std::vector<int>>> m_elements;
};

Lattice at(int x, int y, int z)
{
    return {x, y, z};
}

// nx x ny squares of side 2 (lattice units) in the plane z = 0, as Quad8 or
// Quad9 (one per square) or Tri6 (two per square, alternating diagonals).
LatticeMesh planeGrid(ElementType type, int nx, int ny,
                      std::function<Eigen::Vector3d(const Eigen::Vector3d&)> map)
{
    LatticeMesh mesh(std::move(map));
    for (int j = 0; j < ny; ++j) {
        for (int i = 0; i < nx; ++i) {
            const Lattice a = at(2 * i, 2 * j, 0);
            const Lattice b = at((2 * i) + 2, 2 * j, 0);
            const Lattice c = at((2 * i) + 2, (2 * j) + 2, 0);
            const Lattice d = at(2 * i, (2 * j) + 2, 0);
            if (type == ElementType::Tri6) {
                if ((i + j) % 2 == 0) {
                    mesh.add(type, {a, b, c});
                    mesh.add(type, {a, c, d});
                } else {
                    mesh.add(type, {a, b, d});
                    mesh.add(type, {b, c, d});
                }
            } else {
                mesh.add(type, {a, b, c, d});
            }
        }
    }
    return mesh;
}

// nx x ny x nz cubes of side 2 (lattice units) as Hex20 or Hex27 (one per
// cube), Wedge15 or Wedge18 (two) or Tet10 (six, Kuhn's split: conforming).
LatticeMesh solidGrid(ElementType type, int nx, int ny, int nz,
                      std::function<Eigen::Vector3d(const Eigen::Vector3d&)> map)
{
    LatticeMesh mesh(std::move(map));
    for (int k = 0; k < nz; ++k) {
        for (int j = 0; j < ny; ++j) {
            for (int i = 0; i < nx; ++i) {
                const auto c = [&](int a, int b, int d) {
                    return at((2 * i) + (2 * a), (2 * j) + (2 * b), (2 * k) + (2 * d));
                };
                const auto family = fem::core::elementTypeInfo(type).family;
                if (family == fem::core::ElementFamily::Hexahedron) {
                    mesh.add(type, {c(0, 0, 0), c(1, 0, 0), c(1, 1, 0), c(0, 1, 0), c(0, 0, 1),
                                    c(1, 0, 1), c(1, 1, 1), c(0, 1, 1)});
                } else if (family == fem::core::ElementFamily::Wedge) {
                    mesh.add(type, {c(0, 0, 0), c(1, 0, 0), c(0, 1, 0), c(0, 0, 1), c(1, 0, 1),
                                    c(0, 1, 1)});
                    mesh.add(type, {c(1, 0, 0), c(1, 1, 0), c(0, 1, 0), c(1, 0, 1), c(1, 1, 1),
                                    c(0, 1, 1)});
                } else {
                    const std::array<std::array<int, 3>, 6> paths = {
                        {{0, 1, 2}, {0, 2, 1}, {1, 0, 2}, {1, 2, 0}, {2, 0, 1}, {2, 1, 0}}};
                    for (const auto& path : paths) {
                        std::array<int, 3> step = {0, 0, 0};
                        std::vector<Lattice> v = {c(0, 0, 0)};
                        for (const int axis : {path[0], path[1]}) {
                            step.at(static_cast<std::size_t>(axis)) = 1;
                            v.push_back(c(step[0], step[1], step[2]));
                        }
                        v.push_back(c(1, 1, 1));
                        const auto vec = [&](std::size_t n) {
                            return Eigen::Vector3d(v[n][0] - v[0][0], v[n][1] - v[0][1],
                                                   v[n][2] - v[0][2]);
                        };
                        if (vec(1).cross(vec(2)).dot(vec(3)) < 0.0) {
                            std::swap(v[1], v[2]);
                        }
                        mesh.add(type, v);
                    }
                }
            }
        }
    }
    return mesh;
}

Model planeModelOf(std::shared_ptr<const fem::core::Mesh> mesh,
                   Integration integration = Integration::Full)
{
    Model model;
    model.mesh = std::move(mesh);
    model.materials.push_back(fem::core::test::elastic("Steel", kE, kNu));
    model.planeAssignments.push_back({.elements = GroupRef{"body"},
                                      .state = PlaneState::PlaneStress,
                                      .material = "Steel",
                                      .integration = integration});
    return model;
}

Model solidModelOf(std::shared_ptr<const fem::core::Mesh> mesh,
                   Integration integration = Integration::Full)
{
    Model model;
    model.mesh = std::move(mesh);
    model.materials.push_back(fem::core::test::elastic("Steel", kE, kNu));
    model.solidAssignments.push_back(
        {.elements = GroupRef{"body"}, .material = "Steel", .integration = integration});
    return model;
}

void restrain(Model& model, NodeIndex node, DofType dof, double value = 0.0)
{
    model.restraints.push_back(
        {.nodes = NodeIds{{model.mesh->nodeId(node)}}, .dof = dof, .value = value});
}

bool near(double a, double b)
{
    return std::abs(a - b) < 1e-9;
}

StaticResult solve(const Model& model)
{
    const auto result = fem::core::runLinearStatic(model);
    if (!result) {
        INFO(result.error().message);
        REQUIRE(result.has_value());
    }
    return *result; // NOLINT(bugprone-unchecked-optional-access)
}

// The faces (or sides) of `element` whose nodes all lie at x = `x`.
std::vector<int> facesAtX(const fem::core::Mesh& mesh, ElementIndex element, double x)
{
    std::vector<int> found;
    const auto nodes = mesh.elementNodes(element);
    const ElementType type = mesh.elementType(element);
    const auto onPlane = [&](int local) {
        return near(mesh.nodeCoordinates(nodes[static_cast<std::size_t>(local)]).x(), x);
    };
    if (fem::core::elementTypeInfo(type).dimension == 3) {
        const auto faces = fem::core::detail::quadraticFaces(type);
        for (std::size_t f = 0; f < faces.size(); ++f) {
            bool all = true;
            for (int n = 0; n < faces[f].count; ++n) {
                all = all && onPlane(faces[f].nodes.at(static_cast<std::size_t>(n)));
            }
            if (all) {
                found.push_back(static_cast<int>(f));
            }
        }
        return found;
    }
    const int vertices = fem::core::elementTypeInfo(type).vertexCount;
    for (int k = 0; k < vertices; ++k) {
        if (onPlane(k) && onPlane((k + 1) % vertices)) {
            found.push_back(k);
        }
    }
    return found;
}

} // namespace

TEST_CASE("REQ-028-01, 18: quadratic 2D elements are exact in pure bending",
          "[core][quadratic_analysis]")
{
    // Plane stress, a beam [0, 4] x [-1, 1] bent by the end displacements
    // u(L, y) = -k L y: u = -k x y, v = k / 2 (x^2 + nu y^2), sx = -E k y,
    // quadratic, so exact with Tri6, Quad8 and Quad9.
    const ElementType type = GENERATE(ElementType::Tri6, ElementType::Quad8, ElementType::Quad9);
    CAPTURE(fem::core::elementTypeInfo(type).name);
    constexpr double kKappa = 1e-3;
    constexpr double kLength = 4.0;
    const auto mesh = planeGrid(type, 4, 2, [](const Eigen::Vector3d& p) {
                          return Eigen::Vector3d(p.x(), p.y() - 1.0, 0.0);
                      }).build();
    Model model = planeModelOf(mesh);
    for (NodeIndex n = 0; n < mesh->nodeCount(); ++n) {
        const Eigen::Vector3d x = mesh->nodeCoordinates(n);
        if (near(x.x(), 0.0)) {
            restrain(model, n, DofType::U);
            if (near(x.y(), 0.0)) {
                restrain(model, n, DofType::V);
            }
        } else if (near(x.x(), kLength)) {
            restrain(model, n, DofType::U, -kKappa * kLength * x.y());
        }
    }
    const StaticResult result = solve(model);
    for (NodeIndex n = 0; n < mesh->nodeCount(); ++n) {
        const Eigen::Vector3d x = mesh->nodeCoordinates(n);
        const Eigen::Vector3d& u = result.displacements[static_cast<std::size_t>(n)];
        CHECK(near(u.x(), -kKappa * x.x() * x.y()));
        CHECK(near(u.y(), 0.5 * kKappa * (x.x() * x.x() + kNu * x.y() * x.y())));
    }
    // REQ-028-18: the stresses at every node of every element.
    for (ElementIndex e = 0; e < mesh->elementCount(); ++e) {
        const auto nodes = mesh->elementNodes(e);
        REQUIRE(result.planes.count(e) == nodes.size());
        const auto stress = result.planes.stressOf(e);
        for (std::size_t k = 0; k < nodes.size(); ++k) {
            const double y = mesh->nodeCoordinates(nodes[k]).y();
            CHECK(std::abs(stress[k].xx + kE * kKappa * y) < 1e-8);
            CHECK(std::abs(stress[k].yy) < 1e-8);
            CHECK(std::abs(stress[k].xy) < 1e-8);
        }
    }
    // The fields at the mid nodes too, with and without averaging.
    const fem::core::PlaneCorners corners = fem::core::planeCorners(result);
    for (const auto averaging : {fem::core::Averaging::Element, fem::core::Averaging::Nodal}) {
        const fem::core::PlaneField field =
            fem::core::planeField(result, corners, ResultQuantity::Sxx, averaging);
        REQUIRE(field.values.size() == corners.count());
        for (std::uint32_t c = 0; c < corners.count(); ++c) {
            const double y = mesh->nodeCoordinates(corners.nodes[c]).y();
            CHECK(std::abs(field.values[c] + (kE * kKappa * y)) < 1e-4);
        }
    }
}

TEST_CASE("REQ-028-02, 18: quadratic 3D elements are exact in pure bending",
          "[core][quadratic_analysis]")
{
    // A block [0, 4] x [-1, 1] x [-1, 1] bent by u(L, y, z) = -k L y:
    // u = -k x y, v = k / 2 (x^2 + nu (y^2 - z^2)), w = k nu y z, sx = -E k y.
    const ElementType type = GENERATE(ElementType::Tet10, ElementType::Hex20, ElementType::Hex27,
                                      ElementType::Wedge15, ElementType::Wedge18);
    CAPTURE(fem::core::elementTypeInfo(type).name);
    constexpr double kKappa = 1e-3;
    constexpr double kLength = 4.0;
    const auto mesh = solidGrid(type, 2, 2, 2, [](const Eigen::Vector3d& p) {
                          return Eigen::Vector3d(2.0 * p.x(), p.y() - 1.0, p.z() - 1.0);
                      }).build();
    Model model = solidModelOf(mesh);
    for (NodeIndex n = 0; n < mesh->nodeCount(); ++n) {
        const Eigen::Vector3d x = mesh->nodeCoordinates(n);
        if (near(x.x(), 0.0)) {
            restrain(model, n, DofType::U);
            if (near(x.y(), 0.0) && near(x.z(), 0.0)) {
                restrain(model, n, DofType::V);
                restrain(model, n, DofType::W);
            } else if (near(x.y(), 1.0) && near(x.z(), 0.0)) {
                restrain(model, n, DofType::W);
            }
        } else if (near(x.x(), kLength)) {
            restrain(model, n, DofType::U, -kKappa * kLength * x.y());
        }
    }
    const StaticResult result = solve(model);
    for (NodeIndex n = 0; n < mesh->nodeCount(); ++n) {
        const Eigen::Vector3d x = mesh->nodeCoordinates(n);
        const Eigen::Vector3d& u = result.displacements[static_cast<std::size_t>(n)];
        CHECK(near(u.x(), -kKappa * x.x() * x.y()));
        CHECK(near(u.y(),
                   0.5 * kKappa * ((x.x() * x.x()) + (kNu * ((x.y() * x.y()) - (x.z() * x.z()))))));
        CHECK(near(u.z(), kKappa * kNu * x.y() * x.z()));
    }
    for (ElementIndex e = 0; e < mesh->elementCount(); ++e) {
        const auto nodes = mesh->elementNodes(e);
        REQUIRE(result.solids.count(e) == nodes.size());
        const auto stress = result.solids.stressOf(e);
        for (std::size_t k = 0; k < nodes.size(); ++k) {
            const double y = mesh->nodeCoordinates(nodes[k]).y();
            CHECK(std::abs(stress[k].xx + kE * kKappa * y) < 1e-8);
            CHECK(std::abs(stress[k].yy) < 1e-8);
            CHECK(std::abs(stress[k].zz) < 1e-8);
            CHECK(std::abs(stress[k].xy) < 1e-8);
        }
        CHECK(std::abs(result.solids.centroidOf(e).yy) < 1e-8);
    }
    const fem::core::SolidCorners corners = fem::core::solidCorners(result);
    for (const auto averaging : {fem::core::Averaging::Element, fem::core::Averaging::Nodal}) {
        const fem::core::SolidField field =
            fem::core::solidField(result, corners, ResultQuantity::Sxx, averaging);
        REQUIRE(field.values.size() == corners.count());
        for (std::uint32_t c = 0; c < corners.count(); ++c) {
            const double y = mesh->nodeCoordinates(corners.nodes[c]).y();
            CHECK(std::abs(field.values[c] + (kE * kKappa * y)) < 1e-4);
        }
    }
}

TEST_CASE("REQ-028-04, 06: tractions and springs on quadratic faces", "[core][quadratic_analysis]")
{
    // A block [0, 2] x [-1, 1] x [-1, 1] pulled by a traction p on x = L,
    // held there by a spring k (force per area per displacement): uniaxial,
    // s = p / (1 + k L / E), exact with any quadratic element.
    const ElementType type = GENERATE(ElementType::Tet10, ElementType::Hex20, ElementType::Hex27);
    CAPTURE(fem::core::elementTypeInfo(type).name);
    constexpr double kLength = 2.0;
    constexpr double kP = 10.0;
    constexpr double kSpring = 500.0;
    constexpr double kArea = 4.0;
    const double stress = kP / (1.0 + (kSpring * kLength / kE));
    const auto mesh = solidGrid(type, 1, 1, 1, [](const Eigen::Vector3d& p) {
                          return Eigen::Vector3d(2.0 * p.x(), 2.0 * p.y() - 1.0, 2.0 * p.z() - 1.0);
                      }).build();
    Model model = solidModelOf(mesh);
    fem::core::FaceLoad load{.kind = fem::core::FaceLoad::Kind::Traction, .value = {kP, 0.0, 0.0}};
    fem::core::FaceSpring spring{.axes = fem::core::FaceAxes::Global,
                                 .stiffness = {kSpring, 0.0, 0.0}};
    for (ElementIndex e = 0; e < mesh->elementCount(); ++e) {
        for (const int face : facesAtX(*mesh, e, kLength)) {
            load.faces.push_back({.element = mesh->elementId(e), .face = face});
            spring.faces.push_back({.element = mesh->elementId(e), .face = face});
        }
    }
    REQUIRE_FALSE(load.faces.empty());
    model.faceLoads.push_back(load);
    model.faceSprings.push_back(spring);
    for (NodeIndex n = 0; n < mesh->nodeCount(); ++n) {
        const Eigen::Vector3d x = mesh->nodeCoordinates(n);
        if (near(x.x(), 0.0)) {
            restrain(model, n, DofType::U);
            if (near(x.y(), 0.0)) {
                restrain(model, n, DofType::V);
            }
            if (near(x.z(), 0.0)) {
                restrain(model, n, DofType::W);
            }
        }
    }
    const StaticResult result = solve(model);
    Eigen::Vector3d springTotal = Eigen::Vector3d::Zero();
    Eigen::Vector3d reactionTotal = Eigen::Vector3d::Zero();
    for (NodeIndex n = 0; n < mesh->nodeCount(); ++n) {
        const auto i = static_cast<std::size_t>(n);
        const Eigen::Vector3d x = mesh->nodeCoordinates(n);
        const Eigen::Vector3d& u = result.displacements[i];
        CHECK(near(u.x(), stress * x.x() / kE));
        CHECK(near(u.y(), -kNu * stress * x.y() / kE));
        CHECK(near(u.z(), -kNu * stress * x.z() / kE));
        springTotal += result.springForces[i];
        reactionTotal += result.reactions[i];
    }
    const double uEnd = stress * kLength / kE;
    CHECK(near(springTotal.x(), kSpring * uEnd * kArea));
    CHECK(near(reactionTotal.x(), -stress * kArea));
    CHECK(near(springTotal.x() - reactionTotal.x(), kP * kArea)); // the balance
    if (type == ElementType::Hex20) {
        // One Quad8 face: the consistent forces of a uniform spring force,
        // -1/12 at its corners and 1/3 at its mid nodes.
        const auto nodes = mesh->elementNodes(0);
        const auto& face = fem::core::detail::quadraticFaces(
            type)[static_cast<std::size_t>(facesAtX(*mesh, 0, kLength).front())];
        for (int k = 0; k < face.count; ++k) {
            const auto node =
                static_cast<std::size_t>(nodes[face.nodes.at(static_cast<std::size_t>(k))]);
            const double share = k < 4 ? -1.0 / 12.0 : 1.0 / 3.0;
            CHECK(near(result.springForces[node].x(), share * kSpring * uEnd * kArea));
        }
    }
    for (ElementIndex e = 0; e < mesh->elementCount(); ++e) {
        for (const auto& s : result.solids.stressOf(e)) {
            CHECK(std::abs(s.xx - stress) < 1e-8);
        }
    }
}

TEST_CASE("REQ-028-04, 06: tractions and springs on quadratic sides", "[core][quadratic_analysis]")
{
    // The 2D version: [0, 2] x [-1, 1], plane stress (t = 1).
    const ElementType type = GENERATE(ElementType::Tri6, ElementType::Quad8, ElementType::Quad9);
    CAPTURE(fem::core::elementTypeInfo(type).name);
    constexpr double kLength = 2.0;
    constexpr double kP = 10.0;
    constexpr double kSpring = 500.0;
    constexpr double kHeight = 2.0;
    const double stress = kP / (1.0 + (kSpring * kLength / kE));
    const auto mesh = planeGrid(type, 1, 1, [](const Eigen::Vector3d& p) {
                          return Eigen::Vector3d(2.0 * p.x(), 2.0 * p.y() - 1.0, 0.0);
                      }).build();
    Model model = planeModelOf(mesh);
    fem::core::EdgeLoad load;
    fem::core::EdgeSpring spring{.stiffness = {kSpring, 0.0}};
    for (ElementIndex e = 0; e < mesh->elementCount(); ++e) {
        for (const int side : facesAtX(*mesh, e, kLength)) {
            load.sides.push_back({.element = mesh->elementId(e), .side = side});
            load.start.emplace_back(kP, 0.0);
            load.end.emplace_back(kP, 0.0);
            spring.sides.push_back({.element = mesh->elementId(e), .side = side});
        }
    }
    REQUIRE(load.sides.size() == 1);
    model.edgeLoads.push_back(load);
    model.edgeSprings.push_back(spring);
    for (NodeIndex n = 0; n < mesh->nodeCount(); ++n) {
        const Eigen::Vector3d x = mesh->nodeCoordinates(n);
        if (near(x.x(), 0.0)) {
            restrain(model, n, DofType::U);
            if (near(x.y(), 0.0)) {
                restrain(model, n, DofType::V);
            }
        }
    }
    const StaticResult result = solve(model);
    const double uEnd = stress * kLength / kE;
    for (NodeIndex n = 0; n < mesh->nodeCount(); ++n) {
        const auto i = static_cast<std::size_t>(n);
        const Eigen::Vector3d x = mesh->nodeCoordinates(n);
        CHECK(near(result.displacements[i].x(), stress * x.x() / kE));
        CHECK(near(result.displacements[i].y(), -kNu * stress * x.y() / kE));
        if (near(x.x(), kLength)) {
            // A Line3 side: 1/6 at the ends, 2/3 in the middle.
            const double share = near(x.y(), 0.0) ? 2.0 / 3.0 : 1.0 / 6.0;
            CHECK(near(result.springForces[i].x(), share * kSpring * uEnd * kHeight));
        } else {
            CHECK(result.springForces[i].isZero(0.0));
        }
    }
}

TEST_CASE("REQ-028-19: the nodal averages include the mid nodes", "[core][quadratic_analysis]")
{
    // Cantilevers with a tip load on coarse meshes: the stresses jump between
    // elements, at the corners and at the mid nodes alike.
    const ElementType type = GENERATE(ElementType::Quad8, ElementType::Hex20, ElementType::Tet10);
    CAPTURE(fem::core::elementTypeInfo(type).name);
    const bool solid = fem::core::elementTypeInfo(type).dimension == 3;
    std::shared_ptr<const fem::core::Mesh> mesh;
    if (solid) {
        mesh = solidGrid(type, 3, 1, 1, [](const Eigen::Vector3d& p) {
                   return Eigen::Vector3d(2.0 * p.x(), p.y(), p.z());
               }).build();
    } else {
        mesh = planeGrid(type, 3, 2, [](const Eigen::Vector3d& p) {
                   return Eigen::Vector3d(2.0 * p.x(), p.y(), 0.0);
               }).build();
    }
    Model model = solid ? solidModelOf(mesh) : planeModelOf(mesh);
    double tip = 0.0;
    for (NodeIndex n = 0; n < mesh->nodeCount(); ++n) {
        tip = std::max(tip, mesh->nodeCoordinates(n).x());
    }
    for (NodeIndex n = 0; n < mesh->nodeCount(); ++n) {
        const Eigen::Vector3d x = mesh->nodeCoordinates(n);
        if (near(x.x(), 0.0)) {
            for (const DofType dof : {DofType::U, DofType::V, DofType::W}) {
                if (solid || dof != DofType::W) {
                    restrain(model, n, dof);
                }
            }
        } else if (near(x.x(), tip)) {
            model.nodalForces.push_back(
                {.nodes = NodeIds{{mesh->nodeId(n)}}, .force = Eigen::Vector3d(0.0, -1.0, 0.0)});
        }
    }
    const StaticResult result = solve(model);
    const auto check = [&](const auto& corners, const auto& element, const auto& nodal) {
        REQUIRE(element.values.size() == corners.count());
        REQUIRE(nodal.values.size() == corners.count());
        std::map<NodeIndex, std::pair<double, int>> sums;
        for (std::uint32_t c = 0; c < corners.count(); ++c) {
            const NodeIndex node = corners.nodes[c];
            auto& [sum, count] = sums[node];
            sum += element.values[c];
            ++count;
        }
        int jumps = 0; // mid nodes shared by elements with different values
        for (std::size_t i = 0; i < corners.elements.size(); ++i) {
            const ElementType t = mesh->elementType(corners.elements[i]);
            const int vertices = fem::core::elementTypeInfo(t).vertexCount;
            for (std::uint32_t c = corners.offsets[i]; c < corners.offsets[i + 1]; ++c) {
                const NodeIndex node = corners.nodes[c];
                const auto& [sum, count] = sums[node];
                const double mean = sum / count;
                CHECK(std::abs(nodal.values[c] - mean) <= 1e-5 * (1.0 + std::abs(mean)));
                const bool mid = static_cast<int>(c - corners.offsets[i]) >= vertices;
                if (mid && count > 1 &&
                    std::abs(element.values[c] - mean) > 1e-3 * (1.0 + std::abs(mean))) {
                    ++jumps;
                }
            }
        }
        CHECK(jumps > 0);
    };
    if (solid) {
        const fem::core::SolidCorners corners = fem::core::solidCorners(result);
        CHECK(corners.count() ==
              static_cast<std::uint32_t>(mesh->elementCount() *
                                         fem::core::elementTypeInfo(type).nodeCount));
        check(corners,
              fem::core::solidField(result, corners, ResultQuantity::Sxx,
                                    fem::core::Averaging::Element),
              fem::core::solidField(result, corners, ResultQuantity::Sxx,
                                    fem::core::Averaging::Nodal));
    } else {
        const fem::core::PlaneCorners corners = fem::core::planeCorners(result);
        CHECK(corners.count() ==
              static_cast<std::uint32_t>(mesh->elementCount() *
                                         fem::core::elementTypeInfo(type).nodeCount));
        check(corners,
              fem::core::planeField(result, corners, ResultQuantity::Sxx,
                                    fem::core::Averaging::Element),
              fem::core::planeField(result, corners, ResultQuantity::Sxx,
                                    fem::core::Averaging::Nodal));
    }
}

TEST_CASE("REQ-028-08: a Hex27 with the reduced rule and minimal supports is singular",
          "[core][quadratic_analysis]")
{
    const std::string hint = "Reduced integration can leave spurious modes; try Full integration.";
    const auto mesh = solidGrid(ElementType::Hex27, 1, 1, 1, [](const Eigen::Vector3d& p) {
                          return Eigen::Vector3d(p.x(), p.y(), p.z());
                      }).build();
    const auto nodeAt = [&mesh](double x, double y, double z) {
        NodeIndex n = 0;
        while (n < mesh->nodeCount() &&
               (mesh->nodeCoordinates(n) - Eigen::Vector3d(x, y, z)).norm() > 1e-12) {
            ++n;
        }
        REQUIRE(n < mesh->nodeCount());
        return n;
    };
    const auto modelOf = [&](Integration integration) {
        // 3-2-1 supports: only the rigid motions are held.
        Model model = solidModelOf(mesh, integration);
        restrain(model, nodeAt(0, 0, 0), DofType::U);
        restrain(model, nodeAt(0, 0, 0), DofType::V);
        restrain(model, nodeAt(0, 0, 0), DofType::W);
        restrain(model, nodeAt(1, 0, 0), DofType::V);
        restrain(model, nodeAt(1, 0, 0), DofType::W);
        restrain(model, nodeAt(0, 1, 0), DofType::W);
        model.nodalForces.push_back({.nodes = NodeIds{{mesh->nodeId(nodeAt(1, 1, 1))}},
                                     .force = Eigen::Vector3d(1.0, 0.0, 0.0)});
        return model;
    };
    const Model full = modelOf(Integration::Full);
    CHECK(fem::core::runLinearStatic(full).has_value());
    const Model reduced = modelOf(Integration::Reduced);
    const auto result =
        fem::core::runLinearStatic(reduced, {.solver = fem::core::SolverKind::Direct});
    REQUIRE_FALSE(result.has_value());
    INFO(result.error().message);
    CHECK(result.error().message.find(hint) != std::string::npos);
}

TEST_CASE("REQ-028-01: a quadratic element with a broken Jacobian names itself",
          "[core][quadratic_analysis]")
{
    // A Quad8 whose mid node of side 0 crosses the opposite side: the
    // validation or the assembly refuses it naming element 1.
    auto spec = planeGrid(ElementType::Quad8, 1, 1, [](const Eigen::Vector3d& p) {
        Eigen::Vector3d x(p.x(), p.y(), 0.0);
        if (std::abs(p.x() - 0.5) < 1e-12 && std::abs(p.y()) < 1e-12) {
            x.y() = 1.5; // the mid node of the bottom side, above the top
        }
        return x;
    });
    Model model = planeModelOf(spec.build());
    restrain(model, 0, DofType::U);
    restrain(model, 0, DofType::V);
    const auto result = fem::core::runLinearStatic(model);
    REQUIRE_FALSE(result.has_value());
    INFO(result.error().message);
    CHECK(result.error().message.find("element 1") != std::string::npos);
}
