// Feature 028 (NFR-028-01, 02): the convergence rates of the quadratic 2D
// and 3D elements on a smooth exact solution, and the benchmarks with them:
// Cook's membrane, NAFEMS LE1 and LE10, Lame's thick cylinder and a slender
// cantilever one element thick with the reduced rule.
//
// The meshes are built here from a parametric map of the unit square or
// cube applied to every node, the mid nodes included: on a curved boundary
// (the ellipses of LE1 and LE10, the circles of Lame) the mid nodes lie on
// the exact curve, as the order elevation of feature 029 will put them.

#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC diagnostic ignored "-Wmaybe-uninitialized"
#endif

#include "detail/quadratic_continuum.hpp"
#include "plane_models.hpp"

#include <fem/core/element_type.hpp>
#include <fem/core/isoparametric.hpp>
#include <fem/core/mesh.hpp>
#include <fem/core/mesh_builder.hpp>
#include <fem/core/model.hpp>
#include <fem/core/quadrature.hpp>
#include <fem/core/shape_functions.hpp>
#include <fem/core/static_analysis.hpp>

#include <catch2/catch_message.hpp>
#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>

#include <Eigen/Core>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <functional>
#include <map>
#include <memory>
#include <numbers>
#include <string>
#include <utility>
#include <vector>

using fem::core::DofType;
using fem::core::EdgeAxes;
using fem::core::ElementFamily;
using fem::core::ElementIndex;
using fem::core::ElementType;
using fem::core::ExternalId;
using fem::core::FaceLoad;
using fem::core::GroupRef;
using fem::core::Integration;
using fem::core::Model;
using fem::core::NodeIndex;
using fem::core::PlaneState;
using fem::core::StaticResult;
using fem::core::test::checked;

namespace {

constexpr double kPi = std::numbers::pi;
constexpr double kTol = 1e-9;

using Param = Eigen::Vector3d; // a point of the unit square or cube
using ParamMap = std::function<Eigen::Vector3d(const Param&)>;
using Key = std::array<int, 3>;

// The vertices of the cells on multiples of 4 lattice units, so that every
// node of a quadratic element (the mid nodes, also of a pyramid's slanted
// edges) is on the lattice. A node at lattice point k is at map(k / (4 n)).
class ParamMesh
{
public:
    ParamMesh(std::array<int, 3> divisions, ParamMap map)
        : m_divisions(divisions)
        , m_map(std::move(map))
    {}

    // Moving the index may throw: the std::map of MSVC allocates its head
    // node when moved, so the moves say so instead of being noexcept.
    ParamMesh(const ParamMesh&) = default;
    ParamMesh& operator=(const ParamMesh&) = default;
    ParamMesh(ParamMesh&&) noexcept(false) = default;
    ParamMesh& operator=(ParamMesh&&) noexcept(false) = default;
    ~ParamMesh() = default;

    // An element of `type` with its vertices (lattice points) in its local
    // order, flipped if needed so that it is positively oriented.
    void add(ElementType type, std::vector<Key> vertices)
    {
        const ElementType linear = linearOf(type);
        if (fem::core::elementTypeInfo(type).dimension == 3 && !positive(linear, vertices)) {
            flip(fem::core::elementTypeInfo(type).family, vertices);
        }
        std::vector<int> nodes;
        for (const auto& xi : fem::core::referenceNodeCoordinates(type)) {
            fem::core::ShapeValues shape;
            fem::core::evaluateShape(linear, xi, shape);
            Eigen::Vector3d p = Eigen::Vector3d::Zero();
            for (std::size_t i = 0; i < vertices.size(); ++i) {
                p +=
                    shape.n.at(i) * Eigen::Vector3d(vertices[i][0], vertices[i][1], vertices[i][2]);
            }
            const Key key = {static_cast<int>(std::lround(p.x())),
                             static_cast<int>(std::lround(p.y())),
                             static_cast<int>(std::lround(p.z()))};
            const auto [it, added] = m_index.try_emplace(key, static_cast<int>(m_params.size()));
            if (added) {
                Param s = Param::Zero();
                for (std::size_t k = 0; k < 3; ++k) {
                    s(static_cast<Eigen::Index>(k)) =
                        static_cast<double>(key.at(k)) / (4.0 * std::max(1, m_divisions.at(k)));
                }
                m_params.push_back(s);
            }
            nodes.push_back(it->second);
        }
        m_elements.emplace_back(type, std::move(nodes));
    }

    // Nodes with ids from 1 (node i has the id i + 1), elements with ids
    // from 1, all in the group "body".
    [[nodiscard]] std::shared_ptr<const fem::core::Mesh> build() const
    {
        fem::core::MeshBuilder builder;
        for (std::size_t i = 0; i < m_params.size(); ++i) {
            (void)checked(builder.addNode(static_cast<ExternalId>(i + 1), m_map(m_params[i])));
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

    // The parametric point of a node of the built mesh.
    [[nodiscard]] const Param& param(const fem::core::Mesh& mesh, NodeIndex node) const
    {
        return m_params.at(static_cast<std::size_t>(mesh.nodeId(node) - 1));
    }

private:
    static ElementType linearOf(ElementType type)
    {
        switch (fem::core::elementTypeInfo(type).family) {
        case ElementFamily::Triangle:
            return ElementType::Tri3;
        case ElementFamily::Quadrilateral:
            return ElementType::Quad4;
        case ElementFamily::Tetrahedron:
            return ElementType::Tet4;
        case ElementFamily::Wedge:
            return ElementType::Wedge6;
        case ElementFamily::Pyramid:
            return ElementType::Pyramid5;
        default:
            return ElementType::Hex8;
        }
    }

    static bool positive(ElementType linear, const std::vector<Key>& vertices)
    {
        fem::core::ElementNodes nodes;
        nodes.type = linear;
        nodes.count = static_cast<int>(vertices.size());
        std::array<double, 3> centre{};
        const auto reference = fem::core::referenceNodeCoordinates(linear);
        for (std::size_t i = 0; i < vertices.size(); ++i) {
            nodes.x.at(i) = Eigen::Vector3d(vertices[i][0], vertices[i][1], vertices[i][2]);
            for (std::size_t k = 0; k < 3; ++k) {
                centre.at(k) += reference[i].at(k) / static_cast<double>(vertices.size());
            }
        }
        return fem::core::evaluateGeometry(nodes, centre).has_value();
    }

    static void flip(ElementFamily family, std::vector<Key>& v)
    {
        switch (family) {
        case ElementFamily::Tetrahedron:
            std::swap(v[1], v[2]);
            break;
        case ElementFamily::Wedge:
            std::swap(v[1], v[2]);
            std::swap(v[4], v[5]);
            break;
        case ElementFamily::Pyramid:
            std::swap(v[1], v[3]);
            break;
        default:
            std::swap_ranges(v.begin(), v.begin() + 4, v.begin() + 4);
            break;
        }
    }

    std::array<int, 3> m_divisions;
    ParamMap m_map;
    std::map<Key, int> m_index;
    std::vector<Param> m_params;
    std::vector<std::pair<ElementType, std::vector<int>>> m_elements;
};

// nx x ny cells of the unit square as Quad8 or Quad9 (one per cell) or Tri6
// (two, alternating diagonals).
ParamMesh planeGrid(ElementType type, int nx, int ny, ParamMap map)
{
    ParamMesh mesh({nx, ny, 0}, std::move(map));
    for (int j = 0; j < ny; ++j) {
        for (int i = 0; i < nx; ++i) {
            const Key a = {4 * i, 4 * j, 0};
            const Key b = {(4 * i) + 4, 4 * j, 0};
            const Key c = {(4 * i) + 4, (4 * j) + 4, 0};
            const Key d = {4 * i, (4 * j) + 4, 0};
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

// nx x ny x nz cells of the unit cube as Hex20 or Hex27 (one per cell),
// Wedge15 or Wedge18 (two), Tet10 (six, Kuhn's split around the diagonal
// from (0, 0, 0) to (1, 1, 1) of each cell, or with `mirrored` from
// (0, 0, 1) to (1, 1, 0): conforming either way) or Pyramid13 (six, one on
// each face with its apex at the centre).
ParamMesh solidGrid(ElementType type, int nx, int ny, int nz, ParamMap map, bool mirrored = false)
{
    ParamMesh mesh({nx, ny, nz}, std::move(map));
    const ElementFamily family = fem::core::elementTypeInfo(type).family;
    for (int k = 0; k < nz; ++k) {
        for (int j = 0; j < ny; ++j) {
            for (int i = 0; i < nx; ++i) {
                const auto c = [&](int a, int b, int d) {
                    return Key{(4 * i) + (4 * a), (4 * j) + (4 * b), (4 * k) + (4 * d)};
                };
                if (family == ElementFamily::Hexahedron) {
                    mesh.add(type, {c(0, 0, 0), c(1, 0, 0), c(1, 1, 0), c(0, 1, 0), c(0, 0, 1),
                                    c(1, 0, 1), c(1, 1, 1), c(0, 1, 1)});
                } else if (family == ElementFamily::Wedge) {
                    mesh.add(type, {c(0, 0, 0), c(1, 0, 0), c(0, 1, 0), c(0, 0, 1), c(1, 0, 1),
                                    c(0, 1, 1)});
                    mesh.add(type, {c(1, 0, 0), c(1, 1, 0), c(0, 1, 0), c(1, 0, 1), c(1, 1, 1),
                                    c(0, 1, 1)});
                } else if (family == ElementFamily::Pyramid) {
                    const Key apex = {(4 * i) + 2, (4 * j) + 2, (4 * k) + 2};
                    const std::array<std::array<std::array<int, 3>, 4>, 6> faces = {{
                        {{{0, 0, 0}, {0, 1, 0}, {1, 1, 0}, {1, 0, 0}}},
                        {{{0, 0, 1}, {1, 0, 1}, {1, 1, 1}, {0, 1, 1}}},
                        {{{0, 0, 0}, {1, 0, 0}, {1, 0, 1}, {0, 0, 1}}},
                        {{{0, 1, 0}, {0, 1, 1}, {1, 1, 1}, {1, 1, 0}}},
                        {{{0, 0, 0}, {0, 0, 1}, {0, 1, 1}, {0, 1, 0}}},
                        {{{1, 0, 0}, {1, 1, 0}, {1, 1, 1}, {1, 0, 1}}},
                    }};
                    for (const auto& face : faces) {
                        std::vector<Key> v;
                        v.reserve(face.size() + 1);
                        for (const auto& p : face) {
                            v.push_back(c(p[0], p[1], p[2]));
                        }
                        v.push_back(apex);
                        mesh.add(type, v);
                    }
                } else {
                    const std::array<std::array<int, 3>, 6> paths = {
                        {{0, 1, 2}, {0, 2, 1}, {1, 0, 2}, {1, 2, 0}, {2, 0, 1}, {2, 1, 0}}};
                    for (const auto& path : paths) {
                        std::array<int, 3> step = {0, 0, 0};
                        const auto corner = [&](const std::array<int, 3>& q) {
                            return c(q[0], q[1], mirrored ? 1 - q[2] : q[2]);
                        };
                        std::vector<Key> v = {corner(step)};
                        for (const int axis : {path[0], path[1]}) {
                            step.at(static_cast<std::size_t>(axis)) = 1;
                            v.push_back(corner(step));
                        }
                        v.push_back(corner({1, 1, 1}));
                        mesh.add(type, v);
                    }
                }
            }
        }
    }
    return mesh;
}

bool near(double a, double b)
{
    return std::abs(a - b) < kTol;
}

void restrainNode(Model& model, NodeIndex node, DofType dof, double value = 0.0)
{
    fem::core::test::restrain(model, {model.mesh->nodeId(node)}, dof, value);
}

// The nodes whose parametric point satisfies `where`.
std::vector<NodeIndex> nodesWhere(const ParamMesh& spec, const fem::core::Mesh& mesh,
                                  const std::function<bool(const Param&)>& where)
{
    std::vector<NodeIndex> nodes;
    for (NodeIndex n = 0; n < mesh.nodeCount(); ++n) {
        if (where(spec.param(mesh, n))) {
            nodes.push_back(n);
        }
    }
    return nodes;
}

std::vector<ExternalId> idsOf(const fem::core::Mesh& mesh, const std::vector<NodeIndex>& nodes)
{
    std::vector<ExternalId> ids;
    ids.reserve(nodes.size());
    for (const NodeIndex n : nodes) {
        ids.push_back(mesh.nodeId(n));
    }
    return ids;
}

NodeIndex nodeAt(const ParamMesh& spec, const fem::core::Mesh& mesh, const Param& p)
{
    const auto nodes =
        nodesWhere(spec, mesh, [&](const Param& q) { return (q - p).norm() < kTol; });
    REQUIRE(nodes.size() == 1);
    return nodes.front();
}

// The sides of the 2D elements whose three nodes satisfy `where`.
std::vector<fem::core::ElementSide> sidesWhere(const ParamMesh& spec, const fem::core::Mesh& mesh,
                                               const std::function<bool(const Param&)>& where)
{
    std::vector<fem::core::ElementSide> sides;
    for (ElementIndex e = 0; e < mesh.elementCount(); ++e) {
        const auto nodes = mesh.elementNodes(e);
        const int vertices = fem::core::elementTypeInfo(mesh.elementType(e)).vertexCount;
        const auto on = [&](int local) {
            return where(spec.param(mesh, nodes[static_cast<std::size_t>(local)]));
        };
        for (int k = 0; k < vertices; ++k) {
            if (on(k) && on((k + 1) % vertices) && on(vertices + k)) {
                sides.push_back({.element = mesh.elementId(e), .side = k});
            }
        }
    }
    return sides;
}

// The faces of the 3D elements whose nodes all satisfy `where`.
std::vector<fem::core::ElementFace> facesWhere(const ParamMesh& spec, const fem::core::Mesh& mesh,
                                               const std::function<bool(const Param&)>& where)
{
    std::vector<fem::core::ElementFace> found;
    for (ElementIndex e = 0; e < mesh.elementCount(); ++e) {
        const auto nodes = mesh.elementNodes(e);
        const auto faces = fem::core::detail::quadraticFaces(mesh.elementType(e));
        for (std::size_t f = 0; f < faces.size(); ++f) {
            bool all = true;
            for (int n = 0; n < faces[f].count; ++n) {
                all =
                    all &&
                    where(spec.param(mesh, nodes[faces[f].nodes.at(static_cast<std::size_t>(n))]));
            }
            if (all) {
                found.push_back({.element = mesh.elementId(e), .face = static_cast<int>(f)});
            }
        }
    }
    return found;
}

Model planeModelOf(std::shared_ptr<const fem::core::Mesh> mesh, PlaneState state, double e,
                   double nu, double thickness = 1.0, Integration integration = Integration::Full)
{
    Model model;
    model.mesh = std::move(mesh);
    model.materials.push_back(fem::core::test::elastic("Steel", e, nu));
    model.planeAssignments.push_back({.elements = GroupRef{"body"},
                                      .state = state,
                                      .material = "Steel",
                                      .thickness = thickness,
                                      .integration = integration});
    return model;
}

Model solidModelOf(std::shared_ptr<const fem::core::Mesh> mesh, double e, double nu,
                   Integration integration = Integration::Full)
{
    Model model;
    model.mesh = std::move(mesh);
    model.materials.push_back(fem::core::test::elastic("Steel", e, nu));
    model.solidAssignments.push_back(
        {.elements = GroupRef{"body"}, .material = "Steel", .integration = integration});
    return model;
}

StaticResult solve(const Model& model, fem::core::SolverKind solver = fem::core::SolverKind::Direct)
{
    fem::core::StaticOptions options;
    options.solver = solver;
    return checked(fem::core::runLinearStatic(model, options));
}

// The nodal average (the mean over the elements at the node) of the
// stresses at a node: xx, yy, zz, xy, yz, zx (2D: xx, yy, zz, xy, 0, 0).
Eigen::Matrix3d nodalStress(const StaticResult& result, NodeIndex node)
{
    const fem::core::Mesh& mesh = *result.mesh;
    Eigen::Matrix3d sum = Eigen::Matrix3d::Zero();
    int count = 0;
    for (ElementIndex e = 0; e < mesh.elementCount(); ++e) {
        const auto nodes = mesh.elementNodes(e);
        for (std::size_t k = 0; k < nodes.size(); ++k) {
            if (nodes[k] != node) {
                continue;
            }
            Eigen::Matrix3d s = Eigen::Matrix3d::Zero();
            if (mesh.dimension() == 3) {
                const auto& t = result.solids.stressOf(e)[k];
                s << t.xx, t.xy, t.zx, t.xy, t.yy, t.yz, t.zx, t.yz, t.zz;
            } else {
                const auto& t = result.planes.stressOf(e)[k];
                s << t.xx, t.xy, 0.0, t.xy, t.yy, 0.0, 0.0, 0.0, t.zz;
            }
            sum += s;
            ++count;
        }
    }
    REQUIRE(count > 0);
    return sum / count;
}

double relative(double value, double target)
{
    return std::abs(value - target) / std::abs(target);
}

// ---------------------------------------------------------------------------
// NFR-028-01: u = grad(phi) with phi harmonic has div u = 0 and lap u = 0, so
// it solves Navier's equations without body forces for any material (plane
// stress too). 2D: phi = e^x cos y. 3D: phi = e^x cos(a y) cos(a z), a^2 =
// 1/2. The strains are the Hessian of phi.

constexpr double kConvE = 1000.0;
constexpr double kConvNu = 0.3;

struct ExactField
{
    Eigen::Vector3d u;
    Eigen::Matrix3d strain;
};

ExactField exact2d(const Eigen::Vector3d& x)
{
    const double ex = std::exp(x.x());
    const double c = std::cos(x.y());
    const double s = std::sin(x.y());
    ExactField f{};
    f.u = Eigen::Vector3d(ex * c, -ex * s, 0.0);
    f.strain << ex * c, -ex * s, 0.0, -ex * s, -ex * c, 0.0, 0.0, 0.0, 0.0;
    return f;
}

ExactField exact3d(const Eigen::Vector3d& x)
{
    const double a = std::sqrt(0.5);
    const double ex = std::exp(x.x());
    const double cy = std::cos(a * x.y());
    const double sy = std::sin(a * x.y());
    const double cz = std::cos(a * x.z());
    const double sz = std::sin(a * x.z());
    ExactField f{};
    f.u = Eigen::Vector3d(ex * cy * cz, -a * ex * sy * cz, -a * ex * cy * sz);
    const double xx = ex * cy * cz;
    const double xy = -a * ex * sy * cz;
    const double xz = -a * ex * cy * sz;
    const double yz = a * a * ex * sy * sz;
    f.strain << xx, xy, xz, xy, -a * a * xx, yz, xz, yz, -a * a * xx;
    return f;
}

// The strain energy density of a strain (plane stress in 2D).
double energyDensity(const Eigen::Matrix3d& e, bool plane)
{
    const double g = kConvE / (2.0 * (1.0 + kConvNu));
    if (plane) {
        const double c = kConvE / (1.0 - (kConvNu * kConvNu));
        const double normal =
            c * ((e(0, 0) * e(0, 0)) + (e(1, 1) * e(1, 1)) + (2.0 * kConvNu * e(0, 0) * e(1, 1)));
        return 0.5 * (normal + (g * 4.0 * e(0, 1) * e(0, 1)));
    }
    const double lambda = kConvE * kConvNu / ((1.0 + kConvNu) * (1.0 - (2.0 * kConvNu)));
    const double trace = e.trace();
    return 0.5 * ((lambda * trace * trace) + (2.0 * g * e.cwiseProduct(e).sum()));
}

struct Errors
{
    double l2 = 0.0;     // || u - u_h || / || u ||
    double energy = 0.0; // || u - u_h ||_E / || u ||_E
};

// The errors integrated element by element with a high-order rule.
Errors errorsOf(const StaticResult& result,
                const std::function<ExactField(const Eigen::Vector3d&)>& exact)
{
    const fem::core::Mesh& mesh = *result.mesh;
    const bool plane = mesh.dimension() == 2;
    double l2 = 0.0;
    double l2Norm = 0.0;
    double energy = 0.0;
    double energyNorm = 0.0;
    for (ElementIndex e = 0; e < mesh.elementCount(); ++e) {
        const ElementType type = mesh.elementType(e);
        const ElementFamily family = fem::core::elementTypeInfo(type).family;
        const auto nodes = mesh.elementNodes(e);
        fem::core::ElementNodes geometry;
        geometry.type = type;
        geometry.count = static_cast<int>(nodes.size());
        for (std::size_t k = 0; k < nodes.size(); ++k) {
            geometry.x.at(k) = mesh.nodeCoordinates(nodes[k]);
        }
        for (const auto& point :
             fem::core::quadrature(family, fem::core::maxQuadratureDegree(family))) {
            const auto g = checked(fem::core::evaluateGeometry(geometry, point.xi));
            const double w = point.weight * g.measure;
            Eigen::Vector3d uh = Eigen::Vector3d::Zero();
            Eigen::Matrix3d grad = Eigen::Matrix3d::Zero(); // du_i / dx_j
            for (std::size_t k = 0; k < nodes.size(); ++k) {
                const Eigen::Vector3d& uk =
                    result.displacements[static_cast<std::size_t>(nodes[k])];
                uh += g.shape.n.at(k) * uk;
                const auto& d = g.shape.dn.at(k);
                grad += uk * Eigen::RowVector3d(d[0], d[1], d[2]);
            }
            const ExactField f = exact(g.position);
            Eigen::Matrix3d strain = 0.5 * (grad + grad.transpose());
            if (plane) {
                strain.row(2).setZero();
                strain.col(2).setZero();
                uh.z() = 0.0;
            }
            l2 += w * (f.u - uh).squaredNorm();
            l2Norm += w * f.u.squaredNorm();
            energy += w * energyDensity(f.strain - strain, plane);
            energyNorm += w * energyDensity(f.strain, plane);
        }
    }
    return {.l2 = std::sqrt(l2 / l2Norm), .energy = std::sqrt(energy / energyNorm)};
}

// Solves on n x n (x n) cells of the domain, the exact displacements held
// on every boundary node.
Errors convergenceRun(ElementType type, int n)
{
    const bool plane = fem::core::elementTypeInfo(type).dimension == 2;
    const ParamMesh spec =
        plane ? planeGrid(type, n, n,
                          [](const Param& p) {
                              return Eigen::Vector3d(p.x() + (0.25 * p.y()), p.y(), 0.0);
                          })
              : solidGrid(type, n, n, n, [](const Param& p) {
                    return Eigen::Vector3d(p.x() + (0.2 * p.y()) + (0.1 * p.z()),
                                           p.y() + (0.1 * p.z()), p.z());
                });
    const auto mesh = spec.build();
    Model model = plane ? planeModelOf(mesh, PlaneState::PlaneStress, kConvE, kConvNu)
                        : solidModelOf(mesh, kConvE, kConvNu);
    const auto exact = plane ? exact2d : exact3d;
    const auto boundary = nodesWhere(spec, *mesh, [plane](const Param& p) {
        bool on = false;
        for (int k = 0; k < (plane ? 2 : 3); ++k) {
            on = on || near(p(k), 0.0) || near(p(k), 1.0);
        }
        return on;
    });
    for (const NodeIndex node : boundary) {
        const Eigen::Vector3d u = exact(mesh->nodeCoordinates(node)).u;
        restrainNode(model, node, DofType::U, u.x());
        restrainNode(model, node, DofType::V, u.y());
        if (!plane) {
            restrainNode(model, node, DofType::W, u.z());
        }
    }
    return errorsOf(solve(model), exact);
}

// ---------------------------------------------------------------------------
// Cantilevers: L = 20, h = 1 (b = 1), E = 1000, nu = 0.3, a tip shear of 1
// as a uniform traction on the end; every node of the root held. Beam
// theory: v = P L^3 / (3 E I) + P L / (k G A), k = 5/6 (the shear part is
// 0.2% of the total).
constexpr double kBeamE = 1000.0;
constexpr double kBeamNu = 0.3;
constexpr double kBeamL = 20.0;

double beamTheory()
{
    const double inertia = 1.0 / 12.0;
    const double g = kBeamE / (2.0 * (1.0 + kBeamNu));
    return (kBeamL * kBeamL * kBeamL / (3.0 * kBeamE * inertia)) + (kBeamL / (5.0 / 6.0 * g));
}

} // namespace

TEST_CASE("NFR-028-01: the quadratic 2D elements converge at rates 3 (L2) and 2 (energy)",
          "[core][quadratic][convergence]")
{
    const ElementType type = GENERATE(ElementType::Tri6, ElementType::Quad8, ElementType::Quad9);
    const std::string name(fem::core::elementTypeInfo(type).name);
    CAPTURE(name);
    std::vector<Errors> errors;
    for (const int n : {2, 4, 8, 16}) {
        errors.push_back(convergenceRun(type, n));
        WARN("NFR-028-01 " << name << " " << n << " x " << n << ": L2 error " << errors.back().l2
                           << ", energy error " << errors.back().energy);
    }
    const auto rate = [&](double Errors::* which, std::size_t i) {
        return std::log2(errors[i - 1].*which / errors[i].*which);
    };
    WARN("NFR-028-01 " << name << " rates 2-4, 4-8, 8-16: L2 " << rate(&Errors::l2, 1) << ", "
                       << rate(&Errors::l2, 2) << ", " << rate(&Errors::l2, 3) << "; energy "
                       << rate(&Errors::energy, 1) << ", " << rate(&Errors::energy, 2) << ", "
                       << rate(&Errors::energy, 3));
    CHECK(rate(&Errors::l2, 3) >= 2.8);
    CHECK(rate(&Errors::energy, 3) >= 1.8);
}

TEST_CASE("NFR-028-01: the quadratic 3D elements converge at rates 3 (L2) and 2 (energy)",
          "[core][quadratic][convergence]")
{
    // 2, 4 and 8 cells per side (16 would take too long for a unit test):
    // the rates between 4 and 8.
    const ElementType type =
        GENERATE(ElementType::Tet10, ElementType::Hex20, ElementType::Hex27, ElementType::Wedge15,
                 ElementType::Wedge18, ElementType::Pyramid13);
    const std::string name(fem::core::elementTypeInfo(type).name);
    CAPTURE(name);
    std::vector<Errors> errors;
    for (const int n : {2, 4, 8}) {
        errors.push_back(convergenceRun(type, n));
        WARN("NFR-028-01 " << name << " " << n << "^3: L2 error " << errors.back().l2
                           << ", energy error " << errors.back().energy);
    }
    const auto rate = [&](double Errors::* which, std::size_t i) {
        return std::log2(errors[i - 1].*which / errors[i].*which);
    };
    WARN("NFR-028-01 " << name << " rates 2-4, 4-8: L2 " << rate(&Errors::l2, 1) << ", "
                       << rate(&Errors::l2, 2) << "; energy " << rate(&Errors::energy, 1) << ", "
                       << rate(&Errors::energy, 2));
    CHECK(rate(&Errors::l2, 2) >= 2.8);
    CHECK(rate(&Errors::energy, 2) >= 1.8);
}

TEST_CASE("NFR-028-02: the Cook membrane with Quad8", "[core][quadratic][benchmark]")
{
    // E = 1, nu = 1/3, t = 1, plane stress; a total shear 1 on the right
    // edge (length 16); 8 x 8 Quad8; v at the top right corner. NFR-028-02
    // quotes the literature's 23.96, but with these data the Quad8 converges
    // to 25.13 (8, 16, 32 cells per side: 24.91, 25.06, 25.13; plane strain:
    // 22.29, 22.47, 22.55), as the 024 elements did (test "Cook's membrane")
    // and as an independent CST code does (plane stress, 16 to 128 cells per
    // side: 22.18, 24.11, 24.79, 25.03): checked against 25.1 within 1%, the
    // literature value recorded (a spec correction is proposed).
    constexpr int kN = 8;
    const ParamMesh spec = planeGrid(ElementType::Quad8, kN, kN, [](const Param& p) {
        const double s = p.x();
        const double t = p.y();
        return Eigen::Vector3d(48.0 * s, ((1.0 - s) * 44.0 * t) + (s * (44.0 + 16.0 * t)), 0.0);
    });
    const auto mesh = spec.build();
    Model model = planeModelOf(mesh, PlaneState::PlaneStress, 1.0, 1.0 / 3.0);
    const auto root =
        idsOf(*mesh, nodesWhere(spec, *mesh, [](const Param& p) { return near(p.x(), 0.0); }));
    fem::core::test::restrain(model, root, DofType::U);
    fem::core::test::restrain(model, root, DofType::V);
    const auto right = sidesWhere(spec, *mesh, [](const Param& p) { return near(p.x(), 1.0); });
    REQUIRE(right.size() == kN);
    model.edgeLoads.push_back(
        {.sides = right,
         .axes = EdgeAxes::Global,
         .start = std::vector<Eigen::Vector2d>(right.size(), Eigen::Vector2d(0.0, 1.0 / 16.0)),
         .end = std::vector<Eigen::Vector2d>(right.size(), Eigen::Vector2d(0.0, 1.0 / 16.0))});
    const StaticResult result = solve(model);
    CHECK(std::abs(result.appliedForce.y() - 1.0) < 1e-12);
    const double tip =
        result.displacements[static_cast<std::size_t>(nodeAt(spec, *mesh, {1.0, 1.0, 0.0}))].y();
    WARN("NFR-028-02 Cook's membrane, 8 x 8 Quad8: v = "
         << tip << " (converged 25.1, error " << 100.0 * relative(tip, 25.1)
         << "%; literature 23.96, error " << 100.0 * relative(tip, 23.96) << "%)");
    CHECK(relative(tip, 25.1) <= 0.01);
}

TEST_CASE("NFR-028-02: NAFEMS LE1 with Quad8 and Tri6", "[core][quadratic][benchmark]")
{
    // Plane stress, t = 0.1, E = 210e3, nu = 0.3; an outward pressure of 10
    // MPa on the outer ellipse; sigma_yy = 92.7 MPa at D = (2, 0), the nodal
    // average.
    const ElementType type = GENERATE(ElementType::Quad8, ElementType::Tri6);
    const std::string name(fem::core::elementTypeInfo(type).name);
    constexpr int kRadial = 16;
    constexpr int kAround = 32;
    const ParamMesh spec = planeGrid(type, kRadial, kAround, [](const Param& p) {
        const double phi = p.y() * kPi / 2.0;
        const Eigen::Vector2d inner(2.0 * std::cos(phi), 1.0 * std::sin(phi));
        const Eigen::Vector2d outer(3.25 * std::cos(phi), 2.75 * std::sin(phi));
        const Eigen::Vector2d x = inner + (p.x() * (outer - inner));
        return Eigen::Vector3d(x.x(), x.y(), 0.0);
    });
    const auto mesh = spec.build();
    Model model = planeModelOf(mesh, PlaneState::PlaneStress, 210e3, 0.3, 0.1);
    fem::core::test::restrain(
        model,
        idsOf(*mesh, nodesWhere(spec, *mesh, [](const Param& p) { return near(p.y(), 0.0); })),
        DofType::V);
    fem::core::test::restrain(
        model,
        idsOf(*mesh, nodesWhere(spec, *mesh, [](const Param& p) { return near(p.y(), 1.0); })),
        DofType::U);
    const auto outer = sidesWhere(spec, *mesh, [](const Param& p) { return near(p.x(), 1.0); });
    REQUIRE(outer.size() == kAround);
    model.edgeLoads.push_back(
        {.sides = outer,
         .axes = EdgeAxes::NormalTangent,
         .start = std::vector<Eigen::Vector2d>(outer.size(), Eigen::Vector2d(10.0, 0.0)),
         .end = std::vector<Eigen::Vector2d>(outer.size(), Eigen::Vector2d(10.0, 0.0))});
    const StaticResult result = solve(model);
    const NodeIndex d = nodeAt(spec, *mesh, {0.0, 0.0, 0.0});
    REQUIRE(mesh->nodeCoordinates(d).isApprox(Eigen::Vector3d(2.0, 0.0, 0.0), 1e-12));
    const double syy = nodalStress(result, d)(1, 1);
    WARN("NFR-028-02 NAFEMS LE1, " << kRadial << " x " << kAround << " " << name
                                   << ": sigma_yy(D) = " << syy << " MPa (target 92.7, error "
                                   << 100.0 * relative(syy, 92.7) << "%)");
    CHECK(relative(syy, 92.7) <= 0.02);
}

TEST_CASE("NFR-028-02: NAFEMS LE10 with Hex20 and Tet10", "[core][quadratic][benchmark]")
{
    // A quarter of the thick plate between the ellipses (x/2)^2 + y^2 = 1 and
    // (x/3.25)^2 + (y/2.75)^2 = 1, z in [-0.3, 0.3], E = 210e3, nu = 0.3; a
    // pressure of 1 MPa on the top face; v = 0 on y = 0, u = 0 on x = 0,
    // u = v = 0 on the outer face, w = 0 on its middle line. sigma_yy =
    // -5.38 MPa at D = (2, 0, 0.3), the nodal average. The Tet10 split is
    // mirrored so that six tetrahedra of the cell meet at D (with the plain
    // split only two do, and their mean at D is off by 3 to 4%). With the
    // quadratic recovery of 029 (design 5.10), Hex20 at D: 3 x 6 x 2 3.95%,
    // 6 x 12 x 4 3.84% (the corner overshoots on the coarse mesh), 9 x 18 x 6
    // 2.66%, 12 x 24 x 8 1.81%; Tet10 9 x 18 x 6 0.62%. With the linear
    // recovery of 028 Hex20 6 x 12 x 4 was 1.21% and Tet10 9 x 18 x 6 2.13%.
    // Both on 9 x 18 x 6 (decided by the maintainer on 2026-12-24).
    const ElementType type = GENERATE(ElementType::Hex20, ElementType::Tet10);
    const std::string name(fem::core::elementTypeInfo(type).name);
    constexpr int kRadial = 9;
    constexpr int kAround = 18;
    constexpr int kThick = 6;
    const ParamMesh spec = solidGrid(
        type, kRadial, kAround, kThick,
        [](const Param& p) {
            const double phi = p.y() * kPi / 2.0;
            const Eigen::Vector2d inner(2.0 * std::cos(phi), std::sin(phi));
            const Eigen::Vector2d outer(3.25 * std::cos(phi), 2.75 * std::sin(phi));
            const Eigen::Vector2d x = inner + (p.x() * (outer - inner));
            return Eigen::Vector3d(x.x(), x.y(), -0.3 + (0.6 * p.z()));
        },
        true);
    const auto mesh = spec.build();
    Model model = solidModelOf(mesh, 210e3, 0.3);
    const auto ids = [&](const std::function<bool(const Param&)>& where) {
        return idsOf(*mesh, nodesWhere(spec, *mesh, where));
    };
    fem::core::test::restrain(model, ids([](const Param& p) { return near(p.y(), 0.0); }),
                              DofType::V);
    fem::core::test::restrain(model, ids([](const Param& p) { return near(p.y(), 1.0); }),
                              DofType::U);
    const auto outerFace = ids([](const Param& p) { return near(p.x(), 1.0); });
    fem::core::test::restrain(model, outerFace, DofType::U);
    fem::core::test::restrain(model, outerFace, DofType::V);
    fem::core::test::restrain(
        model, ids([](const Param& p) { return near(p.x(), 1.0) && near(p.z(), 0.5); }),
        DofType::W);
    model.faceLoads.push_back(
        {.faces = facesWhere(spec, *mesh, [](const Param& p) { return near(p.z(), 1.0); }),
         .kind = FaceLoad::Kind::Pressure,
         .value = {1.0, 0.0, 0.0}});
    const StaticResult result = solve(model, fem::core::SolverKind::Iterative);
    const NodeIndex d = nodeAt(spec, *mesh, {0.0, 0.0, 1.0});
    REQUIRE(mesh->nodeCoordinates(d).isApprox(Eigen::Vector3d(2.0, 0.0, 0.3), 1e-12));
    const double syy = nodalStress(result, d)(1, 1);
    WARN("NFR-028-02 NAFEMS LE10, " << kRadial << " x " << kAround << " x " << kThick << " " << name
                                    << ": sigma_yy(D) = " << syy << " MPa (target -5.38, error "
                                    << 100.0 * relative(syy, -5.38) << "%)");
    CHECK(relative(syy, -5.38) <= 0.03);
}

TEST_CASE("NFR-028-02: Lame's thick cylinder with axisymmetric Quad8 and with Tet10",
          "[core][quadratic][benchmark]")
{
    // a = 1, b = 2, internal pressure p = 1, plane strain (the ends held in
    // z): sigma_r = A - B / r^2, sigma_theta = A + B / r^2, A = p a^2 /
    // (b^2 - a^2), B = A b^2. Checked at the inner and the middle radius,
    // nodal averages, within 1%.
    constexpr double kP = 1.0;
    const double lameA = kP / 3.0;
    const double lameB = 4.0 * lameA;
    const auto radial = [&](double r) { return lameA - (lameB / (r * r)); };
    const auto hoop = [&](double r) { return lameA + (lameB / (r * r)); };
    const auto report = [&](const std::string& label, double r, double sr, double st) {
        WARN("NFR-028-02 Lame, " << label << ", r = " << r << ": sigma_r = " << sr << " (exact "
                                 << radial(r) << ", error " << 100.0 * relative(sr, radial(r))
                                 << "%), sigma_theta = " << st << " (exact " << hoop(r)
                                 << ", error " << 100.0 * relative(st, hoop(r)) << "%)");
        CHECK(relative(sr, radial(r)) <= 0.01);
        CHECK(relative(st, hoop(r)) <= 0.01);
    };

    SECTION("axisymmetric Quad8")
    {
        constexpr int kRadial = 16;
        const ParamMesh spec = planeGrid(ElementType::Quad8, kRadial, 1, [](const Param& p) {
            return Eigen::Vector3d(1.0 + p.x(), 0.25 * p.y(), 0.0);
        });
        const auto mesh = spec.build();
        Model model = planeModelOf(mesh, PlaneState::Axisymmetric, 1000.0, 0.3);
        fem::core::test::restrain(
            model,
            idsOf(*mesh,
                  nodesWhere(spec, *mesh,
                             [](const Param& p) { return near(p.y(), 0.0) || near(p.y(), 1.0); })),
            DofType::V);
        const auto inner = sidesWhere(spec, *mesh, [](const Param& p) { return near(p.x(), 0.0); });
        REQUIRE(inner.size() == 1);
        model.edgeLoads.push_back(
            {.sides = inner,
             .axes = EdgeAxes::NormalTangent,
             .start = std::vector<Eigen::Vector2d>(inner.size(), Eigen::Vector2d(-kP, 0.0)),
             .end = std::vector<Eigen::Vector2d>(inner.size(), Eigen::Vector2d(-kP, 0.0))});
        const StaticResult result = solve(model);
        for (const double s : {0.0, 0.5}) {
            const Eigen::Matrix3d stress = nodalStress(result, nodeAt(spec, *mesh, {s, 0.5, 0.0}));
            report("16 x 1 axisymmetric Quad8", 1.0 + s, stress(0, 0), stress(2, 2));
        }
    }
    SECTION("Tet10, a quarter of the ring")
    {
        constexpr int kRadial = 8;
        constexpr int kAround = 16;
        const ParamMesh spec =
            solidGrid(ElementType::Tet10, kRadial, kAround, 1, [](const Param& p) {
                const double r = 1.0 + p.x();
                const double angle = p.y() * kPi / 2.0;
                return Eigen::Vector3d(r * std::cos(angle), r * std::sin(angle), 0.25 * p.z());
            });
        const auto mesh = spec.build();
        Model model = solidModelOf(mesh, 1000.0, 0.3);
        const auto ids = [&](const std::function<bool(const Param&)>& where) {
            return idsOf(*mesh, nodesWhere(spec, *mesh, where));
        };
        fem::core::test::restrain(model, ids([](const Param& p) { return near(p.y(), 0.0); }),
                                  DofType::V);
        fem::core::test::restrain(model, ids([](const Param& p) { return near(p.y(), 1.0); }),
                                  DofType::U);
        fem::core::test::restrain(
            model, ids([](const Param& p) { return near(p.z(), 0.0) || near(p.z(), 1.0); }),
            DofType::W);
        model.faceLoads.push_back(
            {.faces = facesWhere(spec, *mesh, [](const Param& p) { return near(p.x(), 0.0); }),
             .kind = FaceLoad::Kind::Pressure,
             .value = {kP, 0.0, 0.0}});
        const StaticResult result = solve(model);
        for (const double s : {0.0, 0.5}) {
            const NodeIndex node = nodeAt(spec, *mesh, {s, 0.5, 0.5});
            const Eigen::Vector3d x = mesh->nodeCoordinates(node);
            const Eigen::Vector3d er = Eigen::Vector3d(x.x(), x.y(), 0.0).normalized();
            const Eigen::Vector3d et(-er.y(), er.x(), 0.0);
            const Eigen::Matrix3d stress = nodalStress(result, node);
            report("8 x 16 x 1 Tet10", 1.0 + s, er.dot(stress * er), et.dot(stress * et));
        }
    }
}

TEST_CASE("NFR-028-02: slender cantilevers one reduced element thick",
          "[core][quadratic][benchmark]")
{
    const double theory = beamTheory();
    SECTION("Quad8, reduced, 20 x 1")
    {
        const ParamMesh spec = planeGrid(ElementType::Quad8, 20, 1, [](const Param& p) {
            return Eigen::Vector3d(kBeamL * p.x(), p.y() - 0.5, 0.0);
        });
        const auto mesh = spec.build();
        Model model =
            planeModelOf(mesh, PlaneState::PlaneStress, kBeamE, kBeamNu, 1.0, Integration::Reduced);
        const auto root =
            idsOf(*mesh, nodesWhere(spec, *mesh, [](const Param& p) { return near(p.x(), 0.0); }));
        fem::core::test::restrain(model, root, DofType::U);
        fem::core::test::restrain(model, root, DofType::V);
        const auto tip = sidesWhere(spec, *mesh, [](const Param& p) { return near(p.x(), 1.0); });
        REQUIRE(tip.size() == 1);
        model.edgeLoads.push_back({.sides = tip,
                                   .axes = EdgeAxes::Global,
                                   .start = {Eigen::Vector2d(0.0, -1.0)},
                                   .end = {Eigen::Vector2d(0.0, -1.0)}});
        const StaticResult result = solve(model);
        const double v =
            -result.displacements[static_cast<std::size_t>(nodeAt(spec, *mesh, {1.0, 0.5, 0.0}))]
                 .y();
        WARN("NFR-028-02 cantilever, 20 x 1 Quad8 reduced: tip v = "
             << v << " (beam theory " << theory << ", error " << 100.0 * relative(v, theory)
             << "%)");
        CHECK(relative(v, theory) <= 0.01);
    }
    SECTION("Hex20, reduced, 20 x 1 x 2")
    {
        // One element through the depth, two across the width: with one
        // across the width too (a single column of Hex20), the spurious
        // modes of the 2 x 2 x 2 rule connect from element to element and
        // the model is a mechanism (runLinearStatic says so, with the hint).
        const ParamMesh spec = solidGrid(ElementType::Hex20, 20, 1, 2, [](const Param& p) {
            return Eigen::Vector3d(kBeamL * p.x(), p.y() - 0.5, p.z() - 0.5);
        });
        const auto mesh = spec.build();
        Model model = solidModelOf(mesh, kBeamE, kBeamNu, Integration::Reduced);
        const auto root =
            idsOf(*mesh, nodesWhere(spec, *mesh, [](const Param& p) { return near(p.x(), 0.0); }));
        for (const DofType dof : {DofType::U, DofType::V, DofType::W}) {
            fem::core::test::restrain(model, root, dof);
        }
        model.faceLoads.push_back(
            {.faces = facesWhere(spec, *mesh, [](const Param& p) { return near(p.x(), 1.0); }),
             .kind = FaceLoad::Kind::Traction,
             .value = {0.0, -1.0, 0.0}});
        REQUIRE(model.faceLoads.back().faces.size() == 2);
        const StaticResult result = solve(model);
        // The mean deflection of the nodes of the end face.
        const auto end = nodesWhere(spec, *mesh, [](const Param& p) { return near(p.x(), 1.0); });
        double v = 0.0;
        for (const NodeIndex n : end) {
            v -= result.displacements[static_cast<std::size_t>(n)].y();
        }
        v /= static_cast<double>(end.size());
        WARN("NFR-028-02 cantilever, 20 x 1 x 2 Hex20 reduced: tip v = "
             << v << " (beam theory " << theory << ", error " << 100.0 * relative(v, theory)
             << "%)");
        CHECK(relative(v, theory) <= 0.01);
    }
}
