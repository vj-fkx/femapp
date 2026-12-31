// REQ-028-01 to 06, 18: the quadratic 2D and 3D elasticity elements of
// detail/quadratic_continuum (design 028 §5.1 to 5.3).
//
// Patch tests. A constant strain field is reproduced exactly (the interior
// rows of K u* vanish, the solved inner nodes and every recovered stress are
// exact) when the rule integrates dN_i/dx det J (x 2 pi r) exactly. Per type
// (the degree of adj(J) dN/dxi in the reference coordinates):
//   Tri6       J linear: degree 2 (axisymmetric with r: 4): exact, curved.
//   Quad8/9    at most cubic in each coordinate: 3 x 3 and 2 x 2 exact,
//              curved; axisymmetric (x r) quintic: 3 x 3 exact curved,
//              2 x 2 only with straight sides (bilinear geometry).
//   Tet10      curved: cubic, the 14-point degree 5 rule is exact (the
//              former 4-point rule was not); there is no reduced rule.
//   Hex20/27   curved: quintic in each coordinate, 3 x 3 x 3 exact; with
//              straight edges (trilinear geometry) cubic: 2 x 2 x 2 exact.
//   Wedge15/18 curved: degree 4 in the triangle, 5 through the thickness:
//              6 x 3 exact; straight edges: 2 and 3, the reduced 3 x 2 exact.
//   Pyramid13  rational, but polynomial in the collapsed coordinates: the
//              27-point collapsed rule is exact, curved (found by test).
// So the patches below move the inner vertices always and the inner mid
// nodes (up to 20 % of the edge) where the rule allows it. Where it does
// not (a reduced rule on curved hexahedra, wedges or axisymmetric
// quadrilaterals), the residual was checked to be of the order
// of 1e-5 to 1e-4, as expected of a patch test that fails.

#include "detail/quadratic_continuum.hpp"

#include <fem/core/element_integration.hpp>
#include <fem/core/element_type.hpp>
#include <fem/core/isoparametric.hpp>
#include <fem/core/mesh_surface.hpp>
#include <fem/core/plane.hpp>
#include <fem/core/plane_element.hpp>
#include <fem/core/solid.hpp>
#include <fem/core/solid_element.hpp>

#include <catch2/catch_test_macros.hpp>

#include <Eigen/Cholesky>
#include <Eigen/Core>
#include <Eigen/Eigenvalues>
#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <map>
#include <numbers>
#include <string>
#include <utility>
#include <vector>

using fem::core::EdgeAxes;
using fem::core::ElementFamily;
using fem::core::ElementNodes;
using fem::core::ElementType;
using fem::core::elementTypeInfo;
using fem::core::FaceAxes;
using fem::core::Integration;
using fem::core::PlaneData;
using fem::core::PlaneState;
using fem::core::PlaneTensor;
using fem::core::SolidData;
using fem::core::SolidTensor;
namespace qc = fem::core::detail;

namespace {

constexpr double kE = 210000.0;
constexpr double kNu = 0.3;

// Deterministic numbers in [-1, 1], the same on every platform.
class Jitter
{
public:
    explicit Jitter(std::uint64_t seed)
        : m_state(seed)
    {}
    double next()
    {
        m_state = m_state * 6364136223846793005ULL + 1442695040888963407ULL;
        return static_cast<double>(m_state >> 11) * 0x1.0p-53 * 2.0 - 1.0;
    }
    Eigen::Vector3d vector3() { return {next(), next(), next()}; }

private:
    std::uint64_t m_state;
};

struct Element
{
    ElementType type = ElementType::Tri6;
    std::vector<int> nodes;
};

// A small mesh of quadratic elements given by their vertices; the other
// nodes are shared through the set of vertices they are made from (an edge,
// a face, the element).
struct TestMesh
{
    std::vector<Eigen::Vector3d> x;
    std::vector<std::vector<int>> keys; // vertices of each node (a vertex: itself)
    std::vector<Element> elements;
    std::map<std::vector<int>, int> byKey;

    int vertex(const Eigen::Vector3d& p)
    {
        const int id = static_cast<int>(x.size());
        x.push_back(p);
        keys.push_back({id});
        byKey[{id}] = id;
        return id;
    }

    int nodeOf(std::vector<int> key)
    {
        std::ranges::sort(key);
        if (const auto it = byKey.find(key); it != byKey.end()) {
            return it->second;
        }
        Eigen::Vector3d p = Eigen::Vector3d::Zero();
        for (const int v : key) {
            p += x[static_cast<std::size_t>(v)] / static_cast<double>(key.size());
        }
        const int id = static_cast<int>(x.size());
        x.push_back(p);
        keys.push_back(key);
        byKey[key] = id;
        return id;
    }

    void add(ElementType type, const std::vector<int>& vertices)
    {
        const auto& info = elementTypeInfo(type);
        const auto reference = fem::core::referenceNodeCoordinates(type);
        const auto at = [&](int k) {
            const auto& r = reference[static_cast<std::size_t>(k)];
            return Eigen::Vector3d(r[0], r[1], r[2]);
        };
        // Candidate vertex sets (local): edges, quadrilateral faces, all.
        std::vector<std::vector<int>> sets;
        std::vector<int> all;
        all.reserve(static_cast<std::size_t>(info.vertexCount));
        for (int v = 0; v < info.vertexCount; ++v) {
            all.push_back(v);
        }
        if (info.dimension == 2) {
            for (int v = 0; v < info.vertexCount; ++v) {
                sets.push_back({v, (v + 1) % info.vertexCount});
            }
        } else {
            for (const auto& face : fem::core::elementFaces(info.family)) {
                for (int v = 0; v < face.vertexCount; ++v) {
                    sets.push_back(
                        {face.vertices[static_cast<std::size_t>(v)],
                         face.vertices[static_cast<std::size_t>((v + 1) % face.vertexCount)]});
                }
            }
            for (const auto& face : fem::core::elementFaces(info.family)) {
                if (face.vertexCount == 4) {
                    sets.push_back(
                        {face.vertices[0], face.vertices[1], face.vertices[2], face.vertices[3]});
                }
            }
        }
        sets.push_back(all);
        Element element{.type = type, .nodes = vertices};
        for (int k = info.vertexCount; k < info.nodeCount; ++k) {
            bool found = false;
            for (const auto& set : sets) {
                Eigen::Vector3d mean = Eigen::Vector3d::Zero();
                for (const int v : set) {
                    mean += at(v) / static_cast<double>(set.size());
                }
                if ((mean - at(k)).norm() < 1e-9) {
                    std::vector<int> key;
                    key.reserve(set.size());
                    for (const int v : set) {
                        key.push_back(vertices[static_cast<std::size_t>(v)]);
                    }
                    element.nodes.push_back(nodeOf(key));
                    found = true;
                    break;
                }
            }
            REQUIRE(found);
        }
        elements.push_back(element);
    }

    [[nodiscard]] ElementNodes nodesOf(const Element& element) const
    {
        ElementNodes nodes;
        nodes.type = element.type;
        nodes.count = static_cast<int>(element.nodes.size());
        for (std::size_t i = 0; i < element.nodes.size(); ++i) {
            nodes.x[i] = x[static_cast<std::size_t>(element.nodes[i])];
        }
        return nodes;
    }

    // Moves the vertices for which `inner` holds by up to `vertexMove` (in
    // the plane if `planar`), puts every other node at the mean of its
    // vertices and then, with `midMove`, moves the inner ones by up to
    // midMove times the size of what they are made from.
    void distort(const std::vector<bool>& inner, double vertexMove, double midMove, bool planar,
                 std::uint64_t seed)
    {
        Jitter jitter(seed);
        const auto random = [&] {
            Eigen::Vector3d v = jitter.vector3() / std::numbers::sqrt3;
            if (planar) {
                v.z() = 0.0;
            }
            return v;
        };
        for (std::size_t i = 0; i < x.size(); ++i) {
            if (keys[i].size() == 1 && inner[i]) {
                x[i] += vertexMove * random();
            }
        }
        for (std::size_t i = 0; i < x.size(); ++i) {
            if (keys[i].size() == 1) {
                continue;
            }
            Eigen::Vector3d p = Eigen::Vector3d::Zero();
            double size = 0.0;
            for (const int v : keys[i]) {
                p += x[static_cast<std::size_t>(v)] / static_cast<double>(keys[i].size());
                size = std::max(
                    size, (x[static_cast<std::size_t>(v)] - x[static_cast<std::size_t>(keys[i][0])])
                              .norm());
            }
            x[i] = p;
            if (midMove > 0.0 && inner[i]) {
                // A face or body centre: half as much (the diagonal is longer).
                x[i] += (keys[i].size() == 2 ? 1.0 : 0.5) * midMove * size * random();
            }
        }
    }
};

// Flips a tetrahedron or pyramid given with the wrong orientation.
std::vector<int> oriented(const TestMesh& mesh, ElementType linear, std::vector<int> v)
{
    ElementNodes nodes;
    nodes.type = linear;
    nodes.count = static_cast<int>(v.size());
    for (std::size_t i = 0; i < v.size(); ++i) {
        nodes.x[i] = mesh.x[static_cast<std::size_t>(v[i])];
    }
    const std::array<double, 3> centre = linear == ElementType::Tet4
                                             ? std::array<double, 3>{0.25, 0.25, 0.25}
                                             : std::array<double, 3>{0.0, 0.0, 0.2};
    if (!fem::core::evaluateGeometry(nodes, centre)) {
        if (linear == ElementType::Tet4) {
            std::swap(v[1], v[2]);
        } else {
            std::swap(v[1], v[3]);
        }
    }
    return v;
}

// ---------------------------------------------------------------------------
// 2D meshes: nx x ny unit cells from (x0, 0).

enum class Cell2 : std::uint8_t { Tri6, Quad8, Quad9 };

struct Mesh2
{
    TestMesh mesh;
    std::vector<bool> inner; // per node, from the undistorted positions
};

Mesh2 planeMesh(int nx, int ny, double x0, const std::function<Cell2(int, int)>& cell)
{
    Mesh2 m;
    std::vector<int> grid;
    for (int j = 0; j <= ny; ++j) {
        for (int i = 0; i <= nx; ++i) {
            grid.push_back(m.mesh.vertex({x0 + i, static_cast<double>(j), 0.0}));
        }
    }
    const auto g = [&](int i, int j) {
        const int node = j * (nx + 1) + i;
        return grid[static_cast<std::size_t>(node)];
    };
    for (int j = 0; j < ny; ++j) {
        for (int i = 0; i < nx; ++i) {
            const int a = g(i, j);
            const int b = g(i + 1, j);
            const int c = g(i + 1, j + 1);
            const int d = g(i, j + 1);
            switch (cell(i, j)) {
            case Cell2::Quad8:
                m.mesh.add(ElementType::Quad8, {a, b, c, d});
                break;
            case Cell2::Quad9:
                m.mesh.add(ElementType::Quad9, {a, b, c, d});
                break;
            case Cell2::Tri6:
                if ((i + j) % 2 == 0) {
                    m.mesh.add(ElementType::Tri6, {a, b, c});
                    m.mesh.add(ElementType::Tri6, {a, c, d});
                } else {
                    m.mesh.add(ElementType::Tri6, {a, b, d});
                    m.mesh.add(ElementType::Tri6, {b, c, d});
                }
                break;
            }
        }
    }
    for (const Eigen::Vector3d& p : m.mesh.x) {
        const double eps = 1e-9;
        m.inner.push_back(p.x() > x0 + eps && p.x() < x0 + nx - eps && p.y() > eps &&
                          p.y() < ny - eps);
    }
    return m;
}

PlaneData planeData(PlaneState state)
{
    PlaneData data;
    data.state = state;
    data.youngsModulus = kE;
    data.poissonsRatio = kNu;
    data.thickness = state == PlaneState::PlaneStress ? 0.7 : 1.0;
    return data;
}

// The expected stress for a strain (eps_x, eps_y, gamma_xy, eps_z) as the
// recovery reports it.
Eigen::Vector4d planeStress(const PlaneData& data, const Eigen::Vector4d& strain)
{
    Eigen::Vector4d s = fem::core::elasticity(data.state, kE, kNu) * strain;
    if (data.state == PlaneState::PlaneStrain) {
        s(3) = kNu * (s(0) + s(1));
    } else if (data.state == PlaneState::PlaneStress) {
        s(3) = 0.0;
    }
    return s;
}

struct Assembly
{
    Eigen::MatrixXd k;
    Eigen::VectorXd f;
};

Assembly assemblePlane(const TestMesh& mesh, const std::vector<PlaneData>& data,
                       Integration integration)
{
    const auto dofs = static_cast<Eigen::Index>(2 * mesh.x.size());
    Assembly a{.k = Eigen::MatrixXd::Zero(dofs, dofs), .f = Eigen::VectorXd::Zero(dofs)};
    for (std::size_t e = 0; e < mesh.elements.size(); ++e) {
        const Element& element = mesh.elements[e];
        const auto n = static_cast<Eigen::Index>(2 * element.nodes.size());
        Eigen::MatrixXd ke = Eigen::MatrixXd::Zero(n, n);
        Eigen::VectorXd fe = Eigen::VectorXd::Zero(n);
        const auto ok = qc::quadraticPlaneStiffness(
            mesh.nodesOf(element), data[std::min(e, data.size() - 1)], integration, ke, fe);
        INFO((ok ? std::string() : ok.error().message));
        REQUIRE(ok);
        for (std::size_t i = 0; i < element.nodes.size(); ++i) {
            for (std::size_t j = 0; j < element.nodes.size(); ++j) {
                a.k.block<2, 2>(Eigen::Index{2} * element.nodes[i],
                                Eigen::Index{2} * element.nodes[j]) +=
                    ke.block<2, 2>(static_cast<Eigen::Index>(2 * i),
                                   static_cast<Eigen::Index>(2 * j));
            }
            a.f.segment<2>(Eigen::Index{2} * element.nodes[i]) +=
                fe.segment<2>(static_cast<Eigen::Index>(2 * i));
        }
    }
    return a;
}

Assembly assembleSolid(const TestMesh& mesh, const SolidData& data, Integration integration)
{
    const auto dofs = static_cast<Eigen::Index>(3 * mesh.x.size());
    Assembly a{.k = Eigen::MatrixXd::Zero(dofs, dofs), .f = Eigen::VectorXd::Zero(dofs)};
    for (const Element& element : mesh.elements) {
        const auto n = static_cast<Eigen::Index>(3 * element.nodes.size());
        Eigen::MatrixXd ke = Eigen::MatrixXd::Zero(n, n);
        Eigen::VectorXd fe = Eigen::VectorXd::Zero(n);
        const auto ok =
            qc::quadraticSolidStiffness(mesh.nodesOf(element), data, integration, ke, fe);
        INFO((ok ? std::string() : ok.error().message));
        REQUIRE(ok);
        for (std::size_t i = 0; i < element.nodes.size(); ++i) {
            for (std::size_t j = 0; j < element.nodes.size(); ++j) {
                a.k.block<3, 3>(Eigen::Index{3} * element.nodes[i],
                                Eigen::Index{3} * element.nodes[j]) +=
                    ke.block<3, 3>(static_cast<Eigen::Index>(3 * i),
                                   static_cast<Eigen::Index>(3 * j));
            }
            a.f.segment<3>(Eigen::Index{3} * element.nodes[i]) +=
                fe.segment<3>(static_cast<Eigen::Index>(3 * i));
        }
    }
    return a;
}

struct PatchErrors
{
    double residual = 0.0;     // interior rows of K u* - f, relative
    double displacement = 0.0; // solved inner nodes, relative
    double stress = 0.0;       // every node of every element, relative
};

// The interior residual and, with `solve`, the solved inner dofs.
void checkEquilibrium(const Assembly& a, const Eigen::VectorXd& exact,
                      const std::vector<bool>& innerDof, bool solve, PatchErrors& errors)
{
    const Eigen::VectorXd r = a.k * exact - a.f;
    const double scale = (a.k.cwiseAbs() * exact.cwiseAbs()).maxCoeff();
    std::vector<Eigen::Index> in;
    std::vector<Eigen::Index> out;
    for (Eigen::Index i = 0; i < exact.size(); ++i) {
        (innerDof[static_cast<std::size_t>(i)] ? in : out).push_back(i);
        if (innerDof[static_cast<std::size_t>(i)]) {
            errors.residual = std::max(errors.residual, std::abs(r(i)) / scale);
        }
    }
    if (!solve) {
        return;
    }
    const auto ni = static_cast<Eigen::Index>(in.size());
    const auto no = static_cast<Eigen::Index>(out.size());
    Eigen::MatrixXd kii(ni, ni);
    Eigen::MatrixXd kio(ni, no);
    Eigen::VectorXd rhs(ni);
    Eigen::VectorXd uo(no);
    for (Eigen::Index j = 0; j < no; ++j) {
        uo(j) = exact(out[static_cast<std::size_t>(j)]);
    }
    for (Eigen::Index i = 0; i < ni; ++i) {
        const Eigen::Index gi = in[static_cast<std::size_t>(i)];
        rhs(i) = a.f(gi);
        for (Eigen::Index j = 0; j < ni; ++j) {
            kii(i, j) = a.k(gi, in[static_cast<std::size_t>(j)]);
        }
        for (Eigen::Index j = 0; j < no; ++j) {
            kio(i, j) = a.k(gi, out[static_cast<std::size_t>(j)]);
        }
    }
    const Eigen::LLT<Eigen::MatrixXd> llt(kii);
    REQUIRE(llt.info() == Eigen::Success);
    const Eigen::VectorXd ui = llt.solve(rhs - kio * uo);
    const double size = exact.cwiseAbs().maxCoeff();
    for (Eigen::Index i = 0; i < ni; ++i) {
        errors.displacement = std::max(
            errors.displacement, std::abs(ui(i) - exact(in[static_cast<std::size_t>(i)])) / size);
    }
}

// REQ-028-01, 03: a linear field on a 2D mesh (axisymmetric: u = a r,
// v = b z + c, the constant strain field in equilibrium there).
PatchErrors planePatch(const Mesh2& m, const PlaneData& data, Integration integration, bool solve)
{
    const bool axisymmetric = data.state == PlaneState::Axisymmetric;
    Eigen::Matrix2d gradient;
    Eigen::Vector2d shift(1e-3, -2e-3);
    if (axisymmetric) {
        gradient << 1e-3, 0.0, 0.0, -2e-3;
        shift.x() = 0.0;
    } else {
        gradient << 1e-3, 4e-4, -7e-4, -2e-3;
    }
    const Eigen::Vector4d strain(gradient(0, 0), gradient(1, 1), gradient(0, 1) + gradient(1, 0),
                                 axisymmetric ? gradient(0, 0) : 0.0);
    const Eigen::Vector4d stress = planeStress(data, strain);

    const TestMesh& mesh = m.mesh;
    std::vector<Eigen::Vector2d> u;
    Eigen::VectorXd exact(static_cast<Eigen::Index>(2 * mesh.x.size()));
    std::vector<bool> innerDof;
    for (std::size_t i = 0; i < mesh.x.size(); ++i) {
        u.emplace_back(gradient * mesh.x[i].head<2>() + shift);
        exact.segment<2>(static_cast<Eigen::Index>(2 * i)) = u.back();
        innerDof.push_back(m.inner[i]);
        innerDof.push_back(m.inner[i]);
    }
    PatchErrors errors;
    checkEquilibrium(assemblePlane(mesh, {data}, integration), exact, innerDof, solve, errors);

    const double scale = stress.cwiseAbs().maxCoeff();
    for (const Element& element : mesh.elements) {
        std::vector<Eigen::Vector2d> ue;
        ue.reserve(element.nodes.size());
        for (const int n : element.nodes) {
            ue.push_back(u[static_cast<std::size_t>(n)]);
        }
        const auto result = qc::quadraticPlaneStresses(mesh.nodesOf(element), data, ue);
        REQUIRE(result);
        const auto diff = [&](const PlaneTensor& t) {
            return (Eigen::Vector4d(t.xx, t.yy, t.xy, t.zz) - stress).cwiseAbs().maxCoeff() / scale;
        };
        REQUIRE(result->count == static_cast<int>(element.nodes.size()));
        for (int i = 0; i < result->count; ++i) {
            errors.stress =
                std::max(errors.stress, diff(result->stress[static_cast<std::size_t>(i)]));
            const PlaneTensor& t = result->strain[static_cast<std::size_t>(i)];
            errors.stress = std::max(
                errors.stress,
                (Eigen::Vector3d(t.xx, t.yy, t.xy) - strain.head<3>()).cwiseAbs().maxCoeff() /
                    strain.cwiseAbs().maxCoeff());
        }
        errors.stress = std::max(errors.stress, diff(result->centroidStress));
    }
    return errors;
}

// ---------------------------------------------------------------------------
// 3D meshes: 2 x 2 x 2 unit cubes.

enum class Cell3 : std::uint8_t {
    Hex20,
    Hex27,
    Wedge15,
    Wedge18,
    Tet10,
    Pyramid13,
    PyramidTet,  // Pyramid13 with the one on the bottom split into two Tet10
    Pyramid14,   // REQ-029-12
    PyramidTet14 // Pyramid14 with the one on the bottom split into two Tet10
};

struct Mesh3
{
    TestMesh mesh;
    std::vector<bool> inner;
};

Mesh3 cubeMesh(const std::function<Cell3(int, int, int)>& cell)
{
    constexpr int kCells = 2;
    Mesh3 m;
    std::vector<int> grid;
    for (int k = 0; k <= kCells; ++k) {
        for (int j = 0; j <= kCells; ++j) {
            for (int i = 0; i <= kCells; ++i) {
                grid.push_back(m.mesh.vertex(
                    {static_cast<double>(i), static_cast<double>(j), static_cast<double>(k)}));
            }
        }
    }
    const auto g = [&](int i, int j, int k) {
        const int node = (k * (kCells + 1) + j) * (kCells + 1) + i;
        return grid[static_cast<std::size_t>(node)];
    };
    for (int k = 0; k < kCells; ++k) {
        for (int j = 0; j < kCells; ++j) {
            for (int i = 0; i < kCells; ++i) {
                const std::array<int, 8> c = {
                    g(i, j, k),     g(i + 1, j, k),     g(i + 1, j + 1, k),     g(i, j + 1, k),
                    g(i, j, k + 1), g(i + 1, j, k + 1), g(i + 1, j + 1, k + 1), g(i, j + 1, k + 1)};
                const Cell3 kind = cell(i, j, k);
                switch (kind) {
                case Cell3::Hex20:
                case Cell3::Hex27:
                    m.mesh.add(kind == Cell3::Hex20 ? ElementType::Hex20 : ElementType::Hex27,
                               {c.begin(), c.end()});
                    break;
                case Cell3::Wedge15:
                case Cell3::Wedge18: {
                    const ElementType t =
                        kind == Cell3::Wedge15 ? ElementType::Wedge15 : ElementType::Wedge18;
                    m.mesh.add(t, {c[0], c[1], c[2], c[4], c[5], c[6]});
                    m.mesh.add(t, {c[0], c[2], c[3], c[4], c[6], c[7]});
                    break;
                }
                case Cell3::Tet10: {
                    // Kuhn: the paths from corner 0 to corner 6 along the axes.
                    const std::array<int, 3> bit = {1, 2, 4};
                    const std::array<int, 8> hexOf = {0, 1, 3, 2, 4, 5, 7, 6}; // xyz bits -> Gmsh
                    std::array<int, 3> order = {0, 1, 2};
                    do {
                        int at = 0;
                        std::vector<int> v = {c[0]};
                        for (const int axis : order) {
                            at |= bit[static_cast<std::size_t>(axis)];
                            v.push_back(
                                c[static_cast<std::size_t>(hexOf[static_cast<std::size_t>(at)])]);
                        }
                        m.mesh.add(ElementType::Tet10, oriented(m.mesh, ElementType::Tet4, v));
                    } while (std::ranges::next_permutation(order).found);
                    break;
                }
                case Cell3::Pyramid13:
                case Cell3::PyramidTet:
                case Cell3::Pyramid14:
                case Cell3::PyramidTet14: {
                    const bool split = kind == Cell3::PyramidTet || kind == Cell3::PyramidTet14;
                    const ElementType pyramid =
                        kind == Cell3::Pyramid14 || kind == Cell3::PyramidTet14
                            ? ElementType::Pyramid14
                            : ElementType::Pyramid13;
                    Eigen::Vector3d centre = Eigen::Vector3d::Zero();
                    for (const int v : c) {
                        centre += m.mesh.x[static_cast<std::size_t>(v)] / 8.0;
                    }
                    const int apex = m.mesh.vertex(centre);
                    for (const auto& face : fem::core::elementFaces(ElementFamily::Hexahedron)) {
                        std::vector<int> v;
                        v.reserve(4);
                        for (int q = 0; q < 4; ++q) {
                            v.push_back(c[face.vertices[static_cast<std::size_t>(q)]]);
                        }
                        v.push_back(apex);
                        v = oriented(m.mesh, ElementType::Pyramid5, v);
                        bool bottom = true;
                        for (int q = 0; q < 4; ++q) {
                            bottom =
                                bottom &&
                                m.mesh.x[static_cast<std::size_t>(v[static_cast<std::size_t>(q)])]
                                        .z() < k + 1e-9;
                        }
                        if (split && bottom) {
                            m.mesh.add(ElementType::Tet10, oriented(m.mesh, ElementType::Tet4,
                                                                    {v[0], v[1], v[2], apex}));
                            m.mesh.add(ElementType::Tet10, oriented(m.mesh, ElementType::Tet4,
                                                                    {v[0], v[2], v[3], apex}));
                        } else {
                            m.mesh.add(pyramid, v);
                        }
                    }
                    break;
                }
                }
            }
        }
    }
    for (const Eigen::Vector3d& p : m.mesh.x) {
        const double eps = 1e-9;
        bool in = true;
        for (int d = 0; d < 3; ++d) {
            in = in && p(d) > eps && p(d) < kCells - eps;
        }
        m.inner.push_back(in);
    }
    return m;
}

SolidData solidData()
{
    SolidData data;
    data.youngsModulus = kE;
    data.poissonsRatio = kNu;
    return data;
}

Eigen::Matrix3d solidGradient()
{
    Eigen::Matrix3d a;
    a << 1e-3, 2e-4, -3e-4, 5e-4, -2e-3, 1e-4, -4e-4, 3e-4, 1.5e-3;
    return a;
}

// REQ-028-02, 03: a linear field on a 3D mesh.
PatchErrors solidPatch(const Mesh3& m, Integration integration, bool solve)
{
    const SolidData data = solidData();
    const Eigen::Matrix3d a = solidGradient();
    const Eigen::Vector3d shift(1e-3, -2e-3, 5e-4);
    Eigen::Matrix<double, 6, 1> strain;
    strain << a(0, 0), a(1, 1), a(2, 2), a(0, 1) + a(1, 0), a(1, 2) + a(2, 1), a(2, 0) + a(0, 2);
    const Eigen::Matrix<double, 6, 1> stress = fem::core::elasticity3d(kE, kNu) * strain;

    const TestMesh& mesh = m.mesh;
    std::vector<Eigen::Vector3d> u;
    Eigen::VectorXd exact(static_cast<Eigen::Index>(3 * mesh.x.size()));
    std::vector<bool> innerDof;
    for (std::size_t i = 0; i < mesh.x.size(); ++i) {
        u.emplace_back(a * mesh.x[i] + shift);
        exact.segment<3>(static_cast<Eigen::Index>(3 * i)) = u.back();
        for (int d = 0; d < 3; ++d) {
            innerDof.push_back(m.inner[i]);
        }
    }
    PatchErrors errors;
    checkEquilibrium(assembleSolid(mesh, data, integration), exact, innerDof, solve, errors);

    const double scale = stress.cwiseAbs().maxCoeff();
    const auto vec = [](const SolidTensor& t) {
        Eigen::Matrix<double, 6, 1> v;
        v << t.xx, t.yy, t.zz, t.xy, t.yz, t.zx;
        return v;
    };
    for (const Element& element : mesh.elements) {
        std::vector<Eigen::Vector3d> ue;
        ue.reserve(element.nodes.size());
        for (const int n : element.nodes) {
            ue.push_back(u[static_cast<std::size_t>(n)]);
        }
        const auto result = qc::quadraticSolidStresses(mesh.nodesOf(element), data, ue);
        REQUIRE(result);
        REQUIRE(result->count == static_cast<int>(element.nodes.size()));
        for (int i = 0; i < result->count; ++i) {
            const auto k = static_cast<std::size_t>(i);
            errors.stress = std::max(
                errors.stress, (vec(result->stress[k]) - stress).cwiseAbs().maxCoeff() / scale);
            errors.stress =
                std::max(errors.stress, (vec(result->strain[k]) - strain).cwiseAbs().maxCoeff() /
                                            strain.cwiseAbs().maxCoeff());
        }
        errors.stress = std::max(
            errors.stress, (vec(result->centroidStress) - stress).cwiseAbs().maxCoeff() / scale);
    }
    return errors;
}

constexpr double kExact = 1e-10;

void requireExact(const PatchErrors& e)
{
    CAPTURE(e.residual, e.displacement, e.stress);
    CHECK(e.residual < kExact);
    CHECK(e.displacement < kExact);
    CHECK(e.stress < kExact);
}

// The number of eigenvalues of a symmetric matrix above 1e-9 of the largest.
int rankOf(const Eigen::MatrixXd& k)
{
    const Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd> solver(k, Eigen::EigenvaluesOnly);
    const Eigen::VectorXd& values = solver.eigenvalues();
    const double largest = values.cwiseAbs().maxCoeff();
    int rank = 0;
    for (Eigen::Index i = 0; i < values.size(); ++i) {
        rank += values(i) > 1e-9 * largest ? 1 : 0;
    }
    return rank;
}

// One element of a type on a mildly distorted version of its reference
// element (straight edges, so that a quadratic field is exact too).
ElementNodes singleElement(ElementType type, double scale = 1.0)
{
    const auto reference = fem::core::referenceNodeCoordinates(type);
    Eigen::Matrix3d map;
    map << 1.1, 0.2, 0.05, -0.1, 0.9, 0.1, 0.05, -0.15, 1.2;
    if (elementTypeInfo(type).dimension == 2) {
        map.row(2).setZero();
        map.col(2).setZero();
    }
    ElementNodes nodes;
    nodes.type = type;
    nodes.count = static_cast<int>(reference.size());
    for (std::size_t i = 0; i < reference.size(); ++i) {
        const Eigen::Vector3d r(reference[i][0], reference[i][1], reference[i][2]);
        nodes.x[i] = scale * (map * r) + Eigen::Vector3d(2.0, 1.0, 0.5);
        if (elementTypeInfo(type).dimension == 2) {
            nodes.x[i].z() = 0.0;
        }
    }
    return nodes;
}

const std::array<ElementType, 3> kPlaneTypes = {ElementType::Tri6, ElementType::Quad8,
                                                ElementType::Quad9};
const std::array<ElementType, 6> kSolidTypes = {ElementType::Tet10,   ElementType::Hex20,
                                                ElementType::Hex27,   ElementType::Wedge15,
                                                ElementType::Wedge18, ElementType::Pyramid13};
const std::array<PlaneState, 3> kStates = {PlaneState::PlaneStress, PlaneState::PlaneStrain,
                                           PlaneState::Axisymmetric};
const std::array<Integration, 2> kIntegrations = {Integration::Full, Integration::Reduced};

std::string nameOf(ElementType type)
{
    return std::string(elementTypeInfo(type).name);
}

} // namespace

TEST_CASE("REQ-028-01: 2D patch tests of every quadratic type, state and integration",
          "[core][quadratic]")
{
    struct Layout
    {
        const char* name;
        std::function<Cell2(int, int)> cell;
    };
    const std::vector<Layout> layouts = {
        {.name = "Tri6", .cell = [](int, int) { return Cell2::Tri6; }},
        {.name = "Quad8", .cell = [](int, int) { return Cell2::Quad8; }},
        {.name = "Quad9", .cell = [](int, int) { return Cell2::Quad9; }},
        {.name = "Tri6+Quad8",
         .cell = [](int i, int j) { return (i + j) % 2 == 0 ? Cell2::Quad8 : Cell2::Tri6; }},
        {.name = "Tri6+Quad9",
         .cell = [](int i, int j) { return (i + j) % 2 == 0 ? Cell2::Tri6 : Cell2::Quad9; }},
    };
    for (const Layout& layout : layouts) {
        for (const PlaneState state : kStates) {
            for (const Integration integration : kIntegrations) {
                const bool axisymmetric = state == PlaneState::Axisymmetric;
                // Curved inner sides unless 2 x 2 meets the radius (header).
                const bool curved = !axisymmetric || integration != Integration::Reduced;
                Mesh2 m = planeMesh(3, 3, axisymmetric ? 1.0 : 0.0, layout.cell);
                m.mesh.distort(m.inner, 0.25, curved ? 0.2 : 0.0, true, 7);
                CAPTURE(layout.name, static_cast<int>(state), static_cast<int>(integration),
                        curved);
                requireExact(
                    planePatch(m, planeData(state), integration, integration == Integration::Full));
            }
        }
    }
}

TEST_CASE("REQ-028-02: 3D patch tests of every quadratic type and integration", "[core][quadratic]")
{
    struct Layout
    {
        const char* name;
        Cell3 cell;
        bool curvedFull;    // inner mid nodes moved with the full rule
        bool curvedReduced; // and with the reduced one
    };
    const std::vector<Layout> layouts = {
        {.name = "Tet10", .cell = Cell3::Tet10, .curvedFull = true, .curvedReduced = true},
        {.name = "Hex20", .cell = Cell3::Hex20, .curvedFull = true, .curvedReduced = false},
        {.name = "Hex27", .cell = Cell3::Hex27, .curvedFull = true, .curvedReduced = false},
        {.name = "Wedge15", .cell = Cell3::Wedge15, .curvedFull = true, .curvedReduced = false},
        {.name = "Wedge18", .cell = Cell3::Wedge18, .curvedFull = true, .curvedReduced = false},
        {.name = "Pyramid13", .cell = Cell3::Pyramid13, .curvedFull = true, .curvedReduced = true},
    };
    for (const Layout& layout : layouts) {
        for (const Integration integration : kIntegrations) {
            const bool curved =
                integration == Integration::Full ? layout.curvedFull : layout.curvedReduced;
            Mesh3 m = cubeMesh([&](int, int, int) { return layout.cell; });
            // The pyramids around a moved centre are small, and the
            // tetrahedra of a cube are thin: 10 % there (det J stays
            // positive).
            const double midMove =
                layout.cell == Cell3::Pyramid13 || layout.cell == Cell3::Tet10 ? 0.1 : 0.2;
            m.mesh.distort(m.inner, 0.2, curved ? midMove : 0.0, false, 11);
            CAPTURE(layout.name, static_cast<int>(integration), curved);
            // The reduced Hex27 and Wedge18 have spurious modes that spread
            // (design §5.2): only the residual there.
            const bool solve = integration == Integration::Full ||
                               (layout.cell != Cell3::Hex27 && layout.cell != Cell3::Wedge18);
            requireExact(solidPatch(m, integration, solve));
        }
    }
}

TEST_CASE("REQ-028-02: a mixed Hex20, Wedge15, Pyramid13 and Tet10 patch", "[core][quadratic]")
{
    // Columns of cubes: (0, 0) wedges, (1, 1) pyramids (the bottom one of
    // the lower cube split into two tetrahedra), the others hexahedra; all
    // faces between them conform.
    Mesh3 m = cubeMesh([](int i, int j, int k) {
        if (i == 0 && j == 0) {
            return Cell3::Wedge15;
        }
        if (i == 1 && j == 1) {
            return k == 0 ? Cell3::PyramidTet : Cell3::Pyramid13;
        }
        return Cell3::Hex20;
    });
    m.mesh.distort(m.inner, 0.2, 0.0, false, 5);
    std::map<ElementType, int> counts;
    for (const Element& e : m.mesh.elements) {
        ++counts[e.type];
    }
    CHECK(counts[ElementType::Hex20] == 4);
    CHECK(counts[ElementType::Wedge15] == 4);
    CHECK(counts[ElementType::Pyramid13] == 11);
    CHECK(counts[ElementType::Tet10] == 2);
    for (const Integration integration : kIntegrations) {
        CAPTURE(static_cast<int>(integration));
        requireExact(solidPatch(m, integration, true));
    }
}

TEST_CASE("REQ-029-12: Pyramid14 patch tests, alone and with Hex27 and Tet10", "[core][quadratic]")
{
    // Alone: vertices and every inner mid and face-centre node moved; the
    // collapsed 27-point rule is exact on the rational functions.
    {
        Mesh3 m = cubeMesh([](int, int, int) { return Cell3::Pyramid14; });
        m.mesh.distort(m.inner, 0.2, 0.1, false, 11);
        requireExact(solidPatch(m, Integration::Full, true));
        // The 27-point rule is the only one: Reduced gives the same.
        requireExact(solidPatch(m, Integration::Reduced, true));
    }
    // Mixed: column (1, 1) pyramids (the bottom one of the lower cube split
    // into two Tet10), the others Hex27. The Quad9 faces between a Hex27 and
    // a pyramid base share the centre node; the triangles meet Tet10 faces.
    // Straight edges with the vertices moved, then curved (the Hex27 full
    // rule is exact on curved elements too).
    for (const double midMove : {0.0, 0.1}) {
        CAPTURE(midMove);
        Mesh3 m = cubeMesh([](int i, int j, int k) {
            if (i == 1 && j == 1) {
                return k == 0 ? Cell3::PyramidTet14 : Cell3::Pyramid14;
            }
            return Cell3::Hex27;
        });
        std::map<ElementType, int> counts;
        for (const Element& e : m.mesh.elements) {
            ++counts[e.type];
        }
        CHECK(counts[ElementType::Hex27] == 6);
        CHECK(counts[ElementType::Pyramid14] == 11);
        CHECK(counts[ElementType::Tet10] == 2);
        m.mesh.distort(m.inner, 0.2, midMove, false, 5);
        requireExact(solidPatch(m, Integration::Full, true));
    }
}

TEST_CASE("REQ-028-03: the rank of the stiffness of one element", "[core][quadratic]")
{
    // Full: only the rigid modes (3 in the plane, 1 axisymmetric, 6 in 3D).
    // Reduced: the rank is at most points x strains; Quad8 2 x 2: 12 of
    // 16 - 3 = 13 (one spurious mode); Quad9: 12 of 15 (three); Hex20
    // 2 x 2 x 2: 48 of 60 - 6 = 54 (six); Hex27: 48 of 75 (27); Wedge15
    // 3 x 2: 36 of 45 - 6 = 39 (three); Wedge18: 36 of 48 (twelve).
    for (const ElementType type : kPlaneTypes) {
        for (const PlaneState state : kStates) {
            for (const Integration integration : kIntegrations) {
                const ElementNodes nodes = singleElement(type);
                const int dofs = 2 * nodes.count;
                Eigen::MatrixXd k = Eigen::MatrixXd::Zero(dofs, dofs);
                Eigen::VectorXd f = Eigen::VectorXd::Zero(dofs);
                REQUIRE(qc::quadraticPlaneStiffness(nodes, planeData(state), integration, k, f));
                const bool axisymmetric = state == PlaneState::Axisymmetric;
                int expected = dofs - (axisymmetric ? 1 : 3);
                const bool reduced =
                    integration == Integration::Reduced && type != ElementType::Tri6;
                if (reduced) {
                    // 4 points x 3 strains; axisymmetric: the hoop strain
                    // u / r also stiffens the two rigid modes of the plane
                    // (x and the rotation), the spurious ones stay.
                    expected = axisymmetric ? 14 : 12;
                }
                CAPTURE(nameOf(type), static_cast<int>(state), static_cast<int>(integration));
                CHECK(rankOf(k) == expected);
            }
        }
    }
    for (const ElementType type : kSolidTypes) {
        for (const Integration integration : kIntegrations) {
            const ElementNodes nodes = singleElement(type);
            const int dofs = 3 * nodes.count;
            Eigen::MatrixXd k = Eigen::MatrixXd::Zero(dofs, dofs);
            Eigen::VectorXd f = Eigen::VectorXd::Zero(dofs);
            REQUIRE(qc::quadraticSolidStiffness(nodes, solidData(), integration, k, f));
            int expected = dofs - 6;
            if (integration == Integration::Reduced && fem::core::hasReducedIntegration(type)) {
                const auto points =
                    static_cast<int>(fem::core::integrationRule(type, Integration::Reduced).size());
                expected = std::min(6 * points, dofs - 6);
            }
            CAPTURE(nameOf(type), static_cast<int>(integration));
            CHECK(rankOf(k) == expected);
        }
    }
}

TEST_CASE("REQ-028-06: consistent loads of a uniform traction on a Line3 side", "[core][quadratic]")
{
    // A Quad8 of 2 x 1 in plane strain, side 0 (y = 0, nodes 0, 1 and 4).
    ElementNodes nodes;
    nodes.type = ElementType::Quad8;
    nodes.count = 8;
    const std::array<Eigen::Vector3d, 8> x = {{{0, 0, 0},
                                               {2, 0, 0},
                                               {2, 1, 0},
                                               {0, 1, 0},
                                               {1, 0, 0},
                                               {2, 0.5, 0},
                                               {1, 1, 0},
                                               {0, 0.5, 0}}};
    std::ranges::copy(x, nodes.x.begin());
    PlaneData data = planeData(PlaneState::PlaneStrain);
    data.hasSides = true;
    data.sides[0].tractionStart = {3.0, -5.0};
    data.sides[0].tractionEnd = {3.0, -5.0};
    Eigen::MatrixXd k = Eigen::MatrixXd::Zero(16, 16);
    Eigen::VectorXd f = Eigen::VectorXd::Zero(16);
    REQUIRE(qc::quadraticPlaneStiffness(nodes, data, Integration::Full, k, f));
    const Eigen::Vector2d total = 2.0 * data.sides[0].tractionStart;
    const auto at = [&](int n) { return Eigen::Vector2d(f.segment<2>(Eigen::Index{2} * n)); };
    CHECK((at(0) - total / 6.0).norm() < 1e-12);
    CHECK((at(1) - total / 6.0).norm() < 1e-12);
    CHECK((at(4) - total * 2.0 / 3.0).norm() < 1e-12);
    for (const int n : {2, 3, 5, 6, 7}) {
        CHECK(at(n).norm() < 1e-12);
    }

    // A linear normal traction on a curved side (side 1, mid node out by
    // 0.2): the resultant is the integral along the arc.
    nodes.x[5] = {2.2, 0.5, 0.0};
    data.sides[0] = {};
    data.sides[1].tractionAxes = EdgeAxes::NormalTangent;
    data.sides[1].tractionStart = {1.0, 0.0};
    data.sides[1].tractionEnd = {3.0, 0.0};
    f.setZero();
    REQUIRE(qc::quadraticPlaneStiffness(nodes, data, Integration::Full, k, f));
    Eigen::Vector2d resultant = Eigen::Vector2d::Zero();
    for (int n = 0; n < 8; ++n) {
        resultant += at(n);
    }
    // Reference: many points along x(s) = (2 + 0.8 s (1 - s), s), s in [0, 1];
    // p n ds = p (dy, -dx) with the outward normal to the right of the walk.
    Eigen::Vector2d reference = Eigen::Vector2d::Zero();
    constexpr int kSteps = 20000;
    for (int i = 0; i < kSteps; ++i) {
        const double s = (i + 0.5) / kSteps;
        const double p = 1.0 + 2.0 * s;
        const Eigen::Vector2d dx(0.8 * (1.0 - 2.0 * s) / kSteps, 1.0 / kSteps);
        reference += p * Eigen::Vector2d(dx.y(), -dx.x());
    }
    CHECK((resultant - reference).norm() < 1e-7);
}

TEST_CASE("REQ-028-06: consistent pressure on Tri6, Quad8 and Quad9 faces", "[core][quadratic]")
{
    const double pressure = 2.5;
    struct Case
    {
        ElementType type;
        double corner; // share of p A at a corner
        double mid;    // at a mid node
        double centre; // at the centre (Quad9)
    };
    for (const Case& c :
         {Case{.type = ElementType::Tet10, .corner = 0.0, .mid = 1.0 / 3.0, .centre = 0.0},
          Case{.type = ElementType::Hex20, .corner = -1.0 / 12.0, .mid = 1.0 / 3.0, .centre = 0.0},
          Case{.type = ElementType::Hex27,
               .corner = 1.0 / 36.0,
               .mid = 1.0 / 9.0,
               .centre = 4.0 / 9.0}}) {
        CAPTURE(nameOf(c.type));
        const ElementNodes nodes = singleElement(c.type, 0.5);
        const auto faces = qc::quadraticFaces(c.type);
        REQUIRE_FALSE(faces.empty());
        const qc::QuadraticFace& face = faces[0];
        SolidData data = solidData();
        data.hasFaces = true;
        data.faces[0].pressure = pressure;
        const int dofs = 3 * nodes.count;
        Eigen::MatrixXd k = Eigen::MatrixXd::Zero(dofs, dofs);
        Eigen::VectorXd f = Eigen::VectorXd::Zero(dofs);
        REQUIRE(qc::quadraticSolidStiffness(nodes, data, Integration::Full, k, f));
        // The face is flat: its area vector from the vertices.
        const auto v = [&](int i) { return nodes.x[face.nodes[static_cast<std::size_t>(i)]]; };
        const int corners = face.type == ElementType::Tri6 ? 3 : 4;
        const Eigen::Vector3d areaVector =
            corners == 3 ? Eigen::Vector3d(0.5 * (v(1) - v(0)).cross(v(2) - v(0)))
                         : Eigen::Vector3d(0.5 * (v(2) - v(0)).cross(v(3) - v(1)));
        // Outward: away from the element's centroid.
        Eigen::Vector3d centroid = Eigen::Vector3d::Zero();
        for (int i = 0; i < nodes.count; ++i) {
            centroid += nodes.x[static_cast<std::size_t>(i)] / nodes.count;
        }
        CHECK(areaVector.dot(v(0) - centroid) > 0.0);
        const Eigen::Vector3d load = -pressure * areaVector;
        std::vector<bool> onFace(static_cast<std::size_t>(nodes.count), false);
        for (int i = 0; i < face.count; ++i) {
            const double share = i < corners ? c.corner : (i < 2 * corners ? c.mid : c.centre);
            const auto n = face.nodes[static_cast<std::size_t>(i)];
            onFace[n] = true;
            CHECK((Eigen::Vector3d(f.segment<3>(Eigen::Index{3} * n)) - share * load).norm() <
                  1e-12 * load.norm());
        }
        for (int n = 0; n < nodes.count; ++n) {
            if (!onFace[static_cast<std::size_t>(n)]) {
                CHECK(f.segment<3>(Eigen::Index{3} * n).norm() < 1e-12 * load.norm());
            }
        }
    }
}

TEST_CASE("REQ-028-06: the pressure resultant on a curved face is exact", "[core][quadratic]")
{
    // A Hex20 cube with the mid nodes of face 0's edges and some others
    // moved: the resultant of a pressure is -p times the vector area, which
    // depends only on the boundary curve, (1/2) closed integral x cross dx.
    for (const ElementType type : {ElementType::Hex20, ElementType::Hex27, ElementType::Tet10,
                                   ElementType::Wedge15, ElementType::Pyramid13}) {
        CAPTURE(nameOf(type));
        ElementNodes nodes = singleElement(type);
        Jitter jitter(3);
        const int vertices = elementTypeInfo(type).vertexCount;
        for (int i = vertices; i < nodes.count; ++i) {
            nodes.x[static_cast<std::size_t>(i)] += 0.08 * jitter.vector3();
        }
        const auto faces = qc::quadraticFaces(type);
        for (std::size_t fi = 0; fi < faces.size(); ++fi) {
            const qc::QuadraticFace& face = faces[fi];
            SolidData data = solidData();
            data.hasFaces = true;
            data.faces[fi].pressure = 1.5;
            const int dofs = 3 * nodes.count;
            Eigen::MatrixXd k = Eigen::MatrixXd::Zero(dofs, dofs);
            Eigen::VectorXd f = Eigen::VectorXd::Zero(dofs);
            REQUIRE(qc::quadraticSolidStiffness(nodes, data, Integration::Full, k, f));
            Eigen::Vector3d resultant = Eigen::Vector3d::Zero();
            for (int n = 0; n < nodes.count; ++n) {
                resultant += f.segment<3>(Eigen::Index{3} * n);
            }
            // The boundary: each edge a Line3 (vertex, next vertex, mid).
            const int corners = face.type == ElementType::Tri6 ? 3 : 4;
            Eigen::Vector3d area = Eigen::Vector3d::Zero();
            fem::core::ShapeValues sv;
            for (int e = 0; e < corners; ++e) {
                const std::array<Eigen::Vector3d, 3> p = {
                    nodes.x[face.nodes[static_cast<std::size_t>(e)]],
                    nodes.x[face.nodes[static_cast<std::size_t>((e + 1) % corners)]],
                    nodes.x[face.nodes[static_cast<std::size_t>(corners) +
                                       static_cast<std::size_t>(e)]]};
                for (const auto& qp : fem::core::quadrature(ElementFamily::Line, 5)) {
                    fem::core::evaluateShape(ElementType::Line3, qp.xi, sv);
                    Eigen::Vector3d xq = Eigen::Vector3d::Zero();
                    Eigen::Vector3d dx = Eigen::Vector3d::Zero();
                    for (std::size_t i = 0; i < 3; ++i) {
                        xq += sv.n[i] * p[i];
                        dx += sv.dn[i][0] * p[i];
                    }
                    area += 0.5 * qp.weight * xq.cross(dx);
                }
            }
            CAPTURE(fi);
            CHECK((resultant + 1.5 * area).norm() < 1e-12 * area.norm());
        }
    }
}

TEST_CASE("REQ-028-04: body force resultants are rho g V, with either integration",
          "[core][quadratic]")
{
    // On affine elements: V = det(map) times the reference measure.
    Eigen::Matrix3d map;
    map << 1.1, 0.2, 0.05, -0.1, 0.9, 0.1, 0.05, -0.15, 1.2;
    const double det3 = map.determinant();
    const double det2 = map.topLeftCorner<2, 2>().determinant();
    const std::map<ElementType, double> measure = {
        {ElementType::Tri6, 0.5},           {ElementType::Quad8, 4.0},
        {ElementType::Quad9, 4.0},          {ElementType::Tet10, 1.0 / 6.0},
        {ElementType::Hex20, 8.0},          {ElementType::Hex27, 8.0},
        {ElementType::Wedge15, 1.0},        {ElementType::Wedge18, 1.0},
        {ElementType::Pyramid13, 4.0 / 3.0}};
    for (const ElementType type : kPlaneTypes) {
        for (const PlaneState state : kStates) {
            const ElementNodes nodes = singleElement(type);
            PlaneData data = planeData(state);
            data.bodyForce = {1.5, -7.0};
            const int dofs = 2 * nodes.count;
            Eigen::VectorXd full = Eigen::VectorXd::Zero(dofs);
            Eigen::VectorXd reduced = Eigen::VectorXd::Zero(dofs);
            Eigen::MatrixXd k = Eigen::MatrixXd::Zero(dofs, dofs);
            REQUIRE(qc::quadraticPlaneStiffness(nodes, data, Integration::Full, k, full));
            REQUIRE(qc::quadraticPlaneStiffness(nodes, data, Integration::Reduced, k, reduced));
            Eigen::Vector2d total = Eigen::Vector2d::Zero();
            for (int n = 0; n < nodes.count; ++n) {
                total += full.segment<2>(Eigen::Index{2} * n);
            }
            const double area = det2 * measure.at(type);
            double volume = area * data.thickness;
            if (state == PlaneState::Axisymmetric) {
                // Pappus: 2 pi times the radius of the centroid times the area.
                const Eigen::Vector3d rc = type == ElementType::Tri6
                                               ? Eigen::Vector3d(1.0 / 3.0, 1.0 / 3.0, 0.0)
                                               : Eigen::Vector3d::Zero();
                const double radius = map.row(0).dot(rc) + 2.0;
                volume = 2.0 * std::numbers::pi * radius * area;
            }
            CAPTURE(nameOf(type), static_cast<int>(state));
            CHECK((total - volume * data.bodyForce).norm() < 1e-12 * volume * 7.0);
            CHECK((full - reduced).norm() < 1e-14 * full.norm());
        }
    }
    for (const ElementType type : kSolidTypes) {
        const ElementNodes nodes = singleElement(type);
        SolidData data = solidData();
        data.bodyForce = {1.0, -2.0, -9.81};
        const int dofs = 3 * nodes.count;
        Eigen::VectorXd full = Eigen::VectorXd::Zero(dofs);
        Eigen::VectorXd reduced = Eigen::VectorXd::Zero(dofs);
        Eigen::MatrixXd k = Eigen::MatrixXd::Zero(dofs, dofs);
        REQUIRE(qc::quadraticSolidStiffness(nodes, data, Integration::Full, k, full));
        REQUIRE(qc::quadraticSolidStiffness(nodes, data, Integration::Reduced, k, reduced));
        Eigen::Vector3d total = Eigen::Vector3d::Zero();
        for (int n = 0; n < nodes.count; ++n) {
            total += full.segment<3>(Eigen::Index{3} * n);
        }
        const double volume = det3 * measure.at(type);
        CAPTURE(nameOf(type));
        CHECK((total - volume * data.bodyForce).norm() < 1e-12 * volume * 10.0);
        CHECK((full - reduced).norm() < 1e-14 * full.norm());
    }
}

TEST_CASE("REQ-028-05: free thermal expansion gives zero stress", "[core][quadratic]")
{
    const double alphaDt = 1.2e-3;
    SECTION("3D: Hex20 and Tet10 patches, both integrations, 3-2-1 supports")
    {
        for (const Cell3 cell : {Cell3::Hex20, Cell3::Tet10, Cell3::Wedge15}) {
            SolidData data = solidData();
            data.freeStrain = alphaDt;
            for (const Integration integration : kIntegrations) {
                // Curved only where the rule integrates it exactly (header).
                Mesh3 m = cubeMesh([&](int, int, int) { return cell; });
                // Tet10 has only the full rule (Reduced gives it too).
                const bool curved = cell == Cell3::Tet10 || integration == Integration::Full;
                m.mesh.distort(m.inner, 0.2, curved ? (cell == Cell3::Tet10 ? 0.1 : 0.15) : 0.0,
                               false, 21);
                const Assembly a = assembleSolid(m.mesh, data, integration);
                // Node 0 at (0,0,0): all; node 2 at (2,0,0): v, w; node 6 at
                // (0,2,0): w.
                std::vector<Eigen::Index> fixed = {0, 1, 2, 7, 8, 20};
                std::vector<Eigen::Index> free;
                for (Eigen::Index i = 0; i < a.f.size(); ++i) {
                    if (std::ranges::find(fixed, i) == fixed.end()) {
                        free.push_back(i);
                    }
                }
                const auto nf = static_cast<Eigen::Index>(free.size());
                Eigen::MatrixXd kff(nf, nf);
                Eigen::VectorXd ff(nf);
                for (Eigen::Index i = 0; i < nf; ++i) {
                    ff(i) = a.f(free[static_cast<std::size_t>(i)]);
                    for (Eigen::Index j = 0; j < nf; ++j) {
                        kff(i, j) = a.k(free[static_cast<std::size_t>(i)],
                                        free[static_cast<std::size_t>(j)]);
                    }
                }
                const Eigen::VectorXd uf = kff.ldlt().solve(ff);
                std::vector<Eigen::Vector3d> u(m.mesh.x.size(), Eigen::Vector3d::Zero());
                for (Eigen::Index i = 0; i < nf; ++i) {
                    const Eigen::Index g = free[static_cast<std::size_t>(i)];
                    u[static_cast<std::size_t>(g / 3)](g % 3) = uf(i);
                }
                double maxStress = 0.0;
                double maxError = 0.0;
                for (std::size_t n = 0; n < u.size(); ++n) {
                    maxError = std::max(maxError, (u[n] - alphaDt * m.mesh.x[n]).norm());
                }
                for (const Element& element : m.mesh.elements) {
                    std::vector<Eigen::Vector3d> ue;
                    ue.reserve(element.nodes.size());
                    for (const int n : element.nodes) {
                        ue.push_back(u[static_cast<std::size_t>(n)]);
                    }
                    const auto r = qc::quadraticSolidStresses(m.mesh.nodesOf(element), data, ue);
                    REQUIRE(r);
                    for (int i = 0; i < r->count; ++i) {
                        const SolidTensor& s = r->stress[static_cast<std::size_t>(i)];
                        maxStress =
                            std::max({maxStress, std::abs(s.xx), std::abs(s.yy), std::abs(s.zz),
                                      std::abs(s.xy), std::abs(s.yz), std::abs(s.zx)});
                    }
                }
                CAPTURE(static_cast<int>(cell), static_cast<int>(integration));
                CHECK(maxError < 1e-10 * alphaDt);
                CHECK(maxStress < 1e-8 * kE * alphaDt);
            }
        }
    }
    SECTION("2D: the three states")
    {
        for (const PlaneState state : kStates) {
            for (const Integration integration : kIntegrations) {
                const bool axisymmetric = state == PlaneState::Axisymmetric;
                Mesh2 m = planeMesh(3, 3, axisymmetric ? 1.0 : 0.0, [](int i, int j) {
                    return (i + j) % 2 == 0 ? Cell2::Quad8 : Cell2::Tri6;
                });
                m.mesh.distort(m.inner, 0.25,
                               axisymmetric && integration == Integration::Reduced ? 0.0 : 0.2,
                               true, 9);
                PlaneData data = planeData(state);
                data.freeStrain = alphaDt;
                const Assembly a = assemblePlane(m.mesh, {data}, integration);
                // The free strain in the plane: (1 + nu) alpha dT in plane
                // strain. Supports: node 0 (x0, 0) u, v; node 3 (x0 + 3, 0) v
                // (axisymmetric: v of node 0 only, u is not rigid).
                const double free =
                    state == PlaneState::PlaneStrain ? (1.0 + kNu) * alphaDt : alphaDt;
                const Eigen::Vector2d origin = m.mesh.x[0].head<2>();
                std::vector<Eigen::Index> fixed = axisymmetric ? std::vector<Eigen::Index>{1}
                                                               : std::vector<Eigen::Index>{0, 1, 7};
                std::vector<Eigen::Index> keep;
                for (Eigen::Index i = 0; i < a.f.size(); ++i) {
                    if (std::ranges::find(fixed, i) == fixed.end()) {
                        keep.push_back(i);
                    }
                }
                const auto nf = static_cast<Eigen::Index>(keep.size());
                Eigen::MatrixXd kff(nf, nf);
                Eigen::VectorXd ff(nf);
                for (Eigen::Index i = 0; i < nf; ++i) {
                    ff(i) = a.f(keep[static_cast<std::size_t>(i)]);
                    for (Eigen::Index j = 0; j < nf; ++j) {
                        kff(i, j) = a.k(keep[static_cast<std::size_t>(i)],
                                        keep[static_cast<std::size_t>(j)]);
                    }
                }
                const Eigen::VectorXd uf = kff.ldlt().solve(ff);
                std::vector<Eigen::Vector2d> u(m.mesh.x.size(), Eigen::Vector2d::Zero());
                for (Eigen::Index i = 0; i < nf; ++i) {
                    const Eigen::Index g = keep[static_cast<std::size_t>(i)];
                    u[static_cast<std::size_t>(g / 2)](g % 2) = uf(i);
                }
                double maxError = 0.0;
                for (std::size_t n = 0; n < u.size(); ++n) {
                    Eigen::Vector2d expected = free * (m.mesh.x[n].head<2>() - origin);
                    if (axisymmetric) {
                        expected.x() = free * m.mesh.x[n].x();
                    }
                    maxError = std::max(maxError, (u[n] - expected).norm());
                }
                double maxStress = 0.0;
                double zz = 0.0;
                for (const Element& element : m.mesh.elements) {
                    std::vector<Eigen::Vector2d> ue;
                    ue.reserve(element.nodes.size());
                    for (const int n : element.nodes) {
                        ue.push_back(u[static_cast<std::size_t>(n)]);
                    }
                    const auto r = qc::quadraticPlaneStresses(m.mesh.nodesOf(element), data, ue);
                    REQUIRE(r);
                    for (int i = 0; i < r->count; ++i) {
                        const PlaneTensor& s = r->stress[static_cast<std::size_t>(i)];
                        maxStress =
                            std::max({maxStress, std::abs(s.xx), std::abs(s.yy), std::abs(s.xy)});
                        zz = std::max(
                            zz, std::abs(s.zz -
                                         (state == PlaneState::PlaneStrain ? -kE * alphaDt : 0.0)));
                    }
                }
                CAPTURE(static_cast<int>(state), static_cast<int>(integration));
                CHECK(maxError < 1e-10 * alphaDt);
                CHECK(maxStress < 1e-8 * kE * alphaDt);
                CHECK(zz < 1e-8 * kE * alphaDt);
            }
        }
    }
}

TEST_CASE("REQ-028-18: pure bending is recovered exactly at every node", "[core][quadratic]")
{
    const double kappa = 1e-3;
    SECTION("Quad8 (and Quad9, Tri6), plane stress")
    {
        for (const ElementType type : kPlaneTypes) {
            // u = k x y, v = -k (x^2 + nu y^2) / 2: sigma_x = E k y, others 0.
            const ElementNodes nodes = singleElement(type);
            std::vector<Eigen::Vector2d> u;
            for (int i = 0; i < nodes.count; ++i) {
                const Eigen::Vector3d& p = nodes.x[static_cast<std::size_t>(i)];
                u.emplace_back(kappa * p.x() * p.y(),
                               -0.5 * kappa * (p.x() * p.x() + kNu * p.y() * p.y()));
            }
            const PlaneData data = planeData(PlaneState::PlaneStress);
            const auto r = qc::quadraticPlaneStresses(nodes, data, u);
            REQUIRE(r);
            CAPTURE(nameOf(type));
            for (int i = 0; i < nodes.count; ++i) {
                const auto k = static_cast<std::size_t>(i);
                const double y = nodes.x[k].y();
                const PlaneTensor& s = r->stress[k];
                CHECK(std::abs(s.xx - kE * kappa * y) < 1e-10 * kE * kappa);
                CHECK(std::abs(s.yy) < 1e-10 * kE * kappa);
                CHECK(std::abs(s.xy) < 1e-10 * kE * kappa);
                CHECK(std::abs(r->strain[k].xx - kappa * y) < 1e-12);
            }
        }
    }
    SECTION("Hex20 (and the other 3D types)")
    {
        for (const ElementType type : kSolidTypes) {
            // u = k x z, v = -nu k y z, w = -k (x^2 + nu (z^2 - y^2)) / 2:
            // sigma_x = E k z, others 0.
            const ElementNodes nodes = singleElement(type);
            std::vector<Eigen::Vector3d> u;
            for (int i = 0; i < nodes.count; ++i) {
                const Eigen::Vector3d& p = nodes.x[static_cast<std::size_t>(i)];
                u.emplace_back(kappa * p.x() * p.z(), -kNu * kappa * p.y() * p.z(),
                               -0.5 * kappa *
                                   (p.x() * p.x() + kNu * (p.z() * p.z() - p.y() * p.y())));
            }
            const auto r = qc::quadraticSolidStresses(nodes, solidData(), u);
            REQUIRE(r);
            CAPTURE(nameOf(type));
            // The pyramid's recovery is a least squares fit of a linear
            // field: exact for a linear stress too.
            for (int i = 0; i < nodes.count; ++i) {
                const auto k = static_cast<std::size_t>(i);
                const SolidTensor& s = r->stress[k];
                const double z = nodes.x[k].z();
                CHECK(std::abs(s.xx - kE * kappa * z) < 1e-10 * kE * kappa);
                for (const double other : {s.yy, s.zz, s.xy, s.yz, s.zx}) {
                    CHECK(std::abs(other) < 1e-10 * kE * kappa);
                }
            }
            // The centroid: the recovered field at the centre of the
            // reference element (design 029 §5.10).
            Eigen::Vector3d centre = Eigen::Vector3d::Zero();
            fem::core::ShapeValues sv;
            fem::core::evaluateShape(type, fem::core::recoveryRule(type).centre, sv);
            for (int i = 0; i < nodes.count; ++i) {
                centre += sv.n[static_cast<std::size_t>(i)] * nodes.x[static_cast<std::size_t>(i)];
            }
            CHECK(std::abs(r->centroidStress.xx - kE * kappa * centre.z()) < 1e-10 * kE * kappa);
        }
    }
}

TEST_CASE("REQ-028-06: springs on quadratic sides and faces", "[core][quadratic]")
{
    SECTION("2D: a Global spring on a straight side under a uniform displacement")
    {
        const ElementNodes nodes = singleElement(ElementType::Quad8);
        PlaneData data = planeData(PlaneState::PlaneStrain);
        data.hasSides = true;
        data.sides[2].springStiffness = {40.0, 70.0};
        std::vector<Eigen::Vector2d> u(8, Eigen::Vector2d(0.01, -0.02));
        const auto forces = qc::quadraticSideSpringForces(nodes, data, u);
        REQUIRE(forces.size() == 8);
        const double length = (nodes.x[3] - nodes.x[2]).norm();
        const Eigen::Vector2d total(40.0 * 0.01 * length, 70.0 * -0.02 * length);
        CHECK((forces[2] - total / 6.0).norm() < 1e-12);
        CHECK((forces[3] - total / 6.0).norm() < 1e-12);
        CHECK((forces[6] - total * 2.0 / 3.0).norm() < 1e-12);
        for (const int n : {0, 1, 4, 5, 7}) {
            CHECK(forces[static_cast<std::size_t>(n)].norm() < 1e-14);
        }
        // The matrix holds the same springs.
        Eigen::MatrixXd k = Eigen::MatrixXd::Zero(16, 16);
        Eigen::MatrixXd k0 = Eigen::MatrixXd::Zero(16, 16);
        Eigen::VectorXd f = Eigen::VectorXd::Zero(16);
        REQUIRE(qc::quadraticPlaneStiffness(nodes, data, Integration::Full, k, f));
        PlaneData bare = data;
        bare.hasSides = false;
        REQUIRE(qc::quadraticPlaneStiffness(nodes, bare, Integration::Full, k0, f));
        Eigen::VectorXd ue(16);
        for (int i = 0; i < 8; ++i) {
            ue.segment<2>(Eigen::Index{2} * i) = u[static_cast<std::size_t>(i)];
        }
        const Eigen::VectorXd ks = (k - k0) * ue;
        for (int i = 0; i < 8; ++i) {
            CHECK((Eigen::Vector2d(ks.segment<2>(Eigen::Index{2} * i)) -
                   forces[static_cast<std::size_t>(i)])
                      .norm() < 1e-9);
        }
        // Normal-tangent: a normal displacement of the side loads only the
        // normal spring.
        data.sides[2].springAxes = EdgeAxes::NormalTangent;
        data.sides[2].springStiffness = {40.0, 0.0};
        const Eigen::Vector2d t = (nodes.x[3] - nodes.x[2]).head<2>().normalized();
        std::vector<Eigen::Vector2d> along(8, 0.01 * t);
        for (const auto& force : qc::quadraticSideSpringForces(nodes, data, along)) {
            CHECK(force.norm() < 1e-12);
        }
    }
    SECTION("3D: Global and NormalTangent springs on a Quad8 face")
    {
        const ElementNodes nodes = singleElement(ElementType::Hex20, 0.5);
        const qc::QuadraticFace& face = qc::quadraticFaces(ElementType::Hex20)[0];
        const auto v = [&](int i) { return nodes.x[face.nodes[static_cast<std::size_t>(i)]]; };
        const Eigen::Vector3d areaVector = 0.5 * (v(2) - v(0)).cross(v(3) - v(1));
        SolidData data = solidData();
        data.hasFaces = true;
        data.faces[0].spring = {100.0, 200.0, 300.0};
        const std::vector<Eigen::Vector3d> u(20, Eigen::Vector3d(0.01, 0.02, -0.03));
        const auto forces = qc::quadraticFaceSpringForces(nodes, data, u);
        REQUIRE(forces.size() == 20);
        const Eigen::Vector3d total =
            areaVector.norm() * Eigen::Vector3d(100.0 * 0.01, 200.0 * 0.02, 300.0 * -0.03);
        for (int i = 0; i < 8; ++i) {
            const double share = i < 4 ? -1.0 / 12.0 : 1.0 / 3.0;
            CHECK((forces[face.nodes[static_cast<std::size_t>(i)]] - share * total).norm() < 1e-12);
        }
        // Normal-tangent: a tangential slide loads the tangential springs
        // only; a normal one the normal spring.
        data.faces[0].springAxes = FaceAxes::NormalTangent;
        data.faces[0].spring = {100.0, 0.0, 0.0};
        const Eigen::Vector3d tangent = (v(1) - v(0)).normalized();
        const std::vector<Eigen::Vector3d> slide(20, 0.01 * tangent);
        for (const auto& force : qc::quadraticFaceSpringForces(nodes, data, slide)) {
            CHECK(force.norm() < 1e-12);
        }
        const Eigen::Vector3d normal = areaVector.normalized();
        const std::vector<Eigen::Vector3d> push(20, 0.01 * normal);
        Eigen::Vector3d sum = Eigen::Vector3d::Zero();
        for (const auto& force : qc::quadraticFaceSpringForces(nodes, data, push)) {
            sum += force;
        }
        CHECK((sum - 100.0 * 0.01 * areaVector.norm() * normal).norm() < 1e-12);
    }
}

TEST_CASE("REQ-028-01, 02: the faces of the quadratic solids and the errors", "[core][quadratic]")
{
    // Face types: Hex27 and Wedge18 quadrilaterals carry a centre (Quad9).
    const auto count = [](ElementType type, ElementType faceType) {
        return std::ranges::count_if(qc::quadraticFaces(type), [&](const qc::QuadraticFace& f) {
            return f.type == faceType;
        });
    };
    CHECK(count(ElementType::Tet10, ElementType::Tri6) == 4);
    CHECK(count(ElementType::Hex20, ElementType::Quad8) == 6);
    CHECK(count(ElementType::Hex27, ElementType::Quad9) == 6);
    CHECK(count(ElementType::Wedge15, ElementType::Tri6) == 2);
    CHECK(count(ElementType::Wedge15, ElementType::Quad8) == 3);
    CHECK(count(ElementType::Wedge18, ElementType::Quad9) == 3);
    CHECK(count(ElementType::Pyramid13, ElementType::Quad8) == 1);
    CHECK(count(ElementType::Pyramid13, ElementType::Tri6) == 4);
    CHECK(qc::quadraticFaces(ElementType::Hex8).empty());
    // Every face node lies on the face of the reference element: the face's
    // own shape functions reproduce the reference coordinates there.
    for (const ElementType type : kSolidTypes) {
        const auto reference = fem::core::referenceNodeCoordinates(type);
        for (const qc::QuadraticFace& face : qc::quadraticFaces(type)) {
            const auto faceRef = fem::core::referenceNodeCoordinates(face.type);
            fem::core::ShapeValues sv;
            for (int i = 0; i < face.count; ++i) {
                fem::core::evaluateShape(face.type, faceRef[static_cast<std::size_t>(i)], sv);
                CHECK(std::abs(sv.n[static_cast<std::size_t>(i)] - 1.0) < 1e-12);
            }
            // The mid node of edge k is the mean of its two vertices.
            const int corners = face.type == ElementType::Tri6 ? 3 : 4;
            for (int k = 0; k < corners; ++k) {
                const auto& a = reference[face.nodes[static_cast<std::size_t>(k)]];
                const auto& b = reference[face.nodes[static_cast<std::size_t>((k + 1) % corners)]];
                const auto& m = reference[face.nodes[static_cast<std::size_t>(corners) +
                                                     static_cast<std::size_t>(k)]];
                for (std::size_t d = 0; d < 3; ++d) {
                    CHECK(std::abs(0.5 * (a[d] + b[d]) - m[d]) < 1e-12);
                }
            }
        }
    }

    // Errors: a type that is not quadratic, and an inverted element.
    const ElementNodes linear = singleElement(ElementType::Quad4);
    Eigen::MatrixXd k = Eigen::MatrixXd::Zero(81, 81);
    Eigen::VectorXd f = Eigen::VectorXd::Zero(81);
    CHECK_FALSE(qc::quadraticPlaneStiffness(linear, planeData(PlaneState::PlaneStress),
                                            Integration::Full, k.topLeftCorner(8, 8), f.head(8)));
    ElementNodes hex = singleElement(ElementType::Hex20);
    std::swap(hex.x[0], hex.x[6]); // the corners folded through the element
    const auto bad = qc::quadraticSolidStiffness(hex, solidData(), Integration::Full,
                                                 k.topLeftCorner(60, 60), f.head(60));
    REQUIRE_FALSE(bad);
    CHECK(bad.error().message.find("distorted") != std::string::npos);
    ElementNodes quad = singleElement(ElementType::Quad8);
    quad.x[4] = quad.x[2]; // a mid node beyond the far corner
    CHECK_FALSE(qc::quadraticPlaneStiffness(quad, planeData(PlaneState::PlaneStrain),
                                            Integration::Full, k.topLeftCorner(16, 16),
                                            f.head(16)));
    // Axisymmetric at x <= 0.
    ElementNodes left = singleElement(ElementType::Tri6);
    for (int i = 0; i < left.count; ++i) {
        left.x[static_cast<std::size_t>(i)].x() -= 10.0;
    }
    CHECK_FALSE(qc::quadraticPlaneStiffness(left, planeData(PlaneState::Axisymmetric),
                                            Integration::Full, k.topLeftCorner(12, 12),
                                            f.head(12)));
}
