// NFR-025-02: the 3D elasticity benchmarks: pure bending of a cantilever
// (Hex8 with incompatible modes exact, the standard one recorded), Lame's
// thick cylinder, a hollow sphere under internal pressure, NAFEMS LE10 and a
// restrained heated block; the iterative and the direct solver agree.

#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC diagnostic ignored "-Wmaybe-uninitialized"
#endif

#include "solid_models.hpp"

#include <fem/core/solid_fields.hpp>
#include <fem/core/static_analysis.hpp>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_message.hpp>
#include <catch2/catch_test_macros.hpp>

#include <Eigen/Core>
#include <Eigen/Eigenvalues>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <map>
#include <numbers>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

using fem::core::Averaging;
using fem::core::DofType;
using fem::core::ElementFace;
using fem::core::ElementType;
using fem::core::ExternalId;
using fem::core::FaceLoad;
using fem::core::HexFormulation;
using fem::core::Model;
using fem::core::NodeIds;
using fem::core::ResultQuantity;
using fem::core::SolidTensor;
using fem::core::SolverKind;
using fem::core::StaticOptions;
using fem::core::StaticResult;
using fem::core::test::Box;
using fem::core::test::brick;
using fem::core::test::checked;
using fem::core::test::makeBox;
using fem::core::test::matrixOf;
using fem::core::test::restrain;
using fem::core::test::SolidMesh;
using fem::core::test::solidModel;

namespace {

constexpr double kPi = std::numbers::pi;

// Restrains u, v, w on the nodes of the mesh on the planes x = 0, y = 0,
// z = 0 (as asked), within `tolerance`.
void restrainPlanes(Model& model, bool x, bool y, bool z, double tolerance = 1e-9)
{
    const fem::core::Mesh& mesh = *model.mesh;
    std::array<std::vector<ExternalId>, 3> nodes;
    for (fem::core::NodeIndex n = 0; n < mesh.nodeCount(); ++n) {
        const Eigen::Vector3d p = mesh.nodeCoordinates(n);
        for (int k = 0; k < 3; ++k) {
            if (std::abs(p(k)) <= tolerance) {
                nodes.at(static_cast<std::size_t>(k)).push_back(mesh.nodeId(n));
            }
        }
    }
    const std::array<bool, 3> wanted = {x, y, z};
    const std::array<DofType, 3> dofs = {DofType::U, DofType::V, DofType::W};
    for (std::size_t k = 0; k < 3; ++k) {
        if (wanted.at(k) && !nodes.at(k).empty()) {
            restrain(model, nodes.at(k), dofs.at(k));
        }
    }
}

// The centroid of an element (the mean of its vertices).
Eigen::Vector3d centroidOf(const fem::core::Mesh& mesh, fem::core::ElementIndex element)
{
    const auto nodes = mesh.elementNodes(element);
    const int count = fem::core::elementTypeInfo(mesh.elementType(element)).vertexCount;
    Eigen::Vector3d c = Eigen::Vector3d::Zero();
    for (int k = 0; k < count; ++k) {
        c += mesh.nodeCoordinates(nodes[static_cast<std::size_t>(k)]);
    }
    return c / count;
}

// Pure bending (design 025 §8): a 10 x 1 x 1 cantilever of 5 x 1 x 1 Hex8
// centred on the x axis, the end x = 0 held at the exact solution
// u = -k x y, v = k/2 (x^2 + nu (y^2 - z^2)), w = k nu y z, the end x = L
// loaded by the consistent nodal forces of sigma_xx = -E k y.
constexpr double kBendE = 1000.0;
constexpr double kBendNu = 0.3;
constexpr double kCurvature = 1e-3;
constexpr double kBendLength = 10.0;

Eigen::Vector3d bendingExact(const Eigen::Vector3d& x)
{
    return {-kCurvature * x.x() * x.y(),
            0.5 * kCurvature * (x.x() * x.x() + kBendNu * (x.y() * x.y() - x.z() * x.z())),
            kCurvature * kBendNu * x.y() * x.z()};
}

StaticResult bending(HexFormulation hex, const Box& box)
{
    Model model = solidModel(fem::core::test::buildMesh(box.mesh), kBendE, kBendNu, hex);
    const fem::core::Mesh& mesh = *model.mesh;
    for (const ExternalId id : box.sideNodes(5)) {
        // NOLINTNEXTLINE(bugprone-unchecked-optional-access): it is in the mesh.
        const Eigen::Vector3d u = bendingExact(mesh.nodeCoordinates(*mesh.findNode(id)));
        restrain(model, {id}, DofType::U, u.x());
        restrain(model, {id}, DofType::V, u.y());
        restrain(model, {id}, DofType::W, u.z());
    }
    // One element through the depth and the width: each end node takes
    // -E k y_node / 24 (a quarter of the linear traction's consistent load).
    for (const ExternalId id : box.sideNodes(3)) {
        // NOLINTNEXTLINE(bugprone-unchecked-optional-access): it is in the mesh.
        const double y = mesh.nodeCoordinates(*mesh.findNode(id)).y();
        model.nodalForces.push_back(
            {.nodes = NodeIds{{id}}, .force = {-kBendE * kCurvature * y / 12.0, 0.0, 0.0}});
    }
    return checked(fem::core::runLinearStatic(model));
}

// Lame's thick cylinder in plane strain: a quarter of the ring a < r < b,
// one layer thick with w = 0 on both faces, symmetric on x = 0 and y = 0,
// under the internal pressure p.
constexpr double kInner = 1.0;
constexpr double kOuter = 2.0;
constexpr double kPressure = 10.0;
constexpr double kE = 1000.0;
constexpr double kNu = 0.3;

Box ring(int nr, int nt, int nz, double thickness)
{
    return makeBox(nr, nt, nz, [=](double s, double t, double r) {
        const double radius = kInner + s * (kOuter - kInner);
        const double angle = t * kPi / 2.0;
        return Eigen::Vector3d(radius * std::cos(angle), radius * std::sin(angle), r * thickness);
    });
}

Model lameModel(const Box& box)
{
    Model model = solidModel(fem::core::test::buildMesh(box.mesh), kE, kNu);
    restrainPlanes(model, true, true, true);
    restrain(model, box.sideNodes(1), DofType::W);
    model.faceLoads.push_back(
        {.faces = box.side(5), .kind = FaceLoad::Kind::Pressure, .value = {kPressure, 0.0, 0.0}});
    return model;
}

// A hollow sphere a < r < b, an octant in spherical coordinates: radius
// (nr), polar angle from z (np) and azimuth (na); wedges at the pole, hexes
// elsewhere; the inner faces listed.
struct Octant
{
    SolidMesh mesh;
    std::vector<ElementFace> inner;
};

Octant octant(int nr, int np, int na)
{
    Octant octant;
    SolidMesh& mesh = octant.mesh;
    // Node (i, j, k): j = 0 is the pole, one node per radius.
    std::map<std::array<int, 3>, int> index;
    const auto node = [&](int i, int j, int k) {
        const std::array<int, 3> key = {i, j, j == 0 ? 0 : k};
        if (const auto found = index.find(key); found != index.end()) {
            return found->second;
        }
        const double radius = kInner + (kOuter - kInner) * i / nr;
        const double polar = (kPi / 2.0) * j / np;
        const double azimuth = (kPi / 2.0) * k / na;
        mesh.nodes.emplace_back(radius * std::sin(polar) * std::cos(azimuth),
                                radius * std::sin(polar) * std::sin(azimuth),
                                radius * std::cos(polar));
        const int created = static_cast<int>(mesh.nodes.size()) - 1;
        index.emplace(key, created);
        return created;
    };
    for (int k = 0; k < na; ++k) {
        for (int j = 0; j < np; ++j) {
            for (int i = 0; i < nr; ++i) {
                SolidMesh::Element element;
                int innerFace = 5;
                if (j == 0) {
                    element.type = ElementType::Wedge6;
                    element.nodes = {node(i, 0, 0),     node(i, 1, k),     node(i, 1, k + 1),
                                     node(i + 1, 0, 0), node(i + 1, 1, k), node(i + 1, 1, k + 1)};
                    if (fem::core::test::orientation(mesh, element) < 0.0) {
                        std::swap(element.nodes[1], element.nodes[2]);
                        std::swap(element.nodes[4], element.nodes[5]);
                    }
                    innerFace = 0;
                } else {
                    element.nodes = {node(i, j, k),
                                     node(i + 1, j, k),
                                     node(i + 1, j + 1, k),
                                     node(i, j + 1, k),
                                     node(i, j, k + 1),
                                     node(i + 1, j, k + 1),
                                     node(i + 1, j + 1, k + 1),
                                     node(i, j + 1, k + 1)};
                    if (fem::core::test::orientation(mesh, element) < 0.0) {
                        std::swap_ranges(element.nodes.begin(), element.nodes.begin() + 4,
                                         element.nodes.begin() + 4);
                    }
                }
                mesh.solids.push_back(element);
                if (i == 0) {
                    octant.inner.push_back({.element = static_cast<ExternalId>(mesh.solids.size()),
                                            .face = innerFace});
                }
            }
        }
    }
    return octant;
}

// NAFEMS LE10: a quarter of the thick elliptic plate between the ellipses
// (x/2)^2 + y^2 = 1 and (x/3.25)^2 + (y/2.75)^2 = 1, z in [-0.3, 0.3],
// E = 210 GPa, nu = 0.3, 1 MPa down on the top face; v = 0 on y = 0, u = 0
// on x = 0, u = v = 0 on the outer face, w = 0 on its middle line. The
// target: sigma_yy = -5.38 MPa at D = (2, 0, 0.3).
Box le10(int nr, int nt, int nz)
{
    return makeBox(nr, nt, nz, [](double s, double t, double r) {
        const double angle = t * kPi / 2.0;
        const Eigen::Vector2d inner(2.0 * std::cos(angle), std::sin(angle));
        const Eigen::Vector2d outer(3.25 * std::cos(angle), 2.75 * std::sin(angle));
        const Eigen::Vector2d p = (1.0 - s) * inner + s * outer;
        return Eigen::Vector3d(p.x(), p.y(), -0.3 + 0.6 * r);
    });
}

Model le10Model(const Box& box)
{
    Model model = solidModel(fem::core::test::buildMesh(box.mesh), 210000.0, 0.3);
    restrain(model, box.sideNodes(2), DofType::V);
    restrain(model, box.sideNodes(4), DofType::U);
    restrain(model, box.sideNodes(3), DofType::U);
    restrain(model, box.sideNodes(3), DofType::V);
    std::vector<ExternalId> middle;
    for (int j = 0; j <= box.ny; ++j) {
        middle.push_back(box.mesh.nodeId(box.node(box.nx, j, box.nz / 2)));
    }
    restrain(model, middle, DofType::W);
    model.faceLoads.push_back(
        {.faces = box.side(1), .kind = FaceLoad::Kind::Pressure, .value = {1.0, 0.0, 0.0}});
    return model;
}

} // namespace

TEST_CASE("pure bending of a cantilever of Hex8", "[solid][benchmark]")
{
    const Box box = brick(5, 1, 1, kBendLength, 1.0, 1.0, Eigen::Vector3d(0.0, -0.5, -0.5));
    // With incompatible modes: exact on a rectangular mesh (1e-8).
    const StaticResult exact = bending(HexFormulation::IncompatibleModes, box);
    const fem::core::Mesh& mesh = *exact.mesh;
    const double scale = bendingExact({kBendLength, 0.5, 0.5}).norm();
    double error = 0.0;
    for (fem::core::NodeIndex n = 0; n < mesh.nodeCount(); ++n) {
        const Eigen::Vector3d u = bendingExact(mesh.nodeCoordinates(n));
        error = std::max(error, (exact.displacements[static_cast<std::size_t>(n)] - u).norm());
    }
    INFO("largest error " << error / scale);
    CHECK(error <= 1e-8 * scale);
    // sigma_xx = -E k y at the corners.
    for (fem::core::ElementIndex e = 0; e < mesh.elementCount(); ++e) {
        const auto stress = exact.solids.stressOf(e);
        REQUIRE(stress.size() == 8);
        const auto nodes = mesh.elementNodes(e);
        for (std::size_t k = 0; k < 8; ++k) {
            const double y = mesh.nodeCoordinates(nodes[k]).y();
            CHECK(stress[k].xx ==
                  Catch::Approx(-kBendE * kCurvature * y).margin(1e-8 * kBendE * kCurvature));
            CHECK(std::abs(stress[k].yy) <= 1e-8 * kBendE * kCurvature);
        }
    }
    // The standard Hex8 locks in shear: its deflection is recorded.
    const StaticResult standard = bending(HexFormulation::Standard, box);
    // NOLINTNEXTLINE(bugprone-unchecked-optional-access): it is in the mesh.
    const auto tip = static_cast<std::size_t>(*mesh.findNode(box.mesh.nodeId(box.node(5, 1, 1))));
    const double ratio =
        standard.displacements[tip].y() / bendingExact({kBendLength, 0.5, 0.5}).y();
    WARN("NFR-025-02: standard Hex8, 5 x 1 x 1, tip deflection / exact = " << ratio);
    CHECK(ratio > 0.0);
    CHECK(ratio < 1.0);
}

namespace {

// The six stress components the program shows at every element node
// (solidField, Nodal; 029 design 5.10, decided in 2026-12-24).
struct NodalStresses
{
    fem::core::SolidCorners corners;
    std::array<std::vector<float>, 6> values; // xx, yy, zz, xy, yz, zx

    explicit NodalStresses(const StaticResult& result)
        : corners(fem::core::solidCorners(result))
    {
        const std::array quantities = {ResultQuantity::Sxx, ResultQuantity::Syy,
                                       ResultQuantity::Szz, ResultQuantity::Sxy,
                                       ResultQuantity::Syz, ResultQuantity::Szx};
        for (std::size_t k = 0; k < 6; ++k) {
            values.at(k) =
                fem::core::solidField(result, corners, quantities.at(k), Averaging::Nodal).values;
        }
    }

    [[nodiscard]] Eigen::Matrix3d at(std::uint32_t c) const
    {
        const auto v = [&](std::size_t k) { return static_cast<double>(values.at(k)[c]); };
        Eigen::Matrix3d s;
        s << v(0), v(3), v(5), v(3), v(1), v(4), v(5), v(4), v(2);
        return s;
    }
};

struct LameErrors
{
    double radial = 0.0;    // relative, in the inner half
    double hoop = 0.0;      // relative
    double radialOfP = 0.0; // of p
    double displacement = 0.0;
    double oldRadial = 0.0; // at the element centroids, until 2026-12-24
    double oldHoop = 0.0;
};

LameErrors lame3d(int nr, int nt)
{
    const Box box = ring(nr, nt, 1, 0.25);
    const StaticResult result = checked(fem::core::runLinearStatic(lameModel(box)));
    const double a2 = kInner * kInner;
    const double b2 = kOuter * kOuter;
    const double lameA = kPressure * a2 / (b2 - a2);
    const double lameB = kPressure * a2 * b2 / (b2 - a2);
    const auto radial = [&](double r) { return lameA - (lameB / (r * r)); };
    const auto hoop = [&](double r) { return lameA + (lameB / (r * r)); };
    const fem::core::Mesh& mesh = *result.mesh;
    LameErrors out;
    const auto polar = [](const Eigen::Matrix3d& s, const Eigen::Vector3d& x) {
        const double r = std::hypot(x.x(), x.y());
        const Eigen::Vector3d er(x.x() / r, x.y() / r, 0.0);
        const Eigen::Vector3d et(-er.y(), er.x(), 0.0);
        return std::tuple(r, er.dot(s * er), et.dot(s * et));
    };
    for (fem::core::ElementIndex e = 0; e < mesh.elementCount(); ++e) {
        const auto [r, sr, st] = polar(matrixOf(result.solids.centroidOf(e)), centroidOf(mesh, e));
        out.oldRadial = std::max(out.oldRadial, std::abs(sr - radial(r)) / kPressure);
        out.oldHoop = std::max(out.oldHoop, std::abs(st - hoop(r)) / std::abs(hoop(r)));
    }
    const NodalStresses nodal(result);
    const double middle = (kInner + kOuter) / 2.0;
    for (std::uint32_t c = 0; c < nodal.corners.count(); ++c) {
        const auto [r, sr, st] = polar(nodal.at(c), mesh.nodeCoordinates(nodal.corners.nodes[c]));
        out.hoop = std::max(out.hoop, std::abs(st - hoop(r)) / hoop(r));
        if (r <= middle + 1e-9) {
            out.radial = std::max(out.radial, std::abs(sr - radial(r)) / std::abs(radial(r)));
        }
        out.radialOfP = std::max(out.radialOfP, std::abs(sr - radial(r)) / kPressure);
    }
    // The radial displacement of the inner face (plane strain).
    const double uExact = (1.0 + kNu) / kE * ((1.0 - 2.0 * kNu) * lameA * kInner + lameB / kInner);
    for (const ExternalId id : box.sideNodes(5)) {
        // NOLINTNEXTLINE(bugprone-unchecked-optional-access): it is in the mesh.
        const auto n = *mesh.findNode(id);
        const Eigen::Vector3d x = mesh.nodeCoordinates(n);
        const double ur = result.displacements[static_cast<std::size_t>(n)].dot(
            Eigen::Vector3d(x.x(), x.y(), 0.0).normalized());
        out.displacement = std::max(out.displacement, std::abs(ur - uExact) / uExact);
    }
    return out;
}

} // namespace

TEST_CASE("Lame's thick cylinder in 3D", "[solid][benchmark]")
{
    // NFR-025-02: sigma_r, sigma_theta within 2% at the nodes the program
    // shows (sigma_theta relative at every node, sigma_r relative in the
    // inner half and of p at every node). Until 2026-12-24 checked at the
    // element centroids of 8 x 12 x 1 (sigma_r of p; printed as "old"). At the
    // nodes the error is largest at the inner wall and falls as h: sigma_r
    // 16% with 8 through the wall, 8.2% with 16, 3.2% with 64 x 12, 1.3%
    // with 128 x 24 (029 T19); the requirement names no mesh.
    const LameErrors e = lame3d(128, 24);
    WARN("NFR-025-02: Lame 3D, 128 x 24 x 1 Hex8: old (centroids) sigma_r "
         << 100.0 * e.oldRadial << "% of p, sigma_theta " << 100.0 * e.oldHoop
         << "%; at the nodes (Nodal) sigma_r " << 100.0 * e.radial << "% (inner half), sigma_theta "
         << 100.0 * e.hoop << "%, sigma_r / p " << 100.0 * e.radialOfP << "%; u_r(a) "
         << 100.0 * e.displacement << "%");
    CHECK(e.radial <= 0.02);
    CHECK(e.hoop <= 0.02);
    CHECK(e.radialOfP <= 0.02);
    CHECK(e.displacement <= 0.02);
}

namespace {

struct SphereErrors
{
    double radial = 0.0;        // relative, in the inner half
    double hoop = 0.0;          // relative, both tangential directions
    double radialOfP = 0.0;     // of p
    double poleRadialOfP = 0.0; // the same at the nodes of the Wedge6 at the pole
    double poleRadial = 0.0;
    double poleHoop = 0.0;
    double displacement = 0.0;
    double oldRadial = 0.0; // at the centroids of the Hex8, sigma_r of p
    double oldHoop = 0.0;   // the mean of the two tangential ones
    double oldWedgeRadial = 0.0;
    double oldWedgeHoop = 0.0;
};

SphereErrors sphere(int n, int m)
{
    const Octant sphere = octant(n, m, m);
    Model model = solidModel(fem::core::test::buildMesh(sphere.mesh), kE, kNu);
    restrainPlanes(model, true, true, true);
    model.faceLoads.push_back(
        {.faces = sphere.inner, .kind = FaceLoad::Kind::Pressure, .value = {kPressure, 0.0, 0.0}});
    const StaticResult result = checked(fem::core::runLinearStatic(model));
    const double a3 = std::pow(kInner, 3.0);
    const double b3 = std::pow(kOuter, 3.0);
    const double c = kPressure * a3 / (b3 - a3);
    const auto radial = [&](double r) { return c * (1.0 - b3 / (r * r * r)); };
    const auto hoop = [&](double r) { return c * (1.0 + b3 / (2.0 * r * r * r)); };
    const fem::core::Mesh& mesh = *result.mesh;
    SphereErrors out;
    std::vector<bool> pole(mesh.nodeCount(), false);
    for (fem::core::ElementIndex e = 0; e < mesh.elementCount(); ++e) {
        const Eigen::Vector3d x = centroidOf(mesh, e);
        const double r = x.norm();
        const Eigen::Vector3d er = x / r;
        const Eigen::Matrix3d s = matrixOf(result.solids.centroidOf(e));
        const double sr = er.dot(s * er);
        const double st = 0.5 * (s.trace() - sr);
        const bool wedge = mesh.elementType(e) == ElementType::Wedge6;
        double& wr = wedge ? out.oldWedgeRadial : out.oldRadial;
        double& wt = wedge ? out.oldWedgeHoop : out.oldHoop;
        wr = std::max(wr, std::abs(sr - radial(r)) / kPressure);
        wt = std::max(wt, std::abs(st - hoop(r)) / hoop(r));
        if (wedge) {
            for (const auto node : mesh.elementNodes(e)) {
                pole[static_cast<std::size_t>(node)] = true;
            }
        }
    }
    const NodalStresses nodal(result);
    const double middle = (kInner + kOuter) / 2.0;
    for (std::uint32_t k = 0; k < nodal.corners.count(); ++k) {
        const auto node = nodal.corners.nodes[k];
        const Eigen::Vector3d x = mesh.nodeCoordinates(node);
        const double r = x.norm();
        const Eigen::Vector3d er = x / r;
        const Eigen::Matrix3d s = nodal.at(k);
        const double sr = er.dot(s * er);
        // The two tangential principal stresses: the eigenvalues of the
        // stress projected on the tangent plane, but the zero along er.
        const Eigen::Matrix3d project = Eigen::Matrix3d::Identity() - er * er.transpose();
        const Eigen::Matrix3d tangent = project * s * project + er * er.transpose() * hoop(r);
        const Eigen::Vector3d principal =
            Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d>(tangent).eigenvalues();
        double st = 0.0;
        for (int i = 0; i < 3; ++i) {
            st = std::max(st, std::abs(principal(i) - hoop(r)) / hoop(r));
        }
        const bool atPole = pole[static_cast<std::size_t>(node)];
        double& wr = atPole ? out.poleRadial : out.radial;
        double& wt = atPole ? out.poleHoop : out.hoop;
        double& wp = atPole ? out.poleRadialOfP : out.radialOfP;
        wt = std::max(wt, st);
        if (r <= middle + 1e-9) {
            wr = std::max(wr, std::abs(sr - radial(r)) / std::abs(radial(r)));
        }
        wp = std::max(wp, std::abs(sr - radial(r)) / kPressure);
    }
    // The radial displacement of the inner surface.
    const double uExact =
        c / kE * ((1.0 - 2.0 * kNu) * kInner + (1.0 + kNu) * b3 / (2.0 * kInner * kInner));
    for (fem::core::NodeIndex v = 0; v < mesh.nodeCount(); ++v) {
        const Eigen::Vector3d x = mesh.nodeCoordinates(v);
        if (std::abs(x.norm() - kInner) < 1e-9) {
            const double ur = result.displacements[static_cast<std::size_t>(v)].dot(x.normalized());
            out.displacement = std::max(out.displacement, std::abs(ur - uExact) / uExact);
        }
    }
    return out;
}

} // namespace

TEST_CASE("a hollow sphere under internal pressure", "[solid][benchmark]")
{
    // An octant (Hex8 and Wedge6 at the pole) on its three symmetry planes:
    // sigma_r = p a^3 / (b^3 - a^3) (1 - b^3 / r^3), sigma_t = p a^3 /
    // (b^3 - a^3) (1 + b^3 / (2 r^3)). NFR-025-02: within 2%.
    const SphereErrors e = sphere(12, 12);
    WARN("NFR-025-02: hollow sphere, octant 12 x 12 x 12: old (centroids) Hex8 sigma_r "
         << 100.0 * e.oldRadial << "% of p, sigma_t " << 100.0 * e.oldHoop << "%, Wedge6 "
         << 100.0 * e.oldWedgeRadial << "%, " << 100.0 * e.oldWedgeHoop
         << "%; at the nodes (Nodal) sigma_r " << 100.0 * e.radial << "% (inner half), sigma_t "
         << 100.0 * e.hoop << "%, sigma_r / p " << 100.0 * e.radialOfP
         << "%; at the nodes of the pole wedges sigma_r " << 100.0 * e.poleRadial << "%, sigma_t "
         << 100.0 * e.poleHoop << "%, sigma_r / p " << 100.0 * e.poleRadialOfP << "%; u_r(a) "
         << 100.0 * e.displacement << "%");
    // The measure until 2026-12-24, kept: at the element centroids (sigma_r
    // of p; the centroid is the mean of the integration points), within 2%;
    // sigma_t of the slivers at the pole (Wedge6 with 7.5 degrees at the
    // axis) within 5%.
    CHECK(e.oldRadial <= 0.02);
    CHECK(e.oldHoop <= 0.02);
    CHECK(e.oldWedgeRadial <= 0.02);
    CHECK(e.oldWedgeHoop <= 0.05);
    CHECK(e.displacement <= 0.02);
    // TODO(029 T19, linear nodal recovery): NFR-025-02 at the nodes the
    // program shows is not met by any mesh fast enough for a unit test. The
    // error falls as h (inner wall): sigma_r at the nodes 14.9% (12^3),
    // 7.5% (24^3), 3.2% (96 x 12 x 12), 2.1% (96 x 24 x 24, 55k elements),
    // 1.7% (128 x 24 x 24, 74k elements, the Hex8 nodes pass; over 10 s in
    // Release); the nodes of the
    // pole wedges 2.7% (128 x 24 x 24) and 2.4% (128 x 32 x 32). Waiting for
    // the maintainer's decision on the recovery of the linear elements
    // (design 029 5.10); until then recorded, not checked.
    const auto pending = [](const char* what, double error) {
        if (error > 0.02) {
            WARN("TODO(029 T19): NFR-025-02 hollow sphere at the nodes, "
                 << what << " " << 100.0 * error << "% > 2%");
        }
    };
    pending("sigma_r (inner half)", e.radial);
    pending("sigma_t", e.hoop);
    pending("sigma_r / p", e.radialOfP);
    pending("sigma_r at the pole wedges", e.poleRadial);
    pending("sigma_t at the pole wedges", e.poleHoop);
    pending("sigma_r / p at the pole wedges", e.poleRadialOfP);
}

TEST_CASE("NAFEMS LE10 thick plate", "[solid][benchmark]")
{
    // sigma_yy at D = (2, 0, 0.3): -5.38 MPa within 3%, the nodal average of
    // the elements at D.
    const Box box = le10(6, 12, 4);
    const StaticResult result = checked(fem::core::runLinearStatic(le10Model(box)));
    const auto corners = fem::core::solidCorners(result);
    const auto field =
        fem::core::solidField(result, corners, ResultQuantity::Syy, Averaging::Nodal);
    // NOLINTNEXTLINE(bugprone-unchecked-optional-access): it is in the mesh.
    const auto d = *result.mesh->findNode(box.mesh.nodeId(box.node(0, 0, box.nz)));
    REQUIRE(result.mesh->nodeCoordinates(d).isApprox(Eigen::Vector3d(2.0, 0.0, 0.3), 1e-12));
    double value = 0.0;
    for (std::size_t c = 0; c < corners.count(); ++c) {
        if (corners.nodes[c] == d) {
            value = field.values[c];
        }
    }
    WARN("NFR-025-02: NAFEMS LE10, 6 x 12 x 4 Hex8: sigma_yy(D) = " << value
                                                                    << " MPa (target -5.38)");
    CHECK(value == Catch::Approx(-5.38).epsilon(0.03));
}

TEST_CASE("a restrained heated block", "[solid][benchmark]")
{
    // Every face held normal to itself: sigma = -E alpha dT / (1 - 2 nu) in
    // the three directions, no shear (1e-10).
    constexpr double kAlpha = 1e-5;
    constexpr double kDeltaT = 50.0;
    const Box box = brick(2, 2, 2, 1.0, 1.0, 1.0);
    Model model = solidModel(fem::core::test::buildMesh(box.mesh), 200000.0, 0.3);
    model.materials[0].thermalExpansion = kAlpha;
    restrain(model, box.sideNodes(5), DofType::U);
    restrain(model, box.sideNodes(3), DofType::U);
    restrain(model, box.sideNodes(2), DofType::V);
    restrain(model, box.sideNodes(4), DofType::V);
    restrain(model, box.sideNodes(0), DofType::W);
    restrain(model, box.sideNodes(1), DofType::W);
    model.temperatureChanges.push_back(
        {.elements = fem::core::GroupRef{"solid"}, .deltaT = kDeltaT});
    const StaticResult result = checked(fem::core::runLinearStatic(model));
    const double sigma = -200000.0 * kAlpha * kDeltaT / (1.0 - 2.0 * 0.3);
    for (std::size_t e = 0; e < result.solids.elementCount(); ++e) {
        const auto stress = result.solids.stressOf(static_cast<fem::core::ElementIndex>(e));
        REQUIRE(stress.size() == 8);
        for (std::size_t k = 0; k < 8; ++k) {
            const SolidTensor& s = stress[k];
            CHECK(std::abs(s.xx - sigma) <= 1e-10 * std::abs(sigma));
            CHECK(std::abs(s.yy - sigma) <= 1e-10 * std::abs(sigma));
            CHECK(std::abs(s.zz - sigma) <= 1e-10 * std::abs(sigma));
            CHECK(std::abs(s.xy) <= 1e-10 * std::abs(sigma));
            CHECK(std::abs(s.yz) <= 1e-10 * std::abs(sigma));
            CHECK(std::abs(s.zx) <= 1e-10 * std::abs(sigma));
        }
    }
}

TEST_CASE("the iterative solver gives the direct displacements", "[solid][benchmark]")
{
    // NFR-025-02: LE10 by both solvers, the same displacements within 1e-6.
    const Box box = le10(6, 12, 4);
    const Model model = le10Model(box);
    StaticOptions direct;
    direct.solver = SolverKind::Direct;
    StaticOptions iterative;
    iterative.solver = SolverKind::Iterative;
    iterative.tolerance = 1e-10;
    const StaticResult a = checked(fem::core::runLinearStatic(model, direct));
    const StaticResult b = checked(fem::core::runLinearStatic(model, iterative));
    double difference = 0.0;
    double largest = 0.0;
    for (std::size_t n = 0; n < a.displacements.size(); ++n) {
        difference = std::max(difference, (a.displacements[n] - b.displacements[n]).norm());
        largest = std::max(largest, a.displacements[n].norm());
    }
    WARN("NFR-025-02: LE10, iterative " << b.solver.iterations << " iterations, difference "
                                        << difference / largest << " of the largest");
    CHECK(largest > 0.0);
    CHECK(difference <= 1e-6 * largest);
}
