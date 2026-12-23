// REQ-025-01 to 05, 11, 13: the 3D elasticity element on its own: the
// matrix (symmetry, rigid modes), the Jacobian check, the loads of
// temperature, initial strain, weight and faces, the face springs, the
// stresses of appendSolidResult and the pure bending of the incompatible Hex8.

#include "element_results.hpp"

#include <fem/core/mesh_surface.hpp>
#include <fem/core/solid_element.hpp>

#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include <Eigen/Dense>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <string>
#include <vector>

using Catch::Matchers::WithinAbs;
using Catch::Matchers::WithinRel;
using fem::core::ElementNodes;
using fem::core::ElementType;
using fem::core::FaceAxes;
using fem::core::HexFormulation;
using fem::core::SolidData;
using fem::core::SolidElement;
using fem::core::SolidTensor;

namespace {

// The five formulations of the tests.
enum class Kind : std::uint8_t { Tet4, Wedge6, Pyramid5, Hex8Standard, Hex8Incompatible };

struct Local
{
    Eigen::MatrixXd matrix;
    Eigen::VectorXd vector;
};

template <typename T>
T checked(const fem::core::Expected<T>& value)
{
    REQUIRE(value.has_value());
    return value.value(); // NOLINT(bugprone-unchecked-optional-access)
}

ElementType typeOf(Kind kind)
{
    switch (kind) {
    case Kind::Tet4:
        return ElementType::Tet4;
    case Kind::Wedge6:
        return ElementType::Wedge6;
    case Kind::Pyramid5:
        return ElementType::Pyramid5;
    default:
        return ElementType::Hex8;
    }
}

ElementNodes makeNodes(ElementType type, const std::vector<Eigen::Vector3d>& points)
{
    ElementNodes nodes;
    nodes.type = type;
    nodes.count = static_cast<int>(points.size());
    for (std::size_t i = 0; i < points.size(); ++i) {
        nodes.x[i] = points[i];
    }
    return nodes;
}

// Regular shapes (Gmsh order) and distorted ones.
std::vector<Eigen::Vector3d> regularShape(Kind kind)
{
    switch (kind) {
    case Kind::Tet4:
        return {{0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}};
    case Kind::Wedge6:
        return {{0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, {0.0, 1.0, 0.0},
                {0.0, 0.0, 1.0}, {1.0, 0.0, 1.0}, {0.0, 1.0, 1.0}};
    case Kind::Pyramid5:
        return {{-1.0, -1.0, 0.0},
                {1.0, -1.0, 0.0},
                {1.0, 1.0, 0.0},
                {-1.0, 1.0, 0.0},
                {0.0, 0.0, 1.0}};
    default:
        return {{0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, {1.0, 1.0, 0.0}, {0.0, 1.0, 0.0},
                {0.0, 0.0, 1.0}, {1.0, 0.0, 1.0}, {1.0, 1.0, 1.0}, {0.0, 1.0, 1.0}};
    }
}

std::vector<Eigen::Vector3d> distortedShape(Kind kind)
{
    switch (kind) {
    case Kind::Tet4:
        return {{0.1, 0.0, 0.05}, {1.2, 0.1, 0.0}, {0.2, 1.1, 0.1}, {0.1, 0.2, 0.9}};
    case Kind::Wedge6:
        return {{0.0, 0.1, 0.0}, {1.1, 0.0, 0.1}, {0.1, 0.9, -0.1},
                {0.1, 0.0, 1.2}, {1.0, 0.2, 0.9}, {-0.1, 1.1, 1.1}};
    case Kind::Pyramid5:
        return {{-1.1, -0.9, 0.1},
                {1.0, -1.2, 0.0},
                {0.9, 1.1, -0.1},
                {-1.0, 0.8, 0.05},
                {0.2, -0.1, 1.3}};
    default:
        return {{0.0, 0.0, 0.0},  {1.2, 0.1, 0.1}, {1.1, 1.3, -0.1}, {-0.1, 0.9, 0.0},
                {0.1, -0.1, 1.0}, {1.0, 0.0, 1.2}, {1.3, 1.2, 0.9},  {0.0, 1.1, 1.1}};
    }
}

SolidData baseData(Kind kind)
{
    SolidData data;
    data.hex =
        kind == Kind::Hex8Standard ? HexFormulation::Standard : HexFormulation::IncompatibleModes;
    data.youngsModulus = 1000.0;
    data.poissonsRatio = 0.3;
    return data;
}

Local computeElement(const ElementNodes& nodes, const SolidData& data)
{
    const std::vector<SolidData> all = {data};
    const SolidElement element(all);
    const int size = 3 * nodes.count;
    Local local{.matrix = Eigen::MatrixXd::Zero(size, size), .vector = Eigen::VectorXd::Zero(size)};
    REQUIRE(element.compute(nodes, 0, local.matrix, local.vector).has_value());
    return local;
}

// The nodal values of u = c + A x.
Eigen::VectorXd linearField(const ElementNodes& nodes, const Eigen::Vector3d& c,
                            const Eigen::Matrix3d& a)
{
    Eigen::VectorXd u(3 * nodes.count);
    for (int i = 0; i < nodes.count; ++i) {
        u.segment<3>(Eigen::Index{3} * i) = c + a * nodes.x[static_cast<std::size_t>(i)];
    }
    return u;
}

std::vector<Eigen::Vector3d> split(const Eigen::VectorXd& u)
{
    std::vector<Eigen::Vector3d> out;
    out.reserve(static_cast<std::size_t>(u.size() / 3));
    for (Eigen::Index i = 0; i < u.size() / 3; ++i) {
        out.emplace_back(u.segment<3>(3 * i));
    }
    return out;
}

double maxAbs(const SolidTensor& t)
{
    return std::max({std::abs(t.xx), std::abs(t.yy), std::abs(t.zz), std::abs(t.xy), std::abs(t.yz),
                     std::abs(t.zx)});
}

fem::core::ElementFamily familyOf(Kind kind)
{
    return fem::core::elementTypeInfo(typeOf(kind)).family;
}

} // namespace

TEST_CASE("solid element dofs, unsupported types and the Jacobian", "[solid][element]")
{
    const std::vector<SolidData> all = {baseData(Kind::Hex8Standard)};
    const SolidElement element(all);
    using fem::core::DofType;
    CHECK(
        element.dofsAt(ElementType::Hex8, 5) ==
        (fem::core::mask(DofType::U) | fem::core::mask(DofType::V) | fem::core::mask(DofType::W)));

    // A cubic tetrahedron has no 3D elasticity element (REQ-028-09: the
    // quadratic ones do).
    ElementNodes tet20;
    tet20.type = ElementType::Tet20;
    tet20.count = 20;
    Eigen::MatrixXd k60 = Eigen::MatrixXd::Zero(60, 60);
    Eigen::VectorXd f60 = Eigen::VectorXd::Zero(60);
    const auto refused = element.compute(tet20, 0, k60, f60);
    REQUIRE_FALSE(refused.has_value());
    CHECK(refused.error().message.find("Wedge18, Pyramid13 or Pyramid14") != std::string::npos);

    // REQ-025-05: inverted (two nodes swapped) and flat elements.
    const Kind kind = GENERATE(Kind::Tet4, Kind::Wedge6, Kind::Pyramid5, Kind::Hex8Standard,
                               Kind::Hex8Incompatible);
    CAPTURE(static_cast<int>(kind));
    const std::vector<SolidData> one = {baseData(kind)};
    const SolidElement solid(one);
    auto points = regularShape(kind);
    const int size = 3 * static_cast<int>(points.size());
    Eigen::MatrixXd k = Eigen::MatrixXd::Zero(size, size);
    Eigen::VectorXd f = Eigen::VectorXd::Zero(size);
    REQUIRE(solid.compute(makeNodes(typeOf(kind), points), 0, k, f).has_value());

    auto inverted = points; // mirrored: det J < 0 everywhere
    for (auto& p : inverted) {
        p.z() = -p.z();
    }
    const auto error = solid.compute(makeNodes(typeOf(kind), inverted), 0, k, f);
    REQUIRE_FALSE(error.has_value());
    CHECK(error.error().message.find("Jacobian") != std::string::npos);
    CHECK_FALSE(fem::test::solidResultOf(makeNodes(typeOf(kind), inverted), one[0],
                                         split(Eigen::VectorXd::Zero(size)))
                    .has_value());

    auto flat = points;
    for (auto& p : flat) {
        p.z() = 0.0;
    }
    CHECK_FALSE(solid.compute(makeNodes(typeOf(kind), flat), 0, k, f).has_value());
}

TEST_CASE("solid element matrix: symmetry and six rigid modes", "[solid][element]")
{
    const Kind kind = GENERATE(Kind::Tet4, Kind::Wedge6, Kind::Pyramid5, Kind::Hex8Standard,
                               Kind::Hex8Incompatible);
    const bool distorted = GENERATE(false, true);
    CAPTURE(static_cast<int>(kind), distorted);
    const ElementNodes nodes =
        makeNodes(typeOf(kind), distorted ? distortedShape(kind) : regularShape(kind));
    const Local local = computeElement(nodes, baseData(kind));
    const Eigen::MatrixXd& k = local.matrix;
    const double scale = k.cwiseAbs().maxCoeff();
    CHECK((k - k.transpose()).cwiseAbs().maxCoeff() < 1e-13 * scale);
    CHECK(local.vector.cwiseAbs().maxCoeff() == 0.0);

    const Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd> eig(k);
    const Eigen::VectorXd& values = eig.eigenvalues(); // ascending
    const double largest = values.maxCoeff();
    for (Eigen::Index i = 0; i < 6; ++i) {
        CHECK(std::abs(values(i)) < 1e-10 * largest);
    }
    CHECK(values(6) > 1e-6 * largest);

    // The rigid motions give no forces.
    Eigen::Matrix3d spin;
    spin << 0.0, -0.3, 0.2, 0.3, 0.0, -0.1, -0.2, 0.1, 0.0;
    const Eigen::VectorXd rigid = linearField(nodes, Eigen::Vector3d(1.0, -2.0, 0.5), spin);
    CHECK((k * rigid).cwiseAbs().maxCoeff() < 1e-12 * scale);
}

TEST_CASE("solid element: temperature, initial strain and weight", "[solid][element]")
{
    const Kind kind = GENERATE(Kind::Tet4, Kind::Wedge6, Kind::Pyramid5, Kind::Hex8Standard,
                               Kind::Hex8Incompatible);
    CAPTURE(static_cast<int>(kind));
    const ElementNodes nodes = makeNodes(typeOf(kind), distortedShape(kind));
    SolidData data = baseData(kind);
    const double e = data.youngsModulus;
    const double nu = data.poissonsRatio;

    SECTION("free thermal expansion: no stress; restrained: -E alpha dT / (1 - 2 nu)")
    {
        data.freeStrain = 2e-3;
        const Local local = computeElement(nodes, data);
        const Eigen::VectorXd free = linearField(nodes, Eigen::Vector3d(0.1, 0.0, -0.2),
                                                 data.freeStrain * Eigen::Matrix3d::Identity());
        // The equivalent loads produce the free expansion.
        CHECK((local.matrix * free - local.vector).cwiseAbs().maxCoeff() <
              1e-10 * local.vector.cwiseAbs().maxCoeff());
        const auto result = checked(fem::test::solidResultOf(nodes, data, split(free)));
        const double sigma = e * data.freeStrain / (1.0 - 2.0 * nu);
        CHECK(result.corners == nodes.count);
        CHECK(maxAbs(result.centroidStress) < 1e-10 * sigma);
        for (std::size_t c = 0; c < result.corners; ++c) {
            CHECK(maxAbs(result.stress[c]) < 1e-10 * sigma);
            CHECK_THAT(result.strain[c].xx, WithinRel(data.freeStrain, 1e-10));
            CHECK_THAT(result.strain[c].zz, WithinRel(data.freeStrain, 1e-10));
        }

        const auto held = checked(
            fem::test::solidResultOf(nodes, data, split(Eigen::VectorXd::Zero(free.size()))));
        for (std::size_t c = 0; c < held.corners; ++c) {
            CHECK_THAT(held.stress[c].xx, WithinRel(-sigma, 1e-10));
            CHECK_THAT(held.stress[c].yy, WithinRel(-sigma, 1e-10));
            CHECK_THAT(held.stress[c].zz, WithinRel(-sigma, 1e-10));
            CHECK_THAT(held.stress[c].xy, WithinAbs(0.0, 1e-10 * sigma));
            CHECK_THAT(held.stress[c].yz, WithinAbs(0.0, 1e-10 * sigma));
            CHECK_THAT(held.stress[c].zx, WithinAbs(0.0, 1e-10 * sigma));
        }
        CHECK_THAT(held.centroidStress.yy, WithinRel(-sigma, 1e-10));
    }

    SECTION("initial strain: its field is free of stress")
    {
        data.initialStrain = {
            .xx = 1e-3, .yy = -2e-3, .zz = 0.5e-3, .xy = 1e-3, .yz = -0.4e-3, .zx = 0.6e-3};
        const SolidTensor& s = data.initialStrain;
        Eigen::Matrix3d a;
        a << s.xx, 0.5 * s.xy, 0.5 * s.zx, 0.5 * s.xy, s.yy, 0.5 * s.yz, 0.5 * s.zx, 0.5 * s.yz,
            s.zz;
        const Local local = computeElement(nodes, data);
        const Eigen::VectorXd u = linearField(nodes, Eigen::Vector3d::Zero(), a);
        CHECK((local.matrix * u - local.vector).cwiseAbs().maxCoeff() <
              1e-10 * local.vector.cwiseAbs().maxCoeff());
        const auto result = checked(fem::test::solidResultOf(nodes, data, split(u)));
        for (std::size_t c = 0; c < result.corners; ++c) {
            CHECK(maxAbs(result.stress[c]) < 1e-10 * e * 1e-3);
            CHECK_THAT(result.strain[c].xy, WithinRel(s.xy, 1e-10));
            CHECK_THAT(result.strain[c].yz, WithinRel(s.yz, 1e-10));
        }
    }

    SECTION("weight: the loads add up to rho g V")
    {
        const ElementNodes regular = makeNodes(typeOf(kind), regularShape(kind));
        data.bodyForce = Eigen::Vector3d(0.5, -2.0, -9.81);
        double volume = 1.0;
        if (kind == Kind::Tet4) {
            volume = 1.0 / 6.0;
        } else if (kind == Kind::Wedge6) {
            volume = 0.5;
        } else if (kind == Kind::Pyramid5) {
            volume = 4.0 / 3.0;
        }
        const Local local = computeElement(regular, data);
        Eigen::Vector3d sum = Eigen::Vector3d::Zero();
        for (int i = 0; i < regular.count; ++i) {
            sum += local.vector.segment<3>(Eigen::Index{3} * i);
        }
        CHECK((sum - volume * data.bodyForce).norm() < 1e-12 * data.bodyForce.norm());
        if (kind == Kind::Tet4) {
            for (int i = 0; i < 4; ++i) {
                CHECK_THAT(local.vector(3 * i + 2), WithinRel(-9.81 / 24.0, 1e-12));
            }
        }
    }
}

TEST_CASE("solid element faces: pressure and traction resultants", "[solid][element][faces]")
{
    const Kind kind = GENERATE(Kind::Tet4, Kind::Wedge6, Kind::Pyramid5, Kind::Hex8Standard,
                               Kind::Hex8Incompatible);
    CAPTURE(static_cast<int>(kind));
    const ElementNodes nodes = makeNodes(typeOf(kind), distortedShape(kind));
    const auto faces = fem::core::elementFaces(familyOf(kind));
    Eigen::Vector3d centre = Eigen::Vector3d::Zero();
    for (int i = 0; i < nodes.count; ++i) {
        centre += nodes.x[static_cast<std::size_t>(i)] / nodes.count;
    }
    const Local bare = computeElement(nodes, baseData(kind));

    Eigen::Vector3d closed = Eigen::Vector3d::Zero();
    for (std::size_t f = 0; f < faces.size(); ++f) {
        CAPTURE(f);
        const auto& local = faces[f];
        std::vector<Eigen::Vector3d> v;
        Eigen::Vector3d faceCentre = Eigen::Vector3d::Zero();
        for (std::size_t i = 0; i < local.vertexCount; ++i) {
            v.push_back(nodes.x[local.vertices[i]]);
            faceCentre += v.back() / local.vertexCount;
        }
        // The exact vector area (outward): of a bilinear quadrilateral, warped
        // or not, half the cross product of its diagonals.
        const Eigen::Vector3d vectorArea = local.vertexCount == 3
                                               ? 0.5 * (v[1] - v[0]).cross(v[2] - v[0])
                                               : 0.5 * (v[2] - v[0]).cross(v[3] - v[1]);
        CHECK(vectorArea.dot(faceCentre - centre) > 0.0);

        SolidData data = baseData(kind);
        data.hasFaces = true;
        data.faces[f].pressure = 3.5;
        const Local loaded = computeElement(nodes, data);
        CHECK((loaded.matrix - bare.matrix).cwiseAbs().maxCoeff() == 0.0);
        Eigen::Vector3d sum = Eigen::Vector3d::Zero();
        for (int i = 0; i < nodes.count; ++i) {
            sum += loaded.vector.segment<3>(Eigen::Index{3} * i);
        }
        CHECK((sum + 3.5 * vectorArea).norm() < 1e-12 * 3.5 * vectorArea.norm());
        closed += sum;
    }
    // Pressure on every face of a closed element has no resultant.
    CHECK(closed.norm() < 1e-12);

    // Traction on a flat face (the area is exact) and on a warped one.
    std::vector<Eigen::Vector3d> points = regularShape(kind);
    if (kind == Kind::Hex8Standard || kind == Kind::Hex8Incompatible) {
        points[1].z() += 0.3; // warps face 0 (0, 3, 2, 1) and others
    }
    const ElementNodes shaped = makeNodes(typeOf(kind), points);
    SolidData data = baseData(kind);
    data.hasFaces = true;
    data.faces[0].traction = Eigen::Vector3d(1.0, -2.0, 4.0);
    const Local loaded = computeElement(shaped, data);
    Eigen::Vector3d sum = Eigen::Vector3d::Zero();
    for (int i = 0; i < shaped.count; ++i) {
        sum += loaded.vector.segment<3>(Eigen::Index{3} * i);
    }
    const auto& face0 = faces[0];
    double area = 0.0;
    if (face0.vertexCount == 3) {
        area = 0.5 * (points[face0.vertices[1]] - points[face0.vertices[0]])
                         .cross(points[face0.vertices[2]] - points[face0.vertices[0]])
                         .norm();
    } else {
        // The area of the bilinear surface by a fine Gauss rule.
        const std::array<double, 5> x = {-0.9061798459386640, -0.5384693101056831, 0.0,
                                         0.5384693101056831, 0.9061798459386640};
        const std::array<double, 5> w = {0.2369268850561891, 0.4786286704993665, 0.5688888888888889,
                                         0.4786286704993665, 0.2369268850561891};
        const std::array<double, 4> si = {-1.0, 1.0, 1.0, -1.0};
        const std::array<double, 4> ti = {-1.0, -1.0, 1.0, 1.0};
        for (std::size_t a = 0; a < 5; ++a) {
            for (std::size_t b = 0; b < 5; ++b) {
                Eigen::Vector3d ds = Eigen::Vector3d::Zero();
                Eigen::Vector3d dt = Eigen::Vector3d::Zero();
                for (std::size_t i = 0; i < 4; ++i) {
                    const Eigen::Vector3d& p = points[face0.vertices[i]];
                    ds += 0.25 * si[i] * (1.0 + ti[i] * x[b]) * p;
                    dt += 0.25 * ti[i] * (1.0 + si[i] * x[a]) * p;
                }
                area += w[a] * w[b] * ds.cross(dt).norm();
            }
        }
    }
    // Flat faces: exact. The warped one: the 2 x 2 rule against a 5 x 5 one
    // (the area of a warped bilinear face is not a polynomial integral).
    const bool warped = kind == Kind::Hex8Standard || kind == Kind::Hex8Incompatible;
    CHECK((sum - area * data.faces[0].traction).norm() <
          (warped ? 1e-2 : 1e-12) * area * data.faces[0].traction.norm());
}

TEST_CASE("solid element faces: springs", "[solid][element][faces]")
{
    const Kind kind = GENERATE(Kind::Tet4, Kind::Wedge6, Kind::Pyramid5, Kind::Hex8Standard,
                               Kind::Hex8Incompatible);
    CAPTURE(static_cast<int>(kind));
    const ElementNodes nodes = makeNodes(typeOf(kind), regularShape(kind));
    const auto faces = fem::core::elementFaces(familyOf(kind));
    const auto& face0 = faces[0];
    const Eigen::Vector3d a = nodes.x[face0.vertices[1]] - nodes.x[face0.vertices[0]];
    const Eigen::Vector3d b =
        nodes.x[face0.vertices[face0.vertexCount - 1]] - nodes.x[face0.vertices[0]];
    // Face 0 of every family lies on z = 0 here, outward -z.
    const Eigen::Vector3d areaNormal = a.cross(b);
    REQUIRE(areaNormal.normalized().isApprox(Eigen::Vector3d(0.0, 0.0, -1.0)));
    const double area = face0.vertexCount == 3 ? 0.5 * areaNormal.norm() : areaNormal.norm();

    const Local bare = computeElement(nodes, baseData(kind));
    const Eigen::Vector3d shift(0.01, -0.02, 0.03);
    std::vector<Eigen::Vector3d> u(static_cast<std::size_t>(nodes.count), shift);
    Eigen::VectorXd uu(3 * nodes.count);
    for (int i = 0; i < nodes.count; ++i) {
        uu.segment<3>(Eigen::Index{3} * i) = shift;
    }

    const FaceAxes axes = GENERATE(FaceAxes::Global, FaceAxes::NormalTangent);
    SolidData data = baseData(kind);
    data.hasFaces = true;
    data.faces[0].springAxes = axes;
    data.faces[0].spring = Eigen::Vector3d(100.0, 20.0, axes == FaceAxes::Global ? 7.0 : 0.0);
    const Local sprung = computeElement(nodes, data);
    const Eigen::MatrixXd ks = sprung.matrix - bare.matrix;
    CHECK((ks - ks.transpose()).cwiseAbs().maxCoeff() < 1e-12 * ks.cwiseAbs().maxCoeff());

    // A uniform shift: total force k A u (normal z: kn on w, kt on u and v).
    const Eigen::Vector3d k = axes == FaceAxes::Global ? Eigen::Vector3d(100.0, 20.0, 7.0)
                                                       : Eigen::Vector3d(20.0, 20.0, 100.0);
    const auto forces = fem::core::faceSpringForces(nodes, data, u);
    Eigen::Vector3d total = Eigen::Vector3d::Zero();
    for (int i = 0; i < nodes.count; ++i) {
        const auto ii = static_cast<std::size_t>(i);
        total += forces[ii];
        // The same as the matrix.
        CHECK((forces[ii] - (ks * uu).segment<3>(Eigen::Index{3} * i)).norm() < 1e-12);
    }
    CHECK((total - area * k.cwiseProduct(shift)).norm() < 1e-12 * total.norm());
    CHECK(forces[static_cast<std::size_t>(nodes.count - 1)].norm() == 0.0); // off the face

    // Without springs: zero.
    const auto none = fem::core::faceSpringForces(nodes, baseData(kind), u);
    for (const auto& f : none) {
        CHECK(f.norm() == 0.0);
    }
}

TEST_CASE("solid element: stresses at the corners and the centroid", "[solid][element]")
{
    const Kind kind = GENERATE(Kind::Tet4, Kind::Wedge6, Kind::Pyramid5, Kind::Hex8Standard,
                               Kind::Hex8Incompatible);
    CAPTURE(static_cast<int>(kind));
    const ElementNodes nodes = makeNodes(typeOf(kind), distortedShape(kind));
    const SolidData data = baseData(kind);
    Eigen::Matrix3d a;
    a << 1e-3, 2e-4, -1e-4, 3e-4, -5e-4, 2e-4, 0.0, 4e-4, 2e-3;
    const Eigen::VectorXd u = linearField(nodes, Eigen::Vector3d(1.0, 2.0, 3.0), a);
    const auto result = checked(fem::test::solidResultOf(nodes, data, split(u)));
    Eigen::Matrix<double, 6, 1> eps;
    eps << a(0, 0), a(1, 1), a(2, 2), a(0, 1) + a(1, 0), a(1, 2) + a(2, 1), a(2, 0) + a(0, 2);
    const Eigen::Matrix<double, 6, 1> sigma =
        fem::core::elasticity3d(data.youngsModulus, data.poissonsRatio) * eps;
    const double scale = sigma.cwiseAbs().maxCoeff();
    const auto check = [&](const SolidTensor& s) {
        CHECK_THAT(s.xx, WithinAbs(sigma(0), 1e-10 * scale));
        CHECK_THAT(s.yy, WithinAbs(sigma(1), 1e-10 * scale));
        CHECK_THAT(s.zz, WithinAbs(sigma(2), 1e-10 * scale));
        CHECK_THAT(s.xy, WithinAbs(sigma(3), 1e-10 * scale));
        CHECK_THAT(s.yz, WithinAbs(sigma(4), 1e-10 * scale));
        CHECK_THAT(s.zx, WithinAbs(sigma(5), 1e-10 * scale));
    };
    check(result.centroidStress);
    REQUIRE(result.corners == nodes.count);
    for (std::size_t c = 0; c < result.corners; ++c) {
        check(result.stress[c]);
        CHECK_THAT(result.strain[c].zx, WithinAbs(eps(5), 1e-12));
    }

    // Hex8 standard: u = 1e-3 x y (eps_xx = 1e-3 y, gamma_xy = 1e-3 x)
    // extrapolates exactly to the corners.
    if (kind == Kind::Hex8Standard) {
        const ElementNodes cube = makeNodes(ElementType::Hex8, regularShape(kind));
        std::vector<Eigen::Vector3d> bilinear;
        for (int i = 0; i < 8; ++i) {
            const Eigen::Vector3d& x = cube.x[static_cast<std::size_t>(i)];
            bilinear.emplace_back(1e-3 * x.x() * x.y(), 0.0, 0.0);
        }
        const auto r = checked(fem::test::solidResultOf(cube, data, bilinear));
        for (std::size_t c = 0; c < 8; ++c) {
            CHECK_THAT(r.strain[c].xx, WithinAbs(1e-3 * cube.x[c].y(), 1e-14));
            CHECK_THAT(r.strain[c].xy, WithinAbs(1e-3 * cube.x[c].x(), 1e-14));
        }
        CHECK_THAT(r.centroidStress.xx,
                   WithinRel(0.5e-3 * data.youngsModulus * 0.7 / (1.3 * 0.4), 1e-12));
    }
}

TEST_CASE("incompatible Hex8: exact pure bending", "[solid][element][bending]")
{
    // A cantilever 10 x 1 x 1 of 4 rectangular elements, with the exact field
    // u = k x z, v = -nu k y z, w = -k/2 (x^2 + nu (z^2 - y^2)) on the face
    // x = 0 and the moment E k I as the consistent loads of sigma_xx = E k z
    // at x = L: every node exact.
    const double length = 10.0;
    const double e = 1000.0;
    const double nu = 0.3;
    const double kappa = 1e-3;
    constexpr int kSegments = 4;
    const auto exact = [&](const Eigen::Vector3d& x) {
        return Eigen::Vector3d(kappa * x.x() * x.z(), -nu * kappa * x.y() * x.z(),
                               -0.5 * kappa *
                                   (x.x() * x.x() + nu * (x.z() * x.z() - x.y() * x.y())));
    };
    std::vector<Eigen::Vector3d> x;
    for (int i = 0; i <= kSegments; ++i) {
        const double xi = length * i / kSegments;
        x.emplace_back(xi, -0.5, -0.5);
        x.emplace_back(xi, 0.5, -0.5);
        x.emplace_back(xi, 0.5, 0.5);
        x.emplace_back(xi, -0.5, 0.5);
    }
    const int n = static_cast<int>(x.size());
    SolidData data;
    data.youngsModulus = e;
    data.poissonsRatio = nu;
    const std::vector<SolidData> all = {data};
    const SolidElement element(all);
    const Eigen::Index size = Eigen::Index{3} * n;
    Eigen::MatrixXd k = Eigen::MatrixXd::Zero(size, size);
    for (int s = 0; s < kSegments; ++s) {
        // Hex8 with xi along x, eta along z and zeta along -y (a positive
        // Jacobian): nodes 0..3 at y = 0.5, 4..7 at y = -0.5.
        const int a = 4 * s;
        const int b = 4 * (s + 1);
        const std::array<int, 8> map = {a + 1, b + 1, b + 2, a + 2, a, b, b + 3, a + 3};
        ElementNodes nodes;
        nodes.type = ElementType::Hex8;
        nodes.count = 8;
        for (std::size_t i = 0; i < 8; ++i) {
            nodes.x[i] = x[static_cast<std::size_t>(map[i])];
        }
        Eigen::MatrixXd ke = Eigen::MatrixXd::Zero(24, 24);
        Eigen::VectorXd fe = Eigen::VectorXd::Zero(24);
        REQUIRE(element.compute(nodes, 0, ke, fe).has_value());
        for (std::size_t i = 0; i < 8; ++i) {
            for (std::size_t j = 0; j < 8; ++j) {
                k.block<3, 3>(Eigen::Index{3} * map[i], Eigen::Index{3} * map[j]) += ke.block<3, 3>(
                    static_cast<Eigen::Index>(3 * i), static_cast<Eigen::Index>(3 * j));
            }
        }
    }
    // Consistent loads of sigma_xx = E k z on the end face (1 x 1): +-E k / 24
    // per node at z = +-0.5.
    Eigen::VectorXd f = Eigen::VectorXd::Zero(size);
    for (int i = n - 4; i < n; ++i) {
        f(Eigen::Index{3} * i) =
            e * kappa / 24.0 * (x[static_cast<std::size_t>(i)].z() > 0.0 ? 1.0 : -1.0);
    }
    Eigen::VectorXd ue(size);
    for (int i = 0; i < n; ++i) {
        ue.segment<3>(Eigen::Index{3} * i) = exact(x[static_cast<std::size_t>(i)]);
    }
    const int fixed = 12;
    const int free = 3 * n - fixed;
    const Eigen::VectorXd uf =
        k.bottomRightCorner(free, free)
            .ldlt()
            .solve(f.tail(free) - k.bottomLeftCorner(free, fixed) * ue.head(fixed));
    const double tip = std::abs(ue(3 * n - 1));
    CHECK((uf - ue.tail(free)).cwiseAbs().maxCoeff() < 1e-8 * tip);
    CHECK_THAT(uf(free - 1), WithinRel(ue(3 * n - 1), 1e-8));
}
