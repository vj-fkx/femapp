// Feature 032, T02 (NFR-032-02): the axial frequencies of a fixed-free bar
// of 2D and 3D elements against w_n = (2n - 1) pi / (2 L) sqrt(E / rho).

#include "detail/static_stages.hpp"
#include "solid_models.hpp"
#include "unit_meshes.hpp"

#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>

#include <Eigen/Cholesky>
#include <Eigen/Core>
#include <Eigen/Eigenvalues>
#include <array>
#include <cmath>
#include <cstddef>
#include <map>
#include <memory>
#include <numbers>
#include <string>
#include <utility>
#include <vector>

using fem::core::DofType;
using fem::core::ElementType;
using fem::core::ExternalId;
using fem::core::MassKind;
using fem::core::Model;
using fem::core::detail::StaticProblem;
using fem::core::test::checked;

namespace {

constexpr double kE = 210e3;
constexpr double kDensity = 7.85e-9;
constexpr double kLength = 200.0;
constexpr double kSide = 20.0; // the shear modes of the section are far above
constexpr std::size_t kModes = 3;
constexpr std::size_t kMeshes = 3;

using Errors = std::array<std::array<double, kModes>, kMeshes>;

// n cells along the bar (six tetrahedra each) and `across` in each direction
// of the section; nu = 0 and only the axial displacement free, so that the
// exact solution is the bar's.
Model barModel(ElementType type, int n, int across)
{
    const auto& info = fem::core::elementTypeInfo(type);
    const ElementType linear = fem::core::test::linearOf(type);
    std::map<std::array<long long, 3>, ExternalId> ids;
    fem::core::MeshBuilder builder;
    std::vector<std::vector<ExternalId>> connectivity;
    std::vector<ExternalId> all;
    std::vector<ExternalId> fixed;
    fem::core::ShapeValues shape;
    const int layers = info.dimension == 3 ? across : 1;
    for (int cell = 0; cell < n * across * layers; ++cell) {
        const int row = cell / n;
        const int layer = row / across;
        const Eigen::Vector3d origin(cell % n, row % across, layer);
        for (const auto& corners : fem::core::test::linearCells(linear, 1)) {
            std::vector<ExternalId> nodes;
            for (const auto& xi : fem::core::referenceNodeCoordinates(type)) {
                fem::core::evaluateShape(linear, xi, shape);
                Eigen::Vector3d s = origin;
                for (std::size_t c = 0; c < corners.size(); ++c) {
                    s += shape.n.at(c) * corners[c];
                }
                const std::array<long long, 3> key = {std::llround(2.0 * s.x()),
                                                      std::llround(2.0 * s.y()),
                                                      std::llround(2.0 * s.z())};
                const auto [it, isNew] =
                    ids.try_emplace(key, static_cast<ExternalId>(ids.size()) + 1);
                if (isNew) {
                    const Eigen::Vector3d x(s.x() * kLength / n, s.y() * kSide / across,
                                            s.z() * kSide / across);
                    REQUIRE(builder.addNode(it->second, x).has_value());
                    all.push_back(it->second);
                    if (key[0] == 0) {
                        fixed.push_back(it->second);
                    }
                }
                nodes.push_back(it->second);
            }
            connectivity.push_back(nodes);
        }
    }
    // The builder takes every node before the first element.
    std::vector<fem::core::ElementHandle> elements;
    elements.reserve(connectivity.size());
    for (const auto& nodes : connectivity) {
        const auto id = static_cast<ExternalId>(elements.size()) + 1;
        elements.push_back(checked(builder.addElement(type, id, nodes)));
    }
    const bool plane = info.dimension == 2;
    REQUIRE(builder.addGroup(plane ? "plate" : "solid", info.dimension, elements));
    auto mesh = std::make_shared<const fem::core::Mesh>(checked(builder.build()));
    Model model = plane ? fem::core::test::planeModel(
                              std::move(mesh), fem::core::PlaneState::PlaneStress, kE, 0.0, kSide)
                        : fem::core::test::solidModel(std::move(mesh), kE, 0.0);
    model.materials.front().density = kDensity;
    fem::core::test::restrain(model, fixed, DofType::U);
    fem::core::test::restrain(model, all, DofType::V);
    if (!plane) {
        fem::core::test::restrain(model, all, DofType::W);
    }
    return model;
}

struct Matrices
{
    Eigen::MatrixXd stiffness; // the lower triangles
    Eigen::MatrixXd mass;
};

Matrices matricesOf(ElementType type, int n, int across, MassKind kind)
{
    const Model model = barModel(type, n, across);
    const auto problem = StaticProblem::prepare(model, {}, false);
    INFO((problem ? std::string() : problem.error().message));
    REQUIRE(problem.has_value());
    return {.stiffness = Eigen::MatrixXd(checked((*problem)->assemble()).matrix),
            .mass = Eigen::MatrixXd(checked((*problem)->assembleMass(kind)))};
}

// The relative error of the eigenvalue w^2 of the mode m = 0, 1, ...
double errorOf(double eigenvalue, std::size_t m)
{
    const double k = (2.0 * static_cast<double>(m) + 1.0) * std::numbers::pi / (2.0 * kLength);
    return (eigenvalue / (k * k * kE / kDensity)) - 1.0;
}

// The errors of the first modes on 4, 8 and 16 cells, one across.
Errors errorsOf(ElementType type, MassKind kind)
{
    Errors errors{};
    int n = 4;
    for (auto& ofMesh : errors) {
        const Matrices a = matricesOf(type, n, 1, kind);
        const Eigen::GeneralizedSelfAdjointEigenSolver<Eigen::MatrixXd> eigen(
            a.stiffness, a.mass, Eigen::EigenvaluesOnly);
        REQUIRE(eigen.info() == Eigen::Success);
        for (std::size_t m = 0; m < kModes; ++m) {
            ofMesh.at(m) = errorOf(eigen.eigenvalues()(static_cast<Eigen::Index>(m)), m);
        }
        n *= 2;
    }
    return errors;
}

// The error of the first mode, by inverse iteration.
double firstError(const Matrices& a)
{
    const Eigen::LLT<Eigen::MatrixXd> factor(a.stiffness);
    REQUIRE(factor.info() == Eigen::Success);
    const auto mass = a.mass.selfadjointView<Eigen::Lower>();
    Eigen::VectorXd v = Eigen::VectorXd::Ones(a.mass.rows());
    double eigenvalue = 0.0;
    for (int i = 0; i < 12; ++i) {
        const Eigen::VectorXd load = mass * v;
        const Eigen::VectorXd u = factor.solve(load);
        const Eigen::VectorXd inertia = mass * u;
        eigenvalue = u.dot(load) / u.dot(inertia);
        v = u / u.norm();
    }
    return errorOf(eigenvalue, 0);
}

double rateOf(double coarse, double fine)
{
    return std::log2(std::abs(coarse / fine));
}

} // namespace

TEST_CASE("NFR-032-02: the consistent mass gives the axial frequencies from above, at order 2p",
          "[core][mass]")
{
    const ElementType type = GENERATE(ElementType::Quad4, ElementType::Quad8, ElementType::Hex8,
                                      ElementType::Hex20, ElementType::Tet10);
    const auto& info = fem::core::elementTypeInfo(type);
    const double order = info.nodeCount > info.vertexCount ? 4.0 : 2.0;
    const Errors errors = errorsOf(type, MassKind::Consistent);
    for (std::size_t m = 0; m < kModes; ++m) {
        const double rate = rateOf(errors[1].at(m), errors[2].at(m));
        INFO(info.name << " mode " << m + 1 << ": " << errors[0].at(m) << ", " << errors[1].at(m)
                       << ", " << errors[2].at(m) << ", rate " << rate);
        CHECK(errors[2].at(m) > 0.0);
        CHECK(errors[1].at(m) > errors[2].at(m));
        CHECK(errors[0].at(m) > errors[1].at(m));
        CHECK(std::abs(rate - order) < 0.2);
    }
}

// The HRZ mass converges from below at order 2, also for the quadratic
// elements (Quad9 at order 4: its masses are those of the Simpson rule). The
// section is refined too: the lumped inertia forces of a quadratic element
// are not spread over the section as the consistent ones, which leaves an
// error of about (k H)^2 / 40 (Quad8) with one element across the side H.
TEST_CASE("NFR-032-02: the lumped mass gives the axial frequencies from below, at order 2",
          "[core][mass]")
{
    const ElementType type = GENERATE(ElementType::Quad4, ElementType::Quad8, ElementType::Quad9,
                                      ElementType::Hex8, ElementType::Hex20, ElementType::Tet10);
    std::array<double, kMeshes> errors{};
    int across = 1;
    for (double& error : errors) {
        error = firstError(matricesOf(type, 2 * across, across, MassKind::Lumped));
        across *= 2;
    }
    const double rate = rateOf(errors[1], errors[2]);
    INFO(fem::core::elementTypeInfo(type).name << ": " << errors[0] << ", " << errors[1] << ", "
                                               << errors[2] << ", rate " << rate);
    CHECK(errors[2] < 0.0);
    CHECK(errors[1] < errors[2]);
    CHECK(errors[0] < errors[1]);
    CHECK(std::abs(rate - (type == ElementType::Quad9 ? 4.0 : 2.0)) < 0.1);
}
