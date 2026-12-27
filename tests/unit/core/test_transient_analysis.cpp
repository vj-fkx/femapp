// Feature 034, T02: the transient analysis (REQ-034-01 to 13, NFR-034-02, 04).

#include "beam_models.hpp"
#include "detail/modal_step.hpp"
#include "detail/static_stages.hpp"
#include "detail/vibration.hpp"
#include "plane_models.hpp"
#include "solid_models.hpp"

#include <fem/core/mesh_builder.hpp>
#include <fem/core/transient_analysis.hpp>

#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>

#include <Eigen/Core>
#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstddef>
#include <functional>
#include <limits>
#include <memory>
#include <numbers>
#include <optional>
#include <string>
#include <utility>
#include <vector>

using fem::core::BeamForces;
using fem::core::Damping;
using fem::core::DofType;
using fem::core::ElementIds;
using fem::core::ElementKind;
using fem::core::ElementType;
using fem::core::ExternalId;
using fem::core::GroundMotion;
using fem::core::InitialState;
using fem::core::LoadPart;
using fem::core::MassKind;
using fem::core::Model;
using fem::core::NodeIds;
using fem::core::RunProgress;
using fem::core::RunStage;
using fem::core::runTransient;
using fem::core::SolverKind;
using fem::core::StaticResult;
using fem::core::TimeFunction;
using fem::core::TimeIntegration;
using fem::core::TransientOptions;
using fem::core::TransientResult;
using fem::core::detail::StaticProblem;
using fem::core::test::beamModel;
using fem::core::test::checked;
using fem::core::test::fixAll;
using fem::core::test::kArea;
using fem::core::test::kE;
using fem::core::test::near;
using fem::core::test::restrain;
using fem::core::test::solve;
using fem::core::test::TrussSpec;
using Kind = TimeFunction::Kind;
using Vec = Eigen::Vector3d;

namespace {

constexpr double kPi = std::numbers::pi;
constexpr double kDensity = 7850.0;

TransientResult solved(const Model& model, const std::vector<LoadPart>& parts,
                       const TransientOptions& options)
{
    auto result = runTransient(model, parts, options);
    if (!result) {
        INFO(result.error().message);
        REQUIRE(result.has_value());
    }
    return std::move(*result);
}

std::string failure(const Model& model, const std::vector<LoadPart>& parts,
                    const TransientOptions& options)
{
    const auto result = runTransient(model, parts, options);
    REQUIRE_FALSE(result.has_value());
    CHECK_FALSE(result.error().cancelled);
    return result.error().message;
}

bool has(const std::string& text, const std::string& part)
{
    INFO(text);
    CHECK(text.find(part) != std::string::npos);
    return text.find(part) != std::string::npos;
}

TimeFunction table(const std::vector<std::pair<double, double>>& points)
{
    TimeFunction function{.kind = Kind::Table};
    for (const auto& [time, value] : points) {
        function.points.emplace_back(time, value);
    }
    return function;
}

// A point mass at node 2 on a bar without mass along x: k = E A / L.
constexpr double kStiffness = kE * kArea / 2.0;

Model oscillator(double period)
{
    TrussSpec spec;
    spec.nodes = {Vec::Zero(), Vec(2.0, 0.0, 0.0)};
    spec.bars = {{0, 1}};
    Model model = beamModel(spec, ElementKind::Truss2D);
    model.materials[0].density = 0.0;
    const double omega = 2.0 * kPi / period;
    model.nodalMasses.push_back(
        {.nodes = NodeIds{{2}}, .mass = kStiffness / (omega * omega), .inertia = Vec::Zero()});
    restrain(model, {1}, {DofType::U, DofType::V});
    restrain(model, {2}, {DofType::V});
    return model;
}

LoadPart force(const Model& model, ExternalId node, const Vec& value, TimeFunction function)
{
    LoadPart part{.loads = model, .function = std::move(function)};
    part.loads.nodalForces.push_back({.nodes = NodeIds{{node}}, .force = value});
    return part;
}

// A line of n bars along x.
Model line(int n, ElementKind kind, double length)
{
    TrussSpec spec;
    for (int i = 0; i <= n; ++i) {
        spec.nodes.emplace_back(length * i / n, 0.0, 0.0);
    }
    for (int i = 0; i < n; ++i) {
        spec.bars.push_back({i, i + 1});
    }
    return beamModel(spec, kind);
}

Model brickModel(int nx, int ny, int nz, const Vec& size, bool held)
{
    const auto box = fem::core::test::brick(nx, ny, nz, size.x(), size.y(), size.z());
    Model model = fem::core::test::solidModel(fem::core::test::buildMesh(box.mesh), 2.1e11, 0.3);
    model.materials[0].density = kDensity;
    model.materials[0].thermalExpansion = 1.2e-5;
    if (held) {
        for (const DofType dof : {DofType::U, DofType::V, DofType::W}) {
            restrain(model, box.sideNodes(5), dof);
        }
    }
    return model;
}

double largest(const std::vector<Vec>& values)
{
    double top = 0.0;
    for (const Vec& v : values) {
        top = std::max(top, v.norm());
    }
    return top;
}

double difference(const std::vector<Vec>& a, const std::vector<Vec>& b)
{
    REQUIRE(a.size() == b.size());
    double top = 0.0;
    for (std::size_t i = 0; i < a.size(); ++i) {
        top = std::max(top, (a[i] - b[i]).norm());
    }
    return top;
}

Vec sumOf(const std::vector<Vec>& values)
{
    Vec sum = Vec::Zero();
    for (const Vec& v : values) {
        sum += v;
    }
    return sum;
}

Eigen::Matrix<double, 6, 1> numbersOf(const BeamForces& f)
{
    return {f.n, f.vy, f.vz, f.t, f.my, f.mz};
}

// Everything of a state against a static result.
void checkState(const StaticResult& a, const StaticResult& b, double tolerance)
{
    REQUIRE(a.mesh != nullptr);
    CHECK(difference(a.displacements, b.displacements) <= tolerance * largest(b.displacements));
    CHECK(difference(a.rotations, b.rotations) <= tolerance * largest(b.rotations));
    CHECK(difference(a.reactions, b.reactions) <= tolerance * largest(b.reactions));
    CHECK(difference(a.reactionMoments, b.reactionMoments) <=
          tolerance * largest(b.reactionMoments));
    CHECK(difference(a.springForces, b.springForces) <= tolerance * largest(b.springForces));
    CHECK(difference(a.springMoments, b.springMoments) <= tolerance * largest(b.springMoments));
    CHECK((a.appliedForce - b.appliedForce).norm() <= tolerance * b.appliedForce.norm());
    const auto bimoment = [](const StaticResult& r) {
        return Eigen::Map<const Eigen::VectorXd>(
            r.reactionBimoments.data(), static_cast<Eigen::Index>(r.reactionBimoments.size()));
    };
    REQUIRE(a.reactionBimoments.size() == b.reactionBimoments.size());
    CHECK((bimoment(a) - bimoment(b)).norm() <= tolerance * bimoment(b).norm());
    // An instant of a model without bars leaves out the places of the beams.
    const bool bars = std::ranges::any_of(b.axialForce, [](double n) { return !std::isnan(n); });
    REQUIRE(a.beams.size() == (bars ? b.beams.size() : 0U));
    REQUIRE(a.axialForce.size() == b.axialForce.size());
    double forces = 0.0;
    double scale = 0.0;
    double moved = 0.0;
    double movement = 0.0;
    for (std::size_t e = 0; e < b.beams.size(); ++e) {
        CHECK(std::isnan(a.axialForce[e]) == std::isnan(b.axialForce[e]));
        if (!std::isnan(b.axialForce[e])) {
            forces = std::max(forces, std::abs(a.axialForce[e] - b.axialForce[e]));
            scale = std::max(scale, std::abs(b.axialForce[e]));
        }
        if (!bars) {
            CHECK_FALSE(b.beams[e].has_value());
            continue;
        }
        REQUIRE(a.beams[e].has_value() == b.beams[e].has_value());
        if (!a.beams[e] || !b.beams[e]) {
            continue;
        }
        const auto& p0 = fem::core::test::beamOf(a, e);
        const auto& q0 = fem::core::test::beamOf(b, e);
        for (const double part : {0.0, 0.21, 0.5, 0.83, 1.0}) {
            const auto p = p0.at(part * p0.length());
            const auto q = q0.at(part * q0.length());
            forces = std::max(forces, (numbersOf(p.forces) - numbersOf(q.forces)).norm());
            scale = std::max(scale, numbersOf(q.forces).norm());
            moved = std::max(moved, (p.displacement - q.displacement).norm());
            movement = std::max(movement, q.displacement.norm());
        }
    }
    CHECK(forces <= tolerance * scale);
    CHECK(moved <= tolerance * movement);
    REQUIRE(a.planes.stress.size() == b.planes.stress.size());
    REQUIRE(a.solids.stress.size() == b.solids.stress.size());
    CHECK(a.planeGroup == b.planeGroup);
    CHECK(a.solidGroup == b.solidGroup);
    double stress = 0.0;
    double top = 0.0;
    for (std::size_t i = 0; i < b.planes.stress.size(); ++i) {
        const auto& p = a.planes.stress[i];
        const auto& q = b.planes.stress[i];
        stress = std::max({stress, std::abs(p.xx - q.xx), std::abs(p.yy - q.yy),
                           std::abs(p.xy - q.xy), std::abs(p.zz - q.zz)});
        top = std::max({top, std::abs(q.xx), std::abs(q.yy), std::abs(q.xy)});
    }
    for (std::size_t i = 0; i < b.solids.stress.size(); ++i) {
        const Eigen::Matrix3d q = fem::core::test::matrixOf(b.solids.stress[i]);
        stress = std::max(
            stress, (fem::core::test::matrixOf(a.solids.stress[i]) - q).cwiseAbs().maxCoeff());
        top = std::max(top, q.cwiseAbs().maxCoeff());
    }
    CHECK(stress <= tolerance * top);
}

// A frame with every kind of bar: a straight beam, one with warping, an arc
// and an isoparametric curve, and a tie; every kind of load on them.
struct Case
{
    Model structure;
    std::vector<Model> loads;
};

Case frameCase()
{
    fem::core::MeshBuilder builder;
    const std::vector<Vec> nodes = {Vec(0, 0, 0),       Vec(0, 0, 2),     Vec(2, 0, 2),
                                    Vec(2.7, 0.0, 1.7), Vec(3.0, 0.0, 1), Vec(3.2, 0.3, 0.5),
                                    Vec(3.2, 0.7, 0),   Vec(2, 1.5, 0)};
    for (std::size_t i = 0; i < nodes.size(); ++i) {
        (void)checked(builder.addNode(static_cast<ExternalId>(i) + 1, nodes[i]));
    }
    const auto add = [&](ElementType type, ExternalId id, const std::vector<ExternalId>& ids) {
        (void)checked(builder.addElement(type, id, ids));
    };
    add(ElementType::Line2, 1, {1, 2});
    add(ElementType::Line2, 2, {2, 3});
    add(ElementType::Line3, 3, {3, 5, 4});
    add(ElementType::Line3, 4, {5, 7, 6});
    add(ElementType::Line2, 5, {3, 8});
    Case out;
    Model& model = out.structure;
    model.mesh = std::make_shared<const fem::core::Mesh>(checked(builder.build()));
    model.materials.push_back(fem::core::test::steel());
    model.sections.push_back(fem::core::test::genericSection());
    model.sections[0].warpingConstant = 1e-7;
    using fem::core::Assignment;
    const auto assign = [&](ExternalId element, ElementKind kind, bool warping,
                            fem::core::CurvedFormulation curved) {
        model.assignments.push_back({.elements = ElementIds{{element}},
                                     .kind = kind,
                                     .material = "Steel",
                                     .section = "S",
                                     .warping = warping,
                                     .curved = curved});
    };
    assign(1, ElementKind::Beam3D, false, fem::core::CurvedFormulation::Arc);
    assign(2, ElementKind::Beam3D, true, fem::core::CurvedFormulation::Arc);
    assign(3, ElementKind::Beam3D, false, fem::core::CurvedFormulation::Arc);
    assign(4, ElementKind::Beam3D, false, fem::core::CurvedFormulation::Isoparametric);
    assign(5, ElementKind::Truss3D, false, fem::core::CurvedFormulation::Arc);
    fixAll(model, {1, 7}, ElementKind::Beam3D);
    restrain(model, {8}, {DofType::U, DofType::V, DofType::W});
    model.restraints[1].value = 0.002; // the node 1 along y, and the node 7
    model.nodalSprings.push_back({.nodes = NodeIds{{3}}, .translational = Vec(0, 2e5, 1e5)});
    model.nodalMasses.push_back(
        {.nodes = NodeIds{{2}}, .mass = 50.0, .inertia = Vec(1.0, 1.0, 1.0)});

    Model first = model; // gravity and span loads
    first.gravity = Vec(0, 0, -9.81);
    first.distributedLoads.push_back({.elements = ElementIds{{1, 2, 3, 4}},
                                      .axes = fem::core::Axes::Local,
                                      .startValue = Vec(100, -4000, 1500),
                                      .endValue = Vec(0, 2000, 500),
                                      .startTorque = 50.0,
                                      .endTorque = 20.0});
    first.concentratedLoads.push_back({.elements = ElementIds{{2, 4}},
                                       .force = Vec(500, 800, -3000),
                                       .moment = Vec(100, 0, 0),
                                       .at = {.value = 0.3}});
    Model second = model; // forces, temperatures and strains
    second.nodalForces.push_back(
        {.nodes = NodeIds{{3}}, .force = Vec(5e3, 2e3, -1e3), .moment = Vec(0, 300, 100)});
    second.temperatureChanges.push_back({.elements = ElementIds{{1, 2, 5}}, .deltaT = 20.0});
    second.initialStrains.push_back({.elements = ElementIds{{3, 4}}, .strain = 1e-5});
    second.temperatureGradients.push_back(
        {.elements = ElementIds{{1, 2, 3, 4}}, .alongY = 10.0, .alongZ = -30.0});
    second.distributedLoads.push_back({.elements = ElementIds{{1, 2, 3, 4}},
                                       .startValue = Vec(0, 900, 0),
                                       .endValue = Vec(0, 900, 0)});
    out.loads = {first, second};
    return out;
}

Case planeCase()
{
    const auto grid = fem::core::test::rectangle(6, 3, 1.2, 0.5);
    Case out;
    Model& model = out.structure;
    model = fem::core::test::planeModel(fem::core::test::buildMesh(grid.mesh),
                                        fem::core::PlaneState::PlaneStress, 2.1e11, 0.3, 0.02);
    model.materials[0].density = kDensity;
    model.materials[0].thermalExpansion = 1.2e-5;
    restrain(model, grid.borderNodes(3), DofType::U);
    restrain(model, grid.borderNodes(3), DofType::V, 1e-4);
    model.edgeSprings.push_back({.sides = grid.border(0),
                                 .axes = fem::core::EdgeAxes::Global,
                                 .stiffness = Eigen::Vector2d(1e6, 5e7)});
    const auto traction = [&](fem::core::EdgeAxes axes, const Eigen::Vector2d& value) {
        const auto sides = grid.border(2);
        const std::vector<Eigen::Vector2d> values(sides.size(), value);
        return fem::core::EdgeLoad{.sides = sides, .axes = axes, .start = values, .end = values};
    };
    Model first = model;
    first.gravity = Vec(0, -9.81, 0);
    first.edgeLoads.push_back(
        traction(fem::core::EdgeAxes::NormalTangent, Eigen::Vector2d(-2e6, 1e5)));
    Model second = model;
    // The same sides in other axes: they have to be brought together.
    second.edgeLoads.push_back(traction(fem::core::EdgeAxes::Global, Eigen::Vector2d(3e5, -1e6)));
    second.temperatureChanges.push_back({.elements = fem::core::GroupRef{"plate"}, .deltaT = 5.0});
    second.planeInitialStrains.push_back(
        {.elements = ElementIds{{1, 2}}, .strain = {.xx = 1e-5, .yy = -2e-5, .xy = 3e-5}});
    out.loads = {first, second};
    return out;
}

Case solidCase()
{
    const auto box = fem::core::test::brick(3, 2, 2, 0.6, 0.3, 0.3);
    Case out;
    out.structure = brickModel(3, 2, 2, Vec(0.6, 0.3, 0.3), true);
    Model& model = out.structure;
    model.faceSprings.push_back({.faces = box.side(0),
                                 .axes = fem::core::FaceAxes::Global,
                                 .stiffness = Vec(1e8, 1e8, 1e9)});
    Model first = model;
    first.gravity = Vec(0, 0, -9.81);
    first.faceLoads.push_back({.faces = box.side(1), .value = Vec(3e6, 0, 0)});
    Model second = model;
    second.faceLoads.push_back({.faces = box.side(3),
                                .kind = fem::core::FaceLoad::Kind::Traction,
                                .value = Vec(1e6, 2e6, 0)});
    second.temperatureChanges.push_back({.elements = fem::core::GroupRef{"solid"}, .deltaT = 8.0});
    second.solidInitialStrains.push_back(
        {.elements = ElementIds{{1, 5}}, .strain = {.xx = 1e-5, .yz = 2e-5}});
    out.loads = {first, second};
    return out;
}

Case anyCase(int which)
{
    return which == 0 ? frameCase() : (which == 1 ? planeCase() : solidCase());
}

// The structure under a times the first loads and b times the second, by the
// superposition of three static analyses: independent of the combination of
// the loads in the code under test.
Model both(const Case& c, double a, double b)
{
    Model model = c.loads[0];
    const Model& second = c.loads[1];
    REQUIRE(a == 1.0);
    // The second loads times b, one by one.
    for (auto f : second.nodalForces) {
        f.force *= b;
        f.moment *= b;
        model.nodalForces.push_back(f);
    }
    for (auto t : second.temperatureChanges) {
        t.deltaT *= b;
        model.temperatureChanges.push_back(t);
    }
    for (auto s : second.initialStrains) {
        s.strain *= b;
        model.initialStrains.push_back(s);
    }
    for (auto g : second.temperatureGradients) {
        g.alongY *= b;
        g.alongZ *= b;
        model.temperatureGradients.push_back(g);
    }
    for (auto d : second.distributedLoads) {
        d.startValue *= b;
        d.endValue *= b;
        model.distributedLoads.push_back(d);
    }
    for (auto e : second.edgeLoads) {
        for (auto* values : {&e.start, &e.end}) {
            for (Eigen::Vector2d& v : *values) {
                v *= b;
            }
        }
        model.edgeLoads.push_back(e);
    }
    for (auto s : second.planeInitialStrains) {
        s.strain = {.xx = b * s.strain.xx, .yy = b * s.strain.yy, .xy = b * s.strain.xy};
        model.planeInitialStrains.push_back(s);
    }
    for (auto f : second.faceLoads) {
        f.value *= b;
        model.faceLoads.push_back(f);
    }
    for (auto s : second.solidInitialStrains) {
        s.strain = {.xx = b * s.strain.xx, .yz = b * s.strain.yz};
        model.solidInitialStrains.push_back(s);
    }
    return model;
}

// The prepared problem of a model, to look at its matrices from the tests.
struct Matrices
{
    explicit Matrices(const Model& model, MassKind kind = MassKind::Consistent)
        : bare(fem::core::detail::unloaded(model))
        , problem(std::move(*StaticProblem::prepare(bare, {}, false)))
        , kindOfMass(kind)
    {}

    [[nodiscard]] Eigen::VectorXd values(const std::vector<Vec>& perNode) const
    {
        const auto& dofs = problem->dofs();
        Eigen::VectorXd out = Eigen::VectorXd::Zero(dofs.size());
        for (fem::core::DofIndex d = 0; d < dofs.size(); ++d) {
            if (dofs.typeOf(d) <= DofType::W) {
                out[d] = perNode[static_cast<std::size_t>(dofs.nodeOf(d))]
                                [static_cast<Eigen::Index>(dofs.typeOf(d))];
            }
        }
        return out;
    }
    [[nodiscard]] Eigen::VectorXd mass(const Eigen::VectorXd& v) const
    {
        return checked(problem->massTimes(kindOfMass, v)).col(0);
    }
    // The resultant of M v.
    [[nodiscard]] Vec resultant(const std::vector<Vec>& perNode) const
    {
        const Eigen::VectorXd f = mass(values(perNode));
        return fem::core::detail::translations(problem->dofs()).transpose() * f;
    }
    [[nodiscard]] double strainEnergy(const std::vector<Vec>& u) const
    {
        const auto energies = checked(fem::core::elementEnergies(problem->mesh(), problem->dofs(),
                                                                 problem->sets(), values(u)));
        double sum = 0.0;
        for (const double e : energies) {
            sum += e;
        }
        return sum / 2.0;
    }

    Model bare;
    std::unique_ptr<StaticProblem> problem;
    MassKind kindOfMass;
};

double atNode2(const std::vector<Vec>& values)
{
    return values.at(1).x();
}

const std::array<TimeIntegration, 2> kBoth = {TimeIntegration::Newmark, TimeIntegration::Modal};

} // namespace

TEST_CASE("REQ-034-03: one modal step is exact for a linear load", "[core][transient]")
{
    // Against 20 000 steps of Runge-Kutta of the fourth order; the two short
    // steps against the first terms of the series.
    struct Data
    {
        double w;
        double c;
        double t;
    };
    const std::vector<Data> cases = {
        {.w = 7.0, .c = 0.0, .t = 0.4},     {.w = 7.0, .c = 1.4, .t = 0.4},
        {.w = 0.3, .c = 0.01, .t = 0.4},    {.w = 7.0, .c = 14.0, .t = 0.4},
        {.w = 7.0, .c = 14.0001, .t = 0.4}, {.w = 7.0, .c = 13.9999, .t = 0.4},
        {.w = 7.0, .c = 60.0, .t = 0.4},    {.w = 0.01, .c = 60.0, .t = 0.4},
        {.w = 0.0, .c = 0.0, .t = 0.4},     {.w = 0.0, .c = 5.0, .t = 0.4},
        {.w = 0.0, .c = 0.1, .t = 0.4},     {.w = 25.0, .c = 1.0, .t = 0.9},
        {.w = 25.0, .c = 70.0, .t = 0.9},   {.w = 25.0, .c = 80.0, .t = 0.9}};
    for (const Data& d : cases) {
        INFO("w " << d.w << ", c " << d.c << ", t " << d.t);
        const double p0 = 3.0;
        const double p1 = -2.0;
        const std::array<double, 2> start = {0.7, -1.3};
        using State = Eigen::Vector2d;
        const auto rate = [&](double t, const State& y) {
            return State(y[1], p0 + ((p1 - p0) * t / d.t) - d.c * y[1] - d.w * d.w * y[0]);
        };
        constexpr int kSteps = 20000;
        const double h = d.t / kSteps;
        State y(start[0], start[1]);
        for (int i = 0; i < kSteps; ++i) {
            const double t = i * h;
            const State k1 = rate(t, y);
            const State k2 = rate(t + h / 2, y + h / 2 * k1);
            const State k3 = rate(t + h / 2, y + h / 2 * k2);
            const State k4 = rate(t + h, y + h * k3);
            y += h / 6 * (k1 + 2 * k2 + 2 * k3 + k4);
        }
        const auto s = fem::core::detail::modalStep(d.w * d.w, d.c, d.t);
        CHECK(near(s.qq * start[0] + s.qv * start[1] + s.q0p * p0 + s.q1p * p1, y[0], 1e-10, 1.0));
        CHECK(near(s.vq * start[0] + s.vv * start[1] + s.v0p * p0 + s.v1p * p1, y[1], 1e-10, 1.0));
    }
    // t^2/3 and t^2/6 without losing digits, however short the step.
    for (const double w : {1e-6, 1e-3}) {
        const auto s = fem::core::detail::modalStep(w * w, 0.0, 1e-3);
        CHECK(near(s.q0p, 1e-6 / 3.0, 1e-11));
        CHECK(near(s.q1p, 1e-6 / 6.0, 1e-11));
        CHECK(near(1.0 - s.qq, 0.0, 1.0, 1e-11));
    }
    // A very stiff and overdamped one goes to the static answer.
    const auto stiff = fem::core::detail::modalStep(1e16, 1e13, 0.01);
    CHECK(near(stiff.q1p * 1e16, 1.0, 0.2));
    CHECK(std::abs(stiff.qq) <= 1.0);
    CHECK(near((stiff.q0p + stiff.q1p) * 1e16 + stiff.qq, 1.0, 1e-9));
}

TEST_CASE("REQ-034-01 to 04, NFR-034-01: one mass against its exact answers", "[core][transient]")
{
    const double period = 0.1;
    const double omega = 2.0 * kPi / period;
    const Model model = oscillator(period);
    const double load = 1e5;
    const double rest = load / kStiffness; // the static answer
    const auto method = GENERATE(TimeIntegration::Newmark, TimeIntegration::Modal);
    // Newmark: within 1%; the modes: exact where the load is linear in a step.
    const bool modal = method == TimeIntegration::Modal;
    TransientOptions options{.method = method, .duration = 0.35, .step = period / 200, .modes = 1};
    const auto follow = [&](const TransientResult& r, double tolerance, double scale,
                            const std::function<double(double)>& exact) {
        double error = 0.0;
        for (const auto& frame : r.frames) {
            error =
                std::max(error, std::abs(atNode2(frame.state.displacements) - exact(frame.time)));
        }
        INFO("error " << error / scale);
        CHECK(error <= tolerance * scale);
    };
    SECTION("a sudden load")
    {
        const auto r =
            solved(model, {force(model, 2, Vec(load, 0, 0), {.kind = Kind::Step})}, options);
        REQUIRE(r.frames.size() == 701);
        CHECK(r.frames.front().time == 0.0);
        CHECK(near(r.frames.back().time, 0.35, 1e-12));
        CHECK(r.steps == 700);
        follow(r, modal ? 1e-7 : 0.01, 2.0 * rest,
               [&](double t) { return rest * (1.0 - std::cos(omega * t)); });
        for (const auto& f : r.frames) {
            CHECK(near(atNode2(f.velocities), rest * omega * std::sin(omega * f.time),
                       modal ? 1e-6 : 0.01, rest * omega));
            CHECK(near(atNode2(f.accelerations), rest * omega * omega * std::cos(omega * f.time),
                       modal ? 1e-6 : 0.01, rest * omega * omega));
            // The bar pulls the support with its own force; nothing else.
            CHECK(near(f.state.reactions[0].x(), -kStiffness * atNode2(f.state.displacements), 1e-6,
                       load));
            CHECK(near(f.state.axialForce[0], kStiffness * atNode2(f.state.displacements), 1e-9,
                       load));
        }
        CHECK(near(r.peak.value, 2.0 * rest, 1e-3));
        CHECK(r.peak.node == 1);
        CHECK(r.peak.direction == 0);
        CHECK(near(std::fmod(r.peak.time, period), period / 2, 0.02));
    }
    SECTION("a harmonic load")
    {
        const double driven = 0.7 * omega;
        const auto r = solved(model,
                              {force(model, 2, Vec(load, 0, 0),
                                     {.kind = Kind::Harmonic, .frequency = driven / (2.0 * kPi)})},
                              options);
        const double ratio = driven / omega;
        const double amplitude = rest / (1.0 - ratio * ratio);
        follow(r, modal ? 1e-4 : 0.01, amplitude, [&](double t) {
            return amplitude * (std::sin(driven * t) - ratio * std::sin(omega * t));
        });
    }
    SECTION("damped, by each kind of damping")
    {
        const double zeta = 0.05;
        const int kind = GENERATE(0, 1, 2);
        if (kind == 0) {
            options.damping.alpha = 2.0 * zeta * omega;
        } else if (kind == 1) {
            options.damping.beta = 2.0 * zeta / omega;
        } else if (modal) {
            options.damping.ratio = zeta;
        } else {
            options.damping =
                checked(fem::core::rayleighFrom(1.0 / period, zeta, 3.0 / period, zeta));
        }
        const auto r =
            solved(model, {force(model, 2, Vec(load, 0, 0), {.kind = Kind::Step})}, options);
        const double wd = omega * std::sqrt(1.0 - zeta * zeta);
        follow(r, modal ? 1e-7 : 0.01, 2.0 * rest, [&](double t) {
            return rest * (1.0 - std::exp(-zeta * omega * t) *
                                     (std::cos(wd * t) + zeta * omega / wd * std::sin(wd * t)));
        });
    }
    SECTION("a shaken base")
    {
        options.ground =
            GroundMotion{.acceleration = Vec(3.0, 0, 0), .function = {.kind = Kind::Step}};
        const auto r = solved(model, {}, options);
        CHECK(r.groundMotion);
        const double top = 3.0 / (omega * omega);
        follow(r, modal ? 1e-7 : 0.01, 2.0 * top,
               [&](double t) { return -top * (1.0 - std::cos(omega * t)); });
        CHECK(largest(r.frames.back().state.reactions) > 0.0);
        CHECK(r.frames.back().state.appliedForce.norm() == 0.0);
    }
    SECTION("a free vibration from the equilibrium")
    {
        options.initial = InitialState::Equilibrium;
        const auto r = solved(
            model, {force(model, 2, Vec(load, 0, 0), table({{0.0, 1.0}, {0.0, 0.0}}))}, options);
        follow(r, modal ? 1e-7 : 0.01, rest, [&](double t) { return rest * std::cos(omega * t); });
    }
}

TEST_CASE("NFR-034-01: the error of Newmark falls with the square of the step", "[core][transient]")
{
    const double period = 0.1;
    const double omega = 2.0 * kPi / period;
    const Model model = oscillator(period);
    std::vector<double> errors;
    for (const int parts : {20, 40, 80, 160}) {
        const auto r = solved(model, {force(model, 2, Vec(1e5, 0, 0), {.kind = Kind::Step})},
                              {.duration = 0.2, .step = period / parts});
        double error = 0.0;
        for (const auto& f : r.frames) {
            const double exact = 1e5 / kStiffness * (1.0 - std::cos(omega * f.time));
            error = std::max(error, std::abs(atNode2(f.state.displacements) - exact));
        }
        errors.push_back(error);
    }
    for (std::size_t i = 1; i < errors.size(); ++i) {
        const double order = std::log2(errors[i - 1] / errors[i]);
        INFO("order " << order);
        CHECK(order >= 1.9);
        CHECK(order <= 2.1);
    }
}

TEST_CASE("NFR-034-02: the energy stays without damping nor load", "[core][transient]")
{
    const auto kind = GENERATE(MassKind::Consistent, MassKind::Lumped);
    const auto method = GENERATE(TimeIntegration::Newmark, TimeIntegration::Modal);
    const Model model = brickModel(4, 1, 1, Vec(1.0, 0.2, 0.2), true);
    LoadPart part{.loads = model, .function = table({{0.0, 1.0}, {0.0, 0.0}})};
    part.loads.nodalForces.push_back({.nodes = NodeIds{{5, 20}}, .force = Vec(1e4, 2e4, 3e4)});
    const auto r = solved(model, {part},
                          {.method = method,
                           .duration = 1.0,
                           .step = 1e-3,
                           .outputEvery = 10,
                           .initial = InitialState::Equilibrium,
                           .mass = kind,
                           .modes = 200});
    const Matrices m(model, kind);
    const double first = m.strainEnergy(r.frames.front().state.displacements);
    REQUIRE(first > 0.0);
    REQUIRE(r.steps == 1000);
    for (const auto& f : r.frames) {
        const Eigen::VectorXd v = m.values(f.velocities);
        const double energy = m.strainEnergy(f.state.displacements) + 0.5 * v.dot(m.mass(v));
        CHECK(near(energy, first, 1e-6));
    }
}

namespace {

// A brick on springs with a tie, and beside it a post on a foundation with a
// mass on its top (beams cannot join 3D elements before the feature 036).
std::pair<Model, ExternalId> solidsAndBars()
{
    auto box = fem::core::test::brick(3, 2, 1, 0.6, 0.4, 0.2);
    auto& mesh = box.mesh;
    const auto add = [&mesh](const Vec& x) {
        mesh.nodes.push_back(x);
        return static_cast<int>(mesh.nodes.size()) - 1;
    };
    const int anchor = add(Vec(1.0, 0.8, 1.0));
    const int base = add(Vec(2, 0, 0));
    mesh.lines.push_back({box.node(3, 2, 1), anchor});
    int last = base;
    for (int i = 1; i <= 3; ++i) {
        const int next = add(Vec(2.0, 0.0, 0.5 * i));
        mesh.lines.push_back({last, next});
        last = next;
    }
    Model model = fem::core::test::solidModel(fem::core::test::buildMesh(mesh), 2.1e11, 0.3);
    model.materials[0].density = kDensity;
    model.sections.push_back(fem::core::test::genericSection());
    model.assignments.push_back({.elements = ElementIds{{1}},
                                 .kind = ElementKind::Truss3D,
                                 .material = "Steel",
                                 .section = "S"});
    model.assignments.push_back({.elements = ElementIds{{2, 3, 4}},
                                 .kind = ElementKind::Beam3D,
                                 .material = "Steel",
                                 .section = "S"});
    model.foundations.push_back(
        {.elements = ElementIds{{2, 3}}, .translational = Vec(0.0, 2e6, 3e6)});
    model.nodalSprings.push_back(
        {.nodes = NodeIds{box.sideNodes(0)}, .translational = Vec(1e8, 2e8, 5e8)});
    model.nodalMasses.push_back({.nodes = NodeIds{{mesh.nodeId(last)}}, .mass = 40.0});
    for (const DofType dof : {DofType::U, DofType::V, DofType::W}) {
        restrain(model, box.sideNodes(5), dof);
    }
    restrain(model, {mesh.nodeId(anchor)}, {DofType::U, DofType::V, DofType::W});
    fixAll(model, {mesh.nodeId(base)}, ElementKind::Beam3D);
    return {model, mesh.nodeId(last)};
}

// A plate with a beam that stiffens its top and goes on, and a tie.
std::pair<Model, ExternalId> planesAndBars()
{
    auto grid = fem::core::test::rectangle(5, 2, 1.0, 0.4);
    auto& mesh = grid.mesh;
    for (int i = 0; i < 5; ++i) {
        mesh.lines.push_back({grid.node(i, 2), grid.node(i + 1, 2)});
    }
    mesh.nodes.emplace_back(1.3, 0.4, 0.0);
    mesh.nodes.emplace_back(0.6, 1.0, 0.0);
    const int tip = static_cast<int>(mesh.nodes.size()) - 2;
    mesh.lines.push_back({grid.node(5, 2), tip});
    mesh.lines.push_back({grid.node(5, 2), tip + 1});
    Model model = fem::core::test::planeModel(
        fem::core::test::buildMesh(mesh), fem::core::PlaneState::PlaneStress, 2.1e11, 0.3, 0.02);
    model.materials[0].density = kDensity;
    model.sections.push_back(fem::core::test::genericSection());
    model.assignments.push_back({.elements = ElementIds{{1, 2, 3, 4, 5, 6}},
                                 .kind = ElementKind::Beam2D,
                                 .material = "Steel",
                                 .section = "S"});
    model.assignments.push_back({.elements = ElementIds{{7}},
                                 .kind = ElementKind::Truss2D,
                                 .material = "Steel",
                                 .section = "S"});
    model.nodalSprings.push_back(
        {.nodes = NodeIds{{mesh.nodeId(grid.node(5, 0))}}, .translational = Vec(1e7, 1e8, 0)});
    model.nodalMasses.push_back({.nodes = NodeIds{{mesh.nodeId(tip)}}, .mass = 40.0});
    restrain(model, grid.borderNodes(3), DofType::U);
    restrain(model, grid.borderNodes(3), DofType::V);
    restrain(model, {mesh.nodeId(tip + 1)}, {DofType::U, DofType::V});
    return {model, mesh.nodeId(tip)};
}

} // namespace

TEST_CASE("REQ-034-01, 09, NFR-034-02: bars, 2D, 3D, springs and masses, by both methods",
          "[core][transient]")
{
    const bool solids = GENERATE(true, false);
    const auto [model, tip] = solids ? solidsAndBars() : planesAndBars();
    LoadPart push =
        force(model, tip, Vec(2e4, 1e4, 0), {.kind = Kind::HalfSine, .duration = 0.004});
    push.loads.gravity = Vec(0, -9.81, 0);
    TransientOptions options{.duration = 0.02,
                             .step = 1e-5,
                             .outputEvery = 50,
                             .damping = {.alpha = 5.0, .beta = 1e-6},
                             .modes = 200,
                             .ground =
                                 GroundMotion{.acceleration = Vec(5, 3, 0),
                                              .function = {.kind = Kind::Ramp, .duration = 0.01}}};
    const auto newmark = solved(model, {push}, options);
    options.method = TimeIntegration::Modal;
    const auto modal = solved(model, {push}, options);
    REQUIRE(newmark.frames.size() == 41);
    REQUIRE(modal.frames.size() == 41);
    CHECK(modal.modes < 200); // all of them
    double top = 0.0;
    double error = 0.0;
    double reactions = 0.0;
    double reactionError = 0.0;
    double axial = 0.0;
    double axialError = 0.0;
    for (std::size_t i = 0; i < 41; ++i) {
        const auto& a = newmark.frames[i].state;
        const auto& b = modal.frames[i].state;
        top = std::max(top, largest(b.displacements));
        error = std::max(error, difference(a.displacements, b.displacements));
        reactions = std::max(reactions, largest(b.reactions));
        reactionError = std::max(reactionError, difference(a.reactions, b.reactions));
        for (std::size_t e = 0; e < b.axialForce.size(); ++e) {
            if (!std::isnan(b.axialForce[e])) {
                axial = std::max(axial, std::abs(b.axialForce[e]));
                axialError = std::max(axialError, std::abs(a.axialForce[e] - b.axialForce[e]));
            }
        }
    }
    INFO("displacements " << error / top << ", reactions " << reactionError / reactions
                          << ", axial forces " << axialError / axial);
    CHECK(error <= 0.01 * top); // NFR-034-02
    CHECK(reactionError <= 0.01 * reactions);
    CHECK(axialError <= 0.01 * axial);
    CHECK(near(newmark.peak.value, modal.peak.value, 0.01));
    CHECK(newmark.peak.node == modal.peak.node);
    const auto& last = modal.frames.back().state;
    CHECK(largest(last.springForces) > 0.0);
    CHECK(last.solids.any() == solids);
    CHECK(last.planes.any() == !solids);
}

TEST_CASE("REQ-034-05, 07 to 09: an equilibrium is the static result, and stays",
          "[core][transient]")
{
    const Case c = anyCase(GENERATE(0, 1, 2));
    const auto method = GENERATE(TimeIntegration::Newmark, TimeIntegration::Modal);
    const StaticResult reference = solve(both(c, 1.0, 0.7));
    const std::vector<LoadPart> parts = {
        {.loads = c.loads[0], .function = {}},
        {.loads = c.loads[1], .function = table({{-1.0, 0.7}, {2.0, 0.7}})}};
    const auto r = solved(c.structure, parts,
                          {.method = method,
                           .duration = 0.01,
                           .step = 1e-4,
                           .outputEvery = 50,
                           .initial = InitialState::Equilibrium,
                           .modes = 5});
    REQUIRE(r.frames.size() == 3);
    for (const auto& frame : r.frames) {
        INFO("t = " << frame.time);
        checkState(frame.state, reference, 1e-6);
    }
    // Compared with a motion of the size of the model.
    CHECK(largest(r.frames.back().velocities) <= 1e-7);
}

TEST_CASE("REQ-034-01, 05, 09: a slow ramp ends at the static result", "[core][transient]")
{
    const Case c = anyCase(GENERATE(0, 1, 2));
    const auto method = GENERATE(TimeIntegration::Newmark, TimeIntegration::Modal);
    const StaticResult reference = solve(both(c, 1.0, 0.7));
    // Overdamped: what is left of the start dies out.
    const auto modes = checked(fem::core::runModal(c.structure, {.count = 1}));
    const double omega = 2.0 * kPi * modes.modes[0].frequency;
    const double period = 2.0 * kPi / omega;
    const std::vector<LoadPart> parts = {
        {.loads = c.loads[0], .function = {.kind = Kind::Ramp, .duration = 5.0 * period}},
        {.loads = c.loads[1],
         .function = table({{0.0, 0.0}, {3.0 * period, 1.2}, {6.0 * period, 0.7}})}};
    const auto r = solved(c.structure, parts,
                          {.method = method,
                           .duration = 12.0 * period,
                           .step = period / 50.0,
                           .outputEvery = 1000,
                           .damping = {.alpha = 1.2 * omega, .beta = 1.2 / omega},
                           .modes = 6});
    REQUIRE(r.frames.size() == 2);
    checkState(r.frames.back().state, reference, 1e-5);
}

TEST_CASE("REQ-034-09: a beam under a varying load has its diagrams at each instant",
          "[core][transient]")
{
    // At a third of a slow ramp: the diagrams are those of a third of the
    // load, but for the lag of the damping, alpha / w^2 = 5 ms of the 10 s.
    Model model = line(2, ElementKind::Beam2D, 6.0);
    fixAll(model, {1}, ElementKind::Beam2D);
    LoadPart part{.loads = model, .function = {.kind = Kind::Ramp, .duration = 30.0}};
    part.loads.distributedLoads.push_back({.elements = ElementIds{{1, 2}},
                                           .startValue = Vec(0, -1e4, 0),
                                           .endValue = Vec(0, -1e4, 0)});
    const auto r =
        solved(model, {part},
               {.duration = 10.0, .step = 0.01, .outputEvery = 1000, .damping = {.alpha = 10.0}});
    const auto& beam = fem::core::test::beamOf(r.frames.back().state, 0);
    const auto moment = [](double x) { return -(1e4 / 3.0) * (6.0 - x) * (6.0 - x) / 2.0; };
    for (const double x : {0.0, 0.7, 1.5, 2.9}) {
        CHECK(near(beam.at(x).forces.mz, moment(x), 2e-3, std::abs(moment(0.0))));
    }
    // Parabolic in the span, not only at the nodes.
    const double sag =
        beam.at(1.5).forces.mz - (beam.at(0.0).forces.mz + beam.at(3.0).forces.mz) / 2;
    CHECK(near(std::abs(sag), 1e4 / 3.0 * 9.0 / 8.0, 2e-3));
}

TEST_CASE("REQ-034-08: a settlement stays still from the start", "[core][transient]")
{
    Model model = line(4, ElementKind::Beam2D, 8.0);
    fixAll(model, {1}, ElementKind::Beam2D);
    restrain(model, {5}, {DofType::V}, -0.01);
    const StaticResult reference = solve(model);
    for (const auto method : kBoth) {
        const auto r = solved(model, {}, {.method = method, .duration = 0.5, .modes = 4});
        for (const auto& f : r.frames) {
            CHECK(difference(f.state.displacements, reference.displacements) <= 1e-9);
            CHECK(largest(f.velocities) <= 1e-9);
        }
        checkState(r.frames.back().state, reference, 1e-8);
        CHECK(near(r.peak.value, -0.01, 1e-9));
        CHECK(r.peak.node == 4);
        CHECK(r.peak.direction == 1);
        CHECK(r.peak.time == 0.0);
    }
    // Together with a load: the sum of the two.
    const auto load = force(model, 3, Vec(0, 1e4, 0), {.kind = Kind::Step});
    Model still = model;
    for (auto& restraint : still.restraints) {
        restraint.value = 0.0;
    }
    const auto with = solved(model, {load}, {.duration = 0.1});
    const auto without = solved(still, {load}, {.duration = 0.1});
    for (std::size_t i = 0; i < with.frames.size(); ++i) {
        std::vector<Vec> sum = without.frames[i].state.displacements;
        for (std::size_t n = 0; n < sum.size(); ++n) {
            sum[n] += reference.displacements[n];
        }
        CHECK(difference(with.frames[i].state.displacements, sum) <= 1e-9);
    }
}

TEST_CASE("REQ-034-05: the answers to the parts add up", "[core][transient]")
{
    const Model model = brickModel(4, 1, 1, Vec(1.0, 0.2, 0.2), true);
    const std::vector<LoadPart> parts = {
        force(model, 5, Vec(1e4, 0, 0), {.kind = Kind::Rectangle, .duration = 0.002}),
        force(model, 10, Vec(0, 3e4, 0), {.kind = Kind::Harmonic, .frequency = 200.0}),
        force(model, 15, Vec(0, 0, -2e4),
              {.kind = Kind::Triangle, .start = 1e-3, .duration = 3e-3})};
    for (const auto method : kBoth) {
        const TransientOptions options{
            .method = method, .duration = 0.01, .step = 1e-4, .outputEvery = 10, .modes = 8};
        const auto whole = solved(model, parts, options);
        std::vector<TransientResult> each;
        each.reserve(parts.size());
        for (const LoadPart& part : parts) {
            each.push_back(solved(model, {part}, options));
        }
        for (std::size_t i = 0; i < whole.frames.size(); ++i) {
            std::vector<Vec> sum(whole.frames[i].state.displacements.size(), Vec::Zero());
            Vec applied = Vec::Zero();
            for (const auto& one : each) {
                for (std::size_t n = 0; n < sum.size(); ++n) {
                    sum[n] += one.frames[i].state.displacements[n];
                }
                applied += one.frames[i].state.appliedForce;
            }
            CHECK(difference(whole.frames[i].state.displacements, sum) <=
                  1e-7 * std::abs(whole.peak.value));
            CHECK((whole.frames[i].state.appliedForce - applied).norm() <= 1e-6);
        }
    }
}

TEST_CASE("REQ-034-06, 09: the reactions balance the loads and the inertia", "[core][transient]")
{
    const auto kind = GENERATE(MassKind::Consistent, MassKind::Lumped);
    const auto method = GENERATE(TimeIntegration::Newmark, TimeIntegration::Modal);
    const int damping = GENERATE(0, 1, 2);
    Model model = brickModel(4, 1, 1, Vec(1.0, 0.2, 0.2), true);
    model.nodalMasses.push_back({.nodes = NodeIds{{1, 5}}, .mass = 20.0});
    LoadPart part = force(model, 5, Vec(1e4, 2e4, -3e4), {.kind = Kind::Harmonic, .frequency = 90});
    part.loads.gravity = Vec(0, 0, -9.81);
    TransientOptions options{
        .method = method,
        .duration = 0.01,
        .step = 1e-4,
        .outputEvery = 7,
        .mass = kind,
        .modes = 6,
        .ground = GroundMotion{.acceleration = Vec(3, 40, 7),
                               .function = {.kind = Kind::HalfSine, .duration = 0.008}}};
    if (damping == 1) {
        options.damping = {.alpha = 30.0, .beta = 1e-5};
    } else if (damping == 2 && method == TimeIntegration::Modal) {
        options.damping.ratio = 0.05;
    }
    const auto r = solved(model, {part}, options);
    const Matrices m(model, kind);
    const std::vector<Vec> along(r.frames[0].velocities.size(), Vec(3, 40, 7));
    const Vec base = m.resultant(along);
    for (const auto& f : r.frames) {
        if (f.time == 0.0) {
            continue;
        }
        const double ground = options.ground->function.valueAt(f.time);
        const Vec inertia = m.resultant(f.accelerations) + ground * base +
                            options.damping.alpha * m.resultant(f.velocities);
        const Vec sum = sumOf(f.state.reactions);
        INFO("t = " << f.time);
        CHECK((sum + f.state.appliedForce - inertia).norm() <= 1e-6 * (1.0 + inertia.norm()));
    }
    CHECK(r.frames.size() == 1 + 15); // 0, 7, ..., 98, 100
    CHECK(near(r.frames.back().time, 0.01, 1e-12));
    CHECK(near(r.frames[1].time, 7e-4, 1e-12));
}

TEST_CASE("REQ-034-03: the static correction of the modes left out", "[core][transient]")
{
    // A slow load at the middle of a beam on two supports, with one mode: the
    // answer is the static one, with the kink of the moments that the mode
    // does not have.
    Model model = line(8, ElementKind::Beam2D, 8.0);
    restrain(model, {1}, {DofType::U, DofType::V});
    restrain(model, {9}, {DofType::V});
    const auto part = force(model, 5, Vec(0, -1e4, 0), {.kind = Kind::Ramp, .duration = 20.0});
    const auto r = solved(
        model, {part},
        {.method = TimeIntegration::Modal, .duration = 20.0, .outputEvery = 1000, .modes = 1});
    const auto& state = r.frames.back().state;
    CHECK(near(fem::core::test::beamOf(state, 3).end().mz, 1e4 * 8.0 / 4.0, 2e-3));
    CHECK(near(state.reactions[0].y(), 5e3, 2e-3));
    CHECK(
        near(state.displacements[4].y(), -1e4 * 512.0 / (48.0 * kE * fem::core::test::kIz), 1e-3));
    CHECK(has(r.note, "Effective mass of the 1 mode used"));
    CHECK(has(r.note, "% along y"));
    CHECK(r.note.find("not added") == std::string::npos);
    CHECK(r.modes == 1);
}

TEST_CASE("REQ-034-03: the notes on the step and the modes", "[core][transient]")
{
    const Model model = oscillator(0.1);
    const auto part = force(model, 2, Vec(1e5, 0, 0), {});
    TransientOptions options{.method = TimeIntegration::Modal, .duration = 1.0, .step = 0.02};
    const auto coarse = solved(model, {part}, options);
    CHECK(has(coarse.note, "1/10 of the smallest period"));
    CHECK(has(coarse.note, "has only 1 of the 10 modes"));
    CHECK(has(coarse.note, "100% along x"));
    CHECK(coarse.modes == 1);
    options.step = 0.005;
    CHECK(solved(model, {part}, options).note.find("1/10") == std::string::npos);
    options.method = TimeIntegration::Newmark;
    CHECK(solved(model, {part}, options).note.empty());
}

TEST_CASE("REQ-034-12: a free model flies as its mass says", "[core][transient]")
{
    const Model model = brickModel(3, 1, 1, Vec(1.0, 0.2, 0.2), false);
    const double mass = kDensity * 1.0 * 0.2 * 0.2;
    const Vec push(1e3, 2e3, -5e2);
    const auto part = force(model, 1, push, {.kind = Kind::Step});
    const Matrices m(model);
    for (const auto method : kBoth) {
        const auto r = solved(model, {part},
                              {.method = method, .duration = 0.5, .outputEvery = 10, .modes = 12});
        for (const auto& f : r.frames) {
            const Vec centre = m.resultant(f.state.displacements) / mass;
            const Vec expected = push / mass * f.time * f.time / 2.0;
            CHECK((centre - expected).norm() <= 1e-6 * (push / mass).norm());
            CHECK(largest(f.state.reactions) == 0.0);
        }
        CHECK((method == TimeIntegration::Modal) ==
              (r.note.find("not added: the structure can move") != std::string::npos));
        CHECK(has(failure(model, {part}, {.method = method, .initial = InitialState::Equilibrium}),
                  "node"));
    }
}

TEST_CASE("REQ-034-07, 08: what needs supports is refused with the mechanism", "[core][transient]")
{
    Model model = line(2, ElementKind::Beam2D, 4.0);
    restrain(model, {1}, {DofType::U, DofType::V}); // it turns about the node 1
    const auto part = force(model, 3, Vec(0, 1e3, 0), {});
    (void)solved(model, {part}, {.duration = 0.1});
    const auto message = failure(model, {part}, {.initial = InitialState::Equilibrium});
    CHECK(has(message, "node 3 in v"));
    model.restraints[1].value = 0.001;
    CHECK(has(failure(model, {part}, {}), "node 3 in v"));
    // The iterative solver finds it too.
    const Model brick = brickModel(2, 1, 1, Vec(1, 1, 1), false);
    CHECK(has(
        failure(brick, {},
                {.base = {.solver = SolverKind::Iterative}, .initial = InitialState::Equilibrium}),
        "node"));
}

TEST_CASE("REQ-034-01: dofs without mass follow the others", "[core][transient]")
{
    // A bar in two without mass between, its force on the massless node.
    TrussSpec spec;
    spec.nodes = {Vec::Zero(), Vec(1, 0, 0), Vec(2, 0, 0)};
    spec.bars = {{0, 1}, {1, 2}};
    Model model = beamModel(spec, ElementKind::Truss2D);
    model.materials[0].density = 0.0;
    model.nodalMasses.push_back({.nodes = NodeIds{{3}}, .mass = 1e5});
    restrain(model, {1}, {DofType::U});
    restrain(model, {1, 2, 3}, {DofType::V});
    const double k = kE * kArea; // of each bar
    const double omega = std::sqrt(k / 2.0 / 1e5);
    // u2 = (F + k u3) / (2 k), and the mass sees the force F / 2.
    const auto r = solved(model, {force(model, 2, Vec(1e6, 0, 0), {.kind = Kind::Step})},
                          {.duration = 0.2, .step = 2e-4});
    for (std::size_t i = 1; i < r.frames.size(); ++i) {
        const auto& f = r.frames[i];
        const double u3 = 0.5e6 / (k / 2.0) * (1.0 - std::cos(omega * f.time));
        CHECK(near(f.state.displacements[2].x(), u3, 0.01, 2e6 / k));
        CHECK(near(f.state.displacements[1].x(), (1e6 + k * u3) / (2.0 * k), 0.01, 2e6 / k));
        if (i > 3) { // the jump of the load has passed
            const double v3 = 1e6 / k * omega * std::sin(omega * f.time);
            CHECK(near(f.velocities[2].x(), v3, 0.01, 1e6 / k * omega));
            CHECK(near(f.velocities[1].x(), v3 / 2.0, 0.01, 1e6 / k * omega));
        }
        if (i > 5) {
            CHECK(near(f.accelerations[1].x(), f.accelerations[2].x() / 2.0, 0.02,
                       1e6 / k * omega * omega));
        }
    }
    // A mechanism that moves no mass is refused.
    model.restraints[1].nodes = NodeIds{{1, 3}};
    CHECK(has(failure(model, {force(model, 2, Vec(0, 1, 0), {})}, {}), "node 2 in v"));
}

TEST_CASE("REQ-034-10: the peak counts the steps that are not kept", "[core][transient]")
{
    const Model model = oscillator(0.1);
    const auto part = force(model, 2, Vec(-1e5, 0, 0), {.kind = Kind::Step});
    const auto r = solved(model, {part}, {.duration = 0.1, .step = 0.001, .outputEvery = 100});
    REQUIRE(r.frames.size() == 2);
    CHECK(near(r.peak.value, -2e5 / kStiffness, 1e-3));
    CHECK(near(r.peak.time, 0.05, 0.021));
    CHECK(std::abs(atNode2(r.frames[1].state.displacements)) < 0.1 * std::abs(r.peak.value));
}

TEST_CASE("REQ-034-09: a jump on a step is not missed by rounding", "[core][transient]")
{
    // 0.1 to 0.3: 3 * 0.1 and 0.3 - 0.1 are not what they look like.
    const Model model = oscillator(1.0);
    const auto part =
        force(model, 2, Vec(1.0, 0, 0), {.kind = Kind::Rectangle, .start = 0.1, .duration = 0.2});
    const auto r = solved(model, {part}, {.duration = 0.7, .step = 0.1});
    REQUIRE(r.frames.size() == 8);
    const std::array<double, 8> expected = {0, 1, 1, 0, 0, 0, 0, 0};
    for (std::size_t i = 0; i < 8; ++i) {
        CHECK(r.frames[i].state.appliedForce.x() == expected.at(i));
    }
    CHECK(solved(model, {part}, {.duration = 1.0, .step = 0.01}).steps == 100);
    CHECK(solved(model, {part}, {.duration = 0.25, .step = 0.1}).steps == 3);
    CHECK(solved(model, {part}, {.duration = 0.01, .step = 0.1}).steps == 1);
}

TEST_CASE("REQ-034-02, 04, 11: invalid options are refused by name", "[core][transient]")
{
    const Model model = oscillator(0.1);
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const auto part = force(model, 2, Vec(1e5, 0, 0), {});
    const auto refused = [&](const std::function<void(TransientOptions&)>& change,
                             const std::string& word) {
        TransientOptions options;
        change(options);
        (void)has(failure(model, {part}, options), word);
    };
    refused([](auto& o) { o.step = 0.0; }, "time step");
    refused([&](auto& o) { o.step = nan; }, "time step");
    refused([](auto& o) { o.duration = -1.0; }, "duration");
    refused([](auto& o) { o.step = 1e-7; }, "1000000 time steps");
    refused([](auto& o) { o.outputEvery = 0; }, "instants kept");
    refused([](auto& o) { o.newmarkBeta = 0.2; }, "beta = 0.2");
    refused([](auto& o) { o.newmarkGamma = 0.4; }, "gamma = 0.4");
    refused([&](auto& o) { o.newmarkGamma = nan; }, "Newmark");
    refused([](auto& o) { o.damping.alpha = -1.0; }, "alpha");
    refused([&](auto& o) { o.damping.beta = nan; }, "beta");
    refused([](auto& o) { o.damping.ratio = 0.05; }, "modal superposition");
    refused(
        [](auto& o) {
            o.method = TimeIntegration::Modal;
            o.damping.ratio = 1.0;
        },
        "damping ratio");
    refused(
        [](auto& o) {
            o.method = TimeIntegration::Modal;
            o.modes = 201;
        },
        "between 1 and 200");
    refused(
        [&](auto& o) { o.ground = GroundMotion{.acceleration = Vec(nan, 0, 0), .function = {}}; },
        "acceleration of the base");
    refused(
        [&](auto& o) {
            o.ground = GroundMotion{.acceleration = Vec(1, 0, 0),
                                    .function = {.kind = Kind::Ramp, .duration = 0.0}};
        },
        "Acceleration of the base: The duration");
    refused([&](auto& o) { o.ground = GroundMotion{.acceleration = Vec(0, 0, 1), .function = {}}; },
            "along z");
    CHECK(has(failure(model, {part, force(model, 2, Vec::Zero(), {.kind = Kind::Table})}, {}),
              "Load part 2: The table"));
    // The model: its issues, the density, the mass, another mesh.
    Model broken = model;
    broken.assignments[0].material = "none";
    CHECK(has(failure(broken, {}, {}), "The model has 1 problem"));
    broken = model;
    broken.materials[0].density.reset();
    CHECK(has(failure(broken, {}, {}), "density must be given"));
    broken = model;
    broken.nodalMasses.clear();
    CHECK(has(failure(broken, {}, {}), "no mass"));
    CHECK(has(failure(model, {{.loads = line(2, ElementKind::Truss2D, 1.0), .function = {}}}, {}),
              "Load part 1 is not on the mesh"));
}

TEST_CASE("REQ-034-11: what would not fit in memory is refused before it runs", "[core][transient]")
{
    const Model model = line(40, ElementKind::Beam3D, 10.0);
    TransientOptions options{.duration = 1e5, .step = 0.1};
    options.base.control.progress = [](const RunProgress& p) {
        CHECK(p.stage != RunStage::Solution);
    };
    const std::string message = failure(model, {}, options);
    CHECK(has(message, "The 1000001 instants asked would take"));
    CHECK(has(message, "more than the 4 GB allowed: keep one instant every "));
    const std::string before = "one instant every ";
    const int every = std::stoi(message.substr(message.find(before) + before.size()));
    CHECK(every > 1);
    CHECK(every < 1000);
    // One less is refused, and that one is not (stopped as it starts).
    options.outputEvery = every - 1;
    CHECK(has(failure(model, {}, options), "one instant every " + std::to_string(every)));
    options.outputEvery = every;
    std::atomic<bool> stop{false};
    options.base.control.cancel = &stop;
    options.base.control.progress = [&](const RunProgress& p) {
        stop = p.stage == RunStage::Factorization;
    };
    const auto result = runTransient(model, {}, options);
    REQUIRE_FALSE(result);
    CHECK(result.error().cancelled);
}

TEST_CASE("REQ-034-09, 11: the instants without bars leave out the places of the beams",
          "[core][transient]")
{
    const TransientOptions options{.duration = 2e-4, .step = 1e-4};
    const auto solid = solved(brickModel(2, 2, 2, Vec(1, 1, 1), true), {}, options);
    REQUIRE(solid.frames.size() == 3);
    for (const auto& frame : solid.frames) {
        CHECK(frame.state.beams.empty());
        CHECK(frame.state.solids.any());
        CHECK(frame.state.axialForce.size() == 8);
    }
    const auto bars = solved(line(2, ElementKind::Beam2D, 1.0), {}, options);
    CHECK(bars.frames.back().state.beams.size() == bars.frames.back().state.axialForce.size());
}

TEST_CASE("REQ-034-04: Rayleigh damping from two ratios", "[core][transient]")
{
    const auto d = checked(fem::core::rayleighFrom(2.0, 0.03, 9.0, 0.05));
    for (const auto& [f, zeta] : {std::pair{2.0, 0.03}, std::pair{9.0, 0.05}}) {
        const double w = 2.0 * kPi * f;
        CHECK(near(d.alpha / (2.0 * w) + d.beta * w / 2.0, zeta, 1e-13));
    }
    CHECK_FALSE(d.ratio);
    const auto swapped = checked(fem::core::rayleighFrom(9.0, 0.05, 2.0, 0.03));
    CHECK(near(swapped.alpha, d.alpha, 1e-13));
    CHECK(near(swapped.beta, d.beta, 1e-13));
    const auto none = checked(fem::core::rayleighFrom(1.0, 0.0, 2.0, 0.0));
    CHECK(none.alpha == 0.0);
    CHECK(none.beta == 0.0);
    // Only the mass, or only the stiffness: the other is exactly zero.
    CHECK(checked(fem::core::rayleighFrom(1.0, 0.06, 3.0, 0.02)).beta == 0.0);
    CHECK(checked(fem::core::rayleighFrom(1.0, 0.02, 3.0, 0.06)).alpha == 0.0);
    const auto why = [](double f1, double z1, double f2, double z2) {
        const auto r = fem::core::rayleighFrom(f1, z1, f2, z2);
        REQUIRE_FALSE(r);
        return r.error().message;
    };
    CHECK(has(why(0.0, 0.1, 1.0, 0.1), "above zero"));
    CHECK(has(why(1.0, 0.1, 1.0, 0.1), "different"));
    CHECK(has(why(1.0, 1.0, 2.0, 0.1), "below 1"));
    CHECK(has(why(1.0, 0.1, 2.0, -0.1), "below 1"));
    CHECK(has(why(1.0, 0.01, 10.0, 0.5), "alpha would be negative"));
    CHECK(has(why(1.0, 0.5, 10.0, 0.01), "beta would be negative"));
}

TEST_CASE("REQ-034-13: the progress goes by steps and a cancellation is prompt",
          "[core][transient]")
{
    const Model model = brickModel(3, 1, 1, Vec(1.0, 0.2, 0.2), true);
    const auto part = force(model, 2, Vec(1e3, 0, 0), {.kind = Kind::Step});
    for (const auto method : kBoth) {
        std::vector<RunProgress> seen;
        std::atomic<bool> stop{false};
        TransientOptions options{.method = method, .duration = 0.5, .step = 0.01, .modes = 3};
        options.base.threads = 1;
        options.base.control.cancel = &stop;
        bool integrating = false;
        options.base.control.progress = [&](const RunProgress& p) {
            // Before the last steps, the modes report their own.
            integrating = integrating || (p.stage == RunStage::Solution && p.iteration == 1 &&
                                          near(p.fraction, 0.02, 1e-12));
            if (integrating) {
                seen.push_back(p);
            }
        };
        (void)solved(model, {part}, options);
        REQUIRE(seen.size() >= 50);
        for (std::size_t i = 1; i < seen.size(); ++i) {
            CHECK(seen[i].stage == RunStage::Solution);
            CHECK(seen[i].fraction >= seen[i - 1].fraction);
        }
        CHECK(seen.back().fraction == 1.0);
        CHECK(seen.back().iteration == 50);

        int last = 0;
        options.base.control.progress = [&](const RunProgress& p) {
            if (p.stage == RunStage::Solution && near(p.fraction, p.iteration / 50.0, 1e-12)) {
                last = p.iteration;
                stop = p.iteration == 10;
            }
        };
        const auto cancelled = runTransient(model, {part}, options);
        REQUIRE_FALSE(cancelled);
        CHECK(cancelled.error().cancelled);
        CHECK(last <= 10);
        stop = true;
        CHECK(runTransient(model, {part}, options).error().cancelled);
    }
}

TEST_CASE("NFR-034-04, REQ-034-13: the same with any threads and any solver", "[core][transient]")
{
    const Model model = brickModel(6, 3, 3, Vec(1.0, 0.3, 0.2), true); // no repeated modes
    LoadPart part = force(model, 7, Vec(1e4, 2e4, 0), {.kind = Kind::Triangle, .duration = 0.003});
    part.loads.gravity = Vec(0, 0, -9.81);
    for (const auto method : kBoth) {
        TransientOptions options{.method = method,
                                 .duration = 0.005,
                                 .step = 1e-4,
                                 .outputEvery = 10,
                                 .damping = {.alpha = 10.0, .beta = 1e-6},
                                 .modes = 8};
        options.base.threads = 1;
        options.base.solver = SolverKind::Direct;
        const auto one = solved(model, {part}, options);
        CHECK_FALSE(one.frames.back().state.solver.iterative);
        options.base.threads = 0;
        const auto many = solved(model, {part}, options);
        options.base.solver = SolverKind::Iterative;
        const auto iterative = solved(model, {part}, options);
        CHECK(iterative.frames.back().state.solver.iterative);
        CHECK(one.frames.back().state.solver.dofs == 288);
        for (std::size_t i = 0; i < one.frames.size(); ++i) {
            const auto& a = one.frames[i];
            const auto& b = many.frames[i];
            const auto& c = iterative.frames[i];
            const double top = std::abs(one.peak.value);
            CHECK(difference(a.state.displacements, b.state.displacements) <= 1e-9 * top);
            CHECK(difference(a.state.displacements, c.state.displacements) <= 1e-6 * top);
            const double force = largest(one.frames.back().state.reactions);
            CHECK(difference(a.state.reactions, b.state.reactions) <= 1e-8 * force);
            CHECK(difference(a.state.reactions, c.state.reactions) <= 1e-5 * force);
        }
        CHECK(near(one.peak.value, iterative.peak.value, 1e-6));
    }
}
