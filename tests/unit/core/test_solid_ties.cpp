// REQ-036-02 to 06, NFR-036-01, 04: the nodes of bars and shells that follow
// the 3D elements they touch.

// GCC 13 at -O2 warns that the std::vector of the inactive NodeIds or
// ElementIds alternative "may be used uninitialized" when a temporary holding
// a GroupRef is moved into the model: a false positive of its variant
// analysis.
#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC diagnostic ignored "-Wmaybe-uninitialized"
#endif

#include "beam_models.hpp"
#include "detail/model_validation.hpp"
#include "detail/solid_locator.hpp"
#include "solid_models.hpp"

#include <fem/core/element_type.hpp>
#include <fem/core/modal_analysis.hpp>
#include <fem/core/shape_functions.hpp>
#include <fem/core/static_analysis.hpp>
#include <fem/core/transient_analysis.hpp>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <map>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

using Catch::Approx;
using fem::core::ConnectionKind;
using fem::core::DofType;
using fem::core::ElementIds;
using fem::core::ElementKind;
using fem::core::ElementType;
using fem::core::ExternalId;
using fem::core::GroupRef;
using fem::core::Model;
using fem::core::NodeIds;
using fem::core::StaticResult;
using fem::core::detail::NodeTie;
using fem::core::test::Box;
using fem::core::test::brick;
using fem::core::test::solve;
using Vec = Eigen::Vector3d;

namespace {

constexpr double kYoung = 2.0e8;
const std::array<DofType, 6> kSix = {DofType::U,  DofType::V,  DofType::W,
                                     DofType::RX, DofType::RY, DofType::RZ};

fem::core::Section rectangle(double b, double h)
{
    fem::core::Section section{.name = "S", .area = b * h};
    section.inertiaY = b * h * h * h / 12.0;
    section.inertiaZ = h * b * b * b / 12.0;
    section.torsionConstant = 0.14 * b * h * std::min(b, h) * std::min(b, h) * 1.7;
    return section;
}

int addNode(Box& box, const Vec& x)
{
    box.mesh.nodes.push_back(x);
    return static_cast<int>(box.mesh.nodes.size()) - 1;
}

// A strip of n x m Quad4 from `origin` over a and b, with its own nodes.
std::vector<int> addPlate(Box& box, const Vec& origin, const Vec& a, const Vec& b, int n, int m)
{
    std::vector<int> nodes;
    for (int j = 0; j <= m; ++j) {
        for (int i = 0; i <= n; ++i) {
            nodes.push_back(addNode(box, origin + a * i / n + b * j / m));
        }
    }
    for (int j = 0; j < m; ++j) {
        for (int i = 0; i < n; ++i) {
            const auto at = (static_cast<std::size_t>(j) * static_cast<std::size_t>(n + 1)) +
                            static_cast<std::size_t>(i);
            const auto up = at + static_cast<std::size_t>(n) + 1;
            box.mesh.quads.push_back({nodes[at], nodes[at + 1], nodes[up + 1], nodes[up]});
        }
    }
    return nodes;
}

// The model of a box with beams on all its lines and a shell on its quads.
Model mixedModel(const Box& box, double thickness = 0.1, double nu = 0.3)
{
    Model model = fem::core::test::solidModel(fem::core::test::buildMesh(box.mesh), kYoung, nu);
    model.materials[0].density = 7.85;
    if (!box.mesh.lines.empty()) {
        model.sections.push_back(rectangle(0.2, 0.3));
        model.assignments.push_back({.elements = GroupRef{"bars"},
                                     .kind = ElementKind::Beam3D,
                                     .material = "Steel",
                                     .section = "S"});
    }
    if (!box.mesh.quads.empty()) {
        model.shellAssignments.push_back(
            {.elements = GroupRef{"faces"}, .material = "Steel", .thickness = thickness});
    }
    return model;
}

void connectAll(Model& model, ConnectionKind kind = ConnectionKind::Rigid, double reach = 0.0)
{
    model.solidConnections.push_back({.nodes = {}, .all = true, .kind = kind, .reach = reach});
}

// The messages with `text`, errors or warnings.
std::size_t issuesWith(const Model& model, std::string_view text, bool warning = false)
{
    const auto issues = fem::core::validate(model);
    for (const auto& issue : issues) {
        UNSCOPED_INFO(issue.message);
    }
    return static_cast<std::size_t>(std::ranges::count_if(issues, [&](const auto& issue) {
        return issue.warning == warning && issue.message.find(text) != std::string::npos;
    }));
}

std::vector<NodeTie> tiesOf(const Model& model)
{
    auto validation = fem::core::detail::validateModel(model);
    for (const auto& issue : validation.issues) {
        INFO(issue.message);
        REQUIRE(issue.warning);
    }
    return std::move(validation.tables.ties);
}

// What the ties of `node` give for the motion `u` of the solids: six values,
// NaN for the dofs that are not tied.
Eigen::Matrix<double, 6, 1> follow(const Model& model, const std::vector<NodeTie>& ties,
                                   ExternalId node, const auto& u)
{
    Eigen::Matrix<double, 6, 1> out = Eigen::Matrix<double, 6, 1>::Constant(std::nan(""));
    for (const NodeTie& tie : ties) {
        if (model.mesh->nodeId(tie.node) != node) {
            continue;
        }
        double sum = 0.0;
        for (const auto& term : tie.terms) {
            sum += term.factor *
                   u(model.mesh->nodeCoordinates(term.node))(static_cast<Eigen::Index>(term.dof));
        }
        out(static_cast<Eigen::Index>(tie.dof)) = sum;
    }
    return out;
}

double balance(const StaticResult& result)
{
    Vec sum = result.appliedForce;
    double largest = result.appliedForce.norm();
    for (const Vec& r : result.reactions) {
        sum += r;
        largest = std::max(largest, r.norm());
    }
    return sum.norm() / largest;
}

// The moments about the origin of the loads and the reactions.
double momentBalance(const Model& model, const StaticResult& result)
{
    Vec sum = Vec::Zero();
    double largest = 0.0;
    const auto add = [&](const Vec& moment) {
        sum += moment;
        largest = std::max(largest, moment.norm());
    };
    for (std::size_t n = 0; n < result.reactions.size(); ++n) {
        add(model.mesh->nodeCoordinates(static_cast<fem::core::NodeIndex>(n))
                .cross(result.reactions[n]) +
            result.reactionMoments[n]);
    }
    for (const auto& force : model.nodalForces) {
        for (const ExternalId id : std::get<NodeIds>(force.nodes).ids) {
            // NOLINTNEXTLINE(bugprone-unchecked-optional-access): it is in the mesh.
            add(model.mesh->nodeCoordinates(*model.mesh->findNode(id)).cross(force.force) +
                force.moment);
        }
    }
    return sum.norm() / largest;
}

} // namespace

TEST_CASE("REQ-036-02: a point is found inside every type of 3D element", "[mixed][locator]")
{
    const std::array<Vec, 3> inside = {Vec(0.21, 0.13, 0.17), Vec(0.05, 0.4, 0.3),
                                       Vec(0.3, 0.1, 0.5)};
    for (const ElementType type : fem::core::allElementTypes()) {
        const auto& info = fem::core::elementTypeInfo(type);
        if (info.dimension != 3 || !fem::core::hasShapeFunctions(type)) {
            continue;
        }
        INFO(info.name);
        fem::core::ElementNodes nodes;
        nodes.type = type;
        nodes.count = info.nodeCount;
        const auto reference = fem::core::referenceNodeCoordinates(type);
        for (std::size_t i = 0; i < reference.size(); ++i) {
            const Vec p(reference[i][0], reference[i][1], reference[i][2]);
            // Sheared and slightly bent.
            nodes.x.at(i) = Vec(2.0 * p.x() + 0.3 * p.y(), p.y() + 0.1 * p.z() * p.x(),
                                1.5 * p.z() + 0.2 * p.x());
        }
        fem::core::ShapeValues shape;
        for (const Vec& xi : inside) {
            fem::core::evaluateShape(type, {xi.x(), xi.y(), xi.z()}, shape);
            Vec x = Vec::Zero();
            for (int i = 0; i < nodes.count; ++i) {
                const auto k = static_cast<std::size_t>(i);
                x += shape.n.at(k) * nodes.x.at(k);
            }
            const auto found = fem::core::detail::closestIn(nodes, x);
            CHECK(found.distance < 1e-9);
            for (int k = 0; k < 3; ++k) {
                CHECK(found.xi.at(static_cast<std::size_t>(k)) == Approx(xi(k)).margin(1e-8));
            }
        }
    }
}

TEST_CASE("REQ-036-02: the closest point of a grid, outside and far away", "[mixed][locator]")
{
    const Box box = brick(5, 4, 3, 5.0, 4.0, 3.0);
    const auto mesh = fem::core::test::buildMesh(box.mesh);
    std::vector<fem::core::ElementIndex> all;
    all.reserve(static_cast<std::size_t>(mesh->elementCount()));
    for (fem::core::ElementIndex e = 0; e < mesh->elementCount(); ++e) {
        all.push_back(e);
    }
    const fem::core::detail::SolidLocator locator(*mesh, all, 0.0);
    // NOLINTBEGIN(bugprone-unchecked-optional-access): each required just above.
    const auto near = locator.closest(Vec(2.3, 1.2, 3.05));
    REQUIRE(near);
    CHECK(near->distance == Approx(0.05));
    CHECK((near->position - Vec(2.3, 1.2, 3.0)).norm() < 1e-12);
    CHECK(near->size == Approx(1.0));
    CHECK_FALSE(locator.closest(Vec(2.3, 1.2, 9.0)));
    const auto far = locator.closestAnywhere(Vec(2.3, 1.2, 9.0));
    REQUIRE(far);
    CHECK(far->distance == Approx(6.0));
    // On a face shared by two elements: the lower one.
    const auto between = locator.closest(Vec(1.0, 0.5, 0.5));
    REQUIRE(between);
    CHECK(between->element == 0);
    // NOLINTEND(bugprone-unchecked-optional-access)
}

TEST_CASE("REQ-036-03: a tied node follows rigid motions and linear fields exactly",
          "[mixed][ties]")
{
    // A distorted block; nodes on a face, on an edge, at a corner, inside.
    Box box = fem::core::test::makeBox(3, 3, 2, [](double s, double t, double r) {
        return Vec(2.0 * s + 0.15 * t * r, 1.5 * t + 0.1 * s * (1.0 - s), r);
    });
    const int on = addNode(box, Vec(0.9, 0.7, 1.0));
    const int out = addNode(box, Vec(0.9, 0.7, 3.0));
    const int slanted = addNode(box, Vec(2.4, 1.1, 2.7));
    box.mesh.lines.push_back({on, out});
    box.mesh.lines.push_back({on, slanted});
    const int inside = addNode(box, Vec(0.8, 0.6, 0.45));
    const int above = addNode(box, Vec(0.8, 0.6, 1.9));
    box.mesh.lines.push_back({inside, above});
    // A wall across the top, over both of its edges.
    const auto wall =
        addPlate(box, Vec(0.15, 1.0, 1.0), Vec(1.85, 0.0, 0.0), Vec(0.0, 0.0, 1.0), 4, 2);
    for (const double thickness : {0.05, 0.9}) {
        Model model = mixedModel(box, thickness);
        connectAll(model);
        const auto ties = tiesOf(model);
        const std::vector<ExternalId> nodes = {box.mesh.nodeId(on), box.mesh.nodeId(inside),
                                               box.mesh.nodeId(wall[0]), box.mesh.nodeId(wall[2]),
                                               box.mesh.nodeId(wall[4])};
        CHECK(ties.size() == std::size_t{6} * (2 + 5));
        const Vec shift(0.3, -0.2, 0.5);
        const Vec turn(0.7, -0.4, 0.9);
        Eigen::Matrix3d gradient;
        gradient << 0.2, 0.5, -0.3, 0.1, -0.4, 0.6, 0.35, 0.25, -0.15;
        for (const ExternalId id : nodes) {
            INFO("node " << id << ", thickness " << thickness);
            // NOLINTNEXTLINE(bugprone-unchecked-optional-access): it is in the mesh.
            const Vec x = model.mesh->nodeCoordinates(*model.mesh->findNode(id));
            const auto rigid =
                follow(model, ties, id, [&](const Vec& p) -> Vec { return shift + turn.cross(p); });
            CHECK((rigid.head<3>() - (shift + turn.cross(x))).norm() < 1e-10);
            CHECK((rigid.tail<3>() - turn).norm() < 1e-10);
            const auto linear =
                follow(model, ties, id, [&](const Vec& p) -> Vec { return shift + gradient * p; });
            CHECK((linear.head<3>() - (shift + gradient * x)).norm() < 1e-9);
        }
    }
}

TEST_CASE("REQ-036-03: a hinge ties the translations only, and shared nodes the rotations",
          "[mixed][ties]")
{
    Box box = brick(2, 2, 2, 1.0, 1.0, 1.0);
    const int top = addNode(box, Vec(0.5, 0.5, 3.0));
    box.mesh.lines.push_back({box.node(1, 1, 2), top}); // on a node of the block
    const int foot = addNode(box, Vec(0.3, 0.3, 1.0));
    const int head = addNode(box, Vec(0.3, 0.3, 2.0));
    box.mesh.lines.push_back({foot, head}); // on its own node
    Model model = mixedModel(box);
    SECTION("rigid")
    {
        connectAll(model);
        const auto ties = tiesOf(model);
        CHECK(ties.size() == 9);
        CHECK(std::ranges::count_if(ties, [&](const NodeTie& tie) {
                  return tie.node == box.node(1, 1, 2) && tie.dof >= DofType::RX;
              }) == 3);
        CHECK(issuesWith(model, "turn freely", true) == 0);
    }
    SECTION("hinge")
    {
        connectAll(model, ConnectionKind::Hinge);
        const auto ties = tiesOf(model);
        CHECK(ties.size() == 3);
        CHECK(std::ranges::all_of(
            ties, [&](const NodeTie& tie) { return tie.node == foot && tie.dof <= DofType::W; }));
        CHECK(issuesWith(model, "turn freely", true) == 0);
    }
    SECTION("a named hinge wins over all the others")
    {
        connectAll(model);
        model.solidConnections.push_back(
            {.nodes = NodeIds{{box.mesh.nodeId(foot)}}, .kind = ConnectionKind::Hinge});
        CHECK(tiesOf(model).size() == 6);
    }
    SECTION("REQ-036-06: without a connection the beam turns freely")
    {
        CHECK(issuesWith(model, "turn freely", true) == 1);
        CHECK(issuesWith(model, "", false) == 0);
    }
}

TEST_CASE("REQ-036-04: a connection that joins nothing says how far the nearest node is",
          "[mixed][validation]")
{
    Box box = brick(2, 2, 2, 1.0, 1.0, 1.0);
    const int foot = addNode(box, Vec(0.5, 0.5, 1.04));
    const int head = addNode(box, Vec(0.5, 0.5, 2.0));
    box.mesh.lines.push_back({foot, head});
    Model model = mixedModel(box);
    connectAll(model);
    CHECK(issuesWith(model, "Connection to solids 1: no node") == 1);
    CHECK(issuesWith(model, "is 0.04 away") == 1);
    model.solidConnections[0].reach = 0.05;
    CHECK(issuesWith(model, "") == 0);
    // A rigid motion still passes, over the gap.
    const auto ties = tiesOf(model);
    const Vec turn(0.7, -0.4, 0.9);
    const auto motion = follow(model, ties, box.mesh.nodeId(foot),
                               [&](const Vec& p) -> Vec { return turn.cross(p); });
    CHECK((motion.head<3>() - turn.cross(Vec(0.5, 0.5, 1.04))).norm() < 1e-10);
    CHECK((motion.tail<3>() - turn).norm() < 1e-10);

    model.solidConnections[0].reach = -1.0;
    CHECK(issuesWith(model, "the reach must not be negative") == 1);
    model.solidConnections[0] = {.nodes = GroupRef{"nothing"}};
    CHECK(issuesWith(model, "Connection to solids 1:") == 1);
    model.solidConnections[0] = {.nodes = NodeIds{{1}}};
    CHECK(issuesWith(model, "no nodes of bars or shells") == 1);
    model.solidConnections[0] = {.nodes = {}, .all = true};
    model.solidAssignments.clear();
    CHECK(issuesWith(model, "no 3D elements to connect to") == 1);
}

namespace {

// A block held at its base with a post, a wall and an oblique strut on it.
struct Assembly
{
    Box box = brick(3, 3, 2, 3.0, 3.0, 1.0);
    int foot = 0;
    int head = 0;
    std::vector<int> wall;
    Model model;

    Assembly()
    {
        foot = addNode(box, Vec(1.3, 0.8, 1.0));
        head = addNode(box, Vec(1.3, 0.8, 3.0));
        box.mesh.lines.push_back({foot, head});
        const int strut = addNode(box, Vec(2.6, 1.0, 1.0));
        box.mesh.lines.push_back({strut, head});
        wall = addPlate(box, Vec(0.0, 2.2, 1.0), Vec(3.0, 0.0, 0.0), Vec(0.0, 0.0, 2.0), 5, 4);
        model = mixedModel(box);
        connectAll(model);
    }
    void load()
    {
        model.nodalForces.push_back({.nodes = NodeIds{{box.mesh.nodeId(head)}},
                                     .force = Vec(3.0, 5.0, -20.0),
                                     .moment = Vec(2.0, 1.0, 4.0)});
        model.nodalForces.push_back(
            {.nodes = NodeIds{{box.mesh.nodeId(wall.back())}}, .force = Vec(1.0, 7.0, -4.0)});
        // On tied nodes too.
        model.nodalForces.push_back({.nodes = NodeIds{{box.mesh.nodeId(foot)}},
                                     .force = Vec(2.0, -3.0, 1.0),
                                     .moment = Vec(0.5, 0.6, -0.7)});
    }
    void holdBase()
    {
        for (const DofType dof : {DofType::U, DofType::V, DofType::W}) {
            fem::core::test::restrain(model, box.sideNodes(0), dof);
        }
    }
};

} // namespace

TEST_CASE("NFR-036-01: a free mixed body has six motions without energy", "[mixed][modal]")
{
    const Assembly a;
    const auto result = fem::core::runModal(a.model, {.count = 9});
    if (!result) {
        FAIL(result.error().message);
    }
    CHECK(result->rigidModes == 6);
    REQUIRE(result->modes.size() == 9);
    CHECK(result->modes[6].frequency > 1.0);
}

TEST_CASE("NFR-036-01: the loads and the reactions of a mixed model balance", "[mixed][static]")
{
    Assembly a;
    a.load();
    a.holdBase();
    a.model.gravity = Vec(0.0, 0.0, -9.81);
    const auto result = solve(a.model);
    CHECK(balance(result) < 1e-9);
    a.model.gravity.reset();
    const auto weightless = solve(a.model);
    CHECK(balance(weightless) < 1e-9);
    CHECK(momentBalance(a.model, weightless) < 1e-9);

    // NFR-036-04
    const auto one = fem::core::runLinearStatic(a.model, {.threads = 1});
    REQUIRE(one);
    double largest = 0.0;
    double difference = 0.0;
    for (std::size_t n = 0; n < one->displacements.size(); ++n) {
        largest = std::max(largest, one->displacements[n].norm());
        difference =
            std::max(difference, (one->displacements[n] - weightless.displacements[n]).norm());
    }
    CHECK(difference < 1e-9 * largest);

    // The iterative solver takes the same system.
    const auto iterative = fem::core::runLinearStatic(
        a.model, {.solver = fem::core::SolverKind::Iterative, .tolerance = 1e-11});
    if (!iterative) {
        FAIL(iterative.error().message);
    }
    CHECK((iterative->displacements.back() - weightless.displacements.back()).norm() <
          1e-6 * largest);
}

TEST_CASE("REQ-036-05: a support, a settlement, a spring and a mass on tied nodes",
          "[mixed][static]")
{
    Assembly a;
    const ExternalId foot = a.box.mesh.nodeId(a.foot);
    SECTION("the block carried only through the tied node")
    {
        // The support wins over the connection, with a warning.
        for (const DofType dof : kSix) {
            fem::core::test::restrain(a.model, {foot}, dof);
        }
        CHECK(issuesWith(a.model, "the support holds it", true) == 1);
    }
    SECTION("a spring on a tied dof over a support that moves")
    {
        a.load();
        for (const DofType dof : {DofType::U, DofType::V}) {
            fem::core::test::restrain(a.model, a.box.sideNodes(0), dof);
        }
        fem::core::test::restrain(a.model, a.box.sideNodes(0), DofType::W, -0.01);
        a.model.nodalSprings.push_back({.nodes = NodeIds{{foot}},
                                        .translational = Vec(1e4, 2e4, 3e4),
                                        .rotational = Vec(1e3, 2e3, 3e3)});
        const auto result = solve(a.model);
        const auto n = static_cast<std::size_t>(a.foot);
        CHECK(result.displacements[n].z() == Approx(-0.01).epsilon(0.1));
        CHECK(result.springForces[n].z() == Approx(3e4 * result.displacements[n].z()));
        Vec sum = result.appliedForce - result.springForces[n];
        for (const Vec& r : result.reactions) {
            sum += r;
        }
        CHECK(sum.norm() < 1e-7 * result.springForces[n].norm());
    }
    SECTION("a mass on a tied node counts in the modes and in the instants")
    {
        a.model.nodalMasses.push_back(
            {.nodes = NodeIds{{foot}}, .mass = 50.0, .inertia = Vec(1.0, 2.0, 3.0)});
        const auto free = fem::core::runModal(a.model, {.count = 7});
        REQUIRE(free);
        CHECK(free->rigidModes == 6);
        a.holdBase();
        const auto held = fem::core::runModal(a.model, {.count = 3});
        if (!held) {
            FAIL(held.error().message);
        }
        Assembly light;
        light.holdBase();
        const auto without = fem::core::runModal(light.model, {.count = 3});
        REQUIRE(without);
        CHECK(held->modes[0].frequency <= without->modes[0].frequency * (1.0 + 1e-9));

        // At rest under its loads, the instants give the static answer.
        a.model.nodalSprings.push_back(
            {.nodes = NodeIds{{foot}}, .translational = Vec(1e4, 2e4, 3e4)});
        Model loads = a.model;
        a.load();
        loads.nodalForces = a.model.nodalForces;
        const auto reference = solve(a.model);
        Model structure = a.model;
        structure.nodalForces.clear();
        const auto moving = fem::core::runTransient(
            structure, {{.loads = loads, .function = {}}},
            {.duration = 0.02, .step = 0.01, .initial = fem::core::InitialState::Equilibrium});
        if (!moving) {
            FAIL(moving.error().message);
        }
        const StaticResult& last = moving->frames.back().state;
        double largest = 0.0;
        double difference = 0.0;
        for (std::size_t n = 0; n < last.reactions.size(); ++n) {
            largest = std::max(largest, reference.reactions[n].norm());
            difference = std::max(difference, (last.reactions[n] - reference.reactions[n]).norm());
        }
        CHECK(difference < 1e-6 * largest);
    }
}
