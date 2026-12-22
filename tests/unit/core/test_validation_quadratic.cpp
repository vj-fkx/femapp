// REQ-028-07, 08, 09, 11: the validation of quadratic 2D and 3D elements:
// the accepted types, the Jacobian at the points of the full rule and at
// the nodes, the warning of a non-conforming mesh and the hint of the
// reduced rule for a singular stiffness.

#include "detail/model_validation.hpp"
#include "plane_models.hpp"

#include <fem/core/element_integration.hpp>
#include <fem/core/element_type.hpp>
#include <fem/core/mesh.hpp>
#include <fem/core/mesh_builder.hpp>
#include <fem/core/model.hpp>
#include <fem/core/static_analysis.hpp>

#include <catch2/catch_test_macros.hpp>

#include <Eigen/Core>
#include <algorithm>
#include <array>
#include <cstddef>
#include <memory>
#include <string>
#include <utility>
#include <vector>

using fem::core::DofType;
using fem::core::ElementType;
using fem::core::ExternalId;
using fem::core::GroupRef;
using fem::core::Integration;
using fem::core::Model;
using fem::core::ModelIssue;
using fem::core::PlaneState;
using fem::core::test::checked;

namespace {

struct Element
{
    ElementType type = ElementType::Tri3;
    std::vector<int> nodes; // indices into the nodes
};

// Nodes with ids from 1, elements with ids from 1, all in the group "body"
// of the dimension of the first element.
std::shared_ptr<const fem::core::Mesh> buildMesh(const std::vector<Eigen::Vector3d>& nodes,
                                                 const std::vector<Element>& elements)
{
    fem::core::MeshBuilder builder;
    for (std::size_t i = 0; i < nodes.size(); ++i) {
        (void)checked(builder.addNode(static_cast<ExternalId>(i + 1), nodes[i]));
    }
    std::vector<fem::core::ElementHandle> handles;
    for (std::size_t i = 0; i < elements.size(); ++i) {
        std::vector<ExternalId> ids;
        for (const int node : elements[i].nodes) {
            ids.push_back(node + 1);
        }
        handles.push_back(
            checked(builder.addElement(elements[i].type, static_cast<ExternalId>(i + 1), ids)));
    }
    const int dimension = fem::core::elementTypeInfo(elements.front().type).dimension;
    REQUIRE(builder.addGroup("body", dimension, handles));
    return std::make_shared<const fem::core::Mesh>(checked(builder.build()));
}

// One element of the type on its reference element (det J = 1 for the 3D
// types, the identity map).
std::vector<Eigen::Vector3d> referenceNodes(ElementType type)
{
    std::vector<Eigen::Vector3d> nodes;
    for (const auto& x : fem::core::referenceNodeCoordinates(type)) {
        nodes.emplace_back(x[0], x[1], x[2]);
    }
    return nodes;
}

std::vector<int> sequence(std::size_t count)
{
    std::vector<int> nodes(count);
    for (std::size_t i = 0; i < count; ++i) {
        nodes[i] = static_cast<int>(i);
    }
    return nodes;
}

Model modelOf(std::shared_ptr<const fem::core::Mesh> mesh,
              Integration integration = Integration::Full)
{
    Model model;
    const bool solid = fem::core::elementTypeInfo(mesh->elementType(0)).dimension == 3;
    model.mesh = std::move(mesh);
    model.materials.push_back(fem::core::test::elastic("Steel", 1000.0, 0.3));
    if (solid) {
        model.solidAssignments.push_back(
            {.elements = GroupRef{"body"}, .material = "Steel", .integration = integration});
    } else {
        model.planeAssignments.push_back({.elements = GroupRef{"body"},
                                          .state = PlaneState::PlaneStress,
                                          .material = "Steel",
                                          .integration = integration});
    }
    return model;
}

Model singleElement(ElementType type, const std::vector<Eigen::Vector3d>& nodes)
{
    return modelOf(buildMesh(nodes, {{.type = type, .nodes = sequence(nodes.size())}}));
}

std::vector<ModelIssue> issuesOf(const Model& model)
{
    return fem::core::validate(model);
}

std::string joined(const std::vector<ModelIssue>& issues)
{
    std::string text;
    for (const ModelIssue& issue : issues) {
        text += issue.message + "\n";
    }
    return text;
}

bool hasPart(const std::vector<ModelIssue>& issues, const std::string& part)
{
    return std::ranges::any_of(issues, [&part](const ModelIssue& issue) {
        return issue.message.find(part) != std::string::npos;
    });
}

} // namespace

TEST_CASE("REQ-028-09: the linear and quadratic 2D and 3D types are accepted",
          "[core][validation_quadratic]")
{
    for (const ElementType type :
         {ElementType::Tri3, ElementType::Quad4, ElementType::Tri6, ElementType::Quad8,
          ElementType::Quad9, ElementType::Tet4, ElementType::Wedge6, ElementType::Pyramid5,
          ElementType::Hex8, ElementType::Tet10, ElementType::Hex20, ElementType::Hex27,
          ElementType::Wedge15, ElementType::Wedge18, ElementType::Pyramid13}) {
        INFO(fem::core::elementTypeInfo(type).name);
        CHECK((fem::core::detail::isElasticityPlane(type) ||
               fem::core::detail::isElasticitySolid(type)));
        const auto issues = issuesOf(singleElement(type, referenceNodes(type)));
        INFO(joined(issues));
        CHECK(issues.empty());
    }
}

TEST_CASE("REQ-028-09: the other higher-order types are refused with the accepted list",
          "[core][validation_quadratic]")
{
    const auto issues =
        issuesOf(singleElement(ElementType::Tri10, referenceNodes(ElementType::Tri10)));
    CHECK(hasPart(issues, "Plane assignment 1: the element 1 is a Tri10: only the linear and "
                          "quadratic Tri3, Quad4, Tri6, Quad8 and Quad9 are supported as 2D "
                          "elements."));
    for (const ElementType type : {ElementType::Hex64, ElementType::Pyramid14}) {
        const std::string name(fem::core::elementTypeInfo(type).name);
        INFO(name);
        CHECK_FALSE(fem::core::detail::isElasticitySolid(type));
        const auto solid = issuesOf(singleElement(type, referenceNodes(type)));
        CHECK(hasPart(solid, "Solid assignment 1: the element 1 is a " + name +
                                 ": only the linear and quadratic Tet4, Wedge6, Pyramid5, Hex8, "
                                 "Tet10, Hex20, Hex27, Wedge15, Wedge18 and Pyramid13 are "
                                 "supported as 3D elements."));
        CHECK_FALSE(hasPart(solid, "feature 028"));
    }
}

TEST_CASE("REQ-028-07: a quadratic element with a non-positive Jacobian is refused",
          "[core][validation_quadratic]")
{
    SECTION("a Tet10 with a mid-edge node too close to a corner: at a node")
    {
        // Node 5 (index 4) is the middle of the edge 0-1; at 0.2 of it,
        // dx/dxi at the corner 0 is 4 (0.2) - 1 < 0, while the 4 points of the
        // rule stay positive.
        auto nodes = referenceNodes(ElementType::Tet10);
        REQUIRE(nodes[4].isApprox(Eigen::Vector3d(0.5, 0.0, 0.0)));
        nodes[4] = {0.2, 0.0, 0.0};
        const auto issues = issuesOf(singleElement(ElementType::Tet10, nodes));
        INFO(joined(issues));
        CHECK(hasPart(issues, "Solid assignment 1: the element 1 (a Tet10) is distorted or "
                              "inverted: its Jacobian determinant is zero or negative at its "
                              "node 1 (a mid-edge node may be too far from the middle of its "
                              "edge)."));
    }
    SECTION("a Tet10 with a mid-edge node past the opposite face")
    {
        auto nodes = referenceNodes(ElementType::Tet10);
        nodes[4] = {0.7, 0.7, 0.7};
        const auto issues = issuesOf(singleElement(ElementType::Tet10, nodes));
        INFO(joined(issues));
        CHECK(hasPart(issues, "Solid assignment 1: the element 1 (a Tet10) is distorted or "
                              "inverted: its Jacobian determinant is zero or negative at"));
    }
    SECTION("a Quad8 with a mid-edge node past the opposite side: at an integration point")
    {
        auto nodes = referenceNodes(ElementType::Quad8);
        REQUIRE(nodes[4].isApprox(Eigen::Vector3d(0.0, -1.0, 0.0)));
        nodes[4] = {0.0, 1.5, 0.0};
        const auto issues = issuesOf(singleElement(ElementType::Quad8, nodes));
        INFO(joined(issues));
        CHECK(hasPart(issues, "Plane assignment 1: the element 1 (a Quad8) is distorted or "
                              "inverted: its Jacobian determinant is zero or negative at an "
                              "integration point."));
    }
    SECTION("a Quad8 in the other orientation is accepted, as the linear ones")
    {
        auto nodes = referenceNodes(ElementType::Quad8);
        for (Eigen::Vector3d& x : nodes) {
            x.x() = -x.x();
        }
        CHECK(issuesOf(singleElement(ElementType::Quad8, nodes)).empty());
    }
    SECTION("an inverted Hex20")
    {
        auto nodes = referenceNodes(ElementType::Hex20);
        for (Eigen::Vector3d& x : nodes) {
            x.z() = -x.z();
        }
        CHECK(hasPart(issuesOf(singleElement(ElementType::Hex20, nodes)),
                      "the element 1 (a Hex20) is distorted or inverted"));
    }
    SECTION("the count of the other elements")
    {
        auto nodes = referenceNodes(ElementType::Quad8);
        nodes[4] = {0.0, 1.5, 0.0};
        auto second = nodes;
        for (Eigen::Vector3d& x : second) {
            x.x() += 5.0;
        }
        nodes.insert(nodes.end(), second.begin(), second.end());
        std::vector<int> other = sequence(8);
        for (int& node : other) {
            node += 8;
        }
        const Model model =
            modelOf(buildMesh(nodes, {{.type = ElementType::Quad8, .nodes = sequence(8)},
                                      {.type = ElementType::Quad8, .nodes = other}}));
        CHECK(hasPart(issuesOf(model), "integration point. 1 other element has the same "
                                       "problem."));
    }
}

TEST_CASE("REQ-028-11: a linear element on an edge of a quadratic one is a warning",
          "[core][validation_quadratic]")
{
    // A Tri6 (0, 0), (1, 0), (0, 1) and its neighbour across the edge
    // (1, 0)-(0, 1).
    std::vector<Eigen::Vector3d> nodes = {{0, 0, 0},   {1, 0, 0},     {0, 1, 0},
                                          {0.5, 0, 0}, {0.5, 0.5, 0}, {0, 0.5, 0},
                                          {1, 1, 0},   {1, 0.5, 0},   {0.5, 1, 0}};
    const Element tri6{.type = ElementType::Tri6, .nodes = {0, 1, 2, 3, 4, 5}};
    SECTION("a Tri3 next to a Tri6")
    {
        const Model model =
            modelOf(buildMesh(nodes, {tri6, {.type = ElementType::Tri3, .nodes = {1, 6, 2}}}));
        const auto issues = issuesOf(model);
        INFO(joined(issues));
        REQUIRE(issues.size() == 1);
        CHECK(issues[0].warning);
        CHECK(issues[0].message ==
              "1 linear element shares an edge with a quadratic element without its mid-edge node "
              "(for example the element 2): the mesh is not conforming there.");
    }
    SECTION("two Tri6 with the mid-edge node shared")
    {
        const Model model = modelOf(
            buildMesh(nodes, {tri6, {.type = ElementType::Tri6, .nodes = {1, 6, 2, 7, 8, 4}}}));
        const auto issues = issuesOf(model);
        INFO(joined(issues));
        CHECK(issues.empty());
    }
    SECTION("a Tet4 on an edge of a Tet10")
    {
        auto solid = referenceNodes(ElementType::Tet10);
        solid.emplace_back(1.0, 1.0, 1.0); // index 10, beyond the face 1-2-3
        const Model model =
            modelOf(buildMesh(solid, {{.type = ElementType::Tet10, .nodes = sequence(10)},
                                      {.type = ElementType::Tet4, .nodes = {1, 2, 3, 10}}}));
        const auto issues = issuesOf(model);
        INFO(joined(issues));
        CHECK(hasPart(issues, "1 linear element shares an edge with a quadratic element"));
    }
}

TEST_CASE("REQ-028-08: a singular stiffness with the reduced rule gets the hint",
          "[core][validation_quadratic]")
{
    // The quadratic elements cannot be analysed yet (their formulation comes
    // with another task of 028), so the hint is tested on its own here, and
    // the analysis of a singular linear model shows it does not appear
    // without a reduced rule.
    const std::string hint = "Reduced integration can leave spurious modes; try Full integration.";
    const auto quad8 = buildMesh(referenceNodes(ElementType::Quad8),
                                 {{.type = ElementType::Quad8, .nodes = sequence(8)}});
    CHECK(fem::core::detail::reducedIntegrationHint(modelOf(quad8, Integration::Reduced)) == hint);
    CHECK(fem::core::detail::reducedIntegrationHint(modelOf(quad8)).empty());
    const auto hex27 = buildMesh(referenceNodes(ElementType::Hex27),
                                 {{.type = ElementType::Hex27, .nodes = sequence(27)}});
    CHECK(fem::core::detail::reducedIntegrationHint(modelOf(hex27, Integration::Reduced)) == hint);
    // Reduced on types without a reduced rule: nothing to blame.
    const auto tri6 = buildMesh(referenceNodes(ElementType::Tri6),
                                {{.type = ElementType::Tri6, .nodes = sequence(6)}});
    CHECK(fem::core::detail::reducedIntegrationHint(modelOf(tri6, Integration::Reduced)).empty());
    const auto quad4 = buildMesh(referenceNodes(ElementType::Quad4),
                                 {{.type = ElementType::Quad4, .nodes = sequence(4)}});
    Model free = modelOf(quad4, Integration::Reduced);
    CHECK(fem::core::detail::reducedIntegrationHint(free).empty());
    // A Quad4 without supports: singular, and no hint.
    free.nodalForces.push_back(
        {.nodes = fem::core::NodeIds{{2}}, .force = Eigen::Vector3d(1.0, 0.0, 0.0)});
    for (const auto solver : {fem::core::SolverKind::Direct, fem::core::SolverKind::Iterative}) {
        const auto result = fem::core::runLinearStatic(free, {.solver = solver});
        REQUIRE_FALSE(result);
        INFO(result.error().message);
        CHECK(result.error().message.find("mechanism") != std::string::npos);
        CHECK(result.error().message.find(hint) == std::string::npos);
    }
}
