// Feature 014 (T05): the drawing and the model document in the project file
// (REQ-014-02, 03, 04; design §5.1 and §12 items 3 to 5). The round trip is
// checked by writing again the same text and by fields, with the numbers in
// bits.

#include "checked.hpp"
#include "json_codec.hpp"
#include "project_model.hpp"
#include "tree_text.hpp"

#include <fem/core/beam_element.hpp>
#include <fem/core/model.hpp>
#include <fem/core/section.hpp>
#include <fem/geom/drawing.hpp>
#include <fem/setup/document.hpp>

#include <catch2/catch_test_macros.hpp>

#include <Eigen/Core>
#include <bit>
#include <cstdint>
#include <limits>
#include <optional>
#include <string>
#include <utility>
#include <variant>
#include <vector>

using fem::io::detail::CodecError;
using fem::io::detail::Json;
using fem::io::detail::JsonReader;
using fem::io::detail::readDocument;
using fem::io::detail::readDrawing;
using fem::io::detail::writeDocument;
using fem::io::detail::writeDrawing;
namespace core = fem::core;
namespace geom = fem::geom;
namespace setup = fem::setup;
using Eigen::Vector2d;
using Eigen::Vector3d;

using fem::io::test::checked;

namespace {

constexpr double kOdd = 0.30000000000000004; // 0.1 + 0.2, not the shortest decimal
const double kInf = std::numeric_limits<double>::infinity();

bool sameBits(double a, double b)
{
    return std::bit_cast<std::uint64_t>(a) == std::bit_cast<std::uint64_t>(b);
}

bool sameBits(const Vector3d& a, const Vector3d& b)
{
    return sameBits(a.x(), b.x()) && sameBits(a.y(), b.y()) && sameBits(a.z(), b.z());
}

using fem::io::test::throughText;

setup::Targets fullTargets()
{
    return {.entities = {geom::EntityId{7}, geom::EntityId{3}},
            .groups = {{.name = "entity 7", .dimension = 1}, {.name = "base", .dimension = 0}},
            .elements = {12, -4, 9'000'000'000LL},
            .nodes = {1, 2},
            .meshGeneration = 5};
}

template <typename T>
const T& itemAs(const setup::Document& document, std::uint64_t id)
{
    const setup::Item* item = document.find(setup::ItemId{id});
    REQUIRE(item != nullptr);
    REQUIRE(std::holds_alternative<T>(*item));
    return std::get<T>(*item);
}

geom::Drawing sampleDrawing()
{
    geom::Drawing drawing;
    drawing.restore(
        {{.id = geom::EntityId{9},
          .shape = geom::LineEntity{.start = Vector3d(0, 0, 0), .end = Vector3d(6, kOdd, 0)}},
         {.id = geom::EntityId{4}, .shape = geom::PointEntity{.position = Vector3d(1, 2, -3)}},
         {.id = geom::EntityId{7},
          .shape = geom::PolylineEntity{.vertices = {Vector3d(0, 0, 0), Vector3d(0, 0, 4)},
                                        .closed = false}},
         {.id = geom::EntityId{8},
          .shape = geom::PolylineEntity{.vertices = {Vector3d(0, 0, 0), Vector3d(1, 0, 0),
                                                     Vector3d(1, 1, 0)},
                                        .closed = true}}},
        15);
    return drawing;
}

core::Section shapeSection(std::string name, core::SectionShape shape)
{
    core::Section section;
    section.name = std::move(name);
    section.shape = std::move(shape);
    return section;
}

setup::Document sampleDocument()
{
    std::vector<setup::Item> items;
    std::uint64_t id = 0;
    const auto next = [&id] { return setup::ItemId{++id}; };

    // 1: a material with every property and extra ones.
    const core::Material steel{.name = "S355",
                               .youngsModulus = 210e6,
                               .poissonsRatio = kOdd,
                               .density = 7.85,
                               .thermalExpansion = 1.2e-5,
                               .conductivity = std::nullopt,
                               .specificHeat = 460.0};
    items.emplace_back(setup::MaterialItem{
        .id = next(),
        .data = steel,
        .standard = "EN 1993-1-1",
        .grade = "S355",
        .properties = {{.key = "fy", .quantity = setup::quantity::kStress, .value = 355e3},
                       {.key = "G", .quantity = {.force = 1, .length = -2}, .value = 81e6}}});

    // 2 to 12: the ten shapes and a generic section.
    const std::vector<core::SectionShape> shapes{
        core::Rectangle{.b = 0.2, .h = 0.4},
        core::Circle{.d = kOdd},
        core::CircularTube{.d = 0.3, .t = 0.01},
        core::RectangularTube{.b = 0.2, .h = 0.3, .t = 0.008},
        core::ISection{.h = 0.3, .bf = 0.15, .tf = 0.0107, .tw = 0.0071},
        core::Angle{.b = 0.1, .h = 0.15, .t = 0.01},
        core::Channel{.h = 0.2, .bf = 0.075, .tf = 0.0115, .tw = 0.0085},
        core::Tee{.h = 0.1, .bf = 0.1, .tf = 0.011, .tw = 0.011},
        core::ThinWalled{
            .points = {Vector2d(0, 0), Vector2d(0.1, 0), Vector2d(0.1, 0.2)},
            .walls = {{.from = 0, .to = 1, .t = 0.01}, {.from = 1, .to = 2, .t = 0.02}}},
        core::SolidPolygon{
            .regions = {{.outline = {Vector2d(0, 0), Vector2d(1, 0), Vector2d(1, 1),
                                     Vector2d(0, 1)},
                         .holes = {{Vector2d(0.2, 0.2), Vector2d(0.4, 0.2), Vector2d(0.3, 0.4)}}},
                        {.outline = {Vector2d(2, 0), Vector2d(3, 0), Vector2d(2, 1)}, .holes = {}}},
            .meshSize = 0.05}};
    for (std::size_t k = 0; k < shapes.size(); ++k) {
        items.emplace_back(setup::SectionItem{
            .id = next(), .data = shapeSection("S" + std::to_string(k), shapes[k])});
    }
    core::Section generic;
    generic.name = "generic";
    generic.area = 1e-2;
    generic.inertiaY = 2e-5;
    generic.inertiaZ = 3e-5;
    generic.productOfInertia = -1e-6;
    generic.torsionConstant = 4e-7;
    generic.shearCentre = Vector2d(0.01, -kOdd);
    generic.shearAreaY = 5e-3;
    generic.shearAreaZ = 6e-3;
    generic.warpingConstant = 7e-9;
    generic.monosymmetryY = 0.1;
    generic.monosymmetryZ = -0.2;
    items.emplace_back(setup::SectionItem{.id = next(), .data = generic}); // 12

    // 13: a bar assignment with every option.
    core::Assignment assignment;
    assignment.kind = core::ElementKind::Beam3D;
    assignment.material = "S355";
    assignment.section = "S4";
    assignment.theory = core::BeamTheory::Timoshenko;
    assignment.reference = Vector3d(0, kOdd, 1);
    assignment.rollAngle = 0.25;
    assignment.warping = true;
    assignment.curved = core::CurvedFormulation::Isoparametric;
    items.emplace_back(
        setup::BarAssignment{.id = next(), .targets = fullTargets(), .data = assignment});

    // 14: connections: rigid (empty), released, a spring and an explicit rigid spring.
    core::EndConnection connection;
    connection.end = core::BarEnd::End;
    connection.stiffness = {std::nullopt, 0.0, 1e4, core::kRigid, std::nullopt, kOdd};
    items.emplace_back(
        setup::ConnectionItem{.id = next(), .targets = fullTargets(), .data = connection});

    // 15 to 17
    core::RigidOffset offset;
    offset.start = Vector3d(0.1, 0, 0);
    offset.end = Vector3d(-0.1, 0, kOdd);
    items.emplace_back(setup::OffsetItem{.id = next(), .targets = fullTargets(), .data = offset});
    core::ElasticFoundation foundation;
    foundation.translational = Vector3d(1e3, 2e3, 3e3);
    foundation.torsional = 4e2;
    items.emplace_back(
        setup::FoundationItem{.id = next(), .targets = fullTargets(), .data = foundation});
    core::WarpingEnd warping;
    warping.end = core::BarEnd::Start;
    warping.condition = core::WarpingCondition::Elastic;
    warping.stiffness = 12.5;
    items.emplace_back(
        setup::WarpingEndItem{.id = next(), .targets = fullTargets(), .data = warping});

    // 18: a support.
    items.emplace_back(
        setup::SupportItem{.id = next(),
                           .targets = fullTargets(),
                           .held = {true, true, true, false, false, true, false, true}});

    // 19: a load case, 20 to 27: its eight actions.
    const setup::ItemId loadCase = next();
    items.emplace_back(
        setup::LoadCase{.id = loadCase, .name = "Q", .standard = "EN 1990", .category = "B"});
    core::NodalForce nodal;
    nodal.force = Vector3d(1, -2, kOdd);
    nodal.moment = Vector3d(0, 0, 4);
    nodal.bimoment = 0.5;
    core::DistributedLoad distributed;
    distributed.axes = core::Axes::Local;
    distributed.startValue = Vector3d(0, -1, 0);
    distributed.endValue = Vector3d(0, -kOdd, 0);
    distributed.from = {.value = 0.5, .fraction = false};
    distributed.to = {.value = 2.5, .fraction = false};
    distributed.startTorque = 0.1;
    distributed.endTorque = 0.2;
    distributed.point = Vector2d(0.15, 0);
    core::ConcentratedLoad concentrated;
    concentrated.force = Vector3d(0, 0, -10);
    concentrated.moment = Vector3d(1, 0, 0);
    concentrated.at = {.value = kOdd, .fraction = true};
    core::TemperatureChange temperature;
    temperature.deltaT = 30;
    core::TemperatureGradient gradient;
    gradient.alongY = 10;
    gradient.alongZ = -5;
    core::InitialStrain strain;
    strain.strain = -1e-4;
    const std::vector<setup::Action> actions{
        nodal,        distributed,
        concentrated, setup::SelfWeight{.acceleration = Vector3d(0, 0, -9.81)},
        temperature,  gradient,
        strain,       setup::Settlement{.dof = core::DofType::Warp, .value = -0.01}};
    for (const auto& action : actions) {
        items.emplace_back(setup::LoadItem{
            .id = next(), .loadCase = loadCase, .targets = fullTargets(), .action = action});
    }

    // 28: a combination.
    items.emplace_back(setup::Combination{
        .id = next(), .name = "ULS", .terms = {{loadCase, 1.35}, {loadCase, kOdd}}});

    setup::Document document;
    document.restore(std::move(items), 40, setup::UnitSystem::NewtonMillimetre, loadCase,
                     {.type = setup::AnalysisType::SecondOrder,
                      .tolerance = 1e-9,
                      .maxIterations = 75,
                      .modes = 3});
    return document;
}

CodecError readError(const Json& document)
{
    const auto read = readDocument(JsonReader(document), setup::UnitSystem::KilonewtonMetre);
    REQUIRE_FALSE(read.has_value());
    return read.error();
}

} // namespace

TEST_CASE("a drawing goes to JSON and back", "[io][project]")
{
    const geom::Drawing drawing = sampleDrawing();
    const Json written = throughText(writeDrawing(drawing));
    CHECK(written.at("lastId") == 15);
    CHECK(written.at("entities").at(0).at("id") == 9);
    CHECK(written.at("entities").at(0).contains("line"));

    const auto read = readDrawing(JsonReader(written));
    REQUIRE(read.has_value());
    CHECK(read->lastId() == 15);
    REQUIRE(read->size() == 4);
    for (std::size_t i = 0; i < drawing.size(); ++i) {
        const geom::Entity& before = drawing.entities()[i];
        const geom::Entity& after = read->entities()[i];
        CHECK(after.id == before.id);
        CHECK(after.shape.index() == before.shape.index());
        const auto vertices = geom::verticesOf(after);
        const auto expected = geom::verticesOf(before);
        REQUIRE(vertices.size() == expected.size());
        for (std::size_t k = 0; k < vertices.size(); ++k) {
            CHECK(sameBits(vertices[k], expected[k]));
        }
    }
    CHECK(std::get<geom::PolylineEntity>(read->find(geom::EntityId{8})->shape).closed);
    CHECK_FALSE(std::get<geom::PolylineEntity>(read->find(geom::EntityId{7})->shape).closed);
    CHECK(throughText(writeDrawing(*read)).dump() == written.dump());

    // The tree with its binary blobs, as the binary format keeps it.
    const Json tree = writeDrawing(drawing);
    const auto fromTree = readDrawing(JsonReader(tree));
    REQUIRE(fromTree.has_value());
    CHECK(writeDrawing(*fromTree) == tree);
}

TEST_CASE("a bad drawing names the place of the fault", "[io][project]")
{
    const Json good = writeDrawing(sampleDrawing());

    Json repeated = good;
    repeated["entities"][1]["id"] = 9;
    auto read = readDrawing(JsonReader(repeated));
    REQUIRE_FALSE(read.has_value());
    CHECK(read.error().kind == CodecError::Kind::Inconsistent);
    CHECK(read.error().where == "/entities/1/id");

    Json zero = good;
    zero["entities"][0]["id"] = 0;
    read = readDrawing(JsonReader(zero));
    REQUIRE_FALSE(read.has_value());
    CHECK(read.error().kind == CodecError::Kind::Inconsistent);
    CHECK(read.error().where == "/entities/0/id");

    Json unknown = good;
    // Feature 016 made "circle" known.
    unknown["entities"][1] = {{"id", 4}, {"layer", 0}, {"torus", Json::object()}};
    read = readDrawing(JsonReader(unknown));
    REQUIRE_FALSE(read.has_value());
    CHECK(read.error().kind == CodecError::Kind::WrongType);
    CHECK(read.error().where == "/entities/1/torus");

    Json single = good;
    single["entities"][2]["polyline"]["vertices"] = Json::array({Json::array({0, 0, 0})});
    read = readDrawing(JsonReader(single));
    REQUIRE_FALSE(read.has_value());
    CHECK(read.error().kind == CodecError::Kind::Inconsistent);
    CHECK(read.error().where == "/entities/2/polyline/vertices");

    Json shortVector = good;
    shortVector["entities"][0]["line"]["end"] = Json::array({1, 2});
    read = readDrawing(JsonReader(shortVector));
    REQUIRE_FALSE(read.has_value());
    CHECK(read.error().kind == CodecError::Kind::WrongType);
    CHECK(read.error().where == "/entities/0/line/end");
}

TEST_CASE("a document goes to JSON and back", "[io][project]")
{
    const setup::Document document = sampleDocument();
    const Json written = throughText(writeDocument(document));
    const auto read = readDocument(JsonReader(written), setup::UnitSystem::NewtonMillimetre);
    REQUIRE(read.has_value());

    // The same text when written again: nothing lost, nothing added.
    CHECK(throughText(writeDocument(*read)).dump() == written.dump());
    // And the same tree, with its binary blobs, as the binary format keeps it.
    const Json tree = writeDocument(document);
    const auto fromTree = readDocument(JsonReader(tree), setup::UnitSystem::NewtonMillimetre);
    REQUIRE(fromTree.has_value());
    CHECK(writeDocument(*fromTree) == tree);

    CHECK(read->lastId() == 40);
    CHECK(read->units() == setup::UnitSystem::NewtonMillimetre);
    CHECK(read->activeCase() == setup::ItemId{19});
    CHECK(read->analysis() == document.analysis());
    REQUIRE(read->size() == document.size());
    for (std::size_t i = 0; i < document.size(); ++i) {
        CHECK(setup::idOf(read->items()[i]) == setup::idOf(document.items()[i]));
        CHECK(read->items()[i].index() == document.items()[i].index());
        const setup::Targets* targets = setup::targetsOf(read->items()[i]);
        const setup::Targets* expected = setup::targetsOf(document.items()[i]);
        REQUIRE((targets == nullptr) == (expected == nullptr));
        if (targets != nullptr) {
            CHECK(*targets == *expected);
        }
    }

    // A sample of fields, in bits.
    const auto& material = itemAs<setup::MaterialItem>(*read, 1);
    CHECK(material.data.name == "S355");
    CHECK(sameBits(checked(material.data.poissonsRatio), kOdd));
    CHECK_FALSE(material.data.conductivity.has_value());
    CHECK(material.standard == "EN 1993-1-1");
    REQUIRE(material.properties.size() == 2);
    CHECK(material.properties[0].quantity == setup::quantity::kStress);
    CHECK(material.properties[1].key == "G");

    const auto& circle = itemAs<setup::SectionItem>(*read, 3);
    REQUIRE(circle.data.shape.has_value());
    CHECK(sameBits(std::get<core::Circle>(checked(circle.data.shape)).d, kOdd));
    for (std::uint64_t id = 2; id <= 11; ++id) {
        const auto& before = itemAs<setup::SectionItem>(document, id);
        const auto& after = itemAs<setup::SectionItem>(*read, id);
        REQUIRE(after.data.shape.has_value());
        CHECK((before.data.shape && after.data.shape &&
               after.data.shape->index() == before.data.shape->index()));
        CHECK(after.data.name == before.data.name);
    }
    const auto& thin =
        std::get<core::ThinWalled>(checked(itemAs<setup::SectionItem>(*read, 10).data.shape));
    REQUIRE(thin.walls.size() == 2);
    CHECK(thin.walls[1].to == 2);
    CHECK(thin.walls[1].t == 0.02);
    const auto& polygon =
        std::get<core::SolidPolygon>(checked(itemAs<setup::SectionItem>(*read, 11).data.shape));
    REQUIRE(polygon.regions.size() == 2);
    REQUIRE(polygon.regions[0].holes.size() == 1);
    CHECK(polygon.regions[0].holes[0][2] == Vector2d(0.3, 0.4));
    CHECK(polygon.regions[1].holes.empty());
    CHECK(polygon.meshSize == 0.05);
    const auto& generic = itemAs<setup::SectionItem>(*read, 12);
    CHECK_FALSE(generic.data.shape.has_value());
    CHECK((generic.data.shearCentre && sameBits(generic.data.shearCentre->y(), -kOdd)));
    CHECK(generic.data.monosymmetryZ == -0.2);

    const auto& assignment = itemAs<setup::BarAssignment>(*read, 13);
    CHECK(assignment.data.kind == core::ElementKind::Beam3D);
    CHECK(assignment.data.theory == core::BeamTheory::Timoshenko);
    CHECK(assignment.data.curved == core::CurvedFormulation::Isoparametric);
    CHECK(assignment.data.warping);
    CHECK(sameBits(checked(assignment.data.reference), Vector3d(0, kOdd, 1)));

    const auto& connection = itemAs<setup::ConnectionItem>(*read, 14);
    CHECK(connection.data.end == core::BarEnd::End);
    CHECK_FALSE(connection.data.stiffness[0].has_value());
    CHECK(connection.data.stiffness[1] == 0.0);
    CHECK(connection.data.stiffness[3] == kInf); // the rigid spring, as "inf"
    CHECK(written.at("items").at(13).at("connection").at("data").at("stiffness").at(3) == "inf");
    CHECK(sameBits(checked(connection.data.stiffness[5]), kOdd));

    CHECK(sameBits(itemAs<setup::OffsetItem>(*read, 15).data.end, Vector3d(-0.1, 0, kOdd)));
    CHECK(itemAs<setup::FoundationItem>(*read, 16).data.torsional == 4e2);
    const auto& warping = itemAs<setup::WarpingEndItem>(*read, 17);
    CHECK(warping.data.condition == core::WarpingCondition::Elastic);
    CHECK(warping.data.stiffness == 12.5);
    CHECK(itemAs<setup::SupportItem>(*read, 18).held ==
          std::array<bool, core::kDofTypeCount>{true, true, true, false, false, true, false, true});
    CHECK(itemAs<setup::LoadCase>(*read, 19).category == "B");

    for (std::uint64_t id = 20; id <= 27; ++id) {
        const auto& before = itemAs<setup::LoadItem>(document, id);
        const auto& after = itemAs<setup::LoadItem>(*read, id);
        CHECK(after.loadCase == setup::ItemId{19});
        CHECK(after.action.index() == before.action.index());
    }
    const auto& distributed =
        std::get<core::DistributedLoad>(itemAs<setup::LoadItem>(*read, 21).action);
    CHECK(distributed.axes == core::Axes::Local);
    CHECK(sameBits(distributed.endValue, Vector3d(0, -kOdd, 0)));
    CHECK(distributed.to.value == 2.5);
    CHECK_FALSE(distributed.to.fraction);
    CHECK(distributed.point == Vector2d(0.15, 0));
    const auto& concentrated =
        std::get<core::ConcentratedLoad>(itemAs<setup::LoadItem>(*read, 22).action);
    CHECK_FALSE(concentrated.point.has_value());
    CHECK(sameBits(concentrated.at.value, kOdd));
    const auto& settlement = std::get<setup::Settlement>(itemAs<setup::LoadItem>(*read, 27).action);
    CHECK(settlement.dof == core::DofType::Warp);

    const auto& combination = itemAs<setup::Combination>(*read, 28);
    REQUIRE(combination.terms.size() == 2);
    CHECK(sameBits(combination.terms[1].second, kOdd));

    // Enumerations by name.
    CHECK(written.at("analysis").at("type") == "SecondOrder");
    CHECK(written.at("items").at(12).at("barAssignment").at("data").at("kind") == "Beam3D");
}

TEST_CASE("a document without an active case goes back without one", "[io][project]")
{
    const setup::Document document;
    const Json written = throughText(writeDocument(document));
    CHECK_FALSE(written.contains("activeCase"));
    const auto read = readDocument(JsonReader(written), setup::UnitSystem::PoundInch);
    REQUIRE(read.has_value());
    CHECK(read->size() == 0);
    CHECK_FALSE(read->activeCase().has_value());
    CHECK(read->units() == setup::UnitSystem::PoundInch);
    CHECK(read->analysis() == setup::AnalysisSettings{});
}

TEST_CASE("a bad document names the place of the fault", "[io][project]")
{
    const Json good = writeDocument(sampleDocument());

    Json repeated = good;
    repeated["items"][3]["id"] = 2;
    CodecError error = readError(repeated);
    CHECK(error.kind == CodecError::Kind::Inconsistent);
    CHECK(error.where == "/items/3/id");

    Json unknownKind = good;
    // Feature 024 made "spring" known.
    unknownKind["items"][0] = {{"id", 1}, {"shell", Json::object()}};
    error = readError(unknownKind);
    CHECK(error.kind == CodecError::Kind::WrongType);
    CHECK(error.where == "/items/0/shell");

    Json twoKinds = good;
    twoKinds["items"][18]["material"] = Json::object();
    error = readError(twoKinds);
    CHECK(error.kind == CodecError::Kind::WrongType);
    CHECK(error.where == "/items/18");

    Json unknownName = good;
    unknownName["items"][12]["barAssignment"]["data"]["theory"] = "Reissner";
    error = readError(unknownName);
    CHECK(error.kind == CodecError::Kind::WrongType);
    CHECK(error.where == "/items/12/barAssignment/data/theory");

    Json unknownShape = good;
    unknownShape["items"][1]["section"]["data"]["shape"] = {{"zSection", {{"h", 1}}}};
    error = readError(unknownShape);
    CHECK(error.kind == CodecError::Kind::WrongType);
    CHECK(error.where == "/items/1/section/data/shape/zSection");

    Json missing = good;
    missing["items"][19]["load"]["action"]["nodalForce"].erase("bimoment");
    error = readError(missing);
    CHECK(error.kind == CodecError::Kind::MissingField);
    CHECK(error.where == "/items/19/load/action/nodalForce/bimoment");

    Json badBlob = good;
    badBlob["items"][17]["support"]["targets"]["nodes"].get_binary().pop_back();
    error = readError(badBlob);
    CHECK(error.kind == CodecError::Kind::InvalidBlob);
    CHECK(error.where == "/items/17/support/targets/nodes");

    Json badActive = good;
    badActive["activeCase"] = 99;
    error = readError(badActive);
    CHECK(error.kind == CodecError::Kind::Inconsistent);
    CHECK(error.where == "/activeCase");

    Json shortSupport = good;
    shortSupport["items"][17]["support"]["held"] = Json::array({true});
    error = readError(shortSupport);
    CHECK(error.kind == CodecError::Kind::WrongType);
    CHECK(error.where == "/items/17/support/held");
}
