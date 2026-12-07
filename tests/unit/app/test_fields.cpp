#include "fields.hpp"

#include <QStringList>

#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cmath>
#include <numbers>
#include <optional>
#include <span>
#include <string>
#include <utility>
#include <variant>
#include <vector>

// Feature 010, T15 (design §5.5): REQ-010-19. The fields of the items read
// and write them, and refuse invalid values, without widgets.

namespace {

// The value of an optional the test requires: REQUIRE, then value_or, so
// that static analysis sees the check (clang-tidy 19 on Linux).
template <typename T>
T required(const std::optional<T>& value)
{
    REQUIRE(value.has_value());
    return value.value_or(T{});
}

namespace s = fem::setup;
namespace c = fem::core;
using fem::app::Field;
using fem::app::FieldKind;
using fem::app::FieldValue;

const Field& field(const std::vector<Field>& fields, const char* label)
{
    const auto it = std::ranges::find_if(
        fields, [&](const Field& f) { return f.label.toStdString() == label; });
    REQUIRE(it != fields.end());
    return *it;
}

} // namespace

TEST_CASE("the fields of a material", "[app][fields]")
{
    const s::Document document;
    s::Item item = s::MaterialItem{
        .id = s::ItemId{1},
        .data = {.name = "steel", .youngsModulus = 2.1e8},
        .standard = "EN 1993-1-1",
        .grade = "S355",
        .properties = {{.key = "fy", .quantity = s::quantity::kStress, .value = 3.55e5}}};
    const auto fields = fem::app::fieldsOf(item, document);
    const Field& e = field(fields, "E");
    CHECK(e.kind == FieldKind::Number);
    CHECK(e.quantity == s::quantity::kStress);
    CHECK(std::get<double>(e.get(item)) == 2.1e8);
    CHECK(e.set(item, FieldValue{2.0e8}));
    CHECK(std::get<s::MaterialItem>(item).data.youngsModulus == 2.0e8);
    // A negative modulus is refused and leaves the item alone.
    CHECK_FALSE(e.set(item, FieldValue{-1.0}));
    CHECK(std::get<s::MaterialItem>(item).data.youngsModulus == 2.0e8);
    // Optional: empty clears it.
    CHECK(e.set(item, FieldValue{}));
    CHECK_FALSE(std::get<s::MaterialItem>(item).data.youngsModulus.has_value());
    CHECK(std::holds_alternative<std::monostate>(e.get(item)));
    // Poisson's ratio below 0.5.
    const Field& nu = field(fields, "ν");
    CHECK_FALSE(nu.set(item, FieldValue{0.6}));
    CHECK(nu.set(item, FieldValue{0.3}));
    // The extra property, with its quantity.
    const Field& fy = field(fields, "fy");
    CHECK(fy.quantity == s::quantity::kStress);
    CHECK(fy.set(item, FieldValue{3.0e5}));
    CHECK(std::get<s::MaterialItem>(item).properties.front().value == 3.0e5);
    // The name may not be empty; the standard is shown only.
    const Field& name = field(fields, "Name");
    CHECK_FALSE(name.set(item, FieldValue{QStringLiteral("  ")}));
    CHECK(name.set(item, FieldValue{QStringLiteral("S355")}));
    CHECK(field(fields, "Standard").kind == FieldKind::Info);
    CHECK(field(fields, "Standard").set == nullptr);
}

TEST_CASE("the fields of an assignment choose among the names", "[app][fields]")
{
    s::Document document;
    s::DocumentEdit edit;
    edit.added = {s::MaterialItem{.id = s::ItemId{1},
                                  .data = {.name = "steel"},
                                  .standard = {},
                                  .grade = {},
                                  .properties = {}},
                  s::MaterialItem{.id = s::ItemId{2},
                                  .data = {.name = "concrete"},
                                  .standard = {},
                                  .grade = {},
                                  .properties = {}},
                  s::SectionItem{.id = s::ItemId{3}, .data = {.name = "IPE"}}};
    document.apply(edit);
    s::Item item =
        s::BarAssignment{.id = s::ItemId{4},
                         .targets = {},
                         .data = {.elements = {}, .material = "concrete", .section = "gone"}};
    const auto fields = fem::app::fieldsOf(item, document);
    const Field& material = field(fields, "Material");
    REQUIRE(material.kind == FieldKind::Choice);
    CHECK(material.choices == QStringList{QStringLiteral("steel"), QStringLiteral("concrete")});
    CHECK(std::get<int>(material.get(item)) == 1);
    CHECK(material.set(item, FieldValue{0}));
    CHECK(std::get<s::BarAssignment>(item).data.material == "steel");
    CHECK_FALSE(material.set(item, FieldValue{5}));
    // A section that is not in the document is shown first.
    const Field& section = field(fields, "Section");
    CHECK(section.choices.front() == QStringLiteral("gone"));
    CHECK(std::get<int>(section.get(item)) == 0);
    // The kind, the warping flag.
    CHECK(field(fields, "Kind").set(item, FieldValue{3}));
    CHECK(std::get<s::BarAssignment>(item).data.kind == c::ElementKind::Beam3D);
    CHECK(field(fields, "Warping").set(item, FieldValue{true}));
    CHECK(std::get<s::BarAssignment>(item).data.warping);
}

TEST_CASE("the fields of loads and supports", "[app][fields]")
{
    const s::Document document;
    s::Item nodal =
        s::LoadItem{.id = s::ItemId{1},
                    .loadCase = s::ItemId{2},
                    .targets = {},
                    .action = c::NodalForce{.nodes = {}, .force = Eigen::Vector3d(1, 2, 3)}};
    const auto nodalFields = fem::app::fieldsOf(nodal, document);
    const Field& force = field(nodalFields, "Force");
    CHECK(force.kind == FieldKind::Vector);
    CHECK(force.quantity == s::quantity::kForce);
    CHECK(std::get<Eigen::Vector3d>(force.get(nodal)) == Eigen::Vector3d(1, 2, 3));
    CHECK(force.set(nodal, FieldValue{Eigen::Vector3d(0, 0, -5)}));
    CHECK(std::get<c::NodalForce>(std::get<s::LoadItem>(nodal).action).force.z() == -5.0);
    CHECK(field(nodalFields, "Moment").quantity == s::quantity::kMoment);

    // A settlement: the quantity of its value follows the dof.
    const s::Item down = s::LoadItem{.id = s::ItemId{3},
                                     .loadCase = s::ItemId{2},
                                     .targets = {},
                                     .action = s::Settlement{.dof = c::DofType::W, .value = -0.01}};
    CHECK(field(fem::app::fieldsOf(down, document), "Value").quantity == s::quantity::kLength);
    const s::Item turn =
        s::LoadItem{.id = s::ItemId{4},
                    .loadCase = s::ItemId{2},
                    .targets = {},
                    .action = s::Settlement{.dof = c::DofType::RX, .value = 0.001}};
    CHECK(field(fem::app::fieldsOf(turn, document), "Value").quantity == s::quantity::kNone);

    // A support: one flag per dof.
    s::Item support = s::SupportItem{.id = s::ItemId{5}, .targets = {}, .held = {}};
    const auto supportFields = fem::app::fieldsOf(support, document);
    CHECK(supportFields.size() == 7);
    CHECK(field(supportFields, "RZ").set(support, FieldValue{true}));
    CHECK(std::get<s::SupportItem>(support).held[static_cast<std::size_t>(c::DofType::RZ)]);

    // A load case: choosing another standard clears the category.
    s::Item office =
        s::LoadCase{.id = s::ItemId{6}, .name = "Office", .standard = "EN 1990", .category = "Q-B"};
    const auto caseFields = fem::app::fieldsOf(office, document);
    const Field& standard = field(caseFields, "Standard");
    const auto nbr = static_cast<int>(standard.choices.indexOf(QStringLiteral("ABNT NBR 8681")));
    REQUIRE(nbr > 0);
    const FieldValue psi = field(caseFields, "ψ0, ψ1, ψ2").get(office);
    REQUIRE(std::holds_alternative<QString>(psi));
    CHECK(std::get<QString>(psi) == QStringLiteral("0.7, 0.5, 0.3"));
    CHECK(standard.set(office, FieldValue{nbr}));
    CHECK(std::get<s::LoadCase>(office).standard == "ABNT NBR 8681");
    CHECK(std::get<s::LoadCase>(office).category.empty());
}

TEST_CASE("numbers typed in a field", "[app][fields]")
{
    CHECK(std::get<double>(required(fem::app::parseNumber(QStringLiteral(" 2.5e3 ")))) == 2500.0);
    CHECK(std::holds_alternative<std::monostate>(required(fem::app::parseNumber(QString()))));
    // The point is the decimal separator, whatever the locale.
    CHECK_FALSE(fem::app::parseNumber(QStringLiteral("2,5")).has_value());
    CHECK_FALSE(fem::app::parseNumber(QStringLiteral("abc")).has_value());
    CHECK(fem::app::formatNumber(0.1 + 0.2) == QStringLiteral("0.3"));
    CHECK(fem::app::formatNumber(210000.0) == QStringLiteral("210000"));
}

TEST_CASE("a truss assignment warns of buckling between its nodes", "[app][fields]")
{
    // Feature 010, T17: REQ-010-10.
    const s::Document document;
    const auto warning = [&](c::ElementKind kind) {
        const s::Item item =
            s::BarAssignment{.id = s::ItemId{1},
                             .targets = {},
                             .data = {.elements = {}, .kind = kind, .material = {}, .section = {}}};
        for (const Field& f : fem::app::fieldsOf(item, document)) {
            if (f.label.toStdString() == "Warning") {
                return std::get<QString>(f.get(item));
            }
        }
        return QString();
    };
    CHECK_FALSE(warning(c::ElementKind::Truss2D).isEmpty());
    CHECK_FALSE(warning(c::ElementKind::Truss3D).isEmpty());
    CHECK(warning(c::ElementKind::Beam3D).isEmpty());
}

TEST_CASE("the shortcuts of the supports", "[app][fields]")
{
    // Feature 010, T18: REQ-010-15.
    using fem::app::SupportPreset;
    const auto held = [](SupportPreset preset) {
        std::string dofs;
        const auto support = fem::app::supportOf(preset);
        for (const bool h : support.held) {
            dofs += h ? '1' : '0';
        }
        return dofs; // U V W RX RY RZ T Warp
    };
    CHECK(held(SupportPreset::Fixed) == "11111100");
    CHECK(held(SupportPreset::Pinned) == "11100000");
    CHECK(held(SupportPreset::Roller) == "01000000");
    CHECK(held(SupportPreset::Custom) == "00000000");
    // The support fields show what the shortcut holds.
    const s::Document document;
    const s::Item item = fem::app::supportOf(SupportPreset::Pinned);
    const auto fields = fem::app::fieldsOf(item, document);
    CHECK(std::get<bool>(field(fields, "W").get(item)));
    CHECK_FALSE(std::get<bool>(field(fields, "RZ").get(item)));
}

TEST_CASE("a new load of each action", "[app][fields]")
{
    // Feature 010, T19: REQ-010-16.
    using fem::app::LoadKind;
    for (const LoadKind kind : fem::app::kLoadKinds) {
        const s::Action action = fem::app::newAction(kind, s::UnitSystem::KilonewtonMetre);
        CHECK(static_cast<std::size_t>(action.index()) == static_cast<std::size_t>(kind));
        CHECK(fem::app::loadOnNodes(kind) ==
              (kind == LoadKind::Nodal || kind == LoadKind::Settlement));
    }
    // Gravity along -Y, in the units of the model.
    const auto mm = fem::app::newAction(LoadKind::SelfWeight, s::UnitSystem::NewtonMillimetre);
    CHECK(std::abs(std::get<s::SelfWeight>(mm).acceleration.y() + 9806.65) <= 1e-9);
    CHECK(std::get<s::SelfWeight>(mm).acceleration.x() == 0.0);
}

TEST_CASE("the terms of a combination from the factors typed", "[app][fields]")
{
    // Feature 010, T19: REQ-010-17.
    const std::vector<std::pair<s::ItemId, QString>> typed{{s::ItemId{1}, QStringLiteral("1.4")},
                                                           {s::ItemId{2}, QString()},
                                                           {s::ItemId{3}, QStringLiteral(" 1.5 ")},
                                                           {s::ItemId{4}, QStringLiteral("0")}};
    const auto terms = fem::app::termsOf(typed);
    REQUIRE(terms.has_value());
    CHECK(terms.value_or(std::vector<std::pair<s::ItemId, double>>{}) ==
          std::vector<std::pair<s::ItemId, double>>{{s::ItemId{1}, 1.4}, {s::ItemId{3}, 1.5}});
    const std::vector<std::pair<s::ItemId, QString>> wrong{{s::ItemId{1}, QStringLiteral("x")}};
    CHECK_FALSE(fem::app::termsOf(wrong).has_value());
}

// Feature 016, T36 (design §5.10): REQ-016-26, 27. The fields of the
// entities of the drawing: type, layer, color and the data of each kind;
// a mixed selection; the layer and color picked as one edit.

namespace {

namespace g = fem::geom;
using fem::app::EntityField;
using fem::app::EntityFieldRole;

g::EntityId addEntity(g::Drawing& drawing, g::EntityShape shape, g::LayerId layer = g::LayerId{},
                      std::optional<g::Color> color = std::nullopt)
{
    const g::EntityId id = drawing.nextId();
    drawing.apply(g::DrawingEdit{
        .removed = {},
        .added = {g::Entity{.id = id, .shape = std::move(shape), .layer = layer, .color = color}}});
    return id;
}

const EntityField& entityField(const std::vector<EntityField>& fields, const char* label)
{
    const auto it = std::ranges::find_if(
        fields, [&](const EntityField& f) { return f.label.toStdString() == label; });
    REQUIRE(it != fields.end());
    return *it;
}

std::string textOf(const std::vector<EntityField>& fields, const char* label)
{
    return entityField(fields, label).text.toStdString();
}

QStringList labelsOf(const std::vector<EntityField>& fields)
{
    QStringList labels;
    for (const EntityField& f : fields) {
        labels.append(f.label);
    }
    return labels;
}

} // namespace

TEST_CASE("the fields of each kind of entity", "[app][fields][entities]")
{
    g::Drawing drawing;
    const auto fieldsOf = [&](g::EntityShape shape) {
        const g::EntityId id = addEntity(drawing, std::move(shape));
        return fem::app::entityFieldsOf(drawing, std::span(&id, 1));
    };
    using L = QStringList;
    const auto head = [](const L& rest) { return L{"Type", "Layer", "Color"} + rest; };

    const auto point = fieldsOf(g::PointEntity{.position = g::Vec3(1.0, 2.0, 0.0)});
    CHECK(labelsOf(point) == head({"Position"}));
    CHECK(textOf(point, "Type") == "Point");
    CHECK(textOf(point, "Position") == "(1, 2, 0)");

    const auto line =
        fieldsOf(g::LineEntity{.start = g::Vec3::Zero(), .end = g::Vec3(3.0, 4.0, 0.0)});
    CHECK(labelsOf(line) == head({"Start", "End", "Length"}));
    CHECK(textOf(line, "End") == "(3, 4, 0)");
    CHECK(textOf(line, "Length") == "5");
    CHECK(entityField(line, "Length").quantity == s::quantity::kLength);

    const auto pline = fieldsOf(g::PolylineEntity{
        .vertices = {g::Vec3::Zero(), g::Vec3(2.0, 0.0, 0.0), g::Vec3(2.0, 1.0, 0.0)},
        .closed = true});
    CHECK(labelsOf(pline) == head({"Vertices", "Closed", "Length"}));
    CHECK(textOf(pline, "Vertices") == "3");
    CHECK(textOf(pline, "Closed") == "Yes");
    CHECK(textOf(pline, "Length").starts_with("5.236067977"));

    const auto circle = fieldsOf(g::CircleEntity{.center = g::Vec3(1.0, 1.0, 0.0), .radius = 2.0});
    CHECK(labelsOf(circle) == head({"Center", "Radius", "Length"}));
    CHECK(textOf(circle, "Radius") == "2");
    CHECK(textOf(circle, "Length") == "12.5663706144");

    const auto arc = fieldsOf(
        g::ArcEntity{.radius = 1.0, .startAngle = 0.0, .endAngle = std::numbers::pi / 2.0});
    CHECK(labelsOf(arc) == head({"Center", "Radius", "Start angle", "End angle", "Length"}));
    CHECK(textOf(arc, "End angle") == "90°");
    CHECK(textOf(arc, "Length") == "1.57079632679");

    const auto ellipse =
        fieldsOf(g::EllipseEntity{.majorAxis = g::Vec3(2.0, 0.0, 0.0), .ratio = 0.5});
    CHECK(labelsOf(ellipse) == head({"Center", "Major axis", "Ratio", "Length"}));
    CHECK(textOf(ellipse, "Ratio") == "0.5");
    CHECK(textOf(ellipse, "Length").starts_with("9.68844822"));

    g::SplineEntity spline{.degree = 1,
                           .controlPoints = {g::Vec3::Zero(), g::Vec3(1.0, 0.0, 0.0)},
                           .knots = {0.0, 0.0, 1.0, 1.0}};
    const auto curve = fieldsOf(spline);
    CHECK(labelsOf(curve) == head({"Degree", "Control points", "Fit points", "Closed", "Length"}));
    CHECK(textOf(curve, "Degree") == "1");
    CHECK(textOf(curve, "Control points") == "2");
    CHECK(textOf(curve, "Closed") == "No");
    CHECK(textOf(curve, "Length") == "1");

    // The layer and the color of one entity: its layer, and ByLayer.
    const EntityField& layer = entityField(line, "Layer");
    CHECK(layer.role == EntityFieldRole::Layer);
    CHECK(layer.choices == L{"0"});
    CHECK(layer.current == 0);
    const EntityField& color = entityField(line, "Color");
    CHECK(color.current == 0);
    CHECK(color.choices.front() == QStringLiteral("ByLayer"));
    CHECK(color.choices.back() == QStringLiteral("Other..."));
    CHECK(color.otherIndex == color.choices.size() - 1);
    // No entity: no field.
    const g::EntityId missing{999};
    CHECK(fem::app::entityFieldsOf(drawing, std::span(&missing, 1)).empty());
}

TEST_CASE("the fields of several entities are empty where they differ", "[app][fields][entities]")
{
    g::Drawing drawing;
    const auto beamsEdit = g::addLayer(drawing, "Beams", g::Color{});
    REQUIRE(beamsEdit.has_value());
    drawing.apply(*beamsEdit);
    const g::LayerId beams = beamsEdit->layersAdded.front().id;
    constexpr g::Color kRed{.r = 255, .g = 0, .b = 0};
    constexpr g::Color kOdd{.r = 10, .g = 20, .b = 30};

    const g::EntityId a = addEntity(drawing, g::CircleEntity{.radius = 1.0}, beams, kRed);
    const g::EntityId b = addEntity(
        drawing, g::CircleEntity{.center = g::Vec3(5.0, 0.0, 0.0), .radius = 1.0}, beams, kRed);
    const g::EntityId c =
        addEntity(drawing, g::LineEntity{.start = g::Vec3::Zero(), .end = g::Vec3(1.0, 0.0, 0.0)});
    const g::EntityId p = addEntity(drawing, g::PointEntity{}, g::LayerId{}, kOdd);

    // Two circles: the same type, layer, color and radius; not the center.
    const std::vector<g::EntityId> circles{a, b};
    const auto same = fem::app::entityFieldsOf(drawing, circles);
    CHECK(textOf(same, "Type") == "Circle");
    CHECK(textOf(same, "Center").empty());
    CHECK(textOf(same, "Radius") == "1");
    CHECK(entityField(same, "Layer").current == 1);
    const EntityField& red = entityField(same, "Color");
    REQUIRE(red.current > 0);
    CHECK(red.choices.at(red.current) == QStringLiteral("Red"));

    // A circle and a line: no type, layer nor color in common; the length
    // only.
    const std::vector<g::EntityId> mixed{a, c};
    const auto both = fem::app::entityFieldsOf(drawing, mixed);
    CHECK(labelsOf(both) == QStringList{"Type", "Layer", "Color", "Length"});
    CHECK(textOf(both, "Type").empty());
    CHECK(textOf(both, "Length").empty());
    CHECK(entityField(both, "Layer").current == -1);
    CHECK(entityField(both, "Color").current == -1);

    // With a point: no data at all. A color of its own is offered by value.
    const std::vector<g::EntityId> withPoint{c, p};
    CHECK(labelsOf(fem::app::entityFieldsOf(drawing, withPoint)) ==
          QStringList{"Type", "Layer", "Color"});
    const auto odd = fem::app::entityFieldsOf(drawing, std::span(&p, 1));
    const EntityField& own = entityField(odd, "Color");
    REQUIRE(own.current > 0);
    CHECK(own.choices.at(own.current) == QStringLiteral("10, 20, 30"));
    CHECK(own.current + 1 == own.otherIndex);
}

TEST_CASE("a layer or color picked is one edit of the entities", "[app][fields][entities]")
{
    g::Drawing drawing;
    const auto beamsEdit = g::addLayer(drawing, "Beams", g::Color{});
    REQUIRE(beamsEdit.has_value());
    drawing.apply(*beamsEdit);
    const g::EntityId a =
        addEntity(drawing, g::LineEntity{.start = g::Vec3::Zero(), .end = g::Vec3::UnitX()});
    const g::EntityId b =
        addEntity(drawing, g::LineEntity{.start = g::Vec3::Zero(), .end = g::Vec3::UnitY()});
    const std::vector<g::EntityId> ids{a, b};
    const auto fields = fem::app::entityFieldsOf(drawing, ids);

    const auto toBeams = fem::app::entityChoiceEdit(drawing, ids, entityField(fields, "Layer"), 1);
    REQUIRE(toBeams.has_value());
    drawing.apply(toBeams.value_or(g::DrawingEdit{}));
    CHECK(drawing.find(a)->layer == beamsEdit->layersAdded.front().id);
    CHECK(drawing.find(b)->layer == beamsEdit->layersAdded.front().id);
    drawing.revert(toBeams.value_or(g::DrawingEdit{}));
    CHECK(drawing.find(a)->layer == g::LayerId{});

    const EntityField& color = entityField(fields, "Color");
    const auto blue = fem::app::entityChoiceEdit(drawing, ids, color,
                                                 static_cast<int>(color.choices.indexOf("Blue")));
    REQUIRE(blue.has_value());
    drawing.apply(blue.value_or(g::DrawingEdit{}));
    CHECK(drawing.find(a)->color == g::Color{.r = 0, .g = 0, .b = 255});
    // The same again changes nothing; ByLayer takes the color away.
    CHECK(fem::app::entityChoiceEdit(drawing, ids, color,
                                     static_cast<int>(color.choices.indexOf("Blue")))
              .value_or(g::DrawingEdit{.removed = {},
                                       .added = {},
                                       .layersRemoved = {},
                                       .layersAdded = {},
                                       .current = std::pair(g::LayerId{}, g::LayerId{})})
              .empty());
    drawing.apply(fem::app::entityChoiceEdit(drawing, ids, color, 0).value_or(g::DrawingEdit{}));
    CHECK_FALSE(drawing.find(b)->color.has_value());
    // "Other..." and out of range: no edit.
    CHECK_FALSE(fem::app::entityChoiceEdit(drawing, ids, color, color.otherIndex).has_value());
    CHECK_FALSE(fem::app::entityChoiceEdit(drawing, ids, color, -1).has_value());
    CHECK_FALSE(
        fem::app::entityChoiceEdit(drawing, ids, entityField(fields, "Layer"), 5).has_value());
}
