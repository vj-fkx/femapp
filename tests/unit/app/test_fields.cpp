#include "fields.hpp"
#include "time_function_text.hpp"

#include <fem/geom/solid.hpp>
#include <fem/geom/surface.hpp>
#include <fem/geom/ucs.hpp>
#include <fem/setup/editing.hpp>

#include <QStringList>

#include <catch2/catch_test_macros.hpp>

#include <Eigen/Geometry>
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

// Feature 026, T16 (REQ-026-17, 18): the mesh options of solids and the
// sweep of regions in the properties panel, without widgets.

namespace {

g::EntityId addBox(g::Drawing& drawing, const g::Vec3& corner, const g::Vec3& size)
{
    auto box = g::makeBox(g::WorkPlane{}, corner, size, 1e-9);
    REQUIRE(box.has_value());
    return addEntity(drawing, *box);
}

// The rectangle [x0, x1] x [y0, y1] in z = 0.
g::EntityId addRectangle(g::Drawing& drawing, double x0, double y0, double x1, double y1)
{
    const std::vector<g::Vec3> p{g::Vec3(x0, y0, 0.0), g::Vec3(x1, y0, 0.0), g::Vec3(x1, y1, 0.0),
                                 g::Vec3(x0, y1, 0.0)};
    g::RegionLoop loop;
    for (std::size_t k = 0; k < p.size(); ++k) {
        loop.push_back({.shape = g::LineEntity{.start = p[k], .end = p[(k + 1) % p.size()]}});
    }
    return addEntity(drawing, g::RegionEntity{.loops = {loop}});
}

const g::SolidMeshOptions& solidMeshOf(const g::Drawing& drawing, g::EntityId id)
{
    return std::get<g::SolidEntity>(drawing.find(id)->shape).mesh;
}

const g::RegionMeshOptions& regionMeshOf(const g::Drawing& drawing, g::EntityId id)
{
    return std::get<g::RegionEntity>(drawing.find(id)->shape).mesh;
}

// The sweep of a region the test requires.
g::RegionSweep sweepOf(const g::Drawing& drawing, g::EntityId id)
{
    return required(regionMeshOf(drawing, id).sweep);
}

bool hasField(const std::vector<EntityField>& fields, const char* label)
{
    return labelsOf(fields).contains(QString::fromLatin1(label));
}

// What the panel does with the entities `ids`.
struct Panel
{
    g::Drawing& drawing;
    std::vector<g::EntityId> ids;

    [[nodiscard]] std::vector<EntityField> fields() const
    {
        return fem::app::entityFieldsOf(drawing, ids);
    }
    [[nodiscard]] std::string text(const char* label) const { return textOf(fields(), label); }
    [[nodiscard]] int current(const char* label) const
    {
        return entityField(fields(), label).current;
    }
    // The number of entities changed; -1 when refused.
    [[nodiscard]] int applied(const std::optional<g::DrawingEdit>& edit) const
    {
        if (!edit.has_value()) {
            return -1;
        }
        const g::DrawingEdit made = edit.value_or(g::DrawingEdit{});
        if (!made.empty()) {
            drawing.apply(made);
        }
        return static_cast<int>(made.added.size());
    }
    [[nodiscard]] int type(const char* label, const char* typed) const
    {
        const auto all = fields();
        return applied(fem::app::meshOptionTextEdit(drawing, ids, entityField(all, label),
                                                    QString::fromUtf8(typed)));
    }
    [[nodiscard]] int choose(const char* label, int index) const
    {
        const auto all = fields();
        return applied(fem::app::entityChoiceEdit(drawing, ids, entityField(all, label), index));
    }
};

} // namespace

TEST_CASE("the mesh options of a solid", "[app][fields][sweep]")
{
    g::Drawing drawing;
    const g::EntityId box = addBox(drawing, g::Vec3::Zero(), g::Vec3(4.0, 2.0, 3.0));
    const Panel panel{.drawing = drawing, .ids = {box}};
    // All automatic; the ratio only with a grading.
    CHECK(labelsOf(panel.fields()).mid(7) ==
          QStringList{"Mesh type", "Mesh size", "Mesh element", "Start face mesh", "Layers",
                      "Layer grading", "Sweep mode", "Sweep direction"});
    CHECK(panel.current("Mesh type") == 0); // REQ-027-13: Sweep
    CHECK(panel.text("Mesh size") == "Auto");
    CHECK(entityField(panel.fields(), "Mesh element").choices ==
          QStringList{"Hexahedra", "Prisms"});
    CHECK(panel.current("Mesh element") == 0);
    CHECK(panel.current("Start face mesh") == 0);
    CHECK(panel.text("Layers") == "Auto");
    CHECK(panel.current("Layer grading") == 0);
    CHECK(panel.current("Sweep mode") == 0);
    CHECK(panel.text("Sweep direction") == "Auto");

    // The size: a number > 0, "Auto", or emptied for Auto.
    CHECK(panel.type("Mesh size", "0.25") == 1);
    CHECK(solidMeshOf(drawing, box).size == 0.25);
    CHECK(panel.text("Mesh size") == "0.25");
    CHECK(panel.type("Mesh size", "0.25") == 0); // the focus left the field
    for (const char* bad : {"0", "-1", "big", "nan", "inf", "0,5"}) {
        INFO(bad);
        CHECK(panel.type("Mesh size", bad) == -1);
    }
    CHECK(panel.type("Mesh size", "") == 1);
    CHECK_FALSE(solidMeshOf(drawing, box).size.has_value());

    CHECK(panel.choose("Mesh element", 1) == 1);
    CHECK(solidMeshOf(drawing, box).element == g::RegionElement::Tri);
    CHECK(panel.choose("Start face mesh", 1) == 1);
    CHECK(solidMeshOf(drawing, box).method == g::RegionMethod::Structured);

    // The layers: a whole number of 1 or more.
    CHECK(panel.type("Layers", "6") == 1);
    CHECK(solidMeshOf(drawing, box).layers.count == 6);
    for (const char* bad : {"0", "-2", "1.5", "many"}) {
        INFO(bad);
        CHECK(panel.type("Layers", bad) == -1);
    }
    CHECK(panel.type("Layers", "auto") == 1);
    CHECK_FALSE(solidMeshOf(drawing, box).layers.count.has_value());

    // The grading brings the ratio.
    CHECK(entityField(panel.fields(), "Layer grading").choices ==
          QStringList{"None", "Start", "End", "Both"});
    CHECK(panel.choose("Layer grading", 3) == 1);
    CHECK(solidMeshOf(drawing, box).layers.grading == g::LayerOptions::Grading::Both);
    CHECK(panel.text("Layer ratio") == "1");
    CHECK(panel.type("Layer ratio", "2.5") == 1);
    CHECK(solidMeshOf(drawing, box).layers.ratio == 2.5);
    CHECK(panel.type("Layer ratio", "0.5") == -1);
    CHECK(panel.type("Layer ratio", "") == -1); // it has no Auto
    CHECK(panel.choose("Layer grading", 0) == 1);
    CHECK_FALSE(hasField(panel.fields(), "Layer ratio"));
}

TEST_CASE("the sweep mode and direction of a solid", "[app][fields][sweep]")
{
    g::Drawing drawing;
    const g::EntityId box = addBox(drawing, g::Vec3::Zero(), g::Vec3(4.0, 2.0, 3.0));
    const Panel panel{.drawing = drawing, .ids = {box}};
    // A box is an extrusion along its three edges and never a revolution.
    CHECK(panel.choose("Sweep mode", 2) == -1);
    CHECK_FALSE(solidMeshOf(drawing, box).mode.has_value());
    CHECK(panel.choose("Sweep mode", 1) == 1);
    CHECK(solidMeshOf(drawing, box).mode == g::SweepKind::Extrusion);
    CHECK(panel.type("Sweep direction", "0,0,2") == 1);
    CHECK(required(solidMeshOf(drawing, box).direction).isApprox(g::Vec3::UnitZ()));
    CHECK(panel.text("Sweep direction") == "(0, 0, 1)");
    CHECK(panel.type("Sweep direction", "(0, 0, 1)") == 0);  // as shown
    CHECK(panel.type("Sweep direction", "(-1, 0, 0)") == 1); // either way round
    CHECK(panel.type("Sweep direction", "1 1 0") == -1);     // not an edge
    CHECK(panel.type("Sweep direction", "0,0,0") == -1);
    CHECK(panel.type("Sweep direction", "1") == -1);
    CHECK(panel.type("Sweep direction", "up") == -1);
    CHECK(required(solidMeshOf(drawing, box).direction).isApprox(-g::Vec3::UnitX()));

    // In the axes of the current UCS, turned 90 degrees about Z: its x is Y.
    drawing.setCurrentUcs(
        {.origin = g::Vec3(5.0, 0.0, 0.0), .x = g::Vec3::UnitY(), .y = -g::Vec3::UnitX()});
    CHECK(panel.text("Sweep direction") == "(0, 1, 0)");
    CHECK(panel.type("Sweep direction", "1,0") == 1);
    CHECK(required(solidMeshOf(drawing, box).direction).isApprox(g::Vec3::UnitY()));
    drawing.setCurrentUcs({});
    CHECK(panel.type("Sweep direction", "") == 1);
    CHECK_FALSE(solidMeshOf(drawing, box).direction.has_value());
    CHECK(panel.choose("Sweep mode", 0) == 1);
    CHECK_FALSE(solidMeshOf(drawing, box).mode.has_value());

    // A cylinder is both, about the same axis: the direction stays.
    auto cylinder = g::makeCylinder(g::Vec3(10.0, 0.0, 0.0), g::Vec3(10.0, 0.0, 3.0), 1.0,
                                    g::Vec3::UnitX(), 1e-9);
    REQUIRE(cylinder.has_value());
    const g::EntityId round = addEntity(drawing, *cylinder);
    const Panel other{.drawing = drawing, .ids = {round}};
    CHECK(other.choose("Sweep mode", 1) == 1);
    CHECK(other.type("Sweep direction", "0,0,1") == 1);
    CHECK(other.type("Sweep direction", "1,0,0") == -1);
    CHECK(other.choose("Sweep mode", 2) == 1);
    CHECK(solidMeshOf(drawing, round).mode == g::SweepKind::Revolution);
    CHECK(solidMeshOf(drawing, round).direction.has_value());

    // Both selected: a mode one of them refuses changes neither.
    const Panel both{.drawing = drawing, .ids = {box, round}};
    CHECK(both.current("Sweep mode") == -1);
    CHECK(both.choose("Sweep mode", 2) == -1);
    CHECK_FALSE(solidMeshOf(drawing, box).mode.has_value());
    CHECK(both.choose("Sweep mode", 1) == 2);
}

TEST_CASE("the mesh options of several solids", "[app][fields][sweep]")
{
    g::Drawing drawing;
    const g::EntityId a = addBox(drawing, g::Vec3::Zero(), g::Vec3(1.0, 2.0, 3.0));
    const g::EntityId b = addBox(drawing, g::Vec3(5.0, 0.0, 0.0), g::Vec3(1.0, 2.0, 3.0));
    const Panel first{.drawing = drawing, .ids = {a}};
    CHECK(first.type("Layers", "4") == 1);
    CHECK(first.choose("Layer grading", 1) == 1);
    CHECK(first.choose("Mesh element", 1) == 1);
    const Panel both{.drawing = drawing, .ids = {a, b}};
    // Varied values are empty; the ratio shows since one is graded.
    CHECK(both.text("Layers").empty());
    CHECK(both.current("Layer grading") == -1);
    CHECK(both.current("Mesh element") == -1);
    CHECK(both.text("Mesh size") == "Auto");
    CHECK(both.text("Layer ratio") == "1");
    CHECK(both.type("Layers", "") == 0); // left as it was
    CHECK(solidMeshOf(drawing, a).layers.count == 4);
    // One edit for both.
    CHECK(both.type("Layers", "7") == 2);
    CHECK(both.text("Layers") == "7");
    CHECK(both.type("Mesh size", "0.5") == 2);
    // A solid and a region: no mesh options.
    const g::EntityId region = addRectangle(drawing, 0.0, 10.0, 1.0, 11.0);
    CHECK(labelsOf(Panel{.drawing = drawing, .ids = {a, region}}.fields()) ==
          QStringList{"Type", "Layer", "Color"});
}

TEST_CASE("the extrusion of a region", "[app][fields][sweep]")
{
    g::Drawing drawing;
    // 4 x 2: the diagonal is 4.47, a tenth of it to one digit 0.4.
    const g::EntityId id = addRectangle(drawing, 1.0, 1.0, 5.0, 3.0);
    const Panel panel{.drawing = drawing, .ids = {id}};
    CHECK(entityField(panel.fields(), "Sweep").choices ==
          QStringList{"None", "Extrusion", "Revolution"});
    CHECK(panel.current("Sweep") == 0);
    CHECK(entityField(panel.fields(), "Mesh element").choices == QStringList{"Quad", "Tri"});
    for (const char* label : {"Sweep height", "Axis point", "Layers", "Layer grading"}) {
        CHECK_FALSE(hasField(panel.fields(), label));
    }

    REQUIRE(panel.choose("Sweep", 1) == 1);
    CHECK(sweepOf(drawing, id).vector.isApprox(g::Vec3(0.0, 0.0, 0.4)));
    CHECK(panel.current("Sweep") == 1);
    CHECK(panel.text("Sweep height") == "0.4");
    CHECK(entityField(panel.fields(), "Mesh element").choices ==
          QStringList{"Hexahedra", "Prisms"});
    CHECK_FALSE(hasField(panel.fields(), "Axis point"));
    CHECK(panel.choose("Mesh element", 1) == 1);
    CHECK(regionMeshOf(drawing, id).element == g::RegionElement::Tri);
    CHECK(panel.choose("Sweep", 1) == 0); // it has one: kept as it is

    // A height along the normal, either way, or a vector out of the plane.
    CHECK(panel.type("Sweep height", "-3") == 1);
    CHECK(sweepOf(drawing, id).vector.isApprox(g::Vec3(0.0, 0.0, -3.0)));
    CHECK(panel.text("Sweep height") == "-3");
    CHECK(panel.type("Sweep height", "1, 0, 2") == 1);
    CHECK(sweepOf(drawing, id).vector.isApprox(g::Vec3(1.0, 0.0, 2.0)));
    CHECK(panel.text("Sweep height") == "(1, 0, 2)");
    CHECK(panel.type("Sweep height", "0") == -1);
    CHECK(panel.type("Sweep height", "1, 1, 0") == -1); // in the plane
    CHECK(panel.type("Sweep height", "") == -1);
    CHECK(sweepOf(drawing, id).vector.isApprox(g::Vec3(1.0, 0.0, 2.0)));

    CHECK(panel.type("Layers", "5") == 1);
    CHECK(panel.choose("Layer grading", 2) == 1);
    CHECK(panel.type("Layer ratio", "3") == 1);
    const g::LayerOptions layers{
        .count = 5, .grading = g::LayerOptions::Grading::End, .ratio = 3.0};
    CHECK(sweepOf(drawing, id).layers == layers);
    // Another kind keeps the layers; None takes the sweep away.
    CHECK(panel.choose("Sweep", 2) == 1);
    CHECK(sweepOf(drawing, id).layers == layers);
    CHECK(panel.choose("Sweep", 0) == 1);
    CHECK_FALSE(regionMeshOf(drawing, id).sweep.has_value());
}

TEST_CASE("the revolution of a region", "[app][fields][sweep]")
{
    g::Drawing drawing;
    const g::EntityId id = addRectangle(drawing, 1.0, 1.0, 5.0, 3.0);
    const Panel panel{.drawing = drawing, .ids = {id}};
    // A full turn about the left edge of the box.
    REQUIRE(panel.choose("Sweep", 2) == 1);
    CHECK(sweepOf(drawing, id).kind == g::SweepKind::Revolution);
    CHECK((sweepOf(drawing, id).axisPoint - g::Vec3(1.0, 1.0, 0.0)).norm() < 1e-12);
    CHECK(sweepOf(drawing, id).axisDirection.isApprox(g::Vec3::UnitY()));
    CHECK(sweepOf(drawing, id).angle == 2.0 * std::numbers::pi);
    CHECK(panel.text("Axis point") == "(1, 1, 0)");
    CHECK(panel.text("Axis direction") == "(0, 1, 0)");
    CHECK(panel.text("Sweep angle") == "360°");
    CHECK_FALSE(hasField(panel.fields(), "Sweep height"));

    CHECK(panel.type("Sweep angle", "90") == 1);
    CHECK(std::abs(sweepOf(drawing, id).angle - std::numbers::pi / 2.0) < 1e-15);
    CHECK(panel.type("Sweep angle", "45°") == 1);
    CHECK(panel.text("Sweep angle") == "45°");
    for (const char* bad : {"0", "-90", "361", "x"}) {
        INFO(bad);
        CHECK(panel.type("Sweep angle", bad) == -1);
    }
    CHECK(panel.type("Axis point", "0,0") == 1);
    CHECK(sweepOf(drawing, id).axisPoint.norm() < 1e-12);
    CHECK(panel.type("Axis point", "3,0,0") == -1); // the axis would cross it
    CHECK(panel.type("Axis point", "0,0,1") == -1); // out of its plane
    CHECK(panel.type("Axis direction", "2,0,0") == 1);
    CHECK(sweepOf(drawing, id).axisDirection.isApprox(g::Vec3::UnitX()));
    CHECK(panel.type("Axis direction", "0,0,1") == -1);
    CHECK(panel.type("Axis direction", "0,0,0") == -1);

    // The axis is shown and typed in the current UCS.
    drawing.setCurrentUcs({.origin = g::Vec3(0.0, 1.0, 0.0)});
    CHECK(panel.text("Axis point") == "(0, -1, 0)");
    CHECK(panel.type("Axis point", "0,-2,0") == 1);
    CHECK((sweepOf(drawing, id).axisPoint - g::Vec3(0.0, -1.0, 0.0)).norm() < 1e-12);
}

TEST_CASE("the default sweep of a region out of the UCS plane", "[app][fields][sweep]")
{
    g::Drawing drawing;
    // A circle in the plane x = 7.
    const g::CircleEntity circle{
        .center = g::Vec3(7.0, 1.0, 2.0), .radius = 0.5, .normal = g::Vec3::UnitX()};
    const g::EntityId id = addEntity(
        drawing, g::RegionEntity{.normal = g::Vec3::UnitX(), .loops = {{{.shape = circle}}}});
    const Panel panel{.drawing = drawing, .ids = {id}};
    REQUIRE(panel.choose("Sweep", 1) == 1);
    // The box is 1 x 1: a tenth of 1.414 is 0.1.
    CHECK(sweepOf(drawing, id).vector.isApprox(g::Vec3(0.1, 0.0, 0.0)));
    REQUIRE(panel.choose("Sweep", 2) == 1);
    // The axis is in the plane, one radius from the center.
    const g::RegionSweep sweep = sweepOf(drawing, id);
    CHECK(std::abs(sweep.axisPoint.x() - 7.0) < 1e-12);
    CHECK(std::abs(sweep.axisDirection.x()) < 1e-12);
    const g::Vec3 toCenter = circle.center - sweep.axisPoint;
    CHECK(std::abs(toCenter.cross(sweep.axisDirection).norm() - 0.5) < 1e-9);
}

TEST_CASE("the sweeps of several regions", "[app][fields][sweep]")
{
    g::Drawing drawing;
    const g::EntityId a = addRectangle(drawing, 0.0, 0.0, 3.0, 4.0);    // diagonal 5: 0.5
    const g::EntityId b = addRectangle(drawing, 10.0, 0.0, 40.0, 40.0); // diagonal 50: 5
    const Panel first{.drawing = drawing, .ids = {a}};
    const Panel both{.drawing = drawing, .ids = {a, b}};
    REQUIRE(first.choose("Sweep", 1) == 1);
    // One swept, the other not: no data of the sweep, the 2D names.
    CHECK(both.current("Sweep") == -1);
    CHECK_FALSE(hasField(both.fields(), "Sweep height"));
    CHECK_FALSE(hasField(both.fields(), "Layers"));
    CHECK(entityField(both.fields(), "Mesh element").choices == QStringList{"Quad", "Tri"});
    REQUIRE(both.choose("Sweep", 1) == 1); // only the one without
    CHECK(sweepOf(drawing, a).vector.isApprox(g::Vec3(0.0, 0.0, 0.5)));
    CHECK(sweepOf(drawing, b).vector.isApprox(g::Vec3(0.0, 0.0, 5.0)));
    CHECK(both.text("Sweep height").empty());
    CHECK(both.type("Sweep height", "2") == 2);
    CHECK(both.text("Sweep height") == "2");
    // Of different kinds: only the layers.
    REQUIRE((Panel{.drawing = drawing, .ids = {b}}.choose("Sweep", 2)) == 1);
    CHECK_FALSE(hasField(both.fields(), "Sweep height"));
    CHECK_FALSE(hasField(both.fields(), "Sweep angle"));
    CHECK(both.type("Layers", "3") == 2);
    CHECK(sweepOf(drawing, b).layers.count == 3);
}

namespace {

// Feature 027: a plate 4 x 3 at z = 0, EDGESURF of four lines.
g::SurfaceEntity plate4x3()
{
    const auto line = [](const g::Vec3& a, const g::Vec3& b) {
        return g::EntityShape(g::LineEntity{.start = a, .end = b});
    };
    const std::vector<g::EntityShape> sides{
        line(g::Vec3(0, 0, 0), g::Vec3(4, 0, 0)), line(g::Vec3(4, 0, 0), g::Vec3(4, 3, 0)),
        line(g::Vec3(4, 3, 0), g::Vec3(0, 3, 0)), line(g::Vec3(0, 3, 0), g::Vec3(0, 0, 0))};
    auto made = g::edgeSurface(sides, 1e-9);
    REQUIRE(made.has_value());
    return made.value_or(g::SurfaceEntity{});
}

const g::SurfaceMeshOptions& surfaceMeshOf(const g::Drawing& drawing, g::EntityId id)
{
    return std::get<g::SurfaceEntity>(drawing.find(id)->shape).mesh;
}

} // namespace

TEST_CASE("REQ-027-11, 12: the fields and the mesh options of a surface", "[app][fields][surface]")
{
    g::Drawing drawing;
    const g::EntityId id = addEntity(drawing, plate4x3());
    const Panel panel{.drawing = drawing, .ids = {id}};
    CHECK(labelsOf(panel.fields()) == QStringList{"Type", "Layer", "Color", "Area", "Faces",
                                                  "Centroid", "Mesh size", "Mesh element",
                                                  "Mesh method"});
    CHECK(panel.text("Type") == "Surface");
    CHECK(panel.text("Area") == "12");
    CHECK(panel.text("Faces") == "1");
    CHECK(panel.text("Centroid") == "(2, 1.5, 0)");
    CHECK(entityField(panel.fields(), "Area").role == EntityFieldRole::Data);
    CHECK(entityField(panel.fields(), "Color").role == EntityFieldRole::Color);

    // The defaults: Auto, Tri, Free.
    CHECK(panel.text("Mesh size") == "Auto");
    CHECK(entityField(panel.fields(), "Mesh element").choices == QStringList{"Quad", "Tri"});
    CHECK(panel.current("Mesh element") == 1);
    CHECK(entityField(panel.fields(), "Mesh method").choices == QStringList{"Free", "Structured"});
    CHECK(panel.current("Mesh method") == 0);

    CHECK(panel.type("Mesh size", "0.5") == 1);
    CHECK(surfaceMeshOf(drawing, id).size == 0.5);
    CHECK(panel.type("Mesh size", "-1") == -1);
    CHECK(panel.choose("Mesh element", 0) == 1);
    CHECK(surfaceMeshOf(drawing, id).element == g::RegionElement::Quad);
    CHECK(panel.choose("Mesh method", 1) == 1);
    CHECK(surfaceMeshOf(drawing, id).method == g::RegionMethod::Structured);
    CHECK(panel.choose("Mesh method", 1) == 0); // nothing changes
    CHECK(panel.choose("Mesh method", 2) == -1);
    CHECK(panel.type("Mesh size", "auto") == 1);
    CHECK_FALSE(surfaceMeshOf(drawing, id).size.has_value());

    // Two surfaces: varied values empty, one edit for both.
    const g::EntityId other = addEntity(drawing, plate4x3());
    const Panel both{.drawing = drawing, .ids = {id, other}};
    CHECK(both.current("Mesh element") == -1);
    CHECK(both.choose("Mesh element", 1) == 1);
    CHECK(both.choose("Mesh method", 0) == 1);
    CHECK(both.type("Mesh size", "2") == 2);
    CHECK(both.text("Mesh size") == "2");
}

TEST_CASE("REQ-027-13: the mesh type of a solid", "[app][fields][surface]")
{
    g::Drawing drawing;
    const g::EntityId box = addBox(drawing, g::Vec3::Zero(), g::Vec3(4.0, 2.0, 3.0));
    const Panel panel{.drawing = drawing, .ids = {box}};
    CHECK(entityField(panel.fields(), "Mesh type").choices ==
          QStringList{"Sweep", "Surface", "Tetrahedra"});
    // REQ-037-01: of type Tetrahedra, only the size.
    CHECK(panel.choose("Mesh type", 2) == 1);
    CHECK(solidMeshOf(drawing, box).kind == g::SolidMeshKind::Tetrahedra);
    CHECK(labelsOf(panel.fields()).mid(7) == QStringList{"Mesh type", "Mesh size"});
    CHECK(panel.choose("Mesh type", 1) == 1);
    CHECK(solidMeshOf(drawing, box).kind == g::SolidMeshKind::Surface);
    // Of type Surface: the options of the mesh of its faces only.
    CHECK(labelsOf(panel.fields()).mid(7) ==
          QStringList{"Mesh type", "Mesh size", "Mesh element", "Mesh method"});
    CHECK(entityField(panel.fields(), "Mesh element").choices == QStringList{"Quad", "Tri"});
    CHECK(panel.choose("Mesh element", 1) == 1);
    CHECK(solidMeshOf(drawing, box).element == g::RegionElement::Tri);
    CHECK(panel.choose("Mesh method", 1) == 1);
    CHECK(solidMeshOf(drawing, box).method == g::RegionMethod::Structured);

    // With a solid of type Sweep, the sweep options again.
    const g::EntityId other = addBox(drawing, g::Vec3(6.0, 0.0, 0.0), g::Vec3(1.0, 1.0, 1.0));
    const Panel both{.drawing = drawing, .ids = {box, other}};
    CHECK(both.current("Mesh type") == -1);
    CHECK(hasField(both.fields(), "Sweep mode"));
    CHECK(both.choose("Mesh type", 0) == 1);
    CHECK(solidMeshOf(drawing, box).kind == g::SolidMeshKind::Sweep);
    CHECK(solidMeshOf(drawing, box).element == g::RegionElement::Tri); // kept
}

TEST_CASE("REQ-033-09: the fields of a nodal mass", "[app][fields][nodal_mass]")
{
    const s::Document document;
    s::Item item = s::NodalMassItem{.id = s::ItemId{1}, .targets = {}, .data = {}};
    const auto fields = fem::app::fieldsOf(item, document);
    REQUIRE(fields.size() == 4);
    const Field& mass = field(fields, "Mass");
    CHECK(mass.quantity == s::quantity::kMass);
    CHECK(mass.set(item, FieldValue{2.5}));
    CHECK_FALSE(mass.set(item, FieldValue{-1.0}));
    const Field& inertia = field(fields, "Inertia about z");
    CHECK(inertia.quantity == s::quantity::kMassInertia);
    CHECK(inertia.set(item, FieldValue{0.5}));
    CHECK_FALSE(inertia.set(item, FieldValue{-0.5}));
    CHECK(field(fields, "Inertia about x").set(item, FieldValue{0.25}));
    const auto& data = std::get<s::NodalMassItem>(item).data;
    CHECK(data.mass == 2.5);
    CHECK(data.inertia == Eigen::Vector3d(0.25, 0.0, 0.5));
}

TEST_CASE("REQ-034-05: the function of time in the fields of a load case", "[app][fields][time]")
{
    using Kind = c::TimeFunction::Kind;
    const s::Document document;
    s::Item wind = s::LoadCase{.id = s::ItemId{1}, .name = "W", .standard = {}, .category = {}};
    const auto shown = [&] {
        const auto fields = fem::app::fieldsOf(wind, document);
        const Field& time = field(fields, "Function of time");
        CHECK(time.kind == FieldKind::Info);
        return std::get<QString>(time.get(wind));
    };
    auto& loadCase = std::get<s::LoadCase>(wind);
    CHECK(shown() == QStringLiteral("Constant"));
    loadCase.time = {.kind = Kind::Step, .start = 0.1};
    CHECK(shown() == QStringLiteral("Step at 0.1 s"));
    loadCase.time = {.kind = Kind::HalfSine, .start = 0.5, .duration = 0.25};
    CHECK(shown() == QStringLiteral("Half-sine pulse from 0.5 s to 0.75 s"));
    loadCase.time = {.kind = Kind::Harmonic, .frequency = 2.5};
    CHECK(shown() == QStringLiteral("Harmonic of 2.5 Hz"));
    loadCase.time = {.kind = Kind::Table, .points = {{0.0, 0.0}, {1.0, 2.0}}};
    CHECK(shown() == QStringLiteral("Table of 2 points"));
    // Editing the other fields keeps it.
    const auto fields = fem::app::fieldsOf(wind, document);
    CHECK(field(fields, "Name").set(wind, FieldValue{QStringLiteral("Gust")}));
    CHECK(field(fields, "Standard").set(wind, FieldValue{1}));
    CHECK(std::get<s::LoadCase>(wind).name == "Gust");
    CHECK(std::get<s::LoadCase>(wind).time.points.size() == 2);
}

TEST_CASE("REQ-034-14: a pasted table of a function of time", "[app][fields][time]")
{
    using fem::app::parseTimeTable;
    using Points = std::vector<c::TimeFunction::Point>;
    const Points expected{{0.0, 0.5}, {0.25, -1.5}, {1.0, 2.0}};
    for (const char* text : {
             "0\t0.5\n0.25\t-1.5\n1\t2",                        // a spreadsheet
             "Time\tValue\r\n0\t0,5\r\n0,25\t-1,5\r\n1\t2\r\n", // with decimal commas
             "0;0,5\n0,25;-1,5\n1;2;\n",                        // CSV with semicolons
             "Time (s), Value\n0, 0.5\n0.25,-1.5\n1 , 2.0\n",   // CSV with commas
             "# a comment\n\n  0  0.5\n 0.25   -1.5\n 1 2\n",   // columns of spaces
             "0,0 0,5\n0,25 -1,5\n1 2\n",
         }) {
        INFO(text);
        const auto table = parseTimeTable(QString::fromUtf8(text));
        CHECK(table.problem.isEmpty());
        CHECK(table.points == expected);
    }
    // The first line refused, by its number.
    const auto problemOf = [](const char* text) {
        return parseTimeTable(QString::fromUtf8(text)).problem;
    };
    CHECK(problemOf("t v\n0 1\n\n1 2 3\n") ==
          QStringLiteral("Line 4: two columns were expected, the time and the value."));
    CHECK(problemOf("0 1\n1 x\n") == QStringLiteral("Line 2: \"x\" is not a number."));
    CHECK(problemOf("0 1\n1 inf\n") == QStringLiteral("Line 2: \"inf\" is not a number."));
    CHECK(problemOf("0 1\n2 1\n1 1\n") ==
          QStringLiteral("Line 3: the time is before the one of the line above."));
    CHECK(problemOf("0 1\n5\n").startsWith(QStringLiteral("Line 2:")));
    CHECK(problemOf("0 1\nTime Value\n").startsWith(QStringLiteral("Line 2:")));
    // Two equal times are a jump; the text of the points reads back the same.
    const Points jump{{0.0, 1.0 / 3.0}, {1e-7, 1.0}, {1e-7, -2.0}};
    CHECK(parseTimeTable(fem::app::timeTableText(jump)).points == jump);
    CHECK(parseTimeTable({}).points.empty());
}

TEST_CASE("REQ-034-14: the preview and the problems of a function of time", "[app][fields][time]")
{
    using Kind = c::TimeFunction::Kind;
    for (int k = 0; k < fem::app::timeFunctionNames().size(); ++k) {
        c::TimeFunction function{.kind = static_cast<Kind>(k),
                                 .start = 0.5,
                                 .duration = 2.0,
                                 .frequency = 3.0,
                                 .phase = 0.25,
                                 .points = {}};
        if (function.kind == Kind::Table) {
            CHECK(fem::app::timeFunctionProblem(function) ==
                  QStringLiteral("The table has no points."));
            function.points = {{0.5, 1.0}, {1.0, 1.0}, {1.0, 3.0}, {2.0, 0.0}};
        }
        CHECK(fem::app::timeFunctionProblem(function).isEmpty());
        const auto curve = fem::app::previewCurve(function);
        REQUIRE(curve.size() >= 2);
        CHECK(curve.front().time == 0.0);
        // The function itself between the corners, away from the jumps.
        for (std::size_t p = 1; p < curve.size(); ++p) {
            INFO(k << " " << p);
            const double length = curve[p].time - curve[p - 1].time;
            REQUIRE(length >= 0.0);
            if (length > 0.0) {
                const double middle = curve[p - 1].time + 0.5 * length;
                CHECK(std::abs(function.valueAt(middle) -
                               0.5 * (curve[p - 1].value + curve[p].value)) < 2e-3);
            }
        }
    }
    CHECK_FALSE(fem::app::timeFunctionProblem({.kind = Kind::Step, .start = -1.0}).isEmpty());
    CHECK_FALSE(fem::app::timeFunctionProblem({.kind = Kind::Ramp, .duration = 0.0}).isEmpty());
    CHECK_FALSE(
        fem::app::timeFunctionProblem({.kind = Kind::Harmonic, .frequency = 0.0}).isEmpty());
    CHECK(fem::app::exactNumber(fem::app::exactText(0.1 + 0.2)) == 0.1 + 0.2);
    CHECK_FALSE(fem::app::exactNumber(QStringLiteral("0,5")).has_value());
}

TEST_CASE("REQ-035-03: the fields of a shell assignment", "[app][fields][shell]")
{
    s::Document document;
    const auto edit =
        s::addItem(document, s::MaterialItem{.id = {},
                                             .data = {.name = "concrete", .youngsModulus = 3.0e7},
                                             .standard = {},
                                             .grade = {},
                                             .properties = {}});
    REQUIRE(edit.has_value());
    document.apply(*edit);
    s::Item item = fem::app::newShellAssignment(document);
    auto& shell = std::get<s::ShellAssignmentItem>(item);
    CHECK(shell.data.material == "concrete");
    CHECK(shell.data.thickness == 0.1); // m, in kN and m

    auto fields = fem::app::fieldsOf(item, document);
    CHECK(fields.size() == 4);
    const Field& thickness = field(fields, "Thickness");
    CHECK(thickness.quantity == s::quantity::kLength);
    CHECK(thickness.set(item, FieldValue{0.2}));
    CHECK(shell.data.thickness == 0.2);
    CHECK_FALSE(thickness.set(item, FieldValue{0.0}));
    CHECK(field(fields, "Flip the normal").set(item, FieldValue{true}));
    CHECK(shell.data.flip);

    // The local x: automatic, or from a direction, which is then a field.
    const Field& axis = field(fields, "Local x axis");
    CHECK(std::get<int>(axis.get(item)) == 0);
    CHECK(axis.set(item, FieldValue{1}));
    REQUIRE(shell.data.reference.has_value());
    fields = fem::app::fieldsOf(item, document);
    CHECK(fields.size() == 5);
    const Field& direction = field(fields, "Direction of x");
    CHECK(direction.set(item, FieldValue{Eigen::Vector3d(0, 1, 0)}));
    CHECK(shell.data.reference.value_or(Eigen::Vector3d::Zero()) == Eigen::Vector3d(0, 1, 0));
    CHECK_FALSE(direction.set(item, FieldValue{Eigen::Vector3d(0, 0, 0)}));
    CHECK(field(fields, "Local x axis").set(item, FieldValue{0}));
    CHECK_FALSE(shell.data.reference.has_value());
}

TEST_CASE("REQ-035-04: the fields of the loads of shells", "[app][fields][shell]")
{
    using fem::app::LoadKind;
    const s::Document document;
    const auto loadOf = [](LoadKind kind) -> s::Item {
        return s::LoadItem{.id = {},
                           .loadCase = {},
                           .targets = {},
                           .action = fem::app::newAction(kind, s::UnitSystem::KilonewtonMetre)};
    };
    s::Item edge = loadOf(LoadKind::ShellEdgeLoad);
    const auto fields = fem::app::fieldsOf(edge, document);
    CHECK(fields.size() == 3);
    CHECK(field(fields, "Axes").choices.size() == 2);
    CHECK(field(fields, "Axes").set(edge, FieldValue{1}));
    const Field& force = field(fields, "Force per length");
    CHECK(force.quantity == s::quantity::kForcePerLength);
    CHECK(force.set(edge, FieldValue{Eigen::Vector3d(1, 2, 3)}));
    CHECK(field(fields, "Moment per length, about the edge").set(edge, FieldValue{4.0}));
    CHECK(std::get<s::ShellEdgeLoad>(std::get<s::LoadItem>(edge).action) ==
          s::ShellEdgeLoad{
              .axes = c::ShellEdgeAxes::Local, .force = Eigen::Vector3d(1, 2, 3), .moment = 4.0});
    CHECK(fem::app::loadOnEdges(LoadKind::ShellEdgeLoad));

    s::Item gradient = loadOf(LoadKind::ShellGradient);
    const auto one = fem::app::fieldsOf(gradient, document);
    REQUIRE(one.size() == 1);
    CHECK(one.front().quantity == s::quantity::kGradient);
    CHECK(one.front().set(gradient, FieldValue{-20.0}));
    CHECK(std::get<c::ShellGradient>(std::get<s::LoadItem>(gradient).action).alongNormal == -20.0);
    CHECK(fem::app::loadGroupDimension(LoadKind::ShellGradient) == 2);
}
