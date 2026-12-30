#include "project_model.hpp"

#include "json_codec.hpp"

#include <fem/core/dof_map.hpp>
#include <fem/core/mesh.hpp>
#include <fem/core/modal_analysis.hpp>
#include <fem/core/model.hpp>
#include <fem/core/section.hpp>
#include <fem/core/time_function.hpp>
#include <fem/core/transient_analysis.hpp>
#include <fem/geom/dim_style.hpp>
#include <fem/geom/drawing.hpp>
#include <fem/geom/region.hpp>
#include <fem/geom/solid.hpp>
#include <fem/geom/solid_record.hpp>
#include <fem/geom/surface.hpp>
#include <fem/io/project.hpp>
#include <fem/setup/analysis_settings.hpp>
#include <fem/setup/document.hpp>
#include <fem/setup/units.hpp>

#include <Eigen/Core>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <initializer_list>
#include <numbers>
#include <optional>
#include <set>
#include <string>
#include <string_view>
#include <type_traits>
#include <utility>
#include <variant>
#include <vector>

namespace fem::io::detail {

// Feature 018 (design §5.9): the names of the enumerations of a dimension.
template <>
struct EnumNames<geom::DimensionKind>
{
    static constexpr std::array kNames{std::pair{geom::DimensionKind::Linear, "Linear"},
                                       std::pair{geom::DimensionKind::Aligned, "Aligned"},
                                       std::pair{geom::DimensionKind::Angular, "Angular"},
                                       std::pair{geom::DimensionKind::Radius, "Radius"},
                                       std::pair{geom::DimensionKind::Diameter, "Diameter"}};
};

template <>
struct EnumNames<geom::VisualStyle>
{
    static constexpr std::array kNames{
        std::pair{geom::VisualStyle::ShadedWithEdges, "ShadedWithEdges"},
        std::pair{geom::VisualStyle::Wireframe, "Wireframe"}};
};

template <>
struct EnumNames<geom::Anchor::Kind>
{
    static constexpr std::array kNames{std::pair{geom::Anchor::Kind::Grip, "Grip"},
                                       std::pair{geom::Anchor::Kind::Intersection, "Intersection"},
                                       std::pair{geom::Anchor::Kind::Radial, "Radial"}};
};

template <>
struct EnumNames<geom::Grip::Kind>
{
    static constexpr std::array kNames{std::pair{geom::Grip::Kind::End, "End"},
                                       std::pair{geom::Grip::Kind::Mid, "Mid"},
                                       std::pair{geom::Grip::Kind::Vertex, "Vertex"},
                                       std::pair{geom::Grip::Kind::Center, "Center"},
                                       std::pair{geom::Grip::Kind::Quadrant, "Quadrant"},
                                       std::pair{geom::Grip::Kind::AxisEnd, "AxisEnd"},
                                       std::pair{geom::Grip::Kind::FitPoint, "FitPoint"},
                                       std::pair{geom::Grip::Kind::ControlPoint, "ControlPoint"},
                                       std::pair{geom::Grip::Kind::Point, "Point"},
                                       std::pair{geom::Grip::Kind::Origin, "Origin"},
                                       std::pair{geom::Grip::Kind::DimensionLine, "DimensionLine"},
                                       std::pair{geom::Grip::Kind::DimensionText, "DimensionText"}};
};

// REQ-026-26: in small letters, as the other words of the mesh options.
template <>
struct EnumNames<geom::SweepKind>
{
    static constexpr std::array kNames{std::pair{geom::SweepKind::Extrusion, "extrusion"},
                                       std::pair{geom::SweepKind::Revolution, "revolution"}};
};

template <>
struct EnumNames<geom::LayerOptions::Grading>
{
    static constexpr std::array kNames{std::pair{geom::LayerOptions::Grading::None, "none"},
                                       std::pair{geom::LayerOptions::Grading::Start, "start"},
                                       std::pair{geom::LayerOptions::Grading::End, "end"},
                                       std::pair{geom::LayerOptions::Grading::Both, "both"}};
};

// Feature 034 (REQ-034-17): the functions of time and the transient analysis.
template <>
struct EnumNames<core::TimeFunction::Kind>
{
    static constexpr std::array kNames{std::pair{core::TimeFunction::Kind::Constant, "Constant"},
                                       std::pair{core::TimeFunction::Kind::Step, "Step"},
                                       std::pair{core::TimeFunction::Kind::Ramp, "Ramp"},
                                       std::pair{core::TimeFunction::Kind::Rectangle, "Rectangle"},
                                       std::pair{core::TimeFunction::Kind::Triangle, "Triangle"},
                                       std::pair{core::TimeFunction::Kind::HalfSine, "HalfSine"},
                                       std::pair{core::TimeFunction::Kind::Harmonic, "Harmonic"},
                                       std::pair{core::TimeFunction::Kind::Table, "Table"}};
};

template <>
struct EnumNames<setup::IntegrationChoice>
{
    static constexpr std::array kNames{std::pair{setup::IntegrationChoice::Newmark, "Newmark"},
                                       std::pair{setup::IntegrationChoice::Modal, "Modal"}};
};

template <>
struct EnumNames<setup::InitialChoice>
{
    static constexpr std::array kNames{std::pair{setup::InitialChoice::AtRest, "AtRest"},
                                       std::pair{setup::InitialChoice::Equilibrium, "Equilibrium"}};
};

template <>
struct EnumNames<setup::DampingChoice>
{
    static constexpr std::array kNames{
        std::pair{setup::DampingChoice::None, "None"},
        std::pair{setup::DampingChoice::Coefficients, "Coefficients"},
        std::pair{setup::DampingChoice::TwoRatios, "TwoRatios"},
        std::pair{setup::DampingChoice::ModalRatio, "ModalRatio"}};
};

namespace {

using Kind = CodecError::Kind;

template <class... Ts>
struct Overloaded : Ts...
{
    using Ts::operator()...;
};

// --- Small values --------------------------------------------------------------

template <int N>
Json writeVector(const Eigen::Matrix<double, N, 1>& vector)
{
    Json array = Json::array();
    for (int i = 0; i < N; ++i) {
        array.push_back(writeNumber(vector(i)));
    }
    return array;
}

template <int N>
Decoded<Eigen::Matrix<double, N, 1>> readVector(const JsonReader& value)
{
    FEM_IO_ASSIGN(count, value.size());
    if (count != static_cast<std::size_t>(N)) {
        return tl::unexpected(value.error(Kind::WrongType, "expected " + std::to_string(N) +
                                                               " numbers, found " +
                                                               std::to_string(count)));
    }
    Eigen::Matrix<double, N, 1> vector;
    for (int i = 0; i < N; ++i) {
        FEM_IO_ASSIGN(element, value.at(static_cast<std::size_t>(i)));
        FEM_IO_ASSIGN(number, element.number());
        vector(i) = number;
    }
    return vector;
}

template <int N>
Json writeVectors(const std::vector<Eigen::Matrix<double, N, 1>>& vectors)
{
    Json array = Json::array();
    for (const auto& vector : vectors) {
        array.push_back(writeVector<N>(vector));
    }
    return array;
}

template <int N>
Decoded<std::vector<Eigen::Matrix<double, N, 1>>> readVectors(const JsonReader& value)
{
    FEM_IO_ASSIGN(elements, value.elements());
    std::vector<Eigen::Matrix<double, N, 1>> vectors;
    vectors.reserve(elements.size());
    for (const JsonReader& element : elements) {
        FEM_IO_ASSIGN(vector, readVector<N>(element));
        vectors.push_back(vector);
    }
    return vectors;
}

// Fields of an object.
Decoded<double> numberAt(const JsonReader& object, std::string_view key)
{
    return object.at(key).and_then([](const JsonReader& r) { return r.number(); });
}

Decoded<std::string> stringAt(const JsonReader& object, std::string_view key)
{
    return object.at(key).and_then([](const JsonReader& r) { return r.string(); });
}

Decoded<bool> booleanAt(const JsonReader& object, std::string_view key)
{
    return object.at(key).and_then([](const JsonReader& r) { return r.boolean(); });
}

template <std::integral T>
Decoded<T> integerAt(const JsonReader& object, std::string_view key)
{
    return object.at(key).and_then([](const JsonReader& r) { return r.integer<T>(); });
}

template <NamedEnum E>
Decoded<E> enumAt(const JsonReader& object, std::string_view key)
{
    return object.at(key).and_then([](const JsonReader& r) { return r.enumeration<E>(); });
}

// REQ-028-24 (version 12): the integration of a 2D or 3D assignment,
// written only when not Full (the default, and what version 11 had).
void putIntegration(Json& data, core::Integration integration)
{
    if (integration != core::Integration::Full) {
        data["integration"] = writeEnum(integration);
    }
}

Decoded<core::Integration> integrationAt(const JsonReader& data)
{
    if (!data.has("integration")) {
        return core::Integration::Full;
    }
    return enumAt<core::Integration>(data, "integration");
}

template <int N>
Decoded<Eigen::Matrix<double, N, 1>> vectorAt(const JsonReader& object, std::string_view key)
{
    return object.at(key).and_then([](const JsonReader& r) { return readVector<N>(r); });
}

// An optional field: absent when empty.
void putOptional(Json& object, std::string_view key, const std::optional<double>& value)
{
    if (value) {
        object[std::string(key)] = writeNumber(*value);
    }
}

template <int N>
void putOptional(Json& object, std::string_view key,
                 const std::optional<Eigen::Matrix<double, N, 1>>& value)
{
    if (value) {
        object[std::string(key)] = writeVector<N>(*value);
    }
}

Decoded<std::optional<double>> optionalNumberAt(const JsonReader& object, std::string_view key)
{
    if (!object.has(key)) {
        return std::optional<double>{};
    }
    FEM_IO_ASSIGN(number, numberAt(object, key));
    return std::optional<double>{number};
}

template <int N>
Decoded<std::optional<Eigen::Matrix<double, N, 1>>> optionalVectorAt(const JsonReader& object,
                                                                     std::string_view key)
{
    using Vector = Eigen::Matrix<double, N, 1>;
    if (!object.has(key)) {
        return std::optional<Vector>{};
    }
    FEM_IO_ASSIGN(vector, vectorAt<N>(object, key));
    return std::optional<Vector>{vector};
}

Json writeNumbers(const std::vector<double>& numbers)
{
    Json array = Json::array();
    for (const double number : numbers) {
        array.push_back(writeNumber(number));
    }
    return array;
}

Decoded<std::vector<double>> readNumbers(const JsonReader& value)
{
    FEM_IO_ASSIGN(elements, value.elements());
    std::vector<double> numbers;
    numbers.reserve(elements.size());
    for (const JsonReader& element : elements) {
        FEM_IO_ASSIGN(number, element.number());
        numbers.push_back(number);
    }
    return numbers;
}

// An object of the form {"id": n, "<kind>": {...}}: the id and the kind.
// `extra` are the other keys it may have (the layer and color of an entity).
struct Tagged
{
    std::uint64_t id = 0;
    std::string kind;
    JsonReader body;
};

Decoded<Tagged> readTagged(const JsonReader& value,
                           std::initializer_list<std::string_view> extra = {})
{
    FEM_IO_ASSIGN(id, integerAt<std::uint64_t>(value, "id"));
    if (id == 0) {
        return tl::unexpected(value.errorAt("id", Kind::Inconsistent, "id 0 is not used"));
    }
    const auto present = static_cast<std::size_t>(
        std::ranges::count_if(extra, [&value](std::string_view key) { return value.has(key); }));
    if (value.value().size() != 2 + present) {
        return tl::unexpected(
            value.error(Kind::WrongType, "expected an id and a single kind of object"));
    }
    for (auto entry = value.value().begin(); entry != value.value().end(); ++entry) {
        if (entry.key() != "id" && std::ranges::find(extra, entry.key()) == extra.end()) {
            FEM_IO_ASSIGN(body, value.at(entry.key()));
            return Tagged{.id = id, .kind = entry.key(), .body = body};
        }
    }
    return tl::unexpected(value.error(Kind::WrongType, "expected a kind of object"));
}

CodecError unknownKind(const JsonReader& value, const std::string& kind)
{
    return value.errorAt(kind, Kind::WrongType, "unknown kind \"" + kind + "\"");
}

// --- The drawing -----------------------------------------------------------------

// Design §5.8 (REQ-019b-25): the tables of a solid's record, the numbers
// of each as a block (binary) or an array (text).
Json writeGeometries(const std::vector<geom::GeometryRecord>& table)
{
    Json out = Json::array();
    for (const geom::GeometryRecord& geometry : table) {
        out.push_back({{"kind", geometry.kind},
                       {"values", writeBlob<double>(geometry.values)},
                       {"ints", writeBlob<std::int32_t>(geometry.ints)}});
    }
    return out;
}

Json writeSolidRecord(const geom::SolidRecord& record)
{
    return {{"curves", writeGeometries(record.curves)},
            {"curves2d", writeGeometries(record.curves2d)},
            {"surfaces", writeGeometries(record.surfaces)},
            {"vertices", writeBlob<double>(record.vertices)},
            {"edgeValues", writeBlob<double>(record.edgeValues)},
            {"edges", writeBlob<std::int32_t>(record.edges)},
            {"faceTolerances", writeBlob<double>(record.faceTolerances)},
            {"faces", writeBlob<std::int32_t>(record.faces)},
            {"shells", writeBlob<std::int32_t>(record.shells)}};
}

// REQ-026-26: "layers" of a sweep, each key only when it is not the default;
// nothing for the default layers.
void putLayers(Json& object, const geom::LayerOptions& layers)
{
    if (layers == geom::LayerOptions{}) {
        return;
    }
    Json body = Json::object();
    if (layers.count) {
        body["count"] = *layers.count;
    }
    if (layers.grading != geom::LayerOptions::Grading::None) {
        body["grading"] = writeEnum(layers.grading);
    }
    if (layers.ratio != 1.0) {
        body["ratio"] = writeNumber(layers.ratio);
    }
    object["layers"] = std::move(body);
}

// REQ-026-26: the sweep of a region, with the fields of its kind.
Json writeRegionSweep(const geom::RegionSweep& sweep)
{
    Json object{{"kind", writeEnum(sweep.kind)}};
    if (sweep.kind == geom::SweepKind::Extrusion) {
        object["vector"] = writeVector<3>(sweep.vector);
    } else {
        object["axisPoint"] = writeVector<3>(sweep.axisPoint);
        object["axisDirection"] = writeVector<3>(sweep.axisDirection);
        object["angle"] = writeNumber(sweep.angle);
    }
    putLayers(object, sweep.layers);
    return object;
}

// REQ-026-26: the mesh options of a solid; each key only when it is not the
// default.
Json writeSolidMesh(const geom::SolidMeshOptions& mesh)
{
    Json object = Json::object();
    putOptional(object, "size", mesh.size);
    if (mesh.element == geom::RegionElement::Tri) {
        object["element"] = "tri";
    }
    if (mesh.method == geom::RegionMethod::Structured) {
        object["method"] = "structured";
    }
    putLayers(object, mesh.layers);
    if (mesh.mode) {
        object["mode"] = writeEnum(*mesh.mode);
    }
    putOptional<3>(object, "direction", mesh.direction);
    if (mesh.kind == geom::SolidMeshKind::Surface) {
        object["kind"] = "surface"; // REQ-027-29 (version 11)
    } else if (mesh.kind == geom::SolidMeshKind::Tetrahedra) {
        object["kind"] = "tetrahedra"; // REQ-037-12 (version 18)
    }
    return object;
}

// REQ-027-29: the mesh options of a surface; each key only when it is not
// the default (Tri, Free, no size).
Json writeSurfaceMesh(const geom::SurfaceMeshOptions& mesh)
{
    Json object = Json::object();
    putOptional(object, "size", mesh.size);
    if (mesh.element == geom::RegionElement::Quad) {
        object["element"] = "quad";
    }
    if (mesh.method == geom::RegionMethod::Structured) {
        object["method"] = "structured";
    }
    return object;
}

// REQ-021-25 (design 021 §5.12), REQ-022-21 (design 022 §5.10), REQ-026-26:
// the mesh options of a region; each key only when it is not the default.
Json writeRegionMesh(const geom::RegionMeshOptions& mesh)
{
    Json object = Json::object();
    if (!mesh.corners.empty()) {
        Json corners = Json::array();
        for (const geom::Vec3& corner : mesh.corners) {
            corners.push_back(writeVector<3>(corner));
        }
        object["corners"] = std::move(corners);
    }
    if (mesh.divisions) {
        object["divisions"] = Json::array({(*mesh.divisions)[0], (*mesh.divisions)[1]});
    }
    if (mesh.element == geom::RegionElement::Tri) {
        object["element"] = "tri";
    }
    if (mesh.method == geom::RegionMethod::Structured) {
        object["method"] = "structured";
    }
    if (mesh.size) {
        object["size"] = *mesh.size;
    }
    if (mesh.sweep) {
        object["sweep"] = writeRegionSweep(*mesh.sweep);
    }
    return object;
}

Json writeShape(const geom::EntityShape& shape)
{
    return std::visit(
        Overloaded{
            [](const geom::PointEntity& point) {
                return writeVariant("point", {{"position", writeVector<3>(point.position)}});
            },
            [](const geom::LineEntity& line) {
                return writeVariant("line", {{"start", writeVector<3>(line.start)},
                                             {"end", writeVector<3>(line.end)}});
            },
            [](const geom::PolylineEntity& polyline) {
                Json body{{"vertices", writeVectors<3>(polyline.vertices)},
                          {"closed", polyline.closed}};
                // Design 016 §5.9: only with an arc, so that a straight
                // polyline is written as in version 1.
                if (std::ranges::any_of(polyline.bulges,
                                        [](double bulge) { return bulge != 0.0; })) {
                    body["bulges"] = writeNumbers(polyline.bulges);
                    body["normal"] = writeVector<3>(polyline.normal);
                }
                return writeVariant("polyline", std::move(body));
            },
            [](const geom::CircleEntity& circle) {
                return writeVariant("circle", {{"center", writeVector<3>(circle.center)},
                                               {"radius", writeNumber(circle.radius)},
                                               {"normal", writeVector<3>(circle.normal)}});
            },
            [](const geom::ArcEntity& arc) {
                return writeVariant("arc", {{"center", writeVector<3>(arc.center)},
                                            {"radius", writeNumber(arc.radius)},
                                            {"normal", writeVector<3>(arc.normal)},
                                            {"startAngle", writeNumber(arc.startAngle)},
                                            {"endAngle", writeNumber(arc.endAngle)}});
            },
            [](const geom::EllipseEntity& ellipse) {
                return writeVariant("ellipse",
                                    {{"center", writeVector<3>(ellipse.center)},
                                     {"majorAxis", writeVector<3>(ellipse.majorAxis)},
                                     {"ratio", writeNumber(ellipse.ratio)},
                                     {"normal", writeVector<3>(ellipse.normal)},
                                     {"startParameter", writeNumber(ellipse.startParameter)},
                                     {"endParameter", writeNumber(ellipse.endParameter)}});
            },
            [](const geom::SplineEntity& spline) {
                return writeVariant("spline",
                                    {{"degree", spline.degree},
                                     {"controlPoints", writeVectors<3>(spline.controlPoints)},
                                     {"knots", writeNumbers(spline.knots)},
                                     {"weights", writeNumbers(spline.weights)},
                                     {"fitPoints", writeVectors<3>(spline.fitPoints)},
                                     {"closed", spline.closed}});
            },
            [](const geom::DimensionEntity& d) {
                // Design 018 §5.9: everything but the graphics.
                Json anchors = Json::array();
                for (const auto& a : d.anchors) {
                    if (!a) {
                        anchors.push_back(nullptr);
                        continue;
                    }
                    anchors.push_back({{"kind", writeEnum(a->kind)},
                                       {"entity", static_cast<std::uint64_t>(a->entity)},
                                       {"grip", writeEnum(a->grip)},
                                       {"index", static_cast<std::uint64_t>(a->index)},
                                       {"other", static_cast<std::uint64_t>(a->other)},
                                       {"angle", writeNumber(a->angle)}});
                }
                return writeVariant(
                    "dimension",
                    {{"kind", writeEnum(d.kind)},
                     {"normal", writeVector<3>(d.normal)},
                     {"xAxis", writeVector<3>(d.xAxis)},
                     {"origins", writeVectors<3>(d.origins)},
                     {"line", writeVector<3>(d.line)},
                     {"rotation", writeNumber(d.rotation)},
                     {"textAt", d.textAt ? writeVector<3>(*d.textAt) : Json(nullptr)},
                     {"textAngle", d.textAngle ? writeNumber(*d.textAngle) : Json(nullptr)},
                     {"text", d.text},
                     {"style", static_cast<std::uint32_t>(d.style)},
                     {"anchors", std::move(anchors)}});
            },
            [](const geom::RegionEntity& region) {
                // Design 019 §5.9: each edge its shape, as the entity
                // of that kind, and whether it is walked reversed.
                Json loops = Json::array();
                for (const geom::RegionLoop& loop : region.loops) {
                    Json edges = Json::array();
                    for (const geom::RegionEdge& edge : loop) {
                        Json object = writeShape(geom::edgeShape(edge));
                        object["reversed"] = edge.reversed;
                        edges.push_back(std::move(object));
                    }
                    loops.push_back(std::move(edges));
                }
                Json body{{"normal", writeVector<3>(region.normal)}, {"loops", std::move(loops)}};
                // REQ-021-25 (design 021 §5.12): the mesh options, only
                // when they are not the default ones.
                if (region.mesh != geom::RegionMeshOptions{}) {
                    body["mesh"] = writeRegionMesh(region.mesh);
                }
                return writeVariant("region", std::move(body));
            },
            [](const geom::SolidEntity& solid) -> Json {
                const auto record = geom::solidRecord(solid);
                if (!record) {
                    throw UnsavableSolid("a solid holds a geometry the project format cannot keep");
                }
                Json body = writeSolidRecord(*record);
                // REQ-026-26: only when they are not the default ones.
                if (solid.mesh != geom::SolidMeshOptions{}) {
                    body["mesh"] = writeSolidMesh(solid.mesh);
                }
                return writeVariant("solid", std::move(body));
            },
            [](const geom::SurfaceEntity& surface) -> Json {
                // REQ-027-29 (design §5.11): the record of the open shell,
                // as a solid's.
                const auto record = geom::surfaceRecord(surface);
                if (!record) {
                    throw UnsavableSolid(
                        "a surface holds a geometry the project format cannot keep");
                }
                Json body = writeSolidRecord(*record);
                if (surface.mesh != geom::SurfaceMeshOptions{}) {
                    body["mesh"] = writeSurfaceMesh(surface.mesh);
                }
                return writeVariant("surface", std::move(body));
            }},
        shape);
}

// Design 018 §5.9: an anchor, or null.
Decoded<std::optional<geom::Anchor>> readAnchor(const JsonReader& value)
{
    if (value.value().is_null()) {
        return std::optional<geom::Anchor>{};
    }
    FEM_IO_ASSIGN(kind, enumAt<geom::Anchor::Kind>(value, "kind"));
    FEM_IO_ASSIGN(entity, integerAt<std::uint64_t>(value, "entity"));
    FEM_IO_ASSIGN(grip, enumAt<geom::Grip::Kind>(value, "grip"));
    FEM_IO_ASSIGN(index, integerAt<std::uint64_t>(value, "index"));
    FEM_IO_ASSIGN(other, integerAt<std::uint64_t>(value, "other"));
    FEM_IO_ASSIGN(angle, numberAt(value, "angle"));
    if (!std::isfinite(angle)) {
        return tl::unexpected(value.errorAt("angle", Kind::Inconsistent, "must be finite"));
    }
    return std::optional<geom::Anchor>{geom::Anchor{.kind = kind,
                                                    .entity = geom::EntityId{entity},
                                                    .grip = grip,
                                                    .index = static_cast<std::size_t>(index),
                                                    .other = geom::EntityId{other},
                                                    .angle = angle}};
}

// A finite vector of length 1 (within rounding).
Decoded<geom::Vec3> unitAt(const JsonReader& body, std::string_view key)
{
    FEM_IO_ASSIGN(vector, vectorAt<3>(body, key));
    if (!vector.allFinite() || std::abs(vector.norm() - 1.0) > 1e-6) {
        return tl::unexpected(body.errorAt(key, Kind::Inconsistent, "must be a unit vector"));
    }
    return vector;
}

// Design 018 §5.9 (REQ-018-30): a dimension, with as many anchors as
// origins and the origins its kind has; its style and the entities of its
// anchors are checked with the drawing (readDrawing).
Decoded<geom::EntityShape> readDimension(const JsonReader& body)
{
    FEM_IO_ASSIGN(kind, enumAt<geom::DimensionKind>(body, "kind"));
    FEM_IO_ASSIGN(normal, unitAt(body, "normal"));
    FEM_IO_ASSIGN(xAxis, unitAt(body, "xAxis"));
    if (std::abs(normal.dot(xAxis)) > 1e-6) {
        return tl::unexpected(
            body.errorAt("xAxis", Kind::Inconsistent, "must be orthogonal to the normal"));
    }
    FEM_IO_ASSIGN(originsValue, body.at("origins"));
    FEM_IO_ASSIGN(origins, readVectors<3>(originsValue));
    const std::size_t count = kind == geom::DimensionKind::Angular ? 3 : 2;
    if (origins.size() != count) {
        return tl::unexpected(originsValue.error(Kind::Inconsistent,
                                                 "expected " + std::to_string(count) + " origins"));
    }
    FEM_IO_ASSIGN(line, vectorAt<3>(body, "line"));
    FEM_IO_ASSIGN(rotation, numberAt(body, "rotation"));
    std::optional<geom::Vec3> textAt;
    FEM_IO_ASSIGN(textAtValue, body.at("textAt"));
    if (!textAtValue.value().is_null()) {
        FEM_IO_ASSIGN(at, readVector<3>(textAtValue));
        textAt = at;
    }
    std::optional<double> textAngle;
    FEM_IO_ASSIGN(textAngleValue, body.at("textAngle"));
    if (!textAngleValue.value().is_null()) {
        FEM_IO_ASSIGN(angle, textAngleValue.number());
        textAngle = angle;
    }
    FEM_IO_ASSIGN(text, stringAt(body, "text"));
    FEM_IO_ASSIGN(style, integerAt<std::uint32_t>(body, "style"));
    FEM_IO_ASSIGN(anchorsValue, body.at("anchors"));
    FEM_IO_ASSIGN(anchorElements, anchorsValue.elements());
    if (anchorElements.size() != origins.size()) {
        return tl::unexpected(
            anchorsValue.error(Kind::Inconsistent, "expected one anchor (or null) per origin"));
    }
    std::vector<std::optional<geom::Anchor>> anchors;
    for (const JsonReader& element : anchorElements) {
        FEM_IO_ASSIGN(anchor, readAnchor(element));
        anchors.push_back(anchor);
    }
    return geom::DimensionEntity{.kind = kind,
                                 .normal = normal,
                                 .xAxis = xAxis,
                                 .origins = std::move(origins),
                                 .line = line,
                                 .rotation = rotation,
                                 .textAt = textAt,
                                 .textAngle = textAngle,
                                 .text = std::move(text),
                                 .style = geom::DimStyleId{style},
                                 .anchors = std::move(anchors)};
}

// A normal of a plane: not zero, finite.
Decoded<geom::Vec3> normalAt(const JsonReader& body)
{
    FEM_IO_ASSIGN(normal, vectorAt<3>(body, "normal"));
    if (!(normal.norm() > 0.0) || !normal.allFinite()) {
        return tl::unexpected(body.errorAt("normal", Kind::Inconsistent,
                                           "a normal must be a finite non-zero vector"));
    }
    return normal;
}

Decoded<double> radiusAt(const JsonReader& body)
{
    FEM_IO_ASSIGN(radius, numberAt(body, "radius"));
    if (!(radius > 0.0) || !std::isfinite(radius)) {
        return tl::unexpected(
            body.errorAt("radius", Kind::Inconsistent, "a radius must be finite and positive"));
    }
    return radius;
}

Decoded<geom::EntityShape> readPolyline(const JsonReader& body)
{
    FEM_IO_ASSIGN(verticesValue, body.at("vertices"));
    FEM_IO_ASSIGN(vertices, readVectors<3>(verticesValue));
    if (vertices.size() < 2) {
        return tl::unexpected(
            verticesValue.error(Kind::Inconsistent, "a polyline needs two vertices"));
    }
    FEM_IO_ASSIGN(closed, booleanAt(body, "closed"));
    geom::PolylineEntity polyline{.vertices = std::move(vertices), .closed = closed};
    if (body.has("bulges") || body.has("normal")) {
        FEM_IO_ASSIGN(bulgesValue, body.at("bulges"));
        FEM_IO_ASSIGN(bulges, readNumbers(bulgesValue));
        const std::size_t pieces = polyline.vertices.size() - (closed ? 0 : 1);
        if (bulges.size() != pieces) {
            return tl::unexpected(
                bulgesValue.error(Kind::Inconsistent, "expected one bulge for each piece"));
        }
        if (!std::ranges::all_of(bulges, [](double bulge) { return std::isfinite(bulge); })) {
            return tl::unexpected(bulgesValue.error(Kind::Inconsistent, "a bulge must be finite"));
        }
        FEM_IO_ASSIGN(normal, normalAt(body));
        polyline.bulges = std::move(bulges);
        polyline.normal = normal;
    }
    return polyline;
}

// Design 016 §5.9: the knots, weights and points must fit the degree.
Decoded<geom::EntityShape> readSpline(const JsonReader& body)
{
    FEM_IO_ASSIGN(degree, integerAt<int>(body, "degree"));
    if (degree < 1 || degree > 5) {
        return tl::unexpected(
            body.errorAt("degree", Kind::Inconsistent, "the degree must be from 1 to 5"));
    }
    FEM_IO_ASSIGN(pointsValue, body.at("controlPoints"));
    FEM_IO_ASSIGN(controlPoints, readVectors<3>(pointsValue));
    const auto order = static_cast<std::size_t>(degree) + 1;
    if (controlPoints.size() < order) {
        return tl::unexpected(pointsValue.error(
            Kind::Inconsistent, "a spline needs more control points than its degree"));
    }
    FEM_IO_ASSIGN(knotsValue, body.at("knots"));
    FEM_IO_ASSIGN(knots, readNumbers(knotsValue));
    if (knots.size() != controlPoints.size() + order) {
        return tl::unexpected(knotsValue.error(
            Kind::Inconsistent, "expected as many knots as the control points plus the degree "
                                "plus one"));
    }
    if (!std::ranges::all_of(knots, [](double knot) { return std::isfinite(knot); }) ||
        !std::ranges::is_sorted(knots) || !(knots[order - 1] < knots[knots.size() - order])) {
        return tl::unexpected(knotsValue.error(
            Kind::Inconsistent, "the knots must be finite, in order and span the curve"));
    }
    FEM_IO_ASSIGN(weightsValue, body.at("weights"));
    FEM_IO_ASSIGN(weights, readNumbers(weightsValue));
    if (!weights.empty() && weights.size() != controlPoints.size()) {
        return tl::unexpected(weightsValue.error(
            Kind::Inconsistent, "expected no weights or one for each control point"));
    }
    if (!std::ranges::all_of(weights,
                             [](double weight) { return weight > 0.0 && std::isfinite(weight); })) {
        return tl::unexpected(
            weightsValue.error(Kind::Inconsistent, "a weight must be finite and positive"));
    }
    FEM_IO_ASSIGN(fitValue, body.at("fitPoints"));
    FEM_IO_ASSIGN(fitPoints, readVectors<3>(fitValue));
    FEM_IO_ASSIGN(closed, booleanAt(body, "closed"));
    return geom::SplineEntity{.degree = degree,
                              .controlPoints = std::move(controlPoints),
                              .knots = std::move(knots),
                              .weights = std::move(weights),
                              .fitPoints = std::move(fitPoints),
                              .closed = closed};
}

Decoded<geom::EntityShape> readRegion(const JsonReader& body);
Decoded<geom::EntityShape> readSolid(const JsonReader& body);
Decoded<geom::EntityShape> readSurface(const JsonReader& body);

Decoded<geom::EntityShape> readShape(const std::string& kind, const JsonReader& body,
                                     const JsonReader& entity)
{
    if (kind == "point") {
        FEM_IO_ASSIGN(position, vectorAt<3>(body, "position"));
        return geom::PointEntity{.position = position};
    }
    if (kind == "line") {
        FEM_IO_ASSIGN(start, vectorAt<3>(body, "start"));
        FEM_IO_ASSIGN(end, vectorAt<3>(body, "end"));
        return geom::LineEntity{.start = start, .end = end};
    }
    if (kind == "polyline") {
        return readPolyline(body);
    }
    if (kind == "circle") {
        FEM_IO_ASSIGN(center, vectorAt<3>(body, "center"));
        FEM_IO_ASSIGN(radius, radiusAt(body));
        FEM_IO_ASSIGN(normal, normalAt(body));
        return geom::CircleEntity{.center = center, .radius = radius, .normal = normal};
    }
    if (kind == "arc") {
        FEM_IO_ASSIGN(center, vectorAt<3>(body, "center"));
        FEM_IO_ASSIGN(radius, radiusAt(body));
        FEM_IO_ASSIGN(normal, normalAt(body));
        FEM_IO_ASSIGN(startAngle, numberAt(body, "startAngle"));
        FEM_IO_ASSIGN(endAngle, numberAt(body, "endAngle"));
        return geom::ArcEntity{.center = center,
                               .radius = radius,
                               .normal = normal,
                               .startAngle = startAngle,
                               .endAngle = endAngle};
    }
    if (kind == "ellipse") {
        FEM_IO_ASSIGN(center, vectorAt<3>(body, "center"));
        FEM_IO_ASSIGN(majorAxis, vectorAt<3>(body, "majorAxis"));
        if (!(majorAxis.norm() > 0.0) || !majorAxis.allFinite()) {
            return tl::unexpected(body.errorAt("majorAxis", Kind::Inconsistent,
                                               "the major axis must be finite and non-zero"));
        }
        FEM_IO_ASSIGN(ratio, numberAt(body, "ratio"));
        const bool inRange = ratio > 0.0 && ratio <= 1.0; // false for NaN
        if (!inRange) {
            return tl::unexpected(
                body.errorAt("ratio", Kind::Inconsistent, "the ratio must be in (0, 1]"));
        }
        FEM_IO_ASSIGN(normal, normalAt(body));
        FEM_IO_ASSIGN(startParameter, numberAt(body, "startParameter"));
        FEM_IO_ASSIGN(endParameter, numberAt(body, "endParameter"));
        return geom::EllipseEntity{.center = center,
                                   .majorAxis = majorAxis,
                                   .ratio = ratio,
                                   .normal = normal,
                                   .startParameter = startParameter,
                                   .endParameter = endParameter};
    }
    if (kind == "spline") {
        return readSpline(body);
    }
    if (kind == "dimension") {
        return readDimension(body);
    }
    if (kind == "region") {
        return readRegion(body);
    }
    if (kind == "solid") {
        return readSolid(body);
    }
    if (kind == "surface") {
        return readSurface(body);
    }
    return tl::unexpected(unknownKind(entity, kind));
}

// Design 019 §5.9: an edge of a region, {"reversed": bool, "<kind>": {...}}
// with the kind a line, an arc, a circle, an ellipse or a spline.
Decoded<geom::RegionEdge> readEdge(const JsonReader& value)
{
    FEM_IO_ASSIGN(reversed, booleanAt(value, "reversed"));
    if (value.value().size() != 2) {
        return tl::unexpected(
            value.error(Kind::WrongType, "expected \"reversed\" and a single kind of curve"));
    }
    for (auto entry = value.value().begin(); entry != value.value().end(); ++entry) {
        if (entry.key() == "reversed") {
            continue;
        }
        const std::string& kind = entry.key();
        static constexpr std::array kCurves{"line", "arc", "circle", "ellipse", "spline"};
        if (std::ranges::find(kCurves, kind) == kCurves.end()) {
            return tl::unexpected(unknownKind(value, kind));
        }
        FEM_IO_ASSIGN(body, value.at(kind));
        FEM_IO_ASSIGN(shape, readShape(kind, body, value));
        auto edge = geom::asEdgeShape(shape);
        if (!edge) {
            return tl::unexpected(unknownKind(value, kind));
        }
        return geom::RegionEdge{.shape = std::move(*edge), .reversed = reversed};
    }
    return tl::unexpected(value.error(Kind::WrongType, "expected a kind of curve"));
}

// The element, the method and the size of the mesh options of a region or of
// a solid; a key that is not there leaves the default.
Decoded<void> readMeshElement(const JsonReader& value, geom::RegionElement& element)
{
    if (value.has("element")) {
        FEM_IO_ASSIGN(name, stringAt(value, "element"));
        if (name == "tri") {
            element = geom::RegionElement::Tri;
        } else if (name == "quad") {
            // REQ-027-29: the default of a surface is Tri.
            element = geom::RegionElement::Quad;
        } else {
            return tl::unexpected(
                value.errorAt("element", Kind::Inconsistent, R"(expected "quad" or "tri")"));
        }
    }
    return {};
}

Decoded<void> readMeshMethod(const JsonReader& value, geom::RegionMethod& method)
{
    if (value.has("method")) {
        FEM_IO_ASSIGN(name, stringAt(value, "method"));
        if (name == "structured") {
            method = geom::RegionMethod::Structured;
        } else if (name != "free") {
            return tl::unexpected(
                value.errorAt("method", Kind::Inconsistent, R"(expected "free" or "structured")"));
        }
    }
    return {};
}

Decoded<void> readMeshSize(const JsonReader& value, std::optional<double>& target)
{
    if (value.has("size")) {
        FEM_IO_ASSIGN(size, numberAt(value, "size"));
        if (!std::isfinite(size) || size <= 0.0) {
            return tl::unexpected(
                value.errorAt("size", Kind::Inconsistent, "the size must be finite and > 0"));
        }
        target = size;
    }
    return {};
}

// REQ-026-26: at least one layer, a finite ratio of at least 1.
Decoded<geom::LayerOptions> layersAt(const JsonReader& object)
{
    geom::LayerOptions layers;
    if (!object.has("layers")) {
        return layers;
    }
    FEM_IO_ASSIGN(value, object.at("layers"));
    if (value.has("count")) {
        FEM_IO_ASSIGN(count, integerAt<int>(value, "count"));
        if (count < 1) {
            return tl::unexpected(
                value.errorAt("count", Kind::Inconsistent, "the layers must be at least 1"));
        }
        layers.count = count;
    }
    if (value.has("grading")) {
        FEM_IO_ASSIGN(grading, enumAt<geom::LayerOptions::Grading>(value, "grading"));
        layers.grading = grading;
    }
    if (value.has("ratio")) {
        FEM_IO_ASSIGN(ratio, numberAt(value, "ratio"));
        if (!std::isfinite(ratio) || ratio < 1.0) {
            return tl::unexpected(
                value.errorAt("ratio", Kind::Inconsistent, "the ratio must be finite and >= 1"));
        }
        layers.ratio = ratio;
    }
    return layers;
}

// REQ-026-26: a finite non-zero vector made unit; one that already is, to
// the rounding, stays bit for bit.
Decoded<geom::Vec3> directionAt(const JsonReader& body, std::string_view key)
{
    FEM_IO_ASSIGN(direction, vectorAt<3>(body, key));
    const double norm = direction.norm();
    if (!(norm > 0.0) || !std::isfinite(norm)) {
        return tl::unexpected(
            body.errorAt(key, Kind::Inconsistent, "a direction must be a finite non-zero vector"));
    }
    constexpr double kUnit = 1e-14;
    return std::abs(norm - 1.0) <= kUnit ? direction : geom::Vec3(direction / norm);
}

// REQ-026-26: the sweep of a region, with the fields of its kind.
Decoded<geom::RegionSweep> readRegionSweep(const JsonReader& value)
{
    geom::RegionSweep sweep;
    FEM_IO_ASSIGN(kind, enumAt<geom::SweepKind>(value, "kind"));
    sweep.kind = kind;
    if (kind == geom::SweepKind::Extrusion) {
        FEM_IO_ASSIGN(vector, vectorAt<3>(value, "vector"));
        if (!(vector.norm() > 0.0) || !vector.allFinite()) {
            return tl::unexpected(value.errorAt("vector", Kind::Inconsistent,
                                                "a sweep needs a finite non-zero vector"));
        }
        sweep.vector = vector;
    } else {
        FEM_IO_ASSIGN(point, vectorAt<3>(value, "axisPoint"));
        if (!point.allFinite()) {
            return tl::unexpected(value.errorAt("axisPoint", Kind::Inconsistent,
                                                "the point of the axis must be finite"));
        }
        FEM_IO_ASSIGN(direction, directionAt(value, "axisDirection"));
        FEM_IO_ASSIGN(angle, numberAt(value, "angle"));
        constexpr double kTurn = 2.0 * std::numbers::pi;
        if (!(angle > 0.0) || angle > kTurn) {
            return tl::unexpected(value.errorAt("angle", Kind::Inconsistent,
                                                "the angle must be > 0 and at most one turn"));
        }
        sweep.axisPoint = point;
        sweep.axisDirection = direction;
        sweep.angle = angle;
    }
    FEM_IO_ASSIGN(layers, layersAt(value));
    sweep.layers = layers;
    return sweep;
}

// REQ-026-26: the mesh options of a solid.
Decoded<geom::SolidMeshOptions> readSolidMesh(const JsonReader& value)
{
    geom::SolidMeshOptions mesh;
    FEM_IO_TRY(readMeshSize(value, mesh.size));
    FEM_IO_TRY(readMeshElement(value, mesh.element));
    FEM_IO_TRY(readMeshMethod(value, mesh.method));
    FEM_IO_ASSIGN(layers, layersAt(value));
    mesh.layers = layers;
    if (value.has("mode")) {
        FEM_IO_ASSIGN(mode, enumAt<geom::SweepKind>(value, "mode"));
        mesh.mode = mode;
    }
    if (value.has("direction")) {
        FEM_IO_ASSIGN(direction, directionAt(value, "direction"));
        mesh.direction = direction;
    }
    if (value.has("kind")) { // REQ-027-29 (version 11)
        FEM_IO_ASSIGN(kind, stringAt(value, "kind"));
        if (kind == "surface") {
            mesh.kind = geom::SolidMeshKind::Surface;
        } else if (kind == "tetrahedra") { // REQ-037-12 (version 18)
            mesh.kind = geom::SolidMeshKind::Tetrahedra;
        } else if (kind != "sweep") {
            return tl::unexpected(value.errorAt("kind", Kind::Inconsistent,
                                                R"(expected "sweep", "surface" or "tetrahedra")"));
        }
    }
    return mesh;
}

// REQ-021-25 (design 021 §5.12): the mesh options of a region: 0, 3 or 4
// corners, divisions of at least 1, the element "quad" or "tri";
// REQ-022-21: the method "free" or "structured", a finite size > 0;
// REQ-026-26: the sweep.
Decoded<geom::RegionMeshOptions> readRegionMesh(const JsonReader& value)
{
    geom::RegionMeshOptions mesh;
    if (value.has("corners")) {
        FEM_IO_ASSIGN(cornersValue, value.at("corners"));
        FEM_IO_ASSIGN(corners, readVectors<3>(cornersValue));
        if (corners.size() != 0 && corners.size() != 3 && corners.size() != 4) {
            return tl::unexpected(
                cornersValue.error(Kind::Inconsistent, "a region has 3 or 4 corners"));
        }
        for (const geom::Vec3& corner : corners) {
            if (!corner.allFinite()) {
                return tl::unexpected(
                    cornersValue.error(Kind::Inconsistent, "the corners must be finite"));
            }
        }
        mesh.corners = std::move(corners);
    }
    if (value.has("divisions")) {
        FEM_IO_ASSIGN(divisionsValue, value.at("divisions"));
        FEM_IO_ASSIGN(items, divisionsValue.elements());
        if (items.size() != 2) {
            return tl::unexpected(
                divisionsValue.error(Kind::Inconsistent, "expected two divisions"));
        }
        std::array<int, 2> divisions{};
        for (std::size_t k = 0; k < 2; ++k) {
            FEM_IO_ASSIGN(n, items[k].integer<int>());
            if (n < 1) {
                return tl::unexpected(
                    items[k].error(Kind::Inconsistent, "the divisions must be at least 1"));
            }
            divisions.at(k) = n;
        }
        mesh.divisions = divisions;
    }
    FEM_IO_TRY(readMeshElement(value, mesh.element));
    FEM_IO_TRY(readMeshMethod(value, mesh.method));
    FEM_IO_TRY(readMeshSize(value, mesh.size));
    if (value.has("sweep")) { // version 10
        FEM_IO_ASSIGN(sweepValue, value.at("sweep"));
        FEM_IO_ASSIGN(sweep, readRegionSweep(sweepValue));
        mesh.sweep = sweep;
    }
    return mesh;
}

Decoded<geom::EntityShape> readRegion(const JsonReader& body)
{
    FEM_IO_ASSIGN(normal, normalAt(body));
    FEM_IO_ASSIGN(loopsValue, body.at("loops"));
    FEM_IO_ASSIGN(loops, loopsValue.elements());
    if (loops.empty()) {
        return tl::unexpected(loopsValue.error(Kind::Inconsistent, "a region needs an outer loop"));
    }
    geom::RegionEntity region{.normal = normal.normalized(), .loops = {}};
    region.loops.reserve(loops.size());
    for (const JsonReader& loopValue : loops) {
        FEM_IO_ASSIGN(edges, loopValue.elements());
        if (edges.empty()) {
            return tl::unexpected(loopValue.error(Kind::Inconsistent, "a loop needs an edge"));
        }
        geom::RegionLoop loop;
        loop.reserve(edges.size());
        for (const JsonReader& edgeValue : edges) {
            FEM_IO_ASSIGN(edge, readEdge(edgeValue));
            loop.push_back(std::move(edge));
        }
        region.loops.push_back(std::move(loop));
    }
    if (body.has("mesh")) {
        FEM_IO_ASSIGN(meshValue, body.at("mesh"));
        FEM_IO_ASSIGN(mesh, readRegionMesh(meshValue));
        region.mesh = std::move(mesh);
    }
    return region;
}

template <BlobElement T>
Decoded<std::vector<T>> blobAt(const JsonReader& body, std::string_view key)
{
    FEM_IO_ASSIGN(value, body.at(key));
    return value.blob<T>();
}

Decoded<std::vector<geom::GeometryRecord>> readGeometries(const JsonReader& body,
                                                          std::string_view key)
{
    FEM_IO_ASSIGN(value, body.at(key));
    FEM_IO_ASSIGN(elements, value.elements());
    std::vector<geom::GeometryRecord> table;
    table.reserve(elements.size());
    for (const JsonReader& element : elements) {
        FEM_IO_ASSIGN(kind, integerAt<std::uint8_t>(element, "kind"));
        FEM_IO_ASSIGN(values, blobAt<double>(element, "values"));
        FEM_IO_ASSIGN(ints, blobAt<std::int32_t>(element, "ints"));
        table.push_back({.kind = kind, .values = std::move(values), .ints = std::move(ints)});
    }
    return table;
}

// Design 019b §5.8: the tables of the record of a solid or of a surface.
Decoded<geom::SolidRecord> readRecord(const JsonReader& body)
{
    geom::SolidRecord record;
    FEM_IO_ASSIGN(curves, readGeometries(body, "curves"));
    FEM_IO_ASSIGN(curves2d, readGeometries(body, "curves2d"));
    FEM_IO_ASSIGN(surfaces, readGeometries(body, "surfaces"));
    FEM_IO_ASSIGN(vertices, blobAt<double>(body, "vertices"));
    FEM_IO_ASSIGN(edgeValues, blobAt<double>(body, "edgeValues"));
    FEM_IO_ASSIGN(edges, blobAt<std::int32_t>(body, "edges"));
    FEM_IO_ASSIGN(faceTolerances, blobAt<double>(body, "faceTolerances"));
    FEM_IO_ASSIGN(faces, blobAt<std::int32_t>(body, "faces"));
    FEM_IO_ASSIGN(shells, blobAt<std::int32_t>(body, "shells"));
    record.curves = std::move(curves);
    record.curves2d = std::move(curves2d);
    record.surfaces = std::move(surfaces);
    record.vertices = std::move(vertices);
    record.edgeValues = std::move(edgeValues);
    record.edges = std::move(edges);
    record.faceTolerances = std::move(faceTolerances);
    record.faces = std::move(faces);
    record.shells = std::move(shells);
    return record;
}

// The reasons of RecordProblem, at the node of the entity.
constexpr std::array kRecordWhy{"a kind of geometry not known",
                                "an index or a count out of its table", "not a valid solid"};

// Design §5.8 (REQ-019b-25): the record, then the solid it describes; a
// record that does not make a valid solid is refused at its node.
Decoded<geom::EntityShape> readSolid(const JsonReader& body)
{
    FEM_IO_ASSIGN(record, readRecord(body));
    geom::SolidMeshOptions mesh; // version 10 (REQ-026-26)
    if (body.has("mesh")) {
        FEM_IO_ASSIGN(meshValue, body.at("mesh"));
        FEM_IO_ASSIGN(options, readSolidMesh(meshValue));
        mesh = options;
    }
    auto solid = geom::solidFromRecord(record);
    if (!solid) {
        return tl::unexpected(
            body.error(Kind::Inconsistent, kRecordWhy.at(static_cast<std::size_t>(solid.error()))));
    }
    solid->mesh = mesh;
    return geom::EntityShape(std::move(*solid));
}

// REQ-027-29 (design §5.11): the record of an open shell, then the surface
// it describes, and the mesh options.
Decoded<geom::EntityShape> readSurface(const JsonReader& body)
{
    FEM_IO_ASSIGN(record, readRecord(body));
    geom::SurfaceMeshOptions mesh;
    if (body.has("mesh")) {
        FEM_IO_ASSIGN(meshValue, body.at("mesh"));
        FEM_IO_TRY(readMeshSize(meshValue, mesh.size));
        FEM_IO_TRY(readMeshElement(meshValue, mesh.element));
        FEM_IO_TRY(readMeshMethod(meshValue, mesh.method));
    }
    auto surface = geom::surfaceFromRecord(record);
    if (!surface) {
        return tl::unexpected(body.error(Kind::Inconsistent,
                                         kRecordWhy.at(static_cast<std::size_t>(surface.error()))));
    }
    surface->mesh = mesh;
    return geom::EntityShape(std::move(*surface));
}

// --- Core types of the document ------------------------------------------------------

Json writeMaterial(const core::Material& material)
{
    Json object{{"name", material.name}};
    putOptional(object, "youngsModulus", material.youngsModulus);
    putOptional(object, "poissonsRatio", material.poissonsRatio);
    putOptional(object, "density", material.density);
    putOptional(object, "thermalExpansion", material.thermalExpansion);
    putOptional(object, "conductivity", material.conductivity);
    putOptional(object, "specificHeat", material.specificHeat);
    return object;
}

Decoded<core::Material> readMaterial(const JsonReader& value)
{
    core::Material material;
    FEM_IO_ASSIGN(name, stringAt(value, "name"));
    material.name = std::move(name);
    FEM_IO_ASSIGN(youngsModulus, optionalNumberAt(value, "youngsModulus"));
    FEM_IO_ASSIGN(poissonsRatio, optionalNumberAt(value, "poissonsRatio"));
    FEM_IO_ASSIGN(density, optionalNumberAt(value, "density"));
    FEM_IO_ASSIGN(thermalExpansion, optionalNumberAt(value, "thermalExpansion"));
    FEM_IO_ASSIGN(conductivity, optionalNumberAt(value, "conductivity"));
    FEM_IO_ASSIGN(specificHeat, optionalNumberAt(value, "specificHeat"));
    material.youngsModulus = youngsModulus;
    material.poissonsRatio = poissonsRatio;
    material.density = density;
    material.thermalExpansion = thermalExpansion;
    material.conductivity = conductivity;
    material.specificHeat = specificHeat;
    return material;
}

Json writeSectionShape(const core::SectionShape& shape)
{
    return std::visit(
        Overloaded{
            [](const core::Rectangle& s) {
                return writeVariant("rectangle",
                                    {{"b", writeNumber(s.b)}, {"h", writeNumber(s.h)}});
            },
            [](const core::Circle& s) { return writeVariant("circle", {{"d", writeNumber(s.d)}}); },
            [](const core::CircularTube& s) {
                return writeVariant("circularTube",
                                    {{"d", writeNumber(s.d)}, {"t", writeNumber(s.t)}});
            },
            [](const core::RectangularTube& s) {
                return writeVariant(
                    "rectangularTube",
                    {{"b", writeNumber(s.b)}, {"h", writeNumber(s.h)}, {"t", writeNumber(s.t)}});
            },
            [](const core::ISection& s) {
                return writeVariant("iSection", {{"h", writeNumber(s.h)},
                                                 {"bf", writeNumber(s.bf)},
                                                 {"tf", writeNumber(s.tf)},
                                                 {"tw", writeNumber(s.tw)}});
            },
            [](const core::Angle& s) {
                return writeVariant(
                    "angle",
                    {{"b", writeNumber(s.b)}, {"h", writeNumber(s.h)}, {"t", writeNumber(s.t)}});
            },
            [](const core::Channel& s) {
                return writeVariant("channel", {{"h", writeNumber(s.h)},
                                                {"bf", writeNumber(s.bf)},
                                                {"tf", writeNumber(s.tf)},
                                                {"tw", writeNumber(s.tw)}});
            },
            [](const core::Tee& s) {
                return writeVariant("tee", {{"h", writeNumber(s.h)},
                                            {"bf", writeNumber(s.bf)},
                                            {"tf", writeNumber(s.tf)},
                                            {"tw", writeNumber(s.tw)}});
            },
            [](const core::ThinWalled& s) {
                Json walls = Json::array();
                for (const auto& wall : s.walls) {
                    walls.push_back(
                        {{"from", wall.from}, {"to", wall.to}, {"t", writeNumber(wall.t)}});
                }
                return writeVariant("thinWalled",
                                    {{"points", writeVectors<2>(s.points)}, {"walls", walls}});
            },
            [](const core::SolidPolygon& s) {
                Json regions = Json::array();
                for (const auto& region : s.regions) {
                    Json holes = Json::array();
                    for (const auto& hole : region.holes) {
                        holes.push_back(writeVectors<2>(hole));
                    }
                    regions.push_back(
                        {{"outline", writeVectors<2>(region.outline)}, {"holes", holes}});
                }
                return writeVariant("solidPolygon",
                                    {{"regions", regions}, {"meshSize", writeNumber(s.meshSize)}});
            }},
        shape);
}

// Reads the listed fields of a shape with only numbers.
template <typename Shape, std::size_t N>
Decoded<core::SectionShape>
readNumbers(const JsonReader& body,
            const std::array<std::pair<const char*, double Shape::*>, N>& fields)
{
    Shape shape;
    for (const auto& [key, member] : fields) {
        FEM_IO_ASSIGN(number, numberAt(body, key));
        shape.*member = number;
    }
    return shape;
}

Decoded<core::SectionShape> readSectionShape(const JsonReader& value)
{
    FEM_IO_ASSIGN(variant, value.variant());
    const auto& [kind, body] = variant;
    if (kind == "rectangle") {
        return readNumbers<core::Rectangle, 2>(
            body, {{{"b", &core::Rectangle::b}, {"h", &core::Rectangle::h}}});
    }
    if (kind == "circle") {
        return readNumbers<core::Circle, 1>(body, {{{"d", &core::Circle::d}}});
    }
    if (kind == "circularTube") {
        return readNumbers<core::CircularTube, 2>(
            body, {{{"d", &core::CircularTube::d}, {"t", &core::CircularTube::t}}});
    }
    if (kind == "rectangularTube") {
        return readNumbers<core::RectangularTube, 3>(body, {{{"b", &core::RectangularTube::b},
                                                             {"h", &core::RectangularTube::h},
                                                             {"t", &core::RectangularTube::t}}});
    }
    if (kind == "iSection") {
        return readNumbers<core::ISection, 4>(body, {{{"h", &core::ISection::h},
                                                      {"bf", &core::ISection::bf},
                                                      {"tf", &core::ISection::tf},
                                                      {"tw", &core::ISection::tw}}});
    }
    if (kind == "angle") {
        return readNumbers<core::Angle, 3>(
            body, {{{"b", &core::Angle::b}, {"h", &core::Angle::h}, {"t", &core::Angle::t}}});
    }
    if (kind == "channel") {
        return readNumbers<core::Channel, 4>(body, {{{"h", &core::Channel::h},
                                                     {"bf", &core::Channel::bf},
                                                     {"tf", &core::Channel::tf},
                                                     {"tw", &core::Channel::tw}}});
    }
    if (kind == "tee") {
        return readNumbers<core::Tee, 4>(body, {{{"h", &core::Tee::h},
                                                 {"bf", &core::Tee::bf},
                                                 {"tf", &core::Tee::tf},
                                                 {"tw", &core::Tee::tw}}});
    }
    if (kind == "thinWalled") {
        core::ThinWalled shape;
        FEM_IO_ASSIGN(pointsValue, body.at("points"));
        FEM_IO_ASSIGN(points, readVectors<2>(pointsValue));
        shape.points = std::move(points);
        FEM_IO_ASSIGN(wallsValue, body.at("walls"));
        FEM_IO_ASSIGN(walls, wallsValue.elements());
        for (const JsonReader& wall : walls) {
            FEM_IO_ASSIGN(from, integerAt<int>(wall, "from"));
            FEM_IO_ASSIGN(to, integerAt<int>(wall, "to"));
            FEM_IO_ASSIGN(t, numberAt(wall, "t"));
            shape.walls.push_back({.from = from, .to = to, .t = t});
        }
        return shape;
    }
    if (kind == "solidPolygon") {
        core::SolidPolygon shape;
        FEM_IO_ASSIGN(regionsValue, body.at("regions"));
        FEM_IO_ASSIGN(regions, regionsValue.elements());
        for (const JsonReader& regionValue : regions) {
            core::SolidPolygon::Region region;
            FEM_IO_ASSIGN(outlineValue, regionValue.at("outline"));
            FEM_IO_ASSIGN(outline, readVectors<2>(outlineValue));
            region.outline = std::move(outline);
            FEM_IO_ASSIGN(holesValue, regionValue.at("holes"));
            FEM_IO_ASSIGN(holes, holesValue.elements());
            for (const JsonReader& holeValue : holes) {
                FEM_IO_ASSIGN(hole, readVectors<2>(holeValue));
                region.holes.push_back(std::move(hole));
            }
            shape.regions.push_back(std::move(region));
        }
        FEM_IO_ASSIGN(meshSize, numberAt(body, "meshSize"));
        shape.meshSize = meshSize;
        return shape;
    }
    return tl::unexpected(unknownKind(value, kind));
}

Json writeSection(const core::Section& section)
{
    Json object{{"name", section.name}};
    putOptional(object, "area", section.area);
    putOptional(object, "inertiaY", section.inertiaY);
    putOptional(object, "inertiaZ", section.inertiaZ);
    putOptional(object, "productOfInertia", section.productOfInertia);
    putOptional(object, "torsionConstant", section.torsionConstant);
    putOptional<2>(object, "shearCentre", section.shearCentre);
    putOptional(object, "shearAreaY", section.shearAreaY);
    putOptional(object, "shearAreaZ", section.shearAreaZ);
    if (section.shape) {
        object["shape"] = writeSectionShape(*section.shape);
    }
    putOptional(object, "warpingConstant", section.warpingConstant);
    putOptional(object, "monosymmetryY", section.monosymmetryY);
    putOptional(object, "monosymmetryZ", section.monosymmetryZ);
    return object;
}

Decoded<core::Section> readSection(const JsonReader& value)
{
    core::Section section;
    FEM_IO_ASSIGN(name, stringAt(value, "name"));
    section.name = std::move(name);
    using OptionalNumber = std::optional<double> core::Section::*;
    const std::array<std::pair<const char*, OptionalNumber>, 10> numbers{
        {{"area", &core::Section::area},
         {"inertiaY", &core::Section::inertiaY},
         {"inertiaZ", &core::Section::inertiaZ},
         {"productOfInertia", &core::Section::productOfInertia},
         {"torsionConstant", &core::Section::torsionConstant},
         {"shearAreaY", &core::Section::shearAreaY},
         {"shearAreaZ", &core::Section::shearAreaZ},
         {"warpingConstant", &core::Section::warpingConstant},
         {"monosymmetryY", &core::Section::monosymmetryY},
         {"monosymmetryZ", &core::Section::monosymmetryZ}}};
    for (const auto& [key, member] : numbers) {
        FEM_IO_ASSIGN(number, optionalNumberAt(value, key));
        section.*member = number;
    }
    FEM_IO_ASSIGN(shearCentre, optionalVectorAt<2>(value, "shearCentre"));
    section.shearCentre = shearCentre;
    if (value.has("shape")) {
        FEM_IO_ASSIGN(shapeValue, value.at("shape"));
        FEM_IO_ASSIGN(shape, readSectionShape(shapeValue));
        section.shape = std::move(shape);
    }
    return section;
}

Json writePosition(const core::BarPosition& position)
{
    return {{"value", writeNumber(position.value)}, {"fraction", position.fraction}};
}

Decoded<core::BarPosition> readPosition(const JsonReader& object, std::string_view key)
{
    FEM_IO_ASSIGN(value, object.at(key));
    FEM_IO_ASSIGN(number, numberAt(value, "value"));
    FEM_IO_ASSIGN(fraction, booleanAt(value, "fraction"));
    return core::BarPosition{.value = number, .fraction = fraction};
}

// --- The items ---------------------------------------------------------------------

// REQ-024-22: a plane tensor as [xx, yy, xy, zz].
Json writePlaneTensor(const core::PlaneTensor& tensor)
{
    return Json::array({writeNumber(tensor.xx), writeNumber(tensor.yy), writeNumber(tensor.xy),
                        writeNumber(tensor.zz)});
}

Decoded<core::PlaneTensor> readPlaneTensor(const JsonReader& value)
{
    FEM_IO_ASSIGN(vector, readVector<4>(value));
    return core::PlaneTensor{.xx = vector(0), .yy = vector(1), .xy = vector(2), .zz = vector(3)};
}

// REQ-025-26: a 3D tensor as [xx, yy, zz, xy, yz, zx].
Json writeSolidTensor(const core::SolidTensor& tensor)
{
    return Json::array({writeNumber(tensor.xx), writeNumber(tensor.yy), writeNumber(tensor.zz),
                        writeNumber(tensor.xy), writeNumber(tensor.yz), writeNumber(tensor.zx)});
}

Decoded<core::SolidTensor> readSolidTensor(const JsonReader& value)
{
    FEM_IO_ASSIGN(vector, readVector<6>(value));
    return core::SolidTensor{.xx = vector(0),
                             .yy = vector(1),
                             .zz = vector(2),
                             .xy = vector(3),
                             .yz = vector(4),
                             .zx = vector(5)};
}

Json writeTargets(const setup::Targets& targets)
{
    std::vector<std::uint64_t> entities;
    entities.reserve(targets.entities.size());
    for (const geom::EntityId id : targets.entities) {
        entities.push_back(static_cast<std::uint64_t>(id));
    }
    Json groups = Json::array();
    for (const auto& group : targets.groups) {
        groups.push_back({{"name", group.name}, {"dimension", group.dimension}});
    }
    Json object{{"entities", writeBlob<std::uint64_t>(entities)},
                {"groups", groups},
                {"elements", writeBlob<std::int64_t>(targets.elements)},
                {"nodes", writeBlob<std::int64_t>(targets.nodes)},
                {"meshGeneration", targets.meshGeneration}};
    // REQ-024-22: [[region, loop, edge], ...], absent when empty.
    if (!targets.regionEdges.empty()) {
        Json edges = Json::array();
        for (const setup::RegionEdgeTarget& edge : targets.regionEdges) {
            edges.push_back(
                Json::array({static_cast<std::uint64_t>(edge.region), edge.loop, edge.edge}));
        }
        object["regionEdges"] = std::move(edges);
    }
    // REQ-025-26: [[element, face], ...], absent when empty.
    if (!targets.faces.empty()) {
        Json faces = Json::array();
        for (const setup::FaceTarget& face : targets.faces) {
            faces.push_back(Json::array({face.element, face.face}));
        }
        object["faces"] = std::move(faces);
    }
    // REQ-026-26: [[solid, face], ...], absent when empty.
    if (!targets.solidFaces.empty()) {
        Json faces = Json::array();
        for (const setup::SolidFaceTarget& face : targets.solidFaces) {
            faces.push_back(Json::array({static_cast<std::uint64_t>(face.solid), face.face}));
        }
        object["solidFaces"] = std::move(faces);
    }
    // REQ-035-14: [[surface, edge], ...], absent when empty.
    if (!targets.surfaceEdges.empty()) {
        Json edges = Json::array();
        for (const setup::SurfaceEdgeTarget& edge : targets.surfaceEdges) {
            edges.push_back(Json::array({static_cast<std::uint64_t>(edge.surface), edge.edge}));
        }
        object["surfaceEdges"] = std::move(edges);
    }
    return object;
}

Decoded<setup::Targets> readTargets(const JsonReader& object)
{
    FEM_IO_ASSIGN(value, object.at("targets"));
    setup::Targets targets;
    FEM_IO_ASSIGN(entitiesValue, value.at("entities"));
    FEM_IO_ASSIGN(entities, entitiesValue.blob<std::uint64_t>());
    for (const std::uint64_t id : entities) {
        targets.entities.push_back(geom::EntityId{id});
    }
    FEM_IO_ASSIGN(groupsValue, value.at("groups"));
    FEM_IO_ASSIGN(groups, groupsValue.elements());
    for (const JsonReader& group : groups) {
        FEM_IO_ASSIGN(name, stringAt(group, "name"));
        FEM_IO_ASSIGN(dimension, integerAt<int>(group, "dimension"));
        if (dimension < 0 || dimension > 3) {
            return tl::unexpected(
                group.errorAt("dimension", Kind::Inconsistent, "a dimension from 0 to 3"));
        }
        targets.groups.push_back({.name = std::move(name), .dimension = dimension});
    }
    FEM_IO_ASSIGN(elementsValue, value.at("elements"));
    FEM_IO_ASSIGN(elements, elementsValue.blob<std::int64_t>());
    targets.elements = std::move(elements);
    FEM_IO_ASSIGN(nodesValue, value.at("nodes"));
    FEM_IO_ASSIGN(nodes, nodesValue.blob<std::int64_t>());
    targets.nodes = std::move(nodes);
    FEM_IO_ASSIGN(generation, integerAt<std::uint64_t>(value, "meshGeneration"));
    targets.meshGeneration = generation;
    if (value.has("regionEdges")) { // version 8 (REQ-024-22)
        FEM_IO_ASSIGN(edgesValue, value.at("regionEdges"));
        FEM_IO_ASSIGN(edges, edgesValue.elements());
        for (const JsonReader& edge : edges) {
            FEM_IO_ASSIGN(count, edge.size());
            if (count != 3) {
                return tl::unexpected(
                    edge.error(Kind::WrongType, "expected region, loop and edge"));
            }
            FEM_IO_ASSIGN(regionValue, edge.at(std::size_t{0}));
            FEM_IO_ASSIGN(region, regionValue.integer<std::uint64_t>());
            FEM_IO_ASSIGN(loopValue, edge.at(std::size_t{1}));
            FEM_IO_ASSIGN(loop, loopValue.integer<int>());
            FEM_IO_ASSIGN(indexValue, edge.at(std::size_t{2}));
            FEM_IO_ASSIGN(index, indexValue.integer<int>());
            if (region == 0 || loop < 0 || index < 0) {
                return tl::unexpected(
                    edge.error(Kind::Inconsistent, "a region id and non-negative loop and edge"));
            }
            targets.regionEdges.push_back(
                {.region = geom::EntityId{region}, .loop = loop, .edge = index});
        }
    }
    if (value.has("faces")) { // version 9 (REQ-025-26)
        FEM_IO_ASSIGN(facesValue, value.at("faces"));
        FEM_IO_ASSIGN(faces, facesValue.elements());
        for (const JsonReader& face : faces) {
            FEM_IO_ASSIGN(count, face.size());
            if (count != 2) {
                return tl::unexpected(face.error(Kind::WrongType, "expected element and face"));
            }
            FEM_IO_ASSIGN(elementValue, face.at(std::size_t{0}));
            FEM_IO_ASSIGN(element, elementValue.integer<core::ExternalId>());
            FEM_IO_ASSIGN(indexValue, face.at(std::size_t{1}));
            FEM_IO_ASSIGN(index, indexValue.integer<int>());
            if (element == 0 || index < 0) {
                return tl::unexpected(face.error(Kind::Inconsistent,
                                                 "a non-zero element id and a non-negative face"));
            }
            targets.faces.push_back({.element = element, .face = index});
        }
    }
    if (value.has("solidFaces")) { // version 10 (REQ-026-26)
        FEM_IO_ASSIGN(facesValue, value.at("solidFaces"));
        FEM_IO_ASSIGN(faces, facesValue.elements());
        for (const JsonReader& face : faces) {
            FEM_IO_ASSIGN(count, face.size());
            if (count != 2) {
                return tl::unexpected(face.error(Kind::WrongType, "expected solid and face"));
            }
            FEM_IO_ASSIGN(solidValue, face.at(std::size_t{0}));
            FEM_IO_ASSIGN(solid, solidValue.integer<std::uint64_t>());
            FEM_IO_ASSIGN(indexValue, face.at(std::size_t{1}));
            FEM_IO_ASSIGN(index, indexValue.integer<int>());
            if (solid == 0 || index < setup::kLostFace) {
                return tl::unexpected(face.error(
                    Kind::Inconsistent, "a solid id and a face, or -1 for a face that was lost"));
            }
            targets.solidFaces.push_back({.solid = geom::EntityId{solid}, .face = index});
        }
    }
    if (value.has("surfaceEdges")) { // version 16 (REQ-035-14)
        FEM_IO_ASSIGN(edgesValue, value.at("surfaceEdges"));
        FEM_IO_ASSIGN(edges, edgesValue.elements());
        for (const JsonReader& edge : edges) {
            FEM_IO_ASSIGN(count, edge.size());
            if (count != 2) {
                return tl::unexpected(edge.error(Kind::WrongType, "expected surface and edge"));
            }
            FEM_IO_ASSIGN(surfaceValue, edge.at(std::size_t{0}));
            FEM_IO_ASSIGN(surface, surfaceValue.integer<std::uint64_t>());
            FEM_IO_ASSIGN(indexValue, edge.at(std::size_t{1}));
            FEM_IO_ASSIGN(index, indexValue.integer<int>());
            if (surface == 0 || index < setup::kLostEdge) {
                return tl::unexpected(edge.error(
                    Kind::Inconsistent, "a surface id and an edge, or -1 for an edge that was "
                                        "lost"));
            }
            targets.surfaceEdges.push_back({.surface = geom::EntityId{surface}, .edge = index});
        }
    }
    return targets;
}

Json writeAction(const setup::Action& action)
{
    return std::visit(
        Overloaded{
            [](const core::NodalForce& a) {
                return writeVariant("nodalForce", {{"force", writeVector<3>(a.force)},
                                                   {"moment", writeVector<3>(a.moment)},
                                                   {"bimoment", writeNumber(a.bimoment)}});
            },
            [](const core::DistributedLoad& a) {
                Json body{{"axes", writeEnum(a.axes)},
                          {"startValue", writeVector<3>(a.startValue)},
                          {"endValue", writeVector<3>(a.endValue)},
                          {"from", writePosition(a.from)},
                          {"to", writePosition(a.to)},
                          {"startTorque", writeNumber(a.startTorque)},
                          {"endTorque", writeNumber(a.endTorque)}};
                putOptional<2>(body, "point", a.point);
                return writeVariant("distributedLoad", std::move(body));
            },
            [](const core::ConcentratedLoad& a) {
                Json body{{"axes", writeEnum(a.axes)},
                          {"force", writeVector<3>(a.force)},
                          {"moment", writeVector<3>(a.moment)},
                          {"at", writePosition(a.at)}};
                putOptional<2>(body, "point", a.point);
                return writeVariant("concentratedLoad", std::move(body));
            },
            [](const setup::SelfWeight& a) {
                return writeVariant("selfWeight",
                                    {{"acceleration", writeVector<3>(a.acceleration)}});
            },
            [](const core::TemperatureChange& a) {
                return writeVariant("temperatureChange", {{"deltaT", writeNumber(a.deltaT)}});
            },
            [](const core::TemperatureGradient& a) {
                return writeVariant("temperatureGradient", {{"alongY", writeNumber(a.alongY)},
                                                            {"alongZ", writeNumber(a.alongZ)}});
            },
            [](const core::InitialStrain& a) {
                return writeVariant("initialStrain", {{"strain", writeNumber(a.strain)}});
            },
            [](const setup::Settlement& a) {
                return writeVariant("settlement",
                                    {{"dof", writeEnum(a.dof)}, {"value", writeNumber(a.value)}});
            },
            [](const setup::EdgeLoad& a) {
                return writeVariant("edgeLoad", {{"kind", writeEnum(a.kind)},
                                                 {"axes", writeEnum(a.axes)},
                                                 {"start", writeVector<2>(a.start)},
                                                 {"end", writeVector<2>(a.end)},
                                                 {"linear", a.linear}});
            },
            [](const core::PlaneInitialStrain& a) {
                return writeVariant("planeInitialStrain", {{"strain", writePlaneTensor(a.strain)}});
            },
            // REQ-025-26.
            [](const setup::FaceLoad& a) {
                return writeVariant(
                    "faceLoad", {{"kind", writeEnum(a.kind)}, {"value", writeVector<3>(a.value)}});
            },
            [](const core::SolidInitialStrain& a) {
                return writeVariant("solidInitialStrain", {{"strain", writeSolidTensor(a.strain)}});
            },
            // REQ-035-14.
            [](const setup::ShellEdgeLoad& a) {
                return writeVariant("shellEdgeLoad", {{"axes", writeEnum(a.axes)},
                                                      {"force", writeVector<3>(a.force)},
                                                      {"moment", writeNumber(a.moment)}});
            },
            [](const core::ShellGradient& a) {
                return writeVariant("shellGradient", {{"alongNormal", writeNumber(a.alongNormal)}});
            }},
        action);
}

Decoded<setup::Action> readAction(const JsonReader& value)
{
    FEM_IO_ASSIGN(variant, value.variant());
    const auto& [kind, body] = variant;
    if (kind == "nodalForce") {
        core::NodalForce action;
        FEM_IO_ASSIGN(force, vectorAt<3>(body, "force"));
        FEM_IO_ASSIGN(moment, vectorAt<3>(body, "moment"));
        FEM_IO_ASSIGN(bimoment, numberAt(body, "bimoment"));
        action.force = force;
        action.moment = moment;
        action.bimoment = bimoment;
        return action;
    }
    if (kind == "distributedLoad") {
        core::DistributedLoad action;
        FEM_IO_ASSIGN(axes, enumAt<core::Axes>(body, "axes"));
        FEM_IO_ASSIGN(startValue, vectorAt<3>(body, "startValue"));
        FEM_IO_ASSIGN(endValue, vectorAt<3>(body, "endValue"));
        FEM_IO_ASSIGN(from, readPosition(body, "from"));
        FEM_IO_ASSIGN(to, readPosition(body, "to"));
        FEM_IO_ASSIGN(startTorque, numberAt(body, "startTorque"));
        FEM_IO_ASSIGN(endTorque, numberAt(body, "endTorque"));
        FEM_IO_ASSIGN(point, optionalVectorAt<2>(body, "point"));
        action.axes = axes;
        action.startValue = startValue;
        action.endValue = endValue;
        action.from = from;
        action.to = to;
        action.startTorque = startTorque;
        action.endTorque = endTorque;
        action.point = point;
        return action;
    }
    if (kind == "concentratedLoad") {
        core::ConcentratedLoad action;
        FEM_IO_ASSIGN(axes, enumAt<core::Axes>(body, "axes"));
        FEM_IO_ASSIGN(force, vectorAt<3>(body, "force"));
        FEM_IO_ASSIGN(moment, vectorAt<3>(body, "moment"));
        FEM_IO_ASSIGN(at, readPosition(body, "at"));
        FEM_IO_ASSIGN(point, optionalVectorAt<2>(body, "point"));
        action.axes = axes;
        action.force = force;
        action.moment = moment;
        action.at = at;
        action.point = point;
        return action;
    }
    if (kind == "selfWeight") {
        FEM_IO_ASSIGN(acceleration, vectorAt<3>(body, "acceleration"));
        return setup::SelfWeight{.acceleration = acceleration};
    }
    if (kind == "temperatureChange") {
        core::TemperatureChange action;
        FEM_IO_ASSIGN(deltaT, numberAt(body, "deltaT"));
        action.deltaT = deltaT;
        return action;
    }
    if (kind == "temperatureGradient") {
        core::TemperatureGradient action;
        FEM_IO_ASSIGN(alongY, numberAt(body, "alongY"));
        FEM_IO_ASSIGN(alongZ, numberAt(body, "alongZ"));
        action.alongY = alongY;
        action.alongZ = alongZ;
        return action;
    }
    if (kind == "initialStrain") {
        core::InitialStrain action;
        FEM_IO_ASSIGN(strain, numberAt(body, "strain"));
        action.strain = strain;
        return action;
    }
    if (kind == "settlement") {
        FEM_IO_ASSIGN(dof, enumAt<core::DofType>(body, "dof"));
        FEM_IO_ASSIGN(number, numberAt(body, "value"));
        return setup::Settlement{.dof = dof, .value = number};
    }
    if (kind == "edgeLoad") {
        setup::EdgeLoad action;
        FEM_IO_ASSIGN(loadKind, enumAt<setup::EdgeLoad::Kind>(body, "kind"));
        FEM_IO_ASSIGN(axes, enumAt<core::EdgeAxes>(body, "axes"));
        FEM_IO_ASSIGN(start, vectorAt<2>(body, "start"));
        FEM_IO_ASSIGN(end, vectorAt<2>(body, "end"));
        FEM_IO_ASSIGN(linear, booleanAt(body, "linear"));
        action.kind = loadKind;
        action.axes = axes;
        action.start = start;
        action.end = end;
        action.linear = linear;
        return action;
    }
    if (kind == "planeInitialStrain") {
        core::PlaneInitialStrain action;
        FEM_IO_ASSIGN(strainValue, body.at("strain"));
        FEM_IO_ASSIGN(strain, readPlaneTensor(strainValue));
        action.strain = strain;
        return action;
    }
    if (kind == "faceLoad") {
        setup::FaceLoad action;
        FEM_IO_ASSIGN(loadKind, enumAt<core::FaceLoad::Kind>(body, "kind"));
        FEM_IO_ASSIGN(number, vectorAt<3>(body, "value"));
        action.kind = loadKind;
        action.value = number;
        return action;
    }
    if (kind == "solidInitialStrain") {
        core::SolidInitialStrain action;
        FEM_IO_ASSIGN(strainValue, body.at("strain"));
        FEM_IO_ASSIGN(strain, readSolidTensor(strainValue));
        action.strain = strain;
        return action;
    }
    if (kind == "shellEdgeLoad") { // version 16 (REQ-035-14)
        setup::ShellEdgeLoad action;
        FEM_IO_ASSIGN(axes, enumAt<core::ShellEdgeAxes>(body, "axes"));
        FEM_IO_ASSIGN(force, vectorAt<3>(body, "force"));
        FEM_IO_ASSIGN(moment, numberAt(body, "moment"));
        action.axes = axes;
        action.force = force;
        action.moment = moment;
        return action;
    }
    if (kind == "shellGradient") {
        core::ShellGradient action;
        FEM_IO_ASSIGN(alongNormal, numberAt(body, "alongNormal"));
        action.alongNormal = alongNormal;
        return action;
    }
    return tl::unexpected(unknownKind(value, kind));
}

// The body of each item, without its id; the core targets inside the data
// are not used by the document (Targets is) and are not saved.
// --- The functions of time (REQ-034-17, version 15) -----------------------------

// The number at `key`, only when not at its default.
void putChanged(Json& object, const char* key, double value, double standard)
{
    if (value != standard) {
        object[key] = writeNumber(value);
    }
}

// The kind, and each other field only when not at its default; the points of a
// table as one blob: time, value, time, value...
Json writeTimeFunction(const core::TimeFunction& function)
{
    const core::TimeFunction defaults;
    Json object{{"kind", writeEnum(function.kind)}};
    putChanged(object, "start", function.start, defaults.start);
    putChanged(object, "duration", function.duration, defaults.duration);
    putChanged(object, "frequency", function.frequency, defaults.frequency);
    putChanged(object, "phase", function.phase, defaults.phase);
    if (!function.points.empty()) {
        std::vector<double> points;
        points.reserve(2 * function.points.size());
        for (const core::TimeFunction::Point& point : function.points) {
            points.insert(points.end(), {point.time, point.value});
        }
        object["points"] = writeBlob<double>(points);
    }
    return object;
}

// The number at `key` into `target`, kept when absent: finite, and one that
// passes `valid`.
template <class Valid>
Decoded<void> readOption(const JsonReader& object, std::string_view key, double& target,
                         Valid valid, std::string_view expected)
{
    if (!object.has(key)) {
        return {};
    }
    FEM_IO_ASSIGN(number, numberAt(object, key));
    if (!std::isfinite(number) || !valid(number)) {
        return tl::unexpected(object.errorAt(key, Kind::Inconsistent, std::string(expected)));
    }
    target = number;
    return {};
}

Decoded<core::TimeFunction> readTimeFunction(const JsonReader& value)
{
    core::TimeFunction function;
    FEM_IO_ASSIGN(kind, enumAt<core::TimeFunction::Kind>(value, "kind"));
    function.kind = kind;
    // Finite here; whether the kind takes them, below.
    const auto any = [](double /*number*/) { return true; };
    constexpr std::string_view kFinite = "a finite number";
    FEM_IO_TRY(readOption(value, "start", function.start, any, kFinite));
    FEM_IO_TRY(readOption(value, "duration", function.duration, any, kFinite));
    FEM_IO_TRY(readOption(value, "frequency", function.frequency, any, kFinite));
    FEM_IO_TRY(readOption(value, "phase", function.phase, any, kFinite));
    if (value.has("points")) {
        FEM_IO_ASSIGN(pointsValue, value.at("points"));
        FEM_IO_ASSIGN(numbers, pointsValue.blob<double>());
        if (numbers.size() % 2 != 0) {
            return tl::unexpected(
                pointsValue.error(Kind::Inconsistent, "expected a time and a value per point"));
        }
        function.points.reserve(numbers.size() / 2);
        for (std::size_t k = 0; k + 1 < numbers.size(); k += 2) {
            if (!std::isfinite(numbers[k]) || !std::isfinite(numbers[k + 1])) {
                return tl::unexpected(pointsValue.error(Kind::Inconsistent, "finite numbers"));
            }
            function.points.emplace_back(numbers[k], numbers[k + 1]);
        }
    }
    if (std::string issue = core::checkTimeFunction(function); !issue.empty()) {
        return tl::unexpected(value.error(Kind::Inconsistent, std::move(issue)));
    }
    return function;
}

Json writeItemBody(const setup::Item& item)
{
    return std::visit(
        Overloaded{
            [](const setup::MaterialItem& i) {
                Json properties = Json::array();
                for (const auto& property : i.properties) {
                    properties.push_back({{"key", property.key},
                                          {"quantity",
                                           {property.quantity.force, property.quantity.length,
                                            property.quantity.time, property.quantity.temperature}},
                                          {"value", writeNumber(property.value)}});
                }
                return writeVariant("material", {{"data", writeMaterial(i.data)},
                                                 {"standard", i.standard},
                                                 {"grade", i.grade},
                                                 {"properties", properties}});
            },
            [](const setup::SectionItem& i) {
                return writeVariant("section", {{"data", writeSection(i.data)}});
            },
            [](const setup::BarAssignment& i) {
                Json data{{"kind", writeEnum(i.data.kind)},
                          {"material", i.data.material},
                          {"section", i.data.section},
                          {"theory", writeEnum(i.data.theory)},
                          {"rollAngle", writeNumber(i.data.rollAngle)},
                          {"warping", i.data.warping},
                          {"curved", writeEnum(i.data.curved)}};
                putOptional<3>(data, "reference", i.data.reference);
                return writeVariant("barAssignment",
                                    {{"targets", writeTargets(i.targets)}, {"data", data}});
            },
            [](const setup::ConnectionItem& i) {
                Json stiffness = Json::array();
                for (const auto& value : i.data.stiffness) {
                    stiffness.push_back(value ? writeNumber(*value) : Json(nullptr));
                }
                return writeVariant(
                    "connection",
                    {{"targets", writeTargets(i.targets)},
                     {"data", {{"end", writeEnum(i.data.end)}, {"stiffness", stiffness}}}});
            },
            [](const setup::OffsetItem& i) {
                Json data{{"start", writeVector<3>(i.data.start)},
                          {"end", writeVector<3>(i.data.end)}};
                if (i.data.alongNormal != 0.0) { // REQ-036-09
                    data["alongNormal"] = writeNumber(i.data.alongNormal);
                }
                return writeVariant(
                    "offset", {{"targets", writeTargets(i.targets)}, {"data", std::move(data)}});
            },
            [](const setup::FoundationItem& i) {
                return writeVariant("foundation",
                                    {{"targets", writeTargets(i.targets)},
                                     {"data",
                                      {{"translational", writeVector<3>(i.data.translational)},
                                       {"torsional", writeNumber(i.data.torsional)}}}});
            },
            [](const setup::WarpingEndItem& i) {
                return writeVariant("warpingEnd",
                                    {{"targets", writeTargets(i.targets)},
                                     {"data",
                                      {{"end", writeEnum(i.data.end)},
                                       {"condition", writeEnum(i.data.condition)},
                                       {"stiffness", writeNumber(i.data.stiffness)}}}});
            },
            [](const setup::SupportItem& i) {
                Json held = Json::array();
                for (const bool value : i.held) {
                    held.push_back(value);
                }
                return writeVariant("support",
                                    {{"targets", writeTargets(i.targets)}, {"held", held}});
            },
            [](const setup::LoadCase& i) {
                Json body{{"name", i.name}, {"standard", i.standard}, {"category", i.category}};
                if (i.time != core::TimeFunction{}) { // REQ-034-17
                    body["time"] = writeTimeFunction(i.time);
                }
                return writeVariant("loadCase", std::move(body));
            },
            [](const setup::LoadItem& i) {
                return writeVariant("load", {{"loadCase", static_cast<std::uint64_t>(i.loadCase)},
                                             {"targets", writeTargets(i.targets)},
                                             {"action", writeAction(i.action)}});
            },
            [](const setup::Combination& i) {
                Json terms = Json::array();
                for (const auto& [loadCase, factor] : i.terms) {
                    terms.push_back({{"case", static_cast<std::uint64_t>(loadCase)},
                                     {"factor", writeNumber(factor)}});
                }
                return writeVariant("combination", {{"name", i.name}, {"terms", terms}});
            },
            [](const setup::PlaneAssignmentItem& i) {
                Json data{{"state", writeEnum(i.data.state)},
                          {"material", i.data.material},
                          {"thickness", writeNumber(i.data.thickness)},
                          {"quad", writeEnum(i.data.quad)}};
                putIntegration(data, i.data.integration);
                return writeVariant("planeAssignment", {{"targets", writeTargets(i.targets)},
                                                        {"data", std::move(data)}});
            },
            [](const setup::SpringItem& i) {
                return writeVariant("spring", {{"targets", writeTargets(i.targets)},
                                               {"axes", writeEnum(i.axes)},
                                               {"translational", writeVector<3>(i.translational)},
                                               {"rotational", writeVector<3>(i.rotational)}});
            },
            // REQ-033-13.
            [](const setup::NodalMassItem& i) {
                return writeVariant("nodalMass", {{"targets", writeTargets(i.targets)},
                                                  {"mass", writeNumber(i.data.mass)},
                                                  {"inertia", writeVector<3>(i.data.inertia)}});
            },
            // REQ-025-26.
            [](const setup::SolidAssignmentItem& i) {
                Json data{{"material", i.data.material}, {"hex", writeEnum(i.data.hex)}};
                putIntegration(data, i.data.integration);
                return writeVariant("solidAssignment", {{"targets", writeTargets(i.targets)},
                                                        {"data", std::move(data)}});
            },
            // REQ-035-14.
            [](const setup::ShellAssignmentItem& i) {
                Json data{{"material", i.data.material},
                          {"thickness", writeNumber(i.data.thickness)},
                          {"flip", i.data.flip}};
                if (i.data.reference) {
                    data["reference"] = writeVector<3>(*i.data.reference);
                }
                return writeVariant("shellAssignment", {{"targets", writeTargets(i.targets)},
                                                        {"data", std::move(data)}});
            },
            // REQ-036-09.
            [](const setup::SolidConnectionItem& i) {
                return writeVariant("solidConnection", {{"targets", writeTargets(i.targets)},
                                                        {"data",
                                                         {{"all", i.data.all},
                                                          {"kind", writeEnum(i.data.kind)},
                                                          {"reach", writeNumber(i.data.reach)}}}});
            }},
        item);
}

Decoded<setup::ItemId> itemIdAt(const JsonReader& object, std::string_view key)
{
    FEM_IO_ASSIGN(id, integerAt<std::uint64_t>(object, key));
    if (id == 0) {
        return tl::unexpected(object.errorAt(key, Kind::Inconsistent, "id 0 is not used"));
    }
    return setup::ItemId{id};
}

Decoded<setup::Item> readItem(const JsonReader& value)
{
    FEM_IO_ASSIGN(tagged, readTagged(value));
    const setup::ItemId id{tagged.id};
    const JsonReader& body = tagged.body;
    const std::string& kind = tagged.kind;

    if (kind == "material") {
        setup::MaterialItem item;
        item.id = id;
        FEM_IO_ASSIGN(dataValue, body.at("data"));
        FEM_IO_ASSIGN(data, readMaterial(dataValue));
        FEM_IO_ASSIGN(standard, stringAt(body, "standard"));
        FEM_IO_ASSIGN(grade, stringAt(body, "grade"));
        item.data = std::move(data);
        item.standard = std::move(standard);
        item.grade = std::move(grade);
        FEM_IO_ASSIGN(propertiesValue, body.at("properties"));
        FEM_IO_ASSIGN(properties, propertiesValue.elements());
        for (const JsonReader& property : properties) {
            FEM_IO_ASSIGN(key, stringAt(property, "key"));
            FEM_IO_ASSIGN(quantityValue, property.at("quantity"));
            FEM_IO_ASSIGN(count, quantityValue.size());
            if (count != 4) {
                return tl::unexpected(quantityValue.error(Kind::WrongType, "expected 4 exponents"));
            }
            std::array<int, 4> exponents{};
            for (std::size_t k = 0; k < 4; ++k) {
                FEM_IO_ASSIGN(exponentValue, quantityValue.at(k));
                FEM_IO_ASSIGN(exponent, exponentValue.integer<int>());
                exponents[k] = exponent;
            }
            FEM_IO_ASSIGN(number, numberAt(property, "value"));
            item.properties.push_back({.key = std::move(key),
                                       .quantity = {.force = exponents[0],
                                                    .length = exponents[1],
                                                    .time = exponents[2],
                                                    .temperature = exponents[3]},
                                       .value = number});
        }
        return item;
    }
    if (kind == "section") {
        FEM_IO_ASSIGN(dataValue, body.at("data"));
        FEM_IO_ASSIGN(data, readSection(dataValue));
        return setup::SectionItem{.id = id, .data = std::move(data)};
    }
    if (kind == "loadCase") {
        FEM_IO_ASSIGN(name, stringAt(body, "name"));
        FEM_IO_ASSIGN(standard, stringAt(body, "standard"));
        FEM_IO_ASSIGN(category, stringAt(body, "category"));
        setup::LoadCase item{.id = id,
                             .name = std::move(name),
                             .standard = std::move(standard),
                             .category = std::move(category)};
        if (body.has("time")) { // version 15 (REQ-034-17)
            FEM_IO_ASSIGN(timeValue, body.at("time"));
            FEM_IO_ASSIGN(time, readTimeFunction(timeValue));
            item.time = std::move(time);
        }
        return item;
    }
    if (kind == "combination") {
        setup::Combination item;
        item.id = id;
        FEM_IO_ASSIGN(name, stringAt(body, "name"));
        item.name = std::move(name);
        FEM_IO_ASSIGN(termsValue, body.at("terms"));
        FEM_IO_ASSIGN(terms, termsValue.elements());
        for (const JsonReader& term : terms) {
            FEM_IO_ASSIGN(loadCase, itemIdAt(term, "case"));
            FEM_IO_ASSIGN(factor, numberAt(term, "factor"));
            item.terms.emplace_back(loadCase, factor);
        }
        return item;
    }

    // The items with targets.
    const bool hasTargets = kind == "barAssignment" || kind == "connection" || kind == "offset" ||
                            kind == "foundation" || kind == "warpingEnd" || kind == "support" ||
                            kind == "load" || kind == "planeAssignment" || kind == "spring" ||
                            kind == "solidAssignment" || kind == "nodalMass" ||
                            kind == "shellAssignment" || kind == "solidConnection";
    if (!hasTargets) {
        return tl::unexpected(unknownKind(value, kind));
    }
    FEM_IO_ASSIGN(targets, readTargets(body));
    if (kind == "barAssignment") {
        setup::BarAssignment item;
        item.id = id;
        item.targets = std::move(targets);
        FEM_IO_ASSIGN(data, body.at("data"));
        FEM_IO_ASSIGN(elementKind, enumAt<core::ElementKind>(data, "kind"));
        FEM_IO_ASSIGN(material, stringAt(data, "material"));
        FEM_IO_ASSIGN(section, stringAt(data, "section"));
        FEM_IO_ASSIGN(theory, enumAt<core::BeamTheory>(data, "theory"));
        FEM_IO_ASSIGN(reference, optionalVectorAt<3>(data, "reference"));
        FEM_IO_ASSIGN(rollAngle, numberAt(data, "rollAngle"));
        FEM_IO_ASSIGN(warping, booleanAt(data, "warping"));
        FEM_IO_ASSIGN(curved, enumAt<core::CurvedFormulation>(data, "curved"));
        item.data.kind = elementKind;
        item.data.material = std::move(material);
        item.data.section = std::move(section);
        item.data.theory = theory;
        item.data.reference = reference;
        item.data.rollAngle = rollAngle;
        item.data.warping = warping;
        item.data.curved = curved;
        return item;
    }
    if (kind == "connection") {
        setup::ConnectionItem item;
        item.id = id;
        item.targets = std::move(targets);
        FEM_IO_ASSIGN(data, body.at("data"));
        FEM_IO_ASSIGN(end, enumAt<core::BarEnd>(data, "end"));
        item.data.end = end;
        FEM_IO_ASSIGN(stiffnessValue, data.at("stiffness"));
        FEM_IO_ASSIGN(count, stiffnessValue.size());
        if (count != item.data.stiffness.size()) {
            return tl::unexpected(stiffnessValue.error(Kind::WrongType, "expected 6 values"));
        }
        for (std::size_t k = 0; k < count; ++k) {
            FEM_IO_ASSIGN(element, stiffnessValue.at(k));
            if (element.value().is_null()) {
                continue; // rigid
            }
            FEM_IO_ASSIGN(number, element.number());
            item.data.stiffness[k] = number;
        }
        return item;
    }
    if (kind == "offset") {
        setup::OffsetItem item;
        item.id = id;
        item.targets = std::move(targets);
        FEM_IO_ASSIGN(data, body.at("data"));
        FEM_IO_ASSIGN(start, vectorAt<3>(data, "start"));
        FEM_IO_ASSIGN(end, vectorAt<3>(data, "end"));
        item.data.start = start;
        item.data.end = end;
        if (data.value().contains("alongNormal")) { // version 17 (REQ-036-09)
            FEM_IO_ASSIGN(alongNormal, numberAt(data, "alongNormal"));
            item.data.alongNormal = alongNormal;
        }
        return item;
    }
    if (kind == "foundation") {
        setup::FoundationItem item;
        item.id = id;
        item.targets = std::move(targets);
        FEM_IO_ASSIGN(data, body.at("data"));
        FEM_IO_ASSIGN(translational, vectorAt<3>(data, "translational"));
        FEM_IO_ASSIGN(torsional, numberAt(data, "torsional"));
        item.data.translational = translational;
        item.data.torsional = torsional;
        return item;
    }
    if (kind == "warpingEnd") {
        setup::WarpingEndItem item;
        item.id = id;
        item.targets = std::move(targets);
        FEM_IO_ASSIGN(data, body.at("data"));
        FEM_IO_ASSIGN(end, enumAt<core::BarEnd>(data, "end"));
        FEM_IO_ASSIGN(condition, enumAt<core::WarpingCondition>(data, "condition"));
        FEM_IO_ASSIGN(stiffness, numberAt(data, "stiffness"));
        item.data.end = end;
        item.data.condition = condition;
        item.data.stiffness = stiffness;
        return item;
    }
    if (kind == "support") {
        setup::SupportItem item;
        item.id = id;
        item.targets = std::move(targets);
        FEM_IO_ASSIGN(heldValue, body.at("held"));
        FEM_IO_ASSIGN(count, heldValue.size());
        if (count != item.held.size()) {
            return tl::unexpected(heldValue.error(
                Kind::WrongType, "expected " + std::to_string(item.held.size()) + " values"));
        }
        for (std::size_t k = 0; k < count; ++k) {
            FEM_IO_ASSIGN(element, heldValue.at(k));
            FEM_IO_ASSIGN(held, element.boolean());
            item.held[k] = held;
        }
        return item;
    }
    if (kind == "load") {
        setup::LoadItem item;
        item.id = id;
        item.targets = std::move(targets);
        FEM_IO_ASSIGN(loadCase, itemIdAt(body, "loadCase"));
        FEM_IO_ASSIGN(actionValue, body.at("action"));
        FEM_IO_ASSIGN(action, readAction(actionValue));
        item.loadCase = loadCase;
        item.action = std::move(action);
        return item;
    }
    if (kind == "planeAssignment") {
        setup::PlaneAssignmentItem item;
        item.id = id;
        item.targets = std::move(targets);
        FEM_IO_ASSIGN(data, body.at("data"));
        FEM_IO_ASSIGN(state, enumAt<core::PlaneState>(data, "state"));
        FEM_IO_ASSIGN(material, stringAt(data, "material"));
        FEM_IO_ASSIGN(thickness, numberAt(data, "thickness"));
        FEM_IO_ASSIGN(quad, enumAt<core::QuadFormulation>(data, "quad"));
        item.data.state = state;
        item.data.material = std::move(material);
        item.data.thickness = thickness;
        item.data.quad = quad;
        FEM_IO_ASSIGN(integration, integrationAt(data));
        item.data.integration = integration;
        return item;
    }
    if (kind == "spring") {
        setup::SpringItem item;
        item.id = id;
        item.targets = std::move(targets);
        FEM_IO_ASSIGN(axes, enumAt<core::EdgeAxes>(body, "axes"));
        FEM_IO_ASSIGN(translational, vectorAt<3>(body, "translational"));
        FEM_IO_ASSIGN(rotational, vectorAt<3>(body, "rotational"));
        item.axes = axes;
        item.translational = translational;
        item.rotational = rotational;
        return item;
    }
    if (kind == "nodalMass") {
        setup::NodalMassItem item;
        item.id = id;
        item.targets = std::move(targets);
        FEM_IO_ASSIGN(mass, numberAt(body, "mass"));
        FEM_IO_ASSIGN(inertia, vectorAt<3>(body, "inertia"));
        if (!std::isfinite(mass) || !(mass >= 0.0)) {
            return tl::unexpected(
                body.errorAt("mass", Kind::Inconsistent, "a mass must not be negative"));
        }
        if (!inertia.allFinite() || !(inertia.minCoeff() >= 0.0)) {
            return tl::unexpected(
                body.errorAt("inertia", Kind::Inconsistent, "an inertia must not be negative"));
        }
        item.data.mass = mass;
        item.data.inertia = inertia;
        return item;
    }
    if (kind == "solidAssignment") {
        setup::SolidAssignmentItem item;
        item.id = id;
        item.targets = std::move(targets);
        FEM_IO_ASSIGN(data, body.at("data"));
        FEM_IO_ASSIGN(material, stringAt(data, "material"));
        FEM_IO_ASSIGN(hex, enumAt<core::HexFormulation>(data, "hex"));
        item.data.material = std::move(material);
        item.data.hex = hex;
        FEM_IO_ASSIGN(integration, integrationAt(data));
        item.data.integration = integration;
        return item;
    }
    if (kind == "shellAssignment") { // version 16 (REQ-035-14)
        setup::ShellAssignmentItem item;
        item.id = id;
        item.targets = std::move(targets);
        FEM_IO_ASSIGN(data, body.at("data"));
        FEM_IO_ASSIGN(material, stringAt(data, "material"));
        FEM_IO_ASSIGN(thickness, numberAt(data, "thickness"));
        FEM_IO_ASSIGN(flip, booleanAt(data, "flip"));
        FEM_IO_ASSIGN(reference, optionalVectorAt<3>(data, "reference"));
        item.data.material = std::move(material);
        item.data.thickness = thickness;
        item.data.flip = flip;
        item.data.reference = reference;
        return item;
    }
    if (kind == "solidConnection") { // version 17 (REQ-036-09)
        setup::SolidConnectionItem item;
        item.id = id;
        item.targets = std::move(targets);
        FEM_IO_ASSIGN(data, body.at("data"));
        FEM_IO_ASSIGN(all, booleanAt(data, "all"));
        FEM_IO_ASSIGN(connection, enumAt<core::ConnectionKind>(data, "kind"));
        FEM_IO_ASSIGN(reach, numberAt(data, "reach"));
        if (!std::isfinite(reach) || !(reach >= 0.0)) {
            return tl::unexpected(
                data.errorAt("reach", Kind::Inconsistent, "a reach must not be negative"));
        }
        item.data.all = all;
        item.data.kind = connection;
        item.data.reach = reach;
        return item;
    }
    return tl::unexpected(unknownKind(value, kind));
}

Json writeColor(const geom::Color& color)
{
    return Json::array({color.r, color.g, color.b});
}

Decoded<geom::Color> readColor(const JsonReader& value)
{
    FEM_IO_ASSIGN(count, value.size());
    if (count != 3) {
        return tl::unexpected(value.error(Kind::WrongType, "expected red, green and blue"));
    }
    std::array<std::uint8_t, 3> rgb{};
    for (std::size_t k = 0; k < 3; ++k) {
        FEM_IO_ASSIGN(element, value.at(k));
        FEM_IO_ASSIGN(channel, element.integer<std::uint8_t>());
        rgb[k] = channel;
    }
    return geom::Color{.r = rgb[0], .g = rgb[1], .b = rgb[2]};
}

bool sameName(std::string_view a, std::string_view b)
{
    const auto lower = [](char c) {
        return (c >= 'A' && c <= 'Z') ? static_cast<char>(c - 'A' + 'a') : c;
    };
    return std::ranges::equal(a, b, {}, lower, lower);
}

// REQ-016-35: the layers, with distinct ids and names (capitals aside) and
// the layer "0" among them.
Decoded<std::vector<geom::Layer>> readLayers(const JsonReader& drawing)
{
    FEM_IO_ASSIGN(layersValue, drawing.at("layers"));
    FEM_IO_ASSIGN(elements, layersValue.elements());
    std::vector<geom::Layer> layers;
    layers.reserve(elements.size());
    for (const JsonReader& element : elements) {
        FEM_IO_ASSIGN(id, integerAt<std::uint32_t>(element, "id"));
        FEM_IO_ASSIGN(name, stringAt(element, "name"));
        FEM_IO_ASSIGN(colorValue, element.at("color"));
        FEM_IO_ASSIGN(color, readColor(colorValue));
        FEM_IO_ASSIGN(visible, booleanAt(element, "visible"));
        FEM_IO_ASSIGN(locked, booleanAt(element, "locked"));
        if (std::ranges::find(layers, geom::LayerId{id}, &geom::Layer::id) != layers.end()) {
            return tl::unexpected(element.errorAt("id", Kind::Inconsistent, "repeated id"));
        }
        if (name.empty() || (id == 0) != (name == "0") ||
            std::ranges::any_of(
                layers, [&name](const geom::Layer& layer) { return sameName(layer.name, name); })) {
            return tl::unexpected(element.errorAt(
                "name", Kind::Inconsistent,
                "a layer name must be filled and distinct, and \"0\" is the layer 0"));
        }
        layers.push_back({.id = geom::LayerId{id},
                          .name = std::move(name),
                          .color = color,
                          .visible = visible,
                          .locked = locked});
    }
    if (std::ranges::find(layers, geom::LayerId{}, &geom::Layer::id) == layers.end()) {
        return tl::unexpected(layersValue.error(Kind::Inconsistent, "the layer 0 is missing"));
    }
    return layers;
}

// REQ-018-25, 27, 30: the dimension styles, with distinct ids and names
// (capitals aside), the "Standard" as the style 0, and the values in range.
Decoded<std::vector<geom::DimStyle>> readDimStyles(const JsonReader& drawing)
{
    FEM_IO_ASSIGN(stylesValue, drawing.at("dimStyles"));
    FEM_IO_ASSIGN(elements, stylesValue.elements());
    std::vector<geom::DimStyle> styles;
    styles.reserve(elements.size());
    for (const JsonReader& element : elements) {
        FEM_IO_ASSIGN(id, integerAt<std::uint32_t>(element, "id"));
        if (std::ranges::find(styles, geom::DimStyleId{id}, &geom::DimStyle::id) != styles.end()) {
            return tl::unexpected(element.errorAt("id", Kind::Inconsistent, "repeated id"));
        }
        FEM_IO_ASSIGN(name, stringAt(element, "name"));
        if (name.empty() ||
            std::ranges::any_of(
                styles,
                [&name](const geom::DimStyle& style) { return sameName(style.name, name); }) ||
            ((id == 0) != (name == "Standard"))) {
            return tl::unexpected(element.errorAt(
                "name", Kind::Inconsistent,
                "a style name must be filled and distinct, and \"Standard\" is the style 0"));
        }
        geom::DimStyle style{.id = geom::DimStyleId{id}, .name = std::move(name)};
        FEM_IO_ASSIGN(textHeight, numberAt(element, "textHeight"));
        FEM_IO_ASSIGN(arrowSize, numberAt(element, "arrowSize"));
        FEM_IO_ASSIGN(extensionOffset, numberAt(element, "extensionOffset"));
        FEM_IO_ASSIGN(extensionBeyond, numberAt(element, "extensionBeyond"));
        FEM_IO_ASSIGN(textGap, numberAt(element, "textGap"));
        FEM_IO_ASSIGN(decimals, integerAt<int>(element, "decimals"));
        FEM_IO_ASSIGN(angleDecimals, integerAt<int>(element, "angleDecimals"));
        FEM_IO_ASSIGN(scale, numberAt(element, "scale"));
        FEM_IO_ASSIGN(prefix, stringAt(element, "prefix"));
        FEM_IO_ASSIGN(suffix, stringAt(element, "suffix"));
        FEM_IO_ASSIGN(textAbove, booleanAt(element, "textAbove"));
        style.textHeight = textHeight;
        style.arrowSize = arrowSize;
        style.extensionOffset = extensionOffset;
        style.extensionBeyond = extensionBeyond;
        style.textGap = textGap;
        style.decimals = decimals;
        style.angleDecimals = angleDecimals;
        style.scale = scale;
        style.prefix = std::move(prefix);
        style.suffix = std::move(suffix);
        style.textAbove = textAbove;
        if (!geom::inRange(style)) {
            return tl::unexpected(
                element.error(Kind::Inconsistent, "a value of the style is out of its range"));
        }
        styles.push_back(std::move(style));
    }
    if (std::ranges::find(styles, geom::DimStyleId{}, &geom::DimStyle::id) == styles.end()) {
        return tl::unexpected(
            stylesValue.error(Kind::Inconsistent, "the style \"Standard\" is missing"));
    }
    return styles;
}

// REQ-018-30: a dimension refers to a style of the drawing, and its anchors
// to entities of the drawing that are not dimensions.
Decoded<void> checkDimension(const geom::DimensionEntity& d, const JsonReader& element,
                             const std::vector<geom::DimStyle>& styles,
                             const std::vector<geom::Entity>& entities)
{
    FEM_IO_ASSIGN(body, element.at("dimension"));
    if (std::ranges::find(styles, d.style, &geom::DimStyle::id) == styles.end()) {
        return tl::unexpected(body.errorAt("style", Kind::Inconsistent, "no style with this id"));
    }
    const auto plain = [&entities](geom::EntityId id) {
        const auto found = std::ranges::find(entities, id, &geom::Entity::id);
        return found != entities.end() && !geom::isDimension(*found);
    };
    FEM_IO_ASSIGN(anchorsValue, body.at("anchors"));
    for (std::size_t i = 0; i < d.anchors.size(); ++i) {
        const auto& anchor = d.anchors[i];
        if (!anchor) {
            continue;
        }
        FEM_IO_ASSIGN(anchorValue, anchorsValue.at(i));
        if (!plain(anchor->entity)) {
            return tl::unexpected(anchorValue.errorAt("entity", Kind::Inconsistent,
                                                      "no entity with this id, or a dimension"));
        }
        if (anchor->kind == geom::Anchor::Kind::Intersection && !plain(anchor->other)) {
            return tl::unexpected(anchorValue.errorAt("other", Kind::Inconsistent,
                                                      "no entity with this id, or a dimension"));
        }
    }
    return {};
}

// Design 019 §5.9: a UCS, its origin and its axes.
Json writeUcs(const geom::Ucs& ucs)
{
    return {{"origin", writeVector<3>(ucs.origin)},
            {"x", writeVector<3>(ucs.x)},
            {"y", writeVector<3>(ucs.y)}};
}

// The axes must be unit and at right angles (within 1e-9), and finite.
Decoded<geom::Ucs> readUcs(const JsonReader& value)
{
    FEM_IO_ASSIGN(origin, vectorAt<3>(value, "origin"));
    FEM_IO_ASSIGN(x, vectorAt<3>(value, "x"));
    FEM_IO_ASSIGN(y, vectorAt<3>(value, "y"));
    constexpr double kAxisTolerance = 1e-9;
    const bool unit = std::abs(x.norm() - 1.0) <= kAxisTolerance &&
                      std::abs(y.norm() - 1.0) <= kAxisTolerance; // false for NaN
    if (!origin.allFinite() || !unit || std::abs(x.dot(y)) > kAxisTolerance) {
        return tl::unexpected(value.error(Kind::Inconsistent,
                                          "a UCS needs a finite origin and unit axes at right "
                                          "angles"));
    }
    return geom::Ucs{.origin = origin, .x = x, .y = y};
}

Json writeUcsTable(const geom::Drawing& drawing)
{
    Json named = Json::array();
    for (const geom::NamedUcs& u : drawing.namedUcs()) {
        Json object = writeUcs(u.ucs);
        object["id"] = static_cast<std::uint32_t>(u.id);
        object["name"] = u.name;
        named.push_back(std::move(object));
    }
    return {{"current", writeUcs(drawing.currentUcs())},
            {"named", std::move(named)},
            {"lastId", drawing.lastUcsId()}};
}

// REQ-019-05, 29: the named UCS with distinct ids and names (capitals
// aside), none empty nor "World", and the last id at least the largest.
Decoded<geom::UcsTable> readUcsTable(const JsonReader& value)
{
    FEM_IO_ASSIGN(currentValue, value.at("current"));
    FEM_IO_ASSIGN(current, readUcs(currentValue));
    FEM_IO_ASSIGN(lastId, integerAt<std::uint32_t>(value, "lastId"));
    FEM_IO_ASSIGN(namedValue, value.at("named"));
    FEM_IO_ASSIGN(elements, namedValue.elements());
    geom::UcsTable table{.current = current, .named = {}, .lastId = lastId};
    table.named.reserve(elements.size());
    for (const JsonReader& element : elements) {
        FEM_IO_ASSIGN(id, integerAt<std::uint32_t>(element, "id"));
        if (id == 0 || id > lastId ||
            std::ranges::find(table.named, geom::UcsId{id}, &geom::NamedUcs::id) !=
                table.named.end()) {
            return tl::unexpected(element.errorAt("id", Kind::Inconsistent,
                                                  "an id must be distinct, from 1 to the last id"));
        }
        FEM_IO_ASSIGN(name, stringAt(element, "name"));
        if (name.empty() || sameName(name, "World") ||
            std::ranges::any_of(
                table.named, [&name](const geom::NamedUcs& u) { return sameName(u.name, name); })) {
            return tl::unexpected(element.errorAt(
                "name", Kind::Inconsistent, "a UCS name must be filled, distinct and not World"));
        }
        FEM_IO_ASSIGN(ucs, readUcs(element));
        table.named.push_back({.id = geom::UcsId{id}, .name = std::move(name), .ucs = ucs});
    }
    return table;
}

} // namespace

Json writeDimStyle(const geom::DimStyle& style)
{
    return {{"id", static_cast<std::uint32_t>(style.id)},
            {"name", style.name},
            {"textHeight", writeNumber(style.textHeight)},
            {"arrowSize", writeNumber(style.arrowSize)},
            {"extensionOffset", writeNumber(style.extensionOffset)},
            {"extensionBeyond", writeNumber(style.extensionBeyond)},
            {"textGap", writeNumber(style.textGap)},
            {"decimals", style.decimals},
            {"angleDecimals", style.angleDecimals},
            {"scale", writeNumber(style.scale)},
            {"prefix", style.prefix},
            {"suffix", style.suffix},
            {"textAbove", style.textAbove}};
}

namespace {

// REQ-034-17: each option only when not at its default.
Json writeTransientSettings(const setup::TransientSettings& settings)
{
    const setup::TransientSettings defaults;
    Json object = Json::object();
    if (settings.method != defaults.method) {
        object["method"] = writeEnum(settings.method);
    }
    putChanged(object, "duration", settings.duration, defaults.duration);
    putChanged(object, "step", settings.step, defaults.step);
    if (settings.outputEvery != defaults.outputEvery) {
        object["outputEvery"] = settings.outputEvery;
    }
    if (settings.initial != defaults.initial) {
        object["initial"] = writeEnum(settings.initial);
    }
    putChanged(object, "newmarkBeta", settings.newmarkBeta, defaults.newmarkBeta);
    putChanged(object, "newmarkGamma", settings.newmarkGamma, defaults.newmarkGamma);
    if (settings.modes != defaults.modes) {
        object["modes"] = settings.modes;
    }
    if (settings.damping != defaults.damping) {
        object["damping"] = writeEnum(settings.damping);
    }
    putChanged(object, "alpha", settings.alpha, defaults.alpha);
    putChanged(object, "beta", settings.beta, defaults.beta);
    putChanged(object, "frequency1", settings.frequency1, defaults.frequency1);
    putChanged(object, "ratio1", settings.ratio1, defaults.ratio1);
    putChanged(object, "frequency2", settings.frequency2, defaults.frequency2);
    putChanged(object, "ratio2", settings.ratio2, defaults.ratio2);
    putChanged(object, "ratio", settings.ratio, defaults.ratio);
    if (settings.groundMotion != defaults.groundMotion) {
        object["groundMotion"] = settings.groundMotion;
    }
    if (settings.groundAcceleration != defaults.groundAcceleration) {
        object["groundAcceleration"] = writeVector<3>(settings.groundAcceleration);
    }
    if (settings.groundFunction != defaults.groundFunction) {
        object["groundFunction"] = writeTimeFunction(settings.groundFunction);
    }
    return object;
}

// The duration and the step, and the steps they give.
Decoded<void> readTimeSpan(const JsonReader& value, setup::TransientSettings& settings)
{
    const auto isPositive = [](double number) { return number > 0.0; };
    constexpr std::string_view kPositive = "a finite number above zero";
    FEM_IO_TRY(readOption(value, "duration", settings.duration, isPositive, kPositive));
    FEM_IO_TRY(readOption(value, "step", settings.step, isPositive, kPositive));
    // A little more than the limit is the rounding of the division.
    if (settings.duration / settings.step > static_cast<double>(core::kMaxTimeSteps) + 1e-3) {
        return tl::unexpected(value.errorAt(
            value.has("step") ? "step" : "duration", Kind::Inconsistent,
            "more than " + std::to_string(core::kMaxTimeSteps) + " steps in the duration"));
    }
    if (value.has("outputEvery")) {
        FEM_IO_ASSIGN(outputEvery, integerAt<int>(value, "outputEvery"));
        if (outputEvery < 1) {
            return tl::unexpected(
                value.errorAt("outputEvery", Kind::Inconsistent, "at least 1 step"));
        }
        settings.outputEvery = outputEvery;
    }
    return {};
}

Decoded<void> readDamping(const JsonReader& value, setup::TransientSettings& settings)
{
    if (value.has("damping")) {
        FEM_IO_ASSIGN(damping, enumAt<setup::DampingChoice>(value, "damping"));
        settings.damping = damping;
    }
    const auto isNotNegative = [](double number) { return number >= 0.0; };
    constexpr std::string_view kNotNegative = "a finite non-negative number";
    FEM_IO_TRY(readOption(value, "alpha", settings.alpha, isNotNegative, kNotNegative));
    FEM_IO_TRY(readOption(value, "beta", settings.beta, isNotNegative, kNotNegative));
    const auto isPositive = [](double number) { return number > 0.0; };
    constexpr std::string_view kPositive = "a finite number above zero";
    FEM_IO_TRY(readOption(value, "frequency1", settings.frequency1, isPositive, kPositive));
    FEM_IO_TRY(readOption(value, "frequency2", settings.frequency2, isPositive, kPositive));
    const auto isRatio = [](double ratio) { return ratio >= 0.0 && ratio < 1.0; };
    constexpr std::string_view kRatio = "a damping ratio from 0 to below 1";
    FEM_IO_TRY(readOption(value, "ratio1", settings.ratio1, isRatio, kRatio));
    FEM_IO_TRY(readOption(value, "ratio2", settings.ratio2, isRatio, kRatio));
    FEM_IO_TRY(readOption(value, "ratio", settings.ratio, isRatio, kRatio));
    return {};
}

Decoded<void> readGroundMotion(const JsonReader& value, setup::TransientSettings& settings)
{
    if (value.has("groundMotion")) {
        FEM_IO_ASSIGN(groundMotion, booleanAt(value, "groundMotion"));
        settings.groundMotion = groundMotion;
    }
    if (value.has("groundAcceleration")) {
        FEM_IO_ASSIGN(acceleration, vectorAt<3>(value, "groundAcceleration"));
        if (!acceleration.allFinite()) {
            return tl::unexpected(
                value.errorAt("groundAcceleration", Kind::Inconsistent, "finite numbers"));
        }
        settings.groundAcceleration = acceleration;
    }
    if (value.has("groundFunction")) {
        FEM_IO_ASSIGN(functionValue, value.at("groundFunction"));
        FEM_IO_ASSIGN(function, readTimeFunction(functionValue));
        settings.groundFunction = std::move(function);
    }
    return {};
}

// Each number within what it can mean. What depends on two options (the
// stability of the Newmark constants, the two frequencies of the damping, the
// modal ratio with Newmark) is left for the analysis, which refuses it with
// its message (REQ-034-11): the project of a refused analysis must open again.
Decoded<setup::TransientSettings> readTransientSettings(const JsonReader& value)
{
    setup::TransientSettings settings;
    if (value.has("method")) {
        FEM_IO_ASSIGN(method, enumAt<setup::IntegrationChoice>(value, "method"));
        settings.method = method;
    }
    if (value.has("initial")) {
        FEM_IO_ASSIGN(initial, enumAt<setup::InitialChoice>(value, "initial"));
        settings.initial = initial;
    }
    FEM_IO_TRY(readTimeSpan(value, settings));
    const auto isNotNegative = [](double number) { return number >= 0.0; };
    constexpr std::string_view kNotNegative = "a finite non-negative number";
    FEM_IO_TRY(readOption(value, "newmarkBeta", settings.newmarkBeta, isNotNegative, kNotNegative));
    FEM_IO_TRY(
        readOption(value, "newmarkGamma", settings.newmarkGamma, isNotNegative, kNotNegative));
    if (value.has("modes")) {
        FEM_IO_ASSIGN(modes, integerAt<int>(value, "modes"));
        if (modes < 1 || modes > core::kMaxFrequencies) {
            return tl::unexpected(
                value.errorAt("modes", Kind::Inconsistent,
                              "from 1 to " + std::to_string(core::kMaxFrequencies) + " modes"));
        }
        settings.modes = modes;
    }
    FEM_IO_TRY(readDamping(value, settings));
    FEM_IO_TRY(readGroundMotion(value, settings));
    return settings;
}

} // namespace

Json writeAnalysisSettings(const setup::AnalysisSettings& settings)
{
    Json object{{"type", writeEnum(settings.type)},
                {"tolerance", writeNumber(settings.tolerance)},
                {"maxIterations", settings.maxIterations},
                {"modes", settings.modes}};
    // REQ-025-26: the solver, each only when not at its default, so that
    // the settings of earlier projects write as before.
    const setup::AnalysisSettings defaults;
    if (settings.solver != defaults.solver) {
        object["solver"] = writeEnum(settings.solver);
    }
    if (settings.solverTolerance != defaults.solverTolerance) {
        object["solverTolerance"] = writeNumber(settings.solverTolerance);
    }
    if (settings.solverIterations != defaults.solverIterations) {
        object["solverIterations"] = settings.solverIterations;
    }
    if (settings.gpu != defaults.gpu) { // REQ-038-10
        object["gpu"] = writeEnum(settings.gpu);
    }
    // REQ-033-13: the modal analysis, in the same way.
    if (settings.frequencies != defaults.frequencies) {
        object["frequencies"] = settings.frequencies;
    }
    if (settings.mass != defaults.mass) {
        object["mass"] = writeEnum(settings.mass);
    }
    if (settings.transient != defaults.transient) { // REQ-034-17
        object["transient"] = writeTransientSettings(settings.transient);
    }
    return object;
}

Decoded<setup::AnalysisSettings> readAnalysisSettings(const JsonReader& value)
{
    FEM_IO_ASSIGN(type, enumAt<setup::AnalysisType>(value, "type"));
    FEM_IO_ASSIGN(tolerance, numberAt(value, "tolerance"));
    FEM_IO_ASSIGN(maxIterations, integerAt<int>(value, "maxIterations"));
    FEM_IO_ASSIGN(modes, integerAt<int>(value, "modes"));
    setup::AnalysisSettings settings{
        .type = type, .tolerance = tolerance, .maxIterations = maxIterations, .modes = modes};
    if (value.has("solver")) { // version 9 (REQ-025-26)
        FEM_IO_ASSIGN(solver, enumAt<setup::SolverChoice>(value, "solver"));
        settings.solver = solver;
    }
    if (value.has("solverTolerance")) {
        FEM_IO_ASSIGN(solverTolerance, numberAt(value, "solverTolerance"));
        if (!(solverTolerance > 0.0)) {
            return tl::unexpected(
                value.errorAt("solverTolerance", Kind::Inconsistent, "a positive tolerance"));
        }
        settings.solverTolerance = solverTolerance;
    }
    if (value.has("solverIterations")) {
        FEM_IO_ASSIGN(solverIterations, integerAt<int>(value, "solverIterations"));
        if (solverIterations < 0) {
            return tl::unexpected(value.errorAt("solverIterations", Kind::Inconsistent,
                                                "a non-negative number of iterations"));
        }
        settings.solverIterations = solverIterations;
    }
    if (value.has("gpu")) { // version 19 (REQ-038-10)
        FEM_IO_ASSIGN(gpu, enumAt<setup::GpuChoice>(value, "gpu"));
        settings.gpu = gpu;
    }
    if (value.has("frequencies")) { // version 14 (REQ-033-13)
        FEM_IO_ASSIGN(frequencies, integerAt<int>(value, "frequencies"));
        if (frequencies < 1 || frequencies > core::kMaxFrequencies) {
            return tl::unexpected(value.errorAt(
                "frequencies", Kind::Inconsistent,
                "from 1 to " + std::to_string(core::kMaxFrequencies) + " frequencies"));
        }
        settings.frequencies = frequencies;
    }
    if (value.has("mass")) {
        FEM_IO_ASSIGN(mass, enumAt<setup::MassChoice>(value, "mass"));
        settings.mass = mass;
    }
    if (value.has("transient")) { // version 15 (REQ-034-17)
        FEM_IO_ASSIGN(transientValue, value.at("transient"));
        FEM_IO_ASSIGN(transient, readTransientSettings(transientValue));
        settings.transient = std::move(transient);
    }
    return settings;
}

Json writeDrawing(const geom::Drawing& drawing)
{
    Json entities = Json::array();
    for (const geom::Entity& entity : drawing.entities()) {
        Json object = writeShape(entity.shape);
        object["id"] = static_cast<std::uint64_t>(entity.id);
        object["layer"] = static_cast<std::uint32_t>(entity.layer);
        if (entity.color) {
            object["color"] = writeColor(*entity.color);
        }
        entities.push_back(std::move(object));
    }
    Json layers = Json::array();
    for (const geom::Layer& layer : drawing.layers()) {
        layers.push_back({{"id", static_cast<std::uint32_t>(layer.id)},
                          {"name", layer.name},
                          {"color", writeColor(layer.color)},
                          {"visible", layer.visible},
                          {"locked", layer.locked}});
    }
    Json styles = Json::array();
    for (const geom::DimStyle& style : drawing.dimStyles()) {
        styles.push_back(writeDimStyle(style));
    }
    Json object{{"lastId", drawing.lastId()},
                {"entities", std::move(entities)},
                {"layers", std::move(layers)},
                {"currentLayer", static_cast<std::uint32_t>(drawing.currentLayer())},
                {"dimStyles", std::move(styles)},
                {"currentDimStyle", static_cast<std::uint32_t>(drawing.currentDimStyle())},
                {"ucs", writeUcsTable(drawing)},
                {"keepRegionSources", drawing.keepRegionSources()},
                {"solids", writeSolidSettings(drawing.solidSettings())}};
    // REQ-028-24 (version 12): the order of the elements, only when not the
    // default (Linear, what version 11 had). REQ-029-17 (version 13): and
    // the family of the quadratic elements.
    if (drawing.meshSettings() != geom::MeshSettings{}) {
        object["meshSettings"] = {{"order", writeEnum(drawing.meshSettings().order)},
                                  {"family", writeEnum(drawing.meshSettings().family)}};
    }
    return object;
}

Json writeSolidSettings(const geom::SolidSettings& settings)
{
    return {{"style", writeEnum(settings.style)},
            {"filletRadius", writeNumber(settings.filletRadius)},
            {"chamferFirst", writeNumber(settings.chamferFirst)},
            {"chamferSecond", writeNumber(settings.chamferSecond)},
            {"isolines", settings.isolines}};
}

// REQ-019b-25, 30: the visual style, the values of FILLETEDGE and
// CHAMFEREDGE, each finite and above 0, and the isolines, 0 to 2047.
Decoded<geom::SolidSettings> readSolidSettings(const JsonReader& value)
{
    FEM_IO_ASSIGN(style, enumAt<geom::VisualStyle>(value, "style"));
    geom::SolidSettings settings{.style = style};
    for (const auto& [key, field] :
         {std::pair{"filletRadius", &geom::SolidSettings::filletRadius},
          std::pair{"chamferFirst", &geom::SolidSettings::chamferFirst},
          std::pair{"chamferSecond", &geom::SolidSettings::chamferSecond}}) {
        FEM_IO_ASSIGN(number, numberAt(value, key));
        if (!(number > 0.0) || !std::isfinite(number)) {
            return tl::unexpected(
                value.errorAt(key, Kind::Inconsistent, "must be finite and above 0"));
        }
        settings.*field = number;
    }
    FEM_IO_ASSIGN(isolines, integerAt<std::int64_t>(value, "isolines"));
    if (isolines < 0 || isolines > geom::kMaxIsolines) {
        return tl::unexpected(value.errorAt("isolines", Kind::Inconsistent, "must be 0 to 2047"));
    }
    settings.isolines = static_cast<int>(isolines);
    return settings;
}

Decoded<geom::Drawing> readDrawing(const JsonReader& value)
{
    FEM_IO_ASSIGN(ucsValue, value.at("ucs"));
    FEM_IO_ASSIGN(ucs, readUcsTable(ucsValue));
    FEM_IO_ASSIGN(keepRegionSources, booleanAt(value, "keepRegionSources"));
    FEM_IO_ASSIGN(solidsValue, value.at("solids"));
    FEM_IO_ASSIGN(solids, readSolidSettings(solidsValue));
    FEM_IO_ASSIGN(lastId, integerAt<std::uint64_t>(value, "lastId"));
    FEM_IO_ASSIGN(layers, readLayers(value));
    const auto known = [&layers](geom::LayerId id) {
        return std::ranges::find(layers, id, &geom::Layer::id) != layers.end();
    };
    FEM_IO_ASSIGN(currentValue, value.at("currentLayer"));
    FEM_IO_ASSIGN(current, currentValue.integer<std::uint32_t>());
    const auto* currentLayer = [&]() -> const geom::Layer* {
        const auto found = std::ranges::find(layers, geom::LayerId{current}, &geom::Layer::id);
        return found == layers.end() ? nullptr : &*found;
    }();
    if (currentLayer == nullptr) {
        return tl::unexpected(currentValue.error(Kind::Inconsistent, "no layer with this id"));
    }
    if (!currentLayer->visible || currentLayer->locked) {
        return tl::unexpected(currentValue.error(Kind::Inconsistent,
                                                 "the current layer must be visible and unlocked"));
    }
    FEM_IO_ASSIGN(styles, readDimStyles(value));
    FEM_IO_ASSIGN(currentStyleValue, value.at("currentDimStyle"));
    FEM_IO_ASSIGN(currentStyle, currentStyleValue.integer<std::uint32_t>());
    if (std::ranges::find(styles, geom::DimStyleId{currentStyle}, &geom::DimStyle::id) ==
        styles.end()) {
        return tl::unexpected(currentStyleValue.error(Kind::Inconsistent, "no style with this id"));
    }
    FEM_IO_ASSIGN(entitiesValue, value.at("entities"));
    FEM_IO_ASSIGN(elements, entitiesValue.elements());
    std::vector<geom::Entity> entities;
    entities.reserve(elements.size());
    std::set<std::uint64_t> ids;
    for (const JsonReader& element : elements) {
        FEM_IO_ASSIGN(tagged, readTagged(element, {"layer", "color"}));
        if (!ids.insert(tagged.id).second) {
            return tl::unexpected(element.errorAt("id", Kind::Inconsistent, "repeated id"));
        }
        FEM_IO_ASSIGN(shape, readShape(tagged.kind, tagged.body, element));
        FEM_IO_ASSIGN(layer, integerAt<std::uint32_t>(element, "layer"));
        if (!known(geom::LayerId{layer})) {
            return tl::unexpected(
                element.errorAt("layer", Kind::Inconsistent, "no layer with this id"));
        }
        std::optional<geom::Color> color;
        if (element.has("color")) {
            FEM_IO_ASSIGN(colorValue, element.at("color"));
            FEM_IO_ASSIGN(own, readColor(colorValue));
            color = own;
        }
        entities.push_back({.id = geom::EntityId{tagged.id},
                            .shape = std::move(shape),
                            .layer = geom::LayerId{layer},
                            .color = color});
    }
    for (std::size_t i = 0; i < entities.size(); ++i) {
        if (const auto* d = std::get_if<geom::DimensionEntity>(&entities[i].shape)) {
            FEM_IO_TRY(checkDimension(*d, elements[i], styles, entities));
        }
    }
    geom::Drawing drawing;
    drawing.restore(std::move(entities), std::move(layers), geom::LayerId{current},
                    std::move(styles), geom::DimStyleId{currentStyle}, lastId, std::move(ucs),
                    keepRegionSources, solids);
    // After restore(), which gives the default settings.
    if (value.has("meshSettings")) {
        FEM_IO_ASSIGN(settingsValue, value.at("meshSettings"));
        FEM_IO_ASSIGN(order, enumAt<geom::ElementOrder>(settingsValue, "order"));
        // REQ-029-17: version 12 has no family, which is Serendipity.
        geom::ElementFamily family = geom::ElementFamily::Serendipity;
        if (settingsValue.has("family")) {
            FEM_IO_ASSIGN(read, enumAt<geom::ElementFamily>(settingsValue, "family"));
            family = read;
        }
        drawing.setMeshSettings({.order = order, .family = family});
    }
    return drawing;
}

Json writeDocument(const setup::Document& document)
{
    Json items = Json::array();
    for (const setup::Item& item : document.items()) {
        Json object = writeItemBody(item);
        object["id"] = static_cast<std::uint64_t>(setup::idOf(item));
        items.push_back(std::move(object));
    }
    Json object{{"lastId", document.lastId()},
                {"analysis", writeAnalysisSettings(document.analysis())},
                {"items", std::move(items)}};
    if (const auto active = document.activeCase()) {
        object["activeCase"] = static_cast<std::uint64_t>(*active);
    }
    return object;
}

Decoded<setup::Document> readDocument(const JsonReader& value, setup::UnitSystem units)
{
    FEM_IO_ASSIGN(lastId, integerAt<std::uint64_t>(value, "lastId"));

    FEM_IO_ASSIGN(analysisValue, value.at("analysis"));
    FEM_IO_ASSIGN(analysis, readAnalysisSettings(analysisValue));

    FEM_IO_ASSIGN(itemsValue, value.at("items"));
    FEM_IO_ASSIGN(elements, itemsValue.elements());
    std::vector<setup::Item> items;
    items.reserve(elements.size());
    std::set<std::uint64_t> ids;
    for (const JsonReader& element : elements) {
        FEM_IO_ASSIGN(item, readItem(element));
        if (!ids.insert(static_cast<std::uint64_t>(setup::idOf(item))).second) {
            return tl::unexpected(element.errorAt("id", Kind::Inconsistent, "repeated id"));
        }
        items.push_back(std::move(item));
    }

    std::optional<setup::ItemId> activeCase;
    if (value.has("activeCase")) {
        FEM_IO_ASSIGN(active, itemIdAt(value, "activeCase"));
        if (!ids.contains(static_cast<std::uint64_t>(active))) {
            return tl::unexpected(
                value.errorAt("activeCase", Kind::Inconsistent, "no item with this id"));
        }
        activeCase = active;
    }

    setup::Document document;
    document.restore(std::move(items), lastId, units, activeCase, analysis);
    return document;
}

} // namespace fem::io::detail
