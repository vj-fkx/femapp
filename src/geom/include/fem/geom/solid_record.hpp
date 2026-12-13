#pragma once

// Feature 019b (design §4.3, §5.8, ADR 0018): a solid as plain data, the
// format of the project for it. The tables hold the geometries (each a
// kind and its numbers, a basis by its index in a table, always a smaller
// one) and the topology, with every location applied to the geometry
// (no location is kept); io writes them as they are.

#include <fem/geom/drawing.hpp>

#include <tl/expected.hpp>

#include <cstdint>
#include <vector>

namespace fem::geom {

// The concrete kinds of Geom and Geom2d (design §5.8). The numbers are part
// of the format: never change them, only add.
enum class CurveRecordKind : std::uint8_t {
    Line = 0,
    Circle = 1,
    Ellipse = 2,
    Parabola = 3,
    Hyperbola = 4,
    Bezier = 5,
    BSpline = 6,
    Trimmed = 7,
    Offset = 8,
};
// The curves on the faces (Geom2d) have the same kinds and numbers.
using Curve2dRecordKind = CurveRecordKind;
enum class SurfaceRecordKind : std::uint8_t {
    Plane = 0,
    Cylinder = 1,
    Cone = 2,
    Sphere = 3,
    Torus = 4,
    LinearExtrusion = 5,
    Revolution = 6,
    Bezier = 7,
    BSpline = 8,
    RectangularTrimmed = 9,
    Offset = 10,
};

struct GeometryRecord
{
    std::uint8_t kind = 0; // a CurveRecordKind (3D and 2D) or a SurfaceRecordKind
    // NOLINTBEGIN(readability-redundant-member-init): see PolylineEntity::bulges.
    std::vector<double> values{};     // placements, radii, poles, weights, knots, bounds
    std::vector<std::int32_t> ints{}; // degrees, counts, multiplicities, flags, a basis
    // NOLINTEND(readability-redundant-member-init)

    friend bool operator==(const GeometryRecord&, const GeometryRecord&) = default;
};

struct SolidRecord
{
    // NOLINTBEGIN(readability-redundant-member-init): see PolylineEntity::bulges.
    std::vector<GeometryRecord> curves{};   // 3D
    std::vector<GeometryRecord> curves2d{}; // on the faces (pcurves)
    std::vector<GeometryRecord> surfaces{};
    std::vector<double> vertices{};       // x, y, z, tolerance per vertex
    std::vector<double> edgeValues{};     // per edge: tolerance, first, last
    std::vector<std::int32_t> edges{};    // per edge: see solid_record.cpp
    std::vector<double> faceTolerances{}; // per face
    std::vector<std::int32_t> faces{};    // per face: see solid_record.cpp
    std::vector<std::int32_t> shells{};   // per shell: see solid_record.cpp
    // NOLINTEND(readability-redundant-member-init)

    friend bool operator==(const SolidRecord&, const SolidRecord&) = default;
};

// UnknownKind: a geometry outside the kinds above (when saving) or a kind
// number not known (when reading); BadIndex: a reference out of its table
// or a count that does not fit; Invalid: the shape read is not a valid
// solid.
enum class RecordProblem : std::uint8_t { UnknownKind, BadIndex, Invalid };

[[nodiscard]] tl::expected<SolidRecord, RecordProblem> solidRecord(const SolidEntity& solid);
[[nodiscard]] tl::expected<SolidEntity, RecordProblem> solidFromRecord(const SolidRecord& record);

} // namespace fem::geom
