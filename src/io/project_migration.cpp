#include "project_migration.hpp"

#include "project_model.hpp"

#include <fem/io/project.hpp>

#include <cassert>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace fem::io::detail {

namespace {

// Feature 016 (design §5.9, REQ-016-36): the layer "0" (white, visible,
// unlocked) is the only one and the current one, and every entity is on it.
// A drawing that is not as version 1 had it is left alone, for the reading
// to refuse with its pointer.
void fromVersion1(Json& tree)
{
    if (!tree.is_object() || !tree.contains("drawing") || !tree["drawing"].is_object()) {
        return;
    }
    Json& drawing = tree["drawing"];
    drawing["layers"] = Json::array({Json{{"id", 0},
                                          {"name", "0"},
                                          {"color", Json::array({255, 255, 255})},
                                          {"visible", true},
                                          {"locked", false}}});
    drawing["currentLayer"] = 0;
    if (!drawing.contains("entities") || !drawing["entities"].is_array()) {
        return;
    }
    for (Json& entity : drawing["entities"]) {
        if (entity.is_object()) {
            entity["layer"] = 0;
        }
    }
}

// Feature 018 (design §5.9, REQ-018-30): the dimension styles hold only
// the "Standard", which is the current one.
void fromVersion2(Json& tree)
{
    if (!tree.is_object() || !tree.contains("drawing") || !tree["drawing"].is_object()) {
        return;
    }
    Json& drawing = tree["drawing"];
    drawing["dimStyles"] = Json::array({writeDimStyle(geom::DimStyle{})});
    drawing["currentDimStyle"] = 0;
}

// Feature 019 (design §5.9, REQ-019-30): the World is the current UCS,
// there are no named UCS, and REGION erases what it uses.
void fromVersion3(Json& tree)
{
    if (!tree.is_object() || !tree.contains("drawing") || !tree["drawing"].is_object()) {
        return;
    }
    Json& drawing = tree["drawing"];
    const Json world{{"origin", Json::array({0.0, 0.0, 0.0})},
                     {"x", Json::array({1.0, 0.0, 0.0})},
                     {"y", Json::array({0.0, 1.0, 0.0})}};
    drawing["ucs"] = Json{{"current", world}, {"named", Json::array()}, {"lastId", 0}};
    drawing["keepRegionSources"] = false;
}

// Feature 019b (design §5.8, REQ-019b-26): no solids, and their settings
// as a new drawing has them.
void fromVersion4(Json& tree)
{
    if (!tree.is_object() || !tree.contains("drawing") || !tree["drawing"].is_object()) {
        return;
    }
    tree["drawing"]["solids"] = writeSolidSettings(geom::SolidSettings{});
}

// Calls `change` with the mesh options of every region body of the tree,
// adding an empty "mesh" where there is none.
template <typename Change>
void forEachRegionMesh(Json& tree, Change change)
{
    if (!tree.is_object() || !tree.contains("drawing") || !tree["drawing"].is_object()) {
        return;
    }
    Json& drawing = tree["drawing"];
    if (!drawing.contains("entities") || !drawing["entities"].is_array()) {
        return;
    }
    for (Json& entity : drawing["entities"]) {
        if (!entity.is_object() || !entity.contains("region") || !entity["region"].is_object()) {
            continue;
        }
        Json& body = entity["region"];
        if (!body.contains("mesh")) {
            body["mesh"] = Json::object();
        }
        if (body["mesh"].is_object()) {
            change(body["mesh"]);
        }
    }
}

// Feature 021 (design §5.12, REQ-021-25): a region without "mesh" has the
// default mesh options. REQ-022-21 (design 022 §5.10): the regions of
// version 5 and before had no mesh, so they become free (the default of
// 022), before the step to 7 marks the regions of 021 structured.
void fromVersion5(Json& tree)
{
    forEachRegionMesh(tree, [](Json& mesh) { mesh["method"] = "free"; });
}

// Feature 022 (design §5.10, REQ-022-21): the regions of version 6 were
// meshed structured (021); they stay so.
void fromVersion6(Json& tree)
{
    forEachRegionMesh(tree, [](Json& mesh) {
        if (!mesh.contains("method")) {
            mesh["method"] = "structured";
        }
    });
}

// Feature 024 (design §5.6, REQ-024-22): nothing to convert. The new items,
// actions and target lists are absent; the mesh map of version 7 has no
// region borders (the edge targets then need a new MESH) and the results
// have no 2D stresses nor spring forces: the readers take them as empty.
void fromVersion7(Json& /*tree*/)
{}

// Feature 025 (design §5.5, REQ-025-26): nothing to convert. The 3D items,
// actions and face targets are absent, the solver settings take their
// defaults and the results have no 3D stresses nor solver report: the
// readers take them as such.
void fromVersion8(Json& /*tree*/)
{}

// Feature 026 (design §5.11, REQ-026-26): nothing to convert. The solids
// have the default mesh options, the regions no sweep, and the solid face
// targets and the solid faces of the mesh map are absent.
void fromVersion9(Json& /*tree*/)
{}

// Feature 027 (design §5.11, REQ-027-29): nothing to convert. There are no
// surfaces, and the solids have the default mesh type (Sweep).
void fromVersion10(Json& /*tree*/)
{}

// Feature 028 (design §5.8, REQ-028-24, ADR 0027): the 2D and 3D results of
// version 11 kept `slots` tensors per element (4 and 8): "corners" (the count
// of the element's) and "tensors" (the stresses of the slots, the strains of
// the slots and the centroid stress, the corners first and zeros after
// them). Version 12 keeps the tables of the values at the element's nodes;
// the elements of version 11 were linear, so their corners are their nodes.
// A table that cannot be read is left as it is, for the reading to refuse.
void tableFromCorners(Json& result, const char* key, std::size_t size, std::size_t slots)
{
    if (!result.is_object() || !result.contains(key) || !result[key].is_object()) {
        return;
    }
    Json& old = result[key];
    if (!old.contains("corners") || !old.contains("tensors")) {
        return;
    }
    const JsonReader reader(old);
    const auto corners =
        reader.at("corners").and_then([](const JsonReader& r) { return r.blob<std::uint8_t>(); });
    const auto tensors =
        reader.at("tensors").and_then([](const JsonReader& r) { return r.blob<double>(); });
    const std::size_t perElement = size * ((2 * slots) + 1);
    if (!corners || !tensors || tensors->size() != perElement * corners->size()) {
        return;
    }
    std::vector<std::uint64_t> offsets{0};
    std::vector<double> stress;
    std::vector<double> strain;
    std::vector<double> centroid;
    for (std::size_t e = 0; e < corners->size(); ++e) {
        const std::size_t count = (*corners)[e];
        if (count > slots) {
            return;
        }
        const auto at = tensors->begin() + static_cast<std::ptrdiff_t>(perElement * e);
        const auto take = [&](std::vector<double>& to, std::size_t from, std::size_t n) {
            to.insert(to.end(), at + static_cast<std::ptrdiff_t>(size * from),
                      at + static_cast<std::ptrdiff_t>(size * (from + n)));
        };
        take(stress, 0, count);
        take(strain, slots, count);
        take(centroid, 2 * slots, 1);
        offsets.push_back(offsets.back() + count);
    }
    old = Json{{"offsets", writeBlob<std::uint64_t>(offsets)},
               {"stress", writeBlob<double>(stress)},
               {"strain", writeBlob<double>(strain)},
               {"centroid", writeBlob<double>(centroid)}};
}

// The order of the elements (Linear) and the integration of the assignments
// (Full) are absent, which the reading takes as such.
void fromVersion11(Json& tree)
{
    if (!tree.is_object() || !tree.contains("results") || !tree["results"].is_array()) {
        return;
    }
    for (Json& result : tree["results"]) {
        if (!result.is_object()) {
            continue;
        }
        std::vector<Json*> statics;
        if (result.contains("static")) {
            statics.push_back(&result["static"]);
        }
        if (result.contains("secondOrder") && result["secondOrder"].is_object() &&
            result["secondOrder"].contains("result")) {
            statics.push_back(&result["secondOrder"]["result"]);
        }
        for (Json* data : statics) {
            tableFromCorners(*data, "planes", 4, 4);
            tableFromCorners(*data, "solids", 6, 8);
        }
    }
}

// REQ-029-17: the family of the quadratic elements is absent, which the
// reading takes as Serendipity (what version 12 made).
void fromVersion12(Json& /*tree*/)
{}

// REQ-033-13: version 14 only adds what the modal analysis brings (its
// options, its results and the nodal masses), absent in version 13.
void fromVersion13(Json& /*tree*/)
{}

// REQ-034-17: version 15 only adds what the transient analysis brings (its
// options, its results and the time functions of the cases), absent before.
void fromVersion14(Json& /*tree*/)
{}

// REQ-035-14: version 16 only adds the shells (their assignments, loads,
// targets, edges in the map and results), absent before.
void fromVersion15(Json& /*tree*/)
{}

// REQ-036-09: version 17 only adds the connections to solids and the offset of
// a beam along the normal of a shell, absent before.
void fromVersion16(Json& /*tree*/)
{}

// REQ-037-12: version 18 only adds the mesh type Tetrahedra of a solid and the
// reasons one was left out, absent before.
void fromVersion17(Json& /*tree*/)
{}

// REQ-038-10, 11: version 19 only adds the choice of the graphics card and
// what the solver report says of it, absent before.
void fromVersion18(Json& /*tree*/)
{}

} // namespace

void migrate(Json& tree, int from)
{
    assert(from >= 1 && from <= kProjectFormatVersion);
    // One step per version, in order, each changing the tree in place. A
    // new version must add its step here, and the frame_v1 to frame_v4
    // files of the tests must keep opening.
    static_assert(kProjectFormatVersion == 19, "add the step to the new version below");
    if (from < 2) {
        fromVersion1(tree);
    }
    if (from < 3) {
        fromVersion2(tree);
    }
    if (from < 4) {
        fromVersion3(tree);
    }
    if (from < 5) {
        fromVersion4(tree);
    }
    if (from < 6) {
        fromVersion5(tree);
    }
    if (from < 7) {
        fromVersion6(tree);
    }
    if (from < 8) {
        fromVersion7(tree);
    }
    if (from < 9) {
        fromVersion8(tree);
    }
    if (from < 10) {
        fromVersion9(tree);
    }
    if (from < 11) {
        fromVersion10(tree);
    }
    if (from < 12) {
        fromVersion11(tree);
    }
    if (from < 13) {
        fromVersion12(tree);
    }
    if (from < 14) {
        fromVersion13(tree);
    }
    if (from < 15) {
        fromVersion14(tree);
    }
    if (from < 16) {
        fromVersion15(tree);
    }
    if (from < 17) {
        fromVersion16(tree);
    }
    if (from < 18) {
        fromVersion17(tree);
    }
    if (from < 19) {
        fromVersion18(tree);
    }
}

} // namespace fem::io::detail
