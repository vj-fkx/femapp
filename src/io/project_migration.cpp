#include "project_migration.hpp"

#include "project_model.hpp"

#include <fem/io/project.hpp>

#include <cassert>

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

// Feature 021 (design §5.12, REQ-021-25): a region without "mesh" has the
// default mesh options, so the tree of version 5 is already one of
// version 6. The step is kept for the chain.
void fromVersion5(Json& /*tree*/)
{}

} // namespace

void migrate(Json& tree, int from)
{
    assert(from >= 1 && from <= kProjectFormatVersion);
    // One step per version, in order, each changing the tree in place. A
    // new version must add its step here, and the frame_v1 to frame_v4
    // files of the tests must keep opening.
    static_assert(kProjectFormatVersion == 6, "add the step to the new version below");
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
}

} // namespace fem::io::detail
