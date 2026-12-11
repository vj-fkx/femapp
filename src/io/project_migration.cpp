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

} // namespace

void migrate(Json& tree, int from)
{
    assert(from >= 1 && from <= kProjectFormatVersion);
    // One step per version, in order, each changing the tree in place. A
    // new version must add its step here, and the frame_v1 and frame_v2
    // files of the tests must keep opening.
    static_assert(kProjectFormatVersion == 3, "add the step to the new version below");
    if (from < 2) {
        fromVersion1(tree);
    }
    if (from < 3) {
        fromVersion2(tree);
    }
}

} // namespace fem::io::detail
