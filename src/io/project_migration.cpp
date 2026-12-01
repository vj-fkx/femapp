#include "project_migration.hpp"

#include <fem/io/project.hpp>

#include <cassert>

namespace fem::io::detail {

void migrate(Json& tree, int from)
{
    assert(from >= 1 && from <= kProjectFormatVersion);
    // One step per version, in order, each changing the tree in place:
    //
    //     if (from < 2) { fromVersion1(tree); }
    //
    // Version 1 is the first, so there is none yet. A new version must add
    // its step here, and the frame_v1 files of the tests must keep opening.
    static_assert(kProjectFormatVersion == 1, "add the step to the new version above");
    (void)tree;
    (void)from;
}

} // namespace fem::io::detail
