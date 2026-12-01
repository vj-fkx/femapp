#pragma once

// Feature 014 (design §4; ADR 0012): the conversions of a project tree from
// an older format version to the current one, the same for both formats.

#include "json_codec.hpp"

namespace fem::io::detail {

// REQ-014-09: brings the tree of a file of version `from`, 1 to the current
// one, to the current version, in place, before it is read.
void migrate(Json& tree, int from);

} // namespace fem::io::detail
