#pragma once

// REQ-041-04: the texts of the modules without Qt (core, setup, io) in the
// language of the interface. Those modules build their messages in English
// from fixed phrases, numbers and names; here each phrase is translated.

#include <QString>

#include <string_view>

namespace fem::app {

// The text with every known phrase translated. Quoted names, numbers and
// whatever is not known stay as they are.
[[nodiscard]] QString engineText(std::string_view text);

} // namespace fem::app
