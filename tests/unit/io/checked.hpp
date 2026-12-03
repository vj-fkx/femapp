#pragma once

// The value of an optional a test has just required. clang-tidy's
// bugprone-unchecked-optional-access does not see through Catch2's REQUIRE,
// so the check is made again here, once, before the access.

#include <optional>
#include <stdexcept>

namespace fem::io::test {

template <typename T>
const T& checked(const std::optional<T>& value)
{
    if (!value.has_value()) {
        throw std::logic_error("the optional is empty");
    }
    return *value;
}

} // namespace fem::io::test
