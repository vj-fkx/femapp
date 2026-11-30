#pragma once

// Feature 014 (T08): a project tree as the text format holds it (design
// §5.1.3): every blob node becomes an array of numbers, with the non-finite
// doubles as strings, and the whole goes through JSON text and back.

#include "json_codec.hpp"

#include <cstdint>
#include <cstring>
#include <type_traits>
#include <vector>

namespace fem::io::test {

namespace detail {

template <typename T>
nlohmann::json blobAsArray(const nlohmann::json::binary_t& bytes)
{
    // The tests run on little-endian machines (as the CI does).
    std::vector<T> values(bytes.size() / sizeof(T));
    if (!values.empty()) {
        std::memcpy(values.data(), bytes.data(), values.size() * sizeof(T));
    }
    nlohmann::json array = nlohmann::json::array();
    for (const T value : values) {
        if constexpr (std::is_floating_point_v<T>) {
            array.push_back(io::detail::writeNumber(value));
        } else {
            array.push_back(value);
        }
    }
    return array;
}

inline nlohmann::json withArrays(const nlohmann::json& value)
{
    if (value.is_binary()) {
        const auto& bytes = value.get_binary();
        switch (bytes.subtype()) {
        case 1:
            return blobAsArray<double>(bytes);
        case 2:
            return blobAsArray<std::int32_t>(bytes);
        case 3:
            return blobAsArray<std::int64_t>(bytes);
        case 4:
            return blobAsArray<std::uint64_t>(bytes);
        default:
            return blobAsArray<std::uint8_t>(bytes);
        }
    }
    if (value.is_object()) {
        nlohmann::json object = nlohmann::json::object();
        for (const auto& [key, member] : value.items()) {
            object[key] = withArrays(member);
        }
        return object;
    }
    if (value.is_array()) {
        nlohmann::json array = nlohmann::json::array();
        for (const auto& element : value) {
            array.push_back(withArrays(element));
        }
        return array;
    }
    return value;
}

} // namespace detail

// The tree with its blobs as arrays, through JSON text, as a file would be.
inline nlohmann::json throughText(const nlohmann::json& value)
{
    return nlohmann::json::parse(detail::withArrays(value).dump());
}

} // namespace fem::io::test
