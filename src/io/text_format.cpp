#include "text_format.hpp"

#include <algorithm>
#include <cassert>
#include <concepts>
#include <cstddef>
#include <cstdint>
#include <string>
#include <string_view>
#include <utility>

namespace fem::io::detail {

namespace {

constexpr std::size_t kIndent = 2;
constexpr std::size_t kNumbersPerLine = 8;

class TextWriter
{
public:
    void write(const Json& node, std::size_t depth)
    {
        switch (node.type()) {
        case Json::value_t::array:
            writeArray(node, depth);
            break;
        case Json::value_t::object:
            writeObject(node, depth);
            break;
        case Json::value_t::binary:
            writeBlob(node.get_binary(), depth);
            break;
        default:
            // Scalars and strings, escaped and formatted as nlohmann does.
            m_text += node.dump();
            break;
        }
    }

    [[nodiscard]] std::string take() { return std::move(m_text); }

private:
    void newLine(std::size_t depth)
    {
        m_text.push_back('\n');
        m_text.append(depth * kIndent, ' ');
    }

    void writeArray(const Json& node, std::size_t depth)
    {
        if (node.empty()) {
            m_text += "[]";
            return;
        }
        m_text.push_back('[');
        bool first = true;
        for (const Json& element : node) {
            if (!first) {
                m_text.push_back(',');
            }
            first = false;
            newLine(depth + 1);
            write(element, depth + 1);
        }
        newLine(depth);
        m_text.push_back(']');
    }

    void writeObject(const Json& node, std::size_t depth)
    {
        if (node.empty()) {
            m_text += "{}";
            return;
        }
        m_text.push_back('{');
        bool first = true;
        // The object is a sorted map, so the keys come out in order.
        for (const auto& [key, member] : node.get_ref<const Json::object_t&>()) {
            if (!first) {
                m_text.push_back(',');
            }
            first = false;
            newLine(depth + 1);
            m_text += Json(key).dump();
            m_text += ": ";
            write(member, depth + 1);
        }
        newLine(depth);
        m_text.push_back('}');
    }

    template <BlobElement T>
    void writeElements(const Json::binary_t& bytes, std::size_t depth)
    {
        const std::size_t count = bytes.size() / sizeof(T);
        for (std::size_t i = 0; i < count; ++i) {
            if (i > 0) {
                m_text.push_back(',');
                if (i % kNumbersPerLine == 0) {
                    newLine(depth + 1);
                } else {
                    m_text.push_back(' ');
                }
            }
            const T value = blob::readLittleEndian<T>(bytes.data() + i * sizeof(T));
            if constexpr (std::same_as<T, double>) {
                m_text += writeNumber(value).dump();
            } else {
                m_text += Json(value).dump();
            }
        }
    }

    // "[1, 2, 3, 4, 5, 6, 7, 8,\n  9, 10]": the following lines one level in.
    void writeBlob(const Json::binary_t& bytes, std::size_t depth)
    {
        m_text.push_back('[');
        switch (bytes.has_subtype() ? bytes.subtype() : 0) {
        case 1:
            writeElements<double>(bytes, depth);
            break;
        case 2:
            writeElements<std::int32_t>(bytes, depth);
            break;
        case 3:
            writeElements<std::int64_t>(bytes, depth);
            break;
        case 4:
            writeElements<std::uint64_t>(bytes, depth);
            break;
        case 5:
            writeElements<std::uint8_t>(bytes, depth);
            break;
        default:
            assert(false && "a blob as the codec writes it");
            break;
        }
        m_text.push_back(']');
    }

    std::string m_text;
};

} // namespace

std::string writeText(const Json& tree)
{
    TextWriter writer;
    writer.write(tree, 0);
    std::string text = writer.take();
    text.push_back('\n');
    return text;
}

tl::expected<Json, TextError> readText(std::string_view text)
{
    // nlohmann reports where a syntax error is only through an exception, so
    // it is caught here, at the edge.
    try {
        return Json::parse(text);
    } catch (const Json::parse_error& error) {
        // error.byte counts the characters read, the offending one included.
        const std::size_t at = std::min(error.byte, text.size() + 1);
        TextError failure{.line = 1, .column = 1, .detail = error.what()};
        for (std::size_t i = 0; i + 1 < at; ++i) {
            if (text[i] == '\n') {
                ++failure.line;
                failure.column = 1;
            } else {
                ++failure.column;
            }
        }
        return tl::unexpected(std::move(failure));
    }
}

} // namespace fem::io::detail
