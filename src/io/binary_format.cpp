#include "binary_format.hpp"

#include "blob_spill.hpp"
#include "crc32.hpp"

#include <algorithm>
#include <array>
#include <bit>
#include <cassert>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace fem::io::detail {

namespace {

// The header (design §5.1.2). The first 16 bytes and the trailing headerCrc
// hold in every version.
constexpr std::size_t kVersionAt = 8;
constexpr std::size_t kHeaderSizeAt = 12;
constexpr std::size_t kFixedHeader = 16;
constexpr std::size_t kTreeSizeAt = 16;
constexpr std::size_t kBlobsSizeAt = 24;
constexpr std::size_t kTreeCrcAt = 32;
constexpr std::size_t kBlobsCrcAt = 36;
constexpr std::size_t kWrittenByAt = 40;
constexpr std::size_t kCrcSize = 4;
// The version 1 header with an empty writtenBy: 40 + 2 + 4, padded to 8.
constexpr std::size_t kMinHeaderV1 = 48;
constexpr std::size_t kAlignment = 8;

enum Tag : std::uint8_t {
    kNull = 0,
    kFalse = 1,
    kTrue = 2,
    kInteger = 3,
    kUnsigned = 4,
    kFloat = 5,
    kString = 6,
    kArray = 7,
    kObject = 8,
    kBlob = 9
};

// The size of a blob element by its subtype, 0 for an unknown one.
std::size_t elementSize(std::uint64_t subtype)
{
    switch (subtype) {
    case 1:
    case 3:
    case 4:
        return 8;
    case 2:
        return 4;
    case 5:
        return 1;
    default:
        return 0;
    }
}

constexpr std::size_t padTo8(std::size_t size)
{
    return (size + kAlignment - 1) / kAlignment * kAlignment;
}

std::span<const std::uint8_t> asBytes(std::string_view text)
{
    return {reinterpret_cast<const std::uint8_t*>(text.data()), text.size()};
}

void appendLittleEndian(std::string& out, std::uint64_t value, std::size_t size)
{
    for (std::size_t k = 0; k < size; ++k) {
        out.push_back(static_cast<char>(static_cast<std::uint8_t>(value >> (8 * k))));
    }
}

void storeLittleEndian(std::string& out, std::size_t at, std::uint64_t value, std::size_t size)
{
    for (std::size_t k = 0; k < size; ++k) {
        out[at + k] = static_cast<char>(static_cast<std::uint8_t>(value >> (8 * k)));
    }
}

std::uint64_t loadLittleEndian(std::string_view bytes, std::size_t at, std::size_t size)
{
    std::uint64_t value = 0;
    for (std::size_t k = 0; k < size; ++k) {
        value |= static_cast<std::uint64_t>(static_cast<std::uint8_t>(bytes[at + k])) << (8 * k);
    }
    return value;
}

void padWithZeros(std::string& out)
{
    out.append(padTo8(out.size()) - out.size(), '\0');
}

// --- Writing ------------------------------------------------------------------

class TreeWriter
{
public:
    void write(const Json& node)
    {
        switch (node.type()) {
        case Json::value_t::null:
            m_tree.push_back(static_cast<char>(kNull));
            break;
        case Json::value_t::boolean:
            m_tree.push_back(static_cast<char>(node.get<bool>() ? kTrue : kFalse));
            break;
        case Json::value_t::number_integer:
            m_tree.push_back(static_cast<char>(kInteger));
            appendLittleEndian(m_tree,
                               static_cast<std::uint64_t>(node.get<Json::number_integer_t>()), 8);
            break;
        case Json::value_t::number_unsigned:
            m_tree.push_back(static_cast<char>(kUnsigned));
            appendLittleEndian(m_tree, node.get<Json::number_unsigned_t>(), 8);
            break;
        case Json::value_t::number_float:
            m_tree.push_back(static_cast<char>(kFloat));
            appendLittleEndian(m_tree,
                               std::bit_cast<std::uint64_t>(node.get<Json::number_float_t>()), 8);
            break;
        case Json::value_t::string:
            m_tree.push_back(static_cast<char>(kString));
            writeText(node.get_ref<const Json::string_t&>());
            break;
        case Json::value_t::array:
            m_tree.push_back(static_cast<char>(kArray));
            appendLittleEndian(m_tree, node.size(), 4);
            for (const Json& element : node) {
                write(element);
            }
            break;
        case Json::value_t::object:
            m_tree.push_back(static_cast<char>(kObject));
            appendLittleEndian(m_tree, node.size(), 4);
            // The object is a sorted map, so the keys come out in order.
            for (const auto& [key, member] : node.get_ref<const Json::object_t&>()) {
                writeText(key);
                write(member);
            }
            break;
        case Json::value_t::binary:
            writeBlob(node.get_binary());
            break;
        case Json::value_t::discarded:
            assert(false && "a discarded value in the project tree");
            m_tree.push_back(static_cast<char>(kNull));
            break;
        }
    }

    [[nodiscard]] std::string& tree() { return m_tree; }
    [[nodiscard]] const std::vector<const Json::binary_t*>& blobs() const { return m_blobs; }
    [[nodiscard]] std::size_t blobsSize() const { return m_blobsSize; }

private:
    void writeText(const std::string& text)
    {
        appendLittleEndian(m_tree, text.size(), 4);
        m_tree.append(text);
    }

    void writeBlob(const Json::binary_t& bytes)
    {
        const bool away = BlobSpill::isPlace(bytes);
        const std::size_t length = away ? BlobSpill::sizeOf(bytes) : bytes.size();
        const std::uint64_t subtype =
            bytes.has_subtype() ? bytes.subtype() & (away ? BlobSpill::kMark - 1U : ~0U) : 0;
        const std::size_t size = elementSize(subtype);
        assert(size != 0 && length % size == 0 && "a blob as the codec writes it");
        m_tree.push_back(static_cast<char>(kBlob));
        m_tree.push_back(static_cast<char>(static_cast<std::uint8_t>(subtype)));
        appendLittleEndian(m_tree, size == 0 ? 0 : length / size, 8);
        appendLittleEndian(m_tree, m_blobsSize, 8);
        m_blobs.push_back(&bytes);
        m_blobsSize += padTo8(length);
    }

    std::string m_tree;
    std::vector<const Json::binary_t*> m_blobs;
    std::size_t m_blobsSize = 0;
};

// --- Reading ------------------------------------------------------------------

BinaryError corrupted(std::size_t at, std::string detail)
{
    return BinaryError{.kind = BinaryError::Kind::Corrupted,
                       .where = "byte " + std::to_string(at),
                       .detail = std::move(detail)};
}

BinaryError corruptedFile(std::string detail)
{
    return BinaryError{
        .kind = BinaryError::Kind::Corrupted, .where = {}, .detail = std::move(detail)};
}

class TreeReader
{
public:
    TreeReader(std::string_view file, std::size_t treeAt, std::size_t treeSize, std::size_t blobsAt,
               std::size_t blobsSize)
        : m_file(file)
        , m_at(treeAt)
        , m_end(treeAt + treeSize)
        , m_blobsAt(blobsAt)
        , m_blobsSize(blobsSize)
    {}

    tl::expected<Json, BinaryError> readRoot()
    {
        Json root;
        if (auto failure = read(root, 1)) {
            return tl::unexpected(std::move(*failure));
        }
        // What is left is the padding to 8 bytes, all zeros.
        if (m_end - m_at >= kAlignment) {
            return tl::unexpected(corrupted(m_at, "tree: bytes after the root"));
        }
        for (std::size_t at = m_at; at < m_end; ++at) {
            if (m_file[at] != '\0') {
                return tl::unexpected(corrupted(at, "tree: non-zero padding"));
            }
        }
        return root;
    }

private:
    using Failure = std::optional<BinaryError>;

    [[nodiscard]] std::size_t left() const { return m_end - m_at; }

    [[nodiscard]] Failure need(std::size_t size, std::string_view what) const
    {
        if (left() < size) {
            return corrupted(m_at, "tree: " + std::string(what) + " past the end of the tree");
        }
        return std::nullopt;
    }

    std::uint64_t take(std::size_t size)
    {
        const std::uint64_t value = loadLittleEndian(m_file, m_at, size);
        m_at += size;
        return value;
    }

    Failure readText(std::string& text)
    {
        if (auto failure = need(4, "a text size")) {
            return failure;
        }
        const std::size_t at = m_at;
        const auto size = static_cast<std::size_t>(take(4));
        if (left() < size) {
            return corrupted(at, "tree: a text of " + std::to_string(size) +
                                     " bytes past the end of the tree");
        }
        text.assign(m_file.substr(m_at, size));
        m_at += size;
        return std::nullopt;
    }

    Failure readCount(std::size_t& count, std::string_view what)
    {
        if (auto failure = need(4, what)) {
            return failure;
        }
        const std::size_t at = m_at;
        count = static_cast<std::size_t>(take(4));
        // Every element takes at least one byte.
        if (count > left()) {
            return corrupted(at, "tree: " + std::string(what) + " of " + std::to_string(count) +
                                     " past the end of the tree");
        }
        return std::nullopt;
    }

    Failure readBlob(Json& node, std::size_t tagAt)
    {
        if (auto failure = need(1 + 8 + 8, "a blob")) {
            return failure;
        }
        const auto subtype = static_cast<std::uint8_t>(take(1));
        const std::uint64_t count = take(8);
        const std::uint64_t offset = take(8);
        const std::size_t size = elementSize(subtype);
        if (size == 0) {
            return corrupted(tagAt, "tree: unknown blob type " + std::to_string(subtype));
        }
        if (offset % kAlignment != 0) {
            return corrupted(tagAt, "tree: a blob at offset " + std::to_string(offset) +
                                        ", not aligned to 8");
        }
        if (offset > m_blobsSize || count > (m_blobsSize - offset) / size) {
            return corrupted(tagAt, "tree: a blob of " + std::to_string(count) +
                                        " elements at offset " + std::to_string(offset) +
                                        " outside the blobs");
        }
        const auto* begin = reinterpret_cast<const std::uint8_t*>(m_file.data()) + m_blobsAt +
                            static_cast<std::size_t>(offset);
        node = Json::binary(
            std::vector<std::uint8_t>(begin, begin + static_cast<std::size_t>(count) * size),
            subtype);
        return std::nullopt;
    }

    Failure read(Json& node, std::size_t depth)
    {
        const std::size_t tagAt = m_at;
        if (depth > kBinaryMaxDepth) {
            return corrupted(tagAt, "tree: deeper than " + std::to_string(kBinaryMaxDepth));
        }
        if (auto failure = need(1, "a tag")) {
            return failure;
        }
        const auto tag = static_cast<std::uint8_t>(take(1));
        switch (tag) {
        case kNull:
            node = nullptr;
            return std::nullopt;
        case kFalse:
        case kTrue:
            node = tag == kTrue;
            return std::nullopt;
        case kInteger:
        case kUnsigned:
        case kFloat: {
            if (auto failure = need(8, "a number")) {
                return failure;
            }
            const std::uint64_t bits = take(8);
            if (tag == kInteger) {
                node = static_cast<Json::number_integer_t>(bits);
            } else if (tag == kUnsigned) {
                node = static_cast<Json::number_unsigned_t>(bits);
            } else {
                node = std::bit_cast<Json::number_float_t>(bits);
            }
            return std::nullopt;
        }
        case kString: {
            std::string text;
            if (auto failure = readText(text)) {
                return failure;
            }
            node = std::move(text);
            return std::nullopt;
        }
        case kArray: {
            std::size_t count = 0;
            if (auto failure = readCount(count, "an array")) {
                return failure;
            }
            node = Json::array();
            auto& elements = node.get_ref<Json::array_t&>();
            elements.resize(count);
            for (Json& element : elements) {
                if (auto failure = read(element, depth + 1)) {
                    return failure;
                }
            }
            return std::nullopt;
        }
        case kObject: {
            std::size_t count = 0;
            if (auto failure = readCount(count, "an object")) {
                return failure;
            }
            node = Json::object();
            auto& members = node.get_ref<Json::object_t&>();
            for (std::size_t i = 0; i < count; ++i) {
                const std::size_t keyAt = m_at;
                std::string key;
                if (auto failure = readText(key)) {
                    return failure;
                }
                auto [member, inserted] = members.try_emplace(std::move(key));
                if (!inserted) {
                    return corrupted(keyAt, "tree: the key \"" + member->first + "\" twice");
                }
                if (auto failure = read(member->second, depth + 1)) {
                    return failure;
                }
            }
            return std::nullopt;
        }
        case kBlob:
            return readBlob(node, tagAt);
        default:
            return corrupted(tagAt, "tree: unknown tag " + std::to_string(tag));
        }
    }

    std::string_view m_file;
    std::size_t m_at;
    std::size_t m_end;
    std::size_t m_blobsAt;
    std::size_t m_blobsSize;
};

} // namespace

bool hasBinarySignature(std::string_view bytes)
{
    return bytes.starts_with(kBinarySignature);
}

std::string encodeBinary(const Json& tree, std::string_view writtenBy)
{
    std::string file;
    const std::string header =
        encodeBinary(tree, writtenBy, [&file](std::string_view piece) { file.append(piece); });
    file.replace(0, header.size(), header);
    return file;
}

std::string encodeBinary(const Json& tree, std::string_view writtenBy,
                         const std::function<void(std::string_view)>& write)
{
    writtenBy = writtenBy.substr(0, std::numeric_limits<std::uint16_t>::max());

    TreeWriter writer;
    writer.write(tree);
    std::string& treeBytes = writer.tree();
    padWithZeros(treeBytes);

    const std::size_t headerSize = padTo8(kWrittenByAt + 2 + writtenBy.size() + kCrcSize);
    std::string header;
    header.append(kBinarySignature);
    appendLittleEndian(header, kBinaryFormatVersion, 4);
    appendLittleEndian(header, headerSize, 4);
    appendLittleEndian(header, treeBytes.size(), 8);
    appendLittleEndian(header, writer.blobsSize(), 8);
    appendLittleEndian(header, crc32(asBytes(treeBytes)), 4);
    appendLittleEndian(header, 0, 4); // blobsCrc, below
    appendLittleEndian(header, writtenBy.size(), 2);
    header.append(writtenBy);
    header.append(headerSize - kCrcSize - header.size(), '\0');
    appendLittleEndian(header, 0, 4); // headerCrc, below
    write(header);
    write(treeBytes);

    std::uint32_t blobsCrc = 0;
    const auto give = [&](std::span<const std::uint8_t> piece) {
        if (!piece.empty()) {
            blobsCrc = crc32(piece, blobsCrc);
            write({reinterpret_cast<const char*>(piece.data()), piece.size()});
        }
    };
    constexpr std::array<std::uint8_t, kAlignment> kZeros{};
    for (const Json::binary_t* blob : writer.blobs()) {
        std::size_t size = blob->size();
        if (BlobSpill::isPlace(*blob)) {
            size = BlobSpill::sizeOf(*blob);
            BlobSpill::current()->get(*blob, give);
        } else {
            give(*blob);
        }
        give(std::span(kZeros).first(padTo8(size) - size));
    }
    storeLittleEndian(header, kBlobsCrcAt, blobsCrc, 4);
    storeLittleEndian(header, headerSize - kCrcSize,
                      crc32(asBytes(std::string_view(header).substr(0, headerSize - kCrcSize))), 4);
    return header;
}

tl::expected<BinaryContent, BinaryError> decodeBinary(std::string_view bytes)
{
    // 1. The signature.
    if (!hasBinarySignature(bytes)) {
        return tl::unexpected(BinaryError{.kind = BinaryError::Kind::UnknownFormat,
                                          .where = {},
                                          .detail = "not the femapp binary signature"});
    }

    // 2. The header's size and CRC.
    if (bytes.size() < kFixedHeader) {
        return tl::unexpected(corruptedFile("header: truncated"));
    }
    const auto headerSize = static_cast<std::size_t>(loadLittleEndian(bytes, kHeaderSizeAt, 4));
    if (headerSize < kFixedHeader + kCrcSize) {
        return tl::unexpected(
            corrupted(kHeaderSizeAt, "header: a size of " + std::to_string(headerSize)));
    }
    if (headerSize > bytes.size()) {
        return tl::unexpected(corruptedFile("header: truncated"));
    }
    const std::size_t headerCrcAt = headerSize - kCrcSize;
    const auto storedHeaderCrc =
        static_cast<std::uint32_t>(loadLittleEndian(bytes, headerCrcAt, 4));
    if (crc32(asBytes(bytes.substr(0, headerCrcAt))) != storedHeaderCrc) {
        return tl::unexpected(corrupted(headerCrcAt, "header: the CRC does not match"));
    }

    // 3. The version.
    const auto version = static_cast<std::uint32_t>(loadLittleEndian(bytes, kVersionAt, 4));
    if (version == 0) {
        return tl::unexpected(corrupted(kVersionAt, "header: version 0"));
    }
    if (version > kBinaryFormatVersion) {
        return tl::unexpected(BinaryError{.kind = BinaryError::Kind::NewerFormat,
                                          .where = {},
                                          .detail = "format version " + std::to_string(version),
                                          .version = version});
    }

    // The rest of the version 1 header.
    if (headerSize < kMinHeaderV1 || headerSize % kAlignment != 0) {
        return tl::unexpected(
            corrupted(kHeaderSizeAt, "header: a size of " + std::to_string(headerSize)));
    }
    const std::uint64_t treeSize = loadLittleEndian(bytes, kTreeSizeAt, 8);
    const std::uint64_t blobsSize = loadLittleEndian(bytes, kBlobsSizeAt, 8);
    const auto writtenBySize = static_cast<std::size_t>(loadLittleEndian(bytes, kWrittenByAt, 2));
    const std::size_t writtenByEnd = kWrittenByAt + 2 + writtenBySize;
    if (writtenByEnd > headerCrcAt) {
        return tl::unexpected(corrupted(kWrittenByAt, "header: writtenBy past the header"));
    }
    for (std::size_t at = writtenByEnd; at < headerCrcAt; ++at) {
        if (bytes[at] != '\0') {
            return tl::unexpected(corrupted(at, "header: non-zero padding"));
        }
    }
    if (treeSize % kAlignment != 0) {
        return tl::unexpected(corrupted(kTreeSizeAt, "header: a tree size not aligned to 8"));
    }
    if (blobsSize % kAlignment != 0) {
        return tl::unexpected(corrupted(kBlobsSizeAt, "header: a blobs size not aligned to 8"));
    }

    // 4. The total size.
    const std::uint64_t available = bytes.size() - headerSize;
    if (treeSize > available || blobsSize > available - treeSize) {
        return tl::unexpected(corruptedFile("truncated: " + std::to_string(bytes.size()) +
                                            " bytes, the header needs more"));
    }
    if (treeSize + blobsSize != available) {
        return tl::unexpected(corrupted(static_cast<std::size_t>(headerSize + treeSize + blobsSize),
                                        "bytes after the end of the blobs"));
    }
    const std::size_t treeAt = headerSize;
    const auto blobsAt = static_cast<std::size_t>(headerSize + treeSize);

    // 5. The CRC of the tree and of the blobs.
    const auto treeCrc = static_cast<std::uint32_t>(loadLittleEndian(bytes, kTreeCrcAt, 4));
    if (crc32(asBytes(bytes.substr(treeAt, static_cast<std::size_t>(treeSize)))) != treeCrc) {
        return tl::unexpected(corrupted(treeAt, "tree: the CRC does not match"));
    }
    const auto blobsCrc = static_cast<std::uint32_t>(loadLittleEndian(bytes, kBlobsCrcAt, 4));
    if (crc32(asBytes(bytes.substr(blobsAt))) != blobsCrc) {
        return tl::unexpected(corrupted(blobsAt, "blobs: the CRC does not match"));
    }

    // 6. The tree.
    TreeReader reader(bytes, treeAt, static_cast<std::size_t>(treeSize), blobsAt,
                      static_cast<std::size_t>(blobsSize));
    auto tree = reader.readRoot();
    if (!tree) {
        return tl::unexpected(std::move(tree).error());
    }
    return BinaryContent{.tree = std::move(*tree),
                         .writtenBy = std::string(bytes.substr(kWrittenByAt + 2, writtenBySize)),
                         .version = version};
}

} // namespace fem::io::detail
