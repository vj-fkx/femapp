#pragma once

// Feature 014 (T10): the binary project file (design §5.1.2, ADR 0013): a
// header with the signature, the versions and three CRC32, the tree in
// pre-order with one-byte tags, and the blobs in a contiguous part, each
// aligned to 8 bytes. All integers are little-endian.

#include "json_codec.hpp"

#include <tl/expected.hpp>

#include <cstddef>
#include <cstdint>
#include <functional>
#include <string>
#include <string_view>

namespace fem::io::detail {

// The version this code writes and the newest it reads (REQ-014-09).
inline constexpr std::uint32_t kBinaryFormatVersion = 19;
// The deepest tree read back: the root is at depth 1.
inline constexpr std::size_t kBinaryMaxDepth = 64;
// 0x89 catches 7-bit transfers and 0x1A stops DOS's `type`; no JSON text
// starts this way.
inline constexpr std::string_view kBinarySignature{"\x89"
                                                   "FEMAPP\x1A",
                                                   8};

// REQ-014-20: whether the bytes start with the binary signature.
[[nodiscard]] bool hasBinarySignature(std::string_view bytes);

struct BinaryError
{
    enum class Kind : std::uint8_t {
        UnknownFormat, // not the binary signature
        Corrupted,     // truncated, a CRC mismatch, a malformed tree
        NewerFormat    // written by a newer version
    };
    Kind kind = Kind::Corrupted;
    std::string where;         // "byte 1234", or "" for the whole file
    std::string detail;        // English, naming the part: "tree: unknown tag 12"
    std::uint32_t version = 0; // NewerFormat: the file's version
};

struct BinaryContent
{
    Json tree;
    std::string writtenBy;
    std::uint32_t version = kBinaryFormatVersion; // of the file, for the migration
};

// The file for a tree as the codec builds it (the precondition): no
// discarded values, every binary node with a subtype from 1 to 5 and a whole
// number of elements, and at most kBinaryMaxDepth deep. Deterministic: the
// same tree gives the same bytes. writtenBy is cut at 65535 bytes.
[[nodiscard]] std::string encodeBinary(const Json& tree, std::string_view writtenBy);

// REQ-038-14: the same file, given to `write` in pieces and in order. The
// first piece is the header, still without what is only known at the end;
// returns the final one, of the same size, to be written over it. The large
// blobs may be in the BlobSpill of the thread.
[[nodiscard]] std::string encodeBinary(const Json& tree, std::string_view writtenBy,
                                       const std::function<void(std::string_view)>& write);

// The checks in the order of the design: the signature (UnknownFormat), the
// header's size and CRC, the version (NewerFormat), the total size, the CRC
// of the tree and of the blobs, and the tree itself (Corrupted, with the
// byte).
[[nodiscard]] tl::expected<BinaryContent, BinaryError> decodeBinary(std::string_view bytes);

} // namespace fem::io::detail
