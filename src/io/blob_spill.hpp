#pragma once

// REQ-038-14 (design 038 §5.8): the large blobs of a project being saved wait
// in a file of their own instead of in the tree, which only knows their place.

#include "json_codec.hpp"

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <functional>
#include <map>
#include <span>
#include <string>
#include <utility>
#include <vector>

namespace fem::io::detail {

// While one lives, writeBlob() on its thread gives it the blobs of at least
// kLeast bytes. The file goes away with it.
class BlobSpill
{
public:
    static constexpr std::size_t kLeast = std::size_t{1} << 20U;
    static constexpr std::size_t kPiece = std::size_t{1} << 20U;
    // Set in the subtype of a node that is only a place.
    static constexpr std::uint8_t kMark = 0x80;

    explicit BlobSpill(std::filesystem::path path);
    ~BlobSpill();
    BlobSpill(const BlobSpill&) = delete;
    BlobSpill& operator=(const BlobSpill&) = delete;
    BlobSpill(BlobSpill&&) = delete;
    BlobSpill& operator=(BlobSpill&&) = delete;

    [[nodiscard]] static BlobSpill* current();
    [[nodiscard]] static bool isPlace(const Json::binary_t& blob);
    [[nodiscard]] static std::size_t sizeOf(const Json::binary_t& place);

    // Puts away the bytes that `next` gives, up to kPiece at a time, until it
    // gives none. The same bytes always get the same place, so that nodes can
    // be compared.
    [[nodiscard]] Json put(std::uint8_t subtype,
                           const std::function<std::span<const std::uint8_t>()>& next);
    // Gives the bytes of a place back, in pieces.
    void get(const Json::binary_t& place,
             const std::function<void(std::span<const std::uint8_t>)>& use);
    // The node with its bytes again.
    [[nodiscard]] Json whole(const Json& node);
    // Whether the file could not be written or read, now or before.
    [[nodiscard]] bool failed() const { return m_failed; }

private:
    [[nodiscard]] bool same(std::uint64_t first, std::uint64_t second, std::size_t size);

    std::filesystem::path m_path;
    std::fstream m_file;
    std::uint64_t m_end = 0;
    std::multimap<std::pair<std::uint32_t, std::size_t>, std::uint64_t> m_known; // crc and size
    BlobSpill* m_before;
    bool m_failed = false;
};

} // namespace fem::io::detail
