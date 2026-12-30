#include "blob_spill.hpp"

#include "crc32.hpp"

#include <algorithm>
#include <cassert>
#include <cstring>
#include <exception>
#include <system_error>

namespace fem::io::detail {

namespace {

thread_local BlobSpill* currentSpill = nullptr;

struct Place
{
    std::uint64_t at = 0;
    std::uint64_t size = 0;
};

Place placeOf(const Json::binary_t& blob)
{
    Place place;
    assert(blob.size() == sizeof(Place));
    std::memcpy(&place, blob.data(), sizeof(Place));
    return place;
}

} // namespace

BlobSpill::BlobSpill(std::filesystem::path path)
    : m_path(std::move(path))
    , m_file(m_path, std::ios::binary | std::ios::in | std::ios::out | std::ios::trunc)
    , m_before(currentSpill)
    , m_failed(!m_file)
{
    currentSpill = this;
}

BlobSpill::~BlobSpill()
{
    currentSpill = m_before;
    try {
        m_file.close();
        std::error_code ignored;
        std::filesystem::remove(m_path, ignored);
    } catch (const std::exception&) { // NOLINT(bugprone-empty-catch)
        // A file left behind is all that can come of it.
    }
}

BlobSpill* BlobSpill::current()
{
    return currentSpill;
}

bool BlobSpill::isPlace(const Json::binary_t& blob)
{
    return blob.has_subtype() && (blob.subtype() & kMark) != 0;
}

std::size_t BlobSpill::sizeOf(const Json::binary_t& place)
{
    return static_cast<std::size_t>(placeOf(place).size);
}

Json BlobSpill::put(std::uint8_t subtype,
                    const std::function<std::span<const std::uint8_t>()>& next)
{
    const std::uint64_t at = m_end;
    std::size_t size = 0;
    std::uint32_t crc = 0;
    m_file.seekp(static_cast<std::streamoff>(at));
    for (auto piece = next(); !piece.empty(); piece = next()) {
        m_file.write(reinterpret_cast<const char*>(piece.data()),
                     static_cast<std::streamsize>(piece.size()));
        crc = crc32(piece, crc);
        size += piece.size();
    }
    m_failed = m_failed || !m_file;
    Place place{.at = at, .size = size};
    const auto [first, last] = m_known.equal_range({crc, size});
    const auto twin =
        std::find_if(first, last, [&](const auto& known) { return same(known.second, at, size); });
    if (twin != last) {
        place.at = twin->second; // the new copy is written over
    } else {
        m_known.emplace(std::pair{crc, size}, at);
        m_end += size;
    }
    std::vector<std::uint8_t> bytes(sizeof(Place));
    std::memcpy(bytes.data(), &place, sizeof(Place));
    return Json::binary(std::move(bytes), static_cast<std::uint8_t>(subtype | kMark));
}

bool BlobSpill::same(std::uint64_t first, std::uint64_t second, std::size_t size)
{
    std::vector<char> a(kPiece);
    std::vector<char> b(kPiece);
    for (std::size_t done = 0; done < size && !m_failed; done += kPiece) {
        const auto count = static_cast<std::streamsize>(std::min(kPiece, size - done));
        m_file.seekg(static_cast<std::streamoff>(first + done));
        m_file.read(a.data(), count);
        m_file.seekg(static_cast<std::streamoff>(second + done));
        m_file.read(b.data(), count);
        m_failed = !m_file;
        if (!std::equal(a.begin(), a.begin() + count, b.begin())) {
            return false;
        }
    }
    return !m_failed;
}

void BlobSpill::get(const Json::binary_t& blob,
                    const std::function<void(std::span<const std::uint8_t>)>& use)
{
    const Place place = placeOf(blob);
    std::vector<std::uint8_t> piece(kPiece);
    m_file.seekg(static_cast<std::streamoff>(place.at));
    for (std::uint64_t done = 0; done < place.size; done += kPiece) {
        const auto count =
            static_cast<std::size_t>(std::min<std::uint64_t>(kPiece, place.size - done));
        m_file.read(reinterpret_cast<char*>(piece.data()), static_cast<std::streamsize>(count));
        m_failed = m_failed || !m_file;
        use(std::span<const std::uint8_t>(piece).first(count));
    }
}

Json BlobSpill::whole(const Json& node)
{
    const Json::binary_t& blob = node.get_binary();
    if (!isPlace(blob)) {
        return node;
    }
    std::vector<std::uint8_t> bytes;
    bytes.reserve(sizeOf(blob));
    get(blob, [&](std::span<const std::uint8_t> piece) {
        bytes.insert(bytes.end(), piece.begin(), piece.end());
    });
    return Json::binary(std::move(bytes), static_cast<std::uint8_t>(blob.subtype() & ~kMark));
}

namespace blob {

Json spilled(std::uint8_t subtype, std::span<const std::uint8_t> bytes)
{
    return BlobSpill::current()->put(subtype, [&] {
        const auto piece = bytes.first(std::min(bytes.size(), BlobSpill::kPiece));
        bytes = bytes.subspan(piece.size());
        return piece;
    });
}

bool spills(std::size_t bytes)
{
    return bytes >= BlobSpill::kLeast && BlobSpill::current() != nullptr;
}

} // namespace blob

} // namespace fem::io::detail
