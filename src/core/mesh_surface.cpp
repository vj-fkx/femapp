#include <fem/core/mesh_surface.hpp>
#include <fem/core/shape_functions.hpp>

#include <tbb/blocked_range.h>
#include <tbb/parallel_for.h>
#include <tbb/parallel_sort.h>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <numbers>
#include <utility>

namespace fem::core {

namespace {

constexpr NodeIndex kNoNode = std::numeric_limits<NodeIndex>::max();

// Design section 5.1: outward faces, Gmsh vertex numbering.
constexpr std::array<LocalFace, 4> kTetFaces = {{
    {.vertices = {0, 2, 1, 0}, .vertexCount = 3},
    {.vertices = {0, 1, 3, 0}, .vertexCount = 3},
    {.vertices = {0, 3, 2, 0}, .vertexCount = 3},
    {.vertices = {1, 2, 3, 0}, .vertexCount = 3},
}};
constexpr std::array<LocalFace, 6> kHexFaces = {{
    {.vertices = {0, 3, 2, 1}, .vertexCount = 4},
    {.vertices = {4, 5, 6, 7}, .vertexCount = 4},
    {.vertices = {0, 1, 5, 4}, .vertexCount = 4},
    {.vertices = {1, 2, 6, 5}, .vertexCount = 4},
    {.vertices = {2, 3, 7, 6}, .vertexCount = 4},
    {.vertices = {0, 4, 7, 3}, .vertexCount = 4},
}};
constexpr std::array<LocalFace, 5> kWedgeFaces = {{
    {.vertices = {0, 2, 1, 0}, .vertexCount = 3},
    {.vertices = {3, 4, 5, 0}, .vertexCount = 3},
    {.vertices = {0, 1, 4, 3}, .vertexCount = 4},
    {.vertices = {1, 2, 5, 4}, .vertexCount = 4},
    {.vertices = {0, 3, 5, 2}, .vertexCount = 4},
}};
constexpr std::array<LocalFace, 5> kPyramidFaces = {{
    {.vertices = {0, 3, 2, 1}, .vertexCount = 4},
    {.vertices = {0, 1, 4, 0}, .vertexCount = 3},
    {.vertices = {1, 2, 4, 0}, .vertexCount = 3},
    {.vertices = {2, 3, 4, 0}, .vertexCount = 3},
    {.vertices = {3, 0, 4, 0}, .vertexCount = 3},
}};

// A face of a 3D element, keyed by its sorted vertices so that the two sides
// of an internal face compare equal.
struct FaceRecord
{
    std::array<NodeIndex, 4> key{};
    ElementIndex element = 0;
    std::uint8_t localFace = 0;
};

bool isQuadratic(ElementType type) noexcept
{
    const ElementTypeInfo& info = elementTypeInfo(type);
    return info.order == 2 && info.dimension >= 2 && hasShapeFunctions(type);
}

// Feature 028: the local nodes of every face of every 3D type, by the
// reference coordinates (a middle node at the middle of the side, a centre
// at the mean of the four vertices).
class FaceNodeTables
{
public:
    FaceNodeTables()
    {
        for (const ElementType type : allElementTypes()) {
            const ElementTypeInfo& info = elementTypeInfo(type);
            auto& faces = m_faces.at(static_cast<std::size_t>(type));
            if (info.dimension != 3) {
                continue;
            }
            const auto reference = referenceNodeCoordinates(type);
            const auto point = [&](std::size_t k) {
                const std::array<double, 3>& p = reference[k];
                return Eigen::Vector3d(p[0], p[1], p[2]);
            };
            const auto nodeAt = [&](const Eigen::Vector3d& p) -> int {
                constexpr double kTolerance = 1e-9;
                for (std::size_t k = 0; k < reference.size(); ++k) {
                    if ((point(k) - p).norm() <= kTolerance) {
                        return static_cast<int>(k);
                    }
                }
                return -1;
            };
            const bool quadratic =
                isQuadratic(type) && reference.size() == static_cast<std::size_t>(info.nodeCount);
            for (const LocalFace& face : elementFaces(info.family)) {
                std::vector<std::uint8_t> nodes(face.vertices.begin(),
                                                face.vertices.begin() + face.vertexCount);
                if (quadratic) {
                    bool complete = true;
                    for (std::size_t k = 0; k < face.vertexCount; ++k) {
                        const int mid =
                            nodeAt(0.5 * (point(face.vertices.at(k)) +
                                          point(face.vertices.at((k + 1) % face.vertexCount))));
                        complete = complete && mid >= 0;
                        nodes.push_back(static_cast<std::uint8_t>(std::max(mid, 0)));
                    }
                    if (face.vertexCount == 4) {
                        Eigen::Vector3d centre = Eigen::Vector3d::Zero();
                        for (std::size_t k = 0; k < 4; ++k) {
                            centre += 0.25 * point(face.vertices.at(k));
                        }
                        if (const int c = nodeAt(centre); c >= 0) {
                            nodes.push_back(static_cast<std::uint8_t>(c));
                        }
                    }
                    if (!complete) {
                        nodes.resize(face.vertexCount);
                    }
                }
                faces.push_back(std::move(nodes));
            }
        }
    }

    [[nodiscard]] std::span<const std::uint8_t> nodes(ElementType type,
                                                      std::size_t face) const noexcept
    {
        const auto& faces = m_faces.at(static_cast<std::size_t>(type));
        return face < faces.size() ? std::span<const std::uint8_t>(faces[face])
                                   : std::span<const std::uint8_t>();
    }

private:
    std::array<std::vector<std::vector<std::uint8_t>>, kElementTypeCount> m_faces;
};

const FaceNodeTables& faceNodeTables()
{
    static const FaceNodeTables tables;
    return tables;
}

SurfaceFace orientedFace(const Mesh& mesh, ElementIndex element, const LocalFace& local)
{
    const auto nodes = mesh.elementNodes(element);
    SurfaceFace face;
    face.element = element;
    face.nodeCount = local.vertexCount;
    for (std::size_t i = 0; i < local.vertexCount; ++i) {
        face.nodes.at(i) = nodes[local.vertices.at(i)];
    }
    return face;
}

// Feature 028: the middle nodes of local face `localFace` of a 3D element.
void addMidNodes(const Mesh& mesh, SurfaceFace& face, std::size_t localFace)
{
    const ElementType type = mesh.elementType(face.element);
    if (!isQuadratic(type)) {
        return;
    }
    const auto local = localFaceNodes(type, localFace);
    if (local.size() <= face.nodeCount) {
        return;
    }
    const auto nodes = mesh.elementNodes(face.element);
    for (std::size_t k = face.nodeCount; k < local.size(); ++k) {
        face.midNodes.at(k - face.nodeCount) = nodes[local[k]];
    }
    face.midCount = static_cast<std::uint8_t>(local.size() - face.nodeCount);
}

std::vector<SurfaceEdge> uniqueEdges(const std::vector<SurfaceFace>& faces)
{
    std::vector<SurfaceEdge> edges;
    edges.reserve(faces.size() * 3);
    for (const SurfaceFace& face : faces) {
        for (std::size_t i = 0; i < face.nodeCount; ++i) {
            const NodeIndex a = face.nodes.at(i);
            const NodeIndex b = face.nodes.at((i + 1) % face.nodeCount);
            // Feature 028: the middle of side i of a quadratic face.
            const NodeIndex mid = face.midCount > 0 ? face.midNodes.at(i) : NodeIndex{-1};
            edges.push_back(
                {.a = std::min(a, b), .b = std::max(a, b), .element = face.element, .mid = mid});
        }
    }
    // A quadratic side wins over a linear one on the same vertices.
    std::ranges::sort(edges, [](const SurfaceEdge& x, const SurfaceEdge& y) {
        return x.a != y.a ? x.a < y.a : x.b != y.b ? x.b < y.b : x.mid > y.mid;
    });
    const auto duplicates = std::ranges::unique(
        edges, [](const SurfaceEdge& x, const SurfaceEdge& y) { return x.a == y.a && x.b == y.b; });
    edges.erase(duplicates.begin(), duplicates.end());
    edges.shrink_to_fit();
    return edges;
}

} // namespace

std::span<const std::uint8_t> localFaceNodes(ElementType type, std::size_t face) noexcept
{
    return faceNodeTables().nodes(type, face);
}

bool hasQuadraticFaces(ElementType type) noexcept
{
    return isQuadratic(type);
}

ElementType surfaceFaceType(const SurfaceFace& face) noexcept
{
    if (face.nodeCount == 3) {
        return face.midCount >= 3 ? ElementType::Tri6 : ElementType::Tri3;
    }
    return face.midCount >= 5   ? ElementType::Quad9
           : face.midCount >= 4 ? ElementType::Quad8
                                : ElementType::Quad4;
}

std::span<const LocalFace> elementFaces(ElementFamily family) noexcept
{
    switch (family) {
    case ElementFamily::Tetrahedron:
        return kTetFaces;
    case ElementFamily::Hexahedron:
        return kHexFaces;
    case ElementFamily::Wedge:
        return kWedgeFaces;
    case ElementFamily::Pyramid:
        return kPyramidFaces;
    default:
        return {};
    }
}

MeshSurface extractSurface(const Mesh& mesh, const std::vector<bool>* include)
{
    MeshSurface surface;
    const auto included = [include](ElementIndex element) {
        return include == nullptr || (*include)[static_cast<std::size_t>(element)];
    };

    // Faces of 2D elements and records of every face of every 3D element.
    std::vector<FaceRecord> records;
    for (const ElementBlock& block : mesh.blocks()) {
        const ElementTypeInfo& info = elementTypeInfo(block.type);
        const int count = block.elementCount();
        if (info.dimension == 2) {
            const LocalFace local{.vertices = {0, 1, 2, 3},
                                  .vertexCount = static_cast<std::uint8_t>(info.vertexCount)};
            // Feature 028: a quadratic 2D element is its own face.
            const bool quadratic = isQuadratic(block.type);
            for (int i = 0; i < count; ++i) {
                if (included(block.firstElement + i)) {
                    SurfaceFace face = orientedFace(mesh, block.firstElement + i, local);
                    if (quadratic) {
                        const auto nodes = mesh.elementNodes(face.element);
                        face.midCount = static_cast<std::uint8_t>(
                            std::min<std::size_t>(nodes.size() - face.nodeCount, 5));
                        for (std::size_t k = 0; k < face.midCount; ++k) {
                            face.midNodes.at(k) = nodes[face.nodeCount + k];
                        }
                    }
                    surface.faces2d.push_back(face);
                }
            }
        } else if (info.dimension == 3) {
            const auto faces = elementFaces(info.family);
            records.reserve(records.size() + faces.size() * static_cast<std::size_t>(count));
            for (int i = 0; i < count; ++i) {
                const ElementIndex element = block.firstElement + i;
                if (!included(element)) {
                    continue;
                }
                const auto nodes = mesh.elementNodes(element);
                for (std::size_t f = 0; f < faces.size(); ++f) {
                    FaceRecord record;
                    record.key.fill(kNoNode);
                    for (std::size_t v = 0; v < faces[f].vertexCount; ++v) {
                        record.key.at(v) = nodes[faces[f].vertices.at(v)];
                    }
                    std::ranges::sort(record.key);
                    record.element = element;
                    record.localFace = static_cast<std::uint8_t>(f);
                    records.push_back(record);
                }
            }
        }
    }

    // A face seen once belongs to the outer surface.
    std::ranges::sort(records, {}, &FaceRecord::key);
    for (std::size_t i = 0; i < records.size();) {
        std::size_t j = i + 1;
        while (j < records.size() && records[j].key == records[i].key) {
            ++j;
        }
        if (j - i == 1) {
            const FaceRecord& record = records[i];
            const ElementTypeInfo& info = elementTypeInfo(mesh.elementType(record.element));
            SurfaceFace face =
                orientedFace(mesh, record.element, elementFaces(info.family)[record.localFace]);
            face.face = record.localFace; // REQ-025-09
            addMidNodes(mesh, face, record.localFace);
            surface.faces3d.push_back(face);
        }
        i = j;
    }
    records.clear();
    records.shrink_to_fit();

    surface.faces2d.shrink_to_fit();
    surface.faces3d.shrink_to_fit();
    surface.edges2d = uniqueEdges(surface.faces2d);
    surface.edges3d = uniqueEdges(surface.faces3d);
    return surface;
}

// REQ-025-09, REQ-025-10: one slot per face of every 3D element (slots of an
// element are contiguous), the outer flag per slot and the distinct faces
// sorted by their key for a binary search.
struct FaceIndex::Impl
{
    struct Entry
    {
        std::array<NodeIndex, 4> key{};
        std::uint32_t slot = 0; // the outer slot when there is one
    };

    std::vector<std::uint32_t> firstSlot; // per element, plus the end
    std::vector<std::uint8_t> outer;      // per slot
    std::vector<Entry> entries;           // sorted by key, unique

    [[nodiscard]] FaceRef faceOf(std::uint32_t slot) const
    {
        const auto it = std::ranges::upper_bound(firstSlot, slot);
        const auto element = static_cast<ElementIndex>(it - firstSlot.begin() - 1);
        return {.element = element,
                .face =
                    static_cast<std::uint8_t>(slot - firstSlot[static_cast<std::size_t>(element)])};
    }
};

FaceIndex::FaceIndex(const Mesh& mesh)
    : m_impl(std::make_unique<Impl>())
{
    Impl& impl = *m_impl;
    const auto elementCount = static_cast<std::size_t>(mesh.elementCount());
    impl.firstSlot.assign(elementCount + 1, 0);
    for (const ElementBlock& block : mesh.blocks()) {
        const ElementTypeInfo& info = elementTypeInfo(block.type);
        const auto faces = info.dimension == 3 ? elementFaces(info.family).size() : 0;
        for (int i = 0; i < block.elementCount(); ++i) {
            impl.firstSlot[static_cast<std::size_t>(block.firstElement + i) + 1] =
                static_cast<std::uint32_t>(faces);
        }
    }
    for (std::size_t e = 0; e < elementCount; ++e) {
        impl.firstSlot[e + 1] += impl.firstSlot[e];
    }
    const std::size_t slots = impl.firstSlot.back();
    impl.outer.assign(slots, 0);

    // Every face keyed by its sorted vertices, built and sorted in parallel.
    std::vector<Impl::Entry> records(slots);
    tbb::parallel_for(tbb::blocked_range<std::size_t>(0, elementCount),
                      [&](const tbb::blocked_range<std::size_t>& range) {
                          for (std::size_t e = range.begin(); e != range.end(); ++e) {
                              const auto element = static_cast<ElementIndex>(e);
                              const std::uint32_t first = impl.firstSlot[e];
                              if (impl.firstSlot[e + 1] == first) {
                                  continue;
                              }
                              const auto faces =
                                  elementFaces(elementTypeInfo(mesh.elementType(element)).family);
                              const auto nodes = mesh.elementNodes(element);
                              for (std::size_t f = 0; f < faces.size(); ++f) {
                                  Impl::Entry& record = records[first + f];
                                  record.key.fill(kNoNode);
                                  for (std::size_t v = 0; v < faces[f].vertexCount; ++v) {
                                      record.key.at(v) = nodes[faces[f].vertices.at(v)];
                                  }
                                  std::ranges::sort(record.key);
                                  record.slot = static_cast<std::uint32_t>(first + f);
                              }
                          }
                      });
    tbb::parallel_sort(records.begin(), records.end(),
                       [](const Impl::Entry& x, const Impl::Entry& y) {
                           return x.key != y.key ? x.key < y.key : x.slot < y.slot;
                       });

    // A face seen once is outer; the distinct faces keep their first slot.
    std::size_t unique = 0;
    for (std::size_t i = 0; i < records.size();) {
        std::size_t j = i + 1;
        while (j < records.size() && records[j].key == records[i].key) {
            ++j;
        }
        if (j - i == 1) {
            impl.outer[records[i].slot] = 1;
        }
        records[unique++] = records[i];
        i = j;
    }
    records.resize(unique);
    records.shrink_to_fit();
    impl.entries = std::move(records);
}

FaceIndex::~FaceIndex() = default;
FaceIndex::FaceIndex(FaceIndex&&) noexcept = default;
FaceIndex& FaceIndex::operator=(FaceIndex&&) noexcept = default;

std::optional<FaceRef> FaceIndex::find(std::span<const NodeIndex> vertices) const
{
    if (vertices.size() != 3 && vertices.size() != 4) {
        return std::nullopt;
    }
    std::array<NodeIndex, 4> key{};
    key.fill(kNoNode);
    std::ranges::copy(vertices, key.begin());
    std::ranges::sort(key);
    const auto& entries = m_impl->entries;
    const auto it = std::ranges::lower_bound(entries, key, {}, &Impl::Entry::key);
    if (it == entries.end() || it->key != key) {
        return std::nullopt;
    }
    return m_impl->faceOf(it->slot);
}

bool FaceIndex::isOuter(const FaceRef& face) const
{
    const auto& firstSlot = m_impl->firstSlot;
    if (face.element < 0 || static_cast<std::size_t>(face.element) + 1 >= firstSlot.size()) {
        return false;
    }
    const auto element = static_cast<std::size_t>(face.element);
    const std::uint32_t slot = firstSlot[element] + face.face;
    return slot < firstSlot[element + 1] && m_impl->outer[slot] != 0;
}

std::vector<NodeIndex> faceNodes(const Mesh& mesh, const FaceRef& face)
{
    if (face.element < 0 || face.element >= mesh.elementCount()) {
        return {};
    }
    const auto faces = elementFaces(elementTypeInfo(mesh.elementType(face.element)).family);
    if (face.face >= faces.size()) {
        return {};
    }
    const LocalFace& local = faces[face.face];
    const auto nodes = mesh.elementNodes(face.element);
    std::vector<NodeIndex> result(local.vertexCount);
    for (std::size_t v = 0; v < local.vertexCount; ++v) {
        result[v] = nodes[local.vertices.at(v)];
    }
    return result;
}

namespace {

// Unit normal of an outward face (quadrilaterals by the cross of the
// diagonals); zero when degenerate.
Eigen::Vector3d faceNormal(const Mesh& mesh, const SurfaceFace& face)
{
    const auto at = [&](std::size_t i) { return mesh.nodeCoordinates(face.nodes.at(i)); };
    const Eigen::Vector3d normal = face.nodeCount == 4
                                       ? Eigen::Vector3d((at(2) - at(0)).cross(at(3) - at(1)))
                                       : Eigen::Vector3d((at(1) - at(0)).cross(at(2) - at(0)));
    const double norm = normal.norm();
    return norm > 0.0 ? Eigen::Vector3d(normal / norm) : Eigen::Vector3d::Zero();
}

std::uint64_t faceRefKey(ElementIndex element, std::uint8_t face)
{
    return (static_cast<std::uint64_t>(static_cast<std::uint32_t>(element)) << 8U) | face;
}

} // namespace

std::vector<FaceRef> growFaces(const Mesh& mesh, const MeshSurface& surface,
                               std::span<const FaceRef> seeds, double maxAngle)
{
    const auto& faces = surface.faces3d;
    const std::size_t count = faces.size();

    // The outer faces by reference, and their edges for the neighbours.
    std::vector<std::pair<std::uint64_t, std::uint32_t>> byRef(count);
    std::vector<std::array<std::uint32_t, 3>> edges; // a, b, face
    edges.reserve(count * 4);
    for (std::size_t i = 0; i < count; ++i) {
        const SurfaceFace& face = faces[i];
        byRef[i] = {faceRefKey(face.element, face.face), static_cast<std::uint32_t>(i)};
        for (std::size_t v = 0; v < face.nodeCount; ++v) {
            const auto a = static_cast<std::uint32_t>(face.nodes.at(v));
            const auto b = static_cast<std::uint32_t>(face.nodes.at((v + 1) % face.nodeCount));
            edges.push_back({std::min(a, b), std::max(a, b), static_cast<std::uint32_t>(i)});
        }
    }
    std::ranges::sort(byRef);
    std::ranges::sort(edges);

    const auto indexOf = [&](const FaceRef& ref) -> std::optional<std::uint32_t> {
        const std::uint64_t key = faceRefKey(ref.element, ref.face);
        const auto it =
            std::ranges::lower_bound(byRef, key, {}, [](const auto& p) { return p.first; });
        if (it == byRef.end() || it->first != key) {
            return std::nullopt;
        }
        return it->second;
    };

    std::vector<FaceRef> result;
    std::vector<std::uint8_t> taken(count, 0);
    std::vector<std::uint32_t> queue;
    std::vector<std::uint64_t> takenOther; // seeds that are not outer faces
    for (const FaceRef& seed : seeds) {
        if (const auto index = indexOf(seed)) {
            if (taken[*index] == 0) {
                taken[*index] = 1;
                queue.push_back(*index);
                result.push_back(seed);
            }
        } else {
            const std::uint64_t key = faceRefKey(seed.element, seed.face);
            if (std::ranges::find(takenOther, key) == takenOther.end()) {
                takenOther.push_back(key);
                result.push_back(seed);
            }
        }
    }

    // Breadth first; the normals are computed once, when needed.
    constexpr double kAngleTolerance = 1e-9;
    const double minCos = std::cos(std::min(maxAngle + kAngleTolerance, std::numbers::pi));
    std::vector<Eigen::Vector3d> normals(count);
    std::vector<std::uint8_t> hasNormal(count, 0);
    const auto normalOf = [&](std::uint32_t i) -> const Eigen::Vector3d& {
        if (hasNormal[i] == 0) {
            normals[i] = faceNormal(mesh, faces[i]);
            hasNormal[i] = 1;
        }
        return normals[i];
    };
    for (std::size_t head = 0; head < queue.size(); ++head) {
        const std::uint32_t current = queue[head];
        const SurfaceFace& face = faces[current];
        const Eigen::Vector3d normal = normalOf(current);
        if (normal.isZero()) {
            continue;
        }
        for (std::size_t v = 0; v < face.nodeCount; ++v) {
            const auto a = static_cast<std::uint32_t>(face.nodes.at(v));
            const auto b = static_cast<std::uint32_t>(face.nodes.at((v + 1) % face.nodeCount));
            const std::array<std::uint32_t, 3> low{std::min(a, b), std::max(a, b), 0};
            for (auto it = std::ranges::lower_bound(edges, low);
                 it != edges.end() && (*it)[0] == low[0] && (*it)[1] == low[1]; ++it) {
                const std::uint32_t other = (*it)[2];
                if (taken[other] != 0) {
                    continue;
                }
                const Eigen::Vector3d& otherNormal = normalOf(other);
                if (otherNormal.isZero() || normal.dot(otherNormal) < minCos) {
                    continue;
                }
                taken[other] = 1;
                queue.push_back(other);
                result.push_back({.element = faces[other].element, .face = faces[other].face});
            }
        }
    }
    return result;
}

} // namespace fem::core
