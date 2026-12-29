#include "detail/tetra_solids.hpp"

#include <fem/core/element_type.hpp>
#include <fem/core/mesh_surface.hpp>

#include <tbb/parallel_for.h>
#include <tbb/task_arena.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <cstdint>
#include <limits>
#include <mutex>
#include <optional>
#include <unordered_map>
#include <utility>

namespace fem::mesher::detail {

namespace {

std::size_t ix(std::int64_t i)
{
    return static_cast<std::size_t>(i);
}

using FaceKey = std::array<std::int32_t, 4>; // sorted; the first -1: a triangle

struct FaceKeyHash
{
    std::size_t operator()(const FaceKey& k) const noexcept
    {
        std::uint64_t h = 0;
        for (const std::int32_t n : k) {
            h = (h ^ static_cast<std::uint32_t>(n)) * 0x9e3779b97f4a7c15U;
            h ^= h >> 29U;
        }
        return static_cast<std::size_t>(h);
    }
};

// One solid: its skin in local nodes and what filled it.
struct Filled
{
    std::vector<std::int32_t> global; // of the local nodes of the skin
    tl::expected<TetraMesh, TetraFailure> mesh = tl::unexpected(TetraFailure{});
    std::unordered_map<FaceKey, std::pair<std::int32_t, std::uint8_t>, FaceKeyHash> faces;
    bool skin = false;
};

FaceKey keyOf(std::span<const std::int32_t> nodes)
{
    FaceKey key{-1, -1, -1, -1};
    std::ranges::copy(nodes, key.begin());
    std::ranges::sort(key);
    return key;
}

// The elements on the skin: each face of it with its element and local face.
void findFaces(Filled& solid)
{
    const auto skin = static_cast<std::int32_t>(solid.global.size());
    const auto look = [&](std::span<const std::int32_t> nodes, core::ElementFamily family,
                          std::int32_t element) {
        const auto locals = core::elementFaces(family);
        for (std::size_t f = 0; f < locals.size(); ++f) {
            std::array<std::int32_t, 4> face{};
            const std::size_t count = locals[f].vertexCount;
            bool on = true;
            for (std::size_t k = 0; k < count && on; ++k) {
                face[k] = nodes[locals[f].vertices[k]];
                on = face[k] < skin;
            }
            if (!on) {
                continue;
            }
            const auto found = solid.faces.find(keyOf(std::span(face).first(count)));
            if (found != solid.faces.end()) {
                found->second = {element, static_cast<std::uint8_t>(f)};
            }
        }
    };
    std::int32_t element = 0;
    for (const auto& t : solid.mesh->tets) {
        look(t, core::ElementFamily::Tetrahedron, element++);
    }
    for (const auto& p : solid.mesh->pyramids) {
        look(p, core::ElementFamily::Pyramid, element++);
    }
}

} // namespace

TetraSolids fillSolids(std::span<const SurfaceItem> items, std::size_t first,
                       const SurfaceMesh& skins, std::span<const geom::Vec3> fixedNodes,
                       std::span<const double> sizes, int threads, const MeshProgress& progress)
{
    const std::size_t count = items.size() - first;
    const auto fixed = static_cast<std::int32_t>(fixedNodes.size());
    std::vector<Filled> solids(count);
    std::atomic<int> done{0};
    std::vector<double> fraction(count, 0.0);
    std::mutex reporting;
    const auto tell = [&](std::size_t k, double f) {
        if (!progress.report) {
            return;
        }
        const std::scoped_lock lock(reporting);
        fraction[k] = std::max(fraction[k], f);
        double sum = 0.0;
        for (const double x : fraction) {
            sum += x;
        }
        progress.report(sum / static_cast<double>(count));
    };
    const auto stage = [&](int now) {
        if (progress.stage) {
            progress.stage(MeshStage::Tetrahedra, now, static_cast<int>(count));
        }
    };
    stage(0);
    const auto fill = [&](std::size_t k) {
        Filled& solid = solids[k];
        const auto from = ix(skins.firstElement[first + k]);
        const auto to = ix(skins.firstElement[first + k + 1]);
        if (from == to || progress.stop.stop_requested()) {
            return;
        }
        solid.skin = true;
        solid.global.assign(
            skins.connectivity.begin() + static_cast<std::ptrdiff_t>(skins.offsets[from]),
            skins.connectivity.begin() + static_cast<std::ptrdiff_t>(skins.offsets[to]));
        std::ranges::sort(solid.global);
        const auto rest = std::ranges::unique(solid.global);
        solid.global.erase(rest.begin(), rest.end());
        TetraInput input;
        input.size = sizes[k];
        input.nodes.reserve(solid.global.size());
        for (const std::int32_t n : solid.global) {
            input.nodes.push_back(n < fixed ? fixedNodes[ix(n)] : skins.nodes[ix(n - fixed)]);
        }
        for (std::size_t e = from; e < to; ++e) {
            std::array<std::int32_t, 4> face{-1, -1, -1, -1};
            const std::size_t corners = skins.offsets[e + 1] - skins.offsets[e];
            for (std::size_t c = 0; c < corners; ++c) {
                const std::int32_t n = skins.connectivity[skins.offsets[e] + c];
                face.at(c) = static_cast<std::int32_t>(std::ranges::lower_bound(solid.global, n) -
                                                       solid.global.begin());
            }
            solid.faces.emplace(keyOf(std::span(face).first(corners)),
                                std::pair{std::int32_t{-1}, std::uint8_t{0}});
            if (corners == 3) {
                input.triangles.push_back({face[0], face[1], face[2]});
            } else {
                input.quads.push_back(face);
            }
        }
        solid.mesh = meshTetrahedra(
            input, {.report = [&, k](double f) { tell(k, f); }, .stop = progress.stop});
        if (solid.mesh) {
            findFaces(solid);
        }
        tell(k, 1.0);
        stage(++done);
    };
    if (threads == 1) {
        for (std::size_t k = 0; k < count; ++k) {
            fill(k);
        }
    } else {
        tbb::task_arena arena(threads > 0 ? threads : tbb::task_arena::automatic);
        arena.execute(
            [&] { tbb::parallel_for(std::size_t{0}, count, fill, tbb::simple_partitioner{}); });
    }

    TetraSolids out;
    if (progress.stop.stop_requested()) {
        out.cancelled = true;
        return out;
    }
    SweepMesh& mesh = out.mesh;
    const std::int32_t inside = fixed + static_cast<std::int32_t>(skins.nodes.size());
    std::size_t faceAt = 0;
    for (std::size_t k = 0; k < count; ++k) {
        Filled& solid = solids[k];
        const geom::EntityId id = items[first + k].id;
        const auto firstElement = static_cast<std::int32_t>(mesh.types.size());
        if (!solid.mesh) {
            const TetraFailure::Kind kind = solid.mesh.error().kind;
            if (solid.skin) {
                out.refused.push_back(k);
            }
            mesh.leftOut.emplace_back(id, !solid.skin ? SweepLeftOut::SkinFailed
                                          : kind == TetraFailure::Kind::Crosses
                                              ? SweepLeftOut::SkinCrosses
                                              : SweepLeftOut::TetrahedraFailed);
            mesh.firstElement.push_back(firstElement);
            continue;
        }
        const auto own = static_cast<std::int32_t>(solid.global.size());
        const std::int32_t base = inside + static_cast<std::int32_t>(mesh.nodes.size());
        const auto add = [&](core::ElementType type, std::span<const std::int32_t> nodes) {
            mesh.types.push_back(type);
            for (const std::int32_t n : nodes) {
                mesh.connectivity.push_back(n < own ? solid.global[ix(n)] : base + (n - own));
            }
            mesh.offsets.push_back(mesh.connectivity.size());
        };
        for (const auto& t : solid.mesh->tets) {
            add(core::ElementType::Tet4, t);
        }
        for (const auto& p : solid.mesh->pyramids) {
            add(core::ElementType::Pyramid5, p);
        }
        mesh.nodes.insert(mesh.nodes.end(), solid.mesh->nodes.begin(), solid.mesh->nodes.end());
        mesh.firstElement.push_back(static_cast<std::int32_t>(mesh.types.size()));
        TetraSummary summary{.id = id, .minQuality = solid.mesh->minQuality};
        summary.elementsByType[ix(static_cast<int>(core::ElementType::Tet4))] =
            static_cast<int>(solid.mesh->tets.size());
        summary.elementsByType[ix(static_cast<int>(core::ElementType::Pyramid5))] =
            static_cast<int>(solid.mesh->pyramids.size());
        out.summaries.push_back(summary);
        // The faces of the solid.
        while (faceAt < skins.faces.size() && skins.faces[faceAt].item < first + k) {
            ++faceAt;
        }
        for (; faceAt < skins.faces.size() && skins.faces[faceAt].item == first + k; ++faceAt) {
            const SurfaceFaceElements& from = skins.faces[faceAt];
            SweepFace face{.item = k, .face = from.face, .elements = {}};
            face.elements.reserve(from.elements.size());
            for (const std::int32_t e : from.elements) {
                std::array<std::int32_t, 4> nodes{};
                const std::size_t corners = skins.offsets[ix(e) + 1] - skins.offsets[ix(e)];
                for (std::size_t c = 0; c < corners; ++c) {
                    const std::int32_t n = skins.connectivity[skins.offsets[ix(e)] + c];
                    nodes.at(c) = static_cast<std::int32_t>(
                        std::ranges::lower_bound(solid.global, n) - solid.global.begin());
                }
                const auto [element, local] =
                    solid.faces.at(keyOf(std::span(nodes).first(corners)));
                if (element >= 0) {
                    face.elements.emplace_back(firstElement + element, local);
                }
            }
            mesh.faces.push_back(std::move(face));
        }
        solid = {}; // the memory
    }
    return out;
}

void dropSkins(SurfaceMesh& skins, std::size_t first, std::size_t fixedCount, TetraSolids& solids)
{
    const auto elements = ix(skins.firstElement[first]);
    skins.firstElement.resize(first + 1);
    skins.types.resize(elements);
    skins.offsets.resize(elements + 1);
    skins.connectivity.resize(skins.offsets.back());
    std::erase_if(skins.faces, [&](const SurfaceFaceElements& f) { return f.item >= first; });
    std::erase_if(skins.edges, [&](const SurfaceEdgeNodes& e) { return e.item >= first; });

    const auto fixed = static_cast<std::int32_t>(fixedCount);
    const auto all = static_cast<std::int32_t>(skins.nodes.size());
    std::vector<std::int32_t> number(skins.nodes.size(), -1);
    const auto forAll = [&](const auto& visit) {
        std::ranges::for_each(skins.connectivity, visit);
        for (SurfaceEdgeNodes& e : skins.edges) {
            std::ranges::for_each(e.nodes, visit);
        }
        std::ranges::for_each(solids.mesh.connectivity, visit);
    };
    forAll([&](std::int32_t& n) {
        if (n >= fixed && n - fixed < all) {
            number[ix(n - fixed)] = 0;
        }
    });
    std::int32_t next = 0;
    for (std::size_t k = 0; k < number.size(); ++k) {
        if (number[k] == 0) {
            skins.nodes[ix(next)] = skins.nodes[k];
            number[k] = next++;
        }
    }
    skins.nodes.resize(ix(next));
    const std::int32_t gone = all - next;
    forAll([&](std::int32_t& n) {
        if (n >= fixed) {
            n = n - fixed < all ? fixed + number[ix(n - fixed)] : n - gone;
        }
    });
}

} // namespace fem::mesher::detail
