#include <fem/setup/surface_groups.hpp>

#include <cstdint>
#include <map>
#include <set>
#include <utility>

namespace fem::setup {

// REQ-026-27
std::vector<SurfaceGroup> assignedSurfaces(const Document& document, const mesher::LineMeshMap& map)
{
    using Key = std::pair<std::uint64_t, int>;
    std::set<Key> named;
    for (const Item& item : document.items()) {
        if (const Targets* targets = targetsOf(item)) {
            for (const SolidFaceTarget& t : targets->solidFaces) {
                named.insert({static_cast<std::uint64_t>(t.solid), t.face});
            }
        }
    }
    std::map<Key, SurfaceGroup> groups;
    for (const mesher::SolidFaceOrigin& f : map.solidFaces) {
        const Key key{static_cast<std::uint64_t>(f.solid), f.face};
        if (!f.faces.empty() && named.contains(key)) {
            groups[key] = {.name = mesher::entityGroupName(f.solid) + " face " +
                                   std::to_string(f.face + 1),
                           .faces = f.faces};
        }
    }
    std::vector<SurfaceGroup> out;
    out.reserve(groups.size());
    for (auto& [key, group] : groups) {
        out.push_back(std::move(group));
    }
    return out;
}

} // namespace fem::setup
