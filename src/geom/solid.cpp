// Feature 019b (design §5.2): the parts of the solids that need no
// OpenCASCADE.

#include "detail/region_build.hpp"

#include <fem/geom/region.hpp>
#include <fem/geom/solid.hpp>

#include <array>
#include <utility>
#include <variant>

namespace fem::geom {

tl::expected<RegionEntity, ProfileRefusal> profileOf(const EntityShape& shape, double tol)
{
    if (const auto* region = std::get_if<RegionEntity>(&shape)) {
        return *region;
    }
    const Entity entity{.id = EntityId{1}, .shape = shape};
    const std::array<const Entity*, 1> entities{&entity};
    RegionBuild build = detail::buildRegions(entities, Vec3::UnitZ(), tol);
    if (build.regions.size() == 1) {
        return std::move(build.regions.front());
    }
    if (build.open > 0) {
        return tl::unexpected(ProfileRefusal::Open);
    }
    if (build.notPlanar > 0) {
        return tl::unexpected(ProfileRefusal::NotPlanar);
    }
    if (build.selfCrossing > 0) {
        return tl::unexpected(ProfileRefusal::SelfCrossing);
    }
    return tl::unexpected(ProfileRefusal::NotProfile);
}

} // namespace fem::geom
