#include <fem/geom/mesh_options.hpp>

#include <utility>
#include <variant>

namespace fem::geom {

namespace {

template <typename Shape, typename Change>
DrawingEdit changed(const Drawing& drawing, std::span<const EntityId> ids, const Change& change)
{
    DrawingEdit edit;
    for (const EntityId id : ids) {
        const Entity* entity = drawing.find(id);
        const Shape* shape = entity != nullptr ? std::get_if<Shape>(&entity->shape) : nullptr;
        if (shape == nullptr) {
            continue;
        }
        auto mesh = shape->mesh;
        change(mesh);
        if (mesh == shape->mesh) {
            continue;
        }
        edit.removed.push_back(*entity);
        Entity after = *entity;
        std::get<Shape>(after.shape).mesh = std::move(mesh);
        edit.added.push_back(std::move(after));
    }
    return edit;
}

} // namespace

DrawingEdit changeSolidMesh(const Drawing& drawing, std::span<const EntityId> ids,
                            const std::function<void(SolidMeshOptions&)>& change)
{
    return changed<SolidEntity>(drawing, ids, change);
}

DrawingEdit changeSurfaceMesh(const Drawing& drawing, std::span<const EntityId> ids,
                              const std::function<void(SurfaceMeshOptions&)>& change)
{
    return changed<SurfaceEntity>(drawing, ids, change);
}

DrawingEdit changeRegionMesh(const Drawing& drawing, std::span<const EntityId> ids,
                             const std::function<void(RegionMeshOptions&)>& change)
{
    return changed<RegionEntity>(drawing, ids, change);
}

} // namespace fem::geom
