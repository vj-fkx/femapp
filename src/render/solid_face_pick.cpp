#include "solid_util.hpp"

#include <fem/geom/solid.hpp>
#include <fem/render/solid_face_pick.hpp>

#include <algorithm>
#include <cstddef>
#include <iterator>
#include <utility>
#include <variant>

namespace fem::render {

namespace {

// The indices of face `face` of `mesh`, from the first to the one past the
// end; none when it has no such face.
std::pair<std::size_t, std::size_t> faceRange(const geom::SolidMesh& mesh, int face)
{
    if (face < 0 || std::cmp_greater_equal(face, mesh.faceStart.size())) {
        return {0, 0};
    }
    const auto k = static_cast<std::size_t>(face);
    return {mesh.faceStart[k],
            k + 1 < mesh.faceStart.size() ? mesh.faceStart[k + 1] : mesh.indices.size()};
}

} // namespace

std::optional<SolidFacePick> pickSolidFace(const geom::Drawing& drawing, const Camera& camera,
                                           const Vec2& pixel)
{
    const Ray ray = camera.rayThrough(pixel);
    std::optional<SolidFacePick> best;
    double nearest = 0.0;
    for (const geom::Entity& entity : drawing.entities()) {
        // REQ-027-09 (design §5.10): the faces of a surface too; the
        // callers that want solids only check the entity.
        const geom::SolidShape* solid = geom::bodyOf(entity.shape);
        if (solid == nullptr || !drawing.visible(entity)) {
            continue;
        }
        // Not geom::nearestFace: the ray of an orthographic camera may start
        // inside the solid (detail::inView).
        const geom::SolidMesh& mesh = geom::solidMesh(*solid);
        for (std::size_t t = 0; t + 2 < mesh.indices.size(); t += 3) {
            const auto hit = detail::rayTriangle(
                ray.origin, ray.direction, mesh.positions[mesh.indices[t]],
                mesh.positions[mesh.indices[t + 1]], mesh.positions[mesh.indices[t + 2]]);
            if (!hit || !detail::inView(camera, hit->s) || (best && hit->s >= nearest)) {
                continue;
            }
            nearest = hit->s;
            // The last face that starts at or before the triangle.
            const auto after = std::ranges::upper_bound(mesh.faceStart, t);
            best = SolidFacePick{
                .solid = entity.id,
                .face = static_cast<int>(std::distance(mesh.faceStart.begin(), after)) - 1};
        }
    }
    return best;
}

std::vector<Eigen::Vector3d> solidFaceTriangles(const geom::SolidEntity& solid, int face)
{
    return solid.shape ? solidFaceTriangles(*solid.shape, face) : std::vector<Eigen::Vector3d>{};
}

std::vector<Eigen::Vector3d> solidFaceTriangles(const geom::SolidShape& shape, int face)
{
    std::vector<Eigen::Vector3d> points;
    const geom::SolidMesh& mesh = geom::solidMesh(shape);
    const auto [from, to] = faceRange(mesh, face);
    points.reserve(to - from);
    for (std::size_t k = from; k < to; ++k) {
        points.push_back(mesh.positions[mesh.indices[k]]);
    }
    return points;
}

} // namespace fem::render
