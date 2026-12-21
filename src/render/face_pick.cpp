#include "solid_util.hpp"

#include <fem/core/element_type.hpp>
#include <fem/render/face_pick.hpp>

#include <cstddef>

namespace fem::render {

std::optional<core::FaceRef> pickFace(const core::Mesh& mesh, const core::MeshSurface& surface,
                                      const Camera& camera, const Vec2& pixel)
{
    const Ray ray = camera.rayThrough(pixel);
    std::optional<core::FaceRef> best;
    double nearest = 0.0;
    for (const core::SurfaceFace& face : surface.faces3d) {
        const Eigen::Vector3d a = mesh.nodeCoordinates(face.nodes[0]);
        for (std::size_t k = 1; k + 1 < face.nodeCount; ++k) {
            const auto hit = detail::rayTriangle(ray.origin, ray.direction, a,
                                                 mesh.nodeCoordinates(face.nodes.at(k)),
                                                 mesh.nodeCoordinates(face.nodes.at(k + 1)));
            if (hit && detail::inView(camera, hit->s) && (!best || hit->s < nearest)) {
                nearest = hit->s;
                best = core::FaceRef{.element = face.element, .face = face.face};
            }
        }
    }
    return best;
}

std::vector<Eigen::Vector3d> faceTriangles(const core::Mesh& mesh,
                                           std::span<const core::FaceRef> faces)
{
    std::vector<Eigen::Vector3d> points;
    points.reserve(faces.size() * 6);
    for (const core::FaceRef& ref : faces) {
        if (ref.element < 0 || ref.element >= mesh.elementCount()) {
            continue;
        }
        const auto local =
            core::elementFaces(core::elementTypeInfo(mesh.elementType(ref.element)).family);
        if (ref.face >= local.size()) {
            continue;
        }
        const core::LocalFace& face = local[ref.face];
        const auto nodes = mesh.elementNodes(ref.element);
        const auto at = [&](std::size_t k) {
            return mesh.nodeCoordinates(nodes[face.vertices.at(k)]);
        };
        for (std::size_t k = 1; k + 1 < face.vertexCount; ++k) {
            points.push_back(at(0));
            points.push_back(at(k));
            points.push_back(at(k + 1));
        }
    }
    return points;
}

} // namespace fem::render
