#include "detail/quadratic_faces.hpp"
#include "solid_util.hpp"

#include <fem/core/element_type.hpp>
#include <fem/render/face_pick.hpp>

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>

namespace fem::render {

namespace {

// Calls `triangle(a, b, c)` for the triangles drawn of a face: its fan, or
// the subdivision of a quadratic face at `level` (REQ-028-20).
template <typename Triangle>
void forEachTriangle(const core::Mesh& mesh, const core::SurfaceFace& face, int level,
                     const Triangle& triangle)
{
    const core::ElementType type = core::surfaceFaceType(face);
    if (!detail::isQuadraticFace(type)) {
        const Eigen::Vector3d a = mesh.nodeCoordinates(face.nodes[0]);
        for (std::size_t k = 1; k + 1 < face.nodeCount; ++k) {
            triangle(a, mesh.nodeCoordinates(face.nodes.at(k)),
                     mesh.nodeCoordinates(face.nodes.at(k + 1)));
        }
        return;
    }
    const detail::FaceSubdivision& sub = detail::faceSubdivision(type, level);
    std::array<Eigen::Vector3d, 9> nodes{};
    const auto n = static_cast<std::size_t>(sub.nodeCount);
    for (std::size_t k = 0; k < n; ++k) {
        nodes.at(k) = mesh.nodeCoordinates(core::surfaceFaceNode(face, k));
    }
    const std::span<const Eigen::Vector3d> points(nodes.data(), n);
    std::array<Eigen::Vector3d, 25> at{};
    for (std::size_t v = 0; v < sub.vertexCount(); ++v) {
        at.at(v) = detail::blend(sub, v, points);
    }
    for (const auto& t : sub.triangles) {
        triangle(at.at(static_cast<std::size_t>(t[0])), at.at(static_cast<std::size_t>(t[1])),
                 at.at(static_cast<std::size_t>(t[2])));
    }
}

} // namespace

std::optional<core::FaceRef> pickFace(const core::Mesh& mesh, const core::MeshSurface& surface,
                                      const Camera& camera, const Vec2& pixel)
{
    const Ray ray = camera.rayThrough(pixel);
    std::size_t quadratic = 0;
    for (const core::SurfaceFace& face : surface.faces3d) {
        quadratic += face.midCount > 0 ? 1 : 0;
    }
    const int level = detail::subdivisionLevel(quadratic);
    std::optional<core::FaceRef> best;
    double nearest = 0.0;
    for (const core::SurfaceFace& face : surface.faces3d) {
        forEachTriangle(
            mesh, face, level,
            [&](const Eigen::Vector3d& a, const Eigen::Vector3d& b, const Eigen::Vector3d& c) {
                const auto hit = detail::rayTriangle(ray.origin, ray.direction, a, b, c);
                if (hit && detail::inView(camera, hit->s) && (!best || hit->s < nearest)) {
                    nearest = hit->s;
                    best = core::FaceRef{.element = face.element, .face = face.face};
                }
            });
    }
    return best;
}

std::vector<Eigen::Vector3d> faceTriangles(const core::Mesh& mesh,
                                           std::span<const core::FaceRef> faces)
{
    std::vector<Eigen::Vector3d> points;
    points.reserve(faces.size() * 6);
    const int level = detail::subdivisionLevel(faces.size());
    for (const core::FaceRef& ref : faces) {
        if (ref.element < 0 || ref.element >= mesh.elementCount()) {
            continue;
        }
        const core::ElementType type = mesh.elementType(ref.element);
        const auto local = core::elementFaces(core::elementTypeInfo(type).family);
        if (ref.face >= local.size()) {
            continue;
        }
        // The face with its middle nodes (feature 028), as the surface has it.
        const auto nodes = mesh.elementNodes(ref.element);
        const auto faceNodes = core::localFaceNodes(type, ref.face);
        core::SurfaceFace face;
        face.element = ref.element;
        face.face = ref.face;
        face.nodeCount = local[ref.face].vertexCount;
        for (std::size_t k = 0; k < faceNodes.size(); ++k) {
            if (k < face.nodeCount) {
                face.nodes.at(k) = nodes[faceNodes[k]];
            } else if (k - face.nodeCount < face.midNodes.size()) {
                face.midNodes.at(k - face.nodeCount) = nodes[faceNodes[k]];
                face.midCount = static_cast<std::uint8_t>(k + 1 - face.nodeCount);
            }
        }
        if (!core::hasQuadraticFaces(type)) {
            face.midCount = 0;
        }
        forEachTriangle(
            mesh, face, level,
            [&](const Eigen::Vector3d& a, const Eigen::Vector3d& b, const Eigen::Vector3d& c) {
                points.push_back(a);
                points.push_back(b);
                points.push_back(c);
            });
    }
    return points;
}

} // namespace fem::render
