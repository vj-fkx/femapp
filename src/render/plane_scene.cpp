#include "detail/adaptive_levels.hpp"
#include "detail/quadratic_faces.hpp"
#include "pick_util.hpp"

#include <fem/render/plane_scene.hpp>

#include <tbb/blocked_range.h>
#include <tbb/parallel_for.h>

#include <Eigen/Geometry>
#include <Eigen/QR>
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <iterator>
#include <limits>
#include <span>
#include <utility>

namespace fem::render {

namespace {

std::array<float, 3> toFloats(const Eigen::Vector3d& v)
{
    return {static_cast<float>(v.x()), static_cast<float>(v.y()), static_cast<float>(v.z())};
}

Eigen::Vector3d toVector(const std::array<float, 3>& v)
{
    return {static_cast<double>(v[0]), static_cast<double>(v[1]), static_cast<double>(v[2])};
}

// The Quad4 bilinear map, corners at (-1, -1), (1, -1), (1, 1), (-1, 1).
Eigen::Vector2d quadPoint(const std::array<Eigen::Vector2d, 4>& p, const Eigen::Vector2d& xi)
{
    const double a = 1.0 - xi.x();
    const double b = 1.0 + xi.x();
    const double c = 1.0 - xi.y();
    const double d = 1.0 + xi.y();
    return 0.25 * (a * c * p[0] + b * c * p[1] + b * d * p[2] + a * d * p[3]);
}

// REQ-024-19: the local coordinates of `q` in the quadrilateral `p` (2D), by
// Newton from the centre; clamped to [-1, 1].
Eigen::Vector2d quadLocal(const std::array<Eigen::Vector2d, 4>& p, const Eigen::Vector2d& q)
{
    Eigen::Vector2d xi = Eigen::Vector2d::Zero();
    constexpr int kIterations = 30;
    for (int it = 0; it < kIterations; ++it) {
        const Eigen::Vector2d r = quadPoint(p, xi) - q;
        Eigen::Matrix2d j;
        j.col(0) = 0.25 * ((1.0 - xi.y()) * (p[1] - p[0]) + (1.0 + xi.y()) * (p[2] - p[3]));
        j.col(1) = 0.25 * ((1.0 - xi.x()) * (p[3] - p[0]) + (1.0 + xi.x()) * (p[2] - p[1]));
        const double det = j.determinant();
        if (det == 0.0 || !std::isfinite(det)) {
            break;
        }
        const Eigen::Vector2d step = j.inverse() * r;
        xi -= step;
        xi = xi.cwiseMax(-2.0).cwiseMin(2.0);
        if (step.norm() < 1e-12) {
            break;
        }
    }
    return xi.cwiseMax(-1.0).cwiseMin(1.0);
}

} // namespace

std::shared_ptr<const PlaneScene> PlaneScene::fromParts(const Eigen::Vector3d& origin,
                                                        std::vector<PlaneVertex> vertices,
                                                        std::vector<std::uint32_t> triangles,
                                                        std::vector<std::uint32_t> edges,
                                                        std::vector<std::uint32_t> triangleElements,
                                                        std::vector<std::uint32_t> vertexCorners,
                                                        std::vector<QuadraticFace> quadraticFaces)
{
    auto scene = std::make_shared<PlaneScene>();
    scene->m_origin = origin;
    scene->m_vertices = std::move(vertices);
    scene->m_triangles = std::move(triangles);
    scene->m_edges = std::move(edges);
    scene->m_triangleElements = std::move(triangleElements);
    scene->m_vertexCorners = std::move(vertexCorners);
    scene->m_quadraticFaces = std::move(quadraticFaces);
    return scene;
}

std::shared_ptr<const PlaneScene> withDisplacements(const PlaneScene& scene,
                                                    std::span<const core::NodeIndex> cornerNodes,
                                                    std::span<const Eigen::Vector3d> displacements)
{
    if (!scene.m_quadraticFaces.empty()) {
        return nullptr;
    }
    auto moved = std::make_shared<PlaneScene>(scene);
    for (std::size_t v = 0; v < moved->m_vertices.size(); ++v) {
        const std::size_t corner = scene.m_vertexCorners.empty() ? v : scene.m_vertexCorners[v];
        const auto node = corner < cornerNodes.size()
                              ? static_cast<std::size_t>(cornerNodes[corner])
                              : displacements.size();
        moved->m_vertices[v].displacement =
            toFloats(node < displacements.size() ? displacements[node] : Eigen::Vector3d::Zero());
    }
    return moved;
}

std::shared_ptr<const PlaneScene> buildPlaneScene(const core::StaticResult& result, int level)
{
    auto scene = std::make_shared<PlaneScene>();
    scene->m_corners = core::planeCorners(result);
    const core::PlaneCorners& corners = scene->m_corners;
    if (!result.mesh || corners.count() == 0) {
        return scene;
    }
    const core::Mesh& mesh = *result.mesh;

    // The origin: the centre of the box of the corners' nodes.
    Eigen::Vector3d low = Eigen::Vector3d::Constant(std::numeric_limits<double>::infinity());
    Eigen::Vector3d high = -low;
    for (const core::NodeIndex node : corners.nodes) {
        const Eigen::Vector3d p = mesh.nodeCoordinates(node);
        low = low.cwiseMin(p);
        high = high.cwiseMax(p);
    }
    scene->m_origin = 0.5 * (low + high);
    const auto displacementOf = [&](core::NodeIndex node) {
        const auto n = static_cast<std::size_t>(node);
        return n < result.displacements.size() ? result.displacements[n] : Eigen::Vector3d::Zero();
    };

    // Feature 028: the quadratic elements (all their nodes with values) are
    // subdivided; the others keep a vertex per corner.
    const std::size_t elementCount = corners.elements.size();
    std::vector<core::ElementType> faceTypes(elementCount, core::ElementType::Tri3);
    std::size_t quadratic = 0;
    for (std::size_t e = 0; e < elementCount; ++e) {
        const core::ElementType type = mesh.elementType(corners.elements[e]);
        const std::uint32_t count = corners.offsets[e + 1] - corners.offsets[e];
        if (detail::isQuadraticFace(type) &&
            std::cmp_equal(count, core::elementTypeInfo(type).nodeCount)) {
            faceTypes[e] = type;
            ++quadratic;
        }
    }
    if (quadratic == 0) {
        scene->m_vertices.reserve(corners.nodes.size());
        for (const core::NodeIndex node : corners.nodes) {
            scene->m_vertices.push_back(
                {.position = toFloats(mesh.nodeCoordinates(node) - scene->m_origin),
                 .displacement = toFloats(displacementOf(node))});
        }

        // REQ-024-20: two triangles per Quad4 (diagonal 0-2), one per Tri3,
        // and the sides of every element.
        for (std::size_t e = 0; e < elementCount; ++e) {
            const std::uint32_t first = corners.offsets[e];
            const std::uint32_t count = corners.offsets[e + 1] - first;
            const auto element = static_cast<std::uint32_t>(e);
            const auto vertexCount = static_cast<std::uint32_t>(
                core::elementTypeInfo(mesh.elementType(corners.elements[e])).vertexCount);
            const std::uint32_t sides = std::min(count, vertexCount);
            for (std::uint32_t k = 1; k + 1 < sides; ++k) {
                scene->m_triangles.insert(scene->m_triangles.end(),
                                          {first, first + k, first + k + 1});
                scene->m_triangleElements.push_back(element);
            }
            for (std::uint32_t k = 0; k < sides; ++k) {
                scene->m_edges.insert(scene->m_edges.end(), {first + k, first + (k + 1) % sides});
            }
        }
        return scene;
    }

    // REQ-029-14, 15: the level of every quadratic element; then the counts
    // per element, and every element in parallel.
    std::vector<detail::FaceNodes> faceNodes;
    std::vector<std::uint32_t> faceOf(elementCount, 0);
    faceNodes.reserve(quadratic);
    for (std::size_t e = 0; e < elementCount; ++e) {
        if (!detail::isQuadraticFace(faceTypes[e])) {
            continue;
        }
        detail::FaceNodes nodes{.type = faceTypes[e]};
        const std::uint32_t corner = corners.offsets[e];
        for (std::uint32_t k = 0; k < corners.offsets[e + 1] - corner; ++k) {
            nodes.nodes.at(k) = corners.nodes[corner + k];
        }
        faceOf[e] = static_cast<std::uint32_t>(faceNodes.size());
        faceNodes.push_back(nodes);
    }
    const detail::FaceLevels levels =
        detail::resultLevels(faceNodes, mesh, result.displacements, scene->m_origin, level);
    struct Counts
    {
        std::uint32_t vertices = 0;
        std::uint32_t triangles = 0;
        std::uint32_t edges = 0;
        std::uint32_t faces = 0;
    };
    std::vector<Counts> first(elementCount + 1);
    for (std::size_t e = 0; e < elementCount; ++e) {
        Counts c;
        if (detail::isQuadraticFace(faceTypes[e])) {
            const detail::FaceSubdivision& sub =
                detail::faceSubdivision(faceTypes[e], levels.face[faceOf[e]]);
            c = {.vertices = static_cast<std::uint32_t>(sub.vertexCount()),
                 .triangles = static_cast<std::uint32_t>(sub.triangles.size()),
                 .edges = static_cast<std::uint32_t>(sub.outline.size()),
                 .faces = 1};
        } else {
            const std::uint32_t count = corners.offsets[e + 1] - corners.offsets[e];
            const auto sides = std::min(
                count,
                static_cast<std::uint32_t>(
                    core::elementTypeInfo(mesh.elementType(corners.elements[e])).vertexCount));
            c = {.vertices = count,
                 .triangles = sides >= 2 ? sides - 2 : 0,
                 .edges = sides,
                 .faces = 0};
        }
        first[e + 1] = {.vertices = first[e].vertices + c.vertices,
                        .triangles = first[e].triangles + c.triangles,
                        .edges = first[e].edges + c.edges,
                        .faces = first[e].faces + c.faces};
    }
    const Counts& total = first[elementCount];
    scene->m_vertices.resize(total.vertices);
    scene->m_vertexCorners.resize(total.vertices, kNoCorner);
    scene->m_cornerVertices.resize(corners.count());
    scene->m_triangles.resize(std::size_t{3} * total.triangles);
    scene->m_triangleElements.resize(total.triangles);
    scene->m_edges.resize(std::size_t{2} * total.edges);
    scene->m_quadraticFaces.resize(total.faces);
    tbb::parallel_for(
        tbb::blocked_range<std::size_t>(0, elementCount, 256),
        [&](const tbb::blocked_range<std::size_t>& range) {
            std::array<Eigen::Vector3d, 9> x{};
            std::array<Eigen::Vector3d, 9> u{};
            for (std::size_t e = range.begin(); e != range.end(); ++e) {
                const Counts& at = first[e];
                const std::uint32_t corner = corners.offsets[e];
                const std::uint32_t count = corners.offsets[e + 1] - corner;
                const auto element = static_cast<std::uint32_t>(e);
                PlaneVertex* vertices = scene->m_vertices.data() + at.vertices;
                std::uint32_t* triangles =
                    scene->m_triangles.data() + std::size_t{3} * at.triangles;
                std::uint32_t* edges = scene->m_edges.data() + std::size_t{2} * at.edges;
                if (!detail::isQuadraticFace(faceTypes[e])) {
                    for (std::uint32_t k = 0; k < count; ++k) {
                        const core::NodeIndex node = corners.nodes[corner + k];
                        vertices[k] = {.position =
                                           toFloats(mesh.nodeCoordinates(node) - scene->m_origin),
                                       .displacement = toFloats(displacementOf(node))};
                        scene->m_vertexCorners[at.vertices + k] = corner + k;
                        scene->m_cornerVertices[corner + k] = at.vertices + k;
                    }
                    const std::uint32_t sides = first[e + 1].edges - at.edges;
                    for (std::uint32_t k = 1; k + 1 < sides; ++k) {
                        *triangles++ = at.vertices;
                        *triangles++ = at.vertices + k;
                        *triangles++ = at.vertices + k + 1;
                        scene->m_triangleElements[at.triangles + k - 1] = element;
                    }
                    for (std::uint32_t k = 0; k < sides; ++k) {
                        *edges++ = at.vertices + k;
                        *edges++ = at.vertices + (k + 1) % sides;
                    }
                    continue;
                }
                const detail::FaceNodes& nodes = faceNodes[faceOf[e]];
                const int faceLevel = levels.face[faceOf[e]];
                const detail::FaceSubdivision& sub =
                    detail::faceSubdivision(faceTypes[e], faceLevel);
                QuadraticFace& face = scene->m_quadraticFaces[at.faces];
                face.firstVertex = at.vertices;
                face.type = faceTypes[e];
                face.level = static_cast<std::uint8_t>(faceLevel);
                for (std::uint32_t k = 0; k < count; ++k) {
                    const core::NodeIndex node = corners.nodes[corner + k];
                    x.at(k) = mesh.nodeCoordinates(node) - scene->m_origin;
                    u.at(k) = displacementOf(node);
                    face.corners.at(k) = corner + k;
                }
                const int sides = detail::faceSides(faceTypes[e]);
                std::array<int, 4> sideLevels{};
                for (int s = 0; s < sides; ++s) {
                    sideLevels.at(static_cast<std::size_t>(s)) = std::min(
                        faceLevel, levels.edgeLevel(nodes.nodes.at(static_cast<std::size_t>(sides) +
                                                                   static_cast<std::size_t>(s))));
                    face.sideLevels.at(static_cast<std::size_t>(s)) =
                        static_cast<std::uint8_t>(sideLevels.at(static_cast<std::size_t>(s)));
                }
                const unsigned reversed = detail::reversedSides(std::span<const core::NodeIndex>(
                    nodes.nodes.data(), static_cast<std::size_t>(sides)));
                face.reversedSides = static_cast<std::uint8_t>(reversed);
                const std::span<const Eigen::Vector3d> xs(x.data(), count);
                const std::span<const Eigen::Vector3d> us(u.data(), count);
                for (std::size_t v = 0; v < sub.vertexCount(); ++v) {
                    vertices[v] = {.position = toFloats(detail::blend(sub, v, xs)),
                                   .displacement = toFloats(detail::blend(sub, v, us))};
                }
                // REQ-029-16: the sides on the polylines of their edges.
                detail::placeSides(
                    sub, xs, reversed, sideLevels,
                    [&](int v, const Eigen::Vector3d& p) { vertices[v].position = toFloats(p); });
                detail::placeSides(sub, us, reversed, sideLevels,
                                   [&](int v, const Eigen::Vector3d& p) {
                                       vertices[v].displacement = toFloats(p);
                                   });
                for (std::size_t v = 0; v < sub.vertexCount(); ++v) {
                    const int node = sub.vertexNodes[v];
                    if (node >= 0) {
                        const auto c = corner + static_cast<std::uint32_t>(node);
                        scene->m_vertexCorners[at.vertices + v] = c;
                        scene->m_cornerVertices[c] = at.vertices + static_cast<std::uint32_t>(v);
                    }
                }
                for (std::size_t t = 0; t < sub.triangles.size(); ++t) {
                    for (const int k : sub.triangles[t]) {
                        *triangles++ = at.vertices + static_cast<std::uint32_t>(k);
                    }
                    scene->m_triangleElements[at.triangles + t] = element;
                }
                for (std::size_t k = 0; k < sub.outline.size(); ++k) {
                    *edges++ = at.vertices + static_cast<std::uint32_t>(sub.outline[k]);
                    *edges++ = at.vertices + static_cast<std::uint32_t>(
                                                 sub.outline[(k + 1) % sub.outline.size()]);
                }
            }
        });
    return scene;
}

std::shared_ptr<const std::vector<float>> vertexValues(const PlaneScene& scene,
                                                       std::span<const float> cornerValues)
{
    constexpr float kNaN = std::numeric_limits<float>::quiet_NaN();
    const std::size_t count = scene.vertices().size();
    const auto map = scene.vertexCorners();
    const auto valueAt = [&](std::uint32_t corner) {
        return corner < cornerValues.size() ? cornerValues[corner] : kNaN;
    };
    auto values = std::make_shared<std::vector<float>>(count, kNaN);
    float* out = values->data();
    tbb::parallel_for(tbb::blocked_range<std::size_t>(0, count, 4096),
                      [&](const tbb::blocked_range<std::size_t>& range) {
                          for (std::size_t v = range.begin(); v != range.end(); ++v) {
                              out[v] =
                                  valueAt(map.empty() ? static_cast<std::uint32_t>(v) : map[v]);
                          }
                      });
    // REQ-028-20: the sub-vertices of the quadratic faces from their nodes.
    const auto faces = scene.quadraticFaces();
    tbb::parallel_for(
        tbb::blocked_range<std::size_t>(0, faces.size(), 256),
        [&](const tbb::blocked_range<std::size_t>& range) {
            std::array<double, 9> nodal{};
            for (std::size_t f = range.begin(); f != range.end(); ++f) {
                const QuadraticFace& face = faces[f];
                const detail::FaceSubdivision& sub = detail::faceSubdivision(face.type, face.level);
                const auto n = static_cast<std::size_t>(sub.nodeCount);
                for (std::size_t i = 0; i < n; ++i) {
                    nodal.at(i) = valueAt(face.corners.at(i));
                }
                for (std::size_t v = 0; v < sub.vertexCount(); ++v) {
                    const auto w = sub.weightsOf(v);
                    double sum = 0.0;
                    for (std::size_t i = 0; i < n; ++i) {
                        if (w[i] != 0.0) {
                            sum += w[i] * nodal.at(i);
                        }
                    }
                    out[face.firstVertex + v] = static_cast<float>(sum);
                }
                // REQ-029-16: the sides on the polylines of
                // their edges, as the positions.
                const int sides = detail::faceSides(face.type);
                std::array<int, 4> sideLevels{};
                bool coarser = false;
                for (std::size_t s = 0; s < static_cast<std::size_t>(sides); ++s) {
                    sideLevels.at(s) =
                        face.sideLevels.at(s) == 0 ? sub.level : face.sideLevels.at(s);
                    coarser = coarser || sideLevels.at(s) < sub.level;
                }
                if (coarser) {
                    using Value = Eigen::Matrix<double, 1, 1>;
                    std::array<Value, 9> values{};
                    for (std::size_t i = 0; i < n; ++i) {
                        values.at(i)(0) = nodal.at(i);
                    }
                    detail::placeSides(sub, std::span<const Value>(values.data(), n),
                                       face.reversedSides, sideLevels,
                                       [&](int v, const Value& value) {
                                           out[face.firstVertex + static_cast<std::uint32_t>(v)] =
                                               static_cast<float>(value(0));
                                       });
                }
            }
        });
    return values;
}

std::shared_ptr<const std::vector<float>> planeValues(const core::PlaneField& field)
{
    return std::make_shared<const std::vector<float>>(field.values);
}

std::shared_ptr<const std::vector<float>> planeValues(const PlaneScene& scene,
                                                      const core::PlaneField& field)
{
    // A scene of a vertex per corner takes the values as they are (024).
    if (scene.vertexCorners().empty() && scene.quadraticFaces().empty()) {
        return std::make_shared<const std::vector<float>>(field.values);
    }
    return vertexValues(scene, field.values);
}

std::optional<PlanePick> pickPlane(const PlaneScene& scene, double scale, const Camera& camera,
                                   const Vec2& pixel)
{
    if (scene.empty()) {
        return std::nullopt;
    }
    const detail::Projector projector(camera, scene.origin());
    const auto vertices = scene.vertices();
    const auto drawnAt = [&](std::uint32_t corner) {
        const PlaneVertex& v = vertices[corner];
        return Eigen::Vector3d(toVector(v.position) + scale * toVector(v.displacement));
    };
    std::vector<detail::ScreenPoint> screen;
    screen.reserve(vertices.size());
    for (std::uint32_t c = 0; c < vertices.size(); ++c) {
        screen.push_back(projector.project(drawnAt(c)));
    }

    // The front-most triangle under the pixel.
    const auto triangles = scene.triangles();
    std::optional<std::size_t> hit;
    Eigen::Vector3d hitPoint = Eigen::Vector3d::Zero();
    double hitDepth = std::numeric_limits<double>::infinity();
    const Ray ray = camera.rayThrough(pixel);
    for (std::size_t t = 0; t * 3 + 2 < triangles.size(); ++t) {
        const std::uint32_t a = triangles[3 * t];
        const std::uint32_t b = triangles[3 * t + 1];
        const std::uint32_t c = triangles[3 * t + 2];
        if (!screen[a].inFront || !screen[b].inFront || !screen[c].inFront ||
            !detail::pointInTriangle(pixel, screen[a].pixel, screen[b].pixel, screen[c].pixel)) {
            continue;
        }
        // The point of the triangle on the ray of the pixel (in the scene's
        // frame), else the screen barycentre (seen edge on).
        const Eigen::Vector3d pa = drawnAt(a);
        const Eigen::Vector3d pb = drawnAt(b);
        const Eigen::Vector3d pc = drawnAt(c);
        const Eigen::Vector3d normal = (pb - pa).cross(pc - pa);
        const Eigen::Vector3d origin = ray.origin - scene.origin();
        const double across = ray.direction.dot(normal);
        Eigen::Vector3d point = (pa + pb + pc) / 3.0;
        double depth = (screen[a].depth + screen[b].depth + screen[c].depth) / 3.0;
        if (across != 0.0 && std::isfinite(across)) {
            const double s = (pa - origin).dot(normal) / across;
            point = origin + s * ray.direction;
            depth = s * ray.direction.dot(camera.forward());
        }
        if (depth < hitDepth) {
            hitDepth = depth;
            hit = t;
            hitPoint = point;
        }
    }
    if (!hit) {
        return std::nullopt;
    }

    const core::PlaneCorners& corners = scene.corners();
    const std::uint32_t element = scene.triangleElements()[*hit];
    const std::uint32_t first = corners.offsets[element];
    const std::uint32_t count = corners.offsets[element + 1] - first;
    const auto cornerVertices = scene.cornerVertices();
    const auto vertexOf = [&](std::uint32_t corner) {
        return cornerVertices.empty() ? corner : cornerVertices[corner];
    };
    const auto cornerAt = [&](std::uint32_t corner) { return drawnAt(vertexOf(corner)); };
    PlanePick pick;
    pick.element = corners.elements[element];

    // REQ-028-20: in a subdivided face, the local coordinates follow from
    // those of the sub-vertices of the triangle hit.
    const auto faces = scene.quadraticFaces();
    const std::uint32_t a = triangles[3 * *hit];
    const auto after = std::ranges::upper_bound(faces, a, {}, &QuadraticFace::firstVertex);
    const QuadraticFace* face = nullptr;
    if (after != faces.begin()) {
        const QuadraticFace& candidate = *std::prev(after);
        const detail::FaceSubdivision& sub =
            detail::faceSubdivision(candidate.type, candidate.level);
        if (a < candidate.firstVertex + sub.vertexCount() && candidate.corners[0] == first) {
            face = &candidate;
        }
    }
    if (face != nullptr) {
        const detail::FaceSubdivision& sub = detail::faceSubdivision(face->type, face->level);
        const std::array<std::uint32_t, 3> v = {triangles[3 * *hit], triangles[3 * *hit + 1],
                                                triangles[3 * *hit + 2]};
        const Eigen::Vector3d pa = drawnAt(v[0]);
        Eigen::Matrix<double, 3, 2> m;
        m.col(0) = drawnAt(v[1]) - pa;
        m.col(1) = drawnAt(v[2]) - pa;
        const Eigen::Vector2d w = m.colPivHouseholderQr().solve(hitPoint - pa);
        const auto xiOf = [&](std::uint32_t vertex) {
            return sub.xi[static_cast<std::size_t>(vertex - face->firstVertex)];
        };
        pick.xi = (1.0 - w.x() - w.y()) * xiOf(v[0]) + w.x() * xiOf(v[1]) + w.y() * xiOf(v[2]);
    } else {
        // The element's plane: 2D coordinates in a frame of its first corners.
        const Eigen::Vector3d p0 = cornerAt(first);
        Eigen::Vector3d e1 = cornerAt(first + 1) - p0;
        const std::uint32_t sides = std::min<std::uint32_t>(count, 4);
        const Eigen::Vector3d normal = e1.cross(cornerAt(first + sides - 1) - p0);
        e1.normalize();
        const Eigen::Vector3d e2 = normal.normalized().cross(e1);
        const auto flat = [&](const Eigen::Vector3d& p) {
            return Eigen::Vector2d((p - p0).dot(e1), (p - p0).dot(e2));
        };
        const Eigen::Vector2d q = flat(hitPoint);
        if (count == 3) {
            Eigen::Matrix2d m;
            m.col(0) = flat(cornerAt(first + 1));
            m.col(1) = flat(cornerAt(first + 2));
            const double det = m.determinant();
            pick.xi =
                det != 0.0 ? Eigen::Vector2d(m.inverse() * q) : Eigen::Vector2d(1.0 / 3, 1.0 / 3);
        } else {
            std::array<Eigen::Vector2d, 4> p{};
            for (std::uint32_t k = 0; k < 4; ++k) {
                p.at(k) = flat(cornerAt(first + k));
            }
            pick.xi = quadLocal(p, q);
        }
    }

    // REQ-028-21: the nearest node, middle nodes included.
    double nearest = std::numeric_limits<double>::infinity();
    for (std::uint32_t k = 0; k < count; ++k) {
        const double distance = (cornerAt(first + k) - hitPoint).norm();
        if (distance < nearest) {
            nearest = distance;
            pick.corner = static_cast<int>(k);
        }
    }
    pick.node = corners.nodes[first + static_cast<std::uint32_t>(pick.corner)];
    return pick;
}

} // namespace fem::render
