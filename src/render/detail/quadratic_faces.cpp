#include "detail/quadratic_faces.hpp"

#include <fem/core/shape_functions.hpp>

#include <cmath>
#include <cstddef>

namespace fem::render::detail {

namespace {

using core::ElementType;

FaceSubdivision build(ElementType type, int level)
{
    FaceSubdivision sub;
    sub.type = type;
    sub.level = level;
    sub.nodeCount = core::elementTypeInfo(type).nodeCount;
    const bool triangle = type == ElementType::Tri6;
    const int side = level + 1;
    // Grid point (i, j) -> sub-vertex; -1 outside a triangle.
    const auto cell = [side](int i, int j) {
        return static_cast<std::size_t>(i) +
               (static_cast<std::size_t>(side) * static_cast<std::size_t>(j));
    };
    std::vector<int> index(static_cast<std::size_t>(side) * static_cast<std::size_t>(side), -1);
    const auto at = [&](int i, int j) { return index[cell(i, j)]; };
    const double step = 1.0 / static_cast<double>(level);
    for (int j = 0; j <= level; ++j) {
        for (int i = 0; i <= level; ++i) {
            if (triangle && i + j > level) {
                continue;
            }
            index[cell(i, j)] = static_cast<int>(sub.xi.size());
            sub.xi.push_back(triangle
                                 ? Eigen::Vector2d(i * step, j * step)
                                 : Eigen::Vector2d(-1.0 + 2.0 * i * step, -1.0 + 2.0 * j * step));
        }
    }
    // Counter-clockwise in the reference plane, as the face's own vertices.
    for (int j = 0; j < level; ++j) {
        for (int i = 0; i < level; ++i) {
            if (triangle) {
                if (i + j >= level) {
                    continue;
                }
                sub.triangles.push_back({at(i, j), at(i + 1, j), at(i, j + 1)});
                if (i + j + 1 < level) {
                    sub.triangles.push_back({at(i + 1, j), at(i + 1, j + 1), at(i, j + 1)});
                }
            } else {
                // The diagonal from the cell's corner 0 to 2, as a Quad4.
                sub.triangles.push_back({at(i, j), at(i + 1, j), at(i + 1, j + 1)});
                sub.triangles.push_back({at(i, j), at(i + 1, j + 1), at(i, j + 1)});
            }
        }
    }
    for (int k = 0; k < level; ++k) {
        sub.outline.push_back(at(k, 0));
    }
    if (triangle) {
        for (int k = 0; k < level; ++k) {
            sub.outline.push_back(at(level - k, k));
        }
        for (int k = 0; k < level; ++k) {
            sub.outline.push_back(at(0, level - k));
        }
    } else {
        for (int k = 0; k < level; ++k) {
            sub.outline.push_back(at(level, k));
        }
        for (int k = 0; k < level; ++k) {
            sub.outline.push_back(at(level - k, level));
        }
        for (int k = 0; k < level; ++k) {
            sub.outline.push_back(at(0, level - k));
        }
    }

    // The shape functions of the face type at every sub-vertex, and the
    // nodes found among them by their reference coordinates.
    core::ShapeValues shape;
    sub.weights.reserve(sub.xi.size() * static_cast<std::size_t>(sub.nodeCount));
    for (const Eigen::Vector2d& p : sub.xi) {
        core::evaluateShape(type, {p.x(), p.y(), 0.0}, shape);
        for (int i = 0; i < sub.nodeCount; ++i) {
            // Exact zeros and ones where they are (at the nodes).
            const double n = shape.n.at(static_cast<std::size_t>(i));
            sub.weights.push_back(std::abs(n) < 1e-14 ? 0.0 : std::abs(n - 1.0) < 1e-14 ? 1.0 : n);
        }
    }
    const auto reference = core::referenceNodeCoordinates(type);
    sub.vertexNodes.assign(sub.xi.size(), -1);
    sub.nodeVertices.assign(static_cast<std::size_t>(sub.nodeCount), -1);
    for (std::size_t node = 0; node < reference.size(); ++node) {
        const Eigen::Vector2d p(reference[node][0], reference[node][1]);
        for (std::size_t v = 0; v < sub.xi.size(); ++v) {
            if ((sub.xi[v] - p).norm() < 1e-12) {
                sub.nodeVertices[node] = static_cast<int>(v);
                sub.vertexNodes[v] = static_cast<int>(node);
            }
        }
    }
    return sub;
}

struct Tables
{
    // Tri6, Quad8, Quad9 at levels 2 and 4.
    std::array<FaceSubdivision, 6> subdivisions;

    Tables()
        : subdivisions{build(ElementType::Tri6, 2),  build(ElementType::Tri6, 4),
                       build(ElementType::Quad8, 2), build(ElementType::Quad8, 4),
                       build(ElementType::Quad9, 2), build(ElementType::Quad9, 4)}
    {}
};

} // namespace

bool isQuadraticFace(core::ElementType type) noexcept
{
    return type == ElementType::Tri6 || type == ElementType::Quad8 || type == ElementType::Quad9;
}

const FaceSubdivision& faceSubdivision(core::ElementType faceType, int level)
{
    static const Tables tables;
    const std::size_t fine = level == 4 ? 1 : 0;
    switch (faceType) {
    case ElementType::Quad8:
        return tables.subdivisions[2 + fine];
    case ElementType::Quad9:
        return tables.subdivisions[4 + fine];
    default:
        return tables.subdivisions[fine];
    }
}

int subdivisionLevel(std::size_t quadraticFaces) noexcept
{
    return quadraticFaces <= kMaxFineQuadraticFaces ? 4 : 2;
}

} // namespace fem::render::detail
