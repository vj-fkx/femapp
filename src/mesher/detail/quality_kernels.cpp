#include "detail/quality_kernels.hpp"

#include <fem/core/shape_functions.hpp>

#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <numbers>
#include <span>
#include <utility>
#include <vector>

namespace fem::mesher::detail {

namespace {

using core::ElementFamily;
using Vec3 = QVec3;

constexpr double kDegrees = 180.0 / std::numbers::pi;
constexpr double kInfinity = std::numeric_limits<double>::infinity();
// Design §5.1: an edge shorter than this times the longest makes the
// element degenerate; also the relative floor of areas and volumes.
constexpr double kDegenerate = 1e-12;

using Edge = std::pair<int, int>;

constexpr std::array<Edge, 3> kTriEdges = {{{0, 1}, {1, 2}, {2, 0}}};
constexpr std::array<Edge, 4> kQuadEdges = {{{0, 1}, {1, 2}, {2, 3}, {3, 0}}};
constexpr std::array<Edge, 6> kTetEdges = {{{0, 1}, {1, 2}, {2, 0}, {0, 3}, {1, 3}, {2, 3}}};
constexpr std::array<Edge, 12> kHexEdges = {{{0, 1},
                                             {1, 2},
                                             {2, 3},
                                             {3, 0},
                                             {4, 5},
                                             {5, 6},
                                             {6, 7},
                                             {7, 4},
                                             {0, 4},
                                             {1, 5},
                                             {2, 6},
                                             {3, 7}}};
constexpr std::array<Edge, 9> kWedgeEdges = {
    {{0, 1}, {1, 2}, {2, 0}, {3, 4}, {4, 5}, {5, 3}, {0, 3}, {1, 4}, {2, 5}}};
constexpr std::array<Edge, 8> kPyramidEdges = {
    {{0, 1}, {1, 2}, {2, 3}, {3, 0}, {0, 4}, {1, 4}, {2, 4}, {3, 4}}};

// The three edges at each corner, ordered so that the reference element of
// Gmsh gives a positive determinant (design §5.1).
using Corner = std::array<int, 4>; // corner, then the far ends of its edges
constexpr std::array<Corner, 4> kTetCorners = {
    {{0, 1, 2, 3}, {1, 2, 0, 3}, {2, 0, 1, 3}, {3, 0, 2, 1}}};
constexpr std::array<Corner, 8> kHexCorners = {{{0, 1, 3, 4},
                                                {1, 2, 0, 5},
                                                {2, 3, 1, 6},
                                                {3, 0, 2, 7},
                                                {4, 7, 5, 0},
                                                {5, 4, 6, 1},
                                                {6, 5, 7, 2},
                                                {7, 6, 4, 3}}};
constexpr std::array<Corner, 6> kWedgeCorners = {
    {{0, 1, 2, 3}, {1, 2, 0, 4}, {2, 0, 1, 5}, {3, 5, 4, 0}, {4, 3, 5, 1}, {5, 4, 3, 2}}};
// The base corners, then the apex with each three consecutive base corners.
constexpr std::array<Corner, 8> kPyramidCorners = {{{0, 1, 3, 4},
                                                    {1, 2, 0, 4},
                                                    {2, 3, 1, 4},
                                                    {3, 0, 2, 4},
                                                    {4, 1, 0, 2},
                                                    {4, 2, 1, 3},
                                                    {4, 3, 2, 0},
                                                    {4, 0, 3, 1}}};

// The faces, counterclockwise seen from outside (3 or 4 corners; -1 ends a
// triangle).
using Face = std::array<int, 4>;
constexpr std::array<Face, 4> kTetFaces = {
    {{0, 2, 1, -1}, {0, 1, 3, -1}, {0, 3, 2, -1}, {1, 2, 3, -1}}};
constexpr std::array<Face, 6> kHexFaces = {
    {{0, 3, 2, 1}, {4, 5, 6, 7}, {0, 1, 5, 4}, {1, 2, 6, 5}, {2, 3, 7, 6}, {3, 0, 4, 7}}};
constexpr std::array<Face, 5> kWedgeFaces = {
    {{0, 2, 1, -1}, {3, 4, 5, -1}, {0, 1, 4, 3}, {1, 2, 5, 4}, {2, 0, 3, 5}}};
constexpr std::array<Face, 5> kPyramidFaces = {
    {{0, 3, 2, 1}, {0, 1, 4, -1}, {1, 2, 4, -1}, {2, 3, 4, -1}, {3, 0, 4, -1}}};

// Tetrahedra that fill each solid, for its signed volume (as elementMeasure).
using Tet = std::array<int, 4>;
constexpr std::array<Tet, 1> kTetTets = {{{0, 1, 2, 3}}};
constexpr std::array<Tet, 6> kHexTets = {
    {{0, 1, 2, 6}, {0, 2, 3, 6}, {0, 3, 7, 6}, {0, 7, 4, 6}, {0, 4, 5, 6}, {0, 5, 1, 6}}};
constexpr std::array<Tet, 3> kWedgeTets = {{{0, 1, 2, 3}, {1, 2, 3, 4}, {2, 3, 4, 5}}};
constexpr std::array<Tet, 2> kPyramidTets = {{{0, 1, 2, 4}, {0, 2, 3, 4}}};

// The scaled Jacobian of the ideal corner is 1 after this factor
// (design §5.1): sin 60 degrees for triangles and wedges, 1/sqrt 2 for
// tetrahedra and pyramids.
const double kTriangleNorm = 2.0 / std::numbers::sqrt3;
const double kTetNorm = std::numbers::sqrt2;

double familyNorm(ElementFamily family)
{
    switch (family) {
    case ElementFamily::Triangle:
    case ElementFamily::Wedge:
        return kTriangleNorm;
    case ElementFamily::Tetrahedron:
    case ElementFamily::Pyramid:
        return kTetNorm;
    default:
        return 1.0;
    }
}

const Vec3& at(std::span<const Vec3> c, int k)
{
    return c[static_cast<std::size_t>(k)];
}

template <std::size_t N>
std::pair<double, double> edgeRange(std::span<const Vec3> c, const std::array<Edge, N>& edges)
{
    double least = kInfinity;
    double most = 0.0;
    for (const auto& [a, b] : edges) {
        const double length = (at(c, b) - at(c, a)).norm();
        least = std::min(least, length);
        most = std::max(most, length);
    }
    return {least, most};
}

template <std::size_t N>
bool degenerateEdges(std::span<const Vec3> c, const std::array<Edge, N>& edges, double& longest)
{
    const auto [least, most] = edgeRange(c, edges);
    longest = most;
    return !(most > 0.0) || least <= kDegenerate * most;
}

template <std::size_t N>
double signedVolume(std::span<const Vec3> c, const std::array<Tet, N>& tets)
{
    double volume = 0.0;
    for (const Tet& t : tets) {
        const Vec3& a = at(c, t[0]);
        volume += (at(c, t[1]) - a).dot((at(c, t[2]) - a).cross(at(c, t[3]) - a)) / 6.0;
    }
    return volume;
}

Vec3 polygonNormal(std::span<const Vec3> c)
{
    if (c.size() == 3) {
        return (c[1] - c[0]).cross(c[2] - c[0]);
    }
    return (c[2] - c[0]).cross(c[3] - c[1]);
}

// Triangle aspect ratio R / (2r) = abc / (8 (s-a)(s-b)(s-c)); +inf when
// degenerate.
double triangleAspect(const Vec3& p0, const Vec3& p1, const Vec3& p2)
{
    const double a = (p1 - p0).norm();
    const double b = (p2 - p1).norm();
    const double c = (p0 - p2).norm();
    const double longest = std::max({a, b, c});
    if (!(longest > 0.0) || std::min({a, b, c}) <= kDegenerate * longest) {
        return kInfinity;
    }
    const double s = 0.5 * (a + b + c);
    const double product = (s - a) * (s - b) * (s - c);
    const double twiceArea = (p1 - p0).cross(p2 - p0).norm();
    if (product <= 0.0 || twiceArea <= kDegenerate * longest * longest) {
        return kInfinity;
    }
    return std::max(1.0, (a * b * c) / (8.0 * product));
}

// Quadrilateral aspect ratio by its principal axes; +inf when degenerate.
double quadAspect(const Vec3& p0, const Vec3& p1, const Vec3& p2, const Vec3& p3)
{
    const double x1 = ((p1 - p0) + (p2 - p3)).norm();
    const double x2 = ((p3 - p0) + (p2 - p1)).norm();
    const double most = std::max(x1, x2);
    const double least = std::min(x1, x2);
    if (!(most > 0.0) || least <= kDegenerate * most) {
        return kInfinity;
    }
    return most / least;
}

double ratioBothWays(double a, double b)
{
    if (!(a > 0.0) || !(b > 0.0)) {
        return kInfinity;
    }
    return std::max(a / b, b / a);
}

// REQ-023-02: the least corner value of an area element about `normal`.
double areaJacobian(std::span<const Vec3> c, const Vec3& normal, double norm)
{
    const int n = static_cast<int>(c.size());
    double least = kInfinity;
    for (int k = 0; k < n; ++k) {
        const Vec3 a = at(c, (k + 1) % n) - at(c, k);
        const Vec3 b = at(c, (k + n - 1) % n) - at(c, k);
        least = std::min(least, a.cross(b).dot(normal) / (a.norm() * b.norm()));
    }
    return std::min(1.0, least * norm);
}

template <std::size_t N>
double volumeJacobian(std::span<const Vec3> c, const std::array<Corner, N>& corners, double norm)
{
    double least = kInfinity;
    for (const Corner& k : corners) {
        const Vec3& o = at(c, k[0]);
        const Vec3 a = at(c, k[1]) - o;
        const Vec3 b = at(c, k[2]) - o;
        const Vec3 d = at(c, k[3]) - o;
        least = std::min(least, a.dot(b.cross(d)) / (a.norm() * b.norm() * d.norm()));
    }
    return std::min(1.0, least * norm);
}

Vec3 faceNormal(std::span<const Vec3> c, const Face& f)
{
    if (f[3] < 0) {
        return (at(c, f[1]) - at(c, f[0])).cross(at(c, f[2]) - at(c, f[0]));
    }
    return (at(c, f[2]) - at(c, f[0])).cross(at(c, f[3]) - at(c, f[1]));
}

// The pairs of faces that share an edge.
template <std::size_t N>
std::vector<std::pair<int, int>> adjacentFaces(const std::array<Face, N>& faces)
{
    std::vector<std::pair<int, int>> pairs;
    for (std::size_t f = 0; f < N; ++f) {
        for (std::size_t g = f + 1; g < N; ++g) {
            int shared = 0;
            for (const int a : faces[f]) {
                if (a >= 0 && std::ranges::find(faces[g], a) != faces[g].end()) {
                    ++shared;
                }
            }
            if (shared == 2) {
                pairs.emplace_back(static_cast<int>(f), static_cast<int>(g));
            }
        }
    }
    return pairs;
}

// REQ-023-04: the dihedral angles, 180 degrees less the angle between the
// outward normals of the two faces at each edge.
template <std::size_t N>
void dihedralAngles(std::span<const Vec3> c, const std::array<Face, N>& faces,
                    const std::vector<std::pair<int, int>>& pairs, double& least, double& greatest)
{
    std::array<Vec3, N> normals{};
    for (std::size_t f = 0; f < N; ++f) {
        normals.at(f) = faceNormal(c, faces[f]);
    }
    least = kInfinity;
    greatest = -kInfinity;
    for (const auto& [f, g] : pairs) {
        const Vec3& a = normals.at(static_cast<std::size_t>(f));
        const Vec3& b = normals.at(static_cast<std::size_t>(g));
        const double between = std::atan2(a.cross(b).norm(), a.dot(b)) * kDegrees;
        const double dihedral = 180.0 - between;
        least = std::min(least, dihedral);
        greatest = std::max(greatest, dihedral);
    }
}

template <std::size_t E, std::size_t T>
bool degenerateSolid(std::span<const Vec3> c, const std::array<Edge, E>& edges,
                     const std::array<Tet, T>& tets, double& volume)
{
    double longest = 0.0;
    const bool edgesBad = degenerateEdges(c, edges, longest);
    volume = signedVolume(c, tets);
    return edgesBad || std::abs(volume) <= kDegenerate * longest * longest * longest;
}

CornerQuality areaQuality(ElementFamily family, std::span<const Vec3> c, const Vec3* planeNormal)
{
    CornerQuality q;
    const Vec3 own = polygonNormal(c);
    double longest = 0.0;
    const bool badEdges = family == ElementFamily::Triangle
                              ? degenerateEdges(c, kTriEdges, longest)
                              : degenerateEdges(c, kQuadEdges, longest);
    Vec3 normal = Vec3::UnitZ();
    bool haveNormal = true;
    if (planeNormal != nullptr) {
        normal = *planeNormal;
    } else if (own.norm() > 0.0) {
        normal = own.normalized();
    } else {
        haveNormal = false;
    }
    // Half the cross product of two edges (triangle) or of the diagonals
    // (quadrilateral), about the normal.
    const double signedArea = 0.5 * (haveNormal ? own.dot(normal) : 0.0);
    const bool degenerate =
        badEdges || !haveNormal || std::abs(signedArea) <= kDegenerate * longest * longest;
    if (degenerate) {
        q.scaledJacobian = signedArea < 0.0 ? -1.0 : 0.0;
    } else {
        q.scaledJacobian = areaJacobian(c, normal, familyNorm(family));
    }
    if (family == ElementFamily::Triangle) {
        q.aspectRatio = triangleAspect(c[0], c[1], c[2]);
    } else {
        q.aspectRatio = degenerate ? kInfinity : quadAspect(c[0], c[1], c[2], c[3]);
    }
    polygonAngles(c, normal, q.minAngle, q.maxAngle);
    return q;
}

double tetAspect(std::span<const Vec3> c)
{
    const Vec3 a = c[1] - c[0];
    const Vec3 b = c[2] - c[0];
    const Vec3 d = c[3] - c[0];
    const double det = a.dot(b.cross(d));
    const Vec3 centre = (a.squaredNorm() * b.cross(d)) + (b.squaredNorm() * d.cross(a)) +
                        (d.squaredNorm() * a.cross(b));
    const double circumradius = centre.norm() / (2.0 * std::abs(det));
    double faces = 0.0;
    for (const Face& f : kTetFaces) {
        faces += 0.5 * faceNormal(c, f).norm();
    }
    const double inradius = std::abs(det) / (2.0 * faces); // 3V / A, V = |det| / 6
    return std::max(1.0, circumradius / (3.0 * inradius));
}

double hexAspect(std::span<const Vec3> c)
{
    const std::array<double, 3> axes = {
        ((c[1] - c[0]) + (c[2] - c[3]) + (c[5] - c[4]) + (c[6] - c[7])).norm(),
        ((c[3] - c[0]) + (c[2] - c[1]) + (c[7] - c[4]) + (c[6] - c[5])).norm(),
        ((c[4] - c[0]) + (c[5] - c[1]) + (c[6] - c[2]) + (c[7] - c[3])).norm()};
    const double most = std::ranges::max(axes);
    const double least = std::ranges::min(axes);
    if (!(most > 0.0) || least <= kDegenerate * most) {
        return kInfinity;
    }
    return most / least;
}

template <std::size_t N>
double meanLength(std::span<const Vec3> c, const std::array<Edge, N>& edges, std::size_t from,
                  std::size_t to)
{
    double sum = 0.0;
    for (std::size_t k = from; k < to; ++k) {
        sum += (at(c, edges.at(k).second) - at(c, edges.at(k).first)).norm();
    }
    return sum / static_cast<double>(to - from);
}

CornerQuality volumeQuality(ElementFamily family, std::span<const Vec3> c)
{
    static const auto kTetPairs = adjacentFaces(kTetFaces);
    static const auto kHexPairs = adjacentFaces(kHexFaces);
    static const auto kWedgePairs = adjacentFaces(kWedgeFaces);
    static const auto kPyramidPairs = adjacentFaces(kPyramidFaces);

    CornerQuality q;
    double volume = 0.0;
    bool degenerate = false;
    const double norm = familyNorm(family);
    switch (family) {
    case ElementFamily::Tetrahedron:
        degenerate = degenerateSolid(c, kTetEdges, kTetTets, volume);
        q.scaledJacobian = volumeJacobian(c, kTetCorners, norm);
        q.aspectRatio = degenerate ? kInfinity : tetAspect(c);
        dihedralAngles(c, kTetFaces, kTetPairs, q.minAngle, q.maxAngle);
        break;
    case ElementFamily::Hexahedron:
        degenerate = degenerateSolid(c, kHexEdges, kHexTets, volume);
        q.scaledJacobian = volumeJacobian(c, kHexCorners, norm);
        q.aspectRatio = degenerate ? kInfinity : hexAspect(c);
        dihedralAngles(c, kHexFaces, kHexPairs, q.minAngle, q.maxAngle);
        break;
    case ElementFamily::Wedge: {
        degenerate = degenerateSolid(c, kWedgeEdges, kWedgeTets, volume);
        q.scaledJacobian = volumeJacobian(c, kWedgeCorners, norm);
        const double triangles = meanLength(c, kWedgeEdges, 0, 6);
        const double heights = meanLength(c, kWedgeEdges, 6, 9);
        q.aspectRatio =
            degenerate
                ? kInfinity
                : std::max({triangleAspect(c[0], c[1], c[2]), triangleAspect(c[3], c[4], c[5]),
                            ratioBothWays(triangles, heights)});
        dihedralAngles(c, kWedgeFaces, kWedgePairs, q.minAngle, q.maxAngle);
        break;
    }
    case ElementFamily::Pyramid: {
        degenerate = degenerateSolid(c, kPyramidEdges, kPyramidTets, volume);
        q.scaledJacobian = volumeJacobian(c, kPyramidCorners, norm);
        const double base = meanLength(c, kPyramidEdges, 0, 4);
        const double sides = meanLength(c, kPyramidEdges, 4, 8);
        q.aspectRatio =
            degenerate ? kInfinity
                       : std::max(quadAspect(c[0], c[1], c[2], c[3]), ratioBothWays(base, sides));
        dihedralAngles(c, kPyramidFaces, kPyramidPairs, q.minAngle, q.maxAngle);
        break;
    }
    default:
        break;
    }
    if (degenerate) {
        q.scaledJacobian = volume < 0.0 ? -1.0 : 0.0;
    }
    return q;
}

} // namespace

CornerQuality cornerQuality(core::ElementFamily family, std::span<const QVec3> corners,
                            const QVec3* planeNormal)
{
    if (family == ElementFamily::Triangle || family == ElementFamily::Quadrilateral) {
        return areaQuality(family, corners, planeNormal);
    }
    return volumeQuality(family, corners);
}

double nodalScaledJacobian(core::ElementType type, std::span<const QVec3> nodes,
                           const QVec3* planeNormal)
{
    const core::ElementTypeInfo& info = core::elementTypeInfo(type);
    const double norm = familyNorm(info.family);
    const auto reference = core::referenceNodeCoordinates(type);
    Vec3 normal = Vec3::UnitZ();
    if (info.dimension == 2) {
        if (planeNormal != nullptr) {
            normal = *planeNormal;
        } else {
            const Vec3 own = polygonNormal(nodes.first(static_cast<std::size_t>(info.vertexCount)));
            if (!(own.norm() > 0.0)) {
                return 0.0;
            }
            normal = own.normalized();
        }
    }
    core::ShapeValues values;
    double least = kInfinity;
    for (const auto& xi : reference) {
        core::evaluateShape(type, xi, values);
        std::array<Vec3, 3> columns = {Vec3::Zero(), Vec3::Zero(), Vec3::Zero()};
        for (int i = 0; i < values.count; ++i) {
            const auto node = static_cast<std::size_t>(i);
            for (int k = 0; k < info.dimension; ++k) {
                columns.at(static_cast<std::size_t>(k)) +=
                    values.dn.at(node).at(static_cast<std::size_t>(k)) * nodes[node];
            }
        }
        double det = 0.0;
        double lengths = 1.0;
        if (info.dimension == 2) {
            det = columns[0].cross(columns[1]).dot(normal);
            lengths = columns[0].norm() * columns[1].norm();
        } else {
            det = columns[0].dot(columns[1].cross(columns[2]));
            lengths = columns[0].norm() * columns[1].norm() * columns[2].norm();
        }
        const double value = lengths > 0.0 ? det / lengths : (det < 0.0 ? -1.0 : 0.0);
        least = std::min(least, value);
    }
    return std::min(1.0, least * norm);
}

void polygonAngles(std::span<const QVec3> corners, const QVec3& normal, double& least,
                   double& greatest)
{
    const int n = static_cast<int>(corners.size());
    // Turning the other way about `normal`: measure about -normal.
    double turning = 0.0;
    for (int k = 1; k + 1 < n; ++k) {
        turning += (at(corners, k) - at(corners, 0))
                       .cross(at(corners, k + 1) - at(corners, 0))
                       .dot(normal);
    }
    const Vec3 axis = turning < 0.0 ? Vec3(-normal) : normal;
    least = kInfinity;
    greatest = -kInfinity;
    for (int k = 0; k < n; ++k) {
        const Vec3& here = at(corners, k);
        const Vec3 u = at(corners, (k + 1) % n) - here;
        const Vec3 v = at(corners, (k + n - 1) % n) - here;
        double angle = std::atan2(u.cross(v).dot(axis), u.dot(v)) * kDegrees;
        if (angle < 0.0) {
            angle += 360.0;
        }
        least = std::min(least, angle);
        greatest = std::max(greatest, angle);
    }
}

} // namespace fem::mesher::detail
