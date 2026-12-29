#pragma once

// Feature 037: closed skins made by hand, and the checks every mesh of
// tetrahedra must pass.

#include <fem/mesher/tetra_mesher.hpp>

#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <map>
#include <numbers>
#include <vector>

namespace fem::mesher::test {

using geom::Vec3;

// Nodes by position, so that patches join.
class SkinBuilder
{
public:
    std::int32_t node(const Vec3& p)
    {
        const std::array<std::int64_t, 3> key{std::llround(p.x() * 1e7), std::llround(p.y() * 1e7),
                                              std::llround(p.z() * 1e7)};
        const auto [at, isNew] =
            m_nodes.try_emplace(key, static_cast<std::int32_t>(skin.nodes.size()));
        if (isNew) {
            skin.nodes.push_back(p);
        }
        return at->second;
    }
    // A patch of n x m cells, u x v pointing outwards.
    void patch(int n, int m, const std::function<Vec3(double, double)>& at, bool quads = false)
    {
        for (int i = 0; i < n; ++i) {
            for (int j = 0; j < m; ++j) {
                const auto corner = [&](int a, int b) {
                    return node(at(static_cast<double>(i + a) / n, static_cast<double>(j + b) / m));
                };
                const std::array<std::int32_t, 4> q{corner(0, 0), corner(1, 0), corner(1, 1),
                                                    corner(0, 1)};
                if (quads) {
                    skin.quads.push_back(q);
                } else if ((i + j) % 2 == 0) {
                    skin.triangles.push_back({q[0], q[1], q[2]});
                    skin.triangles.push_back({q[0], q[2], q[3]});
                } else {
                    skin.triangles.push_back({q[0], q[1], q[3]});
                    skin.triangles.push_back({q[1], q[2], q[3]});
                }
            }
        }
    }
    // The six faces of a box; `inwards` for a void. Bit k of `quads`: face k
    // (-x, +x, -y, +y, -z, +z) in quadrilaterals.
    void box(const Vec3& low, const Vec3& high, const std::array<int, 3>& n, bool inwards = false,
             unsigned quads = 0)
    {
        for (int axis = 0; axis < 3; ++axis) {
            const int u = (axis + 1) % 3;
            const int v = (axis + 2) % 3;
            for (const bool up : {false, true}) {
                const bool turned = up == inwards;
                const int first = turned ? v : u;
                const int second = turned ? u : v;
                patch(
                    n[static_cast<std::size_t>(first)], n[static_cast<std::size_t>(second)],
                    [&](double s, double t) {
                        Vec3 p = up ? high : low;
                        p(first) = low(first) + (s * (high(first) - low(first)));
                        p(second) = low(second) + (t * (high(second) - low(second)));
                        return p;
                    },
                    (quads >> static_cast<unsigned>((2 * axis) + (up ? 1 : 0)) & 1U) != 0);
            }
        }
    }

    TetraInput skin;

private:
    std::map<std::array<std::int64_t, 3>, std::int32_t> m_nodes;
};

// A sphere from the faces of a cube, n x n each.
inline TetraInput sphere(double radius, int n)
{
    SkinBuilder b;
    b.box(Vec3(-1, -1, -1), Vec3(1, 1, 1), {n, n, n});
    for (Vec3& p : b.skin.nodes) {
        const Vec3 q = p.unaryExpr([](double c) { return std::tan(c * std::numbers::pi / 4.0); });
        p = radius * q.normalized();
    }
    b.skin.size = 1.6 * radius / n;
    return b.skin;
}

inline TetraInput torus(double large, double small, int n, int m)
{
    SkinBuilder b;
    b.patch(n, m, [&](double s, double t) {
        const double u = 2.0 * std::numbers::pi * s;
        const double v = 2.0 * std::numbers::pi * t;
        const double r = large + (small * std::cos(v));
        return Vec3(r * std::cos(u), r * std::sin(u), small * std::sin(v));
    });
    b.skin.size = 2.0 * std::numbers::pi * small / m;
    return b.skin;
}

// Turned and moved, so that no face stays exactly flat.
inline TetraInput turned(TetraInput skin, double angle = 0.7)
{
    const Eigen::AngleAxisd turn(angle, Vec3(1.0, 2.0, 3.0).normalized());
    for (Vec3& p : skin.nodes) {
        p = (turn * p) + Vec3(13.1, -7.3, 2.9);
    }
    return skin;
}

struct Checked
{
    bool positive = true;   // every volume
    bool conforming = true; // every face once or twice, the single ones the skin's
    double volume = 0.0;
    double skinVolume = 0.0;
    double minDihedral = 180.0; // degrees, of the tetrahedra
    double poorShare = 0.0;     // of the elements with a scaled Jacobian < 0.2
    double meanQuality = 0.0;
};

inline Checked checked(const TetraInput& skin, const TetraMesh& mesh)
{
    Checked out;
    std::vector<Vec3> x = skin.nodes;
    x.insert(x.end(), mesh.nodes.begin(), mesh.nodes.end());
    const auto at = [&](std::int32_t n) -> const Vec3& { return x[static_cast<std::size_t>(n)]; };
    const Vec3 origin = skin.nodes.front();
    std::map<std::vector<std::int32_t>, int> faces;
    const auto face = [&](std::vector<std::int32_t> f, int by) {
        std::ranges::sort(f);
        faces[f] += by;
    };
    std::size_t poor = 0;
    for (const auto& t : mesh.tets) {
        const Vec3 a = at(t[1]) - at(t[0]);
        const Vec3 b = at(t[2]) - at(t[0]);
        const Vec3 c = at(t[3]) - at(t[0]);
        const double v = a.cross(b).dot(c) / 6.0;
        out.positive = out.positive && v > 0.0;
        out.volume += v;
        for (std::size_t i = 0; i < 4; ++i) {
            face({t[(i + 1) % 4], t[(i + 2) % 4], t[(i + 3) % 4]}, 1);
        }
        double longest = 0.0;
        for (std::size_t i = 0; i < 4; ++i) {
            double product = 1.0;
            for (std::size_t j = 0; j < 4; ++j) {
                if (i == j) {
                    continue;
                }
                product *= (at(t[j]) - at(t[i])).norm();
                // The angle at the edge i-j between its two faces.
                if (j > i) {
                    std::array<std::size_t, 2> rest{};
                    std::size_t k = 0;
                    for (std::size_t m = 0; m < 4; ++m) {
                        if (m != i && m != j) {
                            rest.at(k++) = m;
                        }
                    }
                    const Vec3 e = (at(t[j]) - at(t[i])).normalized();
                    Vec3 p = at(t[rest[0]]) - at(t[i]);
                    Vec3 q = at(t[rest[1]]) - at(t[i]);
                    p -= p.dot(e) * e;
                    q -= q.dot(e) * e;
                    out.minDihedral =
                        std::min(out.minDihedral, std::atan2(p.cross(q).norm(), p.dot(q)) * 180.0 /
                                                      std::numbers::pi);
                }
            }
            longest = std::max(longest, product);
        }
        const double quality = std::numbers::sqrt2 * 6.0 * v / longest;
        out.meanQuality += quality;
        poor += quality < 0.2 ? 1 : 0;
    }
    out.meanQuality /= static_cast<double>(std::max<std::size_t>(1, mesh.tets.size()));
    for (const auto& p : mesh.pyramids) {
        for (std::size_t i = 0; i < 4; ++i) {
            const std::size_t j = (i + 1) % 4;
            face({p[i], p[j], p[4]}, 1);
            // The corner of the base.
            const Vec3 u = at(p[j]) - at(p[i]);
            const Vec3 w = at(p[(i + 3) % 4]) - at(p[i]);
            out.positive = out.positive && u.cross(w).dot(at(p[4]) - at(p[i])) > 0.0;
        }
        face({p[0], p[1], p[2], p[3]}, 1);
        // The same split of the base as the skin below: about its centre.
        const Vec3 centre = 0.25 * (at(p[0]) + at(p[1]) + at(p[2]) + at(p[3]));
        for (std::size_t i = 0; i < 4; ++i) {
            out.volume +=
                (at(p[i]) - centre).cross(at(p[(i + 1) % 4]) - centre).dot(at(p[4]) - centre) / 6.0;
        }
    }
    out.poorShare =
        static_cast<double>(poor) / static_cast<double>(std::max<std::size_t>(1, mesh.tets.size()));
    for (const auto& t : skin.triangles) {
        face({t[0], t[1], t[2]}, 1);
        out.skinVolume += (at(t[0]) - origin).cross(at(t[1]) - origin).dot(at(t[2]) - origin) / 6.0;
    }
    for (const auto& q : skin.quads) {
        face({q[0], q[1], q[2], q[3]}, 1);
        const Vec3 centre = 0.25 * (at(q[0]) + at(q[1]) + at(q[2]) + at(q[3]));
        for (std::size_t i = 0; i < 4; ++i) {
            out.skinVolume +=
                (at(q[i]) - origin).cross(at(q[(i + 1) % 4]) - origin).dot(centre - origin) / 6.0;
        }
    }
    out.conforming =
        std::ranges::all_of(faces, [](const auto& entry) { return entry.second == 2; });
    return out;
}

} // namespace fem::mesher::test
