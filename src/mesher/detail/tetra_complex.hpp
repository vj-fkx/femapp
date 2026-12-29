#pragma once

// Feature 037 (design §3, ADR 0035): a set of tetrahedra with their
// neighbours, and the operations that change it: a point inserted in its
// Delaunay cavity, and any group of tetrahedra replaced by another with the
// same outside. Every tetrahedron keeps an exactly positive volume.

#include "detail/predicates.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <span>
#include <stop_token>
#include <vector>

namespace fem::mesher::detail {

// The nodes of face i of a tetrahedron, the one opposite node i, in the order
// in which orient3d(face, node i) > 0.
inline constexpr std::array<std::array<int, 3>, 4> kTetraFace = {
    {{1, 3, 2}, {0, 2, 3}, {0, 3, 1}, {0, 1, 2}}};

using TetraNodes = std::array<std::int32_t, 4>;

struct Tetra
{
    TetraNodes v{-1, -1, -1, -1}; // orient3d(v) > 0; v[0] < 0: free
    // Across face i: 4 * tetrahedron + its face; -1: nothing there.
    std::array<std::int32_t, 4> n{-1, -1, -1, -1};
    std::uint8_t fixed = 0; // bit i: face i belongs to the border
};

// The tetrahedra around the edge a-b in order: tets[i] has the nodes link[i]
// and link[i + 1], and (a, b, link[i], link[i + 1]) is positive. Closed: the
// last link is the first again (not repeated).
struct EdgeRing
{
    std::vector<std::int32_t> tets;
    std::vector<std::int32_t> link;
    bool closed = false;
};

// 1 for the regular tetrahedron, 0 for a flat one, < 0 for an inverted one:
// the scaled Jacobian of 023.
[[nodiscard]] double tetraQuality(const Vec3& a, const Vec3& b, const Vec3& c,
                                  const Vec3& d) noexcept;

// The triangulation of the closed polygon 0 .. n - 1 whose worst triangle has
// the largest worth(i, j, k), i < j < k; the triangles in `out`. Returns that
// worst worth.
double triangulateLoop(int n, const std::function<double(int, int, int)>& worth,
                       std::vector<std::array<int, 3>>& out);

class TetraComplex
{
public:
    std::vector<Vec3> points;

    [[nodiscard]] const std::vector<Tetra>& tets() const noexcept { return m_tets; }
    [[nodiscard]] const Tetra& tet(std::int32_t t) const
    {
        return m_tets[static_cast<std::size_t>(t)];
    }
    [[nodiscard]] bool alive(std::int32_t t) const { return tet(t).v[0] >= 0; }
    [[nodiscard]] std::size_t count() const noexcept { return m_count; }
    // A tetrahedron of the node (-1: none).
    [[nodiscard]] std::int32_t tetOf(std::int32_t node) const;

    [[nodiscard]] double volume6(const TetraNodes& v) const;
    [[nodiscard]] bool positive(const TetraNodes& v) const { return volume6(v) > 0.0; }

    // The Delaunay triangulation of `points` and of four far points after
    // them. False: two points are the same, or it was stopped.
    [[nodiscard]] bool triangulate(const std::stop_token& stop = {});

    // The tetrahedra with the node; the ring of an edge; one with an edge or a
    // face (-1: none; for a face, 4 * tetrahedron + face).
    void star(std::int32_t node, std::vector<std::int32_t>& out) const;
    [[nodiscard]] std::int32_t findEdge(std::int32_t a, std::int32_t b) const;
    [[nodiscard]] std::int32_t findFace(std::int32_t a, std::int32_t b, std::int32_t c) const;
    void ring(std::int32_t t, std::int32_t a, std::int32_t b, EdgeRing& out) const;

    // Marks a face (code) from both sides.
    void fix(std::int32_t face);

    // Takes the tetrahedra `old` away and puts `made` in their place. The faces
    // of `made` that match nothing become the border. The new ones come in
    // made(). The volumes are the caller's to check. The border faces of
    // `old` at the node `released` are forgotten: they come inside.
    void replace(std::span<const std::int32_t> old, std::span<const TetraNodes> made,
                 std::int32_t released = -1);
    [[nodiscard]] const std::vector<std::int32_t>& made() const noexcept { return m_made; }

    // Keeps only the tetrahedra t with keep[t].
    void keepOnly(const std::vector<std::uint8_t>& keep);

    // The tetrahedron with p, walking from `from` through faces that are not
    // the border; -1: the border is in the way.
    [[nodiscard]] std::int32_t locate(const Vec3& p, std::int32_t from) const;

    // The cavity of p: the tetrahedra whose spheres have it, reached without
    // crossing the border, cut back until all its faces see p. False: none.
    [[nodiscard]] bool findCavity(const Vec3& p, std::int32_t at);
    [[nodiscard]] const std::vector<std::int32_t>& cavity() const noexcept { return m_cavity; }
    // The nodes of the cavity and the faces of its outside, seen from p.
    [[nodiscard]] const std::vector<std::array<std::int32_t, 3>>& shell() const noexcept
    {
        return m_shell;
    }
    // Which of shell() are of the border.
    [[nodiscard]] const std::vector<std::uint8_t>& shellFixed() const noexcept
    {
        return m_shellFixed;
    }
    // Puts the node (already in `points`) in the cavity found.
    void fillCavity(std::int32_t node);

    // Takes the edge a-b of a closed ring away: the ring's outside is filled by
    // the triangulation of its link with the best worst tetrahedron. Only when
    // that is better than `atLeast` and all the volumes are positive; not when
    // a face of the ring is of the border.
    bool removeEdge(const EdgeRing& ring, std::int32_t a, std::int32_t b, double atLeast);
    // The two tetrahedra at a face (code) become three around a new edge, on
    // the same terms.
    bool openFace(std::int32_t face, double atLeast);

private:
    [[nodiscard]] std::int32_t rotated(std::int32_t t, std::int32_t a, std::int32_t b,
                                       std::int32_t out) const;
    std::int32_t newTet(const TetraNodes& v);
    void collectShell();

    std::vector<Tetra> m_tets;
    std::vector<std::int32_t> m_free;
    std::vector<std::int32_t> m_tetOf; // per node
    std::size_t m_count = 0;

    // Scratch.
    std::vector<std::int32_t> m_made;
    std::vector<std::int32_t> m_cavity;
    std::vector<std::array<std::int32_t, 3>> m_shell;
    std::vector<std::uint8_t> m_shellFixed;
    std::vector<TetraNodes> m_fill;
    mutable std::vector<std::uint32_t> m_mark; // per tetrahedron
    mutable std::uint32_t m_stamp = 0;
    std::vector<std::uint32_t> m_nodeMark;
    std::uint32_t m_nodeStamp = 0;
    struct Open
    {
        std::array<std::int32_t, 3> key{};
        std::int32_t code = -1;
        std::uint32_t stamp = 0;
        bool fixed = false;
        bool used = false;
    };
    std::vector<Open> m_open; // a hash table of faces
    std::uint32_t m_openStamp = 0;

    std::uint32_t nextStamp() const;
};

} // namespace fem::mesher::detail
