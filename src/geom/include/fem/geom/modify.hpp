#pragma once

// Feature 017 (design §4.2, §5): the geometry of the drafting edits, as
// pure functions on entities. The commands (modify_commands.cpp) only ask
// for the input and fold the results into one DrawingEdit.

#include <fem/geom/box_tree.hpp>
#include <fem/geom/command_input.hpp>
#include <fem/geom/construction.hpp>
#include <fem/geom/curve.hpp>
#include <fem/geom/drawing.hpp>

#include <tl/expected.hpp>

#include <Eigen/Core>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <numbers>
#include <optional>
#include <span>
#include <utility>
#include <vector>

namespace fem::geom {

// REQ-017-05, 09: x -> s * Q * (x - base) + base + shift, Q orthogonal
// (a rotation about Z, or a reflection in a vertical plane), s > 0.
struct Similarity
{
    Eigen::Matrix3d q = Eigen::Matrix3d::Identity();
    double scale = 1.0;
    Vec3 base = Vec3::Zero();
    Vec3 shift = Vec3::Zero();

    // A turn of `radians` counterclockwise about the vertical axis through
    // `base`.
    [[nodiscard]] static Similarity rotationZ(const Vec3& base, double radians);
    // A scaling by `factor` (> 0) about `base`.
    [[nodiscard]] static Similarity scaling(const Vec3& base, double factor);
    // The reflection in the vertical plane through a and b; std::nullopt
    // when a and b are within `tol` of each other in XY (the line is
    // vertical or has no length).
    [[nodiscard]] static std::optional<Similarity> mirror(const Vec3& a, const Vec3& b, double tol);

    [[nodiscard]] Vec3 apply(const Vec3& x) const;
    [[nodiscard]] bool reflects() const; // det(q) < 0
};

// REQ-017-05, 09 (design §5.1): the image of `entity` under `s`, of the
// same kind, with the id `id` and the same layer and color. Normals turn
// with Q, radii and axes scale with s; after a reflection the arcs swap
// their ends, the bulges change sign and the ellipse parameters are
// negated, so that every point of the curve is the image of a point of the
// original.
[[nodiscard]] Entity transformed(const Entity& entity, const Similarity& s, EntityId id);

// REQ-017-17, 29 (design §5.2): the part of `entity` from the parameter a
// to b of curveOf(entity), as a shape of the same kind: a circle gives an
// arc, a closed polyline an open one starting at a, and a spline an open
// clamped one without its fit points. On a closed entity b < a goes across
// the seam (there, the parameters of a spline piece past the seam are those
// of the curve plus its period). Throws std::invalid_argument for a point,
// for a == b, for b < a on an open entity, or for a or b outside the
// domain.
[[nodiscard]] EntityShape pieceOf(const Entity& entity, double a, double b);

// REQ-017-10 to 13 (design §5.3): the offset of `entity` by `distance`
// toward the point `side`.
//  - A line: the parallel at `distance` in the plane of the line and
//    `side` (OnTheCurve when `side` is on the line).
//  - An arc or a circle: the concentric one, r + distance when `side`
//    (projected on its plane) is outside, r - distance when inside
//    (Vanishes when that is not more than tol; OnTheCurve when `side`
//    projects on the circle).
//  - A polyline: one or more polylines in its plane (the plane of its
//    normal when it has arcs, else the best plane of the vertices or, when
//    they are in line, the plane with `side`; NotPlanar when a vertex is
//    more than tol off it). The side is that of the piece nearest to
//    `side` (OnTheCurve on it). Lines move across, arcs become concentric
//    (an arc that would shrink to nothing goes), the corners are extended
//    to where the neighbours meet or rounded with radius `distance`; the
//    stretches nearer the original than `distance` go, and what is left is
//    chained by the ends (Vanishes when nothing is).
//  - An ellipse, an arc of one or a spline: a spline through points of the
//    exact parallel in its plane (that of the ellipse, or the best plane of
//    the control points, NotPlanar when one is more than tol off it), within
//    1e-6 of the diagonal of the parallel (NFR-017-02), closed when the
//    curve is. Vanishes when the distance reaches the least radius of
//    curvature on that side, or when 2^14 points are not enough.
// ZeroDistance: a distance not more than tol (or not finite). A point has
// no offset (Vanishes).
enum class OffsetError : std::uint8_t { ZeroDistance, Vanishes, NotPlanar, OnTheCurve };
[[nodiscard]] tl::expected<std::vector<EntityShape>, OffsetError>
offsetOf(const Entity& entity, double distance, const Vec3& side, double tol);
// The option Through: the offset toward `through` that passes through it,
// at its distance from the curve: from the line of a line, and in the plane
// of an arc or a circle. OnTheCurve when `through` is on the curve.
[[nodiscard]] tl::expected<std::vector<EntityShape>, OffsetError>
offsetThrough(const Entity& entity, const Vec3& through, double tol);

// REQ-017-14, 15 (design §5.4): the parameter of the point of `curve`
// nearest the line of `ray` (the click), found on the chords of its
// approximation and refined by Newton on the distance to the line; among
// points within `tol` of the least distance, the smallest parameter.
[[nodiscard]] double pickParameter(const Curve& curve, const Ray& ray, double tol);

// REQ-017-14 to 16 (design §5.4): the cutting or boundary edges of a TRIM
// or an EXTEND, with their curves in a box index built once. After each
// edit the entities it changed leave the index and the new ones go to a
// short list beside it; the index is built again when that list passes
// kRebuildAbove.
class EdgeSet
{
public:
    static constexpr std::size_t kRebuildAbove = 1024;

    // Points have no curve and are left out.
    explicit EdgeSet(std::span<const Entity> edges);

    // The edges removed by an edit (by id) and the ones it added.
    void update(std::span<const EntityId> removed, std::span<const Entity> added);

    // The number of edges, and how many wait beside the index.
    [[nodiscard]] std::size_t size() const noexcept;
    [[nodiscard]] std::size_t pending() const noexcept;
    // The box of all the edges; std::nullopt when there is none.
    [[nodiscard]] std::optional<Box> box() const;

    // REQ-017-16: the parameters, on `curve` (the curve of the entity
    // `self`, which never cuts itself), where it meets the edges in 3D
    // within `tol`: each crossing, and both ends of each shared stretch;
    // in order, those within `tol` of each other (as points) merged.
    [[nodiscard]] std::vector<double> cutsOf(EntityId self, const Curve& curve, double tol) const;

private:
    struct Edge
    {
        EntityId id{};
        std::unique_ptr<Curve> curve;
        Box box;
        bool live = true;
    };

    void add(const Entity& entity);
    void rebuild();

    std::vector<Edge> m_edges;
    std::vector<std::size_t> m_indexed; // the edge of each box of the tree
    BoxTree m_tree{std::span<const Box>{}};
    std::vector<std::size_t> m_beside; // edges added since the index was built
};

// REQ-017-14, 17, 18 (design §5.4): TRIM at the parameter `pick` of the
// entity. The cuts next to the pick bound the part taken away (or a cut and
// an end). Open: the parts that stay, one or two (the first keeps the id,
// the second is a new piece); the cuts at its ends do not count. Closed:
// the part from the cut after the pick to the one before it, across the
// seam, which needs two cuts at least.
struct TrimResult
{
    std::vector<EntityShape> kept;
};
enum class TrimError : std::uint8_t { NoCut, OneCutOnClosed, NotExtendable, NoBoundary };
[[nodiscard]] tl::expected<TrimResult, TrimError> trimAt(const Entity& entity, double pick,
                                                         const EdgeSet& edges, double tol);

// REQ-017-15, 16, 18 (design §5.4): EXTEND at the parameter `pick` of the
// entity. The end nearer the pick (along the curve) goes on to the first
// edge it meets in 3D more than `tol` past it: a line straight on, an arc or
// an elliptical arc around the rest of its circle or ellipse, an open
// polyline by its end piece (straight on, or around the rest of its
// circle). The straight way is as long as the diagonal of the box of the
// edges and the entity, past which no edge lies. The entity never limits
// itself. NotExtendable: a point, a spline, a closed entity, or an end piece
// without length; NoBoundary: no edge on the way.
[[nodiscard]] tl::expected<EntityShape, TrimError> extendAt(const Entity& entity, double pick,
                                                            const EdgeSet& edges, double tol);

// REQ-017-14, 15 (design §5.4): the fence of a TRIM or an EXTEND, the
// surface between the click rays a and b: the strip between them in an
// orthographic view (parallel rays), the wedge from the eye in a
// perspective one. The editable entities it crosses (visible and not
// locked, REQ-017-01), in drawing order, each with the parameter of its
// first crossing along the fence (from a to b), as a click there. A curve
// that only touches the surface does not cross it.
[[nodiscard]] std::vector<std::pair<EntityId, double>> fenceCrossings(const Drawing& drawing,
                                                                      const Ray& a, const Ray& b);

// REQ-017-19, 20, 22 (design §5.5): the corner between two entities, each
// a line, an arc or the end piece of an open polyline, picked at the
// parameters `pickA` and `pickB` of curveOf(a) and curveOf(b).
//  - The plane: that of the arcs (their normals parallel, every entity in
//    it within tol), or of the two lines; NotCoplanar otherwise. Two
//    parallel lines are Parallel.
//  - A fillet of radius > tol: the arc of that radius tangent to both,
//    its center where the parallels at the radius meet (lines shifted
//    either way, circles R + r and R - r), the one whose points of contact
//    are nearest the clicks; the arc is the short one between them. Each
//    entity is cut or extended to its point of contact, keeping the side
//    on which it goes on from the arc.
//  - Radius 0 (not more than tol), and the chamfer: the corner is where the
//    two meet, the crossing nearest the clicks; each keeps the side of its
//    click. The chamfer (lines and straight pieces only, NotSupported
//    otherwise) goes from `first` along a to `second` along b (`first`
//    when not given), or from `first` along a at `angle` (radians) from
//    a; no bridge when both ends are at the corner.
//  - TooLarge: nothing would be left of an entity, the chamfer angle and
//    the corner make no triangle, or the curves never meet.
//  - The polyline: only its end piece moves its free end; a middle piece,
//    a closed polyline, or an end piece that would move its inner vertex
//    is NotAdjacent.
//  - Circles, ellipses, splines and points are NotSupported.
// Throws std::invalid_argument for a negative or not finite radius,
// distance or angle.
struct ChamferSize
{
    double first = 0.0;
    // The {} lets designated initializers leave them out (see PolylineEntity).
    // NOLINTBEGIN(readability-redundant-member-init)
    std::optional<double> second{};
    std::optional<double> angle{};
    // NOLINTEND(readability-redundant-member-init)
};
struct Corner
{
    EntityShape a; // the two entities, cut or extended
    EntityShape b;
    std::optional<EntityShape> bridge; // the arc or the chamfer line
};
enum class CornerError : std::uint8_t {
    NotCoplanar,
    Parallel,
    TooLarge,
    NotSupported,
    NotAdjacent
};
[[nodiscard]] tl::expected<Corner, CornerError>
fillet(const Entity& a, double pickA, const Entity& b, double pickB, double radius, double tol);
[[nodiscard]] tl::expected<Corner, CornerError> chamfer(const Entity& a, double pickA,
                                                        const Entity& b, double pickB,
                                                        const ChamferSize& size, double tol);

// REQ-017-19 to 21 (design §5.5): the corner between two pieces of one
// polyline, adjacent (also the last and the first of a closed one;
// NotAdjacent otherwise), in the plane of its normal (NotCoplanar). The
// shared vertex becomes two: the fillet arc goes between them as a piece
// of bulge tan(sweep / 4), the circle that keeps the far ends of both
// pieces, the one nearest the vertex (an arc piece keeps its circle); the
// chamfer (straight pieces only, NotSupported) is a straight piece, its
// first distance along `pieceA`. Pieces in line are Parallel; TooLarge
// when the radius or a distance does not fit on them. Radius 0 or no
// distances leave the polyline as it is; a piece used up goes.
[[nodiscard]] tl::expected<PolylineEntity, CornerError> filletInside(const PolylineEntity& p,
                                                                     std::size_t pieceA,
                                                                     std::size_t pieceB,
                                                                     double radius, double tol);
[[nodiscard]] tl::expected<PolylineEntity, CornerError>
chamferInside(const PolylineEntity& p, std::size_t pieceA, std::size_t pieceB,
              const ChamferSize& size, double tol);
// REQ-017-19, 20, 23: every corner between two straight pieces in the
// plane of the normal (the option Polyline, and the corners of RECTANG);
// pieces in line are left alone. The chamfer's first distance goes along
// the piece before the corner. A corner whose trim passes the end of a
// piece, or meets the trim of the next corner on it, is too short (both
// of them) and stays as it is. `done` counts the corners made.
struct CornersDone
{
    PolylineEntity polyline;
    int done = 0;
    int tooShort = 0;
};
[[nodiscard]] CornersDone filletAll(const PolylineEntity& p, double radius, double tol);
[[nodiscard]] CornersDone chamferAll(const PolylineEntity& p, const ChamferSize& size, double tol);

// REQ-017-24 (design §5.6): the placements of a rectangular array, the
// translations (i dx, j dy, k dz) for i < columns, j < rows, k < levels,
// the columns first; the first is the identity (the original, not
// copied). Throws std::invalid_argument for a count below 1.
struct RectArray
{
    int columns = 1;
    int rows = 1;
    int levels = 1;
    double dx = 0.0;
    double dy = 0.0;
    double dz = 0.0;
};
[[nodiscard]] std::vector<Similarity> placements(const RectArray& a);
// REQ-017-25 (design §5.6): the placements of a polar array, the turns by
// k delta (k < items) about the vertical axis through `center`; delta is
// fillRadians / items for a whole turn (|fillRadians| = 2 pi), else
// fillRadians / (items - 1); negative goes clockwise. Without `rotate`
// each copy is only moved, as `reference` (the center of the box of the
// selection) turns. The first is the identity. Throws
// std::invalid_argument for fewer than 1 item or an angle not finite.
struct PolarArray
{
    Vec3 center = Vec3::Zero();
    int items = 2;
    double fillRadians = 2.0 * std::numbers::pi;
    bool rotate = true;
};
[[nodiscard]] std::vector<Similarity> placements(const PolarArray& a, const Vec3& reference);

// REQ-017-26 (design §5.6): a polyline as lines and arcs, one for each
// piece (also the closing one), in order; the arcs in the plane of its
// normal, counterclockwise about it (a clockwise piece runs from its end).
// Pieces without length are left out.
[[nodiscard]] std::vector<EntityShape> exploded(const PolylineEntity& p);

// REQ-017-27, 28 (design §5.6): the JOIN of the entities `ids` (in the
// order of the selection), within the tolerance of the drawing. The chain
// starts at the first line, arc or open polyline and grows at both ends by
// the first unused one (in that order) with an end on its end, until it
// closes. With arcs the chain is planar: the plane of the first arc, and
// an entity off it is not taken. The shape: collinear lines going one way
// give a line; arcs of one circle going one way an arc, or a circle when
// they close; anything else a polyline (its normal that of the arcs, else
// of the first polyline, else Z), closed when the chain closes. `used`
// starts with the entity that keeps its id; `leftOut` has the others
// (circles, ellipses, splines, points, closed polylines, lines without
// length, the ones not linked or off the plane, ids not in the drawing).
// std::nullopt when no two entities join.
struct Joined
{
    EntityShape shape;
    std::vector<EntityId> used;
    std::vector<EntityId> leftOut;
};
[[nodiscard]] std::optional<Joined> joined(const Drawing& drawing, std::span<const EntityId> ids);

// REQ-017-34 (design §5.7): the grips of an entity, the points that can be
// dragged:
//  - a point: the point; a line: its ends (End 0, 1) and its middle (Mid);
//  - a polyline: its vertices (Vertex i);
//  - a circle: its center and quadrants (Quadrant 0 to 3, on the axes x,
//    y, -x, -y of planeFrame(normal));
//  - an arc: its center and ends (End 0 at the start, 1 at the end);
//  - an ellipse (also an arc of one): its center and the ends of its axes
//    (AxisEnd 0 to 3: +major, +minor, -major, -minor);
//  - a spline: its fit points when it has them, else its control points
//    (a closed one without the `degree` repeated at the end).
struct Grip
{
    enum class Kind : std::uint8_t {
        End,
        Mid,
        Vertex,
        Center,
        Quadrant,
        AxisEnd,
        FitPoint,
        ControlPoint,
        Point
    };
    Kind kind = Kind::End;
    std::size_t index = 0; // which end, vertex, quadrant, axis end or spline point
    Vec3 point = Vec3::Zero();
};
[[nodiscard]] std::vector<Grip> gripsOf(const Entity& entity);
// REQ-017-34 (design §5.7): the entity with `grip` stretched to `to`:
//  - a point, a line end, a polyline vertex (the bulges stay): the point
//    moves (Coincident when it falls on a neighbour); the middle of a line
//    and every center: the entity moves;
//  - an arc end: the arc through the new end (projected on its plane), the
//    old middle and the other end, keeping its normal;
//  - a circle quadrant: the radius is the distance to the center in its
//    plane;
//  - an ellipse axis end: that axis takes the distance to the center in
//    its plane (the major one also the direction); when the minor one
//    would be the longer, the axes swap (the parameters shift by -pi / 2,
//    so that an arc of one keeps its parameters on the stretched axes);
//  - a spline fit point: the spline through the fit points again
//    (splineThroughPoints); a control point: only that point (on a closed
//    spline also its repeat at the end).
// ZeroLength for a radius or an axis at or below tol; the errors of the
// constructions otherwise. Throws std::invalid_argument for a grip that the
// entity does not have.
[[nodiscard]] Constructed<EntityShape> stretchGrip(const Entity& entity, const Grip& grip,
                                                   const Vec3& to, double tol);

} // namespace fem::geom
