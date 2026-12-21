#include "detail/sweep_check.hpp"

#include <fem/geom/box_tree.hpp>
#include <fem/geom/curve.hpp>
#include <fem/geom/curve_algorithms.hpp>
#include <fem/geom/plane_frame.hpp>
#include <fem/geom/region.hpp>
#include <fem/geom/sweep.hpp>

#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <numbers>
#include <optional>
#include <span>
#include <stop_token>
#include <thread>
#include <tuple>
#include <utility>
#include <variant>
#include <vector>

// Feature 026 (design §5.7; REQ-026-15, 16): the contacts that a conforming
// mesh cannot have, and what the mesh does not tie.

namespace fem::mesher::detail {

namespace {

using geom::Vec3;

constexpr std::size_t kBlock = 256; // points or entities a thread takes at a time

std::vector<geom::Box> boxesOf(std::span<const SweepVolume> volumes)
{
    std::vector<geom::Box> boxes;
    boxes.reserve(volumes.size());
    for (const SweepVolume& v : volumes) {
        boxes.push_back(v.box());
    }
    return boxes;
}

double diagonalOf(const SweepVolume& volume)
{
    return (volume.box().max - volume.box().min).norm();
}

std::size_t threadCount(int threads)
{
    return threads > 0 ? static_cast<std::size_t>(threads)
                       : std::max<std::size_t>(1, std::thread::hardware_concurrency());
}

// work(thread, from, to) for the blocks of 0 .. count, each thread taking the
// next one free; none is started after `stop`.
template <typename Work>
void forBlocks(std::size_t count, std::size_t threads, const std::stop_token& stop,
               const Work& work)
{
    std::atomic<std::size_t> next{0};
    const std::size_t blocks = (count + kBlock - 1) / kBlock;
    const auto run = [&](std::size_t thread) {
        for (std::size_t b = next++; b < blocks && !stop.stop_requested(); b = next++) {
            work(thread, b * kBlock, std::min(count, (b + 1) * kBlock));
        }
    };
    if (threads <= 1 || blocks <= 1) {
        run(0);
        return;
    }
    std::vector<std::jthread> workers;
    workers.reserve(std::min(threads, blocks));
    for (std::size_t t = 0; t < std::min(threads, blocks); ++t) {
        workers.emplace_back(run, t);
    }
}

// The point of `face` of `volume` at `reach` from its point p, in the
// direction `angle` along the face; none past its border.
std::optional<Vec3> beside(const SweepVolume& volume, const FaceId& face, const Vec3& p,
                           double angle, double reach)
{
    const geom::SweepShape& shape = volume.shape();
    const double u = reach * std::cos(angle);
    const double v = reach * std::sin(angle);
    if (face.kind != FaceId::Kind::Wall) {
        geom::PlaneFrame frame = geom::planeFrame(shape.section.normal);
        if (face.kind == FaceId::Kind::End && shape.kind == geom::SweepKind::Revolution) {
            const Eigen::AngleAxisd turn(shape.angle, shape.axisDirection);
            frame.x = turn * frame.x;
            frame.y = turn * frame.y;
        }
        const Vec3 q = p + u * frame.x + v * frame.y;
        return volume.onFace(face, q) ? std::optional(q) : std::nullopt;
    }
    const SweepVolume::Pulled at = volume.pullBack(p);
    double height = shape.vector.norm();
    if (shape.kind == geom::SweepKind::Revolution) {
        height = shape.angle * (at.point - shape.axisPoint).cross(shape.axisDirection).norm();
    }
    const double length = volume.edgeLength(face.loop, face.edge);
    if (!(height > 0.0) || !(length > 0.0)) {
        return std::nullopt;
    }
    const double s = volume.nearestOnEdge(face.loop, face.edge, at.point).fraction + (u / length);
    const double f = at.fraction + (v / height);
    if (s < 0.0 || s > 1.0 || f < 0.0 || f > 1.0) {
        return std::nullopt;
    }
    return geom::sweepPoint(shape, volume.edgePoint(face.loop, face.edge, s), f);
}

// p, on the surfaces of both, is in a contact with area: of eight points of
// `mine` about it, two neighbours are on `other` as well. A line of contact,
// as of a cylinder lying on a plane, has none or opposite ones.
bool touchWithArea(const SweepVolume& mine, const SweepVolume& other, const Vec3& p)
{
    const double reach = 1e-3 * std::min(diagonalOf(mine), diagonalOf(other));
    return std::ranges::any_of(mine.faces(), [&](const FaceId& face) {
        if (!mine.onFace(face, p)) {
            return false;
        }
        std::array<bool, 8> on{};
        for (std::size_t k = 0; k < on.size(); ++k) {
            const double angle = 0.3 + (static_cast<double>(k) * std::numbers::pi / 4.0);
            const std::optional<Vec3> q = beside(mine, face, p, angle, reach);
            on[k] = q && other.place(*q) == PointPlace::On;
        }
        for (std::size_t k = 0; k < on.size(); ++k) {
            if (on[k] && on[(k + 1) % on.size()]) {
                return true;
            }
        }
        return false;
    });
}

// --- REQ-026-16 --------------------------------------------------------------

// A curve, or the inside of a region, is searched by halves: a part goes when
// the volume is farther from its middle than its radius. What is left at the
// size of kFine of the volume is settled by walking down the distance from
// the nearest parts.
constexpr double kFine = 1e-3;
constexpr std::size_t kMostParts = 2048;
constexpr std::size_t kWalks = 8;

template <typename Part>
void keepNearest(std::vector<Part>& parts, std::size_t count)
{
    if (parts.size() > count) {
        std::ranges::stable_sort(parts, {}, &Part::clearance);
        parts.resize(count);
    }
}

struct CurvePart
{
    double a = 0.0;
    double b = 0.0;
    double clearance = 0.0;
};

// From `part`, over the whole curve.
bool walkTouches(const geom::Curve& curve, const CurvePart& part, const SweepVolume& volume)
{
    const geom::Interval d = curve.domain();
    double t = 0.5 * (part.a + part.b);
    double best = part.clearance;
    double step = 0.5 * (part.b - part.a);
    for (int halvings = 0; halvings < 50 && best > 0.0; ++halvings, step *= 0.5) {
        for (const double sense : {-step, step}) {
            const double there = std::clamp(t + sense, d.t0, d.t1);
            const double clearance = volume.clearance(curve.point(there));
            if (clearance < best) {
                best = clearance;
                t = there;
                break;
            }
        }
    }
    return best == 0.0;
}

// `cuts`: parameters between which the curve turns by little, its ends and
// vertices among them.
bool curveTouches(const geom::Curve& curve, const std::vector<double>& cuts,
                  const SweepVolume& volume)
{
    if (std::ranges::any_of(
            cuts, [&](double t) { return volume.place(curve.point(t)) != PointPlace::Outside; })) {
        return true;
    }
    const double fine = kFine * diagonalOf(volume);
    std::vector<CurvePart> parts;
    for (std::size_t k = 0; k + 1 < cuts.size(); ++k) {
        parts.push_back({.a = cuts[k], .b = cuts[k + 1]});
    }
    std::vector<CurvePart> left; // too small to halve
    std::vector<CurvePart> next;
    while (!parts.empty()) {
        next.clear();
        for (CurvePart& part : parts) {
            const double middle = 0.5 * (part.a + part.b);
            const Vec3 p = curve.point(middle);
            part.clearance = volume.clearance(p);
            if (part.clearance == 0.0) {
                return true;
            }
            // The ends are the farthest points of the part, or nearly.
            const double radius =
                1.1 * std::max((curve.point(part.a) - p).norm(), (curve.point(part.b) - p).norm());
            if (part.clearance > radius + volume.tolerance()) {
                continue;
            }
            if (radius <= fine) {
                left.push_back(part);
                continue;
            }
            next.push_back({.a = part.a, .b = middle, .clearance = part.clearance});
            next.push_back({.a = middle, .b = part.b, .clearance = part.clearance});
        }
        keepNearest(next, kMostParts);
        std::swap(parts, next);
    }
    keepNearest(left, kWalks);
    return std::ranges::any_of(
        left, [&](const CurvePart& part) { return walkTouches(curve, part, volume); });
}

using Triangle = std::array<Vec3, 3>;

struct FlatPart
{
    Triangle corners{};
    double clearance = 0.0;
};

Vec3 middleOf(const Triangle& t)
{
    return (t[0] + t[1] + t[2]) / 3.0;
}

bool holds(const Triangle& t, const Vec3& p)
{
    const Vec3 normal = (t[1] - t[0]).cross(t[2] - t[0]);
    for (std::size_t k = 0; k < 3; ++k) {
        if ((t[(k + 1) % 3] - t[k]).cross(p - t[k]).dot(normal) < 0.0) {
            return false;
        }
    }
    return true;
}

// The two halves of `part`, cut across its longest side.
std::array<FlatPart, 2> halved(const FlatPart& part)
{
    const Triangle& t = part.corners;
    std::size_t longest = 0;
    for (std::size_t k = 1; k < 3; ++k) {
        if ((t[(k + 1) % 3] - t[k]).squaredNorm() >
            (t[(longest + 1) % 3] - t[longest]).squaredNorm()) {
            longest = k;
        }
    }
    const Vec3 middle = 0.5 * (t[longest] + t[(longest + 1) % 3]);
    std::array<FlatPart, 2> out{part, part};
    out[0].corners[longest] = middle;
    out[1].corners[(longest + 1) % 3] = middle;
    return out;
}

// The inside of a region, by its triangles; the border is looked at apart.
bool insideTouches(const geom::PlaneFrame& frame, const std::vector<Triangle>& triangles,
                   const SweepVolume& volume)
{
    const double fine = 10.0 * kFine * diagonalOf(volume);
    std::vector<FlatPart> parts;
    parts.reserve(triangles.size());
    for (const Triangle& t : triangles) {
        parts.push_back({.corners = t});
    }
    std::vector<FlatPart> left;
    std::vector<FlatPart> next;
    while (!parts.empty()) {
        next.clear();
        for (FlatPart& part : parts) {
            const Vec3 p = middleOf(part.corners);
            part.clearance = volume.clearance(p);
            if (part.clearance == 0.0) {
                return true;
            }
            double radius = 0.0;
            for (const Vec3& corner : part.corners) {
                radius = std::max(radius, (corner - p).norm());
            }
            if (part.clearance > radius + volume.tolerance()) {
                continue;
            }
            if (radius <= fine) {
                left.push_back(part);
                continue;
            }
            for (const FlatPart& half : halved(part)) {
                next.push_back(half);
            }
        }
        keepNearest(next, kMostParts);
        std::swap(parts, next);
    }
    keepNearest(left, kWalks);
    return std::ranges::any_of(left, [&](const FlatPart& part) {
        Vec3 p = middleOf(part.corners);
        double best = part.clearance;
        double step = fine;
        for (int tries = 0; tries < 300 && best > 0.0 && step > 1e-15 * fine; ++tries) {
            bool moved = false;
            for (const Vec3& way : {frame.x, frame.y, Vec3(-frame.x), Vec3(-frame.y)}) {
                const Vec3 q = p + step * way;
                const double clearance = volume.clearance(q);
                if (clearance < best) {
                    best = clearance;
                    p = q;
                    moved = true;
                    break;
                }
            }
            if (!moved) {
                step *= 0.5;
            }
        }
        // The walk may have left the region.
        return best == 0.0 &&
               std::ranges::any_of(triangles, [&](const Triangle& t) { return holds(t, p); });
    });
}

// The sag of the chords that start the search in a box.
double startSag(const geom::Box& box)
{
    return std::max(1e-2 * (box.max - box.min).norm(), 1e-300);
}

bool curveTouchesAny(const geom::Curve& curve, const geom::BoxTree& tree,
                     std::span<const SweepVolume> volumes, std::vector<std::int32_t>& found)
{
    const geom::Box box = curve.box();
    tree.query(box, found);
    if (found.empty()) {
        return false;
    }
    const std::vector<double> cuts = geom::tessellate(curve, startSag(box));
    return std::ranges::any_of(found, [&](std::int32_t v) {
        return curveTouches(curve, cuts, volumes[static_cast<std::size_t>(v)]);
    });
}

bool regionTouchesAny(const geom::RegionEntity& region, const geom::BoxTree& tree,
                      std::span<const SweepVolume> volumes, std::vector<std::int32_t>& found)
{
    std::optional<geom::Box> box;
    for (const std::unique_ptr<geom::Curve>& curve : geom::regionCurves(region)) {
        if (curveTouchesAny(*curve, tree, volumes, found)) {
            return true;
        }
        const geom::Box b = curve->box();
        box = box ? geom::Box{.min = box->min.cwiseMin(b.min), .max = box->max.cwiseMax(b.max)} : b;
    }
    if (!box) {
        return false;
    }
    tree.query(*box, found);
    if (found.empty()) {
        return false;
    }
    const std::vector<Triangle> triangles = geom::regionTriangles(region, startSag(*box));
    const geom::PlaneFrame frame = geom::planeFrame(region.normal);
    return std::ranges::any_of(found, [&](std::int32_t v) {
        return insideTouches(frame, triangles, volumes[static_cast<std::size_t>(v)]);
    });
}

bool touchesAny(const geom::Entity& entity, const geom::BoxTree& tree,
                std::span<const SweepVolume> volumes, double tolerance,
                std::vector<std::int32_t>& found)
{
    if (const auto* point = std::get_if<geom::PointEntity>(&entity.shape)) {
        tree.near(point->position, tolerance, found);
        return std::ranges::any_of(found, [&](std::int32_t v) {
            return volumes[static_cast<std::size_t>(v)].place(point->position) !=
                   PointPlace::Outside;
        });
    }
    if (const auto* region = std::get_if<geom::RegionEntity>(&entity.shape)) {
        return regionTouchesAny(*region, tree, volumes, found);
    }
    if (geom::isLeftOutByCuts(entity)) {
        return false;
    }
    const std::unique_ptr<geom::Curve> curve = geom::curveOf(entity);
    return curve != nullptr && curveTouchesAny(*curve, tree, volumes, found);
}

} // namespace

std::vector<SweepConflict> checkSweeps(std::span<const SweepVolume> volumes,
                                       std::span<const geom::EntityId> ids,
                                       std::span<const SurfaceProbe> probes,
                                       std::span<const Vec3> inside, int threads,
                                       const std::stop_token& stop)
{
    struct Found
    {
        std::size_t first = 0;
        std::size_t second = 0;
        SweepConflict::Kind kind = SweepConflict::Kind::Overlap;
        std::size_t index = 0; // of the point: the inside ones after the probes
        Vec3 at = Vec3::Zero();
    };
    const std::vector<geom::Box> boxes = boxesOf(volumes);
    const geom::BoxTree tree(boxes);
    const std::size_t workers = threadCount(threads);
    std::vector<std::vector<Found>> of(workers);
    forBlocks(probes.size() + inside.size(), workers, stop,
              [&](std::size_t thread, std::size_t from, std::size_t to) {
                  std::vector<std::int32_t> around;
                  for (std::size_t k = from; k < to; ++k) {
                      const bool probe = k < probes.size();
                      const std::size_t item = probe ? probes[k].item : k - probes.size();
                      const Vec3& p = probe ? probes[k].point : inside[item];
                      tree.near(p, 0.0, around);
                      for (const std::int32_t n : around) {
                          const auto other = static_cast<std::size_t>(n);
                          if (other == item) {
                              continue;
                          }
                          const PointPlace place = volumes[other].place(p);
                          // A surface through the inside of an item is an
                          // overlap too.
                          const bool contact = probe && place == PointPlace::On;
                          if (place == PointPlace::Outside ||
                              (contact && !touchWithArea(volumes[item], volumes[other], p))) {
                              continue;
                          }
                          of[thread].push_back({.first = std::min(item, other),
                                                .second = std::max(item, other),
                                                .kind = contact
                                                            ? SweepConflict::Kind::PartialContact
                                                            : SweepConflict::Kind::Overlap,
                                                .index = k,
                                                .at = p});
                      }
                  }
              });
    std::vector<SweepConflict> out;
    if (stop.stop_requested()) {
        return out;
    }
    std::vector<Found> all;
    for (const std::vector<Found>& found : of) {
        all.insert(all.end(), found.begin(), found.end());
    }
    std::ranges::sort(
        all, {}, [](const Found& f) { return std::tuple(f.first, f.second, f.kind, f.index); });
    for (std::size_t k = 0; k < all.size(); ++k) {
        const Found& f = all[k];
        if (k == 0 || f.first != all[k - 1].first || f.second != all[k - 1].second) {
            out.push_back(
                {.kind = f.kind, .first = ids[f.first], .second = ids[f.second], .at = f.at});
        }
    }
    return out;
}

std::vector<geom::EntityId> touchingSweeps(const geom::Drawing& drawing,
                                           std::span<const geom::EntityId> others,
                                           std::span<const SweepVolume> volumes, double tolerance)
{
    std::vector<geom::EntityId> out;
    if (volumes.empty() || others.empty()) {
        return out;
    }
    const std::vector<geom::Box> boxes = boxesOf(volumes);
    const geom::BoxTree tree(boxes);
    std::vector<char> touches(others.size(), 0); // not bool: written from many threads
    forBlocks(others.size(), threadCount(0), {},
              [&](std::size_t /*thread*/, std::size_t from, std::size_t to) {
                  std::vector<std::int32_t> found;
                  for (std::size_t k = from; k < to; ++k) {
                      const geom::Entity* entity = drawing.find(others[k]);
                      touches[k] =
                          entity != nullptr && touchesAny(*entity, tree, volumes, tolerance, found)
                              ? 1
                              : 0;
                  }
              });
    for (std::size_t k = 0; k < others.size(); ++k) {
        if (touches[k] != 0) {
            out.push_back(others[k]);
        }
    }
    return out;
}

} // namespace fem::mesher::detail
