// NFR-027-01: the surface mesher on one curved (B-spline-like) face of about
// one million Tri3, the same face in Quad4, and 1000 linked faces of about
// one million Tri3 in all. Release, the best of three. Run by hand.
// NFR-028-04: with "--order quadratic", the mesh of each case is also
// elevated (Tri6, Quad8) and the elevation's share of the surface mesher's
// time is printed (limit 20%). NFR-029-03: with "--curved", surfaces of
// curved geometry (a cylinder in Quad4, a sphere in Tri3, about one million
// elements each) are meshed by MESH linear and quadratic (the elevation and
// the curving onto the geometry); the curving adds at most 40% of the linear
// time or 0.6 s per million elements, whichever is larger. The elevation and
// the curving alone are printed too (on a copy of the linear mesh).

#include "../unit/mesher/surface_test_shapes.hpp"
#include "detail/curving_fix.hpp"
#include "detail/order_elevator.hpp"

#include <fem/core/element_type.hpp>
#include <fem/core/mesh_builder.hpp>
#include <fem/geom/drawing.hpp>
#include <fem/geom/solid.hpp>
#include <fem/geom/surface.hpp>
#include <fem/mesher/drawing_mesher.hpp>
#include <fem/mesher/surface_mesher.hpp>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <exception>
#include <functional>
#include <limits>
#include <memory>
#include <optional>
#include <utility>
#include <vector>

namespace {

using fem::geom::FaceEdgeUse;
using fem::geom::FaceSurface;
using fem::geom::Interval;
using fem::geom::RegionElement;
using fem::geom::ShellTopology;
using fem::geom::SurfacePoint;
using fem::geom::TopoEdge;
using fem::geom::TopoFace;
using fem::geom::Vec2;
using fem::geom::Vec3;

constexpr double kSide = 10.0;
// NFR-029-03: about one million elements each.
constexpr double kCylinderSize = 0.0045;
constexpr double kSphereSize = 0.0076;

// z = a sin(bu) cos(cv) over (u, v): smooth and curved, with exact
// derivatives, like a B-spline patch.
class Wave final : public FaceSurface
{
public:
    explicit Wave(std::array<double, 4> domain)
        : m_domain(domain)
    {}

    [[nodiscard]] SurfacePoint at(const Vec2& uv) const override
    {
        const double u = uv.x();
        const double v = uv.y();
        const double su = std::sin(kB * u);
        const double cu = std::cos(kB * u);
        const double sv = std::sin(kC * v);
        const double cv = std::cos(kC * v);
        SurfacePoint p;
        p.point = Vec3(u, v, kA * su * cv);
        p.du = Vec3(1.0, 0.0, kA * kB * cu * cv);
        p.dv = Vec3(0.0, 1.0, -kA * kC * su * sv);
        p.duu = Vec3(0.0, 0.0, -kA * kB * kB * su * cv);
        p.duv = Vec3(0.0, 0.0, -kA * kB * kC * cu * sv);
        p.dvv = Vec3(0.0, 0.0, -kA * kC * kC * su * cv);
        return p;
    }

    [[nodiscard]] Vec3 point(const Vec2& uv) const override
    {
        return {uv.x(), uv.y(), kA * std::sin(kB * uv.x()) * std::cos(kC * uv.y())};
    }

    [[nodiscard]] std::optional<Vec2> project(const Vec3& p, const Vec2* hint) const override
    {
        Vec2 uv = hint != nullptr ? *hint : Vec2(p.x(), p.y());
        for (int i = 0; i < 30; ++i) {
            const SurfacePoint sp = at(uv);
            Eigen::Matrix<double, 3, 2> j;
            j.col(0) = sp.du;
            j.col(1) = sp.dv;
            const Vec2 step = (j.transpose() * j).ldlt().solve(j.transpose() * (p - sp.point));
            uv += step;
            if (step.norm() < 1e-14) {
                break;
            }
        }
        return uv;
    }

    [[nodiscard]] std::array<double, 4> domain() const override { return m_domain; }
    [[nodiscard]] std::array<std::optional<double>, 2> period() const override { return {}; }

    static Vec3 eval(double u, double v)
    {
        return {u, v, kA * std::sin(kB * u) * std::cos(kC * v)};
    }

private:
    static constexpr double kA = 0.3;
    static constexpr double kB = 0.6;
    static constexpr double kC = 0.5;
    std::array<double, 4> m_domain;
};

// The tile [u0, u1] x [v0, v1] of the wave as a one-face shell; the edges
// are iso-curves, so that neighbouring tiles share them.
ShellTopology tile(double u0, double u1, double v0, double v1)
{
    using surface_test::FnCurve;
    using surface_test::FnPcurve;
    ShellTopology shell;
    const auto edge = [&](std::function<Vec3(double)> f, double t0, double t1) {
        TopoEdge e;
        e.curve = std::make_shared<FnCurve>(std::move(f), Interval{.t0 = t0, .t1 = t1});
        e.first = t0;
        e.last = t1;
        e.faces = {0};
        shell.edges.push_back(std::move(e));
    };
    edge([v0](double t) { return Wave::eval(t, v0); }, u0, u1);
    edge([u1](double t) { return Wave::eval(u1, t); }, v0, v1);
    edge([v1](double t) { return Wave::eval(t, v1); }, u0, u1);
    edge([u0](double t) { return Wave::eval(u0, t); }, v0, v1);
    TopoFace face;
    face.surface = std::make_shared<Wave>(std::array<double, 4>{u0, u1, v0, v1});
    const auto use = [](int e, bool reversed, std::function<Vec2(double)> f) {
        return FaceEdgeUse{
            .edge = e, .reversed = reversed, .pcurve = std::make_shared<FnPcurve>(std::move(f))};
    };
    face.loops.push_back({use(0, false, [v0](double t) { return Vec2(t, v0); }),
                          use(1, false, [u1](double t) { return Vec2(u1, t); }),
                          use(2, true, [v1](double t) { return Vec2(t, v1); }),
                          use(3, true, [u0](double t) { return Vec2(u0, t); })});
    shell.faces.push_back(std::move(face));
    return shell;
}

struct Run
{
    double seconds = 0.0;
    std::size_t elements = 0;
    std::size_t nodes = 0;
    double minAngle = 180.0; // degrees, the least of the items
    double elevation = -1.0; // NFR-028-04: seconds; negative when not measured
    std::size_t midNodes = 0;
};

// The surface mesh as a core::Mesh, with the map of its nodes and elements
// (the item of each), as meshDrawing has them.
std::pair<fem::core::Mesh, fem::mesher::LineMeshMap>
asMesh(const fem::mesher::SurfaceMesh& surfaces, const std::vector<fem::mesher::SurfaceItem>& items)
{
    fem::core::MeshBuilder builder;
    builder.reserveNodes(surfaces.nodes.size());
    for (std::size_t n = 0; n < surfaces.nodes.size(); ++n) {
        (void)builder.addNode(static_cast<fem::core::ExternalId>(n + 1), surfaces.nodes[n]);
    }
    fem::mesher::LineMeshMap map;
    map.nodes.resize(surfaces.nodes.size());
    map.elements.resize(surfaces.types.size());
    std::vector<fem::core::ExternalId> ids;
    for (std::size_t i = 0; i + 1 < surfaces.firstElement.size(); ++i) {
        for (auto e = static_cast<std::size_t>(surfaces.firstElement[i]);
             e < static_cast<std::size_t>(surfaces.firstElement[i + 1]); ++e) {
            ids.clear();
            for (std::size_t k = surfaces.offsets[e]; k < surfaces.offsets[e + 1]; ++k) {
                const auto n = static_cast<std::size_t>(surfaces.connectivity[k]);
                ids.push_back(static_cast<fem::core::ExternalId>(n + 1));
                auto& entities = map.nodes[n].entities;
                if (std::ranges::find(entities, items[i].id) == entities.end()) {
                    entities.push_back(items[i].id);
                }
            }
            map.elements[e].entity = items[i].id;
            (void)builder.addElement(surfaces.types[e], static_cast<fem::core::ExternalId>(e + 1),
                                     ids);
        }
    }
    auto mesh = builder.build();
    return {mesh ? std::move(*mesh) : fem::core::Mesh{}, std::move(map)};
}

Run bestOfThree(const std::vector<fem::mesher::SurfaceItem>& items, bool quadratic)
{
    Run best{.seconds = 1e30};
    std::optional<fem::mesher::SurfaceMesh> kept;
    for (int k = 0; k < 3; ++k) {
        const auto start = std::chrono::steady_clock::now();
        const auto mesh = fem::mesher::meshSurfaces(items, {}, {.tolerance = 1e-7, .threads = 0});
        const double s =
            std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
        if (!mesh || !mesh->leftOut.empty()) {
            std::printf("  failed\n");
            return {};
        }
        if (s < best.seconds) {
            best = {.seconds = s, .elements = mesh->types.size(), .nodes = mesh->nodes.size()};
            for (const auto& summary : mesh->summaries) {
                best.minAngle = std::min(best.minAngle, summary.minAngle);
            }
            if (quadratic) {
                kept = *mesh;
            }
        }
    }
    if (quadratic && kept) {
        for (int k = 0; k < 3; ++k) {
            auto [mesh, map] = asMesh(*kept, items);
            const auto start = std::chrono::steady_clock::now();
            const auto report = fem::mesher::detail::elevateToQuadratic(
                mesh, map, fem::geom::ElementFamily::Serendipity, {}, 0);
            const double s =
                std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
            if (best.elevation < 0.0 || s < best.elevation) {
                best.elevation = s;
                best.midNodes = static_cast<std::size_t>(report.midNodes);
            }
        }
    }
    return best;
}

void print(const char* name, const Run& r, double limit)
{
    std::printf("%-26s %8zu elements %8zu nodes min %5.1f deg %6.2f s (limit %4.1f s) %s\n", name,
                r.elements, r.nodes, r.minAngle, r.seconds, limit,
                r.seconds <= limit ? "ok" : "SLOW");
    if (r.elevation >= 0.0) {
        const double share = r.elevation / r.seconds;
        std::printf("%-26s %8zu mid nodes %.2f s, +%.1f%% (limit 20%%) %s\n", "  elevation",
                    r.midNodes, r.elevation, 100.0 * share, share <= 0.2 ? "ok" : "SLOW");
    }
}

// NFR-029-03: MESH of `drawing`, linear and quadratic, the best of three
// each; the added time against its limit.
double bestMesh(const fem::geom::Drawing& drawing, double size, fem::geom::ElementOrder order,
                int& elements, int& nodes)
{
    fem::mesher::DrawingMeshOptions options;
    options.lines.defaults.length = size;
    options.order = order;
    double best = std::numeric_limits<double>::infinity();
    for (int k = 0; k < 3; ++k) {
        const auto start = std::chrono::steady_clock::now();
        const auto mesh = fem::mesher::meshDrawing(drawing, options);
        const double s =
            std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
        if (!mesh) {
            std::printf("  refused (kind %d)\n", static_cast<int>(mesh.error().kind));
            return -1.0;
        }
        elements = mesh->mesh.elementCount();
        nodes = mesh->mesh.nodeCount();
        best = std::min(best, s);
    }
    return best;
}

bool runCurved(const char* name, const fem::geom::Drawing& drawing, double size)
{
    int elements = 0;
    int linearNodes = 0;
    int quadraticNodes = 0;
    const double linear =
        bestMesh(drawing, size, fem::geom::ElementOrder::Linear, elements, linearNodes);
    const double quadratic =
        bestMesh(drawing, size, fem::geom::ElementOrder::Quadratic, elements, quadraticNodes);
    if (linear < 0.0 || quadratic < 0.0) {
        return false;
    }
    const double added = quadratic - linear;
    const double limit = std::max(0.4 * linear, 0.6 * elements / 1e6);
    const bool ok = added <= limit;
    std::printf("%s: %d elements; linear %d nodes %.2f s; quadratic %d nodes %.2f s; added "
                "+%.3f s (+%.1f%%, limit %.3f s) %s\n",
                name, elements, linearNodes, linear, quadraticNodes, quadratic, added,
                100.0 * added / linear, limit, ok ? "PASS" : "FAILED");

    fem::mesher::DrawingMeshOptions options;
    options.lines.defaults.length = size;
    const auto mesh = fem::mesher::meshDrawing(drawing, options);
    if (mesh) {
        double elevation = std::numeric_limits<double>::infinity();
        double curving = std::numeric_limits<double>::infinity();
        fem::mesher::detail::CurvingReport report;
        for (int k = 0; k < 3; ++k) {
            fem::core::Mesh copy = mesh->mesh;
            fem::mesher::LineMeshMap map = mesh->map;
            const auto start = std::chrono::steady_clock::now();
            (void)fem::mesher::detail::elevateToQuadratic(
                copy, map, fem::geom::ElementFamily::Serendipity, {}, 0);
            const auto middle = std::chrono::steady_clock::now();
            report = fem::mesher::detail::curveToGeometry(drawing, copy, map, {}, 0);
            const auto end = std::chrono::steady_clock::now();
            elevation = std::min(elevation, std::chrono::duration<double>(middle - start).count());
            curving = std::min(curving, std::chrono::duration<double>(end - middle).count());
        }
        std::printf("%s: the elevation alone %.3f s, the curving alone %.3f s (%d nodes on the "
                    "geometry, %d edges back to the chord)\n",
                    name, elevation, curving, report.onGeometry, report.straightened);
    }
    return ok;
}

fem::geom::Drawing drawingOf(fem::geom::SurfaceEntity surface)
{
    fem::geom::Drawing drawing;
    fem::geom::DrawingEdit edit;
    edit.added.push_back({.id = drawing.nextId(), .shape = std::move(surface), .layer = {}});
    drawing.apply(edit);
    return drawing;
}

// A cylinder of radius 1 and height 2 in Quad4.
std::optional<fem::geom::Drawing> cylinder()
{
    auto profile = fem::geom::surfaceProfileOf(
        fem::geom::CircleEntity{.center = Vec3::Zero(), .radius = 1.0}, 1e-9);
    if (!profile) {
        return std::nullopt;
    }
    auto surface = fem::geom::extrudeSurface(*profile, Vec3(0, 0, 2), 1e-9);
    if (!surface) {
        return std::nullopt;
    }
    surface->mesh.element = RegionElement::Quad;
    return drawingOf(std::move(*surface));
}

// The skin of a solid sphere of radius 1 in Tri3.
std::optional<fem::geom::Drawing> sphere()
{
    auto solid = fem::geom::makeSphere(fem::geom::WorkPlane{}, Vec3::Zero(), 1.0, 1e-9);
    if (!solid) {
        std::puts("the sphere was refused");
        return std::nullopt;
    }
    // REQ-027-13: the solid meshed by the Tri3 of its face.
    solid->mesh.kind = fem::geom::SolidMeshKind::Surface;
    solid->mesh.element = RegionElement::Tri;
    fem::geom::Drawing drawing;
    fem::geom::DrawingEdit edit;
    edit.added.push_back({.id = drawing.nextId(), .shape = std::move(*solid), .layer = {}});
    drawing.apply(edit);
    return drawing;
}

int runAllCurved(const std::vector<const char*>& names)
{
    const auto wanted = [&](const char* name) {
        return names.empty() || std::ranges::any_of(names, [name](const char* n) {
                   return std::strcmp(n, name) == 0;
               });
    };
    bool ok = true;
    if (wanted("cylinder")) {
        const auto drawing = cylinder();
        ok = drawing && runCurved("cylinder, Quad4", *drawing, kCylinderSize) && ok;
    }
    if (wanted("sphere")) {
        const auto drawing = sphere();
        ok = drawing && runCurved("sphere, Tri3", *drawing, kSphereSize) && ok;
    }
    return ok ? 0 : 1;
}

} // namespace

int main(int argc, char** argv)
{
    try {
        // Optional: run only the cases named ("tri", "quad", "many"); NFR-028-04:
        // "--order quadratic" measures the elevation too.
        bool quadratic = false;
        bool curved = false;
        std::vector<const char*> names;
        for (int k = 1; k < argc; ++k) {
            if (std::strcmp(argv[k], "--curved") == 0) {
                curved = true;
            } else if (std::strcmp(argv[k], "--order") == 0 && k + 1 < argc) {
                quadratic = std::strcmp(argv[k + 1], "quadratic") == 0;
                ++k;
            } else {
                names.push_back(argv[k]);
            }
        }
        if (curved) {
            // NFR-029-03: "cylinder", "sphere" or both.
            return runAllCurved(names);
        }
        const auto wanted = [&](const char* name) {
            return names.empty() || std::ranges::any_of(names, [name](const char* n) {
                       return std::strcmp(n, name) == 0;
                   });
        };
        const double triSize = 0.0177;  // ~1M Tri3 on 10 x 10
        const double quadSize = 0.0131; // ~1M Quad4 on 10 x 10
        const ShellTopology one = tile(0.0, kSide, 0.0, kSide);
        if (wanted("tri")) {
            print("one face, Tri3",
                  bestOfThree({{.id = fem::geom::EntityId{1}, .shell = &one, .size = triSize}},
                              quadratic),
                  10.0);
        }
        if (wanted("quad")) {
            print("one face, Quad4",
                  bestOfThree({{.id = fem::geom::EntityId{1},
                                .shell = &one,
                                .size = quadSize,
                                .element = RegionElement::Quad}},
                              quadratic),
                  12.0);
        }
        if (!wanted("many")) {
            return 0;
        }
        std::vector<ShellTopology> tiles;
        constexpr int kNu = 40;
        constexpr int kNv = 25;
        tiles.reserve(static_cast<std::size_t>(kNu) * kNv);
        for (int i = 0; i < kNu; ++i) {
            for (int j = 0; j < kNv; ++j) {
                tiles.push_back(tile(kSide * i / kNu, kSide * (i + 1) / kNu, kSide * j / kNv,
                                     kSide * (j + 1) / kNv));
            }
        }
        std::vector<fem::mesher::SurfaceItem> items;
        items.reserve(tiles.size());
        for (std::size_t k = 0; k < tiles.size(); ++k) {
            items.push_back(
                {.id = fem::geom::EntityId{k + 1}, .shell = &tiles[k], .size = triSize});
        }
        print("1000 linked faces, Tri3", bestOfThree(items, quadratic), 10.0);
        return 0;
    } catch (const std::exception& error) {
        std::fprintf(stderr, "error: %s\n", error.what());
        return EXIT_FAILURE;
    }
}
