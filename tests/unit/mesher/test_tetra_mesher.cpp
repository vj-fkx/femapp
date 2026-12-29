// Feature 037, T02 to T04: a closed skin filled with tetrahedra.

#include "tetra_test_skins.hpp"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <chrono>
#include <cstdio>
#include <stop_token>
#include <string>
#include <thread>
#include <utility>
#include <vector>

namespace {

using Catch::Approx;
using fem::geom::Vec3;
using fem::mesher::meshTetrahedra;
using fem::mesher::TetraFailure;
using fem::mesher::TetraInput;
using fem::mesher::test::checked;
using fem::mesher::test::SkinBuilder;
using fem::mesher::test::sphere;
using fem::mesher::test::torus;
using fem::mesher::test::turned;

TetraInput box(const Vec3& size, const std::array<int, 3>& n, unsigned quads = 0)
{
    SkinBuilder b;
    b.box(Vec3::Zero(), size, n, false, quads);
    b.skin.size = size.x() / n[0];
    return b.skin;
}

// Schönhardt's prism: no tetrahedra without a point more.
TetraInput schoenhardt()
{
    TetraInput s;
    for (const double z : {0.0, 1.0}) {
        for (int k = 0; k < 3; ++k) {
            const double angle = (2.0 * std::numbers::pi * k / 3.0) + (z * std::numbers::pi / 6.0);
            s.nodes.emplace_back(std::cos(angle), std::sin(angle), z);
        }
    }
    s.triangles = {{0, 2, 1}, {3, 4, 5}};
    for (std::int32_t k = 0; k < 3; ++k) {
        const std::int32_t n = (k + 1) % 3;
        // The diagonal that bends inwards.
        s.triangles.push_back({k, n, 3 + k});
        s.triangles.push_back({n, 3 + n, 3 + k});
    }
    s.size = 1.0;
    return s;
}

struct Case
{
    std::string name;
    TetraInput skin;
};

std::vector<Case> shapes()
{
    std::vector<Case> out;
    out.push_back({.name = "cube", .skin = box(Vec3(1, 1, 1), {6, 6, 6})});
    out.push_back({.name = "cube turned", .skin = turned(box(Vec3(1, 1, 1), {6, 6, 6}))});
    out.push_back({.name = "one cell", .skin = box(Vec3(1, 1, 1), {1, 1, 1})});
    out.push_back({.name = "bar", .skin = turned(box(Vec3(10, 1, 1), {40, 4, 4}))});
    out.push_back(
        {.name = "plate one element thick", .skin = turned(box(Vec3(4, 4, 0.25), {16, 16, 1}))});
    out.push_back({.name = "sphere", .skin = sphere(1.0, 8)});
    out.push_back({.name = "torus", .skin = torus(2.0, 0.6, 36, 11)});
    SkinBuilder hollow;
    hollow.box(Vec3(0, 0, 0), Vec3(1, 1, 1), {7, 7, 7});
    hollow.box(Vec3(0.3, 0.3, 0.3), Vec3(0.7, 0.7, 0.7), {3, 3, 3}, true);
    hollow.skin.size = 0.15;
    out.push_back({.name = "void", .skin = turned(hollow.skin)});
    out.push_back({.name = "quads below", .skin = box(Vec3(1, 1, 1), {5, 5, 5}, 0b010000U)});
    out.push_back(
        {.name = "quads all around", .skin = turned(box(Vec3(1, 1, 1), {5, 5, 5}, 0b111111U))});
    return out;
}

} // namespace

TEST_CASE("REQ-037-03, 08, NFR-037-02, 03: every shape is filled inside its own skin",
          "[mesher][tetra]")
{
    for (const Case& shape : shapes()) {
        INFO(shape.name);
        const auto mesh = meshTetrahedra(shape.skin);
        if (!mesh) {
            FAIL_CHECK("failed: kind " << static_cast<int>(mesh.error().kind) << " at "
                                       << mesh.error().where.transpose());
            continue;
        }
        const auto c = checked(shape.skin, *mesh);
        std::printf("%-26s tets %6zu pyr %4zu new %5zu recovered %4d steiner %3d "
                    "dihedral %5.1f min %.3f mean %.3f poor %.4f\n",
                    shape.name.c_str(), mesh->tets.size(), mesh->pyramids.size(),
                    mesh->nodes.size(), mesh->recovered, mesh->steiner, c.minDihedral,
                    mesh->minQuality, c.meanQuality, c.poorShare);
        CHECK(c.positive);
        CHECK(c.conforming);
        CHECK(c.volume == Approx(c.skinVolume).epsilon(1e-9));
        CHECK(mesh->pyramids.size() == shape.skin.quads.size());
        CHECK(c.minDihedral > 5.0);
        CHECK(c.poorShare < 0.01);
    }
}

TEST_CASE("REQ-037-03: a shape that has no tetrahedra of its own nodes", "[mesher][tetra]")
{
    for (const TetraInput& skin : {schoenhardt(), turned(schoenhardt())}) {
        const auto mesh = meshTetrahedra(skin);
        REQUIRE(mesh);
        const auto c = checked(skin, *mesh);
        CHECK(c.positive);
        CHECK(c.conforming);
        CHECK(c.volume == Approx(c.skinVolume).epsilon(1e-9));
        CHECK(mesh->nodes.size() >= 1);
    }
}

TEST_CASE("REQ-037-03: a skin that cuts itself or is open is refused with the place",
          "[mesher][tetra]")
{
    SkinBuilder crossing;
    crossing.box(Vec3(0, 0, 0), Vec3(1, 1, 1), {3, 3, 3});
    // Sticks out of the box by its x side.
    crossing.box(Vec3(0.55, 0.4, 0.4), Vec3(1.2, 0.6, 0.6), {4, 2, 2}, true);
    crossing.skin.size = 0.3;
    const auto crossed = meshTetrahedra(crossing.skin);
    REQUIRE_FALSE(crossed);
    CHECK(crossed.error().kind == TetraFailure::Kind::Crosses);
    CHECK(crossed.error().where.x() == Approx(1.0).margin(0.25));

    TetraInput open = box(Vec3(1, 1, 1), {3, 3, 3});
    open.triangles.pop_back();
    const auto notClosed = meshTetrahedra(open);
    REQUIRE_FALSE(notClosed);
    CHECK(notClosed.error().kind == TetraFailure::Kind::Open);
}

TEST_CASE("REQ-037-07: the inside grows from a fine skin to the size of the solid",
          "[mesher][tetra]")
{
    // A fine void in a coarse box.
    SkinBuilder b;
    b.box(Vec3(-1, -1, -1), Vec3(1, 1, 1), {5, 5, 5});
    b.box(Vec3(-0.1, -0.1, -0.1), Vec3(0.1, 0.1, 0.1), {5, 5, 5}, true);
    b.skin.size = 0.4;
    const auto mesh = meshTetrahedra(b.skin);
    REQUIRE(mesh);
    const auto c = checked(b.skin, *mesh);
    CHECK(c.positive);
    CHECK(c.conforming);
    CHECK(c.poorShare < 0.01);
    CHECK(c.minDihedral > 5.0);
    // Far fewer than at the fine size (8 / (0.12 * 0.04^3) = 1 million).
    CHECK(mesh->tets.size() < 12000);
}

TEST_CASE("NFR-037-01, REQ-037-08: the same mesh again, and a stop is heard at once",
          "[mesher][tetra]")
{
    const TetraInput skin = turned(sphere(1.0, 8));
    const auto one = meshTetrahedra(skin);
    const auto two = meshTetrahedra(skin);
    REQUIRE(one);
    REQUIRE(two);
    CHECK(one->tets == two->tets);
    CHECK(one->nodes == two->nodes);

    const TetraInput large = sphere(1.0, 40);
    std::stop_source stop;
    std::chrono::steady_clock::time_point asked;
    const std::jthread timer([&] {
        std::this_thread::sleep_for(std::chrono::milliseconds(300));
        asked = std::chrono::steady_clock::now();
        stop.request_stop();
    });
    const auto stopped = meshTetrahedra(large, {.report = {}, .stop = stop.get_token()});
    const std::chrono::duration<double> waited = std::chrono::steady_clock::now() - asked;
    REQUIRE_FALSE(stopped);
    CHECK(stopped.error().kind == TetraFailure::Kind::Cancelled);
    CHECK(waited.count() < 0.5);
}

TEST_CASE("NFR-037-04: speed of the volume alone", "[.][tetraspeed]")
{
    for (const int n : {20, 40, 58}) {
        const TetraInput skin = sphere(1.0, n);
        const auto start = std::chrono::steady_clock::now();
        const auto mesh = meshTetrahedra(skin);
        const std::chrono::duration<double> spent = std::chrono::steady_clock::now() - start;
        REQUIRE(mesh);
        const auto c = checked(skin, *mesh);
        std::printf("n %d: %zu tets, %.2f s, %.1f s per million, min %.3f dihedral %.1f "
                    "poor %.5f mean %.3f\n",
                    n, mesh->tets.size(), spent.count(),
                    1e6 * spent.count() / static_cast<double>(mesh->tets.size()), mesh->minQuality,
                    c.minDihedral, c.poorShare, c.meanQuality);
    }
}
