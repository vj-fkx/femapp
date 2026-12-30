// Feature 038: a million Hex8 with their results.
//   save:   NFR-038-08, the memory that saving takes beyond the result, the
//           time, and that the file opens the same.
//   frames: NFR-038-10 (REQ-G-20), the time of a frame, drawn off screen while
//           the model turns, at 1920 x 1080 with 4 samples: the mesh with its
//           edges, the colored result, and a million Quad4, all of them seen.
// Not part of ctest: run it on a Release build.
//
// Usage: bench_large_scene save|frames [cells per side, default 100] [file]

#include "scene_renderer.hpp"

#include <fem/core/mesh_builder.hpp>
#include <fem/core/solid_fields.hpp>
#include <fem/core/static_analysis.hpp>
#include <fem/io/project.hpp>
#include <fem/render/camera.hpp>
#include <fem/render/mesh_scene.hpp>
#include <fem/render/solid_scene.hpp>
#include <fem/setup/analysis.hpp>
#include <fem/setup/document.hpp>
#include <fem/setup/units.hpp>

#include <QGuiApplication>
#include <QOffscreenSurface>

#include <rhi/qrhi.h>

#include <Eigen/Core>
#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <exception>
#include <filesystem>
#include <memory>
#include <span>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#ifdef _WIN32
#define WIN32_LEAN_AND_MEAN
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
// windows.h must come before psapi.h.
#include <psapi.h>
#endif

namespace {

namespace core = fem::core;
namespace io = fem::io;
namespace render = fem::render;
using Clock = std::chrono::steady_clock;

double secondsSince(Clock::time_point start)
{
    return std::chrono::duration<double>(Clock::now() - start).count();
}

int fail(const std::string& message)
{
    std::fprintf(stderr, "%s\n", message.c_str());
    return EXIT_FAILURE;
}

// The private memory of the process now, in MB; 0: not known here.
double memoryMb()
{
#ifdef _WIN32
    PROCESS_MEMORY_COUNTERS_EX counters{};
    if (GetProcessMemoryInfo(GetCurrentProcess(),
                             reinterpret_cast<PROCESS_MEMORY_COUNTERS*>(&counters),
                             sizeof(counters)) != 0) {
        return static_cast<double>(counters.PrivateUsage) / (1024.0 * 1024.0);
    }
#endif
    return 0.0;
}

// n x n x n Hex8, or n x n Quad4 with a wave.
std::shared_ptr<const core::Mesh> grid(int n, bool solid)
{
    core::MeshBuilder builder;
    const int layers = solid ? n + 1 : 1;
    const auto id = [n](int i, int j, int k) -> core::ExternalId {
        return 1 + i + ((n + 1) * (j + ((n + 1) * k)));
    };
    for (int k = 0; k < layers; ++k) {
        for (int j = 0; j <= n; ++j) {
            for (int i = 0; i <= n; ++i) {
                const double z = solid ? k : 0.05 * n * std::sin(8.0 * i / n);
                static_cast<void>(builder.addNode(id(i, j, k), Eigen::Vector3d(i, j, z)));
            }
        }
    }
    core::ExternalId element = 1;
    for (int k = 0; k < (solid ? n : 1); ++k) {
        for (int j = 0; j < n; ++j) {
            for (int i = 0; i < n; ++i) {
                const std::array<core::ExternalId, 8> c = {id(i, j, k),
                                                           id(i + 1, j, k),
                                                           id(i + 1, j + 1, k),
                                                           id(i, j + 1, k),
                                                           id(i, j, k + 1),
                                                           id(i + 1, j, k + 1),
                                                           id(i + 1, j + 1, k + 1),
                                                           id(i, j + 1, k + 1)};
                static_cast<void>(
                    builder.addElement(solid ? core::ElementType::Hex8 : core::ElementType::Quad4,
                                       element++, std::span(c).first(solid ? 8 : 4)));
            }
        }
    }
    auto mesh = builder.build();
    if (!mesh) {
        std::exit(fail(mesh.error().message));
    }
    return std::make_shared<const core::Mesh>(std::move(*mesh));
}

core::StaticResult resultOf(const std::shared_ptr<const core::Mesh>& mesh)
{
    core::StaticResult result;
    result.mesh = mesh;
    const auto nodes = static_cast<std::size_t>(mesh->nodeCount());
    const auto elements = static_cast<std::size_t>(mesh->elementCount());
    for (std::size_t n = 0; n < nodes; ++n) {
        const Eigen::Vector3d p = mesh->nodeCoordinates(static_cast<core::NodeIndex>(n));
        result.displacements.emplace_back(1e-4 * p.z() * p.z(), 1e-5 * p.x(), -1e-4 * p.z());
    }
    result.reactions.assign(nodes, Eigen::Vector3d::Zero());
    result.solids.offsets.reserve(elements + 1);
    result.solids.offsets.push_back(0);
    result.solids.stress.resize(8 * elements);
    result.solids.strain.resize(8 * elements);
    result.solids.centroidStress.resize(elements);
    for (std::size_t e = 0; e < elements; ++e) {
        const auto corners = mesh->elementNodes(static_cast<core::ElementIndex>(e));
        for (std::size_t c = 0; c < 8; ++c) {
            const Eigen::Vector3d p = mesh->nodeCoordinates(corners[c]);
            result.solids.stress[(8 * e) + c].xx = p.z() + (0.1 * p.x());
            result.solids.strain[(8 * e) + c].xx = 1e-6 * p.z();
        }
        result.solids.offsets.push_back(static_cast<std::uint32_t>(8 * (e + 1)));
    }
    return result;
}

int save(int n, const std::filesystem::path& path)
{
    auto analysis = std::make_shared<fem::setup::AnalysisResult>();
    constexpr fem::setup::ItemId kCase{1};
    analysis->item = kCase;
    analysis->mesh = grid(n, true);
    core::StaticResult result = resultOf(analysis->mesh);
    analysis->data = std::move(result);
    io::Project project;
    std::vector<fem::setup::Item> items;
    items.emplace_back(fem::setup::LoadCase{.id = kCase, .name = "G"});
    project.document.restore(std::move(items), 1, fem::setup::UnitSystem::KilonewtonMetre, kCase,
                             {});
    project.meshes.push_back({.mesh = analysis->mesh, .map = nullptr});
    project.mesh = 0;
    project.results.push_back({.result = analysis, .current = true});

    const double before = memoryMb();
    std::atomic<double> peak = before;
    std::atomic<bool> done = false;
    std::thread watch([&] {
        while (!done) {
            peak = std::max(peak.load(), memoryMb());
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
    });
    const auto start = Clock::now();
    const auto saved = io::saveProject(project, path, "bench", io::ProjectFormat::Binary);
    const double seconds = secondsSince(start);
    done = true;
    watch.join();
    if (!saved) {
        return fail("not saved");
    }
    std::printf("save: %zu elements, %.0f MB in the file, %.2f s; the project takes %.0f MB, "
                "saving %.0f MB more (target <= 256)\n",
                static_cast<std::size_t>(analysis->mesh->elementCount()),
                static_cast<double>(std::filesystem::file_size(path)) / (1024.0 * 1024.0), seconds,
                before, peak - before);

    const auto opening = Clock::now();
    const auto read = io::loadProject(path);
    if (!read) {
        return fail("not opened: " + read.error().where + ": " + read.error().detail);
    }
    if (read->project.results.size() != 1) {
        return fail("no result");
    }
    const double openSeconds = secondsSince(opening);
    const auto* after = fem::setup::staticOf(*read->project.results.front().result);
    const auto* original = fem::setup::staticOf(*analysis);
    const bool same = after != nullptr && after->displacements == original->displacements &&
                      after->solids.offsets == original->solids.offsets &&
                      after->solids.stress == original->solids.stress &&
                      after->solids.strain == original->solids.strain &&
                      after->solids.centroidStress == original->solids.centroidStress;
    std::printf("open: %.2f s, %s\n", openSeconds, same ? "the same" : "DIFFERENT");
    std::filesystem::remove(path);
    return same ? EXIT_SUCCESS : EXIT_FAILURE;
}

std::unique_ptr<QRhi> openDevice()
{
#ifdef _WIN32
    // As the viewport opens it: the card Windows gives the application.
    QRhiD3D11InitParams params;
    return std::unique_ptr<QRhi>(QRhi::create(QRhi::D3D11, &params));
#elif defined(__APPLE__)
    QRhiMetalInitParams params;
    return std::unique_ptr<QRhi>(QRhi::create(QRhi::Metal, &params));
#else
    static const std::unique_ptr<QOffscreenSurface> surface(
        QRhiGles2InitParams::newFallbackSurface());
    QRhiGles2InitParams params;
    params.fallbackSurface = surface.get();
    return std::unique_ptr<QRhi>(QRhi::create(QRhi::OpenGLES2, &params));
#endif
}

int frames(int n)
{
    const std::unique_ptr<QRhi> rhi = openDevice();
    if (!rhi) {
        return fail("no graphics device");
    }
    std::printf("device: %s\n", rhi->driverInfo().deviceName.constData());
    constexpr int kSamples = 4;
    const QSize size(1920, 1080);
    const std::unique_ptr<QRhiTexture> resolved(
        rhi->newTexture(QRhiTexture::RGBA8, size, 1, QRhiTexture::RenderTarget));
    const std::unique_ptr<QRhiRenderBuffer> color(
        rhi->newRenderBuffer(QRhiRenderBuffer::Color, size, kSamples));
    const std::unique_ptr<QRhiRenderBuffer> depth(
        rhi->newRenderBuffer(QRhiRenderBuffer::DepthStencil, size, kSamples));
    if (!resolved->create() || !color->create() || !depth->create()) {
        return fail("no targets");
    }
    QRhiColorAttachment attachment(color.get());
    attachment.setResolveTexture(resolved.get());
    const std::unique_ptr<QRhiTextureRenderTarget> target(
        rhi->newTextureRenderTarget(QRhiTextureRenderTargetDescription(attachment, depth.get())));
    const std::unique_ptr<QRhiRenderPassDescriptor> pass(
        target->newCompatibleRenderPassDescriptor());
    target->setRenderPassDescriptor(pass.get());
    if (!target->create()) {
        return fail("no target");
    }

    int status = EXIT_SUCCESS;
    const auto draw = [&](const char* name, const core::Mesh& mesh, render::FrameParams params) {
        render::SceneRenderer renderer;
        if (!renderer.initialize(rhi.get(), pass.get(), kSamples)) {
            status = fail(renderer.errorString().toStdString());
            return;
        }
        render::Camera camera;
        camera.setViewportSize(size.width(), size.height());
        const core::BoundingBox box = mesh.boundingBox();
        camera.fit({.min = box.min, .max = box.max});
        camera.orbit(200.0, 120.0);
        params.camera = &camera;
        params.pixelSize = size;
        std::vector<double> times;
        for (int i = 0; i < 200; ++i) {
            const auto start = Clock::now();
            QRhiCommandBuffer* commands = nullptr;
            if (rhi->beginOffscreenFrame(&commands) != QRhi::FrameOpSuccess ||
                !renderer.render(commands, target.get(), params) ||
                rhi->endOffscreenFrame() != QRhi::FrameOpSuccess) {
                status = fail("a frame failed");
                return;
            }
            rhi->finish();
            times.push_back(1000.0 * secondsSince(start));
            camera.orbit(5.0, 1.0);
        }
        const double first = times.front();
        times.erase(times.begin(), times.begin() + 10);
        std::ranges::sort(times);
        const double median = times[times.size() / 2];
        const double slow = times[times.size() * 95 / 100];
        std::printf("%s: first frame %.0f ms, then %.2f ms (95%%: %.2f ms) = %.0f FPS "
                    "(target >= 30)\n",
                    name, first, median, slow, 1000.0 / slow);
    };
    const auto meshFrame = [](const render::MeshScene& scene) {
        render::FrameParams params;
        params.mesh.scene = &scene;
        params.mesh.sceneVersion = 1;
        params.mesh.colorVersion = 1;
        params.mesh.nodeVersion = 1;
        return params;
    };
    {
        const auto mesh = grid(n, true);
        const auto scene = render::buildMeshScene(mesh);
        draw("mesh of Hex8 with edges", *mesh, meshFrame(*scene));
        const core::StaticResult result = resultOf(mesh);
        const core::SolidCorners corners = core::solidCorners(result);
        const core::SolidField field = core::solidField(
            result, corners, core::ResultQuantity::VonMises, core::Averaging::Nodal);
        const auto solid = render::buildSolidScene(result, corners);
        const auto values = render::solidValues(*solid, field);
        render::FrameParams params;
        params.resultsShown = true;
        params.solid.scene = &solid->surface();
        params.solid.sceneVersion = 1;
        params.solid.values = values.get();
        params.solid.valueVersion = 1;
        params.solid.display.min = field.min.value;
        params.solid.display.max = field.max.value;
        params.solid.scale = 1.0;
        params.solid.shaded = true;
        draw("colored result of Hex8", *mesh, params);
    }
    {
        const auto mesh = grid(n * 10, false);
        const auto scene = render::buildMeshScene(mesh);
        std::printf("%d Quad4\n", mesh->elementCount());
        draw("mesh of Quad4 with edges, all seen", *mesh, meshFrame(*scene));
    }
    return status;
}

} // namespace

int main(int argc, char* argv[])
{
    try {
        const char* mode = argc > 1 ? argv[1] : "";
        const int n = argc > 2 ? std::atoi(argv[2]) : 100;
        if (n < 1) {
            return fail("cells per side must be positive");
        }
        if (std::strcmp(mode, "save") == 0) {
            return save(n, argc > 3 ? argv[3] : "bench_large_scene.femapp");
        }
        if (std::strcmp(mode, "frames") == 0) {
            const QGuiApplication application(argc, argv);
            return frames(n);
        }
        return fail("usage: bench_large_scene save|frames [cells per side] [file]");
    } catch (const std::exception& error) {
        return fail(error.what());
    }
}
