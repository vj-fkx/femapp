#pragma once

// Feature 038: a QRhi of its own for calculations, on the calling thread.

#include <fem/render/backend.hpp>

#include <QByteArray>
#include <QString>

#include <rhi/qrhi.h>

#include <cstdint>
#include <memory>

class QOffscreenSurface;
class QVulkanInstance;

namespace fem::render::detail {

struct ComputeDevice
{
    ComputeDevice();
    ~ComputeDevice();
    ComputeDevice(ComputeDevice&&) noexcept;
    ComputeDevice& operator=(ComputeDevice&&) noexcept;
    ComputeDevice(const ComputeDevice&) = delete;
    ComputeDevice& operator=(const ComputeDevice&) = delete;

    std::unique_ptr<QVulkanInstance> vulkan; // outlives the device
    std::unique_ptr<QRhi> rhi;
    // Memory of the card that is free for the application; 0: not known.
    std::uint64_t freeMemory = 0;
};

// The fastest card of the backend; without a device, or with one that has no
// compute shaders or is the processor in disguise, `error` says why.
[[nodiscard]] ComputeDevice openComputeDevice(Backend backend, QOffscreenSurface* surface,
                                              QString* error);

} // namespace fem::render::detail
