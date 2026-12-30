#include "compute_device.hpp"

#include <QOffscreenSurface>
#include <QtGui/qtguiglobal.h>

#if QT_CONFIG(vulkan) && __has_include(<vulkan/vulkan.h>)
#define FEM_RENDER_VULKAN
#include <QVulkanInstance>
#else
class QVulkanInstance
{
};
#endif

#if defined(Q_OS_WIN)
#include <dxgi1_6.h>
#include <wrl/client.h>
#endif

namespace fem::render::detail {

ComputeDevice::ComputeDevice() = default;
ComputeDevice::ComputeDevice(ComputeDevice&&) noexcept = default;
ComputeDevice& ComputeDevice::operator=(ComputeDevice&&) noexcept = default;
ComputeDevice::~ComputeDevice()
{
    rhi.reset(); // before its instance
}

namespace {

#if defined(Q_OS_WIN)
// Laptops have two cards, and the first one is often the slow one.
void openDirect3D11(ComputeDevice& device)
{
    QRhiD3D11InitParams params;
    QRhiD3D11NativeHandles handles;
    QRhiNativeHandles* import = nullptr;
    Microsoft::WRL::ComPtr<IDXGIFactory6> factory;
    Microsoft::WRL::ComPtr<IDXGIAdapter3> adapter;
    DXGI_ADAPTER_DESC1 description{};
    if (SUCCEEDED(CreateDXGIFactory1(IID_PPV_ARGS(&factory))) &&
        SUCCEEDED(factory->EnumAdapterByGpuPreference(0, DXGI_GPU_PREFERENCE_HIGH_PERFORMANCE,
                                                      IID_PPV_ARGS(&adapter))) &&
        SUCCEEDED(adapter->GetDesc1(&description))) {
        handles.adapterLuidLow = description.AdapterLuid.LowPart;
        handles.adapterLuidHigh = description.AdapterLuid.HighPart;
        import = &handles;
        DXGI_QUERY_VIDEO_MEMORY_INFO memory{};
        if (SUCCEEDED(adapter->QueryVideoMemoryInfo(0, DXGI_MEMORY_SEGMENT_GROUP_LOCAL, &memory)) &&
            memory.Budget > memory.CurrentUsage) {
            device.freeMemory = memory.Budget - memory.CurrentUsage;
        }
    }
    device.rhi.reset(QRhi::create(QRhi::D3D11, &params, {}, import));
}
#endif

} // namespace

ComputeDevice openComputeDevice(Backend backend, QOffscreenSurface* surface, QString* error)
{
    ComputeDevice device;
    switch (backend) {
#if defined(Q_OS_WIN)
    case Backend::Direct3D11:
        openDirect3D11(device);
        break;
    case Backend::Direct3D12: {
        QRhiD3D12InitParams params;
        device.rhi.reset(QRhi::create(QRhi::D3D12, &params));
        break;
    }
#endif
#if QT_CONFIG(metal)
    case Backend::Metal: {
        QRhiMetalInitParams params;
        device.rhi.reset(QRhi::create(QRhi::Metal, &params));
        break;
    }
#endif
#if defined(FEM_RENDER_VULKAN)
    case Backend::Vulkan: {
        device.vulkan = std::make_unique<QVulkanInstance>();
        device.vulkan->setExtensions(QRhiVulkanInitParams::preferredInstanceExtensions());
        if (device.vulkan->create()) {
            QRhiVulkanInitParams params;
            params.inst = device.vulkan.get();
            device.rhi.reset(QRhi::create(QRhi::Vulkan, &params));
        }
        break;
    }
#endif
#if QT_CONFIG(opengl)
    case Backend::OpenGL: {
        if (surface != nullptr) {
            QRhiGles2InitParams params;
            params.fallbackSurface = surface;
            params.format = surface->requestedFormat();
            device.rhi.reset(QRhi::create(QRhi::OpenGLES2, &params));
        }
        break;
    }
#endif
    default:
        break;
    }
    const auto name = backendDisplayName(backend);
    const QString title = QString::fromUtf8(name.data(), static_cast<qsizetype>(name.size()));
    if (!device.rhi) {
        *error = QStringLiteral("No GPU was found (%1).").arg(title);
    } else if (!device.rhi->isFeatureSupported(QRhi::Compute) ||
               !device.rhi->isFeatureSupported(QRhi::ReadBackNonUniformBuffer)) {
        *error = QStringLiteral("The GPU has no compute shaders (%1).").arg(title);
        device.rhi.reset();
    } else if (device.rhi->driverInfo().deviceType == QRhiDriverInfo::CpuDevice) {
        *error = QStringLiteral("There is no GPU, only an emulated one (%1).").arg(title);
        device.rhi.reset();
    }
    return device;
}

} // namespace fem::render::detail
