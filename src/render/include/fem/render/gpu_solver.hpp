#pragma once

#include <fem/core/sparse_accelerator.hpp>
#include <fem/render/backend.hpp>

#include <memory>
#include <optional>
#include <string>

namespace fem::render {

// REQ-038-04 (ADR 0037): the conjugate gradients of core::IterativeSolver on
// the graphics card, with compute shaders through Qt RHI. Made on the thread
// of the interface (OpenGL needs a surface from it) and used from the one of
// the analysis, where each load() opens the device for its matrix.
class GpuSolver : public core::SparseAccelerator
{
public:
    // Without a backend, the ones of the platform in order.
    explicit GpuSolver(std::optional<Backend> only = std::nullopt);
    ~GpuSolver() override;
    GpuSolver(const GpuSolver&) = delete;
    GpuSolver& operator=(const GpuSolver&) = delete;
    GpuSolver(GpuSolver&&) = delete;
    GpuSolver& operator=(GpuSolver&&) = delete;

    [[nodiscard]] core::Expected<std::unique_ptr<core::AcceleratedMatrix>>
    load(const core::SlicedMatrix& matrix, const core::RunControl& control) override;
    [[nodiscard]] std::string name() const override;

private:
    struct Impl;
    std::unique_ptr<Impl> m_impl;
};

} // namespace fem::render
