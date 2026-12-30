#include "compute_device.hpp"
#include "rhi_util.hpp"

#include <fem/render/gpu_solver.hpp>

#include <QCoreApplication>
#include <QOffscreenSurface>
#include <QThread>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstring>
#include <initializer_list>
#include <utility>
#include <vector>

namespace fem::render {

namespace {

using core::SlicedMatrix;

constexpr quint32 kFloat = sizeof(float);
// Copies to the card in pieces: QRhi keeps a second copy of what is on its way.
constexpr std::size_t kPiece = std::size_t{32} << 20U;
// A batch of iterations takes about this long: Cancel answers, the interface
// draws, and the system does not take the card for stuck.
constexpr double kBatchSeconds = 0.04;
constexpr int kLongestBatch = 64;
constexpr std::uint32_t kMostGroups = 65535; // in one dispatch, on every backend
// Of the memory that is free in the card, what the matrix may take.
constexpr double kMemoryPart = 0.85;

// As in solver_common.glsl.
struct Parameters
{
    std::array<float, 4> target{};
    std::uint32_t slices = 0;
    std::uint32_t groups = 0;
    std::uint32_t mode = 0;
    std::uint32_t fresh = 0;
};
constexpr std::size_t kResidualAt = 4;
constexpr std::size_t kIndefiniteAt = 5;
constexpr std::size_t kIterationsAt = 6;
constexpr std::size_t kStateValues = 7;

template <typename T>
quint32 bytesOf(const std::vector<T>& values)
{
    return static_cast<quint32>(values.size() * sizeof(T));
}

class GpuMatrix : public core::AcceleratedMatrix
{
public:
    explicit GpuMatrix(detail::ComputeDevice device)
        : m_device(std::move(device))
        , m_rhi(m_device.rhi.get())
    {}

    core::Expected<void> load(const SlicedMatrix& matrix, const core::RunControl& control);
    core::Expected<void> start(int lanes) override;
    core::Expected<void> setResidual(std::span<const float> r) override;
    core::Expected<Progress> iterate(const std::array<double, core::kMostLanes>& target,
                                     int most) override;
    core::Expected<void> takeSolution(std::span<float> x) override;

private:
    using Buffer = std::unique_ptr<QRhiBuffer>;
    // A shader with its buffers.
    struct Step
    {
        std::unique_ptr<QRhiShaderResourceBindings> bindings;
        std::unique_ptr<QRhiComputePipeline> pipeline;
    };
    enum class Use : std::uint8_t { Read, Write, Both };
    struct Bound
    {
        QRhiBuffer* buffer;
        Use use;
    };

    [[nodiscard]] tl::unexpected<core::Error> failure(const char* what) const;
    core::Expected<Buffer> storage(quint32 bytes);
    // A buffer with these bytes, copied in pieces.
    core::Expected<Buffer> copied(const void* data, std::size_t bytes,
                                  const core::RunControl& control);
    core::Expected<void> upload(QRhiBuffer* buffer, const void* data, std::size_t bytes,
                                const core::RunControl& control = {});
    core::Expected<QByteArray> download(QRhiBuffer* buffer, quint32 bytes);
    core::Expected<Step> step(const char* shader, std::initializer_list<Bound> buffers);
    void run(QRhiCommandBuffer* cb, const Step& what, std::uint32_t groups, bool starting);
    void precondition(QRhiCommandBuffer* cb, bool starting);

    detail::ComputeDevice m_device;
    QRhi* m_rhi;

    std::uint32_t m_rows = 0;
    std::uint32_t m_slices = 0;
    std::uint32_t m_groups = 0;
    Buffer m_starts, m_columns, m_entries, m_inverse;
    Buffer m_groupStarts, m_members, m_groupOf, m_arms, m_coarseInverse;

    int m_lanes = 0;
    Buffer m_parameters, m_x, m_r, m_z, m_p, m_q, m_sums, m_state, m_coarse, m_moves;
    Step m_product, m_alpha, m_update, m_restrict, m_solve, m_prolong, m_beta, m_turn;
    quint32 m_parametersSize = 0;
    bool m_starting = false; // a new residual has come
    bool m_fresh = false;    // the solution is zero
    double m_iterationSeconds = 0.0;
    std::array<float, core::kMostLanes> m_done{}; // iterations of the lanes
};

tl::unexpected<core::Error> GpuMatrix::failure(const char* what) const
{
    return core::makeError(m_rhi->isDeviceLost() ? std::string("The GPU was lost.")
                                                 : std::string(what));
}

core::Expected<GpuMatrix::Buffer> GpuMatrix::storage(quint32 bytes)
{
    // Raw buffers of Direct3D take multiples of 16 bytes with four lanes.
    const quint32 size = std::max<quint32>(16, (bytes + 15U) / 16U * 16U);
    Buffer buffer(m_rhi->newBuffer(QRhiBuffer::Static, QRhiBuffer::StorageBuffer, size));
    if (!buffer->create()) {
        return failure("The GPU has not enough memory for this model.");
    }
    return buffer;
}

core::Expected<void> GpuMatrix::upload(QRhiBuffer* buffer, const void* data, std::size_t bytes,
                                       const core::RunControl& control)
{
    for (std::size_t from = 0; from < bytes; from += kPiece) {
        if (control.cancelled()) {
            return core::makeCancelled();
        }
        const auto size = static_cast<quint32>(std::min(kPiece, bytes - from));
        QRhiCommandBuffer* cb = nullptr;
        if (m_rhi->beginOffscreenFrame(&cb) != QRhi::FrameOpSuccess) {
            return failure("The GPU stopped answering.");
        }
        QRhiResourceUpdateBatch* updates = m_rhi->nextResourceUpdateBatch();
        updates->uploadStaticBuffer(buffer, static_cast<quint32>(from), size,
                                    static_cast<const char*>(data) + from);
        cb->resourceUpdate(updates);
        if (m_rhi->endOffscreenFrame() != QRhi::FrameOpSuccess) {
            return failure("The GPU stopped answering.");
        }
    }
    return {};
}

core::Expected<GpuMatrix::Buffer> GpuMatrix::copied(const void* data, std::size_t bytes,
                                                    const core::RunControl& control)
{
    auto buffer = storage(static_cast<quint32>(bytes));
    if (buffer && bytes > 0) {
        if (auto done = upload(buffer->get(), data, bytes, control); !done) {
            return tl::unexpected(done.error());
        }
    }
    return buffer;
}

core::Expected<QByteArray> GpuMatrix::download(QRhiBuffer* buffer, quint32 bytes)
{
    QRhiCommandBuffer* cb = nullptr;
    if (m_rhi->beginOffscreenFrame(&cb) != QRhi::FrameOpSuccess) {
        return failure("The GPU stopped answering.");
    }
    QRhiReadbackResult result;
    QRhiResourceUpdateBatch* updates = m_rhi->nextResourceUpdateBatch();
    updates->readBackBuffer(buffer, 0, bytes, &result);
    cb->resourceUpdate(updates);
    if (m_rhi->endOffscreenFrame() != QRhi::FrameOpSuccess ||
        result.data.size() != static_cast<qsizetype>(bytes)) {
        return failure("The GPU stopped answering.");
    }
    return result.data;
}

core::Expected<void> GpuMatrix::load(const SlicedMatrix& matrix, const core::RunControl& control)
{
    m_rows = matrix.rows;
    m_slices = matrix.rows / SlicedMatrix::kSliceRows;
    m_groups = matrix.groups;
    if (m_slices > kMostGroups) {
        return core::makeError("The model is too large for the GPU.");
    }
    // The matrix and the vectors of kMostLanes lanes.
    const std::size_t matrixBytes =
        (matrix.columns.size() + matrix.values.size() + matrix.inverse.size() +
         matrix.coarseInverse.size() + matrix.arm.size()) *
        kFloat;
    const std::size_t vectorBytes = std::size_t{5} * 3 * core::kMostLanes * m_rows * kFloat;
    if (m_device.freeMemory > 0 && static_cast<double>(matrixBytes + vectorBytes) >
                                       kMemoryPart * static_cast<double>(m_device.freeMemory)) {
        return core::makeError("The GPU has not enough memory for this model.");
    }
    if (matrix.values.size() * kFloat > std::size_t{0xFFFFFFF0U}) {
        return core::makeError("The model is too large for the GPU.");
    }
    const auto give = [&](Buffer& to, const auto& values) -> core::Expected<void> {
        auto buffer = copied(values.data(), values.size() * sizeof(values[0]), control);
        if (!buffer) {
            return tl::unexpected(buffer.error());
        }
        to = std::move(*buffer);
        return {};
    };
    return give(m_starts, matrix.sliceStart)
        .and_then([&] { return give(m_columns, matrix.columns); })
        .and_then([&] { return give(m_entries, matrix.values); })
        .and_then([&] { return give(m_inverse, matrix.inverse); })
        .and_then([&] { return give(m_groupStarts, matrix.groupStart); })
        .and_then([&] { return give(m_members, matrix.members); })
        .and_then([&] { return give(m_groupOf, matrix.groupOf); })
        .and_then([&] { return give(m_arms, matrix.arm); })
        .and_then([&] { return give(m_coarseInverse, matrix.coarseInverse); });
}

core::Expected<GpuMatrix::Step> GpuMatrix::step(const char* shader,
                                                std::initializer_list<Bound> buffers)
{
    QString error;
    const QShader code = detail::loadShader(
        QLatin1StringView(shader) + QStringLiteral("_%1.comp").arg(m_lanes), &error);
    if (!error.isEmpty()) {
        return core::makeError(error.toStdString());
    }
    constexpr auto kStage = QRhiShaderResourceBinding::ComputeStage;
    std::vector<QRhiShaderResourceBinding> bindings;
    bindings.push_back(QRhiShaderResourceBinding::uniformBufferWithDynamicOffset(
        0, kStage, m_parameters.get(), sizeof(Parameters)));
    for (const Bound& b : buffers) {
        const int binding = static_cast<int>(bindings.size());
        bindings.push_back(
            b.use == Use::Read ? QRhiShaderResourceBinding::bufferLoad(binding, kStage, b.buffer)
            : b.use == Use::Write
                ? QRhiShaderResourceBinding::bufferStore(binding, kStage, b.buffer)
                : QRhiShaderResourceBinding::bufferLoadStore(binding, kStage, b.buffer));
    }
    Step made;
    made.bindings.reset(m_rhi->newShaderResourceBindings());
    made.bindings->setBindings(bindings.begin(), bindings.end());
    made.pipeline.reset(m_rhi->newComputePipeline());
    made.pipeline->setShaderStage({QRhiShaderStage::Compute, code});
    made.pipeline->setShaderResourceBindings(made.bindings.get());
    if (!made.bindings->create() || !made.pipeline->create()) {
        return failure("The GPU does not take the programs of the solver.");
    }
    return made;
}

core::Expected<void> GpuMatrix::start(int lanes)
{
    m_starting = false;
    m_fresh = true;
    if (lanes != m_lanes) {
        m_lanes = lanes;
        m_iterationSeconds = 0.0;
        const quint32 value = kFloat * static_cast<quint32>(lanes);
        m_parametersSize = m_rhi->ubufAligned(sizeof(Parameters));
        m_parameters.reset(
            m_rhi->newBuffer(QRhiBuffer::Dynamic, QRhiBuffer::UniformBuffer, 2 * m_parametersSize));
        if (!m_parameters->create()) {
            return failure("The GPU has not enough memory for this model.");
        }
        const quint32 vectorBytes = 3 * m_rows * value;
        const std::array<std::pair<Buffer*, quint32>, 9> sizes = {{
            {&m_x, vectorBytes},
            {&m_r, vectorBytes},
            {&m_z, vectorBytes},
            {&m_p, vectorBytes},
            {&m_q, vectorBytes},
            {&m_sums, 2 * m_slices * value},
            {&m_state, static_cast<quint32>(kStateValues) * value},
            {&m_coarse, 6 * m_groups * value},
            {&m_moves, 6 * m_groups * value},
        }};
        for (const auto& [buffer, bytes] : sizes) {
            auto made = storage(bytes);
            if (!made) {
                m_lanes = 0;
                return tl::unexpected(made.error());
            }
            *buffer = std::move(*made);
        }
        const auto add = [this](Step& to, const char* name,
                                std::initializer_list<Bound> buffers) -> core::Expected<void> {
            auto made = step(name, buffers);
            if (!made) {
                return tl::unexpected(made.error());
            }
            to = std::move(*made);
            return {};
        };
        const auto in = [](const Buffer& b) { return Bound{.buffer = b.get(), .use = Use::Read}; };
        const auto out = [](const Buffer& b) {
            return Bound{.buffer = b.get(), .use = Use::Write};
        };
        const auto both = [](const Buffer& b) {
            return Bound{.buffer = b.get(), .use = Use::Both};
        };
        auto ready =
            add(m_product, "solver_product",
                {in(m_starts), in(m_columns), in(m_entries), in(m_p), out(m_q), out(m_sums)})
                .and_then([&] { return add(m_alpha, "solver_alpha", {in(m_sums), both(m_state)}); })
                .and_then([&] {
                    return add(m_update, "solver_update",
                               {in(m_inverse), in(m_state), in(m_p), in(m_q), both(m_x), both(m_r),
                                out(m_z), out(m_sums)});
                })
                .and_then([&] { return add(m_beta, "solver_beta", {in(m_sums), both(m_state)}); })
                .and_then(
                    [&] { return add(m_turn, "solver_turn", {in(m_state), in(m_z), both(m_p)}); });
        if (ready && m_groups > 0) {
            ready = add(m_restrict, "solver_restrict",
                        {in(m_groupStarts), in(m_members), in(m_arms), in(m_r), out(m_coarse)})
                        .and_then([&] {
                            return add(m_solve, "solver_coarse",
                                       {in(m_coarseInverse), in(m_coarse), out(m_moves)});
                        })
                        .and_then([&] {
                            return add(m_prolong, "solver_prolong",
                                       {in(m_groupOf), in(m_arms), in(m_moves), in(m_r), both(m_z),
                                        both(m_sums)});
                        });
        }
        if (!ready) {
            m_lanes = 0;
            return ready;
        }
    }
    // No direction yet; the solution is made zero by the first step.
    const std::vector<float> zeros(3 * std::size_t{m_rows} * static_cast<std::size_t>(lanes), 0.0F);
    m_done = {};
    return upload(m_p.get(), zeros.data(), bytesOf(zeros)).and_then([&] {
        return upload(m_state.get(), zeros.data(),
                      kStateValues * static_cast<std::size_t>(lanes) * kFloat);
    });
}

core::Expected<void> GpuMatrix::setResidual(std::span<const float> r)
{
    m_starting = true;
    return upload(m_r.get(), r.data(), r.size_bytes());
}

// Each step in a pass of its own: QRhi puts the barriers between passes.
void GpuMatrix::run(QRhiCommandBuffer* cb, const Step& what, std::uint32_t groups, bool starting)
{
    const QRhiCommandBuffer::DynamicOffset offset(0, starting ? m_parametersSize : 0);
    cb->beginComputePass();
    cb->setComputePipeline(what.pipeline.get());
    cb->setShaderResources(what.bindings.get(), 1, &offset);
    cb->dispatch(static_cast<int>(groups), 1, 1);
    cb->endComputePass();
}

void GpuMatrix::precondition(QRhiCommandBuffer* cb, bool starting)
{
    run(cb, m_update, m_slices, starting);
    if (m_groups > 0) {
        run(cb, m_restrict, m_groups, starting);
        run(cb, m_solve, ((6 * m_groups) + 63) / 64, starting);
        run(cb, m_prolong, m_slices, starting);
    }
    run(cb, m_beta, 1, starting);
    run(cb, m_turn, m_slices, starting);
}

core::Expected<core::AcceleratedMatrix::Progress>
GpuMatrix::iterate(const std::array<double, core::kMostLanes>& target, int most)
{
    // The first batch measures; then as many as fit the time.
    int count = m_iterationSeconds > 0.0
                    ? static_cast<int>(std::clamp(kBatchSeconds / m_iterationSeconds, 1.0,
                                                  static_cast<double>(kLongestBatch)))
                    : 4;
    count = std::clamp(most, 1, count);
    std::array<Parameters, 2> parameters{};
    for (Parameters& p : parameters) {
        for (std::size_t l = 0; l < p.target.size(); ++l) {
            p.target.at(l) = static_cast<float>(target.at(l) * target.at(l));
        }
        p.slices = m_slices;
        p.groups = m_groups;
    }
    parameters[1].mode = 1;
    parameters[1].fresh = m_fresh ? 1 : 0;

    const auto begin = std::chrono::steady_clock::now();
    QRhiCommandBuffer* cb = nullptr;
    if (m_rhi->beginOffscreenFrame(&cb) != QRhi::FrameOpSuccess) {
        return failure("The GPU stopped answering.");
    }
    QRhiResourceUpdateBatch* updates = m_rhi->nextResourceUpdateBatch();
    updates->updateDynamicBuffer(m_parameters.get(), 0, sizeof(Parameters), parameters.data());
    updates->updateDynamicBuffer(m_parameters.get(), m_parametersSize, sizeof(Parameters),
                                 &parameters[1]);
    cb->resourceUpdate(updates);
    if (m_starting) {
        run(cb, m_alpha, 1, true);
        precondition(cb, true);
        m_starting = false;
        m_fresh = false;
    }
    for (int i = 0; i < count; ++i) {
        run(cb, m_product, m_slices, false);
        run(cb, m_alpha, 1, false);
        precondition(cb, false);
    }
    QRhiReadbackResult result;
    updates = m_rhi->nextResourceUpdateBatch();
    const auto lanes = static_cast<std::size_t>(m_lanes);
    const auto bytes = static_cast<quint32>(kStateValues * lanes * kFloat);
    updates->readBackBuffer(m_state.get(), 0, bytes, &result);
    cb->resourceUpdate(updates);
    if (m_rhi->endOffscreenFrame() != QRhi::FrameOpSuccess ||
        result.data.size() != static_cast<qsizetype>(bytes)) {
        return failure("The GPU stopped answering.");
    }
    m_iterationSeconds =
        std::chrono::duration<double>(std::chrono::steady_clock::now() - begin).count() / count;

    std::array<float, kStateValues * core::kMostLanes> state{};
    std::memcpy(state.data(), result.data.constData(), bytes);
    Progress progress;
    float iterations = 0.0F;
    for (std::size_t l = 0; l < lanes; ++l) {
        progress.residual.at(l) =
            std::sqrt(static_cast<double>(state.at((kResidualAt * lanes) + l)));
        progress.indefinite = progress.indefinite || state.at((kIndefiniteAt * lanes) + l) > 0.0F;
        const float done = state.at((kIterationsAt * lanes) + l);
        iterations = std::max(iterations, done - m_done.at(l));
        m_done.at(l) = done;
    }
    progress.iterations = static_cast<int>(iterations);
    return progress;
}

core::Expected<void> GpuMatrix::takeSolution(std::span<float> x)
{
    const auto data = download(m_x.get(), static_cast<quint32>(x.size_bytes()));
    if (!data) {
        return tl::unexpected(data.error());
    }
    std::memcpy(x.data(), data->constData(), x.size_bytes());
    m_fresh = true;
    return {};
}

} // namespace

struct GpuSolver::Impl
{
    std::vector<Backend> backends;
    std::unique_ptr<QOffscreenSurface> surface;
    std::string name;
};

GpuSolver::GpuSolver(std::optional<Backend> only)
    : m_impl(std::make_unique<Impl>())
{
    m_impl->backends = only ? std::vector{*only} : planBackends(currentPlatform(), {}).attempts;
#if QT_CONFIG(opengl)
    // The surface belongs to the thread of the interface.
    if (std::ranges::find(m_impl->backends, Backend::OpenGL) != m_impl->backends.end() &&
        QCoreApplication::instance() != nullptr &&
        QThread::currentThread() == QCoreApplication::instance()->thread()) {
        QSurfaceFormat format = QSurfaceFormat::defaultFormat();
        format.setVersion(4, 3);
        format.setProfile(QSurfaceFormat::CoreProfile);
        m_impl->surface.reset(QRhiGles2InitParams::newFallbackSurface(format));
    }
#endif
}

GpuSolver::~GpuSolver()
{
    // The last owner may be the thread of the analysis.
    if (m_impl->surface && QThread::currentThread() != m_impl->surface->thread()) {
        m_impl->surface.release()->deleteLater();
    }
}

core::Expected<std::unique_ptr<core::AcceleratedMatrix>>
GpuSolver::load(const core::SlicedMatrix& matrix, const core::RunControl& control)
{
    QString error = QStringLiteral("No GPU was found.");
    for (const Backend backend : m_impl->backends) {
        if (control.cancelled()) {
            return core::makeCancelled();
        }
        QString why;
        detail::ComputeDevice device =
            detail::openComputeDevice(backend, m_impl->surface.get(), &why);
        if (!device.rhi) {
            error = why;
            continue;
        }
        const std::string name = device.rhi->driverInfo().deviceName.toStdString();
        auto loaded = std::make_unique<GpuMatrix>(std::move(device));
        if (auto done = loaded->load(matrix, control); !done) {
            return tl::unexpected(done.error()); // another backend, the same card
        }
        m_impl->name = name.empty() ? std::string(backendDisplayName(backend)) : name;
        return loaded;
    }
    return core::makeError(error.toStdString());
}

std::string GpuSolver::name() const
{
    return m_impl->name;
}

} // namespace fem::render
