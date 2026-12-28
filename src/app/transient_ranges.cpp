#include "transient_ranges.hpp"

#include <fem/core/solid_fields.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <future>
#include <limits>
#include <thread>
#include <variant>

namespace fem::app {

namespace {

const std::vector<core::TransientFrame>* framesOf(const setup::AnalysisResult& result)
{
    const auto* transient = std::get_if<core::TransientResult>(&result.data);
    return transient != nullptr && !transient->frames.empty() ? &transient->frames : nullptr;
}

TransientRanges::Key normalized(TransientRanges::Key key)
{
    if (!core::isPlaneQuantity(key.quantity)) {
        key.averaging = core::Averaging::Nodal;
    }
    if (!core::isPlaneQuantity(key.quantity) || core::isShellQuantity(key.quantity)) {
        key.side = core::ShellSide::Top; // the same at every side
    }
    return key;
}

// The smallest and largest of what was added; infinite before.
struct Bounds
{
    double min = std::numeric_limits<double>::infinity();
    double max = -std::numeric_limits<double>::infinity();

    void add(double value)
    {
        if (std::isfinite(value)) {
            min = std::min(min, value);
            max = std::max(max, value);
        }
    }
    void add(const Bounds& other)
    {
        min = std::min(min, other.min);
        max = std::max(max, other.max);
    }
};

// What one worker found over its instants.
struct Partial
{
    double largest = 0.0;
    std::vector<Bounds> ranges; // per key
};

// The corners of the 2D and 3D elements, the same in every instant, and
// their nodes, once each.
struct Continuum
{
    core::PlaneCorners planes;
    core::SolidCorners solids;
    std::vector<core::NodeIndex> nodes;
};

Continuum continuumOf(const core::StaticResult& state)
{
    Continuum out{
        .planes = core::planeCorners(state), .solids = core::solidCorners(state), .nodes = {}};
    out.nodes = out.planes.nodes;
    out.nodes.insert(out.nodes.end(), out.solids.nodes.begin(), out.solids.nodes.end());
    std::ranges::sort(out.nodes);
    const auto [first, last] = std::ranges::unique(out.nodes);
    out.nodes.erase(first, last);
    return out;
}

void addInstant(Partial& out, const core::StaticResult& state, const Continuum& continuum,
                std::span<const TransientRanges::Key> keys)
{
    // One thread: the instants are shared among the workers.
    const core::ResultFields fields = core::fieldsOf(state);
    const core::ShapeSamples shape =
        core::sampleShape(fields, {.perBeam = 0, .threads = 1, .frames = false});
    const auto displacement = [&](const Eigen::Vector3d& d) {
        if (const double size = d.norm(); std::isfinite(size)) {
            out.largest = std::max(out.largest, size);
        }
    };
    std::ranges::for_each(shape.displacements, displacement);
    for (const core::NodeIndex node : continuum.nodes) {
        if (const auto n = static_cast<std::size_t>(node); n < state.displacements.size()) {
            displacement(state.displacements[n]);
        }
    }
    for (std::size_t k = 0; k < keys.size(); ++k) {
        Bounds& range = out.ranges[k];
        if (!shape.positions.empty()) {
            const core::FieldSamples field = core::sampleField(fields, shape, keys[k].quantity, 1);
            std::ranges::for_each(field.values, [&](double v) { range.add(v); });
        }
        // Their extremes are 0 without a value (a bar force): the values.
        const auto addCorners = [&](const auto& field) {
            if (std::ranges::any_of(field.values, [](float v) { return std::isfinite(v); })) {
                range.add(field.min.value);
                range.add(field.max.value);
            }
        };
        if (continuum.planes.count() > 0) {
            addCorners(core::planeField(state, continuum.planes, keys[k].quantity,
                                        keys[k].averaging, 1, keys[k].side));
        }
        if (continuum.solids.count() > 0) {
            addCorners(
                core::solidField(state, continuum.solids, keys[k].quantity, keys[k].averaging, 1));
        }
    }
}

} // namespace

int instantCount(const setup::AnalysisResult& result)
{
    const auto* frames = framesOf(result);
    return frames != nullptr ? static_cast<int>(frames->size()) : 0;
}

std::optional<double> instantTime(const setup::AnalysisResult& result, int index)
{
    const auto* frames = framesOf(result);
    if (frames == nullptr) {
        return std::nullopt;
    }
    const int last = static_cast<int>(frames->size()) - 1;
    return (*frames)[static_cast<std::size_t>(std::clamp(index, 0, last))].time;
}

std::vector<const core::StaticResult*> sampledInstants(const setup::AnalysisResult& result,
                                                       int most)
{
    std::vector<const core::StaticResult*> out;
    const auto* frames = framesOf(result);
    if (frames == nullptr) {
        if (const core::StaticResult* solved = setup::staticOf(result)) {
            out.push_back(solved);
        }
        return out;
    }
    const std::size_t count = std::min(frames->size(), static_cast<std::size_t>(std::max(most, 1)));
    for (std::size_t k = 1; k <= count; ++k) {
        out.push_back(&(*frames)[k * frames->size() / count - 1].state);
    }
    return out;
}

TransientRanges::TransientRanges(std::shared_ptr<const setup::AnalysisResult> result)
    : m_result(std::move(result))
{}

const std::pair<TransientRanges::Key, TransientRanges::Range>* TransientRanges::known(Key key) const
{
    const auto found = std::ranges::find(m_ranges, key, &std::pair<Key, Range>::first);
    return found != m_ranges.end() ? &*found : nullptr;
}

bool TransientRanges::find(std::span<const Key> keys, const std::atomic<bool>* cancel)
{
    const std::scoped_lock lock(m_mutex);
    std::vector<Key> wanted;
    for (const Key& each : keys) {
        const Key key = normalized(each);
        if (known(key) == nullptr && std::ranges::find(wanted, key) == wanted.end()) {
            wanted.push_back(key);
        }
    }
    const auto* frames = framesOf(*m_result);
    if (frames == nullptr || (wanted.empty() && m_largest)) {
        return true;
    }
    const Continuum continuum = continuumOf(frames->front().state);
    std::atomic<std::size_t> next{0};
    const auto work = [&] {
        Partial out;
        out.ranges.resize(wanted.size());
        for (std::size_t i = next++; i < frames->size(); i = next++) {
            if (cancel != nullptr && *cancel) {
                break;
            }
            addInstant(out, (*frames)[i].state, continuum, wanted);
        }
        return out;
    };
    // One core is left to the interface.
    const std::size_t cores = std::max(2U, std::thread::hardware_concurrency()) - 1U;
    std::vector<std::future<Partial>> others;
    for (std::size_t k = 1; k < std::min(cores, frames->size()); ++k) {
        others.push_back(std::async(std::launch::async, work));
    }
    Partial total = work();
    for (std::future<Partial>& other : others) {
        const Partial part = other.get();
        total.largest = std::max(total.largest, part.largest);
        for (std::size_t k = 0; k < wanted.size(); ++k) {
            total.ranges[k].add(part.ranges[k]);
        }
    }
    if (cancel != nullptr && *cancel) {
        return false;
    }
    ++m_passes;
    m_largest = total.largest;
    for (std::size_t k = 0; k < wanted.size(); ++k) {
        const Bounds& found = total.ranges[k];
        m_ranges.emplace_back(wanted[k], found.min <= found.max
                                             ? Range(std::pair{found.min, found.max})
                                             : std::nullopt);
    }
    return true;
}

double TransientRanges::largestDisplacement() const
{
    const std::scoped_lock lock(m_mutex);
    return m_largest.value_or(0.0);
}

std::optional<std::pair<double, double>> TransientRanges::range(Key key) const
{
    const std::scoped_lock lock(m_mutex);
    const auto* found = known(normalized(key));
    return found != nullptr ? found->second : std::nullopt;
}

int TransientRanges::passes() const
{
    const std::scoped_lock lock(m_mutex);
    return m_passes;
}

} // namespace fem::app
