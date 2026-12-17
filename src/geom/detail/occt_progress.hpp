#pragma once

// Feature 020 (design §5.2, REQ-020-06): the progress of OpenCASCADE
// reported through a CadProgress, and its cancellation.

#include <fem/geom/cad_exchange.hpp>

#include <Message_ProgressIndicator.hxx>
#include <Message_ProgressScope.hxx>

#include <algorithm>

namespace fem::geom::detail {

// Maps the position of OpenCASCADE (0 to 1) onto [from, to] of `progress`,
// and stops the work once `progress` is stopped. Made with `new`, owned by
// an occ::handle, as OpenCASCADE wants.
class OcctProgress final : public Message_ProgressIndicator
{
public:
    OcctProgress(const CadProgress& progress, double from, double to)
        : m_progress(progress)
        , m_from(from)
        , m_to(to)
    {}

    bool UserBreak() override { return m_progress.stopped(); }

    void Show(const Message_ProgressScope& /*scope*/, const bool /*isForce*/) override
    {
        m_progress(m_from + ((m_to - m_from) * std::clamp(GetPosition(), 0.0, 1.0)));
    }

private:
    const CadProgress& m_progress;
    double m_from;
    double m_to;
};

} // namespace fem::geom::detail
