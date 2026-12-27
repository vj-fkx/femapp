#include <fem/core/modal_analysis.hpp>

namespace fem::core {

Expected<ModalResult> runModal(const Model& /*model*/, const ModalOptions& /*options*/)
{
    return makeError("The modal analysis is not available yet.");
}

} // namespace fem::core
