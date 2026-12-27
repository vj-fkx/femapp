#include <fem/core/transient_analysis.hpp>

namespace fem::core {

Expected<Damping> rayleighFrom(double /*frequency1*/, double /*ratio1*/, double /*frequency2*/,
                               double /*ratio2*/)
{
    return makeError("The transient analysis is not there yet (034 T02).");
}

Expected<TransientResult> runTransient(const Model& /*structure*/,
                                       const std::vector<LoadPart>& /*parts*/,
                                       const TransientOptions& /*options*/)
{
    return makeError("The transient analysis is not there yet (034 T02).");
}

} // namespace fem::core
