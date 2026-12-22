// Feature 027 (design §5.7): the contacts of the surfaces through
// OpenCASCADE (BRepAlgoAPI_Section on the pairs whose boxes touch).

#include <fem/geom/surface_contacts.hpp>

namespace fem::geom {

std::vector<SurfaceContact> surfaceContacts(const Drawing& /*drawing*/,
                                            std::span<const EntityId> /*surfaces*/,
                                            std::span<const EntityId> /*sweptSolids*/,
                                            double /*tol*/)
{
    // T07 finds them.
    return {};
}

} // namespace fem::geom
