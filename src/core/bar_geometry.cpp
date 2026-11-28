#include "detail/model_validation.hpp"

#include <fem/core/bar_geometry.hpp>
#include <fem/core/beam_iso.hpp>
#include <fem/core/beam_state.hpp>

#include <cstddef>
#include <limits>
#include <utility>

namespace fem::core {

namespace {

// The most nodal dofs of a 3-node beam: 3 nodes, 7 dofs (with warping).
constexpr std::size_t kIsoValues = 21;

} // namespace

ResultFields ModelGeometry::fields() const
{
    return ResultFields{.mesh = mesh,
                        .displacements = zeros,
                        .rotations = zeros,
                        .beams = beams,
                        .axialForce = axialForce,
                        .mode = false};
}

Expected<ModelGeometry> geometryOf(const Model& model)
{
    if (!model.mesh) {
        return makeError("the model has no mesh.");
    }
    const Mesh& mesh = *model.mesh;
    const detail::Validation validation = detail::validateModel(model);
    const detail::ValidationTables& tables = validation.tables;
    const auto count = static_cast<std::size_t>(mesh.elementCount());
    ModelGeometry out;
    out.mesh = model.mesh;
    out.beams.resize(count);
    out.axialForce.assign(count, std::numeric_limits<double>::quiet_NaN());
    out.zeros.assign(static_cast<std::size_t>(mesh.nodeCount()), Eigen::Vector3d::Zero());
    out.sections.resize(count);
    for (std::size_t e = 0; e < count; ++e) {
        const int owner = e < tables.owner.size() ? tables.owner[e] : detail::kNoAssignment;
        if (owner == detail::kNoAssignment) {
            continue;
        }
        const Assignment& assignment = model.assignments[static_cast<std::size_t>(owner)];
        const auto element = static_cast<ElementIndex>(e);
        const auto nodes = mesh.elementNodes(element);
        if (!detail::isBeam(assignment.kind)) {
            out.axialForce[e] = 0.0; // a truss
            out.sections[e] = assignment.section;
            continue;
        }
        const auto setup = detail::beamSetup(model, element, tables);
        if (!setup) {
            continue;
        }
        const BeamData& beam = setup->data;
        BeamResult::Data data;
        data.length = setup->length;
        data.axes = beam.axes;
        data.beam = beam;
        data.planar = assignment.kind == ElementKind::Beam2D;
        const Eigen::Vector3d start = mesh.nodeCoordinates(nodes[0]);
        data.origin = start + beam.offsets[0];
        if (setup->isoparametric) {
            ElementNodes isoNodes;
            isoNodes.type = ElementType::Line3;
            isoNodes.count = 3;
            for (std::size_t k = 0; k < 3; ++k) {
                isoNodes.x.at(k) = mesh.nodeCoordinates(nodes[k]);
            }
            data.iso = std::make_shared<const IsoBeamData>(IsoBeamData{
                .beam = beam, .reference = setup->reference, .roll = setup->roll, .loads = {}});
            data.isoNodes = isoNodes;
            data.isoValues.assign(kIsoValues, 0.0);
        } else if (beam.arcLength > 0.0) {
            // An arc: its placement follows the circle; the state at its
            // ends, zero, of the size the exact element reads.
            data.exact = true;
            data.ends =
                StateBarVector::Zero(Eigen::Index{2} * Eigen::Index{stateDofs(beam, data.planar)});
        }
        out.beams[e].emplace(std::move(data));
        out.sections[e] = assignment.section;
    }
    return out;
}

} // namespace fem::core
