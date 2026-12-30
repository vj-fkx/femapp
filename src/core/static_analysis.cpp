#include "detail/instability.hpp"
#include "detail/model_validation.hpp"
#include "detail/static_stages.hpp"

#include <fem/core/assembler.hpp>
#include <fem/core/beam_element.hpp>
#include <fem/core/beam_iso.hpp>
#include <fem/core/beam_loads.hpp>
#include <fem/core/beam_result.hpp>
#include <fem/core/beam_state.hpp>
#include <fem/core/dof_map.hpp>
#include <fem/core/element_formulation.hpp>
#include <fem/core/element_type.hpp>
#include <fem/core/iterative_solver.hpp>
#include <fem/core/linear_solver.hpp>
#include <fem/core/plane_element.hpp>
#include <fem/core/solid_element.hpp>
#include <fem/core/static_analysis.hpp>
#include <fem/core/truss_element.hpp>
#include <fem/platform/system_memory.hpp>

#include <tbb/blocked_range.h>
#include <tbb/info.h>
#include <tbb/parallel_for.h>
#include <tbb/task_arena.h>

#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <bit>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <iterator>
#include <limits>
#include <map>
#include <memory>
#include <mutex>
#include <numbers>
#include <optional>
#include <set>
#include <span>
#include <string>
#include <string_view>
#include <utility>

namespace fem::core {

namespace {

constexpr double kNoStiffness = 1e-12;  // of the largest diagonal entry
constexpr double kAxisTolerance = 1e-9; // of the model size (REQ-024-13)

using detail::kNoAssignment;
using detail::quoted;

// Per element: EA, imposed strain and weight; zero for elements that are not
// bars (design 007 Â§5.1).
std::vector<BarData> barData(const Model& model, const detail::ValidationTables& tables)
{
    const Mesh& mesh = *model.mesh;
    std::vector<BarData> bars(static_cast<std::size_t>(mesh.elementCount()));
    for (std::size_t e = 0; e < bars.size(); ++e) {
        const int owner = tables.owner[e];
        if (owner == kNoAssignment) {
            continue;
        }
        const Assignment& assignment = model.assignments[static_cast<std::size_t>(owner)];
        const Material& material = *model.findMaterial(assignment.material);
        const double area = detail::sectionArea(*model.findSection(assignment.section));
        bars[e].axialStiffness = material.youngsModulus.value_or(0.0) * area;
        bars[e].massPerLength = material.density.value_or(0.0) * area;
        if (model.gravity) {
            bars[e].weight = material.density.value_or(0.0) * area * *model.gravity;
        }
    }
    for (const TemperatureChange& change : model.temperatureChanges) {
        for (const ElementIndex element :
             resolve(mesh, change.elements).value_or(std::vector<ElementIndex>{})) {
            const int owner = tables.owner[static_cast<std::size_t>(element)];
            if (owner != kNoAssignment) {
                const auto& name = model.assignments[static_cast<std::size_t>(owner)].material;
                const double alpha = model.findMaterial(name)->thermalExpansion.value_or(0.0);
                bars[static_cast<std::size_t>(element)].imposedStrain += alpha * change.deltaT;
            }
        }
    }
    for (const InitialStrain& initial : model.initialStrains) {
        for (const ElementIndex element :
             resolve(mesh, initial.elements).value_or(std::vector<ElementIndex>{})) {
            if (tables.owner[static_cast<std::size_t>(element)] != kNoAssignment) {
                bars[static_cast<std::size_t>(element)].imposedStrain += initial.strain;
            }
        }
    }
    return bars;
}

using detail::Beams;

// ADR 0023: the outward normal and the tangent (z x n) of side `side` of a
// 2D element, from the order of its vertices and the sign of its area.
std::pair<Eigen::Vector2d, Eigen::Vector2d> sideAxes(const Mesh& mesh, ElementIndex element,
                                                     int side)
{
    const auto nodes = mesh.elementNodes(element);
    const int n = elementTypeInfo(mesh.elementType(element)).vertexCount;
    double area = 0.0;
    for (int k = 0; k < n; ++k) {
        const Eigen::Vector3d a = mesh.nodeCoordinates(nodes[static_cast<std::size_t>(k)]);
        const Eigen::Vector3d b =
            mesh.nodeCoordinates(nodes[static_cast<std::size_t>((k + 1) % n)]);
        area += a.x() * b.y() - b.x() * a.y();
    }
    const Eigen::Vector3d a = mesh.nodeCoordinates(nodes[static_cast<std::size_t>(side)]);
    const Eigen::Vector3d b = mesh.nodeCoordinates(nodes[static_cast<std::size_t>((side + 1) % n)]);
    const Eigen::Vector2d t = Eigen::Vector2d(b.x() - a.x(), b.y() - a.y()).normalized();
    const Eigen::Vector2d normal =
        area >= 0.0 ? Eigen::Vector2d(t.y(), -t.x()) : Eigen::Vector2d(-t.y(), t.x());
    return {normal, Eigen::Vector2d(-normal.y(), normal.x())};
}

// REQ-024-11: adds a traction to side `k` of an element; a side with tractions
// in both axes takes them all in global axes (the side is straight, so the
// normal is constant along it).
void addTraction(const Mesh& mesh, ElementIndex element, int k, PlaneSide& side, EdgeAxes loadAxes,
                 Eigen::Vector2d start, Eigen::Vector2d end)
{
    if (!side.loaded()) {
        side.tractionAxes = loadAxes;
    } else if (side.tractionAxes != loadAxes) {
        const std::pair<Eigen::Vector2d, Eigen::Vector2d> axes = sideAxes(mesh, element, k);
        const auto global = [&axes](const Eigen::Vector2d& v) {
            return Eigen::Vector2d(v.x() * axes.first + v.y() * axes.second);
        };
        if (side.tractionAxes == EdgeAxes::NormalTangent) {
            side.tractionStart = global(side.tractionStart);
            side.tractionEnd = global(side.tractionEnd);
        } else {
            start = global(start);
            end = global(end);
        }
        side.tractionAxes = EdgeAxes::Global;
    }
    side.tractionStart += start;
    side.tractionEnd += end;
}

// Design 024 §5.1: what each 2D element needs, from its PlaneAssignment, its
// material and the loads and springs on it; default values for the others.
std::vector<PlaneData> planeData(const Model& model, const detail::ValidationTables& tables)
{
    const Mesh& mesh = *model.mesh;
    const auto count = static_cast<std::size_t>(mesh.elementCount());
    std::vector<PlaneData> planes(count);
    if (!tables.planeState) {
        return planes;
    }
    std::vector<const Material*> materials(count, nullptr);
    for (std::size_t e = 0; e < count; ++e) {
        const int owner = tables.planeOwner[e];
        if (owner == kNoAssignment) {
            continue;
        }
        const PlaneAssignment& plane = model.planeAssignments[static_cast<std::size_t>(owner)];
        const Material* material = model.findMaterial(plane.material);
        materials[e] = material;
        PlaneData& data = planes[e];
        data.state = plane.state;
        data.quad = plane.quad;
        data.youngsModulus = material->youngsModulus.value_or(0.0);
        data.poissonsRatio = material->poissonsRatio.value_or(0.0);
        data.thickness = plane.state == PlaneState::PlaneStress ? plane.thickness : 1.0;
        data.integration = plane.integration; // REQ-028-10
        data.density = material->density.value_or(0.0);
        if (model.gravity) {
            data.bodyForce = material->density.value_or(0.0) * model.gravity->head<2>();
        }
    }
    const auto isPlane = [&tables](ElementIndex element) {
        return tables.planeOwner[static_cast<std::size_t>(element)] != kNoAssignment;
    };
    for (const TemperatureChange& change : model.temperatureChanges) {
        for (const ElementIndex element : detail::resolveBarsAndPlanes(mesh, change.elements)
                                              .value_or(std::vector<ElementIndex>{})) {
            if (isPlane(element)) {
                const auto e = static_cast<std::size_t>(element);
                planes[e].freeStrain +=
                    materials[e]->thermalExpansion.value_or(0.0) * change.deltaT;
            }
        }
    }
    for (const PlaneInitialStrain& initial : model.planeInitialStrains) {
        for (const ElementIndex element :
             resolve(mesh, initial.elements, 2).value_or(std::vector<ElementIndex>{})) {
            if (isPlane(element)) {
                PlaneTensor& strain = planes[static_cast<std::size_t>(element)].initialStrain;
                strain.xx += initial.strain.xx;
                strain.yy += initial.strain.yy;
                strain.xy += initial.strain.xy;
                strain.zz += initial.strain.zz;
            }
        }
    }
    // REQ-024-11: tractions on the sides.
    for (const EdgeLoad& load : model.edgeLoads) {
        for (std::size_t j = 0; j < load.sides.size(); ++j) {
            const auto element = mesh.findElement(load.sides[j].element);
            if (!element || !isPlane(*element)) {
                continue;
            }
            const int k = load.sides[j].side;
            PlaneSide& side =
                planes[static_cast<std::size_t>(*element)].sides.at(static_cast<std::size_t>(k));
            addTraction(mesh, *element, k, side, load.axes, load.start[j], load.end[j]);
        }
    }
    // REQ-024-14: springs on the sides (one set of axes per side, checked).
    for (const EdgeSpring& spring : model.edgeSprings) {
        for (const ElementSide& item : spring.sides) {
            const auto element = mesh.findElement(item.element);
            if (!element || !isPlane(*element)) {
                continue;
            }
            PlaneSide& side = planes[static_cast<std::size_t>(*element)].sides.at(
                static_cast<std::size_t>(item.side));
            side.springAxes = spring.axes;
            side.springStiffness += spring.stiffness;
        }
    }
    for (PlaneData& data : planes) {
        data.hasSides = std::ranges::any_of(
            data.sides, [](const PlaneSide& side) { return side.loaded() || side.sprung(); });
    }
    return planes;
}

// Design 025 §5.1: what each 3D element needs, from its SolidAssignment,
// its material and the loads and springs on its faces; default values for
// the others.
std::vector<SolidData> solidData(const Model& model, const detail::ValidationTables& tables)
{
    const Mesh& mesh = *model.mesh;
    const auto count = static_cast<std::size_t>(mesh.elementCount());
    std::vector<SolidData> solids;
    if (!tables.hasSolids) {
        return solids;
    }
    solids.resize(count);
    std::vector<const Material*> materials(count, nullptr);
    for (std::size_t e = 0; e < count; ++e) {
        const int owner = tables.solidOwner[e];
        if (owner == kNoAssignment) {
            continue;
        }
        const SolidAssignment& solid = model.solidAssignments[static_cast<std::size_t>(owner)];
        const Material* material = model.findMaterial(solid.material);
        materials[e] = material;
        SolidData& data = solids[e];
        data.hex = solid.hex;
        data.integration = solid.integration; // REQ-028-10
        data.youngsModulus = material->youngsModulus.value_or(0.0);
        data.poissonsRatio = material->poissonsRatio.value_or(0.0);
        data.density = material->density.value_or(0.0);
        if (model.gravity) {
            data.bodyForce = material->density.value_or(0.0) * *model.gravity;
        }
    }
    const auto isSolid = [&tables](ElementIndex element) {
        return tables.solidOwner[static_cast<std::size_t>(element)] != kNoAssignment;
    };
    // REQ-025-04: the temperature and the initial strains.
    for (const TemperatureChange& change : model.temperatureChanges) {
        for (const ElementIndex element : detail::resolveBarsAndPlanes(mesh, change.elements)
                                              .value_or(std::vector<ElementIndex>{})) {
            if (isSolid(element)) {
                const auto e = static_cast<std::size_t>(element);
                solids[e].freeStrain +=
                    materials[e]->thermalExpansion.value_or(0.0) * change.deltaT;
            }
        }
    }
    for (const SolidInitialStrain& initial : model.solidInitialStrains) {
        for (const ElementIndex element :
             resolve(mesh, initial.elements, 3).value_or(std::vector<ElementIndex>{})) {
            if (isSolid(element)) {
                SolidTensor& strain = solids[static_cast<std::size_t>(element)].initialStrain;
                strain.xx += initial.strain.xx;
                strain.yy += initial.strain.yy;
                strain.zz += initial.strain.zz;
                strain.xy += initial.strain.xy;
                strain.yz += initial.strain.yz;
                strain.zx += initial.strain.zx;
            }
        }
    }
    // REQ-025-11, 13: the loads and springs of the faces, in the element's
    // data (as the sides of the 024, ADR 0023).
    const auto faceOf = [&](const ElementFace& item) -> SolidFace* {
        const auto element = mesh.findElement(item.element);
        if (!element || !isSolid(*element)) {
            return nullptr;
        }
        return &solids[static_cast<std::size_t>(*element)].faces.at(
            static_cast<std::size_t>(item.face));
    };
    for (const FaceLoad& load : model.faceLoads) {
        for (const ElementFace& item : load.faces) {
            if (SolidFace* face = faceOf(item)) {
                if (load.kind == FaceLoad::Kind::Pressure) {
                    face->pressure += load.value.x();
                } else {
                    face->traction += load.value;
                }
            }
        }
    }
    for (const FaceSpring& spring : model.faceSprings) {
        for (const ElementFace& item : spring.faces) {
            if (SolidFace* face = faceOf(item)) {
                face->springAxes = spring.axes;
                face->spring += spring.stiffness;
            }
        }
    }
    for (SolidData& data : solids) {
        data.hasFaces = std::ranges::any_of(
            data.faces, [](const SolidFace& face) { return face.loaded() || face.sprung(); });
    }
    return solids;
}

// Design 035 §4.4: what each shell needs, from its ShellAssignment, its
// material and its loads and springs; nothing without shells.
std::vector<ShellData> shellData(const Model& model, const detail::ValidationTables& tables)
{
    const Mesh& mesh = *model.mesh;
    std::vector<ShellData> shells;
    if (!tables.hasShells) {
        return shells;
    }
    shells.resize(static_cast<std::size_t>(mesh.elementCount()));
    std::vector<double> expansion(shells.size(), 0.0);
    for (std::size_t e = 0; e < shells.size(); ++e) {
        const int owner = tables.shellOwner[e];
        if (owner == kNoAssignment) {
            continue;
        }
        const ShellAssignment& shell = model.shellAssignments[static_cast<std::size_t>(owner)];
        const Material& material = *model.findMaterial(shell.material);
        ShellData& data = shells[e];
        data.youngsModulus = material.youngsModulus.value_or(0.0);
        data.poissonsRatio = material.poissonsRatio.value_or(0.0);
        data.density = material.density.value_or(0.0);
        data.thickness = shell.thickness;
        data.reference = shell.reference;
        data.flip = shell.flip;
        expansion[e] = material.thermalExpansion.value_or(0.0);
        if (model.gravity) {
            data.bodyForce = data.density * *model.gravity;
        }
    }
    const auto apply = [&](const std::vector<ElementIndex>& elements, const auto& body) {
        for (const ElementIndex element : elements) {
            if (const auto e = static_cast<std::size_t>(element);
                tables.shellOwner[e] != kNoAssignment) {
                body(shells[e], expansion[e]);
            }
        }
    };
    const auto surfacesOf = [&mesh](const ElementTarget& target) {
        return resolve(mesh, target, 2).value_or(std::vector<ElementIndex>{});
    };
    for (const TemperatureChange& change : model.temperatureChanges) {
        apply(
            detail::resolveBarsAndPlanes(mesh, change.elements)
                .value_or(std::vector<ElementIndex>{}),
            [&change](ShellData& data, double alpha) { data.freeStrain += alpha * change.deltaT; });
    }
    for (const ShellGradient& gradient : model.shellGradients) {
        apply(surfacesOf(gradient.elements), [&gradient](ShellData& data, double alpha) {
            data.freeCurvature += alpha * gradient.alongNormal;
        });
    }
    for (const ShellLoad& load : model.shellLoads) {
        apply(surfacesOf(load.elements), [&load](ShellData& data, double /*alpha*/) {
            if (load.kind == FaceLoad::Kind::Pressure) {
                data.pressure += load.value.x();
            } else {
                data.traction += load.value;
            }
        });
    }
    for (const ShellSpring& spring : model.shellSprings) {
        apply(surfacesOf(spring.elements), [&spring](ShellData& data, double /*alpha*/) {
            data.springAxes = spring.axes;
            data.spring += spring.stiffness;
        });
    }
    for (const ShellEdgeLoad& load : model.shellEdgeLoads) {
        for (const ElementSide& item : load.sides) {
            const auto element = mesh.findElement(item.element);
            if (!element) {
                continue;
            }
            ShellData& data = shells[static_cast<std::size_t>(*element)];
            ShellEdge& edge = data.edges.at(static_cast<std::size_t>(item.side));
            (load.axes == ShellEdgeAxes::Global ? edge.global : edge.local) += load.force;
            edge.moment += load.moment;
            data.hasEdges = data.hasEdges || edge.loaded();
        }
    }
    return shells;
}

// REQ-008d-03 (design 008d Â§5.2): the warping of each end of the beams with
// warping. By default continuous between ends whose tangents at a node are
// collinear, free otherwise; the WarpingEnd items override it.
void resolveWarping(const Model& model, Beams& beams)
{
    constexpr double kCollinear = 1e-6;
    const Mesh& mesh = *model.mesh;
    const auto count = beams.data.size();
    const auto warps = [&beams](std::size_t e) { return beams.data[e].warpingStiffness > 0.0; };
    const auto tangent = [&](std::size_t e, int end) {
        const BeamData& beam = beams.data[e];
        if (beams.isIso[e]) {
            // dx/dxi of the quadratic curve at xi = -1 and 1 (Gmsh order:
            // the ends, then the middle).
            const auto nodes = mesh.elementNodes(static_cast<ElementIndex>(e));
            const Eigen::Vector3d p = mesh.nodeCoordinates(nodes[0]) + beam.offsets[0];
            const Eigen::Vector3d q = mesh.nodeCoordinates(nodes[1]) + beam.offsets[1];
            const Eigen::Vector3d m = mesh.nodeCoordinates(nodes[2]);
            const Eigen::Vector3d d = end == 0 ? Eigen::Vector3d(-1.5 * p - 0.5 * q + 2.0 * m)
                                               : Eigen::Vector3d(0.5 * p + 1.5 * q - 2.0 * m);
            return Eigen::Vector3d(d.normalized());
        }
        return Eigen::Vector3d((end == 0 ? beam.axes : beam.endAxes).col(0));
    };
    std::vector<std::vector<std::pair<std::size_t, int>>> atNode(
        static_cast<std::size_t>(mesh.nodeCount()));
    for (std::size_t e = 0; e < count; ++e) {
        if (warps(e)) {
            const auto nodes = mesh.elementNodes(static_cast<ElementIndex>(e));
            atNode[static_cast<std::size_t>(nodes[0])].emplace_back(e, 0);
            atNode[static_cast<std::size_t>(nodes[1])].emplace_back(e, 1);
        }
    }
    for (const auto& ends : atNode) {
        for (const auto& [e, end] : ends) {
            bool collinear = false;
            for (const auto& [other, otherEnd] : ends) {
                if ((other != e || otherEnd != end) &&
                    tangent(e, end).cross(tangent(other, otherEnd)).norm() < kCollinear) {
                    collinear = true;
                }
            }
            BeamData& beam = beams.data[e];
            beam.warpingContinuous.at(static_cast<std::size_t>(end)) = collinear;
            beam.warpingSprings.at(static_cast<std::size_t>(end)) = 0.0;
        }
    }
    for (const WarpingEnd& item : model.warpingEnds) {
        for (const ElementIndex element :
             resolve(mesh, item.elements).value_or(std::vector<ElementIndex>{})) {
            const auto e = static_cast<std::size_t>(element);
            if (!warps(e)) {
                continue;
            }
            for (std::size_t end = 0; end < 2; ++end) {
                if ((end == 0 && item.end == BarEnd::End) ||
                    (end == 1 && item.end == BarEnd::Start)) {
                    continue;
                }
                BeamData& beam = beams.data[e];
                beam.warpingContinuous.at(end) = item.condition == WarpingCondition::Continuous;
                switch (item.condition) {
                case WarpingCondition::Free:
                case WarpingCondition::Continuous:
                    beam.warpingSprings.at(end) = 0.0;
                    break;
                case WarpingCondition::Restrained:
                    beam.warpingSprings.at(end) = kRigid;
                    break;
                case WarpingCondition::Elastic:
                    beam.warpingSprings.at(end) = item.stiffness;
                    break;
                }
            }
        }
    }
    // The isoparametric beams keep a copy of their data.
    for (std::size_t e = 0; e < count; ++e) {
        if (beams.isIso[e] && warps(e)) {
            beams.iso[e].beam.warpingSprings = beams.data[e].warpingSprings;
            beams.iso[e].beam.warpingContinuous = beams.data[e].warpingContinuous;
        }
    }
}

// With `secondOrder` (feature 008c) the straight beams use the exact element.
Beams beamData(const Model& model, const detail::ValidationTables& tables, bool secondOrder)
{
    const Mesh& mesh = *model.mesh;
    const auto count = static_cast<std::size_t>(mesh.elementCount());
    Beams beams;
    beams.data.resize(count);
    beams.loads.resize(count);
    beams.length.assign(count, 0.0);
    beams.exact.assign(count, false);
    beams.iso.resize(count);
    beams.isIso.assign(count, false);
    if (!tables.hasBeams) {
        return beams;
    }
    std::vector<SpanFrame> frames(count);
    std::vector<const Material*> materials(count, nullptr);
    std::vector<bool> isBeam(count, false);
    for (std::size_t e = 0; e < count; ++e) {
        const int owner = tables.owner[e];
        if (owner == kNoAssignment) {
            continue;
        }
        const Assignment& assignment = model.assignments[static_cast<std::size_t>(owner)];
        if (!detail::isBeam(assignment.kind)) {
            continue;
        }
        const auto setup = detail::beamSetup(model, static_cast<ElementIndex>(e), tables);
        if (!setup) {
            continue; // cannot happen after a clean validation
        }
        isBeam[e] = true;
        beams.data[e] = setup->data;
        beams.exact[e] = setup->data.warpingStiffness > 0.0 || setup->data.arcLength > 0.0 ||
                         (secondOrder && !setup->isoparametric);
        if (setup->isoparametric) {
            beams.isIso[e] = true;
            beams.iso[e] = {.beam = setup->data,
                            .reference = setup->reference,
                            .roll = setup->roll,
                            .loads = {}};
        }
        beams.length[e] = setup->length;
        frames[e] = setup->frame;
        materials[e] = model.findMaterial(assignment.material);
        if (model.gravity) {
            const double area = detail::sectionArea(*model.findSection(assignment.section));
            const Eigen::Vector3d weight =
                materials[e]->density.value_or(0.0) * area * *model.gravity;
            addDistributed(beams.loads[e], frames[e], Axes::Global, weight, weight, 0.0,
                           setup->length);
            beams.iso[e].loads.distributed.push_back({.axes = Axes::Global,
                                                      .startValue = weight,
                                                      .endValue = weight,
                                                      .from = 0.0,
                                                      .to = setup->length});
        }
    }
    // Every element of a target that is a beam.
    const auto forBeams = [&](const ElementTarget& target, const auto& action) {
        for (const ElementIndex element :
             resolve(mesh, target).value_or(std::vector<ElementIndex>{})) {
            if (isBeam[static_cast<std::size_t>(element)]) {
                action(static_cast<std::size_t>(element));
            }
        }
    };
    for (const TemperatureChange& change : model.temperatureChanges) {
        forBeams(change.elements, [&](std::size_t e) {
            const double strain = materials[e]->thermalExpansion.value_or(0.0) * change.deltaT;
            beams.loads[e].imposedStrain += strain;
            beams.iso[e].loads.imposedStrain += strain;
        });
    }
    for (const InitialStrain& initial : model.initialStrains) {
        forBeams(initial.elements, [&](std::size_t e) {
            beams.loads[e].imposedStrain += initial.strain;
            beams.iso[e].loads.imposedStrain += initial.strain;
        });
    }
    for (const TemperatureGradient& gradient : model.temperatureGradients) {
        forBeams(gradient.elements, [&](std::size_t e) {
            SpanLoads curvatures;
            addGradient(curvatures, frames[e], materials[e]->thermalExpansion.value_or(0.0),
                        gradient.alongY, gradient.alongZ);
            beams.loads[e].curvatureY += curvatures.curvatureY;
            beams.loads[e].curvatureZ += curvatures.curvatureZ;
            beams.iso[e].loads.curvatureY += curvatures.curvatureY;
            beams.iso[e].loads.curvatureZ += curvatures.curvatureZ;
        });
    }
    // REQ-008d-13: the point of the section where a load acts, from the
    // local axes of the user to the principal ones.
    const auto principalPoint = [&frames](std::size_t e, const Eigen::Vector2d& point) {
        const double c = std::cos(frames[e].principalAngle);
        const double s = std::sin(frames[e].principalAngle);
        return Eigen::Vector2d(c * point.x() + s * point.y(), -s * point.x() + c * point.y());
    };
    for (const DistributedLoad& load : model.distributedLoads) {
        forBeams(load.elements, [&](std::size_t e) {
            const Eigen::Vector2d point = load.point.value_or(Eigen::Vector2d::Zero());
            addDistributed(beams.loads[e], frames[e], load.axes, load.startValue, load.endValue,
                           positionOn(load.from, beams.length[e]),
                           positionOn(load.to, beams.length[e]), load.startTorque, load.endTorque,
                           point);
            beams.iso[e].loads.distributed.push_back(
                {.axes = load.axes,
                 .startValue = load.startValue,
                 .endValue = load.endValue,
                 .from = positionOn(load.from, beams.length[e]),
                 .to = positionOn(load.to, beams.length[e]),
                 .startTorque = load.startTorque,
                 .endTorque = load.endTorque,
                 .point = principalPoint(e, point)});
        });
    }
    for (const ConcentratedLoad& load : model.concentratedLoads) {
        forBeams(load.elements, [&](std::size_t e) {
            const Eigen::Vector2d point = load.point.value_or(Eigen::Vector2d::Zero());
            addConcentrated(beams.loads[e], frames[e], load.axes, load.force, load.moment,
                            positionOn(load.at, beams.length[e]), point);
            beams.iso[e].loads.concentrated.push_back({.axes = load.axes,
                                                       .force = load.force,
                                                       .moment = load.moment,
                                                       .at = positionOn(load.at, beams.length[e]),
                                                       .point = principalPoint(e, point)});
        });
    }
    for (std::size_t e = 0; e < count; ++e) {
        if (isBeam[e] && !beams.exact[e] && !beams.isIso[e]) {
            beams.data[e].fixedEndLoads =
                equivalentLoads(beams.data[e], beams.length[e], beams.loads[e]);
        }
    }
    resolveWarping(model, beams);
    return beams;
}

ReferencePoint pointOf(const BeamForces& f)
{
    return {.n = f.n, .vy = f.vy, .vz = f.vz, .t = f.t, .my = f.my, .mz = f.mz};
}

std::string issueList(const std::vector<ModelIssue>& issues)
{
    std::string message = issues.size() == 1
                              ? std::string("The model has 1 problem:")
                              : "The model has " + std::to_string(issues.size()) + " problems:";
    for (const ModelIssue& issue : issues) {
        message += "\n- " + issue.message;
    }
    return message;
}

std::string dofLabel(const Mesh& mesh, const DofMap& dofs, DofIndex dof)
{
    return "the node " + std::to_string(mesh.nodeId(dofs.nodeOf(dof))) + " in " +
           std::string(dofName(dofs.typeOf(dof)));
}

} // namespace

namespace detail {

StaticProblem::StaticProblem(const Model& model, StaticOptions options)
    : m_model(model)
    , m_options(std::move(options))
{}

StaticProblem::~StaticProblem() = default;

Expected<std::unique_ptr<StaticProblem>>
StaticProblem::prepare(const Model& model, const StaticOptions& options, bool secondOrder)
{
    if (!model.mesh) {
        return makeError(issueList({{.message = "The model has no mesh."}}));
    }
    // The constructor is private: no make_unique.
    std::unique_ptr<StaticProblem> problem(new StaticProblem(model, options));
    StaticProblem& p = *problem;
    p.m_validation = validateModel(model);
    // REQ-025-08: the warnings do not keep the model from being solved.
    std::vector<ModelIssue> errors;
    std::ranges::copy_if(p.m_validation.issues, std::back_inserter(errors),
                         [](const ModelIssue& issue) { return !issue.warning; });
    if (!errors.empty()) {
        return makeError(issueList(errors));
    }
    const ValidationTables& tables = p.m_validation.tables;
    const Mesh& mesh = *model.mesh;
    const auto elementCount = static_cast<std::size_t>(mesh.elementCount());

    // Bars and beams, and their sets, one per kind.
    p.m_bars = barData(model, tables);
    p.m_beams = beamData(model, tables, secondOrder);
    p.m_negative.assign(elementCount, 0);
    p.m_kindOf.assign(elementCount, ElementKind::Truss3D);
    // The exact beams (design 008b Â§5.3, 008d Â§5.2): a set per kind and pair
    // of continuous warping ends, since the ends decide the dofs. The same
    // for the isoparametric ones, with or without warping (design 008d Â§5.3).
    std::map<int, std::vector<ElementIndex>> exactMembers;
    std::map<int, std::vector<ElementIndex>> isoMembers;
    const auto isoKey = [&p](ElementKind kind, std::size_t e) {
        const BeamData& beam = p.m_beams.data[e];
        const auto& continuous = beam.warpingContinuous;
        return 8 * static_cast<int>(kind) + 4 * (beam.warpingStiffness > 0.0 ? 1 : 0) +
               2 * (continuous[0] ? 1 : 0) + (continuous[1] ? 1 : 0);
    };
    const auto exactKey = [&p](ElementKind kind, std::size_t e) {
        const auto& continuous = p.m_beams.data[e].warpingContinuous;
        return 4 * static_cast<int>(kind) + 2 * (continuous[0] ? 1 : 0) + (continuous[1] ? 1 : 0);
    };
    for (ElementIndex element = 0; element < mesh.elementCount(); ++element) {
        const auto e = static_cast<std::size_t>(element);
        const int owner = tables.owner[e];
        if (owner != kNoAssignment) {
            const auto kind = model.assignments[static_cast<std::size_t>(owner)].kind;
            p.m_kindOf[e] = kind;
            if (p.m_beams.isIso[e]) {
                isoMembers[isoKey(kind, e)].push_back(element);
            } else if (p.m_beams.exact[e]) {
                exactMembers[exactKey(kind, e)].push_back(element);
            } else {
                p.m_members.at(static_cast<std::size_t>(kind)).push_back(element);
            }
        }
    }
    p.m_formulations.push_back(std::make_unique<TrussElement>(ElementKind::Truss2D, p.m_bars));
    p.m_formulations.push_back(std::make_unique<TrussElement>(ElementKind::Truss3D, p.m_bars));
    p.m_formulations.push_back(std::make_unique<BeamElement>(ElementKind::Beam2D, p.m_beams.data));
    p.m_formulations.push_back(std::make_unique<BeamElement>(ElementKind::Beam3D, p.m_beams.data));
    for (std::size_t k = 0; k < p.m_members.size(); ++k) {
        if (!p.m_members.at(k).empty()) {
            p.m_sets.push_back(
                {.elements = p.m_members.at(k), .formulation = p.m_formulations.at(k).get()});
        }
    }
    p.m_isoMembers.reserve(isoMembers.size());
    for (auto& [key, elements] : isoMembers) {
        p.m_isoMembers.push_back(std::move(elements));
        const std::array<bool, 2> continuous = {(key / 2) % 2 == 1, key % 2 == 1};
        p.m_formulations.push_back(std::make_unique<IsoBeamElement>(
            static_cast<ElementKind>(key / 8), p.m_beams.iso, (key / 4) % 2 == 1, continuous));
        p.m_sets.push_back(
            {.elements = p.m_isoMembers.back(), .formulation = p.m_formulations.back().get()});
    }
    // Feature 024: the 2D elements, one set (design 024 §5.1); the inactive
    // elements are in no set.
    p.m_planes = planeData(model, tables);
    for (ElementIndex element = 0; element < mesh.elementCount(); ++element) {
        if (tables.planeOwner[static_cast<std::size_t>(element)] != kNoAssignment) {
            p.m_planeMembers.push_back(element);
        }
    }
    if (!p.m_planeMembers.empty()) {
        p.m_formulations.push_back(std::make_unique<PlaneElement>(p.m_planes));
        p.m_sets.push_back(
            {.elements = p.m_planeMembers, .formulation = p.m_formulations.back().get()});
    }
    // Feature 025: the 3D elements, one set (design 025 §5.1).
    p.m_solids = solidData(model, tables);
    for (ElementIndex element = 0; element < mesh.elementCount(); ++element) {
        if (tables.solidOwner[static_cast<std::size_t>(element)] != kNoAssignment) {
            p.m_solidMembers.push_back(element);
        }
    }
    if (!p.m_solidMembers.empty()) {
        p.m_formulations.push_back(std::make_unique<SolidElement>(p.m_solids));
        p.m_sets.push_back(
            {.elements = p.m_solidMembers, .formulation = p.m_formulations.back().get()});
    }
    // Feature 035: the shells, one set.
    p.m_shells = shellData(model, tables);
    for (ElementIndex element = 0; element < mesh.elementCount(); ++element) {
        if (tables.shellOwner[static_cast<std::size_t>(element)] != kNoAssignment) {
            p.m_shellMembers.push_back(element);
        }
    }
    if (!p.m_shellMembers.empty()) {
        p.m_formulations.push_back(std::make_unique<ShellElement>(p.m_shells));
        p.m_sets.push_back(
            {.elements = p.m_shellMembers, .formulation = p.m_formulations.back().get()});
    }
    p.m_exactMembers.reserve(exactMembers.size());
    for (auto& [key, elements] : exactMembers) {
        p.m_exactMembers.push_back(std::move(elements));
        const std::array<bool, 2> continuous = {(key / 2) % 2 == 1, key % 2 == 1};
        p.m_formulations.push_back(
            std::make_unique<ExactBeamElement>(static_cast<ElementKind>(key / 4), p.m_beams.data,
                                               p.m_beams.loads, p.m_negative, continuous));
        p.m_sets.push_back(
            {.elements = p.m_exactMembers.back(), .formulation = p.m_formulations.back().get()});
    }

    // Dofs, supports and loads; validation guarantees every dof exists.
    p.m_dofs = DofMap::build(mesh, p.m_sets);
    for (const Restraint& restraint : model.restraints) {
        for (const NodeIndex node :
             resolve(mesh, restraint.nodes).value_or(std::vector<NodeIndex>{})) {
            if (auto prescribed = p.m_dofs.prescribe(node, restraint.dof, restraint.value);
                !prescribed) {
                return tl::unexpected(prescribed.error());
            }
        }
    }
    // Feature 036 (ADR 0034): the dofs that follow the 3D elements; a support
    // of the same dof wins (DofMap::tie).
    for (const NodeTie& tie : tables.ties) {
        std::vector<DofTerm> terms;
        terms.reserve(tie.terms.size());
        for (const TieTerm& term : tie.terms) {
            if (const auto dof = p.m_dofs.find(term.node, term.dof)) {
                terms.push_back({.dof = *dof, .factor = term.factor});
            }
        }
        if (const auto dof = p.m_dofs.find(tie.node, tie.dof)) {
            p.m_dofs.tie(*dof, std::move(terms));
        }
    }
    // REQ-024-13: in an axisymmetric model the nodes on the axis cannot
    // move radially; not a support of the user.
    if (tables.planeState == PlaneState::Axisymmetric) {
        const double tolerance = kAxisTolerance * detail::modelSize(mesh);
        for (NodeIndex node = 0; node < mesh.nodeCount(); ++node) {
            const auto dof = p.m_dofs.find(node, DofType::U);
            if (dof && !p.m_dofs.isPrescribed(*dof) &&
                std::abs(mesh.nodeCoordinates(node).x()) <= tolerance &&
                (p.m_dofs.maskOf(node) & mask(DofType::RZ)) == 0) {
                (void)p.m_dofs.prescribe(node, DofType::U, 0.0);
            }
        }
    }
    constexpr std::array<DofType, 6> kNodeDofs = {DofType::U,  DofType::V,  DofType::W,
                                                  DofType::RX, DofType::RY, DofType::RZ};
    // REQ-024-14: the nodal springs, per dof (where the dof exists).
    p.m_springs.assign(static_cast<std::size_t>(p.m_dofs.size()), 0.0);
    for (const NodalSpring& spring : model.nodalSprings) {
        Eigen::Matrix<double, 6, 1> stiffness;
        stiffness << spring.translational, spring.rotational;
        for (const NodeIndex node :
             resolve(mesh, spring.nodes).value_or(std::vector<NodeIndex>{})) {
            for (std::size_t k = 0; k < kNodeDofs.size(); ++k) {
                const double value = stiffness(static_cast<Eigen::Index>(k));
                if (const auto dof = p.m_dofs.find(node, kNodeDofs.at(k)); value != 0.0 && dof) {
                    p.m_springs[static_cast<std::size_t>(*dof)] += value;
                }
            }
        }
    }
    // REQ-033-09: the nodal masses, per dof (where the dof exists).
    p.m_masses.assign(static_cast<std::size_t>(p.m_dofs.size()), 0.0);
    for (const NodalMass& item : model.nodalMasses) {
        Eigen::Matrix<double, 6, 1> masses;
        masses << Eigen::Vector3d::Constant(item.mass), item.inertia;
        for (const NodeIndex node : resolve(mesh, item.nodes).value_or(std::vector<NodeIndex>{})) {
            for (std::size_t k = 0; k < kNodeDofs.size(); ++k) {
                if (const auto dof = p.m_dofs.find(node, kNodeDofs.at(k))) {
                    p.m_masses[static_cast<std::size_t>(*dof)] +=
                        masses(static_cast<Eigen::Index>(k));
                }
            }
        }
    }
    for (const NodalForce& force : model.nodalForces) {
        Eigen::Matrix<double, 6, 1> values;
        values << force.force, force.moment;
        for (const NodeIndex node : resolve(mesh, force.nodes).value_or(std::vector<NodeIndex>{})) {
            for (std::size_t k = 0; k < kNodeDofs.size(); ++k) {
                const double value = values(static_cast<Eigen::Index>(k));
                if (value != 0.0 && p.m_dofs.find(node, kNodeDofs.at(k))) {
                    p.m_loads.push_back({.node = node, .type = kNodeDofs.at(k), .value = value});
                }
            }
            // REQ-008d-04: the bimoment, on the warping dof of the node.
            if (force.bimoment != 0.0 && p.m_dofs.find(node, DofType::Warp)) {
                p.m_loads.push_back({.node = node, .type = DofType::Warp, .value = force.bimoment});
            }
        }
    }
    // REQ-033-09: the weight of the nodal masses, as nodal forces.
    if (model.gravity) {
        for (const NodalMass& item : model.nodalMasses) {
            const Eigen::Vector3d weight = item.mass * *model.gravity;
            for (const NodeIndex node :
                 resolve(mesh, item.nodes).value_or(std::vector<NodeIndex>{})) {
                for (std::size_t k = 0; k < 3; ++k) {
                    const double value = weight(static_cast<Eigen::Index>(k));
                    if (value != 0.0 && p.m_dofs.find(node, kNodeDofs.at(k))) {
                        p.m_loads.push_back(
                            {.node = node, .type = kNodeDofs.at(k), .value = value});
                    }
                }
            }
        }
    }
    p.m_dofOfEquation.assign(static_cast<std::size_t>(p.m_dofs.freeCount()), 0);
    for (DofIndex d = 0; d < p.m_dofs.size(); ++d) {
        if (const std::int32_t eq = p.m_dofs.equation(d); eq >= 0) {
            p.m_dofOfEquation[static_cast<std::size_t>(eq)] = d;
        }
    }
    return problem;
}

namespace {

// Feature 036: `value` on the diagonal at a tied dof, over the dofs it
// follows: calls add(i, j, part) for every pair.
template <typename Add>
void overTerms(const DofMap& dofs, DofIndex dof, double value, const Add& add)
{
    const auto terms = dofs.termsOf(dof);
    for (const DofTerm& a : terms) {
        for (const DofTerm& b : terms) {
            add(a.dof, b.dof, value * a.factor * b.factor);
        }
    }
}

// The same, on the free part of a matrix (its lower triangle), with what the
// prescribed dofs give to `rhs`, if any.
void addTied(const DofMap& dofs, DofIndex dof, double value, SparseMatrix& matrix,
             Eigen::VectorXd* rhs)
{
    overTerms(dofs, dof, value, [&](DofIndex a, DofIndex b, double part) {
        const std::int32_t row = dofs.equation(a);
        const std::int32_t column = dofs.equation(b);
        if (row < 0) {
            return;
        }
        if (column >= 0 && row >= column) {
            matrix.coeffRef(row, column) += part;
        } else if (column < 0 && rhs != nullptr) {
            (*rhs)[row] -= part * dofs.prescribedValue(b);
        }
    });
}

} // namespace

Expected<AssembledSystem> StaticProblem::assemble(Eigen::VectorXd* applied) const
{
    std::ranges::fill(m_negative, 0);
    auto system = core::assemble(mesh(), m_dofs, m_sets, m_loads, m_options.threads,
                                 &m_options.control, applied);
    if (!system) {
        return system;
    }
    // REQ-024-14 (design 024 §5.2): the nodal springs on the diagonal of the
    // free dofs; the pattern always has the diagonal.
    for (DofIndex d = 0; d < m_dofs.size(); ++d) {
        const double k = m_springs[static_cast<std::size_t>(d)];
        if (const std::int32_t eq = m_dofs.equation(d); k != 0.0 && eq >= 0) {
            system->matrix.coeffRef(eq, eq) += k;
        } else if (k != 0.0 && m_dofs.isTied(d)) {
            addTied(m_dofs, d, k, system->matrix, &system->rhs);
        }
    }
    system->matrix.makeCompressed();
    return system;
}

std::vector<ElementRole> StaticProblem::roles() const
{
    const ValidationTables& tables = m_validation.tables;
    std::vector<ElementRole> roles(static_cast<std::size_t>(mesh().elementCount()),
                                   ElementRole::None);
    for (std::size_t e = 0; e < roles.size(); ++e) {
        if (tables.owner[e] != kNoAssignment) {
            roles[e] = isBeam(m_kindOf[e]) ? ElementRole::Beam : ElementRole::Truss;
        } else if (tables.planeOwner[e] != kNoAssignment) {
            roles[e] = ElementRole::Plane;
        } else if (tables.solidOwner[e] != kNoAssignment) {
            roles[e] = ElementRole::Solid;
        } else if (tables.shellOwner[e] != kNoAssignment) {
            roles[e] = ElementRole::Shell;
        }
    }
    return roles;
}

Expected<void> StaticProblem::checkMass() const
{
    const ValidationTables& tables = m_validation.tables;
    std::set<std::string> missing;
    bool any = false;
    const auto look = [&](const std::string& name) {
        const Material* material = m_model.findMaterial(name);
        if (material == nullptr || !material->density) {
            missing.insert(name);
        } else {
            any = any || *material->density > 0.0;
        }
    };
    std::vector<bool> bars(m_model.assignments.size(), false);
    std::vector<bool> planes(m_model.planeAssignments.size(), false);
    std::vector<bool> solids(m_model.solidAssignments.size(), false);
    std::vector<bool> shells(m_model.shellAssignments.size(), false);
    const auto mark = [](std::vector<bool>& used, const std::vector<int>& owners) {
        for (const int owner : owners) {
            if (owner != kNoAssignment) {
                used[static_cast<std::size_t>(owner)] = true;
            }
        }
    };
    mark(bars, tables.owner);
    mark(planes, tables.planeOwner);
    mark(solids, tables.solidOwner);
    mark(shells, tables.shellOwner);
    const auto lookAll = [&look](const std::vector<bool>& used, const auto& assignments) {
        for (std::size_t i = 0; i < used.size(); ++i) {
            if (used[i]) {
                look(assignments[i].material);
            }
        }
    };
    lookAll(bars, m_model.assignments);
    lookAll(planes, m_model.planeAssignments);
    lookAll(solids, m_model.solidAssignments);
    lookAll(shells, m_model.shellAssignments);
    std::string message;
    for (const std::string& name : missing) {
        message += (message.empty() ? "" : "\n") + ("Material " + detail::quoted(name)) +
                   ": the density must be given for the mass.";
    }
    if (!message.empty()) {
        return makeError(message);
    }
    // REQ-033-09: the nodal masses may be the only ones.
    any = any || std::ranges::any_of(m_model.nodalMasses, [this](const NodalMass& item) {
              const auto nodes = resolve(mesh(), item.nodes);
              return item.mass > 0.0 && nodes && !nodes->empty();
          });
    if (!any) {
        return makeError("The model has no mass: every density is zero.");
    }
    return {};
}

Expected<SparseMatrix> StaticProblem::assembleMass(MassKind kind) const
{
    if (auto checked = checkMass(); !checked) {
        return tl::unexpected(checked.error());
    }
    auto matrix =
        core::assembleMass(mesh(), m_dofs, m_sets, kind, m_options.threads, &m_options.control);
    if (!matrix) {
        return matrix;
    }
    for (DofIndex d = 0; d < m_dofs.size(); ++d) {
        const double m = m_masses[static_cast<std::size_t>(d)];
        if (const std::int32_t eq = m_dofs.equation(d); m != 0.0 && eq >= 0) {
            matrix->coeffRef(eq, eq) += m; // the diagonal is always stored
        } else if (m != 0.0 && m_dofs.isTied(d)) {
            addTied(m_dofs, d, m, *matrix, nullptr);
        }
    }
    matrix->makeCompressed();
    return matrix;
}

Expected<Eigen::MatrixXd> StaticProblem::massTimes(MassKind kind,
                                                   const Eigen::MatrixXd& values) const
{
    auto product = core::massTimes(mesh(), m_dofs, m_sets, kind, values, m_options.threads,
                                   &m_options.control);
    if (product) {
        for (DofIndex d = 0; d < m_dofs.size(); ++d) {
            const double m = m_masses[static_cast<std::size_t>(d)];
            if (!m_dofs.isTied(d)) {
                product->row(d) += m * values.row(d);
                continue;
            }
            for (const DofTerm& term : m_dofs.termsOf(d)) {
                product->row(term.dof) += m * term.factor * values.row(d);
            }
        }
    }
    return product;
}

Expected<void> StaticProblem::checkDiagonal(const SparseMatrix& matrix) const
{
    const Eigen::VectorXd diagonal = matrix.diagonal();
    if (diagonal.size() == 0) {
        return {};
    }
    const double largest = diagonal.cwiseAbs().maxCoeff();
    std::string list;
    for (Eigen::Index eq = 0; eq < diagonal.size(); ++eq) {
        if (!(diagonal[eq] > kNoStiffness * largest)) {
            // REQ-011-18: with the elements at the node.
            const DofIndex dof = m_dofOfEquation[static_cast<std::size_t>(eq)];
            const auto at = elementsAtNode(*this, m_dofs.nodeOf(dof));
            list += "\n- " + equationLabel(static_cast<std::int32_t>(eq)) +
                    (at.empty() ? "" : " (" + elementList(mesh(), at) + ")");
        }
    }
    if (list.empty()) {
        return {};
    }
    if (const std::string hint = warpingHint(diagonal, largest); !hint.empty()) {
        list += hint;
    } else if (list.find(" in r") != std::string::npos) {
        // REQ-008-25: often every beam at the node releases that moment.
        list += "\n(A rotation without stiffness: restrain it, or keep one beam at the node "
                "connected.)";
    }
    return makeError("The structure is unstable: no bar gives stiffness to" + list);
}

std::string StaticProblem::warpingHint(const Eigen::VectorXd& diagonal, double largest) const
{
    // REQ-008d-18: the nodes where beams with warping end and every such end
    // is free (no continuity, no spring, not restrained).
    const Mesh& mesh = this->mesh();
    std::vector<int> state(static_cast<std::size_t>(mesh.nodeCount()), 0); // 1 free, 2 held
    for (std::size_t e = 0; e < m_beams.data.size(); ++e) {
        const BeamData& beam = m_beams.data[e];
        if (!(beam.warpingStiffness > 0.0) || !m_beams.exact[e]) {
            continue;
        }
        const auto nodes = mesh.elementNodes(static_cast<ElementIndex>(e));
        for (std::size_t end = 0; end < 2; ++end) {
            int& s = state[static_cast<std::size_t>(nodes[end])];
            const bool free = !beam.warpingContinuous.at(end) && beam.warpingSprings.at(end) == 0.0;
            s = std::max(s, free ? 1 : 2);
        }
    }
    for (Eigen::Index eq = 0; eq < diagonal.size(); ++eq) {
        if (diagonal[eq] > kNoStiffness * largest) {
            continue;
        }
        const DofIndex dof = m_dofOfEquation[static_cast<std::size_t>(eq)];
        if (m_dofs.typeOf(dof) == DofType::RX &&
            state[static_cast<std::size_t>(m_dofs.nodeOf(dof))] == 1) {
            return "\n(A twist without stiffness where the warping of every beam is free: "
                   "restrain the warping at an end, as an end plate does, or make it "
                   "continuous.)";
        }
    }
    return {};
}

std::string StaticProblem::equationLabel(std::int32_t equation) const
{
    return core::dofLabel(mesh(), m_dofs, m_dofOfEquation[static_cast<std::size_t>(equation)]);
}

std::string StaticProblem::dofLabel(DofIndex dof) const
{
    return core::dofLabel(mesh(), m_dofs, dof);
}

Eigen::VectorXd StaticProblem::valuesOf(const Eigen::VectorXd& free, bool prescribed) const
{
    Eigen::VectorXd values(m_dofs.size());
    for (DofIndex d = 0; d < m_dofs.size(); ++d) {
        const std::int32_t eq = m_dofs.equation(d);
        if (eq >= 0) {
            values[d] = free[eq];
        } else {
            values[d] = prescribed ? m_dofs.prescribedValue(d) : 0.0;
        }
    }
    // Feature 036: the tied dofs, from the ones they follow (never tied).
    for (DofIndex d = 0; m_dofs.hasTies() && d < m_dofs.size(); ++d) {
        if (m_dofs.isTied(d)) {
            values[d] = 0.0;
            for (const DofTerm& term : m_dofs.termsOf(d)) {
                values[d] += term.factor * values[term.dof];
            }
        }
    }
    return values;
}

std::int64_t StaticProblem::negativePivots() const
{
    std::int64_t total = 0;
    for (const int n : m_negative) {
        total += n;
    }
    return total;
}

ElementIndex StaticProblem::unstableElement() const
{
    const auto most = std::ranges::max_element(m_negative);
    if (most == m_negative.end() || *most <= 0) {
        return -1;
    }
    return static_cast<ElementIndex>(most - m_negative.begin());
}

std::vector<double> StaticProblem::nodeValues(ElementIndex element, int nodes,
                                              const Eigen::VectorXd& values) const
{
    const auto e = static_cast<std::size_t>(element);
    const auto ids = mesh().elementNodes(element);
    std::vector<double> out;
    for (int k = 0; k < nodes; ++k) {
        // The dofs of the beam kind, and the warping at a continuous end of
        // an exact beam (design 008d Â§5.2).
        DofMask used = dofsOf(m_kindOf[e]);
        const BeamData& beam = m_beams.data[e];
        const bool continuous = k < 2 && beam.warpingContinuous.at(static_cast<std::size_t>(k));
        const bool middle = k == 2 && m_beams.isIso[e]; // the isoparametric middle node
        if (beam.warpingStiffness > 0.0 && (continuous || middle)) {
            used = static_cast<DofMask>(used | mask(DofType::Warp));
        }
        for (int t = 0; t < kDofTypeCount; ++t) {
            const auto type = static_cast<DofType>(t);
            if ((used & mask(type)) != 0) {
                const auto dof = m_dofs.find(ids[static_cast<std::size_t>(k)], type);
                out.push_back(dof ? values[*dof] : 0.0);
            }
        }
    }
    return out;
}

std::vector<ReferenceProfile> StaticProblem::profilesOf(const Eigen::VectorXd& values) const
{
    const Mesh& mesh = this->mesh();
    const auto count = static_cast<std::size_t>(mesh.elementCount());
    std::vector<ReferenceProfile> profiles(count);
    const auto translation = [&](NodeIndex node) {
        Eigen::Vector3d u = Eigen::Vector3d::Zero();
        for (int k = 0; k < 3; ++k) {
            if (const auto dof = m_dofs.find(node, static_cast<DofType>(k))) {
                u(k) = values[*dof];
            }
        }
        return u;
    };
    const auto profileOf = [&](std::size_t e) {
        if (m_validation.tables.owner[e] == kNoAssignment) {
            return;
        }
        const auto element = static_cast<ElementIndex>(e);
        const auto ids = mesh.elementNodes(element);
        const Eigen::Vector3d x1 = mesh.nodeCoordinates(ids[0]);
        const Eigen::Vector3d x2 = mesh.nodeCoordinates(ids[1]);
        const ElementKind kind = m_kindOf[e];
        if (!isBeam(kind)) {
            profiles[e] = ReferenceProfile::constant(
                axialForce(m_bars[e], x1, x2, translation(ids[0]), translation(ids[1])));
            return;
        }
        const BeamData& beam = m_beams.data[e];
        // The forces at the two Gauss points of `parts` equal parts.
        const auto sampled = [](int parts, double length, const auto& forcesAt) {
            ReferenceProfile profile;
            profile.count = 2 * parts;
            for (int part = 0; part < parts; ++part) {
                const auto points = ReferenceProfile::gaussPoints(part, parts, length);
                for (std::size_t k = 0; k < 2; ++k) {
                    profile.values.at(2 * static_cast<std::size_t>(part) + k) =
                        forcesAt(points.at(k));
                }
            }
            return profile;
        };
        if (m_beams.isIso[e]) {
            ElementNodes nodes;
            nodes.type = ElementType::Line3;
            nodes.count = 3;
            for (std::size_t k = 0; k < 3; ++k) {
                nodes.x.at(k) = mesh.nodeCoordinates(ids[k]);
            }
            const std::vector<double> local = nodeValues(element, 3, values);
            // Feature 008d (T24b, design 008d Â§5.8): the moments spatial, as
            // the second order feeds them back, C kappa + theta x M0 about the
            // reference the beam was solved with; the forces as the exact
            // engine takes them (its force states, material and spatial alike
            // in its linearized law, as in the 008c).
            const BeamData& iso = m_beams.iso[e].beam;
            profiles[e] = sampled(1, m_beams.length[e], [&](double s) {
                const BeamPoint point = isoBeamAt(m_beams.iso[e], kind, nodes, local, s);
                ReferencePoint r = pointOf(point.forces);
                const ReferencePoint r0 = referenceOf(iso).at(s, m_beams.length[e]);
                const Eigen::Vector3d moment =
                    Eigen::Vector3d(r.t, r.my, r.mz) +
                    point.rotation.cross(Eigen::Vector3d(r0.t, r0.my, r0.mz));
                r.t = moment.x();
                r.my = moment.y();
                r.mz = moment.z();
                return r;
            });
            return;
        }
        // The exact beam: its ends, then the forces along it.
        const std::vector<double> local = nodeValues(element, 2, values);
        const SpanLoads& loads = m_beams.loads[e];
        const bool planar = kind == ElementKind::Beam2D;
        StateBarVector endLoads;
        const StateBarVector ends = exactBeamEnds(beam, kind, loads, x1, x2, local, &endLoads);
        BeamForces start;
        BeamForces end;
        exactEndForces(beam, planar, ends, endLoads, start, end);
        const double length = exactLength(beam, x1, x2);
        // Feature 008d (T24b): the spatial forces of the states at the Gauss
        // points of `parts` parts, the parts of the bar solved once.
        const auto spatialProfile = [&](int parts) {
            std::vector<double> positions;
            positions.reserve(2 * static_cast<std::size_t>(parts));
            for (int part = 0; part < parts; ++part) {
                const auto points = ReferenceProfile::gaussPoints(part, parts, length);
                positions.insert(positions.end(), points.begin(), points.end());
            }
            std::vector<BarState> states(positions.size());
            statesAt(beam, length, loads, planar, ends, positions, Side::After, {}, states);
            std::size_t next = 0;
            return sampled(parts, length, [&](double s) {
                return spatialForces(beam, states.at(next++), referenceAt(beam, loads, s, length));
            });
        };
        if (beam.arcLength > 0.0) {
            // An arc: the forces turn with the frame (design 008c Â§5.2).
            const double angle = beam.arcLength * beam.curvature.norm();
            const int parts =
                std::clamp(static_cast<int>(std::ceil(angle / (std::numbers::pi / 16.0))), 1,
                           kMaxReferenceParts);
            // Feature 008d (T24b): the spatial forces of the states.
            profiles[e] = spatialProfile(parts);
            return;
        }
        // A straight bar: by statics from its start, which the engine
        // evaluates exactly (`statics`, design 008c Â§5.2, 008d Â§5.4), plus
        // what the spatial forces of its states differ from them by,
        // sampled in 4 parts (feature 008d, T24b: the P-delta of its own
        // deflection; zero in a linear solution).
        const ReferencePoint first = pointOf(start);
        profiles[e] = spatialProfile(4);
        profiles[e].statics = true;
        profiles[e].start = first;
        for (int part = 0; part < 4; ++part) {
            const auto points = ReferenceProfile::gaussPoints(part, 4, length);
            for (std::size_t k = 0; k < 2; ++k) {
                profiles[e].base.at(2 * static_cast<std::size_t>(part) + k) =
                    straightStatics(beam, loads, first, points.at(k));
            }
        }
    };
    tbb::task_arena arena(m_options.threads > 0 ? m_options.threads : tbb::task_arena::automatic);
    arena.execute([&] {
        tbb::parallel_for(tbb::blocked_range<std::size_t>(0, count),
                          [&](const tbb::blocked_range<std::size_t>& range) {
                              for (std::size_t e = range.begin(); e != range.end(); ++e) {
                                  profileOf(e);
                              }
                          });
    });
    // Feature 008d: the reference state is that of the loads as given (their
    // factor 1), for the terms of their heights.
    for (std::size_t e = 0; e < count; ++e) {
        if (isBeam(m_kindOf[e]) && profiles[e].active()) {
            profiles[e].loadFactor = 1.0;
        }
    }
    return profiles;
}

std::optional<BeamResult> StaticProblem::internalMode(ElementIndex element) const
{
    const auto e = static_cast<std::size_t>(element);
    if (!isBeam(m_kindOf[e]) || m_beams.isIso[e] || !m_beams.exact[e]) {
        return std::nullopt;
    }
    const auto ids = mesh().elementNodes(element);
    const Eigen::Vector3d x1 = mesh().nodeCoordinates(ids[0]);
    const Eigen::Vector3d x2 = mesh().nodeCoordinates(ids[1]);
    const BeamData& beam = m_beams.data[e];
    auto mode = exactInternalMode(beam, m_kindOf[e], x1, x2, m_beams.loads[e]);
    if (!mode) {
        return std::nullopt;
    }
    BeamResult::Data data;
    data.length = exactLength(beam, x1, x2);
    data.axes = beam.axes;
    data.beam = beam;
    data.origin = x1 + beam.offsets[0];
    data.exact = true;
    data.planar = m_kindOf[e] == ElementKind::Beam2D;
    data.ends = mode->ends;
    data.junctions = mode->junctions;
    // Normalized: the largest displacement along the bar is 1.
    double largest = 0.0;
    {
        const BeamResult probe(data);
        constexpr int kSamples = 200;
        for (int i = 0; i <= kSamples; ++i) {
            largest = std::max(largest, probe.at(data.length * i / kSamples).displacement.norm());
        }
    }
    if (largest > 0.0) {
        data.ends /= largest;
        for (double& value : data.junctions) {
            value /= largest;
        }
    }
    return BeamResult(std::move(data));
}

int StaticProblem::internalCount(ElementIndex element, const ReferenceProfile& reference) const
{
    const auto e = static_cast<std::size_t>(element);
    if (!isBeam(m_kindOf[e]) || m_beams.isIso[e] || !m_beams.exact[e]) {
        return 0;
    }
    std::array<BeamData, 1> beam = {m_beams.data[e]};
    beam[0].reference =
        reference.active() ? std::make_shared<const ReferenceProfile>(reference) : nullptr;
    const std::array<SpanLoads, 1> loads = {m_beams.loads[e]};
    std::array<int, 1> negative{};
    const ExactBeamElement formulation(m_kindOf[e], beam, loads, negative,
                                       beam[0].warpingContinuous);
    const Mesh& mesh = this->mesh();
    const auto ids = mesh.elementNodes(element);
    ElementNodes nodes;
    nodes.type = mesh.elementType(element);
    nodes.count = static_cast<int>(ids.size());
    Eigen::Index size = 0;
    for (std::size_t k = 0; k < ids.size(); ++k) {
        nodes.x.at(k) = mesh.nodeCoordinates(ids[k]);
        size += std::popcount(formulation.dofsAt(nodes.type, static_cast<int>(k)));
    }
    Eigen::MatrixXd matrix = Eigen::MatrixXd::Zero(size, size);
    Eigen::VectorXd vector = Eigen::VectorXd::Zero(size);
    if (!formulation.compute(nodes, 0, matrix, vector)) {
        return 0;
    }
    return negative[0];
}

void StaticProblem::setReference(const std::vector<ReferenceProfile>& profiles)
{
    for (std::size_t e = 0; e < profiles.size(); ++e) {
        std::shared_ptr<const ReferenceProfile> reference;
        if (profiles[e].active()) {
            reference = std::make_shared<const ReferenceProfile>(profiles[e]);
        }
        m_beams.data[e].reference = reference;
        m_beams.iso[e].beam.reference = reference;
        m_bars[e].axialForce = profiles[e].axialAt(0.0, 1.0);
    }
}

Expected<Eigen::VectorXd> StaticProblem::loadVector() const
{
    Eigen::VectorXd applied;
    const auto done =
        reactions(mesh(), m_dofs, m_sets, m_loads, Eigen::VectorXd::Zero(m_dofs.size()),
                  m_options.threads, &m_options.control, &applied);
    if (!done) {
        return tl::unexpected(done.error());
    }
    return applied;
}

Expected<RowMatrix> StaticProblem::supportRows(std::optional<MassKind> mass) const
{
    auto rows = prescribedRows(mesh(), m_dofs, m_sets, mass, &m_options.control);
    if (!rows) {
        return rows;
    }
    const std::vector<double>& values = mass ? m_masses : m_springs;
    for (DofIndex d = 0; d < m_dofs.size(); ++d) {
        const double value = values[static_cast<std::size_t>(d)];
        if (value == 0.0) {
            continue;
        }
        // The springs of a prescribed dof push the ground, not the support;
        // those of a dof that follows it push the support.
        if (mass && m_dofs.isPrescribed(d)) {
            rows->coeffRef(d, d) += value;
        } else if (m_dofs.isTied(d)) {
            overTerms(m_dofs, d, value, [&](DofIndex a, DofIndex b, double part) {
                if (m_dofs.isPrescribed(a)) {
                    rows->coeffRef(a, b) += part;
                }
            });
        }
    }
    rows->makeCompressed();
    return rows;
}

namespace {

void addScaled(PlaneTensor& to, const PlaneTensor& from, double f)
{
    to.xx += f * from.xx;
    to.yy += f * from.yy;
    to.xy += f * from.xy;
    to.zz += f * from.zz;
}

void addScaled(SolidTensor& to, const SolidTensor& from, double f)
{
    to.xx += f * from.xx;
    to.yy += f * from.yy;
    to.zz += f * from.zz;
    to.xy += f * from.xy;
    to.yz += f * from.yz;
    to.zx += f * from.zx;
}

void addScaled(SpanLoads& to, const SpanLoads& from, double f)
{
    for (SpanPiece piece : from.pieces) {
        piece.start *= f;
        piece.end *= f;
        to.pieces.push_back(piece);
    }
    for (SpanPoint point : from.points) {
        point.force *= f;
        point.moment *= f;
        to.points.push_back(point);
    }
    for (SpanFixedPiece piece : from.fixedPieces) {
        piece.start *= f;
        piece.end *= f;
        to.fixedPieces.push_back(piece);
    }
    to.imposedStrain += f * from.imposedStrain;
    to.curvatureY += f * from.curvatureY;
    to.curvatureZ += f * from.curvatureZ;
}

void addScaled(IsoLoads& to, const IsoLoads& from, double f)
{
    for (IsoLoads::Distributed load : from.distributed) {
        load.startValue *= f;
        load.endValue *= f;
        load.startTorque *= f;
        load.endTorque *= f;
        to.distributed.push_back(load);
    }
    for (IsoLoads::Concentrated load : from.concentrated) {
        load.force *= f;
        load.moment *= f;
        to.concentrated.push_back(load);
    }
    to.imposedStrain += f * from.imposedStrain;
    to.curvatureY += f * from.curvatureY;
    to.curvatureZ += f * from.curvatureZ;
}

void clearLoads(SpanLoads& loads)
{
    loads.pieces.clear();
    loads.points.clear();
    loads.fixedPieces.clear();
    loads.imposedStrain = loads.curvatureY = loads.curvatureZ = 0.0;
}

void clearLoads(IsoLoads& loads)
{
    loads.distributed.clear();
    loads.concentrated.clear();
    loads.imposedStrain = loads.curvatureY = loads.curvatureZ = 0.0;
}

} // namespace

void StaticProblem::combineLoads(const std::vector<std::unique_ptr<StaticProblem>>& parts,
                                 std::span<const double> factors)
{
    m_loads.clear();
    for (BarData& bar : m_bars) {
        bar.imposedStrain = 0.0;
        bar.weight.setZero();
    }
    for (std::size_t e = 0; e < m_beams.data.size(); ++e) {
        clearLoads(m_beams.loads[e]);
        clearLoads(m_beams.iso[e].loads);
        m_beams.data[e].fixedEndLoads.setZero();
    }
    for (const ElementIndex element : m_planeMembers) {
        PlaneData& data = m_planes[static_cast<std::size_t>(element)];
        data.freeStrain = 0.0;
        data.initialStrain = {};
        data.bodyForce.setZero();
        for (PlaneSide& side : data.sides) {
            side.tractionStart.setZero();
            side.tractionEnd.setZero();
        }
    }
    for (const ElementIndex element : m_solidMembers) {
        SolidData& data = m_solids[static_cast<std::size_t>(element)];
        data.freeStrain = 0.0;
        data.initialStrain = {};
        data.bodyForce.setZero();
        for (SolidFace& face : data.faces) {
            face.traction.setZero();
            face.pressure = 0.0;
        }
    }
    for (const ElementIndex element : m_shellMembers) {
        ShellData& data = m_shells[static_cast<std::size_t>(element)];
        data.freeStrain = 0.0;
        data.freeCurvature = 0.0;
        data.bodyForce.setZero();
        data.pressure = 0.0;
        data.traction.setZero();
        data.edges = {};
        data.hasEdges = false;
    }
    for (std::size_t i = 0; i < parts.size(); ++i) {
        const double f = factors[i];
        if (f == 0.0) {
            continue;
        }
        const StaticProblem& part = *parts[i];
        for (NodalLoad load : part.m_loads) {
            load.value *= f;
            m_loads.push_back(load);
        }
        for (std::size_t e = 0; e < m_bars.size(); ++e) {
            m_bars[e].imposedStrain += f * part.m_bars[e].imposedStrain;
            m_bars[e].weight += f * part.m_bars[e].weight;
        }
        for (std::size_t e = 0; e < m_beams.data.size(); ++e) {
            addScaled(m_beams.loads[e], part.m_beams.loads[e], f);
            if (m_beams.isIso[e]) {
                addScaled(m_beams.iso[e].loads, part.m_beams.iso[e].loads, f);
            }
            m_beams.data[e].fixedEndLoads += f * part.m_beams.data[e].fixedEndLoads;
        }
        for (const ElementIndex element : m_planeMembers) {
            PlaneData& data = m_planes[static_cast<std::size_t>(element)];
            const PlaneData& from = part.m_planes[static_cast<std::size_t>(element)];
            data.freeStrain += f * from.freeStrain;
            addScaled(data.initialStrain, from.initialStrain, f);
            data.bodyForce += f * from.bodyForce;
            for (std::size_t k = 0; from.hasSides && k < data.sides.size(); ++k) {
                if (const PlaneSide& side = from.sides.at(k); side.loaded()) {
                    addTraction(mesh(), element, static_cast<int>(k), data.sides.at(k),
                                side.tractionAxes, f * side.tractionStart, f * side.tractionEnd);
                }
            }
        }
        for (const ElementIndex element : m_solidMembers) {
            SolidData& data = m_solids[static_cast<std::size_t>(element)];
            const SolidData& from = part.m_solids[static_cast<std::size_t>(element)];
            data.freeStrain += f * from.freeStrain;
            addScaled(data.initialStrain, from.initialStrain, f);
            data.bodyForce += f * from.bodyForce;
            for (std::size_t k = 0; k < data.faces.size(); ++k) {
                data.faces.at(k).traction += f * from.faces.at(k).traction;
                data.faces.at(k).pressure += f * from.faces.at(k).pressure;
            }
        }
        for (const ElementIndex element : m_shellMembers) {
            ShellData& data = m_shells[static_cast<std::size_t>(element)];
            const ShellData& from = part.m_shells[static_cast<std::size_t>(element)];
            data.freeStrain += f * from.freeStrain;
            data.freeCurvature += f * from.freeCurvature;
            data.bodyForce += f * from.bodyForce;
            data.pressure += f * from.pressure;
            data.traction += f * from.traction;
            for (std::size_t k = 0; from.hasEdges && k < data.edges.size(); ++k) {
                data.edges.at(k).global += f * from.edges.at(k).global;
                data.edges.at(k).local += f * from.edges.at(k).local;
                data.edges.at(k).moment += f * from.edges.at(k).moment;
                data.hasEdges = true;
            }
        }
    }
    for (const ElementIndex element : m_planeMembers) {
        PlaneData& data = m_planes[static_cast<std::size_t>(element)];
        data.hasSides = std::ranges::any_of(
            data.sides, [](const PlaneSide& side) { return side.loaded() || side.sprung(); });
    }
    for (const ElementIndex element : m_solidMembers) {
        SolidData& data = m_solids[static_cast<std::size_t>(element)];
        data.hasFaces = std::ranges::any_of(
            data.faces, [](const SolidFace& face) { return face.loaded() || face.sprung(); });
    }
}

bool StaticProblem::hasBars() const
{
    const auto some = [](const std::vector<ElementIndex>& members) { return !members.empty(); };
    return std::ranges::any_of(m_members, some) || std::ranges::any_of(m_exactMembers, some) ||
           std::ranges::any_of(m_isoMembers, some);
}

std::int64_t StaticProblem::resultBytes() const
{
    const auto nodes = static_cast<std::size_t>(mesh().nodeCount());
    const auto elements = static_cast<std::size_t>(mesh().elementCount());
    // Per node: the displacements, the rotations, the reactions, the forces
    // of the springs; the warping and its reaction.
    std::size_t bytes =
        sizeof(StaticResult) + (nodes * (6 * sizeof(Eigen::Vector3d) + 2 * sizeof(double)));
    // Per element: N, the strain, the stress, the beam and the groups.
    bytes += elements * (3 * sizeof(double) + (hasBars() ? sizeof(std::optional<BeamResult>) : 0U) +
                         2 * sizeof(std::int32_t));
    const auto tables = [&](const std::vector<ElementIndex>& members, std::size_t tensor) {
        if (members.empty()) {
            return;
        }
        bytes += (elements + 1) * sizeof(std::uint32_t) + elements * tensor;
        for (const ElementIndex element : members) {
            bytes +=
                2 * tensor *
                static_cast<std::size_t>(elementTypeInfo(mesh().elementType(element)).nodeCount);
        }
    };
    tables(m_planeMembers, sizeof(PlaneTensor));
    tables(m_solidMembers, sizeof(SolidTensor));
    tables(m_shellMembers, sizeof(ShellTensor));
    if (!m_shellMembers.empty()) {
        bytes += elements * (sizeof(std::int32_t) + sizeof(double) + sizeof(ShellFrame));
    }
    for (std::size_t e = 0; e < m_beams.data.size(); ++e) {
        const SpanLoads& loads = m_beams.loads[e];
        if (m_beams.isIso[e]) {
            const IsoLoads& iso = m_beams.iso[e].loads;
            bytes += sizeof(IsoBeamData) + std::size_t{3} * kDofTypeCount * sizeof(double) +
                     iso.distributed.size() * sizeof(IsoLoads::Distributed) +
                     iso.concentrated.size() * sizeof(IsoLoads::Concentrated);
            continue;
        }
        bytes += loads.pieces.size() * sizeof(SpanPiece) + loads.points.size() * sizeof(SpanPoint) +
                 loads.fixedPieces.size() * sizeof(SpanFixedPiece);
    }
    return static_cast<std::int64_t>(bytes);
}

Expected<StaticResult> StaticProblem::recover(const Eigen::VectorXd& values, bool loaded,
                                              bool shapeOnly, const KnownForces* known,
                                              const Eigen::VectorXd* loads) const
{
    const SpanLoads none;
    const std::vector<NodalLoad> noNodalLoads;
    const Model& model = m_model;
    const Mesh& mesh = this->mesh();
    const DofMap& dofs = m_dofs;
    const ValidationTables& tables = m_validation.tables;
    const Beams& beams = m_beams;
    const std::vector<BarData>& bars = m_bars;
    const std::vector<ElementKind>& kindOf = m_kindOf;
    Eigen::VectorXd applied;
    Expected<Eigen::VectorXd> forces = Eigen::VectorXd::Zero(dofs.size());
    if (known != nullptr) {
        forces = known->reactions;
        applied = known->applied;
    } else if (!shapeOnly) {
        forces = reactions(mesh, dofs, m_sets, loaded ? m_loads : noNodalLoads, values,
                           m_options.threads, &m_options.control,
                           loaded && loads == nullptr ? &applied : nullptr);
        if (loads != nullptr) {
            applied = *loads;
        }
    }
    if (!forces) {
        return tl::unexpected(forces.error());
    }
    // Feature 036: the springs of the dofs that follow a prescribed one.
    for (DofIndex d = 0; known == nullptr && dofs.hasTies() && d < dofs.size(); ++d) {
        const double k = m_springs[static_cast<std::size_t>(d)];
        if (k != 0.0 && dofs.isTied(d)) {
            for (const DofTerm& term : dofs.termsOf(d)) {
                (*forces)[term.dof] += k * term.factor * values[d];
            }
        }
    }

    // Results per node and per bar.
    StaticResult result;
    result.mesh = model.mesh;
    const auto nodeCount = static_cast<std::size_t>(mesh.nodeCount());
    result.displacements.assign(nodeCount, Eigen::Vector3d::Zero());
    result.reactions.assign(nodeCount, Eigen::Vector3d::Zero());
    result.rotations.assign(nodeCount, Eigen::Vector3d::Zero());
    result.reactionMoments.assign(nodeCount, Eigen::Vector3d::Zero());
    result.warping.assign(nodeCount, 0.0);
    result.reactionBimoments.assign(nodeCount, 0.0);
    if (loaded) {
        for (DofIndex d = 0; d < dofs.size(); ++d) {
            const auto type = static_cast<Eigen::Index>(dofs.typeOf(d));
            if (type < 3) { // u, v, w
                result.appliedForce[type] += applied[d];
            }
        }
    }
    for (DofIndex d = 0; d < dofs.size(); ++d) {
        const auto node = static_cast<std::size_t>(dofs.nodeOf(d));
        if (dofs.typeOf(d) == DofType::Warp) {
            result.warping[node] = values[d];
            if (dofs.isPrescribed(d)) {
                result.reactionBimoments[node] = (*forces)[d];
            }
            continue;
        }
        const auto k = static_cast<Eigen::Index>(dofs.typeOf(d));
        const bool rotation = k >= 3;
        (rotation ? result.rotations : result.displacements)[node](k % 3) = values[d];
        if (dofs.isPrescribed(d)) {
            (rotation ? result.reactionMoments : result.reactions)[node](k % 3) = (*forces)[d];
        }
    }
    const auto elementCount = static_cast<std::size_t>(mesh.elementCount());
    constexpr double kNotABar = std::numeric_limits<double>::quiet_NaN();
    result.axialForce.assign(elementCount, kNotABar);
    result.strain.assign(elementCount, kNotABar);
    result.stress.assign(elementCount, kNotABar);
    result.beams.resize(elementCount);
    // ADR 0027: the ranges of the per-node tables, one per element: every
    // node of the elements of `members` (nothing for the others). Counted
    // first so that each element writes only its own range, in parallel.
    const auto tableOf = [&](const std::vector<ElementIndex>& members, auto& table) {
        if (members.empty()) {
            return; // no element of the kind: an empty table
        }
        table.offsets.assign(elementCount + 1, 0U);
        for (const ElementIndex element : members) {
            table.offsets[static_cast<std::size_t>(element) + 1] =
                static_cast<std::uint32_t>(elementTypeInfo(mesh.elementType(element)).nodeCount);
        }
        for (std::size_t e = 0; e < elementCount; ++e) {
            table.offsets[e + 1] += table.offsets[e];
        }
        table.stress.resize(table.offsets.back());
        table.strain.resize(table.offsets.back());
        table.centroidStress.resize(elementCount);
    };
    // Copies the one element of `scratch` into the range of `element`.
    const auto store = [](const auto& scratch, auto& table, std::size_t element) {
        const std::uint32_t first = table.offsets[element];
        const std::uint32_t count = table.offsets[element + 1] - first;
        if (scratch.stress.size() != count) {
            return false;
        }
        std::ranges::copy(scratch.stress, table.stress.begin() + first);
        std::ranges::copy(scratch.strain, table.strain.begin() + first);
        table.centroidStress[element] = scratch.centroidStress.front();
        return true;
    };
    // Feature 024: the 2D elements and the springs.
    if (!shapeOnly) {
        tableOf(m_planeMembers, result.planes);
    }
    result.planeGroup.assign(elementCount, -1);
    result.planeState = tables.planeState;
    result.springForces.assign(nodeCount, Eigen::Vector3d::Zero());
    result.springMoments.assign(nodeCount, Eigen::Vector3d::Zero());
    const bool sprungSides = !shapeOnly && !model.edgeSprings.empty();
    std::vector<std::vector<Eigen::Vector2d>> sideForces(sprungSides ? elementCount : 0U);
    std::mutex failure;
    std::optional<std::string> planeError;
    // REQ-024-05: the stresses of a 2D element; the forces of the springs on
    // its sides (REQ-024-14).
    const auto planeOf = [&](std::size_t e) {
        const auto element = static_cast<ElementIndex>(e);
        const auto ids = mesh.elementNodes(element);
        // ADR 0027: every node (the mid nodes of the quadratic types too).
        const int corners = elementTypeInfo(mesh.elementType(element)).nodeCount;
        ElementNodes nodes;
        nodes.type = mesh.elementType(element);
        nodes.count = corners;
        std::array<Eigen::Vector2d, kMaxNodes> u{};
        for (int k = 0; k < corners; ++k) {
            const auto node = static_cast<std::size_t>(ids[static_cast<std::size_t>(k)]);
            nodes.x.at(static_cast<std::size_t>(k)) =
                mesh.nodeCoordinates(ids[static_cast<std::size_t>(k)]);
            u.at(static_cast<std::size_t>(k)) = result.displacements[node].head<2>();
        }
        const PlaneData& data = m_planes[e];
        const std::span<const Eigen::Vector2d> displacements(u.data(),
                                                             static_cast<std::size_t>(corners));
        thread_local PlaneTensors scratch;
        scratch.clear();
        auto plane = appendPlaneResult(nodes, data, displacements, scratch);
        if (plane && !store(scratch, result.planes, e)) {
            plane = makeError("The element type has no 2D stress recovery.");
        }
        if (!plane) {
            const std::scoped_lock lock(failure);
            if (!planeError) {
                planeError = "The " + std::string("element ") +
                             std::to_string(mesh.elementId(element)) + ": " + plane.error().message;
            }
            return;
        }
        result.planeGroup[e] = tables.planeOwner[e];
        if (sprungSides && std::ranges::any_of(data.sides, &PlaneSide::sprung)) {
            sideForces[e] = sideSpringForces(nodes, data, displacements);
        }
    };
    // Feature 025: the 3D elements, and the forces of the springs on their
    // faces (REQ-025-13, 21).
    if (!shapeOnly) {
        tableOf(m_solidMembers, result.solids);
    }
    result.solidGroup.assign(elementCount, -1);
    const bool sprungFaces = !shapeOnly && !model.faceSprings.empty() && !m_solids.empty();
    std::vector<std::vector<Eigen::Vector3d>> faceForces(sprungFaces ? elementCount : 0U);
    std::optional<std::string> solidError;
    const auto solidOf = [&](std::size_t e) {
        const auto element = static_cast<ElementIndex>(e);
        const auto ids = mesh.elementNodes(element);
        const int corners = elementTypeInfo(mesh.elementType(element)).nodeCount;
        ElementNodes nodes;
        nodes.type = mesh.elementType(element);
        nodes.count = corners;
        std::array<Eigen::Vector3d, kMaxNodes> u{};
        for (int k = 0; k < corners; ++k) {
            const auto node = static_cast<std::size_t>(ids[static_cast<std::size_t>(k)]);
            nodes.x.at(static_cast<std::size_t>(k)) =
                mesh.nodeCoordinates(ids[static_cast<std::size_t>(k)]);
            u.at(static_cast<std::size_t>(k)) = result.displacements[node];
        }
        const SolidData& data = m_solids[e];
        const std::span<const Eigen::Vector3d> displacements(u.data(),
                                                             static_cast<std::size_t>(corners));
        thread_local SolidTensors scratch;
        scratch.clear();
        auto solid = appendSolidResult(nodes, data, displacements, scratch);
        if (solid && !store(scratch, result.solids, e)) {
            solid = makeError("The element type has no 3D stress recovery.");
        }
        if (!solid) {
            const std::scoped_lock lock(failure);
            if (!solidError) {
                solidError = "The element " + std::to_string(mesh.elementId(element)) + ": " +
                             solid.error().message;
            }
            return;
        }
        result.solidGroup[e] = tables.solidOwner[e];
        if (sprungFaces && std::ranges::any_of(data.faces, &SolidFace::sprung)) {
            faceForces[e] = faceSpringForces(nodes, data, displacements);
        }
    };
    // Feature 035: the shells, and the forces of the springs on their faces.
    const bool withShells = !shapeOnly && !m_shellMembers.empty();
    if (withShells) {
        tableOf(m_shellMembers, result.shells);
        result.shellGroup.assign(elementCount, -1);
        result.shellThickness.assign(elementCount, 0.0);
        result.shellFrames.assign(elementCount, ShellFrame{});
    }
    const bool sprungShells = withShells && !model.shellSprings.empty();
    std::vector<std::vector<Eigen::Vector3d>> shellForces(sprungShells ? elementCount : 0U);
    std::optional<std::string> shellError;
    const auto shellOf = [&](std::size_t e) {
        const auto element = static_cast<ElementIndex>(e);
        const auto ids = mesh.elementNodes(element);
        ElementNodes nodes;
        nodes.type = mesh.elementType(element);
        nodes.count = static_cast<int>(ids.size());
        std::array<ShellMotion, 4> motions{};
        std::array<Eigen::Vector3d, 4> u{};
        for (std::size_t k = 0; k < ids.size(); ++k) {
            const auto node = static_cast<std::size_t>(ids[k]);
            nodes.x.at(k) = mesh.nodeCoordinates(ids[k]);
            u.at(k) = result.displacements[node];
            motions.at(k) << result.displacements[node], result.rotations[node];
        }
        const ShellData& data = m_shells[e];
        thread_local ShellTensors scratch;
        scratch.clear();
        auto frame = appendShellResult(nodes, data, std::span(motions).first(ids.size()), scratch);
        if (frame && !store(scratch, result.shells, e)) {
            frame = makeError("The element type has no recovery of shell forces.");
        }
        if (!frame) {
            const std::scoped_lock lock(failure);
            if (!shellError) {
                shellError = "The element " + std::to_string(mesh.elementId(element)) + ": " +
                             frame.error().message;
            }
            return;
        }
        result.shellGroup[e] = tables.shellOwner[e];
        result.shellThickness[e] = data.thickness;
        result.shellFrames[e] = *frame;
        if (sprungShells && !data.spring.isZero(0.0)) {
            shellForces[e] = shellSpringForces(nodes, data, std::span(u).first(ids.size()));
        }
    };
    // Each element writes only its own entries: in parallel, as the assembly.
    const auto resultOf = [&](std::size_t e) {
        if (shapeOnly && tables.owner[e] == kNoAssignment) {
            return; // feature 033: only the bars have a shape of their own
        }
        if (tables.planeOwner[e] != kNoAssignment) {
            planeOf(e);
            return;
        }
        if (tables.solidOwner[e] != kNoAssignment) {
            solidOf(e);
            return;
        }
        if (tables.shellOwner[e] != kNoAssignment) {
            shellOf(e);
            return;
        }
        const int owner = tables.owner[e];
        if (owner == kNoAssignment) {
            return;
        }
        const auto nodes = mesh.elementNodes(static_cast<ElementIndex>(e));
        const auto& assignment = model.assignments[static_cast<std::size_t>(owner)];
        if (detail::isBeam(kindOf[e]) && beams.isIso[e]) {
            ElementNodes elementNodes;
            elementNodes.type = ElementType::Line3;
            elementNodes.count = 3;
            for (std::size_t k = 0; k < 3; ++k) {
                elementNodes.x.at(k) = mesh.nodeCoordinates(nodes[k]);
            }
            std::vector<double> nodeValues =
                this->nodeValues(static_cast<ElementIndex>(e), 3, values);
            BeamResult::Data data;
            data.length = beams.length[e];
            data.axes = beams.data[e].axes;
            data.beam = beams.data[e];
            data.origin = elementNodes.x[0] + beams.data[e].offsets[0];
            data.planar = kindOf[e] == ElementKind::Beam2D;
            IsoBeamData iso = beams.iso[e];
            if (!loaded) {
                iso.loads = {};
            }
            data.iso = std::make_shared<const IsoBeamData>(std::move(iso));
            data.isoNodes = elementNodes;
            data.isoValues = std::move(nodeValues);
            const BeamResult probe(data);
            data.start = probe.at(0.0).forces;
            data.end = probe.at(data.length).forces;
            const double n = data.start.n;
            result.beams[e].emplace(std::move(data));
            result.axialForce[e] = n;
            result.strain[e] = n / beams.data[e].axial;
            result.stress[e] = n / detail::sectionArea(*model.findSection(assignment.section));
            return;
        }
        if (detail::isBeam(kindOf[e]) && beams.exact[e]) {
            // The element's nodal values, in the order of its dofs.
            const std::vector<double> nodeValues =
                this->nodeValues(static_cast<ElementIndex>(e), 2, values);
            const Eigen::Vector3d x1 = mesh.nodeCoordinates(nodes[0]);
            const Eigen::Vector3d x2 = mesh.nodeCoordinates(nodes[1]);
            BeamResult::Data data;
            data.length = exactLength(beams.data[e], x1, x2);
            data.axes = beams.data[e].axes;
            data.beam = beams.data[e];
            data.loads = loaded ? beams.loads[e] : none;
            data.origin = x1 + beams.data[e].offsets[0];
            data.exact = true;
            data.planar = kindOf[e] == ElementKind::Beam2D;
            StateBarVector endLoads;
            data.ends =
                exactBeamEnds(beams.data[e], kindOf[e], data.loads, x1, x2, nodeValues, &endLoads);
            exactEndForces(beams.data[e], data.planar, data.ends, endLoads, data.start, data.end);
            const double n = data.start.n;
            result.beams[e].emplace(std::move(data));
            result.axialForce[e] = n;
            result.strain[e] = n / beams.data[e].axial;
            result.stress[e] = n / detail::sectionArea(*model.findSection(assignment.section));
            return;
        }
        if (detail::isBeam(kindOf[e])) {
            const auto a = static_cast<std::size_t>(nodes[0]);
            const auto b = static_cast<std::size_t>(nodes[1]);
            BeamVector nodeValues;
            nodeValues << result.displacements[a], result.rotations[a], result.displacements[b],
                result.rotations[b];
            const BeamEnds ends = beamEnds(beams.data[e], kindOf[e], mesh.nodeCoordinates(nodes[0]),
                                           mesh.nodeCoordinates(nodes[1]), nodeValues);
            BeamResult::Data data;
            data.length = beams.length[e];
            data.axes = beams.data[e].axes;
            data.beam = beams.data[e];
            data.loads = beams.loads[e];
            data.origin = mesh.nodeCoordinates(nodes[0]) + beams.data[e].offsets[0];
            data.displacements = ends.displacements;
            endForces(beams.data[e], ends.forces, data.start, data.end);
            const double n = data.start.n;
            result.beams[e].emplace(std::move(data));
            result.axialForce[e] = n;
            result.strain[e] = n / beams.data[e].axial;
            result.stress[e] = n / detail::sectionArea(*model.findSection(assignment.section));
            return;
        }
        const double n =
            axialForce(bars[e], mesh.nodeCoordinates(nodes[0]), mesh.nodeCoordinates(nodes[1]),
                       result.displacements[static_cast<std::size_t>(nodes[0])],
                       result.displacements[static_cast<std::size_t>(nodes[1])]);
        result.axialForce[e] = n;
        result.strain[e] = n / bars[e].axialStiffness;
        result.stress[e] = n / detail::sectionArea(*model.findSection(assignment.section));
    };
    // REQ-011-09: the blocks stop at a cancellation (the reactions above
    // reported the Recovery fraction).
    const RunControl& control = m_options.control;
    tbb::task_arena arena(m_options.threads > 0 ? m_options.threads : tbb::task_arena::automatic);
    arena.execute([&] {
        tbb::parallel_for(tbb::blocked_range<std::size_t>(0, elementCount),
                          [&](const tbb::blocked_range<std::size_t>& range) {
                              if (control.cancelled()) {
                                  return;
                              }
                              for (std::size_t e = range.begin(); e != range.end(); ++e) {
                                  resultOf(e);
                              }
                          });
    });
    if (control.cancelled()) {
        return makeCancelled();
    }
    if (planeError) {
        return makeError(*planeError);
    }
    if (solidError) {
        return makeError(*solidError);
    }
    if (shellError) {
        return makeError(*shellError);
    }
    // REQ-024-14: the forces on the springs, in a fixed order (the same for
    // any number of threads). The reactions of the supports do not include
    // them: the springs are part of the stiffness.
    if (sprungSides) {
        for (const ElementIndex element : m_planeMembers) {
            const auto e = static_cast<std::size_t>(element);
            const auto ids = mesh.elementNodes(element);
            for (std::size_t k = 0; k < sideForces[e].size(); ++k) {
                result.springForces[static_cast<std::size_t>(ids[k])].head<2>() += sideForces[e][k];
            }
        }
    }
    if (sprungFaces) {
        for (const ElementIndex element : m_solidMembers) {
            const auto e = static_cast<std::size_t>(element);
            const auto ids = mesh.elementNodes(element);
            for (std::size_t k = 0; k < faceForces[e].size(); ++k) {
                result.springForces[static_cast<std::size_t>(ids[k])] += faceForces[e][k];
            }
        }
    }
    if (sprungShells) {
        for (const ElementIndex element : m_shellMembers) {
            const auto e = static_cast<std::size_t>(element);
            const auto ids = mesh.elementNodes(element);
            for (std::size_t k = 0; k < shellForces[e].size(); ++k) {
                result.springForces[static_cast<std::size_t>(ids[k])] += shellForces[e][k];
            }
        }
    }
    for (DofIndex d = 0; d < dofs.size(); ++d) {
        const double k = m_springs[static_cast<std::size_t>(d)];
        if (k == 0.0) {
            continue;
        }
        const auto node = static_cast<std::size_t>(dofs.nodeOf(d));
        const auto type = static_cast<Eigen::Index>(dofs.typeOf(d));
        if (type < 3) {
            result.springForces[node](type) += k * values[d];
        } else if (type < 6) {
            result.springMoments[node](type - 3) += k * values[d];
        }
    }
    return result;
}

} // namespace detail

namespace {

double secondsSince(std::chrono::steady_clock::time_point start)
{
    return std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
}

// REQ-025-19 (design 025 §5.2): a failure of the iterative solver, with the
// node and direction of a probable mechanism.
tl::unexpected<Error> iterativeError(const detail::StaticProblem& problem,
                                     const IterativeSolver& solver, const Error& error)
{
    if (solver.cancelled() || error.cancelled) {
        return makeCancelled();
    }
    const bool converging = error.message.starts_with("The iterative solver did not converge");
    if (const auto eq = solver.suspectEquation(); eq && !converging) {
        return makeError("The model may be a mechanism near " + problem.equationLabel(*eq) +
                         " (the iterative solver found no positive stiffness there; a support "
                         "may be missing).");
    }
    return tl::unexpected(error);
}

// REQ-038-08: with more free dofs than this, a solid is not even analyzed for
// the direct solver; and the part of the free memory that its factor may take.
constexpr std::int64_t kNeverDirect = 200000;
constexpr double kDirectMemory = 0.5;

// REQ-028-08: a singular stiffness with the reduced rule probably comes from
// its spurious modes.
tl::unexpected<Error> withReducedHint(const Model& model, tl::unexpected<Error> failure)
{
    if (failure.value().cancelled) {
        return failure;
    }
    if (const std::string hint = detail::reducedIntegrationHint(model); !hint.empty()) {
        failure.value().message += " " + hint;
    }
    // Feature 036: bars and shells only touch the solids of the drawing.
    if (!model.solidAssignments.empty() && model.solidConnections.empty() &&
        (!model.assignments.empty() || !model.shellAssignments.empty())) {
        failure.value().message += " Bars and shells are joined to the 3D elements only by a "
                                   "connection to solids; this model has none.";
    }
    return failure;
}

} // namespace

namespace detail {

bool useIterative(const StaticProblem& problem, const StaticOptions& options,
                  const SparseMatrix& matrix, std::unique_ptr<SparseCholesky>* direct)
{
    switch (options.solver) {
    case SolverKind::Direct:
        return false;
    case SolverKind::Iterative:
        return true;
    case SolverKind::Auto:
        break;
    }
    // Feature 036: with beams or shells always the direct one.
    const std::int64_t free = problem.dofs().freeCount();
    if (!problem.hasSolids() || problem.hasRotations() || free < kIterativeThreshold) {
        return false;
    }
    // A solid of this size costs more than the limit, whatever its shape.
    if (free > kNeverDirect || !(options.directOperations > 0.0)) {
        return true;
    }
    auto solver = std::make_unique<SparseCholesky>(
        DirectOptions{.threads = options.threads, .control = options.control});
    const DirectEstimate cost = solver->analyze(matrix);
    const auto memory = static_cast<double>(platform::availableMemory());
    if (cost.operations > options.directOperations ||
        (memory > 0.0 && static_cast<double>(cost.bytes) > kDirectMemory * memory)) {
        return true;
    }
    if (direct != nullptr) {
        *direct = std::move(solver);
    }
    return false;
}

int threadsOf(const StaticOptions& options)
{
    return options.threads > 0 ? options.threads : tbb::info::default_concurrency();
}

BlockLayout blockLayout(const StaticProblem& problem)
{
    const DofMap& dofs = problem.dofs();
    BlockLayout layout;
    layout.place.reserve(static_cast<std::size_t>(dofs.freeCount()));
    // The equations go node by node, and by type within a node: the
    // translations, the rotations and the rest are a block each.
    NodeIndex node = -1;
    int kind = -1;
    for (DofIndex d = 0; d < dofs.size(); ++d) {
        if (dofs.equation(d) < 0) {
            continue;
        }
        const int type = static_cast<int>(dofs.typeOf(d));
        if (dofs.nodeOf(d) != node || type / 3 != kind) {
            node = dofs.nodeOf(d);
            kind = type / 3;
            ++layout.blocks;
            layout.points.push_back(
                kind == 0 ? problem.mesh().nodeCoordinates(node)
                          : Eigen::Vector3d::Constant(std::numeric_limits<double>::quiet_NaN()));
        }
        layout.place.push_back((3 * (layout.blocks - 1)) + (type % 3));
    }
    return layout;
}

Expected<std::unique_ptr<LinearSolver>>
factorizeStatic(const Model& model, const StaticProblem& problem, const SparseMatrix& matrix,
                const StaticOptions& options, std::unique_ptr<SparseCholesky> direct)
{
    if (useIterative(problem, options, matrix, &direct)) {
        auto solver = std::make_unique<IterativeSolver>(
            IterativeOptions{.tolerance = options.tolerance,
                             .maxIterations = options.maxIterations,
                             .threads = options.threads,
                             .control = options.control,
                             .layout = blockLayout(problem),
                             .accelerator = options.accelerator});
        if (auto factorized = solver->factorize(matrix); !factorized) {
            return withReducedHint(model, iterativeError(problem, *solver, factorized.error()));
        }
        return solver;
    }
    auto solver = direct ? std::move(direct)
                         : std::make_unique<SparseCholesky>(DirectOptions{
                               .threads = options.threads, .control = options.control});
    if (auto factorized = solver->factorize(matrix); !factorized) {
        return withReducedHint(model, mechanismError(problem, matrix, *solver, factorized.error()));
    }
    return solver;
}

Expected<Eigen::VectorXd> solveStatic(const Model& model, const StaticProblem& problem,
                                      const LinearSolver& solver, const Eigen::VectorXd& rhs)
{
    auto solution = solver.solve(rhs);
    const auto* iterative = dynamic_cast<const IterativeSolver*>(&solver);
    if (solution || iterative == nullptr) {
        return solution;
    }
    auto failure = iterativeError(problem, *iterative, solution.error());
    // Not when the solver only did not converge in time.
    return solution.error().message.starts_with("The iterative solver did not converge")
               ? failure
               : withReducedHint(model, std::move(failure));
}

} // namespace detail

Expected<StaticResult> runLinearStatic(const Model& model, const StaticOptions& options)
{
    // REQ-011-08, 09: the control is checked between the stages; the
    // assembly and the recovery check it by blocks of elements.
    const RunControl& control = options.control;
    if (control.cancelled()) {
        return makeCancelled();
    }
    // REQ-025-20: the time of each stage; the assembly includes the
    // preparation (validation, dofs).
    StaticResult::SolverReport report;
    auto clock = std::chrono::steady_clock::now();
    auto prepared = detail::StaticProblem::prepare(model, options, false);
    if (!prepared) {
        return tl::unexpected(prepared.error());
    }
    const detail::StaticProblem& problem = **prepared;
    Eigen::VectorXd applied;
    auto system = problem.assemble(&applied);
    if (!system) {
        return tl::unexpected(system.error());
    }
    if (auto stable = problem.checkDiagonal(system->matrix); !stable) {
        return tl::unexpected(stable.error());
    }
    report.assembly = secondsSince(clock);
    report.dofs = problem.dofs().freeCount();
    StaticOptions chosen = options;
    // The iterative solver that Auto takes for a large model of 3D elements
    // only: when it does not converge, the direct one follows, which needs no
    // convergence (design 036 §4.5).
    std::unique_ptr<SparseCholesky> direct;
    report.threads = detail::threadsOf(options);
    clock = std::chrono::steady_clock::now();
    report.iterative = detail::useIterative(problem, options, system->matrix, &direct);
    const double choice = secondsSince(clock);
    const bool tried = options.solver == SolverKind::Auto && report.iterative;
    chosen.solver = report.iterative ? SolverKind::Iterative : SolverKind::Direct;
    Expected<std::unique_ptr<LinearSolver>> solver = std::unique_ptr<LinearSolver>();
    Expected<Eigen::VectorXd> free = Eigen::VectorXd();
    for (int attempt = 0; attempt < 2; ++attempt) {
        report.iterative = chosen.solver == SolverKind::Iterative;
        control.report({.stage = RunStage::Factorization, .fraction = -1.0, .iteration = 0});
        if (control.cancelled()) {
            return makeCancelled();
        }
        // REQ-025-16, 18, 19: direct, or the preconditioned conjugate gradients,
        // which report the Solution stage with the iteration and the residual.
        clock = std::chrono::steady_clock::now();
        solver = detail::factorizeStatic(model, problem, system->matrix, chosen, std::move(direct));
        report.factorization = choice + secondsSince(clock);
        if (solver) {
            if (!report.iterative) {
                control.report({.stage = RunStage::Solution, .fraction = -1.0, .iteration = 0});
            }
            if (control.cancelled()) {
                return makeCancelled();
            }
            clock = std::chrono::steady_clock::now();
            free = detail::solveStatic(model, problem, **solver, system->rhs);
        }
        const bool diverged =
            solver && !free && !free.error().cancelled &&
            free.error().message.starts_with("The iterative solver did not converge");
        if (!tried || !diverged) {
            break;
        }
        chosen.solver = SolverKind::Direct;
    }
    if (!solver) {
        return tl::unexpected(solver.error());
    }
    if (!free) {
        return tl::unexpected(free.error());
    }
    if (const auto* iterative = dynamic_cast<const IterativeSolver*>(solver->get())) {
        report.iterations = iterative->report().iterations;
        report.residual = iterative->report().residual;
        report.device = iterative->report().device;
        report.fallback = iterative->report().fallback;
    } else if (const double norm = system->rhs.norm(); norm > 0.0) {
        // The relative residual of the direct solution, for the report.
        const Eigen::VectorXd r =
            system->rhs - system->matrix.selfadjointView<Eigen::Lower>() * *free;
        report.residual = r.norm() / norm;
    }
    if (const auto* factor = dynamic_cast<const SparseCholesky*>(solver->get())) {
        report.factorBytes = factor->factorBytes();
    }
    report.solution = secondsSince(clock);
    if (control.cancelled()) {
        return makeCancelled();
    }
    clock = std::chrono::steady_clock::now();
    auto result = problem.recover(problem.valuesOf(*free), true, false, nullptr, &applied);
    if (!result) {
        return result;
    }
    report.recovery = secondsSince(clock);
    result->solver = report;
    return result;
}

std::vector<NodeIndex> connectedNodes(const Model& model)
{
    if (!model.mesh || model.solidConnections.empty()) {
        return {};
    }
    detail::Validation validation = detail::validateModel(model);
    const bool solvable =
        std::ranges::all_of(validation.issues, [](const ModelIssue& i) { return i.warning; });
    return solvable ? std::move(validation.tables.connected) : std::vector<NodeIndex>{};
}

std::vector<ModelIssue> validate(const Model& model)
{
    if (!model.mesh) {
        return {{.message = "The model has no mesh."}};
    }
    return detail::validateModel(model).issues;
}

} // namespace fem::core
