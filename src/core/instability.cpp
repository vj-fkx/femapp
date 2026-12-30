#include "detail/instability.hpp"

#include <fem/core/beam_result.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace fem::core::detail {

namespace {

constexpr int kInverseIterations = 3;
constexpr double kMechanismShift = 1e-8; // of the diagonal of each equation
constexpr double kMoving = 1e-3;         // of the largest movement
constexpr double kTieScale = 1e6;        // movements equal to 1e-6 tie, by id

// A fixed start vector in [-0.5, 0.5), by a multiplicative hash: the same on
// every platform (the distributions of <random> are not).
Eigen::VectorXd startVector(Eigen::Index n)
{
    Eigen::VectorXd x(n);
    for (Eigen::Index i = 0; i < n; ++i) {
        const auto h = static_cast<std::uint32_t>(static_cast<std::uint64_t>(i + 1) * 2654435761U);
        x[i] = static_cast<double>(h) / 4294967296.0 - 0.5;
    }
    return x;
}

} // namespace

Expected<Eigen::VectorXd> instabilityMode(const StaticProblem& problem, const SparseMatrix& matrix,
                                          double delta)
{
    const Eigen::Index n = matrix.rows();
    if (n == 0) {
        return makeError("No free dof to move.");
    }
    const Eigen::VectorXd diagonal = matrix.diagonal();
    const double largest = diagonal.cwiseAbs().maxCoeff();
    if (!(largest > 0.0)) {
        return makeError("The matrix has no stiffness.");
    }
    SparseMatrix shifted = matrix;
    if (delta != 0.0) {
        for (Eigen::Index i = 0; i < n; ++i) {
            const double d = std::abs(diagonal[i]) > 0.0 ? std::abs(diagonal[i]) : largest;
            shifted.coeffRef(i, i) += delta * d;
        }
    }
    SparseCholesky solver;
    if (auto factorized = solver.factorizeIndefinite(shifted); !factorized) {
        return tl::unexpected(factorized.error());
    }
    Eigen::VectorXd x = startVector(n);
    for (int k = 0; k < kInverseIterations; ++k) {
        auto y = solver.solve(x);
        if (!y) {
            return tl::unexpected(y.error());
        }
        const double norm = y->norm();
        if (!(norm > 0.0) || !std::isfinite(norm)) {
            return makeError("The inverse iteration lost the mode.");
        }
        x = *y / norm;
    }
    return problem.valuesOf(x, false);
}

Eigen::VectorXd scaledMovement(const StaticProblem& problem, const Eigen::VectorXd& mode)
{
    const BoundingBox box = problem.mesh().boundingBox();
    double size = box.isEmpty() ? 0.0 : (box.max - box.min).norm();
    if (!(size > 0.0)) {
        size = 1.0;
    }
    const DofMap& dofs = problem.dofs();
    Eigen::VectorXd movement(mode.size());
    for (DofIndex d = 0; d < dofs.size(); ++d) {
        double scale = 1.0;
        switch (dofs.typeOf(d)) {
        case DofType::RX:
        case DofType::RY:
        case DofType::RZ:
            scale = size;
            break;
        case DofType::Warp:
            scale = size * size;
            break;
        default:
            break;
        }
        movement[d] = std::abs(mode[d]) * scale;
    }
    return movement;
}

InstabilitySite mechanismSite(const StaticProblem& problem, const Eigen::VectorXd& mode)
{
    InstabilitySite site;
    const Eigen::VectorXd movement = scaledMovement(problem, mode);
    if (movement.size() == 0) {
        return site;
    }
    Eigen::Index most = 0;
    const double largest = movement.maxCoeff(&most);
    if (!(largest > 0.0)) {
        return site;
    }
    const Mesh& mesh = problem.mesh();
    const DofMap& dofs = problem.dofs();
    // The dof cited is the largest translation, which is what a user looks
    // for; a rotation or the warping only when no translation moves.
    site.dof = static_cast<DofIndex>(most);
    double translation = 0.0;
    for (DofIndex d = 0; d < dofs.size(); ++d) {
        const DofType type = dofs.typeOf(d);
        const bool moves = type == DofType::U || type == DofType::V || type == DofType::W;
        if (moves && movement[d] > translation) {
            translation = movement[d];
            if (translation > kMoving * largest) {
                site.dof = d;
            }
        }
    }
    std::vector<double> ofNode(static_cast<std::size_t>(mesh.nodeCount()), 0.0);
    for (DofIndex d = 0; d < dofs.size(); ++d) {
        double& node = ofNode[static_cast<std::size_t>(dofs.nodeOf(d))];
        node = std::max(node, movement[d]);
    }
    std::vector<std::pair<double, ElementIndex>> moving;
    for (const ElementSet& set : problem.sets()) {
        for (const ElementIndex e : set.elements) {
            double m = 0.0;
            for (const NodeIndex node : mesh.elementNodes(e)) {
                m = std::max(m, ofNode[static_cast<std::size_t>(node)]);
            }
            if (m > kMoving * largest) {
                // Equal movements (to 1e-6 of the largest) tie, broken by id.
                moving.emplace_back(std::round(m / largest * kTieScale), e);
            }
        }
    }
    std::ranges::sort(moving, [&](const auto& a, const auto& b) {
        if (a.first != b.first) {
            return a.first > b.first;
        }
        return mesh.elementId(a.second) < mesh.elementId(b.second);
    });
    for (const auto& [m, e] : moving) {
        if (site.elements.empty() || site.elements.back() != e) {
            site.elements.push_back(e);
        }
    }
    return site;
}

std::string elementList(const Mesh& mesh, const std::vector<ElementIndex>& elements)
{
    std::string text = elements.size() == 1 ? "element " : "elements ";
    const std::size_t shown = std::min(elements.size(), kListedElements);
    for (std::size_t i = 0; i < shown; ++i) {
        text += (i == 0 ? "" : ", ") + std::to_string(mesh.elementId(elements[i]));
    }
    if (elements.size() > shown) {
        text += " and " + std::to_string(elements.size() - shown) + " more";
    }
    return text;
}

std::vector<ElementIndex> elementsAtNode(const StaticProblem& problem, NodeIndex node)
{
    const Mesh& mesh = problem.mesh();
    std::vector<ElementIndex> found;
    for (const ElementSet& set : problem.sets()) {
        for (const ElementIndex e : set.elements) {
            if (std::ranges::find(mesh.elementNodes(e), node) != mesh.elementNodes(e).end()) {
                found.push_back(e);
            }
        }
    }
    std::ranges::sort(found, [&](ElementIndex a, ElementIndex b) {
        return mesh.elementId(a) < mesh.elementId(b);
    });
    const auto [first, last] = std::ranges::unique(found);
    found.erase(first, last);
    return found;
}

tl::unexpected<Error> mechanismError(const StaticProblem& problem, const SparseMatrix& matrix,
                                     const SparseCholesky& failed, const Error& fallback)
{
    const auto eq = failed.singularEquation();
    if (!eq) {
        return tl::unexpected(fallback); // cancelled, or no memory
    }
    if (auto mode = instabilityMode(problem, matrix, kMechanismShift)) {
        const InstabilitySite site = mechanismSite(problem, *mode);
        if (site.dof >= 0 && !site.elements.empty()) {
            return makeError("The structure is a mechanism: " + problem.dofLabel(site.dof) +
                             " can move without resistance, with the " +
                             elementList(problem.mesh(), site.elements) +
                             " (a support may be missing).");
        }
    }
    // The node and dof of the pivot alone (REQ-007-15).
    return makeError("The structure is a mechanism: " + problem.equationLabel(*eq) +
                     " can move without resistance (a support may be missing).");
}

Expected<InstabilitySite> unstableSite(const StaticProblem& problem, const Eigen::VectorXd& mode)
{
    InstabilitySite site = mechanismSite(problem, mode);
    auto energies =
        elementEnergies(problem.mesh(), problem.dofs(), problem.sets(), mode, problem.threads());
    if (!energies) {
        return tl::unexpected(energies.error());
    }
    const double most = std::ranges::min(*energies);
    if (!(most < 0.0)) {
        return site; // no element of negative energy: those that move
    }
    const Mesh& mesh = problem.mesh();
    std::vector<std::pair<double, ElementIndex>> negative;
    for (std::size_t e = 0; e < energies->size(); ++e) {
        const double energy = (*energies)[e];
        if (energy < -kMoving * -most) {
            // Equal energies (to 1e-6 of the most negative) tie, broken by id.
            negative.emplace_back(std::round(energy / -most * kTieScale),
                                  static_cast<ElementIndex>(e));
        }
    }
    std::ranges::sort(negative, [&](const auto& a, const auto& b) {
        if (a.first != b.first) {
            return a.first < b.first;
        }
        return mesh.elementId(a.second) < mesh.elementId(b.second);
    });
    site.elements.clear();
    for (const auto& [energy, e] : negative) {
        site.elements.push_back(e);
    }
    return site;
}

tl::unexpected<Error> secondOrderError(const StaticProblem& problem, const SparseMatrix& matrix,
                                       int iteration, const SparseCholesky* factorization)
{
    const std::string head = "The structure is unstable under these loads: the second-order "
                             "stiffness lost its stability at iteration " +
                             std::to_string(iteration);
    std::optional<std::int32_t> eq;
    if (factorization != nullptr) {
        eq = factorization->firstNegativeEquation();
        if (!eq) {
            eq = factorization->singularEquation();
        }
    }
    if (eq) {
        // The mode of the eigenvalue nearest zero; shifted if K is singular.
        auto mode = instabilityMode(problem, matrix, 0.0);
        if (!mode) {
            mode = instabilityMode(problem, matrix, kMechanismShift);
        }
        if (mode) {
            const auto site = unstableSite(problem, *mode);
            if (site && site->dof >= 0 && !site->elements.empty()) {
                return makeError(head + ": " + problem.dofLabel(site->dof) +
                                 " moves the most, and the " +
                                 elementList(problem.mesh(), site->elements) +
                                 (site->elements.size() == 1 ? " drives" : " drive") + " it.");
            }
        }
        return makeError(head + " (at " + problem.equationLabel(*eq) + ").");
    }
    const ElementIndex element = problem.unstableElement();
    if (element >= 0) {
        std::string plane;
        if (const auto shape = problem.internalMode(element)) {
            // The largest local displacement across the bar: y or z.
            double y = 0.0;
            double z = 0.0;
            constexpr int kSamples = 64;
            for (int i = 0; i <= kSamples; ++i) {
                const Eigen::Vector3d d = shape->at(shape->length() * i / kSamples).displacement;
                y = std::max(y, std::abs(d.y()));
                z = std::max(z, std::abs(d.z()));
            }
            plane = y >= z ? ", buckling in its local y direction"
                           : ", buckling in its local z direction";
        }
        return makeError(head + " (inside the element " +
                         std::to_string(problem.mesh().elementId(element)) + plane + ").");
    }
    return makeError(head + ".");
}

} // namespace fem::core::detail
