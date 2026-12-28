#include <fem/core/shell_element.hpp>

namespace fem::core {

ShellElement::ShellElement(std::span<const ShellData> data)
    : m_data(data)
{}

DofMask ShellElement::dofsAt(ElementType /*type*/, int /*localNode*/) const
{
    return static_cast<DofMask>(mask(DofType::U) | mask(DofType::V) | mask(DofType::W) |
                                mask(DofType::RX) | mask(DofType::RY) | mask(DofType::RZ));
}

Expected<void> ShellElement::compute(const ElementNodes& /*nodes*/, ElementIndex /*element*/,
                                     Eigen::Ref<Eigen::MatrixXd> /*matrix*/,
                                     Eigen::Ref<Eigen::VectorXd> /*vector*/) const
{
    return makeError("Shell elements are not implemented yet."); // 035 T02
}

Expected<void> ShellElement::mass(const ElementNodes& /*nodes*/, ElementIndex /*element*/,
                                  MassKind /*kind*/, Eigen::Ref<Eigen::MatrixXd> /*matrix*/) const
{
    return makeError("Shell elements are not implemented yet."); // 035 T02
}

Expected<ShellFrame> appendShellResult(const ElementNodes& /*nodes*/, const ShellData& /*data*/,
                                       std::span<const ShellMotion> /*motions*/,
                                       ShellTensors& /*out*/)
{
    return makeError("Shell elements are not implemented yet."); // 035 T02
}

std::vector<Eigen::Vector3d> shellSpringForces(const ElementNodes& nodes, const ShellData& /*data*/,
                                               std::span<const Eigen::Vector3d> /*displacements*/)
{
    return std::vector<Eigen::Vector3d>(static_cast<std::size_t>(nodes.count),
                                        Eigen::Vector3d::Zero()); // 035 T02
}

} // namespace fem::core
