#pragma once

// Feature 014 (T05, design §5.1 and §12 item 4): the drawing and the model
// document in the project file, with the core types the document uses.

#include "json_codec.hpp"

#include <fem/core/dof_map.hpp>
#include <fem/core/element_integration.hpp>
#include <fem/core/model.hpp>
#include <fem/geom/drawing.hpp>
#include <fem/setup/analysis_settings.hpp>
#include <fem/setup/document.hpp>
#include <fem/setup/units.hpp>

#include <array>
#include <utility>

namespace fem::io::detail {

template <>
struct EnumNames<setup::UnitSystem>
{
    static constexpr std::array kNames{
        std::pair{setup::UnitSystem::NewtonMetre, "NewtonMetre"},
        std::pair{setup::UnitSystem::KilonewtonMetre, "KilonewtonMetre"},
        std::pair{setup::UnitSystem::NewtonMillimetre, "NewtonMillimetre"},
        std::pair{setup::UnitSystem::KilogramForceCentimetre, "KilogramForceCentimetre"},
        std::pair{setup::UnitSystem::PoundInch, "PoundInch"}};
};

template <>
struct EnumNames<setup::AnalysisType>
{
    static constexpr std::array kNames{std::pair{setup::AnalysisType::Linear, "Linear"},
                                       std::pair{setup::AnalysisType::SecondOrder, "SecondOrder"},
                                       std::pair{setup::AnalysisType::Buckling, "Buckling"},
                                       std::pair{setup::AnalysisType::Modal, "Modal"},
                                       std::pair{setup::AnalysisType::Transient, "Transient"}};
};

template <>
struct EnumNames<core::DofType>
{
    static constexpr std::array kNames{
        std::pair{core::DofType::U, "U"},   std::pair{core::DofType::V, "V"},
        std::pair{core::DofType::W, "W"},   std::pair{core::DofType::RX, "RX"},
        std::pair{core::DofType::RY, "RY"}, std::pair{core::DofType::RZ, "RZ"},
        std::pair{core::DofType::T, "T"},   std::pair{core::DofType::Warp, "Warp"}};
};

template <>
struct EnumNames<core::ElementKind>
{
    static constexpr std::array kNames{std::pair{core::ElementKind::Truss2D, "Truss2D"},
                                       std::pair{core::ElementKind::Truss3D, "Truss3D"},
                                       std::pair{core::ElementKind::Beam2D, "Beam2D"},
                                       std::pair{core::ElementKind::Beam3D, "Beam3D"}};
};

template <>
struct EnumNames<core::BeamTheory>
{
    static constexpr std::array kNames{
        std::pair{core::BeamTheory::EulerBernoulli, "EulerBernoulli"},
        std::pair{core::BeamTheory::Timoshenko, "Timoshenko"}};
};

template <>
struct EnumNames<core::Axes>
{
    static constexpr std::array kNames{std::pair{core::Axes::Global, "Global"},
                                       std::pair{core::Axes::Local, "Local"}};
};

template <>
struct EnumNames<core::CurvedFormulation>
{
    static constexpr std::array kNames{
        std::pair{core::CurvedFormulation::Arc, "Arc"},
        std::pair{core::CurvedFormulation::Isoparametric, "Isoparametric"}};
};

template <>
struct EnumNames<core::WarpingCondition>
{
    static constexpr std::array kNames{std::pair{core::WarpingCondition::Free, "Free"},
                                       std::pair{core::WarpingCondition::Restrained, "Restrained"},
                                       std::pair{core::WarpingCondition::Elastic, "Elastic"},
                                       std::pair{core::WarpingCondition::Continuous, "Continuous"}};
};

template <>
struct EnumNames<core::BarEnd>
{
    static constexpr std::array kNames{std::pair{core::BarEnd::Start, "Start"},
                                       std::pair{core::BarEnd::End, "End"},
                                       std::pair{core::BarEnd::Both, "Both"}};
};

// Feature 024 (REQ-024-22).
template <>
struct EnumNames<core::PlaneState>
{
    static constexpr std::array kNames{std::pair{core::PlaneState::PlaneStress, "PlaneStress"},
                                       std::pair{core::PlaneState::PlaneStrain, "PlaneStrain"},
                                       std::pair{core::PlaneState::Axisymmetric, "Axisymmetric"}};
};

template <>
struct EnumNames<core::QuadFormulation>
{
    static constexpr std::array kNames{
        std::pair{core::QuadFormulation::IncompatibleModes, "IncompatibleModes"},
        std::pair{core::QuadFormulation::Standard, "Standard"}};
};

template <>
struct EnumNames<core::EdgeAxes>
{
    static constexpr std::array kNames{std::pair{core::EdgeAxes::Global, "Global"},
                                       std::pair{core::EdgeAxes::NormalTangent, "NormalTangent"}};
};

template <>
struct EnumNames<core::ConnectionKind>
{
    static constexpr std::array kNames{std::pair{core::ConnectionKind::Rigid, "Rigid"},
                                       std::pair{core::ConnectionKind::Hinge, "Hinge"}};
};

template <>
struct EnumNames<core::ShellEdgeAxes>
{
    static constexpr std::array kNames{std::pair{core::ShellEdgeAxes::Global, "Global"},
                                       std::pair{core::ShellEdgeAxes::Local, "Local"}};
};

template <>
struct EnumNames<setup::EdgeLoad::Kind>
{
    static constexpr std::array kNames{std::pair{setup::EdgeLoad::Kind::Pressure, "Pressure"},
                                       std::pair{setup::EdgeLoad::Kind::Traction, "Traction"}};
};

// Feature 025 (REQ-025-26).
template <>
struct EnumNames<core::HexFormulation>
{
    static constexpr std::array kNames{
        std::pair{core::HexFormulation::IncompatibleModes, "IncompatibleModes"},
        std::pair{core::HexFormulation::Standard, "Standard"}};
};

// Feature 028 (REQ-028-24).
template <>
struct EnumNames<core::Integration>
{
    static constexpr std::array kNames{std::pair{core::Integration::Full, "Full"},
                                       std::pair{core::Integration::Reduced, "Reduced"}};
};

template <>
struct EnumNames<geom::ElementOrder>
{
    static constexpr std::array kNames{std::pair{geom::ElementOrder::Linear, "Linear"},
                                       std::pair{geom::ElementOrder::Quadratic, "Quadratic"}};
};

template <>
struct EnumNames<geom::ElementFamily>
{
    static constexpr std::array kNames{std::pair{geom::ElementFamily::Serendipity, "Serendipity"},
                                       std::pair{geom::ElementFamily::Lagrange, "Lagrange"}};
};

template <>
struct EnumNames<core::FaceLoad::Kind>
{
    static constexpr std::array kNames{std::pair{core::FaceLoad::Kind::Pressure, "Pressure"},
                                       std::pair{core::FaceLoad::Kind::Traction, "Traction"}};
};

template <>
struct EnumNames<setup::GpuChoice>
{
    static constexpr std::array kNames{std::pair{setup::GpuChoice::Auto, "Auto"},
                                       std::pair{setup::GpuChoice::Off, "Off"}};
};
template <>
struct EnumNames<setup::SolverChoice>
{
    static constexpr std::array kNames{std::pair{setup::SolverChoice::Auto, "Auto"},
                                       std::pair{setup::SolverChoice::Direct, "Direct"},
                                       std::pair{setup::SolverChoice::Iterative, "Iterative"}};
};

template <>
struct EnumNames<setup::MassChoice>
{
    static constexpr std::array kNames{std::pair{setup::MassChoice::Consistent, "Consistent"},
                                       std::pair{setup::MassChoice::Lumped, "Lumped"}};
};

// {"type", "tolerance", "maxIterations", "modes"}, and "solver",
// "solverTolerance", "solverIterations" (version 9) when not at their
// defaults: of the document and of each result.
[[nodiscard]] Json writeAnalysisSettings(const setup::AnalysisSettings& settings);
[[nodiscard]] Decoded<setup::AnalysisSettings> readAnalysisSettings(const JsonReader& value);

// {"lastId": n, "entities": [{"id": n, "line": {...}}, ...]}, in the order of
// the drawing.
[[nodiscard]] Json writeDrawing(const geom::Drawing& drawing);
// Feature 018 (design §5.9): a dimension style, as in the drawing (and in
// the migration of version 2).
[[nodiscard]] Json writeDimStyle(const geom::DimStyle& style);
// REQ-019b-25: the settings of the solids, as the drawing keeps them.
[[nodiscard]] Json writeSolidSettings(const geom::SolidSettings& settings);
// A drawing restored from `value`; the ids must be non-zero and distinct.
[[nodiscard]] Decoded<geom::Drawing> readDrawing(const JsonReader& value);

// {"lastId", "activeCase", "analysis", "items"}. The unit system goes at the
// root of the file (design §5.1), apart.
[[nodiscard]] Json writeDocument(const setup::Document& document);
[[nodiscard]] Decoded<setup::Document> readDocument(const JsonReader& value,
                                                    setup::UnitSystem units);

} // namespace fem::io::detail
