#pragma once

#include <fem/core/time_function.hpp>

#include <Eigen/Core>
#include <cstdint>

namespace fem::setup {

// REQ-011-01 (design 011 §4): the analysis of the document and its options,
// for every case. Apart from analysis.hpp, which needs the document.
enum class AnalysisType : std::uint8_t { Linear, SecondOrder, Buckling, Modal, Transient };

// REQ-025-17: the linear solver (core::SolverKind, same order).
enum class SolverChoice : std::uint8_t { Auto, Direct, Iterative };
// REQ-038-10: the graphics card for the iterative solver: when there is one, or
// never.
enum class GpuChoice : std::uint8_t { Auto, Off };

// REQ-033-02: the mass of the modal analysis (core::MassKind, same order).
enum class MassChoice : std::uint8_t { Consistent, Lumped };

// Feature 034: core::TimeIntegration and core::InitialState, same order.
enum class IntegrationChoice : std::uint8_t { Newmark, Modal };
enum class InitialChoice : std::uint8_t { AtRest, Equilibrium };
// REQ-034-04: no damping; Rayleigh by its two coefficients, or by the damping
// ratios at two frequencies; the same ratio in every mode (modal only).
enum class DampingChoice : std::uint8_t { None, Coefficients, TwoRatios, ModalRatio };

// REQ-034-02 to 09: the transient analysis (its mass is AnalysisSettings::mass).
struct TransientSettings
{
    IntegrationChoice method = IntegrationChoice::Newmark;
    double duration = 1.0; // seconds
    double step = 0.01;
    int outputEvery = 1; // steps between the instants kept
    InitialChoice initial = InitialChoice::AtRest;
    double newmarkBeta = 0.25;
    double newmarkGamma = 0.5;
    int modes = 10; // Modal
    DampingChoice damping = DampingChoice::None;
    double alpha = 0.0; // Coefficients: 1/s and s
    double beta = 0.0;
    double frequency1 = 1.0; // TwoRatios: Hz
    double ratio1 = 0.05;
    double frequency2 = 10.0;
    double ratio2 = 0.05;
    double ratio = 0.05; // ModalRatio
    // REQ-034-06: the acceleration of the base (m/s^2), times the function.
    bool groundMotion = false;
    Eigen::Vector3d groundAcceleration = Eigen::Vector3d::Zero();
    core::TimeFunction groundFunction{};
    friend bool operator==(const TransientSettings&, const TransientSettings&) = default;
};

// The defaults are those of the core (SecondOrderOptions, BucklingOptions,
// ModalOptions).
struct AnalysisSettings
{
    AnalysisType type = AnalysisType::Linear;
    double tolerance = 1e-8; // second order
    int maxIterations = 50;  // second order
    int modes = 1;           // buckling
    // REQ-025-16, 17: the linear solver; Auto lets the analysis choose.
    SolverChoice solver = SolverChoice::Auto;
    double solverTolerance = 1e-8;
    int solverIterations = 0; // 0: automatic
    GpuChoice gpu = GpuChoice::Auto;
    // REQ-033-01, 02: the modal analysis.
    int frequencies = 10;
    MassChoice mass = MassChoice::Consistent;
    TransientSettings transient{}; // Feature 034
    friend bool operator==(const AnalysisSettings&, const AnalysisSettings&) = default;
};

} // namespace fem::setup
