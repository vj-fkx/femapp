#pragma once

#include <cstdint>

namespace fem::setup {

// REQ-011-01 (design 011 §4): the analysis of the document and its options,
// for every case. Apart from analysis.hpp, which needs the document.
enum class AnalysisType : std::uint8_t { Linear, SecondOrder, Buckling, Modal };

// REQ-025-17: the linear solver (core::SolverKind, same order).
enum class SolverChoice : std::uint8_t { Auto, Direct, Iterative };

// REQ-033-02: the mass of the modal analysis (core::MassKind, same order).
enum class MassChoice : std::uint8_t { Consistent, Lumped };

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
    // REQ-033-01, 02: the modal analysis.
    int frequencies = 10;
    MassChoice mass = MassChoice::Consistent;
    friend bool operator==(const AnalysisSettings&, const AnalysisSettings&) = default;
};

} // namespace fem::setup
