#include <fem/geom/curve_algorithms.hpp>

#include <cmath>
#include <cstddef>
#include <stdexcept>

namespace fem::geom {

// Moved from the mesher (fractionsOf, feature 009), with the same
// computations, so that the meshes do not change (design §5.2).
std::vector<double> gradedFractions(int n, double ratio, Grading grading)
{
    if (n < 1) {
        throw std::invalid_argument("gradedFractions: at least one division");
    }
    if (!std::isfinite(ratio) || ratio <= 0.0) {
        throw std::invalid_argument("gradedFractions: the ratio must be finite and positive");
    }
    std::vector<double> lengths(static_cast<std::size_t>(n), 1.0);
    if (ratio != 1.0) {
        if (grading == Grading::TowardEnd && n > 1) {
            const double q = std::pow(ratio, 1.0 / (n - 1));
            for (int k = 1; k < n; ++k) {
                lengths[static_cast<std::size_t>(k)] = lengths[static_cast<std::size_t>(k - 1)] * q;
            }
        } else if (grading == Grading::TowardBoth) {
            // From both ends to the middle: m sizes, mirrored.
            const int m = (n + 1) / 2;
            if (m > 1) {
                const double q = std::pow(ratio, 1.0 / (m - 1));
                for (int k = 1; k < m; ++k) {
                    const double l = lengths[static_cast<std::size_t>(k - 1)] * q;
                    lengths[static_cast<std::size_t>(k)] = l;
                    lengths[static_cast<std::size_t>(n - 1 - k)] = l;
                }
            }
        }
    }
    double total = 0.0;
    for (const double l : lengths) {
        total += l;
    }
    std::vector<double> fractions{0.0};
    double sum = 0.0;
    for (int k = 0; k + 1 < n; ++k) {
        sum += lengths[static_cast<std::size_t>(k)];
        fractions.push_back(sum / total);
    }
    fractions.push_back(1.0); // the end exactly
    return fractions;
}

} // namespace fem::geom
