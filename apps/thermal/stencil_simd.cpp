#include "stencil.hpp"

namespace symbolic::thermal::detail {

void threshold_simd(HeaterThreshold rule, std::span<const CellDigit> window,
                    std::span<HeaterDigit> output) noexcept
{
    #pragma omp simd
    for (std::size_t i = 0; i < output.size(); ++i) {
        const auto sum = static_cast<CellDigit>(window[i] + window[i + 2]);
        output[i] = rule.select(sum, window[i + 1]);
    }
}

} // namespace symbolic::thermal::detail
