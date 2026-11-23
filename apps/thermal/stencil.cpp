#include "factored.hpp"

#include <algorithm>
#include <bit>

#include <symbolic/execution/openmp.hpp>

#if defined(_OPENMP)
#include <omp.h>
#include <symbolic/execution/detail/openmp_chunks.hpp>
#endif

namespace symbolic::thermal {

std::optional<HeaterThreshold> HeaterThreshold::certify(const LocalHeaterMasks& masks) noexcept
{
    const auto minimum = [&](int sum, int own) {
        return std::countr_zero(static_cast<unsigned>(masks[sum][own]));
    };
    // At own digit zero, count the sums for which heat is required. At the
    // last such sum, find the first own digit that can turn the heater off.
    int cutoff = 0;
    while (cutoff < neighbour_sums && minimum(cutoff, 0) == 1) {
        ++cutoff;
    }
    int split = 0;
    if (cutoff != 0) {
        while (split < cells_per_room && minimum(cutoff - 1, split) == 1) {
            ++split;
        }
    }
    const HeaterThreshold rule{static_cast<CellDigit>(cutoff), static_cast<CellDigit>(split)};
    for (int sum = 0; sum < neighbour_sums; ++sum) {
        for (int own = 0; own < cells_per_room; ++own) {
            if (rule.select(sum, own) != minimum(sum, own)) {
                return std::nullopt;
            }
        }
    }
    return rule;
}

Result<void> FactoredSafetyPolicy::configure_stencil(StencilExecution execution) {
    constexpr auto operation = "FactoredSafetyPolicy::configure_stencil";
    if (execution.workers == 0 || (execution.kernel != StencilKernel::table &&
        execution.kernel != StencilKernel::threshold && execution.kernel != StencilKernel::simd)) {
        return Result<void>::failure({ErrorCode::invalid_argument, operation, "Invalid stencil execution choice."});
    }
    if (execution.workers > 1 && !openmp_available()) {
        return Result<void>::failure({ErrorCode::unsupported_configuration, operation,
                                      "Build with OPENMP=1 for multiple factored workers."});
    }
    if (execution.kernel != StencilKernel::table) {
        const auto rule = HeaterThreshold::certify(allowed_);
        if (!rule) {
            return Result<void>::failure({ErrorCode::unsupported_configuration, operation,
                                          "The minimum-heater table does not fit the threshold rule."});
        }
        threshold_ = *rule;
    }
    execution_ = execution;
    return Result<void>::success();
}

void FactoredSafetyPolicy::evaluate_window_unchecked(
    std::span<const CellDigit> window, std::span<HeaterDigit> output) const noexcept
{
    const auto evaluate = [&](std::span<const CellDigit> input, std::span<HeaterDigit> result) {
        switch (execution_.kernel) {
        case StencilKernel::table:
            for (std::size_t i = 0; i < result.size(); ++i) {
                result[i] = minimum_heater_digit(input[i], input[i + 1], input[i + 2]);
            }
            break;
        case StencilKernel::threshold:
            for (std::size_t i = 0; i < result.size(); ++i) {
                const auto sum = static_cast<CellDigit>(input[i] + input[i + 2]);
                result[i] = threshold_.select(sum, input[i + 1]);
            }
            break;
        case StencilKernel::simd:
            detail::threshold_simd(threshold_, input, result);
            break;
        }
    };
#if defined(_OPENMP)
    constexpr std::size_t minimum_rooms_per_worker = 4096;
    if (execution_.workers > 1 && output.size() >= 2 * minimum_rooms_per_worker) {
        const auto limit = symbolic::detail::openmp_worker_limit(
            std::min(execution_.workers, output.size() / minimum_rooms_per_worker));
        if (limit > 1) {
            #pragma omp parallel num_threads(static_cast<int>(limit))
            {
                const auto team = static_cast<std::size_t>(omp_get_num_threads());
                const auto id = static_cast<std::size_t>(omp_get_thread_num());
                const auto width = output.size() / team;
                const auto extra = output.size() % team;
                const auto begin = id * width + std::min(id, extra);
                const auto count = width + (id < extra);
                evaluate(window.subspan(begin, count + 2), output.subspan(begin, count));
            }
            return;
        }
    }
#endif
    evaluate(window, output);
}

void FactoredSafetyPolicy::evaluate_tiled_in_place(std::span<CellDigit> cells) const noexcept {
    std::array<CellDigit, stencil_block_rooms + 2> window;
    const CellDigit first = cells.front();
    CellDigit left = cells.back();
    while (!cells.empty()) {
        const auto count = std::min(cells.size(), stencil_block_rooms);
        window[0] = left;
        std::copy_n(cells.begin(), count, window.begin() + 1);
        window[count + 1] = count == cells.size() ? first : cells[count];
        left = window[count]; // Preserve the next tile's left neighbour before overwriting.
        evaluate_window_unchecked(std::span(window).first(count + 2), cells.first(count));
        cells = cells.subspan(count);
    }
}

void FactoredSafetyPolicy::evaluate_tiled_levels(
    std::span<const CellDigit> cells, VectorView heaters) const noexcept
{
    // Scratch cells also serve callers as the quantized observation.
    std::array<HeaterDigit, stencil_block_rooms> digits;
    heaters.front() = heater_levels[minimum_heater_digit(cells.back(), cells[0], cells[1])];
    heaters.back() = heater_levels[minimum_heater_digit(cells[rooms_ - 2], cells.back(), cells[0])];
    for (std::size_t begin = 1; begin < rooms_ - 1; ) {
        const auto count = std::min(rooms_ - 1 - begin, digits.size());
        const auto block = std::span(digits).first(count);
        evaluate_window_unchecked(cells.subspan(begin - 1, count + 2), block);
        for (std::size_t i = 0; i < count; ++i) {
            heaters[begin + i] = heater_levels[block[i]];
        }
        begin += count;
    }
}

} // namespace symbolic::thermal
