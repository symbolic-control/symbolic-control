#pragma once

#include <cstddef>

#include <symbolic/core/result.hpp>

namespace symbolic::detail {

// Honors the current process affinity, OpenMP limits, and nested execution.
[[nodiscard]]
std::size_t openmp_worker_limit(std::size_t requested) noexcept;

using OpenmpChunk = void (*)(const void*, std::size_t) noexcept;

// Runs each chunk exactly once with the caller's floating-point environment.
// Chunks own disjoint output. Returns the actual team size.
[[nodiscard]]
Result<std::size_t> run_openmp_chunks(
    std::size_t chunks, std::size_t worker_limit,
    const void* context, OpenmpChunk process);

template<class Process>
    requires requires(const Process& process, std::size_t index) {
        { process(index) } noexcept;
    }
[[nodiscard]]
Result<std::size_t> run_openmp_chunks(
    std::size_t chunks, std::size_t worker_limit, const Process& process)
{
    return run_openmp_chunks(chunks, worker_limit, &process,
        [](const void* context, std::size_t index) noexcept {
            (*static_cast<const Process*>(context))(index);
        });
}

} // namespace symbolic::detail
