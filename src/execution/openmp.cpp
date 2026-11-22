#include <symbolic/execution/openmp.hpp>
#include <symbolic/execution/detail/openmp_chunks.hpp>

#if defined(_OPENMP)
#include <algorithm>
#include <cfenv>
#include <omp.h>
#endif

namespace symbolic {

bool openmp_available() noexcept
{
#if defined(_OPENMP)
    return true;
#else
    return false;
#endif
}

namespace detail {

std::size_t openmp_worker_limit([[maybe_unused]] std::size_t requested) noexcept
{
#if defined(_OPENMP)
    if (!omp_in_parallel()) {
        return std::min({
            requested, static_cast<std::size_t>(omp_get_thread_limit()),
            static_cast<std::size_t>(omp_get_num_procs())
        });
    }
#endif
    return 1;
}

Result<std::size_t> run_openmp_chunks(
    std::size_t chunks, std::size_t worker_limit,
    const void* context, OpenmpChunk process)
{
    using Output = Result<std::size_t>;
    constexpr auto operation = "run_openmp_chunks";
#if defined(_OPENMP)
    const auto workers = openmp_worker_limit(std::min(chunks, worker_limit));
    if (workers <= 1) {
        for (std::size_t i = 0; i < chunks; ++i) {
            process(context, i);
        }
        return Output::success(1);
    }

    std::fenv_t caller{};
    if (std::fegetenv(&caller) != 0) {
        return Output::failure({
            ErrorCode::backend_failure, operation, "Unable to read the caller's floating-point environment."
        });
    }

    int actual = 1;
    int environment_failed = 0;
    const auto requested = static_cast<int>(workers);
    #pragma omp parallel num_threads(requested) default(none) \
        shared(chunks, context, process, caller, actual) reduction(|: environment_failed)
    {
        const bool background_worker = omp_get_thread_num() != 0;
        std::fenv_t previous{};
        const bool saved = !background_worker || std::fegetenv(&previous) == 0;
        const bool ready = saved && (!background_worker || std::fesetenv(&caller) == 0);
        environment_failed |= !ready;
        if (!background_worker) {
            actual = omp_get_num_threads();
        }

        #pragma omp for schedule(static) nowait
        for (std::size_t i = 0; i < chunks; ++i) {
            if (ready) {
                process(context, i);
            }
        }

        if (background_worker && saved) {
            environment_failed |= std::fesetenv(&previous) != 0;
        }
    }
    if (environment_failed != 0) {
        return Output::failure({
            ErrorCode::backend_failure, operation, "Unable to set or restore a worker's floating-point environment."
        });
    }
    return Output::success(static_cast<std::size_t>(actual));
#else
    static_cast<void>(chunks);
    static_cast<void>(worker_limit);
    static_cast<void>(context);
    static_cast<void>(process);
    return Output::failure({
        ErrorCode::unsupported_configuration, operation, "Build with OPENMP=1 to use the OpenMP backend."
    });
#endif
}

} // namespace detail
} // namespace symbolic
