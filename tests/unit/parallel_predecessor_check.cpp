#include <symbolic/execution/openmp.hpp>
#include <symbolic/synthesis/explicit_predecessor.hpp>

#include <array>
#include <atomic>
#include <cfenv>
#include <cstddef>
#include <cstdint>
#include <iostream>
#include <stdexcept>
#include <thread>
#include <utility>
#include <vector>

namespace {

using namespace symbolic;

void check(bool condition, const char* message) {
    if (!condition) {
        throw std::runtime_error(message);
    }
}

template<class T>
T value(Result<T> result) {
    if (!result) {
        throw std::runtime_error(result.error().operation + " " + result.error().message);
    }
    return std::move(result).value();
}

struct StateCursor {
    struct Workspace {
        std::optional<SuccessorRange> pending;
    };

    const int rounding_mode;
    const std::thread::id caller = std::this_thread::get_id();
    const StateId failure_state{261};
    mutable std::atomic<unsigned> worker_queries{0};

    std::uint64_t ordinary_state_count() const noexcept { return 260; }
    std::uint64_t command_count() const noexcept { return 3; }

    Result<Workspace> make_workspace() const {
        return Result<Workspace>::success({});
    }

    Result<void> start(StateId state, CommandId command, Workspace& workspace) const {
        if (std::this_thread::get_id() != caller) {
            worker_queries.fetch_add(1, std::memory_order_relaxed);
        }
        if (state == failure_state || std::fegetround() != rounding_mode) {
            workspace.pending.reset();
            return Result<void>::failure({
                ErrorCode::numerical_failure, "StateCursor::start", "Fixture query failed."
            });
        }

        if (state == outside_state) {
            workspace.pending = SuccessorRange{outside_state, outside_state};
        } else if (command.value == 1) {
            if (state.value % 4 == 2) {
                workspace.pending.reset();
            } else {
                workspace.pending = SuccessorRange{StateId{63}, StateId{193}};
            }
        } else {
            // Both commands 2 and 3 are potential winners, so test the tie break.
            workspace.pending = SuccessorRange{StateId{8}, StateId{15}};
        }
        return Result<void>::success();
    }

    Result<std::optional<StateId>> next(Workspace& workspace) const {
        if (!workspace.pending) {
            return Result<std::optional<StateId>>::success(std::nullopt);
        }
        const StateId result = workspace.pending->first;
        if (result == workspace.pending->last) {
            workspace.pending.reset();
        } else {
            ++workspace.pending->first.value;
        }
        return Result<std::optional<StateId>>::success(result);
    }
};

struct RangeCursor : StateCursor {
    bool malformed = false;
    mutable std::atomic<unsigned> range_queries{0};

    Result<std::optional<SuccessorRange>> next_range(Workspace& workspace) const {
        range_queries.fetch_add(1, std::memory_order_relaxed);
        auto pending = std::exchange(workspace.pending, std::nullopt);
        if (malformed && pending) {
            pending->last = StateId{261};
        }
        return Result<std::optional<SuccessorRange>>::success(pending);
    }
};

void check_packed_ranges_and_workers(
    PredecessorBackend backend, int rounding, ParallelWitnessStorage storage,
    CandidatePartition partition)
{
    std::fenv_t saved{};
    check(std::fegetenv(&saved) == 0 && std::fesetround(rounding) == 0,
          "Unable to select the test rounding mode");

    const StateCursor scalar{rounding};
    const RangeCursor ranged{{rounding}};
    auto target = value(PackedStateSet::create(scalar.ordinary_state_count()));
    auto candidates = value(target.make_empty());
    auto serial_output = value(target.make_empty());
    auto parallel_output = value(target.make_empty());
    for (std::uint64_t id = 0; id <= scalar.ordinary_state_count(); ++id) {
        value(target.set(StateId{id}));
        value(candidates.set(StateId{id}, id % 7 != 1));
    }

    using Parallel = ExplicitPredecessor<RangeCursor>;
    const auto invalid_workers = Parallel::create(std::cref(ranged), std::cref(target), PredecessorExecution{0, backend});
    check(!invalid_workers && invalid_workers.error().code == ErrorCode::invalid_argument,
          "A zero worker count was accepted");
    const auto serial = value(ExplicitPredecessor<StateCursor>::create(
        std::cref(scalar), std::cref(target)));
    const PredecessorExecution execution{3, backend, storage, partition};
    const auto parallel = value(Parallel::create(std::cref(ranged), std::cref(target), execution));
    auto serial_workspace = value(serial.make_workspace());
    auto parallel_workspace = value(parallel.make_workspace());
    check(parallel_workspace.last_worker_count() == 0, "A fresh workspace reports a previous team");

    const auto single = value(Parallel::create(
        std::cref(ranged), std::cref(target), PredecessorExecution{1, backend}));
    auto single_workspace = value(single.make_workspace());
    value(single.compute(target, candidates, parallel_output, single_workspace));
    check(single_workspace.last_worker_count() == 1, "A one-worker selection created a team");
    value(parallel.compute(target, candidates, parallel_output, parallel_workspace));
    check(parallel_workspace.retained_witness_bytes() == 0,
          "A scan without a witness callback allocated command buffers");

    bool used_workers = false;
    for (const std::uint64_t hole : {0, 8, 63, 64, 127, 128, 191, 192, 193, 194}) {
        value(target.set(StateId{hole}, false));

        using Witness = std::pair<StateId, CommandId>;
        std::vector<Witness> expected, reported;
        value(serial.compute_with_witnesses(
            target, candidates, serial_output, serial_workspace,
            [&](StateId state, CommandId command) {
                expected.emplace_back(state, command);
                return Result<void>::success();
            }));

        value(parallel.compute_with_witnesses(
            target, candidates, parallel_output, parallel_workspace,
            detail::WitnessWithoutOutputAccess{[&](StateId state, CommandId command) {
                check(std::this_thread::get_id() == ranged.caller, "Callback ran on a worker");
                reported.emplace_back(state, command);
                return Result<void>::success();
            }}));
        check(value(serial_output.equals(parallel_output)) && expected == reported,
              "Parallel range evaluation changed the serial output or witnesses");
        if (storage == ParallelWitnessStorage::compact_reuse &&
            parallel_workspace.last_worker_count() > 1) {
            check(parallel_workspace.retained_witness_bytes() >= reported.size(),
                  "The parallel witness buffer lost its capacity");
        }

        value(parallel.compute(target, candidates, parallel_output, parallel_workspace));
        const auto actual_workers = parallel_workspace.last_worker_count();
        check(actual_workers > 0 && actual_workers <= 3, "The scan exceeded the worker limit");
        used_workers |= actual_workers > 1;
        check(value(serial_output.equals(parallel_output)), "Plain parallel compute disagreed");

        // Public callbacks can inspect partial output even with parallelism configured.
        value(parallel.compute_with_witnesses(
            target, candidates, parallel_output, parallel_workspace,
            [&](StateId state, CommandId) {
                check(value(parallel_output.contains(state)), "Current witness was not visible");
                if (state.value < scalar.ordinary_state_count()) {
                    check(!value(parallel_output.contains(StateId{state.value + 1})),
                          "A future witness was already visible");
                }
                return Result<void>::success();
            }));
        check(parallel_workspace.last_worker_count() == 1, "Observable output was updated in parallel");

        value(target.set(StateId{hole}));
    }

    check(ranged.range_queries.load() > 0 && (!used_workers || ranged.worker_queries.load() > 0),
          "Packed range queries bypassed the chosen workers");
    check(backend != PredecessorBackend::cpp_threads || used_workers,
          "The existing C++ launcher did not create its team");

    const auto capacity = parallel_workspace.retained_witness_bytes();
    const auto rejected = parallel.compute_with_witnesses(
        target, candidates, parallel_output, parallel_workspace,
        detail::WitnessWithoutOutputAccess{[](StateId state, CommandId) {
            if (state == StateId{2}) {
                return Result<void>::failure({
                    ErrorCode::backend_failure, "test witness callback", "Injected failure."
                });
            }
            return Result<void>::success();
        }});
    check(!rejected && rejected.error().code == ErrorCode::backend_failure &&
              rejected.error().message.find("candidate 2") != std::string::npos,
          "Ordered replay lost the callback error or state");

    auto sparse = value(target.make_empty());
    value(sparse.set(StateId{2}));
    value(sparse.set(StateId{193}));
    std::vector<std::pair<StateId, CommandId>> sparse_witnesses;
    value(parallel.compute_with_witnesses(target, sparse, parallel_output, parallel_workspace,
        detail::WitnessWithoutOutputAccess{[&](StateId state, CommandId command) {
            sparse_witnesses.emplace_back(state, command);
            return Result<void>::success();
        }}));
    check(value(sparse.equals(parallel_output)) &&
              sparse_witnesses == std::vector<std::pair<StateId, CommandId>>{
                  {StateId{2}, CommandId{2}}, {StateId{193}, CommandId{1}}},
          "Reusing the workspace after a callback failure replayed stale commands");
    check(parallel_workspace.retained_witness_bytes() >= capacity,
          "Shrinking the candidate set released reusable capacity");

    // Compare increasing command hints across genuinely decreasing targets.
    auto pruned_workspace = value(parallel.make_workspace());
    for (const std::uint64_t hole : {0, 64, 8}) {
        value(target.set(StateId{hole}, false));
        using Witness = std::pair<StateId, CommandId>;
        std::vector<Witness> expected, reported;
        value(serial.compute_with_witnesses(
            target, target, serial_output, serial_workspace,
            [&](StateId state, CommandId command) {
                expected.emplace_back(state, command);
                return Result<void>::success();
            }));
        value(parallel.compute_decreasing_with_witnesses(
            target, parallel_output, pruned_workspace,
            detail::WitnessWithoutOutputAccess{[&](StateId state, CommandId command) {
                reported.emplace_back(state, command);
                return Result<void>::success();
            }}));
        check(value(serial_output.equals(parallel_output)) && expected == reported,
              "Parallel safety pruning changed membership or witness order");
    }
    check(pruned_workspace.retained_witness_bytes() == 0,
          "Pruned replay allocated a separate retained command buffer");

    const RangeCursor invalid_range{{rounding}, true};
    const auto invalid = value(Parallel::create(std::cref(invalid_range), std::cref(target)));
    auto invalid_workspace = value(invalid.make_workspace());
    const auto out_of_range = invalid.find(StateId{5}, target, invalid_workspace);
    check(!out_of_range && out_of_range.error().code == ErrorCode::internal_invariant_violation,
          "Out-of-range successor interval was accepted");

    const RangeCursor failing{{rounding, std::this_thread::get_id(), StateId{200}}};
    const auto fails = value(Parallel::create(std::cref(failing), std::cref(target), execution));
    auto failing_workspace = value(fails.make_workspace());
    const auto worker_error = fails.compute_with_witnesses(
        target, candidates, parallel_output, failing_workspace,
        detail::WitnessWithoutOutputAccess{[](StateId, CommandId) {
            return Result<void>::success();
        }});
    check(!worker_error && worker_error.error().code == ErrorCode::numerical_failure &&
              worker_error.error().message.find("candidate 200") != std::string::npos,
          "Transition failure from a worker lost its code or context");

    check(std::fesetenv(&saved) == 0, "Unable to restore the test rounding mode");
}

struct CountingCursor {
    using Visits = std::array<std::size_t, 4>;

    struct Workspace {
        std::optional<StateId> pending;
        std::size_t& visits;
    };

    mutable Visits visits{};
    mutable std::size_t workspaces_created = 0;

    std::uint64_t ordinary_state_count() const noexcept { return 4097; }
    std::uint64_t command_count() const noexcept { return 1; }

    Result<Workspace> make_workspace() const {
        return Result<Workspace>::success({std::nullopt, visits.at(workspaces_created++)});
    }

    Result<void> start(StateId state, CommandId, Workspace& workspace) const {
        ++workspace.visits;
        workspace.pending = state;
        return Result<void>::success();
    }

    Result<std::optional<StateId>> next(Workspace& workspace) const {
        return Result<std::optional<StateId>>::success(
            std::exchange(workspace.pending, std::nullopt));
    }
};

struct GridQueryCursor {
    using Workspace = std::optional<StateId>;
    std::uint64_t states;
    bool fail = false;
    mutable std::atomic<unsigned> summaries{0}, steps{0};
    std::uint64_t ordinary_state_count() const noexcept { return states; }
    std::uint64_t command_count() const noexcept { return 3; }
    Result<Workspace> make_workspace() const { return Result<Workspace>::success(std::nullopt); }
    Result<void> start(StateId state, CommandId command, Workspace& work) const {
        if (fail) {
            return Result<void>::failure({ErrorCode::backend_failure, "GridQueryCursor", "Injected failure."});
        }
        work = state;
        if (command.value == 1 && state.value % 3 == 1) {
            work = outside_state;
        } else if (command.value == 1 && state.value % 3 == 2) {
            work.reset();
        }
        return Result<void>::success();
    }
    Result<Workspace> next(Workspace& work) const {
        steps.fetch_add(1, std::memory_order_relaxed);
        return Result<Workspace>::success(std::exchange(work, std::nullopt));
    }
    Result<bool> nonempty_within_ordinary_grid(StateId state, CommandId command, Workspace& work) const {
        summaries.fetch_add(1, std::memory_order_relaxed);
        auto result = start(state, command, work);
        if (!result) {
            return Result<bool>::failure(std::move(result).error());
        }
        return Result<bool>::success(work && *work != outside_state);
    }
};

void check_full_grid_targets() {
    for (std::uint64_t count : {0, 1, 63, 64, 65, 127, 128, 129, 260}) {
        GridQueryCursor cursor{count};
        auto target = value(PackedStateSet::create(count));
        target.fill();
        const auto candidates = target;
        value(target.set(outside_state, false));
        auto output = value(target.make_empty());
        using Pre = ExplicitPredecessor<GridQueryCursor>;
        const auto predecessor = value(Pre::create(cursor, target, {.worker_count = 3, .full_grid_shortcut = true}));
        auto workspace = value(predecessor.make_workspace());
        value(predecessor.compute(target, candidates, output, workspace));
        check(value(target.equals(output)), "Full ordinary target lost or added a state.");
        if (count == 0) {
            check(cursor.summaries == 0, "Empty ordinary universe took the shortcut.");
            continue;
        }
        check(cursor.summaries > 0 && cursor.steps == 0, "A full-grid scan enumerated successors.");
        for (std::uint64_t id = 1; id <= count; ++id) {
            const auto witness = value(predecessor.find({id}, target, workspace));
            check(witness && witness->value == (id % 3 == 0 ? 1u : 2u),
                  "Bulk query changed the least command or accepted an empty post.");
        }
        const unsigned full_calls = cursor.summaries;
        value(target.set(StateId{count}, false));
        value(predecessor.compute(target, candidates, output, workspace));
        check(value(output.equals(target)) && cursor.steps > 0 && cursor.summaries == full_calls,
              "A hole in the last word used a stale full-grid classification.");
        target.fill();
        check(value(predecessor.find(outside_state, target, workspace)) == CommandWitness{CommandId{1}} &&
              cursor.summaries == full_calls, "A target including state zero used the shortcut.");
        value(target.set(outside_state, false));
        cursor.fail = true;
        auto failed = predecessor.find({1}, target, workspace);
        check(!failed && failed.error().code == ErrorCode::backend_failure &&
              failed.error().message.find("state 1, command 1") != std::string::npos,
              "Bulk provider error lost its code or command context.");
    }

    const RangeCursor ranged{{std::fegetround()}};
    auto target = value(PackedStateSet::create(ranged.ordinary_state_count()));
    target.fill();
    value(target.set(outside_state, false));
    const auto predecessor = value(ExplicitPredecessor<RangeCursor>::create(
        ranged, target, {.full_grid_shortcut = true}));
    auto workspace = value(predecessor.make_workspace());
    check(value(predecessor.find({2}, target, workspace)) == CommandWitness{CommandId{2}} &&
          ranged.range_queries.load() > 0, "A range-only provider lost its traversal fallback.");
}

void check_candidate_partition() {
    const CountingCursor cursor;
    auto target = value(PackedStateSet::create(cursor.ordinary_state_count()));
    target.fill();
    auto candidates = value(target.make_empty());
    auto output = value(target.make_empty());
    constexpr std::array<std::uint64_t, 8> weights{64, 32, 32, 16, 16, 16, 16, 64};
    for (std::size_t word = 0; word < weights.size(); ++word) {
        for (std::uint64_t bit = 0; bit < weights[word]; ++bit) {
            value(candidates.set(StateId{word * 64u + bit}));
        }
    }

    using Predecessor = ExplicitPredecessor<CountingCursor>;
    const auto equal = value(Predecessor::create(std::cref(cursor), std::cref(target), 4));
    const auto balanced = value(Predecessor::create(
        std::cref(cursor), std::cref(target),
        PredecessorExecution{
            .worker_count = 4,
            .candidate_partition = CandidatePartition::active_candidates
        }));
    const auto invalid = Predecessor::create(
        std::cref(cursor), std::cref(target),
        PredecessorExecution{.candidate_partition = static_cast<CandidatePartition>(2)});
    check(!invalid && invalid.error().code == ErrorCode::invalid_argument,
          "An unknown candidate partition was accepted");

    auto workspace = value(equal.make_workspace());
    const auto compare = [&](const Predecessor& predecessor,
                             const CountingCursor::Visits& expected, std::size_t workers) {
        cursor.visits.fill(0);
        output.fill();
        value(predecessor.compute(target, candidates, output, workspace));
        check(value(output.equals(candidates)), "Candidate partition changed the result");
        check(cursor.visits == expected, "Candidates were assigned to unexpected workers");
        check(workspace.last_worker_count() == workers, "Candidate partition chose the wrong team size");
    };

    // All work fits in one equal range. Balancing by bits needs 1, 2, 4,
    // and 1 nonempty words respectively to give each worker 64 candidates.
    compare(equal, {256, 0, 0, 0}, 4);
    compare(balanced, {64, 64, 64, 64}, 4);

    candidates.clear();
    const StateId last{cursor.ordinary_state_count()};
    for (std::uint64_t bit = 0; bit < 64; ++bit) {
        value(candidates.set(StateId{bit}));
    }
    value(candidates.set(last));
    compare(balanced, {64, 1, 0, 0}, 2);

    value(candidates.set(last, false));
    compare(balanced, {64, 0, 0, 0}, 1);
    candidates.clear();
    compare(balanced, {0, 0, 0, 0}, 1);
}

struct LastCommandCursor {
    using Workspace = std::optional<StateId>;
    std::uint64_t last_command;

    std::uint64_t ordinary_state_count() const noexcept { return 128; }
    std::uint64_t command_count() const noexcept { return last_command; }
    Result<Workspace> make_workspace() const { return Result<Workspace>::success(std::nullopt); }

    Result<void> start(StateId state, CommandId command, Workspace& pending) const {
        pending = command.value == last_command ? Workspace{state} : std::nullopt;
        return Result<void>::success();
    }

    Result<std::optional<StateId>> next(Workspace& pending) const {
        return Result<std::optional<StateId>>::success(std::exchange(pending, std::nullopt));
    }
};

void check_wide_witnesses() {
    auto candidates = value(PackedStateSet::create(128));
    value(candidates.set(StateId{1}));
    value(candidates.set(StateId{128}));
    auto output = value(candidates.make_empty());
    for (const std::uint64_t command_count : {255, 256, 65535, 65536}) {
        const LastCommandCursor cursor{command_count};
        const auto predecessor = value(ExplicitPredecessor<LastCommandCursor>::create(
            std::cref(cursor), std::cref(candidates),
            PredecessorExecution{2, PredecessorBackend::cpp_threads,
                                 ParallelWitnessStorage::compact_reuse}));
        auto workspace = value(predecessor.make_workspace());
        std::uint64_t seen = 0;
        value(predecessor.compute_with_witnesses(candidates, candidates, output, workspace,
            detail::WitnessWithoutOutputAccess{[&](StateId, CommandId command) {
                check(command.value == command_count, "The compact buffer truncated a witness");
                ++seen;
                return Result<void>::success();
            }}));
        check(seen == 2 && value(candidates.equals(output)),
              "The compact buffer dropped a wide witness");
    }
}

} // namespace

int main() {
    try {
        for (const auto storage : {ParallelWitnessStorage::per_pass,
                                   ParallelWitnessStorage::compact_reuse}) {
            for (const auto partition : {CandidatePartition::equal_words,
                                         CandidatePartition::active_candidates}) {
                check_packed_ranges_and_workers(
                    PredecessorBackend::cpp_threads, FE_UPWARD, storage, partition);
                if (openmp_available()) {
                    // Reuse runtime threads after changing the caller's rounding mode.
                    check_packed_ranges_and_workers(
                        PredecessorBackend::openmp, FE_UPWARD, storage, partition);
                    check_packed_ranges_and_workers(
                        PredecessorBackend::openmp, FE_DOWNWARD, storage, partition);
                }
            }
        }
        check_candidate_partition();
        check_full_grid_targets();
        check_wide_witnesses();
        if (!openmp_available()) {
            const RangeCursor cursor{{FE_TONEAREST}};
            const auto target = value(PackedStateSet::create(cursor.ordinary_state_count()));
            const auto unavailable = ExplicitPredecessor<RangeCursor>::create(
                std::cref(cursor), std::cref(target), PredecessorExecution{2, PredecessorBackend::openmp});
            check(!unavailable && unavailable.error().code == ErrorCode::unsupported_configuration,
                  "A build without OpenMP accepted its backend");
        }
        std::cout << "Packed successor and parallel predecessor checks passed\n";
    } catch (const std::exception& error) {
        std::cerr << "FAIL: " << error.what() << '\n';
        return 1;
    }
}
