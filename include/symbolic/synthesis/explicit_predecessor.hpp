/**
 * @file explicit_predecessor.hpp
 * @brief Explicit predecessor computation over a successor provider.
 */

#pragma once

#include <concepts>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <optional>
#include <span>
#include <vector>

#include <symbolic/controllers/detail/dense_command_table.hpp>
#include <symbolic/core/ids.hpp>
#include <symbolic/core/result.hpp>
#include <symbolic/sets/packed_state_set.hpp>
#include <symbolic/synthesis/command_witness.hpp>
#include <symbolic/synthesis/predecessor.hpp>
#include <symbolic/transitions/successor_provider.hpp>

namespace symbolic {

enum class PredecessorBackend {
    cpp_threads, ///< Uses the existing C++ thread launcher.
    openmp      ///< Uses the optional OpenMP runtime.
};

enum class ParallelWitnessStorage {
    per_pass,       ///< Records wide command IDs in temporary buffers.
    compact_reuse   ///< Reuses width-selected buffers or the safety pruning hints.
};

enum class CandidatePartition {
    equal_words,       ///< Divides the packed words evenly among workers.
    active_candidates  ///< Balances set bits across contiguous word ranges.
};

struct PredecessorExecution {
    std::size_t worker_count = 1; ///< Maximum participants, including the caller.
    PredecessorBackend backend = PredecessorBackend::cpp_threads;
    ParallelWitnessStorage witness_storage = ParallelWitnessStorage::per_pass;
    CandidatePartition candidate_partition = CandidatePartition::equal_words;
    bool full_grid_shortcut = false; ///< Use exact compact queries when the target is all ordinary states.
};

/**
 * @brief Computes predecessors and command witnesses from symbolic successors.
 *
 * @tparam Transitions A provider satisfying SuccessorProvider.
 *
 * Uses PackedStateSet for target, candidate, and output sets.
 * Successor geometry and storage remain the transition provider's
 * responsibility.
 *
 * For target A and candidates C:
 *
 *     compute(A, C, output, workspace)
 *
 * computes exactly:
 *
 *     output = C intersection Pre(A).
 *
 * A command is winning only when its successor set is nonempty
 * and every successor belongs to A.
 *
 * @note Borrows transitions and a universe reference set.
 *       Both must outlive this provider and remain at stable addresses.
 * @note Reference-set membership is ignored; its universe identity
 *       and state count establish set compatibility.
 * @note The reference universe must describe the transition provider's
 *       actual state encoding, including product encoding where used.
 * @note Ordinary queries do not use decreasing-target command hints.
 */
template<SuccessorProvider Transitions>
class ExplicitPredecessor {
public:
    using Set = PackedStateSet;

    /**
     * @brief Reusable storage for transition queries.
     *
     * Compatible with predecessor instances borrowing the same
     * unchanged transition-provider instance.
     *
     * @note Each concurrent computation requires separate workspace.
     * @note Decreasing-target queries retain command hints in this
     *       workspace, which must be fresh for each safety fixed point.
     * @note Compact parallel witness buffers keep their capacity until the
     *       workspace is destroyed.
     * @note Moved-from workspaces may only be destroyed.
     */
    class Workspace {
    public:
        Workspace(const Workspace&) = delete;
        Workspace& operator=(const Workspace&) = delete;

        Workspace(Workspace&&) = default;
        Workspace& operator=(Workspace&&) = delete;

        /** @brief Participants in the most recent scan, or zero before a scan. */
        [[nodiscard]]
        std::size_t last_worker_count() const noexcept {
            return last_worker_count_;
        }

        /**
         * @brief Returns the retained command-buffer capacity in bytes.
         *
         * Counts the compact parallel witness payload. Pruning hints and
         * per-pass temporary buffers have separate lifetimes.
         */
        [[nodiscard]]
        std::size_t retained_witness_bytes() const noexcept {
            std::size_t bytes = 0;
            for (const auto& buffer : witness_buffers_) {
                bytes += buffer.visit_entries([](const auto& entries) {
                    return entries.capacity() * sizeof(entries.front());
                });
            }
            return bytes;
        }

    private:
        friend class ExplicitPredecessor;

        Workspace(
            const Transitions* transitions,
            typename Transitions::Workspace transition_workspace);

        const Transitions* transitions_;
        typename Transitions::Workspace transition_workspace_;
        std::vector<typename Transitions::Workspace> additional_workspaces_;
        std::optional<detail::DenseCommandTable> command_hints_;
        std::vector<detail::DenseCommandTable> witness_buffers_;
        std::size_t last_worker_count_ = 0;
    };

    /**
     * @brief Binds transitions to a packed state-set universe.
     *
     * @param transitions Fixed symbolic transition provider.
     * @param universe_reference Set identifying the state universe.
     * @return A configured provider or an Error.
     *
     * Checks that ordinary state counts agree and command_count()
     * is positive.
     *
     * Reports:
     * - ErrorCode::dimension_mismatch for differing state counts.
     * - ErrorCode::invalid_argument for zero available commands.
     *
     * @pre State interpretations and encodings agree.
     * @pre Neither dependency has been moved from.
     *
     * @note Matching counts cannot establish semantic compatibility.
     * @note Does not copy membership storage.
     */
    [[nodiscard]]
    static Result<ExplicitPredecessor> create(
        std::reference_wrapper<const Transitions> transitions,
        std::reference_wrapper<const Set> universe_reference);

    /**
     * @brief Enables up to worker_count concurrent candidate scans.
     *
     * A positive worker count is required. The effective limit is
     * bounded by the number of packed output words. Each worker has
     * its own transition workspace. find() runs on the caller.
     *
     * @pre Each dependency supports concurrent calls with independent
     *      workspaces when worker_count exceeds one.
     */
    [[nodiscard]]
    static Result<ExplicitPredecessor> create(
        std::reference_wrapper<const Transitions> transitions,
        std::reference_wrapper<const Set> universe_reference,
        std::size_t worker_count);

    /**
     * @brief Selects the parallel backend and worker limit.
     *
     * A limit of one uses the direct serial scan. The OpenMP runtime can use
     * fewer workers, and a caller already in an OpenMP region uses one.
     * Requesting OpenMP requires a library built with OPENMP=1.
     * The witness-storage option applies to ordered replay after a parallel
     * scan, including scans by the C++ thread backend.
     * Active candidate partitioning uses at most one worker per nonempty
     * candidate word and applies to both backends.
     * With full_grid_shortcut, providers satisfying OrdinaryGridSubsetProvider
     * can answer containment without expanding successors. Target recognition
     * scans at most the packed target once per compute() or standalone find().
     *
     * @pre Dependencies support concurrent queries for limits above one.
     */
    [[nodiscard]]
    static Result<ExplicitPredecessor> create(
        std::reference_wrapper<const Transitions> transitions,
        std::reference_wrapper<const Set> universe_reference,
        PredecessorExecution execution);

    ExplicitPredecessor(const ExplicitPredecessor&) = default;
    ExplicitPredecessor(ExplicitPredecessor&&) noexcept = default;

    ExplicitPredecessor& operator=(const ExplicitPredecessor&) = delete;
    ExplicitPredecessor& operator=(ExplicitPredecessor&&) = delete;

    /** @brief Returns the maximum ordinary state identifier. */
    [[nodiscard]]
    std::uint64_t ordinary_state_count() const noexcept {
        return transitions_->ordinary_state_count();
    }

    /** @brief Returns the number of available commands. */
    [[nodiscard]]
    std::uint64_t command_count() const noexcept {
        return transitions_->command_count();
    }

    /** @brief Tests compatibility with the bound state universe. */
    [[nodiscard]]
    bool compatible_with(const Set& set) const noexcept {
        return universe_reference_->compatible_with(set);
    }

    /** @brief Allocates an empty set in the bound universe. */
    [[nodiscard]]
    Result<Set> make_empty_set() const {
        return universe_reference_->make_empty();
    }

    /**
     * @brief Creates reusable transition-query storage.
     *
     * Dependency errors are propagated. Parallel configurations allocate
     * one transition workspace per worker. Compatible workspaces created
     * with fewer workers limit the parallelism available to a call.
     */
    [[nodiscard]]
    Result<Workspace> make_workspace() const;

    /**
     * @brief Finds a command whose successors all belong to target.
     *
     * @param state Identifier in [0, ordinary_state_count()].
     * @param target Required successor set.
     * @param workspace Compatible reusable storage.
     * @return The smallest satisfying CommandId, an empty witness if
     *         no command satisfies the condition, or an Error.
     *
     * Commands are checked in increasing identifier order. With the full-grid
     * shortcut active, a certified nonempty ordinary post accepts the command.
     * The traversal path applies the same predicate as follows:
     * - Start a fresh successor traversal.
     * - Track whether at least one successor has been observed.
     * - Reject the command immediately upon finding a successor
     *   outside target.
     * - Accept the command only after successful exhaustion of a
     *   nonempty traversal whose successors all belong to target.
     *
     * Successful immediate exhaustion rejects the command:
     * empty successor sets are not winning.
     *
     * A counterexample permits early termination of that command's
     * traversal. The next command starts a fresh query.
     *
     * Reports:
     * - ErrorCode::invalid_identifier for an invalid source state.
     * - ErrorCode::incompatible_configuration for incompatible target
     *   or workspace.
     * - ErrorCode::internal_invariant_violation if the provider yields
     *   an out-of-range successor.
     *
     * Encountered transition errors are propagated,
     * never converted into an empty witness.
     *
     * @note State zero is a valid query and follows absorbing semantics.
     * @note Target membership of the source does not imply termination.
     * @note Workspace may contain an exhausted or partial traversal
     *       afterward; each subsequent command query starts afresh.
     * @note Adds no allocation beyond dependency operations and errors.
     */
    [[nodiscard]]
    Result<CommandWitness> find(
        StateId state,
        const Set& target,
        Workspace& workspace) const;

    /**
     * @brief Computes candidates intersection Pre(target).
     *
     * @param target Set every successor must belong to.
     * @param candidates Source states to examine.
     * @param output Destination for the complete predecessor result.
     * @param workspace Compatible reusable storage.
     * @return Success or an Error.
     *
     * Validates before modifying output:
     * - All sets are compatible with this provider.
     * - output is distinct from target and candidates.
     * - Workspace is compatible.
     *
     * Then:
     * - Traverse candidate set bits, skipping zero words.
     * - Find a command witness for each candidate.
     * - Replace each output word with the candidates that have a witness.
     *
     * target and candidates may be the same object.
     * Candidate membership restricts source states only.
     *
     * Failure behavior:
     * - Validation failure leaves output unchanged.
     * - On later failure, output membership is unspecified. The output
     *   remains usable in the same universe.
     * - Encountered errors are propagated with relevant context.
     *
     * Reports ErrorCode::invalid_argument for prohibited output aliasing
     * and ErrorCode::incompatible_configuration for incompatible sets
     * or workspace.
     *
     * @note Calls may share an internal validated witness-search helper
     *       to avoid repeating fixed checks for each candidate.
     * @note Identifier iteration must avoid overflow at maximum values.
     * @note Concurrent calls require independent output/workspace storage,
     *       stable inputs, and thread-safe transition dependencies.
     * @note In serial mode adds no allocation beyond dependency operations
     *       and errors. Parallel scans are used for calls spanning multiple
     *       nonempty candidate words when configured and supported by the callback.
     */
    [[nodiscard]]
    Result<void> compute(
        const Set& target,
        const Set& candidates,
        Set& output,
        Workspace& workspace) const;

    /**
     * @brief Computes the predecessor and reports each winning command.
     *
     * Applies the same checks as compute(). For every accepted state,
     * calls on_witness(state, command) once with the witness from find().
     * Calls are synchronous and sequential.
     * Callback errors are propagated. On failure, output and any effects
     * of callbacks already invoked may be partial.
     *
     * Callbacks run in ascending state order on the calling thread.
     * The accepted state is visible in output when a public callback runs.
     * Internal callbacks that only consume the witness may instead receive
     * buffered results after parallel evaluation.
     *
     * @pre The callback does not modify target, candidates, output, or
     *      workspace.
     */
    template<class OnWitness>
        requires requires(OnWitness& callback,
                          const StateId& state,
                          const CommandId& command) {
            { callback(state, command) } -> std::same_as<Result<void>>;
        }
    [[nodiscard]]
    Result<void> compute_with_witnesses(
        const Set& target,
        const Set& candidates,
        Set& output,
        Workspace& workspace,
        OnWitness&& on_witness) const;

    /**
     * @brief Computes target intersection Pre(target) with command pruning.
     *
     * Retests the previous witness first. Commands below that witness
     * already failed for a superset of the current target.
     *
     * @pre Start each sequence with a fresh workspace. Each further target
     *      must be a subset of the preceding target in this sequence.
     * @pre The transition relation and command order are fixed.
     * @note After failure, restart with a fresh workspace.
     */
    template<class OnWitness>
        requires requires(OnWitness& callback,
                          const StateId& state,
                          const CommandId& command) {
            { callback(state, command) } -> std::same_as<Result<void>>;
        }
    [[nodiscard]]
    Result<void> compute_decreasing_with_witnesses(
        const Set& target,
        Set& output,
        Workspace& workspace,
        OnWitness&& on_witness) const;

private:
    struct TargetView {
        std::span<const Set::Word> words;
        bool full_ordinary_grid;
    };
    [[nodiscard]] TargetView describe_target(const Set& target) const noexcept;

    template<bool PruneCommands, class OnWitness>
    Result<void> compute_with_witnesses_impl(
        const Set& target,
        const Set& candidates,
        Set& output,
        Workspace& workspace,
        OnWitness& on_witness) const;

    [[nodiscard]]
    Result<CommandWitness> find_validated(
        StateId state,
        const TargetView& target,
        std::uint64_t state_count,
        std::uint64_t command_count,
        typename Transitions::Workspace& workspace,
        std::uint64_t first_command = 1) const;

    template<bool BatchOutput, bool PruneCommands, class OnWitness>
    Result<void> scan_words(
        const TargetView& target,
        std::span<const Set::Word> candidate_words,
        Set& output,
        std::size_t begin,
        std::size_t end,
        typename Transitions::Workspace& workspace,
        detail::DenseCommandTable* command_hints,
        OnWitness& on_witness) const;

    template<bool PruneCommands, class OnWitness>
    Result<void> compute_batch(
        const TargetView& target,
        const Set& candidates,
        Set& output,
        Workspace& workspace,
        std::size_t worker_count,
        detail::DenseCommandTable* hints,
        OnWitness& on_witness) const;

    ExplicitPredecessor(
        const Transitions& transitions,
        const Set& universe_reference,
        PredecessorExecution execution) noexcept
        : transitions_(&transitions),
          universe_reference_(&universe_reference),
          execution_(execution) {}

    const Transitions* transitions_;
    const Set* universe_reference_;
    PredecessorExecution execution_;
};

} // namespace symbolic

#include <symbolic/synthesis/explicit_predecessor.tpp>
