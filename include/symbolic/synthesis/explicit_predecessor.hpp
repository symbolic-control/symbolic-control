/**
 * @file explicit_predecessor.hpp
 * @brief Explicit predecessor computation over a successor provider.
 */

#pragma once

#include <concepts>
#include <concepts>
#include <cstdint>
#include <functional>

#include <symbolic/core/ids.hpp>
#include <symbolic/core/result.hpp>
#include <symbolic/sets/packed_state_set.hpp>
#include <symbolic/synthesis/command_witness.hpp>
#include <symbolic/synthesis/predecessor.hpp>
#include <symbolic/transitions/successor_provider.hpp>

namespace symbolic {

/**
 * @brief Computes predecessors and command witnesses by successor traversal.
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
 * @note Does not cache target-dependent answers.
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
     * @note No target or candidate membership is retained here.
     * @note Moved-from workspaces may only be destroyed.
     */
    class Workspace {
    public:
        Workspace(const Workspace&) = delete;
        Workspace& operator=(const Workspace&) = delete;

        Workspace(Workspace&&) = default;
        Workspace& operator=(Workspace&&) = delete;

    private:
        friend class ExplicitPredecessor;

        Workspace(
            const Transitions* transitions,
            typename Transitions::Workspace transition_workspace);

        const Transitions* transitions_;
        typename Transitions::Workspace transition_workspace_;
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
     * Dependency errors are propagated.
     * No successor list or additional coordinate buffers are allocated
     * by the predecessor itself.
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
     * For each command in increasing identifier order:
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
     * Encountered transition and membership-query errors are propagated,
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
     * - Clear output.
     * - Traverse candidate set bits, skipping zero words.
     * - Find a command witness for each candidate.
     * - Insert the candidate exactly when a witness exists.
     *
     * target and candidates may be the same object.
     * Candidate membership restricts source states only.
     *
     * Failure behavior:
     * - Validation failure leaves output unchanged.
     * - Later failure may leave partial output, which must not be
     *   consumed as a completed predecessor result.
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
     * @note Adds no allocation beyond dependency operations and errors.
     */
    [[nodiscard]]
    Result<void> compute(
        const Set& target,
        const Set& candidates,
        Set& output,
        Workspace& workspace) const;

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

private:
    ExplicitPredecessor(
        const Transitions& transitions,
        const Set& universe_reference) noexcept
        : transitions_(&transitions),
          universe_reference_(&universe_reference) {}

    const Transitions* transitions_;
    const Set* universe_reference_;
};

} // namespace symbolic

#include <symbolic/synthesis/explicit_predecessor.tpp>