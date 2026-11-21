#include <symbolic/controllers/dense_policy_builder.hpp>

#include <array>
#include <cstdint>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <utility>
#include <variant>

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

void check_policy(const DensePolicy& policy, std::uint64_t command_count) {
    check(policy.command_count() == command_count, "Command count changed");
    check(std::get<ApplyCommand>(value(policy.query(StateId{1}))).command
              == CommandId{command_count},
          "The maximum command ID was truncated");
    check(std::holds_alternative<TargetReached>(value(policy.query(StateId{2}))),
          "The terminal decision was changed");
    check(std::holds_alternative<OutsideWinningDomain>(value(policy.query(StateId{3}))),
          "An unrecorded state became terminal");
    check(std::holds_alternative<OutsideWinningDomain>(value(policy.query(outside_state))),
          "The outside state became terminal");
}

void check_width_boundaries() {
    auto domain = value(PackedStateSet::create(3));
    value(domain.set(StateId{1}));
    value(domain.set(StateId{2}));
    auto terminals = value(domain.make_empty());
    value(terminals.set(StateId{2}));

    constexpr std::array<std::uint64_t, 8> command_counts{
        1, 255, 256, 65535, 65536, 4294967295, 4294967296,
        std::numeric_limits<std::uint64_t>::max()
    };
    for (const auto command_count : command_counts) {
        std::array commands{CommandId{0}, CommandId{command_count}, CommandId{0}, CommandId{0}};
        check_policy(value(DensePolicy::create(domain, terminals, command_count, commands)),
                     command_count);

        auto builder = value(DensePolicyBuilder::create(domain, command_count));
        if (command_count < std::numeric_limits<std::uint64_t>::max()) {
            const CommandId invalid{command_count + 1};
            const auto rejected = builder.record_command(StateId{1}, invalid);
            check(!rejected && rejected.error().code == ErrorCode::invalid_identifier,
                  "Builder narrowed a command before validating it");

            commands[1] = invalid;
            const auto rejected_table = DensePolicy::create(domain, terminals, command_count, commands);
            check(!rejected_table
                      && rejected_table.error().code == ErrorCode::invalid_identifier,
                  "Policy narrowed a command before validating it");
        }

        value(builder.record_command(StateId{2}, CommandId{command_count}));
        value(builder.record_command(StateId{3}, CommandId{command_count}));
        builder.clear_decisions();
        check(value(builder.recorded_domain().is_empty()), "Clearing left recorded decisions");

        value(builder.record_command(StateId{1}, CommandId{command_count}));
        value(builder.mark_terminal(terminals));
        check_policy(value(std::move(builder).finish(domain)), command_count);
    }
}

} // namespace

int main() {
    try {
        check_width_boundaries();
        std::cout << "Dense command width and sentinel checks passed\n";
    } catch (const std::exception& error) {
        std::cerr << "FAIL: " << error.what() << '\n';
        return 1;
    }
}
