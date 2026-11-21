#include <symbolic/discretization/command_set.hpp>

#include <algorithm>
#include <limits>
#include <new>
#include <stdexcept>
#include <utility>

#include <symbolic/core/certified_numerics.hpp>
#include <symbolic/discretization/detail/mixed_radix.hpp>

namespace symbolic {

CartesianCommandSet::CartesianCommandSet(
    std::vector<Real> values,
    std::vector<std::size_t> offsets,
    std::uint64_t command_count) noexcept
    : values_(std::move(values)),
      offsets_(std::move(offsets)),
      command_count_(command_count) {}

Result<CartesianCommandSet> CartesianCommandSet::create(
    std::span<const ConstVectorView> coordinate_values)
{
    using Creation = Result<CartesianCommandSet>;
    constexpr auto operation = "CartesianCommandSet::create";
    constexpr auto max_size = std::numeric_limits<std::size_t>::max();
    constexpr auto max_count = std::numeric_limits<std::uint64_t>::max();

    if (coordinate_values.empty()) {
        return Creation::failure({
            ErrorCode::invalid_argument, operation,
            "The command set must have at least one coordinate."
        });
    }
    if (coordinate_values.size() == max_size) {
        return Creation::failure({
            ErrorCode::arithmetic_overflow, operation,
            "The number of coordinate offsets cannot be represented."
        });
    }

    if (!has_gradual_underflow()) {
        return Creation::failure({
            ErrorCode::numerical_failure, operation,
            "Command validation requires gradual floating-point underflow."
        });
    }

    std::uint64_t command_count = 1;
    std::size_t value_count = 0;
    for (ConstVectorView axis : coordinate_values) {
        if (axis.empty()) {
            return Creation::failure({
                ErrorCode::invalid_argument, operation,
                "Each coordinate must have at least one command value."
            });
        }
        if (axis.size() > max_count || command_count > max_count / axis.size()) {
            return Creation::failure({
                ErrorCode::arithmetic_overflow, operation,
                "The number of command vectors exceeds the CommandId range."
            });
        }
        if (axis.size() > max_size - value_count) {
            return Creation::failure({
                ErrorCode::arithmetic_overflow, operation,
                "The number of stored command values cannot be represented."
            });
        }
        command_count *= static_cast<std::uint64_t>(axis.size());
        value_count += axis.size();
    }

    try {
        std::vector<Real> values;
        std::vector<std::size_t> offsets;
        std::vector<Real> sorted_axis;
        values.reserve(value_count);
        offsets.reserve(coordinate_values.size() + 1);
        offsets.push_back(0);

        for (ConstVectorView axis : coordinate_values) {
            if (!all_finite(axis)) {
                return Creation::failure({
                    ErrorCode::invalid_argument, operation,
                    "Command values must be finite."
                });
            }

            const auto unordered = std::adjacent_find(
                axis.begin(), axis.end(), [](Real first, Real second) {
                    return first >= second;
                });
            if (unordered != axis.end()) {
                // Strictly increasing axes need no scratch copy. For the
                // remaining axes, preserve the supplied command ID order.
                bool duplicate = *unordered == *(unordered + 1);
                if (!duplicate) {
                    sorted_axis.assign(axis.begin(), axis.end());
                    std::sort(sorted_axis.begin(), sorted_axis.end());
                    duplicate = std::adjacent_find(sorted_axis.begin(), sorted_axis.end()) !=
                        sorted_axis.end();
                }
                if (duplicate) {
                    return Creation::failure({
                        ErrorCode::invalid_argument, operation,
                        "Command values within an axis must be distinct."
                    });
                }
            }

            values.insert(values.end(), axis.begin(), axis.end());
            offsets.push_back(values.size());
        }

        return Creation::success(
            CartesianCommandSet{std::move(values), std::move(offsets), command_count});
    } catch (const std::bad_alloc&) {
        return Creation::failure({
            ErrorCode::resource_exhausted, operation,
            "Unable to allocate the command set."
        });
    } catch (const std::length_error&) {
        return Creation::failure({
            ErrorCode::resource_exhausted, operation,
            "Command-set storage exceeds container capacity."
        });
    }
}

Result<void> CartesianCommandSet::command(
    CommandId id,
    VectorView output) const
{
    constexpr auto operation = "CartesianCommandSet::command";
    if (output.size() != dimension()) {
        return Result<void>::failure({
            ErrorCode::dimension_mismatch, operation,
            "Output size does not match the command dimension."
        });
    }
    if (id.value == 0 || id.value > command_count_) {
        return Result<void>::failure({
            ErrorCode::invalid_identifier, operation,
            "The identifier is outside the command range."
        });
    }

    detail::decode_mixed_radix(
        id.value - 1, command_count_, dimension(),
        [this](std::size_t i) { return offsets_[i + 1] - offsets_[i]; },
        [this, output](std::size_t i, std::uint64_t digit) {
            output[i] = values_[offsets_[i] + static_cast<std::size_t>(digit)];
        });
    return Result<void>::success();
}

} // namespace symbolic
