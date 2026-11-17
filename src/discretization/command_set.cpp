#include <symbolic/discretization/command_set.hpp>

#include <algorithm>
#include <cmath>
#include <limits>
#include <new>
#include <stdexcept>
#include <utility>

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
            if (!std::all_of(axis.begin(), axis.end(), [](Real value) {
                    return std::isfinite(value);
                })) {
                return Creation::failure({
                    ErrorCode::invalid_argument, operation,
                    "Command values must be finite."
                });
            }

            // Sort only the scratch copy to preserve the supplied ID order.
            if (axis.size() > 1) {
                sorted_axis.assign(axis.begin(), axis.end());
                std::sort(sorted_axis.begin(), sorted_axis.end());
                if (std::adjacent_find(sorted_axis.begin(), sorted_axis.end()) !=
                    sorted_axis.end()) {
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

    std::uint64_t remaining = id.value - 1;
    for (std::size_t i = 0; i < dimension(); ++i) {
        const std::size_t start = offsets_[i];
        const std::size_t size = offsets_[i + 1] - start;
        const auto coordinate = static_cast<std::size_t>(remaining % size);
        output[i] = values_[start + coordinate];
        remaining /= size;
    }
    return Result<void>::success();
}

} // namespace symbolic
