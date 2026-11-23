/** @file common_heater.hpp
 *  @brief A constant-command safety certificate for the competition ring.
 */
#pragma once

#include <algorithm>
#include <cstddef>
#include <cstdint>

#include "../../models/thermal/ring.hpp"

namespace symbolic::thermal {

/** @brief Exact one-step extrema in units of 1/coefficient_scale degrees. */
struct WholeBoxImage {
    std::int64_t lower;
    std::int64_t upper;

    [[nodiscard]] constexpr bool inside_comfort() const noexcept {
        return std::int64_t{minimum_temperature} * coefficient_scale <= lower &&
               lower <= upper && upper <= std::int64_t{maximum_temperature} * coefficient_scale;
    }
};

/** @pre digit indexes heater_levels. The two neighbours have the same gain. */
[[nodiscard]] constexpr WholeBoxImage whole_box_image(std::size_t digit) noexcept {
    const auto [own_gain, offset] = room_coefficients(digit);
    const auto neighbours = std::int64_t{2} * neighbour_gain;
    const auto cold_neighbours = neighbours * minimum_temperature;
    const auto warm_neighbours = neighbours * maximum_temperature;
    const auto cold_room = std::int64_t{own_gain} * minimum_temperature;
    const auto warm_room = std::int64_t{own_gain} * maximum_temperature;
    return {std::min(cold_neighbours, warm_neighbours) + std::min(cold_room, warm_room) + offset,
            std::max(cold_neighbours, warm_neighbours) + std::max(cold_room, warm_room) + offset};
}

/** @brief One heater digit for every room and every ordinary cell. */
class CommonHeaterPolicy {
public:
    [[nodiscard]] static Result<CommonHeaterPolicy> synthesize(std::size_t rooms) {
        constexpr auto operation = "CommonHeaterPolicy::synthesize";
        if (rooms < minimum_rooms) {
            return Result<CommonHeaterPolicy>::failure({
                ErrorCode::invalid_argument, operation, "The thermal ring needs at least three rooms."
            });
        }
        for (std::size_t digit = 0; digit < heater_levels.size(); ++digit) {
            if (whole_box_image(digit).inside_comfort()) {
                return Result<CommonHeaterPolicy>::success(
                    CommonHeaterPolicy(rooms, static_cast<std::uint8_t>(digit)));
            }
        }
        return Result<CommonHeaterPolicy>::failure({
            ErrorCode::unsupported_configuration, operation,
            "No single heater certifies the whole comfort box. Use the factored or generic solver."
        });
    }

    [[nodiscard]] std::size_t room_count() const noexcept { return rooms_; }
    [[nodiscard]] std::uint8_t heater_digit() const noexcept { return digit_; }
    [[nodiscard]] Real heater_level() const noexcept { return heater_levels[digit_]; }

private:
    CommonHeaterPolicy(std::size_t rooms, std::uint8_t digit) : rooms_(rooms), digit_(digit) {}
    std::size_t rooms_;
    std::uint8_t digit_;
};

} // namespace symbolic::thermal
