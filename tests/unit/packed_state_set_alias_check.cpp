#include <symbolic/execution/openmp.hpp>
#include <symbolic/sets/packed_state_set.hpp>

#include <cstdint>
#include <initializer_list>
#include <iostream>
#include <stdexcept>
#include <utility>

namespace {

using namespace symbolic;

template<class T>
T value(Result<T> result) {
    if (!result) {
        throw std::runtime_error(result.error().operation + " " + result.error().message);
    }
    return std::move(result).value();
}

PackedStateSet members(const PackedStateSet& universe, std::initializer_list<std::uint64_t> states) {
    auto set = value(universe.make_empty());
    for (const auto id : states) {
        value(set.set(StateId{id}));
    }
    return set;
}

void expect_equal(const PackedStateSet& actual, const PackedStateSet& expected, const char* message) {
    if (!value(actual.equals(expected))) {
        throw std::runtime_error(message);
    }
}

using Assignment = Result<void> (PackedStateSet::*)(const PackedStateSet&, const PackedStateSet&);

void check_assignment(
    Assignment assign, const PackedStateSet& left, const PackedStateSet& right,
    const PackedStateSet& expected, const PackedStateSet& expected_same)
{
    auto output = value(left.make_empty());
    output.fill();
    value((output.*assign)(left, right));
    expect_equal(output, expected, "Incorrect result for separate buffers");

    auto left_destination = left;
    value((left_destination.*assign)(left_destination, right));
    expect_equal(left_destination, expected, "Incorrect result when destination aliases the left operand");

    auto right_destination = right;
    value((right_destination.*assign)(left, right_destination));
    expect_equal(right_destination, expected, "Incorrect result when destination aliases the right operand");

    value((output.*assign)(left, left));
    expect_equal(output, expected_same, "Incorrect result when both input operands alias");

    auto all_same = left;
    value((all_same.*assign)(all_same, all_same));
    expect_equal(all_same, expected_same, "Incorrect result when all three arguments alias");
}

void check_aliases(PackedSetSimd simd) {
    const auto universe = value(PackedStateSet::create(1030, simd));
    const auto left = members(universe, {0, 63, 64, 129, 130, 512, 1030});
    const auto right = members(universe, {1, 64, 128, 130, 511, 1030});

    check_assignment(&PackedStateSet::assign_union, left, right,
                     members(universe, {0, 1, 63, 64, 128, 129, 130, 511, 512, 1030}), left);
    check_assignment(&PackedStateSet::assign_intersection, left, right,
                     members(universe, {64, 130, 1030}), left);
    check_assignment(&PackedStateSet::assign_difference, left, right,
                     members(universe, {0, 63, 129, 512}), members(universe, {}));
}

} // namespace

int main() {
    try {
        check_aliases(PackedSetSimd::off);
        if (openmp_available()) {
            check_aliases(PackedSetSimd::openmp);
        } else {
            const auto result = PackedStateSet::create(1030, PackedSetSimd::openmp);
            if (result || result.error().code != ErrorCode::unsupported_configuration) {
                throw std::runtime_error("A build without OpenMP accepted explicit SIMD");
            }
        }
        std::cout << "Packed set alias checks passed\n";
    } catch (const std::exception& error) {
        std::cerr << "FAIL: " << error.what() << '\n';
        return 1;
    }
}
