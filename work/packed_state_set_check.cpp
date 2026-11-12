#include <symbolic/sets/packed_state_set.hpp>

#include <array>
#include <cstdint>
#include <iostream>
#include <limits>
#include <set>
#include <stdexcept>
#include <utility>

using namespace symbolic;
using Set = PackedStateSet;
using Members = std::set<std::uint64_t>;

void check(bool condition) {
    if (!condition) {
        throw std::runtime_error("Check failed");
    }
}

template<class T>
T value(Result<T> result) {
    if (!result) {
        throw std::runtime_error(
            result.error().operation + ": " + result.error().message);
    }
    return std::move(result).value();
}

void success(Result<void> result) {
    if (!result) {
        throw std::runtime_error(
            result.error().operation + ": " + result.error().message);
    }
}

template<class T>
void expect_error(Result<T> result, ErrorCode code) {
    check(!result.has_value());
    check(result.error().code == code);
}

void verify(const Set& set, const Members& expected) {
    // These tests use small, fixed universes.
    for (std::uint64_t id = 0;
         id <= set.ordinary_state_count();
         ++id) {
        check(value(set.contains(StateId{id})) == expected.contains(id));
    }

    check(value(set.is_empty()) == expected.empty());

    const auto used = set.ordinary_state_count() % 64 + 1;
    if (used < 64) {
        check((set.words().back() >> used) == 0);
    }
}

int main() {
    try {
        struct BoundaryCase {
            std::uint64_t count;
            std::size_t words;
            Set::Word final_word;
        };

        constexpr auto full = std::numeric_limits<Set::Word>::max();

        const std::array<BoundaryCase, 7> cases{{
            {0,   1, 1},
            {1,   1, 3},
            {63,  1, full},
            {64,  2, 1},
            {65,  2, 3},
            {127, 2, full},
            {128, 3, 1}
        }};

        for (const auto& test : cases) {
            auto set = value(Set::create(test.count));

            check(set.ordinary_state_count() == test.count);
            check(set.words().size() == test.words);
            verify(set, {});

            success(set.set(StateId{0}));
            success(set.set(StateId{test.count}));
            verify(set, Members{0, test.count});

            success(set.set(StateId{test.count}, false));
            verify(set, test.count == 0 ? Members{} : Members{0});

            set.fill();

            Members all;
            for (std::uint64_t id = 0; id <= test.count; ++id) {
                all.insert(id);
            }

            verify(set, all);
            check(set.words().back() == test.final_word);

            for (auto invalid : {
                     test.count + 1,
                     std::numeric_limits<std::uint64_t>::max()}) {
                expect_error(
                    set.contains(StateId{invalid}),
                    ErrorCode::invalid_identifier);

                expect_error(
                    set.set(StateId{invalid}),
                    ErrorCode::invalid_identifier);

                expect_error(
                    set.set(StateId{invalid}, false),
                    ErrorCode::invalid_identifier);

                verify(set, all);
            }

            success(set.assign(set));
            verify(set, all);

            set.clear();
            verify(set, {});
        }

        auto a = value(Set::create(128));
        for (auto id : Members{0, 1, 63, 64, 128}) {
            success(a.set(StateId{id}));
        }

        Set copy(a);
        auto b = value(a.make_empty());

        check(a.compatible_with(copy));
        check(a.compatible_with(b));
        check(value(a.equals(copy)));
        verify(b, {});

        success(copy.set(StateId{2}));
        verify(a, {0, 1, 63, 64, 128});
        check(!value(a.equals(copy)));

        for (auto id : Members{1, 2, 64, 65, 127}) {
            success(b.set(StateId{id}));
        }

        using Operation =
            Result<void> (Set::*)(const Set&, const Set&);

        const std::array<Operation, 3> operations{
            &Set::assign_union,
            &Set::assign_intersection,
            &Set::assign_difference
        };

        const std::array<Members, 3> answers{{
            {0, 1, 2, 63, 64, 65, 127, 128},
            {1, 64},
            {0, 63, 128}
        }};

        for (std::size_t operation = 0;
             operation < operations.size();
             ++operation) {
            for (int alias = 0; alias < 5; ++alias) {
                Set left(a), right(b);
                auto output = value(a.make_empty());
                output.fill();

                Set& destination =
                    alias == 1 || alias == 4 ? left :
                    alias == 2 ? right : output;

                const Set& rhs = alias >= 3 ? left : right;

                const Members expected = alias >= 3
                    ? (operation == 2
                        ? Members{}
                        : Members{0, 1, 63, 64, 128})
                    : answers[operation];

                success(
                    (destination.*operations[operation])(left, rhs));

                verify(destination, expected);

                if (&destination != &left) {
                    verify(left, {0, 1, 63, 64, 128});
                }
                if (&destination != &right) {
                    verify(right, {1, 2, 64, 65, 127});
                }
            }
        }

        auto incompatible = value(Set::create(128));
        check(!a.compatible_with(incompatible));

        expect_error(
            a.equals(incompatible),
            ErrorCode::incompatible_configuration);

        auto output = value(a.make_empty());

        success(output.assign(a));
        verify(output, {0, 1, 63, 64, 128});

        expect_error(
            output.assign(incompatible),
            ErrorCode::incompatible_configuration);

        for (auto operation : operations) {
            expect_error(
                (output.*operation)(a, incompatible),
                ErrorCode::incompatible_configuration);
        }

        // Failed bulk-output membership is unspecified.
        check(output.compatible_with(a));
        output.clear();
        verify(output, {});

        std::cout << "All PackedStateSet checks passed\n";
    }
    catch (const std::exception& error) {
        std::cerr << "FAIL: " << error.what() << '\n';
        return 1;
    }
}