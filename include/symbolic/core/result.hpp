/**
 * @file results.hpp
 * @brief Host-side result types representing success or an operational error.
 */

#pragma once

#include <cstddef>
#include <optional>
#include <utility>
#include <variant>

#include <symbolic/core/error.hpp>

namespace symbolic {

/**
 * @brief Holds either a successful value or an Error.
 * @tparam T Owned value type supported by std::variant.
 * References and arrays are not supported; void uses a specialization.
 *
 * Construct through success() or failure(), then inspect has_value()
 * before accessing the corresponding alternative.
 *
 * The wrapper stores its alternative inline. The contained value or Error
 * may allocate memory and may throw during construction, copying, or moving.
 *
 * @note Copy construction is available only when T supports copying.
 * @note Assignment is disabled to prevent alternative-changing assignment
 * from leaving the underlying variant valueless.
 * @note Moving a result does not change the source's active alternative,
 * but its payload may be left in a moved-from state.
 */
template<class T>
class [[nodiscard]] Result {
public:
    /**
     * @brief Constructs a successful result.
     * @param value Value to move into the result.
     * @return A result containing the supplied value.
     */
    static Result success(T value) {
        return Result(std::in_place_index<0>, std::move(value));
    }

    /**
     * @brief Constructs a failed result.
     * @param error Diagnostic information to move into the result.
     * @return A result containing the supplied error.
     */
    static Result failure(Error error) {
        return Result(std::in_place_index<1>, std::move(error));
    }

    /// Copies the active alternative when its type supports copying.
    Result(const Result&) = default;

    /// Constructs from an rvalue result using the alternative's constructor.
    Result(Result&&) = default;

    /// Copy assignment is intentionally unavailable.
    Result& operator=(const Result&) = delete;

    /// Move assignment is intentionally unavailable.
    Result& operator=(Result&&) = delete;

    /**
     * @brief Checks whether the result contains a successful value.
     * @return True for success; false for failure.
     */
    bool has_value() const noexcept {
        return data_.index() == 0;
    }

    /**
     * @brief Enables contextual success checks, such as if (result).
     * @return The value of has_value().
     */
    explicit operator bool() const noexcept {
        return has_value();
    }

    /**
     * @brief Provides writable access to the successful value.
     * @return A reference to the stored value.
     * @throws std::bad_variant_access If the result contains an error.
     */
    T& value() & {
        return std::get<0>(data_);
    }

    /**
     * @brief Provides read-only access to the successful value.
     * @return A const reference to the stored value.
     * @throws std::bad_variant_access If the result contains an error.
     */
    const T& value() const & {
        return std::get<0>(data_);
    }

    /**
     * @brief Provides move access to the successful value.
     * @return An rvalue reference to the stored value.
     * @throws std::bad_variant_access If the result contains an error.
     * @note The reference does not extend the result's lifetime.
     */
    T&& value() && {
        return std::get<0>(std::move(data_));
    }

    /**
     * @brief Provides writable access to the error.
     * @return A reference to the stored error.
     * @throws std::bad_variant_access If the result contains a value.
     */
    Error& error() & {
        return std::get<1>(data_);
    }

    /**
     * @brief Provides read-only access to the error.
     * @return A const reference to the stored error.
     * @throws std::bad_variant_access If the result contains a value.
     */
    const Error& error() const & {
        return std::get<1>(data_);
    }

    /**
     * @brief Provides move access to the error.
     * @return An rvalue reference to the stored error.
     * @throws std::bad_variant_access If the result contains a value.
     * @note The reference does not extend the result's lifetime.
     */
    Error&& error() && {
        return std::get<1>(std::move(data_));
    }

private:
    /// Constructs the selected alternative directly in its storage.
    template<std::size_t I, class U>
    explicit Result(std::in_place_index_t<I> tag, U&& value)
        : data_(tag, std::forward<U>(value)) {}

    std::variant<T, Error> data_; ///< Value at index 0; error at index 1.
};

/**
 * @brief Represents success without a return value, or an Error.
 *
 * Suitable for operations that write into caller-provided buffers.
 * Success is represented by the absence of an error.
 *
 * @note This result does not own or validate an operation's output buffers.
 * Their validity and failure behavior are defined by the operation.
 * @note Moving a failed result leaves the source failed, with a potentially
 * moved-from Error payload.
 */
template<>
class [[nodiscard]] Result<void> {
public:
    /**
     * @brief Constructs a successful result without a payload.
     * @return A result containing no error.
     */
    static Result success() noexcept {
        return Result(std::nullopt);
    }

    /**
     * @brief Constructs a failed result.
     * @param error Diagnostic information to move into the result.
     * @return A result containing the supplied error.
     */
    static Result failure(Error error) {
        return Result(std::move(error));
    }

    /// Copies the success state or stored error.
    Result(const Result&) = default;

    /// Moves the stored error, if present.
    Result(Result&&) = default;

    /// Copy assignment is intentionally unavailable.
    Result& operator=(const Result&) = delete;

    /// Move assignment is intentionally unavailable.
    Result& operator=(Result&&) = delete;

    /**
     * @brief Checks whether the operation succeeded.
     * @return True when no error is stored.
     */
    bool has_value() const noexcept {
        return !error_.has_value();
    }

    /**
     * @brief Enables contextual success checks, such as if (result).
     * @return The value of has_value().
     */
    explicit operator bool() const noexcept {
        return has_value();
    }

    /**
     * @brief Checks success without returning a payload.
     * @throws std::bad_variant_access If the result contains an error.
     */
    void value() const {
        if (error_) {
            throw std::bad_variant_access{};
        }
    }

    /**
     * @brief Provides writable access to the error.
     * @return A reference to the stored error.
     * @throws std::bad_optional_access If the operation succeeded.
     */
    Error& error() & {
        return error_.value();
    }

    /**
     * @brief Provides read-only access to the error.
     * @return A const reference to the stored error.
     * @throws std::bad_optional_access If the operation succeeded.
     */
    const Error& error() const & {
        return error_.value();
    }

    /**
     * @brief Provides move access to the error.
     * @return An rvalue reference to the stored error.
     * @throws std::bad_optional_access If the operation succeeded.
     * @note The reference does not extend the result's lifetime.
     */
    Error&& error() && {
        return std::move(error_).value();
    }

private:
    /// Constructs the selected state directly in its storage.
    explicit Result(std::nullopt_t) noexcept : error_(std::nullopt) {}

    explicit Result(Error&& error)
        : error_(std::in_place, std::move(error)) {}

    std::optional<Error> error_; ///< Empty on success; engaged on failure.
};

} 