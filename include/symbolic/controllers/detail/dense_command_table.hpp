#pragma once

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <span>
#include <type_traits>
#include <utility>
#include <variant>
#include <vector>

#include <symbolic/core/ids.hpp>

namespace symbolic::detail {

// Owns a width-selected sequence of command IDs. Callers validate indices
// and command bounds before accessing the table.
class DenseCommandTable {
    using Storage = std::variant<
        std::vector<std::uint8_t>,
        std::vector<std::uint16_t>,
        std::vector<std::uint32_t>,
        std::vector<std::uint64_t>>;

    template<class Operation>
    static auto with_entry_type(std::uint64_t command_count, Operation operation) {
        if (command_count <= std::numeric_limits<std::uint8_t>::max()) {
            return operation.template operator()<std::uint8_t>();
        }
        if (command_count <= std::numeric_limits<std::uint16_t>::max()) {
            return operation.template operator()<std::uint16_t>();
        }
        if (command_count <= std::numeric_limits<std::uint32_t>::max()) {
            return operation.template operator()<std::uint32_t>();
        }
        return operation.template operator()<std::uint64_t>();
    }

    explicit DenseCommandTable(Storage entries) noexcept
        : entries_(std::move(entries)) {}

public:
    DenseCommandTable(const DenseCommandTable&) = default;
    DenseCommandTable(DenseCommandTable&&) noexcept = default;
    DenseCommandTable& operator=(const DenseCommandTable&) = delete;
    DenseCommandTable& operator=(DenseCommandTable&&) = delete;

    [[nodiscard]]
    static std::size_t max_entries(std::uint64_t command_count) noexcept {
        return with_entry_type(command_count, []<class Entry> {
            return std::vector<Entry>{}.max_size();
        });
    }

    [[nodiscard]]
    static DenseCommandTable zeroed(std::size_t size, std::uint64_t command_count) {
        return with_entry_type(command_count, [size]<class Entry> {
            return DenseCommandTable(
                Storage(std::in_place_type<std::vector<Entry>>, size));
        });
    }

    [[nodiscard]]
    static DenseCommandTable copy_of(
        std::span<const CommandId> commands, std::uint64_t command_count)
    {
        return with_entry_type(command_count, [commands]<class Entry> {
            std::vector<Entry> entries;
            entries.reserve(commands.size());
            for (const auto command : commands) {
                entries.push_back(static_cast<Entry>(command.value));
            }
            return DenseCommandTable(Storage(std::move(entries)));
        });
    }

    [[nodiscard]]
    CommandId get(std::size_t index) const noexcept {
        return std::visit([index](const auto& entries) {
            return CommandId{entries[index]};
        }, entries_);
    }

    void set(std::size_t index, CommandId command) noexcept {
        std::visit([index, command](auto& entries) {
            using Entry = typename std::remove_reference_t<decltype(entries)>::value_type;
            entries[index] = static_cast<Entry>(command.value);
        }, entries_);
    }

    // Bulk access selects the integer width once for the entire operation.
    template<class Visitor>
    decltype(auto) visit_entries(Visitor&& visitor) {
        return std::visit(std::forward<Visitor>(visitor), entries_);
    }

    template<class Visitor>
    decltype(auto) visit_entries(Visitor&& visitor) const {
        return std::visit(std::forward<Visitor>(visitor), entries_);
    }

    void clear() noexcept {
        std::visit([](auto& entries) {
            std::fill(entries.begin(), entries.end(), 0);
        }, entries_);
    }

private:
    Storage entries_;
};

} // namespace symbolic::detail
