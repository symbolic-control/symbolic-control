#include "observation_io.hpp"

#include <algorithm>
#include <array>
#include <cerrno>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <system_error>
#include <utility>

namespace symbolic::thermal {
namespace {

constexpr std::size_t block_size = 64 * 1024;

std::ifstream open_cells(const std::filesystem::path& path) {
    std::ifstream input(path, std::ios::binary);
    if (!input) {
        throw std::runtime_error("Cannot open cell input: " + path.string());
    }
    return input;
}

Real read_temperature(std::istream& input) {
    Real temperature;
    if (!(input >> temperature) || !std::isfinite(temperature)) {
        throw std::invalid_argument("Expected one finite temperature per room on stdin.");
    }
    return temperature;
}

void read_digits(std::istream& input, std::span<CellDigit> digits) {
    if (!input.read(reinterpret_cast<char*>(digits.data()),
                    static_cast<std::streamsize>(digits.size()))) {
        throw std::runtime_error(input.bad() ? "Cell input read failed." : "Too few cell digits.");
    }
    if (std::ranges::any_of(digits, [](CellDigit digit) { return digit >= cells_per_room; })) {
        throw std::invalid_argument("Cell input contains a byte outside [0, 9].");
    }
}

void require_end(std::istream& input) {
    if (input.peek() != std::istream::traits_type::eof()) {
        throw std::invalid_argument("Too many cell digits.");
    }
    if (input.bad() || !input.eof()) {
        throw std::runtime_error("Cell input read failed.");
    }
}

// The incomplete command occupies its final size on disk. Exclusive creation
// and a same-directory rename let concurrent writers publish whole commands.
class PendingHeaterFile {
public:
    explicit PendingHeaterFile(const DigitFiles& files) : destination_(files.heaters) {
        namespace fs = std::filesystem;
        const auto status = fs::symlink_status(destination_);
        if (fs::exists(status) && (!fs::is_regular_file(status) ||
                                   fs::equivalent(files.cells, destination_))) {
            throw std::invalid_argument("Heater output must be a separate regular file.");
        }
        const auto parent = destination_.parent_path();
        for (std::size_t attempt = 0; ; ++attempt) {
            temporary_ = parent / (".thermal-heaters-" + std::to_string(attempt) + ".tmp");
            if (temporary_.filename() == destination_.filename()) {
                continue;
            }
            file_ = std::fopen(temporary_.string().c_str(), "wbx");
            if (file_) {
                break;
            }
            if (errno != EEXIST) {
                throw std::system_error(errno, std::generic_category(), "Cannot create heater output");
            }
        }
    }

    PendingHeaterFile(const PendingHeaterFile&) = delete;
    PendingHeaterFile& operator=(const PendingHeaterFile&) = delete;

    ~PendingHeaterFile() {
        if (file_) {
            std::fclose(file_);
        }
        if (!temporary_.empty()) {
            std::error_code ignored;
            std::filesystem::remove(temporary_, ignored);
        }
    }

    void write(std::span<const HeaterDigit> digits) {
        if (std::fwrite(digits.data(), 1, digits.size(), file_) != digits.size()) {
            throw std::runtime_error("Heater output write failed.");
        }
    }

    void put(HeaterDigit digit) { write({&digit, 1}); }

    void rewind_to_first_room() {
        if (std::fseek(file_, 0, SEEK_SET) != 0) {
            throw std::runtime_error("Cannot seek to the first room in heater output.");
        }
    }

    void publish() {
        if (std::fclose(std::exchange(file_, nullptr)) != 0) {
            throw std::runtime_error("Cannot finalize heater output.");
        }
        std::filesystem::rename(temporary_, destination_);
        temporary_.clear();
    }

private:
    std::filesystem::path destination_, temporary_;
    std::FILE* file_ = nullptr;
};

} // namespace

std::vector<CellDigit> read_temperature_cells(std::istream& input, std::size_t rooms) {
    std::vector<CellDigit> result(rooms);
    bool inside = true;
    for (auto& digit : result) {
        const Real temperature = read_temperature(input);
        if (temperature < minimum_temperature || temperature > maximum_temperature) {
            inside = false;
        } else {
            digit = temperature_cell(temperature);
        }
    }
    if (!inside) {
        return {};
    }
    return result;
}

bool read_comfort_membership(std::istream& input, std::size_t rooms) {
    bool inside = true;
    while (rooms != 0) {
        const Real temperature = read_temperature(input);
        inside &= minimum_temperature <= temperature && temperature <= maximum_temperature;
        --rooms;
    }
    return inside;
}

void validate_cell_file(const std::filesystem::path& cells, std::size_t rooms) {
    auto input = open_cells(cells);
    std::array<CellDigit, block_size> buffer;
    while (rooms != 0) {
        const auto count = std::min(rooms, buffer.size());
        read_digits(input, std::span(buffer).first(count));
        rooms -= count;
    }
    require_end(input);
}

void write_common_heaters(const DigitFiles& files, const CommonHeaterPolicy& policy) {
    validate_cell_file(files.cells, policy.room_count());
    PendingHeaterFile output(files);
    std::array<HeaterDigit, block_size> buffer;
    buffer.fill(policy.heater_digit());
    auto remaining = policy.room_count();
    while (remaining != 0) {
        const auto count = std::min(remaining, buffer.size());
        output.write(std::span(buffer).first(count));
        remaining -= count;
    }
    output.publish();
}

void print_heater_digits(std::ostream& output, std::span<const HeaterDigit> digits) {
    std::array<std::string, heater_levels.size()> tokens;
    for (std::size_t i = 0; i < tokens.size(); ++i) {
        std::ostringstream token;
        token.copyfmt(output);
        token << heater_levels[i];
        tokens[i] = token.str();
    }
    output << "decision=apply_command\nheaters=";
    std::string block;
    block.reserve(block_size + 32);
    for (std::size_t i = 0; i < digits.size(); ++i) {
        if (i != 0) {
            block += ' ';
        }
        block += tokens[digits[i]];
        if (block.size() >= block_size) {
            output << block;
            block.clear();
        }
    }
    output << block << '\n';
}

std::vector<Real> read_cell_representatives(const DigitFiles& files, std::size_t rooms) {
    auto input = open_cells(files.cells);
    std::vector<CellDigit> digits(rooms);
    read_digits(input, digits);
    require_end(input);
    std::vector<Real> observation(rooms);
    for (std::size_t i = 0; i < rooms; ++i) {
        observation[i] = minimum_temperature + (digits[i] + Real{0.5}) / cell_units_per_degree;
    }
    return observation;
}

void write_generic_heaters(const DigitFiles& files, ConstVectorView heaters) {
    PendingHeaterFile output(files);
    for (const Real level : heaters) {
        const auto found = std::ranges::find(heater_levels, level);
        if (found == heater_levels.end()) {
            throw std::logic_error("Generic controller returned an unknown thermal heater.");
        }
        output.put(static_cast<HeaterDigit>(found - heater_levels.begin()));
    }
    output.publish();
}

void write_factored_heaters(const DigitFiles& files, const FactoredSafetyPolicy& policy) {
    auto input = open_cells(files.cells);
    std::array<CellDigit, 2> first;
    read_digits(input, first);
    PendingHeaterFile output(files);
    output.put(0); // Room zero also depends on the last room.

    std::array<CellDigit, stencil_block_rooms + 2> window;
    std::array<HeaterDigit, stencil_block_rooms> heaters;
    window[0] = first[0];
    window[1] = first[1];
    std::size_t remaining = policy.room_count() - first.size();
    while (remaining != 0) {
        const auto count = std::min(remaining, heaters.size());
        read_digits(input, std::span(window).subspan(2, count));
        const auto commands = std::span(heaters).first(count);
        policy.evaluate_window_unchecked(std::span(window).first(count + 2), commands);
        output.write(commands);
        window[0] = window[count];
        window[1] = window[count + 1];
        remaining -= count;
    }
    require_end(input);
    output.put(policy.minimum_heater_digit(window[0], window[1], first[0]));
    output.rewind_to_first_room();
    output.put(policy.minimum_heater_digit(window[1], first[0], first[1]));
    output.publish();
}

} // namespace symbolic::thermal
