/** @file observation_io.hpp
 *  @brief Text and raw-byte observation formats for the thermal application.
 */
#pragma once

#include "factored.hpp"
#include "common_heater.hpp"

#include <filesystem>
#include <iosfwd>
#include <vector>

namespace symbolic::thermal {

struct DigitFiles {
    std::filesystem::path cells;
    std::filesystem::path heaters;
};

// The ring has at least three rooms. An empty result denotes a finite
// outside observation. Malformed or nonfinite input is an error.
std::vector<CellDigit> read_temperature_cells(std::istream& input, std::size_t rooms);
// Consumes the entire observation, including after a finite outside temperature.
bool read_comfort_membership(std::istream& input, std::size_t rooms);
void validate_cell_file(const std::filesystem::path& cells, std::size_t rooms);
void write_common_heaters(const DigitFiles& files, const CommonHeaterPolicy& policy);
void print_heater_digits(std::ostream& output, std::span<const HeaterDigit> digits);

// The generic solver uses its own quantizer on exact interior representatives
// and decodes its own selected command. Its flat grid bounds the room count.
std::vector<Real> read_cell_representatives(const DigitFiles& files, std::size_t rooms);
void write_generic_heaters(const DigitFiles& files, ConstVectorView heaters);

// Stream the ring using bounded input and output buffers. Publish the command file
// only after validating the full observation and completing the output.
void write_factored_heaters(const DigitFiles& files, const FactoredSafetyPolicy& policy);

} // namespace symbolic::thermal
