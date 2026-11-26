#pragma once

#include <algorithm>
#include <cstdint>
#include <fstream>
#include <optional>
#include <ostream>
#include <sstream>
#include <string>
#include <string_view>

#if defined(__linux__) || defined(__APPLE__)
#include <sys/resource.h>
#endif

namespace symbolic::thermal {

// Linux resets VmHWM to the current RSS on a write of 5 to clear_refs.
// Retained abstraction memory is therefore part of the synthesis peak.
class PhaseRss {
public:
    using KiB = std::optional<std::uint64_t>;

    void begin()
    {
#ifdef __linux__
        std::ofstream reset("/proc/self/clear_refs");
        reset << "5\n";
        reset.close();
        reset_ok_ = static_cast<bool>(reset);
#endif
    }

    KiB finish()
    {
        const auto proc_peak = proc_high_water_kib();
        const auto peak = proc_peak ? proc_peak : process_peak_kib();
        if (peak) peak_kib_ = std::max(peak_kib_, *peak);
        else complete_ = false;
        return reset_ok_ ? proc_peak : std::nullopt;
    }

    KiB overall() const { return complete_ ? KiB{peak_kib_} : std::nullopt; }

private:
    bool reset_ok_ = false;
    bool complete_ = true;
    std::uint64_t peak_kib_ = 0;

    static KiB proc_high_water_kib()
    {
#ifdef __linux__
        std::ifstream status("/proc/self/status");
        for (std::string line; std::getline(status, line); ) {
            if (!line.starts_with("VmHWM:")) continue;
            std::istringstream field(line.substr(6));
            std::uint64_t kib;
            std::string unit;
            if (field >> kib >> unit && unit == "kB") return kib;
            break;
        }
#endif
        return std::nullopt;
    }

    static KiB process_peak_kib()
    {
#if defined(__linux__) || defined(__APPLE__)
        struct rusage usage{};
        if (getrusage(RUSAGE_SELF, &usage) == 0) {
#ifdef __APPLE__
            return static_cast<std::uint64_t>(usage.ru_maxrss) / 1024;
#else
            return static_cast<std::uint64_t>(usage.ru_maxrss);
#endif
        }
#endif
        return std::nullopt;
    }
};

inline void print_peak(std::ostream& out, std::string_view name, PhaseRss::KiB kib)
{
    out << name << '=';
    if (kib) out << *kib;
    else out << "unavailable";
    out << '\n';
}

} // namespace symbolic::thermal
