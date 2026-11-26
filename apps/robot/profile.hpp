#pragma once

#include <chrono>
#include <cstdint>
#include <fstream>
#include <optional>
#include <sstream>
#include <string>

namespace robot {

struct Measurement {
    double seconds;
    std::optional<std::uint64_t> peak_rss_bytes;
    // Without a reset, Linux exposes only the high-water mark since the last reset or launch.
    std::optional<std::uint64_t> unreset_high_water_bytes;
};

class PhaseTimer {
    using Clock = std::chrono::steady_clock;

    static bool reset_high_water()
    {
        std::ofstream reset("/proc/self/clear_refs");
        if (!reset) return false;
        reset << "5\n";
        reset.close();
        return bool(reset);
    }

    static std::optional<std::uint64_t> high_water_bytes()
    {
        std::ifstream status("/proc/self/status");
        std::string line;
        while (std::getline(status, line)) {
            if (!line.starts_with("VmHWM:")) continue;
            std::istringstream fields(line.substr(6));
            std::uint64_t kib;
            std::string unit;
            if (fields >> kib >> unit && unit == "kB") return kib * 1024;
        }
        return std::nullopt;
    }

    bool reset_ = reset_high_water();
    Clock::time_point start_ = Clock::now();

public:
    Measurement finish() const
    {
        const double seconds = std::chrono::duration<double>(Clock::now() - start_).count();
        const auto hwm = high_water_bytes();
        return {seconds, reset_ ? hwm : std::nullopt, reset_ ? std::nullopt : hwm};
    }
};

} // namespace robot
