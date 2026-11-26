#include "output.hpp"

#include <cerrno>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <limits>
#include <locale>
#include <system_error>
#include <unistd.h>

namespace robot {
namespace {

// mkstemp reserves a unique sibling, so interrupted and concurrent runs cannot
// expose a partial JSON document at the requested filename.
struct TemporaryFile {
    std::string path;

    explicit TemporaryFile(const std::filesystem::path& destination)
        : path(destination.string() + ".XXXXXX")
    {
        const int fd = ::mkstemp(path.data());
        if (fd < 0) throw std::system_error(errno, std::generic_category(), "creating output beside " + destination.string());
        if (::close(fd) != 0) {
            const auto code = errno;
            ::unlink(path.c_str());
            throw std::system_error(code, std::generic_category(), "closing temporary output");
        }
    }
    TemporaryFile(const TemporaryFile&) = delete;
    ~TemporaryFile() { if (!path.empty()) ::unlink(path.c_str()); }
};

template<class Range, class Emit>
void array(std::ostream& out, const Range& range, Emit emit)
{
    out << '[';
    bool first = true;
    for (const auto& item : range) {
        if (!first) out << ',';
        emit(item);
        first = false;
    }
    out << ']';
}

template<class Range>
void numbers(std::ostream& out, const Range& range)
{
    array(out, range, [&](auto value) { out << value; });
}

void profile(std::ostream& out, const Measurement& m)
{
    auto optional_number = [&](std::optional<std::uint64_t> value) {
        if (value) out << *value;
        else out << "null";
    };
    out << "{\"wall_seconds\":" << m.seconds << ",\"peak_rss_bytes\":";
    optional_number(m.peak_rss_bytes);
    out << ",\"unreset_high_water_bytes\":";
    optional_number(m.unreset_high_water_bytes);
    out << '}';
}

} // namespace

void save_json(const Options& o, Counts c, Measurement abs, Measurement synth,
               const std::vector<Trajectory>& runs)
{
    TemporaryFile temp(o.output);
    std::ofstream out;
    out.exceptions(std::ios::failbit | std::ios::badbit);
    out.open(temp.path);
    out.imbue(std::locale::classic());
    out << std::setprecision(std::numeric_limits<double>::max_digits10);
    out << "{\n  \"schema_version\":1,\n  \"state_columns\":[\"x\",\"y\",\"theta\"],"
           "\n  \"control_columns\":[\"v\",\"omega\"],\n  \"sample_period_seconds\":1,"
           "\n  \"grid\":[";
    bool first = true;
    for (const auto& axis : axes) {
        if (!first) out << ',';
        out << "{\"lower\":" << axis.lower << ",\"upper\":" << axis.upper
            << ",\"cells\":" << axis.subdivisions << ",\"periodic\":" << (axis.periodic ? "true" : "false") << '}';
        first = false;
    }
    out << "],\n  \"commands\":{\"v\":";
    numbers(out, speeds);
    out << ",\"omega\":";
    numbers(out, turns);
    out << "},\n  \"disturbance\":{\"lower\":";
    numbers(out, noise_lower);
    out << ",\"upper\":";
    numbers(out, noise_upper);
    out << "},\n  \"regions\":";
    array(out, regions, [&](const Region& r) {
        out << "{\"name\":\"" << r.name << "\",\"x\":[" << r.xmin << ',' << r.xmax
            << "],\"y\":[" << r.ymin << ',' << r.ymax << "]}";
    });
    out << ",\n  \"profile\":{\"abstraction\":";
    profile(out, abs);
    out << ",\"synthesis\":";
    profile(out, synth);
    out << "},\n  \"counts\":{\"physical_cells\":" << c.cells << ",\"command_count\":" << c.commands
        << ",\"state_command_pairs\":" << c.cells * c.commands << ",\"physical_edges\":" << c.edges
        << ",\"winning_product_states\":" << c.product_winning << ",\"winning_initial_cells\":" << c.initial_winning
        << "},\n  \"simulation\":{\"seed\":" << o.seed << ",\"repetitions\":" << o.runs
        << ",\"max_steps\":" << o.max_steps << "},\n  \"trajectories\":";
    array(out, runs, [&](const Trajectory& t) {
        out << "\n    {\"group\":\"" << t.group << "\",\"status\":\"" << t.status << "\",\n     \"states\":";
        array(out, t.states, [&](const State& s) { numbers(out, s); });
        out << ",\n     \"controls\":";
        array(out, t.controls, [&](const Control& u) { numbers(out, u); });
        out << ",\n     \"disturbances\":";
        array(out, t.disturbances, [&](const State& w) { numbers(out, w); });
        out << '}';
    });
    out << "\n}\n";
    out.close();
    std::filesystem::rename(temp.path, o.output);
    temp.path.clear();
}
} // namespace robot
