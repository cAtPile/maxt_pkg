#include "record.hpp"
#include <fmt/format.h>
#include <ctime>

namespace t_logger {
std::string format_line(const Record& r, std::size_t width, bool color) {
    static constexpr const char* names[]{"TRACE", "DEBUG", "INFO", "WARN", "ERROR", "FATAL"};
    static constexpr const char* colors[]{"90", "36", "32", "33", "31", "97;41"};
    const auto i = static_cast<unsigned>(r.level);
    const auto timestamp = std::chrono::system_clock::to_time_t(r.time);
    std::tm tm{};
    localtime_r(&timestamp, &tm);
    auto tag = fmt::format("[{}:{}:{}]", names[i], r.category, r.module);
    if (tag.size() < width) tag.resize(width, ' ');
    if (color) tag = fmt::format("\033[{}m{}\033[0m", colors[i], tag);
    return fmt::format("[{:02}:{:02}:{:02}] {} {}\n", tm.tm_hour, tm.tm_min,
                       tm.tm_sec, tag, r.message);
}
}
