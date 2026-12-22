#include "record.hpp"
#include <fmt/format.h>
#include <chrono>

namespace t_logger {
std::string format_line(const Record& r, std::size_t width, bool color) {
    static constexpr const char* names[]{"TRACE", "DEBUG", "INFO", "SUCCEED", "WARN", "ERROR", "FATAL"};
    static constexpr const char* colors[]{"90", "36", "37", "32", "33", "31", "97;41"};
    const auto i = static_cast<unsigned>(r.level);
    const auto seconds = std::chrono::floor<std::chrono::seconds>(r.time);
    const auto nanos = std::chrono::duration_cast<std::chrono::nanoseconds>(r.time - seconds);
    auto tag = fmt::format("[{}:{}:{}]", names[i], r.category, r.module);
    if (tag.size() < width) tag.resize(width, ' ');
    if (color) {
        return fmt::format("[{}.{:09}] \033[{}m{} {}\033[0m\n", seconds.time_since_epoch().count(),
                           nanos.count(), colors[i], tag, r.message);
    }
    return fmt::format("[{}.{:09}] {} {}\n", seconds.time_since_epoch().count(),
                       nanos.count(), tag, r.message);
}
}
