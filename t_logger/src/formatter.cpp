#include "record.hpp"
#include <fmt/format.h>
#include <chrono>

namespace t_logger {
// Strip embedded ANSI styles from files and non-color console output.
static std::string plain_text(std::string text) {
    for (auto pos = text.find("\033["); pos != std::string::npos; pos = text.find("\033[", pos)) {
        const auto end = text.find_first_not_of("0123456789;:", pos + 2);
        if (end != std::string::npos && text[end] == 'm') text.erase(pos, end - pos + 1);
        else pos += 2;
    }
    return text;
}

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
    const auto& message = r.message;
    return fmt::format("[{}.{:09}] {} {}\n", seconds.time_since_epoch().count(),
                       nanos.count(), tag, message.find('\033') == std::string::npos
                           ? fmt::string_view(message) : fmt::string_view(plain_text(message)));
}
}
